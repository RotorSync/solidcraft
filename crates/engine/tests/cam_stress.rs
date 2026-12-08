//! End-to-end CAM stress tests across diverse geometries, materials, operations, and safety gates.

use serde_json::{Value, json};
use solidcraft_engine::{Sel, Session};

fn run(s: &mut Session, cmd: &str, params: Value) -> Value {
    s.execute(cmd, &params).unwrap_or_else(|e| panic!("{cmd}({params}) failed: {e}"))
}

fn scratch(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-cam-stress-{tag}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("create scratch dir");
    dir
}

fn standard_rack() -> Value {
    json!([
        {"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 17.0,
         "overall_length": 50.0, "rpm": 9118, "feed": 458, "plunge": 280},
        {"number": 2, "kind": "flat", "diameter": 2.0, "shank": 3.175, "flute_length": 12.0,
         "overall_length": 45.0, "rpm": 12000, "feed": 380, "plunge": 180},
        {"number": 3, "kind": "flat", "diameter": 1.0, "shank": 3.175, "flute_length": 6.0,
         "overall_length": 40.0, "rpm": 14000, "feed": 240, "plunge": 100},
        {"number": 5, "kind": "engraving", "diameter": 3.175, "shank": 3.175, "tip_angle": 60.0,
         "tip_diameter": 0.10, "flute_length": 15.0, "overall_length": 41.0, "rpm": 8310,
         "feed": 420, "plunge": 120}
    ])
}

/// Multi-level stepped aluminum block with a rectangular pocket and a through bore:
/// auto-plan, accept, verify clean (0 gouges, OK verdict), and export valid G-code.
#[test]
fn stress_multilevel_stepped_block_plans_verifies_and_posts_cleanly() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Part"}));
    // Step shelf on right half (-3 mm deep from top z=10 -> z=7)
    run(&mut s, "solid.box", json!({"length": 25, "width": 44, "height": 4, "corner": [36, -2, 7], "body_name": "StepCut"}));
    run(&mut s, "solid.combine", json!({"target": "Part", "tools": ["StepCut"], "operation": "cut"}));
    // Blind pocket on left half (16 × 14 × 4 mm deep -> floor at z=6)
    run(&mut s, "solid.box", json!({"length": 16, "width": 14, "height": 5, "corner": [8, 13, 6], "body_name": "PocketCut"}));
    run(&mut s, "solid.combine", json!({"target": "Part", "tools": ["PocketCut"], "operation": "cut"}));
    // Through bore Ø6 mm on the step shelf
    run(&mut s, "solid.cylinder", json!({"radius": 3.0, "height": 14.0, "origin": [48.0, 20.0, -2.0], "body_name": "HoleCut"}));
    run(&mut s, "solid.combine", json!({"target": "Part", "tools": ["HoleCut"], "operation": "cut"}));

    s.selection = vec![Sel::Body { name: "Part".into() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "tools": standard_rack(), "align": "front_left", "margin": 5.0}),
    );
    let plan = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let ops = plan["ops"].as_array().expect("ops");
    assert!(ops.len() >= 4, "expected face + pocket + level/bore + contour: {plan}");
    run(&mut s, "cam.plan.accept", json!({}));

    let verify = run(&mut s, "cam.verify", json!({}));
    assert_eq!(verify["checked"]["gouge_moves"], 0, "zero gouges: {verify}");
    assert_eq!(verify["verdict"], "OK", "stepped block verifies OK: {}", verify["findings"]);

    let nc = scratch("stepped").join("stepped.nc");
    run(&mut s, "cam.gcode.export", json!({"path": nc.to_string_lossy()}));
    let text = std::fs::read_to_string(&nc).expect("gcode written");
    assert!(text.contains("G90") && text.contains("M5") && text.contains("M6 T"), "valid G-code");
}

/// Circular pocket + exact CAD-loop deburr + thin groove engraving all coexist in one job
/// and verify cleanly with zero gouges.
#[test]
fn stress_circular_pocket_exact_deburr_and_engrave_verify_cleanly() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 36, "height": 6, "body_name": "Plate"}));
    // Circular pocket Ø12 mm, 2 mm deep
    run(&mut s, "solid.cylinder", json!({"radius": 6.0, "height": 3.0, "origin": [16.0, 18.0, 4.0], "body_name": "CircCut"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["CircCut"], "operation": "cut"}));
    // Thin modelled groove (0.14 mm wide, 0.10 mm deep -> floored at >= 0.08 mm)
    run(&mut s, "solid.box", json!({"length": 14, "width": 0.14, "height": 1.0, "corner": [28.0, 17.93, 5.90], "body_name": "Mark"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Mark"], "operation": "cut"}));

    s.selection = vec![Sel::Body { name: "Plate".into() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "tools": standard_rack()}));
    run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));

    // Add an exact CAD-loop deburr around the outer contour (loop 1) using the 60° V-bit (T5).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "deburr", "tool": 5, "width": 0.15, "region": {"loops": [1]}}),
    );
    let verify = run(&mut s, "cam.verify", json!({}));
    assert_eq!(verify["checked"]["gouge_moves"], 0, "zero gouges with exact-loop deburr: {verify}");
    assert_eq!(verify["verdict"], "OK", "verifies OK: {}", verify["findings"]);
}

/// Large softwood blank (220 × 175 × 12 mm): verifies sourced Softwood (Pine) density (0.45 g/cm³)
/// and automatic `cam.verify` cell coarsening within the 1,500,000-cell budget.
#[test]
fn stress_large_softwood_blank_weighs_pine_and_coarsens_verify_grid() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 200, "width": 160, "height": 10, "body_name": "Lid"}));
    s.selection = vec![Sel::Body { name: "Lid".into() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "softwood", "stock": [222.25, 177.8, 12.0], "tools": standard_rack()}),
    );

    let props = run(&mut s, "component.properties", json!({}));
    assert_eq!(props["bodies"][0]["material"], "Softwood (Pine)", "{props}");
    assert_eq!(props["bodies"][0]["density_source"], "job", "{props}");
    let density = props["bodies"][0]["density_g_cm3"].as_f64().unwrap();
    assert!((density - 0.45).abs() < 1e-6, "sourced pine density: {density}");

    run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));
    let verify = run(&mut s, "cam.verify", json!({}));
    let cell = verify["checked"]["cell_mm"].as_f64().unwrap_or(0.0);
    assert!(cell > 0.10, "large blank auto-coarsened verify grid above 0.10 mm: {cell} in {verify}");
    assert_eq!(verify["verdict"], "OK", "large softwood blank verifies OK: {}", verify["findings"]);
}

/// Safety gate negative test: an intentional deep gouge into a raised boss MUST be caught by
/// `cam.verify` and MUST cause `cam.gcode.export` (force: false) to refuse writing G-code.
#[test]
fn stress_verify_gate_catches_intentional_gouge_and_refuses_export() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 8, "body_name": "Block"}));
    s.selection = vec![Sel::Body { name: "Block".into() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "tools": standard_rack()}));
    // Intentionally pocket 5 mm straight through the solid top face (centered in stock frame)!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "tool": 1, "depth": 5.0, "region": {"polygon": [[-10.0, -7.0], [10.0, -7.0], [10.0, 7.0], [-10.0, 7.0]]}}),
    );
    let verify = run(&mut s, "cam.verify", json!({}));
    assert_ne!(verify["verdict"], "OK", "intentional gouge must fail verify: {verify}");
    assert!(
        verify["checked"]["gouge_moves"].as_u64().unwrap_or(0) > 0,
        "gouge_moves must be > 0: {verify}"
    );

    let nc = scratch("gouge-refuse").join("must-not-exist.nc");
    let err = s
        .execute("cam.gcode.export", &json!({"path": nc.to_string_lossy(), "force": false}))
        .expect_err("cam.gcode.export must refuse to post a gouging program");
    assert!(!nc.exists(), "refused export must not write file (err={err})");
}
