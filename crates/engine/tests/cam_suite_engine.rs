//! Aggressive SolidCraft CAM Test Suite — Engine Planner, Sequencing, Flip, Deburr & Feeds.
//!
//! Batched into one integration test binary (`--test cam_suite_engine`) to keep `solidcraft-engine`
//! builds fast and infrequent. Covers planner-level rules in Categories H, L, and O.
//! Specification: `docs/cam/CAM-TEST-SUITE-SPEC.md`

use serde_json::{json, Value};
use solidcraft_engine::{Sel, Session};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn boxed_plate(w: f64, d: f64, h: f64) -> Session {
    let mut s = Session::default();
    run(
        &mut s,
        "solid.box",
        json!({"length": w, "width": d, "height": h, "body_name": "Plate"}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

fn plate_with_center_bore(w: f64, d: f64, h: f64, bore_dia: f64) -> Session {
    let mut s = boxed_plate(w, d, h);
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": bore_dia, "height": h + 6.0, "base": [w / 2.0, d / 2.0, -3.0], "body_name": "Bore"}),
    );
    run(
        &mut s,
        "solid.combine",
        json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

fn standard_rack() -> Value {
    json!([
        {"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "flute_length": 17.0, "overall_length": 45.0,
         "rpm": 12000.0, "feed": 800.0, "plunge": 200.0, "stepdown": 1.5, "stepover": 1.4},
        {"number": 2, "kind": "drill", "diameter": 3.175, "shank": 3.175, "flutes": 2, "flute_length": 16.0, "overall_length": 45.0,
         "rpm": 8000.0, "feed": 300.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
        {"number": 3, "diameter": 6.0, "shank": 6.0, "flutes": 3, "flute_length": 20.0, "overall_length": 50.0,
         "rpm": 12000.0, "feed": 1400.0, "plunge": 300.0, "stepdown": 2.0, "stepover": 2.4},
        {"number": 6, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0, "tip_diameter": 0.20,
         "flutes": 2, "flute_length": 12.0, "overall_length": 45.0,
         "rpm": 10000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
    ])
}

// ============================= Category H (Engine) =============================

#[test]
fn h06_engine_deburr_edges_smooth_not_jagged_grid() {
    // Austin Finding (a): cut rims extracted by `cam.edges` on a circular bore MUST be smooth exact
    // boundary loops (not coarse heightfield staircases with jagged length inflation).
    let mut s = plate_with_center_bore(50.0, 50.0, 8.0, 16.0);
    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061"}),
    );
    // Cut the Ø16 mm center bore with T1
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "bore-center", "op": "bore", "tool": 1, "depth": 8.0, "holes": [{"at": [0.0, 0.0], "diameter": 16.0}]}),
    );
    let edges_res = run(&mut s, "cam.edges", json!({}));
    let edges = edges_res["edges"].as_array().expect("edges array");
    assert!(!edges.is_empty(), "h06: expected at least one cut edge after boring Ø16 hole: {edges_res}");

    let bore_edge = edges
        .iter()
        .find(|e| e["created_by"] == "bore-center")
        .unwrap_or(&edges[0]);
    let exact = bore_edge["exact"].as_bool().unwrap_or(false);
    let len = bore_edge["length"].as_f64().unwrap_or(0.0);
    let expected_circ = std::f64::consts::PI * 16.0; // 50.265 mm
    assert!(
        exact,
        "h06 [Austin Finding a]: cam.edges returned heightfield staircase (exact=false) instead of exact rim for Ø16 bore: {bore_edge}"
    );
    assert!(
        (len - expected_circ).abs() / expected_circ <= 0.015,
        "h06 [Austin Finding a]: extracted rim length {len:.3} mm deviates >1.5% from exact Ø16 circumference {expected_circ:.3} mm (jagged staircase!)"
    );
}

#[test]
fn h07_engine_deburr_ordered_after_contour_same_setup() {
    // Austin Finding (d):
    // Setup has: (1) T6 countersink/chamfer on an inner hole, (2) T1 outer contour (release cut),
    // (3) T6 outer deburr on the outer contour rim.
    // `cam.order` MUST NOT pull T6 outer deburr ahead of T1 outer contour just to group T6 ops!
    let mut s = plate_with_center_bore(50.0, 40.0, 6.0, 10.0);
    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061"}),
    );
    // 1. Bore center hole with T1
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "op-bore", "op": "bore", "tool": 1, "depth": 6.0, "holes": [{"at": [0.0, 0.0], "diameter": 10.0}]}),
    );
    // 2. Deburr center bore with T6 (so T6 already appears earlier in the program!)
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "op-deburr-bore", "op": "deburr", "tool": 6, "width": 0.5}),
    );
    // 3. Cut outside contour with T1 (with tabs)
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "op-contour", "op": "contour", "tool": 1, "depth": 6.0, "side": "outside", "tabs": {"count": 4, "width": 5.0, "height": 1.5}}),
    );
    // 4. Deburr outside contour rim with T6 (MUST stay AFTER op-contour!)
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "op-deburr-outer", "op": "deburr", "tool": 6, "width": 0.5}),
    );

    // Run cam.order — grouping T6 ops together would wrongly pull op-deburr-outer ahead of op-contour!
    let ordered = run(&mut s, "cam.order", json!({"apply": true}));
    let after: Vec<String> = ordered["order"]["after"]
        .as_array()
        .expect("order.after")
        .iter()
        .map(|v| v.as_str().unwrap().to_string())
        .collect();
    let idx_contour = after.iter().position(|id| id == "op-contour").expect("op-contour present");
    let idx_deburr = after.iter().position(|id| id == "op-deburr-outer").expect("op-deburr-outer present");
    assert!(
        idx_deburr > idx_contour,
        "h07 [Austin Finding d]: cam.order placed outer deburr (`op-deburr-outer` @ {idx_deburr}) BEFORE \
         outer contour (`op-contour` @ {idx_contour})! Full order: {after:?}"
    );

    // Also prove cam.verify flags `deburr_no_edge` if someone manually moves op-deburr-outer before op-contour!
    run(
        &mut s,
        "cam.toolpath.move",
        json!({"id": "op-deburr-outer", "to": 1}),
    );
    let verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.2}));
    let has_no_edge = verify["findings"]
        .as_array()
        .map(|arr| arr.iter().any(|f| f["kind"] == "deburr_no_edge"))
        .unwrap_or(false);
    assert!(
        has_no_edge,
        "h07 [Austin Finding d]: cam.verify did NOT flag `deburr_no_edge` when outer deburr was moved before outer contour! findings={}",
        verify["findings"]
    );
}

#[test]
fn h08_engine_two_sided_thin_skin_setup_b_deburr_after_contour() {
    // Austin's two-sided board-bracket Setup B regression:
    // A 6.0 mm plate in 6.0 mm stock where Setup A cuts the outer contour to 5.95 mm (leaving a
    // 0.05 mm skin on the Setup B face), then Setup B (flipped) has:
    //   1. T1 center bore (thru)
    //   2. T6 bore deburr (so T6 already appears earlier in Setup B!)
    //   3. T1 outer contour (cuts through the 0.05 mm skin with 4 tabs — the release cut!)
    //   4. T6 outer deburr (`b-deburr-outer`)
    // `cam.order { setup: 1, apply: true }` MUST NEVER hoist `b-deburr-outer` ahead of
    // `b-contour-outer` to group it with the earlier T6 bore deburr!
    let mut s = plate_with_center_bore(50.0, 40.0, 6.0, 10.0);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face_allowance": 0.0,
            "stock": [66.0, 56.0, 6.0],
            "tools": standard_rack(),
            "material": "aluminum_6061",
            "placements": [{}, {"flip": true}]
        }),
    );
    // Setup 0 (Side A): outer contour down to 5.95 mm, leaving a 0.05 mm thin skin on Side B.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "a-contour-outer",
            "setup": 0,
            "op": "contour",
            "tool": 1,
            "depth": 5.95,
            "side": "outside",
            "region": {"loops": [1]}
        }),
    );
    // Setup 1 (Side B, flipped):
    // 1. Center bore with T1
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "b-bore-center",
            "setup": 1,
            "op": "bore",
            "tool": 1,
            "depth": 6.0,
            "holes": [{"at": [0.0, 0.0], "diameter": 10.0}]
        }),
    );
    // 2. Deburr center bore top rim with T6 (establishes an earlier T6 group in Setup B!)
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "b-deburr-center",
            "setup": 1,
            "op": "deburr",
            "tool": 6,
            "width": 0.5,
            "region": {"loops": [2]}
        }),
    );
    // 3. Outer contour with T1 + 4 tabs (cuts through the 0.05 mm skin — release cut!)
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "b-contour-outer",
            "setup": 1,
            "op": "contour",
            "tool": 1,
            "depth": 6.0,
            "side": "outside",
            "region": {"loops": [1]},
            "tabs": {"count": 4, "width": 5.0, "height": 1.5}
        }),
    );
    // 4. Outer deburr on top rim with T6 — MUST remain strictly AFTER `b-contour-outer`!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "b-deburr-outer",
            "setup": 1,
            "op": "deburr",
            "tool": 6,
            "width": 0.5,
            "region": {"loops": [1]}
        }),
    );

    let ordered = run(&mut s, "cam.order", json!({"setup": 1, "apply": true}));
    let after: Vec<String> = ordered["order"]["after"]
        .as_array()
        .expect("order.after")
        .iter()
        .map(|v| v.as_str().unwrap().to_string())
        .collect();
    let idx_contour = after
        .iter()
        .position(|id| id == "b-contour-outer")
        .expect("b-contour-outer present");
    let idx_deburr = after
        .iter()
        .position(|id| id == "b-deburr-outer")
        .expect("b-deburr-outer present");
    assert!(
        idx_deburr > idx_contour,
        "h08 [Austin thin-skin Setup B]: cam.order hoisted `b-deburr-outer` (@ {idx_deburr}) AHEAD of \
         `b-contour-outer` (@ {idx_contour})! Full Setup B order: {after:?}"
    );

    let verify = run(&mut s, "cam.verify", json!({"setup": 1, "cell_mm": 0.25}));
    let no_edge = verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "deburr_no_edge").count())
        .unwrap_or(0);
    let gouges = verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "gouge" && f["severity"] == "failure").count())
        .unwrap_or(0);
    assert_eq!(
        no_edge, 0,
        "h08: Setup B had {no_edge} `deburr_no_edge` failure(s) after ordering: {}",
        verify["findings"]
    );
    assert_eq!(
        gouges, 0,
        "h08: Setup B had {gouges} `gouge` failure(s) after flank-offset deburr: {}",
        verify["findings"]
    );

    // Also prove moving `b-deburr-outer` ahead of `b-contour-outer` triggers `deburr_no_edge`
    // across the uncut 0.05 mm skin!
    run(
        &mut s,
        "cam.toolpath.move",
        json!({"id": "b-deburr-outer", "to": 2}),
    );
    let verify_bad = run(&mut s, "cam.verify", json!({"setup": 1, "cell_mm": 0.25}));
    let bad_no_edge = verify_bad["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "deburr_no_edge").count())
        .unwrap_or(0);
    assert!(
        bad_no_edge >= 1,
        "h08: cam.verify failed to catch `b-deburr-outer` running before `b-contour-outer` across 0.05 mm skin! findings={}",
        verify_bad["findings"]
    );
}

#[test]
fn h09_engine_deburr_follows_t1_concave_fillet_rim() {
    // Austin Finding (b) end-to-end through the engine planner + G-code export + cam.verify:
    // A cross-shaped bracket (50 x 40 x 6 mm plate with 4 corner cutouts -> 4 sharp 90° concave
    // outside corners at stock (±8, ±8)) is profiled with T1 (Ø3.175, R1.5875) leaving R1.5875
    // concave fillets centered at (±9.5875, ±9.5875). A subsequent T6 loop-1 deburr MUST inherit
    // `prior_cutter_radius = Some(1.5875)` from `a-contour`, curve around the R1.5875 as-cut rim
    // without grooving into T1's uncut corner fillet, cut at full flank-engagement depth, and pass
    // `cam.verify` with zero gouges and zero `deburr_no_edge` failures.
    let mut s = boxed_plate(50.0, 40.0, 6.0);
    for (i, (cx, cy)) in [(-1.0, -1.0), (33.0, -1.0), (-1.0, 28.0), (33.0, 28.0)].iter().enumerate() {
        let name = format!("Notch{i}");
        run(
            &mut s,
            "solid.box",
            json!({"length": 18.0, "width": 13.0, "height": 10.0, "corner": [cx, cy, -2.0], "body_name": name}),
        );
        run(
            &mut s,
            "solid.combine",
            json!({"target": "Plate", "tools": [name], "operation": "cut"}),
        );
    }
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];

    run(
        &mut s,
        "cam.job.create",
        json!({
            "face_allowance": 0.0,
            "stock": [64.0, 54.0, 6.0],
            "tools": standard_rack(),
            "material": "aluminum_6061"
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "a-contour",
            "op": "contour",
            "tool": 1,
            "depth": 6.0,
            "side": "outside",
            "region": {"loops": [1]}
        }),
    );
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "a-deburr",
            "op": "deburr",
            "tool": 6,
            "width": 0.50,
            "region": {"loops": [1]}
        }),
    );
    let ops = view["job"]["operations"].as_array().expect("ops");
    let deburr = ops.iter().find(|o| o["id"] == "a-deburr").expect("a-deburr");
    let min_z = deburr["min_z"].as_f64().expect("min_z");
    assert!(
        min_z <= -0.35,
        "h09 [Austin Finding c]: T6 deburr min_z={min_z:.3} must engage angled flank (<= -0.35 mm), not dead-tip -0.05: {deburr}"
    );

    let zero = view["job"]["origin"]["zero"].as_array().expect("origin.zero");
    let zx = zero[0].as_f64().expect("zero x");
    let zy = zero[1].as_f64().expect("zero y");

    let nc_path = std::env::temp_dir().join("solidcraft_h09_concave_fillet.nc");
    run(
        &mut s,
        "cam.gcode.export",
        json!({"path": nc_path.to_string_lossy(), "force": true}),
    );
    let gcode = std::fs::read_to_string(&nc_path).expect("exported h09 gcode");
    let _ = std::fs::remove_file(&nc_path);

    let mut in_deburr = false;
    let (mut cur_x, mut cur_y, mut cur_z) = (0.0_f64, 0.0_f64, 10.0_f64);
    let mut visited_quadrants = [false; 4];
    let t1_r = 3.175 / 2.0;

    for raw in gcode.lines() {
        let line = raw.trim();
        if line.contains("a-deburr") && (line.contains("resume") || line.contains("op:")) {
            in_deburr = true;
            continue;
        }
        if !in_deburr || line.starts_with('(') {
            continue;
        }
        let code = line.split('(').next().unwrap_or("").trim();
        let mut motion = "";
        for tok in code.split_whitespace() {
            if matches!(tok, "G0" | "G1" | "G2" | "G3") {
                motion = tok;
            } else if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = v;
            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                cur_y = v;
            } else if let Some(v) = tok.strip_prefix('Z').and_then(|s| s.parse::<f64>().ok()) {
                cur_z = v;
            }
        }
        if matches!(motion, "G1" | "G2" | "G3") && cur_z < -0.05 {
            let sx = cur_x + zx;
            let sy = cur_y + zy;
            let corners = [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)];
            for (qi, (qx, qy)) in corners.iter().enumerate() {
                let vx = 8.0 * qx;
                let vy = 8.0 * qy;
                if (sx - vx).abs() < 3.0 && (sy - vy).abs() < 3.0 {
                    visited_quadrants[qi] = true;
                    let d_vertex = (sx - vx).hypot(sy - vy);
                    let cx = (8.0 + t1_r) * qx;
                    let cy = (8.0 + t1_r) * qy;
                    let d_fillet_center = (sx - cx).hypot(sy - cy);
                    assert!(
                        d_vertex >= 0.85,
                        "h09 [Austin Finding b]: T6 centerline at ({sx:.3},{sy:.3}) came within {d_vertex:.3} mm of sharp CAD vertex ({vx},{vy}), grooving T1's R{t1_r:.4} fillet!"
                    );
                    if (sx - vx) * qx > 0.0 && (sy - vy) * qy > 0.0 && (sx - vx).abs() < t1_r && (sy - vy).abs() < t1_r {
                        assert!(
                            d_fillet_center <= t1_r - 0.15,
                            "h09 [Austin Finding b]: T6 centerline ({sx:.3},{sy:.3}) strayed into uncut T1 corner fillet (d_to_T1_center={d_fillet_center:.3} > {:.3})!",
                            t1_r - 0.15
                        );
                    }
                }
            }
        }
    }
    assert!(
        visited_quadrants.iter().all(|&v| v),
        "h09: expected T6 deburr to visit all 4 concave corner quadrants, visited={visited_quadrants:?}"
    );

    let verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.15}));
    let gouges = verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "gouge" && f["severity"] == "failure").count())
        .unwrap_or(0);
    let no_edge = verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "deburr_no_edge").count())
        .unwrap_or(0);
    assert_eq!(gouges, 0, "h09: cam.verify reported {gouges} gouge failure(s): {}", verify["findings"]);
    assert_eq!(no_edge, 0, "h09: cam.verify reported {no_edge} deburr_no_edge failure(s): {}", verify["findings"]);
}

#[test]
fn h10_engine_bore_deburr_posted_inside_bore_and_tabbed_rim_coverage() {
    // Round 2 end-to-end regression for Findings 1, 3, 6, 8:
    // A 50x34x1.8 mm aluminum plate with a Ø2.20 mm bore (bored by Ø1.60 mm T2) and a tabbed
    // outside contour (4 tabs of 6.0 mm x 1.5 mm, top_z = -0.30 mm) cut by Ø3.175 T1, then
    // deburred by Ø3.175 90° flat-tipped T6 (tip_diameter = 0.20 mm, width = 0.25 mm).
    // Verifies on ACTUAL POSTED Carvera G-code:
    //   1. Bore deburr XY radius stays strictly INSIDE the Ø2.20 mm bore (r < 1.10 - 0.10 = 1.00 mm),
    //      NEVER offset outward into solid aluminum (Finding 1).
    //   2. Tabbed outer rim deburr covers >= 90% of the rim outside the 4 physical 6 mm tabs (Finding 3).
    //   3. `cam.verify` reports 0 gouges, 0 tab collisions, 0 `deburr_no_edge`, 0 `edge_left`.
    //   4. `cam.job` exposes truthful `effective_feed` matching the posted G-code `F` rate (Finding 8).
    let mut s = boxed_plate(50.0, 34.0, 1.8);
    run(
        &mut s,
        "solid.hole",
        json!({"position": [25.0, 17.0, 1.8], "direction": [0.0, 0.0, -1.0], "diameter": 2.20, "to": [25.0, 17.0, -1.0]}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face_allowance": 0.0,
            "material": "aluminum_6061",
            "tools": [
                {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 12.0, "overall_length": 38.0,
                 "flutes": 1, "rpm": 12000.0, "feed": 700.0, "plunge": 180.0, "stepdown": 0.6, "stepover": 1.2},
                {"number": 2, "diameter": 1.60, "shank": 3.175, "flute_length": 10.0, "overall_length": 38.0,
                 "flutes": 2, "rpm": 14000.0, "feed": 500.0, "plunge": 150.0, "stepdown": 0.6, "stepover": 0.6},
                {"number": 6, "kind": "chamfer", "diameter": 3.175, "shank": 3.175, "tip_angle": 90.0,
                 "tip_diameter": 0.20, "flute_length": 12.0, "overall_length": 38.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
            ]
        }),
    );

    run(&mut s, "cam.toolpath.add", json!({"id": "bore-wing", "op": "bore", "tool": 2, "depth": 1.8}));
    let after_contour = run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "contour-outer",
            "op": "contour",
            "tool": 1,
            "depth": 1.8,
            "side": "outside",
            "tabs": {"count": 4, "width": 6.0, "height": 1.5}
        }),
    );
    // Finding 8: cam.job reports nominal `cut.feed = 700` AND truthful `effective_feed = 490`!
    let contour_view = after_contour["job"]["operations"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["id"] == "contour-outer")
        .expect("contour view");
    assert!(
        (contour_view["cut"]["feed"].as_f64().unwrap() - 700.0).abs() < 1e-6,
        "h10: expected nominal cut.feed=700, got {}",
        contour_view["cut"]["feed"]
    );
    assert!(
        (contour_view["effective_feed"].as_f64().unwrap() - 490.0).abs() < 1e-6,
        "h10 [Finding 8]: expected effective_feed=490 for full-width aluminum contour, got {}",
        contour_view["effective_feed"]
    );

    run(&mut s, "cam.toolpath.add", json!({"id": "deburr-bore", "op": "deburr", "tool": 6, "width": 0.25, "region": {"loops": [2]}}));
    run(&mut s, "cam.toolpath.add", json!({"id": "deburr-outer", "op": "deburr", "tool": 6, "width": 0.25, "region": {"loops": [1]}}));

    let verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.15}));
    let failures: Vec<&Value> = verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["severity"] == "failure").collect())
        .unwrap_or_default();
    assert!(
        failures.is_empty(),
        "h10: expected zero cam.verify failures, got: {failures:?}"
    );

    let out_dir = std::env::temp_dir().join(format!("solidcraft-h10-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&out_dir);
    let nc_path = out_dir.join("h10.nc");
    run(&mut s, "cam.gcode.export", json!({"path": nc_path.to_string_lossy(), "force": true}));
    let gcode = std::fs::read_to_string(&nc_path).expect("h10 gcode");

    // Read actual `origin.zero` from cam.job (`work = stock - zero` => `stock = work + zero`)
    let zero = after_contour["job"]["origin"]["zero"].as_array().expect("origin.zero");
    let zx = zero[0].as_f64().expect("zero x");
    let zy = zero[1].as_f64().expect("zero y");
    let mut cur_op = String::new();
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 25.0_f64;
    let mut cur_f = 0.0_f64;
    let mut bore_deburr_max_r = 0.0_f64;
    let mut bore_deburr_pts = 0usize;
    let mut outer_segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
    let mut contour_posted_f = 0.0_f64;

    for raw in gcode.lines() {
        let t = raw.trim();
        if let Some(rest) = t.strip_prefix("( resume ") {
            if let Some(id) = rest.split_whitespace().next() {
                cur_op = id.to_string();
                cur_f = 0.0;
            }
            continue;
        }
        if t.is_empty() || t.starts_with('(') || t.starts_with(';') {
            continue;
        }
        let prev = [cur_x + zx, cur_y + zy];
        let prev_z = cur_z;
        let mut motion = "";
        for tok in t.split_whitespace() {
            if matches!(tok, "G0" | "G1" | "G2" | "G3") {
                motion = tok;
            } else if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = v;
            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                cur_y = v;
            } else if let Some(v) = tok.strip_prefix('Z').and_then(|s| s.parse::<f64>().ok()) {
                cur_z = v;
            } else if let Some(v) = tok.strip_prefix('F').and_then(|s| s.parse::<f64>().ok()) {
                cur_f = v;
            }
        }
        if cur_op == "contour-outer" && motion == "G1" && (cur_z - prev_z).abs() < 1e-3 && cur_z < -0.1 && cur_f > 0.0 {
            contour_posted_f = cur_f;
        }
        if matches!(motion, "G1" | "G2" | "G3") && cur_z < -0.10 {
            let cur = [cur_x + zx, cur_y + zy];
            if cur_op == "deburr-bore" {
                bore_deburr_max_r = bore_deburr_max_r.max(cur[0].hypot(cur[1]));
                bore_deburr_pts += 1;
            } else if cur_op == "deburr-outer" && (cur_z - prev_z).abs() < 0.02 {
                outer_segs.push((prev, cur));
            }
        }
    }

    assert!(
        (contour_posted_f - 490.0).abs() < 1.0,
        "h10 [Finding 8]: posted contour feed F{contour_posted_f} must match cam.job effective_feed 490"
    );
    assert!(
        bore_deburr_pts >= 4 && bore_deburr_max_r < 1.10 - 0.10,
        "h10 [Finding 1]: posted bore deburr max XY radius {bore_deburr_max_r:.4} mm (pts={bore_deburr_pts}) MUST be < 1.00 mm (strictly inside Ø2.20 mm bore)!"
    );

    // Compute covered fraction of the 50x34 mm outer perimeter outside the 4 physical 6 mm tabs:
    // Perimeter = 168 mm; 4 tabs x 6 mm = 24 mm -> non-tab rim = 144 mm.
    let mut covered_mm = 0.0_f64;
    for (a, b) in &outer_segs {
        covered_mm += (b[0] - a[0]).hypot(b[1] - a[1]);
    }
    let coverage = covered_mm / (168.0 - 24.0);
    assert!(
        coverage >= 0.90,
        "h10 [Finding 3]: posted tabbed outer rim deburr length {covered_mm:.1} mm covered only {:.1}% of 144 mm non-tab rim (expected >= 90%)!",
        coverage * 100.0
    );
}

// ============================= Category L (Engine) =============================

#[test]
fn l01_engine_multi_tool_grouping_saves_changes() {
    let mut s = boxed_plate(60.0, 44.0, 10.0);
    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061"}),
    );
    // Interleaved non-overlapping ops: T1, T2, T1, T2 -> 3 changes before, 1 change after!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "b1", "op": "bore", "tool": 1, "depth": 5.0, "holes": [{"at": [-18.0, -10.0], "diameter": 8.0}]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "d1", "op": "drill", "tool": 2, "depth": 6.0, "holes": [{"at": [18.0, -10.0], "diameter": 3.175}]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "b2", "op": "bore", "tool": 1, "depth": 5.0, "holes": [{"at": [-18.0, 10.0], "diameter": 8.0}]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "d2", "op": "drill", "tool": 2, "depth": 6.0, "holes": [{"at": [18.0, 10.0], "diameter": 3.175}]}),
    );

    let res = run(&mut s, "cam.order", json!({"apply": true}));
    let cb = res["order"]["changes_before"].as_u64().unwrap();
    let ca = res["order"]["changes_after"].as_u64().unwrap();
    assert_eq!(cb, 3, "l01: expected 3 tool changes before grouping, got {cb}");
    assert_eq!(ca, 1, "l01: expected 1 tool change after grouping, got {ca}");
    assert_eq!(res["order"]["moved"], true, "l01: expected moved=true");
}

#[test]
fn l02_engine_order_refuses_unsafe_opener_swap() {
    let mut s = boxed_plate(60.0, 44.0, 10.0);
    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061"}),
    );
    // T1 cuts bore elsewhere, T3 opens wide -4 mm bore at center, T1 cuts deeper -8 mm bore inside T3's -4 mm floor.
    // Naive grouping by tool (T1, T1, T3) would bury the deeper T1 op in 4 mm of unremoved solid!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "t1-side", "op": "bore", "tool": 1, "depth": 4.0, "holes": [{"at": [-20.0, 0.0], "diameter": 8.0}]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "t3-opener", "op": "bore", "tool": 3, "depth": 4.0, "holes": [{"at": [5.0, 0.0], "diameter": 16.0}]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "t1-deep", "op": "bore", "tool": 1, "depth": 8.0, "holes": [{"at": [5.0, 0.0], "diameter": 8.0}]}),
    );

    let res = run(&mut s, "cam.order", json!({"apply": true}));
    let after: Vec<String> = res["order"]["after"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap().to_string())
        .collect();
    let i_open = after.iter().position(|x| x == "t3-opener").unwrap();
    let i_deep = after.iter().position(|x| x == "t1-deep").unwrap();
    assert!(
        i_open < i_deep,
        "l02: cam.order unsafely moved `t1-deep` ahead of its opener `t3-opener`! order={after:?}, res={res}"
    );
}

#[test]
fn l03_engine_parting_contour_stays_last() {
    let mut s = boxed_plate(50.0, 40.0, 6.0);
    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061"}),
    );
    // T1 bore, T1 parting outside contour (with tabs), T2 drill.
    // Even though T1 appears first, the parting contour MUST run LAST (after T2 drill)!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "t1-bore", "op": "bore", "tool": 1, "depth": 4.0, "holes": [{"at": [-10.0, 0.0], "diameter": 8.0}]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "t1-parting", "op": "contour", "tool": 1, "depth": 6.0, "side": "outside", "tabs": {"count": 4, "width": 5.0, "height": 1.5}}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "t2-drill", "op": "drill", "tool": 2, "depth": 6.0, "holes": [{"at": [10.0, 0.0], "diameter": 3.175}]}),
    );

    let res = run(&mut s, "cam.order", json!({"apply": true}));
    let after: Vec<String> = res["order"]["after"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap().to_string())
        .collect();
    assert_eq!(
        after.last().map(String::as_str),
        Some("t1-parting"),
        "l03: parting contour `t1-parting` was NOT placed last in setup! order={after:?}"
    );
}

#[test]
fn l04_engine_two_sided_flip_frame_consistency() {
    // 50x40x8 plate with an off-center pocket on top (+Y side) and an off-center pocket on bottom (-Y side).
    let mut s = boxed_plate(50.0, 40.0, 8.0);
    // Top pocket at corner [15, 22, 4] (14x10x4 deep from z=8 down to z=4)
    run(
        &mut s,
        "solid.box",
        json!({"length": 14.0, "width": 10.0, "height": 5.0, "corner": [15.0, 22.0, 4.0], "body_name": "TopP"}),
    );
    run(
        &mut s,
        "solid.combine",
        json!({"target": "Plate", "tools": ["TopP"], "operation": "cut"}),
    );
    // Bottom pocket at corner [15, 8, -1] (14x10x4 deep from z=0 up to z=4)
    run(
        &mut s,
        "solid.box",
        json!({"length": 14.0, "width": 10.0, "height": 5.0, "corner": [15.0, 8.0, -1.0], "body_name": "BotP"}),
    );
    run(
        &mut s,
        "solid.combine",
        json!({"target": "Plate", "tools": ["BotP"], "operation": "cut"}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];

    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061", "placements": [{}, {"flip": true}]}),
    );
    let flip = run(&mut s, "cam.flip.plan", json!({}));
    assert!(
        flip["setups"].as_array().is_some_and(|a| a.len() == 2),
        "l04: cam.flip.plan did not produce 2 setups: {flip}"
    );

    // Plan and accept Setup 0, then Setup 1, and verify frame consistency!
    let plan_a = run(&mut s, "cam.plan", json!({"setup": 0, "auto_load": false}));
    assert!(
        plan_a["ops"].as_array().is_some_and(|a| !a.is_empty()),
        "l04: Setup A produced no ops: {plan_a}"
    );
    run(&mut s, "cam.plan.accept", json!({}));

    let plan_b = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    assert!(
        plan_b["ops"].as_array().is_some_and(|a| !a.is_empty()),
        "l04: Setup B produced no ops: {plan_b}"
    );
    run(&mut s, "cam.plan.accept", json!({}));

    let ver_a = run(&mut s, "cam.verify", json!({"setup": 0, "cell_mm": 0.3}));
    let ver_b = run(&mut s, "cam.verify", json!({"setup": 1, "cell_mm": 0.3}));
    let gouges_a = ver_a["findings"]
        .as_array()
        .map(|f| f.iter().filter(|x| x["kind"] == "gouge" && x["severity"] == "failure").count())
        .unwrap_or(0);
    let gouges_b = ver_b["findings"]
        .as_array()
        .map(|f| f.iter().filter(|x| x["kind"] == "gouge" && x["severity"] == "failure").count())
        .unwrap_or(0);
    assert_eq!(gouges_a, 0, "l04: Setup A had {gouges_a} gouge failure(s): {ver_a}");
    assert_eq!(gouges_b, 0, "l04: Setup B had {gouges_b} gouge failure(s) (frame flip mismatch!): {ver_b}");
}

#[test]
fn l06_engine_pinned_order_respected() {
    let mut s = boxed_plate(60.0, 44.0, 10.0);
    run(
        &mut s,
        "cam.job.create",
        json!({"face_allowance": 0.0, "tools": standard_rack(), "material": "aluminum_6061"}),
    );
    run(&mut s, "cam.toolpath.add", json!({"id": "b1", "op": "bore", "tool": 1, "depth": 5.0, "holes": [{"at": [-18.0, 0.0], "diameter": 8.0}]}));
    run(&mut s, "cam.toolpath.add", json!({"id": "d1", "op": "drill", "tool": 2, "depth": 6.0, "holes": [{"at": [0.0, 0.0], "diameter": 3.175}]}));
    run(&mut s, "cam.toolpath.add", json!({"id": "b2", "op": "bore", "tool": 1, "depth": 5.0, "holes": [{"at": [18.0, 0.0], "diameter": 8.0}]}));

    // Operator pins order via cam.toolpath.move (move b2 from index 2 -> 0)
    run(&mut s, "cam.toolpath.move", json!({"id": "b2", "to": 0}));
    let res = run(&mut s, "cam.order", json!({"apply": true}));
    assert_eq!(res["order"]["pinned"], true, "l06: expected order_pinned=true");
    assert_eq!(res["order"]["moved"], false, "l06: cam.order rearranged an operator-pinned order without force:true!");
}

// ============================= Category O (Engine) =============================

#[test]
fn o06b_engine_feed_set_per_pass_from_engagement() {
    // Austin Rule O: feed set per pass from engagement (chip load) — full-width slotting contour
    // MUST cut slower than a partial-width pocket/adaptive pass with the SAME cutter in aluminum 6061!
    let mut s = boxed_plate(60.0, 44.0, 8.0);
    run(
        &mut s,
        "solid.box",
        json!({"length": 24.0, "width": 18.0, "height": 5.0, "corner": [18.0, 13.0, 4.0], "body_name": "P"}),
    );
    run(
        &mut s,
        "solid.combine",
        json!({"target": "Plate", "tools": ["P"], "operation": "cut"}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];

    run(
        &mut s,
        "cam.job.create",
        json!({
            "face_allowance": 0.0,
            "material": "aluminum_6061",
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}]
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let ops = plan["ops"].as_array().expect("plan ops");
    let pocket_feed = ops
        .iter()
        .find(|o| o["kind"] == "pocket" || o["kind"] == "adaptive")
        .and_then(|o| o["feed"].as_f64());
    let contour_feed = ops
        .iter()
        .find(|o| o["kind"] == "contour")
        .and_then(|o| o["feed"].as_f64());

    let (pf, cf) = match (pocket_feed, contour_feed) {
        (Some(p), Some(c)) => (p, c),
        _ => panic!("o06b: plan missing pocket or contour op feed: {plan}"),
    };
    assert!(
        cf <= 0.75 * pf,
        "o06b [Austin Rule O]: full-width contour feed ({cf:.1} mm/min) is NOT slowed vs partial-width \
         pocket/adaptive feed ({pf:.1} mm/min) for the same T1 cutter in aluminum_6061!"
    );
}

#[test]
fn o07_engine_t1_long_single_flute_feeds_moderate_below_t4() {
    // Austin Rule O: T1 (long 1/8" single-flute O-flute) feeds moderate (ring ~F750-850),
    // strictly well below stiffer T4 (6 mm metal cutter)!
    let mut s = boxed_plate(80.0, 60.0, 8.0);
    // One narrow pocket requiring T1 (4.5 mm wide) and one wide pocket where T4 (Ø6) fits
    run(
        &mut s,
        "solid.box",
        json!({"length": 20.0, "width": 4.5, "height": 5.0, "corner": [10.0, 10.0, 4.0], "body_name": "Narrow"}),
    );
    run(
        &mut s,
        "solid.combine",
        json!({"target": "Plate", "tools": ["Narrow"], "operation": "cut"}),
    );
    run(
        &mut s,
        "solid.box",
        json!({"length": 30.0, "width": 25.0, "height": 5.0, "corner": [40.0, 20.0, 4.0], "body_name": "Wide"}),
    );
    run(
        &mut s,
        "solid.combine",
        json!({"target": "Plate", "tools": ["Wide"], "operation": "cut"}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];

    run(
        &mut s,
        "cam.job.create",
        json!({
            "face_allowance": 0.0,
            "material": "aluminum_6061",
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-3-175-25mm"},
                {"number": 4, "library": "o-flute-bits/spiral-o-metal-6-17mm-dlc"}
            ]
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let ops = plan["ops"].as_array().expect("plan ops");
    let t1_feeds: Vec<f64> = ops
        .iter()
        .filter(|o| o["tool"] == 1)
        .filter_map(|o| o["feed"].as_f64())
        .collect();
    let t4_feeds: Vec<f64> = ops
        .iter()
        .filter(|o| o["tool"] == 4)
        .filter_map(|o| o["feed"].as_f64())
        .collect();
    assert!(!t1_feeds.is_empty(), "o07: no T1 ops planned: {plan}");
    assert!(!t4_feeds.is_empty(), "o07: no T4 ops planned: {plan}");

    let t1_max = t1_feeds.iter().copied().fold(0.0_f64, f64::max);
    let t4_min = t4_feeds.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        (600.0..=950.0).contains(&t1_max),
        "o07 [Austin Rule O]: long 1/8\" single-flute T1 feed {t1_max:.1} mm/min outside moderate band 600..950 mm/min (Austin target ~F750-850)! T1={t1_feeds:?}, T4={t4_feeds:?}"
    );
    assert!(
        t1_max < t4_min,
        "o07 [Austin Rule O]: long single-flute T1 feed ({t1_max:.1} mm/min) is NOT strictly below stiffer T4 feed ({t4_min:.1} mm/min)!"
    );
}

#[test]
fn o09b_engine_bolt_clamp_keepout_and_limits() {
    // Declare a real M5 clamp bolt fixture standing 10 mm tall at (20, 0) on the stock.
    // Adding a cut/move that runs through the clamp MUST be caught as a `fixture` failure by `cam.verify`!
    let mut s = boxed_plate(80.0, 60.0, 10.0);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face_allowance": 0.0,
            "tools": standard_rack(),
            "material": "aluminum_6061",
            "fixtures": [{
                "name": "M5-bolt-clamp",
                "kind": "cylinder",
                "centre": [20.0, 0.0],
                "diameter": 10.0,
                "z": [0.0, 10.0],
                "margin": 1.0
            }]
        }),
    );
    // Deliberately bore a hole right beside/overlapping the clamp bolt!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "hit-clamp", "op": "bore", "tool": 1, "depth": 5.0, "holes": [{"at": [20.0, 0.0], "diameter": 8.0}]}),
    );
    let verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.3}));
    let caught = verify["findings"]
        .as_array()
        .map(|f| f.iter().any(|x| x["kind"] == "fixture" && x["severity"] == "failure"))
        .unwrap_or(false);
    assert!(
        caught,
        "o09b: cam.verify failed to catch collision with declared M5 bolt clamp fixture! findings={}",
        verify["findings"]
    );
}

/// Audit raw exported G-code for ANY pure vertical `-Z` move into stock (`z_end < -1e-4`,
/// `dxy <= 1e-4`, `dz < -1e-4`) whose active feed exceeds that op's allowed `plunge_feed`.
/// Returns `(op_id, line_no, z_from, z_to, feed, limit)` violations.
fn audit_gcode_solid_plunges(
    gcode: &str,
    plunge_limits: &std::collections::HashMap<String, f64>,
) -> Vec<(String, usize, f64, f64, f64, f64)> {
    let mut cur_op = String::new();
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 25.0_f64;
    let mut cur_f = 0.0_f64;
    let mut violations = Vec::new();
    for (idx, raw) in gcode.lines().enumerate() {
        let t = raw.trim();
        if let Some(rest) = t.strip_prefix("( resume ") {
            if let Some(id) = rest.split_whitespace().next() {
                cur_op = id.to_string();
                cur_f = 0.0;
            }
            continue;
        }
        if t.is_empty() || t.starts_with('(') || t.starts_with(';') {
            continue;
        }
        let (px, py, pz) = (cur_x, cur_y, cur_z);
        let mut motion = "";
        for tok in t.split_whitespace() {
            if matches!(tok, "G0" | "G1" | "G2" | "G3") {
                motion = tok;
            } else if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = v;
            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                cur_y = v;
            } else if let Some(v) = tok.strip_prefix('Z').and_then(|s| s.parse::<f64>().ok()) {
                cur_z = v;
            } else if let Some(v) = tok.strip_prefix('F').and_then(|s| s.parse::<f64>().ok()) {
                cur_f = v;
            }
        }
        if motion == "G1" {
            let dxy = (cur_x - px).hypot(cur_y - py);
            let dz = cur_z - pz;
            if dxy <= 1e-4 && dz < -1e-4 && cur_z < -1e-4 {
                if let Some(&limit) = plunge_limits.get(&cur_op) {
                    if cur_f > limit + 0.5 {
                        violations.push((cur_op.clone(), idx + 1, pz, cur_z, cur_f, limit));
                    }
                }
            }
        }
    }
    violations
}

#[test]
fn o12_engine_plunge_feed_safety_and_pinned_feeds() {
    use std::collections::HashMap;
    let tmp = std::env::temp_dir().join(format!("solidcraft-o12-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&tmp);

    // -------------------------------------------------------------------------
    // PART 1: G-code plunge-feed safety across short-loop engrave, EntryMode::Plunge
    //         contour, keepout-split face, and a bracket-like multi-op job!
    // -------------------------------------------------------------------------
    {
        let mut s = plate_with_center_bore(40.0, 30.0, 3.0, 2.20);
        run(
            &mut s,
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "aluminum_6061",
                "tools": [
                    {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 12.0, "overall_length": 38.0,
                     "flutes": 1, "rpm": 12000.0, "feed": 770.0, "plunge": 200.0, "stepdown": 1.0, "stepover": 1.2},
                    {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 10.0, "overall_length": 38.0,
                     "flutes": 2, "rpm": 14000.0, "feed": 540.0, "plunge": 180.0, "stepdown": 0.6, "stepover": 0.6},
                    {"number": 4, "diameter": 6.0, "shank": 6.0, "flute_length": 16.0, "overall_length": 50.0,
                     "flutes": 1, "rpm": 12000.0, "feed": 1290.0, "plunge": 200.0, "stepdown": 1.0, "stepover": 2.4},
                    {"number": 5, "kind": "engraving", "diameter": 3.175, "shank": 3.175, "tip_angle": 30.0,
                     "tip_diameter": 0.10, "flute_length": 12.0, "overall_length": 38.0,
                     "rpm": 12000.0, "feed": 784.0, "plunge": 147.0, "stepdown": 0.1, "stepover": 0.2},
                    {"number": 6, "kind": "chamfer", "diameter": 3.175, "shank": 3.175, "tip_angle": 90.0,
                     "tip_diameter": 0.10, "flute_length": 12.0, "overall_length": 38.0,
                     "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
                ]
            }),
        );
        // (a) Short-loop engrave (0.6x0.6 mm tiny glyph, shorter than ramp_len at 5 deg!)
        run(
            &mut s,
            "cam.toolpath.add",
            json!({
                "id": "tiny-engrave",
                "op": "engrave",
                "tool": 5,
                "depth": 0.08,
                "region": {"polygon": [[-10.0, -5.0], [-9.4, -5.0], [-9.4, -4.4], [-10.0, -4.4]]}
            }),
        );
        // (b) Explicit EntryMode::Plunge contour (0 -> -1 -> -2 -> -3 mm)
        run(
            &mut s,
            "cam.toolpath.add",
            json!({
                "id": "plunge-contour",
                "op": "contour",
                "tool": 1,
                "depth": 3.0,
                "side": "outside",
                "entry": "plunge",
                "tabs": {"count": 4, "width": 5.0, "height": 1.5}
            }),
        );
        // (c) Small bore + deburr (bracket-like)
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "small-bore", "op": "bore", "tool": 2, "depth": 3.0, "holes": [{"at": [0.0, 0.0], "diameter": 2.20}]}),
        );
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "deburr-outer", "op": "deburr", "tool": 6, "width": 0.20, "region": {"loops": [1]}}),
        );

        let nc1 = tmp.join("o12-bracket-plunge.nc");
        run(&mut s, "cam.gcode.export", json!({"path": nc1.to_string_lossy(), "force": true}));
        let g1 = std::fs::read_to_string(&nc1).expect("o12 g1");
        let limits1 = HashMap::from([
            ("tiny-engrave".to_string(), 147.0),
            ("plunge-contour".to_string(), 200.0),
            ("small-bore".to_string(), 180.0),
            ("deburr-outer".to_string(), 150.0),
        ]);
        let bad1 = audit_gcode_solid_plunges(&g1, &limits1);
        assert!(
            bad1.is_empty(),
            "o12 [Round 3 Finding 1]: solid vertical plunges exceeded plunge feed: {bad1:?}"
        );
        assert!(
            g1.contains("F200"),
            "o12: plunge-contour must actually emit plunge rate F200 in G-code!"
        );
        // Also verify small-bore did NOT boost above 540 mm/min!
        assert!(
            !g1.contains("F729"),
            "o12 [Round 3 Finding 3]: small Ø2.20 bore with Ø2.00 tool must not boost feed above F540!"
        );
    }

    // (d) Keepout-split face on 60x50 aluminum block with central clamp keepout!
    {
        let mut s = boxed_plate(60.0, 50.0, 10.0);
        run(
            &mut s,
            "cam.job.create",
            json!({
                "face_allowance": 1.0,
                "material": "aluminum_6061",
                "safe_z": 5.0,
                "tools": [
                    {"number": 4, "diameter": 6.0, "shank": 6.0, "flute_length": 16.0, "overall_length": 50.0,
                     "flutes": 1, "rpm": 12000.0, "feed": 1290.0, "plunge": 200.0, "stepdown": 1.0, "stepover": 2.4}
                ],
                "fixtures": [{
                    "name": "center-clamp",
                    "kind": "box",
                    "min": [-5.0, -5.0, -1.0],
                    "max": [5.0, 5.0, 8.0],
                    "margin": 1.0
                }]
            }),
        );
        run(&mut s, "cam.toolpath.add", json!({"id": "face-keepout", "op": "face", "tool": 4, "depth": 1.0}));
        let nc_face = tmp.join("o12-face-keepout.nc");
        run(&mut s, "cam.gcode.export", json!({"path": nc_face.to_string_lossy(), "force": true}));
        let gf = std::fs::read_to_string(&nc_face).expect("o12 face gcode");
        let limits_f = HashMap::from([("face-keepout".to_string(), 200.0)]);
        let bad_f = audit_gcode_solid_plunges(&gf, &limits_f);
        assert!(
            bad_f.is_empty(),
            "o12 [Round 3 Finding 1]: keepout-split face plunged into solid stock faster than F200: {bad_f:?}"
        );
    }

    // -------------------------------------------------------------------------
    // PART 2: Pinned feeds (`"feed": 310.0`) NEVER change anywhere in the pipeline
    //         (cam.job, cam.path, AND posted G-code) across pocket, contour, bore, adaptive!
    //         AND Part 3: Finishing contour depth check (`place.depth >= floor - 0.05`)!
    // -------------------------------------------------------------------------
    {
        let mut s = boxed_plate(60.0, 50.0, 10.0);
        run(
            &mut s,
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "aluminum_6061",
                "tools": [
                    {"number": 1, "diameter": 6.0, "shank": 6.0, "flute_length": 18.0, "overall_length": 50.0,
                     "flutes": 1, "rpm": 12000.0, "feed": 1000.0, "plunge": 200.0, "stepdown": 1.0, "stepover": 1.0}
                ]
            }),
        );
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "pin-pocket", "op": "pocket", "tool": 1, "depth": 2.0, "feed": 310.0, "plunge": 95.0, "stepover": 1.0}),
        );
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "pin-contour", "op": "contour", "tool": 1, "depth": 2.0, "side": "outside", "feed": 310.0, "plunge": 95.0}),
        );
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "pin-bore", "op": "bore", "tool": 1, "depth": 2.0, "feed": 310.0, "plunge": 95.0, "holes": [{"at": [0.0, 0.0], "diameter": 14.0}]}),
        );
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "pin-adaptive", "op": "adaptive", "tool": 1, "depth": 2.0, "feed": 310.0, "plunge": 95.0, "stepover": 1.0}),
        );

        // Finishing-contour depth check (Finding 5a): shallow rough (depth=2, stl=0.2) followed by
        // DEEPER contour (depth=5, stl=0) must NOT inherit 100% finishing feed (must derate to 700),
        // while matching-depth contour (depth=2, stl=0) DOES keep 100% nominal feed (1000)!
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "rough-shallow", "op": "contour", "tool": 1, "depth": 2.0, "side": "outside", "stock_to_leave": 0.2}),
        );
        let after_deep = run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "deep-contour", "op": "contour", "tool": 1, "depth": 5.0, "side": "outside", "stock_to_leave": 0.0}),
        );
        let after_match = run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": "match-finish", "op": "contour", "tool": 1, "depth": 2.0, "side": "outside", "stock_to_leave": 0.0}),
        );

        let ops_view = after_match["job"]["operations"].as_array().expect("ops");
        for pid in ["pin-pocket", "pin-contour", "pin-bore", "pin-adaptive"] {
            let o = ops_view.iter().find(|x| x["id"] == pid).expect("pinned op view");
            assert!(
                (o["cut"]["feed"].as_f64().unwrap() - 310.0).abs() < 1e-6
                    && (o["effective_feed"].as_f64().unwrap() - 310.0).abs() < 1e-6,
                "o12 [Round 3 Finding 2]: pinned op {pid} must report cut.feed=310 and effective_feed=310, got {o}"
            );
        }
        let deep_v = after_deep["job"]["operations"].as_array().unwrap().iter().find(|x| x["id"] == "deep-contour").unwrap();
        assert!(
            (deep_v["effective_feed"].as_f64().unwrap() - 700.0).abs() < 1e-6,
            "o12 [Round 3 Finding 5a]: deeper contour (5 mm > rough 2 mm) must derate to 700, got {}",
            deep_v["effective_feed"]
        );
        let match_v = ops_view.iter().find(|x| x["id"] == "match-finish").unwrap();
        assert!(
            (match_v["effective_feed"].as_f64().unwrap() - 1000.0).abs() < 1e-6,
            "o12 [Round 3 Finding 5a]: matching-depth finish contour (2 mm == rough 2 mm) must keep 1000, got {}",
            match_v["effective_feed"]
        );

        // Verify posted G-code (tracking modal `F` across same-tool ops!) for all 4 pinned ops
        // ONLY executes cutting moves at modal F310 or F95, and every op actually cuts at F310!
        let nc_pin = tmp.join("o12-pinned.nc");
        run(&mut s, "cam.gcode.export", json!({"path": nc_pin.to_string_lossy(), "force": true}));
        let gp = std::fs::read_to_string(&nc_pin).expect("o12 pinned gcode");
        let mut cur_op = String::new();
        let mut modal_f = 0.0_f64;
        let mut seen_310 = HashMap::from([
            ("pin-pocket", false),
            ("pin-contour", false),
            ("pin-bore", false),
            ("pin-adaptive", false),
        ]);
        for raw in gp.lines() {
            let t = raw.trim();
            if let Some(rest) = t.strip_prefix("( resume ") {
                if let Some(id) = rest.split_whitespace().next() {
                    cur_op = id.to_string();
                }
                continue;
            }
            if t.is_empty() || t.starts_with('(') || t.starts_with(';') {
                continue;
            }
            let mut motion = "";
            for tok in t.split_whitespace() {
                if matches!(tok, "G0" | "G1" | "G2" | "G3") {
                    motion = tok;
                } else if let Some(v) = tok.strip_prefix('F').and_then(|s| s.parse::<f64>().ok()) {
                    modal_f = v;
                }
            }
            if matches!(motion, "G1" | "G2" | "G3") {
                if let Some(flag) = seen_310.get_mut(cur_op.as_str()) {
                    assert!(
                        (modal_f - 310.0).abs() < 0.2 || (modal_f - 95.0).abs() < 0.2,
                        "o12 [Round 3 Finding 2]: pinned op {cur_op} posted unexpected modal feed F{modal_f} (expected only F310 or F95) on line: {t}"
                    );
                    if (modal_f - 310.0).abs() < 0.2 {
                        *flag = true;
                    }
                }
            }
        }
        for (pid, seen) in seen_310 {
            assert!(seen, "o12: pinned op {pid} never cut at modal F310 in G-code!");
        }
    }
}
