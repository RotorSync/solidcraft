//! Category D — Chamfers (V/cone tools) and Countersinks (spot plunge + orbit).

use cam_core::direction::DirectionPolicy;
use cam_core::geom::P2;
use cam_core::ops::bore::{self, BoreRequest, Hole};
use cam_core::ops::contour::{self, ContourRequest, Side};
use cam_core::ops::deburr::{self, DeburrRequest};
use cam_core::ops::drill::{self, DrillRequest};
use cam_core::ops::orbit::{self, Mouth, OrbitRequest};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::Reach;

use crate::sim::{
    rect_region, settings_alu, tool_cone, tool_drill, tool_t1_o_flute_3175, tool_t6_chamfer_90,
    StockSim, ToolEnvelope,
};

#[test]
fn d01_chamfer_90deg_cone_outer_perimeter() {
    let flat = tool_t1_o_flute_3175();
    let chamfer = tool_t6_chamfer_90(); // Ø6.0, 90°, tip_diameter = 0.20 (tip_r = 0.10)
    let settings = settings_alu();

    // Create a 36x26 boss in 52x42x8 stock
    let boss = rect_region(P2::new(0.0, 0.0), 36.0, 26.0);
    let op_cut = contour::plan(&ContourRequest::new("d01-boss", &flat, settings, &boss, Side::Outside, -6.0))
        .expect("boss contour plans");

    // Request a 0.50 mm top-face / wall leg chamfer (width = 1.00 mm across edge in current API)
    let rims = vec![boss.loops()[0].clone()];
    let rep = deburr::plan(&DeburrRequest::new("d01-chamfer", &chamfer, settings, &rims, 1.0))
        .expect("90° chamfer plans");

    let mut sim = StockSim::new([52.0, 42.0, 8.0], 0.025);
    sim.run_op(&op_cut, &ToolEnvelope::from_tool(&flat));
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&chamfer));
    sim.assert_safe("d01");

    // Measure actual bevel along +X wall (x around 18.0, y = 0.0):
    // Top leg: distance inward from x=18.0 where z drops below -0.02 mm
    let mut top_leg = 0.0_f64;
    for k in 0..80 {
        let d = k as f64 * 0.025;
        if let Some(z) = sim.height_at(18.0 - d, 0.0) {
            if z < -0.02 {
                top_leg = d;
            }
        }
    }
    // Wall leg: depth at the edge x = 18.0 - 0.025 (just inside the wall)
    let wall_leg = -sim.height_at(17.975, 0.0).unwrap_or(0.0);

    assert!(
        (top_leg - 0.50).abs() <= 0.06,
        "d01: measured chamfer top leg = {top_leg:.3} mm (expected 0.50 +/- 0.06 mm; min_z={:.3})",
        rep.operation.min_z()
    );
    assert!(
        (wall_leg - 0.50).abs() <= 0.06,
        "d01: measured chamfer wall leg = {wall_leg:.3} mm (expected 0.50 +/- 0.06 mm; min_z={:.3} — tip_radius subtraction cuts bevel short!)",
        rep.operation.min_z()
    );
}

#[test]
fn d02_countersink_spot_plunge_90deg() {
    let drill_tool = tool_drill("T2", 3.2, 16.0);
    let csink_tool = tool_cone("T6", 8.0, 90.0, 0.0); // Ø8.0 sharp 90° countersink spans Ø6.4 mouth
    let settings = settings_alu();
    let centres = vec![
        P2::new(-12.0, -8.0),
        P2::new(12.0, -8.0),
        P2::new(12.0, 8.0),
        P2::new(-12.0, 8.0),
    ];

    let op_drill = drill::plan(&DrillRequest::new("d02-drill", &drill_tool, settings, &centres, -8.5))
        .expect("drill plans");

    // 90° Ø6.4 mm countersink mouth -> apex depth = 3.2 / tan(45°) = 3.2 mm
    let op_csink = drill::plan(&DrillRequest::new("d02-csink", &csink_tool, settings, &centres, -3.2))
        .expect("spot countersink plans");

    let mut sim = StockSim::new([44.0, 36.0, 8.0], 0.025);
    sim.run_op(&op_drill, &ToolEnvelope::from_tool(&drill_tool));
    sim.run_op(&op_csink, &ToolEnvelope::from_tool(&csink_tool));
    sim.assert_safe("d02");

    // Measure mouth diameter and 45° slope at all 4 holes
    for c in &centres {
        // Radial scan along +X from hole center (true mouth edge where cone breaks z = 0)
        let mut r_mouth = 0.0;
        for k in 0..200 {
            let r = k as f64 * 0.025;
            if let Some(z) = sim.height_at(c.x + r, c.y) {
                if z < -0.002 {
                    r_mouth = r;
                }
            }
        }
        let d_mouth = 2.0 * r_mouth;
        assert!(
            (d_mouth - 6.40).abs() <= 0.08,
            "d02: hole at ({:.1},{:.1}) mouth dia = {d_mouth:.3} mm (expected 6.40 +/- 0.08 mm)",
            c.x,
            c.y
        );
        // Check depth at r = 2.4 mm (expected -(3.2 - 2.4) = -0.80 mm)
        let z_mid = sim.height_at(c.x + 2.4, c.y).unwrap();
        assert!(
            (z_mid - (-0.80)).abs() <= 0.05,
            "d02: countersink cone slope off at r=2.4 mm: z={z_mid:.3}, expected -0.80"
        );
    }
}

#[test]
fn d03_countersink_orbit_narrow_cone() {
    let flat = tool_t1_o_flute_3175();
    let narrow_cone = tool_cone("T6", 4.0, 90.0, 0.20); // Ø4.0 bit orbiting Ø8.0 mouth!
    let mut settings = settings_alu();
    settings.stepover = 0.40;

    let centre = P2::new(0.0, 0.0);
    let op_bore = bore::plan(&BoreRequest::new(
        "d03-bore",
        &flat,
        settings,
        &[Hole::new(centre, 4.0)],
        -6.0,
    ))
    .expect("Ø4.0 bore plans");

    // Ø8.0 mouth on Ø4.0 bore: wall depth = (4.0 - 2.0) / tan(45°) = 2.0 mm
    let mouths = vec![Mouth::new(centre, 8.0)];
    let rep = orbit::plan(&OrbitRequest {
        id: "d03-orbit".to_string(),
        tool: &narrow_cone,
        settings,
        mouths: &mouths,
        deepest: 2.0,
        policy: DirectionPolicy::default(),
        reach: Reach::default(),
    })
    .expect("orbit countersink plans");
    assert!(
        rep.ladder.laps.len() >= 2,
        "d03: expected multiple orbit laps for narrow cone, got {}",
        rep.ladder.laps.len()
    );
    // Verify outer-to-inner lap order (decreasing radius, increasing depth)
    for w in rep.ladder.laps.windows(2) {
        assert!(
            w[0].radius >= w[1].radius - 1e-6 && w[0].depth <= w[1].depth + 1e-6,
            "d03: orbit laps not ordered outer-to-inner: {:?}",
            rep.ladder.laps
        );
    }

    let mut sim = StockSim::new([24.0, 24.0, 8.0], 0.025);
    sim.run_op(&op_bore, &ToolEnvelope::from_tool(&flat));
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&narrow_cone));
    sim.assert_safe("d03");

    // Measure mouth diameter at Z=0 (true mouth edge where cone breaks z = 0)
    let mut r_mouth = 0.0;
    for k in 0..240 {
        let r = k as f64 * 0.025;
        if let Some(z) = sim.height_at(r, 0.0) {
            if z < -0.002 {
                r_mouth = r;
            }
        }
    }
    let d_mouth = 2.0 * r_mouth;
    assert!(
        (d_mouth - 8.00).abs() <= 0.08,
        "d03: orbited countersink mouth dia = {d_mouth:.3} mm (expected 8.00 +/- 0.08 mm)"
    );

    // Check 45° cone surface across r in [2.05, 4.00]: ideal z = -(4.0 - r).max(0.0)
    let gouge = sim.check_gouge(0.025, |x, y| {
        let r = x.hypot(y);
        if r >= 4.05 {
            Some(0.0)
        } else if r >= 2.05 {
            Some(-(4.0 - r).max(0.0))
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.025,
        "d03: orbit countersink gouged cone by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );
}

#[test]
fn d04_chamfer_60deg_cone_geometry() {
    let flat = tool_t1_o_flute_3175();
    let cone60 = tool_cone("T5", 6.0, 60.0, 0.10); // half angle = 30°, tan(30°) = 0.57735
    let settings = settings_alu();

    let pocket_reg = rect_region(P2::new(0.0, 0.0), 26.0, 26.0);
    let op_pocket = pocket::plan(&PocketRequest::new("d04-pocket", &flat, settings, &pocket_reg, -5.0))
        .expect("pocket plans");

    // Pocket rim uses CW winding (standard Region hole convention: air inside, solid outside).
    let mut pocket_rim = pocket_reg.loops()[0].clone();
    pocket_rim.reverse();
    let rims = vec![pocket_rim];
    let rep = deburr::plan(&DeburrRequest::new("d04-chamfer60", &cone60, settings, &rims, 0.80))
        .expect("60° chamfer plans");

    let mut sim = StockSim::new([40.0, 40.0, 8.0], 0.025);
    sim.run_op(&op_pocket, &ToolEnvelope::from_tool(&flat));
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&cone60));
    sim.assert_safe("d04");

    // Measure top leg outward from pocket wall x = 13.0, y = 0.0
    let mut top_leg = 0.0;
    for k in 0..80 {
        let d = k as f64 * 0.025;
        if let Some(z) = sim.height_at(13.0 + d, 0.0) {
            if z < -0.02 {
                top_leg = d;
            }
        }
    }
    let wall_leg = -sim.height_at(13.025, 0.0).unwrap_or(0.0);
    assert!(
        top_leg >= 0.32 && wall_leg >= 0.50,
        "d04: 60° chamfer legs too small: top_leg={top_leg:.3}, wall_leg={wall_leg:.3}"
    );
    let ratio = wall_leg / top_leg.max(1e-6);
    // 60° cone has slope 1/tan(30°) = 1.732
    assert!(
        (ratio - 1.732).abs() <= 0.25,
        "d04: 60° bevel wall/top leg ratio = {ratio:.3} (expected ~1.732 +/- 0.25; top={top_leg:.3}, wall={wall_leg:.3})"
    );
}

#[test]
fn d05_chamfer_refuses_flat_tool() {
    let flat = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let rims = vec![rect_region(P2::new(0.0, 0.0), 20.0, 20.0).loops()[0].clone()];
    assert!(
        deburr::plan(&DeburrRequest::new("d05-deburr", &flat, settings, &rims, 0.5)).is_err(),
        "d05: deburr MUST refuse a Flat cutter"
    );
    let mouths = vec![Mouth::new(P2::new(0.0, 0.0), 6.0)];
    assert!(
        orbit::plan(&OrbitRequest {
            id: "d05-orbit".to_string(),
            tool: &flat,
            settings,
            mouths: &mouths,
            deepest: 2.0,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
        })
        .is_err(),
        "d05: orbit countersink MUST refuse a Flat cutter"
    );
}
