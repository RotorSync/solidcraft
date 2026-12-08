//! Category G — Drilling, Peck, Bore, Helical Bore, Orbit.

use cam_core::direction::DirectionPolicy;
use cam_core::entry::EntryMode;
use cam_core::geom::P2;
use cam_core::model::Segment;
use cam_core::ops::bore::{self, BoreRequest, Hole};
use cam_core::ops::drill::{self, DrillRequest, PeckMode};
use cam_core::ops::orbit::{self, Mouth, OrbitRequest};
use cam_core::ops::Reach;

use crate::sim::{
    settings_alu, tool_cone, tool_drill, tool_t1_o_flute_3175, StockSim, ToolEnvelope,
};

#[test]
fn g01_drill_full_retract_peck_pattern() {
    let drill_tool = tool_drill("T2", 3.175, 18.0);
    let settings = settings_alu();
    // 8 unique holes + 1 coincident duplicate (within 0.0005 mm)
    let holes = vec![
        P2::new(-20.0, -10.0),
        P2::new(20.0, 10.0),
        P2::new(-20.0, 10.0),
        P2::new(20.0, -10.0),
        P2::new(-7.0, -10.0),
        P2::new(7.0, -10.0),
        P2::new(7.0, 10.0),
        P2::new(-7.0, 10.0),
        P2::new(-20.0, -10.0003), // duplicate of hole 0!
    ];
    let mut req = DrillRequest::new("g01-drill", &drill_tool, settings, &holes, -10.5);
    req.peck = Some(2.5);
    req.peck_mode = PeckMode::FullRetract;
    let op = drill::plan(&req).expect("full retract peck drill plans");

    // Verify zero lateral motion while below z = 0, and count distinct drilled plunges to -10.5
    let mut cur: Option<[f64; 3]> = None;
    let mut bottom_hits = 0usize;
    let mut peck_retracts = 0usize;
    for seg in &op.segments {
        let to = seg.to();
        if let Some(from) = cur {
            let dxy = (to[0] - from[0]).hypot(to[1] - from[1]);
            if from[2] < -1e-4 || to[2] < -1e-4 {
                assert!(
                    dxy <= 1e-4,
                    "g01: drill moved laterally ({dxy:.4} mm) while inside hole! {from:?} -> {to:?}"
                );
            }
            if from[2] < -0.5 && to[2] >= settings.safe_z - 1e-3 && matches!(seg, Segment::Rapid { .. }) {
                peck_retracts += 1;
            }
            if to[2] <= -10.49 && from[2] > to[2] {
                bottom_hits += 1;
            }
        }
        cur = Some(to);
    }
    assert_eq!(bottom_hits, 8, "g01: expected 8 unique holes (1 duplicate deduped), got {bottom_hits}");
    // 10.5 / 2.5 = 5 pecks per hole => >= 40 full retracts
    assert!(
        peck_retracts >= 32,
        "g01: expected full retract between pecks (>=32 retracts), got {peck_retracts}"
    );

    let mut sim = StockSim::new([60.0, 40.0, 10.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&drill_tool));
    sim.assert_safe("g01");

    for h in &holes[..8] {
        let z = sim.height_at(h.x, h.y).unwrap();
        assert!(
            z <= -9.95,
            "g01: hole at ({:.1}, {:.1}) not drilled through: z={z:.3}",
            h.x,
            h.y
        );
    }
}

#[test]
fn g02_drill_chip_break_peck() {
    let drill_tool = tool_drill("T2", 3.175, 18.0);
    let settings = settings_alu();
    let holes = vec![P2::new(-10.0, 0.0), P2::new(0.0, 0.0), P2::new(10.0, 0.0)];

    let mut full_req = DrillRequest::new("g02-full", &drill_tool, settings, &holes, -12.0);
    full_req.peck = Some(2.0);
    full_req.peck_mode = PeckMode::FullRetract;
    let op_full = drill::plan(&full_req).expect("full retract plans");

    let mut cb_req = DrillRequest::new("g02-chipbreak", &drill_tool, settings, &holes, -12.0);
    cb_req.peck = Some(2.0);
    cb_req.peck_mode = PeckMode::ChipBreak;
    let op_cb = drill::plan(&cb_req).expect("chip break plans");

    let mut sim_full = StockSim::new([40.0, 20.0, 15.0], 0.05);
    sim_full.run_op(&op_full, &ToolEnvelope::from_tool(&drill_tool));
    let mut sim_cb = StockSim::new([40.0, 20.0, 15.0], 0.05);
    sim_cb.run_op(&op_cb, &ToolEnvelope::from_tool(&drill_tool));
    sim_cb.assert_safe("g02");

    // ChipBreak must save substantial Z retract/re-feed travel vs FullRetract
    let total_z_full = sim_full.metrics.rapid_z_mm + op_full.feed_length();
    let total_z_cb = sim_cb.metrics.rapid_z_mm + op_cb.feed_length();
    assert!(
        total_z_cb < total_z_full * 0.70,
        "g02: ChipBreak total travel ({total_z_cb:.1} mm) did not beat FullRetract ({total_z_full:.1} mm) by >=30%"
    );
    for h in &holes {
        let z = sim_cb.height_at(h.x, h.y).unwrap();
        assert!(
            (z - (-12.0)).abs() <= 0.05,
            "g02: blind hole at ({:.1}, 0) depth z={z:.3}, expected -12.00",
            h.x
        );
    }
}

#[test]
fn g03_helical_bore_aluminum_with_finish() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let holes = vec![
        Hole::new(P2::new(-12.0, -8.0), 8.0),
        Hole::new(P2::new(12.0, -8.0), 8.0),
        Hole::new(P2::new(12.0, 8.0), 8.0),
        Hole::new(P2::new(-12.0, 8.0), 8.0),
    ];
    let mut req = BoreRequest::new("g03-bore", &tool, settings, &holes, -6.0);
    req.radial_stock = 0.15;
    req.finish = true;
    req.entry = EntryMode::Auto;
    req.material = "aluminum_6061".to_string();
    let op = bore::plan(&req).expect("helical bore plans");

    let mut sim = StockSim::new([48.0, 36.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("g03");

    assert_eq!(
        sim.metrics.vertical_plunges_in_material, 0,
        "g03: bore plunged vertically into aluminum {} time(s) instead of helical entry!",
        sim.metrics.vertical_plunges_in_material
    );
    let dir = op.direction.as_ref().expect("bore reports direction");
    assert!(
        dir.conventional_mm <= 1e-6,
        "g03: expected climb bore, got conventional_mm={:.3}",
        dir.conventional_mm
    );

    // Measure diameter & circularity across 8 directions on each hole
    for h in &holes {
        let mut radii = Vec::new();
        for a_i in 0..8 {
            let ang = a_i as f64 * std::f64::consts::FRAC_PI_4;
            let mut r_wall = 0.0;
            for k in 0..120 {
                let r = k as f64 * 0.05;
                if let Some(z) = sim.height_at(h.centre.x + r * ang.cos(), h.centre.y + r * ang.sin()) {
                    if z < -3.0 {
                        r_wall = r;
                    }
                }
            }
            radii.push(r_wall);
        }
        let r_min = radii.iter().copied().fold(f64::INFINITY, f64::min);
        let r_max = radii.iter().copied().fold(0.0_f64, f64::max);
        let d_avg = r_min + r_max;
        assert!(
            (d_avg - 8.0).abs() <= 0.08,
            "g03: hole {:?} measured dia {d_avg:.3} mm (expected 8.00 +/- 0.08 mm)",
            h.centre
        );
        assert!(
            r_max - r_min <= 0.06,
            "g03: hole {:?} circularity error {:.3} mm > 0.06 mm (radii={radii:?})",
            h.centre,
            r_max - r_min
        );
    }

    // Zero gouge outside Ø8.0 + cell margin
    let gouge = sim.check_gouge(0.01, |x, y| {
        let outside_all = holes.iter().all(|h| P2::new(x, y).dist(h.centre) > 4.05);
        if outside_all {
            Some(0.0)
        } else {
            Some(-6.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "g03: bore gouged outside Ø8.0 wall by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );
}

#[test]
fn g04_bore_just_above_tool_diameter() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    // Ø3.6 mm hole with Ø3.175 mm cutter in aluminum (helix radius = 0.2125 mm)
    let holes = vec![Hole::new(P2::new(0.0, 0.0), 3.6)];
    let mut req = BoreRequest::new("g04-tight-bore", &tool, settings, &holes, -5.0);
    req.entry = EntryMode::Auto;
    req.material = "aluminum_6061".to_string();

    match bore::plan(&req) {
        Err(_e) => {
            // Refusing cleanly when helix cannot fit in aluminum is acceptable!
        }
        Ok(op) => {
            let mut sim = StockSim::new([20.0, 20.0, 8.0], 0.025);
            sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
            sim.assert_safe("g04");
            assert_eq!(
                sim.metrics.vertical_plunges_in_material, 0,
                "g04: tight Ø3.6 bore silently vertically plunged in aluminum!"
            );
            let gouge = sim.check_gouge(0.01, |x, y| {
                if x.hypot(y) > 1.83 {
                    Some(0.0)
                } else {
                    Some(-5.0)
                }
            });
            assert!(
                gouge.max_gouge_mm <= 0.01,
                "g04: tight bore gouged by {:.4} mm",
                gouge.max_gouge_mm
            );
        }
    }
}

#[test]
fn g05_bore_refuses_hole_smaller_than_tool() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let holes = vec![Hole::new(P2::new(0.0, 0.0), 3.0)];
    let req = BoreRequest::new("g05-too-small", &tool, settings, &holes, -5.0);
    assert!(
        bore::plan(&req).is_err(),
        "g05: bore MUST refuse a Ø3.0 mm hole with Ø3.175 mm cutter"
    );
}

#[test]
fn g06_orbit_countersink_array_nearest_neighbour() {
    let cone = tool_cone("T6", 3.175, 90.0, 0.20);
    let mut settings = settings_alu();
    settings.stepover = 0.40;
    let mouths = vec![
        Mouth::new(P2::new(-22.0, -12.0), 6.6),
        Mouth::new(P2::new(22.0, 12.0), 6.6),
        Mouth::new(P2::new(0.0, -12.0), 6.6),
        Mouth::new(P2::new(22.0, -12.0), 6.6),
        Mouth::new(P2::new(0.0, 12.0), 6.6),
        Mouth::new(P2::new(-22.0, 12.0), 6.6),
    ];
    let rep = orbit::plan(&OrbitRequest {
        id: "g06-orbit-grid".to_string(),
        tool: &cone,
        settings,
        mouths: &mouths,
        deepest: 2.0,
        policy: DirectionPolicy::default(),
        reach: Reach::default(),
    })
    .expect("orbit array plans");

    let mut sim = StockSim::new([64.0, 44.0, 8.0], 0.05);
    sim.run_op(&rep.operation, &ToolEnvelope::from_tool(&cone));
    sim.assert_safe("g06");

    // Verify all 6 mouths opened to Ø6.60 +/- 0.12 mm
    for m in &mouths {
        let mut r_mouth = 0.0;
        for k in 0..100 {
            let r = k as f64 * 0.05;
            if let Some(z) = sim.height_at(m.centre.x + r, m.centre.y) {
                if z < -0.02 {
                    r_mouth = r;
                }
            }
        }
        let d = 2.0 * r_mouth;
        assert!(
            (d - 6.6).abs() <= 0.12,
            "g06: mouth at {:?} opened to Ø{d:.3} mm (expected 6.60 +/- 0.12 mm)",
            m.centre
        );
    }
    // Nearest-neighbour ordering keeps rapid XY travel far below the un-ordered crisscrossing tour (~220 mm)
    assert!(
        sim.metrics.rapid_mm < 220.0,
        "g06: orbit array rapid travel {:.1} mm too high (check nearest-neighbour ordering)",
        sim.metrics.rapid_mm
    );
}
