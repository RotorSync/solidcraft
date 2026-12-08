//! Category A — 2D Profiles (outside/inside, open/closed, tabs, onion skin, tiny features, sharp inside corners).

use cam_core::entry::EntryMode;
use cam_core::geom::{Prim, P2};
use cam_core::ops::contour::{self, ContourRequest, Side, Tabs};
use cam_core::ops::trace::{self, Lead, TraceRequest, TraceSide};
use cam_core::region::Region;

use crate::sim::{
    circle_loop, dist_to_polygon_boundary, rounded_rect_loop, settings_alu, signed_dist_polygon,
    tool_flat, tool_t1_o_flute_3175, StockSim, ToolEnvelope,
};

#[test]
fn a01_outside_closed_profile_tabs() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let poly = rounded_rect_loop(P2::new(0.0, 0.0), 50.0, 34.0, 4.0, 12);
    let boundary = Region::new(vec![poly.clone()]);
    let mut req = ContourRequest::new("a01-contour", &tool, settings, &boundary, Side::Outside, -6.0);
    req.tabs = Some(Tabs::new(4, 5.0, 1.5));
    req.material = "aluminum_6061".to_string();
    let op = contour::plan(&req).expect("outside tabbed contour plans");

    // Climb cut verification from planner report
    let dir = op.direction.as_ref().expect("contour reports direction");
    assert!(
        dir.conventional_mm <= 1e-6,
        "a01: expected 100% climb cut, got conventional_mm={:.3}",
        dir.conventional_mm
    );

    let mut sim = StockSim::new([66.0, 50.0, 6.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("a01");

    // Gouge check on plate interior (strictly inside boundary by > 0.6*cell)
    let gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &poly) > 0.04 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "a01: gouged plate by {:.4} mm at {:?} ({} cells)",
        gouge.max_gouge_mm,
        gouge.worst_at,
        gouge.gouge_cells
    );

    // Measure tabs along the tool kerf ring (at offset = +R outside boundary).
    // Sample 720 points around the kerf centerline and count contiguous tab spans where z > -5.0.
    let kerf_r = tool.radius();
    let offset_reg = boundary.inflate(kerf_r);
    let kerf_loop = &offset_reg.loops()[0];
    let walk = cam_core::geom::Walk::new(kerf_loop.clone(), true);
    let perim = walk.total_length();
    let n = 720;
    let mut tab_samples = vec![false; n];
    let mut tab_heights = Vec::new();
    for k in 0..n {
        let d = perim * (k as f64 / n as f64);
        if let Some((pt, _)) = walk.point_at(d) {
            if let Some(z) = sim.height_at(pt.x, pt.y) {
                // Tab height is z - (-6.0) = z + 6.0; expected 1.5 mm -> z = -4.5
                if z > -5.5 {
                    tab_samples[k] = true;
                    tab_heights.push(z + 6.0);
                }
            }
        }
    }
    // Count contiguous true runs (handling wrap-around)
    let mut runs = Vec::new();
    let mut i = 0;
    while i < n {
        if tab_samples[i] {
            let start = i;
            while i < n && tab_samples[i] {
                i += 1;
            }
            runs.push((start, i - start));
        } else {
            i += 1;
        }
    }
    if runs.len() > 1 && runs[0].0 == 0 && tab_samples[n - 1] {
        let last = runs.pop().unwrap();
        runs[0].1 += last.1;
    }
    assert_eq!(
        runs.len(),
        4,
        "a01: expected 4 distinct holding tabs around perimeter, measured {} runs ({runs:?})",
        runs.len()
    );
    let max_tab_h = tab_heights.iter().copied().fold(0.0_f64, f64::max);
    assert!(
        (max_tab_h - 1.5).abs() <= 0.08,
        "a01: expected tab height 1.50 +/- 0.08 mm, got {max_tab_h:.3} mm"
    );
    for (idx, (_, cnt)) in runs.iter().enumerate() {
        let width_mm = (*cnt as f64 / n as f64) * perim;
        // Note: cutter radius trims tab width on both ends unless compensated; check real standing bridge width!
        assert!(
            width_mm >= 4.0,
            "a01: tab {idx} standing bridge width {width_mm:.2} mm is narrower than 4.0 mm (requested 5.0 mm)"
        );
    }
}

#[test]
fn a02_inside_closed_profile_window() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let win = rounded_rect_loop(P2::new(0.0, 0.0), 28.0, 18.0, 3.0, 12);
    let boundary = Region::new(vec![win.clone()]);
    let mut req = ContourRequest::new("a02-window", &tool, settings, &boundary, Side::Inside, -6.0);
    req.lead_in = Some(Lead::arc(1.5));
    req.lead_out = Some(Lead::arc(1.5));
    req.material = "aluminum_6061".to_string();
    let op = contour::plan(&req).expect("inside window contour plans");

    let mut sim = StockSim::new([60.0, 40.0, 6.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("a02");

    // Frame outside window must have zero gouge (including from lead-in/lead-out!)
    let gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &win) < -0.04 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "a02: gouged window frame by {:.4} mm at {:?} ({} cells)",
        gouge.max_gouge_mm,
        gouge.worst_at,
        gouge.gouge_cells
    );

    // Kerf band just inside the window wall must be cut through to -6.0 mm
    let rem = sim.check_remaining(0.02, |x, y| {
        let sd = signed_dist_polygon(P2::new(x, y), &win);
        if sd > 0.15 && sd < tool.diameter - 0.15 {
            Some(-6.0)
        } else {
            None
        }
    });
    assert!(
        rem.max_remaining_mm <= 0.02,
        "a02: uncut material in window kerf: max {:.4} mm at {:?}",
        rem.max_remaining_mm,
        rem.worst_at
    );
}

#[test]
fn a03_onion_skin_through_profile() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let poly = rounded_rect_loop(P2::new(0.0, 0.0), 40.0, 30.0, 3.0, 10);
    let boundary = Region::new(vec![poly.clone()]);

    // Pass 1: leave 0.20 mm onion skin (-5.80 mm in 6.0 mm stock)
    let mut req1 = ContourRequest::new("a03-skin", &tool, settings, &boundary, Side::Outside, -5.80);
    req1.material = "aluminum_6061".to_string();
    let op1 = contour::plan(&req1).expect("onion skin pass plans");

    let mut sim = StockSim::new([56.0, 46.0, 6.0], 0.05);
    sim.run_op(&op1, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("a03-pass1");

    // Verify continuous 0.20 mm skin around perimeter
    let offset_reg = boundary.inflate(tool.radius());
    let walk = cam_core::geom::Walk::new(offset_reg.loops()[0].clone(), true);
    let perim = walk.total_length();
    for k in 0..200 {
        let (pt, _) = walk.point_at(perim * k as f64 / 200.0).unwrap();
        let z = sim.height_at(pt.x, pt.y).unwrap();
        let skin = z - (-6.0);
        assert!(
            (skin - 0.20).abs() <= 0.025,
            "a03-pass1: onion skin thickness at sample {k} is {skin:.4} mm, expected 0.20 +/- 0.025 mm"
        );
    }

    // Pass 2: break skin cleanly at -6.05 mm
    let mut req2 = ContourRequest::new("a03-break", &tool, settings, &boundary, Side::Outside, -6.05);
    req2.settings.stepdown = 6.5;
    req2.material = "aluminum_6061".to_string();
    let op2 = contour::plan(&req2).expect("skin break pass plans");
    sim.run_op(&op2, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("a03-pass2");

    for k in 0..200 {
        let (pt, _) = walk.point_at(perim * k as f64 / 200.0).unwrap();
        let z = sim.height_at(pt.x, pt.y).unwrap();
        assert!(
            z <= -5.99,
            "a03-pass2: perimeter not parted at sample {k}: z={z:.4} mm"
        );
    }
    let gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &poly) > 0.04 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "a03: gouged part by {:.4} mm",
        gouge.max_gouge_mm
    );
}

#[test]
fn a04_open_profile_trace_slot_and_edge() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();

    // Open U-shaped path trimming 3 sides of a 30x20 area (open on +Y side!)
    let open_u = [
        Prim::line(P2::new(-15.0, 10.0), P2::new(-15.0, -10.0)),
        Prim::line(P2::new(-15.0, -10.0), P2::new(15.0, -10.0)),
        Prim::line(P2::new(15.0, -10.0), P2::new(15.0, 10.0)),
    ];
    let mut req_u = TraceRequest::new("a04-open-u", &tool, settings, &open_u, -4.0);
    req_u.side = TraceSide::Right; // outside of CCW U
    req_u.material = "aluminum_6061".to_string();
    let op_u = trace::plan(&req_u).expect("open U trace plans");

    // Open straight slot through center (20 mm long)
    let slot = [Prim::line(P2::new(-10.0, 0.0), P2::new(10.0, 0.0))];
    let mut req_slot = TraceRequest::new("a04-slot", &tool, settings, &slot, -3.0);
    req_slot.side = TraceSide::On;
    req_slot.material = "aluminum_6061".to_string();
    let op_slot = trace::plan(&req_slot).expect("open slot trace plans");

    let mut sim = StockSim::new([50.0, 36.0, 8.0], 0.05);
    let env = ToolEnvelope::from_tool(&tool);
    sim.run_op(&op_u, &env);
    sim.run_op(&op_slot, &env);
    sim.assert_safe("a04");

    // Open chord along y = +10.0 (between x = -12 and +12) MUST NOT be cut!
    for k in -12..=12 {
        let z = sim.height_at(k as f64, 10.0).unwrap();
        assert!(
            z >= -0.01,
            "a04: open profile closed across open chord at ({k}, 10.0): z={z:.4} mm"
        );
    }
    // Check slot centerline reached -3.0 mm
    for k in -9..=9 {
        let z = sim.height_at(k as f64, 0.0).unwrap();
        assert!(
            (z - (-3.0)).abs() <= 0.02,
            "a04: slot depth at ({k}, 0.0) is {z:.4}, expected -3.00"
        );
    }
    // Check slot width is 3.175 +/- 0.05 mm at x=0 (outside |y| > 1.64 must be uncut)
    let z_outside_slot = sim.height_at(0.0, 1.70).unwrap();
    assert!(
        z_outside_slot >= -0.01,
        "a04: slot cut wider than tool diameter at y=1.70: z={z_outside_slot:.4}"
    );
}

#[test]
fn a05_profile_tiny_feature_vs_tool() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();

    // 1. Inside contour of a Ø2.5 mm hole with Ø3.175 mm cutter MUST be refused
    let tiny_hole = Region::new(vec![circle_loop(P2::new(0.0, 0.0), 1.25, 48)]);
    let req_tiny = ContourRequest::new("a05-tiny-hole", &tool, settings, &tiny_hole, Side::Inside, -4.0);
    assert!(
        contour::plan(&req_tiny).is_err(),
        "a05: inside contour of Ø2.5 mm hole with Ø3.175 mm cutter MUST return Err"
    );

    // 2. Outside contour of a 40x30 plate with a 2.0 mm wide x 6.0 mm deep exterior notch
    let notched = vec![
        P2::new(-20.0, -15.0),
        P2::new(20.0, -15.0),
        P2::new(20.0, -1.0),
        P2::new(14.0, -1.0),
        P2::new(14.0, 1.0),
        P2::new(20.0, 1.0),
        P2::new(20.0, 15.0),
        P2::new(-20.0, 15.0),
    ];
    let reg = Region::new(vec![notched.clone()]);
    let req_out = ContourRequest::new("a05-notched", &tool, settings, &reg, Side::Outside, -5.0);
    let op = contour::plan(&req_out).expect("outside contour with narrow notch plans");

    let mut sim = StockSim::new([56.0, 46.0, 6.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("a05");

    // Must never gouge into the plate or notch walls
    let gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &notched) > 0.04 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "a05: cutter gouged narrow-notch plate by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );
}

#[test]
fn a06_sharp_inside_corners_unreachable_radius() {
    let tool = tool_flat("T4", 6.0, 3, 20.0); // R = 3.0 mm
    let settings = settings_alu();

    // L-bracket with a sharp 90° concave inside corner at (0, 0)
    let l_shape = vec![
        P2::new(-22.0, -22.0),
        P2::new(22.0, -22.0),
        P2::new(22.0, 0.0),
        P2::new(0.0, 0.0), // sharp concave corner!
        P2::new(0.0, 22.0),
        P2::new(-22.0, 22.0),
    ];
    let boundary = Region::new(vec![l_shape.clone()]);
    let req = ContourRequest::new("a06-l-bracket", &tool, settings, &boundary, Side::Outside, -6.0);
    let op = contour::plan(&req).expect("L-bracket contour plans");

    let mut sim = StockSim::new([64.0, 64.0, 6.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("a06");

    // Zero gouge anywhere inside the L-bracket
    let gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &l_shape) > 0.04 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "a06: gouged L-bracket by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Measure the uncut fillet along the 45° diagonal from (0, 0) into (+x, +y).
    // Theoretical boundary of uncut fillet for R=3.0 is centered at (3, 3), radius 3 ->
    // along (t, t), distance to (3, 3) is sqrt(2)*(3 - t) = 3 => t = 3*(1 - 1/sqrt(2)) = 0.8787 mm.
    let expected_t = 3.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
    let mut transition_t = 0.0;
    for k in 1..200 {
        let t = k as f64 * 0.025;
        if let Some(z) = sim.height_at(t, t) {
            if z < -3.0 {
                transition_t = t;
                break;
            }
        }
    }
    assert!(
        (transition_t - expected_t).abs() <= 0.08,
        "a06: inside corner fillet diagonal transition at t={transition_t:.3} mm, expected {expected_t:.3} +/- 0.08 mm (R=3.0)"
    );
}

#[test]
fn a07_multi_pass_finish_wall_accuracy() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    // Irregular 5-sided pentagon
    let poly = vec![
        P2::new(-18.0, -14.0),
        P2::new(16.0, -16.0),
        P2::new(21.0, 2.0),
        P2::new(4.0, 17.0),
        P2::new(-20.0, 10.0),
    ];
    let boundary = Region::new(vec![poly.clone()]);

    let mut rough = ContourRequest::new("a07-rough", &tool, settings, &boundary, Side::Outside, -6.0);
    rough.radial_stock = 0.25;
    rough.settings.stepdown = 2.0;
    let op_rough = contour::plan(&rough).expect("rough contour plans");

    let mut fin = ContourRequest::new("a07-finish", &tool, settings, &boundary, Side::Outside, -6.0);
    fin.radial_stock = 0.0;
    fin.settings.stepdown = 6.0;
    fin.entry = EntryMode::Ramp;
    let op_fin = contour::plan(&fin).expect("finish contour plans");

    let mut sim = StockSim::new([60.0, 52.0, 6.0], 0.05);
    let env = ToolEnvelope::from_tool(&tool);
    sim.run_op(&op_rough, &env);
    sim.assert_safe("a07-rough");

    // Verify 0.25 mm allowance left standing on walls after roughing
    let rough_gouge = sim.check_gouge(0.01, |x, y| {
        let sd = signed_dist_polygon(P2::new(x, y), &poly);
        if sd > -0.20 {
            // within 0.20 mm outside nominal wall should STILL be standing stock after 0.25 mm rough
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        rough_gouge.max_gouge_mm <= 0.01,
        "a07-rough: violated 0.25 mm radial_stock allowance by {:.4} mm at {:?}",
        rough_gouge.max_gouge_mm,
        rough_gouge.worst_at
    );

    // Run finish pass
    sim.run_op(&op_fin, &env);
    sim.assert_safe("a07-finish");

    let fin_gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &poly) > 0.04 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        fin_gouge.max_gouge_mm <= 0.01,
        "a07-finish: gouged finished wall by {:.4} mm at {:?}",
        fin_gouge.max_gouge_mm,
        fin_gouge.worst_at
    );

    // Check outside wall within 0.08..2.0 mm is fully cut to -6.0
    let fin_rem = sim.check_remaining(0.02, |x, y| {
        let sd = signed_dist_polygon(P2::new(x, y), &poly);
        if sd < -0.08 && sd > -2.5 && dist_to_polygon_boundary(P2::new(x, y), &poly) > 0.08 {
            Some(-6.0)
        } else {
            None
        }
    });
    assert!(
        fin_rem.max_remaining_mm <= 0.02,
        "a07-finish: remaining stock outside finished wall {:.4} mm at {:?}",
        fin_rem.max_remaining_mm,
        fin_rem.worst_at
    );
}
