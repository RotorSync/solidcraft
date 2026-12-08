//! Category B — Pockets (islands, nested islands, narrow necks, open-sided pockets, adaptive, rest machining).

use cam_core::entry::EntryMode;
use cam_core::geom::P2;
use cam_core::ops::adaptive::{self, AdaptiveRequest};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::region::Region;

use crate::sim::{
    circle_loop, rect_region, rounded_rect_loop, settings_alu, signed_dist_polygon, tool_flat,
    tool_t1_o_flute_3175, StockSim, ToolEnvelope,
};

#[test]
fn b01_rect_pocket_with_single_island() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let outer = rect_region(P2::new(0.0, 0.0), 46.0, 30.0);
    let island = rect_region(P2::new(0.0, 0.0), 14.0, 10.0);
    let pocket_reg = outer.difference(&island).expect("pocket minus island");

    let req = PocketRequest::new("b01-pocket", &tool, settings, &pocket_reg, -5.0);
    let op = pocket::plan(&req).expect("pocket with island plans");

    let mut sim = StockSim::new([60.0, 44.0, 10.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("b01");

    let outer_poly = outer.loops()[0].clone();
    let island_poly = island.loops()[0].clone();

    // Gouge check on outer walls and center island
    let gouge = sim.check_gouge(0.01, |x, y| {
        let p = P2::new(x, y);
        let in_outer = signed_dist_polygon(p, &outer_poly);
        let in_island = signed_dist_polygon(p, &island_poly);
        if in_outer < -0.04 || in_island > 0.04 {
            Some(0.0)
        } else {
            Some(-5.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b01: gouge of {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Remaining stock check over reachable pocket floor (inset from sharp corners by R)
    let reachable = pocket_reg.erode(tool.radius() + 0.08).inflate(tool.radius());
    let rem = sim.check_remaining(0.02, |x, y| {
        let p = P2::new(x, y);
        if reachable.contains(p) && reachable.clearance(p) > 0.08 {
            Some(-5.0)
        } else {
            None
        }
    });
    let cleared_pct = 100.0
        * (rem.total_checked_cells.saturating_sub(rem.excess_cells)) as f64
        / rem.total_checked_cells.max(1) as f64;
    assert!(
        cleared_pct >= 99.0 && rem.max_remaining_mm <= 0.02,
        "b01: pocket floor cleared {cleared_pct:.2}%, max remaining {:.4} mm at {:?}",
        rem.max_remaining_mm,
        rem.worst_at
    );
}

#[test]
fn b02_nested_island_in_moat() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let c = P2::new(0.0, 0.0);
    let r_outer = Region::new(vec![circle_loop(c, 22.0, 96)]);
    let r_island = Region::new(vec![circle_loop(c, 13.0, 96)]);
    let r_inner = Region::new(vec![circle_loop(c, 6.0, 72)]);
    let moat = r_outer.difference(&r_island).expect("annular moat");

    let op_moat = pocket::plan(&PocketRequest::new("b02-moat", &tool, settings, &moat, -5.0))
        .expect("annular moat plans");
    let op_inner = pocket::plan(&PocketRequest::new("b02-inner", &tool, settings, &r_inner, -4.0))
        .expect("inner pocket plans");

    let mut sim = StockSim::new([54.0, 54.0, 8.0], 0.05);
    let env = ToolEnvelope::from_tool(&tool);
    sim.run_op(&op_moat, &env);
    sim.run_op(&op_inner, &env);
    sim.assert_safe("b02");

    let outer_poly = r_outer.loops()[0].clone();
    let island_poly = r_island.loops()[0].clone();
    let inner_poly = r_inner.loops()[0].clone();

    let gouge = sim.check_gouge(0.01, |x, y| {
        let p = P2::new(x, y);
        let d_out = signed_dist_polygon(p, &outer_poly);
        let d_isl = signed_dist_polygon(p, &island_poly);
        let d_inn = signed_dist_polygon(p, &inner_poly);
        if d_out < -0.05 || (d_isl > 0.05 && d_inn < -0.05) {
            Some(0.0)
        } else if d_inn > 0.05 {
            Some(-4.0)
        } else if d_out > 0.05 && d_isl < -0.05 {
            Some(-5.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b02: gouged nested island/walls by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    let rem = sim.check_remaining(0.02, |x, y| {
        let r = x.hypot(y);
        if r > 13.15 && r < 21.85 {
            Some(-5.0)
        } else if r < 5.85 {
            Some(-4.0)
        } else {
            None
        }
    });
    assert!(
        rem.max_remaining_mm <= 0.02,
        "b02: remaining stock in nested pockets: max {:.4} mm at {:?}",
        rem.max_remaining_mm,
        rem.worst_at
    );
}

#[test]
fn b03_narrow_neck_dumbbell_pocket() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    // Two 16x16 lobes at x = -13 and x = +13 connected by a 3.6 mm wide neck (Ø3.175 fits with 0.425 mm clearance)
    let left = rect_region(P2::new(-13.0, 0.0), 16.0, 16.0);
    let right = rect_region(P2::new(13.0, 0.0), 16.0, 16.0);
    let neck = rect_region(P2::new(0.0, 0.0), 12.0, 3.6);
    let dumbbell = left
        .union(&right)
        .expect("union lobes")
        .union(&neck)
        .expect("union neck");

    let mut req = PocketRequest::new("b03-dumbbell", &tool, settings, &dumbbell, -4.0);
    req.material = "aluminum_6061".to_string();
    req.entry = EntryMode::Auto;
    let op = pocket::plan(&req).expect("dumbbell pocket plans");

    let mut sim = StockSim::new([54.0, 30.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("b03");

    assert_eq!(
        sim.metrics.vertical_plunges_in_material, 0,
        "b03: aluminum pocket had {} vertical plunge(s) into solid stock",
        sim.metrics.vertical_plunges_in_material
    );

    // Check neck centerline and both lobes are fully cleared to -4.0
    for x_i in -18..=18 {
        let z = sim.height_at(x_i as f64, 0.0).unwrap();
        assert!(
            (z - (-4.0)).abs() <= 0.02,
            "b03: uncut bridge in dumbbell/neck at ({x_i}, 0): z={z:.4} mm (expected -4.00)"
        );
    }
    let gouge = sim.check_gouge(0.01, |x, y| {
        if !dumbbell.contains(P2::new(x, y)) && dumbbell.clearance(P2::new(x, y)) > 0.05 {
            Some(0.0)
        } else {
            Some(-4.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b03: gouged dumbbell wall by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );
}

#[test]
fn b04_open_sided_pocket_entry_from_air() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    // 50x40x10 stock (x in [-25, 25], y in [-20, 20]).
    // Open-sided shelf on the +X edge: x in [5, 25], y in [-12, 12], depth -4.0.
    // A true open-sided pocket planner should extend past x = +25 so NO thin foil wall is left on the open edge.
    let shelf = Region::rect(cam_core::geom::Bounds::new(
        P2::new(5.0, -12.0),
        P2::new(25.0, 12.0),
    ));
    let mut req = PocketRequest::new("b04-open-shelf", &tool, settings, &shelf, -4.0);
    req.material = "aluminum_6061".to_string();
    req.open_edges = vec![(P2::new(25.0, -12.0), P2::new(25.0, 12.0))];
    let op = pocket::plan(&req).expect("open-sided pocket plans");

    let mut sim = StockSim::new([50.0, 40.0, 10.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("b04");

    // Check back wall (x < 4.95) and side walls (|y| > 12.05) not gouged
    let gouge = sim.check_gouge(0.01, |x, y| {
        if x < 4.95 || y.abs() > 12.05 {
            Some(0.0)
        } else {
            Some(-4.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b04: gouged closed walls by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // CRITICAL: Check the ENTIRE open +X edge (including the open corners at y = ±11.7!)
    // A closed pocket planner treats x=+25 as a closed wall and leaves R=1.5875 uncut corner ears
    // at (24.7, ±11.7) instead of clearing out through the open stock boundary!
    let open_edge_rem = sim.check_remaining(0.02, |x, y| {
        if x >= 24.5 && x <= 24.95 && y.abs() <= 11.75 {
            Some(-4.0)
        } else {
            None
        }
    });
    assert!(
        open_edge_rem.max_remaining_mm <= 0.02,
        "b04: open-sided pocket left uncut material along the open +X edge (max {:.3} mm at {:?}) — cam-core PocketRequest has no open-edge concept",
        open_edge_rem.max_remaining_mm,
        open_edge_rem.worst_at
    );
}

#[test]
fn b05_adaptive_pocket_constant_engagement() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let region = rect_region(P2::new(0.0, 0.0), 44.0, 32.0);
    let mut req = AdaptiveRequest::new("b05-adaptive", &tool, settings, &region, -6.0);
    req.engagement = 0.95; // ~30% of 3.175 mm
    req.axial_depth = Some(6.0);
    req.material = "aluminum_6061".to_string();
    req.entry = EntryMode::Auto;
    let op = adaptive::plan(&req).expect("adaptive pocket plans");

    let mut sim = StockSim::new([58.0, 46.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("b05");

    assert_eq!(
        sim.metrics.vertical_plunges_in_material, 0,
        "b05: adaptive clearing plunged vertically into aluminum {} time(s)",
        sim.metrics.vertical_plunges_in_material
    );

    let gouge = sim.check_gouge(0.01, |x, y| {
        if x.abs() > 22.05 || y.abs() > 16.05 {
            Some(0.0)
        } else {
            Some(-6.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b05: gouged by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    let reachable = region.erode(tool.radius() + 0.08).inflate(tool.radius());
    let rem = sim.check_remaining(0.02, |x, y| {
        let p = P2::new(x, y);
        if reachable.contains(p) && reachable.clearance(p) > 0.08 {
            Some(-6.0)
        } else {
            None
        }
    });
    assert!(
        rem.max_remaining_mm <= 0.02,
        "b05: adaptive left {:.4} mm remaining at {:?}",
        rem.max_remaining_mm,
        rem.worst_at
    );

    // Peak radial engagement outside entry must stay below 55% (no hidden full-width slotting)
    assert!(
        sim.metrics.non_entry_peak_engagement <= 0.55,
        "b05: adaptive pocket non-entry peak radial engagement was {:.1}% at {:?} F{:.0} (limit <= 55% — full-width slotting detected!)",
        sim.metrics.non_entry_peak_engagement * 100.0,
        sim.metrics.non_entry_peak_at,
        sim.metrics.non_entry_peak_feed
    );
}

#[test]
fn b06_rest_machining_corner_cleanup() {
    let rough_tool = tool_flat("T4", 6.0, 3, 20.0); // R = 3.0
    let rest_tool = tool_flat("T2", 2.0, 2, 12.0); // R = 1.0
    let mut settings = settings_alu();
    settings.stepover = 2.4;

    // 40x30 pocket with R1.0 mm corners
    let pocket_poly = rounded_rect_loop(P2::new(0.0, 0.0), 40.0, 30.0, 1.0, 10);
    let region = Region::new(vec![pocket_poly.clone()]);

    let op_rough = pocket::plan(&PocketRequest::new("b06-rough", &rough_tool, settings, &region, -5.0))
        .expect("rough Ø6 pocket plans");

    // Compute leftover region that Ø6.0 could not reach: region - (erode(3.0).inflate(3.0))
    let reached_by_rough = region.erode(rough_tool.radius()).inflate(rough_tool.radius());
    let leftover = region
        .difference(&reached_by_rough)
        .expect("rest leftover region");
    assert!(!leftover.is_empty(), "b06: expected non-empty corner leftovers");

    // Expand leftover into already-cleared zone by at least full cutter diameter + 0.3 mm so a Ø2.0
    // cutter can fit all the way along the tapering corner feather down to zero thickness without
    // leaving an uncut tail (inflating by only radius+0.3 leaves <2.0 mm width on thin feathers).
    let rest_zone = leftover.inflate(rest_tool.diameter + 0.3).difference(
        &Region::rect(cam_core::geom::Bounds::new(P2::new(-30.0, -25.0), P2::new(30.0, 25.0)))
            .difference(&region)
            .unwrap(),
    ).unwrap();

    let mut rest_settings = settings_alu();
    rest_settings.stepover = 0.8;
    let op_rest = pocket::plan(&PocketRequest::new("b06-rest", &rest_tool, rest_settings, &rest_zone, -5.0))
        .expect("rest Ø2 pocket plans");

    // Baseline full Ø2 pocket length for efficiency comparison
    let op_full_small = pocket::plan(&PocketRequest::new("b06-full-small", &rest_tool, rest_settings, &region, -5.0))
        .expect("full Ø2 pocket plans");

    let mut sim = StockSim::new([54.0, 44.0, 8.0], 0.05);
    sim.run_op(&op_rough, &ToolEnvelope::from_tool(&rough_tool));
    sim.run_op(&op_rest, &ToolEnvelope::from_tool(&rest_tool));
    sim.assert_safe("b06");

    let gouge = sim.check_gouge(0.01, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &pocket_poly) < -0.04 {
            Some(0.0)
        } else {
            Some(-5.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b06: rest pass gouged wall by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Entire pocket including R1.0 corners (reachable by Ø2.0) must be cleared!
    let rem = sim.check_remaining(0.03, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &pocket_poly) > 0.12 {
            Some(-5.0)
        } else {
            None
        }
    });
    assert!(
        rem.max_remaining_mm <= 0.03,
        "b06: rest machining left {:.4} mm uncut in corner at {:?}",
        rem.max_remaining_mm,
        rem.worst_at
    );

    // Efficiency: rest pass should be < 50% of full Ø2 pocket feed length
    assert!(
        op_rest.feed_length() < 0.50 * op_full_small.feed_length(),
        "b06: rest feed_length {:.1} mm is >= 50% of full small pocket {:.1} mm",
        op_rest.feed_length(),
        op_full_small.feed_length()
    );
}

#[test]
fn b07_pocket_unreachable_sub_tool_slot() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    // 16x16 main pocket with a 2.0 mm wide x 8.0 mm long branch attached on +X
    let main = rect_region(P2::new(-4.0, 0.0), 16.0, 16.0);
    let narrow = rect_region(P2::new(8.0, 0.0), 8.0, 2.0);
    let reg = main.union(&narrow).expect("union");

    let op = pocket::plan(&PocketRequest::new("b07-branch", &tool, settings, &reg, -4.0))
        .expect("pocket with unreachable branch plans");

    let mut sim = StockSim::new([40.0, 30.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("b07");

    // Narrow branch walls must NEVER be gouged
    let gouge = sim.check_gouge(0.01, |x, y| {
        if !reg.contains(P2::new(x, y)) && reg.clearance(P2::new(x, y)) > 0.05 {
            Some(0.0)
        } else {
            Some(-4.0)
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.01,
        "b07: gouged narrow branch walls by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Main 16x16 chamber interior must still be cleared
    let rem = sim.check_remaining(0.02, |x, y| {
        if x >= -10.0 && x <= 2.0 && y.abs() <= 6.0 {
            Some(-4.0)
        } else {
            None
        }
    });
    assert!(
        rem.max_remaining_mm <= 0.02,
        "b07: main chamber not cleared: max remaining {:.4} mm",
        rem.max_remaining_mm
    );
}
