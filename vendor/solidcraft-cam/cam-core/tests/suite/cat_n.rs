//! Category N — Motion Efficiency / Speed
//! (no origin detours, direct low retract links, pocket ring staying down, minimal air travel,
//!  single-lap finish, and baseline cycle time reporting via `estimate.rs`).

use cam_core::entry::EntryMode;
use cam_core::geom::{Bounds, P2};
use cam_core::model::{Segment, Stock, Toolpath};
use cam_core::ops::adaptive::{self, AdaptiveRequest};
use cam_core::ops::bore::{self, BoreRequest, Hole};
use cam_core::ops::contour::{self, ContourRequest, Side, Tabs};
use cam_core::ops::deburr::{self, DeburrRequest};
use cam_core::ops::drill::{self, DrillRequest};
use cam_core::ops::finish::{self, FinishRequest};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::rough3d::{self, Rough3DRequest};
use cam_core::region::Region;
use cam_core::surface::HeightMap;

use crate::sim::{
    circle_loop, estimate_job, rect_region, rounded_rect_loop, settings_alu, tool_ball, tool_drill,
    tool_t1_o_flute_3175, tool_t6_chamfer_90, StockSim, ToolEnvelope,
};

#[test]
fn n01_no_origin_detour_between_ops() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();

    // Both features far from stock origin (0, 0)
    let p_reg = rect_region(P2::new(22.0, 16.0), 14.0, 10.0);
    let op_pocket = pocket::plan(&PocketRequest::new("n01-pocket", &tool, settings, &p_reg, -4.0))
        .expect("pocket plans");
    let op_bore = bore::plan(&BoreRequest::new(
        "n01-bore",
        &tool,
        settings,
        &[Hole::new(P2::new(34.0, 18.0), 8.0)],
        -4.0,
    ))
    .expect("bore plans");

    let mut job = Toolpath::new(Stock::new([90.0, 60.0, 8.0], "aluminum_6061"), vec![tool]);
    job.operations = vec![op_pocket, op_bore];

    let mut sim = StockSim::new([90.0, 60.0, 8.0], 0.05);
    sim.run_job(&job);
    sim.assert_safe("n01");

    assert_eq!(
        sim.metrics.origin_detour_count, 0,
        "n01: detected {} unnecessary rapid detour(s) to stock origin (0, 0)!",
        sim.metrics.origin_detour_count
    );
}

#[test]
fn n02_direct_low_retract_links_between_nearby_features() {
    let drill_tool = tool_drill("T2", 3.175, 16.0);
    let mut settings = settings_alu();
    settings.safe_z = 2.0;
    settings.retract_z = 10.0;

    let holes: Vec<P2> = (0..6).map(|i| P2::new(-20.0 + i as f64 * 8.0, 0.0)).collect();
    let op = drill::plan(&DrillRequest::new("n02-drill", &drill_tool, settings, &holes, -6.0))
        .expect("6-hole drill plans");

    // Between hole 1 and hole 6, inter-hole rapids MUST stay at safe_z (2.0), NOT retract_z (10.0)!
    let mut high_inter_hole_retracts = 0usize;
    let mut inside_ops = false;
    for (i, seg) in op.segments.iter().enumerate() {
        let to = seg.to();
        if to[2] < -1.0 {
            inside_ops = true;
        }
        // Ignore the very first opening rapid and the very last closing rapid of the op
        if inside_ops && i + 1 < op.segments.len() {
            if matches!(seg, Segment::Rapid { .. }) && to[2] > settings.safe_z + 0.5 {
                high_inter_hole_retracts += 1;
            }
        }
    }
    assert_eq!(
        high_inter_hole_retracts, 0,
        "n02: {high_inter_hole_retracts} inter-hole rapid(s) lifted above safe_z={:.1} mm to retract_z={:.1} mm!",
        settings.safe_z,
        settings.retract_z
    );

    let mut sim = StockSim::new([60.0, 20.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&drill_tool));
    sim.assert_safe("n02");

    // Minimum Z rapid travel for 6 holes (6 lifts from -6 to +2 = 48 mm, plus end retract 2->10 = 8 mm, plus initial approach)
    assert!(
        sim.metrics.rapid_z_mm <= 85.0,
        "n02: excessive rapid Z travel {:.1} mm for 6 nearby holes (expected <= 85 mm)",
        sim.metrics.rapid_z_mm
    );
}

#[test]
fn n03_pocket_concentric_rings_stay_down_no_lifts() {
    // Annular rectangular moat: 40x30 pocket with 12x8 island, 2 Z-levels (stepdown 2.0, depth -4.0)
    // Austin's bracket moat case: concentric rings MUST step over at depth without retracting per ring!
    let tool = tool_t1_o_flute_3175();
    let mut settings = settings_alu();
    settings.stepdown = 2.0;
    settings.stepover = 1.2;

    let outer = rect_region(P2::new(0.0, 0.0), 40.0, 30.0);
    let island = rect_region(P2::new(0.0, 0.0), 12.0, 8.0);
    let moat = outer.difference(&island).expect("moat");

    let op = pocket::plan(&PocketRequest::new("n03-moat", &tool, settings, &moat, -4.0))
        .expect("annular moat plans");

    let mut sim = StockSim::new([52.0, 42.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("n03");

    // 2 Z-levels -> at most 4 retracts total (1 per level + end); per-ring lifts would be 10-20+!
    assert!(
        sim.metrics.retract_count <= 4,
        "n03: annular moat pocket lifted to safe_z {} times across 2 Z-levels (expected <= 4 — rings are lifting instead of stepping over at depth!)",
        sim.metrics.retract_count
    );
}

#[test]
fn n04_minimal_air_travel_ratio() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let pocket_reg = rect_region(P2::new(0.0, 0.0), 34.0, 24.0);
    let outer_reg = Region::new(vec![rounded_rect_loop(P2::new(0.0, 0.0), 48.0, 36.0, 3.0, 8)]);

    let op_p = pocket::plan(&PocketRequest::new("n04-pocket", &tool, settings, &pocket_reg, -4.0))
        .expect("pocket plans");
    let op_c = contour::plan(&ContourRequest::new("n04-contour", &tool, settings, &outer_reg, Side::Outside, -6.0))
        .expect("contour plans");

    let mut job = Toolpath::new(Stock::new([60.0, 48.0, 6.0], "aluminum_6061"), vec![tool]);
    job.operations = vec![op_p, op_c];

    let mut sim = StockSim::new([60.0, 48.0, 6.0], 0.05);
    sim.run_job(&job);
    sim.assert_safe("n04");

    let air_ratio = sim.metrics.air_cut_ratio();
    assert!(
        air_ratio <= 0.15,
        "n04: air-cutting feed ratio {:.1}% exceeds 15% limit (engaged={:.1} mm, air={:.1} mm)",
        air_ratio * 100.0,
        sim.metrics.cut_engaged_mm,
        sim.metrics.cut_air_mm
    );
    let total_cut = sim.metrics.cut_engaged_mm + sim.metrics.cut_air_mm;
    assert!(
        sim.metrics.rapid_mm <= 0.50 * total_cut,
        "n04: rapid travel {:.1} mm exceeds 50% of cut length {:.1} mm",
        sim.metrics.rapid_mm,
        total_cut
    );
}

#[test]
fn n05_finishing_cuts_wall_once_no_repeated_air_laps() {
    let flat = tool_t1_o_flute_3175();
    let t6 = tool_t6_chamfer_90();
    let mut settings = settings_alu();
    settings.stepdown = 6.0; // single full-depth finish pass

    let rect = rect_region(P2::new(0.0, 0.0), 40.0, 30.0);
    let perim_part = 2.0 * (40.0 + 30.0); // 140 mm
    // Offset outside perimeter is approx 140 + 2*pi*1.5875 = 150 mm
    let perim_contour = perim_part + 2.0 * std::f64::consts::PI * flat.radius();

    let mut creq = ContourRequest::new("n05-contour-fin", &flat, settings, &rect, Side::Outside, -6.0);
    creq.overlap = 0.5;
    creq.entry = EntryMode::Ramp;
    creq.ramp_angle_deg = 5.0; // ramp length for 6 mm at 5° is ~68.6 mm
    creq.material = "aluminum_6061".to_string();
    let op_c = contour::plan(&creq).expect("finish contour plans");
    let ramp_len = 6.0 / 5.0_f64.to_radians().tan();
    let max_contour_len = 1.15 * perim_contour + 0.5 + ramp_len + 10.0;
    assert!(
        op_c.feed_length() <= max_contour_len,
        "n05: contour finish feed_length {:.1} mm > {max_contour_len:.1} mm (repeated air lap at depth!)",
        op_c.feed_length()
    );

    let rims = vec![rect.loops()[0].clone()];
    let mut dreq = DeburrRequest::new("n05-deburr", &t6, settings, &rims, 0.50);
    dreq.entry = EntryMode::Ramp;
    dreq.material = "aluminum_6061".to_string();
    let op_d = deburr::plan(&dreq).expect("deburr plans").operation;
    assert!(
        op_d.feed_length() <= 1.20 * perim_part,
        "n05: deburr feed_length {:.1} mm > {:.1} mm (1.20x perimeter — repeated air lap!)",
        op_d.feed_length(),
        1.20 * perim_part
    );
}

#[test]
fn n06_baseline_cycle_time_report() {
    let flat = tool_t1_o_flute_3175();
    let ball = tool_ball("T3", 3.175);
    let drill_t = tool_drill("T2", 3.2, 16.0);
    let settings = settings_alu();

    // 1. Tabbed plate (50x34x6)
    let plate_poly = rounded_rect_loop(P2::new(0.0, 0.0), 50.0, 34.0, 4.0, 10);
    let plate_reg = Region::new(vec![plate_poly]);
    let mut cr = ContourRequest::new("plate", &flat, settings, &plate_reg, Side::Outside, -6.0);
    cr.tabs = Some(Tabs::new(4, 5.0, 1.5));
    let mut j_plate = Toolpath::new(Stock::new([66.0, 50.0, 6.0], "aluminum_6061"), vec![flat.clone()]);
    j_plate.operations.push(contour::plan(&cr).unwrap());

    // 2. Pocket with island (46x30x5)
    let p_moat = rect_region(P2::new(0.0, 0.0), 46.0, 30.0)
        .difference(&rect_region(P2::new(0.0, 0.0), 14.0, 10.0))
        .unwrap();
    let mut j_moat = Toolpath::new(Stock::new([60.0, 44.0, 10.0], "aluminum_6061"), vec![flat.clone()]);
    j_moat.operations.push(pocket::plan(&PocketRequest::new("moat", &flat, settings, &p_moat, -5.0)).unwrap());

    // 3. Adaptive pocket (44x32x6)
    let adapt_reg = rect_region(P2::new(0.0, 0.0), 44.0, 32.0);
    let mut ar = AdaptiveRequest::new("adapt", &flat, settings, &adapt_reg, -6.0);
    ar.axial_depth = Some(6.0);
    let mut j_adapt = Toolpath::new(Stock::new([58.0, 46.0, 8.0], "aluminum_6061"), vec![flat.clone()]);
    j_adapt.operations.push(adaptive::plan(&ar).unwrap());

    // 4. 3D dome (rough3d + parallel)
    let bounds = Bounds::new(P2::new(-18.0, -18.0), P2::new(18.0, 18.0));
    let map = HeightMap::from_fn(bounds, 0.25, |x, y| {
        let r2 = x * x + y * y;
        if r2 <= 196.0 { (-17.25 + (264.0625 - r2).max(0.0).sqrt()).max(-9.0) } else { -9.0 }
    });
    let mut r3 = Rough3DRequest::new("r3d", &flat, settings, &map, -9.0);
    r3.stock_to_leave = 0.4;
    r3.axial_depth = Some(2.5);
    let (op_r3, _) = rough3d::plan(&r3).unwrap();
    let mut ps = settings;
    ps.stepover = 0.4;
    let (op_par, _) = finish::plan_parallel(&FinishRequest::new("par", &ball, ps, &map, -9.0)).unwrap();
    let mut j_dome = Toolpath::new(Stock::new([36.0, 36.0, 12.0], "aluminum_6061"), vec![flat.clone(), ball.clone()]);
    j_dome.operations = vec![op_r3, op_par];

    // 5. Rocket bulkhead (drill + bore + contour)
    let holes: Vec<P2> = (0..6).map(|k| {
        let a = k as f64 * std::f64::consts::FRAC_PI_3;
        P2::new(21.0 * a.cos(), 21.0 * a.sin())
    }).collect();
    let mut j_bulk = Toolpath::new(Stock::new([66.0, 66.0, 6.0], "aluminum_6061"), vec![drill_t.clone(), flat.clone()]);
    j_bulk.operations = vec![
        drill::plan(&DrillRequest::new("dr", &drill_t, settings, &holes, -6.5)).unwrap(),
        bore::plan(&BoreRequest::new("bo", &flat, settings, &[Hole::new(P2::new(0.0, 0.0), 10.0)], -6.0)).unwrap(),
        contour::plan(&ContourRequest::new("od", &flat, settings, &Region::new(vec![circle_loop(P2::new(0.0, 0.0), 27.0, 96)]), Side::Outside, -6.0)).unwrap(),
    ];

    let parts = [
        ("n06_plate_tabbed", j_plate),
        ("n06_pocket_island", j_moat),
        ("n06_adaptive_pocket", j_adapt),
        ("n06_3d_dome_rough_finish", j_dome),
        ("n06_rocket_bulkhead_lite", j_bulk),
    ];
    for (name, job) in &parts {
        let est = estimate_job(job);
        assert!(
            est.total_seconds.is_finite() && est.total_seconds > 1.0 && est.total_seconds < 7200.0,
            "n06: implausible estimated time for {name}: {:.2}s",
            est.total_seconds
        );
        println!(
            "CYCLE_TIME_BASELINE: {name} total={:.1}s ({}) cut={:.1}s rapid={:.1}s corner={:.1}s changes={}",
            est.total_seconds,
            est.clock(),
            est.cut_seconds,
            est.rapid_seconds,
            est.corner_seconds,
            est.tool_changes
        );
    }
}

#[test]
fn n07_phase3_speed_optimizations_locked() {
    let flat = tool_t1_o_flute_3175();
    let ball = tool_ball("T3", 3.175);
    let settings = settings_alu();

    // 1. Lock in 3D dome rough3d + parallel cycle-time & rapid-travel gains (was 1599.8s / 122.8s rapid).
    let bounds = Bounds::new(P2::new(-18.0, -18.0), P2::new(18.0, 18.0));
    let map = HeightMap::from_fn(bounds, 0.25, |x, y| {
        let r2 = x * x + y * y;
        if r2 <= 196.0 {
            (-17.25 + (264.0625 - r2).max(0.0).sqrt()).max(-9.0)
        } else {
            -9.0
        }
    });
    let mut r3 = Rough3DRequest::new("n07-r3d", &flat, settings, &map, -9.0);
    r3.stock_to_leave = 0.4;
    r3.axial_depth = Some(2.5);
    let (op_r3, _) = rough3d::plan(&r3).expect("rough3d plans");

    let mut ps = settings;
    ps.stepover = 0.4;
    let (op_par, _) = finish::plan_parallel(&FinishRequest::new("n07-par", &ball, ps, &map, -9.0))
        .expect("parallel plans");

    let mut job = Toolpath::new(
        Stock::new([36.0, 36.0, 12.0], "aluminum_6061"),
        vec![flat.clone(), ball.clone()],
    );
    job.operations = vec![op_r3.clone(), op_par.clone()];
    let est = estimate_job(&job);
    assert!(
        est.total_seconds <= 750.0,
        "n07: 3D dome total cycle time regressed to {:.1}s (Phase 3 locked <= 750s, pre-P3 was 1599.8s)",
        est.total_seconds
    );
    assert!(
        est.rapid_seconds <= 30.0,
        "n07: 3D dome rapid time regressed to {:.1}s (Phase 3 locked <= 30s, pre-P3 was 122.8s)",
        est.rapid_seconds
    );
    let r3_rapids = op_r3
        .segments
        .iter()
        .filter(|s| matches!(s, cam_core::model::Segment::Rapid { .. }))
        .count();
    assert!(
        r3_rapids <= 100,
        "n07: rough3d rapid count regressed to {r3_rapids} (locked <= 100, pre-P3 was 552)"
    );

    // 2. Lock in waterline direct Z-step transitions (no safe_z lift per Z-level) & arc fitting.
    let mut wl_set = settings;
    wl_set.stepdown = 0.50;
    let (op_wl, wl_rep) =
        finish::plan_waterline(&FinishRequest::new("n07-wl", &ball, wl_set, &map, -9.0))
            .expect("waterline plans");
    assert!(wl_rep.rings >= 10, "n07: expected >= 10 waterline rings, got {}", wl_rep.rings);
    let mut sim_wl = StockSim::new([36.0, 36.0, 12.0], 0.05);
    sim_wl.run_op(&op_wl, &ToolEnvelope::from_tool(&ball));
    sim_wl.assert_safe("n07-wl");
    assert!(
        sim_wl.metrics.retract_count <= 2,
        "n07: waterline needlessly retracted {} times across {} convex Z-levels (locked <= 2)",
        sim_wl.metrics.retract_count,
        wl_rep.rings
    );
    let wl_arcs = op_wl
        .segments
        .iter()
        .filter(|s| matches!(s, cam_core::model::Segment::Arc { .. }))
        .count();
    assert!(
        wl_arcs >= 10,
        "n07: waterline should fit circular G2/G3 arcs on dome rings, found only {wl_arcs}"
    );
}
