//! Category L (cam-core portion) — Multi-op stock carryover & tool change accounting.
//! (Planner-level multi-tool grouping, opener-swap refusal, parting-cut-last, pinned order,
//!  and two-sided flip Setup A/B consistency live in `crates/engine/tests/cam_suite_engine.rs`.)

use cam_core::geom::{Bounds, P2};
use cam_core::model::{Stock, Toolpath};
use cam_core::ops::contour::{self, ContourRequest, Side};
use cam_core::ops::drill::{self, DrillRequest, PeckMode};
use cam_core::ops::face::{self, FaceRequest};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::Reach;

use crate::sim::{
    estimate_job, rect_region, settings_alu, tool_drill, tool_t1_o_flute_3175, StockSim,
};

#[test]
fn l05_multi_op_stock_carryover_5_ops() {
    // 60x44x10 manifold block:
    // 1. T1 face top (-0.5 mm)
    // 2. T1 rough pocket 36x24 to -5.0 mm (leaving 0.25 mm radial_stock)
    // 3. T1 finish pocket wall 36x24 to -5.0 mm (0.0 radial_stock)
    // 4. T2 drill 4 through-holes from the -5.0 mm pocket floor to -10.5 mm using Reach { surface: -5.0 }
    // 5. T1 outside contour 52x36 to -10.0 mm
    let t1 = tool_t1_o_flute_3175();
    let t2 = tool_drill("T2", 3.2, 16.0);
    let settings = settings_alu();

    let stock_bounds = Bounds::new(P2::new(-30.0, -22.0), P2::new(30.0, 22.0));
    let op_face = face::plan(&FaceRequest::new("l05-face", &t1, settings, stock_bounds, -0.5))
        .expect("face plans");

    let pocket_reg = rect_region(P2::new(0.0, 0.0), 36.0, 24.0);
    let mut pr = PocketRequest::new("l05-pocket-rough", &t1, settings, &pocket_reg, -5.0);
    pr.radial_stock = 0.25;
    pr.reach = Reach { surface: -0.5, clearance: 10.0, bottom: f64::NEG_INFINITY };
    let op_pr = pocket::plan(&pr).expect("rough pocket plans");

    let mut pf = ContourRequest::new("l05-pocket-finish", &t1, settings, &pocket_reg, Side::Inside, -5.0);
    pf.settings.stepdown = 5.0;
    pf.reach = Reach { surface: -0.5, clearance: 10.0, bottom: f64::NEG_INFINITY };
    let op_pf = contour::plan(&pf).expect("finish pocket wall plans");

    let holes = vec![
        P2::new(-10.0, -6.0),
        P2::new(10.0, -6.0),
        P2::new(10.0, 6.0),
        P2::new(-10.0, 6.0),
    ];
    let mut dr = DrillRequest::new("l05-drill-floor", &t2, settings, &holes, -10.5);
    dr.peck = Some(2.0);
    dr.peck_mode = PeckMode::FullRetract;
    dr.reach = Reach { surface: -5.0, clearance: 0.0, bottom: -10.0 };
    let op_dr = drill::plan(&dr).expect("floor holes drill plans");

    let part_od = rect_region(P2::new(0.0, 0.0), 52.0, 36.0);
    let mut cr = ContourRequest::new("l05-contour", &t1, settings, &part_od, Side::Outside, -10.0);
    cr.reach = Reach { surface: -0.5, clearance: 10.0, bottom: -10.0 };
    let op_od = contour::plan(&cr).expect("outer contour plans");

    let mut job = Toolpath::new(Stock::new([60.0, 44.0, 10.0], "aluminum_6061"), vec![t1, t2]);
    job.operations = vec![op_face, op_pr, op_pf, op_dr, op_od];

    let est = estimate_job(&job);
    assert_eq!(est.tool_changes, 2, "l05: T1 -> T2 -> T1 should be 2 tool changes");

    let mut sim = StockSim::new([60.0, 44.0, 10.0], 0.05);
    sim.run_job(&job);
    sim.assert_safe("l05");

    // Check top rim (between pocket 36x24 and OD 52x36) is cleanly faced to -0.50 +/- 0.02
    let rim_gouge = sim.check_gouge(0.015, |x, y| {
        if (x.abs() > 18.1 || y.abs() > 12.1) && x.abs() < 25.9 && y.abs() < 17.9 {
            Some(-0.50)
        } else {
            None
        }
    });
    assert!(
        rim_gouge.max_gouge_mm <= 0.015,
        "l05: top rim gouged below -0.50 mm by {:.4} mm at {:?}",
        rim_gouge.max_gouge_mm,
        rim_gouge.worst_at
    );

    // Check pocket floor at -5.00 +/- 0.02 (away from holes and corners)
    let z_floor = sim.height_at(0.0, 0.0).unwrap();
    assert!(
        (z_floor - (-5.0)).abs() <= 0.02,
        "l05: pocket floor center z={z_floor:.4}, expected -5.00"
    );

    // Check all 4 floor holes went through to -10.0
    for h in &holes {
        let z = sim.height_at(h.x, h.y).unwrap();
        assert!(z <= -9.95, "l05: floor hole {:?} not drilled through: z={z:.3}", h);
    }
}
