//! Category C — 3D Relief / Surfacing (rough3d, finish waterline/parallel/pencil, steep vs shallow, ball/bull tools).

use cam_core::geom::{Bounds, P2};
use cam_core::ops::finish::{self, FinishRequest};
use cam_core::ops::rough3d::{self, Rough3DRequest};
use cam_core::surface::HeightMap;

use crate::sim::{settings_alu, tool_ball, tool_bull, tool_t1_o_flute_3175, StockSim, ToolEnvelope};

fn dome_z(x: f64, y: f64) -> f64 {
    // R14 hemisphere dome: crown at Z = -1.0, base floor at Z = -9.0 (height 8 mm -> sphere R = 16.25 mm)
    let r2 = x * x + y * y;
    let r_base = 14.0_f64;
    let h = 8.0_f64;
    let rs = (r_base * r_base + h * h) / (2.0 * h); // 16.25
    let zc = -1.0 - rs;
    if r2 <= r_base * r_base {
        (zc + (rs * rs - r2).max(0.0).sqrt()).max(-9.0)
    } else {
        -9.0
    }
}

#[test]
fn c01_rough3d_hemisphere_dome() {
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let bounds = Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0));
    let map = HeightMap::from_fn(bounds, 0.20, dome_z);

    let mut req = Rough3DRequest::new("c01-rough3d", &tool, settings, &map, -9.0);
    req.stock_to_leave = 0.40;
    req.axial_depth = Some(2.0);
    let (op, report) = rough3d::plan(&req).expect("rough3d dome plans");
    assert!(report.levels >= 3, "c01: expected >= 3 roughing levels, got {}", report.levels);

    let mut sim = StockSim::new([40.0, 40.0, 12.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("c01");

    // Must never gouge the dome OR violate stock_to_leave (allow 0.10 mm grid/sampling slack on 0.40 mm stock)
    let gouge_part = sim.check_gouge(0.01, |x, y| Some(dome_z(x, y)));
    assert!(
        gouge_part.max_gouge_mm <= 0.01,
        "c01: rough3d gouged the finished dome by {:.4} mm at {:?}",
        gouge_part.max_gouge_mm,
        gouge_part.worst_at
    );
    let gouge_allowance = sim.check_gouge(0.10, |x, y| Some((dome_z(x, y) + 0.40).min(0.0)));
    assert!(
        gouge_allowance.max_gouge_mm <= 0.10,
        "c01: rough3d violated 0.40 mm stock_to_leave by {:.4} mm at {:?}",
        gouge_allowance.max_gouge_mm,
        gouge_allowance.worst_at
    );

    // Must actually remove >= 65% of the roughable waste volume above dome+allowance
    let mut roughable = 0.0;
    let mut removed = 0.0;
    for j in 0..sim.ny {
        for i in 0..sim.nx {
            let (x, y) = sim.cell_xy(i, j);
            if x.abs() <= 17.5 && y.abs() <= 17.5 {
                let target = (dome_z(x, y) + 0.40).min(0.0);
                roughable += -target;
                removed += -sim.z[j * sim.nx + i];
            }
        }
    }
    let pct = 100.0 * removed / roughable.max(1e-6);
    assert!(
        pct >= 65.0,
        "c01: rough3d removed only {pct:.1}% of roughable waste (expected >= 65%)"
    );
}

#[test]
fn c02_waterline_steep_boss_ball_tool() {
    let tool = tool_ball("T3", 3.175);
    let mut settings = settings_alu();
    settings.stepdown = 0.40;
    let bounds = Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0));

    // Steep truncated cone: base R14 at z=-8.0, top R8 at z=-1.0 (slope = 7/6 -> ~49.4°..75°: let's make 75°!)
    // At 75°, tan(75°) = 3.732, over height 7 mm -> dr = 7/3.732 = 1.876 mm -> top R = 12.124, base R = 14.0
    let steep_cone = |x: f64, y: f64| -> f64 {
        let r = x.hypot(y);
        let r_top = 12.0;
        let r_base = 14.0;
        if r <= r_top {
            -1.0
        } else if r <= r_base {
            -1.0 - 7.0 * (r - r_top) / (r_base - r_top)
        } else {
            -8.0
        }
    };
    let map = HeightMap::from_fn(bounds, 0.15, steep_cone);
    let req = FinishRequest::new("c02-waterline", &tool, settings, &map, -8.0);
    let (op, report) = finish::plan_waterline(&req).expect("waterline plans");
    assert!(report.rings >= 10, "c02: expected >= 10 waterline rings, got {}", report.rings);

    let mut sim = StockSim::new([40.0, 40.0, 10.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("c02");

    // Gouge check against true analytical cone
    let gouge = sim.check_gouge(0.03, |x, y| Some(steep_cone(x, y)));
    assert!(
        gouge.max_gouge_mm <= 0.03,
        "c02: waterline gouged steep cone by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Steep wall (r in 12.2..13.8) should be finished cleanly
    let rem = sim.check_remaining(0.15, |x, y| {
        let r = x.hypot(y);
        if r > 12.2 && r < 13.8 {
            Some(steep_cone(x, y))
        } else {
            None
        }
    });
    assert!(
        rem.p95_remaining_mm <= 0.15,
        "c02: steep cone wall p95 remaining stock {:.4} mm > 0.15 mm (max {:.4} at {:?})",
        rem.p95_remaining_mm,
        rem.max_remaining_mm,
        rem.worst_at
    );
}

#[test]
fn c03_parallel_shallow_wave_ball_tool() {
    let tool = tool_ball("T3", 3.175);
    let mut settings = settings_alu();
    settings.stepover = 0.30;
    let bounds = Bounds::new(P2::new(-18.0, -18.0), P2::new(18.0, 18.0));

    // Smooth gentle cosine wave: Z in [-4.5, -1.0], max slope = 1.75 * pi/18 = 0.305 (< 17°)
    let wave = |x: f64, y: f64| -> f64 {
        -2.75 + 1.25 * (x * std::f64::consts::PI / 18.0).cos() * (y * std::f64::consts::PI / 18.0).cos()
    };
    let map = HeightMap::from_fn(bounds, 0.15, wave);
    let req = FinishRequest::new("c03-parallel", &tool, settings, &map, -5.0);
    let (op, report) = finish::plan_parallel(&req).expect("parallel finish plans");

    assert!(
        report.links > report.retracts,
        "c03: expected continuous surface linking (links={} <= retracts={})",
        report.links,
        report.retracts
    );

    let mut sim = StockSim::new([36.0, 36.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("c03");

    let gouge = sim.check_gouge(0.025, |x, y| Some(wave(x, y)));
    assert!(
        gouge.max_gouge_mm <= 0.025,
        "c03: parallel finish gouged shallow wave by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Interior (away from border by tool radius) must be finished tightly
    let rem = sim.check_remaining(0.06, |x, y| {
        if x.abs() <= 14.5 && y.abs() <= 14.5 {
            Some(wave(x, y))
        } else {
            None
        }
    });
    assert!(
        rem.p95_remaining_mm <= 0.06,
        "c03: parallel finish p95 remaining {:.4} mm > 0.06 mm (max {:.4} at {:?})",
        rem.p95_remaining_mm,
        rem.max_remaining_mm,
        rem.worst_at
    );
}

#[test]
fn c04_steep_vs_shallow_combined_finish() {
    let flat = tool_t1_o_flute_3175();
    let ball = tool_ball("T3", 3.175);
    let bounds = Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0));

    // Fairing: shallow crown (r <= 10, slope ~15°) + steep skirt (r in 10..12, 74° drop to -8.0)
    let fairing = |x: f64, y: f64| -> f64 {
        let r = x.hypot(y);
        if r <= 10.0 {
            -1.0 - 0.15 * (r * r) / 10.0 // drops from -1.0 to -2.5 over 10 mm
        } else if r <= 12.0 {
            -2.5 - 5.5 * (r - 10.0) / 2.0 // steep drop -2.5 -> -8.0 over 2 mm (~70°)
        } else {
            -8.0
        }
    };
    let map = HeightMap::from_fn(bounds, 0.15, fairing);

    let mut r_req = Rough3DRequest::new("c04-rough", &flat, settings_alu(), &map, -8.0);
    r_req.stock_to_leave = 0.30;
    r_req.axial_depth = Some(2.0);
    let (op_rough, _) = rough3d::plan(&r_req).expect("rough3d fairing plans");

    let mut wl_set = settings_alu();
    wl_set.stepdown = 0.40;
    let (op_wl, _) = finish::plan_waterline(&FinishRequest::new("c04-wl", &ball, wl_set, &map, -8.0))
        .expect("waterline plans");

    let mut par_set = settings_alu();
    par_set.stepover = 0.35;
    let (op_par, _) = finish::plan_parallel(&FinishRequest::new("c04-par", &ball, par_set, &map, -8.0))
        .expect("parallel plans");

    let mut sim = StockSim::new([40.0, 40.0, 10.0], 0.05);
    sim.run_op(&op_rough, &ToolEnvelope::from_tool(&flat));
    sim.run_op(&op_wl, &ToolEnvelope::from_tool(&ball));
    sim.run_op(&op_par, &ToolEnvelope::from_tool(&ball));
    sim.assert_safe("c04");

    let gouge = sim.check_gouge(0.03, |x, y| Some(fairing(x, y)));
    assert!(
        gouge.max_gouge_mm <= 0.03,
        "c04: combined steep+shallow finish gouged fairing by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Check shallow crown (r <= 9.0) AND steep skirt (r in 10.2..11.8)
    let rem_shallow = sim.check_remaining(0.08, |x, y| {
        if x.hypot(y) <= 9.0 {
            Some(fairing(x, y))
        } else {
            None
        }
    });
    let rem_steep = sim.check_remaining(0.15, |x, y| {
        let r = x.hypot(y);
        if r >= 10.2 && r <= 11.8 {
            Some(fairing(x, y))
        } else {
            None
        }
    });
    assert!(
        rem_shallow.p95_remaining_mm <= 0.08,
        "c04: shallow crown p95 remaining {:.4} mm > 0.08 mm",
        rem_shallow.p95_remaining_mm
    );
    assert!(
        rem_steep.p95_remaining_mm <= 0.15,
        "c04: steep skirt p95 remaining {:.4} mm > 0.15 mm",
        rem_steep.p95_remaining_mm
    );
}

#[test]
fn c05_bull_nose_3d_surfacing() {
    let bull = tool_bull("T4", 4.0, 1.0); // Ø4.0 bull nose with R1.0 corner
    let mut settings = settings_alu();
    settings.stepover = 0.40;
    let bounds = Bounds::new(P2::new(-18.0, -18.0), P2::new(18.0, 18.0));

    // Concave spherical dish: radius R25 centered at (0,0,20) -> Z = 20 - sqrt(25^2 - r^2) - 25 = -5 at center, rising to -1
    let dish = |x: f64, y: f64| -> f64 {
        let r2 = x * x + y * y;
        let z = 20.0 - (625.0 - r2.min(225.0)).sqrt();
        z.min(-1.0)
    };
    let map = HeightMap::from_fn(bounds, 0.15, dish);
    let (op, _) = finish::plan_parallel(&FinishRequest::new("c05-bull", &bull, settings, &map, -6.0))
        .expect("bull nose parallel finish plans");

    let mut sim = StockSim::new([36.0, 36.0, 8.0], 0.05);
    sim.run_op(&op, &ToolEnvelope::from_tool(&bull));
    sim.assert_safe("c05");

    let gouge = sim.check_gouge(0.025, |x, y| Some(dish(x, y)));
    assert!(
        gouge.max_gouge_mm <= 0.025,
        "c05: bull nose gouged concave dish by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    let rem = sim.check_remaining(0.08, |x, y| {
        if x.hypot(y) <= 12.0 {
            Some(dish(x, y))
        } else {
            None
        }
    });
    assert!(
        rem.p95_remaining_mm <= 0.08,
        "c05: bull nose p95 remaining {:.4} mm > 0.08 mm",
        rem.p95_remaining_mm
    );
}

#[test]
fn c06_pencil_finish_internal_fillet() {
    let big_ball = tool_ball("T4", 6.0); // R = 3.0 leaves material in R1.6 fillet
    let small_ball = tool_ball("T3", 3.175); // R = 1.5875 reaches into R1.6 fillet
    let bounds = Bounds::new(P2::new(-18.0, -18.0), P2::new(18.0, 18.0));

    // Step with concave R1.6 fillet at x = 0 between floor z=-5.0 (x < 0) and wall z=-1.0 (x > 1.6)
    let fillet_step = |x: f64, _y: f64| -> f64 {
        let rf = 1.6_f64;
        if x <= 0.0 {
            -5.0
        } else if x < rf {
            // Circular fillet center at (0, -5 + rf) = (0, -3.4), bottom tangent at (0, -5)
            -5.0 + rf - (rf * rf - x * x).max(0.0).sqrt()
        } else {
            -1.0
        }
    };
    let map = HeightMap::from_fn(bounds, 0.15, fillet_step);

    let mut par_set = settings_alu();
    par_set.stepover = 0.50;
    let (op_big, _) = finish::plan_parallel(&FinishRequest::new("c06-big", &big_ball, par_set, &map, -5.0))
        .expect("big ball parallel plans");

    let mut pen_req = FinishRequest::new("c06-pencil", &small_ball, settings_alu(), &map, -5.0);
    pen_req.pencil_min_mm = Some(0.03);
    let (op_pencil, pen_rep) = finish::plan_pencil(&pen_req).expect("pencil finish plans");
    assert!(
        pen_rep.passes > 0 && pen_rep.length_mm > 5.0,
        "c06: pencil finish found no concave fillet passes (passes={}, len={:.2})",
        pen_rep.passes,
        pen_rep.length_mm
    );

    let mut sim = StockSim::new([36.0, 36.0, 8.0], 0.05);
    sim.run_op(&op_big, &ToolEnvelope::from_tool(&big_ball));
    let before = sim.check_remaining(0.02, |x, y| {
        if x >= -0.2 && x <= 1.4 && y.abs() <= 12.0 {
            Some(fillet_step(x, y))
        } else {
            None
        }
    });

    sim.run_op(&op_pencil, &ToolEnvelope::from_tool(&small_ball));
    sim.assert_safe("c06");
    let after = sim.check_remaining(0.02, |x, y| {
        if x >= -0.2 && x <= 1.4 && y.abs() <= 12.0 {
            Some(fillet_step(x, y))
        } else {
            None
        }
    });

    let gouge = sim.check_gouge(0.03, |x, y| Some(fillet_step(x, y)));
    assert!(
        gouge.max_gouge_mm <= 0.03,
        "c06: pencil pass gouged fillet by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );
    assert!(
        after.p95_remaining_mm < before.p95_remaining_mm * 0.70,
        "c06: pencil pass did not meaningfully clean fillet (before p95={:.3} mm -> after p95={:.3} mm)",
        before.p95_remaining_mm,
        after.p95_remaining_mm
    );
}
