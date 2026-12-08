//! Category I — Rocket-Component-Style Parts
//! (nose cone, swept beveled fin, avionics bulkhead, motor mount centering ring, motor retainer).

use std::f64::consts::PI;

use cam_core::direction::DirectionPolicy;
use cam_core::geom::{Bounds, P2};
use cam_core::model::{Stock, Toolpath};
use cam_core::ops::bore::{self, BoreRequest, Hole};
use cam_core::ops::contour::{self, ContourRequest, Side, Tabs};
use cam_core::ops::deburr::{self, DeburrRequest};
use cam_core::ops::drill::{self, DrillRequest, PeckMode};
use cam_core::ops::finish::{self, FinishRequest};
use cam_core::ops::orbit::{self, Mouth, OrbitRequest};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::rough3d::{self, Rough3DRequest};
use cam_core::ops::thread_mill::{self, Handedness, ThreadKind, ThreadMillRequest};
use cam_core::ops::undercut::{self, GrooveSide, RadialGrooveRequest};
use cam_core::ops::Reach;
use cam_core::region::Region;
use cam_core::surface::HeightMap;
use cam_core::tool::Tool;

use crate::sim::{
    circle_loop, estimate_job, rect_region, settings_alu, signed_dist_polygon, tool_ball,
    tool_cone, tool_drill, tool_t1_o_flute_3175, tool_t6_chamfer_90, DexelSim, StockSim,
    ToolEnvelope,
};

/// Tangent-ogive half-nose-cone plug (split longitudinally along Z=-16 floor):
/// Length L = 70 mm (x in [-35, +35]), base radius R = 16 mm at x = -35, tip at x = +35.
pub fn nose_cone_z(x: f64, y: f64) -> f64 {
    let l = 70.0_f64;
    let r_base = 16.0_f64;
    let floor = -16.0_f64;
    if x < -35.0 || x > 35.0 {
        return floor;
    }
    // Distance from nose tip (u = 0 at tip x=+35, u = L at base x=-35)
    let u = 35.0 - x;
    let rho = (r_base * r_base + l * l) / (2.0 * r_base);
    let r_x = ((rho * rho - (l - u) * (l - u)).max(0.0).sqrt() + r_base - rho).max(0.0);
    if y.abs() <= r_x {
        let h = (r_x * r_x - y * y).max(0.0).sqrt();
        (floor + h).min(-0.5)
    } else {
        floor
    }
}

#[test]
fn i01_rocket_nose_cone_3d_revolve() {
    let flat = tool_t1_o_flute_3175();
    let ball = tool_ball("T3", 3.175);
    let bounds = Bounds::new(P2::new(-38.0, -20.0), P2::new(38.0, 20.0));
    let map = HeightMap::from_fn(bounds, 0.25, nose_cone_z);

    let mut r_req = Rough3DRequest::new("i01-rough3d", &flat, settings_alu(), &map, -16.0);
    r_req.stock_to_leave = 0.35;
    r_req.axial_depth = Some(3.0);
    let (op_rough, _) = rough3d::plan(&r_req).expect("nose cone rough3d plans");

    let mut wl_set = settings_alu();
    wl_set.stepdown = 0.80;
    let (op_wl, _) =
        finish::plan_waterline(&FinishRequest::new("i01-waterline", &ball, wl_set, &map, -16.0))
            .expect("nose cone waterline plans");

    let mut par_set = settings_alu();
    par_set.stepover = 0.50;
    let (op_par, _) =
        finish::plan_parallel(&FinishRequest::new("i01-parallel", &ball, par_set, &map, -16.0))
            .expect("nose cone parallel plans");

    let mut job = Toolpath::new(Stock::new([76.0, 40.0, 18.0], "aluminum_6061"), vec![flat.clone(), ball.clone()]);
    job.operations = vec![op_rough.clone(), op_wl.clone(), op_par.clone()];
    let est = estimate_job(&job);
    println!(
        "CYCLE_TIME_BASELINE: i01_rocket_nose_cone total={:.1}s ({}) cut={:.1}s corner={:.1}s",
        est.total_seconds,
        est.clock(),
        est.cut_seconds,
        est.corner_seconds
    );

    let mut sim = StockSim::new([76.0, 40.0, 18.0], 0.05);
    sim.run_op(&op_rough, &ToolEnvelope::from_tool(&flat));
    sim.run_op(&op_wl, &ToolEnvelope::from_tool(&ball));
    sim.run_op(&op_par, &ToolEnvelope::from_tool(&ball));
    sim.assert_safe("i01");

    let gouge = sim.check_gouge(0.035, |x, y| Some(nose_cone_z(x, y)));
    assert!(
        gouge.max_gouge_mm <= 0.035,
        "i01: nose cone gouged by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Check remaining stock over the ogive body interior
    let rem = sim.check_remaining(0.15, |x, y| {
        if x >= -32.0 && x <= 30.0 && y.abs() <= 14.0 && nose_cone_z(x, y) > -15.0 {
            Some(nose_cone_z(x, y))
        } else {
            None
        }
    });
    assert!(
        rem.p95_remaining_mm <= 0.15,
        "i01: nose cone p95 remaining stock {:.4} mm > 0.15 mm (max {:.4} at {:?})",
        rem.p95_remaining_mm,
        rem.max_remaining_mm,
        rem.worst_at
    );
}

#[test]
fn i02_rocket_swept_fin_thin_beveled() {
    let flat = tool_t1_o_flute_3175();
    let ball = tool_ball("T3", 3.175);
    let settings = settings_alu();

    // Swept trapezoidal rocket fin (thickness 3.0 mm):
    // Root chord along y = -18 from x = -27.5 to +27.5 (55 mm)
    // Tip chord along y = +18 from x = -2.5 to +22.5 (25 mm, swept back)
    let fin_poly = vec![
        P2::new(-27.5, -18.0),
        P2::new(27.5, -18.0),
        P2::new(22.5, 18.0),
        P2::new(-2.5, 18.0),
    ];
    let fin_reg = Region::new(vec![fin_poly.clone()]);

    // Double-wedge leading & trailing edge 3D bevels (6 mm bevel band tapering from z=0 down to z=-1.5 at edge)
    let fin_surface = |x: f64, y: f64| -> f64 {
        let p = P2::new(x, y);
        let sd = signed_dist_polygon(p, &fin_poly);
        if sd <= 0.0 {
            -3.0
        } else {
            // Distance to leading edge (-27.5,-18)->(-2.5,18) and trailing edge (27.5,-18)->(22.5,18)
            let d_le = cam_core::geom::point_segment_distance(p, P2::new(-27.5, -18.0), P2::new(-2.5, 18.0));
            let d_te = cam_core::geom::point_segment_distance(p, P2::new(27.5, -18.0), P2::new(22.5, 18.0));
            let d_edge = d_le.min(d_te);
            if d_edge < 6.0 {
                -1.5 * (1.0 - d_edge / 6.0)
            } else {
                0.0
            }
        }
    };
    let bounds = Bounds::new(P2::new(-34.0, -24.0), P2::new(34.0, 24.0));
    let map = HeightMap::from_fn(bounds, 0.25, fin_surface);

    let mut par_set = settings;
    par_set.stepover = 0.50;
    let (op_bevel, _) = finish::plan_parallel(&FinishRequest::new("i02-bevel", &ball, par_set, &map, -1.6))
        .expect("fin bevel parallel plans");

    let mut creq = ContourRequest::new("i02-contour", &flat, settings, &fin_reg, Side::Outside, -3.0);
    creq.tabs = Some(Tabs::new(3, 5.0, 1.0));
    creq.material = "aluminum_6061".to_string();
    let op_cut = contour::plan(&creq).expect("fin contour with tabs plans");

    let mut job = Toolpath::new(Stock::new([68.0, 48.0, 3.0], "aluminum_6061"), vec![ball.clone(), flat.clone()]);
    job.operations = vec![op_bevel.clone(), op_cut.clone()];
    let est = estimate_job(&job);
    println!(
        "CYCLE_TIME_BASELINE: i02_rocket_swept_fin total={:.1}s ({}) cut={:.1}s",
        est.total_seconds,
        est.clock(),
        est.cut_seconds
    );

    let mut sim = StockSim::new([68.0, 48.0, 3.0], 0.05);
    sim.run_op(&op_bevel, &ToolEnvelope::from_tool(&ball));
    sim.run_op(&op_cut, &ToolEnvelope::from_tool(&flat));
    sim.assert_safe("i02");

    // Thin 3.0 mm fin flat core and beveled surfaces must not be gouged
    let gouge = sim.check_gouge(0.03, |x, y| {
        if signed_dist_polygon(P2::new(x, y), &fin_poly) > 0.10 {
            Some(fin_surface(x, y))
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.03,
        "i02: thin swept fin gouged by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Check holding tabs still exist around perimeter (at least 3 spots where kerf z > -2.3)
    let kerf = fin_reg.inflate(flat.radius());
    let walk = cam_core::geom::Walk::new(kerf.loops()[0].clone(), true);
    let perim = walk.total_length();
    let mut tab_hits = 0usize;
    let mut in_tab = false;
    for k in 0..360 {
        let (pt, _) = walk.point_at(perim * k as f64 / 360.0).unwrap();
        let high = sim.height_at(pt.x, pt.y).unwrap_or(-3.0) > -2.3;
        if high && !in_tab {
            tab_hits += 1;
        }
        in_tab = high;
    }
    assert!(
        tab_hits >= 3,
        "i02: expected 3 holding tabs on swept fin perimeter, detected {tab_hits}"
    );
}

#[test]
fn i03_rocket_avbay_bulkhead() {
    // Ø54 mm x 6 mm 6061 aluminum avionics bay bulkhead:
    // - 6x Ø3.2 mm bolt circle (BCD 42 mm -> R = 21 mm)
    // - 1x Ø10 mm central threaded-rod bore
    // - 2x symmetric rectangular-ish weight-relief pockets leaving >= 3.0 mm web ribs
    // - 2x Ø6.0 mm 90° countersinks (at (±14, 0))
    // - Ø54 mm outside contour with 4 holding tabs
    let flat = tool_t1_o_flute_3175();
    let drill_tool = tool_drill("T2", 3.2, 16.0);
    // Narrower Ø3.175 90° cone orbits the Ø6.0 mm switch countersinks
    let cone = tool_cone("T6", 3.175, 90.0, 0.20);
    let settings = settings_alu();

    let bolt_holes: Vec<P2> = (0..6)
        .map(|k| {
            let a = k as f64 * (PI / 3.0) + PI / 6.0;
            P2::new(21.0 * a.cos(), 21.0 * a.sin())
        })
        .collect();
    let mut dreq = DrillRequest::new("i03-bolt-circle", &drill_tool, settings, &bolt_holes, -6.5);
    dreq.peck = Some(2.0);
    dreq.peck_mode = PeckMode::FullRetract;
    let op_drill = drill::plan(&dreq).expect("bolt circle drill plans");

    let center_hole = [Hole::new(P2::new(0.0, 0.0), 10.0)];
    let mut breq = BoreRequest::new(
        "i03-center-bore",
        &flat,
        settings,
        &center_hole,
        -6.0,
    );
    breq.radial_stock = 0.15;
    breq.finish = true;
    breq.material = "aluminum_6061".to_string();
    let op_bore = bore::plan(&breq).expect("center bore plans");

    // Two symmetric relief pockets at y = ±11.5 (width 14, height 7 -> leaves 3+ mm webs to center Ø10 bore and OD)
    let p_top = rect_region(P2::new(0.0, 12.0), 14.0, 7.0);
    let p_bot = rect_region(P2::new(0.0, -12.0), 14.0, 7.0);
    let op_p1 = pocket::plan(&PocketRequest::new("i03-pocket-top", &flat, settings, &p_top, -4.0))
        .expect("top relief pocket plans");
    let op_p2 = pocket::plan(&PocketRequest::new("i03-pocket-bot", &flat, settings, &p_bot, -4.0))
        .expect("bot relief pocket plans");

    // Two switch countersinks at (±14, 0)
    let cs_mouths = vec![Mouth::new(P2::new(-14.0, 0.0), 6.0), Mouth::new(P2::new(14.0, 0.0), 6.0)];
    let mut cs_set = settings;
    cs_set.stepover = 0.40;
    let op_cs = orbit::plan(&OrbitRequest {
        id: "i03-csinks".to_string(),
        tool: &cone,
        settings: cs_set,
        mouths: &cs_mouths,
        deepest: 1.8,
        policy: DirectionPolicy::default(),
        reach: Reach::default(),
    })
    .expect("switch countersinks plan")
    .operation;

    // Outside Ø54 contour with 4 tabs
    let od = Region::new(vec![circle_loop(P2::new(0.0, 0.0), 27.0, 96)]);
    let mut creq = ContourRequest::new("i03-od", &flat, settings, &od, Side::Outside, -6.0);
    creq.tabs = Some(Tabs::new(4, 5.0, 1.5));
    creq.material = "aluminum_6061".to_string();
    let op_od = contour::plan(&creq).expect("bulkhead OD contour plans");

    let mut job = Toolpath::new(
        Stock::new([66.0, 66.0, 6.0], "aluminum_6061"),
        vec![drill_tool.clone(), flat.clone(), cone.clone()],
    );
    job.operations = vec![
        op_drill.clone(),
        op_bore.clone(),
        op_p1.clone(),
        op_p2.clone(),
        op_cs.clone(),
        op_od.clone(),
    ];
    let est = estimate_job(&job);
    println!(
        "CYCLE_TIME_BASELINE: i03_rocket_avbay_bulkhead total={:.1}s ({}) cut={:.1}s",
        est.total_seconds,
        est.clock(),
        est.cut_seconds
    );

    let mut sim = StockSim::new([66.0, 66.0, 6.0], 0.05);
    sim.run_job(&job);
    sim.assert_safe("i03");

    // Check web ribs between center Ø10 bore (R=5.0) and relief pockets (|y| >= 8.5): 3.5 mm web must stand intact at Z=0!
    for x_i in -5..=5 {
        for &y in &[-6.8, 6.8] {
            let z = sim.height_at(x_i as f64, y).unwrap();
            assert!(
                z >= -0.01,
                "i03: bulkhead structural web rib gouged at ({x_i}, {y}): z={z:.4}"
            );
        }
    }
    // Check all 6 bolt circle holes drilled through
    for h in &bolt_holes {
        let z = sim.height_at(h.x, h.y).unwrap();
        assert!(z <= -5.95, "i03: bolt circle hole {:?} not drilled through (z={z:.3})", h);
    }
    // Check center bore diameter Ø10.0 +/- 0.08 (midpoint between last-cut cell center and first-uncut cell center)
    let mut r_bore = 0.0;
    for k in 0..150 {
        let r = k as f64 * 0.05;
        if sim.height_at(r, 0.0).unwrap_or(0.0) < -3.0 {
            r_bore = r + 0.025;
        }
    }
    assert!(
        (2.0 * r_bore - 10.0).abs() <= 0.08,
        "i03: center bore diameter {:.3} mm (expected 10.00 +/- 0.08 mm)",
        2.0 * r_bore
    );
}

#[test]
fn i04_rocket_motor_mount_centering_ring() {
    // Annular centering ring: OD 54 mm (R=27), ID 29 mm (R=14.5) motor tube bore, 6 mm thick,
    // with 3x 3.6 mm wide x 5 mm deep radial fin-tab alignment notches on OD + ID/OD deburr.
    let flat = tool_t1_o_flute_3175();
    let t6 = tool_t6_chamfer_90();
    let settings = settings_alu();

    let id_holes = [Hole::new(P2::new(0.0, 0.0), 29.0)];
    let mut breq = BoreRequest::new(
        "i04-id-bore",
        &flat,
        settings,
        &id_holes,
        -6.0,
    );
    breq.radial_stock = 0.15;
    breq.finish = true;
    breq.material = "aluminum_6061".to_string();
    let op_id = bore::plan(&breq).expect("centering ring ID bore plans");

    // OD circle minus 3 radial notches at 0°, 120°, 240°
    let mut od = Region::new(vec![circle_loop(P2::new(0.0, 0.0), 27.0, 120)]);
    for k in 0..3 {
        let ang = k as f64 * (2.0 * PI / 3.0);
        let c = P2::new(26.0 * ang.cos(), 26.0 * ang.sin());
        let ux = ang.cos();
        let uy = ang.sin();
        let nx = -uy;
        let ny = ux;
        // 8 mm radially x 3.6 mm wide notch box rotated to angle `ang`
        let pts = vec![
            P2::new(c.x - 4.0 * ux - 1.8 * nx, c.y - 4.0 * uy - 1.8 * ny),
            P2::new(c.x + 4.0 * ux - 1.8 * nx, c.y + 4.0 * uy - 1.8 * ny),
            P2::new(c.x + 4.0 * ux + 1.8 * nx, c.y + 4.0 * uy + 1.8 * ny),
            P2::new(c.x - 4.0 * ux + 1.8 * nx, c.y - 4.0 * uy + 1.8 * ny),
        ];
        od = od.difference(&Region::new(vec![pts])).expect("notch difference");
    }
    let mut creq = ContourRequest::new("i04-od-contour", &flat, settings, &od, Side::Outside, -6.0);
    creq.tabs = Some(Tabs::new(3, 5.0, 1.5));
    creq.material = "aluminum_6061".to_string();
    let op_od = contour::plan(&creq).expect("centering ring OD contour plans");

    // Deburr both ID (CW hole rim) and OD (CCW outer rim) for 0.25 mm edge break
    let mut id_rim = circle_loop(P2::new(0.0, 0.0), 14.5, 96);
    id_rim.reverse();
    let od_rim = od.loops()[0].clone();
    let rims = vec![id_rim, od_rim];
    let op_deburr = deburr::plan(&DeburrRequest::new("i04-deburr", &t6, settings, &rims, 0.25))
        .expect("centering ring deburr plans")
        .operation;

    let mut job = Toolpath::new(
        Stock::new([66.0, 66.0, 6.0], "aluminum_6061"),
        vec![flat.clone(), t6.clone()],
    );
    job.operations = vec![op_id.clone(), op_od.clone(), op_deburr.clone()];
    let est = estimate_job(&job);
    println!(
        "CYCLE_TIME_BASELINE: i04_rocket_centering_ring total={:.1}s ({}) cut={:.1}s",
        est.total_seconds,
        est.clock(),
        est.cut_seconds
    );

    let mut sim = StockSim::new([66.0, 66.0, 6.0], 0.05);
    sim.run_job(&job);
    sim.assert_safe("i04");

    // Check concentricity between ID and OD along +X/-X/+Y/-Y (away from notches: 60° and 240°-ish -> use 30°, 90°, 150°, 210°, 270°, 330°)
    let mut id_r = Vec::new();
    let mut od_r = Vec::new();
    for deg in [30.0_f64, 90.0, 150.0, 210.0, 270.0, 330.0] {
        let a = deg.to_radians();
        let mut r_in = 0.0;
        for k in 0..350 {
            let r = k as f64 * 0.05;
            if sim.height_at(r * a.cos(), r * a.sin()).unwrap_or(0.0) < -3.0 {
                r_in = r;
            } else if r > 12.0 {
                break;
            }
        }
        let mut r_out = 27.0;
        for k in (360..600).rev() {
            let r = k as f64 * 0.05;
            if sim.height_at(r * a.cos(), r * a.sin()).unwrap_or(-6.0) > -3.0 {
                r_out = r;
                break;
            }
        }
        id_r.push(r_in);
        od_r.push(r_out);
    }
    let id_spread = id_r.iter().copied().fold(0.0_f64, f64::max) - id_r.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        id_spread <= 0.10,
        "i04: centering ring ID concentricity/roundness spread {id_spread:.3} mm > 0.10 mm ({id_r:?})"
    );
    // Deburr must actually produce a real bevel (catches Austin's edge_break_depth bug on rocket parts too!)
    assert!(
        op_deburr.min_z() <= -0.35,
        "i04: centering ring deburr min_z={:.4} mm (too shallow — dead flat tip riding edge instead of real 0.25 mm bevel!)",
        op_deburr.min_z()
    );
}

#[test]
fn i05_rocket_motor_retainer_thread_and_oring() {
    // 38 mm rocket motor retainer ring (OD 46 mm, pre-bored ID 38.376 mm for M40x1.5 internal
    // thread from z=0 to -12.0 mm, plus internal radial O-ring retention groove below thread:
    // bore 38.376 -> groove OD 41.20 mm, axial width 2.20 mm at z in [-15.2, -13.0]).
    let tm = Tool::thread_mill("T7", 10.0, 6.2, 20.0, 60.0).with_flutes(3);
    let slot = Tool::slot_cutter("T8", 6.35, 1.19, 2.41, 18.0)
        .with_shank(3.175)
        .with_flutes(4);

    let mut tm_set = settings_alu();
    tm_set.feed = 450.0;
    tm_set.plunge = 150.0;
    let mut tm_req = ThreadMillRequest::new(
        "i05-m40x1.5-thread",
        &tm,
        tm_set,
        P2::ORIGIN,
        ThreadKind::Internal,
        Handedness::Right,
        40.0,
        38.376,
        1.5,
        -12.0,
    );
    tm_req.radial_passes = vec![0.65, 0.25, 0.10];
    tm_req.spring_pass = true;
    let (op_thread, tm_rep) = thread_mill::plan(&tm_req).expect("retainer M40x1.5 thread plans");
    assert!(!tm_rep.clockwise && tm_rep.bottom_up, "i05: internal RH thread must be CCW bottom-up");

    let mut oring_req = RadialGrooveRequest::new(
        "i05-internal-oring",
        &slot,
        tm_set,
        P2::ORIGIN,
        GrooveSide::Internal,
        38.376,
        41.20, // radial depth 1.412 mm < (6.35 - 2.41)/2 - 0.25 = 1.72 mm
        -13.0,
        -15.2,
    );
    oring_req.radial_step = Some(0.75);
    let (op_oring, oring_rep) =
        undercut::plan_radial_groove(&oring_req).expect("retainer internal O-ring groove plans");
    assert_eq!(oring_rep.z_levels.len(), 2);
    assert!(oring_rep.neck_clearance_mm >= 0.50);

    let mut job = Toolpath::new(
        Stock::new([50.0, 50.0, 18.0], "aluminum_6061"),
        vec![tm.clone(), slot.clone()],
    );
    job.operations = vec![op_thread.clone(), op_oring.clone()];
    let est = estimate_job(&job);
    println!(
        "CYCLE_TIME_BASELINE: i05_rocket_motor_retainer total={:.1}s ({}) cut={:.1}s corner={:.1}s",
        est.total_seconds,
        est.clock(),
        est.cut_seconds,
        est.corner_seconds
    );

    // Multi-band dexel verification on pre-bored Ø46 OD / Ø38.376 ID retainer ring
    let bounds = Bounds::new(P2::new(-25.0, -25.0), P2::new(25.0, 25.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        let r = x.hypot(y);
        if r >= 38.376 / 2.0 && r <= 23.0 {
            vec![(-18.0, 0.0)]
        } else {
            Vec::new()
        }
    });
    sim.run_op(&op_thread, &tm);
    sim.run_op(&op_oring, &slot);
    sim.assert_safe("i05");

    // Thread zone (r = 19.60 mm) must show multi-band M40x1.5 crests; outer wall (r = 21.5 mm) intact
    assert!(
        sim.intervals_at(19.60, 0.0).len() >= 4,
        "i05: expected multi-band M40x1.5 thread crests at r=19.60 mm"
    );
    assert!(sim.is_solid(21.5, 0.0, -6.0), "i05: retainer outer wall gouged in thread zone");

    // O-ring groove zone (r = 20.25 mm, z in [-15.2, -13.0]) must be cleanly undercut with intact
    // solid bands both above (thread body z > -13.0) and below (retainer lip z < -15.2)!
    assert!(!sim.is_solid(20.25, 0.0, -14.1), "i05: internal O-ring groove not cleared at r=20.25");
    assert!(sim.is_solid(20.25, 0.0, -12.5), "i05: upper O-ring groove shoulder gouged");
    assert!(sim.is_solid(20.25, 0.0, -16.0), "i05: lower O-ring groove shoulder gouged");
    assert!(sim.is_solid(20.85, 0.0, -14.1), "i05: O-ring groove overcut past Ø41.20 mm");
}
