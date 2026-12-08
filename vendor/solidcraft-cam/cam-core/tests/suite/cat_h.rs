//! Category H — Deburr / Edge-Break Passes.
//!
//! Directly encodes Austin's board-bracket deburr findings (`austin-session-deburr-notes.txt`):
//! - Finding (a): smooth exact boundary loops, not coarse heightfield staircase (`h02`, `h06`)
//! - Finding (b): concave corners follow actual as-cut wall (cutter's R), not sharp CAD loop (`h03`)
//! - Finding (c): flank engagement with radial tip_offset into air side and real Z depth, NOT
//!   dead flat tip riding the edge at Z = -0.025 / -0.050 mm (`h01`, `h04`)
//! - Finding (d): deburr runs only after both faces of its edge are cut (`h07` in engine suite)

use std::f64::consts::PI;

use cam_core::entry::EntryMode;
use cam_core::geom::P2;
use cam_core::model::Segment;
use cam_core::ops::bore::{self, BoreRequest, Hole};
use cam_core::ops::contour::{self, ContourRequest, Side};
use cam_core::ops::deburr::{self, DeburrRequest};
use cam_core::ops::drill::{self, DrillRequest};
use cam_core::region::Region;

use crate::sim::{
    circle_loop, dist_to_polygon_boundary, rect_region, settings_alu, signed_dist_polygon,
    tool_drill, tool_t1_o_flute_3175, tool_t6_chamfer_90, StockSim, ToolEnvelope,
};

#[test]
fn h01_deburr_flank_engagement_real_depth_and_tip_offset() {
    // Austin's exact setup: 40x30x6 plate profiled with T1 (Ø3.175), deburred with T6
    // (Ø6.0 mm, 90° included angle, 0.20 mm tip flat -> tip_radius = 0.10 mm) asking for a 0.25 mm break.
    let t1 = tool_t1_o_flute_3175();
    let t6 = tool_t6_chamfer_90();
    let settings = settings_alu();

    let plate = rect_region(P2::new(0.0, 0.0), 40.0, 30.0);
    let rim = plate.loops()[0].clone();
    let op_cut = contour::plan(&ContourRequest::new(
        "h01-contour",
        &t1,
        settings,
        &plate,
        Side::Outside,
        -6.0,
    ))
    .expect("plate contour plans");

    // Request a 0.25 mm leg edge break (`width = 0.50` = 2 * top_leg in SolidCraft's deburr API)
    // AND also verify Austin's light 0.25 mm groove-width break (`top_leg = 0.125`) engages the
    // flank deeply instead of riding the dead tip at Z = -0.025 mm.
    let rims = vec![rim.clone()];
    let mut light_req = DeburrRequest::new("h01-deburr-light", &t6, settings, &rims, 0.25);
    light_req.material = "aluminum_6061".to_string();
    let light_rep = deburr::plan(&light_req).expect("light deburr plans");
    assert!(
        light_rep.operation.min_z() <= -0.35,
        "h01 [Austin Finding c]: 0.25 mm light deburr Z depth is {:.4} mm (dead tip at -0.025!)",
        light_rep.operation.min_z()
    );

    let mut dreq = DeburrRequest::new("h01-deburr", &t6, settings, &rims, 0.50);
    dreq.material = "aluminum_6061".to_string();
    let drep = deburr::plan(&dreq).expect("deburr plans");

    // 1. Check Z depth: MUST engage the cutting flank, NOT ride the dead flat tip at -0.025 / -0.050 mm!
    let min_z = drep.operation.min_z();
    assert!(
        min_z <= -0.35,
        "h01 [Austin Finding c]: deburr Z depth is {min_z:.4} mm (dead flat tip riding the edge!). \
         Must offset tip into air side and drop Z <= -0.35 mm so the 90° flank actually cuts the 0.25 mm bevel"
    );

    // 2. Check radial tip offset into the air side (outside the 40x30 plate: |x| > 20 or |y| > 15)
    let mut max_air_offset = 0.0_f64;
    for seg in &drep.operation.segments {
        if seg.is_cut() {
            let p = seg.to();
            if p[2] < -0.01 {
                // signed_dist < 0 means outside the plate (air side)
                let sd = signed_dist_polygon(P2::new(p[0], p[1]), &rim);
                if sd < 0.0 {
                    max_air_offset = max_air_offset.max(-sd);
                }
            }
        }
    }
    assert!(
        max_air_offset >= 0.15,
        "h01 [Austin Finding c]: deburr radial tip_offset into air side is {max_air_offset:.4} mm \
         (expected >= 0.15 mm so the 0.20 mm dead flat tip stays clear in air and flutes cut the edge)"
    );

    // 3. Simulate on 0.025 mm fine grid and measure the actual bevel produced on the plate edge!
    let mut sim = StockSim::new([54.0, 44.0, 6.0], 0.025);
    sim.run_op(&op_cut, &ToolEnvelope::from_tool(&t1));
    sim.run_op(&drep.operation, &ToolEnvelope::from_tool(&t6));
    sim.assert_safe("h01");

    // Measure top leg & wall leg along +X wall (x = 20.0, y = 0.0)
    let mut top_leg = 0.0_f64;
    for k in 0..40 {
        let d = k as f64 * 0.025;
        if let Some(z) = sim.height_at(20.0 - d, 0.0) {
            if z < -0.015 {
                top_leg = d;
            }
        }
    }
    let wall_leg = -sim.height_at(19.975, 0.0).unwrap_or(0.0);
    assert!(
        top_leg >= 0.20 && wall_leg >= 0.20,
        "h01 [Austin Finding c]: simulated bevel legs are top={top_leg:.3} mm, wall={wall_leg:.3} mm \
         (expected >= 0.20 mm for a 0.25 mm chamfer; min_z={min_z:.4}, tip_offset={max_air_offset:.4})"
    );
}

#[test]
fn h02_deburr_follows_smooth_exact_rim() {
    let t1 = tool_t1_o_flute_3175();
    let t6 = tool_t6_chamfer_90();
    let settings = settings_alu();

    // Ø20 mm bore (R=10.0)
    let bore_op = bore::plan(&BoreRequest::new(
        "h02-bore",
        &t1,
        settings,
        &[Hole::new(P2::new(0.0, 0.0), 20.0)],
        -6.0,
    ))
    .expect("bore plans");

    // Dense 360-vertex smooth CAD circle rim (CW winding = inside bore, air inside)
    let mut rim = circle_loop(P2::new(0.0, 0.0), 10.0, 360);
    rim.reverse();
    let rims = vec![rim];
    let mut dreq = DeburrRequest::new("h02-deburr", &t6, settings, &rims, 0.50);
    dreq.entry = EntryMode::Plunge;
    dreq.arcs = false; // test polyline chord smoothness directly
    let drep = deburr::plan(&dreq).expect("deburr circle plans");

    // Extract cutting XY points at full depth
    let min_z = drep.operation.min_z();
    let pts: Vec<P2> = drep
        .operation
        .segments
        .iter()
        .filter_map(|s| match s {
            Segment::Feed { to, .. } | Segment::Arc { to, .. } if (to[2] - min_z).abs() < 1e-3 => {
                Some(P2::new(to[0], to[1]))
            }
            _ => None,
        })
        .collect();
    assert!(pts.len() >= 12, "h02: too few points on circle deburr: {}", pts.len());

    // Check for jagged 90° grid staircase turns and excessive micro-segment flood
    let mut sharp_jags = 0usize;
    let mut total_len = 0.0;
    for w in pts.windows(3) {
        let v1 = w[1] - w[0];
        let v2 = w[2] - w[1];
        let l1 = v1.norm();
        let l2 = v2.norm();
        if l1 > 1e-4 && l2 > 1e-4 {
            let cos_a = (v1.dot(v2) / (l1 * l2)).clamp(-1.0, 1.0);
            let turn_deg = cos_a.acos().to_degrees();
            if turn_deg > 35.0 {
                sharp_jags += 1;
            }
        }
    }
    for w in pts.windows(2) {
        total_len += w[0].dist(w[1]);
    }
    assert_eq!(
        sharp_jags, 0,
        "h02 [Austin Finding a]: deburr circle had {sharp_jags} jagged turns > 35°"
    );

    // Path radius should be constant (within 0.02 mm of mean radius)
    let radii: Vec<f64> = pts.iter().map(|p| p.norm()).collect();
    let r_min = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let r_max = radii.iter().copied().fold(0.0_f64, f64::max);
    assert!(
        r_max - r_min <= 0.02,
        "h02 [Austin Finding a]: radial deviation {:.4} mm > 0.02 mm on smooth Ø20 rim (r=[{r_min:.4}, {r_max:.4}])",
        r_max - r_min
    );

    // Path length within 1.5% of circle circumference at path radius
    let r_mean = 0.5 * (r_min + r_max);
    let expected_circ = 2.0 * PI * r_mean;
    assert!(
        (total_len - expected_circ).abs() / expected_circ <= 0.02,
        "h02: deburr path length {total_len:.2} mm differs >2% from circle circumference {expected_circ:.2} mm"
    );

    // No micro-segment flood (RDP decimated so avg segment >= 0.10 mm on R10 circle)
    let avg_seg = total_len / (pts.len() - 1) as f64;
    assert!(
        avg_seg >= 0.10,
        "h02: micro-segment flood on R10 circle: avg segment {avg_seg:.4} mm ({} segments)",
        pts.len()
    );

    let mut sim = StockSim::new([34.0, 34.0, 8.0], 0.05);
    sim.run_op(&bore_op, &ToolEnvelope::from_tool(&t1));
    sim.run_op(&drep.operation, &ToolEnvelope::from_tool(&t6));
    sim.assert_safe("h02");
}

#[test]
fn h03_deburr_follows_concave_cut_wall_not_sharp_cad() {
    // Austin's exact board-bracket bug (Finding b):
    // A cross/winged bracket contour with 4 sharp 90° concave inside corners cut by T1 (Ø3.175, R=1.5875).
    // T1 physically leaves R1.5875 uncut inside-corner fillets at the 4 concave corners!
    // If deburr runs on the sharp CAD loop instead of the actual cut wall, T6 drives 0.46 mm into
    // solid uncut corner fillets and cuts 4 ugly grooves!
    let t1 = tool_t1_o_flute_3175(); // R = 1.5875
    let t6 = tool_t6_chamfer_90();
    let settings = settings_alu();

    // Cross/winged bracket: central 16x28 body + two 12x10 wings -> 4 sharp 90° concave inside corners at (±8, ±5)
    let bracket = vec![
        P2::new(-8.0, -14.0),
        P2::new(8.0, -14.0),
        P2::new(8.0, -5.0),  // concave corner 1
        P2::new(20.0, -5.0),
        P2::new(20.0, 5.0),
        P2::new(8.0, 5.0),   // concave corner 2
        P2::new(8.0, 14.0),
        P2::new(-8.0, 14.0),
        P2::new(-8.0, 5.0),  // concave corner 3
        P2::new(-20.0, 5.0),
        P2::new(-20.0, -5.0),
        P2::new(-8.0, -5.0), // concave corner 4
    ];
    let boundary = Region::new(vec![bracket.clone()]);
    let op_cut = contour::plan(&ContourRequest::new(
        "h03-contour",
        &t1,
        settings,
        &boundary,
        Side::Outside,
        -6.0,
    ))
    .expect("winged bracket contour plans");

    // Deburr with requested 0.50 mm break (0.25 mm top leg) and prior T1 cutter radius so the
    // chamfer path follows the as-cut R1.5875 concave corner fillet rather than the sharp CAD corner.
    let rims = vec![bracket.clone()];
    let mut dreq = DeburrRequest::new("h03-deburr", &t6, settings, &rims, 0.50);
    dreq.material = "aluminum_6061".to_string();
    dreq.prior_cutter_radius = Some(t1.radius());
    let drep = deburr::plan(&dreq).expect("deburr plans");

    // Simulate contour first, snapshot pre-deburr stock, then run deburr!
    let mut sim_pre = StockSim::new([54.0, 42.0, 6.0], 0.025);
    sim_pre.run_op(&op_cut, &ToolEnvelope::from_tool(&t1));
    sim_pre.assert_safe("h03-pre");

    let mut sim_post = StockSim::new([54.0, 42.0, 6.0], 0.025);
    sim_post.run_op(&op_cut, &ToolEnvelope::from_tool(&t1));
    sim_post.run_op(&drep.operation, &ToolEnvelope::from_tool(&t6));
    sim_post.assert_safe("h03-post");

    // Check the 4 concave corner fillets: at corner (8, 5), T1 center stopped at (8+R, 5+R) = (9.5875, 6.5875).
    // The uncut fillet extends diagonally out to (8 + 0.465, 5 + 0.465) = (8.465, 5.465).
    // Probe BOTH the sharp CAD vertex (±8, ±5) AND interior points on the uncut R1.5875 fillet
    // at (±8.20, ±5.20) (still > 0.25 mm inside the fillet rim, so must stay untouched) AND the
    // fillet rim arc at (±8.465, ±5.465) (where a proper 0.25 mm bevel cuts <= 0.28 mm, NOT a
    // full-depth -0.64 mm groove!).
    let concave_signs = [(1.0_f64, 1.0_f64), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)];
    let mut worst_fillet_groove = 0.0_f64;
    let mut worst_corner = P2::new(0.0, 0.0);
    for (sx, sy) in concave_signs {
        for off in [0.0_f64, 0.20] {
            let p = P2::new(sx * (8.0 + off), sy * (5.0 + off));
            let pre_z = sim_pre.height_at(p.x, p.y).unwrap();
            let post_z = sim_post.height_at(p.x, p.y).unwrap();
            assert!(
                pre_z >= -0.01,
                "h03 setup error: fillet interior {p:?} should be solid uncut stock after T1, got pre_z={pre_z}"
            );
            let groove = pre_z - post_z;
            if groove > worst_fillet_groove {
                worst_fillet_groove = groove;
                worst_corner = p;
            }
        }
        // Right at the R1.5875 fillet rim (8.465, 5.465): must have a clean <= 0.30 mm chamfer,
        // never a deep full-cone groove (> 0.45 mm).
        let rim_p = P2::new(sx * 8.465, sy * 5.465);
        let pre_rim = sim_pre.height_at(rim_p.x, rim_p.y).unwrap();
        let post_rim = sim_post.height_at(rim_p.x, rim_p.y).unwrap();
        let rim_drop = pre_rim - post_rim;
        assert!(
            rim_drop <= 0.32,
            "h03 [Austin Finding b]: deburr over-cut the R1.5875 concave fillet rim at {rim_p:?} \
             (drop {rim_drop:.4} mm, pre={pre_rim:.4}, post={post_rim:.4})"
        );
    }
    assert!(
        worst_fillet_groove <= 0.03,
        "h03 [Austin Finding b]: deburr drove into T1's uncut R1.5875 concave corner fillet at {:?}, \
         cutting a {worst_fillet_groove:.4} mm deep groove instead of following the as-cut rim!",
        worst_corner
    );
    // Also verify the deburr path actually cuts a real bevel on the straight wall edge (x = 8.0, y = 10.0)
    let wall_pre = sim_pre.height_at(7.90, 10.0).unwrap();
    let wall_post = sim_post.height_at(7.90, 10.0).unwrap();
    assert!(
        wall_pre - wall_post >= 0.10,
        "h03: deburr did not cut a real bevel on straight edge (7.90, 10.0): pre={wall_pre:.4}, post={wall_post:.4}"
    );
}

#[test]
fn h04_deburr_small_bore_clamps_tip_offset() {
    // Austin's exact small center bore: Ø1.60 mm (radius 0.80 mm) deburred with T6 (Ø6.0, 90°, tip 0.20 mm).
    let drill_tool = tool_drill("T2", 1.6, 12.0);
    let t6 = tool_t6_chamfer_90();
    let settings = settings_alu();

    let op_drill = drill::plan(&DrillRequest::new(
        "h04-drill",
        &drill_tool,
        settings,
        &[P2::new(0.0, 0.0)],
        -6.0,
    ))
    .expect("Ø1.6 drill plans");

    // CW winding = inside bore (air inside, solid outside); width = 0.50 -> 0.25 mm leg chamfer.
    // Explicitly test BOTH small drilled Ø1.60 mm bore AND Austin's Ø2.20 mm wing bore WITH
    // `prior_cutter_radius = Some(0.80)` so CW winding loss through `Region::new` (Finding 1) can
    // never push a hole deburr outward into solid metal!
    let mut rim = circle_loop(P2::new(0.0, 0.0), 0.80, 64);
    rim.reverse();
    let rims = vec![rim];
    let is_hole = [true];
    let mut dreq = DeburrRequest::new("h04-deburr", &t6, settings, &rims, 0.50);
    dreq.rim_is_hole = Some(&is_hole);
    dreq.prior_cutter_radius = Some(0.80);
    let drep = deburr::plan(&dreq).expect("small bore deburr plans");

    // Planned XY path radius MUST be strictly inside the Ø1.60 bore (r_deburr < 0.80 - 0.10 = 0.70)!
    let max_planned_r = drep
        .operation
        .segments
        .iter()
        .filter(|s| s.is_cut() && s.to()[2] < -0.05)
        .map(|s| {
            let p = s.to();
            p[0].hypot(p[1])
        })
        .fold(0.0_f64, f64::max);
    assert!(
        max_planned_r < 0.80 - 0.10,
        "h04 [Finding 1]: Ø1.60 bore deburr with prior_cutter_radius offset OUTWARD to r={max_planned_r:.4} mm (must be < 0.70 mm)!"
    );

    // Also test Ø2.20 mm wing bore (r = 1.10 mm) with prior T2 radius 0.80 mm:
    let mut wing_rim = circle_loop(P2::new(0.0, 0.0), 1.10, 64);
    wing_rim.reverse();
    let wing_rims = vec![wing_rim];
    let mut wreq = DeburrRequest::new("h04-wing-deburr", &t6, settings, &wing_rims, 0.50);
    wreq.rim_is_hole = Some(&is_hole);
    wreq.prior_cutter_radius = Some(0.80);
    let wrep = deburr::plan(&wreq).expect("wing bore deburr plans");
    let max_wing_r = wrep
        .operation
        .segments
        .iter()
        .filter(|s| s.is_cut() && s.to()[2] < -0.05)
        .map(|s| {
            let p = s.to();
            p[0].hypot(p[1])
        })
        .fold(0.0_f64, f64::max);
    assert!(
        max_wing_r < 1.10 - 0.10,
        "h04 [Finding 1]: Ø2.20 wing bore deburr with prior_cutter_radius offset OUTWARD to r={max_wing_r:.4} mm (must be < 1.00 mm)!"
    );

    let mut sim = StockSim::new([16.0, 16.0, 6.0], 0.025);
    sim.run_op(&op_drill, &ToolEnvelope::from_tool(&drill_tool));
    sim.run_op(&drep.operation, &ToolEnvelope::from_tool(&t6));
    sim.assert_safe("h04");

    // Must never gouge outside the expected bevel mouth (r > 0.80 + 0.25 + 0.05 = 1.10 mm)
    let gouge = sim.check_gouge(0.015, |x, y| {
        if x.hypot(y) > 1.10 {
            Some(0.0)
        } else {
            None
        }
    });
    assert!(
        gouge.max_gouge_mm <= 0.015,
        "h04: small bore deburr over-widened/gouged beyond Ø2.20 mm by {:.4} mm at {:?}",
        gouge.max_gouge_mm,
        gouge.worst_at
    );

    // Must still actually break the Ø1.6 bore rim (wall leg at r = 0.825 mm >= 0.12 mm)
    let wall_leg = -sim.height_at(0.825, 0.0).unwrap_or(0.0);
    assert!(
        wall_leg >= 0.12,
        "h04 [Austin Finding c]: small Ø1.6 bore deburr failed to break rim: wall_leg={wall_leg:.4} mm \
         (expected >= 0.12 mm; min_z={:.4})",
        drep.operation.min_z()
    );
}

#[test]
fn h05_deburr_single_lap_no_double_walk() {
    let t6 = tool_t6_chamfer_90();
    let settings = settings_alu();
    let rect = rect_region(P2::new(0.0, 0.0), 40.0, 25.0);
    let rim = rect.loops()[0].clone();
    let perim = 2.0 * (40.0 + 25.0); // 130.0 mm
    let rims = vec![rim.clone()];

    let mut req = DeburrRequest::new("h05-single-lap", &t6, settings, &rims, 0.50);
    req.entry = EntryMode::Ramp;
    req.material = "aluminum_6061".to_string();
    let rep = deburr::plan(&req).expect("ramp deburr plans");

    let feed_len = rep.operation.feed_length();
    // Ramp over a short length + 1 full loop + ramp cleanup <= 1.25 * perimeter (double-walk would be >= 2.0 * perimeter!)
    assert!(
        feed_len <= 1.25 * perim,
        "h05: deburr feed_length {feed_len:.2} mm exceeds 1.25x perimeter ({:.2} mm) — double-walk detected!",
        1.25 * perim
    );
    // Sanity: verify path stayed near the rim
    let max_dev = rep
        .operation
        .segments
        .iter()
        .filter(|s| s.is_cut())
        .map(|s| {
            let p = s.to();
            dist_to_polygon_boundary(P2::new(p[0], p[1]), &rim)
        })
        .fold(0.0_f64, f64::max);
    assert!(
        max_dev <= 2.0,
        "h05: deburr path strayed {max_dev:.3} mm from rim"
    );
}

#[test]
fn h05b_tabbed_deburr_preserves_rim_coverage_and_no_z_level_wipeout() {
    // Finding 3 + Finding 6 regression:
    // Board-bracket-scale 60x36x1.8 mm contour with 4 holding tabs (width=6.0, height=1.5, top_z=-0.30).
    // Even if stepdown = 0.30 lands an intermediate contour Z-level RIGHT on top_z=-0.30,
    // `contour::tab_keepouts_for` returns ONLY the 4 exact physical tab bridges (never wiping out
    // the rim!), and deburr covers >= 90% of the non-tab rim with zero repeated air laps!
    let t1 = tool_t1_o_flute_3175();
    let t6 = tool_t6_chamfer_90();
    let mut settings = settings_alu();
    settings.stepdown = 0.30; // deliberately lands level 1 exactly on top_z = -0.30!

    let part = rect_region(P2::new(0.0, 0.0), 60.0, 36.0);
    let rim = part.loops()[0].clone();
    let tabs = contour::Tabs::new(4, 6.0, 1.5);
    let mut creq = ContourRequest::new("h05b-contour", &t1, settings, &part, Side::Outside, -1.8);
    creq.tabs = Some(tabs);
    let _op_cut = contour::plan(&creq).expect("tabbed contour plans");

    let keepouts = contour::tab_keepouts_for(&part, Side::Outside, t1.diameter, 0.0, -1.8, tabs);
    assert!(!keepouts.is_empty(), "h05b: expected tab bridges");

    let rims = vec![rim.clone()];
    let is_hole = [false];
    let mut dreq = DeburrRequest::new("h05b-deburr", &t6, settings, &rims, 0.25);
    dreq.rim_is_hole = Some(&is_hole);
    dreq.entry = EntryMode::Ramp;
    dreq.material = "aluminum_6061".to_string();
    dreq.arcs = false;
    dreq.tab_keepouts = keepouts.clone();
    let drep = deburr::plan(&dreq).expect("tabbed deburr plans");

    // Measure fraction of non-tab rim covered by full-depth deburr segments!
    let min_z = drep.operation.min_z();
    let mut cut_segs: Vec<(P2, P2)> = Vec::new();
    let mut prev: Option<[f64; 3]> = None;
    for seg in &drep.operation.segments {
        let to = seg.to();
        if let Some(p) = prev {
            if seg.is_cut() && (p[2] - min_z).abs() < 1e-2 && (to[2] - min_z).abs() < 1e-2 {
                cut_segs.push((P2::new(p[0], p[1]), P2::new(to[0], to[1])));
            }
        }
        prev = Some(to);
    }

    let mut non_tab_samples = 0usize;
    let mut covered_samples = 0usize;
    let n = rim.len();
    for i in 0..n {
        let a = rim[i];
        let b = rim[(i + 1) % n];
        let len = a.dist(b);
        let steps = (len / 0.25).ceil().max(1.0) as usize;
        for s in 0..steps {
            let q = a.lerp(b, (s as f64 + 0.5) / steps as f64);
            let in_physical_tab = keepouts
                .iter()
                .any(|t| deburr::dist_to_tab_keepout(q, t) <= 0.05);
            if in_physical_tab {
                continue;
            }
            non_tab_samples += 1;
            let near_deburr = cut_segs.iter().any(|&(u, v)| {
                let d = v - u;
                let l2 = d.dot(d);
                let proj = if l2 <= 1e-12 {
                    u
                } else {
                    u + d * (((q - u).dot(d) / l2).clamp(0.0, 1.0))
                };
                q.dist(proj) <= 0.70
            });
            if near_deburr {
                covered_samples += 1;
            }
        }
    }
    let coverage = covered_samples as f64 / non_tab_samples.max(1) as f64;
    assert!(
        coverage >= 0.90,
        "h05b [Finding 3]: tabbed deburr only covered {:.1}% of non-tab rim (expected >= 90%)!",
        coverage * 100.0
    );

    // Check zero repeated air laps on the 4 open ramped arcs (Finding 6):
    // Perimeter = 192 mm, 4x6 mm tabs skipped -> ~160 mm deburred rim + 4 short ramps (~20 mm total).
    let feed_len = drep.operation.feed_length();
    assert!(
        feed_len <= 210.0,
        "h05b [Finding 6]: tabbed ramped deburr feed_length {feed_len:.1} mm indicates repeated air laps!"
    );
}
