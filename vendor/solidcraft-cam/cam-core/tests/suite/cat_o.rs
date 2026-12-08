//! Category O (cam-core portion) — Climb milling default, engagement-based feeds, and bolt/clamp limits.
//! (G-code header summary, M0/M1/PAUSE, probing, Z-only wireless probe, and A-axis token rules
//!  live in `vendor/solidcraft-cam/post/tests/cam_suite_post.rs`; engine rack/T1-vs-T4/keepout
//!  tests live in `crates/engine/tests/cam_suite_engine.rs`.)

use cam_core::direction::{CutMode, DirectionPolicy, SpindleRotation};
use cam_core::geom::{P2, Prim};
use cam_core::model::{Operation, Segment};
use cam_core::ops::adaptive::{self, AdaptiveRequest};
use cam_core::ops::bore::{self, BoreRequest, Hole};
use cam_core::ops::contour::{self, ContourRequest, Side};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::trace::{self, TraceRequest, TraceSide};

use crate::sim::{
    rect_region, settings_alu, tool_t1_o_flute_3175, Keepout, StockSim, ToolEnvelope,
};

/// Independently compute the net signed area (positive = CCW, negative = CW) swept by horizontal
/// cutting moves (both `Feed` and `Arc`) of `op` at depth `z_target` around the origin.
/// Never trusts `op.direction` — measures the actual emitted XY geometry!
fn emitted_signed_area_at_z(op: &Operation, z_target: f64) -> f64 {
    let mut area2 = 0.0_f64;
    let mut prev: Option<[f64; 3]> = None;
    for seg in &op.segments {
        let to = seg.to();
        if let Some(p) = prev {
            if seg.is_cut() && (p[2] - z_target).abs() < 1e-2 && (to[2] - z_target).abs() < 1e-2 {
                match seg {
                    Segment::Feed { .. } => {
                        area2 += p[0] * to[1] - to[0] * p[1];
                    }
                    Segment::Arc { arc, .. } => {
                        let cx = arc.center[0];
                        let cy = arc.center[1];
                        let r = (p[0] - cx).hypot(p[1] - cy);
                        let a0 = (p[1] - cy).atan2(p[0] - cx);
                        let a1 = (to[1] - cy).atan2(to[0] - cx);
                        let mut sweep = a1 - a0;
                        if arc.clockwise {
                            if sweep >= 0.0 {
                                sweep -= std::f64::consts::TAU;
                            }
                        } else if sweep <= 0.0 {
                            sweep += std::f64::consts::TAU;
                        }
                        let steps = 24usize;
                        let mut q0 = (p[0], p[1]);
                        for k in 1..=steps {
                            let ang = a0 + sweep * (k as f64 / steps as f64);
                            let q1 = (cx + r * ang.cos(), cy + r * ang.sin());
                            area2 += q0.0 * q1.1 - q1.0 * q0.1;
                            q0 = q1;
                        }
                    }
                    Segment::Rapid { .. } => {}
                }
            }
        }
        prev = Some(to);
    }
    0.5 * area2
}

#[test]
fn o05_climb_milling_default_where_cheap() {
    // Finding 2 independent physical check (NEVER trusts `op.direction` alone!):
    // Under M3 (CW spindle seen from +Z), climb milling places the workpiece on the RIGHT of travel:
    //   - Outside contour of a boss (material inside): MUST travel CLOCKWISE (signed area < 0).
    //   - Inside pocket / adaptive / bore (material outside): MUST travel COUNTER-CLOCKWISE (signed area > 0).
    //   - Conventional mode (M3) and M4 climb MUST flip every winding to the exact opposite sign.
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu();
    let reg = rect_region(P2::new(0.0, 0.0), 34.0, 24.0);

    let op_pocket = pocket::plan(&PocketRequest::new("o05-pocket", &tool, settings, &reg, -4.0))
        .expect("pocket plans");
    let op_adapt = adaptive::plan(&AdaptiveRequest::new("o05-adaptive", &tool, settings, &reg, -4.0))
        .expect("adaptive plans");
    let op_bore = bore::plan(&BoreRequest::new("o05-bore", &tool, settings, &[Hole::new(P2::new(0.0, 0.0), 10.0)], -4.0))
        .expect("bore plans");
    let op_contour = contour::plan(&ContourRequest::new("o05-contour", &tool, settings, &reg, Side::Outside, -4.0))
        .expect("contour plans");

    // 1. Independent geometric winding verification at floor Z = -4.0:
    let a_contour = emitted_signed_area_at_z(&op_contour, -4.0);
    assert!(
        a_contour < -100.0,
        "o05 [Finding 2]: M3 climb outside contour MUST run CLOCKWISE (area < 0), got {a_contour:.2}"
    );
    let a_pocket = emitted_signed_area_at_z(&op_pocket, -4.0);
    assert!(
        a_pocket > 100.0,
        "o05 [Finding 2]: M3 climb inside pocket MUST run COUNTER-CLOCKWISE (area > 0), got {a_pocket:.2}"
    );
    let a_adapt = emitted_signed_area_at_z(&op_adapt, -4.0);
    assert!(
        a_adapt > 100.0,
        "o05 [Finding 2]: M3 climb adaptive pocket MUST run COUNTER-CLOCKWISE (area > 0), got {a_adapt:.2}"
    );
    let a_bore = emitted_signed_area_at_z(&op_bore, -4.0);
    assert!(
        a_bore > 10.0,
        "o05 [Finding 2]: M3 climb inside bore MUST run COUNTER-CLOCKWISE (area > 0), got {a_bore:.2}"
    );
    let bore_arcs_cw = op_bore
        .segments
        .iter()
        .filter_map(|s| match s {
            Segment::Arc { arc, to, .. } if (to[2] + 4.0).abs() < 1e-2 => Some(arc.clockwise),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert!(
        !bore_arcs_cw.is_empty() && bore_arcs_cw.iter().all(|&cw| !cw),
        "o05 [Finding 2]: M3 climb bore floor arcs must all be G3 (CCW), got {bore_arcs_cw:?}"
    );

    // 2. Flipping to Conventional (M3) or M4 Climb flips both outside and inside windings:
    let mut conv_c = ContourRequest::new("o05-contour-conv", &tool, settings, &reg, Side::Outside, -4.0);
    conv_c.policy = DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Conventional);
    let op_conv_c = contour::plan(&conv_c).expect("conv contour plans");
    assert!(
        emitted_signed_area_at_z(&op_conv_c, -4.0) > 100.0,
        "o05: M3 conventional outside contour must run CCW"
    );

    let m4_holes = [Hole::new(P2::new(0.0, 0.0), 10.0)];
    let mut m4_b = BoreRequest::new("o05-bore-m4", &tool, settings, &m4_holes, -4.0);
    m4_b.policy = DirectionPolicy::new(SpindleRotation::CounterClockwise, CutMode::Climb);
    let op_m4_b = bore::plan(&m4_b).expect("m4 bore plans");
    assert!(
        emitted_signed_area_at_z(&op_m4_b, -4.0) < -10.0,
        "o05: M4 climb inside bore must run CW"
    );

    // 3. Metadata agrees with the geometry:
    for op in [&op_pocket, &op_adapt, &op_bore, &op_contour] {
        let dir = op
            .direction
            .as_ref()
            .unwrap_or_else(|| panic!("o05: op {} did not report climb/conventional direction", op.id));
        assert!(
            dir.conventional_mm <= 1e-6 && dir.climb_mm > 1.0,
            "o05: op {} metadata disagrees (climb={:.3}, conv={:.3})",
            op.id,
            dir.climb_mm,
            dir.conventional_mm
        );
    }
}

#[test]
fn o06a_feed_set_per_pass_from_engagement_slotting_slower() {
    // Austin's rule + Finding 4: feed set per pass from engagement (chip load):
    // 1. Full-width contour slot (ae = 1.0*D) <= 0.75 * nominal and <= 0.75 * adaptive (30% ae).
    // 2. Light finishing contour (ae = 0.15 mm) is NOT derated to 70% (keeps nominal feed).
    // 3. Full-width trace (`TraceSide::On`) IS derated (<= 0.75 * nominal), while `TraceSide::Left` is not.
    // 4. Inside a single multi-ring pocket, the opening full-width inner ring cuts slower
    //    (<= 0.75 * nominal) than the outer stepover rings (>= 0.95 * nominal)!
    let tool = tool_t1_o_flute_3175();
    let settings = settings_alu(); // nominal feed 800 mm/min
    let reg = rect_region(P2::new(0.0, 0.0), 36.0, 26.0);

    // Extract steady horizontal cutting feeds (honouring per-segment Arc feed overrides!)
    let horiz_feeds = |op: &Operation| -> Vec<f64> {
        let mut prev: Option<[f64; 3]> = None;
        let mut feeds = Vec::new();
        for seg in &op.segments {
            if let Some(p) = prev {
                let to = seg.to();
                if (to[2] - p[2]).abs() < 1e-4 && to[2] < -0.5 {
                    match seg {
                        Segment::Feed { feed, .. } => feeds.push(*feed),
                        Segment::Arc { feed, .. } => feeds.push(feed.unwrap_or(op.settings.feed)),
                        Segment::Rapid { .. } => {}
                    }
                }
            }
            prev = Some(seg.to());
        }
        feeds
    };
    let mean_feed = |op: &Operation| -> f64 {
        let f = horiz_feeds(op);
        f.iter().sum::<f64>() / f.len().max(1) as f64
    };

    // 1. Full-width outside contour vs 30%-engagement adaptive
    let mut creq = ContourRequest::new("o06-slot-contour", &tool, settings, &reg, Side::Outside, -4.0);
    creq.material = "aluminum_6061".to_string();
    let op_slot = contour::plan(&creq).expect("contour plans");

    let mut areq = AdaptiveRequest::new("o06-partial-adaptive", &tool, settings, &reg, -4.0);
    areq.engagement = tool.diameter * 0.30;
    areq.material = "aluminum_6061".to_string();
    let op_partial = adaptive::plan(&areq).expect("adaptive plans");

    let f_slot = mean_feed(&op_slot);
    let f_partial = mean_feed(&op_partial);
    assert!(
        f_slot <= 0.75 * settings.feed && f_slot <= 0.75 * f_partial,
        "o06a: full-width slotting feed ({f_slot:.1}) must be <= 75% of nominal ({:.1}) and adaptive ({f_partial:.1})",
        settings.feed
    );

    // 2. Light finishing contour (0.15 mm radial allowance) MUST NOT be derated to 70%
    let mut freq = ContourRequest::new("o06-finish-contour", &tool, settings, &reg, Side::Outside, -4.0);
    freq.material = "aluminum_6061".to_string();
    freq.radial_engagement = Some(0.15);
    let op_finish = contour::plan(&freq).expect("finish contour plans");
    let f_finish = mean_feed(&op_finish);
    assert!(
        f_finish >= 0.99 * settings.feed,
        "o06a [Finding 4]: light finishing contour (ae=0.15 mm) was wrongly derated to {f_finish:.1} (nominal {:.1})",
        settings.feed
    );

    // 3. TraceSide::On (full-width slot) IS derated; TraceSide::Left keeps nominal feed
    let slot_line = [Prim::line(P2::new(-10.0, 0.0), P2::new(10.0, 0.0))];
    let mut treq_on = TraceRequest::new("o06-trace-slot", &tool, settings, &slot_line, -2.0);
    treq_on.side = TraceSide::On;
    treq_on.material = "aluminum_6061".to_string();
    let op_trace_on = trace::plan(&treq_on).expect("trace on plans");
    let f_trace_on = mean_feed(&op_trace_on);
    assert!(
        f_trace_on <= 0.75 * settings.feed,
        "o06a [Finding 4]: full-width TraceSide::On slot ({f_trace_on:.1}) was NOT derated from nominal {:.1}",
        settings.feed
    );

    let mut treq_left = TraceRequest::new("o06-trace-left", &tool, settings, &slot_line, -2.0);
    treq_left.side = TraceSide::Left;
    treq_left.material = "aluminum_6061".to_string();
    let op_trace_left = trace::plan(&treq_left).expect("trace left plans");
    let f_trace_left = mean_feed(&op_trace_left);
    assert!(
        f_trace_left >= 0.99 * settings.feed,
        "o06a [Finding 4]: partial TraceSide::Left ({f_trace_left:.1}) should keep nominal {:.1}",
        settings.feed
    );

    // 4. Multi-ring pocket scales feed per pass (inner slotting ring slower than outer stepover rings!)
    let mut preq = PocketRequest::new("o06-pocket-per-pass", &tool, settings, &reg, -4.0);
    preq.material = "aluminum_6061".to_string();
    let op_pocket = pocket::plan(&preq).expect("pocket plans");
    let p_feeds = horiz_feeds(&op_pocket);
    let p_min = p_feeds.iter().copied().fold(f64::INFINITY, f64::min);
    let p_max = p_feeds.iter().copied().fold(0.0_f64, f64::max);
    assert!(
        p_min <= 0.75 * settings.feed && p_max >= 0.95 * settings.feed,
        "o06a [Finding 4]: multi-ring pocket must vary feed per pass from slotting ({p_min:.1}) to stepover ({p_max:.1})"
    );

    // 5. Round 3 [Finding 5c]: StockSim honors per-segment `Segment::Arc { feed: Some(...) }`
    //    in `metrics.min_feed` / `metrics.max_feed` (not blindly `op.settings.feed`).
    let arc_op = Operation {
        id: "o06-arc-feed".to_string(),
        kind: cam_core::model::OpType::Bore,
        tool: tool.id.clone(),
        settings,
        segments: vec![
            Segment::Rapid { to: [5.0, 0.0, 5.0] },
            Segment::Feed { to: [5.0, 0.0, -1.0], feed: 500.0, air_reentry: false },
            Segment::Arc {
                to: [-5.0, 0.0, -1.0],
                arc: cam_core::model::ArcSpec::new([0.0, 0.0], false),
                feed: Some(321.0),
            },
            Segment::Arc {
                to: [5.0, 0.0, -1.0],
                arc: cam_core::model::ArcSpec::new([0.0, 0.0], false),
                feed: Some(987.0),
            },
        ],
        direction: None,
        entries: Vec::new(),
    };
    let mut sim = StockSim::new([20.0, 20.0, 10.0], 0.05);
    sim.run_op(&arc_op, &ToolEnvelope::from_tool(&tool));
    assert!(
        (sim.metrics.min_feed - 321.0).abs() < 1e-6 && (sim.metrics.max_feed - 987.0).abs() < 1e-6,
        "o06a [sim.rs]: StockSim must track Segment::Arc.feed (expected 321..987, got {:.1}..{:.1})",
        sim.metrics.min_feed,
        sim.metrics.max_feed
    );
}

#[test]
fn o09a_nothing_outside_machine_stock_and_bolt_clamp_limits() {
    // 80x60x10 stock with two real M5 clamp bolts + washers on opposite corners:
    // Bolt 1 at (-34, -24), Ø9 mm head, height 8 mm above stock top (z_max = +8.0 mm)
    // Bolt 2 at (+34, +24), Ø9 mm head, height 8 mm above stock top (z_max = +8.0 mm)
    // Notice: if safe_z = 3.0 mm and retract_z = 10.0 mm, a direct rapid between features that crosses
    // a clamp bolt must stay above z = +8.0 + 2.0 = +10.0 mm, and NO cut may enter bolt keepout!
    let tool = tool_t1_o_flute_3175();
    let mut settings = settings_alu();
    settings.safe_z = 11.0; // derived from clamp top (8.0) + 3.0 mm clearance!
    settings.retract_z = 15.0;

    // Pocket centered at (0, 0), 40x30 -> well clear of bolts at (±34, ±24)
    let pocket_reg = rect_region(P2::new(0.0, 0.0), 40.0, 30.0);
    let op = pocket::plan(&PocketRequest::new("o09a-pocket", &tool, settings, &pocket_reg, -4.0))
        .expect("pocket plans");

    let mut sim = StockSim::new([80.0, 60.0, 10.0], 0.05);
    sim.add_keepout(Keepout::Cylinder {
        name: "M5-clamp-SW".to_string(),
        centre: P2::new(-34.0, -24.0),
        radius: 4.5,
        z_min: 0.0,
        z_max: 8.0,
    });
    sim.add_keepout(Keepout::Cylinder {
        name: "M5-clamp-NE".to_string(),
        centre: P2::new(34.0, 24.0),
        radius: 4.5,
        z_min: 0.0,
        z_max: 8.0,
    });
    sim.run_op(&op, &ToolEnvelope::from_tool(&tool));
    sim.assert_safe("o09a");

    // Verify every cutting move stays inside stock XY bounds [-40, 40] x [-30, 30]
    for seg in &op.segments {
        if seg.is_cut() {
            let p = seg.to();
            assert!(
                p[0].abs() <= 40.0 - tool.radius() + 0.01 && p[1].abs() <= 30.0 - tool.radius() + 0.01,
                "o09a: cutting move {:?} exited 80x60 stock bounds!",
                p
            );
        }
    }

    // Also verify simulator CATCHES a low rapid crossing directly over a clamp bolt!
    let mut bad_settings = settings_alu();
    bad_settings.safe_z = 3.0; // BELOW the 8.0 mm bolt head!
    let op_bad = bore::plan(&BoreRequest::new(
        "o09a-bad-hop",
        &tool,
        bad_settings,
        &[Hole::new(P2::new(-38.0, -24.0), 5.0), Hole::new(P2::new(-28.0, -24.0), 5.0)],
        -4.0,
    ))
    .expect("bore plans");
    let mut sim_bad = StockSim::new([90.0, 60.0, 10.0], 0.05);
    sim_bad.add_keepout(Keepout::Cylinder {
        name: "M5-clamp-SW".to_string(),
        centre: P2::new(-33.0, -24.0),
        radius: 4.5,
        z_min: 0.0,
        z_max: 8.0,
    });
    sim_bad.run_op(&op_bad, &ToolEnvelope::from_tool(&tool));
    assert!(
        !sim_bad.collisions.is_empty(),
        "o09a: simulator failed to detect rapid at safe_z=3.0 crashing into 8.0 mm tall M5 clamp bolt!"
    );
}
