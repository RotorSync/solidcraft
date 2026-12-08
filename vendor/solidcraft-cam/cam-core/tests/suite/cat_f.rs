//! Category F — Thread Milling (internal/external, helical interpolation, pitch/handedness, radial infeed).

use std::f64::consts::PI;

use cam_core::geom::{Bounds, P2};
use cam_core::model::{OpType, Segment};
use cam_core::ops::thread_mill::{self, Handedness, ThreadKind, ThreadMillRequest};
use cam_core::tool::{Settings, Tool};

use crate::sim::DexelSim;

fn thread_settings() -> Settings {
    Settings {
        stepover: 0.5,
        stepdown: 1.5,
        feed: 400.0,
        plunge: 150.0,
        safe_z: 3.0,
        retract_z: 10.0,
        rpm: None,
        pin_feed: false,
    }
}

/// Verify that main helical arcs matching `expected_orbit_r` around `center` carry the exact
/// `expected_cw` sense and `expected_dz_per_turn` pitch slope (signed).
fn assert_helical_pitch(
    label: &str,
    segs: &[Segment],
    center: P2,
    expected_orbit_r: f64,
    expected_cw: bool,
    expected_dz_per_turn: f64,
) -> usize {
    let mut prev = [0.0; 3];
    let mut main_half_turns = 0usize;
    for seg in segs {
        if let Segment::Arc { to, arc, .. } = seg {
            let ac = P2::new(arc.center[0], arc.center[1]);
            if ac.dist(center) < 1e-3 {
                let r0 = P2::new(prev[0], prev[1]).dist(center);
                let r1 = P2::new(to[0], to[1]).dist(center);
                if (r0 - expected_orbit_r).abs() < 0.02 && (r1 - expected_orbit_r).abs() < 0.02 {
                    assert_eq!(
                        arc.clockwise, expected_cw,
                        "{label}: main helix arc clockwise={} expected {}",
                        arc.clockwise, expected_cw
                    );
                    let dz = to[2] - prev[2];
                    let expected_half_dz = expected_dz_per_turn * 0.5;
                    assert!(
                        (dz - expected_half_dz).abs() <= 0.02,
                        "{label}: half-turn helical dz={dz:.4} mm vs expected {expected_half_dz:.4} mm"
                    );
                    main_half_turns += 1;
                }
            }
        }
        prev = seg.to();
    }
    assert!(
        main_half_turns >= 2,
        "{label}: expected >= 2 main helical half-turn arcs at r={expected_orbit_r:.3}, found {main_half_turns}"
    );
    main_half_turns
}

#[test]
fn f01_internal_right_hand_thread_m10x1_5() {
    let tool = Tool::thread_mill("T7", 6.0, 3.8, 16.0, 60.0).with_flutes(3);
    let req = ThreadMillRequest::new(
        "f01-m10x1.5",
        &tool,
        thread_settings(),
        P2::ORIGIN,
        ThreadKind::Internal,
        Handedness::Right,
        10.0,
        8.376,
        1.5,
        -10.0,
    );
    let (op, rep) = thread_mill::plan(&req).expect("M10x1.5 internal RH thread plans");
    assert_eq!(op.kind, OpType::ThreadMill);
    assert!(!rep.clockwise, "f01: internal RH climb must be CCW");
    assert!(rep.bottom_up, "f01: internal RH climb must run bottom-up");
    assert!((rep.dz_per_rad - 1.5 / (2.0 * PI)).abs() < 1e-6);
    assert_eq!(op.direction.as_ref().map_or(1.0, |d| d.conventional_mm), 0.0);

    // Check helical arc pitch & direction (+1.5 mm/rev CCW)
    let half_turns = assert_helical_pitch("f01", &op.segments, P2::ORIGIN, 2.0, false, 1.5);
    assert!(half_turns >= 14, "f01: expected >= 7 full turns (14 half-turns), got {half_turns}");

    // Verify tool returns to bore center (0,0) BEFORE lifting out to safe_z
    let lift_idx = op
        .segments
        .iter()
        .position(|s| matches!(s, Segment::Rapid { to } if to[2] >= 3.0) && s.to()[0].abs() < 1e-3 && s.to()[1].abs() < 1e-3);
    assert!(lift_idx.is_some(), "f01: must lift at bore center");

    // Multi-band dexel simulation on a pre-bored Ø8.376 mm block
    let bounds = Bounds::new(P2::new(-8.0, -8.0), P2::new(8.0, 8.0));
    let mut sim = DexelSim::from_fn(bounds, 0.10, |x, y| {
        if x.hypot(y) < 8.376 / 2.0 {
            Vec::new()
        } else {
            vec![(-14.0, 0.0)]
        }
    });
    sim.run_op(&op, &tool);
    sim.assert_safe("f01");

    // Thread cut must remove material inside major radius (r ~ 4.65 mm) and never gouge beyond r = 5.15 mm
    assert!(sim.total_removed_mm3 > 25.0, "f01: expected substantial thread volume removed, got {:.2}", sim.total_removed_mm3);
    assert!(
        sim.is_solid(5.20, 0.0, -5.0) && sim.is_solid(-5.20, 0.0, -5.0),
        "f01: gouged beyond M10 major diameter!"
    );
    // At r = 4.60 mm (inside M10 major radius 5.00), material must be grooved out (multi-band thread crests!)
    let bands = sim.intervals_at(4.60, 0.0);
    assert!(
        bands.len() >= 3,
        "f01: expected multi-band helical thread crests at r=4.60 mm, got {bands:?}"
    );
}

#[test]
fn f02_external_right_hand_thread_boss() {
    let tool = Tool::thread_mill("T7", 6.0, 3.8, 16.0, 60.0).with_flutes(3);
    let req = ThreadMillRequest::new(
        "f02-m24x1.5-ext",
        &tool,
        thread_settings(),
        P2::ORIGIN,
        ThreadKind::External,
        Handedness::Right,
        24.0,
        22.16,
        1.5,
        -10.0,
    );
    let (op, rep) = thread_mill::plan(&req).expect("M24x1.5 external RH thread plans");
    assert_eq!(op.kind, OpType::ThreadMill);
    assert!(rep.clockwise, "f02: external RH climb must be CW");
    assert!(!rep.bottom_up, "f02: external RH climb must run top-down");
    assert!((rep.final_orbit_radius - (22.16 + 6.0) / 2.0).abs() < 1e-6);
    assert_eq!(op.direction.as_ref().map_or(1.0, |d| d.conventional_mm), 0.0);

    // Verify helical pitch (-1.5 mm/rev CW top-down)
    assert_helical_pitch("f02", &op.segments, P2::ORIGIN, rep.final_orbit_radius, true, -1.5);

    // First cutting descent must be in pure outside air clear of the Ø24 boss (r_center > 12 + 3 = 15 mm)
    let first_feed = op
        .segments
        .iter()
        .find(|s| matches!(s, Segment::Feed { .. }))
        .expect("has entry feed");
    let r_entry = first_feed.to()[0].hypot(first_feed.to()[1]);
    assert!(
        r_entry > 12.0 + tool.radius() + 0.5,
        "f02: external thread entry must descend in pure open air outside Ø24 boss, got r={r_entry:.3}"
    );

    // Dexel simulation on Ø24 cylindrical boss
    let bounds = Bounds::new(P2::new(-16.0, -16.0), P2::new(16.0, 16.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        if x.hypot(y) <= 12.0 {
            vec![(-14.0, 0.0)]
        } else {
            Vec::new()
        }
    });
    sim.run_op(&op, &tool);
    sim.assert_safe("f02");

    // Boss core inside minor radius (11.08 mm) must stay completely intact
    assert!(
        sim.is_solid(10.85, 0.0, -5.0) && sim.is_solid(0.0, 10.85, -5.0),
        "f02: external thread mill gouged inside M24 minor root radius!"
    );
    // Outer flank at r = 11.65 mm (between minor 11.08 and major 12.0) must show multi-band thread grooves
    let bands = sim.intervals_at(11.65, 0.0);
    assert!(
        bands.len() >= 3,
        "f02: expected multi-band helical external thread crests at r=11.65 mm, got {bands:?}"
    );
}

#[test]
fn f03_left_hand_thread_handedness() {
    let tool = Tool::thread_mill("T7", 8.0, 5.0, 18.0, 60.0).with_flutes(3);
    let req = ThreadMillRequest::new(
        "f03-m12x1.75-lh",
        &tool,
        thread_settings(),
        P2::ORIGIN,
        ThreadKind::Internal,
        Handedness::Left,
        12.0,
        10.106,
        1.75,
        -10.5,
    );
    let (op, rep) = thread_mill::plan(&req).expect("M12x1.75 internal LH thread plans");
    assert!(!rep.clockwise, "f03: internal LH climb must be CCW");
    assert!(!rep.bottom_up, "f03: internal LH climb must run top-down (opposite to RH!)");
    assert!((rep.dz_per_rad - (-1.75 / (2.0 * PI))).abs() < 1e-6);

    assert_helical_pitch("f03", &op.segments, P2::ORIGIN, 2.0, false, -1.75);

    let bounds = Bounds::new(P2::new(-8.0, -8.0), P2::new(8.0, 8.0));
    let mut sim = DexelSim::from_fn(bounds, 0.10, |x, y| {
        if x.hypot(y) < 10.106 / 2.0 {
            Vec::new()
        } else {
            vec![(-14.0, 0.0)]
        }
    });
    sim.run_op(&op, &tool);
    sim.assert_safe("f03");
    assert!(sim.is_solid(6.20, 0.0, -5.0), "f03: gouged outside M12 major radius");
    assert!(
        sim.intervals_at(5.55, 0.0).len() >= 3,
        "f03: expected multi-band LH thread crests at r=5.55 mm"
    );
}

#[test]
fn f04_multi_pass_radial_thread_infeed() {
    let tool = Tool::thread_mill("T7", 10.0, 6.2, 20.0, 60.0).with_flutes(3);
    let mut req = ThreadMillRequest::new(
        "f04-m16x2.0-multipass",
        &tool,
        thread_settings(),
        P2::ORIGIN,
        ThreadKind::Internal,
        Handedness::Right,
        16.0,
        13.835,
        2.0,
        -12.0,
    );
    req.radial_passes = vec![0.65, 0.25, 0.10];
    req.spring_pass = true;

    let (op, rep) = thread_mill::plan(&req).expect("M16x2.0 multi-pass thread plans");
    assert_eq!(rep.pass_fractions.len(), 4, "f04: expected 3 radial passes + 1 spring pass");
    assert!((rep.pass_fractions[0] - 0.65).abs() < 1e-6);
    assert!((rep.pass_fractions[1] - 0.90).abs() < 1e-6);
    assert!((rep.pass_fractions[2] - 1.00).abs() < 1e-6);
    assert!((rep.pass_fractions[3] - 1.00).abs() < 1e-6);

    // Verify all 4 distinct pass radii appear in the emitted helical arcs
    let rad_depth = (16.0 - 13.835) / 2.0;
    let base_r = (13.835 - 10.0) / 2.0;
    for (idx, frac) in [0.65_f64, 0.90, 1.00].iter().enumerate() {
        let expected_r = base_r + frac * rad_depth;
        let count = assert_helical_pitch(
            &format!("f04-pass{}", idx + 1),
            &op.segments,
            P2::ORIGIN,
            expected_r,
            false,
            2.0,
        );
        if idx == 2 {
            // Final depth appears TWICE (pass 3 + spring pass)
            assert!(
                count >= 24,
                "f04: final pass + spring pass should produce >= 24 half-turns at full depth, got {count}"
            );
        }
    }

    let bounds = Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0));
    let mut sim = DexelSim::from_fn(bounds, 0.12, |x, y| {
        if x.hypot(y) < 13.835 / 2.0 {
            Vec::new()
        } else {
            vec![(-16.0, 0.0)]
        }
    });
    sim.run_op(&op, &tool);
    sim.assert_safe("f04");
    assert!(sim.is_solid(8.20, 0.0, -6.0), "f04: gouged beyond M16 major radius");
    assert!(
        sim.intervals_at(7.50, 0.0).len() >= 3,
        "f04: expected multi-band M16x2.0 thread crests at r=7.50 mm"
    );
}
