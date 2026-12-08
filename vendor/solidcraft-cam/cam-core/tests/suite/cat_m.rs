//! Category M — Undercut & Side-Cutting Tools (ADDED BY AUSTIN).
//!
//! Covers radial/side O-ring grooves (HH-HTS lid square side O-ring groove with a Harvey 970393
//! 1/4" 4-flute slotting cutter), internal bore O-ring grooves, AS568 dovetail face O-ring glands,
//! linear dovetail slides, lollipop back-chamfers, slitting/cutoff saws, T-slot / keyseat cutters,
//! and strict no-plunge / neck-arbor clearance refusal guards — all verified via multi-band dexel
//! simulation (`DexelSim`).

use cam_core::direction::DirectionPolicy;
use cam_core::geom::{Bounds, P2};
use cam_core::model::{OpType, Segment};
use cam_core::ops::drill::{self, DrillRequest};
use cam_core::ops::pocket::{self, PocketRequest};
use cam_core::ops::undercut::{
    self, FaceDovetailGrooveRequest, GrooveSide, LinearDovetailRequest, LollipopUndercutRequest,
    RadialGrooveRequest, SlittingSawRequest, TSlotRequest,
};
use cam_core::tool::{Settings, Tool};

use crate::sim::{rect_region, DexelSim};

fn undercut_settings() -> Settings {
    Settings {
        stepover: 1.0,
        stepdown: 1.0,
        feed: 400.0,
        plunge: 150.0,
        safe_z: 3.0,
        retract_z: 10.0,
        rpm: None,
        pin_feed: false,
    }
}

#[test]
fn m01_external_radial_oring_groove_harvey_970393() {
    // HH-HTS lid-style Ø50 mm cylindrical boss with external square O-ring groove:
    // radial depth 1.40 mm (groove root OD = 47.20 mm), axial width 2.20 mm (Z in [-7.2, -5.0]).
    // Harvey 970393 1/4" (Ø6.35 mm) 4-flute slotting cutter: cut_thickness = 1.19 mm,
    // reduced neck Ø2.41 mm (0.095 in) on Ø3.175 mm shank, reach = 12.7 mm.
    let harvey = Tool::slot_cutter("T8", 6.35, 1.19, 2.41, 12.7)
        .with_shank(3.175)
        .with_flutes(4);
    let mut req = RadialGrooveRequest::new(
        "m01-hh-hts-oring",
        &harvey,
        undercut_settings(),
        P2::ORIGIN,
        GrooveSide::External,
        50.0,
        47.2,
        -5.0,
        -7.2,
    );
    req.radial_step = Some(0.70);
    let (op, rep) = undercut::plan_radial_groove(&req).expect("Harvey 970393 groove plans");

    assert_eq!(op.kind, OpType::Slot);
    assert!((rep.radial_depth_mm - 1.40).abs() < 1e-6);
    assert!((rep.axial_width_mm - 2.20).abs() < 1e-6);
    assert_eq!(rep.z_levels.len(), 2, "m01: 2.20 mm width with 1.19 mm cutter requires 2 Z slices");
    assert!(
        rep.neck_clearance_mm >= 0.50,
        "m01: neck clearance {:.3} mm < 0.50 mm",
        rep.neck_clearance_mm
    );
    assert!(
        op.segments.iter().any(|s| matches!(s, Segment::Arc { .. })),
        "m01: radial groove must use circular interpolation"
    );

    // Multi-band dexel simulation of Ø50 mm boss (z in [-12, 0])
    let bounds = Bounds::new(P2::new(-32.0, -32.0), P2::new(32.0, 32.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        if x.hypot(y) <= 25.0 {
            vec![(-12.0, 0.0)]
        } else {
            Vec::new()
        }
    });
    sim.run_op(&op, &harvey);
    sim.assert_safe("m01");

    // Verify true 3D overhanging lip above groove AND lower flange below groove AND exact groove depth!
    for &(ax, ay) in &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
        // Upper overhang lip (z = -2.5) and lower flange (z = -9.5) preserved out to r = 24.8 mm
        assert!(
            sim.is_solid(ax * 24.8, ay * 24.8, -2.5),
            "m01: upper overhang lip above O-ring groove was gouged at ({}, {})",
            ax * 24.8,
            ay * 24.8
        );
        assert!(
            sim.is_solid(ax * 24.8, ay * 24.8, -9.5),
            "m01: lower flange below O-ring groove was gouged"
        );
        // Inside groove radial span (r = 24.3 mm, z = -6.1) must be cleared into 2 distinct solid bands!
        let bands = sim.intervals_at(ax * 24.3, ay * 24.3);
        assert_eq!(
            bands.len(),
            2,
            "m01: expected 2 overhanging solid bands at r=24.3 mm, got {bands:?}"
        );
        assert!(
            (bands[0].1 - (-7.2)).abs() <= 0.03 && (bands[1].0 - (-5.0)).abs() <= 0.03,
            "m01: groove axial walls {:?} drifted outside [-7.20, -5.00] ± 0.03 mm",
            bands
        );
        // Groove root core (r = 23.45 mm < 23.60 mm) must be completely untouched solid
        assert!(
            sim.is_solid(ax * 23.45, ay * 23.45, -6.1),
            "m01: gouged deeper than 1.40 mm groove root radius (23.60 mm)"
        );
        // Just outside root (r = 23.85 mm > 23.60 mm) must be cleared inside groove
        assert!(
            !sim.is_solid(ax * 23.85, ay * 23.85, -6.1),
            "m01: groove did not reach full 1.40 mm radial depth"
        );
    }
}

#[test]
fn m02_internal_radial_oring_groove_bore() {
    // Internal O-ring groove inside Ø30 mm bore: groove OD 33.0 mm (radial depth 1.50 mm),
    // axial width 2.00 mm (Z in [-8.0, -6.0]).
    let cutter = Tool::slot_cutter("T8", 6.35, 1.19, 2.41, 14.0).with_flutes(4);
    let req = RadialGrooveRequest::new(
        "m02-internal-oring",
        &cutter,
        undercut_settings(),
        P2::ORIGIN,
        GrooveSide::Internal,
        30.0,
        33.0,
        -6.0,
        -8.0,
    );
    let (op, rep) = undercut::plan_radial_groove(&req).expect("internal O-ring groove plans");
    assert_eq!(rep.z_levels.len(), 2);

    // Kinematic check: EVERY vertical Z move below z = 0 MUST occur at bore center (0, 0)!
    let mut prev = [0.0; 3];
    for (idx, seg) in op.segments.iter().enumerate() {
        let to = seg.to();
        if idx > 0 && (to[2] - prev[2]).abs() > 1e-4 && prev[2].min(to[2]) < 0.0 {
            let r_prev = prev[0].hypot(prev[1]);
            let r_to = to[0].hypot(to[1]);
            assert!(
                r_prev <= 0.05 && r_to <= 0.05,
                "m02: vertical Z move from {prev:?} to {to:?} occurred off bore center (would crash overhang!)"
            );
        }
        prev = to;
    }

    // Multi-band dexel simulation of pre-bored Ø30 mm block (z in [-14, 0])
    let bounds = Bounds::new(P2::new(-22.0, -22.0), P2::new(22.0, 22.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        if x.hypot(y) < 15.0 {
            Vec::new()
        } else {
            vec![(-14.0, 0.0)]
        }
    });
    sim.run_op(&op, &cutter);
    sim.assert_safe("m02");

    for &(ax, ay) in &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
        assert!(sim.is_solid(ax * 15.2, ay * 15.2, -3.0), "m02: upper bore lip gouged");
        assert!(sim.is_solid(ax * 15.2, ay * 15.2, -11.0), "m02: lower bore wall gouged");
        let bands = sim.intervals_at(ax * 15.75, ay * 15.75);
        assert_eq!(bands.len(), 2, "m02: expected 2 overhanging bands inside internal groove, got {bands:?}");
        assert!(
            (bands[0].1 - (-8.0)).abs() <= 0.03 && (bands[1].0 - (-6.0)).abs() <= 0.03,
            "m02: internal groove Z walls {bands:?} off target [-8.0, -6.0]"
        );
        assert!(
            sim.is_solid(ax * 16.70, ay * 16.70, -7.0),
            "m02: gouged past 33.0 mm groove OD (r=16.50)"
        );
        assert!(
            !sim.is_solid(ax * 16.30, ay * 16.30, -7.0),
            "m02: did not reach 33.0 mm groove OD"
        );
    }
}

#[test]
fn m03_face_oring_groove_dovetail_retention() {
    // AS568 dovetail face O-ring retention groove: mean Ø40 mm, top mouth 1.90 mm, depth -1.60 mm, 66° walls.
    let dove = Tool::dovetail("T10", 1.85, 1.65, 0.40, 8.0, 66.0).with_flutes(4);
    let req = FaceDovetailGrooveRequest {
        id: "m03-as568-dovetail".to_string(),
        tool: &dove,
        settings: undercut_settings(),
        center: P2::ORIGIN,
        mean_diameter: 40.0,
        top_width: 1.90,
        depth: -1.60,
        wall_angle_deg: 66.0,
        pre_slotted: true,
        policy: DirectionPolicy::default(),
    };
    let op = undercut::plan_face_dovetail_groove(&req).expect("AS568 face dovetail plans");
    assert_eq!(op.kind, OpType::Undercut);

    // Pre-roughed annular slot of width 1.90 mm (r in [19.05, 20.95], z in [-1.60, 0.0])
    let bounds = Bounds::new(P2::new(-24.0, -24.0), P2::new(24.0, 24.0));
    let mut sim = DexelSim::from_fn(bounds, 0.10, |x, y| {
        let r = x.hypot(y);
        if r > 19.05 && r < 20.95 {
            vec![(-6.0, -1.60)]
        } else {
            vec![(-6.0, 0.0)]
        }
    });
    sim.run_op(&op, &dove);
    sim.assert_safe("m03");

    // Verify overhanging top mouth lips are preserved while bottom widens symmetrically at 66°!
    // dx_flare = 1.60 / tan(66°) = 0.7124 mm -> bottom spans r in [18.34, 21.66]
    assert!(sim.is_solid(18.90, 0.0, -0.15), "m03: inner top overhang lip gouged");
    assert!(sim.is_solid(21.10, 0.0, -0.15), "m03: outer top overhang lip gouged");
    assert!(!sim.is_solid(18.60, 0.0, -1.50), "m03: inner 66° undercut bottom not formed");
    assert!(!sim.is_solid(21.40, 0.0, -1.50), "m03: outer 66° undercut bottom not formed");
    assert!(sim.is_solid(18.20, 0.0, -1.50), "m03: gouged past inner dovetail root");
    assert!(sim.is_solid(21.80, 0.0, -1.50), "m03: gouged past outer dovetail root");
}

#[test]
fn m04_dovetail_slide_groove_undercut() {
    // Linear 60° dovetail slide groove: mouth 10.0 mm, depth -6.0 mm, open ends (x in [-20, +20]).
    // Bottom half-width = 5.0 + 6.0 / tan(60°) = 8.464 mm.
    let dove = Tool::dovetail("T11", 12.0, 6.5, 5.0, 16.0, 60.0).with_flutes(4);
    let req = LinearDovetailRequest {
        id: "m04-dovetail-slide".to_string(),
        tool: &dove,
        settings: undercut_settings(),
        start: P2::new(-20.0, 0.0),
        end: P2::new(20.0, 0.0),
        mouth_width: 10.0,
        depth: -6.0,
        wall_angle_deg: 60.0,
        open_start: true,
        open_end: true,
        pre_slotted: true,
        radial_step: Some(1.25),
        policy: DirectionPolicy::default(),
    };
    let op = undercut::plan_linear_dovetail(&req).expect("linear 60° dovetail plans");
    assert_eq!(op.kind, OpType::Undercut);

    // First Z descent must happen outside open end (x < -20 - 6 = -26 mm)
    let first_z = op
        .segments
        .iter()
        .find(|s| matches!(s, Segment::Feed { to, .. } if to[2] < -1.0))
        .expect("has entry descent");
    assert!(
        first_z.to()[0] < -26.0,
        "m04: dovetail must descend in open air beyond open end, got x={:.3}",
        first_z.to()[0]
    );

    // Block x in [-20, 20], y in [-15, 15], z in [-12, 0] with pre-roughed 10x6 mm slot
    let bounds = Bounds::new(P2::new(-32.0, -16.0), P2::new(32.0, 16.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        if x.abs() > 20.0 || y.abs() > 15.0 {
            Vec::new()
        } else if y.abs() < 5.0 {
            vec![(-12.0, -6.0)]
        } else {
            vec![(-12.0, 0.0)]
        }
    });
    sim.run_op(&op, &dove);
    sim.assert_safe("m04");

    // Top overhang lips above the 60° wall (at y=5.50 true wall is z=-0.866; at y=5.30 z=-0.520) must stay solid
    assert!(
        sim.is_solid(0.0, 5.50, -0.50)
            && sim.is_solid(0.0, -5.50, -0.50)
            && sim.is_solid(0.0, 5.30, -0.20)
            && sim.is_solid(0.0, -5.30, -0.20),
        "m04: overhang lip gouged"
    );
    // Undercut bottom at |y| = 8.0 mm, z = -5.8 must be cleared beneath the overhang!
    assert!(!sim.is_solid(0.0, 8.00, -5.8) && !sim.is_solid(0.0, -8.00, -5.8), "m04: 60° undercut not cleared");
    // Outside bottom flare (|y| = 8.70 mm > 8.464 mm) must stay solid
    assert!(sim.is_solid(0.0, 8.70, -5.8) && sim.is_solid(0.0, -8.70, -5.8), "m04: gouged past 60° wall");
}

#[test]
fn m05_lollipop_undercut_back_chamfer() {
    // Ø6.0 mm lollipop cutter (neck Ø3.0 mm, reach 15 mm) cutting a 0.50 mm 45° back-chamfer
    // beneath a 4.0 mm thick overhanging lip (solid at x <= 0, z in [-4.0, 0.0]).
    let lolli = Tool::lollipop("T12", 6.0, 3.0, 15.0).with_flutes(3);
    let req = LollipopUndercutRequest {
        id: "m05-lollipop-back-chamfer".to_string(),
        tool: &lolli,
        settings: undercut_settings(),
        start: P2::new(0.0, -12.0),
        end: P2::new(0.0, 12.0),
        lip_z: -4.0,
        chamfer_leg: 0.50,
        air_on_right: true, // heading +Y: solid overhang on left (x <= 0), open air on right (x > 0)
        neck_clearance_mm: 0.30,
        policy: DirectionPolicy::default(),
    };
    let (op, rep) = undercut::plan_lollipop_undercut(&req).expect("lollipop back-chamfer plans");
    assert_eq!(op.kind, OpType::Undercut);
    assert!(
        rep.neck_clearance_mm >= 0.30,
        "m05: lollipop neck clearance {:.3} mm < 0.30 mm",
        rep.neck_clearance_mm
    );

    // Overhanging 4 mm lip (x in [-10, 0], z in [-4.0, 0.0]); open air for x > 0 and z < -4.0
    let bounds = Bounds::new(P2::new(-12.0, -16.0), P2::new(12.0, 16.0));
    let mut sim = DexelSim::from_fn(bounds, 0.08, |x, y| {
        if x <= 0.0 && x >= -10.0 && y.abs() <= 14.0 {
            vec![(-4.0, 0.0)]
        } else {
            Vec::new()
        }
    });
    sim.run_op(&op, &lolli);
    sim.assert_safe("m05");

    // Top overhang wall above chamfer (x = -0.15, z = -1.5) must stay completely intact
    assert!(sim.is_solid(-0.15, 0.0, -1.5), "m05: upper overhang wall gouged!");
    // Underside back-chamfer corner (x = -0.15, z = -3.92) must be removed by upper hemisphere
    assert!(!sim.is_solid(-0.15, 0.0, -3.92), "m05: underside back-chamfer was not cut!");
    // Deep underside past chamfer leg (x = -0.80, z = -3.92) must remain solid
    assert!(sim.is_solid(-0.80, 0.0, -3.92), "m05: lollipop overcut past 0.50 mm chamfer leg!");
}

#[test]
fn m06_slitting_saw_cutoff_and_side_slot() {
    // Split clamp collar (x in [-15, 15], y in [-15, 15], z in [-12, 0]) requiring a
    // 4.0 mm deep x 1.0 mm wide horizontal side slit on the +X face at z in [-6.0, -5.0].
    // Ø25 mm slitting saw (kerf 1.0 mm, arbor Ø10 mm, reach 20 mm).
    let saw = Tool::slitting_saw("T9", 25.0, 1.0, 10.0, 20.0).with_flutes(24);
    let req = SlittingSawRequest {
        id: "m06-split-collar-slit".to_string(),
        tool: &saw,
        settings: undercut_settings(),
        face_start: P2::new(15.0, -8.0),
        face_end: P2::new(15.0, 8.0),
        cut_inward_dir: P2::new(-1.0, 0.0),
        cut_depth: 4.0,
        z_bottom: -6.0,
        z_top: -5.0,
        radial_step: Some(1.5),
        arbor_clearance_mm: 0.5,
        open_air_entry: true,
        policy: DirectionPolicy::default(),
    };
    let (op, rep) = undercut::plan_slitting_saw(&req).expect("slitting saw side slit plans");
    assert_eq!(op.kind, OpType::Slot);
    assert!(rep.arbor_clearance_mm >= 3.0, "m06: expected >= 3 mm arbor clearance, got {:.2}", rep.arbor_clearance_mm);
    assert!(rep.radial_passes >= 3, "m06: expected multi-step radial infeed, got {}", rep.radial_passes);

    let bounds = Bounds::new(P2::new(-18.0, -18.0), P2::new(32.0, 18.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        if x.abs() <= 15.0 && y.abs() <= 15.0 {
            vec![(-12.0, 0.0)]
        } else {
            Vec::new()
        }
    });
    sim.run_op(&op, &saw);
    sim.assert_safe("m06");

    // Upper and lower halves of collar preserved; 4.0 mm deep x 1.0 mm kerf slit cut cleanly!
    let bands = sim.intervals_at(13.0, 0.0);
    assert_eq!(bands.len(), 2, "m06: expected 2 split solid bands at x=13.0, got {bands:?}");
    assert!(
        (bands[0].1 - (-6.0)).abs() <= 0.03 && (bands[1].0 - (-5.0)).abs() <= 0.03,
        "m06: slit Z walls {bands:?} off target [-6.0, -5.0]"
    );
    assert!(!sim.is_solid(11.2, 0.0, -5.5), "m06: slit did not reach 4.0 mm depth (x=11.0)");
    assert!(sim.is_solid(10.8, 0.0, -5.5), "m06: slitting saw overcut deeper than 4.0 mm!");
}

#[test]
fn m07_tslot_and_keyseat_cutter() {
    // M5 T-slot: neck 6x4 mm (z in [-4, 0]), T-head 10x4 mm (z in [-8, -4]), open ends x in [-20, 20].
    let tslot = Tool::t_slot("T13", 10.0, 4.0, 5.0, 14.0).with_flutes(4);
    let req = TSlotRequest {
        id: "m07-m5-tslot".to_string(),
        tool: &tslot,
        settings: undercut_settings(),
        start: P2::new(-20.0, 0.0),
        end: P2::new(20.0, 0.0),
        neck_slot_width: 6.0,
        head_width: 10.0,
        z_top: -4.0,
        z_bottom: -8.0,
        open_start: true,
        open_end: true,
        pre_slotted: true,
        neck_clearance_mm: 0.25,
        policy: DirectionPolicy::default(),
    };
    let op = undercut::plan_tslot(&req).expect("M5 T-slot plans");
    assert_eq!(op.kind, OpType::Slot);

    // Block with pre-roughed 6 mm wide x 4 mm deep neck slot along X
    let bounds = Bounds::new(P2::new(-30.0, -12.0), P2::new(30.0, 12.0));
    let mut sim = DexelSim::from_fn(bounds, 0.15, |x, y| {
        if x.abs() > 20.0 || y.abs() > 10.0 {
            Vec::new()
        } else if y.abs() < 3.0 {
            vec![(-12.0, -4.0)]
        } else {
            vec![(-12.0, 0.0)]
        }
    });
    sim.run_op(&op, &tslot);
    sim.assert_safe("m07");

    // Overhanging T-wings (|y| = 4.0 mm, z = -2.0) preserved while T-head (|y| = 4.5 mm, z = -6.0) cleared!
    let bands_pos = sim.intervals_at(0.0, 4.2);
    let bands_neg = sim.intervals_at(0.0, -4.2);
    assert_eq!(bands_pos.len(), 2, "m07: expected T-slot overhang wing + floor at y=+4.2, got {bands_pos:?}");
    assert_eq!(bands_neg.len(), 2, "m07: expected T-slot overhang wing + floor at y=-4.2, got {bands_neg:?}");
    assert!(sim.is_solid(0.0, 5.25, -6.0), "m07: gouged outside 10.0 mm T-slot head width");
}

#[test]
fn m08_side_cutter_refuses_plunge_and_neck_crash() {
    let slot = Tool::slot_cutter("T8", 6.35, 1.19, 3.175, 12.7);
    let saw = Tool::slitting_saw("T9", 25.0, 1.0, 10.0, 20.0);
    let dove = Tool::dovetail("T11", 12.0, 6.5, 5.0, 16.0, 60.0);
    let tslot = Tool::t_slot("T13", 10.0, 4.0, 5.0, 14.0);
    let s = undercut_settings();

    // 1. Standard vertical-entry ops (pocket, drill) MUST refuse side cutters!
    let p_reg = rect_region(P2::ORIGIN, 20.0, 20.0);
    let p_req = PocketRequest::new("m08-pocket-side", &slot, s, &p_reg, -4.0);
    assert!(pocket::plan(&p_req).is_err(), "m08: pocket must refuse SlotCutter");
    let holes = [P2::ORIGIN];
    let d_req = DrillRequest::new("m08-drill-saw", &saw, s, &holes, -4.0);
    assert!(drill::plan(&d_req).is_err(), "m08: drill must refuse SlittingSaw");

    // 2. Radial groove without open-air entry (blind vertical plunge) MUST be refused!
    let mut blind_groove = RadialGrooveRequest::new(
        "m08-blind-groove",
        &slot,
        s,
        P2::ORIGIN,
        GrooveSide::External,
        50.0,
        48.0,
        -5.0,
        -7.0,
    );
    blind_groove.open_air_entry = false;
    assert!(
        undercut::plan_radial_groove(&blind_groove).is_err(),
        "m08: must refuse vertical plunge with SlotCutter"
    );

    // 3. Radial groove deeper than (D - neck_D)/2 - clearance MUST be refused (neck crash)!
    // (6.35 - 3.175)/2 - 0.25 = 1.3375 mm max; asking for 1.50 mm depth MUST fail!
    let neck_crash = RadialGrooveRequest::new(
        "m08-neck-crash",
        &slot,
        s,
        P2::ORIGIN,
        GrooveSide::External,
        50.0,
        47.0, // 1.50 mm radial depth > 1.3375 mm
        -5.0,
        -7.0,
    );
    assert!(
        undercut::plan_radial_groove(&neck_crash).is_err(),
        "m08: must refuse radial groove depth exceeding neck clearance"
    );

    // 4. Radial groove deeper than neck_length (axial reach violation) MUST be refused!
    let too_deep = RadialGrooveRequest::new(
        "m08-reach-fail",
        &slot,
        s,
        P2::ORIGIN,
        GrooveSide::External,
        50.0,
        48.0,
        -12.0,
        -14.0, // exceeds 12.7 mm reach
    );
    assert!(
        undercut::plan_radial_groove(&too_deep).is_err(),
        "m08: must refuse groove deeper than neck_length"
    );

    // 5. Slitting saw deeper than (D - arbor_D)/2 - clearance OR blind plunge MUST be refused!
    let arbor_crash = SlittingSawRequest {
        id: "m08-arbor-crash".to_string(),
        tool: &saw,
        settings: s,
        face_start: P2::new(15.0, -5.0),
        face_end: P2::new(15.0, 5.0),
        cut_inward_dir: P2::new(-1.0, 0.0),
        cut_depth: 7.5, // > (25-10)/2 - 0.5 = 7.0
        z_bottom: -6.0,
        z_top: -5.0,
        radial_step: Some(1.5),
        arbor_clearance_mm: 0.5,
        open_air_entry: true,
        policy: DirectionPolicy::default(),
    };
    assert!(
        undercut::plan_slitting_saw(&arbor_crash).is_err(),
        "m08: must refuse slitting saw arbor collision"
    );

    // 6. Blind linear dovetail / blind T-slot (no open end or un-slotted) MUST be refused!
    let blind_dove = LinearDovetailRequest {
        id: "m08-blind-dove".to_string(),
        tool: &dove,
        settings: s,
        start: P2::new(-15.0, 0.0),
        end: P2::new(15.0, 0.0),
        mouth_width: 10.0,
        depth: -6.0,
        wall_angle_deg: 60.0,
        open_start: false,
        open_end: false,
        pre_slotted: true,
        radial_step: None,
        policy: DirectionPolicy::default(),
    };
    assert!(
        undercut::plan_linear_dovetail(&blind_dove).is_err(),
        "m08: must refuse blind linear dovetail plunge"
    );

    let unslotted_tslot = TSlotRequest {
        id: "m08-unslotted-tslot".to_string(),
        tool: &tslot,
        settings: s,
        start: P2::new(-15.0, 0.0),
        end: P2::new(15.0, 0.0),
        neck_slot_width: 6.0,
        head_width: 10.0,
        z_top: -4.0,
        z_bottom: -8.0,
        open_start: true,
        open_end: true,
        pre_slotted: false,
        neck_clearance_mm: 0.25,
        policy: DirectionPolicy::default(),
    };
    assert!(
        undercut::plan_tslot(&unslotted_tslot).is_err(),
        "m08: must refuse T-slot without pre-roughed neck slot"
    );
}
