//! Tests for `cam.verify`'s own geometry: the part's height map, the gouge, the shank, a rapid
//! through standing material, and a tab a later move cuts.
//!
//! These build the program by hand rather than planning one, so what is under test is the check
//! and not the planner. The end-to-end tests live in `cam_tests.rs`, where the real job builds the
//! moves.

use super::*;

/// A horizontal square of two triangles at `z`, `[x0, y0]` to `[x1, y1]`, wound CCW seen from +Z
/// (the convention a tessellated up-facing surface has).
fn slab(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<[[f64; 3]; 3]> {
    vec![[[x0, y0, z], [x1, y0, z], [x1, y1, z]], [[x0, y0, z], [x1, y1, z], [x0, y1, z]]]
}

/// A solid plate: `slab` at `top` and its underside at `bottom`, wound the other way (normal -Z),
/// the way a tessellated solid has both.
fn plate(x0: f64, y0: f64, x1: f64, y1: f64, top: f64, bottom: f64) -> Vec<[[f64; 3]; 3]> {
    let mut tris = slab(x0, y0, x1, y1, top);
    tris.push([[x0, y0, bottom], [x1, y1, bottom], [x1, y0, bottom]]);
    tris.push([[x0, y0, bottom], [x0, y1, bottom], [x1, y1, bottom]]);
    tris
}

/// A tool that cuts a 6.35 mm slot with a known flute length, no overall length stated and a
/// holder at the widest collet a Carvera takes.
fn tool(flute: Option<f64>) -> ToolDims {
    ToolDims {
        number: 1,
        radius: 3.175,
        shank_radius: 3.175,
        flute_length: flute,
        stickout_mm: None,
        overall_length: None,
        holder_radius: 4.0,
        holder: None,
        flutes: Some(2),
        preset_stepdown: None,
        preset_stepover: None,
        max_chipload: None,
        tip: Tip::Flat,
        tip_angle: None,
        tip_diameter: None,
    }
}

/// One move, timed 0..1 seconds, from `from` to `to`.
fn move_of(index: usize, from: [f64; 3], to: [f64; 3], rapid: bool, radius: f64) -> VerifyMove {
    VerifyMove { arc_pad: 0.0, feed: None, from, to, rapid, radius, slot: 0, op: 0, index, line: 0 }
}

fn one_op(stepdown: f64, stepover: f64) -> Vec<OpMeta> {
    vec![OpMeta { id: "pocket-1".to_string(), kind: "pocket".to_string(), tool: 0, stepdown, stepover, feed: 889.0, plunge: 200.0, rpm: 9000.0, stock_to_leave: 0.0, regions: Vec::new(), tab_height: None, tab_bridges: Vec::new() }]
}

/// Where a finding of this kind sorts: the order the reply lists them in, which is the order an
/// operator reads them — everything that stops a post first.
fn rank(kind: &'static str) -> u8 {
    Finding {
        op_name: None,
        kind,
        severity: "failure",
        op: 0,
        mover: 0,
        at: [0.0; 3],
        into: 0.0,
        obstacle: None,
        fixture: None,
        part: None,
        line: 0,
        why: String::new(),
        fix: String::new(),
    }
    .rank()
}

/// The stock these tests cut: 40 x 40 x 10, top at z = 0, so the table under it is at −10.
const STOCK: [f64; 3] = [40.0, 40.0, 10.0];

/// The bench under `STOCK`: the table at the blank's own underside, the Carvera's plate and one
/// tapped hole beside the blank, and aluminum — what a real job's check is given.
///
/// The machine numbers are the `carvera_c1` profile's own: `feeds.max_feed_xy` 3 000 mm/min,
/// no published `feeds.max_feed_z` (the C1 publishes none), and `spindle.max_rpm` 15 000. A
/// finding cites them, so the bench says the same thing the profile does.
fn bench() -> Bench {
    Bench {
        table_z: Some(-STOCK[2]),
        plate: Some([-180.0, -120.0, 180.0, 120.0]),
        holes: vec![Hole { id: "B4".to_string(), x: 24.0, y: 0.0, d: 5.5 }],
        travel_z: Some(135.0),
        material: "aluminum_6061".to_string(),
        machine: "carvera_c1".to_string(),
        max_feed_xy: Some(3000.0),
        max_feed_z: None,
        min_rpm: Some(1000.0),
        max_rpm: Some(15_000.0),
        power_w: Some(200.0),
        keepouts: Vec::new(),
        fixtures: Vec::new(),
    }
}

#[test]
fn the_part_map_is_the_highest_upward_surface_over_each_cell() {
    // Two floors: a 20 x 20 outer at -2 and a 10 x 10 island at -1 laid over it. The map must hold
    // the higher of the two where they overlap, and nothing outside the outer one.
    let mut tris = slab(-10.0, -10.0, 10.0, 10.0, -2.0);
    tris.extend(slab(-5.0, -5.0, 5.0, 5.0, -1.0));
    let (target, note) = Target::build(&tris, STOCK, 0.5).expect("a map");
    assert!(note.is_none(), "{note:?}");
    assert_eq!(target.up_faces, 4, "both floors are up-facing");
    assert!((target.at(0.0, 0.0) - -1.0).abs() < 1e-9, "the island is the surface over the middle: {}", target.at(0.0, 0.0));
    assert!((target.at(8.0, 8.0) - -2.0).abs() < 1e-9, "the floor is the surface away from it: {}", target.at(8.0, 8.0));
    assert!(target.at(15.0, 15.0).is_infinite() && target.at(15.0, 15.0) < 0.0, "no part over the stock outside it");
    assert_eq!(target.cells_with_part(), 1600, "the 20 x 20 floor at a 0.5 mm cell: {}", target.cells_with_part());
}

#[test]
fn a_downward_face_is_not_a_surface_the_cutter_can_gouge() {
    // A plate with its top at -1 and its underside at -5: a *downward* triangle at -5 must not
    // become the reference for a through hole — a cutter going through the hole is not a gouge.
    let mut tris = slab(-10.0, -10.0, 10.0, 10.0, -1.0);
    // The underside, wound the other way (normal -Z).
    tris.push([[-2.0, -2.0, -5.0], [-2.0, 2.0, -5.0], [2.0, 2.0, -5.0]]);
    tris.push([[-2.0, -2.0, -5.0], [2.0, 2.0, -5.0], [2.0, -2.0, -5.0]]);
    let (target, _) = Target::build(&tris, STOCK, 0.5).expect("a map");
    assert_eq!(target.up_faces, 2, "only the top faces up");
    assert!((target.at(0.0, 0.0) - -1.0).abs() < 1e-9, "the top is the whole surface: {}", target.at(0.0, 0.0));
    assert_eq!(target.down_faces, 2, "the underside faces down");
    assert!((target.floor_at(0.0, 0.0) - -5.0).abs() < 1e-9, "and it is the part's bottom: {}", target.floor_at(0.0, 0.0));
    assert!(target.floor_at(8.0, 8.0) < 0.0 && target.floor_at(8.0, 8.0).is_infinite(), "no underside outside it");
}

#[test]
fn a_contour_beside_the_parts_wall_is_not_a_gouge_and_a_cut_through_its_floor_is() {
    // The operator's real case: a 4.15 mm plate in a 26 mm blank, released by a contour that must
    // pass below its surface, with the cutter's axis beside the plate's wall. The wall is vertical
    // and the map places it to a cell, so a contour within a cell of it is not a gouge — that is
    // said in `limits`, not claimed. A pass with its axis over the plate is judged, and the depth
    // decides what it is: through the floor, or into the plate's own body.
    let (target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, -4.15, -8.3), STOCK, 0.2).expect("a map");
    // A 6.35 mm cutter whose edge is 0.2 mm inside the plate's wall, so it cuts the rim: exactly
    // what a contour on the outside does.
    let path = 10.0 + 3.175 - 0.2;
    let cut = |z: f64| Program {
        moves: vec![move_of(3, [path, -10.0, z], [path, 10.0, z], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let through = verify(&cut(-9.5), STOCK, 0.2, Some(&target), 24);
    assert!(not_uncut(&through).is_empty(), "the part is being freed, not gouged: {:?}", through.findings);
    assert_eq!(through.gouge_cells, 0);
    assert!(through.clearance_cells > 0, "the cells under the cutter's edge, below the plate, are clearance");
    assert_eq!(through.clearance_moves, 1);
    // A pass whose axis *is* over the plate, at the same depth, is inside the blank the plate sits in.
    let across = |z: f64| Program {
        moves: vec![move_of(3, [-8.0, 0.0, z], [8.0, 0.0, z], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    // Below the plate's underside: the floor it was meant to leave is gone, which is its own finding.
    let deep = verify(&across(-9.5), STOCK, 0.2, Some(&target), 24);
    assert_eq!(not_uncut(&deep).len(), 1, "{:?}", deep.findings);
    assert_eq!(not_uncut(&deep)[0].kind, "through", "{:?}", deep.findings[0]);
    assert!(deep.clearance_cells > 0);
    // Inside the plate's own body — 0.5 mm above its underside — is a gouge, and says how deep.
    let inside = verify(&across(-8.0), STOCK, 0.2, Some(&target), 24);
    assert_eq!(not_uncut(&inside).len(), 1, "{:?}", inside.findings);
    assert_eq!(not_uncut(&inside)[0].kind, "gouge");
    assert!((not_uncut(&inside)[0].into - 3.85).abs() < 1e-6, "0.5 mm into a 4.15 mm plate from its top: {:?}", inside.findings[0]);
}

#[test]
fn a_cut_below_a_recess_floor_is_a_gouge_though_the_part_continues_below_it() {
    // The shape the pinned E13g job's contour met, and the reason that finding is real: a top face
    // at -0.5 with a 3.65 mm-deep slot in it whose floor is at -4.15, and solid material under
    // that floor down to the plate's underside at -19.1. A pass whose axis is over the slot at
    // -9.5 is 5.35 mm below the surface the part keeps there. It is not `clearance` — the cutter
    // is nowhere near the underside — and it is not `through`: the floor the design leaves is
    // still there and the cutter is inside the body beneath it.
    //
    // The failure this pins is a tempting "fix": judging a cell by the part's highest surface
    // anywhere, or by its lowest, would call this cut clean and let the block be scrapped.
    let mut tris = slab(-3.0, -10.0, 10.0, 10.0, -0.5); // the face, right of the slot
    tris.extend(slab(-10.0, -10.0, -3.0, 10.0, -4.15)); // the slot's floor
    tris.push([[-10.0, -10.0, -19.1], [10.0, 10.0, -19.1], [10.0, -10.0, -19.1]]); // underside
    tris.push([[-10.0, -10.0, -19.1], [-10.0, 10.0, -19.1], [10.0, 10.0, -19.1]]);
    let (target, _) = Target::build(&tris, STOCK, 0.2).expect("a map");
    assert!((target.at(-6.5, 0.0) - -4.15).abs() < 1e-9, "the slot's floor is the surface over it: {}", target.at(-6.5, 0.0));
    assert!((target.at(5.0, 0.0) - -0.5).abs() < 1e-9, "and the face is the surface beside it: {}", target.at(5.0, 0.0));
    assert!((target.floor_at(-6.5, 0.0) - -19.1).abs() < 1e-9, "the body goes on below the floor: {}", target.floor_at(-6.5, 0.0));

    let in_the_slot = |z: f64| Program {
        // The whole cutter stays inside the 7 mm-wide slot, so the cells judged are the floor's:
        // a disc that reached the face beside it would be a gouge of *that* surface, correctly.
        moves: vec![move_of(9, [-6.6, 0.0, z], [-6.4, 0.0, z], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let report = verify(&in_the_slot(-9.5), STOCK, 0.2, Some(&target), 24);
    assert_eq!(not_uncut(&report).len(), 1, "{:?}", report.findings);
    let f = not_uncut(&report)[0];
    assert_eq!(f.kind, "gouge", "the slot's floor is a surface the part keeps: {:?}", f);
    assert_eq!(f.mover, 9);
    assert!((f.into - 5.35).abs() < 1e-6, "5.35 mm below the floor at -4.15: {f:?}");
    assert!(f.why.contains("-4.15"), "the finding names the surface it compared with: {}", f.why);
    assert_eq!(report.clearance_cells, 0, "nothing of this pass was under the part");

    // On the floor it is the depth the design means, and clear of it is clear.
    assert!(not_uncut(&verify(&in_the_slot(-4.15), STOCK, 0.2, Some(&target), 24)).is_empty());
    assert!(not_uncut(&verify(&in_the_slot(-2.0), STOCK, 0.2, Some(&target), 24)).is_empty());
}

#[test]
fn a_pocket_cut_clean_through_the_plate_is_a_through_finding_not_a_gouge() {
    // An interior floor: the cutter goes below the plate's underside where the design leaves
    // material all round, so the floor it was meant to leave is gone.
    let (target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, -4.15, -8.3), STOCK, 0.2).expect("a map");
    let program =
        Program { moves: vec![move_of(11, [-8.0, 0.0, -9.5], [8.0, 0.0, -9.5], false, 3.175)], ops: one_op(1.0, 2.0), tools: vec![tool(Some(17.0))], spindle: None };
    let report = verify(&program, STOCK, 0.2, Some(&target), 24);
    assert_eq!(not_uncut(&report).len(), 1, "{:?}", report.findings);
    assert_eq!(not_uncut(&report)[0].kind, "through", "cutting through a floor is not a gouge: {:?}", report.findings[0]);
    assert_eq!(not_uncut(&report)[0].mover, 11);
    assert!(not_uncut(&report)[0].why.contains("floor"), "{}", report.findings[0].why);
    assert!(report.gouge_cells == 0, "no cell of it is inside the part's body");
}

#[test]
fn a_cut_four_tenths_too_deep_is_a_gouge_at_its_move_and_the_fixed_one_is_ok() {
    // The part's floor is at -3. A pass across the middle at -3.4 gouges it by 0.4 mm; the same
    // pass at -3.0 is on the floor and is not a gouge.
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -3.0), STOCK, 0.2).expect("a map");
    let too_deep = Program {
        moves: vec![move_of(7, [-10.0, 0.0, -3.4], [10.0, 0.0, -3.4], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let report = verify(&too_deep, STOCK, 0.2, Some(&target), 24);
    assert_eq!(not_uncut(&report).len(), 1, "{:?}", report.findings);
    let f = not_uncut(&report)[0];
    assert_eq!(f.kind, "gouge");
    assert_eq!(f.mover, 7, "the move is named");
    assert!((f.into - 0.4).abs() < 1e-6, "0.4 mm into the part, not {}", f.into);
    assert!((f.at[1] - 0.0).abs() < 1e-9, "on the pass's own line: {:?}", f.at);
    assert!((f.at[2] - -3.4).abs() < 1e-9, "at the depth it cut: {:?}", f.at);

    let mut fixed = too_deep.clone();
    fixed.moves[0].from[2] = -3.0;
    fixed.moves[0].to[2] = -3.0;
    let report = verify(&fixed, STOCK, 0.2, Some(&target), 24);
    assert!(not_uncut(&report).is_empty(), "on the floor is not a gouge: {:?}", report.findings);
}

#[test]
fn a_gouge_just_inside_a_wall_is_not_reported_but_one_a_cell_clear_of_it_is() {
    // A correct pocket pass runs at radius 3.175 from the pocket's wall: the disc reaches exactly
    // the step between the pocket's floor (-3) and the face beside it (0). Cells whose centres are
    // a hundredth of a millimetre on the wrong side of the step are marked cut by the field's
    // all-or-nothing cell, and judging them would put a 3 mm gouge along every correct wall. The
    // check only judges cells its disc covers clear of the rim, so those are not judged — and a
    // pass that really is into the face, a cell and a half over the step, is.
    let mut tris = slab(-15.0, -15.0, 0.0, 15.0, -3.0);
    tris.extend(slab(0.0, -15.0, 15.0, 15.0, 0.0));
    let (target, _) = Target::build(&tris, STOCK, 0.2).expect("a map");
    // The pass at x = -3.175: its disc reaches the step at x = 0 and no further.
    let grazing = Program {
        moves: vec![move_of(0, [-3.175, -10.0, -3.0], [-3.175, 10.0, -3.0], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    assert!(not_uncut(&verify(&grazing, STOCK, 0.2, Some(&target), 24)).is_empty(), "a pass on the wall is not a gouge");
    // The same pass 0.4 mm into the face beside the pocket: now the disc covers cells of the face,
    // clear of the step, and the cutter is 3 mm below that face's surface.
    let inside = Program {
        moves: vec![move_of(0, [-2.775, -10.0, -3.0], [-2.775, 10.0, -3.0], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let report = verify(&inside, STOCK, 0.2, Some(&target), 24);
    assert_eq!(not_uncut(&report).len(), 1, "{:?}", report.findings);
    assert!((not_uncut(&report)[0].into - 3.0).abs() < 1e-6, "3 mm into the face: {}", report.findings[0].into);
}

#[test]
fn a_rapid_across_a_standing_island_is_reported_with_the_material_it_crosses() {
    // A first pass clears a 4 mm channel down the middle at -3. Everything either side of it is
    // still stock at z = 0. A rapid that crosses the channel at -1 is through the stock at that
    // moment: the tip is 1 mm inside material that has not been cut.
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -3.0), STOCK, 0.2).expect("a map");
    let program = Program {
        moves: vec![
            move_of(0, [-15.0, 0.0, -3.0], [15.0, 0.0, -3.0], false, 3.175),
            // Back up out of the channel, along it, and down again: the retract clears at +5, so
            // this one is fine.
            move_of(1, [15.0, 0.0, -3.0], [15.0, 0.0, 5.0], true, 3.175),
            move_of(2, [15.0, 0.0, 5.0], [-15.0, 0.0, 5.0], true, 3.175),
            // This one does not clear: it crosses the uncut stock at -1.
            move_of(3, [15.0, 8.0, -1.0], [-15.0, 8.0, -1.0], true, 3.175),
        ],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let report = verify(&program, STOCK, 0.2, Some(&target), 24);
    let rapid: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "rapid_into_material").collect();
    assert_eq!(rapid.len(), 1, "one rapid through material: {:?}", report.findings);
    assert_eq!(rapid[0].mover, 3, "the one that did not clear");
    assert!((rapid[0].into - 1.0).abs() < 1e-6, "1 mm below the standing stock, not {}", rapid[0].into);
    assert!((rapid[0].at[1] - 8.0).abs() < 1e-9, "at the line it crossed: {:?}", rapid[0].at);
    assert_eq!(report.rapid_moves, 3, "every rapid was walked");
}

#[test]
fn a_short_fluted_cutter_is_reported_with_its_shank_in_the_wall() {
    // A 5 mm-deep pass on a bit with 3 mm of flute: the flutes end at -2 and the stock beside the
    // pass is still at 0, so the shank is 2 mm inside the work. The same pass on a 17 mm flute is
    // clear.
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -5.0), STOCK, 0.2).expect("a map");
    let short = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -5.0], [10.0, 0.0, -5.0], false, 1.0)],
        ops: one_op(1.0, 1.0),
        tools: vec![ToolDims {
            number: 1,
            radius: 1.0,
            shank_radius: 1.5875,
            flute_length: Some(3.0),
            stickout_mm: None,
            overall_length: None,
            holder_radius: 4.0,
            holder: None,
            flutes: Some(2),
            preset_stepdown: None,
            preset_stepover: None,
            max_chipload: None,
            tip: Tip::Flat,
            tip_angle: None,
            tip_diameter: None,
        }],
        spindle: None,
    };
    let report = verify(&short, STOCK, 0.2, Some(&target), 24);
    let crash: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "collision").collect();
    assert_eq!(crash.len(), 1, "{:?}", report.findings);
    assert!((crash[0].into - 2.0).abs() < 1e-6, "the shank is 2 mm into the stock: {}", crash[0].into);
    assert!((crash[0].at[2] - -2.0).abs() < 1e-9, "at the end of the flutes: {:?}", crash[0].at);

    let mut long = short.clone();
    long.tools[0].flute_length = Some(17.0);
    assert!(not_uncut(&verify(&long, STOCK, 0.2, Some(&target), 24)).is_empty(), "a long flute clears it");
}

#[test]
fn a_holding_tab_cut_by_a_later_operation_is_reported() {
    // A contour cuts to -6 and lifts to -5 over the tab it leaves, so the tab's cells stand at -5
    // while the rest of the pass is at -6. A later pass at -5.5 through that band breaks the tab;
    // the same pass 6 mm away does not.
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -6.0), STOCK, 0.2).expect("a map");
    let mut program = Program {
        moves: vec![
            // op 0: down to the floor at one end, then the lifted pass the tab is left across.
            move_of(0, [-10.0, 0.0, -6.0], [-6.0, 0.0, -6.0], false, 3.175),
            move_of(1, [-1.0, 0.0, -5.0], [1.0, 0.0, -5.0], false, 3.175),
            // op 1: a second pass 10 mm away at -5.5: nothing it cuts is a tab.
            move_of(2, [-10.0, 10.0, -5.5], [10.0, 10.0, -5.5], false, 3.175),
        ],
        ops: vec![
            OpMeta { id: "contour-1".to_string(), kind: "contour".to_string(), tool: 0, stepdown: 1.0, stepover: 2.0, feed: 889.0, plunge: 200.0, rpm: 9000.0, stock_to_leave: 0.0, regions: Vec::new(), tab_height: Some(1.0), tab_bridges: Vec::new() },
            OpMeta { id: "pocket-2".to_string(), kind: "pocket".to_string(), tool: 0, stepdown: 1.0, stepover: 2.0, feed: 889.0, plunge: 200.0, rpm: 9000.0, stock_to_leave: 0.0, regions: Vec::new(), tab_height: None, tab_bridges: Vec::new() },
        ],
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    program.moves[2].op = 1;
    let clear = verify(&program, STOCK, 0.2, Some(&target), 24);
    assert!(clear.findings.iter().all(|f| f.kind != "collision"), "nothing is cut through here: {:?}", clear.findings);

    // The second operation, and it runs through the tab's band.
    program.moves[2].from[1] = 0.0;
    program.moves[2].to[1] = 0.0;
    let report = verify(&program, STOCK, 0.2, Some(&target), 24);
    assert_eq!(verification_sweep(&program, None), VerificationSweep::Full);
    let reference = verify_with_sweep(
        Level::fallback(), &program, STOCK, 0.2, Some(&target), 24, &Bench::default(), true, None, &[], VerificationSweep::Reference,
    );
    assert_eq!(report.findings, reference.findings);
    let cut: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "collision").collect();
    assert_eq!(cut.len(), 1, "the tab is broken: {:?}", report.findings);
    assert_eq!(cut[0].mover, 2, "by the later move");
    assert!((cut[0].into - 0.5).abs() < 1e-6, "half a millimetre below the tab's top: {}", cut[0].into);
}

#[test]
fn an_operation_cutting_harder_than_its_preset_is_a_load_finding() {
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -3.0), STOCK, 0.2).expect("a map");
    let program = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -3.0], [10.0, 0.0, -3.0], false, 3.175)],
        ops: vec![OpMeta { id: "pocket-1".to_string(), kind: "pocket".to_string(), tool: 0, stepdown: 3.0, stepover: 1.59, feed: 889.0, plunge: 200.0, rpm: 9000.0, stock_to_leave: 0.0, regions: Vec::new(), tab_height: None, tab_bridges: Vec::new() }],
        tools: vec![ToolDims {
            number: 1,
            radius: 3.175,
            shank_radius: 3.175,
            flute_length: Some(17.0),
            stickout_mm: None,
            overall_length: None,
            holder_radius: 4.0,
            holder: None,
            flutes: Some(2),
            preset_stepdown: Some(2.0),
            preset_stepover: Some(1.59),
            max_chipload: None,
            tip: Tip::Flat,
            tip_angle: None,
            tip_diameter: None,
        }],
        spindle: None,
    };
    let report = verify(&program, STOCK, 0.2, Some(&target), 24);
    let load: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "load").collect();
    assert_eq!(load.len(), 1, "{:?}", report.findings);
    assert!(load[0].why.contains("3.00 mm per pass") && load[0].why.contains("2.00 mm"), "{}", load[0].why);
}

#[test]
fn the_same_program_checks_to_the_same_findings_every_time() {
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -3.0), STOCK, 0.2).expect("a map");
    let program = Program {
        moves: vec![
            move_of(0, [-10.0, 0.0, -3.6], [10.0, 0.0, -3.6], false, 3.175),
            move_of(1, [10.0, 0.0, -3.6], [10.0, 8.0, 2.0], true, 3.175),
            move_of(2, [10.0, 8.0, 2.0], [-10.0, 8.0, -1.0], true, 3.175),
        ],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let first = verify(&program, STOCK, 0.2, Some(&target), 24);
    let second = verify(&program, STOCK, 0.2, Some(&target), 24);
    assert_eq!(first.findings, second.findings, "the same job gives the same findings");
    assert!(first.findings.len() >= 2, "the gouge and the rapid: {:?}", first.findings);
}

/// **A limit lists the worst findings and counts the rest.**
///
/// Six findings on one part: five gouges, one per pass, and the one place the passes never
/// reached. A limit of two must show the two deepest gouges — a gouge ranks above material left
/// standing, because a broken part is scrap and an unfinished one still has a pass to run — and
/// report the other four as `more`, with the unreached frame still counted in `missed_places`
/// although it is not listed. That is what the numbers below pin together: the selection, the
/// ranking and the count, so a change that silently drops a finding fails here even when the two
/// listed ones still look right.
#[test]
fn a_limit_keeps_the_worst_findings_and_counts_the_rest() {
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -3.0), STOCK, 0.2).expect("a map");
    let mut moves = Vec::new();
    for k in 0..5 {
        // Five separate passes, each deeper than the last: each is a gouge of its own.
        let z = -3.1 - 0.1 * f64::from(k);
        moves.push(move_of(k as usize, [-10.0, -8.0 + 4.0 * f64::from(k), z], [10.0, -8.0 + 4.0 * f64::from(k), z], false, 3.175));
    }
    let program = Program { moves, ops: one_op(1.0, 2.0), tools: vec![tool(Some(17.0))], spindle: None };
    let report = verify(&program, STOCK, 0.2, Some(&target), 2);
    // The five passes cover a band across the middle of a part that is 30 mm square, so the uncut
    // check adds one place — the frame the passes never reached. A gouge ranks above it: a gouge
    // has broken the part, while material left standing is a part that still has a pass to run. So
    // the two deepest gouges fill the limit and the frame is counted rather than listed.
    assert_eq!(report.findings.len(), 2, "the limit is the number listed");
    assert_eq!(report.more, 4, "and the rest are counted");
    assert_eq!(findings_of(&report, "gouge").len(), 2, "the deepest gouges lead: {:?}", report.findings);
    assert!((report.findings[0].into - 0.5).abs() < 1e-6, "the deepest pass leads: {}", report.findings[0].into);
    assert!((report.findings[1].into - 0.4).abs() < 1e-6, "then the next one down: {}", report.findings[1].into);
    assert!(report.findings[0].into > report.findings[1].into, "worst first: {:?}", report.findings);
    assert_eq!(report.missed_places, 1, "the frame is a place of its own, counted even though it is not listed");
}

// ---------------------------------------------------------------- the ways a program actually crashes

/// A deep blank, so a pass can go 25 mm down without reaching the table: 40 x 40 x 40.
const DEEP: [f64; 3] = [40.0, 40.0, 40.0];

/// The bench under `DEEP`: the table at the deep blank's own underside, the same plate and hole.
fn deep_bench() -> Bench {
    Bench { table_z: Some(-DEEP[2]), material: "aluminum_6061".to_string(), ..bench() }
}

#[test]
fn wave15_measured_holder_clearance() {
    let mut dims = tool(None);
    dims.radius = 1.;
    dims.holder_radius = 4.;
    dims.overall_length = Some(38.);
    let mut p = Program {
        moves: vec![move_of(0, [-10., 3., -25.], [10., 3., -25.], false, 1.)],
        ops: one_op(1., 1.), tools: vec![dims], spindle: None,
    };
    let check = |p: &Program| verify_on(p, DEEP, 0.2, None, 24, &deep_bench());
    assert!(check(&p).findings.is_empty());
    p.tools[0].stickout_mm = Some(22.);
    assert!(check(&p).findings.iter().any(|f| f.kind == "collision" && (f.into - 3.).abs() < 1e-8));
}

#[test]
fn a_collet_below_the_top_of_the_work_is_a_collision_where_the_cutter_is_not() {
    // A 1 mm cutter, 20 mm long, cutting 25 mm down beside a wall 3 mm from its axis. The cutter
    // and its 3.175 mm shank never reach that wall, but the collet — 8 mm across, 20 mm up from
    // the tip — is 5 mm inside the work, and that is the crash that breaks the tool and the part.
    // The shank check is not in play here: this tool's flute length is unstated.
    let mut dims = tool(None);
    dims.radius = 1.0;
    dims.shank_radius = 1.5875;
    dims.overall_length = Some(20.0);
    dims.holder_radius = 4.0;
    let body = |index: usize, from: [f64; 3], to: [f64; 3]| move_of(index, from, to, false, 1.0);
    let work = Program {
        moves: vec![body(0, [-10.0, 3.0, -25.0], [10.0, 3.0, -25.0])],
        ops: one_op(1.0, 1.0),
        tools: vec![dims.clone()],
        spindle: None,
    };
    let report = verify_on(&work, DEEP, 0.2, None, 24, &deep_bench());
    let held: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "collision").collect();
    assert_eq!(held.len(), 1, "the collet is in the wall: {:?}", report.findings);
    assert!(held[0].why.contains("collet and holder"), "{}", held[0].why);
    assert!((held[0].into - 5.0).abs() < 1e-6, "the collet is 5 mm under the stock's top: {}", held[0].into);
    assert!((held[0].at[2] - -5.0).abs() < 1e-6, "at the height the tool ends: {:?}", held[0].at);
    assert_eq!(held[0].severity, "failure", "a holder in the work stops a post");

    // The same pass with a tool long enough that its collet stays above the stock: clean.
    let mut long = work.clone();
    long.tools[0].overall_length = Some(40.0);
    assert!(
        verify_on(&long, DEEP, 0.2, None, 24, &deep_bench()).findings.is_empty(),
        "a tool longer than the cut clears it: {:?}",
        verify_on(&long, DEEP, 0.2, None, 24, &deep_bench()).findings
    );
}

#[test]
fn a_move_below_the_work_table_is_reported_and_a_through_cut_that_stops_on_it_is_clean() {
    // The blank stands on the table, so its own underside is the table's surface: a cut that ends
    // exactly there is a through cut, and 0.4 mm past it is driving into the machine.
    let on_it = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -10.0], [10.0, 0.0, -10.0], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    assert!(
        verify_on(&on_it, STOCK, 0.2, None, 24, &bench()).findings.is_empty(),
        "a through cut on the table is not a crash"
    );
    // Nor is the 0.2 mm a through cut is planned past the material to break out.
    let mut breakout = on_it.clone();
    breakout.moves[0].from[2] = -10.2;
    breakout.moves[0].to[2] = -10.2;
    assert!(
        verify_on(&breakout, STOCK, 0.2, None, 24, &bench()).findings.is_empty(),
        "a breakthrough is a through cut, not a crash"
    );

    let mut past = on_it.clone();
    past.moves[0].from[2] = -10.4;
    past.moves[0].to[2] = -10.4;
    let report = verify_on(&past, STOCK, 0.2, None, 24, &bench());
    let table: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "below_table").collect();
    assert_eq!(table.len(), 1, "{:?}", report.findings);
    assert!((table[0].into - 0.4).abs() < 1e-6, "four tenths past the table: {}", table[0].into);
    assert!((table[0].at[2] - -10.4).abs() < 1e-6, "{:?}", table[0].at);
    assert!(table[0].why.contains("-10.00"), "the table's own height is named: {}", table[0].why);
    assert!(table[0].why.contains("135 mm Z travel"), "and the travel it is the bottom of: {}", table[0].why);
    assert_eq!(report.below_table_moves, 1);
    assert_eq!(table[0].severity, "failure");
}

#[test]
fn a_pass_deeper_than_the_cutters_flutes_is_a_finding_of_its_own() {
    // A hand-written operation can ask for more than the planner would: 6 mm a pass on 3 mm of
    // flute is 3 mm of shank in the wall, and it is a failure, not a load warning.
    let mut deep = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -6.0], [10.0, 0.0, -6.0], false, 3.175)],
        ops: one_op(6.0, 1.0),
        tools: vec![tool(Some(3.0))],
        spindle: None,
    };
    let report = verify_on(&deep, STOCK, 0.2, None, 24, &bench());
    let flute: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "exceeds_flute").collect();
    assert_eq!(flute.len(), 1, "{:?}", report.findings);
    assert!((flute[0].into - 3.0).abs() < 1e-6, "3 mm past the flutes: {}", flute[0].into);
    assert_eq!(flute[0].op, 0, "it names the operation");
    assert!(flute[0].fix.contains("3.00 mm"), "and says what to set: {}", flute[0].fix);
    assert_eq!(flute[0].severity, "failure", "the planner refuses it, so the check does too");

    // A pass the flute covers is clean.
    deep.ops[0].stepdown = 2.5;
    deep.moves[0].from[2] = -2.5;
    deep.moves[0].to[2] = -2.5;
    let clean = verify_on(&deep, STOCK, 0.2, None, 24, &bench());
    assert!(clean.findings.iter().all(|f| f.kind != "exceeds_flute"), "{:?}", clean.findings);
}

#[test]
fn a_chip_load_outside_the_materials_band_is_a_warning_and_never_a_failure() {
    // 3000 mm/min at 1000 rpm on two flutes is 1.5 mm of chip per tooth: far past what aluminum
    // takes. It is a warning — a recommendation, not a refusal — and it names the band.
    let mut program = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -2.0], [10.0, 0.0, -2.0], false, 3.175)],
        ops: one_op(1.0, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    program.ops[0].feed = 3000.0;
    program.ops[0].rpm = 1000.0;
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let chip: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "chipload").collect();
    assert_eq!(chip.len(), 1, "{:?}", report.findings);
    assert_eq!(chip[0].severity, "warning", "an advisory check");
    assert!(chip[0].why.contains("aluminum") && chip[0].why.contains("0.060"), "the band is named: {}", chip[0].why);
    assert!((chip[0].into - (1.5 - ALUMINUM_BAND.hi)).abs() < 1e-6, "how far past it: {}", chip[0].into);
    assert_eq!(report.warnings, 1, "counted as a warning, not a failure");
    assert!(!report.findings.iter().any(|f| f.severity == "failure"), "nothing here fails: {:?}", report.findings);

    // The numbers a Makera aluminum preset publishes are inside the band: 889 at 9000 on two
    // flutes is 0.049 mm per tooth.
    program.ops[0].feed = 889.0;
    program.ops[0].rpm = 9000.0;
    assert!(
        verify_on(&program, STOCK, 0.2, None, 24, &bench()).findings.iter().all(|f| f.kind != "chipload"),
        "the library's own numbers are in the band"
    );

    // A flute count nobody stated is not judged: the single-cutter form of a job defaults it to
    // one, which would read 1.5 mm per tooth at the numbers above and warn about a cutter nobody
    // described. The check stays silent and says so in `limits`.
    program.tools[0].flutes = None;
    program.ops[0].feed = 3000.0;
    program.ops[0].rpm = 1000.0;
    let quiet = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    assert!(quiet.findings.iter().all(|f| f.kind != "chipload"), "no flute count, no chip load: {:?}", quiet.findings);
    assert_eq!(quiet.warnings, 0, "{:?}", quiet.findings);
    program.tools[0].flutes = Some(2);

    // Plastic is judged by its own band, and a tooth that rubs is a light cut, not a heavy one.
    let mut plastic = bench();
    plastic.material = "plastic".to_string();
    program.ops[0].feed = 40.0;
    program.ops[0].rpm = 12000.0;
    let report = verify_on(&program, STOCK, 0.2, None, 24, &plastic);
    let chip: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "chipload").collect();
    assert_eq!(chip.len(), 1, "{:?}", report.findings);
    assert!(chip[0].why.contains("plastic") && chip[0].why.contains("lighter than"), "{}", chip[0].why);
    assert!(chip[0].fix.contains("rubs"), "and what a light cut does: {}", chip[0].fix);
}

/// **The three thermoplastics are judged against their own bands, and a CPVC finding says
/// `cpvc`.** Before this, `band_for` answered `plastic` for anything it recognised as a plastic —
/// so a CPVC advisory named a band written for no resin in particular, and a cut the resin takes
/// was compared with a number that came from PVC, ABS and acrylic mashed together.
#[test]
fn a_thermoplastic_is_judged_against_its_own_band_and_a_cpvc_finding_names_cpvc() {
    // The same light cut in each resin: 40 mm/min at 12 000 rpm on two flutes is 0.0017 mm per
    // tooth, under all three bands, so each finding has to name the band it was judged against.
    let mut program = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -2.0], [10.0, 0.0, -2.0], false, 3.175)],
        ops: one_op(1.0, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    program.ops[0].feed = 40.0;
    program.ops[0].rpm = 12_000.0;
    let per_tooth = 40.0 / (12_000.0 * 2.0);
    for (material, name, lo) in [
        ("CPVC", "cpvc", CPVC_BAND.lo),
        ("PVC (rigid)", "pvc", PVC_BAND.lo),
        ("ABS", "abs", ABS_BAND.lo),
    ] {
        let mut b = bench();
        b.material = material.to_string();
        let report = verify_on(&program, STOCK, 0.2, None, 24, &b);
        let chip: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "chipload").collect();
        assert_eq!(chip.len(), 1, "{material}: {:?}", report.findings);
        assert!(chip[0].why.contains(name), "{material}'s finding names `{name}`: {}", chip[0].why);
        assert!(!chip[0].why.contains("for plastic"), "{material} is not judged as generic plastic: {}", chip[0].why);
        assert!((chip[0].into - (lo - per_tooth)).abs() < 1e-9, "{material}: {}", chip[0].into);
        assert_eq!(chip[0].severity, "warning", "{material} is advice, not a refusal");
    }

    // ABS is not judged as plastic either, and the difference is a number the resin takes: 0.20 mm
    // per tooth is inside the ABS band and outside the generic plastic one, so the same program
    // warns under one name and not the other. That is the whole reason the bands are separate.
    let mut heavy = program.clone();
    heavy.ops[0].feed = 2_400.0;
    heavy.ops[0].rpm = 6_000.0;
    let mut abs = bench();
    abs.material = "ABS".to_string();
    assert!(
        verify_on(&heavy, STOCK, 0.2, None, 24, &abs).findings.iter().all(|f| f.kind != "chipload"),
        "0.20 mm per tooth is what ABS takes"
    );
    let mut plastic = bench();
    plastic.material = "plastic".to_string();
    let report = verify_on(&heavy, STOCK, 0.2, None, 24, &plastic);
    let chip: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "chipload").collect();
    assert_eq!(chip.len(), 1, "{:?}", report.findings);
    assert!(chip[0].why.contains("plastic") && chip[0].why.contains("heavier than"), "{}", chip[0].why);

    // A plastic that is none of the three still gets the generic band: the resins do not take it
    // away from acrylic, delrin or the rest.
    let mut acrylic = bench();
    acrylic.material = "acrylic".to_string();
    assert!(verify_on(&program, STOCK, 0.2, None, 24, &acrylic).findings.iter().any(|f| f.kind == "chipload"), "acrylic is plastic");
    // And a note on a resin with no band at all says so instead of guessing one.
    let mut wood = bench();
    wood.material = "softwood".to_string();
    assert_eq!(band_for(&wood.material), None, "wood has no band");
}

#[test]
fn a_tool_below_the_blanks_top_near_a_clamp_hole_is_an_advisory_and_one_inside_the_blank_is_nothing() {
    // The blank is 40 mm square, so everything from −20 to +20 is work. Hole B4 stands at x = 24,
    // beside it, where a clamp *can* go: the tool at −5 there is within reach of the hole. Whether
    // a clamp is bolted into it is the operator's knowledge, not this check's, so it is a warning
    // that names the hole — never a failure that refuses every facing pass on every blank.
    let beside = Program {
        moves: vec![move_of(0, [20.0, 0.0, -5.0], [30.0, 0.0, -5.0], false, 3.175)],
        ops: one_op(0.5, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let report = verify_on(&beside, STOCK, 0.2, None, 24, &bench());
    let clamp: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "clamp").collect();
    assert_eq!(clamp.len(), 1, "{:?}", report.findings);
    assert!(clamp[0].why.contains("B4"), "the hole is named: {}", clamp[0].why);
    assert!(clamp[0].why.contains("if a clamp is bolted there"), "and the condition said: {}", clamp[0].why);
    assert!((clamp[0].into - 5.0).abs() < 1e-6, "5 mm below the blank's top: {}", clamp[0].into);
    assert_eq!(clamp[0].severity, "warning", "an empty hole is nothing to hit, so this never stops a post");
    assert_eq!(report.warnings, 1, "{:?}", report.findings);
    assert!(
        !report.findings.iter().any(|f| f.severity == "failure"),
        "nothing here is a failure: {:?}",
        report.findings
    );

    // The same depth inside the blank is ordinary cutting, and the same height beside it is clear
    // of the clamp: neither is a finding.
    let inside = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -5.0], [10.0, 0.0, -5.0], false, 3.175)],
        ops: one_op(0.5, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    assert!(
        verify_on(&inside, STOCK, 0.2, None, 24, &bench()).findings.is_empty(),
        "cutting inside the blank is not a clamp finding"
    );
    let mut above = beside.clone();
    above.moves[0].from[2] = 5.0;
    above.moves[0].to[2] = 5.0;
    assert!(
        verify_on(&above, STOCK, 0.2, None, 24, &bench()).findings.is_empty(),
        "a move above the blank's top clears anything clamped beside it"
    );
}

#[test]
fn a_declared_clamp_on_a_plate_hole_answers_that_holes_warning_and_no_other() {
    // Two tapped holes beside the blank, both under the tool's reach at −5: the check warns about
    // both, because it cannot see which holes hold clamps. The operator declares one — a clamp
    // bolted into B4 — and that question is answered for B4 and only B4. The declared volume is
    // checked exactly (this move is inside it, so it is an `obstacle` failure, which the guessed
    // warning never could be), while C7's warning stands.
    use crate::cmd::cam_keepout::{KeepOut, Shape};
    let mut b = bench();
    b.holes = vec![
        Hole { id: "B4".to_string(), x: 24.0, y: 0.0, d: 5.5 },
        Hole { id: "C7".to_string(), x: -24.0, y: 0.0, d: 5.5 },
    ];
    let program = Program {
        moves: vec![
            move_of(0, [20.0, 0.0, -5.0], [30.0, 0.0, -5.0], false, 3.175),
            move_of(1, [-30.0, 0.0, -5.0], [-20.0, 0.0, -5.0], false, 3.175),
        ],
        ops: one_op(0.5, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let quiet = verify_on(&program, STOCK, 0.2, None, 24, &b);
    let asked: Vec<&Finding> = quiet.findings.iter().filter(|f| f.kind == "clamp").collect();
    assert_eq!(asked.len(), 2, "both holes are guessed at before a clamp is declared: {:?}", quiet.findings);
    assert!(asked.iter().any(|f| f.why.contains("B4")) && asked.iter().any(|f| f.why.contains("C7")), "{:?}", quiet.findings);

    b.keepouts = vec![KeepOut {
        name: "rear clamp".to_string(),
        shape: Shape::Cylinder { centre: [24.0, 0.0], radius: 4.0, z: [-2.0, 12.0] },
        role: crate::cmd::cam_keepout::Role::KeepOut,
        plate_hole: "B4".to_string(),
        margin: 0.5,
    }];
    let report = verify_on(&program, STOCK, 0.2, None, 24, &b);
    let clamp: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "clamp").collect();
    assert_eq!(clamp.len(), 1, "one hole is answered, the other is not: {:?}", report.findings);
    assert!(clamp[0].why.contains("C7"), "the unanswered hole is the one still asked about: {}", clamp[0].why);
    assert!(!clamp[0].why.contains("B4"), "the answered hole is not asked about again: {}", clamp[0].why);
    let hit: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "obstacle").collect();
    assert_eq!(hit.len(), 1, "the declared clamp is checked exactly: {:?}", report.findings);
    assert_eq!(hit[0].severity, "failure", "and stops the post, which the warning never did");
    assert!(hit[0].why.contains("rear clamp"), "{}", hit[0].why);
}

/// A keep-out is steel in the tool's path that the program's own geometry never mentions: a clamp
/// bolted beside the part, the fixture plate, the chuck. A move that enters one is an `obstacle` —
/// a **failure**, ranked with a gouge, naming the volume — because a holder meeting a clamp at
/// 1800 mm/min breaks the fixture and the machine. And it is the **whole tool** that is checked:
/// the move below clears the clamp with its tip and puts its shank through the top of it.
#[test]
fn a_move_into_a_declared_keepout_is_an_obstacle_failure_naming_it_and_the_retract_over_it_is_clean() {
    use crate::cmd::cam_keepout::{KeepOut, Shape};
    // 20 x 12 mm of steel standing 6 mm proud of the blank's top, 1 mm clear of everything the
    // operator measured by hand. The blank is 40 x 40 on the table, so this stands *in* the work's
    // own footprint: a fixture plate bolted to the middle of the table, near enough.
    let mut b = bench();
    b.keepouts = vec![KeepOut {
        name: "rear clamp".to_string(),
        shape: Shape::Box { min: [-10.0, -6.0, -10.0], max: [10.0, 6.0, 6.0] },
        role: crate::cmd::cam_keepout::Role::KeepOut,
        plate_hole: String::new(),
        margin: 1.0,
    }];

    // A rapid across the clamp at Z = +5: the tip is above nothing at all, but the clamp is 6 mm
    // proud and its margin reaches 7 — this is the move that takes the holder off.
    let through = Program {
        moves: vec![move_of(0, [-15.0, 0.0, 5.0], [15.0, 0.0, 5.0], true, 3.175)],
        ops: one_op(0.5, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let report = verify_on(&through, STOCK, 0.2, None, 24, &b);
    let obstacle: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "obstacle").collect();
    assert_eq!(obstacle.len(), 1, "one move, one volume: {:?}", report.findings);
    let f = obstacle[0];
    assert_eq!(f.severity, "failure", "an obstacle stops the post like a gouge");
    assert_eq!(f.obstacle.as_deref(), Some("rear clamp"), "the volume is named: {f:?}");
    assert_eq!(f.mover, 0);
    assert!(f.into > 1.9, "the tip is 2 mm inside the volume's top, not {}: {f:?}", f.into);
    assert!(f.why.contains("rear clamp"), "and the words name it: {}", f.why);
    assert_eq!(report.obstacle_moves, 1, "counted even though it is listed");
    assert_eq!(rank("obstacle"), 0, "ranked with a gouge: the failure band");

    // Retracted over the clamp — up to +8, across, and back down — the same program is clean, and
    // so is one that walks round it in X. Neither is an obstacle: the volume is only in the way of
    // a move that really enters it.
    let over = Program {
        moves: vec![
            move_of(0, [-15.0, 0.0, 5.0], [-15.0, 0.0, 8.0], true, 3.175),
            move_of(1, [-15.0, 0.0, 8.0], [15.0, 0.0, 8.0], true, 3.175),
            move_of(2, [15.0, 0.0, 8.0], [15.0, 0.0, 5.0], true, 3.175),
        ],
        ops: one_op(0.5, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let clear = verify_on(&over, STOCK, 0.2, None, 24, &b);
    assert!(
        clear.findings.iter().all(|f| f.kind != "obstacle"),
        "a retract clears the clamp: {:?}",
        clear.findings
    );
    assert_eq!(clear.obstacle_moves, 0);

    // The same program on the same bench with the keep-out removed is the same program a report
    // that only ever says "clean" would show: this is the class of crash nothing else catches.
    let bare = verify_on(&through, STOCK, 0.2, None, 24, &bench());
    assert!(bare.findings.is_empty(), "nothing else knows the clamp is there: {:?}", bare.findings);
}

/// **A fixture is a solid, not a category.** The vise jaw the blank is clamped in is declared as
/// the L it really is, and the check sweeps the whole tool stack against it. A move into one is a
/// `fixture` **failure** that names the jaw, the part of the tool that met it and the line of the
/// program the operator opens — `line 4711, flute vs. vise jaw at Z 4.00`.
///
/// The move below is at Z = +4: above the blank, so no gouge, no shank collision and no table
/// check can see it. The only thing in the world that knows the jaw is there is the declaration.
#[test]
fn a_move_into_a_declared_vise_jaw_is_a_fixture_failure_naming_the_jaw_the_part_and_the_line() {
    use crate::cmd::cam_keepout::{KeepOut, Role, Shape};
    // 10 mm of steel standing 8 mm proud of the blank's +X edge: a fixed jaw, on the table.
    let jaw = KeepOut {
        name: "vise jaw".to_string(),
        shape: Shape::Box { min: [21.0, -20.0, -10.0], max: [31.0, 20.0, 8.0] },
        role: Role::Fixture,
        plate_hole: String::new(),
        margin: 0.0,
    };
    let mut b = bench();
    b.fixtures = vec![jaw];

    // A tool whose stack is known: 17 mm of flute, 40 mm to the collet, the widest collet the
    // spindle takes above that. The rapid walks 5 mm into the jaw's face.
    let mut dims = tool(Some(17.0));
    dims.overall_length = Some(40.0);
    let mut into = move_of(0, [-10.0, 0.0, 4.0], [40.0, 0.0, 4.0], true, 3.175);
    into.line = 4711;
    let program = Program {
        moves: vec![into],
        ops: one_op(0.5, 1.0),
        tools: vec![dims.clone()],
        spindle: None,
    };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &b);
    let hit: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "fixture").collect();
    assert_eq!(hit.len(), 1, "one move, one jaw: {:?}", report.findings);
    let f = hit[0];
    assert_eq!(f.severity, "failure", "a tool in a steel jaw stops the post");
    assert_eq!(f.fixture.as_deref(), Some("vise jaw"), "the jaw is named: {f:?}");
    assert_eq!(f.obstacle, None, "a fixture is not a keep-out: {f:?}");
    assert_eq!(f.part, Some(crate::cmd::cam_keepout::Part::Flute), "the flutes met it: {f:?}");
    assert_eq!(f.line, 4711, "the line travels with the finding: {f:?}");
    assert_eq!(f.mover, 0);
    assert!(f.into > 3.0, "the cutter is {} mm inside the face, not a graze: {f:?}", f.into);
    assert_eq!(report.fixture_moves, 1, "counted even though it is listed");
    assert_eq!(rank("fixture"), 0, "ranked with a gouge and a keep-out: the failure band");
        assert!(f.why.contains("vise jaw"), "the words name it: {}", f.why);

    // The same program on the bench without the jaw is clean: this is the class of crash nothing
    // else in the check can see.
    let bare = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    assert!(bare.findings.is_empty(), "nothing else knows the jaw is there: {:?}", bare.findings);

    // And a retract over the jaw is not a hit, at 20 mm up where the whole stack is clear.
    let mut over = program.clone();
    over.moves[0].from[2] = 20.0;
    over.moves[0].to[2] = 20.0;
    over.moves[0].line = 4712;
    let clear = verify_on(&over, STOCK, 0.2, None, 24, &b);
    assert!(clear.findings.iter().all(|f| f.kind != "fixture"), "a retract over the jaw clears it: {:?}", clear.findings);
}

/// **The tool body alone is not the risk.** A Ø6.35 cutter on a 12 mm shank clears the jaw it is
/// beside; the 8 mm collet nut 12 mm up from the tip does not. A check that swept only the cutter
/// passes this program — which is why the whole stack, tip to holder, is one composite.
#[test]
fn a_program_that_clears_the_vise_with_its_cutter_and_pushes_its_holder_through_it_is_refused() {
    use crate::cmd::cam_keepout::{KeepOut, Part, Role, Shape};
    // The jaw is 3.5 mm from the path's axis in X, and 14 mm tall.
    let jaw = KeepOut {
        name: "fixed jaw".to_string(),
        shape: Shape::Box { min: [21.0, -20.0, -10.0], max: [31.0, 20.0, 14.0] },
        role: Role::Fixture,
        plate_hole: String::new(),
        margin: 0.0,
    };
    let mut b = bench();
    b.fixtures = vec![jaw];

    // 6.35 mm cutter, 6 mm of flute, 12 mm to the collet, an 8 mm collet nut above that. The pass
    // runs at x = 17.5: the cutter's edge is 3.175 mm from the axis, the jaw's face is 3.5 mm away,
    // so the flutes (and the shank at the same radius) clear it by 0.325 mm; the nut, 4 mm to the
    // edge, is 0.5 mm inside it.
    let mut dims = tool(Some(6.0));
    dims.overall_length = Some(12.0);
    dims.holder_radius = 4.0;
    let mut pass = move_of(0, [17.5, -20.0, -4.0], [17.5, 20.0, -4.0], false, 3.175);
    pass.line = 2147;
    let program = Program {
        moves: vec![pass],
        ops: one_op(0.5, 1.0),
        tools: vec![dims.clone()],
        spindle: None,
    };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &b);
    let hit: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "fixture").collect();
    assert_eq!(hit.len(), 1, "the nut is in the jaw: {:?}", report.findings);
    let f = hit[0];
    assert_eq!(f.part, Some(Part::Holder), "the holder is what met it, not the cutter: {f:?}");
    assert!((f.into - 0.5).abs() < 0.05, "half a millimetre inside the face: {f:?}");
    assert_eq!(f.line, 2147);

    // The cutter alone clears it: the same pass with the nut at the cutter's own radius is clean.
    let mut thin = program.clone();
    thin.tools[0].holder_radius = 3.175;
    let clean = verify_on(&thin, STOCK, 0.2, None, 24, &b);
    assert!(clean.findings.iter().all(|f| f.kind != "fixture"), "the cutter and shank clear it: {:?}", clean.findings);

    // And the holder clears it too when the tool is long enough to stand it above the jaw: the
    // height of the nut, not the depth of the cut, is what decides.
    let mut long = program.clone();
    long.tools[0].overall_length = Some(30.0);
    let tall = verify_on(&long, STOCK, 0.2, None, 24, &b);
    assert!(tall.findings.iter().all(|f| f.kind != "fixture"), "a longer tool stands the nut clear: {:?}", tall.findings);
}

/// **The band and the presets are one set of numbers.** Every thermoplastic preset the library
/// publishes implies a chip load, and every one of them sits inside the band `cam.verify` judges
/// that material by — otherwise the advisory would warn about the very cut the library tells the
/// planner to make, and the two halves of the same card would disagree with each other.
///
/// It also pins the shape of the change: 103 tools, three resins each, 219 of them with a cutting
/// feed (the drills have none in this catalogue, which is their own documented case).
#[test]
fn every_library_thermoplastic_preset_sits_inside_the_band_that_judges_it() {
    let library = crate::tool_library::library().expect("the built-in tool library");
    let mut presets = 0usize;
    let mut with_feed = 0usize;
    for tool in &library.tools {
        for preset in &tool.presets {
            if !matches!(preset.material.as_str(), "PVC" | "CPVC" | "ABS") {
                continue;
            }
            presets += 1;
            let band = band_for(&preset.material).unwrap_or_else(|| panic!("{} has no band", preset.material));
            let (Some(feed), Some(rpm)) = (preset.feed, preset.rpm) else {
                assert_eq!(tool.kind, crate::tool_library::ToolKind::Drill, "{} {} is a cutter with no feed", tool.id, preset.material);
                continue;
            };
            with_feed += 1;
            let flutes = tool.flutes.expect("a cutter with a feed has flutes");
            #[allow(clippy::cast_precision_loss)]
            let chip = feed / (rpm * flutes as f64);
            assert!(
                chip >= band.lo && chip <= band.hi,
                "{}'s {} preset implies {chip:.4} mm per tooth, outside `{}`'s {:.3}–{:.3} mm band: the check would warn about the library's own cut",
                tool.id,
                preset.material,
                band.name,
                band.lo,
                band.hi
            );
        }
    }
    assert_eq!(presets, 309, "103 tools x PVC, CPVC and ABS");
    assert_eq!(with_feed, 219, "309 less the 90 drill presets, which publish no cutting feed");
}
// -------------------------------------------------------------------------------------------------
// The spindle, and the two feed ceilings that do not depend on the material.
//
// A posted program is moves *and* the words that turn the cutter: `M3`/`M4`, the `S` word, and
// the `G4` dwell after it. These build that side by hand — `Program.spindle` — so what is under
// test is the check and not the post. The post's own words are held to this model in
// `cam_tests.rs`, where a real job is planned, verified and posted.
// -------------------------------------------------------------------------------------------------

/// One cutting pass across the middle of `STOCK` at `z`, in operation `op`, as move `index`.
fn pass(index: usize, x: f64, z: f64, op: usize) -> VerifyMove {
    VerifyMove { arc_pad: 0.0, feed: None, from: [x, -8.0, z], to: [x, 8.0, z], rapid: false, radius: 3.175, slot: 0, op, index, line: 0 }
}

/// Three cutting passes 6 mm apart across the middle of the blank: the shortest program that
/// removes material on more than one move, so a word written between two of them lands mid-cut.
fn three_passes(z: f64, op: usize) -> Vec<VerifyMove> {
    [-6.0, 0.0, 6.0].iter().enumerate().map(|(index, x)| pass(index, *x, z, op)).collect()
}

/// The operation `one_op` describes, at the speed, feed and plunge a test names.
fn op_at(rpm: f64, feed: f64, plunge: f64) -> Vec<OpMeta> {
    vec![OpMeta { id: "pocket-1".to_string(), kind: "pocket".to_string(), tool: 0, stepdown: 1.0, stepover: 2.0, feed, plunge, rpm, stock_to_leave: 0.0, regions: Vec::new(), tab_height: None, tab_bridges: Vec::new() }]
}

/// A program whose spindle the file writes as `words`, with a 17 mm-flute Ø6.35 cutter.
fn program_with(moves: Vec<VerifyMove>, ops: Vec<OpMeta>, words: Vec<SpindleAt>) -> Program {
    Program { moves, ops, tools: vec![tool(Some(17.0))], spindle: Some(words) }
}

/// `M3 S<rpm>` and the post's own 3 s dwell, in front of move `at`.
fn spindle_on(at: usize, rpm: f64) -> SpindleAt {
    SpindleAt { at_move: at, word: cam_post::spindle::SpindleWord { op: Some(0), on: true, clockwise: true, rpm, dwell_s: 3.0 } }
}

/// `M5` and its dwell, in front of move `at`: the post writes one before the first tool change too.
fn spindle_off(at: usize) -> SpindleAt {
    SpindleAt { at_move: at, word: cam_post::spindle::SpindleWord { op: Some(0), on: false, clockwise: true, rpm: 0.0, dwell_s: 3.0 } }
}

/// The findings of one kind, in the order the reply lists them.
fn findings_of<'a>(report: &'a Report, kind: &str) -> Vec<&'a Finding> {
    report.findings.iter().filter(|f| f.kind == kind).collect()
}

/// Every finding that is **not** about material left standing.
///
/// Most of the tests below are about one move: a gouge, a shank in a wall, a rapid through stock.
/// They cut a single pass across a part whose whole floor has to come off, so the uncut check —
/// correctly — has something to say about every one of them: the part is nearly all still there.
/// The tests that are about that check say so by name; the rest look at their own kinds through
/// here, so a new finding kind cannot quietly turn a test of the gouge into a test of nothing.
fn not_uncut<'a>(report: &'a Report) -> Vec<&'a Finding> {
    report.findings.iter().filter(|f| f.kind != "missed_material").collect()
}

#[test]
fn a_cut_with_the_spindle_stopped_is_refused_at_its_move_and_names_the_operation() {
    // The post's own opening: `M5`, a dwell, and no `M3` before the first cutting move. The file
    // says the spindle is off when the cutter meets the work, which is a drag, not a cut.
    let program = program_with(three_passes(-2.0, 0), one_op(1.0, 2.0), vec![spindle_off(0)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "spindle");
    assert_eq!(found.len(), 1, "one finding for the operation, not one per move: {:?}", report.findings);
    let f = found[0];
    assert_eq!(f.severity, "failure", "a stopped cutter is not advice");
    assert_eq!(f.mover, 0, "at the first cutting move: {:?}", f);
    assert!(f.why.contains("pocket-1"), "the operation is named: {}", f.why);
    assert!(f.why.contains("move 0"), "and the move index: {}", f.why);
    assert!(f.why.contains("M5"), "and the word that did it: {}", f.why);
    assert_eq!(report.findings.len(), 1, "nothing else about this program is wrong: {:?}", report.findings);
}

#[test]
fn a_program_that_writes_no_spindle_word_and_cuts_is_refused() {
    // `Some(vec![])`: a program that says nothing about its spindle. That is not a description
    // without a spindle model (`None`) — it is the statement that no word ever turns the cutter,
    // and a cutting move under it is the same failure as an `M5`.
    let program = program_with(three_passes(-2.0, 0), one_op(1.0, 2.0), Vec::new());
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "spindle");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert_eq!(found[0].mover, 0);
    assert!(found[0].why.contains("no spindle word at all"), "{}", found[0].why);
    assert!(found[0].fix.contains("M3 S9000"), "the fix says what to write: {}", found[0].fix);
}

#[test]
fn an_air_cut_needs_no_spindle_at_all_and_verifies_clean() {
    // Every Z is above the blank's top (z = 0), so no move removes material: the program that
    // lifts the tool over the work is the one allowed to have no spindle.
    let air = program_with(three_passes(5.0, 0), one_op(1.0, 2.0), Vec::new());
    let report = verify_on(&air, STOCK, 0.2, None, 24, &bench());
    assert!(report.findings.is_empty(), "an air cut is not a failure: {:?}", report.findings);
    // The pair is the point: the same words at a depth that touches the work are refused.
    let cutting = program_with(three_passes(-2.0, 0), one_op(1.0, 2.0), Vec::new());
    let refused = verify_on(&cutting, STOCK, 0.2, None, 24, &bench());
    assert_eq!(findings_of(&refused, "spindle").len(), 1, "{:?}", refused.findings);
}

#[test]
fn the_spindle_at_3000_where_the_operation_declares_15000_names_both_numbers() {
    let program = program_with(three_passes(-2.0, 0), op_at(15_000.0, 889.0, 200.0), vec![spindle_on(0, 3000.0)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "spindle_speed");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    let f = found[0];
    assert_eq!(f.severity, "failure");
    assert_eq!(f.mover, 0, "where the cut runs slow: {:?}", f);
    assert!(f.why.contains("15000"), "the commanded speed: {}", f.why);
    assert!(f.why.contains("3000"), "the actual speed: {}", f.why);
    assert!(f.fix.contains("M3 S15000"), "and the fix names the word to write: {}", f.fix);
}

#[test]
fn a_spindle_above_the_machines_own_top_speed_is_refused_with_the_profiles_limit() {
    // The firmware clamps a speed it cannot reach, silently: the file says 20 000 and the cut runs
    // at the profile's 15 000. Both numbers are in the finding, and so is the field.
    let program = program_with(three_passes(-2.0, 0), op_at(20_000.0, 889.0, 200.0), vec![spindle_on(0, 20_000.0)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "spindle_speed");
    assert_eq!(found.len(), 1, "the operation asks for the speed it gets, so only the ceiling is wrong: {:?}", report.findings);
    assert!(found[0].why.contains("15000"), "{}", found[0].why);
    assert!(found[0].why.contains("spindle.max_rpm"), "the limit is cited: {}", found[0].why);
    // The same program on a machine whose spindle reaches 24 000 is clean of this finding.
    let faster = Bench { max_rpm: Some(24_000.0), ..bench() };
    let ok = verify_on(&program, STOCK, 0.2, None, 24, &faster);
    assert!(findings_of(&ok, "spindle_speed").is_empty(), "{:?}", ok.findings);
}

#[test]
fn a_feed_above_the_tools_own_chipload_ceiling_is_refused_at_the_speed_the_program_runs() {
    // A cutter whose presets top out at 0.020 mm a tooth, run at 3 000 rpm while the operation
    // declares 9 000. At 9 000 this 240 mm/min feed would take 0.013 mm a tooth and pass; at the
    // speed the file actually turns it takes 0.040 — twice the cutter's ceiling.
    let mut t = tool(Some(17.0));
    t.max_chipload = Some(0.020);
    let program = Program { moves: three_passes(-2.0, 0), ops: op_at(9000.0, 240.0, 200.0), tools: vec![t], spindle: Some(vec![spindle_on(0, 3000.0)]) };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "feed_ceiling");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    let f = found[0];
    assert_eq!(f.severity, "failure");
    assert!(f.why.contains("0.0400"), "the chip it computes: {}", f.why);
    assert!(f.why.contains("120 mm/min"), "and the ceiling at 3 000 rpm: {}", f.why);
    assert!(f.why.contains("3000 rpm"), "naming the speed it judged at: {}", f.why);
    // The material band is a different question and stays quiet: 0.040 is inside aluminum's.
    assert!(findings_of(&report, "chipload").is_empty(), "the band is not the ceiling: {:?}", report.findings);
}

#[test]
fn a_permissive_material_band_does_not_excuse_a_chip_above_the_tools_own_ceiling() {
    // 300 mm/min at 3 000 rpm on two flutes is 0.050 mm a tooth: inside PVC's 0.015–0.22 band, so
    // the band has nothing to say. The cutter's own number still refuses it.
    let mut t = tool(Some(17.0));
    t.max_chipload = Some(0.020);
    let program = Program { moves: three_passes(-2.0, 0), ops: op_at(3000.0, 300.0, 200.0), tools: vec![t], spindle: Some(vec![spindle_on(0, 3000.0)]) };
    let pvc_bench = Bench { material: "pvc".to_string(), ..bench() };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &pvc_bench);
    assert!(findings_of(&report, "chipload").is_empty(), "PVC's band allows this chip: {:?}", report.findings);
    let found = findings_of(&report, "feed_ceiling");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert!(found[0].why.contains("120 mm/min"), "3 000 × 2 × 0.020: {}", found[0].why);
    assert!(found[0].fix.contains("120 mm/min"), "the fix says what to slow to: {}", found[0].fix);
}

#[test]
fn a_feed_above_the_machines_clamp_is_refused_and_cites_the_profile_it_read() {
    let program = program_with(three_passes(-2.0, 0), op_at(9000.0, 3200.0, 200.0), vec![spindle_on(0, 9000.0)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "feed_ceiling");
    assert_eq!(found.len(), 1, "one clamp, one finding: {:?}", report.findings);
    let why = &found[0].why;
    assert!(why.contains("feeds.max_feed_xy"), "the field is cited: {why}");
    assert!(why.contains("3000"), "and the profile's number: {why}");
    assert!(why.contains("carvera_c1"), "and the profile itself, not a constant: {why}");
    // The number is the profile's: a machine that allows 4 000 mm/min passes the same program.
    let generous = Bench { max_feed_xy: Some(4000.0), ..bench() };
    let ok = verify_on(&program, STOCK, 0.2, None, 24, &generous);
    assert!(findings_of(&ok, "feed_ceiling").is_empty(), "{:?}", ok.findings);
}

#[test]
fn a_plunge_above_the_machines_z_rate_is_refused_and_a_profile_without_one_falls_back_to_xy() {
    // The C1 publishes no `feeds.max_feed_z`, so a plunge is held to the XY clamp — which 800
    // mm/min is well inside.
    let program = program_with(three_passes(-2.0, 0), op_at(9000.0, 889.0, 800.0), vec![spindle_on(0, 9000.0)]);
    let c1 = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    assert!(findings_of(&c1, "feed_ceiling").is_empty(), "{:?}", c1.findings);
    // A profile that does publish one is held to it.
    let z_clamped = Bench { max_feed_z: Some(500.0), ..bench() };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &z_clamped);
    let found = findings_of(&report, "feed_ceiling");
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].why.contains("feeds.max_feed_z"), "{}", found[0].why);
    // And a profile with no Z rate whose XY clamp the plunge is past says which field it used.
    // The feed is inside that clamp, so the plunge is the only thing that can fire.
    let tight_program = program_with(three_passes(-2.0, 0), op_at(9000.0, 389.0, 800.0), vec![spindle_on(0, 9000.0)]);
    let tight = Bench { max_feed_xy: Some(400.0), ..bench() };
    let report = verify_on(&tight_program, STOCK, 0.2, None, 24, &tight);
    let found = findings_of(&report, "feed_ceiling");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert!(found[0].why.contains("feeds.max_feed_xy, which is what a profile with no Z rate falls back to"), "{}", found[0].why);
}

#[test]
fn a_spindle_stopped_between_two_cutting_moves_is_refused_mid_cut() {
    // `M3` before the first pass, `M5` between the second and third: the cutter is still in the
    // work when the file stops it.
    let program = program_with(three_passes(-2.0, 0), one_op(1.0, 2.0), vec![spindle_on(0, 9000.0), spindle_off(2)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "spindle");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert_eq!(found[0].mover, 2, "the word sits in front of move 2, with move 1 still cutting: {:?}", found[0]);
    assert!(found[0].why.contains("mid-cut"), "{}", found[0].why);
    assert!(found[0].why.contains("M5"), "{}", found[0].why);
}

#[test]
fn a_spindle_speed_changed_between_two_cutting_moves_is_refused_mid_cut() {
    // `M3 S9000` before the first pass, `M3 S12000` between the second and third: the operation
    // asks for one speed and the file changes it with the cutter still in the work — the other
    // half of "stopped or changed during a cut".
    let program = program_with(three_passes(-2.0, 0), one_op(1.0, 2.0), vec![spindle_on(0, 9000.0), spindle_on(2, 12_000.0)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    let found = findings_of(&report, "spindle");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert_eq!(found[0].mover, 2, "the word sits in front of move 2, with move 1 still cutting: {:?}", found[0]);
    assert!(found[0].why.contains("changed"), "a change, not a stop: {}", found[0].why);
    assert!(found[0].why.contains("12000"), "naming the speed it changed to: {}", found[0].why);
    assert!(found[0].fix.contains("retract"), "and where the word belongs: {}", found[0].fix);
}

#[test]
fn a_program_that_turns_the_spindle_at_the_operations_own_speed_is_clean() {
    // The post's own shape: `M3 S9000` and its dwell in front of the first move, `M5` after the
    // last one. Nothing about this program is a finding.
    let program = program_with(three_passes(-2.0, 0), one_op(1.0, 2.0), vec![spindle_on(0, 9000.0), spindle_off(3)]);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    assert!(report.findings.is_empty(), "{:?}", report.findings);
}

#[test]
fn a_program_that_does_not_model_its_spindle_makes_no_spindle_claim() {
    // `None` is a description with no spindle in it, not a program with a stopped one: the check
    // says it did not judge the spindle rather than failing the cut.
    let program = Program { moves: three_passes(-2.0, 0), ops: one_op(1.0, 2.0), tools: vec![tool(Some(17.0))], spindle: None };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &bench());
    assert!(findings_of(&report, "spindle").is_empty(), "{:?}", report.findings);
    assert!(findings_of(&report, "spindle_speed").is_empty(), "{:?}", report.findings);
}

#[test]
fn the_spindle_and_the_feed_ceiling_are_findings_of_their_own_kinds() {
    // The operator has to see which check fired: a stopped spindle, a wrong speed and a feed past
    // the cutter's ceiling are three kinds, and they sort in that order — the post stoppers first.
    assert!(rank("spindle") < rank("spindle_speed"), "a stopped spindle outranks a slow one");
    assert!(rank("spindle_speed") < rank("feed_ceiling"), "and a wrong speed outranks a feed");
    assert!(rank("feed_ceiling") < rank("chipload"), "the ceiling is a stop; the band is advice");
}

// ---------------------------------------------------------------- cam.verify: material left standing
//
// The complement of a gouge. These build the part and the program by hand so what is under test is
// the diff — `(stock − part)` against what the simulation cut — not the planner.

/// A puck: a disc of radius `r` whose own top surface is at `z`, as a fan of triangles wound CCW
/// seen from +Z.
///
/// A disc rather than a square because a round cutter can actually make one: a square pocket's
/// corner is outside every path a Ø6.35 tool may take inside it, so a square floor would be a
/// "missed" corner on every program — a true statement about round tools, and not what these tests
/// are about.
fn puck(r: f64, z: f64) -> Vec<[[f64; 3]; 3]> {
    let n = 72;
    let mut tris = Vec::with_capacity(n);
    for k in 0..n {
        let a0 = std::f64::consts::TAU * k as f64 / n as f64;
        let a1 = std::f64::consts::TAU * (k + 1) as f64 / n as f64;
        tris.push([[0.0, 0.0, z], [r * a0.cos(), r * a0.sin(), z], [r * a1.cos(), r * a1.sin(), z]]);
    }
    tris
}

/// One concentric pass of `segments` chords at `radius`, at `z`: what a pocket leaves behind when
/// its stepover is wider than its cutter.
fn circle(radius: f64, z: f64, segments: usize, first: usize, cutter: f64) -> Vec<VerifyMove> {
    (0..segments)
        .map(|k| {
            let a0 = std::f64::consts::TAU * k as f64 / segments as f64;
            let a1 = std::f64::consts::TAU * (k + 1) as f64 / segments as f64;
            move_of(
                first + k,
                [radius * a0.cos(), radius * a0.sin(), z],
                [radius * a1.cos(), radius * a1.sin(), z],
                false,
                cutter,
            )
        })
        .collect()
}

/// A zigzag raster over `[x0, x1] × [y0, y1]` at `z`, its passes `step` apart: the shape a pocket
/// operation clears a picked region with.
fn raster(x0: f64, x1: f64, y0: f64, y1: f64, step: f64, z: f64, cutter: f64, first: usize) -> Vec<VerifyMove> {
    let span = (y1 - y0).max(0.0);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = if step > 1e-9 { ((span / step).ceil().max(1.0)) as usize } else { 1 };
    #[allow(clippy::cast_precision_loss)]
    let dy = span / n as f64;
    (0..=n)
        .map(|k| {
            #[allow(clippy::cast_precision_loss)]
            let y = y0 + dy * k as f64;
            let (a, b) = if k % 2 == 0 { (x0, x1) } else { (x1, x0) };
            move_of(first + k, [a, y, z], [b, y, z], false, cutter)
        })
        .collect()
}

fn pocket(moves: Vec<VerifyMove>, stepover: f64) -> Program {
    Program { moves, ops: one_op(1.0, stepover), tools: vec![tool(Some(17.0))], spindle: None }
}

#[test]
fn a_step_wider_than_the_cutter_leaves_a_ring_and_the_ring_is_refused_by_name() {
    // A Ø30 puck whose floor is 3 mm below the stock top. The pocket runs two concentric passes —
    // 11.825 mm out (the disc reaches the wall at 15) and 3.825 mm in — an 8 mm step on a Ø6.35
    // cutter: 1.65 mm of floor is left standing in a ring between them.
    //
    // This is the failure the card is about: every other check passes it, the simulation shows a
    // clean floor in most of the pocket, and the part is short 3 mm of material in a ring the
    // operator only finds when the job is off the machine.
    let (target, _) = Target::build(&puck(15.0, -3.0), STOCK, 0.2).expect("a map");
    let mut moves = circle(11.825, -3.0, 96, 0, 3.175);
    moves.extend(circle(3.825, -3.0, 96, 96, 3.175));
    let report = verify(&pocket(moves, 8.0), STOCK, 0.2, Some(&target), 24);
    assert!(findings_of(&report, "gouge").is_empty(), "nothing went too deep: {:?}", report.findings);
    let missed = findings_of(&report, "missed_material");
    // Two places, and both are true. The ring is the one this test is about; the second is the
    // pinhole the inner pass leaves at the centre of the puck — its cutter runs 3.825 mm out with
    // a 3.175 mm radius, so the disc's own inner edge stops 0.65 mm from the centre and the middle
    // is never cut. An operator has to be told about both, and neither is a raster artefact: each
    // is a connected run of cells the program provably never reached.
    assert_eq!(missed.len(), 2, "the ring and the pinhole at its centre: {:?}", report.findings);
    let f = missed
        .iter()
        .find(|f| (7.0..=8.65).contains(&f.at[0].hypot(f.at[1])))
        .cloned()
        .unwrap_or_else(|| panic!("no finding names the ring between the passes: {missed:?}"));
    let radius = f.at[0].hypot(f.at[1]);
    // The gap is between the inner edge of the outer pass (11.825 − 3.175 = 8.65) and the outer
    // edge of the inner one (3.825 + 3.175 = 7.0): the finding has to name a point in it, not the
    // middle of the pocket and not the wall.
    assert!((7.0..=8.65).contains(&radius), "the finding names the ring, at {:?}", f.at);
    assert!((f.into - 3.0).abs() < 1e-6, "the ring stands the full depth of the pocket proud: {f:?}");
    assert!(f.why.contains("3.00 mm above the part's own surface"), "{}", f.why);
    assert!(f.why.contains('%'), "the finding says what share of the region is untouched: {}", f.why);
    assert!(report.missed_cells > 800, "the ring is an area, not a speck: {} cells", report.missed_cells);
    assert_eq!(report.missed_places, 2, "the ring and the pinhole: {}", report.missed_places);
    assert_eq!(f.severity, "failure", "material left standing is a part, not advice");
}

#[test]
fn an_operation_that_clears_half_a_region_is_refused_with_the_fraction_it_left() {
    // A Ø30 puck 2 mm below the stock top, cleared down its left side only: the last pass runs at
    // x = −2.825, so the cutter's disc reaches x = 0.35 and the rest of the picked region is
    // untouched floor. The finding says which share of it.
    let (target, _) = Target::build(&puck(15.0, -2.0), STOCK, 0.2).expect("a map");
    let mut moves = Vec::new();
    let mut index = 0;
    for x in [-11.825, -8.825, -5.825, -2.825] {
        let pass = raster(x, x, -11.825, 11.825, 3.0, -2.0, 3.175, index);
        index += pass.len();
        moves.extend(pass);
    }
    let report = verify(&pocket(moves, 3.0), STOCK, 0.2, Some(&target), 24);
    let missed = findings_of(&report, "missed_material");
    // More than one place, and each is true: the untouched right half is one place — 4-connected
    // round the rim crescent the straight passes cannot reach — and the rim beyond the passes'
    // endpoints makes small places of their own. What the operator needs from any of them is the
    // share of the region still standing, so that is what is asserted.
    assert!(!missed.is_empty(), "the untouched floor is reported: {:?}", report.findings);
    let f = missed[0];
    assert!(f.why.contains('%'), "the fraction is in the words: {}", f.why);
    let share: f64 = missed
        .iter()
        .filter_map(|f| {
            f.why
                .split('%')
                .next()
                .and_then(|s| s.rsplit(' ').next())
                .and_then(|s| s.parse().ok())
        })
        .fold(0.0_f64, f64::max);
    assert!((40.0..=60.0).contains(&share), "about half the region is untouched, not {share}%: {}", f.why);
    assert!(report.missed_cells > 3000, "half a Ø30 floor at a 0.2 mm cell: {}", report.missed_cells);
}

#[test]
fn a_pocket_that_takes_its_whole_floor_reports_nothing() {
    // The same puck cleared properly: concentric passes 3.3 mm apart on a Ø6.35 cutter overlap by
    // most of their width, the outermost disc reaches the wall and the inmost covers the middle.
    // Every cell of the floor is cut to the part's own surface, so the check has nothing to say.
    let (target, _) = Target::build(&puck(15.0, -2.0), STOCK, 0.2).expect("a map");
    let mut moves = Vec::new();
    let mut index = 0;
    for radius in [11.825, 8.5, 5.2, 1.9, 0.0] {
        let pass = circle(radius, -2.0, 96, index, 3.175);
        index += pass.len();
        moves.extend(pass);
    }
    let report = verify(&pocket(moves, 3.3), STOCK, 0.2, Some(&target), 24);
    assert!(report.findings.is_empty(), "a floor cut everywhere is clean: {:?}", report.findings);
    assert_eq!(report.missed_cells, 0);
    assert_eq!(report.missed_places, 0);
}

/// A 20 × 20 plate whose face is the stock's top, with one straight groove of `depth` from `x0`
/// to `x1`: an engraved stroke, as this check's height map sees one.
fn plate_with_groove(x0: f64, x1: f64, depth: f64) -> Vec<[[f64; 3]; 3]> {
    let mut tris = slab(-10.0, -10.0, x0, 10.0, 0.0);
    tris.extend(slab(x0, -10.0, x1, 10.0, -depth));
    tris.extend(slab(x1, -10.0, 10.0, 10.0, 0.0));
    tris.push([[-10.0, -10.0, -5.0], [10.0, 10.0, -5.0], [10.0, -10.0, -5.0]]);
    tris.push([[-10.0, -10.0, -5.0], [-10.0, 10.0, -5.0], [10.0, 10.0, -5.0]]);
    tris
}

/// **A groove narrower than the map's cell is not an uncovered region: the map cannot place it.**
///
/// The cap's boss carries moulded lettering 0.295 mm wide and 0.254 mm deep, cut by a V-bit whose
/// flank leaves some of the stroke's floor standing. At the referee's 0.40 mm cell the stroke is
/// narrower than one cell, so every cell inside it has the boss' face for a neighbour: the map
/// reads a pit one cell across, not ground the program failed to clear. The same program on the
/// same stock reads clean at 0.15 and 0.20 mm, which is the map resolving the stroke; charging the
/// coarse cell is charging the grid. A level a cell wide or more is still the program's: the test
/// after this one pins that half.
#[test]
fn a_groove_narrower_than_the_map_is_not_an_uncovered_region() {
    // 0.295 mm wide, centred on the 0.2 mm cell column at a 0.4 mm cell: one cell of the map.
    let (target, _) = Target::build(&plate_with_groove(0.0525, 0.3475, 0.254), STOCK, 0.4).expect("a map");
    assert!((target.cell_mm - 0.4).abs() < 1e-9, "the map's own cell: {}", target.cell_mm);
    // The map holds the stroke at the cell that covers it, and the face either side.
    assert!((target.at(0.2, 0.0) + 0.254).abs() < 1e-9, "the stroke's floor: {}", target.at(0.2, 0.0));
    assert!(target.at(0.6, 0.0).abs() < 1e-9, "the face beside it: {}", target.at(0.6, 0.0));
    assert!(target.pit_here(0.2, 0.0), "a level with higher neighbours and no lower one is a pit");
    assert!(!target.pit_here(0.6, 0.0), "the face beside it is not");

    // The V-bit traced the stroke's middle 0.10 mm, so 0.15 mm of the stroke's floor stands.
    let mut field = Field::at_cell(STOCK, 0.4);
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, _] = field.cell_centre(i, j);
            if (0.0525..0.3475).contains(&x) {
                field.depth[j * field.nx + i] = 0.104;
            }
        }
    }
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(9.0))], spindle: None };
    let (places, cells, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    assert_eq!(cells, 0, "a sub-cell pit is not charged: drove {}", places.len());
    assert!(places.is_empty(), "and no place names it: drove {}", cells);
}

/// **A level two or more cells wide is ground, not a pit**, so material left standing in it is
/// still the program's — the coarse map can resolve it, and `pit_here` must not excuse it.
#[test]
fn a_level_wider_than_the_pit_reads_as_ground_and_is_still_refused() {
    // 1.2 mm wide at a 0.4 mm cell: three cell columns, at −0.2, 0.2 and 0.6 mm.
    let (target, _) = Target::build(&plate_with_groove(-0.4, 0.8, 0.254), STOCK, 0.4).expect("a map");
    assert!(target.pit_here(-0.2, 0.0), "the level's own rim reads as a pit");
    assert!(!target.pit_here(0.2, 0.0), "its middle does not: it has no higher neighbour east or west");

    let mut field = Field::at_cell(STOCK, 0.4);
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, _] = field.cell_centre(i, j);
            if (-0.4..0.8).contains(&x) {
                field.depth[j * field.nx + i] = 0.104;
            }
        }
    }
    // A cutter that can stand in a 1.2 mm level (Ø1.00), so what this pins is the *pit* excuse and
    // nothing about the rack: material left in a level some disc fits is the program's, however
    // narrow the level is. The passage reading is pinned one test below at a Ø6.35 cutter.
    let fine = ToolDims { radius: 0.5, ..tool(Some(9.0)) };
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![fine], spindle: None };
    let (places, cells, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    assert!(cells > 0, "three quarters of the level is not excused by its rim");
    let place = places.first().unwrap_or_else(|| panic!("no place names the standing level"));
    assert_eq!(
        place.severity, "failure",
        "a level the map can resolve, entered by a cutter that fits it, is the program's: {:?}",
        place
    );
    assert!((place.into_mm - 0.15).abs() < 1e-6, "0.15 mm stands: {:?}", place);
}

/// **A place is named by one coordinate however its cells are rounded.**
///
/// The coordinate a place reports is the one an operator types into `cam.verify.accept`, so it has
/// to be a function of the place — its cells and what they hold — and of nothing else. Until
/// `PLACE_REP_MM`, the named cell was the strict maximum of the standing material, and on a ridge
/// that maximum is a handful of microns deep and moves with the simulation's own rounding: the
/// cover lid's side B reported one place at `(-12.23, -47.50)` in the check that followed the plan
/// and at `(-13.28, -47.20)` once the job was saved and reopened, and the first coordinate then
/// named nothing at all (`t_dae01654`).
///
/// The same ground is read here five times, each time with a different cell of it a hair deeper
/// than the rest — which is exactly the difference between one session and the next. The strict
/// maximum moves to that cell every time; the place's coordinate must not.
#[test]
fn a_place_is_named_by_one_coordinate_however_its_cells_are_rounded() {
    const TOP: f64 = -3.0;
    const NEED: f64 = -TOP;
    const STAND: f64 = 0.200;
    // Within `PLACE_REP_MM` of the deepest, so it is the same depth as its neighbours: this is the
    // simulation's rounding, not a ridge of its own.
    const HAIR: f64 = 0.006;

    // Flat ground 3 mm below the stock's top, so every present cell needs `NEED` mm taken off.
    let (target, _) = Target::build(&slab(-10.0, -10.0, 10.0, 10.0, TOP), STOCK, 0.2).expect("a map");
    let probe = Field::at_cell(STOCK, 0.2);
    // Ground the program never took: a 6 x 4 patch of cells in the middle of the plate, as a ridge
    // between two passes reads at a 0.2 mm cell.
    let mut patch: Vec<usize> = Vec::new();
    for j in 0..probe.ny {
        for i in 0..probe.nx {
            let [x, y] = probe.cell_centre(i, j);
            if x.abs() < 0.5999 && y.abs() < 0.3499 {
                patch.push(j * probe.nx + i);
            }
        }
    }
    assert!(patch.len() >= 16, "a patch wide enough to have an inside: {}", patch.len());
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(9.0))], spindle: None };

    let mut named: Vec<[f64; 3]> = Vec::new();
    let mut hairs: Vec<usize> = Vec::new();
    for k in [0usize, 5, 9, 17, 23] {
        let hair = patch[k.min(patch.len() - 1)];
        // The program took every cell down to the design's own surface, except the patch: on the
        // patch the standing material is `STAND`, and one cell of it a hair deeper.
        let mut field = Field::at_cell(STOCK, 0.2);
        for j in 0..field.ny {
            for i in 0..field.nx {
                field.depth[j * field.nx + i] = NEED;
            }
        }
        for &at in &patch {
            field.depth[at] = NEED - if at == hair { STAND + HAIR } else { STAND };
        }
        let (places, _, _) = uncut_places(&target, &field, STOCK[2], &program, 128);
        assert_eq!(places.len(), 1, "one patch of ground is one place: {:?}", places);
        let place = &places[0];
        // The depth the finding states is the place's deepest material, whatever cell names it.
        assert!((place.into_mm - (STAND + HAIR)).abs() < 1e-6, "{:?}", place);
        named.push(place.at);
        hairs.push(hair);
    }
    assert!(hairs.windows(2).all(|w| w[0] != w[1]), "each run rounds a different cell deepest: {hairs:?}");
    let first = named[0];
    for (n, at) in named.iter().enumerate() {
        assert_eq!(
            [at[0], at[1]],
            [first[0], first[1]],
            "run {n} names the place at a different coordinate: {named:?}"
        );
    }
    // And it is the lowest-indexed cell of the place, which is a fact about the cell set.
    let [x, y] = probe.cell_centre(patch[0] % probe.nx, patch[0] / probe.nx);
    assert!((first[0] - x).abs() < 1e-9 && (first[1] - y).abs() < 1e-9, "named at {first:?}, the patch starts at ({x}, {y})");
}

/// **A groove walled in on both sides and narrower than every mounted cutter is the rack's limit,
/// not the program's — and the check says so without needing a plan to have declined it.**
///
/// The E13g lid's side B carries a V channel 1.2 mm across at 1.36 mm deep between two shelves
/// (measured on the design's own STEP: a 0.8 mm flat floor with a 0.2 mm ramp either side). A
/// Ø3.175 leaves the whole channel standing, and `cam.verify` reported it as a **failure** because
/// the planner's `skipped` list is joined by depth alone: the level row is at 24.35 mm and the
/// material's own ground is at 23.91 mm — 0.44 mm apart, past the 0.30 mm the join tolerates — so a
/// level the plan had already left standing read as a fresh miss. The passage's width against the
/// narrowest mounted cutter is the same measurement the planner made, taken from the material the
/// simulation left, and no re-path of this program can change it. It is advice: mount the narrower
/// cutter or open the passage in the design.
#[test]
fn a_passage_narrower_than_every_mounted_cutter_is_advice_without_a_declined_level() {
    // 1.2 mm wide, 1.36 mm deep, at the referee's 0.20 mm cell: six cell columns, forty times
    // finer than the feature it charges.
    let (target, _) = Target::build(&plate_with_groove(-0.6, 0.6, 1.36), STOCK, 0.2).expect("a map");
    let mut field = Field::at_cell(STOCK, 0.2);
    // The program never cut the channel at all: the full depth stands, as it does on the lid.
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, _] = field.cell_centre(i, j);
            if (-0.6..0.6).contains(&x) {
                field.depth[j * field.nx + i] = 0.0;
            }
        }
    }
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(25.0))], spindle: None };
    let (places, _, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    let place = places
        .iter()
        .find(|p| p.at[0].abs() < 0.6)
        .unwrap_or_else(|| panic!("no place names the passage: {places:?}"));
    assert_eq!(place.severity, "warning", "no cutter in the rack fits it, so re-pathing cannot help: {place:?}");
    assert!((place.into_mm - 1.36).abs() < 1e-6, "the whole channel stands: {place:?}");
    assert!(place.why.contains("passage is 1.20 mm across"), "the finding names the width: {}", place.why);
    assert!(place.why.contains("narrow enough"), "and the rack: {}", place.why);
    assert!(
        place.why.contains("never named this place"),
        "with no plan skip to quote it is this check's own reading, and says so: {}",
        place.why
    );
    assert!(place.fix.contains("no re-path"), "the advice is a cutter or the design: {}", place.fix);

    // **The same channel with a cutter that does fit is the program's.** 1.0 mm disc, 1.2 mm
    // passage: some path in this rack's program could take it, and the place has to stay a failure.
    let fine = ToolDims { radius: 0.5, ..tool(Some(25.0)) };
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![fine], spindle: None };
    let (places, _, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    let place = places
        .iter()
        .find(|p| p.at[0].abs() < 0.6)
        .unwrap_or_else(|| panic!("no place names the passage: {places:?}"));
    assert_eq!(place.severity, "failure", "a Ø1.00 disc fits the passage: {place:?}");
}

/// A 20 × 20 plate whose face is the stock's top, with several straight grooves cut into it, each
/// `(x0, x1, depth)` left to right: the shape a face with several strokes has, as this check's
/// height map sees it. Two grooves are two places, visited by the grid in the order given.
fn plate_with_grooves(grooves: &[(f64, f64, f64)]) -> Vec<[[f64; 3]; 3]> {
    let mut tris = Vec::new();
    let mut edge = -10.0;
    for &(x0, x1, depth) in grooves {
        tris.extend(slab(edge, -10.0, x0, 10.0, 0.0));
        tris.extend(slab(x0, -10.0, x1, 10.0, -depth));
        edge = x1;
    }
    tris.extend(slab(edge, -10.0, 10.0, 10.0, 0.0));
    tris.push([[-10.0, -10.0, -5.0], [10.0, 10.0, -5.0], [10.0, -10.0, -5.0]]);
    tris.push([[-10.0, -10.0, -5.0], [-10.0, 10.0, -5.0], [10.0, 10.0, -5.0]]);
    tris
}

/// **The list is cut on the check's own reading, not on the order the grid walks it.**
///
/// The report is capped, and the places used to be truncated to that cap **before** being sorted:
/// the reply kept whichever places the row-major walk met first, which is not "the worst first" no
/// matter what the sentence above the sort said. On the E13g lid that gave a report of shallow
/// specks near the top of the blank while the deep places an operator fixes were never named.
#[test]
fn the_deepest_places_are_kept_when_the_places_are_cut_to_the_caller_s_limit() {
    // Two strokes 8 mm wide on a 20 mm plate, the shallow one first in grid order (x ascends): a
    // cut made before the sort reports the 0.8 mm crevice near x = −5 and never names the 2.5 mm
    // floor at x = +5. Neither is narrower than the Ø6.35 mounted, so both are the program's.
    let (target, _) = Target::build(&plate_with_grooves(&[(-9.0, -1.0, 0.8), (1.0, 9.0, 2.5)]), STOCK, 0.2).expect("a map");
    // Nothing cut at all: every stroke stands at its own depth.
    let field = Field::at_cell(STOCK, 0.2);
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(25.0))], spindle: None };
    let (places, _, found) = uncut_places(&target, &field, STOCK[2], &program, 1);
    assert_eq!(found, 2, "both strokes are places, and the count is the whole number: {places:?}");
    assert_eq!(places.len(), 1, "the list is the caller's limit: {places:?}");
    assert!((places[0].into_mm - 2.5).abs() < 1e-6, "the deepest place is the one the cut keeps: {places:?}");
    assert!(places[0].at[0] > 1.0, "and it is the stroke on the right, not the one the grid met first: {places:?}");
}

/// **A failure beyond the cap still reaches the verdict, and a warning never spends its place.**
///
/// Severity is only known once a place has been read, and a warning can stand deeper than a
/// failure: a channel no mill fits is advice, and it can be the deepest thing on the part. Ordering
/// by depth and cutting, then assigning severity, is what let a real job post a file that named
/// five countersink mouths where the part had six — `checks.rs` reads its verdict off exactly this
/// list (the findings, filtered for a `missed_material` failure), so a place the list dropped was a
/// failure the verdict never saw.
#[test]
fn a_failure_beyond_the_cap_still_reaches_the_verdict() {
    // The 1.2 mm channel is met first by the grid and stands 2.8 mm deep; no mill on this rack
    // fits it, so it is advice. The 8 mm pocket at x = +6 stands 1.0 mm deep and IS the program's.
    let (target, _) = Target::build(&plate_with_grooves(&[(-9.0, -7.8, 2.8), (2.0, 10.0, 1.0)]), STOCK, 0.2).expect("a map");
    let field = Field::at_cell(STOCK, 0.2);
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(25.0))], spindle: None };
    let (all, _, found) = uncut_places(&target, &field, STOCK[2], &program, 24);
    assert_eq!(found, 2, "{all:?}");
    assert!(all.iter().any(|p| p.severity == "warning"), "the channel nothing fits is advice: {all:?}");
    assert!(all.iter().any(|p| p.severity == "failure"), "the pocket a cutter fits is the program's: {all:?}");

    // One place of room: the list keeps the failure, and the count still says two places.
    let report = verify(&program, STOCK, 0.2, Some(&target), 1);
    assert_eq!(report.missed_places, 2, "the count is every place found, not the list's length");
    assert_eq!(report.findings.len(), 1, "the list is the caller's limit: {:?}", report.findings);
    let listed = &report.findings[0];
    assert_eq!(listed.kind, "missed_material");
    assert_eq!(listed.severity, "failure", "a warning does not take a failure's place: {listed:?}");
    assert!(listed.at[0] > 1.0, "the pocket, not the deeper channel: {listed:?}");
}

/// **Sloped ground is open on one side, so material left on it is still the program's.**
///
/// Every cell of a ramp stands at its own height, so the map's "level" under any one of them is a
/// cell wide — the same width a passage narrower than the cutter has. What separates them is the
/// ground that ends the cell: a passage is walled in by ground the design keeps on *both* sides,
/// and a ramp (or the foot of a wall) has it on one side only, so a cutter reaches the material
/// from the open side and a re-path can take it. Without that reading the flank of every slip of
/// draft would be excused as a passage, which is the mistake `level_room`'s `walled` exists to
/// avoid.
#[test]
fn material_left_on_sloped_ground_is_not_excused_as_a_passage() {
    let (target, _) = Target::build(&ramp(-5.0, 5.0), STOCK, 0.2).expect("a map");
    let mut field = Field::at_cell(STOCK, 0.2);
    // Nothing cleared: the whole slope stands at the top of the blank.
    for cell in &mut field.depth {
        *cell = 0.0;
    }
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(25.0))], spindle: None };
    let (places, _, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    assert!(!places.is_empty(), "material over the part is claimed");
    assert!(
        places.iter().all(|p| p.severity == "failure"),
        "a slope is open on one side: {places:?}"
    );
}

#[test]
fn one_index_of_a_turned_job_claims_no_missed_material() {
    // The ring program above leaves 3 mm of the puck standing, and on a flat setup that is a
    // refusal. It is also exactly what one index of a rotary job looks like: the pass cuts the
    // face it is presented with, and the stock the *other* indexes are there to remove stands in
    // this index's field on purpose. `uncut: false` is how `cam.verify` says so, and it has to
    // actually suppress the check rather than merely relabel it — otherwise every 4th-axis job
    // would be refused for the work it is about to do.
    let (target, _) = Target::build(&puck(15.0, -3.0), STOCK, 0.2).expect("a map");
    let mut moves = circle(11.825, -3.0, 96, 0, 3.175);
    moves.extend(circle(3.825, -3.0, 96, 96, 3.175));
    let program = pocket(moves, 8.0);
    let flat = verify_on(&program, STOCK, 0.2, Some(&target), 24, &bench());
    assert!(!findings_of(&flat, "missed_material").is_empty(), "the same program on a flat setup is refused");
    let indexed = verify_on_with(&program, STOCK, 0.2, Some(&target), 24, &bench(), false);
    assert!(findings_of(&indexed, "missed_material").is_empty(), "one index makes no uncut claim: {:?}", indexed.findings);
    assert_eq!(indexed.missed_cells, 0, "and the count agrees with the list");
    assert_eq!(indexed.missed_places, 0);
}

#[test]
fn the_uncut_check_costs_less_than_a_second_on_the_finest_legal_field() {
    // The 160 × 160 mm blank the pinned E13g job is cut from, at the finest cell a field may hold:
    // 0.131 mm is 1 221 × 1 221 = 1 490 841 cells, and 0.1 mm would be 2 560 000, past
    // `MAX_CELLS`. The whole check — the gouge walk, the target diff and its labelling — has to
    // answer in under a second at that size, or every post pays for it.
    assert_eq!(crate::cmd::cam_field::cells_for([160.0, 160.0, 26.0], 0.131), [1221, 1221]);
    assert!(
        crate::cmd::cam_field::cells_for([160.0, 160.0, 26.0], 0.1).iter().product::<usize>() > crate::cmd::cam_field::MAX_CELLS,
        "0.1 mm is past the field's cap on this blank, which is why 0.131 mm is the finest legal cell"
    );
    let (target, _) = Target::build(&slab(-80.0, -80.0, 80.0, 80.0, -3.0), [160.0, 160.0, 26.0], 0.131).expect("a map");
    // Two passes: the point of the measurement is the field and the target diff, not how long the
    // simulation takes to sweep a hundred passes.
    let program = pocket(raster(-70.0, 70.0, -70.0, 70.0, 200.0, -3.0, 3.175, 0), 5.0);
    let report = verify_on(&program, [160.0, 160.0, 26.0], 0.131, Some(&target), 24, &bench());
    assert_eq!(report.cells, 1_490_841, "the whole blank, at the finest cell");
    assert!(report.ms < 1000.0, "the check took {:.0} ms on {} cells", report.ms, report.cells);
    // And it did the work: a 5 mm stepover on a Ø6.35 cutter leaves ridges between the passes, so
    // this program is a missed-material refusal at any cell size — the point of the timing is that
    // it is one it reached in time.
    assert!(report.missed_cells > 0, "the wide stepover is found at this resolution too");
}

/// **The other half of a clean pass: the number it cleared by.**
///
/// A check that says nothing when it finds nothing cannot be told from one that never looked at the
/// holder. A 6.35 mm cutter with 17 mm of flute cutting 6 mm deep is the shape of most of this
/// machine's work: the flutes are the whole story at the tip, the shank begins 11 mm above the
/// material standing beside the pass, and the reply says so in millimetres instead of staying
/// silent.
#[test]
fn a_clean_pass_is_told_how_much_its_assembly_cleared_by() {
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -6.0), STOCK, 0.2).expect("a map");
    let mut dims = tool(Some(17.0));
    dims.overall_length = Some(38.0);
    let program = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -6.0], [10.0, 0.0, -6.0], false, 3.175)],
        ops: one_op(1.0, 2.0),
        tools: vec![dims],
        spindle: None,
    };
    let report = verify(&program, STOCK, 0.2, Some(&target), 24);
    assert!(
        report.findings.iter().all(|f| f.kind != "collision"),
        "nothing above the flutes comes near this pass: {:?}",
        report.findings
    );
    // One line, in millimetres, per tool: the least each part of the assembly came to the work.
    assert_eq!(report.clearance.len(), 1, "one tool, one line: {:?}", report.clearance);
    let line = &report.clearance[0];
    assert!(line.contains("T1 (Ø6.35 mm flat)"), "the tool is named with its own size: {line}");
    // 17 mm of flute from a tip 6 mm down: the shank begins 11 mm above the top of the work.
    assert!(line.contains("the shank above its flutes clears by 11.00 mm"), "{line}");
    // 38 mm of tool: the collet begins 32 mm above the top of the work.
    assert!(line.contains("the collet and holder clear by 32.00 mm"), "{line}");
    // And it says what the number is measured against, so the millimetres mean something.
    assert!(line.contains("material standing at z = 0.00 mm"), "{line}");
}

/// **A short tool says what it hit, where, and what the depth is measured from** — and the advice
/// beside it names the length that would reach, as a warning that never stops the post.
#[test]
fn a_short_tool_names_the_depth_the_surface_measured_from_and_what_would_reach() {
    use crate::cmd::cam_keepout::Part;
    let (target, _) = Target::build(&slab(-15.0, -15.0, 15.0, 15.0, -5.0), STOCK, 0.2).expect("a map");
    // A Ø2 cutter on a 3.175 mm shank with 3 mm of flute, five millimetres down: the flutes end at
    // −2 and the material beside the pass stands at 0, so the shank is 2 mm into the wall.
    let mut short = tool(Some(3.0));
    short.radius = 1.0;
    short.shank_radius = 1.5875;
    // A longer cutter in the same rack — the advisory is what names it.
    let mut long = tool(Some(12.0));
    long.number = 5;
    long.radius = 1.0;
    long.shank_radius = 1.5875;
    let program = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -5.0], [10.0, 0.0, -5.0], false, 1.0)],
        ops: one_op(1.0, 1.0),
        tools: vec![short, long],
        spindle: None,
    };
    let report = verify(&program, STOCK, 0.2, Some(&target), 24);
    let crash: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "collision").collect();
    assert_eq!(crash.len(), 1, "the shank is in the wall: {:?}", report.findings);
    assert_eq!(crash[0].part, Some(Part::Shank), "the finding names the part that hit: {:?}", crash[0]);
    // The sentence the operator acts on: the depth, the height it was measured from, and the
    // surface the material stands at.
    assert!(
        crash[0]
            .why
            .contains("would enter the wall 2.00 mm at z = -2.00 mm, measured from the material standing there at z = 0.00 mm"),
        "{}",
        crash[0].why
    );
    assert_eq!(crash[0].severity, "failure", "a shank in the wall stops a post unless it is forced");
    // The advisory is a **separate** finding: the length that would reach, as a warning.
    let advice: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "tool_reach").collect();
    assert_eq!(advice.len(), 1, "one advisory, not a silent retool: {:?}", report.findings);
    assert_eq!(advice[0].severity, "warning", "advice never stops a post");
    assert!(advice[0].why.contains("needs 5.00 mm of flute and T1 offers 3.00 mm"), "{}", advice[0].why);
    assert!(advice[0].why.contains("T5 in this job's rack has 12.00 mm of flute"), "{}", advice[0].why);
    // A tool that is in the work has no clearance to report: the finding is the whole answer.
    assert!(report.clearance.is_empty(), "a part in the work is a finding, not a clearance: {:?}", report.clearance);
}

/// **The holder is the machine's own nose, body by body — and a finding names the body it hit.**
///
/// The card: the check built the collet and holder as one **Ø8 mm peg** of the widest collet
/// (`max_shank_dia / 2`), so the Carvera's real Ø16.6 mm collar and 41.6 × 41.8 mm cartridge boss
/// were geometry it could not see. This is the crash that model passes and the measured profile
/// does not: the wall face is 4 mm from the tool axis, so the 3.175 mm shank clears it by 2.41 mm
/// while the collar, 8.3 mm about the same axis, is 4.30 mm inside it. On the peg the job is clean.
#[test]
fn a_wall_the_shank_clears_is_refused_by_the_name_of_the_holder_body_that_meets_it() {
    use crate::cmd::cam_keepout::Part;
    // A floor 20 mm down, with material standing at the stock's own top from x = 4 outward: the
    // wall face is 4 mm from the line the tool runs along, and its foot is where the tip cuts.
    let stock = [40.0, 40.0, 25.0];
    let mut tris = slab(-20.0, -20.0, 20.0, 20.0, -20.0);
    tris.extend(slab(4.0, -20.0, 20.0, 20.0, 0.0));
    let (target, _) = Target::build(&tris, stock, 0.2).expect("a map");
    let mut short = tool(Some(8.0));
    short.radius = 1.0;
    // A Ø2 cutter on its own 2 mm shank: the shank is no wider than the flutes, so the only thing
    // it could rub is a wall the flutes did not cut — and there is none.
    short.shank_radius = 1.0;
    short.overall_length = Some(10.0);
    // The machine on the bench, from its own profile — the numbers the card measured, not a peg.
    short.holder = crate::machine::profile("carvera_c1").expect("the C1 profile").spindle.holder;
    let program = Program {
        moves: vec![move_of(0, [0.0, -10.0, -20.0], [0.0, 10.0, -20.0], false, 1.0)],
        ops: one_op(1.0, 1.0),
        tools: vec![short],
        spindle: None,
    };
    let report = verify(&program, stock, 0.2, Some(&target), 24);
    let crash: Vec<&Finding> = report.findings.iter().filter(|f| f.kind == "collision").collect();
    assert_eq!(crash.len(), 1, "the collar is 4.30 mm inside the wall and the shank clears it: {:?}", report.findings);
    assert_eq!(crash[0].part, Some(Part::Holder), "the finding names the part that hit: {:?}", crash[0]);
    // Which body: the collar, not "the collet and holder" — the boss behind it is 12.64 mm above
    // the material and has nothing to do with this pass.
    assert!(
        crash[0].why.starts_with("the Ø16.6 mm collet collar above T1's shank"),
        "the finding names the body that hit: {}",
        crash[0].why
    );
    assert!(!crash[0].why.contains("cartridge boss"), "the boss is above the material: {}", crash[0].why);
    // The numbers the operator acts on: the height the collar begins at, the material's own top,
    // and how far the pass is below it.
    assert!(
        crash[0]
            .why
            .contains("would enter the wall 10.00 mm at z = -10.00 mm, measured from the material standing there at z = 0.00 mm"),
        "{}",
        crash[0].why
    );
    assert!(crash[0].why.contains("that part of the holder starts 10.00 mm above the tip"), "{}", crash[0].why);
}

/// **A ball nose is swept as its ball, not as the cylinder it is sold by.**
///
/// A Ø6 ball nose one millimetre above its tip is 2.24 mm in radius, where the 6 mm cylinder the
/// tool is described by is 3. A vise jaw whose face stands 2.8 mm from the axis is met by the
/// cylinder and cleared by the ball — and reporting that jaw as a collision is how a check becomes
/// furniture an operator forces past.
#[test]
fn a_ball_nose_is_swept_as_its_ball_not_as_the_cylinder_it_is_sold_by() {
    use crate::cmd::cam_keepout::{KeepOut, Part, Role, Shape};
    let jaw = KeepOut {
        name: "vise jaw".to_string(),
        // The face 2.8 mm from where the tool passes, and 0.5..1.0 mm above its tip.
        shape: Shape::Box { min: [2.8, -8.0, -4.5], max: [20.0, 8.0, -4.0] },
        role: Role::Fixture,
        plate_hole: String::new(),
        margin: 0.0,
    };
    let bench = Bench { fixtures: vec![jaw], ..bench() };
    let dims = |tip: Tip| ToolDims {
        number: 1,
        radius: 3.0,
        shank_radius: 3.0,
        flute_length: Some(12.0),
        stickout_mm: None,
        overall_length: Some(20.0),
        holder_radius: 4.0,
        holder: None,
        flutes: Some(2),
        preset_stepdown: None,
        preset_stepover: None,
        max_chipload: None,
        tip,
        tip_angle: None,
        tip_diameter: None,
    };
    let program = |tip| Program {
        moves: vec![move_of(0, [0.0, -10.0, -5.0], [0.0, 10.0, -5.0], false, 6.0)],
        ops: one_op(1.0, 2.0),
        tools: vec![dims(tip)],
        spindle: None,
    };
    // The cylinder is 3 mm across the height the jaw occupies: it meets it by 0.2 mm.
    let flat = verify_on(&program(Tip::Flat), STOCK, 0.2, None, 24, &bench);
    let met: Vec<&Finding> = flat.findings.iter().filter(|f| f.kind == "fixture").collect();
    assert_eq!(met.len(), 1, "a 3 mm cylinder meets a jaw 2.8 mm away: {:?}", flat.findings);
    assert_eq!(met[0].part, Some(Part::Flute), "the cutter's own flank is what met it");
    // The ball, at the same heights, is 2.0 and 2.6 mm in radius: clear.
    let ball = verify_on(&program(Tip::Ball), STOCK, 0.2, None, 24, &bench);
    assert!(
        ball.findings.iter().all(|f| f.kind != "fixture"),
        "the ball is narrower than the cylinder at every height the jaw occupies: {:?}",
        ball.findings
    );
}

/// **A V-bit is a cone, not the shank diameter it is sold by.**
///
/// The library's 6 mm 20° engraving bit is 0.3 mm at the point and 6 mm across the shank. Five
/// millimetres above its tip the cone is about 1 mm in radius; a model that used the neck — the
/// diameter on the box — would call every groove narrower than 6 mm a collision.
#[test]
fn a_v_bit_is_sliced_as_its_cone_so_a_narrow_groove_is_not_a_collision() {
    let cone = ToolAssembly::of(Geometry {
        number: 1,
        cutter: 3.0,
        shank: 3.0,
        holder: 4.0,
        flute: Some(17.0),
        overall: Some(50.0),
        tip: Tip::Cone,
        tip_angle: Some(20.0),
        tip_diameter: Some(0.3),
    });
    let at = |a: &ToolAssembly, z: f64| a.sections().iter().find(|s| s.z0 <= z && z < s.z1).map_or(0.0, Section::reach);
    // The real cone: 0.15 mm at the tip, growing at tan 10° — about 0.33 mm at 1 mm and 1.03 at 5.
    assert!(at(&cone, 1.0) < 0.45, "the point is a point: {} mm at 1 mm", at(&cone, 1.0));
    assert!((0.9..1.4).contains(&at(&cone, 5.0)), "the flank is about 1 mm at 5 mm: {}", at(&cone, 5.0));
    assert!((at(&cone, 16.0) - 3.0).abs() < 0.05, "and reaches its full 3 mm by 16 mm: {}", at(&cone, 16.0));
    // The bare envelope the planner routes with is the cylinder — the conservative side of this.
    let plain = ToolAssembly::plain(3.0, 3.0, Some(17.0), Some(50.0), 4.0);
    assert!((at(&plain, 5.0) - 3.0).abs() < 1e-9, "the planning envelope is the full radius at every height");
}

/// **A router bit is wider than its shank, and the stack has to show it.**
///
/// Freud 04-130: Ø12.7 mm head, Ø6.35 mm shank, 19.05 mm of flute. The neck above the flutes is
/// the whole reason the bit can enter a groove narrower than its head, and the stack used to erase
/// it — `shank.max(cutter)` modelled the shaft at the head's own 6.35 mm radius, so every slot the
/// head fits came back as a shank collision and the only way past the check was to force it.
#[test]
fn a_wide_head_bit_necks_in_above_its_flutes() {
    let bit = ToolAssembly::of(Geometry {
        number: 1,
        cutter: 6.35,
        shank: 3.175,
        holder: 8.3,
        flute: Some(19.05),
        overall: Some(57.15),
        tip: Tip::Flat,
        tip_angle: None,
        tip_diameter: None,
    });
    let at = |z: f64| bit.sections().iter().find(|s| s.z0 <= z && z < s.z1).map_or(0.0, Section::reach);
    // Below the flute top the assembly is the head's own diameter…
    assert!((at(10.0) - 6.35).abs() < 1e-9, "the head is Ø12.7 through its flutes: {}", at(10.0));
    // …and above it the neck is the shaft the collet actually grips, not the head.
    assert!((at(25.0) - 3.175).abs() < 1e-9, "the neck above the flutes is the Ø6.35 shank: {}", at(25.0));
    assert!((at(50.0) - 3.175).abs() < 1e-9, "still the shank below the collet: {}", at(50.0));
}
// --- what an operation's own plan takes off, declared on the target ---------------------------

/// A 30° engraving bit: Ø3.175 mm at its waist, a Ø0.2 mm flat at its point, 17 mm of flute.
///
/// `cot(15°) = 3.7321`, so a groove `w` wide is `(w/2 − 0.1) · 3.7321` deep — the number every
/// declaration below is written from.
fn engraving_bit() -> ToolDims {
    ToolDims {
        number: 1,
        radius: 1.5875,
        shank_radius: 1.5875,
        flute_length: Some(17.0),
        stickout_mm: None,
        overall_length: Some(40.0),
        holder_radius: 4.0,
        holder: None,
        flutes: Some(2),
        preset_stepdown: None,
        preset_stepover: None,
        max_chipload: None,
        tip: Tip::Cone,
        tip_angle: Some(30.0),
        tip_diameter: Some(0.2),
    }
}

/// `cot(α/2)` for the bit above.
fn cot15() -> f64 {
    1.0 / 15.0_f64.to_radians().tan()
}

/// One operation, named, so a finding can be read against the operation that made it.
fn op_called(id: &str) -> OpMeta {
    OpMeta {
        id: id.to_string(),
        kind: "pocket".to_string(),
        tool: 0,
        stepdown: 1.0,
        stepover: 2.0,
        feed: 400.0,
        plunge: 150.0,
        rpm: 12_000.0,
        stock_to_leave: 0.0,
        regions: Vec::new(),
        tab_height: None,
        tab_bridges: Vec::new(),
    }
}

#[test]
fn a_groove_an_operation_declares_is_the_drawing_and_a_cut_below_it_is_a_gouge() {
    // A plate whose top is the stock's top: the drawing carries no groove in it, so every cut of a
    // lettering pass is material taken out of the part — the false gouge this declaration exists
    // for. The pass is a 0.6 mm groove, 0.7464 mm deep, along y = 0.
    let (mut target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, 0.0, -5.0), STOCK, 0.05).expect("a map");
    let depth = (0.3 - 0.1) * cot15();
    assert!((depth - 0.7464).abs() < 1e-3, "the width's own depth: {depth}");
    let line = vec![P2::new(-6.0, 0.0), P2::new(6.0, 0.0)];
    assert_eq!(target.declared_operations(), 0, "a target nobody taught declares nothing");
    target.intend_along(0, std::slice::from_ref(&line), Profile::Cone { tip_r: 0.1, cot: cot15(), radius: 1.5875 }, depth);
    assert_eq!(target.declared_operations(), 1);

    // The declaration is the cone itself: the groove's floor on the line, the flank rising away from
    // it, and nothing at all past the groove's own 0.3 mm half-width.
    assert!((target.intended_at(0, 0.0, 0.0) + depth).abs() < 1e-9, "under the point: {}", target.intended_at(0, 0.0, 0.0));
    let flank = target.intended_at(0, 0.0, 0.2);
    assert!(flank > -0.5 && flank < -0.3, "0.2 mm out is up the flank: {flank}");
    assert!(!target.intended_at(0, 0.0, 0.4).is_finite(), "past the groove's own edge there is no declaration");
    assert!(!target.intended_at(1, 0.0, 0.0).is_finite(), "and another operation is not excused");

    let program = |op: &str, z: f64| Program {
        moves: vec![move_of(0, [-6.0, 0.0, z], [6.0, 0.0, z], false, 1.5875)],
        ops: vec![op_called(op)],
        tools: vec![engraving_bit()],
        spindle: None,
    };
    // The cut the plan makes is the drawing: not a gouge, and nothing else either.
    let clean = verify(&program("letters", -depth), STOCK, 0.05, Some(&target), 24);
    assert!(not_uncut(&clean).is_empty(), "a groove at its own floor is the drawing: {:?}", clean.findings);
    assert_eq!(clean.gouge_moves, 0, "{:?}", clean.findings);
    // **0.2 mm below its own declaration** it is a gouge again, and the finding names the surface the
    // operation planned to leave rather than the face it was engraved in.
    let deep = verify(&program("letters", -depth - 0.2), STOCK, 0.05, Some(&target), 24);
    let f = not_uncut(&deep).first().copied().unwrap_or_else(|| panic!("no finding: {:?}", deep.findings));
    assert_eq!(f.kind, "gouge", "{:?}", deep.findings);
    assert!((f.into - 0.2).abs() < 0.06, "0.2 mm past the groove's floor: {f:?}");
    assert!(f.why.contains("own plan leaves"), "the operation's own surface is what it went past: {}", f.why);
    assert!(f.why.contains("letters"), "the operation is named: {}", f.why);
}

#[test]
fn a_carve_declared_over_its_region_is_as_deep_as_the_region_is_wide() {
    // A V-carve fills its region: 0.5 mm from the middle to the nearest wall asks for
    // `(0.5 − 0.1) · 3.7321 = 1.493` mm, and 0.3 mm from the wall asks for 0.746 mm. The declaration
    // is per cell, so the middle may be deep and the flank beside the wall may not.
    let (mut target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, 0.0, -5.0), STOCK, 0.05).expect("a map");
    let square = Region::new(vec![vec![P2::new(-0.5, -0.5), P2::new(0.5, -0.5), P2::new(0.5, 0.5), P2::new(-0.5, 0.5)]]);
    let deep = (0.5 - 0.1) * cot15();
    let (cells, step) = target.intend_region(0, &square, Profile::Cone { tip_r: 0.1, cot: cot15(), radius: 1.5875 }, deep);
    assert!(cells > 0, "the region is declared");
    assert_eq!(step, 1, "a 1 mm region is measured at the map's own cell");
    assert!((target.intended_at(0, 0.0, 0.0) + deep).abs() < 0.05, "the middle is the deepest: {}", target.intended_at(0, 0.0, 0.0));
    let near_wall = target.intended_at(0, 0.4, 0.0);
    assert!(near_wall > -(deep / 2.0), "0.1 mm from the wall the cone is 0.373 mm deep, not {near_wall}");
    assert!(!target.intended_at(0, 2.0, 0.0).is_finite(), "outside the region nothing is declared");

    let at = |x: f64, z: f64| Program {
        moves: vec![move_of(0, [x, 0.0, z], [x, 0.001, z], false, 1.5875)],
        ops: vec![op_called("carve")],
        tools: vec![engraving_bit()],
        spindle: None,
    };
    assert!(not_uncut(&verify(&at(0.0, -deep), STOCK, 0.05, Some(&target), 24)).is_empty(), "the middle at its own depth is the drawing");
    // At the wall the same depth is 0.75 mm past what the cone may take there.
    let at_the_wall = verify(&at(0.4, -deep), STOCK, 0.05, Some(&target), 24);
    let f = not_uncut(&at_the_wall).first().copied().unwrap_or_else(|| panic!("no finding: {:?}", at_the_wall.findings));
    assert_eq!(f.kind, "gouge", "{:?}", at_the_wall.findings);
    assert!(f.into > 0.5, "the flank beside the wall may only be 0.37 mm deep: {f:?}");
}

#[test]
fn a_declaration_excuses_its_own_operation_and_no_other() {
    // Two operations cut the same line at the same depth: the engraving declares the groove it makes,
    // and a second operation — a trace, a pocket, a roughing pass — has declared nothing. Its move
    // through the same cells is judged against the part, which is what stops a declaration becoming
    // a licence for whatever runs next.
    let (mut target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, 0.0, -5.0), STOCK, 0.05).expect("a map");
    let depth = (0.3 - 0.1) * cot15();
    target.intend_along(0, &[vec![P2::new(-6.0, 0.0), P2::new(6.0, 0.0)]], Profile::Cone { tip_r: 0.1, cot: cot15(), radius: 1.5875 }, depth);
    let two = |op: usize| Program {
        moves: vec![VerifyMove {
            arc_pad: 0.0,
            feed: None,
            from: [-6.0, 0.0, -depth],
            to: [6.0, 0.0, -depth],
            rapid: false,
            radius: 1.5875,
            slot: 0,
            // The **operation** this move belongs to, which is what a declaration is keyed by:
            // `move_of` names a move's index, and the whole point here is that the second
            // operation's move is not excused by the first one's declaration.
            op,
            index: 0,
            line: 0,
        }],
        ops: vec![op_called("letters"), op_called("trace-2")],
        tools: vec![engraving_bit(), engraving_bit()],
        spindle: None,
    };
    assert!(not_uncut(&verify(&two(0), STOCK, 0.05, Some(&target), 24)).is_empty(), "the engraving's own groove");
    let other = verify(&two(1), STOCK, 0.05, Some(&target), 24);
    let f = not_uncut(&other).first().copied().unwrap_or_else(|| panic!("no finding: {:?}", other.findings));
    assert_eq!(f.kind, "gouge", "{:?}", other.findings);
    assert!(f.why.contains("part's own surface"), "the second operation is judged against the part: {}", f.why);
}

/// A plate with a square window through it: the up faces round the window, and the underside whole.
/// The window's cells are inside the part's footprint with no surface over them, which is what a
/// hole looks like to the height map.
fn plate_with_window(x0: f64, y0: f64, x1: f64, y1: f64, top: f64, bottom: f64, across: f64) -> Vec<[[f64; 3]; 3]> {
    let h = across / 2.0;
    let mut tris = Vec::new();
    tris.extend(slab(x0, y0, x1, -h, top));
    tris.extend(slab(x0, h, x1, y1, top));
    tris.extend(slab(x0, -h, -h, h, top));
    tris.extend(slab(h, -h, x1, h, top));
    tris.push([[x0, y0, bottom], [x1, y1, bottom], [x1, y0, bottom]]);
    tris.push([[x0, y0, bottom], [x0, y1, bottom], [x1, y1, bottom]]);
    tris
}

#[test]
fn a_hole_is_claimed_to_the_parts_own_underside_not_the_blank_under_it() {
    // The part stands 1 mm off the blank's bottom: top at −1, its own underside at −9, a 6 mm
    // window through it. A bore that reaches the part's own underside has opened the hole, and the
    // millimetre of blank below the part is offcut — the same reading this check already takes of
    // the blank's margin round the part. Claiming the blank's whole 10 mm at the window instead
    // read that offcut as standing stock and refused a correct program (E13g face 26: eight Ø3.4
    // holes through a 9 mm flange bored to 9.70 mm, claimed to −26.00 mm).
    let tris = plate_with_window(-8.0, -8.0, 8.0, 8.0, -1.0, -9.0, 6.0);
    let (target, _) = Target::build(&tris, STOCK, 0.25).expect("a map");
    assert!(!target.at(0.0, 0.0).is_finite(), "no surface over the window");
    assert!((target.floor_at(4.0, 0.0) - -9.0).abs() < 1e-9, "the part's own underside round it: {}", target.floor_at(4.0, 0.0));
    // Four passes at the part's own underside, a stepover apart, clearing the whole plate: the
    // plate's own top has to go with them, or the check is right to say it is standing.
    let bore = |z: f64| Program {
        moves: vec![
            move_of(3, [-6.0, -6.0, z], [6.0, -6.0, z], false, 3.175),
            move_of(4, [-6.0, -2.0, z], [6.0, -2.0, z], false, 3.175),
            move_of(5, [-6.0, 2.0, z], [6.0, 2.0, z], false, 3.175),
            move_of(6, [-6.0, 6.0, z], [6.0, 6.0, z], false, 3.175),
        ],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let through = verify(&bore(-9.0), STOCK, 0.25, Some(&target), 24);
    assert!(findings_of(&through, "missed_material").is_empty(), "the bore opens the hole: {:?}", through.findings);
    // …and it is a claim about the hole's depth, not a licence to stop half way: one that stops on
    // the blank's bottom minus a millimetre still leaves the part's own material standing.
    let short = verify(&bore(-8.0), STOCK, 0.25, Some(&target), 24);
    let f = findings_of(&short, "missed_material");
    assert_eq!(f.len(), 1, "{:?}", short.findings);
    assert!((f[0].into - 1.0).abs() < 0.01, "one millimetre of the part's own material: {:?}", f[0]);
    assert!(f[0].why.contains("its own underside at the hole's rim"), "{}", f[0].why);
}

/// **A hole narrower than every cutter mounted is the rack's limit, not a region nobody covered.**
///
/// The E13g lid's last failing place was a 2.2 mm opening with 2.70 mm of stock still in it, and no
/// cutter on the rack fits that column (the narrowest is a Ø2.5 mm drill). Charging it as material
/// the program forgot sends the operator to look for a pass that cannot exist: the answer is a
/// cutter under Ø2.2 mm or a wider hole. This is the same reading at a plate with a square window,
/// 9 mm of material in it and nothing cutting there.
#[test]
fn a_hole_narrower_than_every_mounted_cutter_is_advice_naming_the_column_and_the_cutter() {
    let tris = plate_with_window(-8.0, -8.0, 8.0, 8.0, -0.5, -9.5, 2.2);
    let (target, _) = Target::build(&tris, STOCK, 0.25).expect("a map");
    assert!(!target.at(0.0, 0.0).is_finite(), "no surface over the window");
    let mut mill = tool(Some(25.0));
    mill.number = 1;
    mill.radius = 3.175;
    mill.shank_radius = 3.175;
    let mut drill = tool(Some(12.0));
    drill.number = 3;
    drill.radius = 1.25;
    drill.shank_radius = 1.25;
    drill.tip = Tip::Drill;
    // A facing pass over the plate at the window's rim: nothing ever goes down the column.
    let mut moves = Vec::new();
    for (k, y) in [-7.5, -5.5, -3.5, -1.5, 1.5, 3.5, 5.5, 7.5].into_iter().enumerate() {
        moves.push(move_of(k + 1, [-8.0, y, -0.5], [8.0, y, -0.5], false, 3.175));
    }
    let program = Program { moves, ops: one_op(1.0, 2.0), tools: vec![mill, drill], spindle: None };
    let report = verify(&program, STOCK, 0.25, Some(&target), 24);
    let place = findings_of(&report, "missed_material")
        .into_iter()
        .find(|f| f.at[0].abs() < 1.2 && f.at[1].abs() < 1.2)
        .unwrap_or_else(|| panic!("no place names the window: {:?}", report.findings));
    assert_eq!(
        place.severity, "warning",
        "no cutter on the rack fits a 2.2 mm column, so no re-path can take it: {place:?}"
    );
    assert!(
        place.why.contains("column is") && place.why.contains("no drill and no mill fits it"),
        "the sentence says which column and why: {}",
        place.why
    );
    assert!(place.why.contains("T3"), "naming the narrowest mounted cutter: {}", place.why);
    assert!(
        place.fix.contains("Ø") && place.fix.contains("no re-path"),
        "and the cure is a cutter or a wider hole: {}",
        place.fix
    );
}

#[test]
fn a_hole_deeper_than_the_flute_that_fits_it_is_a_warning_naming_the_flute() {
    // A Ø2.5 mm hole 9.00 mm deep. The only cutter that fits down it has 6 mm of flute, so no
    // pass in this program can bottom it — the planner refuses the drill rather than leave the
    // floor high. That refusal is honest but it is not something re-pathing can fix, so the check
    // asks the operator for a longer cutter instead of holding the post red. With a flute that
    // does reach, the same program is a failure again: the rule is the cutter, not the hole.
    let tris = plate_with_window(-8.0, -8.0, 8.0, 8.0, -0.5, -9.5, 2.5);
    let (target, _) = Target::build(&tris, STOCK, 0.25).expect("a map");
    let mut deep = tool(Some(6.0));
    deep.radius = 1.25;
    deep.shank_radius = 1.25;
    let mut moves = Vec::new();
    let mut index = 0;
    for y in [-7.5, -5.5, -3.5, -1.5, 1.5, 3.5, 5.5, 7.5] {
        index += 1;
        moves.push(move_of(index, [-8.0, y, -0.5], [8.0, y, -0.5], false, 1.25));
    }
    let mut clash = tool(Some(20.0));
    clash.radius = 1.25;
    clash.shank_radius = 1.25;
    let cut = |t: ToolDims| Program { moves: moves.clone(), ops: one_op(1.0, 2.0), tools: vec![t], spindle: None };

    let report = verify(&cut(deep), STOCK, 0.25, Some(&target), 24);
    let f = findings_of(&report, "missed_material");
    let hole = f.iter().find(|f| f.into > 8.0).unwrap_or_else(|| panic!("no finding names the hole: {:?}", report.findings));
    assert_eq!(hole.severity, "warning", "{}", hole.why);
    assert!(hole.why.contains("of flute"), "{}", hole.why);
    assert!(hole.fix.contains("more than 9.50 mm of flute"), "{}", hole.fix);

    let report = verify(&cut(clash), STOCK, 0.25, Some(&target), 24);
    let f = findings_of(&report, "missed_material");
    let hole = f.iter().find(|f| f.into > 8.0).unwrap_or_else(|| panic!("no finding names the hole: {:?}", report.findings));
    assert_eq!(hole.severity, "failure", "{}", hole.why);
}

/// A square top face rising linearly in x, with its underside flat below: sloped ground the map
/// reads exactly within each cell but cannot place better than its own cell.
fn ramp(left: f64, right: f64) -> Vec<[[f64; 3]; 3]> {
    let at = |x: f64, y: f64| [x, y, left + (x + 12.0) / 24.0 * (right - left)];
    vec![
        [at(-12.0, -12.0), at(12.0, -12.0), at(12.0, 12.0)],
        [at(-12.0, -12.0), at(12.0, 12.0), at(-12.0, 12.0)],
        [[-12.0, -12.0, -6.0], [12.0, 12.0, -6.0], [12.0, -12.0, -6.0]],
        [[-12.0, -12.0, -6.0], [-12.0, 12.0, -6.0], [12.0, 12.0, -6.0]],
    ]
}

/// **A flank's sub-cell graze is the map's resolution; a plunge, or a flat face, is the program's.**
///
/// The distinction `Target::granular_here` draws, pinned on two surfaces a check can read exactly:
/// a ramp (sloped ground, where the map holds the height only to its cell) and a flat slab (level
/// ground, where the map is exact). A ball's flank is positioned by the plan from that map, so on
/// the ramp a cut inside one planning cell is counted apart; on the flat it is a gouge, a cut
/// deeper than the planning cell is a gouge anywhere, and a flat cutter never gets the excuse.
#[test]
fn a_ball_flank_gets_one_planning_cell_on_sloped_ground_and_none_on_a_flat_one() {
    // Sloped ground, planned by a surface pass at this map's cell.
    let (slope, _) = Target::build(&ramp(-5.0, 5.0), STOCK, 0.2).expect("a map");
    let cell = slope.cell_mm;
    let slope = slope.planned_at(cell);
    assert_eq!(slope.plan_cell_mm, Some(cell), "the plan cell is the map's own");
    // Away from the diagonal seam between the two triangles: every cell's four samples lie on the
    // plane, so the map reads them exactly — and the flank is still only known to a cell.
    assert!(slope.places_exactly(1.0, 3.0), "the ramp's cell reads exactly");
    assert!(!slope.level_here(1.0, 3.0), "and is not level");
    assert!(slope.granular_here(1.0, 3.0, cell * 0.99, true), "a flank graze inside the planning cell is counted apart");
    assert!(!slope.granular_here(1.0, 3.0, cell * 1.5, true), "a cut deeper than the planning cell is a gouge");
    assert!(!slope.granular_here(1.0, 3.0, cell * 0.5, false), "a flat face at the point gets no flank excuse");

    // Level ground: the map is exact, so the same shallow cut is the program's whatever the cutter.
    let (flat, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, 0.0, -5.0), STOCK, 0.2).expect("a map");
    let flat = flat.planned_at(cell);
    assert!(flat.level_here(0.0, 0.0), "the plate is level");
    assert!(!flat.granular_here(0.0, 0.0, cell * 0.1, true), "a cut into dead-level ground is a gouge however shallow");

    // A 2.5D program — no surface pass, so no planning cell — is judged exactly as it was: the old
    // one-cell rule, which a co-planar cell fails, so this shallow cut is not excused at all.
    let (two_d, _) = Target::build(&slab(-10.0, -10.0, 10.0, 10.0, 0.0), STOCK, 0.2).expect("a map");
    assert_eq!(two_d.plan_cell_mm, None, "no surface pass states a planning cell");
    assert!(!two_d.granular_here(0.0, 0.0, cell * 0.1, true), "a plan with no map cell widens nothing");

    // And the plan cell is never finer than the check's own: a check cannot excuse below what it
    // can resolve.
    let finer = Target::build(&slab(-10.0, -10.0, 10.0, 10.0, 0.0), STOCK, 0.2).expect("a map").0.planned_at(0.001);
    assert_eq!(finer.plan_cell_mm, Some(finer.cell_mm), "clamped at the checker's cell");
}

// ---------------------------------------------------------------------------------------------
// The spindle's watts.
// ---------------------------------------------------------------------------------------------

/// The bench the power tests cut on: pine, on the machine's own 200 W spindle.
fn pine_bench() -> Bench {
    Bench { material: "softwood_pine".to_string(), ..bench() }
}

/// One straight pass of a Ø12.7 cutter, with one operation of `kind` at the numbers given.
///
/// The cutter has 30 mm of flute and an 8 mm holder, so neither `exceeds_flute` nor a shank
/// collision can answer for what these tests are about.
fn powered_slot(kind: &str, stepdown: f64, stepover: f64, feed: f64) -> Program {
    let mut t = tool(Some(30.0));
    t.radius = 6.35;
    t.shank_radius = 6.35;
    t.holder_radius = 8.0;
    Program {
        moves: vec![move_of(0, [-10.0, 0.0, -stepdown], [10.0, 0.0, -stepdown], false, 6.35)],
        ops: vec![OpMeta {
            id: format!("{kind}-1"),
            kind: kind.to_string(),
            tool: 0,
            stepdown,
            stepover,
            feed,
            plunge: 300.0,
            rpm: 9000.0,
            stock_to_leave: 0.0,
            regions: Vec::new(),
            tab_height: None,
            tab_bridges: Vec::new(),
        }],
        tools: vec![t],
        spindle: Some(vec![spindle_on(0, 9000.0)]),
    }
}

#[test]
fn the_power_model_is_the_hand_formula() {
    // 3 mm deep, 12.7 mm wide, 3 000 mm/min, 45 N/mm²: 3 × 12.7 × 3 000 × 45 ÷ 60 000.
    let hand = 3.0 * 12.7 * 3000.0 * 45.0 / 60_000.0;
    assert!((cut_power(3.0, 12.7, 3000.0, 45.0) - hand).abs() < 1e-9, "the model is the arithmetic: {}", cut_power(3.0, 12.7, 3000.0, 45.0));
    assert!((hand - 85.725).abs() < 1e-9, "and the arithmetic is 85.725 W, not a remembered figure: {hand}");
    // A dimension that draws nothing is zero, not a division or a NaN.
    assert_eq!(cut_power(0.0, 12.7, 3000.0, 45.0), 0.0);
    assert_eq!(cut_power(3.0, 12.7, f64::NAN, 45.0), 0.0);
}

#[test]
fn a_full_depth_twelve_point_seven_slot_in_pine_at_three_thousand_is_over_the_rating() {
    // The cut that motivated the check: 1 × D deep, full width, at the machine's own feed clamp.
    // 12.7 × 12.7 × 3 000 × 45 ÷ 60 000 = 362.9 W against 160 W of usable 200 W.
    let program = powered_slot("contour", 12.7, 12.7, 3000.0);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &pine_bench());
    let found = findings_of(&report, "power");
    assert_eq!(found.len(), 1, "one operation, one finding: {:?}", report.findings);
    let f = found[0];
    assert_eq!(f.severity, "failure", "{:?}", f);
    let why = &f.why;
    // The arithmetic is in the text, every number of it, so the operator can do it on paper.
    assert!(why.contains("363 W"), "the watts: {why}");
    assert!(why.contains("12.70 mm deep"), "the depth: {why}");
    assert!(why.contains("12.70 mm wide"), "the width: {why}");
    assert!(why.contains("3000 mm/min"), "the feed: {why}");
    assert!(why.contains("45 N/mm²"), "the specific cutting force: {why}");
    assert!(why.contains("227 %"), "and the share of the spindle: {why}");
    assert!(why.contains("200 W"), "the motor's rating: {why}");
    assert!(why.contains("160 W"), "and the number the cut may use: {why}");
    assert!(why.contains("continuous"), "the limit says what kind of limit it is: {why}");
    assert!(why.contains("torque curve"), "and does not imply one exists: {why}");
    // The repair is a number, not a mood.
    assert!(f.fix.contains("5.60 mm"), "the stepdown that fits: {}", f.fix);
    assert!(f.fix.contains("1323 mm/min"), "and the feed that does: {}", f.fix);
    // The feed is at the machine's clamp, so the message names that as the conflict: a slower feed
    // is not a lever the operator has.
    assert!(why.contains("clamp"), "the feed clamp is named: {why}");
    assert!(why.contains("feeds.max_feed_xy"), "and cited: {why}");
    // The two clauses are joined into one paragraph, so each has to be a sentence: a clamp that
    // trails off ("…is") and a band note run onto the end of it ("…is This build holds") is the
    // operator reading the refusal twice to work out where one thought stopped.
    assert!(why.contains("is the lever."), "the clamp clause closes: {why}");
    assert!(why.contains("is the lever. This build holds no chip-load band for "), "the no-band clause opens a sentence of its own: {why}");
    assert!(why.ends_with("not bounded by a tooth-load floor."), "and the finding ends where the thought does: {why}");
    // The material is one the model can cite, and the finding carries the citation rather than
    // calling its own number measured advice.
    assert!(!why.contains("assumption"), "pine's constant is derived from a published one: {why}");
}

#[test]
fn a_three_millimetre_pass_of_the_same_slot_is_quiet() {
    // 85.7 W: 54 % of the 160 W the cutter may use, which is a pass this spindle makes all day.
    let program = powered_slot("contour", 3.0, 12.7, 3000.0);
    let report = verify_on(&program, STOCK, 0.2, None, 24, &pine_bench());
    assert!(findings_of(&report, "power").is_empty(), "a shallow pass is not a power finding: {:?}", report.findings);
}

#[test]
fn a_cut_just_past_the_warning_share_warns_and_is_not_a_failure() {
    // Derived, not remembered: the spindle's nameplate is 200 W, the cutter gets 0.8 of it, and the
    // warning line is 0.8 of *that*. A 4.5 mm pass draws just past the line and well short of the
    // rating — which is the whole point of having two severities rather than one.
    let warn = 200.0 * POWER_SHAFT_SHARE * POWER_WARN_SHARE;
    let just = power_of("pine", "contour", 12.7, 4.5, 12.7, 3000.0, Some(200.0)).expect("a rated spindle and a pine cut");
    assert!(just.watts > warn, "past the warning line: {} > {}", just.watts, warn);
    assert!(just.watts < just.ceiling, "and short of the rating: {} < {}", just.watts, just.ceiling);
    let report = verify_on(&powered_slot("contour", 4.5, 12.7, 3000.0), STOCK, 0.2, None, 24, &pine_bench());
    let found = findings_of(&report, "power");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert_eq!(found[0].severity, "warning", "{:?}", found[0]);
    assert!(found[0].why.contains("four fifths"), "a warning says where the line was: {}", found[0].why);
    assert!(!found[0].why.contains("stalls the motor"), "and does not claim the motor stalls: {}", found[0].why);

    // A millimetre deeper is over the rating: the same cut at the same numbers, refused.
    let over = power_of("pine", "contour", 12.7, 5.6, 12.7, 3000.0, Some(200.0)).expect("a rated spindle and a pine cut");
    assert!(over.fails(), "{} W against {} W", over.watts, over.ceiling);
    let report = verify_on(&powered_slot("contour", 5.6, 12.7, 3000.0), STOCK, 0.2, None, 24, &pine_bench());
    let found = findings_of(&report, "power");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert_eq!(found[0].severity, "failure", "{:?}", found[0]);
}

#[test]
fn a_contour_engages_the_cutter_s_diameter_and_a_pocket_its_stepover() {
    let d = 12.7;
    let step = 4.0;
    assert_eq!(engagement_of("contour", d, step), d, "a contour slots its whole diameter whatever stepover the row states");
    assert_eq!(engagement_of("pocket", d, step), step, "a pocket engages the stepover it was planned at");
    assert_eq!(engagement_of("pocket", d, 0.0), d, "a row that states no stepover is a slot, not a cut that draws nothing");
    assert_eq!(engagement_of("pocket", d, 40.0), d, "and a stepover wider than the cutter engages the cutter");
    assert!(power_of("pine", "drill", d, 5.0, 0.0, 200.0, Some(200.0)).is_none(), "a drill is not this model's cut");
    assert!(power_of("pine", "bore", d, 5.0, 0.0, 200.0, Some(200.0)).is_none(), "nor is a bore");
    assert!(power_of("brass", "contour", d, 5.0, d, 3000.0, Some(200.0)).is_none(), "nor a material with no constant");
    assert!(power_of("pine", "contour", d, 5.0, d, 3000.0, None).is_none(), "nor a machine whose profile states no watts");
}

#[test]
fn an_assumed_cutting_force_says_so_in_the_finding() {
    // 110 N/mm² is this build's own number for rigid PVC: no source held here publishes one, so the
    // finding has to admit it rather than read like a measurement.
    let report = verify_on(
        &powered_slot("contour", 10.0, 12.7, 3000.0),
        STOCK,
        0.2,
        None,
        24,
        &Bench { material: "pvc".to_string(), ..bench() },
    );
    let found = findings_of(&report, "power");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    assert_eq!(found[0].severity, "failure", "{:?}", found[0]);
    assert!(found[0].why.contains("assumption"), "the finding admits the number is an assumption: {}", found[0].why);
    assert!(found[0].why.contains("110 N/mm²"), "and states the number it used: {}", found[0].why);
}

#[test]
fn the_power_finding_sorts_with_the_failures_and_the_band_after_it() {
    assert!(rank("spindle_speed") < rank("power"), "a wrong speed outranks the watts");
    assert!(rank("power") < rank("chipload"), "the watts are a stop; the band is advice");
}

/// **Which limit bound.** A cut can be brought under the spindle's watts by slowing the feed, and on
/// a thermoplastic that can be the fix that ruins the part: the chip falls under the material's band
/// and the edge rubs instead of cutting. The finding names that trade rather than offering a feed
/// number that would do both.
#[test]
fn slowing_the_feed_to_hold_the_watts_is_named_as_a_conflict_with_the_band() {
    // A Ø20 PVC cutter, 12.70 mm deep, 3 000 mm/min at 15 000 rpm: 1 000 mm³/s of rigid PVC. Over
    // the 160 W ceiling, and the feed that would fit it (343 mm/min) takes each tooth to 0.011 mm —
    // under PVC's 0.015 mm floor. Both numbers are derived here from the constants, not typed.
    let mut t = tool(Some(30.0));
    t.radius = 10.0;
    t.shank_radius = 10.0;
    t.holder_radius = 12.0;
    let program = Program {
        moves: vec![move_of(0, [-10.0, 0.0, -12.7], [10.0, 0.0, -12.7], false, 10.0)],
        ops: vec![OpMeta {
            id: "contour-1".to_string(),
            kind: "contour".to_string(),
            tool: 0,
            stepdown: 12.7,
            stepover: 20.0,
            feed: 3000.0,
            plunge: 300.0,
            rpm: 15_000.0,
            stock_to_leave: 0.0,
            regions: Vec::new(),
            tab_height: None,
            tab_bridges: Vec::new(),
        }],
        tools: vec![t],
        spindle: Some(vec![spindle_on(0, 15_000.0)]),
    };
    let report = verify_on(&program, STOCK, 0.2, None, 24, &Bench { material: "pvc".to_string(), ..bench() });
    let found = findings_of(&report, "power");
    assert_eq!(found.len(), 1, "{:?}", report.findings);
    let why = &found[0].why;
    assert_eq!(found[0].severity, "failure", "{why}");
    assert!(why.contains("Slowing it to"), "the feed that would fit is named: {why}");
    assert!(why.contains("pvc band"), "and the band it would fall out of: {why}");
    assert!(why.contains("rubs"), "and what that costs the cut: {why}");
    // The arithmetic the operator would do by hand agrees, inside the constants rather than beside
    // them: check that the advised feed really is the one that fits, and really does bust the band.
    let cut = power_of("pvc", "contour", 20.0, 12.7, 20.0, 3000.0, Some(200.0)).expect("a priced cut");
    let advised = cut.fastest_feed();
    assert!(cut_power(cut.ap, cut.ae, advised, cut.constant.kc) <= cut.ceiling + 1e-6, "{advised} mm/min is over the ceiling");
    let band = band_for("pvc").expect("PVC has a band");
    assert!(advised / (15_000.0 * 2.0) < band.lo, "the advised feed is under the band's tooth floor, which is the conflict");
}

/// **A pocket narrower than every mounted cutter is advice, and it is not a corridor.**
///
/// The rule this pins is `level_room`'s: material standing on a flat narrower than the cutter's own
/// body cannot be entered from any side, so no re-path of the program could take it. The case the
/// rule was written on was a 1.2 mm groove — a straight passage walled on both sides — and the E13g
/// lid's own levels are nothing like that: they are **pockets**, stubs of a level set into a wall or
/// a terracing, where the flat's narrow direction is closed by higher ground at both ends but the
/// room itself is not a corridor (t_82557b21 measured thirteen of them at 0.8–1.8 mm across, every
/// one a pocket of the level against a step).
///
/// The shape here is that in miniature: a 1.0 × 1.0 mm pit, 1.5 mm deep, set into a plate with a
/// Ø6.35 cutter mounted and nothing cut at all — so the whole pit floor stands. It has to be advice,
/// with the width and the narrowest cutter in the sentence, because mounting a smaller mill or
/// opening the pit up in the design are the only cures.
#[test]
fn a_pocket_narrower_than_the_mounted_cutter_is_advice_with_the_width_and_the_cutter() {
    // A plate whose top stands at 0 everywhere but a 2.0 × 2.0 mm square, where its floor is at
    // -1.5 mm: four top rectangles round the pit, the pit's own floor, and the part's underside.
    let (h, q) = (1.0, 1.0);
    let mut tris = Vec::new();
    tris.extend(slab(-10.0, -10.0, 10.0, -h, 0.0));
    tris.extend(slab(-10.0, h, 10.0, 10.0, 0.0));
    tris.extend(slab(-10.0, -h, -h, h, 0.0));
    tris.extend(slab(h, -h, 10.0, h, 0.0));
    tris.extend(slab(-h, -h, h, h, -1.5));
    tris.push([[-10.0, -10.0, -8.0], [10.0, 10.0, -8.0], [10.0, -10.0, -8.0]]);
    tris.push([[-10.0, -10.0, -8.0], [-10.0, 10.0, -8.0], [10.0, 10.0, -8.0]]);
    let size = [40.0, 40.0, 10.0];
    let (target, note) = Target::build(&tris, size, 0.2).expect("a map");
    assert!(note.is_none(), "the map builds cleanly: {note:?}");
    // **The pit is measured against the pit's own floor, not the plate's top**, and the level it
    // stands on is the pit: a check that read the flat under it off the plate would see a level 20
    // mm across and blame the program.
    let mut field = Field::at_cell(size, 0.2);
    for cell in &mut field.depth {
        *cell = 0.0;
    }
    let mut dims = tool(Some(25.0));
    dims.radius = 3.175;
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![dims], spindle: None };
    let (places, _, _) = uncut_places(&target, &field, size[2], &program, 64);
    let place = places
        .iter()
        .find(|p| p.at[0].abs() < q && p.at[1].abs() < q)
        .unwrap_or_else(|| panic!("no place names the pit: {places:?}"));
    assert_eq!(place.severity, "warning", "a Ø6.35 mill cannot enter a 1.0 mm pit: {place:?}");
    assert!(
        place.why.contains("passage is ") && place.why.contains("mm across"),
        "the sentence names the width the operator measures: {}",
        place.why
    );
    assert!(place.why.contains("narrow enough"), "and that no cutter in the rack is: {}", place.why);
    assert!(place.why.contains("T1"), "naming the narrowest mounted cutter: {}", place.why);
    assert!(place.fix.contains("Ø") && place.fix.contains("no re-path"), "the swap is the cure: {}", place.fix);
}

/// **A passage narrower than every mounted *mill* is advice even when a drill that would fit is
/// mounted.**
///
/// The check used to read the narrowest cutter on the rack across every slot, drills included, and
/// the E13g job mounts a Ø2.5 mm drill for its corner holes. A passage 2.6 mm across is wider than
/// that drill's point, so the check said a cutter in the job was narrow enough and charged the
/// material as a region the program never covered — the card's own 8.41 / 8.48 mm places, which the
/// plan declines by name. A drill removes material under its point and nothing beside it: it cannot
/// clear a floor at all, so what the operator needs is the width and the narrowest **mill** that
/// would enter it. Same part as the pit above, twice the width and a drill on the rack.
#[test]
fn a_passage_narrower_than_every_mill_is_advice_even_with_a_narrow_drill_mounted() {
    let h = 1.3;
    let mut tris = Vec::new();
    tris.extend(slab(-10.0, -10.0, 10.0, -h, 0.0));
    tris.extend(slab(-10.0, h, 10.0, 10.0, 0.0));
    tris.extend(slab(-10.0, -h, -h, h, 0.0));
    tris.extend(slab(h, -h, 10.0, h, 0.0));
    tris.extend(slab(-h, -h, h, h, -1.5));
    tris.push([[-10.0, -10.0, -8.0], [10.0, 10.0, -8.0], [10.0, -10.0, -8.0]]);
    tris.push([[-10.0, -10.0, -8.0], [-10.0, 10.0, -8.0], [10.0, 10.0, -8.0]]);
    let size = [40.0, 40.0, 10.0];
    let (target, note) = Target::build(&tris, size, 0.2).expect("a map");
    assert!(note.is_none(), "the map builds cleanly: {note:?}");
    let mut field = Field::at_cell(size, 0.2);
    for cell in &mut field.depth {
        *cell = 0.0;
    }
    let mut mill = tool(Some(25.0));
    mill.number = 1;
    mill.radius = 3.175; // Ø6.35, wider than the 2.6 mm passage
    let mut drill = tool(Some(12.0));
    drill.number = 3;
    drill.radius = 1.25; // Ø2.5, narrower than the passage but not a cutter that clears a floor
    drill.tip = Tip::Drill;
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![mill, drill], spindle: None };
    let (places, _, _) = uncut_places(&target, &field, size[2], &program, 64);
    let place = places
        .iter()
        .find(|p| p.at[0].abs() < h && p.at[1].abs() < h)
        .unwrap_or_else(|| panic!("no place names the pit: {places:?}"));
    assert_eq!(
        place.severity, "warning",
        "the narrowest *mill* cannot enter a 2.6 mm passage, so this is the rack's limit and not a miss: {place:?}"
    );
    assert!(
        place.why.contains("passage is ") && place.why.contains("T1"),
        "the sentence names the width and the mill to buy: {}",
        place.why
    );
    assert!(
        !place.why.contains("T3"),
        "and never offers the drill as the cutter that would take it: {}",
        place.why
    );
}

/// **A job with a sideways groove says so.** The report this check exists for: a part whose groove
/// is invisible to a height field, a program that can never cut it, and a verdict that names it
/// instead of assuming the wall is solid.
///
/// The part is built through the command surface — a 60 × 40 × 10 plate with a 30 × 40 slot cut
/// into it through its +X face, from 6 mm to 3 mm under the top — so what is exercised is the job
/// an operator stages, not a hand-made triangle soup.
#[test]
fn a_job_with_a_sideways_groove_reports_it_by_name_area_and_depth() {
    fn run(s: &mut crate::Session, id: &str, p: serde_json::Value) -> serde_json::Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }
    let mut s = crate::Session::default();
    run(&mut s, "solid.box", serde_json::json!({"length": 60.0, "width": 40.0, "height": 10.0, "corner": [0, 0, 0], "body_name": "Plate"}));
    run(&mut s, "solid.box", serde_json::json!({"length": 31.0, "width": 40.0, "height": 3.0, "corner": [30, 0, 4], "body_name": "Groove"}));
    run(&mut s, "solid.combine", serde_json::json!({"target": "Plate", "tools": ["Groove"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        serde_json::json!({
            "stock": [60.0, 40.0, 10.5],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.5,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "shank": 3.175,
            "kind": "flat",
            "flute_length": 17.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 900.0,
            "plunge": 300.0,
            "stepdown": 1.0
        }),
    );
    run(&mut s, "cam.toolpath.add", serde_json::json!({"op": "face", "depth": 0.5}));
    let reply = run(&mut s, "cam.verify", serde_json::json!({}));

    let undercuts: Vec<&serde_json::Value> =
        reply["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "undercut").collect();
    assert_eq!(undercuts.len(), 1, "one groove, one finding: {reply}");
    let f = undercuts[0];
    // **By name.** The finding is something an operator can say out loud and find again.
    let why = f["why"].as_str().unwrap_or_default();
    assert!(why.starts_with("undercut-1:"), "the groove is named: {why}");
    // **By area.** 30 x 40 mm = 1 200 mm², measured on the scan's own grid, so it is within the
    // rasteriser's resolution of that and nowhere near a rectangle 31 mm wide: the slot's opening
    // at +X is 31 mm long and the plate's face is at 60, so the area is the 30 mm that stays inside
    // the part times the 40 mm of its width.
    let area: f64 = why
        .strip_prefix("undercut-1: ")
        .and_then(|rest| rest.split(" mm²").next())
        .and_then(|n| n.replace(',', "").parse().ok())
        .unwrap_or_else(|| panic!("the area leads the sentence: {why}"));
    assert!((area - 1200.0).abs() < 60.0, "the grooved area is 30 x 40 mm: {area}");
    // **By depth.** The groove's floor is 6.50 mm under the stock top — the number a person checks
    // with a rule against the spot face.
    assert!(why.contains("6.50 mm below the stock top"), "the depth it sits at: {why}");
    // It is a warning, never a silent pass and never a refusal: no 3-axis program can take it off,
    // so the post is not blocked over it — but the operator hears about it.
    assert_eq!(f["severity"], "warning", "the finding is listed, not shouted over: {f}");
    assert_ne!(reply["verdict"], "UNDERCUT", "and it does not stop a post: {reply}");
    // **The price is on the receipt.** The scan's cell, the columns it walked and the milliseconds
    // it cost are in `limits`, so a slower `cam.verify` says so rather than arriving unannounced.
    let scan_line = reply["limits"]
        .as_array()
        .expect("limits")
        .iter()
        .filter_map(|l| l.as_str())
        .find(|l| l.contains("the undercut scan is made"))
        .unwrap_or_else(|| panic!("the check says what it scanned and what it cost: {}", reply["limits"]));
    assert!(scan_line.contains("columns of its own tessellation walked in"), "the work it did: {scan_line}");
    assert!(scan_line.contains(" ms"), "and the time it took: {scan_line}");
}

/// **A re-entrant part says so too.** The scan above finds material under a *void* — a column with
/// two bands. A shelf has exactly **one** band per column: the shelf itself. It is invisible to a
/// column scan and perfectly visible to a cutter, which cannot get under the shelf without cutting
/// through it first. So the silhouette class is reported with the same name, area and depth.
///
/// The part is staged through the command surface, as an operator stages it: a wall with a 32 mm
/// shelf cantilevered off its top, four millimetres of air under the shelf and nothing joining the
/// two underneath. A face pass over the top is the program; it can never reach the underside.
#[test]
fn a_job_with_a_reentrant_shelf_reports_it_by_name_area_and_depth() {
    fn run(s: &mut crate::Session, id: &str, p: serde_json::Value) -> serde_json::Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }
    let mut s = crate::Session::default();
    run(&mut s, "solid.box", serde_json::json!({"length": 8.0, "width": 40.0, "height": 10.0, "corner": [0, 0, 0], "body_name": "Wall"}));
    run(&mut s, "solid.box", serde_json::json!({"length": 32.0, "width": 40.0, "height": 2.0, "corner": [8, 0, 6], "body_name": "Shelf"}));
    run(&mut s, "solid.combine", serde_json::json!({"target": "Wall", "tools": ["Shelf"], "operation": "join"}));
    s.selection = vec![crate::Sel::Body { name: "Wall".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        serde_json::json!({
            "stock": [40.0, 40.0, 10.5],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.5,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "shank": 3.175,
            "kind": "flat",
            "flute_length": 17.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 900.0,
            "plunge": 300.0,
            "stepdown": 1.0
        }),
    );
    run(&mut s, "cam.toolpath.add", serde_json::json!({"op": "face", "depth": 0.5}));
    let reply = run(&mut s, "cam.verify", serde_json::json!({}));

    let undercuts: Vec<&serde_json::Value> =
        reply["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "undercut").collect();
    assert_eq!(undercuts.len(), 1, "one shelf face, one finding: {reply}");
    let f = undercuts[0];
    let why = f["why"].as_str().unwrap_or_default();
    assert!(why.starts_with("undercut-1:"), "the shelf is named like the groove is: {why}");
    let area: f64 = why
        .strip_prefix("undercut-1: ")
        .and_then(|rest| rest.split(" mm²").next())
        .and_then(|n| n.replace(',', "").parse().ok())
        .unwrap_or_else(|| panic!("the area leads the sentence: {why}"));
    assert!((area - 1280.0).abs() < 64.0, "the shelf's underside is 32 x 40 mm: {area}");
    // The number a person checks with a rule against the part's top face: 4 mm down.
    assert!(why.contains("4.50 mm below the stock top"), "the depth it sits at: {why}");
    assert_eq!(f["severity"], "warning", "no new refusal: nothing a 3-axis program can do about it: {f}");
    assert_ne!(reply["verdict"], "UNDERCUT", "and the post is not blocked: {reply}");
    let scan_line = reply["limits"]
        .as_array()
        .expect("limits")
        .iter()
        .filter_map(|l| l.as_str())
        .find(|l| l.contains("the undercut scan is made"))
        .unwrap_or_else(|| panic!("the check says what it scanned: {}", reply["limits"]));
    assert!(scan_line.contains("re-entrant face"), "and that it looked for both classes: {scan_line}");
}

/// **A passage the plan declined by name is the job's own trade, in both readings.**
///
/// The E13g lid's side-A plan declined face 192 outright: its level is 1.28 mm of half-width at
/// 8.41 mm, with T1 (Ø12.7) and T2 (Ø3.175) both too wide and no ground beside it that stands at or
/// below the floor deep enough to hold a disc. `cam.verify` still charged the material there as a
/// **failure**, because `narrow` asks the height map whether the place is *walled* on both sides —
/// and here one side runs out into ground the design keeps lower, so `room.walled` is false.
///
/// The check now reads the plan's `level` skip as a second, independent statement of the same fact —
/// the planner measured the passage and found the rack cannot enter it — and reports the place as
/// **advice**, quoting the plan's own sentence, the passage's width and the narrowest mill mounted.
/// The join is deliberately tight: only a `level` skip (a `feature` skip about a hole or an outline
/// says nothing about this ground), only at the place's own ground depth, and only when the disc
/// cannot be placed (`room.half + half a cell < r`). Material a narrower mill *could* reach stays a
/// failure however the paperwork reads.
#[test]
fn a_passage_the_plan_declined_by_name_is_advice_quoting_the_plan_and_the_rack() {
    // A 1.40 mm land at 1.36 mm down with a 5 mm basin either side of it: **open on both sides**,
    // which is the shape `narrow` refuses to excuse on its own (it is not a passage the design walls
    // in, it is a strip of floor the design keeps) and exactly the reading the plan's own skip
    // disambiguates — when the plan has measured that strip and found nothing in the rack fits it.
    let mut tris = slab(-10.0, -10.0, -0.7, 10.0, -5.0);
    tris.extend(slab(-0.7, -10.0, 0.7, 10.0, -1.36));
    tris.extend(slab(0.7, -10.0, 10.0, 10.0, -5.0));
    tris.push([[-10.0, -10.0, -5.0], [10.0, 10.0, -5.0], [10.0, -10.0, -5.0]]);
    tris.push([[-10.0, -10.0, -5.0], [-10.0, 10.0, -5.0], [10.0, 10.0, -5.0]]);
    let (target, _) = Target::build(&tris, STOCK, 0.2).expect("a map");
    let mut field = Field::at_cell(STOCK, 0.2);
    // Both basins were cut to their floor; nothing else was cut, so the whole land stands.
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, _] = field.cell_centre(i, j);
            if x.abs() > 0.7 {
                field.depth[j * field.nx + i] = 5.0;
            }
        }
    }
    let mill = ToolDims { radius: 1.0, ..tool(Some(25.0)) };
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![mill], spindle: None };
    let in_band = |places: &[UncutPlace]| -> UncutPlace {
        places
            .iter()
            .find(|p| p.at[0].abs() < 0.7)
            .cloned()
            .unwrap_or_else(|| panic!("no place names the band: {places:?}"))
    };

    // With no plan skip this is the program's: ground open on one side can be shaved from above.
    let (places, _, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    let place = in_band(&places);
    assert_eq!(place.severity, "failure", "an open-sided passage with no plan skip is a failure: {place:?}");
    assert!((place.into_mm - 1.36).abs() < 1e-6, "the whole band stands: {place:?}");

    // The plan's own skip, at the passage's floor, is the second reading: advice, quoting both.
    let why_planned = "face 192's level at z = -1.36 mm keeps 7.90 mm² the T1 (Ø12.70 mm) cannot \
                       enter — no narrower mill in the rack takes it down to its own corner allowance";
    let declined = vec![DeclinedLevel { depth_mm: 1.36, why: why_planned.to_string(), kind: "level".to_string(), label: "loop 1872 (7.90 mm²)".to_string(), footprint: None, ambiguous: false, width_mm: None }];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 24, &declined);
    let place = in_band(&places);
    assert_eq!(place.severity, "warning", "the plan declined it and no mill fits: {place:?}");
    assert!(place.why.contains("named this passage"), "the finding says the plan named it: {}", place.why);
    assert!(place.why.contains(why_planned.trim()), "and quotes the plan verbatim: {}", place.why);
    assert!(place.why.contains("1.40 mm across"), "it quotes the passage width: {}", place.why);
    assert!(place.why.contains("T1 (Ø2.00 mm)"), "and the narrowest mill mounted: {}", place.why);
    assert!(place.fix.contains("leave it"), "the advice is to leave the declared trade: {}", place.fix);

    // A `feature` skip at the same depth is about a hole or an outline, not this ground: no excuse.
    let feature = vec![DeclinedLevel { depth_mm: 1.36, why: why_planned.to_string(), kind: "feature".to_string(), label: "loop 711 (7.90 mm²)".to_string(), footprint: None, ambiguous: false, width_mm: None }];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 24, &feature);
    assert_eq!(in_band(&places).severity, "failure", "only a level skip speaks about a level's passage");

    // A skip for a different depth says nothing about this material either.
    let elsewhere = vec![DeclinedLevel { depth_mm: 3.0, why: why_planned.to_string(), kind: "level".to_string(), label: "a level elsewhere".to_string(), footprint: None, ambiguous: false, width_mm: None }];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 24, &elsewhere);
    assert_eq!(in_band(&places).severity, "failure", "the join is the place's own ground depth");

    // A mill whose disc does fit the band makes the material the program's, plan or no plan.
    let narrow = ToolDims { radius: 0.5, ..tool(Some(25.0)) };
    let fine = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![narrow], spindle: None };
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &fine, 24, &declined);
    assert_eq!(in_band(&places).severity, "failure", "a disc that fits the passage makes it the program's");

    // **The plan's own number decides where the grid cannot, and only inside its own claim.** The
    // same Ø1 mill, the same band: a declaration that is narrower than the mill is the plan's
    // measurement of ground this grid reads as traversable, and it is what the operator is owed —
    // the E13g lid's 0.670 mm land against Ø1 is exactly this reading (t_67ec2a83).
    let declared = vec![DeclinedLevel {
        width_mm: Some(0.957),
        ..declined[0].clone()
    }];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &fine, 24, &declared);
    assert_eq!(in_band(&places).severity, "warning", "a measured passage narrower than the mill is advice: {places:?}");
    // And a declaration that admits the mill excuses nothing: the grid's own reading stands.
    let admits = vec![DeclinedLevel {
        width_mm: Some(1.40),
        ..declined[0].clone()
    }];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &fine, 24, &admits);
    assert_eq!(in_band(&places).severity, "failure", "a width that admits the mill is not a refusal");
}

/// **The declared-width rule itself**, at its two edges and with no mill or no number to read.
#[test]
fn a_declared_width_decides_only_when_it_is_narrower_than_the_narrowest_mill() {
    let row = |width: Option<f64>| DeclinedLevel {
        depth_mm: 1.36,
        why: "face 218's level keeps material in a passage".to_string(),
        kind: "level".to_string(),
        label: "face 218".to_string(),
        footprint: None,
        ambiguous: false,
        width_mm: width,
    };
    let mill = Some((0.5, 3));
    assert!(declared_narrow(Some(&row(Some(0.99))), mill), "narrower than Ø1.000 is no place for the mill");
    assert!(!declared_narrow(Some(&row(Some(1.0))), mill), "the mill's own diameter is a fit");
    assert!(!declared_narrow(Some(&row(Some(1.01))), mill), "wider than the mill is the grid's question");
    assert!(!declared_narrow(Some(&row(None)), mill), "no measurement, no decision");
    assert!(!declared_narrow(Some(&row(Some(0.0))), mill), "an empty reading is not a passage");
    assert!(!declared_narrow(None, mill), "no skip, no reading");
    assert!(!declared_narrow(Some(&row(Some(0.99))), None), "no mounted mill, nothing to decide");
}

/// **A place no row of the program crosses is the plan's own refusal, not a neighbouring row's.**
///
/// The cover lid's side-A program, reduced to one mouth: six Ø6.6 countersink mouths `cam.plan`
/// refused as tapered walls (the refusals are in `setup.skipped`), with the release cut passing a
/// few millimetres away from each. `cam.verify` charged the release cut for the standing metal at
/// every mouth and told the operator to "give this region an operation" — advice they had already
/// taken, and which the plan had refused.
///
/// The fixture is a square window through a plate: the map has no surface over it and a finite
/// underside at its rim, so the check claims it to the plate's own underside exactly as it does a
/// countersink. The program's only row is a contour that never comes near the window, and the plan
/// carries a skip for it. The finding must quote that skip in its operation field and must not
/// name the contour anywhere.
#[test]
fn a_mouth_no_row_crosses_is_reported_as_the_plans_own_refusal() {
    let hole = 4.0_f64;
    let (half_x, half_y) = (STOCK[0] / 2.0, STOCK[1] / 2.0);
    let bottom = -4.5_f64;
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    for (x0, y0, x1, y1) in [(-half_x, -half_y, -hole, half_y), (hole, -half_y, half_x, half_y), (-hole, -half_y, hole, -hole), (-hole, hole, hole, half_y)] {
        tris.extend(slab(x0, y0, x1, y1, 0.0));
        // The same frame's underside, wound the other way: the window's rim has a bottom there and
        // the window itself has no surface at all.
        tris.push([[x0, y0, bottom], [x1, y1, bottom], [x1, y0, bottom]]);
        tris.push([[x0, y0, bottom], [x0, y1, bottom], [x1, y1, bottom]]);
    }
    let (target, _) = Target::build(&tris, STOCK, 0.2).expect("a map");
    let mut field = Field::at_cell(STOCK, 0.2);
    // Everything but the window was cut well below the plate's own top; the window was not cut at
    // all, so the plate's underside still stands in it — the reading the lid's mouths gave.
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, y] = field.cell_centre(i, j);
            if x.abs() > hole || y.abs() > hole {
                field.depth[j * field.nx + i] = 5.0;
            }
        }
    }
    // The program: one contour around the plate, its nearest pass eleven millimetres clear.
    let mut ops = one_op(1.0, 2.0);
    ops[0].id = "plan-1-contour".to_string();
    let program = Program {
        moves: vec![move_of(0, [-15.0, 15.0, -5.0], [15.0, 15.0, -5.0], false, 3.175)],
        ops,
        tools: vec![tool(Some(25.0))],
        spindle: None,
    };
    let label = "loop 2471 (38 mm²)";
    let why_refused = "the loop is drawn on the crest of a tapered wall, not on a floor";
    let declined = vec![DeclinedLevel {
        depth_mm: 4.5,
        why: why_refused.to_string(),
        kind: "feature".to_string(),
        label: label.to_string(),
        footprint: None,
        ambiguous: false,
        width_mm: None,
    }];
    let in_window = |places: &[UncutPlace]| -> UncutPlace {
        places
            .iter()
            .find(|p| p.at[0].abs() < hole && p.at[1].abs() < hole)
            .cloned()
            .unwrap_or_else(|| panic!("no place names the window: {places:?}"))
    };

    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 24, &declined);
    let place = in_window(&places);
    // Severity is not this card's question: the standing metal still holds the post.
    assert_eq!(place.severity, "failure", "the verdict is unchanged: {place:?}");
    assert_eq!(place.op_label.as_deref(), Some(label), "the operation field is the skip's own label: {place:?}");
    assert!(!place.why.contains("plan-1-contour"), "the contour is not blamed: {}", place.why);
    assert!(!place.fix.contains("plan-1-contour"), "nor in the advice: {}", place.fix);
    assert!(!place.fix.contains("give this region an operation"), "advice the operator already took: {}", place.fix);
    assert!(place.why.contains(label), "the skip is quoted by name: {}", place.why);
    assert!(place.why.contains(why_refused), "and in its own words: {}", place.why);
    assert!(place.why.contains("setup.skipped"), "the operator is told where the refusal is written: {}", place.why);
    let finding = place.clone().finding();
    assert_eq!(finding.op_name.as_deref(), Some(label), "the finding carries the label, not the row: {finding:?}");
    assert!(!finding.why.contains("plan-1-contour"), "{}", finding.why);

    // With no skip list the place still names no operation: the nearest row does not own it either
    // way, and the advice to plan the region stands on its own without an accusation.
    let (places, _, _) = uncut_places(&target, &field, STOCK[2], &program, 24);
    let place = in_window(&places);
    assert_eq!(place.op_label.as_deref(), Some(""), "no row, and no refusal to quote: {place:?}");
    assert!(!place.why.contains("plan-1-contour"), "{}", place.why);
    assert!(place.fix.contains("give this region an operation"), "{}", place.fix);
}

/// **Six identical refusals at one depth: a place quotes the loop it sits in** (t_c271aceb).
///
/// The cover lid's six Ø6.6 countersink mouths are six separate `cam.plan` refusals whose `feature`
/// sentences, areas and depths are the same numbers. The join used to be depth alone and the first
/// matching row won, so five of the six mouths were reported against the wrong loop. The plan now
/// records each refusal's own footprint (the loop's centre and half-extents, mm in the stock
/// frame) and the check picks the row that holds the place.
///
/// Two square windows through a plate stand in for two mouths: one refusal per window, both at the
/// same depth. Each window's places must quote their own loop, whichever order the skip list is in;
/// with neither footprint holding a place the finding names neither loop.
#[test]
fn a_place_quotes_the_refusal_whose_loop_holds_it_not_the_first_at_its_depth() {
    let window = 5.0_f64; // half the window, mm: a 10 x 10 opening, wider than the mill mounted
    let (left, right) = (-13.0_f64, 13.0_f64);
    let (half_x, half_y) = (STOCK[0] / 2.0, STOCK[1] / 2.0);
    let bottom = -4.5_f64;
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    // Three bands in y, and the middle band cut into three strips around the two windows.
    for (x0, y0, x1, y1) in [
        (-half_x, -half_y, half_x, -window),
        (-half_x, window, half_x, half_y),
        (-half_x, -window, left - window, window),
        (left + window, -window, right - window, window),
        (right + window, -window, half_x, window),
    ] {
        tris.extend(slab(x0, y0, x1, y1, 0.0));
    }
    // The plate's own underside: the windows are open to it, which is what makes `cam.verify`
    // price the standing metal against the part's bottom exactly as it prices a countersink.
    tris.push([[-half_x, -half_y, bottom], [half_x, half_y, bottom], [half_x, -half_y, bottom]]);
    tris.push([[-half_x, -half_y, bottom], [-half_x, half_y, bottom], [half_x, half_y, bottom]]);
    let (target, _) = Target::build(&tris, STOCK, 0.2).expect("a map");
    let mut field = Field::at_cell(STOCK, 0.2);
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, y] = field.cell_centre(i, j);
            let in_window = |cx: f64| (x - cx).abs() < window && y.abs() < window;
            if !in_window(left) && !in_window(right) {
                field.depth[j * field.nx + i] = 5.0;
            }
        }
    }
    // One contour well clear of both windows: the places are uncovered, so the skip list is the
    // only authority the finding can quote.
    let mut ops = one_op(1.0, 2.0);
    ops[0].id = "plan-1-contour".to_string();
    let program = Program {
        moves: vec![move_of(0, [-15.0, 15.0, -5.0], [15.0, 15.0, -5.0], false, 3.175)],
        ops,
        tools: vec![tool(Some(25.0))],
        spindle: None,
    };
    let why = "the loop is drawn on the crest of a tapered wall, not on a floor";
    let row = |label: &str, cx: f64, half: f64| DeclinedLevel {
        depth_mm: 4.5,
        why: format!("{label}: {why}"),
        kind: "feature".to_string(),
        label: label.to_string(),
        footprint: Some(solidcraft_doc::cam::CamSkipFootprint { centre: [cx, 0.0], half: [half, half] }),
        ambiguous: false,
        width_mm: None,
    };
    let place_at = |places: &[UncutPlace], side: f64| -> UncutPlace {
        places
            .iter()
            .filter(|p| (p.at[0] - side).abs() < window && p.at[1].abs() < window)
            .min_by(|a, b| ((a.at[0] - side).powi(2) + a.at[1].powi(2)).total_cmp(&((b.at[0] - side).powi(2) + b.at[1].powi(2))))
            .cloned()
            .unwrap_or_else(|| panic!("no place names the window at x = {side}: {places:?}"))
    };

    // The left refusal first in the list: the right window must not quote it.
    let declined = vec![row("loop 912 (34 mm²)", left, window), row("loop 914 (34 mm²)", right, window)];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 65535, &declined);
    let left_place = place_at(&places, left);
    let right_place = place_at(&places, right);
    assert_eq!(left_place.op_label.as_deref(), Some("loop 912 (34 mm²)"), "the left window quotes its own loop: {left_place:?}");
    assert_eq!(right_place.op_label.as_deref(), Some("loop 914 (34 mm²)"), "and the right its own, not the first row: {right_place:?}");
    assert!(right_place.why.contains("loop 914 (34 mm²)"), "the words follow the label: {}", right_place.why);
    assert!(!right_place.why.contains("loop 912 (34 mm²)"), "and never the other mouth's: {}", right_place.why);

    // Reversed, so the answer is the footprint and not an accident of list order.
    let reversed = vec![row("loop 913 (34 mm²)", right, window), row("loop 916 (34 mm²)", left, window)];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 65535, &reversed);
    assert_eq!(place_at(&places, left).op_label.as_deref(), Some("loop 916 (34 mm²)"), "list order does not decide it");
    assert_eq!(place_at(&places, right).op_label.as_deref(), Some("loop 913 (34 mm²)"), "list order does not decide it");

    // Several refusals at the depth and none of their footprints holds the place: the finding says
    // so and names no loop, rather than quoting whichever row came first.
    let elsewhere = vec![row("loop 920 (34 mm²)", -18.5, 0.5), row("loop 923 (34 mm²)", 18.5, 0.5)];
    let (places, _, _) = uncut_places_declining(&target, &field, STOCK[2], &program, 65535, &elsewhere);
    let place = place_at(&places, right);
    assert_eq!(place.op_label.as_deref(), Some("one of the `setup.skipped` refusals at this depth"), "no loop is named: {place:?}");
    assert!(place.why.contains("cannot say which"), "the finding admits it cannot pick: {}", place.why);
    assert!(!place.why.contains("loop 920"), "and quotes neither loop: {}", place.why);
    assert!(!place.fix.contains("loop 923"), "nor in the advice: {}", place.fix);
}

/// **The nearest refusal decides, before any footprint question** (t_67ec2a83).
///
/// The join's window is 0.30 mm, and on the cover lid's side B a place standing on a level floor at
/// 1.80 mm fell inside the window of five countersink mouths refused at 1.60 mm. All seven rows were
/// then candidates, none of the mouths' footprints held the place, and the finding refused to name
/// any of them — so a refusal the plan had written down for exactly this ground could not be quoted.
/// The level's floor is the place's depth to the micron; a feature a fifth of a millimetre above it
/// is not its neighbour. The closest rows are the candidates, and the footprint rule still chooses
/// between rows that share one depth.
#[test]
fn a_levels_floor_beats_a_feature_inside_the_joins_window() {
    let level = DeclinedLevel {
        depth_mm: 1.8,
        why: "face 218's level keeps material in a passage".to_string(),
        kind: "level".to_string(),
        label: "face 218".to_string(),
        footprint: None,
        ambiguous: false,
        width_mm: Some(0.6701),
    };
    let mouths: Vec<DeclinedLevel> = (0..5)
        .map(|i| DeclinedLevel {
            depth_mm: 1.6,
            why: "the loop is the mouth of a 90° countersink the design models".to_string(),
            kind: "feature".to_string(),
            label: format!("loop {} (34 mm²)", 700 + i),
            footprint: None,
            ambiguous: false,
            width_mm: None,
        })
        .collect();
    let mut all = mouths;
    all.push(level.clone());
    let pick = declined_at(&all, 1.8, 0.0, 0.0, 0.5).expect("a refusal at this depth");
    assert_eq!(pick.row().kind, "level", "the floor is the place's own depth: {:?}", pick.row());
    assert_eq!(pick.row().width_mm, Some(0.6701), "and it carries the plan's measurement");
    // A place at 1.60 mm is the mouths' own, and one of five with no footprint each still cannot be
    // told from its neighbours: the exact-depth rule does not invent a pick where none exists.
    let pick = declined_at(&all, 1.6, 0.0, 0.0, 0.5).expect("a refusal at this depth");
    assert!(pick.row().kind != "level", "the mouths speak for their own depth: {:?}", pick.row());
}

/// **A place carries the ground it stands on, not the box drawn round it** (`t_65daf9ab`).
///
/// A pass planned over a place has to be planned over the cells, and the rebuild that plans one
/// (`t_65daf9ab`'s follow-up card) reads them here. A rectangle drawn round an L-shaped place contains the
/// L's hollow — ground the design wants *void*, already at its floor — and a pocket laid over the box
/// would cut material nobody asked it to cut. The floor travels with it for the same reason: it is the
/// design's own, read under the place's named cell, not the deepest reading in it.
#[test]
fn a_place_names_its_own_cells_not_the_box_round_it() {
    // A 20 x 20 plate whose top is 3 mm down (so 3 mm of ground is what any pass owes), swept by the
    // program everywhere but around an L: two 8 mm arms inside a 16 x 16 square.
    let (target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, -3.0, -8.0), STOCK, 0.4).expect("a map");
    let cell = 0.4;
    let mut field = Field::at_cell(STOCK, cell);
    let mut l_cells = 0usize;
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, y] = field.cell_centre(i, j);
            if !((-10.0..10.0).contains(&x) && (-10.0..10.0).contains(&y)) {
                continue;
            }
            let in_l = ((-8.0..0.0).contains(&x) && (-8.0..8.0).contains(&y))
                || ((0.0..8.0).contains(&x) && (-8.0..0.0).contains(&y));
            if in_l {
                // The sweep's cutter took nothing here: the L stands the whole 3 mm.
                field.depth[j * field.nx + i] = 0.008;
                l_cells += 1;
            } else {
                field.depth[j * field.nx + i] = 3.004;
            }
        }
    }
    // Ø6.35 with a long flute: an 8 mm arm is entered by it, so the ground is the program's.
    let program = Program { moves: Vec::new(), ops: one_op(1.0, 2.0), tools: vec![tool(Some(9.0))], spindle: None };
    let (places, cells, _) = uncut_places(&target, &field, STOCK[2], &program, 8);
    let place = places.first().unwrap_or_else(|| panic!("the standing L is one place: {}", places.len()));
    assert_eq!(place.severity, "failure", "{place:?}");
    assert!(cells > 0 && place.cells > 900, "about a thousand cells stand: {} / {}", place.cells, cells);
    assert!((place.into_mm - 2.992).abs() < 1e-6, "the whole stepdown stands: {place:?}");

    // The box has to be the whole square, or this proves nothing.
    let [bx0, by0, bx1, by1] = place.bounds;
    assert!(bx1 - bx0 > 15.0 && by1 - by0 > 15.0, "the box round an L is the whole square: {:?}", place.bounds);

    // …and the parts are the L: the same ground, no hollow, no ground beside it.
    let area: f64 = place.parts.iter().map(|p| (p[2] - p[0]) * (p[3] - p[1])).sum();
    #[allow(clippy::cast_precision_loss)]
    let want = place.cells as f64 * cell * cell;
    assert!((area - want).abs() < 2.0 * cell * cell, "the parts tile the place's own ground: {area} against {want} ({} parts)", place.parts.len());
    assert!(place.parts.len() > 1, "an L is not one rectangle: {} parts", place.parts.len());
    // The middle of the hollow — (4, 4) — is inside the box and outside the L.
    assert!(
        !place.parts.iter().any(|&[x0, y0, x1, y1]| x0 <= 4.0 && 4.0 <= x1 && y0 <= 4.0 && 4.0 <= y1),
        "the hollow is not the place's ground: {:?}",
        place.parts
    );
    // (4, -4) and (-4, 4) are in the arms: the parts have to hold them.
    for [px, py] in [[4.0_f64, -4.0], [-4.0, 4.0]] {
        assert!(
            place.parts.iter().any(|&[x0, y0, x1, y1]| x0 <= px && px <= x1 && y0 <= py && py <= y1),
            "({px}, {py}) stands and belongs to the place: {:?}",
            place.parts
        );
    }
    // The floor is the design's own: 3 mm under the blank's top, not whatever the field read deepest.
    assert!((place.floor_mm - 3.0).abs() < 0.42, "the design's floor, to the map's own cell: {place:?}");
    let _ = l_cells;
}

/// A field of the 20 x 20 plate whose top is `top` down, cut everywhere to the design except in the
/// band of cells whose centre's `|x|` lies in `(lo, hi]`: those stand the whole 3 mm.
///
/// Hand-set rather than swept, so the plot is a fact of this test and not of the simulator's own
/// cell rule — the check reads the field it is handed.
fn field_with_band(cell: f64, lo: f64, hi: f64) -> Field {
    let mut field = Field::at_cell(STOCK, cell);
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, y] = field.cell_centre(i, j);
            if !((-10.0..10.0).contains(&x) && (-10.0..10.0).contains(&y)) {
                continue;
            }
            let at = j * field.nx + i;
            field.depth[at] = if x.abs() > lo && x.abs() <= hi { 0.008 } else { 3.004 };
        }
    }
    field
}

/// **A pass is credited with the corner of every cell it entered, and nothing wider** (`t_e18f9e45`).
///
/// One straight pass 3 mm down the middle of a plate, radius 0.5, and a field that stands only in a
/// band beside it: the check's map reads a cell at its centre, so a cell whose centre fell just
/// outside the disc can still be ground the disc clipped — up to a half-diagonal of the cell
/// further out. That band is the map's own quantisation and must be credited to the pass, out loud;
/// a band the pass never came near must stay a place.
#[test]
fn a_pass_is_credited_with_the_corner_of_every_cell_it_entered_and_nothing_wider() {
    let cell = 0.4;
    let (target, _) = Target::build(&plate(-10.0, -10.0, 10.0, 10.0, -3.0, -8.0), STOCK, cell).expect("a map");
    let radius = 0.5_f64;
    let mut cutter = tool(None);
    cutter.radius = radius;
    cutter.shank_radius = radius;
    let program = Program {
        moves: vec![move_of(0, [0.0, -9.0, -3.0], [0.0, 9.0, -3.0], false, radius)],
        ops: one_op(3.0, 0.4),
        tools: vec![cutter],
        spindle: None,
    };
    // The reach the check credits: the disc plus the cell's half-diagonal. This move is a straight
    // lead, not an arc's chord, so its sag is zero and the corner is the whole allowance.
    let half_diagonal = (cell * cell + cell * cell).sqrt() / 2.0;

    // The band the disc clipped: cell centres from just outside the edge out to the corner's reach.
    let clipped = field_with_band(cell, radius, radius + half_diagonal);
    let (places, cells, _found, note) = uncut_scan(Level::new(), &target, &clipped, STOCK[2], &program, 24, &[]);
    assert!(places.is_empty(), "a band inside the pass's own corner is credited: {places:?}");
    assert_eq!(cells, 0, "no cell is charged");
    let note = note.unwrap_or_else(|| panic!("the check says what it credited"));
    assert!(note.contains("credited to the rim"), "the sentence is the operator's: {note}");
    assert!(note.contains("mm²") && note.contains("place"), "it carries the ground and the place: {note}");

    // Three times as wide, and it is material the pass never entered: still a place, still a failure.
    let missed = field_with_band(cell, radius + 4.0 * half_diagonal, radius + 8.0 * half_diagonal);
    let (places, cells, _found, note) = uncut_scan(Level::new(), &target, &missed, STOCK[2], &program, 24, &[]);
    let place = places.first().unwrap_or_else(|| panic!("a band clear of the pass is missed material"));
    assert_eq!(place.severity, "failure", "{place:?}");
    assert!(cells > 3, "the band is charged, cell by cell: {cells}");
    assert!(note.is_none(), "nothing was credited, so nothing is said: {note:?}");
}

#[test]
fn verification_reports_match_reference_for_plain_and_split_stock() {
    let (target, _) = Target::build(&slab(-12.0, -12.0, 12.0, 12.0, -2.0), STOCK, 0.5).unwrap();
    let mut program = Program {
        moves: vec![
            move_of(0, [-9.0, 0.0, 1.0], [-6.0, 0.0, -3.0], false, 3.175),
            move_of(1, [-6.0, 0.0, -3.0], [8.0, 0.0, -3.0], false, 3.175),
            move_of(2, [8.0, 0.0, -2.5], [-6.0, 0.0, -2.5], true, 3.175),
            move_of(3, [-6.0, 0.0, -2.5], [-6.0, 8.0, -2.5], true, 3.175),
        ],
        ops: one_op(1.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    let mut start = Field::at_cell(STOCK, 0.5);
    let mid = (start.ny / 2) * start.nx + start.nx / 2;
    let mut ends = vec![STOCK[2]; start.depth.len()];
    ends[mid] = 1.0;
    start = start.with_ends(ends);
    for split in [false, true] {
        if split {
            start.split_bands.insert(mid, vec![(0.0, 1.0), (4.0, STOCK[2])]);
        }
        let expected = if split { VerificationSweep::Full } else { VerificationSweep::DepthOnly };
        assert_eq!(verification_sweep(&program, Some(&start)), expected);
        for tip in [Tip::Flat, Tip::Ball, Tip::Cone] {
            program.tools[0].tip = tip;
            program.tools[0].tip_angle = Some(90.0);
            let mut actual = verify_on_from(&program, STOCK, 0.5, Some(&target), 50, &bench(), true, Some(&start));
            let mut reference = verify_with_sweep(
                Level::fallback(), &program, STOCK, 0.5, Some(&target), 50, &bench(), true, Some(&start), &[], VerificationSweep::Reference,
            );
            assert!(!reference.findings.is_empty());
            actual.ms = 0.0;
            reference.ms = 0.0;
            assert_eq!(actual, reference, "tip {tip:?}, split {split}");
        }
    }
    // A later declaration must disable the optimization from the very first move.
    program.ops.extend(one_op(1.0, 2.0));
    program.ops[1].tab_height = Some(1.0);
    assert_eq!(verification_sweep(&program, None), VerificationSweep::Full);
}

#[test]
fn engaged_feed_extrema_ignore_air_and_vertical_entry() {
    let mut program = Program {
        moves: vec![
            move_of(0, [-10.0, 0.0, 3.0], [-10.0, 0.0, -1.0], false, 3.175),
            move_of(1, [-10.0, 0.0, -1.0], [0.0, 0.0, -1.0], false, 3.175),
            move_of(2, [0.0, 0.0, -1.0], [10.0, 0.0, -1.0], false, 3.175),
            move_of(3, [10.0, 0.0, 2.0], [-10.0, 0.0, 2.0], false, 3.175),
        ],
        ops: one_op(1.0, 1.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    program.ops[0].rpm = 12000.0;
    program.ops[0].feed = 800.0;
    let mut b = bench();
    b.max_feed_xy = Some(1800.0);
    b.material = "cpvc".into();
    for (m, f) in program.moves.iter_mut().zip([1.0, 40.0, 2200.0, 9000.0]) {
        m.feed = Some(f);
    }
    let report = verify_on(&program, STOCK, 0.2, None, 64, &b);
    assert!(
        report
            .findings
            .iter()
            .any(|f| f.kind == "feed_ceiling" && f.why.contains("2200")),
        "{report:?}"
    );
    assert!(
        report
            .findings
            .iter()
            .any(|f| f.kind == "chipload" && f.why.contains("40 mm/min")),
        "{report:?}"
    );
    assert!(report.findings.iter().any(|f| f.kind == "chipload_under"));

    program.moves.retain(|m| m.index == 0 || m.index == 3);
    program.ops[0].feed = 9000.0;
    let air = verify_on(&program, STOCK, 0.2, None, 64, &b);
    assert!(!air.findings.iter().any(|f| matches!(f.kind, "feed_ceiling" | "chipload" | "chipload_under")));
}

#[test]
fn thin_finish_checks_the_rim_but_not_empty_carried_columns() {
    let mut b = bench();
    b.material = "cpvc".into();
    b.power_w = Some(1.0);
    let mut program = Program {
        moves: vec![
            move_of(0, [-9., 0., -2.], [0., 0., -2.], false, 3.175),
            move_of(1, [0., 0., -2.], [9., 0., -2.], false, 3.175),
        ],
        ops: one_op(2.0, 2.0),
        tools: vec![tool(Some(17.0))],
        spindle: None,
    };
    program.moves[0].feed = Some(30.0);
    program.moves[1].feed = Some(4000.0);
    // Only 0.175 mm of a 0.5 mm cell is touched. Its centre lies
    // outside the old gouge radius, at y = 3.25 mm.
    for split in [false, true] {
        for solid in [false, true] {
            let mut field = Field::at_cell(STOCK, 0.5);
            field.depth.fill(3.0);
            let mut ends = vec![STOCK[2]; field.depth.len()];
            let j = field.ny / 2 + 6;
            for i in 0..field.nx {
                let at = j * field.nx + i;
                field.depth[at] = 0.0;
                if !solid {
                    ends[at] = 0.0;
                }
            }
            if split {
                ends[0] = 4.0;
                field.split_bands.insert(0, vec![(3., 4.), (6., STOCK[2])]);
            }
            let field = field.with_ends(ends);
            let expected = if split { VerificationSweep::Full } else { VerificationSweep::DepthOnly };
            assert_eq!(verification_sweep(&program, Some(&field)), expected);
            let report = verify_on_from(&program, STOCK, 0.5, None, 64, &b, false, Some(&field));
            for kind in ["feed_ceiling", "power", "chipload_under", "chipload"] {
                assert_eq!(report.findings.iter().any(|f| f.kind == kind), solid, "{kind}, split={split}: {report:?}");
            }
        }
    }
}

#[test]
fn level_wall_at_plunge_rate_is_still_a_cut() {
    let mut b = bench();
    b.material = "cpvc".into();
    let mut program = Program {
        moves: vec![
            move_of(0, [-9., 0., 0.], [-8., 0., -1.], false, 3.175),
            move_of(1, [-8., 0., -1.], [0., 0., -1.], false, 3.175),
            move_of(2, [0., 0., -1.], [9., 0., -1.], false, 3.175),
        ],
        ops: one_op(1., 1.),
        tools: vec![tool(Some(17.))],
        spindle: None,
    };
    program.ops[0].plunge = 30.;
    for (m, f) in program.moves.iter_mut().zip([30., 30., 1800.]) {
        m.feed = Some(f);
    }
    let report = verify_on(&program, STOCK, 0.25, None, 64, &b);
    assert!(report.findings.iter().any(|f| f.kind == "chipload_under"));
}

#[test]
fn grazing_fixture_on_arc_bulge_is_a_failure() {
    use crate::cmd::cam_keepout::{KeepOut, Part, Role, Shape};
    let mut b = bench();
    b.fixtures.push(KeepOut {
        name: "jaw".into(),
        shape: Shape::Box { min: [-0.01, 13.16, 0.], max: [0.01, 13.18, 2.] },
        role: Role::Fixture, plate_hole: String::new(), margin: 0.0,
    });
    let y = 99.0_f64.sqrt();
    let mut program = Program {
        moves: vec![move_of(0, [-1., y, 1.], [1., y, 1.], false, 3.175)],
        ops: one_op(1., 1.), tools: vec![tool(Some(17.))], spindle: None,
    };
    let check = |p: &Program| verify_on(p, STOCK, 0.2, None, 64, &b).findings.iter()
        .any(|f| f.kind == "fixture" && f.part == Some(Part::Flute));
    assert!(!check(&program));
    let m = &mut program.moves[0];
    m.arc_pad = arc_padding(m.from, m.to, [0., 0.]);
    assert!(check(&program));
}

#[test]
fn cam_wave3_partial_cells_before_tabs_change_the_tab_rectangle_even_at_equal_depth() {
    let mut ops = one_op(1.0, 2.0);
    ops.extend(one_op(1.0, 2.0));
    ops[1].tab_height = Some(1.0);
    let program = Program { moves: Vec::new(), ops, tools: vec![tool(Some(17.0))], spindle: None };
    let mut full = Field::at_cell(STOCK, 0.5);
    let mut mixed = full.clone();
    assert_eq!(verification_sweep(&program, Some(&full)), VerificationSweep::Full);

    // The rougher has already cut this pad to the tab top. A retrace
    // changes no depths, but would establish missing rim coverage.
    let pad = [0.0, 0.0, -5.0];
    let radius = 3.175;
    assert!(full.sweep_reference(pad, pad, radius, crate::cmd::cam_field::Tip::Flat).is_some());
    mixed.sweep_at_level::<true>(fearless_simd::Level::new(), pad, pad, radius, crate::cmd::cam_field::Tip::Flat, 0.0, 1.0);
    assert_eq!(full.depth, mixed.depth);
    assert!(!full.non_disc_intervals.is_empty());
    assert!(mixed.non_disc_intervals.is_empty());

    // The contour reaches its floor away from the pad, then retraces it.
    let floor = [-12.0, 0.0, -6.0];
    let tabs_after = |field: &mut Field| {
        let cut = field.sweep(floor, floor, radius, crate::cmd::cam_field::Tip::Flat).unwrap();
        let rect = field.sweep(pad, pad, radius, crate::cmd::cam_field::Tip::Flat).map_or(cut, |r| cut.union(r));
        let mut tabs = HashMap::new();
        plant_tabs(&mut tabs, &program, 1, Some(rect), floor[2], field);
        tabs
    };
    let actual = tabs_after(&mut full);
    let spurious = tabs_after(&mut mixed);
    assert_eq!(full.depth, mixed.depth);
    assert!(actual.is_empty());
    assert!(!spurious.is_empty());
}

#[test]
fn cam_wave3_acute_cone_endpoint_stops_at_actual_reach() {
    let cot = 30.0_f64.to_radians().tan().recip();
    let cone = Profile::Cone { tip_r: 0.1, cot, radius: 1.0 };
    let depth = 1.2;
    let reach = 0.1 + depth / cot;
    assert!(reach < 1.0);
    assert!((cone.removed(reach - 0.05, depth) - 0.05 * cot).abs() < 1e-12);
    assert_eq!(cone.removed(reach + 0.01, depth), 0.0);
}

#[test]
fn wave5_straight_shank_bears_on_the_accumulated_wall() {
    let stock = [40., 40., 29.8];
    let mut field = Field::at_cell(stock, 0.2);
    field.depth.fill(0.5);
    let radius = 3.175 / 2.;
    let mut p = Program {
        moves: (1..=30)
            .map(|i| {
                let z = -(0.5 + f64::from(i)).min(29.8);
                move_of(i as usize, [-8., 0., z], [8., 0., z], false, radius)
            })
            .collect(),
        ops: one_op(1., 1.),
        tools: vec![ToolDims { radius, shank_radius: radius, ..tool(Some(12.)) }],
        spindle: None,
    };
    let mut b = bench();
    b.table_z = Some(-stock[2]);
    let over = |program: &Program| {
        verify_on_from(program, stock, 0.2, None, 64, &b, false, Some(&field)).findings.into_iter().find(|f| f.kind == "exceeds_flute")
    };
    assert!((over(&p).unwrap().into - 17.3).abs() < 1e-6);
    p.tools[0].shank_radius -= 0.5;
    assert!(over(&p).is_none());
    p.tools[0].shank_radius += 0.5;
    p.ops[0].kind = "drill".into();
    assert!(over(&p).is_none());
}

#[test]
fn wave5_clamp_advisories_collect_moves_per_operation() {
    let mut p = Program {
        moves: (0..4).map(|i| move_of(i, [20., 0., -2.], [30., 0., -2.], false, 3.175)).collect(),
        ops: one_op(1., 1.),
        tools: vec![tool(Some(17.))],
        spindle: None,
    };
    p.ops.push(p.ops[0].clone());
    p.moves[3].op = 1;
    let report = verify_on(&p, STOCK, 0.2, None, 64, &bench());
    let hits: Vec<_> = report.findings.iter().filter(|f| f.kind == "clamp").collect();
    assert_eq!(hits.len(), 2);
    assert!(hits.iter().any(|f| f.why.contains("3 affected moves, first 0, last 2")));
}

#[test]
fn wave5_air_approach_does_not_hide_the_engaged_ramp_feed() {
    let mut b = bench();
    b.material = "cpvc".into();
    let mut p = Program {
        moves: vec![move_of(0, [0., 0., 5.], [0., 0., 0.], false, 3.175), move_of(1, [0., 0., 0.], [8., 0., -1.], false, 3.175)],
        ops: one_op(1., 1.),
        tools: vec![tool(Some(17.))],
        spindle: None,
    };
    p.moves[0].feed = Some(250.);
    p.moves[1].feed = Some(2000.);
    let check = |program: &Program| verify_on(program, STOCK, 0.2, None, 64, &b).findings.into_iter().find(|f| f.kind == "plunge_under");
    assert!(check(&p).is_none());
    p.moves[1].feed = Some(175.);
    let hit = check(&p).unwrap();
    assert!(hit.why.contains("ramps in at 175"));
    assert_eq!(hit.mover, 1);
}

#[test]
fn wave5_later_lobe_plunge_is_checked_after_a_healthy_ramp() {
    let mut b = bench();
    b.material = "cpvc".into();
    let mut p = Program {
        moves: vec![
            move_of(0, [-15., 0., 0.], [-8., 0., -1.], false, 3.175),
            move_of(1, [-8., 0., -1.], [-8., 0., 5.], true, 3.175),
            move_of(2, [-8., 0., 5.], [10., 0., 5.], true, 3.175),
            move_of(3, [10., 0., 5.], [10., 0., 0.], false, 3.175),
            move_of(4, [10., 0., 0.], [10., 0., -1.], false, 3.175),
            move_of(5, [10., 0., -1.], [10., 0., -2.], false, 3.175),
        ],
        ops: one_op(1., 1.),
        tools: vec![tool(Some(17.))],
        spindle: None,
    };
    p.moves[0].feed = Some(2000.);
    p.moves[3].feed = Some(50.); // Air to the stock top.
    p.moves[4].feed = Some(2000.);
    p.moves[5].feed = Some(175.);
    p.moves[5].line = 42;
    let report = verify_on(&p, STOCK, 0.2, None, 64, &b);
    let hits: Vec<_> = report.findings.iter().filter(|f| f.kind == "plunge_under").collect();
    assert_eq!(hits.len(), 1);
    assert_eq!((hits[0].mover, hits[0].line, hits[0].at), (5, 42, [10., 0., -2.]));
    assert!(hits[0].why.contains("plunges straight down at 175"));
}

#[test]
fn wave5_preferred_chip_is_distinct_from_the_rubbing_threshold() {
    let mut b = bench();
    b.material = "cpvc".into();
    let mut p = Program {
        moves: vec![move_of(0, [-8., 0., -1.], [8., 0., -1.], false, 3.175)],
        ops: one_op(1., 1.),
        tools: vec![tool(Some(17.))],
        spindle: None,
    };
    let (chip, _) = material_chipload("cpvc", 6.35).unwrap();
    for share in [0.6, 0.2] {
        p.moves[0].feed = Some(chip * p.ops[0].rpm * 2. * share);
        let report = verify_on(&p, STOCK, 0.2, None, 64, &b);
        let why = &report.findings.iter().find(|f| f.kind == "chipload_under").unwrap().why;
        assert!(why.contains("80%") && why.contains("30%"));
        assert_eq!(why.contains("In the rubbing/melting hazard band"), share < 0.3);
    }
}

#[test]
fn wave8_full_tab_program_matches_scalar_and_four_corner_reference() {
    let (target, _) = Target::build(&slab(-12.0, -12.0, 12.0, 12.0, -6.0), STOCK, 0.37).unwrap();
    for j in 0..target.ny {
        for i in 0..target.nx {
            let x = -target.width / 2.0 + (i as f64 + 0.5) * target.cw;
            let y = -target.height / 2.0 + (j as f64 + 0.5) * target.ch;
            let border = i == 0 || j == 0 || i + 1 == target.nx || j + 1 == target.ny;
            let edge = border || (j - 1..=j + 1).any(|row| (i - 1..=i + 1).any(|col| !target.top[row * target.nx + col].is_finite()));
            assert_eq!(target.edge_here(x, y), edge);
        }
    }
    let mut ops = one_op(1.0, 2.0);
    ops[0].id = "contour-1".into();
    ops[0].kind = "contour".into();
    ops[0].tab_height = Some(1.0);
    ops.extend(one_op(1.0, 2.0));
    let mut program = Program {
        moves: vec![
            move_of(0, [-10., 0., -6.], [-6., 0., -6.], false, 3.175),
            move_of(1, [-1., 0., -5.], [1., 0., -5.], false, 3.175),
            move_of(2, [-10., 0., -5.5], [10., 0., -5.5], false, 3.175),
            move_of(3, [10., 0., -5.5], [10., 0., 1.], true, 3.175),
        ],
        ops, tools: vec![tool(Some(17.0))], spindle: None,
    };
    program.moves[2].op = 1;
    program.moves[3].op = 1;
    program.moves[2].arc_pad = 0.03;
    assert_eq!(verification_sweep(&program, None), VerificationSweep::Full);
    let run = |level, sweep| {
        let mut report = verify_with_sweep(level, &program, STOCK, 0.37, Some(&target), 64, &Bench::default(), true, None, &[], sweep);
        report.ms = 0.0;
        report
    };
    let native = run(Level::new(), VerificationSweep::Full);
    assert!(native.findings.iter().any(|f| f.why.contains("holding tab")));
    assert_eq!(native, run(Level::fallback(), VerificationSweep::Full));
    assert_eq!(native, run(Level::fallback(), VerificationSweep::Reference));
}

#[test]
fn wave8_uncut_thresholds_and_carried_tail_match_scalar() {
    let mut field = Field::at_cell([6.7, 0.3, 8.0], 0.1);
    let mut ends = vec![8.0; field.depth.len()];
    let mut need = vec![0.0; field.depth.len()];
    for i in 0..need.len() {
        field.depth[i] = if i % 3 == 0 { 0.0 } else { 0.25 };
        ends[i] = if i % 5 == 0 { field.depth[i] } else { 8.0 };
        need[i] = [MISSED_TOL_MM, MISSED_TOL_MM.next_up(), 0.30, 0.31][i % 4];
    }
    let compare = |f: &Field| {
        let run = |level| dispatch!(level, simd => uncut_masks(simd, &need, f));
        assert_eq!(run(Level::new()), run(Level::fallback()));
    };
    compare(&field);
    compare(&field.with_ends(ends));
}

#[test]
fn wave8_pre_cut_projection_and_engagement_match_in_lane_order() {
    use crate::cmd::cam_field::Bull;
    let mut field = Field::at_cell([6.7, 1.1, 4.0], 0.1);
    let ends = (0..field.depth.len()).map(|i| if i % 3 == 0 { 0.0 } else { 4.0 }).collect();
    field = field.with_ends(ends);
    for tip in [
        FieldTip::Flat,
        FieldTip::Ball(Ball::new(1.25).unwrap()),
        FieldTip::Bull(Bull::new(1.25, 0.4).unwrap()),
        FieldTip::Cone(Cone::new(0.15, 0.6, 1.25).unwrap()),
    ] {
        for (from, to) in [
            ([-2.7, -0.4, 0.1], [2.8, 0.7, -1.1]),
            ([1.2, 0.3, 0.1], [1.2, 0.3, -1.0]),
            ([0.2, -0.1, -1.0], [0.20000001, -0.1, 0.1]),
        ] {
            let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
            let len2 = dx * dx + dy * dy;
            let segment = Segment { from, to, dx, dy, len2, vertical: len2 <= 1e-12 };
            let run = |level| {
                let mut hits = Vec::new();
                let flags = dispatch!(level, simd => pre_cut_scan(
                    simd, &field, &segment, 2..field.nx, 0..field.ny, 1.5, 1.25, 0.05, tip, false, true, None,
                    |at, cy, p, h, _| hits.push((at, [p.cx, cy, p.px, p.py, p.z, p.off2, h].map(f64::to_bits)))
                ));
                (flags.cuts, flags.engaged, flags.entering, hits)
            };
            assert_eq!(run(Level::new()), run(Level::fallback()));
        }
    }
}

#[test]
fn wave8b_clean_chunks_skip_visits_and_preserve_clearance_ties() {
    use crate::cmd::cam_field::Bull;
    let size = [4.0, 1.0, 6.0];
    let field = Field::at_cell(size, 0.25);
    let (target, _) = Target::build(&plate(-2.0, -0.5, 2.0, 0.5, -4.0, -5.0), size, 0.25).unwrap();
    let asm = ToolAssembly::plain(1.25, 1.8, Some(3.0), Some(5.0), 2.0);
    let segment = Segment {
        from: [-2.0, 0.0, -2.0], to: [2.0, 0.0, -2.0], dx: 4.0, dy: 0.0, len2: 16.0, vertical: false,
    };
    for tip in [
        FieldTip::Flat,
        FieldTip::Ball(Ball::new(1.25).unwrap()),
        FieldTip::Bull(Bull::new(1.25, 0.375).unwrap()),
        FieldTip::Cone(Cone::new(0.25, 0.6, 1.25).unwrap()),
    ] {
        for exceptions in [false, true] {
            let mut intended = vec![f64::NEG_INFINITY; field.depth.len()];
            let mut tabs = HashMap::new();
            if exceptions {
                intended[22] = -0.25;
                tabs.insert(7, -0.5);
            }
            let run = |level| {
                let mut seen = None;
                let checks = ScanChecks {
                    target: Some(&target), intended: Some(&intended), aligned: true,
                    tabs: &tabs, climbs: false, retracting: false, cover2: 1.125_f64.powi(2),
                    wall_flute: None, assembly: Some((&asm, &mut seen)),
                };
                let mut visits = Vec::new();
                let flags = dispatch!(level, simd => pre_cut_scan(
                    simd, &field, &segment, 0..field.nx, 0..field.ny, 1.5, 1.25, 0.125, tip, false, true, Some(checks),
                    |at, _, _, z, hit| {
                        assert!(hit.is_none());
                        visits.push((at, z.to_bits()));
                    }
                ));
                (seen.unwrap(), (flags.cuts, flags.engaged, flags.entering), visits)
            };
            let (scalar, flags, all) = run(Level::fallback());
            let (native, actual, visits) = run(Level::new());
            assert_eq!(native, scalar);
            assert_eq!(actual, flags);
            assert_eq!(native.shank.unwrap().at, [-1.875, 0.0, -2.0]);
            assert_eq!(all.len(), field.depth.len());
            if !Level::new().is_fallback() {
                let expected = if exceptions { vec![all[7], all[22]] } else { Vec::new() };
                assert_eq!(visits, expected);
            }
        }
    }
}

#[test]
fn wave8b_shaped_reports_preserve_gouges_through_counts_and_assembly_hits() {
    let mut cutter = tool(Some(1.0));
    cutter.overall_length = Some(2.0);
    cutter.shank_radius = 4.0;
    cutter.holder_radius = 5.0;
    cutter.tip_angle = Some(90.0);
    cutter.tip_diameter = Some(0.5);
    let mut program = Program {
        moves: vec![
            move_of(0, [-7.1, 0.3, 0.5], [7.3, -0.7, -4.25], false, 3.175),
            move_of(1, [7.3, -0.7, -4.25], [-7.1, 0.3, -4.25], false, 3.175),
            move_of(2, [-7.1, 0.3, -4.25], [8.0, 3.0, -3.0], true, 3.175),
        ],
        ops: one_op(1.0, 1.0), tools: vec![cutter], spindle: None,
    };
    for cell in [0.25, 0.37] {
        let (target, _) = Target::build(&plate(-10., -8., 10., 8., -1., -3.), STOCK, cell).unwrap();
        for tip in [Tip::Ball, Tip::Cone] {
            program.tools[0].tip = tip;
            let run = |level, mode| {
                let mut report = verify_with_sweep(level, &program, STOCK, 0.25, Some(&target), 64, &bench(), false, None, &[], mode);
                report.ms = 0.0;
                report
            };
            let native = run(Level::new(), VerificationSweep::DepthOnly);
            assert!(!native.findings.is_empty());
            assert_eq!(native, run(Level::fallback(), VerificationSweep::DepthOnly));
            assert_eq!(native, run(Level::fallback(), VerificationSweep::Reference));
        }
    }
}

#[test]
fn wave9_below_machine_minimum_is_a_failure() {
    let p = program_with(three_passes(-2., 0), op_at(900., 100., 30.), vec![spindle_on(0, 900.)]);
    let report = verify_on(&p, STOCK, 0.2, None, 24, &bench());
    assert!(findings_of(&report, "spindle_speed").iter().any(|f| f.severity == "failure" && f.why.contains("spindle.min_rpm")));
}

#[test]
fn wave9_thermal_rubbing_uses_active_speed_and_aggregates() {
    let mut b = bench();
    b.material = "cpvc".into();
    let mut moves = vec![
        move_of(0, [-10., 0., -7.], [0., 0., -7.], false, 3.175),
        move_of(1, [0., 0., -7.], [10., 0., -7.], false, 3.175),
    ];
    for m in &mut moves { m.feed = Some(400.); }
    let mut p = program_with(moves, op_at(3000., 400., 100.), vec![spindle_on(0, 12000.)]);
    let report = verify_on(&p, STOCK, 0.2, None, 64, &b);
    let hits = findings_of(&report, "thermal_rubbing");
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].severity, "warning");
    assert!(hits[0].why.contains("0.01667 mm/tooth"));
    p.spindle = Some(vec![spindle_on(0, 3000.)]);
    assert!(findings_of(&verify_on(&p, STOCK, 0.2, None, 64, &b), "thermal_rubbing").is_empty());
}

#[test]
fn wave9_single_flute_without_library_still_warns_on_thermal_rubbing() {
    let mut b = bench();
    b.material = "cpvc".into();
    let mut m = move_of(0, [-5., 0., -7.], [5., 0., -7.], false, 3.175);
    m.feed = Some(120.);
    let mut p = program_with(vec![m], op_at(12000., 120., 100.), vec![spindle_on(0, 12000.)]);
    p.tools[0].flutes = None; // Legacy encoding of a non-library single flute.
    let report = verify_on(&p, STOCK, 0.2, None, 64, &b);
    let hits = findings_of(&report, "thermal_rubbing");
    assert_eq!(hits.len(), 1);
    assert!(hits[0].why.contains("0.01000 mm/tooth"));
    for kind in ["chipload", "chipload_under", "plunge_under"] {
        assert!(findings_of(&report, kind).is_empty());
    }
}

#[test]
fn wave9_thermal_duration_matches_posted_feed_at_one_second() {
    let mut b = bench();
    b.material = "cpvc".into();
    let check = |feed| {
        let mut m = move_of(0, [-1., 0., -7.], [1., 0., -7.], false, 3.175);
        m.feed = Some(feed);
        let p = program_with(vec![m], op_at(12000., feed, 100.), vec![spindle_on(0, 12000.)]);
        let report = verify_on(&p, STOCK, 0.2, None, 64, &b);
        findings_of(&report, "thermal_rubbing").len()
    };
    let text = format!("G0 X-1 Y0 Z-7\nG1 X1 F{}", cam_post::emit::feed(120.0004));
    let rb = crate::cmd::cam_readback::read(&text);
    let posted = rb.moves.last().unwrap().feed.unwrap();
    assert_eq!(posted, 120.);
    assert_eq!(check(posted), 1);
    assert_eq!(check(120.0004), check(posted));
    assert_eq!(check(120.0006), 0);
}

#[test]
fn wave9_one_second_thermal_threshold_is_independent_of_segmentation() {
    let mut b = bench();
    b.material = "cpvc".into();
    let warnings = |count: u32, step: f64| {
        let moves = (0..count).enumerate().map(|(i, k)| {
            let x = f64::from(k) * step;
            let mut m = move_of(i, [x, 0., -7.], [x + step, 0., -7.], false, 3.175);
            m.feed = Some(360.);
            m
        }).collect();
        let p = program_with(moves, op_at(12000., 360., 100.), vec![spindle_on(0, 12000.)]);
        let report = verify_on(&p, STOCK, 0.2, None, 64, &b);
        findings_of(&report, "thermal_rubbing").len()
    };
    assert_eq!(warnings(6, 1.), 1);
    assert_eq!(warnings(3, 2.), 1);
    assert_eq!(warnings(5, 1.), 0);
}

mod wave10_tests {
    use super::*;
    use crate::cmd::cam_stock::StockModel;
    use crate::schema::cam::CamFlexTool;

    fn mount(length: Option<f64>) -> crate::cmd::cam_hold::ResolvedToolFlex {
        let input = CamFlexTool { tool: 1, stickout_mm: length, substrate: None, core_ratio: None, holder_compliance_um_per_n: None };
        crate::cmd::cam_hold::ResolvedToolFlex::resolve(&input, None, None, 10., Some(38.)).unwrap()
    }

    #[test]
    fn wave15_calibrated_threshold() {
        let p = slot(1);
        let check = |length, fail_um| {
            let tools = [mount(length)];
            let cfg = FlexSetup { fail_um, walls: &[], setup: 0, tools: &tools, stock: None, cantilever: false, modulus: None };
            verify_flex(&p, STOCK, 0.1, None, 50, &bench(), false, None, &[], cfg)
        };
        let peak = check(None, None).flex[0].total_um;
        assert!(peak > 0. && peak < 30.);
        for (length, threshold, fail) in [(None, peak / 2., false), (Some(13.), peak, false), (Some(13.), peak / 2., true)] {
            let r = check(length, Some(threshold));
            assert_eq!(r.findings.iter().any(|f| f.kind == "flex" && f.severity == "failure"), fail);
        }
    }

    fn slot(n: usize) -> Program {
        let mut cutter = tool(Some(10.));
        cutter.radius = 1.;
        cutter.shank_radius = 1.5875;
        cutter.overall_length = Some(38.);
        cutter.flutes = None;
        let mut ops = one_op(0.8, 2.);
        ops[0].kind = "bore".into();
        ops[0].rpm = 10000.;
        ops[0].feed = 600.;
        let at = |i: usize| [-10. + 20. * i as f64 / n as f64, 0., -0.8];
        let moves = (0..n).map(|i| move_of(i, at(i), at(i + 1), false, 1.)).collect();
        Program { tools: vec![cutter], ops, moves, spindle: None }
    }

    fn run(p: &Program, length: f64, setup: u8, free: bool, target: Option<&Target>) -> Report {
        run_with_walls(p, length, setup, free, target, &vec![Some(false); p.moves.len()])
    }

    fn run_with_walls(p: &Program, length: f64, setup: u8, free: bool, target: Option<&Target>, walls: &[Option<bool>]) -> Report {
        let stock = StockModel::blank(STOCK);
        let tools = [mount(Some(length))];
        verify_flex(
            p,
            STOCK,
            0.1,
            target,
            50,
            &bench(),
            false,
            None,
            &[],
            FlexSetup { fail_um: None, walls, setup, tools: &tools, stock: Some(&stock), cantilever: free, modulus: Some(3500.) },
        )
    }

    #[test]
    fn wave14_waste_peel_retains_scalar_load_without_a_wall_peak() {
        let mut p = slot(2);
        p.ops[0].kind = "contour".into();
        p.moves[1].to[1] = 3.;
        let all = run(&p, 13., 0, true, None);
        let filtered = run_with_walls(&p, 13., 0, true, None, &[Some(false), None]);
        assert!(all.flex[0].radial_wall_error_um.unwrap().abs() > 0.);
        assert_eq!(all.flex[0].total_um, filtered.flex[0].total_um);
        assert_eq!(filtered.flex[0].radial_wall_error_um, Some(0.));
        assert_eq!(filtered.flex[0].directional.as_ref().unwrap().r#move, 0);
        let waste = run_with_walls(&p, 13., 0, true, None, &[None, None]);
        assert_eq!(all.flex[0].total_um, waste.flex[0].total_um);
        assert!(waste.flex[0].directional.is_none());
    }

    #[test]
    fn wave14_signed_wall_sensitivity_retains_scalar_and_skips_tailstock() {
        let mut p = slot(4);
        p.ops[0].kind = "contour".into();
        for m in &mut p.moves {
            m.from[1] = 0.3 * m.from[0];
            m.to[1] = 0.3 * m.to[0];
        }
        let r = run(&p, 13., 0, true, None);
        let peak = &r.flex[0];
        let axis = peak.directional.as_ref().unwrap();
        assert!(peak.radial_wall_error_um.unwrap() < 0.);
        assert!(axis.stiffness_n_mm[1] >= axis.stiffness_n_mm[0]);
        assert!(axis.outward_um > 0.);
        assert!((peak.total_um - peak.tool_um - peak.part_um.unwrap()).abs() < 1e-9);
        assert!(run(&p, 13., 0, false, None).flex[0].directional.is_none());
    }

    #[test]
    fn wave10_uphill_finishing_load() {
        let mut p = slot(1);
        p.ops[0].kind = "parallel".into();
        p.moves[0].to[2] = -0.1;
        let report = run(&p, 13., 0, false, None);
        assert!(report.flex[0].force_n > 0.);
        p.moves[0].to = [-10., 0., 1.];
        assert!(run(&p, 13., 0, false, None).flex.is_empty());
    }

    #[test]
    fn wave10_split_band_axial_sum() {
        let mut p = slot(1);
        p.moves[0].from[2] = -10.;
        p.moves[0].to[2] = -10.;
        let mut split = Field::at_cell(STOCK, 0.5);
        split.end = Some(vec![4.; split.depth.len()]);
        for cell in 0..split.depth.len() {
            split.split_bands.insert(cell, vec![(0., 4.), (9., 10.)]);
        }
        let physical = StockModel::from_field(split.clone());
        // Both a split verifier and a conservative solid envelope must account
        // for all five mm of flute contact without charging the void.
        for (start, stock) in [(Some(&split), None), (Some(&split), Some(&physical)), (None, Some(&physical))] {
            let cfg = FlexSetup { fail_um: None, walls: &[], setup: 0, tools: &[mount(None)], stock, cantilever: stock.is_some(), modulus: Some(3500.) };
            let r = verify_flex(&p, STOCK, 0.5, None, 50, &bench(), false, start, &[], cfg);
            let peak = &r.flex[0];
            assert_eq!(peak.ap_mm, 5.);
            assert_eq!(peak.ae_mm, 2.);
            let expected = crate::cmd::cam_hold::milling_load(power_for(&bench().material).unwrap().kc, 5., 2., 600., 2., 10000.).unwrap();
            assert!((peak.force_n - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn wave10_tailstock_clips_conservative_stock() {
        let mut field = Field::at_cell(STOCK, 0.5);
        field.depth.fill(0.6);
        let stock = StockModel::from_field(field);
        let p = slot(1);
        for (cantilever, modulus) in [(false, Some(3500.)), (true, None)] {
            let cfg = FlexSetup { fail_um: None, walls: &[], setup: 0, tools: &[mount(None)], stock: Some(&stock), cantilever, modulus };
            let r = verify_flex(&p, STOCK, 0.1, None, 50, &bench(), false, None, &[], cfg);
            let peak = &r.flex[0];
            assert!((peak.ap_mm - 0.2).abs() < 1e-9);
            assert_eq!(peak.part_um, (!cantilever).then_some(0.));
            assert!(peak.tool_um > 0.);
        }
    }

    #[test]
    fn wave10_tailstock_retains_tool_compliance() {
        let p = slot(1);
        let free = run(&p, 13., 0, true, None);
        let supported = run(&p, 13., 0, false, None);
        assert!(free.flex[0].part_um.unwrap() > 0.);
        assert_eq!(supported.flex[0].part_um, Some(0.));
        assert_eq!(free.flex[0].tool_um, supported.flex[0].tool_um);
    }

    #[test]
    fn wave10_spring_pass_no_load() {
        let mut p = slot(1);
        p.ops.push(p.ops[0].clone());
        p.ops[1].id = "spring".into();
        let mut back = move_of(1, p.moves[0].to, p.moves[0].from, false, 1.);
        back.op = 1;
        p.moves.push(back);
        let r = run(&p, 25., 0, false, None);
        assert_eq!(r.flex.len(), 1);
        assert_eq!(r.flex[0].op, "pocket-1");
    }

    #[test]
    fn wave10_non_library_single_flute() {
        let r = run(&slot(1), 13., 0, false, None);
        assert!((r.flex[0].feed_per_tooth_mm - 0.06).abs() < 1e-10);
    }

    #[test]
    fn wave10_tiny_chords() {
        let circle = |n| {
            let mut program = slot(n);
            let at = |i| {
                let angle = std::f64::consts::TAU * i as f64 / n as f64;
                [5. * angle.cos(), 5. * angle.sin(), -0.8]
            };
            for (i, m) in program.moves.iter_mut().enumerate() {
                m.from = at(i);
                m.to = at(i + 1);
            }
            run(&program, 13., 0, false, None)
        };
        let coarse = circle(64);
        let fine = circle(2048);
        assert!((coarse.flex[0].force_n - fine.flex[0].force_n).abs() < 1e-9);
    }

    #[test]
    fn wave10_multiple_indices() {
        let mut first = run(&slot(2), 13., 0, true, None);
        let mut p = slot(1);
        p.ops[0].id = "side-b".into();
        let mut next = run(&p, 13., 1, true, None);
        first.append_flex(&mut next, 2, |i| i + 1);
        assert_eq!(first.flex[1].op_index, 1);
        assert_eq!(first.flex[1].setup, 1);
        assert_eq!(first.flex[1].op, "side-b");
        assert_eq!(first.flex[1].r#move, 2);
    }

    #[test]
    fn wave10_aluminum_bore_stickout() {
        let p = slot(1);
        let short = run(&p, 13., 0, false, None);
        let long = run(&p, 25., 0, false, None);
        assert!(short.flex[0].total_um < 30. && long.flex[0].total_um > 30.);
        assert!(!short.findings.iter().any(|f| f.kind == "flex"));
        assert_eq!(long.findings.iter().filter(|f| f.kind == "flex" && f.severity == "warning").count(), 1);
        assert_eq!(short.failures, long.failures);
    }

    #[test]
    fn wave10_identical_safety_findings() {
        let p = slot(1);
        let (map, _) = Target::build(&slab(-12., -12., 12., 12., -0.2), STOCK, 0.1).unwrap();
        let mut b = bench();
        b.keepouts.push(crate::cmd::cam_keepout::KeepOut {
            name: "clamp".to_string(),
            shape: crate::cmd::cam_keepout::Shape::Box { min: [-2., -2., -1.], max: [2., 2., 6.] },
            role: crate::cmd::cam_keepout::Role::KeepOut,
            plate_hole: String::new(),
            margin: 1.,
        });
        let before = verify_on_with(&p, STOCK, 0.1, Some(&map), 50, &b, false);
        let cfg = FlexSetup { fail_um: None, walls: &[], setup: 0, tools: &[mount(None)], stock: None, cantilever: false, modulus: None };
        let after = verify_flex(&p, STOCK, 0.1, Some(&map), 50, &b, false, None, &[], cfg);
        assert!(before.obstacle_moves > 0);
        let counts = |r: &Report| (r.gouge_cells, r.clearance_cells, r.obstacle_moves, r.failures);
        assert!(before.gouge_cells > 0);
        assert_eq!(counts(&before), counts(&after));
    }
}

#[test]
fn wave18_swept_ball_needs_depth_at_the_flank() {
    use super::ball_reaches;
    let a = [0., 0., -2.];
    let b = [10., 0., -2.];
    assert!(!ball_reaches(a, b, 1., [5., 0.4, -1.95]));
    assert!(ball_reaches(a, b, 1., [5., 0.3, -1.95]));
    assert!(!ball_reaches(a, [10., 0., -5.], 1., [1., 0., -4.]));
    assert!(ball_reaches(a, [0., 0., -5.], 1., [0., 0.9, -4.]));
}

#[test]
fn wave18_limit_does_not_hide_warnings_or_failures() {
    let (target, _) = Target::build(&plate_with_grooves(&[(-9., -7.8, 2.8), (2., 10., 1.)]), STOCK, 0.2).unwrap();
    let program = Program { moves: Vec::new(), ops: one_op(1., 2.), tools: vec![tool(Some(25.))], spindle: None };
    let full = verify(&program, STOCK, 0.2, Some(&target), 100);
    assert!(full.warnings > 0 && full.failures > 0);
    for limit in [0, 1] {
        let short = verify(&program, STOCK, 0.2, Some(&target), limit);
        assert_eq!((short.failures, short.warnings, short.missed_places), (full.failures, full.warnings, 2));
        assert_eq!(short.more + short.findings.len(), full.findings.len());
    }
}

#[test]
fn wave18_ball_does_not_clear_a_flat_bottomed_slot() {
    let (target, _) = Target::build(&plate_with_grooves(&[(-3.175, 3.175, 2.)]), STOCK, 0.2).unwrap();
    let sweep = |tip| {
        let program = Program {
            moves: vec![move_of(0, [0., -10., -2.], [0., 10., -2.], false, 3.175)],
            ops: one_op(2., 1.),
            tools: vec![ToolDims { tip, ..tool(Some(25.)) }],
            spindle: None,
        };
        verify(&program, STOCK, 0.2, Some(&target), 1).missed_cells
    };
    assert_eq!(sweep(Tip::Flat), 0);
    // At this pitch only six columns under the ball get within 0.05
    // mm of the floor. The rest must survive the swept-rim check.
    assert!(sweep(Tip::Ball) > 1_000);
}

#[test]
fn wave18_sloping_ball_and_stepped_shank_sweep_the_full_chord() {
    let from = [0., 0., -1.];
    let to = [2., 0., -3.];
    for (a, b) in [(from, to), (to, from)] {
        let segment = Segment { from: a, to: b, dx: b[0] - a[0], dy: 0., len2: 4., vertical: false };
        let ball = Ball::new(1.).unwrap();
        let q = segment.ball_station(1., 0., 1.).unwrap();
        let z = q.z + ball.rise(q.off2.sqrt());
        assert!((z + 1. + 2_f64.sqrt()).abs() < 1e-10, "{z}");
        let mut stock = Field::at_cell([5., 1., 5.], 0.2);
        stock.sweep(a, b, 1., FieldTip::Ball(ball));
        let cell = stock.ny / 2 * stock.nx + stock.nx / 2 + 5;
        assert!((stock.depth[cell] + z).abs() < 1e-9, "{}", stock.depth[cell]);
        let p = segment.project(1., 0.6);
        let asm = ToolAssembly::plain(0.5, 1., Some(2.4), Some(4.), 1.5);
        let mut seen = None;
        let tabs = HashMap::new();
        let mut checks = ScanChecks {
            target: None,
            intended: None,
            aligned: true,
            tabs: &tabs,
            climbs: false,
            retracting: false,
            cover2: 0.16,
            wall_flute: None,
            assembly: Some((&asm, &mut seen)),
        };
        assert!(checks.assembly_at(0., Some(0.5), 0.6, &p).is_none());
        let (hit, q) = checks.swept_assembly(&segment, 0., Some(0.5), 0.6, &p, p.z).unwrap();
        assert_eq!(hit.part, Part::Shank);
        assert!((hit.into - 0.4).abs() < 1e-10 && (q.px - 1.8).abs() < 1e-10);

        let holder = ToolAssembly::plain(0.5, 0.5, Some(1.8), Some(2.4), 1.);
        let mut holder_seen = None;
        checks.assembly = Some((&holder, &mut holder_seen));
        let (hit, _) = checks.swept_assembly(&segment, 0., Some(0.5), 0.6, &p, p.z).unwrap();
        assert_eq!(hit.part, Part::Holder);
        assert!((hit.into - 0.4).abs() < 1e-10);
    }
}

#[test]
fn wave18_sloping_ball_detects_stopped_spindle_at_swept_depth() {
    let size = [5., 1., 5.];
    let mut field = Field::at_cell(size, 0.2);
    field.depth.fill(5.);
    // At (1, 0) nearest XY gives -2, but the swept ball reaches -1 - sqrt(2).
    field.depth[2 * field.nx + 17] = 2.2;
    let from = [0., 0., -1.];
    let to = [2., 0., -3.];
    let segment = Segment { from, to, dx: 2., dy: 0., len2: 4., vertical: false };
    let program = Program {
        moves: vec![move_of(0, from, to, false, 1.)],
        ops: one_op(3., 1.),
        tools: vec![ToolDims { tip: Tip::Ball, radius: 1., shank_radius: 1., ..tool(Some(12.)) }],
        spindle: Some(vec![]),
    };
    let tip = sweep_tip(program.tools.first());
    let level = Level::new();
    let flags = dispatch!(level, simd => pre_cut_scan(
        simd, &field, &segment, 0..field.nx, 0..field.ny, 1.1, 1., 0.1, tip, false, true, None,
        |_, _, _, _, _| {}
    ));
    assert!(flags.engaged && flags.entering && flags.cuts);
    let report = verify_on_from(&program, size, 0.2, None, 50, &Bench::default(), false, Some(&field));
    assert_eq!(findings_of(&report, "spindle").len(), 1, "{:?}", report.findings);
}

#[test]
fn wave18_rapid_checks_shank_and_holder_against_standing_stock() {
    let size = [5., 3., 5.];
    let mut field = Field::at_cell(size, 0.2);
    field.depth.fill(5.);
    // (1, 0.6) misses the cutter. On the slope the shoulder clears at
    // nearest XY but penetrates the column by 0.4 mm before departure.
    field.depth[10 * field.nx + 17] = 0.;
    for (part, shank_radius, flute, length, holder_radius) in [
        (Part::Shank, 1., 2.4, 4., 1.5),
        (Part::Holder, 0.5, 1.8, 2.4, 1.),
    ] {
        for (start, end) in [(-1., -3.), (-2.8, -2.8)] {
            let program = Program {
                moves: vec![move_of(0, [0., 0., start], [2., 0., end], true, 0.5)],
                ops: one_op(3., 0.5),
                tools: vec![ToolDims {
                    radius: 0.5, shank_radius, overall_length: Some(length), holder_radius, ..tool(Some(flute))
                }],
                spindle: None,
            };
            let report = verify_on_from(&program, size, 0.2, None, 50, &Bench::default(), false, Some(&field));
            let hits = findings_of(&report, "collision");
            assert_eq!(hits.len(), 1, "{:?}", report.findings);
            assert_eq!(hits[0].part, Some(part));
            assert_eq!(hits[0].severity, "failure");
            assert!((hits[0].into - 0.4).abs() < 1e-9, "{:?}", hits[0]);
        }
    }
}

#[test]
fn wave18_level_diagonal_sweeps_rectangular_boss_beyond_nearest_xy() {
    let size = [65., 65., 40.];
    let mut field = Field::at_cell(size, 1.);
    field.depth.fill(40.);
    field.depth[32 * field.nx + 32] = 0.; // Only the origin stands.
    let mut cutter = tool(Some(8.));
    cutter.overall_length = Some(10.);
    cutter.holder = crate::machine::profile("carvera_c1").unwrap().spindle.holder;
    // Boss bottom = -33.64 + 10 + 22.64 = -1. Closest XY is (-22, -11),
    // outside the boss. The last part enters its 20.78 x 20.89 half-extents.
    let from = [-24., -7., -33.64];
    for rapid in [false, true] {
        for (to, count) in [([-21., -13., -33.64], 0), ([-20., -15., -33.64], 1)] {
            let program = Program {
                moves: vec![move_of(0, from, to, rapid, cutter.radius)],
                ops: one_op(1., 1.),
                tools: vec![cutter.clone()],
                spindle: None,
            };
            let report = verify_on_from(&program, size, 1., None, 50, &Bench::default(), false, Some(&field));
            let hits = findings_of(&report, "collision");
            assert_eq!(hits.len(), count, "{:?}", report.findings);
            if let Some(hit) = hits.first() {
                assert!(hit.why.contains("cartridge boss"));
                assert_eq!(hit.severity, "failure");
                assert!((hit.into - 1.).abs() < 1e-9);
                assert!(hit.at[0].abs() < 20.78 && hit.at[1].abs() < 20.89);
            }
        }
    }
}

#[test]
fn wave18_rapid_checks_partial_column_on_carried_stock() {
    let size = [5., 3., 5.];
    let mut field = Field::at_cell(size, 0.2);
    field.depth.fill(5.);
    let ends = vec![5.; field.depth.len()];
    field = field.with_ends(ends);
    let at = 10 * field.nx + 17; // (1, 0.6) is outside the cutter but inside the shank.
    assert_eq!(field.depth[at], field.end_at(at));
    for (start, end) in [(-1., -3.), (-2.8, -2.8)] {
        let program = Program {
            moves: vec![move_of(0, [0., 0., start], [2., 0., end], true, 0.5)],
            ops: one_op(3., 0.5),
            tools: vec![ToolDims { radius: 0.5, shank_radius: 1., ..tool(Some(2.4)) }],
            spindle: None,
        };
        for (spans, count) in [(vec![], 0), (vec![(0.15, 0.8), (2., 3.)], 1)] {
            field.non_disc_intervals.insert(at, spans);
            let report = verify_on_from(&program, size, 0.2, None, 50, &Bench::default(), false, Some(&field));
            let hits = findings_of(&report, "collision");
            assert_eq!(hits.len(), count, "{:?}", report.findings);
            if let Some(hit) = hits.first() {
                assert_eq!(hit.part, Some(Part::Shank));
                assert_eq!(hit.severity, "failure");
                assert!((hit.into - 0.25).abs() < 1e-9, "{hit:?}");
            }
        }
    }
    // A preceding cut over the carried partial band must advance non_disc_intervals so a
    // subsequent rapid over the cleared top band does not falsely collide.
    field.non_disc_intervals.insert(at, vec![(0.15, 0.8), (2., 3.)]);
    let cleared = Program {
        moves: vec![
            move_of(0, [0.5, 0.6, -1.0], [1.5, 0.6, -1.0], false, 0.5),
            move_of(0, [0., 0., -2.8], [2., 0., -2.8], true, 0.5),
        ],
        ops: one_op(3., 0.5),
        tools: vec![ToolDims { radius: 0.5, shank_radius: 1., ..tool(Some(2.4)) }],
        spindle: None,
    };
    let report = verify_on_from(&cleared, size, 0.2, None, 50, &Bench::default(), false, Some(&field));
    assert!(findings_of(&report, "collision").is_empty(), "{:?}", report.findings);
}

#[test]
fn wave18_wafer_limit_preserves_thinner_failure_and_all_counts() {
    let program = Program { moves: vec![], ops: vec![], tools: vec![], spindle: None };
    let size = [8., 6., 4.];
    let (mut target, _) = Target::build(&plate(-4., -3., 4., 3., 0., -4.), size, 0.25).unwrap();
    target.top.fill(f64::NEG_INFINITY);
    target.bottom.fill(f64::INFINITY);
    let stock = Field::at_cell(size, 0.25);
    let mut ends = vec![0.; stock.depth.len()];
    // A thick narrow sliver precedes two thinner, millable openings.
    ends[3 * stock.nx + 3] = 2.;
    for j in 6..14 {
        ends[j * stock.nx + 7..j * stock.nx + 15].fill(0.6);
        ends[j * stock.nx + 19..j * stock.nx + 27].fill(0.2);
    }
    let (places, cells) = through_wafers(&stock.with_ends(ends), &target, 0.1);
    assert_eq!((places.len(), cells), (3, 129));
    assert_eq!(places[0].thickness_mm, 2.);
    let wafer = |into, severity| Finding {
        kind: "wafer",
        severity,
        op: usize::MAX,
        op_name: None,
        mover: 0,
        at: [0.; 3],
        into,
        obstacle: None,
        fixture: None,
        part: None,
        line: 0,
        why: String::new(),
        fix: String::new(),
    };
    for limit in [1, 2, 10] {
        let mut report = verify(&program, [8., 6., 4.], 0.25, None, limit);
        let findings = places
            .iter()
            .map(|w| {
                let width = w.bounds[2] - w.bounds[0];
                wafer(w.thickness_mm, if width < 1. { "warning" } else { "failure" })
            })
            .collect();
        report.splice_wafers(findings, limit);
        assert_eq!((report.failures, report.warnings), (2, 1));
        assert_eq!(report.findings.len(), limit.min(3));
        assert_eq!(report.findings[0].severity, "failure");
        assert_eq!(report.findings[0].into, 0.6);
        assert!(report.accounted());
    }
}

#[test]
fn wave21_chip_packing_readback() {
    let check = |material: &str, d: f64, depth: f64, feed: f64, rpm: u32, kind: &str| {
        let mut b = bench();
        b.material = material.into();
        let nc = format!("M3 S{rpm}\nG4 S3\nG0 X-13 Y0 Z-{depth}\nG1 X0 F{feed}\nG1 X13 F{feed}\n");
        let rb = crate::cmd::cam_readback::read(&nc);
        let moves = rb
            .moves
            .iter()
            .enumerate()
            .map(|(i, m)| {
                let mut mv = move_of(i, m.from.unwrap_or(m.to), m.to, m.feed.is_none(), d / 2.);
                mv.feed = m.feed;
                mv
            })
            .collect();
        let mut p = program_with(moves, op_at(rpm as f64, feed, feed), rb.spindle);
        p.ops[0].kind = kind.into();
        p.tools[0].flutes = None;
        p.tools[0].radius = d / 2.;
        let report = verify_on(&p, STOCK, 0.15, None, 64, &b);
        let hits = findings_of(&report, if kind == "contour" { "thermoplastic_melt_risk" } else { "chip_packing" });
        assert!(hits.iter().all(|h| h.severity == "warning"));
        hits.len()
    };
    for (f, rpm) in [(240., 6000), (280., 7000)] {
        assert_eq!(check("CPVC", 1.5, 5.9, f, 8000, "pocket"), 1);
        assert_eq!(check("CPVC", 1.5, 5.9, f, rpm, "pocket"), 0);
        assert_eq!(check("CPVC", 1.5, 0.8, f, 8000, "bore"), 0);
        for material in ["aluminum", "steel", "wood"] {
            assert_eq!(check(material, 1.5, 5.9, f, 8000, "pocket"), 0);
        }
    }
    for f in [300., 360.] {
        assert_eq!(check("CPVC", 3.175, 1., f, 10000, "contour"), 1);
    }
    // Descending lateral chords at plunge feed must still see the lateral
    // target. Use the v10 pocket depth and 185 descending levels.
    let mut b = bench();
    b.material = "CPVC".into();
    let mut from = [0.3, 0., 0.];
    let moves = (1..=185)
        .map(|i| {
            let a = i as f64 * std::f64::consts::FRAC_PI_4;
            let to = [0.3 * a.cos(), 0.3 * a.sin(), -3.52 * i as f64 / 185.];
            let mut m = move_of(i - 1, from, to, false, 0.75);
            from = to;
            m.feed = Some(240.);
            m
        })
        .collect();
    let mut p = program_with(moves, op_at(8000., 480., 240.), vec![spindle_on(0, 8000.)]);
    p.tools[0].flutes = Some(1);
    p.tools[0].radius = 0.75;
    assert_eq!(findings_of(&verify_on(&p, STOCK, 0.1, None, 64, &b), "chip_packing").len(), 1);
}

#[test]
fn wave21_trace_and_air_lead() {
    let check = |kind: &str, from, to, z| {
        let mut b = bench();
        b.material = "CPVC".into();
        let mut cut = move_of(0, [from, 0., z], [to, 0., z], false, 0.75);
        cut.feed = Some(240.);
        let mut p = program_with(vec![cut], op_at(8000., 240., 240.), vec![spindle_on(0, 8000.)]);
        p.tools[0].flutes = None;
        p.tools[0].radius = 0.75;
        p.ops[0].kind = kind.into();
        verify_on(&p, STOCK, 0.15, None, 64, &b)
    };
    // Only the last millimetre of this 30 mm approach engages the blank.
    assert!(findings_of(&check("contour", -50., -19.75, -1.), "thermoplastic_melt_risk").is_empty());
    assert_eq!(findings_of(&check("trace", -13., 13., -5.9), "chip_packing").len(), 1);
    assert_eq!(findings_of(&check("trace", -13., 13., -1.), "thermoplastic_melt_risk").len(), 1);
}

#[test]
fn wave21_exposed_deep_trace() {
    let mut b = bench();
    b.material = "CPVC".into();
    // The axis is outside the 40 mm blank but the flute cuts its edge.
    let mut cut = move_of(0, [-13., 20.25, -5.9], [13., 20.25, -5.9], false, 0.75);
    cut.feed = Some(240.);
    let mut p = program_with(vec![cut], op_at(8000., 240., 240.), vec![spindle_on(0, 8000.)]);
    p.tools[0].flutes = None;
    p.tools[0].radius = 0.75;
    p.ops[0].kind = "trace".into();
    let report = verify_on(&p, STOCK, 0.15, None, 64, &b);
    assert_eq!(findings_of(&report, "thermoplastic_melt_risk").len(), 1);
    assert!(findings_of(&report, "chip_packing").is_empty());
}
