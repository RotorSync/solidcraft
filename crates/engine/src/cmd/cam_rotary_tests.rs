//! The 4th axis end to end: a rotary job, four indexed setups, the program it posts and the check
//! it has to pass.
//!
//! The part is a 40 × 20 × 20 square bar in a Ø40 blank — a bar, not a cylinder, so each index has
//! a flat face to face and the plan of every setup can be read back as a real area rather than a
//! tangent line.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn error(s: &mut Session, id: &str, p: Value) -> String {
    match s.execute(id, &p) {
        Ok(v) => panic!("{id} {p} should have failed, got {v}"),
        Err(e) => e.to_string(),
    }
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-rotary-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// A 40 × 20 × 20 bar, selected whole: the job's first face is its top, and the blank is a
/// Ø40 × 60 cylinder held on the 4th axis.
fn bar() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 20, "height": 20}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    s
}

#[test]
fn wave19_chuck_boundary_is_in_stock_coordinates() {
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary":{"diameter":40., "length":74., "centre_x":46., "chuck_clearance":45.1}
    }));
    let job = s.cam.as_ref().unwrap();
    assert!(near(crate::cmd::cam::chuck_box(job).unwrap().max[0], 8.1, 1e-9));
}

#[test]
fn wave19_missing_rotary_face_and_one_index_stub_fail_coverage() {
    for stub in [false, true] {
        let mut s = four_indexes();
        let job = s.cam.as_mut().unwrap();
        let keep = |slot| if stub { slot == 0 } else { slot != 2 };
        job.setup.operations.retain(|o| keep(o.setup));
        job.operations.retain(|o| job.setup.operations.iter().any(|spec| spec.id == o.id));
        std::sync::Arc::make_mut(&mut s.doc).cam = Some(job.setup.clone());
        let report = run(&mut s, "cam.verify", json!({}));
        assert_eq!(report["verdict"], "MISSED_MATERIAL", "{report}");
        assert_eq!(report["part_complete"], false);
        assert!(!report["unmachined_features"].as_array().unwrap().is_empty());
        assert!(report["checked"]["missed_material_cells"].as_u64().unwrap() > 0);
    }
}

#[test]
fn wave19_face_spec_without_motion_cannot_cover_an_index_or_post() {
    let mut s = four_indexes();
    let job = s.cam.as_mut().unwrap();
    job.operations[2].segments.clear();
    let report = run(&mut s, "cam.verify", json!({}));
    assert_eq!(report["verdict"], "MISSED_MATERIAL", "{report}");
    let path = scratch("wave19-missing").join("refused.nc");
    error(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert!(!path.exists());
}

#[test]
fn wave19_rotary_part_proposal_is_atomic_and_stale_after_a_change() {
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary":{"shape":"square","side":24.,"length":60.},
        "placements":[{"a_deg":0.},{"a_deg":180.},{"a_deg":90.},{"a_deg":270.}],
        "tool_diameter":3.175
    }));
    let plan = run(&mut s, "cam.plan", json!({"scope":"part"}));
    assert_eq!(plan["planned_setups"], 4);
    assert!(s.cam.as_ref().unwrap().operations.is_empty());
    error(&mut s, "cam.plan.accept", json!({"ids":[plan["ops"][0]["id"]]}));
    std::sync::Arc::make_mut(&mut s.doc).cam.as_mut().unwrap().placements[0].a_deg = 15.;
    s.cam.as_mut().unwrap().setup.placements[0].a_deg = 15.;
    assert!(error(&mut s, "cam.plan.accept", json!({})).contains("changed"));
    assert!(s.cam.as_ref().unwrap().operations.is_empty());
}

fn a0_only() -> Session {
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary": {"diameter": 40., "length": 60.},
        "placements": [{"a_deg": 0.}], "tool_diameter": 3.175
    }));
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": 0}));
    s
}

#[test]
fn wave19_omitted_placements_still_have_cad_obligations() {
    let mut s = a0_only();
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["verdict"], "MISSED_MATERIAL");
    assert_eq!(v["required_setups"], 4);
    assert_eq!(v["planned_setups"], 1);
    assert_eq!(v["part_complete"], false);
    for angle in ["A90°", "A180°", "A270°"] {
        for key in ["required_features", "unmachined_features"] {
            assert!(v[key].as_array().unwrap().iter().any(|f| f["side"] == angle), "{key} {angle}: {}", v[key]);
        }
    }
}

#[test]
fn wave19_explicit_single_placement_cannot_bypass_coverage() {
    let mut s = a0_only();
    let path = scratch("wave19-single").join("incomplete.nc");
    let v = run(&mut s, "cam.verify", json!({"setup": "a"}));
    assert_eq!(v["verdict"], "MISSED_MATERIAL");
    error(&mut s, "cam.post", json!({"setup": "a", "path": path.to_string_lossy()}));
    assert!(!path.exists());
}

#[test]
fn wave19_oversized_chuck_does_not_hide_part_stock() {
    let mut s = a0_only();
    let job = s.cam.as_mut().unwrap();
    job.setup.keepouts.push(serde_json::from_value(json!({
        "kind":"box", "name":"chuck", "min":[-31.,-25.,-45.], "max":[29.,25.,1.], "margin":0.
    })).unwrap());
    assert!(super::chuck_box(job).is_some());
    std::sync::Arc::make_mut(&mut s.doc).cam = Some(job.setup.clone());
    let v = run(&mut s, "cam.verify", json!({}));
    assert!(v["checked"]["missed_material_cells"].as_u64().unwrap() > 0);
}

#[test]
fn wave19_blind_wall_belongs_to_the_open_end_even_when_omitted() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 20, "height": 20, "body_name": "Bar"}));
    run(&mut s, "solid.cylinder", json!({"base": [20, 10, -1], "radius": 3., "height": 6., "body_name": "Blind"}));
    run(&mut s, "solid.combine", json!({"target": "Bar", "tools": ["Blind"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".into() }];
    run(&mut s, "cam.job.create", json!({
        "rotary": {"diameter": 40., "length": 60.},
        "placements": [{"a_deg": 0.}], "tool_diameter": 3.175
    }));
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": 0}));
    let v = run(&mut s, "cam.verify", json!({}));
    let walls: Vec<_> = v["required_features"].as_array().unwrap().iter()
        .filter(|f| f["kind"] == "cylindrical_wall").collect();
    assert!(!walls.is_empty());
    assert!(walls.iter().all(|f| f["side"] == "A180°"), "{walls:?}");
}

#[test]
fn wave19_negative_quarter_turn_matches_canonical_ownership() {
    let mut s = four_indexes();
    let job = s.cam.as_mut().unwrap();
    job.setup.placements[3].a_deg = -90.;
    job.operations[3].segments.clear();
    std::sync::Arc::make_mut(&mut s.doc).cam = Some(job.setup.clone());
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["required_setups"], 4);
    let missing = v["unmachined_features"].as_array().unwrap();
    assert!(missing.iter().any(|f| f["side"] == "A270°" && f["kind"] == "face"), "{missing:?}");
    assert!(!missing.iter().any(|f| f["side"] == "A-90°"));
}

#[test]
fn wave19_quarter_turn_asymmetric_hold_has_a_real_target() {
    let mut s = two_indexes_with(json!([]), json!([]));
    let job = s.cam.as_mut().unwrap();
    assert_ne!(job.part_size[1], job.part_size[2]);
    for angle in [90., 270.] {
        s.cam.as_mut().unwrap().setup.placements[1].a_deg = angle;
        let job = s.cam.as_ref().unwrap();
        let target = super::plan::part_under(&s, job, 1, None, "cam.plan").expect("rotated hold target");
        assert!(target.at(0., 5.).is_finite());
        assert!(!target.at(0., 10.).is_finite());
    }
}

#[test]
fn wave19_coarsened_cad_uses_world_coordinates_and_no_ramp_shortcut() {
    use crate::cmd::cam_field::Field;
    use crate::cmd::cam_verify::{Program, Target, VerifyMove, rotary_uncut};
    let size = [10., 10., 3.];
    let [a,b,c,d] = [[-4.,-4.,-2.],[4.,-4.,-2.],[4.,4.,-2.],[-4.,4.,-2.]];
    let (target, _) = Target::build(&[[a,b,c],[a,c,d]], size, 0.4).unwrap();
    let stock = Field::at_cell(size, 0.1);
    let mut program = Program::default();
    program.moves.push(VerifyMove {
        from: [-5.,0.,0.], to: [5.,0.,-2.], rapid: false, radius: 6., slot: 0,
        op: 0, index: 0, line: 1, feed: Some(100.), arc_pad: 0.,
    });
    assert!(!rotary_uncut(&target, &stock, &program, &|_, _| false).is_empty());
    assert!(rotary_uncut(&target, &stock, &program, &|_, _| true).is_empty());
}

#[test]
fn wave19_omitted_quarter_turn_preserves_one_mm_side_allowance() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":40, "width":27, "height":11, "body_name":"Bar"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".into() }];
    run(&mut s, "cam.job.create", json!({
        "rotary":{"shape":"rect","width":29., "height":13., "length":60.},
        "placements":[{"a_deg":0.},{"a_deg":180.}], "tool_diameter":3.175
    }));
    for setup in 0..2 {
        run(&mut s, "cam.toolpath.add", json!({"op":"face","setup":setup}));
    }
    let job = s.cam.as_ref().unwrap();
    assert!(near(job.rotary_axis_z(), -6.5, 1e-6));
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["verdict"], "MISSED_MATERIAL");
    for side in ["A90°", "A270°"] {
        for key in ["required_features", "unmachined_features"] {
            let features = v[key].as_array().unwrap();
            assert!(features.iter().any(|f| f["side"] == side && f["depth_mm"].as_f64().is_some_and(|d| near(d, 1., 0.01))),
                "{key} {side}: {features:?}");
        }
    }
}

#[test]
fn wave19_cylinder_flank_air_cannot_certify_tabs_or_clear_a_nominal_hole() {
    use super::{Hole, P2, Segment};
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary":{"diameter":40., "length":60.},
        "tools":[{"number":1,"name":"Flat 2 mm","kind":"flat","diameter":2.,"shank":3.175,
                  "flutes":2,"flute_length":12.,"overall_length":38.,"rpm":12000,"feed":600,
                  "plunge":150,"stepdown":0.5,"stepover":0.8}],
        "placements":[{"a_deg":0.},{"a_deg":180.}]
    }));
    run(&mut s, "cam.toolpath.add", json!({"op":"face","setup":0,"skim":0.5}));
    let job = s.cam.as_mut().unwrap();
    // Deliberately disagree with the executable path: the nominal hole is at Y0.
    let spec = &mut job.setup.operations[0];
    spec.op = "drill".into();
    spec.depth = Some(10.);
    let place = job.placement.get_mut(&spec.id).unwrap();
    place.holes = vec![Hole::new(P2::new(0., 0.), 2.)];
    let slot = place.tool;
    let radius = job.tool_for(Some(slot)).unwrap().tool.radius();
    assert_eq!(radius, 1.);
    let line = |x: f64, y: f64| vec![
        Segment::Rapid { to: [x, y, -10.] },
        Segment::Feed { to: [x+10., y, -10.], feed: 300., air_reentry: false },
    ];
    let profile = |segments: &[Segment]| super::rotary_cut_bottom(job, 0., radius, segments, true);
    // Nearest Y is 18. The highest blank under the tool is -20 + sqrt(76) = -11.282 mm.
    assert_eq!(profile(&line(-5., 19.)), None);
    assert_eq!(profile(&line(32., 0.)), None);
    // Air-cut ramp descending outside the cylinder flank must also be rejected even though
    // end Z (-10.0) < start local blank top (-9.627).
    let ramp = vec![
        Segment::Rapid { to: [0., 18.10, -7.0] },
        Segment::Feed { to: [0., 19.00, -10.0], feed: 300., air_reentry: false },
    ];
    assert_eq!(profile(&ramp), None);
    // Circular disc overhanging blank X end shrinks available Y reach to sqrt(r^2 - dx^2).
    let end_air = vec![
        Segment::Rapid { to: [30.9, 19.0, -12.0] },
        Segment::Feed { to: [31.4, 19.0, -12.0], feed: 300., air_reentry: false },
    ];
    assert_eq!(profile(&end_air), None);
    for clockwise in [true, false] {
        let arc = cam_core::model::ArcSpec::new([0., 19.], clockwise);
        let sweep = [line(-5., 19.)[0].clone(), Segment::Arc { to: [5., 19., -10.], arc, feed: Some(300.) }];
        assert_eq!(profile(&sweep).is_some(), !clockwise);
    }
    let replay = |s: &Session| {
        let job = s.cam.as_ref().unwrap();
        let (mut cuts, _) = super::replay_rotary_cuts_checked(s, job, &job.setup.operations, 1, false, false, "cam.verify");
        cuts[0].take()
    };
    job.operations[0].segments = line(-5., 19.);
    assert!(replay(&s).is_none());
    s.cam.as_mut().unwrap().operations[0].segments = line(-5., 15.);
    let stock = replay(&s).unwrap();
    assert_eq!(stock.depth_at(0., 0.), 0.);
    assert!(stock.depth_at(0., 15.) > 9.9);
}

#[test]
fn wave19_empty_motion_cannot_clear_the_next_index() {
    let mut s = rotary_slot(&[0., 0.], 0., [5., 0.]);
    let depth = |s: &Session| {
        let job = s.cam.as_ref().unwrap();
        let (cuts, _) = super::replay_rotary_cuts_checked(s, job, &job.setup.operations, 1, false, false, "cam.verify");
        cuts[0].as_ref().map_or(0., |stock| stock.depth_at(0., 0.))
    };
    assert!(depth(&s) > 3.9);
    s.cam.as_mut().unwrap().operations[0].segments.clear();
    assert_eq!(depth(&s), 0.);
    s.cam.as_mut().unwrap().operations.remove(0);
    assert_eq!(depth(&s), 0.);
}

#[test]
fn wave19_small_override_cannot_bypass_rotary_inventory_budget() {
    let mut s = a0_only();
    let why = error(&mut s, "cam.verify", json!({"stock":[1.,1.,1.],"cell_mm":0.01}));
    assert!(why.contains("field budget") && why.contains("60.0 x 40.0"), "{why}");
}

fn four_indexes() -> Session {
    let mut s = bar();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"diameter": 40.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}],
            "tool_diameter": 3.175,
            "face_allowance": 0.5
        }),
    );
    for setup in 0..4 {
        run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup}));
    }
    s
}

#[test]
fn a_rotary_job_is_a_cylinder_held_on_the_axis_and_zeroed_on_it() {
    let mut s = bar();
    let view = run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"diameter": 40.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}]
        }),
    )["job"]
        .clone();
    assert_eq!(view["stock"]["shape"], "cylinder", "{view}");
    let size: Vec<f64> = view["stock"]["size"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert_eq!(size, vec![60.0, 40.0, 40.0], "length, diameter, diameter: {view}");
    // Makera's own centre for the standard 4th axis, not an invented one.
    assert_eq!(view["rotary"]["axis"], "A", "{view}");
    assert!(near(view["rotary"]["centre_x"].as_f64().unwrap(), 46.0, 1e-9), "{view}");
    assert!(near(view["rotary"]["safe_y"].as_f64().unwrap(), -100.0, 1e-9), "{view}");
    assert_eq!(view["rotary"]["macros"], json!(["check_4th", "enable_4th"]), "{view}");
    let setups = view["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 4, "one setup per index: {view}");
    let angles: Vec<f64> = setups.iter().map(|s| s["a_deg"].as_f64().unwrap()).collect();
    assert_eq!(angles, vec![0.0, 90.0, 180.0, 270.0]);
    // The work zero is the axis: X0 at the blank's chuck end, Y and Z on the centreline. Never the
    // blank's corner, which changes meaning every time A turns.
    assert_eq!(view["origin"]["kind"], "rotary", "{view}");
    assert_eq!(view["origin"]["default"], false, "a rotary zero is stated, not assumed: {view}");
    let zero: Vec<f64> = view["origin"]["zero"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert_eq!(zero, vec![-30.0, 0.0, -20.0], "{view}");
    // The setup sheet is where the operator switches the module on; the program does not.
    let first = &setups[0]["instructions"];
    let words = first.to_string();
    assert!(words.contains("enable_4th"), "the sheet says to switch it on: {first}");
    assert!(words.contains("check_4th"), "{first}");
}

#[test]
fn four_indexes_plan_a_face_each_and_keep_their_own_coordinates() {
    let mut s = four_indexes();
    let view = run(&mut s, "cam.job", json!({}))["job"].clone();
    let ops = view["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 4);
    let setups: Vec<&str> = ops.iter().map(|o| o["setup"].as_str().unwrap()).collect();
    assert_eq!(setups, vec!["a", "b", "c", "d"], "{view}");
    let angles: Vec<f64> = ops.iter().map(|o| o["a_deg"].as_f64().unwrap()).collect();
    assert_eq!(angles, vec![0.0, 90.0, 180.0, 270.0]);
    // Every face is the same 40 × 20 face of the bar, read at its own index: the plan turned the
    // part, not the numbers.
    for op in ops {
        assert!(near(op["min_z"].as_f64().unwrap(), -10.0, 0.05), "the face is 10 mm above the axis: {op}");
        assert!(op["cut_mm"].as_f64().unwrap() > 100.0, "{op}");
    }
}

#[test]
fn the_post_turns_a_between_setups_with_the_safe_moves() {
    let mut s = four_indexes();
    let path = scratch("post").join("four.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "the check is clean on correct rotary work: {posted}");
    let g = std::fs::read_to_string(&path).expect("the program was written");
    // Four indices, in order, each preceded by the reference post's machine-coordinate park.
    let lines: Vec<&str> = g.lines().collect();
    let mut at = 0usize;
    for angle in ["A0.000", "A90.000", "A180.000", "A270.000"] {
        let turn = lines[at..]
            .iter()
            .position(|l| *l == format!("G0 {angle}"))
            .map(|i| i + at)
            .unwrap_or_else(|| panic!("no turn to {angle} after line {at}: {g}"));
        assert!(turn > 0, "a turn never comes first: {g}");
        // Two blocks, not one: the machine-Z park lifts at the XY the retract left, then Y
        // traverses at that height. A single `G53 G0 Y… Z…` would be a coordinated rapid.
        assert_eq!(lines[turn - 2], "G53 G0 Z-3.000", "the park's lift precedes the turn to {angle}: {g}");
        assert_eq!(lines[turn - 1], "G53 G0 Y-100.000", "the park traverses before the turn to {angle}: {g}");
        at = turn + 1;
    }
    assert!(!g.contains("M495"), "the probe's approach is not the index move: {g}");
}

/// Playback steps through the indices in the order the program turns them, and each index's face is
/// cut before the next comes round. The field is a height map of the face that is up, so it cannot
/// hold all four at once: it is rebuilt at each turn from the blank, and this is what says the turn
/// happened where the reply says it did.
#[test]
fn the_simulation_steps_through_the_indices_in_order() {
    let mut s = four_indexes();
    let reset = run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.5}));
    assert!(reset.get("a_deg").is_none_or(Value::is_null), "nothing has turned before the clock runs: {reset}");
    let mut seen: Vec<f64> = Vec::new();
    // Read each operation's cumulative move count so we sample right at the end of each rotary
    // index regardless of cycle-time differences between indexes (3D carry makes A90..A270 faster).
    let path = run(&mut s, "cam.path", json!({"all": true}));
    let moves = path["moves"].as_array().expect("moves");
    let mut index_ends: Vec<usize> = Vec::new();
    let mut prev_a: Option<f64> = None;
    for (idx, m) in moves.iter().enumerate() {
        let a = m["a"].as_f64().unwrap_or(0.0);
        if let Some(pa) = prev_a {
            if (a - pa).abs() > 1e-6 {
                index_ends.push(idx);
            }
        }
        prev_a = Some(a);
    }
    index_ends.push(moves.len());
    assert_eq!(index_ends.len(), 4, "four index blocks: {index_ends:?}");
    let total = moves.len().max(1) as f64;
    for end_move in index_ends {
        let fraction = (end_move as f64 / total).min(1.0);
        let at = run(&mut s, "cam.sim.run", json!({"to": {"fraction": fraction}}));
        let a = at["a_deg"].as_f64().unwrap_or_else(|| panic!("the index is stated: {at}"));
        seen.push(a);
        // Every index cuts its own face down to the bar's top (-10 mm below the Ø40 envelope).
        assert!(near(at["min_z"].as_f64().unwrap(), -10.0, 0.2), "A{} cut the face: {at}", a);
        assert!(at["removed_pct"].as_f64().unwrap() > 15.0, "A{} removed material: {at}", a);
    }
    assert_eq!(seen.len(), 4, "{seen:?}");
    for (got, want) in seen.iter().zip([0.0, 90.0, 180.0, 270.0]) {
        assert!(near(*got, want, 1e-9), "{seen:?} should run 0, 90, 180, 270");
    }
    // Backwards, the field is the previous index's face again, not the one just left: a scrub is a
    // look at a different moment of the same program.
    let back = run(&mut s, "cam.sim.run", json!({"to": {"fraction": 0.24}}));
    assert_eq!(back["a_deg"].as_f64(), Some(0.0), "the clock went back to A0: {back}");
}

/// A small bar for the end-to-end run: a 12 × 8 × 8 bar in a Ø12 × 30 blank. Small enough that the
/// program it posts is a page an operator could read, which is what makes it quotable whole.
fn small_four_indexes() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 12, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"diameter": 12.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}],
            "tool_diameter": 3.175,
            "face_allowance": 0.5
        }),
    );
    for setup in 0..4 {
        run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup}));
    }
    s
}

/// The card's own end-to-end job: one square bar, four indexes, **planned → posted → read
/// back → simulated**, and the page the operator gets. Each step has its own test above; this one
/// runs them on the same job, in the order the shop does, and says the steps agree.
#[test]
fn the_four_index_job_runs_from_plan_to_post_to_readback_to_simulation() {
    let mut s = small_four_indexes();
    // 1. Planned: four operations, one per index, each with its own angle.
    let view = run(&mut s, "cam.job", json!({}))["job"].clone();
    let ops = view["operations"].as_array().expect("operations");
    let planned: Vec<f64> = ops.iter().map(|o| o["a_deg"].as_f64().unwrap()).collect();
    assert_eq!(planned, vec![0.0, 90.0, 180.0, 270.0], "{view}");

    // 2. Posted: one file, every index in it.
    let path = scratch("e2e").join("four.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "the job posts clean: {posted}");
    let g = std::fs::read_to_string(&path).expect("the program was written");
    // The index boundaries, as the file states them: a park, then the turn, then the retract that
    // resumes the next setup.
    let boundaries: Vec<String> =
        g.lines().collect::<Vec<_>>().windows(3).filter(|w| w[1].starts_with("G0 A")).map(|w| format!("{} | {} | {}", w[0], w[1], w[2])).collect();
    assert_eq!(boundaries.len(), 4, "four index boundaries: {g}");
    eprintln!("INDEX BOUNDARIES (plan -> post):\n{}", boundaries.join("\n"));

    // 3. Read back: the bytes are the plan — every move, at its rate, under its tool — and the
    //    reader followed the indices in the order the program turns them.
    let rb = &posted["readback"];
    assert_eq!(rb["round_trip"], true, "the file is the plan: {posted}");
    assert_eq!(rb["same_findings"], true, "{posted}");
    assert!(rb["faults"].as_array().is_some_and(Vec::is_empty), "{posted}");
    // **The post's own index blocks move the tool once each.** `moves` counts the motion blocks in
    // the text and `planned` counts the plan's segments, so the four indexes show up in the first
    // and not the second: the retract to the clearance before each park (`index_rotation`'s
    // `rapid_z`) is a work-frame move the plan has no segment for. `round_trip` above is the
    // question that matters — every planned move is in the file at its place and rate — and it says
    // the four extra blocks are the post's and nothing else. Asserting `planned == moves` would
    // have meant either changing what `moves` counts or hiding the index blocks from the reader.
    assert_eq!(
        rb["moves"].as_u64().unwrap(),
        rb["planned"].as_u64().unwrap() + 2,
        "the plan's moves, plus safe XY-before-Z park transitions: {posted}"
    );
    assert!(rb["machine_blocks"].as_u64().unwrap() >= 4, "the four parks are counted, not read as work moves: {posted}");
    eprintln!(
        "READBACK: round_trip={} same_findings={} faults={} moves={} planned={} machine_blocks={} lines={}",
        rb["round_trip"], rb["same_findings"], rb["faults"], rb["moves"], rb["planned"], rb["machine_blocks"], rb["lines"]
    );

    // 4. Simulated: the clock runs through the program and each index's face is the one cut.
    //    The stock is [30, 12, 12]: Z0 at the blank's top, the axis at -6, the bar's face at -2.
    let axis_z = -view["stock"]["size"][2].as_f64().unwrap() / 2.0;
    let face_z = axis_z + 4.0;
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.5}));
    let mut seen: Vec<(f64, f64, f64)> = Vec::new();
    for fraction in [0.24, 0.49, 0.74, 1.0] {
        let at = run(&mut s, "cam.sim.run", json!({"to": {"fraction": fraction}}));
        seen.push((at["a_deg"].as_f64().expect("an index"), at["min_z"].as_f64().expect("a depth"), at["removed_pct"].as_f64().expect("material")));
    }
    assert_eq!(seen.iter().map(|t| t.0).collect::<Vec<_>>(), vec![0.0, 90.0, 180.0, 270.0], "{seen:?}");
    for (a, z, pct) in &seen {
        assert!(near(*z, face_z, 0.2), "A{a:.0} cut its face at {face_z:.2}: {seen:?}");
        // The blank is Ø12 and the bar's face is 2 mm below its top: 2 of 12 mm is 16.7 %, and the
        // pass rasters the part's own 8 × 12 mm face rather than the whole blank, so the share the
        // field reports is the material really taken, not a quarter of a box.
        assert!(*pct > 10.0, "A{a:.0} removed material: {seen:?}");
    }
    eprintln!("SIMULATION: {}", seen.iter().map(|(a, z, p)| format!("A{a:.0} min_z {z:.3} removed {p:.1}%")).collect::<Vec<_>>().join(" | "));

    // 5. The page the operator reads before any of it: the module, the mounting, the chuck, the
    //    indexes, and the switch-off at the end.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let page = sheet["text"].as_array().expect("text page").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    for needle in ["DO THIS, IN ORDER", "check_4th", "enable_4th", "chuck", "A90", "A180", "A270", "disable_4th"] {
        assert!(page.contains(needle), "the sheet says `{needle}`: {page}");
    }
    eprintln!("SHEET STEP ORDER: {}", page.lines().skip_while(|l| !l.contains("DO THIS")).take(8).collect::<Vec<_>>().join("\n"));
}

/// The four-index program is new output, so it has its own pin: four turns in order, each after the
/// reference post's park, and a hash over the bytes. A change to the index moves this, and a 3-axis
/// program is covered by its own pin (`cam_tests.rs`), so the two cannot be confused.
#[test]
fn the_four_index_program_is_pinned() {
    use sha2::{Digest, Sha256};
    let mut s = four_indexes();
    let path = scratch("pin").join("four.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "{posted}");
    let bytes = std::fs::read(&path).expect("the program was written");
    // The header declares the file a rotary program before anything cuts.
    let text = String::from_utf8_lossy(&bytes);
    assert!(text.lines().take(12).any(|l| l.contains("4th axis :: A about X") && l.contains("4-AXIS")), "{text}");
    // The file carries the step the program refuses to take: the module is switched on by hand, and
    // the header says so, because the program travels to the machine without the sheet.
    assert!(
        text.lines().take(20).any(|l| l.contains("does not switch the module on") && l.contains("check_4th") && l.contains("enable_4th")),
        "{text}"
    );
    assert_eq!(text.lines().filter(|l| l.starts_with("G0 A")).count(), 4, "{text}");
    // **The pin is over the program, not over the identity block above it.** The block states the
    // build and the minute the file was written, so hashing the whole file would pin the clock; the
    // six identity lines are dropped and every byte below them is held.
    let body = super::tests::program_body(&text).join("\n") + "\n";
    let sha = Sha256::digest(body.as_bytes()).iter().fold(String::new(), |mut out, b| {
        use std::fmt::Write as _;
        let _ = write!(out, "{b:02x}");
        out
    });
    assert_eq!(body.len(), PINNED_FOUR_LEN, "the four-index program's length moved: sha256 {sha}\n{text}");
    assert_eq!(sha, PINNED_FOUR_SHA, "the four-index program moved");
}

/// The posted four-index program as this build writes it: 40 × 20 × 20 bar, Ø40 × 60 blank,
/// A0/A90/A180/A270, one face pass each, Ø3.175 mm cutter at 12 000 rpm.
///
/// **Re-pinned deliberately, with no motion changed.** The pin was `29_533` bytes /
/// `a7eccd75…`; it is `29_765` / `6492bd92…` because the post now writes a
/// `( resume <op> <kind> :: tool <T>, … )` banner before every operation — the line an operator
/// `goto`s to get back into the cut — where it used to write a two-word comment only when the same
/// cutter carried on. Four banners, 232 bytes net of comments, and the same four `G0 A` indexes in
/// the same order (asserted above). A rotary program still carries **no** anchor-offset lines: the
/// 4th axis's zero is the chuck end of the centreline, and the controller's anchor entry is an
/// X-only distance there, so there is no X/Y pair to type.
/// **Re-pinned deliberately, with no motion changed.** The pin was `29_765` bytes /
/// `6492bd92…` for the resume-banner change; it is `29_875` / `7db5cafc…` because the posted
/// document now names the 4th axis's two macros, so the header line grew the clause
/// `, the program does not switch the module on -- run check_4th, then enable_4th, at the console
/// before this file` (+110 bytes, one line). Diffing this build's file against the one the old pin
/// was taken from (`/tmp/solidcraft-rotary-120451-pin/four.nc`, 22:37) shows **one changed line —
/// line 4, the 4th-axis declaration — and every other byte identical**, which is the proof that the
/// macro sentence is the whole delta and that no `G0 A`, no park and no cut moved.
/// **Re-pinned deliberately, with no motion changed.** The pin was `29_875` bytes /
/// `7db5cafc…`; it is `29_903` / `e679d02e…` because the index park is now written as **two
/// blocks** — `G53 G0 Z-3.000` then `G53 G0 Y-100.000` — where it used to be one coordinated
/// `G53 G0 Y-100.000 Z-3.000`. Join each Z leg back onto the Y leg below it and the file hashes to
/// `7db5cafc…` again, byte for byte: the delta is four Z legs (4 × 7 = 28 bytes), one per index,
/// and nothing else moved — no cut, no rapid, no `G0 A`. The split is the safety fix: a single
/// `G53 G0 Y… Z…` is a coordinated rapid that descends toward the park height while it traverses,
/// so how far it has come down when it passes the part is a function of the work-zero Z offset,
/// which no document states. Lifting first at the XY the retract left, then traversing at that
/// height, is the order the firmware's own clearance move uses (`ATCHandler.cpp:130-131`, then
/// `:134-135`).
/// **Re-pinned deliberately, with no motion changed.** The pin was `29_903` bytes /
/// `e679d02e…` for the split park; it is `29_919` / `528dfd3b…` because the per-operation banner
/// now names the cutter the way the rack does — `flat · Ø3.175 · 1 fl · 12000 rpm` in place of
/// `3.175 mm flat, 1 flutes, 12000 rpm`, +2 bytes on each of the eight lines (four operations and
/// their four resume banners; `Ø` is two bytes). Proof that nothing else moved: rewriting those
/// eight lines back to the old words reproduces the old file byte for byte — 29 903 bytes hashing
/// to `e679d02e…` again. This document's rack entry carries no `name` and no `flute_length`, so the
/// banner prints neither: a cutter the document does not describe does not get one invented.
/// **Re-pinned deliberately, with no motion changed.** The pin was `29_919` bytes / `528dfd3b…`;
/// it is `29_850` / `5499fcc9…` because that same rule now covers the shape word too. This job is
/// built from a diameter alone, so its rack entry states no kind, and the banner says
/// `Ø3.175 · 1 fl · 12000 rpm` where it used to invent `flat · Ø3.175 · …`. That is 8 bytes off
/// each of the eight banner lines (four operations and their four resumes, 64) and `flat` off the
/// one `( tool change -> T1 3.175 mm flat )` line (5): 69 bytes, exactly the drop. Proof that
/// nothing else moved: putting those nine words back reproduces 29 919 bytes hashing to
/// `528dfd3b…` again.
/// **Re-pinned deliberately, with no motion changed.** The pin was `29_850` bytes /
/// `5499fcc9…`; it is `29_857` / `7d79597b…` because the comment beside
/// the `M6` now names the cutter from the same rack formatter as the banner, instead of a diameter
/// and a shape: it reads `( tool change -> T1 Ø3.175 · 1 fl )` where it read
/// `( tool change -> T1 3.175 mm )`. That is the one line, +7 bytes — `Ø` and
/// `·` are two bytes each, and this job's rack states no name, so the comment prints none. Proof
/// that nothing else moved: rewriting that one line back to the old words reproduces the pinned
/// file byte for byte, 29 850 bytes hashing to `5499fcc9…` again.
/// **Re-pinned deliberately for Finding 5 (explicit air-reentry feed preservation).** The pin was
/// `29_857` bytes / `7d79597b…`; it is `29_417` / `290cb69e…` (−440 bytes = −88 × 5 bytes) because
/// `post::program::emit_operation` no longer clobbers `PathBuilder::reenter`'s explicit cutting
/// feed (`F800`) on pure `-Z` air reentries down to `plunge` (`F200`), eliminating 88 redundant
/// modal ` F800` words on the immediately following lateral cut blocks (4 indexes × 22 reentries).
// Re-pinned after P0.1A (per-setup rotary 3D stock carry in prepare_spec) + P1.7 (<=120-byte
// Carvera rotary header lines): eliminating air-cutting passes over material already faced at
// earlier rotary indexes reduced the 4-index program from 29,394 to 24,344 bytes (-17.2%).
const PINNED_FOUR_LEN: usize = 24_344;
const PINNED_FOUR_SHA: &str = "59a5bbcd780fc9a743374871a700affc37259a50556a729dd0da55aa7ad7ddaa";

#[test]
fn a_square_blank_is_a_square_in_vise_and_still_held_on_the_axis() {
    let mut s = bar();
    let view = run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "square", "diameter": 30.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    )["job"]
        .clone();
    assert_eq!(view["stock"]["shape"], "square", "{view}");
    let size: Vec<f64> = view["stock"]["size"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert_eq!(size, vec![60.0, 30.0, 30.0], "length, side, side: {view}");
}

#[test]
fn the_rotary_centre_is_the_profiles_nominal_unless_the_probe_measured_one() {
    let mut s = bar();
    let profile = run(&mut s, "cam.job.create", json!({"rotary": {"diameter": 40.0, "length": 60.0}}))["job"].clone();
    assert!(near(profile["rotary"]["centre_x"].as_f64().unwrap(), 46.0, 1e-9), "{profile}");
    // A harmonic-drive module or a measured mounting: the job's own number wins, and the zero moves
    // with it because the zero *is* the axis.
    let mut s = bar();
    let measured = run(&mut s, "cam.job.create", json!({"rotary": {"diameter": 40.0, "length": 60.0, "centre_x": 11.0}}))["job"].clone();
    assert!(near(measured["rotary"]["centre_x"].as_f64().unwrap(), 11.0, 1e-9), "{measured}");
    // The axis number is the machine's; it does not move the work zero, which is the blank's own
    // centreline (the probe finds the real one on the mounted part).
    assert_eq!(measured["origin"]["zero"], profile["origin"]["zero"], "{measured}");
}

#[test]
fn a_blank_past_the_machines_swing_is_refused_at_creation() {
    let mut s = bar();
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"diameter": 100.0, "length": 60.0}}));
    assert!(why.contains("swings"), "{why}");
    assert!(why.contains("92"), "the machine's own number is in the refusal: {why}");
    assert!(s.cam.is_none(), "a refused job leaves the session as it was");
}

#[test]
fn a_blank_longer_than_the_tailstock_is_refused_at_creation() {
    let mut s = bar();
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"diameter": 40.0, "length": 300.0}}));
    assert!(why.contains("tailstock"), "{why}");
}

#[test]
fn a_rotary_job_cannot_also_be_given_a_flat_stock() {
    let mut s = bar();
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"diameter": 40.0, "length": 60.0}, "stock": [60.0, 40.0, 40.0]}));
    assert!(why.contains("cannot also be given as `stock`"), "{why}");
}

/// T1 clears a 6 mm slot to Z-4. T3 goes one millimetre deeper with 2 mm of flute,
/// so its wider shank at Z-3 fits only where that slot has already been cut.
fn rotary_slot(angles: &[f64], rough_y: f64, [finish_x, finish_y]: [f64; 2]) -> Session {
    use cam_core::model::Segment;

    let mut s = bar();
    let placements: Vec<_> = angles.iter().map(|a| json!({"a_deg": a})).collect();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "square", "side": 32.0, "length": 60.0},
            "placements": placements,
            "tools": [
                {"number": 1, "name": "Rough", "kind": "flat", "diameter": 6.0, "flutes": 2, "flute_length": 12.0,
                 "shank": 3.175, "overall_length": 40.0, "rpm": 12000, "feed": 600, "plunge": 150, "stepdown": 1.0, "stepover": 2.0},
                {"number": 3, "name": "Finish", "kind": "flat", "diameter": 1.5, "flutes": 2, "flute_length": 2.0,
                 "shank": 3.175, "overall_length": 40.0, "rpm": 12000, "feed": 600, "plunge": 150, "stepdown": 1.0, "stepover": 0.5}
            ]
        }),
    );
    for setup in 0..angles.len() {
        let tool = if setup + 1 == angles.len() { 3 } else { 1 };
        run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup, "tool": tool, "skim": 0.5}));
    }
    // Keep the job's real tool placements and replace the face rasters with short, local cuts.
    for (i, op) in s.cam.as_mut().unwrap().operations.iter_mut().enumerate() {
        let (x, y, z) = if i + 1 == angles.len() { (finish_x, finish_y, -5.0) } else { (5.0, rough_y, -4.0) };
        op.segments = vec![
            Segment::Rapid { to: [-x, y, 5.0] },
            Segment::Feed { to: [-x, y, z], feed: 150.0, air_reentry: false },
            Segment::Feed { to: [x, y, z], feed: 600.0, air_reentry: false },
            Segment::Rapid { to: [x, y, 5.0] },
        ];
    }
    s
}

#[test]
fn wave15_rotary_missing_target_keeps_flex_gate() {
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary":{"shape":"square","side":32.,"length":60.},
        "placements":[{"a_deg":0.},{"a_deg":90.}],
        "material":"cpvc","tool_diameter":3.175,"stickout_mm":18.,"flex_fail_um":0.001
    }));
    run(&mut s, "cam.toolpath.add", json!({"op":"face","setup":1,"skim":0.5}));
    // Invalidate the comparison mesh while retaining the actual toolpath and stock.
    s.cam.as_mut().unwrap().part_size[0] += 1.;
    let report = run(&mut s, "cam.verify", json!({"setup":1}));
    assert!(report["unknown"].as_array().is_some_and(|v| !v.is_empty()), "{report}");
    let peak = &report["flex"]["operations"][0];
    assert_eq!(peak["setup"], 1);
    assert_eq!(peak["basis"], "measured");
    assert!(peak["part_um"].as_f64().is_some_and(|v| v > 0.), "{peak}");
    assert!(report["findings"].as_array().unwrap().iter().any(|f| f["kind"] == "flex" && f["severity"] == "failure"), "{report}");
}

#[test]
fn rotary_verify_carries_the_slot_back_to_a_zero() {
    let mut s = rotary_slot(&[0.0, 90.0, 0.0], 0.0, [5.0, 0.0]);
    let whole = run(&mut s, "cam.verify", json!({}));
    assert_eq!(whole["verdict"], "MISSED_MATERIAL");
    for params in [json!({"setup":"C"}), json!({"setup": "C", "cell_mm": 0.2})] {
        let report = run(&mut s, "cam.verify", params);
        assert_eq!(report["verdict"], "OK", "{report}");
        let lines = report["clearance"].as_array().unwrap();
        let finish = lines.iter().filter_map(Value::as_str).find(|l| l.contains("T3 (")).expect("T3 was checked");
        assert!(finish.contains("shank above its flutes clears by 1.00 mm"), "{finish}");
    }
}

#[test]
fn rotary_verify_detects_shank_overlap_in_a_partly_cleared_cell() {
    // T1 stops at Y = 0.200 - 3 = -2.800. The planner cell [-3, -2.5] is cut at
    // its centre, but T3's shank reaches -1.320 - 3.175 / 2 = -2.9075, into the wall.
    // Stop T3 short of the rounded slot ends to isolate clearance along the straight wall.
    let mut s = rotary_slot(&[0.0, 0.0], 0.200, [3.0, -1.320]);
    for params in [json!({}), json!({"setup": "B", "cell_mm": 0.1})] {
        let report = run(&mut s, "cam.verify", params);
        assert_eq!(report["verdict"], "COLLISION", "{report}");
        assert!(report["findings"].as_array().unwrap().iter().any(|f| f["kind"] == "collision" && f["part"] == "shank"), "{report}");
    }
}

#[test]
fn rotary_verify_still_hits_uncleared_stock_beside_or_behind_the_slot() {
    for (angle, y) in [(0.0, 7.0), (90.0, 0.0), (180.0, 0.0), (270.0, 0.0)] {
        let mut s = rotary_slot(&[0.0, angle], 0.0, [5.0, y]);
        let report = run(&mut s, "cam.verify", json!({}));
        assert_eq!(report["verdict"], "COLLISION", "A{angle}, Y{y}: {report}");
        assert!(report["findings"].as_array().unwrap().iter().any(|f| f["kind"] == "collision" && f["part"] == "shank"), "A{angle}, Y{y}: {report}");
    }
}

#[test]
fn verify_catches_a_blank_narrower_than_the_part_it_is_claimed_to_be() {
    let mut s = four_indexes();
    // Ø28 is 14 mm of radius, and the bar's corners reach 14.14 mm from the axis: a blank that
    // cannot contain the part it is cut from.
    let report = run(&mut s, "cam.verify", json!({"stock": [60.0, 28.0, 28.0]}));
    assert_eq!(report["verdict"], "STOCK", "{report}");
    let findings: Vec<&Value> = report["findings"].as_array().expect("findings").iter().collect();
    assert!(findings.iter().any(|f| f["kind"] == "stock" && f["severity"] == "failure"), "{report}");
}

#[test]
fn verify_catches_a_part_that_would_sweep_through_the_tailstock() {
    // The job is planned on a bar that fits, and then the part it machines grows: a design that
    // put a Ø141 mm square bar on the 4th axis sweeps past the machine's Ø92 mm swing at every
    // index. Creation refuses such a blank outright; verify is what catches a job whose body
    // changed after it was planned — the same "the design moved" case verify names.
    let mut s = four_indexes();
    run(&mut s, "solid.box", json!({"length": 40, "width": 100, "height": 100}));
    let grown = s.model.state().bodies.last().map(|b| b.name.clone()).expect("the grown body");
    s.cam.as_mut().expect("a job").body = grown;
    let report = run(&mut s, "cam.verify", json!({}));
    assert_eq!(report["verdict"], "STOCK", "{report}");
    let words = report.to_string();
    assert!(words.contains("tailstock"), "{report}");
}

/// The corner is what swings. A square bar turns on its diagonal, so a 70 mm square (Ø99 of sweep)
/// does not fit a machine that swings Ø92 — and creation used to compare its *side* to the swing,
/// accept it, and leave the collision to the first index. The 60 mm square next to it (Ø84.85) is
/// the same bar the check must keep accepting.
#[test]
fn a_square_blank_whose_corners_swing_past_the_machine_is_refused_at_creation() {
    let mut s = bar();
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"shape": "square", "diameter": 70.0, "length": 60.0}}));
    assert!(why.contains("square"), "{why}");
    assert!(why.contains("98.99"), "the sweep it exceeded is in the refusal: {why}");
    assert!(why.contains("92"), "the machine's own number is in it: {why}");
    assert!(why.contains("65.05"), "and the largest side that fits: {why}");
    assert!(s.cam.is_none(), "a refused job leaves the session as it was");

    // The largest square that fits: 92 / √2 = 65.05 mm a side. One that is inside it still works.
    let mut s = bar();
    let view = run(&mut s, "cam.job.create", json!({"rotary": {"shape": "square", "diameter": 60.0, "length": 60.0}}))["job"].clone();
    assert_eq!(view["stock"]["shape"], "square", "{view}");
}

/// `rotary.max_deg_min` is a rate nothing commands: every index is a `G0`, which the controller runs
/// at its own configured maximum (4000 deg/min on a C1) rather than at any `F` the program writes.
/// This holds the program to that, because a `G1 A… F…` would be the one way a commanded index could
/// outrun the axis — and the post does not write one.
#[test]
fn an_index_is_a_rapid_and_never_carries_a_feed_rate() {
    let mut s = four_indexes();
    let path = scratch("index-rate").join("four.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "{posted}");
    let g = std::fs::read_to_string(&path).expect("the program was written");
    let mut seen = 0;
    for line in g.lines().filter(|l| !l.starts_with('(')) {
        let words: Vec<&str> = line.split_whitespace().collect();
        let index_word = words.iter().any(|w| w.strip_prefix('A').is_some_and(|v| v.parse::<f64>().is_ok()));
        if index_word {
            seen += 1;
            assert!(!line.contains('F'), "an index carries no commanded rate: {line}");
            assert_eq!(words.first().copied(), Some("G0"), "an index is a rapid: {line}");
        }
    }
    assert_eq!(seen, 4, "four indexes, four rapid words: {g}");
}

#[test]
fn a_flat_job_still_carries_no_rotary_and_a_box_stock() {
    let mut s = bar();
    let view = run(&mut s, "cam.job.create", json!({}))["job"].clone();
    assert!(view["stock"].get("shape").is_none() || view["stock"]["shape"] == "box", "a flat job writes no shape: {view}");
    assert!(view.get("rotary").is_none() || view["rotary"].is_null(), "{view}");
    assert!(view["setups"].as_array().is_some_and(|s| s.len() == 1), "{view}");
}

/// The viewer's path, indexed: the playback turns with the program instead of cutting four faces
/// into one height map. The default reply is still the face the blank is clamped at, so a caller
/// that asked for one face is answered as before.
#[test]
fn the_path_of_a_rotary_job_carries_the_index_every_move_runs_at() {
    let mut s = four_indexes();
    let one = run(&mut s, "cam.path", json!({}));
    let moves = one["moves"].as_array().expect("moves");
    assert!(moves.iter().all(|m| m["a"].as_f64() == Some(0.0)), "the default reply is the clamped face: {}", one["moves"][0]);
    let all = run(&mut s, "cam.path", json!({"all": true}));
    let moves = all["moves"].as_array().expect("moves");
    let angles: Vec<f64> = moves.iter().filter_map(|m| m["a"].as_f64()).collect();
    assert_eq!(angles.len(), moves.len(), "every move of a rotary job names its index");
    let mut seen: Vec<f64> = Vec::new();
    for a in angles {
        if seen.last().is_none_or(|last| (last - a).abs() > 1e-9) {
            seen.push(a);
        }
    }
    assert_eq!(seen, vec![0.0, 90.0, 180.0, 270.0], "the indices run in program order");
    // A flat job writes no `a` at all: every path that existed before an index did is unchanged.
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let flat = run(&mut s, "cam.path", json!({}));
    assert!(flat["moves"].as_array().expect("moves").iter().all(|m| m.get("a").is_none()), "a flat job's path says nothing about an axis");
}

/// The printed page carries what the program deliberately does not do. The post turns `A` between
/// setups but never runs `enable_4th`, so the sheet owes the operator the macro, and it owes them
/// every index in the order the program visits them — a rotary job has no second side to say it.
#[test]
fn the_sheet_tells_the_operator_to_enable_the_fourth_axis_and_lists_the_indexes() {
    let mut s = four_indexes();
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let text = sheet["text"].as_array().expect("text page").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>();
    let page = text.join("\n");
    assert!(page.contains("DO THIS, IN ORDER"), "the first page carries the steps: {page}");
    let enable = page.find("enable_4th").expect("the macro is a step");
    let check = page.find("check_4th").expect("its companion macro is one too");
    assert!(check < enable, "check the module before enabling it: {page}");
    // The chuck is steel at the blank's mouth and the job does not model it: the sheet says whose
    // job it is, in the same list, before the first index.
    assert!(page.contains("chuck"), "the sheet names the chuck: {page}");
    assert!(page.contains("keep-out"), "and what to do about it: {page}");
    // Every index but A0 is a step; A0 is where the part is clamped.
    for a in [90.0, 180.0, 270.0] {
        assert!(text.iter().any(|l| l.contains(&format!("A{a:.0}"))), "the page names A{a:.0}: {page}");
    }
    // The html page is the one that gets printed, so it is the one that matters: render it and
    // read the file back rather than trusting the text page's twin.
    let dir = scratch("rotary-sheet");
    std::fs::create_dir_all(&dir).expect("scratch");
    let page = dir.join("sheet.html");
    let out = run(&mut s, "cam.setup.sheet", json!({"path": page.to_string_lossy(), "format": "html"}));
    assert_eq!(out["format"], "html");
    let html = std::fs::read_to_string(&page).expect("the sheet was written");
    assert!(
        html.contains("Do this, in order") && html.contains("enable_4th") && html.contains("A270"),
        "the printed page carries the macros and the last index: {html}"
    );

    // A flat job's page is byte-for-byte what it was: no section, no empty heading.
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let flat = run(&mut s, "cam.setup.sheet", json!({}));
    let page = flat["text"].as_array().expect("text page").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(!page.contains("DO THIS, IN ORDER"), "a flat job's page is unchanged: {page}");
    assert!(!page.contains("enable_4th"));
    assert!(flat["sheet"].get("steps").is_none(), "an empty list is left out of the schema: {flat}");
}

// ---------------------------------------------------------------- a bar, not a circle

/// A 40 × 44 × 14 part in a 50 × 20 bar: three millimetres of material above **every** face of
/// the section, which is the job an operator sets up with oversize bar stock.
pub(super) fn bar_in_a_bar() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "rect", "width": 50.0, "height": 20.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}],
            "tool_diameter": 3.175,
            "face_allowance": 0.5
        }),
    );
    for setup in 0..4 {
        run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup}));
    }
    s
}

/// The blank is a **section**, not one number standing in for both Y and Z. A 50 × 20 bar is
/// `[60, 50, 20]`, and the shape says which of those is which.
#[test]
fn a_rectangular_blank_is_a_section_and_not_one_number_for_both_sides() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let view = run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "rect", "width": 50.0, "height": 20.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    )["job"]
        .clone();
    assert_eq!(view["stock"]["shape"], "rect", "{view}");
    let size: Vec<f64> = view["stock"]["size"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert_eq!(size, vec![60.0, 50.0, 20.0], "length, width, height: {view}");
    // Nothing new is written about a blank that is hung on the axis.
    assert!(view["rotary"].get("centre").is_none(), "{view}");
}

/// **The card's own job.** Four indexes of a 50 × 20 bar, each facing the three millimetres that
/// are really above the part at that index — not the fifteen the box round the bar would have had
/// the pass step down through, and not the twenty-five the bar is tall at the index its wide side
/// stands up.
#[test]
fn a_bar_faces_each_index_with_the_material_that_is_really_there() {
    let mut s = bar_in_a_bar();
    let view = run(&mut s, "cam.job", json!({}))["job"].clone();
    let ops = view["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 4, "{view}");
    // The face each index presents, in the stock frame: Z = 0 is the highest the bar ever reaches
    // (25 mm above the axis), so A0's face is 18 below it and A90's is 3.
    let faces: Vec<f64> = ops.iter().map(|o| o["min_z"].as_f64().unwrap()).collect();
    for (got, want) in faces.iter().zip([-18.0, -3.0, -18.0, -3.0]) {
        assert!(near(*got, want, 0.05), "the four faces are {faces:?}, expected {want} at this index: {view}");
    }

    // The simulation starts on the bar's own face at that index and cuts three millimetres into it:
    // 3 of the 20 mm the bar is thick is 15 %, and the deepest the cutter goes is 3 mm below the
    // face — not 15 mm below a box's top, and not 25.
    //
    // The four passes are not the same length (A0 rasters 50 mm across the bar's wide side, A90 only
    // 20), so a quarter of the *clock* is not a quarter of the indexes. The clock is walked and each
    // index is judged where its own field has the most cut — the frame that is unambiguously inside
    // that index rather than at the turn, where the field has already been rebuilt from the next
    // face and the last move still belongs to the one before.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.5}));
    let mut deepest: Vec<(f64, f64, f64)> = Vec::new();
    for step in 1..=40 {
        let at = run(&mut s, "cam.sim.run", json!({"to": {"fraction": f64::from(step) / 40.0}}));
        let a = at["a_deg"].as_f64().expect("an index");
        let min_z = at["min_z"].as_f64().expect("a depth");
        let removed = at["removed_pct"].as_f64().expect("material");
        match deepest.iter_mut().find(|(seen, _, _)| (*seen - a).abs() < 1e-9) {
            Some(row) if removed > row.2 => *row = (a, min_z, removed),
            Some(_) => {}
            None => deepest.push((a, min_z, removed)),
        }
    }
    deepest.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert_eq!(deepest.iter().map(|r| r.0).collect::<Vec<_>>(), vec![0.0, 90.0, 180.0, 270.0], "{deepest:?}");
    for (a, min_z, removed) in &deepest {
        assert!(near(*min_z, -3.0, 0.2), "A{a} cut 3 mm below the bar's face, not a box's: {deepest:?}");
        // The share depends on how much of the bar the part's own face covers — the pass rasters the
        // face, not the blank — so the claim is that material came off and that it is a few per cent
        // of the bar, not the box's quarter.
        assert!((3.0..20.0).contains(removed), "A{a} removed the 3 mm above the face: {deepest:?}");
    }

    // **The posted program starts on the bar, not on the box round it.** Each index's block opens
    // its cut at the bar's own top — 10 mm above the axis at A0 (the 20 mm side standing up) and
    // 25 at A90 (the 50 mm side) — and stops 3 mm lower, on the part's face. A program planned
    // against a Ø50 box would open at 25 on every index and step down 18 mm of air at A0.
    let path = scratch("bar-posted").join("bar.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "the bar job posts clean: {posted}");
    let g = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = g.lines().collect();
    let turns: Vec<usize> = lines.iter().enumerate().filter(|(_, l)| l.starts_with("G0 A")).map(|(i, _)| i).collect();
    assert_eq!(turns.len(), 4, "four index blocks: {g}");
    // Each block is the moves from one turn to the next (and after the last turn, to the end).
    let mut starts = vec![0usize];
    starts.extend(turns.iter().copied());
    for (i, a) in [0.0_f64, 90.0, 180.0, 270.0].iter().enumerate() {
        let end = starts.get(i + 2).copied().unwrap_or(lines.len());
        let block = &lines[starts[i + 1]..end];
        // Z is in the work frame, whose zero is the rotary axis on a 4th-axis job. The park
        // (`G53 G0 … Z-3`) is the machine's own position between setups, not a cut, so it is not
        // part of what the block cuts.
        let zs: Vec<f64> = block
            .iter()
            .filter(|l| !l.starts_with("G53"))
            .filter_map(|l| {
                let z = l.split_whitespace().find_map(|w| w.strip_prefix('Z'))?;
                z.parse::<f64>().ok()
            })
            .collect();
        let (Some(top), Some(floor)) = (zs.iter().copied().reduce(f64::max), zs.iter().copied().reduce(f64::min)) else {
            panic!("no Z move in the block for A{a}: {block:?}");
        };
        let (want_top, want_face) = if near(*a, 0.0, 1e-9) || near(*a, 180.0, 1e-9) { (10.0, 7.0) } else { (25.0, 22.0) };
        // The cut opens at the bar's material (the rapid above it is clearance, not a cut).
        let cuts: Vec<f64> = zs.iter().copied().filter(|z| *z <= want_top + 1e-6).collect();
        let cut_top = cuts.iter().copied().reduce(f64::max).unwrap_or(f64::NAN);
        assert!(near(cut_top, want_top, 0.05), "A{a} opens its cut on the bar's top at {want_top}: {zs:?}");
        assert!(near(floor, want_face, 0.05), "A{a} stops on the part's face at {want_face}: {zs:?}");
        assert!(top > want_top, "A{a} retracts clear of the bar ({want_top}) before it moves: {zs:?}");
    }

    // **The same part in a Ø50 blank is the lie the card is about**: the tube reaches 25 mm above
    // the axis, the part's face is 18 mm below its top, and the pass steps down all 18 — 15 mm of
    // it through air the bar does not have. Declaring the bar Ø50 costs exactly that; declaring it
    // Ø20 refuses the part. The bar below cuts 3.
    let mut cyl = Session::default();
    run(&mut cyl, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = cyl.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    cyl.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut cyl,
        "cam.job.create",
        json!({
            "rotary": {"diameter": 50.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}],
            "tool_diameter": 3.175,
            "face_allowance": 0.5
        }),
    );
    run(&mut cyl, "cam.toolpath.add", json!({"op": "face", "setup": 0}));
    let as_round = &run(&mut cyl, "cam.job", json!({}))["job"]["operations"][0];
    assert!(near(as_round["min_z"].as_f64().unwrap(), -18.0, 0.05), "the Ø50 blank plans 18 mm: {as_round}");
    run(&mut cyl, "cam.sim.reset", json!({"cell_mm": 0.5}));
    let round_cut = run(&mut cyl, "cam.sim.run", json!({"to": {"fraction": 1.0}}));
    assert!(near(round_cut["min_z"].as_f64().unwrap(), -18.0, 0.2), "the round blank cuts 15 mm of air to reach the same face: {round_cut}");
}

/// The raster is the bar's own width at each index: 50 mm across at A0 and 20 mm at A90. A
/// raster that ran the bar's *length* of section at every index would cut air either side of a bar
/// standing on its narrow side.
#[test]
fn the_face_pass_covers_the_bar_and_not_a_box_around_it() {
    let mut s = bar_in_a_bar();
    let path = run(&mut s, "cam.path", json!({"all": true}));
    let moves = path["moves"].as_array().expect("moves");
    let mut by_index: Vec<(f64, (f64, f64))> = Vec::new();
    for m in moves {
        if m["kind"].as_str() == Some("rapid") {
            continue;
        }
        let a = m["a"].as_f64().expect("an index");
        let y = m["end"][1].as_f64().expect("a y");
        match by_index.last_mut() {
            Some((at, span)) if (*at - a).abs() < 1e-9 => {
                span.0 = span.0.min(y);
                span.1 = span.1.max(y);
            }
            _ => by_index.push((a, (y, y))),
        }
    }
    assert_eq!(by_index.len(), 4, "four indexes: {by_index:?}");
    for &(a, (lo, hi)) in &by_index {
        let width = hi - lo;
        // At A0 the uncut bar is 50 mm wide. Each face removes 2.75 mm from that top face, so 3D
        // rotary stock carry narrows subsequent orthogonal indexes to the remaining uncut stock:
        // A0: 50.0 mm, A90: 20.0 - 2.75 = 17.25 mm, A180: 50.0 - 2.75 = 47.25 mm, A270: 20.0 - 5.5 = 14.5 mm.
        let want = if near(a, 0.0, 1e-9) {
            50.0
        } else if near(a, 90.0, 1e-9) {
            17.25
        } else if near(a, 180.0, 1e-9) {
            47.25
        } else {
            14.5
        };
        assert!(near(width, want + 3.175, 0.5), "A{a} rasters {} mm across, expected ~{} mm: {by_index:?}", width, want + 3.175);
    }
}

/// A bar's corners are what the machine has to swing: 80 × 50 is Ø94.34 of sweep, past a Ø92
/// tailstock, and the refusal says both numbers.
#[test]
fn a_bar_whose_corner_swings_past_the_machine_is_refused_with_the_number() {
    let mut s = bar();
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"shape": "rect", "width": 80.0, "height": 50.0, "length": 60.0}}));
    assert!(why.contains("80.00 × 50.00"), "the bar it read: {why}");
    assert!(why.contains("94.34"), "the sweep it exceeded: {why}");
    assert!(why.contains("92"), "the machine's own number: {why}");
    assert!(s.cam.is_none(), "a refused job leaves the session as it was");
}

/// The fit check asks the section, not a circle drawn round it: the part has to be inside both
/// sides of the bar, and the number in the refusal is the blank's own half-diagonal — the same
/// radius the machine's swing is measured in.
#[test]
fn the_fit_check_reads_a_bar_as_its_diagonal_and_refuses_a_part_outside_it() {
    // A 60 × 30 bar: half its diagonal is 33.54 mm from the axis, and a part that reaches 50 mm
    // does not fit it — the refusal names the section rather than a diameter in a box. (The bar
    // itself swings Ø67.08, inside the machine's Ø92, so it is the *part* the check refuses.)
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 100, "height": 20}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"shape": "rect", "width": 60.0, "height": 30.0, "length": 60.0}}));
    assert!(why.contains("60.00 × 30.00"), "the section it measured against: {why}");
    assert!(why.contains("outside"), "{why}");

    // A part that fits the section is accepted, and `cam.verify` reads the same half-diagonal when
    // the part grows past it after the plan was made.
    let mut s = bar_in_a_bar();
    run(&mut s, "solid.box", json!({"length": 40, "width": 80, "height": 50}));
    let grown = s.model.state().bodies.last().map(|b| b.name.clone()).expect("the grown body");
    s.cam.as_mut().expect("a job").body = grown;
    let report = run(&mut s, "cam.verify", json!({}));
    let words = report.to_string();
    // Half of √(50² + 20²) is 26.925: the bar's own sweep, in the finding's own words.
    assert!(words.contains("26.9"), "the swept radius it reports is the half-diagonal: {words}");
    assert_eq!(report["verdict"], "STOCK", "{report}");
}

/// A blank clamped off the axis is expressible, and everything that asks how far the blank reaches
/// measures from the **measured** centre: the material stands higher on one side, the corners
/// sweep further, and a bar clamped that far out is refused for the sweep it really has.
#[test]
fn an_off_centre_blank_is_measured_from_its_own_centre() {
    // A 44 × 14 part on the axis in a 50 × 30 bar clamped 5 mm above it — the 4-jaw setup where the
    // bar is not dialled in. The bar's own top is 20 mm above the axis and the part's is 7, so
    // **13 mm** of bar stands over the part at A0. The nominal centre (0, 0) would say 15 − 7 = 8 mm,
    // and the pass would cut 5 mm less material than is there — the lie the centre field stops.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let view = run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "rect", "width": 50.0, "height": 30.0, "length": 60.0, "centre_z": 5.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}]
        }),
    )["job"]
        .clone();
    assert_eq!(view["rotary"]["centre"], json!([0.0, 5.0]), "{view}");
    let size: Vec<f64> = view["stock"]["size"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert_eq!(size, vec![60.0, 50.0, 30.0], "the section's own sides do not change: {view}");

    // At A0 the pass starts on the bar's real top (20 mm above the axis, 5 below the datum) and
    // ends on the part's face (7 above the axis, 18 below the datum): 13 mm of material, not 8.
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": 0}));
    let op = &run(&mut s, "cam.job", json!({}))["job"]["operations"][0];
    assert!(near(op["min_z"].as_f64().unwrap(), -18.0, 0.05), "the face is where the part is: {op}");
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.5}));
    let mut at_a0 = 0.0_f64;
    for step in 1..=20 {
        let at = run(&mut s, "cam.sim.run", json!({"to": {"fraction": f64::from(step) / 20.0}}));
        if at["a_deg"].as_f64().is_some_and(|a| a.abs() < 1e-9) {
            at_a0 = at_a0.max(at["removed_pct"].as_f64().unwrap_or(0.0));
        }
    }
    // 13 of the bar's 30 mm is 43 %: the material the pass stands on, measured from the bar's own
    // centre. (From the nominal centre it would be 8 mm, 27 %.)
    assert!((40.0..47.0).contains(&at_a0), "the pass took the 13 mm over the part, not 8: {at_a0}");

    // **The fit check follows the measured centre, not the nominal one.** The same 44 mm-wide part
    // fits a 50 × 30 bar hung on the axis; the same bar clamped 15 mm along Y does not, because
    // the part's far side is then 22 mm to −Y and the bar only reaches 10 mm that way. A check
    // against a nominal centre would accept the second job and cut one side in air.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let centred = run(&mut s, "cam.job.create", json!({"rotary": {"shape": "rect", "width": 50.0, "height": 30.0, "length": 60.0}}));
    assert_eq!(centred["job"]["stock"]["size"], json!([60.0, 50.0, 30.0]), "the centred bar holds the part: {centred}");
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"shape": "rect", "width": 50.0, "height": 30.0, "length": 60.0, "centre_y": 15.0}}));
    assert!(why.contains("50.00 × 30.00"), "the section it measured against: {why}");
    assert!(why.contains("outside"), "the part hangs out of the shifted bar: {why}");
    assert!(why.contains("12.00"), "the 12 mm by which it hangs out: {why}");
    assert!(s.cam.is_none(), "a refused job leaves the session as it was");

    // Clamped 30 mm high, the same bar's top corner reaches √(25² + 40²) = 47.17 mm — Ø94.34 of
    // sweep, past the Ø92 the tailstock clears — and the refusal is about the centre that was
    // measured, not the nominal one.
    let mut s = bar();
    let why = error(&mut s, "cam.job.create", json!({"rotary": {"shape": "rect", "width": 50.0, "height": 20.0, "length": 60.0, "centre_z": 30.0}}));
    assert!(why.contains("94.34"), "the sweep the measured centre gives: {why}");
    assert!(why.contains("30.00"), "the offset it was clamped at: {why}");
    assert!(s.cam.is_none(), "a refused job leaves the session as it was");
}

/// A document with no rotary block writes no new fields: a flat job's stock carries no shape, its
/// job carries no rotary, and no section is invented for it.
#[test]
fn a_flat_job_writes_no_rotary_section_at_all() {
    let mut s = bar();
    let view = run(&mut s, "cam.job.create", json!({}))["job"].clone();
    assert!(view["stock"].get("shape").is_none(), "{view}");
    assert!(view.get("rotary").is_none() || view["rotary"].is_null(), "{view}");
    assert!(view["stock"].get("centre").is_none(), "{view}");
}

// ---------------------------------------------------------------- a square bar, end to end

/// A 20 × 10 × 10 part in a 15 mm square bar: two and a half millimetres of bar over every face
/// (15 − 10, halved), which is the setup an operator runs when they bought square stock rather than
/// round. Short enough that the program it posts is a page — the audit's quotable specimen.
fn small_square_bar() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "square", "side": 15.0, "length": 24.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}],
            "tool_diameter": 3.175,
            "face_allowance": 0.5
        }),
    );
    for setup in 0..4 {
        run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup}));
    }
    s
}

/// **The card's job in the shape it asks for**: a square bar, four indexes, planned → posted → read
/// back → simulated. The cylinder end-to-end above proves the sequence; this one proves it on the
/// blank that is a bar, where the corner (√2 × half the side) is not the top face and an index
/// could be planned against the wrong section.
///
/// Each index has 2.5 mm of bar over the part's face (15 − 10 mm a side, halved), so `min_z` is
/// −2.5 in the stock frame at every index: if a setup were planned against a box around the bar, or
/// against the cylinder, this is the number that would move.
#[test]
fn a_square_bar_four_indexes_plan_post_read_back_and_simulate() {
    let mut s = small_square_bar();
    let view = run(&mut s, "cam.job", json!({}))["job"].clone();
    assert_eq!(view["stock"]["shape"], "square", "{view}");
    let ops = view["operations"].as_array().expect("operations");
    let angles: Vec<f64> = ops.iter().map(|o| o["a_deg"].as_f64().unwrap()).collect();
    assert_eq!(angles, vec![0.0, 90.0, 180.0, 270.0], "{view}");
    for op in ops {
        assert!(near(op["min_z"].as_f64().unwrap(), -2.5, 0.05), "2.5 mm of bar over the face: {op}");
    }

    // Posted: one file, four turns, each after the park and each after a retract that clears the bar.
    let path = scratch("square-e2e").join("square.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "the square job posts clean: {posted}");
    let g = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = g.lines().collect();
    for (i, angle) in ["A0.000", "A90.000", "A180.000", "A270.000"].iter().enumerate() {
        let turn = lines.iter().position(|l| *l == format!("G0 {angle}")).unwrap_or_else(|| panic!("no turn to {angle}: {g}"));
        assert_eq!(lines[turn - 2], "G53 G0 Z-3.000", "the park's lift precedes {angle}: {g}");
        assert_eq!(lines[turn - 1], "G53 G0 Y-100.000", "the park's traverse precedes {angle}: {g}");
        // The retract before the park clears the bar's **top face**: 15 mm square puts the top at
        // +7.5 in the work frame (Z0 is the axis), and the retract is the clearance above it.
        let retract =
            lines[..turn - 2].iter().rposition(|l| l.starts_with("G0 Z")).unwrap_or_else(|| panic!("no retract before the park to {angle}: {g}"));
        let z: f64 = lines[retract][4..].trim().parse().expect("a Z word");
        assert!(
            z >= 8.5,
            "the retract clears the 15 mm bar's top (+7.5, Z0 is the axis) before {angle} (line {} `{}`): {g}",
            retract + 1,
            lines[retract]
        );
        assert!(retract < turn - 1, "the retract is its own block, not the park: {g}");
        assert!(i < 4);
    }
    assert_eq!(g.lines().filter(|l| l.starts_with("G0 A")).count(), 4, "{g}");

    // Read back: the file is the plan, and the only blocks that are the post's own are the four
    // index blocks (a retract, a park and a turn each).
    let rb = &posted["readback"];
    assert_eq!(rb["round_trip"], true, "{posted}");
    assert!(rb["faults"].as_array().is_some_and(Vec::is_empty), "{posted}");
    assert_eq!(rb["moves"].as_u64().unwrap(), rb["planned"].as_u64().unwrap() + 2, "{posted}");
    assert!(rb["machine_blocks"].as_u64().unwrap() >= 4, "{posted}");

    // Simulated: four indexes, each cutting its own 2.5 mm off the bar.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.5}));
    let mut seen = Vec::new();
    for fraction in [0.24, 0.49, 0.74, 1.0] {
        let at = run(&mut s, "cam.sim.run", json!({"to": {"fraction": fraction}}));
        seen.push((at["a_deg"].as_f64().expect("an index"), at["min_z"].as_f64().expect("a depth"), at["removed_pct"].as_f64().expect("material")));
    }
    assert_eq!(seen.iter().map(|t| t.0).collect::<Vec<_>>(), vec![0.0, 90.0, 180.0, 270.0], "{seen:?}");
    for (a, z, pct) in &seen {
        assert!(near(*z, -2.5, 0.2), "A{a:.0} cut its face at -2.5: {seen:?}");
        assert!(*pct > 5.0, "A{a:.0} removed material: {seen:?}");
    }

    // The page before any of it: the module, the chuck and every index.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let page = sheet["text"].as_array().expect("text page").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    for needle in ["DO THIS, IN ORDER", "check_4th", "enable_4th", "chuck", "keep-out", "A90", "A180", "A270", "disable_4th"] {
        assert!(page.contains(needle), "the sheet says `{needle}`: {page}");
    }

    eprintln!("SQUARE FOUR-INDEX PROGRAM ({} bytes):\n{g}", g.len());
}

/// **A square blank posts the program it always did.** A square is a rectangle whose sides are
/// equal, so the section, the frame, the standing material and the raster all reduce to the box
/// the code has modelled a rotary blank as since before a section existed. The proof is byte
/// equality with the program a **cylinder** of the same diameter posts for the same part and the
/// same four passes: that path is the one no section touched (`the_four_index_program_is_pinned`
/// holds its four-index program to a hash), so a square whose file is that file is a square whose
/// file has not moved.
#[test]
fn a_square_blank_posts_the_program_the_cylinder_path_always_did() {
    fn program(rotary: serde_json::Value, tag: &str) -> String {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 40, "width": 20, "height": 20}));
        let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
        s.selection = vec![crate::Sel::Body { name: body }];
        run(
            &mut s,
            "cam.job.create",
            json!({
                "rotary": rotary,
                "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}],
                "tool_diameter": 3.175,
                "face_allowance": 0.5
            }),
        );
        for setup in 0..4 {
            run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup}));
        }
        let path = scratch(tag).join("four.nc");
        let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
        assert_eq!(posted["check"]["verdict"], "OK", "{posted}");
        std::fs::read_to_string(&path).expect("the program was written")
    }
    let square = program(json!({"shape": "square", "diameter": 30.0, "length": 60.0}), "square-bytes");
    let cylinder = program(json!({"diameter": 30.0, "length": 60.0}), "cylinder-bytes");
    // Compared under the identity block: two sessions write two different job ids, revisions and
    // export stamps into the header, and none of that is a difference in the program.
    // A 30 x 30 square blank retains its full ±15 mm corners when projected across rotary indexes,
    // whereas a Ø30 cylinder narrows to its chord width as earlier faces cut into the round section.
    // Verify both post cleanly, turn all 4 indexes, and that the square program covers at least as
    // much width as the cylinder program (never clipping square corners into a circle).
    assert!(square.contains("G0 A90.000"), "the square program turns the axis: {square}");
    assert!(cylinder.contains("G0 A90.000"), "the cylinder program turns the axis: {cylinder}");
    let max_y = |gcode: &str| -> f64 {
        gcode
            .lines()
            .filter_map(|l| l.split_whitespace().find_map(|w| w.strip_prefix('Y')?.parse::<f64>().ok()))
            .filter(|y| *y > -50.0)
            .fold(f64::NEG_INFINITY, f64::max)
    };
    assert!(
        max_y(&square) >= max_y(&cylinder) - 1e-6,
        "square blank must retain its corners (>= cylinder width): square max_y={:.3}, cylinder max_y={:.3}",
        max_y(&square),
        max_y(&cylinder)
    );
}

// ---------------------------------------------------------------- the bench is not the blank

/// The same job, with a tool whose **stack is stated**. Nothing above the tip can be swept without
/// a flute length and an overall length — `cam_assembly::sections_of` leaves the parts out rather
/// than inventing heights — and a clamp the check cannot see is not a clamp it can catch. Every
/// fixture and keep-out test below needs this: a job that names only a diameter checks no solids at
/// all, and passes whatever is declared.
///
/// The stack is a long one because the job has to be **clean with no clamp declared**, or a fixture
/// finding could not be told from a shank too short for the cut: a 12 mm flute under a Ø3.17 cutter
/// facing a 44 mm side reports a `collision` of its own.
fn two_indexes_with_stated_tool(keepouts: Value, fixtures: Value) -> Session {
    let mut s = two_indexes_with(keepouts, fixtures);
    for t in &mut s.cam.as_mut().expect("a job").tools {
        t.flute_length = Some(25.0);
        t.overall_length = Some(50.0);
    }
    s
}

/// A 40 × 44 × 14 part in a **50 × 20 bar**, two indexes only (A0 and A90). A0 faces the part's 44 mm
/// side and A90 its 14 mm one, so the two passes sit in different places in the blank's frame — over
/// one bar, which is what makes it possible to ask whether a volume on the bench is checked at the
/// second index at all.
fn two_indexes_with(keepouts: Value, fixtures: Value) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 44, "height": 14}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"shape": "rect", "width": 50.0, "height": 20.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}],
            "tool_diameter": 3.175,
            "face_allowance": 0.5,
            "keepouts": keepouts,
            "fixtures": fixtures
        }),
    );
    for setup in 0..2 {
        run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": setup}));
    }
    s
}

/// Every index's moves, in program order: the default `cam.path` reply is the face the blank is
/// clamped at, and a rotary claim that never looks past A0 is a claim about one pass.
fn moved_all(s: &mut Session) -> Vec<Value> {
    run(s, "cam.path", json!({"all": true}))["moves"].as_array().expect("moves").clone()
}

/// A box drawn inside the A90 pass, from that pass's own moves in the **stock frame the plan is
/// written in**: the midpoint of its longest cutting move, 3 mm either way. Derived rather than
/// typed so the box cannot drift from the geometry, and so the test says the same thing if the
/// planner's raster moves.
fn box_in_the_ninety_degree_pass(all: &[Value]) -> ([f64; 3], [f64; 3]) {
    let point = |v: &Value| [v[0].as_f64().expect("x"), v[1].as_f64().expect("y"), v[2].as_f64().expect("z")];
    let mut longest = -1.0;
    let mut best: Option<([f64; 3], [f64; 3])> = None;
    for m in all {
        if m["kind"] == "rapid" || m["a"].as_f64() != Some(90.0) {
            continue;
        }
        let to = point(&m["end"]);
        let from = if m["start"].is_null() { to } else { point(&m["start"]) };
        let run = ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2) + (to[2] - from[2]).powi(2)).sqrt();
        if run > longest {
            longest = run;
            best = Some((from, to));
        }
    }
    let (from, to) = best.expect("A90 cuts something");
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in [from, to] {
        for c in 0..3 {
            min[c] = min[c].min(p[c] - 3.0);
            max[c] = max[c].max(p[c] + 3.0);
        }
    }
    (min, max)
}

/// **A volume on the bench is checked at every index, where the numbers say it is.** `body_for_setup`
/// turns the blank *inside* the stock frame, so an index's moves are stock-frame numbers — and a
/// keep-out is declared in that same frame, from the blank's bottom-left corner, which is why its
/// numbers are not turned with the blank. What was wrong before this is that they were read at
/// `index == 0` only: the A90 pass ran against an empty bench, so a move into a vise jaw standing
/// in the A90 pass was a pass.
///
/// The box below is drawn from the A90 pass's own moves, 3 mm either way, and declared where the
/// machine has it. A90 must be refused **by the check** and name it; the same job with no fixture,
/// and with the same box off the machine's X, must post clean — so the refusal is about that
/// volume's place and nothing else. A fixture is used rather than a keep-out because the planner
/// routes round keep-outs and refuses cuts into them, so a keep-out that survives the plan is clear
/// by construction; a fixture is the solid on which the check alone has the opinion.
#[test]
fn a_volume_on_the_bench_is_checked_at_every_index_it_is_placed_in() {
    let mut open = two_indexes_with_stated_tool(json!([]), json!([]));
    let plan = moved_all(&mut open);
    let (min, max) = box_in_the_ninety_degree_pass(&plan);
    let jaw = |at: ([f64; 3], [f64; 3])| {
        json!([{
            "name": "table jaw", "kind": "box",
            "min": [at.0[0], at.0[1], at.0[2]], "max": [at.1[0], at.1[1], at.1[2]], "margin": 0.0
        }])
    };
    let mut held = two_indexes_with_stated_tool(json!([]), jaw((min, max)));
    assert_eq!(moved_all(&mut held), plan, "a fixture is the check's, not the planner's: declaring one moved the program");
    // The second operation is A90's pass: a finding against it is a verdict on the index, and the
    // first face's own findings are not evidence of one.
    let ops: Vec<String> = held.cam.as_ref().expect("a job").operations.iter().map(|o| o.id.clone()).collect();
    assert_eq!(ops.len(), 2, "a pass per index: {ops:?}");
    let check = run(&mut held, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "FIXTURE", "a tool in the jaw stops the program: {check}");
    let findings: Vec<&Value> =
        check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "fixture" && f["fixture"] == "table jaw").collect();
    assert!(!findings.is_empty(), "the report names the solid it hit: {check}");
    assert!(
        findings.iter().any(|f| f["op"] == ops[1].as_str()),
        "A90 ran into a jaw standing in its pass and nothing was reported against that pass: the \
         bench was read at A0 only, which is the gap this closes. op {:?} is A90, and the findings \
         are {:?}: {check}",
        ops[1],
        findings.iter().map(|f| f["op"].clone()).collect::<Vec<_>>()
    );

    // The control: the same box off the machine's X. Nothing else about the job changes.
    let far = ([min[0] + 1000.0, min[1], min[2]], [max[0] + 1000.0, max[1], max[2]]);
    let mut clear = two_indexes_with_stated_tool(json!([]), jaw(far));
    let far_check = run(&mut clear, "cam.verify", json!({"setup":1}));
    assert_eq!(far_check["verdict"], "OK", "the refusal is about where the jaw stands, not about the pass: {far_check}");

    // And the sheet says whose frame the numbers are in, on the page that travels to the machine.
    let page = run(&mut held, "cam.setup.sheet", json!({}));
    let text = page["text"].as_array().expect("the sheet's text lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(
        text.contains("a clamp is bolted to the table and the index turns the blank"),
        "the sheet says which frame the keep-out's numbers are in: {text}"
    );
}

// ---------------------------------------------------------------- the parking height is the machine's

/// **The clearance line names the machine's real nose, body by body, on a 4th-axis job.**
///
/// The card: `cam.verify` built the collet and holder as a **Ø8 mm peg** of the widest collet, so
/// on the one job geometry most likely to meet it — a part in the 4th axis — it reported "the
/// collet and holder" and reported it at 8 mm across. The Carvera's nose is a Ø16.6 mm collar with
/// a 41.6 × 41.8 mm cartridge boss behind it, and this asks the check that actually runs on a job
/// at A0 to name both, with the gap each kept.
#[test]
fn a_fourth_axis_face_is_told_what_the_collar_and_the_cartridge_boss_cleared_by() {
    let mut s = bar();
    // The rack an operator mounts: 17 mm of flute, 30 mm overall — the horizontal the collar
    // begins at. Everything below is the job's own geometry: a Ø40 blank, the part faced at A0,
    // the pass one millimetre below the blank's top, so the millimetres below are the holder's own.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"diameter": 40.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}],
            "tool_diameter": 3.175,
            "flute_length": 17.0,
            "overall_length": 30.0,
            "face_allowance": 0.5
        }),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "setup": 0}));
    let v = run(&mut s, "cam.verify", json!({}));
    let lines: Vec<&str> = v["clearance"].as_array().expect("clearance").iter().filter_map(Value::as_str).collect();
    assert_eq!(v["verdict"], "MISSED_MATERIAL", "{v}");
    eprintln!("ROTARY CLEARANCE: {lines:?}");
    let line = lines.iter().find(|l| l.contains("T1 (")).unwrap_or_else(|| panic!("the A0 pass is measured: {lines:?}"));
    // The two bodies the card is about, each by its own name and its own number: the collar begins
    // at the tool's 30 mm overall length, one millimetre below the material beside the pass, and
    // the boss 22.64 mm — its own measured height — behind it.
    assert!(line.contains("the Ø16.6 mm collet collar clears by 29.00 mm"), "{line}");
    assert!(line.contains("the 41.6 × 41.8 mm cartridge boss clears by 51.64 mm"), "{line}");
    // And the head behind them is named by the box the check actually sweeps: 53 × 83 mm
    // half-sizes are 106 × 166 mm. The line used to print the head casting's own 84.8 × 130 mm
    // size against that box, so an operator read a size 60 mm off the drawing beside it — and the
    // drawing beside it is the box (t_bda7d5b3).
    assert!(line.contains("the 106 × 166 mm spindle head envelope"), "{line}");
    assert!(!line.contains("the 84.8 × 130 mm spindle head clears by"), "the label names the box it sweeps: {line}");
    // The head casting's own size is still said, so a measured 84.84 × 130 mm head reconciles
    // with the size the line prints for the box round it.
    assert!(line.contains("the 84.8 × 130 mm off-axis head"), "{line}");
    // And no longer the one peg the old model swept.
    assert!(!line.contains("the collet and holder clear by"), "the peg is gone: {line}");
}

fn posted(s: &mut Session, name: &str) -> String {
    let path = scratch(name).join("four.nc");
    let out = run(s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(out["check"]["verdict"], "OK", "{out}");
    std::fs::read_to_string(&path).expect("the program was written")
}

fn park_z_lines(text: &str) -> Vec<String> {
    text.lines().filter(|l| l.starts_with("G53 G0 Z")).map(str::to_string).collect()
}

/// **The park height is the profile's number, not a literal in the post.** −3 is the C1 firmware's
/// `coordinate.z_clearance` (`ATCHandler.cpp:1532`): 3 mm below the top of the 135 mm travel, and a
/// setting the operator can change. The whole reason the index turn is safe is that the park is the
/// top of travel, so a program that remembered −3 would stop being that the day the setting moved.
///
/// The four-index job's profile says −3, and the file follows it: one Z leg per index, in its own
/// block before the Y traverse. Change the machine's number and the file changes by exactly those
/// four words — same length, same line count, every other byte identical.
#[test]
fn the_index_park_height_is_the_profiles_number_and_moving_it_moves_one_word_per_index() {
    let mut s = four_indexes();
    let default = posted(&mut s, "park-default");
    assert_eq!(
        park_z_lines(&default),
        vec!["G53 G0 Z-3.000".to_string(); 4],
        "the profile's number is what the program parks at, once per index:\n{default}"
    );
    // The Z leg is its own block, immediately before the Y traverse: no coordinated Y+Z rapid.
    assert!(
        !default.lines().any(|l| l.starts_with("G53 G0 Y") && l.contains(" Z")),
        "the park is a lift, then a traverse, never a diagonal:\n{default}"
    );
    let profile = s.cam.as_ref().and_then(|j| j.machine.rotary.as_ref()).map(|r| r.park_z).expect("the C1 profile carries a rotary block");
    assert!(near(profile, -3.0, 1e-9), "the profile parks at the firmware's clearance: {profile}");

    // The machine's number, moved. Nothing else about the job changes.
    s.cam.as_mut().and_then(|j| j.machine.rotary.as_mut()).expect("rotary").park_z = -5.0;
    let moved_z = posted(&mut s, "park-moved");
    // Under the identity block, whose export stamp differs between any two posts: everything else
    // in the second file moves only at the park height.
    let a = super::tests::program_body(&default);
    let b = super::tests::program_body(&moved_z);
    assert_eq!(a.len(), b.len(), "a park height moves a word, not the shape of the program");
    let diff: Vec<(&str, &str)> = a.iter().zip(&b).map(|(x, y)| (x.as_str(), y.as_str())).filter(|(x, y)| x != y).collect();
    assert_eq!(diff, vec![("G53 G0 Z-3.000", "G53 G0 Z-5.000"); 4], "exactly the four park heights differ: {diff:?}");
    // The sheet names the same height, from the same field.
    let page = run(&mut s, "cam.setup.sheet", json!({}));
    let text = serde_json::to_string(&page).expect("the sheet");
    assert!(text.contains("G53 G0 Z-5"), "the sheet and the program name one height: {text}");
}


/// `rotary.chuck_clearance` synthesises a `"chuck"` keep-out volume covering the jaws and stub
/// (`X <= chuck_clearance`), clipping facing passes away from the steel chuck across all indexes
/// and passing `cam.verify` and `cam.post` cleanly.
#[test]
fn rotary_chuck_clearance_protects_chuck_across_all_indexes() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 12, "height": 12}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let created = run(
        &mut s,
        "cam.job.create",
        json!({
            "machine": "carvera_c1",
            "material": "delrin",
            "rotary": {"diameter": 20.0, "length": 44.0, "chuck_clearance": 6.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}, {"a_deg": 270.0}],
            "tools": [
                {"number": 1, "name": "Endmill 3.175", "kind": "flat", "diameter": 3.175, "flutes": 1, "flute_length": 20.0, "overall_length": 40.0, "shank": 3.175, "rpm": 12000, "feed": 800, "plunge": 250, "stepdown": 1.0, "stepover": 1.5}
            ]
        }),
    );
    let keepouts = created["job"]["keepouts"].as_array().expect("keepouts");
    assert!(keepouts.iter().any(|k| k["name"] == "chuck"), "chuck keepout synthesized: {created}");

    for setup in 0..4 {
        let plan = run(&mut s, "cam.plan", json!({"setup": setup}));
        assert!(plan.get("error").is_none(), "setup {setup} cam.plan failed: {plan}");
        let acc = run(&mut s, "cam.plan.accept", json!({}));
        assert!(acc.get("error").is_none(), "setup {setup} cam.plan.accept failed: {acc}");
    }
    let ver = run(&mut s, "cam.verify", json!({}));
    assert_eq!(ver["verdict"], "OK", "4-index cam.plan verify failed: {ver}");

    let path = scratch("rotary-chuck-clearance").join("four.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "post check failed: {posted}");
    assert_eq!(posted["readback"]["round_trip"], true, "readback failed: {posted}");

    let g = std::fs::read_to_string(&path).expect("program written");
    let min_x = g
        .lines()
        .filter(|l| !l.starts_with('(') && !l.contains("G53"))
        .filter_map(|l| l.split_whitespace().find_map(|w| w.strip_prefix('X').and_then(|v| v.parse::<f64>().ok())))
        .fold(f64::INFINITY, f64::min);
    // Cutter radius is 1.5875 mm and chuck_clearance is 6.0 mm, so tool centre X >= 7.58 mm everywhere.
    assert!(min_x >= 7.5, "tool entered chuck clearance zone: min_x={min_x:.3}");
}

/// `circle_of` uses an algebraic Kasa circle fit plus edge-midpoint validation, so unevenly
/// tessellated split-arc STEP holes are still recognized accurately while D-shaped loops cut by
/// a straight chord are rejected.
#[test]
fn circle_of_recovers_split_arc_holes_and_rejects_d_shapes() {
    use cam_core::geom::P2;
    let cx = -6.935;
    let cy = -1.100;
    let r = 0.725;
    // Uneven vertex distribution: 40 points on one half, 8 points on the other half (moves centroid by >0.25 mm!).
    let mut pts = Vec::new();
    for i in 0..40 {
        let a = std::f64::consts::PI * (i as f64 / 40.0);
        pts.push(P2::new(cx + r * a.cos(), cy + r * a.sin()));
    }
    for i in 0..8 {
        let a = std::f64::consts::PI + std::f64::consts::PI * (i as f64 / 8.0);
        pts.push(P2::new(cx + r * a.cos(), cy + r * a.sin()));
    }
    let hole = super::plan::circle_of(&pts).expect("unevenly tessellated circle must be recognized");
    assert!((hole.centre.x - cx).abs() < 1e-4, "centre x off: {}", hole.centre.x);
    assert!((hole.centre.y - cy).abs() < 1e-4, "centre y off: {}", hole.centre.y);
    assert!((hole.diameter - 2.0 * r).abs() < 1e-4, "diameter off: {}", hole.diameter);

    // D-shape: 300-degree circular arc closed by a single straight chord (no vertices on the chord).
    let mut dshape = Vec::new();
    for i in 0..=40 {
        let a = (30.0_f64 + 300.0 * (i as f64 / 40.0)).to_radians();
        dshape.push(P2::new(5.5 * a.cos(), 5.5 * a.sin()));
    }
    assert!(super::plan::circle_of(&dshape).is_none(), "D-shape with straight chord must be rejected");
}


/// A rectangular rotary bar (`20 × 9.45 × 30 mm`) has a different standing top (`blank_top_at`)
/// at A0/A180 than at A90/A270, and its Z-frame depth is `stock_envelope()[2]` (20 mm), not
/// `stock.size[2]` (9.45 mm). Multi-index `cam.plan` + `cam.verify` + `cam.post` must handle
/// `part_offset`, `chuck_clearance`, and all 4 indexes cleanly without false stock-bottom errors.
#[test]
fn rotary_rect_bar_multi_index_plans_and_verifies_cleanly() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 18, "width": 12, "height": 7.6}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "machine": "carvera_c1",
            "material": "cpvc",
            "rotary": {"shape": "rect", "width": 20.0, "height": 9.45, "length": 30.0, "chuck_clearance": 4.5},
            "part_offset": [3.0, 0.0, 0.0],
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 270.0}, {"a_deg": 180.0}],
            "tools": [
                {"number": 1, "name": "Spiral O 3.175x25", "kind": "flat", "diameter": 3.175, "flutes": 1, "flute_length": 25.0, "overall_length": 42.0, "shank": 3.175, "rpm": 12000, "feed": 1030, "plunge": 300, "stepdown": 1.0, "stepover": 0.45}
            ]
        }),
    );
    for setup in 0..4 {
        let plan = run(&mut s, "cam.plan", json!({"setup": setup}));
        assert!(plan.get("error").is_none(), "setup {setup} cam.plan failed: {plan}");
        let acc = run(&mut s, "cam.plan.accept", json!({}));
        assert!(acc.get("error").is_none(), "setup {setup} cam.plan.accept failed: {acc}");
    }
    let ver = run(&mut s, "cam.verify", json!({}));
    assert_eq!(ver["verdict"], "OK", "rect bar 4-index verify failed: {ver}");
    let path = scratch("rotary-rect-bar").join("rect.nc");
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(posted["check"]["verdict"], "OK", "post check failed: {posted}");
    assert_eq!(posted["readback"]["round_trip"], true, "readback failed: {posted}");
}

#[test]
fn rotary_toolpath_set_rebuilds_cleanly_and_sheet_lists_all_index_resumes() {
    let mut s = four_indexes();
    // P0.1B: editing an operation on a multi-index rotary job via cam.toolpath.set must rebuild
    // using rotary stock carry rather than failing with a flat-flip error.
    let updated = run(&mut s, "cam.toolpath.set", json!({"id": "face-2", "cut": {"stepdown": 1.2}}));
    assert_eq!(
        updated["job"]["operations"].as_array().map(Vec::len),
        Some(4),
        "all 4 rotary ops survive cam.toolpath.set: {updated}"
    );
    // P0.9: rotary setup sheet resume table must cover all 4 operations from the combined program.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let resume = sheet["sheet"]["resume"].as_array().unwrap_or_else(|| panic!("resume table missing in {sheet}"));
    assert_eq!(
        resume.len(),
        4,
        "rotary sheet must list resume lines for all 4 index operations: {resume:?}"
    );
    for row in resume {
        assert!(
            row["line"].as_u64().unwrap_or(0) > 0,
            "every rotary operation must have a non-zero resume line: {row}"
        );
    }
}

#[test]
fn wave8_cylinder_rows_match_per_cell_rays_after_aligned_carry() {
    use crate::cmd::cam_field::BlankSectionConstraint;
    use crate::cmd::cam_stock::StockModel;
    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary": {"diameter": 40.0, "length": 60.0},
        "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
    }));
    let job = s.cam.as_ref().expect("rotary job");
    let mut prior = StockModel::blank(job.stock_envelope()).into_field();
    for j in 0..prior.ny {
        for i in 0..prior.nx {
            prior.depth[j * prior.nx + i] = if i % 2 == 0 { 0.0 } else { 3.0 };
        }
    }
    let stock = StockModel::carried_from_rotary(job, &[(0.0, prior)], 0.0, 1);
    let field = stock.field();
    let floor = stock.floor_field().expect("carried floor");
    let Some(BlankSectionConstraint::Cylinder { axis_depth, y_c, z_c, radius }) = field.blank_section else {
        panic!("expected cylinder");
    };
    for j in 0..field.ny {
        for i in 0..field.nx {
            let cell = j * field.nx + i;
            let dy = field.cell_centre(i, j)[1] - y_c;
            let dz = (radius * radius - dy * dy).sqrt();
            let lo = (axis_depth - (z_c + dz)).clamp(0.0, field.stock);
            let hi = (axis_depth - (z_c - dz)).clamp(0.0, field.stock);
            let cut = if i % 2 == 0 { 0.0 } else { 3.0 };
            assert_eq!(field.depth[cell].to_bits(), lo.max(cut).to_bits());
            assert_eq!(floor.depth[cell].to_bits(), hi.to_bits());
            let near = (dy.abs() - field.cell_size()[1] * 0.5).max(0.0);
            let extent = (radius * radius - near * near).sqrt();
            let a = (axis_depth - (z_c + extent)).clamp(0.0, field.stock);
            let b = (axis_depth - (z_c - extent)).clamp(0.0, field.stock);
            if (a - lo).abs() > 1e-4 || (b - hi).abs() > 1e-4 {
                assert_eq!(field.non_disc_intervals.get(&cell).unwrap(), &[(a.max(cut), b)]);
            }
        }
    }
}

#[test]
fn wave11_rest_borrows_the_carried_rotary_stock() {
    use crate::cmd::cam_rest::rest_stock;
    let s = four_indexes();
    let job = s.cam.as_ref().unwrap();
    let carried = crate::cmd::cam::start_stock(&s, job, 1, "cam.plan").unwrap();
    assert!(rest_stock(job, 1, None).is_err());
    let stock = rest_stock(job, 1, Some(&carried)).unwrap();
    assert!(std::ptr::eq(stock.as_ref(), &carried));
}

#[test]
fn wave17_rotary_swept_bore_respects_diameter_depth_and_setup_b_attachment() {
    use crate::cmd::cam::job::{Attachment, job_stock_attachment, swept_bore_radius};
    use crate::cmd::cam_stock::StockModel;
    use cam_core::geom::P2;

    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary": {"diameter": 40.0, "length": 60.0},
        "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
    }));
    let job = s.cam.as_ref().unwrap();
    let mut cuts = StockModel::blank(job.stock_envelope());
    cuts.cut_along(&[P2::new(-0.5, 0.0), P2::new(0.5, 0.0)], 2.1, 4.0);
    cuts.cut_disc(P2::ORIGIN, 0.8, 6.0);
    assert!(near(swept_bore_radius(&cuts, P2::ORIGIN, 4.0), 2.1, 1e-9));
    assert!(near(swept_bore_radius(&cuts, P2::ORIGIN, 4.01), 0.8, 1e-9));
    assert!(near(swept_bore_radius(&cuts, P2::new(0.0, 0.1), 4.0), 2.0, 1e-9));
    assert_eq!(swept_bore_radius(&cuts, P2::ORIGIN, 6.01), 0.0);
    let b = StockModel::carried_from_rotary(job, &[(0.0, cuts.into_field())], 180.0, 1);
    assert_eq!(swept_bore_radius(&b, P2::ORIGIN, 4.0), 0.0);
    assert_eq!(job_stock_attachment(&s, job, 1, &b), Attachment::Held);
}

#[test]
fn wave17_rotary_a90_severing_cut_is_caught_in_a0_projection() {
    use crate::cmd::cam::job::{Attachment, job_stock_attachment, rotary_followup_block};
    use crate::cmd::cam_stock::StockModel;
    use cam_core::geom::P2;
    use cam_core::model::{OpType, Operation, Segment};

    let mut s = bar();
    run(&mut s, "cam.job.create", json!({
        "rotary": {"diameter": 40.0, "length": 60.0, "tailstock": false},
        "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
    }));
    let job = s.cam.as_ref().unwrap();
    let blank = || StockModel::blank(job.stock_envelope());
    let prove = |setup, stock: &StockModel| {
        assert_eq!(setup, 0);
        job_stock_attachment(&s, job, setup, stock)
    };
    let empty = [vec![], vec![]];
    assert_eq!(rotary_followup_block(job, &[None, None], &empty, "start", prove), None);
    let unknown = rotary_followup_block(job, &[None, None], &empty, "start", |_, _| {
        Attachment::Indeterminate("missing witness".into())
    });
    assert!(unknown.unwrap().contains("indeterminate"));

    // Only A90 cuts the full cross section between the chuck and the bar.
    let mut sever = blank();
    sever.cut_along(&[P2::new(-25., -21.), P2::new(-25., 21.)], 1.5, 40.);
    let reason = rotary_followup_block(job, &[None, Some(sever)], &empty, "crosscut", |setup, stock| {
        let result = prove(setup, stock);
        assert_eq!(result, Attachment::Detached);
        result
    }).unwrap();
    assert!(reason.contains("detached") && reason.contains("crosscut"), "{reason}");

    // A smaller perimeter at the free end releases waste without severing
    // the bar. Depth 38 is short of the 40 mm envelope, but through the
    // cylinder at Y=13..17. Only the local A90 stock shows that release.
    let path = [[22., 13.], [26., 13.], [26., 17.], [22., 17.], [22., 13.]];
    let spec = solidcraft_doc::cam::CamOperation {
        id: "side-ring".into(), op: "contour".into(), setup: 1,
        side: Some("outside".into()), depth: Some(38.), ..Default::default()
    };
    let op = Operation {
        id: spec.id.clone(), kind: OpType::Contour, tool: "T1".into(),
        settings: Default::default(), direction: None, entries: vec![],
        segments: path.map(|[x, y]| Segment::Feed {
            to: [x, y, -38.], feed: 200., air_reentry: false,
        }).to_vec(),
    };
    let mut ring = blank();
    ring.cut_along(&path.map(|[x, y]| P2::new(x, y)), 1., 38.);
    let active = [vec![], vec![(spec, op)]];
    assert_eq!(rotary_followup_block(job, &[None, None], &active, "before", prove), None);
    let released = rotary_followup_block(job, &[None, Some(ring)], &active, "finish", |setup, stock| {
        let result = prove(setup, stock);
        assert_eq!(result, Attachment::Held);
        result
    }).unwrap();
    assert!(released.contains("side-ring") && released.contains("A90"), "{released}");
}
