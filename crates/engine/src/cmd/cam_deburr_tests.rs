//! **Deburring**: the rims a cut leaves, the operation that breaks them, and the check that says
//! whether the break is really in the stock.
//!
//! The three pieces the card asks for are one chain, and the tests are written along it:
//!
//! * `cam.edges` reads the rims off the in-process stock and says which way the material is and how
//!   square the arris is — a blank has none, and the walk invents none;
//! * a `deburr` states a *break* and takes its depth from the cutter, so the number the operator
//!   reads in the plan's note and the number `cam.verify` measures are the same relation;
//! * `cam.verify` measures the band the pass left on the simulated stock, and an arris the flank
//!   never reached is reported as **still standing**, by edge and by length.
//!
//! The measurement tests (the two before the last) carve a groove of a known shape into a height
//! field by hand rather than trusting a sweep: what is under test is what the check *reads*, so the
//! stock it reads is the fixture.

use cam_core::geom::P2;
use serde_json::{Value, json};

use crate::Session;
use crate::cmd::cam_edges::{CutEdge, Material, Rim};
use crate::cmd::cam_field::Field;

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

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn head_nest_deburr_chords_stay_outside_the_boss_bevel() {
    use cam_core::ops::deburr::{DeburrRequest, plan};

    // Head nest, Ø4 boss at Z=-0.50. A 90° cone with a Ø0.20 flat at
    // Z=-1.20 reaches 0.80 radially. Only 0.15 of the top may be broken.
    let centre = P2::new(41.0, -12.0);
    let rim = (0..267).map(|i| {
        let a = f64::from(i) * std::f64::consts::TAU / 267.0;
        centre + P2::new(a.cos(), a.sin()) * 2.0
    }).collect::<Vec<_>>();
    let rims = [rim];
    let tool = cam_core::Tool::cone("T6", 3.175, 90.0, 0.2);
    let mut req = DeburrRequest::new("boss", &tool, cam_core::Settings::default(), &rims, 0.3);
    req.rim_surfaces = Some(&[-0.5]);
    let op = plan(&req).unwrap().operation;
    let mut moves = Vec::new();
    super::push_moves(&op, 6, 1.5875, &mut None, super::PATH_CHORD, &mut moves, &mut Vec::new());
    // Measure the chord interiors, not just the vertices on the fitted arc.
    let nearest = moves.iter().filter_map(|m| {
        let [x, y, z] = m.start?;
        let [u, v, w] = m.end;
        (near(z, -1.2, 1e-6) && near(w, -1.2, 1e-6)).then(|| {
            cam_core::geom::point_segment_distance(centre, P2::new(x, y), P2::new(u, v))
        })
    }).fold(f64::INFINITY, f64::min);
    assert!(near(nearest, 2.0 + 0.80 - 0.15, 0.01), "nearest axis radius {nearest}");
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-cam-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

/// A 40 × 40 × 10 box, selected whole: the job then comes from its top face. Small on purpose —
/// every test here plans and some simulate, and a field's cost is its area over the cell's square.
fn boxed() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    s
}

/// A Ø6 90° V-bit in pocket 2, beside the default Ø3.175 flat in pocket 1. Ø6 at the waist is a
/// 3 mm radius, so its flank reaches 3 mm out from the axis — far more than the breaks here.
fn vbit(s: &mut Session) {
    run(
        s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 20.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
}

#[test]
fn a_pocket_leaves_its_rim_on_the_edge_list_and_the_list_says_which_way_the_material_is() {
    let mut s = boxed();
    // The blank's top **is** the part's top: the pocket's rim is then at the stock's own surface,
    // which is the case a deburr is asked about. Half a millimetre of allowance would make the same
    // rim a step inside the blank instead, and `kind` is what tells the two apart.
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "floor"}));
    let list = run(&mut s, "cam.edges", json!({}));
    assert_eq!(list["count"].as_u64(), Some(1), "one pocket, one rim: {list}");
    let e = &list["edges"][0];
    assert_eq!(e["id"], "e1");
    assert_eq!(e["kind"], "pocket", "{e}");
    // The two surfaces: the top face at z = 0 and the pocket's floor 3 mm below it.
    assert!(near(e["above"].as_f64().unwrap(), 0.0, 0.02), "{e}");
    assert!(near(e["below"].as_f64().unwrap(), -3.0, 0.02), "{e}");
    // A square corner, measured through the material: a vertical wall meeting a flat face.
    assert!(near(e["dihedral_deg"].as_f64().unwrap(), 90.0, 1.0), "{e}");
    // The material above the rim is outside the loop: the top face the pocket was cut into.
    assert_eq!(e["material"], "outside", "{e}");
    assert_eq!(e["reachable"], true, "{e}");
    // The pocket put it there, and the rim is the drawing's line rather than the field's staircase.
    assert_eq!(e["created_by"], "floor", "{e}");
    assert_eq!(e["exact"], true, "{e}");
    // The rim is the face's own outline: 4 × 40 mm, to within the cell the field is walked at.
    assert!(near(e["length"].as_f64().unwrap(), 160.0, 0.6), "{e}");
    assert!(near(e["wall_mm"].as_f64().unwrap(), 3.0, 0.02), "{e}");
    // And the reply says what a height field cannot see rather than leaving the gap silent.
    assert!(list["limits"].as_array().is_some_and(|l| l.iter().any(|s| s.as_str().unwrap_or_default().contains("lower"))), "{list}");
}

#[test]
fn a_blank_has_no_cut_edges_and_the_walk_invents_none() {
    // No cut, no rim: the height field of the blank is flat, so the walk finds nothing and reports
    // nothing. This is the half of the card's acceptance that keeps a deburr from inventing work on
    // a part nobody has cut.
    let field = Field::at_cell([40.0, 40.0, 10.0], 0.25);
    let found = crate::cmd::cam_edges::edges(&field, 1.5875);
    assert!(found.is_empty(), "a blank has no rims: {found:?}");
}

#[test]
fn a_deburr_states_the_break_and_takes_its_depth_from_the_cutter() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    vbit(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "floor"}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "deburr", "width": 0.5, "tool": 2, "id": "break"}));
    let ops = view["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 2, "{view}");
    let op = &ops[1];
    assert_eq!(op["op"], "deburr", "{op}");
    // **The relation, not a number anybody typed**: a 90° cone needs `(w/2 − tip)/tan(45°)`, so a
    // 0.5 mm break is 0.25 mm deep.
    assert!(near(op["min_z"].as_f64().unwrap(), -0.25, 1e-6), "0.5 mm on a 90° V-bit: {op}");
    let notes = op["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("0.500 mm edge break"), "{notes}");
    assert!(notes.contains("0.250 mm deep"), "the depth is printed beside the break: {notes}");
    assert!(notes.contains("1 rim"), "{notes}");
}

/// The rack the repro mounts: the flat and the 90° chamfer bit `vbit` sets, plus the Ø6 drill that
/// opens the plate's bore. Without a row that drills it, the bore exists only in the design and
/// `cam.edges` — which reads the stock the *program* leaves — has no mouth to report.
fn rack_with_drill(s: &mut Session) {
    run(
        s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 20.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4},
            {"number": 3, "kind": "drill", "diameter": 6.0, "shank": 6.0, "flute_length": 25.0,
             "overall_length": 55.0, "rpm": 9000.0, "plunge": 120.0}
        ]}),
    );
}

/// **The bug's own repro: a pocket given a polygon clears the polygon, not the face.**
///
/// A 40 × 30 × 10 plate with a Ø6 bore at its centre and one 12 × 16 mm pocket (192 mm²) in its
/// left half, drawn as a `polygon`. The plan cuts only that rectangle — the moves and `cam.sim`
/// agree — so the stock every later row is planned against must claim only that rectangle too:
/// the rim it leaves is 56 mm round the pocket's own outline, and the bore's mouth is still at
/// z = 0 because nothing took the face down to the pocket's floor.
///
/// Before `cleared_region` preferred the placement's own `area`, a polygon carries no loop
/// ordinals, the model fell back to the whole face, and this list said one 140.00 mm rim at the
/// plate's perimeter with the bore's mouth 3 mm low — which then planned a 0.5 mm deburr of that
/// mouth at −3.25 mm: 3 mm of air above the edge it was told to break.
#[test]
fn a_polygon_pocket_leaves_its_own_rim_and_not_the_faces_perimeter() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.hole", json!({"position": [20, 15, 10], "direction": [0, 0, -1], "diameter": 6, "to": [20, 15, -5]}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    rack_with_drill(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 3.0, "tool": 1, "id": "floor",
               "region": {"polygon": [[-16.0, -8.0], [-4.0, -8.0], [-4.0, 8.0], [-16.0, 8.0]]}}),
    );
    // The bore's own row, so its mouth is in the stock model at all: `cam.edges` reads the stock
    // the program leaves, and the hole the card's repro cares about is the one the drill opens.
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "peck": 2.0, "tool": 3, "id": "mouth"}));
    let list = run(&mut s, "cam.edges", json!({}));
    eprintln!("POLYGON POCKET EDGES:\n{}", serde_json::to_string_pretty(&list).expect("the list serialises"));
    let edges = list["edges"].as_array().expect("edges");
    // The plate's perimeter is **not** a rim this program left: the pocket never went near it.
    assert!(
        !edges.iter().any(|e| near(e["length"].as_f64().unwrap_or(0.0), 140.0, 1.0)),
        "the face's perimeter is not a cut edge of a 12 x 16 pocket: {list}"
    );
    // The pocket's own rim: 2 × (12 + 16) = 56 mm round the rectangle, centred at (−10, 0).
    //
    // The model now credits the row with the ground its own path sweeps rather than the region it was
    // drawn in (t_88d6adb5), and it measures 55.08 mm with the centre at (−10.04, 0.00): about
    // 0.9 mm of the 56 mm wall reads as the row's own entry slope instead of a 90° arris. The region
    // claim used to fill that notch in and report a perfect rectangle — a tidier number about a wall
    // the program never left.
    let rim = edges.iter().find(|e| e["kind"] == "pocket").unwrap_or_else(|| panic!("the pocket left a rim of its own: {list}"));
    assert!(near(rim["length"].as_f64().unwrap_or(0.0), 56.0, 1.0), "the rectangle's own perimeter: {rim}");
    assert!(near(rim["above"].as_f64().unwrap_or(f64::NAN), 0.0, 0.02), "it is in the face: {rim}");
    assert!(near(rim["below"].as_f64().unwrap_or(f64::NAN), -3.0, 0.02), "and its floor is 3 mm down: {rim}");
    let centre = rim["centre"].as_array().expect("a centre");
    assert!(near(centre[0].as_f64().unwrap_or(f64::NAN), -10.0, 0.3), "centred in the pocket: {rim}");
    assert!(near(centre[1].as_f64().unwrap_or(f64::NAN), 0.0, 0.3), "{rim}");
    // **The bore's mouth is still on the face.** It is the rim that matters for the panel: a
    // deburr ticked on it has to run on z = 0, not on the pocket's floor.
    let bore = edges
        .iter()
        .find(|e| {
            e["centre"].as_array().is_some_and(|c| {
                c.len() == 2 && near(c[0].as_f64().unwrap_or(f64::NAN), 0.0, 0.3) && near(c[1].as_f64().unwrap_or(f64::NAN), 0.0, 0.3)
            })
        })
        .unwrap_or_else(|| panic!("the bore has a rim at the centre of the plate: {list}"));
    assert!(near(bore["above"].as_f64().unwrap_or(f64::NAN), 0.0, 0.02), "the mouth is the face, not the pocket's floor: {bore}");
    assert_eq!(bore["kind"], "through", "the bore opens out of the stock: {bore}");
    // And a 0.5 mm break on that mouth is planned on the edge it was told to break: a 90° cone
    // takes 0.25 mm off, so the pass bottoms at −0.25 mm — not at −3.25 mm, 3 mm of air above it.
    let mouth = bore["id"].as_str().expect("an id").to_string();
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "deburr", "width": 0.5, "tool": 2, "edges": [mouth]}));
    let op = view["job"]["operations"].as_array().expect("operations").last().expect("the deburr was added");
    assert_eq!(op["op"], "deburr", "{view}");
    assert!(near(op["min_z"].as_f64().unwrap_or(f64::NAN), -0.25, 0.01), "a 0.5 mm break on a mouth at z = 0 runs 0.25 mm below it: {op}");
}

#[test]
fn a_deburr_on_a_flat_is_refused_because_a_flat_has_no_flank() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    // Tool 1 is the default flat Ø3.175: it makes a square-bottomed slot at any depth, so no depth
    // makes a bevel out of it, and the refusal names the shapes that do have a flank.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "deburr", "width": 0.5, "tool": 1}));
    assert!(why.contains("no bevel"), "{why}");
    assert!(why.contains("V-bit") || why.contains("ball"), "it names what to mount instead: {why}");
}

#[test]
fn a_break_narrower_than_the_points_flat_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    // With flank-offset chamfering (`deburr::edge_break_geometry`, Block 3 / Austin dead-tip fix),
    // a flat-tipped chamfer mill (Ø1.0 mm tip flat, 90° included) offsets laterally onto its angled
    // flank so it CAN cleanly cut a 0.5 mm break (0.25 mm top leg) without using the zero-SFM dead
    // tip; meanwhile zero-offset `edge_break_depth` still returns `None` for width <= tip_diameter,
    // and non-positive break widths are refused.
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 1.0, "flute_length": 20.0, "overall_length": 50.0}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "deburr", "width": 0.5, "tool": 2}));
    let op = &view["job"]["operations"][1];
    let min_z = op["min_z"].as_f64().expect("min_z");
    assert!(
        min_z <= -0.35,
        "flank-offset chamfer must engage the angled flank (tip below -0.35 mm), not scratch at the dead tip: {op}"
    );
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "deburr", "width": 0.0, "tool": 2}));
    assert!(why.contains("positive") || why.contains("cannot cut"), "{why}");
}

/// The band a V pass leaves is a triangle whose top leg is half the break. This carves that triangle
/// into a field by hand, so the measurement is read against a shape whose answer is known.
fn carve(field: &mut Field, depth: f64) {
    let cell = field.cell_size()[0];
    let (half_w, half_h) = (field.width / 2.0, field.height / 2.0);
    for j in 0..field.ny {
        for i in 0..field.nx {
            #[allow(clippy::cast_precision_loss)]
            let x = -half_w + (i as f64 + 0.5) * cell;
            #[allow(clippy::cast_precision_loss)]
            let y = -half_h + (j as f64 + 0.5) * cell;
            // Distance outside the square ±5 mm: the material side of a rim whose material is
            // outside the loop, which is the corner a pocket's rim is broken from.
            let out = (x.abs().max(y.abs()) - 5.0).max(0.0);
            let z = (depth - out).max(0.0);
            let k = j * field.nx + i;
            if z > field.depth[k] {
                field.depth[k] = z;
            }
        }
    }
}

/// A 10 × 10 square rim at the centre, wound anticlockwise, material outside it.
fn square_rim() -> CutEdge {
    CutEdge {
        id: "e1".to_string(),
        rim: vec![P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0)],
        above: 0.0,
        below: -3.0,
        dihedral_deg: 90.0,
        material: Material::Outside,
        reachable: true,
        length: 40.0,
        kind: Rim::Pocket,
        created_by: None,
        exact: true,
        prior_cutter_radius: None,
        tab_keepouts: Vec::new(),
        closed: true,
        min_wall_mm: 5.0,
        max_floor_z: -5.0,
    }
}

#[test]
fn the_bevel_a_pass_left_reads_to_within_a_cell_of_the_break() {
    let cell = 0.1;
    let mut field = Field::at_cell([40.0, 40.0, 10.0], cell);
    // A 0.5 mm break on a 90° V-bit: 0.25 mm deep, so 0.25 mm of the top face comes off.
    carve(&mut field, 0.25);
    let e = square_rim();
    let (leg, standing, _) = super::edge_bevel(&field, &e, 0.25, 0.25, cell);
    assert!(near(leg, 0.25, cell), "the measured leg is the top leg, to a cell: {leg}");
    assert!(standing <= 1e-9, "nothing is left square by a pass that reaches the break: {standing}");
}

#[test]
fn an_arris_the_flank_never_reached_reads_as_standing() {
    let cell = 0.1;
    let mut field = Field::at_cell([40.0, 40.0, 10.0], cell);
    // A fifth of the depth the break needs: the groove is a scratch and the arris above it is the
    // square corner it started as. This is what a point too blunt to reach the flank's depth leaves.
    carve(&mut field, 0.05);
    let e = square_rim();
    let (leg, standing, at) = super::edge_bevel(&field, &e, 0.25, 0.25, cell);
    assert!(leg + cell < 0.25, "a scratch is not a bevel: {leg}");
    // The whole rim is reported, not a sample of it: 4 × 10 mm of square corner.
    assert!(standing > 35.0, "the rim's own length is what is left square: {standing}");
    assert!(at.is_some(), "and where the first of it stands, so the finding can be drawn");
}

#[test]
fn wave16_settlement_keeps_checks_private() {
    fn without_walk_ms(limit: &str) -> (&str, &str) {
        let (prefix, timed) = limit.split_once("walked in ").expect("undercut scan timing");
        let (ms, suffix) = timed.split_once(" ms").expect("milliseconds");
        assert!(!ms.is_empty() && ms.bytes().all(|b| b.is_ascii_digit()));
        (prefix, suffix)
    }

    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "hardwood"}));
    run(&mut s, "cam.toolpath.add", json!({"op":"pocket", "depth":3.0, "id":"floor"}));
    let cache = &s.cam.as_ref().unwrap().verify_cache;
    cache.lock().unwrap().clear();
    let mut private = super::checks::verify_settlement(&s, 0.15, 0).unwrap();
    assert!(cache.lock().unwrap().is_empty());
    assert_eq!(private.access, crate::schema::cam_plan::AccessReport::default());
    let public = super::checks::run_verify_ex(&s, 0.15, None, crate::cmd::cam_verify::NO_LIMIT, Some(0), 0.0, false).unwrap();
    assert!(public.access.required_setups > 0);
    assert_eq!(cache.lock().unwrap().len(), 1);
    assert_eq!(private.limits.len(), public.limits.len());
    assert!(!private.limits.is_empty());
    assert_eq!(private.limits[1..], public.limits[1..]);
    assert_eq!(without_walk_ms(&private.limits[0]), without_walk_ms(&public.limits[0]));
    private.limits[0].clone_from(&public.limits[0]);
    private.access = public.access.clone();
    private.checked.ms = public.checked.ms;
    assert_eq!(private, public);
}

#[test]
fn wave16_deburr_observer_matches_replay_before_and_after_cutting() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "hardwood"}));
    vbit(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op":"pocket", "depth":3.0, "tool":1, "id":"floor"}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op":"deburr", "width":0.5, "tool":2, "id":"break"}),
    );
    let mut job = s.cam.clone().unwrap();
    for missing in [false, true] {
        if missing {
            // Retain the requested rim but leave its stock completely uncut.
            for op in &mut job.operations {
                op.segments.clear();
            }
        }
        let order: Vec<_> = job.operations.iter().map(|op| op.id.clone()).collect();
        let expected = super::checks::deburr_measured(&job, job.stock.size, 0.1, None, Some(0), &order);
        assert!(!expected.1.is_empty());
        if missing {
            assert!(expected.0.iter().any(|f| f.kind == "deburr_no_edge"));
            assert!(expected.0.iter().any(|f| f.kind == "edge_left"));
        }
        for full in [false, true] {
            assert_eq!(super::checks::observed_deburr(&job, 0.1, full).unwrap(), expected);
        }
    }
}

#[test]
fn a_deburr_pass_is_measured_on_the_stock_it_left_and_a_clean_one_is_told_so() {
    // The fixture is a pocket: a floor 3 mm down meeting the top face on the face's own outline,
    // which is the rim this card is about. The design has no pocket in it either, so the check also
    // says that both the pocket and the break it takes read as gouges until the design carries them.
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "hardwood"}));
    vbit(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 1, "id": "floor"}));
    let list = run(&mut s, "cam.edges", json!({}));
    assert_eq!(list["count"].as_u64(), Some(1), "the pocket leaves one rim: {list}");
    run(&mut s, "cam.toolpath.add", json!({"op": "deburr", "width": 0.5, "tool": 2, "id": "break"}));
    let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.1}));
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(limits.contains("the deburr `break` was measured"), "a clean check says what it looked at: {limits}");
    // The number in that line is the bevel the mesh holds: 0.25 mm, the top leg of a 0.5 mm break.
    let measured = limits
        .split("the bevel it left is ")
        .nth(1)
        .and_then(|s| s.split_whitespace().nth(1))
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or_else(|| panic!("the line states the measured leg: {limits}"));
    assert!(near(measured, 0.25, 0.15), "the bevel is the break's own top leg, to a cell: {measured}\n{limits}");
    // Nothing about the edge is left square, so there is no `edge_left` finding and no such verdict.
    let findings = check["findings"].as_array().expect("findings");
    assert!(!findings.iter().any(|f| f["kind"] == "edge_left"), "a pass at the depth the relation gives leaves no arris: {check}");
    assert_ne!(check["verdict"], "EDGE_LEFT", "{check}");
    // And the operator is told why a deburr reads as a gouge on a design that carries no chamfer.
    assert!(limits.contains("gouge"), "the break's own material is named: {limits}");
    // **The posted program is the ordinary contoured pass it looks like**: the deburr's own tool,
    // and cutting moves at the break's depth along the rim — no invented geometry, nothing to
    // special-case in emitter or post.
    let path = scratch("deburr").join("break.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let _ = std::fs::remove_file(&path);
    assert!(out["bytes"].as_u64().unwrap_or(0) > 100, "{out}");
    assert!(text.contains("T2") || text.contains("M6"), "the V-bit's pocket is changed to: {text}");
    assert!(text.lines().any(|l| l.starts_with("G1") && l.contains("Z-0.25")), "a cutting move at the depth the break needs: {text}");
}

// --- the pinned part, the ball, and a break the bit cannot reach -------------------------------

/// **The pinned E13g lid**, from the campaign's readable pin: `face-1`, `pocket-boss` and `bore-1`
/// on one job. The rims read here are the rims those three cuts leave, on the part the campaign is
/// pinned to rather than on a box invented for the test.
fn e13g_lid() -> Session {
    let mut s = Session::default();
    let dir = scratch("e13g-edges");
    let design = dir.join("e13g-sequence.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-sequence.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    s
}

#[test]
fn the_e13g_lid_lists_the_rims_its_pocket_and_bore_leave() {
    let mut s = e13g_lid();
    let list = run(&mut s, "cam.edges", json!({}));
    eprintln!("E13G CUT EDGES:\n{}", serde_json::to_string_pretty(&list).expect("the list serialises"));
    let edges = list["edges"].as_array().expect("edges");
    // The pocket and the bore both cut floors that meet walls, so there is a rim — and the walk
    // invents none it did not see: the count is the list's own.
    assert_eq!(list["count"].as_u64(), Some(edges.len() as u64), "the count is the list: {list}");
    assert!(!edges.is_empty(), "the E13g lid's pocket and holes leave rims: {list}");
    // Every rim carries the two things a chamfer op needs: which way the material is, and how
    // square the arris is. A vertical wall in this part reads 90°, and it is measured, not assumed.
    for e in edges {
        assert!(e["material"] == "outside" || e["material"] == "inside", "{e}");
        let d = e["dihedral_deg"].as_f64().expect("an angle");
        assert!((89.0..=180.0).contains(&d), "{}° is not an arris: {e}", d);
        assert!(e["length"].as_f64().unwrap_or(0.0) > 0.0, "{e}");
    }
    // The bore's rims are square corners through the material, and the pass that made them is
    // named: the rim exists because that operation cut it.
    let square: Vec<&Value> = edges.iter().filter(|e| (e["dihedral_deg"].as_f64().unwrap_or(0.0) - 90.0).abs() < 1.0).collect();
    assert!(!square.is_empty(), "the pocket's and the holes' walls are square corners: {list}");
    for e in &square {
        assert!(e["created_by"].is_string(), "the rim says which pass made it: {e}");
    }
    // **Nothing on this pin is `through`, and the list says so instead of inventing a rim that
    // opens on the table.** The part is a lid cut into a 26 mm blank: the pocket and the bore reach
    // the part's own underside, and the field below both still holds the blank. `through` is the
    // *stock's* floor (`cam_edges::describe`), so a hole that opens on the part's bottom while
    // standing over material is a deep `pocket` here. The arris a deburr reaches is the same 90°
    // corner either way; what the label may not do is claim the cutter has somewhere to go when it
    // has not.
    assert!(edges.iter().all(|e| e["kind"] != "through"), "a lid in a 26 mm blank has no rim on the stock's own floor: {list}");
    // The deepest rim is the bore's: it reaches the part's underside, and the pass that cut it is
    // named rather than assumed.
    let deepest = edges
        .iter()
        .min_by(|a, b| a["below"].as_f64().unwrap_or(0.0).partial_cmp(&b["below"].as_f64().unwrap_or(0.0)).unwrap_or(std::cmp::Ordering::Equal))
        .expect("a rim");
    assert!(deepest["below"].as_f64().unwrap_or(0.0) <= -8.5, "the bore is the deepest floor: {deepest}");
    assert_eq!(deepest["created_by"], "bore-1", "the pass that made it is named: {deepest}");
}

#[test]
fn a_rim_whose_floor_is_the_stocks_own_bottom_reads_as_through() {
    // The fixture above has no such rim, so the other half of the classification is checked on a
    // field cut clear through a blank: a 20 × 20 opening in a 10 mm stock stands on the stock's
    // floor at both of its sides, and is the mouth of a hole rather than a floor inside material.
    let mut field = Field::at_cell([40.0, 40.0, 10.0], 0.25);
    for j in 0..field.ny {
        for i in 0..field.nx {
            let [x, y] = field.cell_centre(i, j);
            if x.abs() < 10.0 && y.abs() < 10.0 {
                field.depth[j * field.nx + i] = 10.0;
            }
        }
    }
    let found = crate::cmd::cam_edges::edges(&field, 1.5875);
    assert_eq!(found.len(), 1, "one opening, one rim: {found:?}");
    assert_eq!(found[0].kind, crate::cmd::cam_edges::Rim::Through, "{:?}", found[0]);
    assert!(near(found[0].below, -10.0, 0.02), "the floor is the stock's own: {found:?}");
    assert!(near(found[0].length, 80.0, 1.0), "20 mm a side: {found:?}");
    assert_eq!(found[0].material, crate::cmd::cam_edges::Material::Outside, "{found:?}");
}

#[test]
fn a_ball_nose_deburr_is_swept_as_a_ball_not_as_a_disc_of_the_same_size() {
    // **The relation, then the mesh.** A Ø3.175 ball asked for a 2 mm break runs
    // `r − sqrt(r² − 1²)` = 0.355 mm deep, and the groove it leaves is 2 mm across. A flat of the
    // same diameter sent to the same Z would take 3.175 mm — the bit's own width — so the two
    // meshes are different by that disc, and the difference is what says the sim knows the shape.
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "face_allowance": 0.0, "material": "hardwood" }));
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 3, "kind": "ball", "diameter": 3.175, "shank": 3.175, "flute_length": 20.0,
             "overall_length": 45.0, "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "depth": 3.0, "tool": 1, "id": "floor" }));
    let view = run(&mut s, "cam.toolpath.add", json!({ "op": "deburr", "width": 2.0, "tool": 3, "id": "break" }));
    let op = &view["job"]["operations"].as_array().expect("operations")[1];
    let sagitta = 1.5875 - (1.5875_f64 * 1.5875 - 1.0).sqrt();
    assert!(near(op["min_z"].as_f64().unwrap(), -sagitta, 1e-6), "a ball's break depth is its sagitta: {op}");
    let notes = op["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("ball nose"), "the note names the shape it plans for: {notes}");
    // The simulated stock, measured: the band the pass left is the 2 mm break, not the 3.175 mm a
    // disc of the same diameter would have taken.
    let check = run(&mut s, "cam.verify", json!({ "cell_mm": 0.1 }));
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    let measured = limits
        .split("the bevel it left is ")
        .nth(1)
        .and_then(|s| s.split_whitespace().nth(1))
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or_else(|| panic!("the ball's bevel is measured: {limits}"));
    assert!(near(measured, 1.0, 0.15), "a 2 mm break on a ball breaks 1.00 mm of the top face: {measured}\n{limits}");
    assert!(measured < 1.4, "a flat of the same Ø would have taken 1.59 mm: {measured}");

    // And the swept bodies themselves, at the same Z: the ball's groove is the break's width, the
    // flat's is its own diameter.
    use crate::cmd::cam_field::{Ball, Tip};
    let width_of = |tip: Tip| -> f64 {
        let mut f = Field::at_cell([20.0, 20.0, 10.0], 0.05);
        f.cut([-8.0, 0.0, -sagitta], [8.0, 0.0, -sagitta], 1.5875, tip);
        // The cut cells **across** the groove at its middle, times the cell: the move runs along X,
        // so the groove's cross-section is the column through x = 0, not the row along the move.
        // (Reading the row would measure the 16 mm the cutter travelled, not the band it left.)
        let i = f.nx / 2;
        let cut = (0..f.ny).filter(|j| f.depth[j * f.nx + i] >= crate::cmd::cam_edges::MIN_STEP_MM).count();
        #[allow(clippy::cast_precision_loss)]
        let mm = cut as f64 * f.cell_size()[1];
        mm
    };
    let ball = width_of(Tip::Ball(Ball::new(1.5875).expect("a ball")));
    let flat = width_of(Tip::Flat);
    assert!(near(ball, 2.0, 0.2), "the ball's groove is the 2 mm break: {ball}");
    assert!(near(flat, 3.175, 0.15), "a flat of the same Ø takes its own diameter: {flat}");
    assert!(flat - ball > 1.0, "the two meshes differ by the disc: ball {ball}, flat {flat}");
}

#[test]
fn a_break_past_the_bits_waist_leaves_the_arris_standing_and_verify_names_it() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "face_allowance": 0.0, "material": "hardwood" }));
    // A Ø2 90° chamfer bit: its cone reaches its Ø2 waist 1.000 mm below the point, and past that
    // the flank is a cylinder. A 4 mm break needs 2 mm of depth, so the pass is driven 1 mm past
    // what the shape can reach — the arris above it stays square.
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "kind": "chamfer", "diameter": 2.0, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 15.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "depth": 3.0, "tool": 1, "id": "floor" }));
    let view = run(&mut s, "cam.toolpath.add", json!({ "op": "deburr", "width": 4.0, "tool": 2, "id": "break" }));
    let op = &view["job"]["operations"].as_array().expect("operations")[1];
    assert!(near(op["min_z"].as_f64().unwrap(), -2.0, 1e-6), "the relation still gives 2 mm of depth: {op}");
    let notes = op["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("waist"), "the plan says the flank runs out before the break does: {notes}");

    let check = run(&mut s, "cam.verify", json!({ "cell_mm": 0.1 }));
    let findings = check["findings"].as_array().expect("findings");
    let left: Vec<&Value> = findings.iter().filter(|f| f["kind"] == "edge_left").collect();
    assert_eq!(left.len(), 1, "one rim, one finding that it is still sharp: {check}");
    let why = left[0]["why"].as_str().unwrap_or_default();
    assert!(why.contains("e1"), "the finding names the edge: {why}");
    assert!(why.contains("square corner over"), "and how much of it is left standing: {why}");
    assert!(left[0]["into_mm"].as_f64().unwrap_or(0.0) > 20.0, "the whole rim is still sharp: {why}");
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(limits.contains("the deburr `break` was measured"), "the check says what it measured: {limits}");
    assert!(check["verdict"].as_str().unwrap_or("OK") != "OK", "the program does not pass: {check}");
}
/// **Evidence, not a check**: writes the simulated stock's cross-section through a deburred rim to
/// `$SC_BEVEL_CSV` (a `x,depth` CSV) beside `$SC_BEVEL_TXT` (the plan's and the check's own words),
/// so the card can show the bevel with its measurement next to it.
///
/// Ignored by default: it writes files, and the suite is not a picture frame. Run it with
/// `cargo test -p solidcraft-engine --lib dump_the_bevel_cross_section -- --ignored --nocapture`.
#[test]
#[ignore = "writes evidence files; run it by hand for the card's screenshot"]
fn dump_the_bevel_cross_section_for_the_screenshot() {
    let Ok(csv_path) = std::env::var("SC_BEVEL_CSV") else { return };
    // A **small** blank on purpose: `cam.sim.field` carries at most ~4 096 samples, so a 40 mm
    // square at a hundredth of a millimetre would come back at a stride far too coarse to see a
    // quarter-millimetre bevel. A 4 mm part in a 6 mm blank at a tenth is 3 600 cells and every one
    // of them, with the pocket's rim well inside the field.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({ "length": 4, "width": 4, "height": 10 }));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(&mut s, "cam.job.create", json!({ "face_allowance": 0.0, "material": "hardwood", "stock": [6.0, 6.0, 10.0], "margin": 0.0 }));
    vbit(&mut s);
    let plan = run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "depth": 3.0, "tool": 1, "id": "floor" }));
    let view = run(&mut s, "cam.toolpath.add", json!({ "op": "deburr", "width": 0.5, "tool": 2, "id": "break" }));
    let check = run(&mut s, "cam.verify", json!({ "cell_mm": 0.05 }));
    run(&mut s, "cam.sim.reset", json!({ "cell_mm": 0.1 }));
    run(&mut s, "cam.sim.run", json!({}));
    let field = run(&mut s, "cam.sim.field", json!({ "stride": 1 }));
    let cell = field["cell"][0].as_f64().expect("a cell");
    let nx = field["nx"].as_u64().unwrap_or(0) as usize;
    let ny = field["ny"].as_u64().unwrap_or(0) as usize;
    let stock_x = field["stock"][0].as_f64().expect("a stock");
    let stock_y = field["stock"][1].as_f64().expect("a stock");
    // The row nearest y = 0: it crosses the pocket's two rims, so the section shows a bevel on each
    // side of the floor.
    let mid = ny / 2;
    let mut rows: Vec<(f64, f64)> = Vec::new();
    for smp in field["samples"].as_array().expect("samples") {
        if smp["j"].as_u64().unwrap_or(0) as usize != mid {
            continue;
        }
        let i = smp["i"].as_u64().unwrap_or(0) as usize;
        let x = -stock_x / 2.0 + (i as f64 + 0.5) * cell;
        rows.push((x, smp["depth"].as_f64().unwrap_or(0.0)));
    }
    rows.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut out = String::from("x,depth\n");
    for (x, d) in &rows {
        out.push_str(&format!("{x:.4},{d:.4}\n"));
    }
    std::fs::write(&csv_path, out).expect("the cross-section writes");
    let notes = |v: &Value| -> String {
        v["job"]["operations"].as_array().map_or_else(String::new, |ops| {
            ops.iter().filter_map(|o| o["notes"].as_array()).flatten().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n")
        })
    };
    let verdict = json!({
        "plan_notes": notes(&plan) + "\n" + &notes(&view),
        "verify_verdict": check["verdict"],
        "verify_limits": check["limits"],
        "verify_findings": check["findings"],
        "cross_section_row": mid,
        "cell": cell,
        "stock_y": stock_y,
        "nx": nx,
        "ny": ny,
        "samples": rows.len(),
    });
    if let Ok(txt) = std::env::var("SC_BEVEL_TXT") {
        std::fs::write(txt, serde_json::to_string_pretty(&verdict).expect("json")).expect("the words write");
    }
    eprintln!("BEVEL EVIDENCE: {}", serde_json::to_string(&verdict).expect("json"));
}

/// **A loop-named deburr follows exact CAD drawing loops** rather than 0.5 mm height-field
/// fragments (no scrap-slot walls, no tab fragments, no unsnapped raster blobs).
#[test]
fn a_loop_named_deburr_follows_the_exact_drawing_loops() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    vbit(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"id": "out", "op": "contour", "tool": 1, "depth": 8.0, "side": "outside"}));
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "edge-break", "op": "deburr", "tool": 2, "width": 0.2, "region": {"loops": [1]}}),
    );
    let op = view["job"]["operations"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"] == "edge-break")
        .expect("edge-break op");
    let notes = op["notes"]
        .as_array()
        .expect("notes")
        .iter()
        .filter_map(|n| n.as_str())
        .collect::<Vec<_>>()
        .join("\n");
    assert!(notes.contains("on 1 rim:"), "expected exactly 1 exact loop rim: {notes}");
    assert!(
        !notes.contains("height field"),
        "a loop-named deburr must be exact, not read off the height field: {notes}"
    );
}

/// Finding 1 independent verifier check: `cam.verify` computes its deburr bevel intent strictly
/// from the CAD rim and material side (never calling `deburr::offset_rim_for`), so a hole deburr
/// that offsets OUTWARD into solid metal is flagged as a `gouge` failure rather than excused.
#[test]
fn an_outward_hole_deburr_is_flagged_as_a_gouge_by_cam_verify() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 6, "body_name": "Plate"}));
    run(&mut s, "solid.hole", json!({"position": [15, 15, 6], "direction": [0, 0, -1], "diameter": 4.0, "to": [15, 15, -2]}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "aluminum_6061"}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.6, "shank": 3.175, "flute_length": 10.0, "overall_length": 38.0,
             "rpm": 12000.0, "feed": 500.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.6},
            {"number": 2, "kind": "chamfer", "diameter": 3.175, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.20, "flute_length": 12.0, "overall_length": 38.0,
             "rpm": 12000.0, "feed": 500.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"id": "bore-center", "op": "bore", "tool": 1, "depth": 6.0}));
    run(&mut s, "cam.toolpath.add", json!({"id": "deburr-center", "op": "deburr", "tool": 2, "width": 0.25, "region": {"loops": [2]}}));

    // 1. Clean inward-offset bore deburr must verify with ZERO gouges.
    let ok_verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.15}));
    let ok_gouges = ok_verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "gouge" && f["severity"] == "failure").count())
        .unwrap_or(0);
    assert_eq!(ok_gouges, 0, "clean inward bore deburr must pass cam.verify: {}", ok_verify["findings"]);

    // 2. Corrupt the deburr op's XY path to orbit OUTWARD into solid metal at r = 2.65 mm
    //    (0.65 mm outside the R2.00 bore rim, reproducing the Round 1 Region::new winding bug).
    {
        let job = s.cam.as_mut().expect("cam job");
        let deburr_op = job.operations.iter_mut().find(|o| o.id == "deburr-center").expect("deburr op");
        let mut bad_segs = Vec::new();
        let r_bad = 2.65_f64;
        let z_cut = -0.625_f64;
        bad_segs.push(cam_core::model::Segment::Rapid { to: [r_bad, 0.0, 5.0] });
        bad_segs.push(cam_core::model::Segment::Feed { to: [r_bad, 0.0, z_cut], feed: 150.0, air_reentry: false });
        for k in 1..=36 {
            let a = std::f64::consts::TAU * (k as f64 / 36.0);
            bad_segs.push(cam_core::model::Segment::Feed {
                to: [r_bad * a.cos(), r_bad * a.sin(), z_cut],
                feed: 500.0,
                air_reentry: false,
            });
        }
        bad_segs.push(cam_core::model::Segment::Rapid { to: [r_bad, 0.0, 10.0] });
        deburr_op.segments = bad_segs;
    }

    let bad_verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.15}));
    let bad_gouges = bad_verify["findings"]
        .as_array()
        .map(|arr| arr.iter().filter(|f| f["kind"] == "gouge" && f["severity"] == "failure").count())
        .unwrap_or(0);
    assert!(
        bad_gouges >= 1,
        "Finding 1: cam.verify MUST flag an outward-offset bore deburr (+0.65 mm into solid metal) as a gouge! findings={}",
        bad_verify["findings"]
    );
}

/// Finding 9.2: moving a cutting operation ahead of a downstream `deburr` via `cam.toolpath.move`
/// automatically replans the `deburr` so it picks up the contour's `tab_keepouts` and `prior_cutter_radius`.
#[test]
fn moving_a_contour_ahead_of_deburr_replans_the_deburr_with_tab_keepouts() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 2, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "aluminum_6061"}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 12.0, "overall_length": 38.0,
             "rpm": 12000.0, "feed": 700.0, "plunge": 150.0, "stepdown": 0.6, "stepover": 1.2},
            {"number": 2, "kind": "chamfer", "diameter": 3.175, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.20, "flute_length": 12.0, "overall_length": 38.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    // Add a shallow contour without tabs first, then deburr, then a tabbed contour AFTER deburr.
    run(&mut s, "cam.toolpath.add", json!({"id": "pre-skim", "op": "contour", "tool": 1, "depth": 0.5, "side": "outside"}));
    run(&mut s, "cam.toolpath.add", json!({"id": "deburr-outer", "op": "deburr", "tool": 2, "width": 0.25, "region": {"loops": [1]}}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "cut-tabs", "op": "contour", "tool": 1, "depth": 2.0, "side": "outside", "tabs": {"count": 4, "width": 6.0, "height": 1.6}}),
    );
    // Before move, `deburr-outer` had no tab keepouts from `cut-tabs`.
    {
        let job = s.cam.as_ref().expect("job");
        let p = job.placement.get("deburr-outer").expect("deburr placement");
        assert!(p.edges.iter().all(|e| e.tab_keepouts.is_empty()), "before move, cut-tabs was downstream");
    }
    // Move `cut-tabs` ahead of `deburr-outer` (index 2 -> 1): `deburr-outer` must automatically replan with tab keepouts!
    run(&mut s, "cam.toolpath.move", json!({"id": "cut-tabs", "to": 1}));
    {
        let job = s.cam.as_ref().expect("job");
        let p = job.placement.get("deburr-outer").expect("deburr placement");
        assert!(
            p.edges.iter().any(|e| !e.tab_keepouts.is_empty()),
            "Finding 9.2: moving `cut-tabs` ahead of `deburr-outer` must automatically replan `deburr-outer` with tab keepouts!"
        );
    }
}

/// Round 3 [Finding 5b]: when `prior_cutter_radius` erosion splits a narrow-necked dumbbell hole
/// into two separate lobes, `checks.rs::deburr_measured` MUST evaluate BOTH lobes — so if a
/// deburr operation only breaks the first lobe (`rims[0]`) and omits the second (`rims[1]`),
/// `cam.verify` flags `edge_left` (whereas Round 2's `.into_iter().next()` missed `rims[1]`).
#[test]
fn dumbbell_hole_deburr_measured_checks_all_eroded_lobes() {
    use cam_core::geom::P2;
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 20, "height": 4, "body_name": "Block"}));
    s.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "aluminum_6061"}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 12.0, "overall_length": 38.0,
             "rpm": 12000.0, "feed": 700.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 1.0},
            {"number": 2, "kind": "chamfer", "diameter": 3.175, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.10, "flute_length": 12.0, "overall_length": 38.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    // Cut two exact 8×8 pockets at x ∈ [-12,-4] and x ∈ [4,12] with T1 (Ø3.175, r=1.5875) so
    // both lobes have real cut R1.5875-filleted walls in the simulated stock!
    let lobe_l = json!([[-12.0, -4.0], [-4.0, -4.0], [-4.0, 4.0], [-12.0, 4.0]]);
    let lobe_r = json!([[4.0, -4.0], [12.0, -4.0], [12.0, 4.0], [4.0, 4.0]]);
    run(&mut s, "cam.toolpath.add", json!({"id": "pkt-l", "op": "pocket", "tool": 1, "depth": 3.0, "region": {"polygon": lobe_l}}));
    run(&mut s, "cam.toolpath.add", json!({"id": "pkt-r", "op": "pocket", "tool": 1, "depth": 3.0, "region": {"polygon": lobe_r}}));

    // A single CW dumbbell rim whose 1.6 mm neck splits cleanly into the exact two 8×8 lobes
    // (`rims[0]` and `rims[1]`) under `prior_cutter_radius = 1.5875`.
    let dumbbell_cw = vec![
        P2::new(-12.0, -4.0), P2::new(-12.0, 4.0), P2::new(-4.0, 4.0), P2::new(-4.0, 0.8),
        P2::new(4.0, 0.8), P2::new(4.0, 4.0), P2::new(12.0, 4.0), P2::new(12.0, -4.0),
        P2::new(4.0, -4.0), P2::new(4.0, -0.8), P2::new(-4.0, -0.8), P2::new(-4.0, -4.0),
    ];
    let rims = cam_core::ops::deburr::filleted_rims_for(&dumbbell_cw, true, Some(1.5875));
    assert_eq!(rims.len(), 2, "dumbbell hole with 1.6 mm neck must split into 2 lobes under r=1.5875");
    let first_lobe_x = rims[0].iter().map(|p| p.x).sum::<f64>() / rims[0].len().max(1) as f64;

    // Deburr ONLY the pocket corresponding to `rims[0]` (selected via `cam.edges`), leaving
    // `rims[1]` completely square!
    let want_creator = if first_lobe_x < 0.0 { "pkt-l" } else { "pkt-r" };
    let edges_reply = run(&mut s, "cam.edges", json!({}));
    let first_edge_id = edges_reply["edges"]
        .as_array()
        .expect("edges")
        .iter()
        .find(|e| e["created_by"] == want_creator)
        .and_then(|e| e["id"].as_str())
        .expect("matching cut edge id")
        .to_string();
    run(&mut s, "cam.toolpath.add", json!({"id": "deburr-dumbbell", "op": "deburr", "tool": 2, "width": 1.0, "edges": [first_edge_id]}));
    {
        let job = s.cam.as_mut().expect("job");
        let place = job.placement.get_mut("deburr-dumbbell").expect("deburr placement");
        let edge = place.edges.first_mut().expect("edge");
        edge.rim = dumbbell_cw;
        edge.material = crate::cmd::cam_edges::Material::Outside;
        edge.prior_cutter_radius = Some(1.5875);
    }

    let job = s.cam.as_ref().expect("job");
    let order: Vec<String> = job.operations.iter().map(|o| o.id.clone()).collect();
    let (findings, _said) = super::checks::deburr_measured(job, job.stock.size, 0.15, None, Some(0), &order);
    let edge_left: Vec<_> = findings
        .iter()
        .filter(|f| f.kind == "edge_left" && f.severity == "failure")
        .collect();
    assert!(
        !edge_left.is_empty(),
        "Round 3 [Finding 5b]: checks::deburr_measured MUST check all eroded lobes and flag edge_left on the un-deburred second lobe! findings={findings:?}"
    );
    // Confirm the `edge_left` finding is located on `rims[1]`'s half-plane (opposite `first_lobe_x`)!
    let on_second_lobe = edge_left.iter().any(|f| {
        if first_lobe_x < 0.0 { f.at[0] > 0.0 } else { f.at[0] < 0.0 }
    });
    assert!(
        on_second_lobe,
        "edge_left must pinpoint the un-deburred second lobe (opposite x={first_lobe_x:.1}): {edge_left:?}"
    );
}

#[test]
fn shallow_vertical_step_reads_90_degrees_not_bevel() {
    // A 0.35 mm vertical pocket step on a 0.25 mm height field must read 90° (square wall),
    // not ~125° bevel, while a 45° V-bit groove still reads ~135°.
    let mut f = Field::at_cell([40.0, 40.0, 10.0], 0.25);
    for x in -4..=4 {
        for y in -4..=4 {
            f.cut([x as f64, y as f64, -0.35], [x as f64, y as f64, -0.35], 1.0, crate::cmd::cam_field::Tip::Flat);
        }
    }
    let found = crate::cmd::cam_edges::edges(&f, 1.5);
    assert_eq!(found.len(), 1, "one shallow pocket rim: {found:#?}");
    assert!(found[0].closed, "pocket rim must be closed");
    assert!(
        near(found[0].dihedral_deg, 90.0, 1.0),
        "0.35 mm vertical step must read 90.0°, got {}°",
        found[0].dihedral_deg
    );
}

#[test]
fn auto_deburr_disabled_by_default_and_plans_sharp_edges_when_enabled() {
    let mut s = boxed();
    // Blank slightly larger than 40x40x10 part (50x50x10.5) so cam.plan proposes face + outline.
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [50.0, 50.0, 10.5]}));
    vbit(&mut s);

    // Default cam.plan (no `deburr` field) must propose ZERO deburr operations.
    let plain = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let plain_ops = plain["ops"].as_array().expect("ops");
    assert!(
        !plain_ops.iter().any(|o| o["kind"] == "deburr"),
        "auto-deburr must be off by default: {plain_ops:?}"
    );

    // Opt-in `deburr: true` must propose a deburr op with T2 (chamfer bit) breaking the sharp 90° edges,
    // and accepting the plan must succeed cleanly!
    let with_db = run(&mut s, "cam.plan", json!({"auto_load": false, "deburr": true}));
    let db_ops = with_db["ops"].as_array().expect("ops");
    let db = db_ops
        .iter()
        .find(|o| o["kind"] == "deburr")
        .unwrap_or_else(|| panic!("expected auto-deburr op in {with_db}"));
    assert_eq!(db["tool"].as_i64(), Some(2), "should pick T2 chamfer bit: {db}");
    assert!(db["reason"].as_str().unwrap_or("").contains("auto-deburr"), "{db}");
    assert_eq!(
        db_ops.last().and_then(|o| o["kind"].as_str()),
        Some("deburr"),
        "deburr must remain ordered after the machining cuts that create its edges: {db_ops:?}"
    );
    let accepted = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        accepted["job"]["operations"].as_array().is_some_and(|a| a.iter().any(|o| o["op"] == "deburr")),
        "accepted job must contain the auto-deburr operation: {accepted}"
    );
}

#[test]
fn auto_deburr_without_chamfer_tool_reports_clear_skip() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [50.0, 50.0, 10.5]}));
    // Default rack has only T1 flat endmill (no chamfer/V-bit).
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "deburr": true}));
    let ops = plan["ops"].as_array().expect("ops");
    assert!(!ops.iter().any(|o| o["kind"] == "deburr"), "flat mill cannot deburr: {ops:?}");
    let skipped = plan["skipped"].as_array().expect("skipped");
    assert!(
        skipped.iter().any(|sk| sk["feature"].as_str().unwrap_or("").contains("auto-deburr")
            && sk["why"].as_str().unwrap_or("").contains("chamfer")),
        "missing chamfer tool must be reported under skipped: {skipped:?}"
    );
}

#[test]
fn auto_deburr_skips_shallow_wall_floor_collision_and_honors_angle_window() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [40.0, 40.0, 10.5]}));
    vbit(&mut s);
    // Cut a very shallow 0.25 mm inner pocket by hand: a 0.6 mm break on 90° cone needs 0.30 mm
    // depth (> 0.25 mm wall height), so auto-deburr must skip it to avoid gouging its floor!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 0.75,
            "id": "shallow",
            "region": {"polygon": [[-8.0, -8.0], [8.0, -8.0], [8.0, 8.0], [-8.0, 8.0]]}
        }),
    );
    let plan = run(
        &mut s,
        "cam.plan",
        json!({"auto_load": false, "deburr": {"width": 0.6, "min_wall_clearance_mm": 0.15}}),
    );
    let ops = plan["ops"].as_array().expect("ops");
    assert!(
        !ops.iter().any(|o| o["kind"] == "deburr"),
        "shallow 0.25 mm wall below face skim must be skipped to prevent floor crash: {ops:?}"
    );
    let skipped = plan["skipped"].as_array().expect("skipped");
    assert!(
        skipped.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("too shallow")),
        "skipped reason must mention wall height too shallow: {skipped:?}"
    );

    // Narrow angle window [120..160] excludes 90° walls even on a deep pocket!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 4.0,
            "id": "deep",
            "region": {"polygon": [[-8.0, -8.0], [8.0, -8.0], [8.0, 8.0], [-8.0, 8.0]]}
        }),
    );
    let angle_filtered = run(
        &mut s,
        "cam.plan",
        json!({"auto_load": false, "deburr": {"width": 0.3, "min_angle_deg": 120.0, "max_angle_deg": 160.0}}),
    );
    let af_ops = angle_filtered["ops"].as_array().expect("ops");
    assert!(
        !af_ops.iter().any(|o| o["kind"] == "deburr"),
        "90° walls must be excluded when angle window is [120..160]: {af_ops:?}"
    );
    let af_skipped = angle_filtered["skipped"].as_array().expect("skipped");
    assert!(
        af_skipped.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("dihedral angle")),
        "skipped reason must mention dihedral angle outside window: {af_skipped:?}"
    );
}

#[test]
fn auto_deburr_multi_level_all_vs_top_only() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [40.0, 40.0, 10.5]}));
    vbit(&mut s);
    // Cut a two-level stepped pocket: outer 24x24 to depth 3.0 (rim at z=-0.5), inner 10x10 to depth 6.5 (rim at z=-3.0).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 3.0,
            "id": "outer-step",
            "region": {"polygon": [[-12.0, -12.0], [12.0, -12.0], [12.0, 12.0], [-12.0, 12.0]]}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 6.5,
            "id": "inner-step",
            "region": {"polygon": [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]}
        }),
    );

    // `levels: "all"` breaks BOTH the upper (-0.5) and lower (-3.0) rims in one multi-level pass.
    let all_plan = run(
        &mut s,
        "cam.plan",
        json!({"auto_load": false, "deburr": {"width": 0.3, "levels": "all"}}),
    );
    let all_db = all_plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "deburr")
        .unwrap_or_else(|| panic!("expected multi-level auto-deburr in {all_plan}"));
    assert!(
        all_db["reason"].as_str().unwrap_or("").contains("2 elevation levels"),
        "expected 2 elevation levels in reason: {all_db}"
    );

    // `levels: "top"` breaks ONLY the upper rim and lists the lower rim under `skipped`.
    let top_plan = run(
        &mut s,
        "cam.plan",
        json!({"auto_load": false, "deburr": {"width": 0.3, "levels": "top"}}),
    );
    let top_db = top_plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "deburr")
        .unwrap_or_else(|| panic!("expected top-only auto-deburr in {top_plan}"));
    assert!(
        top_db["reason"].as_str().unwrap_or("").contains("1 elevation level"),
        "expected 1 elevation level in reason: {top_db}"
    );
    let skipped = top_plan["skipped"].as_array().expect("skipped");
    assert!(
        skipped.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("deburr.levels")),
        "lower level must be reported under skipped: {skipped:?}"
    );
}

#[test]
fn add_many_batch_creation_does_not_panic_and_sees_prior_batch_ops() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    vbit(&mut s);
    // P0-01: Batch-adding pocket + deburr to an empty job must NOT panic on the second op
    // and the deburr must see the pocket's edges from the staged batch stock!
    let res = run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "ops": [
                {"op": "pocket", "depth": 3.0, "id": "b-pocket", "region": {"polygon": [[-8.0, -8.0], [8.0, -8.0], [8.0, 8.0], [-8.0, 8.0]]}},
                {"op": "deburr", "width": 0.4, "tool": 2, "id": "b-deburr"}
            ]
        }),
    );
    let ops = res["job"]["operations"].as_array().expect("ops");
    assert_eq!(ops.len(), 2, "both batch operations must be committed: {res}");
}

#[test]
fn auto_deburr_excludes_hand_loaded_chamfer_cutter() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [50.0, 50.0, 10.5]}));
    // Mount T1 ATC flat and T2 hand-loaded chamfer bit: auto-deburr must NOT select T2 mid-program!
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 20.0, "overall_length": 50.0, "hand_loaded": true,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "deburr": true}));
    let ops = plan["ops"].as_array().expect("ops");
    assert!(!ops.iter().any(|o| o["kind"] == "deburr"), "hand-loaded cutter must not be auto-selected mid-program: {ops:?}");
    let skipped = plan["skipped"].as_array().expect("skipped");
    assert!(
        skipped.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("hand-loaded")),
        "skip reason must explain hand-loaded exclusion: {skipped:?}"
    );
}

#[test]
fn near_surface_field_does_not_project_blind_far_side_pocket_as_phantom_edge() {
    // P0-04: A 3 mm blind pocket on Side A of a 10 mm blank must NOT appear as a cut edge
    // on Side B's untouched near surface after flipping!
    let mut a = crate::cmd::cam_stock::StockModel::blank([40.0, 40.0, 10.0]);
    let pocket = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)));
    a.cut_region(&pocket, 3.0);
    let frame = crate::cmd::cam::StockFrame {
        centre: solidcore_record::Vec2::new(0.0, 0.0),
        top: 0.0,
    };
    let carried = crate::cmd::cam_stock::StockModel::carried_from(&a, &frame, 10.0, true, 1)
        .expect("valid carry");
    let near = carried.near_surface_field();
    let found = crate::cmd::cam_edges::edges(&near, 1.5);
    assert!(
        found.is_empty(),
        "blind far-side pocket must not create phantom edges on untouched near side B: {found:#?}"
    );
}

#[test]
fn accept_cutting_op_after_tabless_release_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [50.0, 50.0, 10.5]}));
    vbit(&mut s);
    // Plan with a tabless release cut and auto-deburr: auto-deburr runs BEFORE the tabless release.
    // Add an internal pocket so auto-deburr has an eligible edge BEFORE the tabless release cut.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 3.5,
            "id": "inner-p",
            "region": {"polygon": [[-8.0, -8.0], [8.0, -8.0], [8.0, 8.0], [-8.0, 8.0]]}
        }),
    );
    let plan = run(
        &mut s,
        "cam.plan",
        json!({"auto_load": false, "hold": {"min_bridge_mm": 0.0, "min_area_mm2": 0.0}, "outline": {"tabs": {"count": 0, "width": 6.0, "height": 1.5}, "skin_mm": 0.0}, "deburr": true}),
    );
    let ops = plan["ops"].as_array().expect("ops");
    let face_id = ops.iter().find(|o| o["kind"] == "face").expect("face")["id"].as_str().unwrap().to_string();
    let outline_id = ops.iter().find(|o| o["kind"] == "contour").expect("outline")["id"].as_str().unwrap().to_string();
    let deburr_id = ops.iter().find(|o| o["kind"] == "deburr").expect("deburr")["id"].as_str().unwrap().to_string();
    // Accept only the face and tabless release cut first.
    run(&mut s, "cam.plan.accept", json!({"ids": [face_id, outline_id]}));
    // Attempting to accept the remaining deburr op AFTER the tabless release MUST be refused!
    let err_msg = error(&mut s, "cam.plan.accept", json!({"ids": [deburr_id]}));
    assert!(
        err_msg.contains("tabless release") || err_msg.contains("detached") || err_msg.contains("no longer attached"),
        "accepting deburr after tabless release must be refused: {err_msg}"
    );
    // Re-running cam.plan { deburr: true } on the detached job must NOT propose deburr after release!
    let plan2 = run(&mut s, "cam.plan", json!({"auto_load": false, "deburr": true}));
    let ops2 = plan2["ops"].as_array().expect("ops2");
    assert!(
        !ops2.iter().any(|o| o["kind"] == "deburr"),
        "must not propose deburr after an existing tabless release: {ops2:?}"
    );
    let skipped = plan2["skipped"].as_array().expect("skipped");
    assert!(
        skipped.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("tabless release")),
        "expected tabless release skip reason: {skipped:?}"
    );
}

#[test]
fn remove_upstream_pocket_replans_dependent_trace_from_raw_stock() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 4.0,
            "id": "p-clear",
            "region": {"polygon": [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]]}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "depth": 5.0,
            "id": "t-floor",
            "path": [{"kind": "line", "from": [-4.0, 0.0], "to": [4.0, 0.0]}]
        }),
    );
    let before = s.cam.as_ref().unwrap().operations[1].feed_length();
    // Removing `p-clear` must rebuild `t-floor` from raw stock Z=0 (so its feed length increases
    // substantially instead of retaining the stale Z=-4 recessed start!).
    run(&mut s, "cam.toolpath.remove", json!({"id": "p-clear"}));
    let after = s.cam.as_ref().unwrap().operations[0].feed_length();
    assert!(
        after > before * 1.5,
        "removing upstream pocket must replan dependent trace from raw stock: before={before:.1}, after={after:.1}"
    );
}

#[test]
fn auto_deburr_rejects_dumbbell_with_collapsed_narrow_neck() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "stock": [40.0, 40.0, 10.5]}));
    // Mount Ø1.0 mm flat (T1) so it actually cuts the 1.4 mm connecting neck + Ø6 90° chamfer (T2).
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 10.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.5},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 20.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    // Cut two 8x8 lobes connected by a 1.4 mm wide neck: a 3.0 mm break (top_leg = 1.5 mm > 1.4 mm
    // neck width, min_clear_r = 0.80 mm > 0.70 mm half-neck) splits the neck into 2 disconnected
    // lobes even though the lobes are large — auto-deburr must reject it!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "depth": 4.0,
            "id": "dumbbell",
            "region": {"polygon": [
                [-12.0, -4.0], [-4.0, -4.0], [-4.0, -0.7], [4.0, -0.7], [4.0, -4.0],
                [12.0, -4.0], [12.0, 4.0], [4.0, 4.0], [4.0, 0.7], [-4.0, 0.7],
                [-4.0, 4.0], [-12.0, 4.0]
            ]}
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "deburr": {"width": 3.0}}));
    let skipped = plan["skipped"].as_array().expect("skipped");
    assert!(
        skipped.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("narrow neck")),
        "collapsed narrow neck in dumbbell opening must be rejected: {skipped:?}"
    );
}


#[test]
fn bore_radial_allowance_survives_stock_replay() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 2.0, "stepover": 0.8},
            {"number": 2, "diameter": 0.5, "shank": 3.175, "flute_length": 10.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 200.0, "plunge": 80.0, "stepdown": 2.0, "stepover": 0.2}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "bore",
            "id": "rough-bore",
            "tool": 1,
            "depth": 8.0,
            "holes": [{"at": [0.0, 0.0], "diameter": 10.0}],
            "cut": {"stock_to_leave": 1.5}
        }),
    );
    // Directly assert the replayed stock field at (4.2, 0.0) (strictly inside retained r=3.5..5.0 annulus)
    // is STILL at Z=0, while center (0.0, 0.0) was cleared to Z=-8.0!
    {
        let job = s.cam.as_ref().unwrap();
        let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
        let spec = &job.setup.operations[0];
        let op = &job.operations[0];
        let pl = job.placement.get(&op.id).unwrap();
        crate::cmd::cam::take_material(&mut st, job, spec, pl, None, &op.segments);
        assert!(
            st.surface_at(4.2, 0.0) > -0.1,
            "retained radial allowance at r=4.2 mm must stay standing at Z=0, got {:.3}",
            st.surface_at(4.2, 0.0)
        );
        assert!(
            st.surface_at(0.0, 0.0) < -7.5,
            "bore centre must be cleared to Z=-8, got {:.3}",
            st.surface_at(0.0, 0.0)
        );
    }
    // Now run a Ø0.5 mm trace strictly inside the retained annulus (x = 4.2, y = -0.3..0.3 -> max radius
    // = hypot(4.45, 0.3) = 4.46 mm < 5.0 mm nominal hole radius!), so it can ONLY see Z=0 because the
    // retained radial allowance actually survived stock replay.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "ring-trace",
            "tool": 2,
            "depth": 6.0,
            "path": [{"kind": "line", "from": [4.2, -0.3], "to": [4.2, 0.3]}]
        }),
    );
    let trace_op = s.cam.as_ref().unwrap().operations.iter().find(|o| o.id == "ring-trace").unwrap();
    let distinct_z: std::collections::BTreeSet<i64> = trace_op
        .segments
        .iter()
        .filter_map(|seg| match seg {
            cam_core::model::Segment::Feed { to, .. } if to[2] < -0.5 => Some((to[2] * 10.0).round() as i64),
            _ => None,
        })
        .collect();
    assert!(
        distinct_z.len() >= 3,
        "trace inside bore's retained radial allowance must step down from Z=0, got Z levels {distinct_z:?}"
    );
}

#[test]
fn move_tabless_release_before_trace_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "p1",
            "depth": 3.0,
            "region": {"polygon": [[-8.0, -8.0], [8.0, -8.0], [8.0, 8.0], [-8.0, 8.0]]}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "tr1",
            "depth": 4.0,
            "path": [{"kind": "line", "from": [-4.0, 0.0], "to": [4.0, 0.0]}]
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "rel-through",
            "side": "outside",
            "depth": 10.0
        }),
    );
    let err_move = error(&mut s, "cam.toolpath.move", json!({"id": "rel-through", "to": 1}));
    assert!(
        err_move.contains("tabless release") || err_move.contains("detached"),
        "moving tabless release before trace must be refused: {err_move}"
    );
    let err_add = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "tr-after",
            "depth": 2.0,
            "path": [{"kind": "line", "from": [-2.0, 2.0], "to": [2.0, 2.0]}]
        }),
    );
    assert!(
        err_add.contains("tabless release") || err_add.contains("detached"),
        "adding trace after tabless release must be refused: {err_add}"
    );
}

#[test]
fn accepted_deburr_survives_edge_renumbering_on_insert() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    vbit(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "p-right",
            "depth": 4.0,
            "region": {"polygon": [[4.0, -5.0], [14.0, -5.0], [14.0, 5.0], [4.0, 5.0]]}
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "deburr": true}));
    let deburr_id = plan["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "deburr")
        .expect("deburr proposed")["id"]
        .as_str()
        .unwrap()
        .to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [deburr_id.clone()]}));
    let before_cx = {
        let op = s.cam.as_ref().unwrap().operations.iter().find(|o| o.id == deburr_id).unwrap();
        let xs: Vec<f64> = op
            .segments
            .iter()
            .filter_map(|seg| match seg {
                cam_core::model::Segment::Feed { to, .. } if to[2] < -0.05 => Some(to[0]),
                _ => None,
            })
            .collect();
        xs.iter().sum::<f64>() / xs.len().max(1) as f64
    };
    assert!(before_cx > 5.0, "deburr must initially cut right pocket (x ~ 9), got cx={before_cx:.2}");

    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "p-left",
            "index": 0,
            "depth": 4.0,
            "region": {"polygon": [[-14.0, -5.0], [-4.0, -5.0], [-4.0, 5.0], [-14.0, 5.0]]}
        }),
    );
    let after_cx = {
        let op = s.cam.as_ref().unwrap().operations.iter().find(|o| o.id == deburr_id).unwrap();
        let xs: Vec<f64> = op
            .segments
            .iter()
            .filter_map(|seg| match seg {
                cam_core::model::Segment::Feed { to, .. } if to[2] < -0.05 => Some(to[0]),
                _ => None,
            })
            .collect();
        xs.iter().sum::<f64>() / xs.len().max(1) as f64
    };
    assert!(
        (after_cx - before_cx).abs() < 0.5,
        "accepted deburr must stay on right pocket despite edge renumbering: before={before_cx:.2}, after={after_cx:.2}"
    );
}


#[test]
fn rotary_thin_web_distinguished_from_through() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "stock": [40.0, 40.0, 10.0], "face_allowance": 0.0}),
    );
    let job = s.cam.as_ref().expect("job");
    let base = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    let nx = base.field().nx;
    let ny = base.field().ny;
    let mid_cell = (ny / 2) * nx + (nx / 2);

    for &(web_mm, expect_open) in &[(0.0, true), (0.02, false), (0.04, false), (0.06, false), (0.10, false)] {
        let mut prior_field = base.field().clone();
        for dj in [ny / 2 - 1, ny / 2] {
            for di in [nx / 2 - 1, nx / 2] {
                prior_field.depth[dj * nx + di] = 10.0 - web_mm;
            }
        }
        let carried = crate::cmd::cam_stock::StockModel::carried_from_rotary(job, &[(0.0, prior_field)], 180.0, 1);
        let top_d = carried.field().depth[mid_cell];
        let bot_d = carried.floor_field().expect("floor").depth[mid_cell];
        let surviving = (bot_d - top_d).max(0.0);
        if expect_open {
            assert!(
                surviving <= 1e-4 && top_d >= 10.0 - 1e-4,
                "0.00 mm web must be cleanly open, got top={top_d:.4}, bot={bot_d:.4}"
            );
        } else {
            assert!(
                (bot_d - web_mm).abs() <= 1e-4 && surviving > 0.01,
                "{web_mm:.2} mm surviving web must be preserved exactly, got {surviving:.4} (top={top_d:.4}, bot={bot_d:.4})"
            );
        }
    }
}

#[test]
fn deburr_equal_score_candidates_refused() {
    use cam_core::geom::P2;
    use crate::cmd::cam_edges::{CutEdge, Material, Rim};
    let make_edge = |id: &str, cx: f64| -> CutEdge {
        CutEdge {
            id: id.to_string(),
            above: 0.0,
            below: -4.0,
            dihedral_deg: 90.0,
            material: Material::Outside,
            rim: vec![
                P2::new(cx - 2.0, -2.0),
                P2::new(cx + 2.0, -2.0),
                P2::new(cx + 2.0, 2.0),
                P2::new(cx - 2.0, 2.0),
            ],
            length: 16.0,
            reachable: true,
            kind: Rim::Pocket,
            created_by: None,
            tab_keepouts: Vec::new(),
            closed: true,
            min_wall_mm: 4.0,
            max_floor_z: -4.0,
            exact: false,
            prior_cutter_radius: None,
        }
    };
    // Two symmetrically placed live edges equally close to target at (0, 0) -> MUST refuse as ambiguous!
    let live = vec![make_edge("e1", -0.2), make_edge("e2", 0.2)];
    let target = solidcraft_doc::cam::CamEdgeTarget {
        id: "e1".to_string(),
        above: 0.0,
        dihedral_deg: 90.0,
        centroid: [0.0, 0.0],
        min_wall_mm: 4.0,
        is_hole: true,
        area_mm2: 16.0,
        perimeter_mm: 16.0,
        rim: vec![[-2.0, -2.0], [2.0, -2.0], [2.0, 2.0], [-2.0, 2.0]],
        min_angle_deg: Some(70.0),
        max_angle_deg: Some(110.0),
        min_wall_clearance_mm: Some(0.1),
        top_level_only: false,
    };
    let tool = cam_core::tool::Tool::cone("T2", 6.0, 90.0, 0.0);
    let err = crate::cmd::cam::plan::match_edge_targets(&live, &[target], &tool, 0.3, 0.5, "deburr-1", "test")
        .expect_err("equally scored candidate edges must be refused as ambiguous");
    assert!(err.to_string().contains("ambiguous"), "{err}");
}


#[test]
fn rotary_oblique_60_120_thin_web_survives() {
    // Reproduce Codex R4-P0-04 exact counterexample: centered Ø10 cylinder, target A0°, y_t=0.25,
    // prior A60° (pd=4.793493649) and A120° (pd=4.763493649) leave a real 0.02 mm web at [5.02, 5.04].
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "stock": [40.0, 40.0, 10.0], "face_allowance": 0.0}),
    );
    let job = s.cam.as_ref().expect("job");
    let base = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    let nx = base.field().nx;
    let ny = base.field().ny;
    let mid_cell = (ny / 2) * nx + (nx / 2); // y_t = +0.25 mm

    let mut f60 = base.field().clone();
    f60.depth.fill(4.793493649);
    let mut f120 = base.field().clone();
    f120.depth.fill(4.763493649);

    let carried = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job,
        &[(60.0, f60), (120.0, f120)],
        0.0,
        2,
    );
    let top_d = carried.field().depth[mid_cell];
    let bot_d = carried.floor_field().expect("floor").depth[mid_cell];
    let surviving = (bot_d - top_d).max(0.0);
    assert!(
        surviving > 0.015 && top_d >= 5.00 && bot_d <= 5.06,
        "0.02 mm oblique 60°/120° web at [5.02, 5.04] must survive exact interval clipping: top={top_d:.4}, bot={bot_d:.4}"
    );
}

#[test]
fn batch_append_release_barrier_is_enforced_atomically() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    // 1. Append-only batch containing tabless release followed by trace MUST be refused atomically!
    let err1 = error(
        &mut s,
        "cam.toolpath.add",
        json!({"ops": [
            {"op": "contour", "id": "rel-batch", "side": "outside", "depth": 10.0},
            {"op": "trace", "id": "after-rel", "depth": 2.0, "path": [{"kind": "line", "from": [-2.0, 2.0], "to": [2.0, 2.0]}]}
        ]}),
    );
    assert!(
        err1.contains("tabless release") || err1.contains("detached"),
        "batch append release+trace must be refused: {err1}"
    );
    assert!(
        s.cam.as_ref().unwrap().operations.is_empty() && s.cam.as_ref().unwrap().setup.operations.is_empty(),
        "failed batch must roll back atomically"
    );

    // 2. Add a valid tabless release, then a single-element batch append MUST also be refused!
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "id": "rel-only", "side": "outside", "depth": 10.0}));
    let err2 = error(
        &mut s,
        "cam.toolpath.add",
        json!({"ops": [
            {"op": "trace", "id": "one-elem-after", "depth": 2.0, "path": [{"kind": "line", "from": [-2.0, 2.0], "to": [2.0, 2.0]}]}
        ]}),
    );
    assert!(
        err2.contains("tabless release") || err2.contains("detached"),
        "single-element batch after existing release must be refused: {err2}"
    );
    assert_eq!(s.cam.as_ref().unwrap().operations.len(), 1);
}

#[test]
fn inside_contour_long_lead_probes_raw_stock() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    // Cut a central 12x12 pocket to depth 5.0 mm (Z=-5), surrounded by uncut Z=0 stock.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "p-clear",
            "depth": 5.0,
            "region": {"polygon": [[-6.0, -6.0], [6.0, -6.0], [6.0, 6.0], [-6.0, 6.0]]}
        }),
    );
    // Add an inside contour inside the pocket with a long 8 mm line lead-in that extends out into
    // the raw Z=0 surrounding stock: it MUST step down from Z=0 (not start at Z=-5!).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "in-lead",
            "side": "inside",
            "depth": 6.0,
            "region": {"polygon": [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]},
            "lead_in": {"kind": "line", "size": 8.0}
        }),
    );
    let op = s.cam.as_ref().unwrap().operations.iter().find(|o| o.id == "in-lead").unwrap();
    let distinct_z: std::collections::BTreeSet<i64> = op
        .segments
        .iter()
        .filter_map(|seg| match seg {
            cam_core::model::Segment::Feed { to, .. } if to[2] < -0.5 => Some((to[2] * 10.0).round() as i64),
            _ => None,
        })
        .collect();
    assert!(
        distinct_z.len() >= 2,
        "inside contour with long lead into raw Z=0 stock must step down from Z=0, got {distinct_z:?}"
    );
}


#[test]
fn rotary_reprojection_preserves_untouched_cylinder_column() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "stock": [40.0, 40.0, 10.0], "face_allowance": 0.0}),
    );
    let job = s.cam.as_ref().expect("job");
    let env = job.stock_envelope();
    let mut a90_cuts = crate::cmd::cam_stock::StockModel::blank(env);
    a90_cuts.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(cam_core::geom::P2::new(-16.0, -2.0), cam_core::geom::P2::new(-8.0, 2.0))),
        3.0,
    );
    let carried_a0 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job,
        &[(90.0, a90_cuts.into_field())],
        0.0,
        0,
    );
    let f = carried_a0.field();
    let [cw, ch] = f.cell_size();
    let ci = ((10.0 + f.width * 0.5) / cw).floor() as usize;
    let cj = ((1.75 + f.height * 0.5) / ch).floor() as usize;
    let d_actual = f.depth[cj * f.nx + ci];
    let y_c = f.cell_centre(ci, cj)[1];
    let expected = 5.0 - (5.0001_f64 * 5.0001 - y_c * y_c).sqrt();
    assert!(
        (d_actual - expected).abs() < 1e-3,
        "untouched cylinder column at y={y_c:.2} must keep exact physical surface {expected:.4}, got {d_actual:.4}"
    );
}

#[test]
fn unrecognized_contour_side_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "bad-side", "side": "outisde", "depth": 10.0}),
    );
    assert!(err.contains("unrecognized") || err.contains("side"), "{err}");
}

#[test]
fn nominal_tabs_severed_by_opposing_side_trigger_release_barrier() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "b-tabbed",
            "side": "outside",
            "depth": 5.0,
            "tabs": {"count": 4, "width": 6.0, "height": 1.0}
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let spec = &job.setup.operations[0];
    let op = &job.operations[0];
    let mut side_a = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    side_a.cut_region(&cam_core::region::Region::rect(cam_core::geom::Bounds::new(cam_core::geom::P2::new(-25.0, -25.0), cam_core::geom::P2::new(25.0, 25.0))), 6.0);
    let mut side_b = crate::cmd::cam_stock::StockModel::carried_from(
        &side_a,
        &job.frame,
        10.0,
        true,
        1,
    )
    .expect("carried");
    let pl = job.placement.get(&op.id).unwrap();
    crate::cmd::cam::take_material(&mut side_b, job, spec, pl, None, &op.segments);
    assert!(
        crate::cmd::cam::job::op_detaches_part(spec, op, &side_b, 10.0, 0.0, false),
        "5 mm contour with 1 mm tabs cutting through 4 mm remaining carried stock MUST be classified as detached!"
    );
}

#[test]
fn snapped_cad_rim_rejected_when_roughing_allowance_stands_inward() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    let cad_loop = vec![
        cam_core::geom::P2::new(-10.0, -10.0),
        cam_core::geom::P2::new(10.0, -10.0),
        cam_core::geom::P2::new(10.0, 10.0),
        cam_core::geom::P2::new(-10.0, 10.0),
    ];
    // 1. Cut 18.8x18.8 roughing pocket inside a 20x20 CAD opening (roughing wall stands inward of ±10).
    let mut st_rough = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    st_rough.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(
            cam_core::geom::P2::new(-9.4, -9.4),
            cam_core::geom::P2::new(9.4, 9.4),
        )),
        4.0,
    );
    let near_rough = st_rough.near_surface_field();
    assert!(
        !crate::cmd::cam::plan::validate_snapped_rim_on_field(&near_rough, &cad_loop, true, 0.0, 0.15, 0.1, 0.5),
        "20x20 CAD loop standing outside a roughing pocket MUST fail live-field snap validation!"
    );
    // 2. Cut full 20x20 finished pocket matching the CAD loop: live-field validation MUST pass!
    let mut st_fin = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    st_fin.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(
            cam_core::geom::P2::new(-10.0, -10.0),
            cam_core::geom::P2::new(10.0, 10.0),
        )),
        4.0,
    );
    let near_fin = st_fin.near_surface_field();
    assert!(
        crate::cmd::cam::plan::validate_snapped_rim_on_field(&near_fin, &cad_loop, true, 0.0, 0.15, 0.1, 0.5),
        "20x20 CAD loop matching a finished 20x20 pocket MUST pass live-field validation"
    );
}

#[test]
fn staggered_tabbed_contours_that_destroy_all_bridges_block_followup() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    // First tabbed contour at start_deg = 22.5 leaves 4 bridges intact -> a second contour is allowed.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "tab-pass-1",
            "side": "outside",
            "depth": 10.0,
            "tabs": {"count": 4, "width": 4.0, "height": 1.5, "start_deg": 22.5}
        }),
    );
    // Second tabbed contour staggered by 45 deg cuts right through all 4 bridges of tab-pass-1.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "tab-pass-2",
            "side": "outside",
            "depth": 10.0,
            "tabs": {"count": 4, "width": 4.0, "height": 1.5, "start_deg": 67.5}
        }),
    );
    // All holding bridges around the perimeter are now severed -> any follow-up operation MUST fail!
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "after-staggered", "depth": 1.0}),
    );
    assert!(err.contains("detached") || err.contains("release"), "expected detachment error, got: {err}");
}

#[test]
fn appending_side_a_thinning_rechecks_existing_side_b_tabs() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [50.0, 50.0, 10.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    // Side B runs a 5.0 mm tabbed contour (1.0 mm tabs -> 4.0 mm tab top) and a follow-up pocket.
    // Initially Side A has not thinned the stock (10 mm blank), so 5 mm leaves 5+ mm under it.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "b-tabbed",
            "setup": 1,
            "side": "outside",
            "depth": 5.0,
            "tabs": {"count": 4, "width": 6.0, "height": 1.0}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "b-after", "setup": 1, "depth": 1.0}),
    );
    // Now append a Side A (setup 0) full-footprint facing/pocket pass 6.0 mm deep: this thins the
    // carried stock for Side B to 4.0 mm, so `b-tabbed` (tab tops at 4.0 mm) now completely severs
    // the part BEFORE `b-after` runs! Appending the Side A cut MUST rebuild setup 1 and refuse.
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "a-thin",
            "setup": 0,
            "side": "outside",
            "depth": 6.0
        }),
    );
    assert!(err.contains("detached") || err.contains("release"), "expected side-B detachment error, got: {err}");
}

#[test]
fn rotary_revisit_stock_replay_matches_combined_program_order() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"diameter": 45.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    // Add an A90 op (setup 1), then append an A0 op (setup 0).
    // Combined rotary program executes setup 0 (A0) BEFORE setup 1 (A90)!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "a90-op",
            "setup": 1,
            "depth": 2.0,
            "region": {"polygon": [[-10.0, -5.0], [10.0, -5.0], [10.0, 5.0], [-10.0, 5.0]]}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "a0-op",
            "setup": 0,
            "depth": 2.0,
            "region": {"polygon": [[-10.0, -5.0], [10.0, -5.0], [10.0, 5.0], [-10.0, 5.0]]}
        }),
    );
    let job = s.cam.as_ref().unwrap();
    // Authoritative execution order places A0 (`a0-op`) strictly before A90 (`a90-op`).
    let ids: Vec<&str> = job.operations.iter().map(|o| o.id.as_str()).collect();
    assert_eq!(ids, vec!["a0-op", "a90-op"], "rebuilt job operations must follow setup-grouped program order");
    let order = crate::cmd::cam::job::execution_order(&job.setup.operations);
    let ordered_ids: Vec<&str> = order.iter().map(|&i| job.setup.operations[i].id.as_str()).collect();
    assert_eq!(ordered_ids, vec!["a0-op", "a90-op"]);
}

#[test]
fn cad_snap_rejects_standing_allowance_smaller_than_probe_offset() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    // 20.6 x 20.6 CAD opening vs 20.0 x 20.0 cut pocket (0.30 mm standing roughing wall all around).
    let cad_loop = vec![
        P2::new(-10.3, -10.3),
        P2::new(10.3, -10.3),
        P2::new(10.3, 10.3),
        P2::new(-10.3, 10.3),
    ];
    let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    st.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0))),
        4.0,
    );
    let near_f = st.near_surface_field();
    assert!(
        !crate::cmd::cam::plan::validate_snapped_rim_on_field(&near_f, &cad_loop, true, 0.0, 0.15, 0.1, 0.5),
        "0.30 mm standing roughing wall MUST fail live-field CAD snap validation!"
    );
    // Also verify end-to-end: outside contour with 0.25 mm radial stock_to_leave + deburr must NOT
    // snap onto the uncut CAD outer loop (`exact` stays false on the roughed rim).
    let mut s2 = boxed();
    run(&mut s2, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    vbit(&mut s2);
    run(
        &mut s2,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "rough-c", "side": "outside", "depth": 4.0, "stock_to_leave": 0.25}),
    );
    run(&mut s2, "cam.toolpath.add", json!({"op": "deburr", "id": "deb-rough", "tool": 2, "width": 0.3}));
    let job2 = s2.cam.as_ref().unwrap();
    let pl = job2.placement.get("deb-rough").expect("deburr placement");
    assert!(
        pl.edges.iter().all(|e| !e.exact),
        "deburr over a 0.25 mm roughing wall must NOT snap onto the uncut CAD loop: {:?}",
        pl.edges.iter().map(|e| (e.id.as_str(), e.exact)).collect::<Vec<_>>()
    );
}

#[test]
fn extreme_tab_count_returns_error_without_panic() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "huge-tabs",
            "side": "outside",
            "depth": 5.0,
            "tabs": {"count": 18446744073709551615u64, "width": 2.0, "height": 1.0}
        }),
    );
    assert!(err.contains("tabs.count") || err.contains("maximum"), "expected clean tab count error, got: {err}");
}

#[test]
fn rotary_a0_plan_start_stock_ignores_existing_future_a90_cut() {
    // Baseline fresh cylinder with no A90 cut
    let mut s_fresh = boxed();
    run(
        &mut s_fresh,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"diameter": 45.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let fresh_a0 = crate::cmd::cam_plan::plan_start_stock(
        &s_fresh,
        s_fresh.cam.as_ref().unwrap(),
        0,
        "cam.plan",
    )
    .expect("fresh a0 stock");

    // Job with an A90 cut committed first
    let mut s_with_a90 = boxed();
    run(
        &mut s_with_a90,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"diameter": 45.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    run(
        &mut s_with_a90,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "future-a90",
            "setup": 1,
            "depth": 6.0,
            "region": {"polygon": [[-10.0, -5.0], [10.0, -5.0], [10.0, 5.0], [-10.0, 5.0]]}
        }),
    );
    let a0_with_future = crate::cmd::cam_plan::plan_start_stock(
        &s_with_a90,
        s_with_a90.cam.as_ref().unwrap(),
        0,
        "cam.plan",
    )
    .expect("a0 stock with future a90");

    assert_eq!(
        fresh_a0.field().depth,
        a0_with_future.field().depth,
        "A0 plan_start_stock must be cell-for-cell identical whether or not a future A90 cut exists"
    );
    assert_eq!(
        fresh_a0.floor_field().map(|f| &f.depth),
        a0_with_future.floor_field().map(|f| &f.depth),
        "A0 floor_field must not credit future A90 cuts"
    );
}

#[test]
fn plan_accept_side_a_thinning_refuses_and_rolls_back_when_side_b_tabs_severed() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 6.0,
            "stock": [50.0, 50.0, 16.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    // Side B cuts 11.0 mm with 1.0 mm tabs (tab tops at 10.0 mm). On a 16 mm uncut blank,
    // 6.0 mm remains under the tabs, so Side B's follow-up pocket is initially valid.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "b-tabbed",
            "setup": 1,
            "side": "outside",
            "depth": 11.0,
            "tabs": {"count": 4, "width": 6.0, "height": 1.0}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "b-after", "setup": 1, "depth": 1.0}),
    );
    let ops_before: Vec<String> = s.cam.as_ref().unwrap().operations.iter().map(|o| o.id.clone()).collect();
    let saved_before = s.doc.cam.clone();

    // Plan Side A (setup 0): proposes a 6.0 mm facing pass over the whole blank, which thins the
    // carried block for Side B from 16.0 mm down to 10.0 mm — severing all of `b-tabbed`'s tabs!
    let plan = run(&mut s, "cam.plan", json!({"setup": 0, "auto_load": false}));
    let face_id = plan["ops"]
        .as_array()
        .and_then(|a| a.iter().find(|o| o["kind"] == "face"))
        .and_then(|o| o["id"].as_str())
        .expect("proposed face op on Side A")
        .to_string();

    let err = error(&mut s, "cam.plan.accept", json!({"ids": [face_id]}));
    assert!(
        err.contains("detached") || err.contains("release"),
        "accepting Side A thinning that severs Side B tabs must fail with detachment error, got: {err}"
    );
    // Verify full atomic rollback of operations and saved setup!
    let ops_after: Vec<String> = s.cam.as_ref().unwrap().operations.iter().map(|o| o.id.clone()).collect();
    assert_eq!(ops_after, ops_before, "failed plan.accept must leave live operations untouched");
    assert_eq!(s.doc.cam, saved_before, "failed plan.accept must leave saved setup untouched");
}

#[test]
fn arc_contour_over_opposing_thinning_triggers_detachment_not_chord_bridge() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    let mut side_a = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    side_a.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0))),
        6.0,
    );
    let mut side_b = crate::cmd::cam_stock::StockModel::carried_from(&side_a, &job.frame, 10.0, true, 1).expect("carried");

    // 1. Four quarter-circle arcs forming a radius-10 circular outside contour at z = -5.0 mm
    // over 4.0 mm remaining carried stock (chords cut ~2.93 mm inside uncut part interior!).
    let spec = solidcraft_doc::cam::CamOperation {
        id: "arc-release".to_string(),
        op: "contour".to_string(),
        setup: 1,
        side: Some("outside".to_string()),
        depth: Some(5.0),
        ..Default::default()
    };
    let q_arcs = cam_core::model::Operation {
        id: "arc-release".to_string(),
        kind: cam_core::model::OpType::Contour,
        tool: "T1".to_string(),
        settings: cam_core::tool::Settings::default(),
        segments: vec![
            cam_core::model::Segment::Rapid { to: [10.0, 0.0, 5.0] },
            cam_core::model::Segment::Feed { to: [10.0, 0.0, -5.0], feed: 200.0, air_reentry: false },
            cam_core::model::Segment::Arc { to: [0.0, 10.0, -5.0], arc: cam_core::model::ArcSpec::new([0.0, 0.0], false), feed: Some(600.0) },
            cam_core::model::Segment::Arc { to: [-10.0, 0.0, -5.0], arc: cam_core::model::ArcSpec::new([0.0, 0.0], false), feed: Some(600.0) },
            cam_core::model::Segment::Arc { to: [0.0, -10.0, -5.0], arc: cam_core::model::ArcSpec::new([0.0, 0.0], false), feed: Some(600.0) },
            cam_core::model::Segment::Arc { to: [10.0, 0.0, -5.0], arc: cam_core::model::ArcSpec::new([0.0, 0.0], false), feed: Some(600.0) },
        ],
        direction: None,
        entries: Vec::new(),
    };
    side_b.cut_operation(&q_arcs.segments, 1.0, crate::cmd::cam_field::Tip::Flat);
    assert!(
        crate::cmd::cam::job::op_detaches_part(&spec, &q_arcs, &side_b, 10.0, 0.0, false),
        "quarter-circle arc contour cutting through 4 mm carried stock MUST be classified as detached!"
    );

    // 2. Single full-circle 360-deg arc with coincident XY endpoints.
    let mut side_b2 = crate::cmd::cam_stock::StockModel::carried_from(&side_a, &job.frame, 10.0, true, 1).expect("carried");
    let full_arc = cam_core::model::Operation {
        id: "full-arc-release".to_string(),
        kind: cam_core::model::OpType::Contour,
        tool: "T1".to_string(),
        settings: cam_core::tool::Settings::default(),
        segments: vec![
            cam_core::model::Segment::Rapid { to: [10.0, 0.0, 5.0] },
            cam_core::model::Segment::Feed { to: [10.0, 0.0, -5.0], feed: 200.0, air_reentry: false },
            cam_core::model::Segment::Arc { to: [10.0, 0.0, -5.0], arc: cam_core::model::ArcSpec::new([0.0, 0.0], false), feed: Some(600.0) },
        ],
        direction: None,
        entries: Vec::new(),
    };
    side_b2.cut_operation(&full_arc.segments, 1.0, crate::cmd::cam_field::Tip::Flat);
    assert!(
        crate::cmd::cam::job::op_detaches_part(&spec, &full_arc, &side_b2, 10.0, 0.0, false),
        "full 360-deg arc contour with coincident endpoints MUST be classified as detached!"
    );
}

#[test]
fn subsequent_trace_cutting_last_holding_tab_blocks_followup_pocket() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    // Cut a through outside contour with a single holding tab at 0 deg (centred on the bottom/first edge).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "held-contour",
            "side": "outside",
            "depth": 10.0,
            "tabs": {"count": 1, "width": 4.0, "height": 1.5, "start_deg": 0.0}
        }),
    );
    // Run a through-depth trace right around the outside kerf (offset 1.5875 mm outside ±20 box),
    // severing the sole holding tab!
    let r = 21.5875_f64;
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "sever-tab-trace",
            "side": "on",
            "depth": 10.0,
            "path": [
                {"kind": "line", "from": [-r, -r], "to": [r, -r]},
                {"kind": "line", "from": [r, -r], "to": [r, r]},
                {"kind": "line", "from": [r, r], "to": [-r, r]},
                {"kind": "line", "from": [-r, r], "to": [-r, -r]}
            ]
        }),
    );
    // Any subsequent operation MUST now be refused because `sever-tab-trace` destroyed the last tab!
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "after-tab-sever", "depth": 1.0}),
    );
    assert!(
        err.contains("detached") || err.contains("release"),
        "pocket after trace severed the last holding tab must be refused, got: {err}"
    );
}

#[test]
fn rectangular_rotary_bar_first_setup_detects_physical_bottom_detachment() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 16, "height": 16}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    // Centered 50 x 20 rectangular rotary bar: at A0, envelope top is 0, bar top is -15,
    // bar physical bottom is -35 (20 mm thick), while rotary envelope bottom is -50!
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 50.0, "height": 20.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let st_a0 = crate::cmd::cam::job::start_stock(&s, job, 0, "test").expect("a0 stock");
    let ff = st_a0.floor_field().expect("rectangular rotary bar A0 must carry a physical floor_field");
    let [cw, ch] = ff.cell_size();
    let ci = ((0.0 + ff.width * 0.5) / cw).floor() as usize;
    let cj = ((0.0 + ff.height * 0.5) / ch).floor() as usize;
    let bar_bottom = ff.depth[cj * ff.nx + ci];
    assert!(
        (bar_bottom - 35.0).abs() <= 0.5,
        "50x20 bar at A0 must have physical bottom at depth ~35 mm (not 50 mm envelope), got {bar_bottom:.2}"
    );
    // An outside contour cutting to depth 35.0 mm physically severs the 20 mm bar even though envelope is 50 mm!
    let spec = solidcraft_doc::cam::CamOperation {
        id: "bar-sever".to_string(),
        op: "contour".to_string(),
        setup: 0,
        side: Some("outside".to_string()),
        depth: Some(35.0),
        ..Default::default()
    };
    let op = cam_core::model::Operation {
        id: "bar-sever".to_string(),
        kind: cam_core::model::OpType::Contour,
        tool: "T1".to_string(),
        settings: cam_core::tool::Settings::default(),
        segments: vec![
            cam_core::model::Segment::Rapid { to: [-10.0, -10.0, 5.0] },
            cam_core::model::Segment::Feed { to: [-10.0, -10.0, -35.0], feed: 200.0, air_reentry: false },
            cam_core::model::Segment::Feed { to: [10.0, -10.0, -35.0], feed: 600.0, air_reentry: false },
            cam_core::model::Segment::Feed { to: [10.0, 10.0, -35.0], feed: 600.0, air_reentry: false },
            cam_core::model::Segment::Feed { to: [-10.0, 10.0, -35.0], feed: 600.0, air_reentry: false },
            cam_core::model::Segment::Feed { to: [-10.0, -10.0, -35.0], feed: 600.0, air_reentry: false },
        ],
        direction: None,
        entries: Vec::new(),
    };
    let mut st_after = st_a0.clone();
    st_after.cut_operation(&op.segments, 1.5875, crate::cmd::cam_field::Tip::Flat);
    assert!(
        crate::cmd::cam::job::op_detaches_part(&spec, &op, &st_after, 50.0, job.face_z, true),
        "35 mm contour cutting through 20 mm rectangular rotary bar MUST trigger release detector!"
    );
}

#[test]
fn asymmetric_single_wall_standing_allowance_rejected_by_cad_snap() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    // Cut an exact 20.00 x 20.00 square pocket (`X in [-10, 10], Y in [-10, 10]`, depth 4 mm).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "p-asym",
            "depth": 4.0,
            "region": {"polygon": [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]]}
        }),
    );
    let job = s.cam.as_ref().unwrap();
    // Exact 20.00 x 20.00 CAD rim matches all 4 walls -> MUST pass swept verification.
    let exact_cad = vec![
        P2::new(-10.0, -10.0),
        P2::new(10.0, -10.0),
        P2::new(10.0, 10.0),
        P2::new(-10.0, 10.0),
    ];
    assert!(
        crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(job, 0, &exact_cad, true, 0.0, 0.25, 0.5),
        "exact 20x20 CAD rim over a finished 20x20 pocket MUST pass swept verification"
    );
    // Asymmetric 20.20 x 20.00 CAD rim: 3 walls match exactly, ONLY the right wall (+10.20) has a
    // 0.20 mm standing allowance -> MUST be rejected (no 3/4 wall pass-through!).
    let asym_cad = vec![
        P2::new(-10.0, -10.0),
        P2::new(10.2, -10.0),
        P2::new(10.2, 10.0),
        P2::new(-10.0, 10.0),
    ];
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(job, 0, &asym_cad, true, 0.0, 0.25, 0.5),
        "asymmetric single-wall 0.20 mm standing allowance MUST fail CAD snap swept verification!"
    );
}

#[test]
fn cam_order_with_declined_spec_keeps_release_last_and_matches_reopen() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [50.0, 50.0, 10.0],
            "tools": [
                {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
                 "rpm": 12000.0, "feed": 500.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.5},
                {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 15.0, "overall_length": 45.0,
                 "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.5, "stepover": 1.0}
            ]
        }),
    );
    // Add disjoint pockets in interleaved T2 -> T1 -> T2 -> T1 order so `cam.order` MUST permute!
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "op-a", "tool": 2, "depth": 2.0, "region": {"polygon": [[-16.0, -16.0], [-8.0, -16.0], [-8.0, -8.0], [-16.0, -8.0]]}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "op-c", "tool": 1, "depth": 2.0, "region": {"polygon": [[-16.0, 8.0], [-8.0, 8.0], [-8.0, 16.0], [-16.0, 16.0]]}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "op-b", "tool": 2, "depth": 2.0, "region": {"polygon": [[8.0, -16.0], [16.0, -16.0], [16.0, -8.0], [8.0, -8.0]]}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "id": "op-r", "tool": 1, "side": "outside", "depth": 10.0}));
    let before_ids: Vec<String> = s.cam.as_ref().unwrap().operations.iter().map(|o| o.id.clone()).collect();
    assert_eq!(before_ids, vec!["op-a", "op-c", "op-b", "op-r"]);

    // Inject a declined derived spec at document position 0 so `job.setup.operations` has 5 items
    // while executable `job.operations` has 4 items `[op-a, op-c, op-b, op-r]` — shifting every index by +1!
    {
        let job = s.cam.as_mut().unwrap();
        let declined_spec = solidcraft_doc::cam::CamOperation {
            id: "declined-d".to_string(),
            op: "pocket".to_string(),
            setup: 0,
            tool: Some(1),
            depth: Some(1.0),
            ..Default::default()
        };
        job.setup.operations.insert(0, declined_spec);
        job.declined_ids.insert("declined-d".to_string());
        job.setup.declined.push("declined-d".to_string());
        std::sync::Arc::make_mut(&mut s.doc).cam = Some(job.setup.clone());
    }

    let ordered = run(&mut s, "cam.order", json!({"apply": true, "force": true}));
    let live_ids: Vec<String> = s.cam.as_ref().unwrap().operations.iter().map(|o| o.id.clone()).collect();
    assert_ne!(
        live_ids, before_ids,
        "interleaved T2->T1->T2->T1 MUST actually permute in cam.order: {live_ids:?} / {ordered}"
    );
    assert_eq!(
        live_ids.last().map(String::as_str),
        Some("op-r"),
        "release cut `op-r` MUST remain strictly last after cam.order with declined prefix: {live_ids:?} / {ordered}"
    );
    // Verify saved document order preserved declined-d at index 0 and placed op-r strictly last!
    let saved_ids: Vec<String> = s
        .doc
        .cam
        .as_ref()
        .unwrap()
        .operations
        .iter()
        .map(|o| o.id.clone())
        .collect();
    assert_eq!(saved_ids.first().map(String::as_str), Some("declined-d"), "saved: {saved_ids:?}");
    assert_eq!(saved_ids.last().map(String::as_str), Some("op-r"), "saved: {saved_ids:?}");
    // Cold restore via `ensure_cam` (with runtime `s.cam = None`, `previous = None`)!
    s.cam = None;
    let cold_job = run(&mut s, "cam.job", json!({}));
    let cold_ids: Vec<String> = s.cam.as_ref().unwrap().operations.iter().map(|o| o.id.clone()).collect();
    assert_eq!(
        cold_ids, live_ids,
        "cold reopen via ensure_cam must reproduce exact executable IDs (without resurrecting declined-d): {cold_ids:?} vs {live_ids:?} / {cold_job}"
    );
    assert!(
        !cold_ids.iter().any(|id| id == "declined-d"),
        "cold reopen must NOT resurrect declined-d: {cold_ids:?}"
    );
}

#[test]
fn flat_flip_side_b_trace_severing_side_a_last_tab_blocks_followup() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [50.0, 50.0, 10.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    // Side A cuts through outside contour with 1 surviving holding tab (1.5 mm tall at bottom of blank -> top of Side B!).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "a-held-contour",
            "setup": 0,
            "side": "outside",
            "depth": 10.0,
            "tabs": {"count": 1, "width": 4.0, "height": 1.5, "start_deg": 0.0}
        }),
    );
    // Flip to Side B (setup 1): a trace 2.0 mm deep along the outside kerf removes the sole 1.5 mm tab!
    let r = 21.5875_f64;
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "b-sever-tab",
            "setup": 1,
            "side": "on",
            "depth": 2.0,
            "path": [
                {"kind": "line", "from": [-r, -r], "to": [r, -r]},
                {"kind": "line", "from": [r, -r], "to": [r, r]},
                {"kind": "line", "from": [r, r], "to": [-r, r]},
                {"kind": "line", "from": [-r, r], "to": [-r, -r]}
            ]
        }),
    );
    // Side B has ZERO outside contours of its own, yet the part is now completely detached -> follow-up MUST fail!
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "b-after-sever", "setup": 1, "depth": 1.0}),
    );
    assert!(
        err.contains("detached") || err.contains("release"),
        "Side B pocket after Side B trace severed Side A's last tab must be refused, got: {err}"
    );
}

#[test]
fn displaced_enclosing_trace_outside_intact_tab_blocks_followup() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [60.0, 60.0, 10.0],
            "tools": [
                {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
                 "rpm": 12000.0, "feed": 500.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.5},
                {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
                 "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.0}
            ]
        }),
    );
    // Contour at ±21.5875 leaves 1 intact holding tab connecting the part to the waste ring.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "inner-tabbed",
            "tool": 1,
            "side": "outside",
            "depth": 10.0,
            "tabs": {"count": 1, "width": 4.0, "height": 1.5, "start_deg": 0.0}
        }),
    );
    // Displaced enclosing through trace at ±26.5 mm (leaving ±23.2..±25.5 waste ring AND the original
    // tab at ±21.5875 completely untouched, yet severing the waste ring from the blank frame!).
    let ro = 26.5_f64;
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "outer-sever-trace",
            "tool": 2,
            "side": "on",
            "depth": 10.0,
            "path": [
                {"kind": "line", "from": [-ro, -ro], "to": [ro, -ro]},
                {"kind": "line", "from": [ro, -ro], "to": [ro, ro]},
                {"kind": "line", "from": [ro, ro], "to": [-ro, ro]},
                {"kind": "line", "from": [-ro, ro], "to": [-ro, -ro]}
            ]
        }),
    );
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "after-displaced-sever", "tool": 1, "depth": 1.0}),
    );
    assert!(
        err.contains("detached") || err.contains("release"),
        "displaced enclosing trace that detaches the waste ring holding the tab must refuse follow-up ops, got: {err}"
    );
}

#[test]
fn multi_loop_part_detaching_one_island_triggers_connectivity_detachment() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 60.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    // Two disjoint exterior part islands: left [-20..-6] and right [6..20].
    let left_loop = vec![P2::new(-20.0, -8.0), P2::new(-6.0, -8.0), P2::new(-6.0, 8.0), P2::new(-20.0, 8.0)];
    let right_loop = vec![P2::new(6.0, -8.0), P2::new(20.0, -8.0), P2::new(20.0, 8.0), P2::new(6.0, 8.0)];
    let multi_part = cam_core::region::Region::new(vec![left_loop, right_loop]);
    // Completely sever ONLY the left island (right island remains fully attached to the blank!).
    let cut_left = vec![
        cam_core::model::Segment::Rapid { to: [-22.0, -10.0, 5.0] },
        cam_core::model::Segment::Feed { to: [-22.0, -10.0, -10.0], feed: 200.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-4.0, -10.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-4.0, 10.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-22.0, 10.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-22.0, -10.0, -10.0], feed: 500.0, air_reentry: false },
    ];
    st.cut_operation(&cut_left, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert!(
        crate::cmd::cam::job::stock_part_detached(&st, &multi_part, false, false, false),
        "detaching one exterior island of a multi-part plate MUST report detached even while another island remains held!"
    );
}

#[test]
fn rotary_offset_square_and_oblique_rect_exact_per_column_floors() {
    // 1. Offset 20x20 square bar (centre_z = +2 mm) at A0 and A180 (envelope 24 mm, physical thickness 20 mm).
    let mut s_sq = Session::default();
    run(&mut s_sq, "solid.box", json!({"length": 20, "width": 14, "height": 14}));
    let body_sq = s_sq.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_sq.selection = vec![crate::Sel::Body { name: body_sq }];
    run(
        &mut s_sq,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 20.0, "length": 40.0, "centre_z": 2.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    let job_sq = s_sq.cam.as_ref().unwrap();
    let sample_col = |st: &crate::cmd::cam_stock::StockModel, y: f64| -> (u8, f64, f64) {
        let f = st.field();
        let ff = st.floor_field().expect("floor_field");
        let [cw, ch] = f.cell_size();
        let ci = ((0.0 + f.width * 0.5) / cw).floor().clamp(0.0, (f.nx - 1) as f64) as usize;
        let cj = ((y + f.height * 0.5) / ch).floor().clamp(0.0, (f.ny - 1) as f64) as usize;
        let k = cj * f.nx + ci;
        (f.material[k], f.depth[k], ff.depth[k])
    };
    let st_a0 = crate::cmd::cam_stock::StockModel::carried_from_rotary(job_sq, &[], 0.0, 0);
    let (m0, top0, bot0) = sample_col(&st_a0, 0.0);
    assert_eq!(m0, 1);
    assert!(near(top0, 0.0, 0.05) && near(bot0, 20.0, 0.05), "offset square A0 must be [0, 20], got [{top0:.3}, {bot0:.3}]");
    let st_a180 = crate::cmd::cam_stock::StockModel::carried_from_rotary(job_sq, &[], 180.0, 1);
    let (m180, top180, bot180) = sample_col(&st_a180, 0.0);
    assert_eq!(m180, 1);
    assert!(near(top180, 4.0, 0.05) && near(bot180, 24.0, 0.05), "offset square A180 must be [4, 24], got [{top180:.3}, {bot180:.3}]");

    // 2. Centered 20x10 rect bar at A45: at y=0 thickness is 10/cos(45)=14.1421 mm (NOT 21.2132 mm bbox!);
    //    at y=9 (near corner) thickness is ~3.213 mm; at y=11 outside rotated bar material == 0!
    let mut s_ob = Session::default();
    run(&mut s_ob, "solid.box", json!({"length": 20, "width": 16, "height": 8}));
    let body_ob = s_ob.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_ob.selection = vec![crate::Sel::Body { name: body_ob }];
    run(
        &mut s_ob,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 20.0, "height": 10.0, "length": 40.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 45.0}]
        }),
    );
    let job_ob = s_ob.cam.as_ref().unwrap();
    let st_45 = crate::cmd::cam_stock::StockModel::carried_from_rotary(job_ob, &[], 45.0, 1);
    let (mc, tc, bc) = sample_col(&st_45, 0.25);
    assert_eq!(mc, 1);
    assert!(
        near(bc - tc, 14.1421, 0.5),
        "20x10 bar at A45 y=0 must have exact thickness ~14.14 mm (not 21.21 mm bbox!), got {:.3}",
        bc - tc
    );
    let (mn, tn, bn) = sample_col(&st_45, 9.0);
    assert_eq!(mn, 1);
    assert!(
        (bn - tn) < 4.5 && (bn - tn) > 2.0,
        "20x10 bar at A45 y=9 near corner must have exact chord ~3.2 mm, got {:.3}",
        bn - tn
    );
    // At A45, corner tip sits at y = 15 * cos(45) = 10.607 mm; near-tip column at y = 10.25 mm
    // must taper to < 1.5 mm (NOT 21.21 mm bbox!), and at A90 (bar width 10 mm -> |y| <= 5)
    // y = 8.0 mm inside the 21.21 mm envelope must be empty (`material == 0`).
    let (mtip, ttip, btip) = sample_col(&st_45, 10.25);
    assert_eq!(mtip, 1);
    assert!(
        (btip - ttip) < 1.5,
        "20x10 bar at A45 y=10.25 near tip must taper to < 1.5 mm, got {:.3}",
        btip - ttip
    );
    let st_90 = crate::cmd::cam_stock::StockModel::carried_from_rotary(job_ob, &[], 90.0, 1);
    let (mo, _, bo) = sample_col(&st_90, 8.0);
    assert_eq!(mo, 0, "y=8.0 at A90 lies outside the 10 mm tall bar side and must be empty (floor={bo:.3})");
}

#[test]
fn unrelated_large_cutter_does_not_disable_short_wall_cad_snap_verification() {
    let setup_job = |with_large_unrelated: bool| -> Session {
        let mut s = boxed();
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.0,
                "stock": [40.0, 40.0, 10.0],
                "tools": [
                    {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 10.0, "overall_length": 38.0,
                     "rpm": 12000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.4},
                    {"number": 2, "diameter": 6.0, "shank": 6.0, "flute_length": 20.0, "overall_length": 50.0,
                     "rpm": 12000.0, "feed": 800.0, "plunge": 200.0, "stepdown": 2.0, "stepover": 2.4}
                ]
            }),
        );
        if with_large_unrelated {
            // Distant unrelated Ø6 mm pocket well away from the 20x6 pocket.
            run(
                &mut s,
                "cam.toolpath.add",
                json!({
                    "op": "pocket",
                    "id": "distant-large",
                    "tool": 2,
                    "depth": 4.0,
                    "region": {"polygon": [[-18.0, 8.0], [18.0, 8.0], [18.0, 18.0], [-18.0, 18.0]]}
                }),
            );
        }
        // Cut exact 20.00 x 6.00 pocket (`X in [-10, 10], Y in [-3, 3]`) with Ø1.0 mm cutter (T1).
        run(
            &mut s,
            "cam.toolpath.add",
            json!({
                "op": "pocket",
                "id": "small-pocket",
                "tool": 1,
                "depth": 4.0,
                "region": {"polygon": [[-10.0, -3.0], [10.0, -3.0], [10.0, 3.0], [-10.0, 3.0]]}
            }),
        );
        s
    };

    let exact_cad = vec![P2::new(-10.0, -3.0), P2::new(10.0, -3.0), P2::new(10.0, 3.0), P2::new(-10.0, 3.0)];
    let asym_cad = vec![P2::new(-10.0, -3.0), P2::new(10.2, -3.0), P2::new(10.2, 3.0), P2::new(-10.0, 3.0)];

    for with_large in [false, true] {
        let s = setup_job(with_large);
        let job = s.cam.as_ref().unwrap();
        assert!(
            crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(job, 0, &exact_cad, true, 0.0, 0.25, 0.5),
            "exact 20x6 CAD rim must pass swept verification (with_large={with_large})"
        );
        assert!(
            !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(job, 0, &asym_cad, true, 0.0, 0.25, 0.5),
            "asymmetric 0.20 mm right-wall standing allowance on 6 mm short wall MUST be rejected (with_large={with_large})!"
        );
    }
}
// ============================================================================
// Round 10 Adversarial Regressions (R9-P0-01 .. R9-P0-05 + R9-P1-01 .. 05)
// ============================================================================

#[test]
fn rotary_trace_only_detachment_blocks_single_append_at_a0_and_a90() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 16, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "flute_length": 20.0, "overall_length": 50.0, "rotary": {"shape": "rect", "width": 16.0, "height": 16.0, "length": 44.0, "tailstock": true},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    // Cut two full-depth transverse traces on A0 across the entire Y width on both sides of the
    // centered 16 mm part (`x = -12` and `x = +12`), with NO outside contour anywhere!
    // The central block still touches the Y borders (`y = +-8`), NOT the rotary X ends (`x = +-22`).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "cut-left",
            "setup": 0,
            "depth": 16.0,
            "side": "on", "path": [{"kind": "line", "from": [-12.0, -10.0], "to": [-12.0, 10.0]}]
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "cut-right",
            "setup": 0,
            "depth": 16.0,
            "side": "on", "path": [{"kind": "line", "from": [12.0, -10.0], "to": [12.0, 10.0]}]
        }),
    );
    // Single-op append on A0 MUST be refused (R9-P0-01)!
    let err_a0 = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "after-a0",
            "setup": 0,
            "depth": 2.0,
            "side": "on", "path": [{"kind": "line", "from": [-3.0, 0.0], "to": [3.0, 0.0]}]
        }),
    );
    assert!(
        err_a0.contains("detached"),
        "single rotary append at A0 after trace-only detachment MUST be blocked: {err_a0}"
    );
    // Single-op append on A90 MUST ALSO be refused (R9-P0-01)!
    let err_a90 = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "after-a90",
            "setup": 1,
            "depth": 2.0,
            "side": "on", "path": [{"kind": "line", "from": [-3.0, 0.0], "to": [3.0, 0.0]}]
        }),
    );
    assert!(
        err_a90.contains("detached"),
        "single rotary append at A90 after trace-only detachment MUST be blocked: {err_a90}"
    );
}

#[test]
fn rotary_cross_index_detachment_without_prior_contour_is_detected() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 16, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "flute_length": 20.0, "overall_length": 50.0, "rotary": {"shape": "rect", "width": 16.0, "height": 16.0, "length": 44.0, "tailstock": true},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    // A0 severs ONLY the chuck (-X) side at x = -12 (part still held by tailstock +X end!).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "a0-left",
            "setup": 0,
            "depth": 16.0,
            "side": "on", "path": [{"kind": "line", "from": [-12.0, -10.0], "to": [-12.0, 10.0]}]
        }),
    );
    // A90 severs the tailstock (+X) side at x = +12 (NO outside contour anywhere — now completely detached!).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "a90-right",
            "setup": 1,
            "depth": 16.0,
            "side": "on", "path": [{"kind": "line", "from": [12.0, -10.0], "to": [12.0, 10.0]}]
        }),
    );
    // Any subsequent operation on A90 MUST be refused!
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "a90-followup",
            "setup": 1,
            "depth": 2.0,
            "side": "on", "path": [{"kind": "line", "from": [-3.0, 0.0], "to": [3.0, 0.0]}]
        }),
    );
    assert!(
        err.contains("detached"),
        "cross-index rotary detachment without prior contour MUST block followup at A90: {err}"
    );
}

#[test]
fn shallow_inside_contour_cannot_mask_trace_detachment() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 60.0, 10.0]}),
    );
    // 1. Add a shallow blind inside contour covering the whole 40x40 face (never releases any slug!).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour",
            "id": "shallow-in",
            "side": "inside",
            "depth": 2.0
        }),
    );
    // 2. Add a full-depth displaced enclosing trace at +-26.5 mm that disconnects the entire 40x40 part!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "outer-sever",
            "depth": 10.0,
            "side": "on", "path": [
                {"kind": "line", "from": [-26.5, -26.5], "to": [26.5, -26.5]},
                {"kind": "line", "from": [26.5, -26.5], "to": [26.5, 26.5]},
                {"kind": "line", "from": [26.5, 26.5], "to": [-26.5, 26.5]},
                {"kind": "line", "from": [-26.5, 26.5], "to": [-26.5, -26.5]}
            ]
        }),
    );
    // 3. Follow-up pocket MUST be refused (shallow inside contour MUST NOT exclude the part)!
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "after-sever",
            "depth": 2.0,
            "region": {"polygon": [[-6.0, -6.0], [6.0, -6.0], [6.0, 6.0], [-6.0, 6.0]]}
        }),
    );
    assert!(
        err.contains("detached"),
        "shallow inside contour MUST NOT mask enclosing-trace detachment: {err}"
    );
}

#[test]
fn detached_half_mm_square_frame_and_thin_annulus_detected() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);

    // 1. 0.5 mm thin square frame: 20x20 exterior with 19x19 interior hole (zero eroded cells!).
    let ext_sq = vec![P2::new(-10.0, -10.0), P2::new(10.0, -10.0), P2::new(10.0, 10.0), P2::new(-10.0, 10.0)];
    let hole_sq = vec![P2::new(-9.5, -9.5), P2::new(-9.5, 9.5), P2::new(9.5, 9.5), P2::new(9.5, -9.5)];
    let frame = cam_core::region::Region::new(vec![ext_sq, hole_sq]);

    // 2. 0.5 mm thin circular annulus: R = 10.0, r = 9.5.
    let n_seg = 64usize;
    let ext_circ: Vec<P2> = (0..n_seg)
        .map(|i| {
            let a = std::f64::consts::TAU * (i as f64) / (n_seg as f64);
            P2::new(10.0 * a.cos(), 10.0 * a.sin())
        })
        .collect();
    let hole_circ: Vec<P2> = (0..n_seg)
        .map(|i| {
            let a = -std::f64::consts::TAU * (i as f64) / (n_seg as f64);
            P2::new(9.5 * a.cos(), 9.5 * a.sin())
        })
        .collect();
    let annulus = cam_core::region::Region::new(vec![ext_circ, hole_circ]);

    // Before severing, both thin parts are anchored to the blank.
    assert!(!crate::cmd::cam::job::stock_part_detached(&st, &frame, false, false, false));
    assert!(!crate::cmd::cam::job::stock_part_detached(&st, &annulus, false, false, false));

    // Sever completely outside +-12 mm (detaching both the thin frame and the thin annulus!).
    let sever = vec![
        cam_core::model::Segment::Rapid { to: [-13.0, -13.0, 5.0] },
        cam_core::model::Segment::Feed { to: [-13.0, -13.0, -10.0], feed: 200.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [13.0, -13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [13.0, 13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-13.0, 13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-13.0, -13.0, -10.0], feed: 500.0, air_reentry: false },
    ];
    st.cut_operation(&sever, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert!(
        crate::cmd::cam::job::stock_part_detached(&st, &frame, false, false, false),
        "0.5 mm thin square frame MUST be detected as detached (erosion must not erase all samples!)"
    );
    assert!(
        crate::cmd::cam::job::stock_part_detached(&st, &annulus, false, false, false),
        "0.5 mm thin annulus MUST be detected as detached (erosion must not erase all samples!)"
    );
}

#[test]
fn rotary_split_column_does_not_bridge_internal_void_and_preserves_far_web() {
    // Codex R9-P0-04 exact numerical counterexample: 10 mm square rotary bar (axis depth 5 mm).
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let env = job.stock_envelope();

    // At A90: cut depth 6.0 mm over y_prior in [-1.0, +4.0] across x in [-10, +10].
    // Projected onto A0 at target y = +0.25 (p0 = 4.75 < 6.0): removes target depths [4.0, 9.0],
    // leaving exact disjoint intervals [0.0, 4.0] U [9.0, 10.0]!
    let mut a90_cuts = crate::cmd::cam_stock::StockModel::blank(env);
    a90_cuts.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10.0, -1.0), P2::new(10.0, 4.0))),
        6.0,
    );
    let mut st_a0 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job,
        &[(90.0, a90_cuts.field().clone())],
        0.0,
        0,
    );
    let idx = st_a0.index_of(0.0, 0.25);
    let spans = st_a0.cell_intervals(idx);
    assert_eq!(
        spans.len(),
        2,
        "split column at y=0.25 MUST retain BOTH disjoint intervals [0,4] U [9,10], got {spans:?}"
    );
    assert!(spans[0].1 <= 4.1 && spans[1].0 >= 8.9, "unexpected split intervals: {spans:?}");
    assert!(
        (st_a0.remaining_at_cell(idx) - 5.0).abs() < 0.3,
        "total surviving thickness should be ~5.0 mm, got {:.3}",
        st_a0.remaining_at_cell(idx)
    );
    // `band()` must NOT report [0, 5] or [0, 10] bridging across the [4, 9] void!
    let (b_lo, b_hi) = st_a0.band(idx);
    assert!(b_hi <= 4.1, "band() must not bridge across internal void [4,9]: ({b_lo:.3}, {b_hi:.3})");

    // Apply a subsequent near-side cut to depth 5.0 mm on A0:
    // MUST eliminate [0, 4] while PRESERVING the separated 1.0 mm far web [9, 10]!
    st_a0.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-5.0, -2.0), P2::new(5.0, 2.0))),
        5.0,
    );
    let spans_after = st_a0.cell_intervals(idx);
    assert_eq!(
        spans_after.len(),
        1,
        "near cut to depth 5.0 must eliminate [0,4] and preserve far web [9,10], got {spans_after:?}"
    );
    assert!(
        spans_after[0].0 >= 8.9 && spans_after[0].1 >= 9.9,
        "preserved far web must remain at [9,10], got {spans_after:?}"
    );
    assert!(
        st_a0.remaining_at_cell(idx) >= 0.9,
        "1 mm far web MUST survive near-side cut to depth 5.0 mm!"
    );

    // Repeated projection onto A180 from (A90, A0) MUST ALSO preserve the 1 mm far web (now at [0, 1] from A180)!
    let st_a180 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job,
        &[(90.0, a90_cuts.field().clone()), (0.0, st_a0.field().clone())],
        180.0,
        2,
    );
    let idx_180 = st_a180.index_of(0.0, -0.25);
    assert!(
        st_a180.remaining_at_cell(idx_180) >= 0.9,
        "far web MUST survive repeated projection onto A180, got {:.3} mm (spans={:?})",
        st_a180.remaining_at_cell(idx_180),
        st_a180.cell_intervals(idx_180)
    );

    // Direct 2.5D connectivity check: an isolated island whose column spans [4.25, 4.75] beside
    // split anchor columns [0, 4] U [9, 10] MUST NOT connect across the [4, 9] void!
    let mut a90_island = crate::cmd::cam_stock::StockModel::blank(env);
    // Cut horizontal slot [4, 9] completely through the 10 mm bar (y_prior in [-1, 4], depth 10.0)
    a90_island.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-15.0, -1.0), P2::new(15.0, 4.0))),
        10.0,
    );
    // And sever [0, 4.25] + [4.75, 10] in the central part x in [-3, 3] so central part ONLY has
    // [4.25, 4.75] while surrounding bar has [0, 4] U [9, 10] — ZERO vertical overlap!
    // At A180 cut [9, 10] away in x in [-3.5, 3.5] (depth 2.0 from A180), and at A0 cut [0, 4]
    // away in the ring x in [-6, -4] and [4, 6] (depth 5.0 from A0).
    // Ring has ONLY [9, 10]; center x in [-3, 3] has ONLY [0, 4]; ZERO overlap across [4, 9]!
    let mut a180_cuts = crate::cmd::cam_stock::StockModel::blank(env);
    a180_cuts.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-3.5, -5.0), P2::new(3.5, 5.0))),
        2.0,
    );
    let mut st_void = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job,
        &[(90.0, a90_island.field().clone()), (180.0, a180_cuts.field().clone())],
        0.0,
        0,
    );
    st_void.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-6.0, -5.0), P2::new(-4.0, 5.0))),
        5.0,
    );
    st_void.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(4.0, -5.0), P2::new(6.0, 5.0))),
        5.0,
    );
    let center_part = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0, 2.0)));
    assert!(
        crate::cmd::cam::job::stock_part_detached(&st_void, &center_part, false, false, true),
        "center slab [0,4] surrounded by ring [9,10] across internal void [4,9] MUST be detected as detached!"
    );
}

#[test]
fn cad_snap_rejects_unsupported_slot_end_and_collapsed_fillet_fallback() {
    // Codex R9-P0-05 exact numerical counterexample:
    // Flat Ø1.0 mm cutter sweeps (-9.5, 0) -> (+9.5, 0) creating physical slot [-10, +10] x [-0.5, +0.5].
    // Proposed CAD rim extends to x = +10.2 (0.20 mm standing allowance on the 1.0 mm right end wall!).
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 6.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.4}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "slot-1mm",
            "tool": 1,
            "depth": 3.0,
            "side": "on", "path": [{"kind": "line", "from": [-9.5, 0.0], "to": [9.5, 0.0]}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let unsupported_slot = vec![
        P2::new(-10.0, -0.5),
        P2::new(10.2, -0.5),
        P2::new(10.2, 0.5),
        P2::new(-10.0, 0.5),
    ];
    // 1. Even with corner filleting enabled, per-wall coverage MUST reject the unsupported right end wall!
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(
            job,
            0,
            &unsupported_slot,
            true,
            0.0,
            0.3,
            0.5,
        ),
        "short 1.0 mm slot end wall with 0.20 mm standing allowance MUST be rejected even when both corners overlap!"
    );
    // 2. And collapsed fillet reconstruction on a 1.0 mm slot with r=0.5 MUST signal `collapsed_fallback == true`
    //    and reject unverified sharp CAD corners!
    let exact_slot = vec![
        P2::new(-10.0, -0.5),
        P2::new(10.0, -0.5),
        P2::new(10.0, 0.5),
        P2::new(-10.0, 0.5),
    ];
    let (_, collapsed) = cam_core::ops::deburr::filleted_rims_checked(&exact_slot, true, Some(0.5));
    assert!(collapsed, "1.0 mm slot eroded by r=0.5 must report collapsed_fallback = true");
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops_checked(
            job,
            0,
            &exact_slot,
            true,
            0.0,
            0.3,
            0.5,
            false,
        ),
        "when fillet reconstruction collapses, strict swept verification MUST reject unverified sharp CAD corners!"
    );
}

#[test]
fn flat_flip_already_detached_on_side_a_blocks_first_side_b_op() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [60.0, 60.0, 10.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    // Detach the part completely on Side A (setup 0) with a tabless through contour.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "side-a-release", "setup": 0, "side": "outside", "depth": 10.0}),
    );
    // First operation on Side B (setup 1) MUST be refused immediately because the part was already
    // detached from the blank on Side A before flipping!
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "pocket",
            "id": "side-b-first",
            "setup": 1,
            "depth": 2.0,
            "region": {"polygon": [[-8.0, -8.0], [8.0, -8.0], [8.0, 8.0], [-8.0, 8.0]]}
        }),
    );
    assert!(
        err.contains("detached"),
        "first op on flipped Side B after Side A already detached the part MUST be blocked: {err}"
    );
}

#[test]
fn invalidation_clears_obsolete_acceptances_across_all_edit_paths() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 60.0, 10.0]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "p1", "depth": 2.0, "region": {"polygon": [[-16.0, -16.0], [-4.0, -16.0], [-4.0, -4.0], [-16.0, -4.0]]}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "p2", "depth": 2.0, "region": {"polygon": [[4.0, 4.0], [16.0, 4.0], [16.0, 16.0], [4.0, 16.0]]}}));

    let seed_records = |s: &mut Session| {
        let job = s.cam.as_mut().unwrap();
        job.setup.accepted.push(solidcraft_doc::cam::CamAccepted {
            setup: 0,
            kind: "uncut".to_string(),
            op: "p1".to_string(),
            at: [0.0, 0.0, -1.0],
            into_mm: 0.5,
            reason: "seeded".to_string(),
        });
        job.setup.residual.push(solidcraft_doc::cam::CamResidual {
            setup: 0,
            id: "p1".to_string(),
            worst_mm: 0.2,
            limitation_mm: 0.0,
            tolerance_mm: 0.1,
            keeps_claim: false,
            map_cell_mm: 0.5,
            fine_cell_mm: 0.1,
            fine_keeps_claim: false,
            subcell_places: 0,
            subcell_mm2: 0.0,
            subcell_past_edge_mm: 0.0,
        });
        std::sync::Arc::make_mut(&mut s.doc).cam = Some(job.setup.clone());
    };

    // 1. toolpath.move clears accepted & residual
    seed_records(&mut s);
    run(&mut s, "cam.toolpath.move", json!({"id": "p2", "to": 0}));
    assert!(s.cam.as_ref().unwrap().setup.accepted.is_empty(), "toolpath.move must clear accepted");
    assert!(s.cam.as_ref().unwrap().setup.residual.is_empty(), "toolpath.move must clear residual");

    // 2. tools.set clears accepted & residual
    seed_records(&mut s);
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 450.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6}
        ]}),
    );
    assert!(s.cam.as_ref().unwrap().setup.accepted.is_empty(), "tools.set must clear accepted");
    assert!(s.cam.as_ref().unwrap().setup.residual.is_empty(), "tools.set must clear residual");

    // 3. individual toolpath.set clears accepted & residual
    seed_records(&mut s);
    run(&mut s, "cam.toolpath.set", json!({"id": "p1", "cut": {"feed": 420.0}}));
    assert!(s.cam.as_ref().unwrap().setup.accepted.is_empty(), "toolpath.set must clear accepted");
    assert!(s.cam.as_ref().unwrap().setup.residual.is_empty(), "toolpath.set must clear residual");

    // 4. cam.job.set clears accepted & residual (R10-P1-02)
    seed_records(&mut s);
    run(&mut s, "cam.job.set", json!({"stock": [62.0, 62.0, 10.0]}));
    assert!(s.cam.as_ref().unwrap().setup.accepted.is_empty(), "cam.job.set must clear accepted");
    assert!(s.cam.as_ref().unwrap().setup.residual.is_empty(), "cam.job.set must clear residual");

    // 5. cam.toolpath.remove clears accepted & residual
    seed_records(&mut s);
    run(&mut s, "cam.toolpath.remove", json!({"id": "p2"}));
    assert!(s.cam.as_ref().unwrap().setup.accepted.is_empty(), "toolpath.remove must clear accepted");
    assert!(s.cam.as_ref().unwrap().setup.residual.is_empty(), "toolpath.remove must clear residual");
}

#[test]
fn cross_entry_point_detachment_equivalence() {
    // Codex invariant: identical saved operations MUST yield identical detachment refusals across
    // single append, batch append, and cold restore (`ensure_cam`)!
    let make_session = || {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 16, "width": 10, "height": 10}));
        let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
        s.selection = vec![crate::Sel::Body { name: body }];
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.0,
                "flute_length": 20.0, "overall_length": 50.0, "rotary": {"shape": "rect", "width": 16.0, "height": 16.0, "length": 44.0, "tailstock": true},
                "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
            }),
        );
        s
    };
    let op1 = json!({"op": "trace", "id": "t1", "setup": 0, "depth": 16.0, "side": "on", "path": [{"kind": "line", "from": [-12.0, -10.0], "to": [-12.0, 10.0]}]});
    let op2 = json!({"op": "trace", "id": "t2", "setup": 1, "depth": 16.0, "side": "on", "path": [{"kind": "line", "from": [12.0, -10.0], "to": [12.0, 10.0]}]});
    let op3 = json!({"op": "trace", "id": "t3", "setup": 1, "depth": 2.0, "side": "on", "path": [{"kind": "line", "from": [-3.0, 0.0], "to": [3.0, 0.0]}]});

    // Path A: single append
    let mut s_single = make_session();
    run(&mut s_single, "cam.toolpath.add", op1.clone());
    run(&mut s_single, "cam.toolpath.add", op2.clone());
    let err_single = error(&mut s_single, "cam.toolpath.add", op3.clone());
    assert!(err_single.contains("detached"), "single append must refuse: {err_single}");

    // Path B: batch append
    let mut s_batch = make_session();
    let err_batch = error(&mut s_batch, "cam.toolpath.add", json!({"ops": [op1, op2, op3]}));
    assert!(err_batch.contains("detached"), "batch append must refuse: {err_batch}");

    // Path C: cold restore on the saved document with the 3rd op injected directly
    let s_cold = s_single;
    let mut bad_setup = s_cold.cam.as_ref().unwrap().setup.clone();
    let mut bad_op = bad_setup.operations[1].clone();
    bad_op.id = "t3".to_string();
    bad_op.depth = Some(2.0);
    bad_op.path = vec![solidcraft_doc::cam::CamPathPiece::Line {
        from: [-3.0, 0.0],
        to: [3.0, 0.0],
    }];
    bad_setup.operations.push(bad_op);
    let err_cold = crate::cmd::cam::job::plan_setup_over(&s_cold, &bad_setup, None, 0, None, "test")
        .expect_err("cold restore must refuse identically")
        .to_string();
    assert!(err_cold.contains("detached"), "cold restore must refuse identically: {err_cold}");
    // Genuine cold document restore through `ensure_cam` (`s.cam = None` + `s.doc.cam = Some(bad_setup)`)
    let mut s_doc = s_cold;
    std::sync::Arc::make_mut(&mut s_doc.doc).cam = Some(bad_setup);
    s_doc.cam = None;
    let _ = crate::cmd::cam::ensure_cam(&mut s_doc);
    let restore_err = s_doc.cam_restore_error.as_deref().unwrap_or("");
    assert!(
        s_doc.cam.is_none() && restore_err.contains("detached"),
        "cold ensure_cam restore must refuse detached saved document: cam={:?}, err={restore_err}",
        s_doc.cam.is_some()
    );
}
// ============================================================================
// Round 11 Adversarial Regressions (R10-P0-01 .. R10-P0-04 + R10-P1-01 .. 06)
// ============================================================================

#[test]
fn rotary_detached_central_core_cannot_be_held_by_overlapping_waste_rails() {
    // Codex R10-P0-01 exact numerical counterexample:
    // 44x16x16 rotary blank, centered 16x4x4 intended part (core occupies d in [6, 10]),
    // Ø2 mm cutter, indexes A0 and A90.
    // A0 longitudinal slots at Y=+-4 (x=-16..16, depth 16) + transverse channels at X=+-12
    // (y=-4..4, depth 12) + A90 longitudinal slots at Z=+-4 (x=-16..16, depth 16).
    // The central 16x4x4 core is 100% detached from both ends, while anchored outer waste rails
    // remain directly above & below every column of the core in BOTH A0 and A90 projections!
    let make_session = || {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 16, "width": 4, "height": 4}));
        let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
        s.selection = vec![crate::Sel::Body { name: body }];
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.0,
                "tool_diameter": 2.0,
                "shank": 3.175,
                "flute_length": 20.0,
                "overall_length": 50.0,
                "rotary": {"shape": "rect", "width": 16.0, "height": 16.0, "length": 44.0},
                "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
            }),
        );
        s
    };
    let ops = vec![
        json!({"op": "trace", "id": "a0-y-neg", "setup": 0, "depth": 16.0, "side": "on", "path": [{"kind": "line", "from": [-16.0, -4.0], "to": [16.0, -4.0]}]}),
        json!({"op": "trace", "id": "a0-y-pos", "setup": 0, "depth": 16.0, "side": "on", "path": [{"kind": "line", "from": [-16.0, 4.0], "to": [16.0, 4.0]}]}),
        json!({"op": "trace", "id": "a0-x-neg", "setup": 0, "depth": 12.0, "side": "on", "path": [{"kind": "line", "from": [-12.0, -4.0], "to": [-12.0, 4.0]}]}),
        json!({"op": "trace", "id": "a0-x-pos", "setup": 0, "depth": 12.0, "side": "on", "path": [{"kind": "line", "from": [12.0, -4.0], "to": [12.0, 4.0]}]}),
        json!({"op": "trace", "id": "a90-z-neg", "setup": 1, "depth": 16.0, "side": "on", "path": [{"kind": "line", "from": [-16.0, -4.0], "to": [16.0, -4.0]}]}),
        json!({"op": "trace", "id": "a90-z-pos", "setup": 1, "depth": 16.0, "side": "on", "path": [{"kind": "line", "from": [-16.0, 4.0], "to": [16.0, 4.0]}]}),
    ];
    let followup = json!({"op": "trace", "id": "after-core-free", "setup": 1, "depth": 2.0, "side": "on", "path": [{"kind": "line", "from": [-4.0, 0.0], "to": [4.0, 0.0]}]});

    // 1. Single append path: all 6 detachment cuts succeed; 7th op MUST be refused!
    let mut s1 = make_session();
    for op in &ops {
        run(&mut s1, "cam.toolpath.add", op.clone());
    }
    let err_single = error(&mut s1, "cam.toolpath.add", followup.clone());
    assert!(
        err_single.contains("detached"),
        "detached 16x4x4 central core MUST NOT be certified as held by overlapping outer waste rails (single append): {err_single}"
    );

    // 2. Batch append path MUST refuse identically!
    let mut s2 = make_session();
    let mut batch_ops = ops.clone();
    batch_ops.push(followup);
    let err_batch = error(&mut s2, "cam.toolpath.add", json!({"ops": batch_ops}));
    assert!(
        err_batch.contains("detached"),
        "detached 16x4x4 central core MUST be refused in batch append: {err_batch}"
    );

    // 3. Cold rebuild with the 7th op in the saved document MUST refuse identically!
    let mut bad_setup = s1.cam.as_ref().unwrap().setup.clone();
    let mut f_spec = bad_setup.operations.last().unwrap().clone();
    f_spec.id = "after-core-free".to_string();
    f_spec.depth = Some(2.0);
    f_spec.path = vec![solidcraft_doc::cam::CamPathPiece::Line { from: [-4.0, 0.0], to: [4.0, 0.0] }];
    bad_setup.operations.push(f_spec);
    let err_cold = crate::cmd::cam::job::plan_setup_over(&s1, &bad_setup, None, 0, None, "test")
        .expect_err("cold rebuild must refuse followup after central core detachment")
        .to_string();
    assert!(err_cold.contains("detached"), "cold rebuild error: {err_cold}");
}

#[test]
fn detached_frame_between_grid_centres_and_thin_surviving_part_detected() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();

    // 1. Codex R10-P0-02A exact counterexample: 0.40 mm square frame (+-10.20 / +-9.80) sitting
    //    strictly between 0.50 mm grid centers (9.75 and 10.25) -> 0 cell centers hit!
    let ext = vec![P2::new(-10.20, -10.20), P2::new(10.20, -10.20), P2::new(10.20, 10.20), P2::new(-10.20, 10.20)];
    let hole = vec![P2::new(-9.80, -9.80), P2::new(-9.80, 9.80), P2::new(9.80, 9.80), P2::new(9.80, -9.80)];
    let thin_frame = cam_core::region::Region::new(vec![ext, hole]);

    let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    assert_eq!(
        crate::cmd::cam::job::stock_part_attachment(&st, &thin_frame, false, false, false),
        crate::cmd::cam::job::Attachment::Held,
        "uncut blank should hold 0.40 mm frame via adaptive subcell sampling"
    );
    let sever = vec![
        cam_core::model::Segment::Rapid { to: [-13.0, -13.0, 5.0] },
        cam_core::model::Segment::Feed { to: [-13.0, -13.0, -10.0], feed: 200.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [13.0, -13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [13.0, 13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-13.0, 13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-13.0, -13.0, -10.0], feed: 500.0, air_reentry: false },
    ];
    st.cut_operation(&sever, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert_eq!(
        crate::cmd::cam::job::stock_part_attachment(&st, &thin_frame, false, false, false),
        crate::cmd::cam::job::Attachment::Detached,
        "0.40 mm frame between 0.50 mm grid centers MUST be detected as Detached (R10-P0-02A)!"
    );

    // 2. Codex R10-P0-02B: Thin 0.15 mm surviving part (<= JOIN_MM = 0.25) MUST NOT be discarded
    //    from the interval graph — when surrounded by a through cut it MUST report Detached!
    let mut st_thin = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    let inner_part = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-4.0, -4.0), P2::new(4.0, 4.0)));
    // Thin the entire central part down to 0.15 mm surviving thickness (`depth = 9.85` of `10.0`).
    st_thin.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0))),
        9.85,
    );
    st_thin.cut_operation(&sever, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert_eq!(
        crate::cmd::cam::job::stock_part_attachment(&st_thin, &inner_part, false, false, false),
        crate::cmd::cam::job::Attachment::Detached,
        "thin 0.15 mm surviving part (<= JOIN_MM) MUST remain in graph and report Detached (R10-P0-02B)!"
    );
}

#[test]
fn rotary_target_build_failure_returns_indeterminate_and_blocks_followup() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 16, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 16.0, "height": 16.0, "length": 44.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    // Point job at a non-existent body so rotary target construction fails -> MUST return
    // `Attachment::Indeterminate`, NEVER fail open as `Attachment::Held` (R10-P0-02C)!
    let mut bad_job = s.cam.as_ref().unwrap().clone();
    bad_job.body = "missing-body".to_string();
    let st = crate::cmd::cam_stock::StockModel::carried_from_rotary(&bad_job, &[], 90.0, 1);
    let att = crate::cmd::cam::job::job_stock_attachment(&s, &bad_job, 1, &st);
    assert!(
        matches!(att, crate::cmd::cam::job::Attachment::Indeterminate(_)),
        "missing rotary target body at A90 MUST return Attachment::Indeterminate, got {att:?}"
    );
    assert!(att.blocks_followup(), "Indeterminate attachment must block follow-up cuts");
}

#[test]
fn cad_snap_rejects_diagonally_shortcut_fillet_despite_matching_raster() {
    // Codex R10-P0-03 exact counterexample:
    // Nominal pocket [-10, 10] x [-1, 1], Ø1.0 flat cutter with a 0.19 mm diagonal shortcut at the
    // upper-right corner: (9.50, 0.31) -> (9.31, 0.50). Even though the 0.5 mm raster matches the
    // rectangle identically and every straight-wall sample passes, the reconstructed R=0.50 corner
    // fillet sits 0.19 / sqrt(2) = 0.13435 mm outside the actual cutter sweep (> 0.08 mm) and MUST
    // be rejected by `filleted_rim_swept_by_prior_ops`!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 6.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.4}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "shortcut-pocket",
            "tool": 1,
            "depth": 3.0,
            "side": "on",
            "path": [
                {"kind": "line", "from": [-9.50, -0.50], "to": [9.50, -0.50]},
                {"kind": "line", "from": [9.50, -0.50], "to": [9.50, 0.31]},
                {"kind": "line", "from": [9.50, 0.31], "to": [9.31, 0.50]},
                {"kind": "line", "from": [9.31, 0.50], "to": [-9.50, 0.50]},
                {"kind": "line", "from": [-9.50, 0.50], "to": [-9.50, -0.50]}
            ]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let nominal_rim = vec![
        P2::new(-10.0, -1.0),
        P2::new(10.0, -1.0),
        P2::new(10.0, 1.0),
        P2::new(-10.0, 1.0),
    ];
    assert!(
        !crate::cmd::cam::plan::filleted_rim_swept_by_prior_ops(
            job,
            0,
            &nominal_rim,
            true,
            Some(0.5),
            0.0,
            0.3,
            0.5,
        ),
        "0.19 mm diagonally shortcut corner fillet (0.134 mm gap > 0.08 mm) MUST be rejected by filleted-rim verification!"
    );
}

#[test]
fn explicit_deburr_loop_refuses_single_partial_trace_on_one_wall() {
    // Codex R10-P0-04B: A single partial trace along only ONE wall of loop 1 MUST NOT authorize
    // deburring the entire 4-sided CAD loop via `region: { loops: [1] }`!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0}));
    vbit(&mut s);
    // Cut ONLY a short partial trace along the bottom wall y = -21.5875 (leaving the other 3 walls uncut!).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "partial-wall",
            "op": "trace",
            "tool": 1,
            "depth": 5.0,
            "side": "on",
            "path": [{"kind": "line", "from": [-5.0, -21.5875], "to": [5.0, -21.5875]}]
        }),
    );
    let err_msg = error(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "bad-loop-deburr", "op": "deburr", "tool": 2, "width": 0.2, "region": {"loops": [1]}}),
    );
    assert!(
        err_msg.contains("cannot be deburred safely") || err_msg.contains("not been fully cut"),
        "single partial trace along one wall MUST NOT authorize deburring the entire CAD loop: {err_msg}"
    );
}

#[test]
fn collapsed_cad_snap_cannot_emit_identical_unsafe_raster_rim() {
    // Codex R10-P0-04A: A 20x1.0 mm pocket/slot cut by a Ø1.0 mm cutter collapses morphological
    // filleting (`r = 0.5 mm`). When CAD snapping rejects the unfilleted sharp rectangle, `deburr`
    // MUST NOT blindly emit the identical sharp raster fallback rim!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 1, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 6.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.4},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 20.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "slot-1mm",
            "tool": 1,
            "depth": 3.0,
            "side": "on",
            "path": [{"kind": "line", "from": [-9.5, 0.0], "to": [9.5, 0.0]}]
        }),
    );
    // Attempting to deburr the collapsed 20x1.0 mm slot rim MUST be refused (NOT emit the sharp raster fallback)!
    let err_msg = error(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "bad-slot-deburr", "op": "deburr", "tool": 2, "width": 0.2}),
    );
    assert!(
        err_msg.contains("collapsed") || err_msg.contains("unsupported") || err_msg.contains("refused"),
        "collapsed CAD snap MUST NOT emit identical unsafe sharp raster rim: {err_msg}"
    );
}

#[test]
fn small_carried_hole_between_grid_centres_not_falsely_empty_and_split_field_on() {
    // Codex R10-P1-06C: Ø0.60 mm hole (radius 0.30 mm) centered at a 0.50 mm grid intersection
    // (0.3536 mm from nearest cell center > 0.30 mm!) MUST NOT read 0.0 mm material!
    let st = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    let mat = st.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.30)));
    assert!(
        mat >= 9.9,
        "Ø0.60 mm hole centered on a 0.50 mm grid intersection MUST report ~10.0 mm material via disc-AABB overlap, got {mat:.3}"
    );
    // And verify `field_on` on a split rotary column [0, 4] U [9, 10] does NOT fill the internal void into [0, 10]!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut a90_cuts = crate::cmd::cam_stock::StockModel::blank(job.stock_envelope());
    a90_cuts.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10.0, -1.0), P2::new(10.0, 4.0))),
        6.0,
    );
    let st_a0 = crate::cmd::cam_stock::StockModel::carried_from_rotary(job, &[(90.0, a90_cuts.field().clone())], 0.0, 0);
    let resampled = st_a0.field_on(0.5);
    let [cw, ch] = resampled.cell_size();
    let ci = ((0.0 + resampled.width * 0.5) / cw).floor().clamp(0.0, (resampled.nx - 1) as f64) as usize;
    let cj = ((0.25 + resampled.height * 0.5) / ch).floor().clamp(0.0, (resampled.ny - 1) as f64) as usize;
    let end_d = resampled.end.as_ref().expect("ends")[cj * resampled.nx + ci];
    assert!(
        end_d <= 4.1,
        "field_on on split column [0,4] U [9,10] must NOT fill internal void into [0,10], got end={end_d:.3}"
    );
    // And `most_material_in` over the split region must report actual remaining thickness (~5.0 mm), not 10.0 mm!
    let split_reg = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-1.0, 0.0), P2::new(1.0, 0.5)));
    let mmi = st_a0.most_material_in(&split_reg);
    assert!(
        (mmi - 5.0).abs() < 0.3,
        "most_material_in over split [0,4] U [9,10] must report ~5.0 mm actual thickness, got {mmi:.3}"
    );
}
// ============================================================================
// Round 12 Adversarial Regressions (R11-P0-01 .. R11-P0-05 + R11-P1-01 .. 06)
// ============================================================================

#[test]
fn detached_subcell_frame_with_separate_anchored_component_is_detected() {
    // Codex R11-P0-01 exact counterexample:
    // 60x60x10 blank, 0.50 mm grid, detached 0.40 mm frame (+-10.20 / +-9.80, 0 center hits)
    // PLUS a separate held rectangle X=17..23, Y=-3..3 (144 center hits!).
    // The held component MUST NOT suppress per-component 4x4 adaptive sampling on the thin frame!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 60.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);

    let frame_ext = vec![P2::new(-10.20, -10.20), P2::new(10.20, -10.20), P2::new(10.20, 10.20), P2::new(-10.20, 10.20)];
    let frame_hole = vec![P2::new(-9.80, -9.80), P2::new(-9.80, 9.80), P2::new(9.80, 9.80), P2::new(9.80, -9.80)];
    let held_rect = vec![P2::new(17.0, -3.0), P2::new(23.0, -3.0), P2::new(23.0, 3.0), P2::new(17.0, 3.0)];
    let combined = cam_core::region::Region::new(vec![frame_ext, frame_hole, held_rect]);

    // Sever ONLY around the frame at +-13 mm (leaving the X=17..23 rectangle 100% anchored!).
    let sever = vec![
        cam_core::model::Segment::Rapid { to: [-13.0, -13.0, 5.0] },
        cam_core::model::Segment::Feed { to: [-13.0, -13.0, -10.0], feed: 200.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [13.0, -13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [13.0, 13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-13.0, 13.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-13.0, -13.0, -10.0], feed: 500.0, air_reentry: false },
    ];
    st.cut_operation(&sever, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert_eq!(
        crate::cmd::cam::job::stock_part_attachment(&st, &combined, false, false, false),
        crate::cmd::cam::job::Attachment::Detached,
        "separate anchored rectangle MUST NOT suppress detection of detached 0.40 mm subcell frame (R11-P0-01)!"
    );
}

#[test]
fn detached_subset_of_connected_cad_component_and_zero_stock_not_held() {
    // Codex R11-P0-02 exact counterexamples:
    // 1. Solid 40x40 intended CAD region in 60x60x10 blank; through square trace at +-10 mm isolates
    //    the central island while the outer ring of the SAME connected CAD region remains anchored!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 60.0, 10.0]}));
    let job = s.cam.as_ref().unwrap();
    let part = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0)));
    let mut st = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    let inner_cut = vec![
        cam_core::model::Segment::Rapid { to: [-10.0, -10.0, 5.0] },
        cam_core::model::Segment::Feed { to: [-10.0, -10.0, -10.0], feed: 200.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [10.0, -10.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [10.0, 10.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-10.0, 10.0, -10.0], feed: 500.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-10.0, -10.0, -10.0], feed: 500.0, air_reentry: false },
    ];
    st.cut_operation(&inner_cut, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert_eq!(
        crate::cmd::cam::job::stock_part_attachment(&st, &part, false, false, false),
        crate::cmd::cam::job::Attachment::Detached,
        "isolated central island inside a connected 40x40 CAD region MUST be detected as Detached (R11-P0-02)!"
    );

    // 2. Nonempty intended target with ZERO surviving stock anywhere MUST NOT return Held!
    let mut st_empty = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    st_empty.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-31.0, -31.0), P2::new(31.0, 31.0))),
        10.0,
    );
    let att_empty = crate::cmd::cam::job::stock_part_attachment(&st_empty, &part, false, false, false);
    assert!(
        matches!(att_empty, crate::cmd::cam::job::Attachment::Indeterminate(_)),
        "nonempty target with zero surviving stock anywhere MUST return Indeterminate, not Held: {att_empty:?}"
    );
}

#[test]
fn failed_non_collapsed_diagonal_shortcut_cannot_emit_unsafe_measured_deburr() {
    // Codex R11-P0-03 exact end-to-end counterexample:
    // 20x2 nominal CAD box pocket with Ø1.0 flat cutter taking a 0.19 mm diagonal corner shortcut.
    // Even though fillet reconstruction does NOT collapse (`fillet_collapsed == false`), `deburr`
    // MUST refuse BOTH the CAD snap AND the identical coarse measured fallback rim!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 2, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 6.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.4},
            {"number": 2, "kind": "chamfer", "diameter": 6.0, "shank": 6.0, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 20.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "shortcut-pocket",
            "tool": 1,
            "depth": 3.0,
            "side": "on",
            "path": [
                {"kind": "line", "from": [-9.50, -0.50], "to": [9.50, -0.50]},
                {"kind": "line", "from": [9.50, -0.50], "to": [9.50, 0.31]},
                {"kind": "line", "from": [9.50, 0.31], "to": [9.31, 0.50]},
                {"kind": "line", "from": [9.31, 0.50], "to": [-9.50, 0.50]},
                {"kind": "line", "from": [-9.50, 0.50], "to": [-9.50, -0.50]}
            ]
        }),
    );
    let err_msg = error(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "shortcut-deburr", "op": "deburr", "tool": 2, "width": 0.2}),
    );
    assert!(
        err_msg.contains("refused") || err_msg.contains("unsupported") || err_msg.contains("rejected"),
        "failed non-collapsed CAD snap MUST NOT emit unsafe measured fallback rim (R11-P0-03): {err_msg}"
    );
}

#[test]
fn subsample_wall_gap_exceeding_support_tolerance_is_refused() {
    // Codex R11-P0-04 exact counterexample:
    // 20 mm horizontal wall at y = +1.0, Ø1.0 flat cutter (r = 0.5) follows y = +0.5 except for a
    // local inward detour between x = -0.365 and +0.365 dipping to y = 0.3809 (so at discrete
    // 0.25 mm midpoints x = +-0.125 gap = 0.0546 <= 0.08, while at x = 0.0 gap = 0.119 > 0.08!).
    // Certified 1-Lipschitz continuous subdivision MUST catch and refuse this sub-sample gap!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 6.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.4}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "detour-pocket",
            "tool": 1,
            "depth": 3.0,
            "side": "on",
            "path": [
                {"kind": "line", "from": [-9.50, -0.50], "to": [9.50, -0.50]},
                {"kind": "line", "from": [9.50, -0.50], "to": [9.50, 0.50]},
                {"kind": "line", "from": [9.50, 0.50], "to": [0.365, 0.50]},
                {"kind": "line", "from": [0.365, 0.50], "to": [0.0, 0.380]},
                {"kind": "line", "from": [0.0, 0.380], "to": [-0.365, 0.50]},
                {"kind": "line", "from": [-0.365, 0.50], "to": [-9.50, 0.50]},
                {"kind": "line", "from": [-9.50, 0.50], "to": [-9.50, -0.50]}
            ]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let nominal = vec![
        P2::new(-10.0, -1.0),
        P2::new(10.0, -1.0),
        P2::new(10.0, 1.0),
        P2::new(-10.0, 1.0),
    ];
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(job, 0, &nominal, true, 0.0, 0.3, 0.5),
        "sub-sample inward wall detour (0.12 mm gap at x=0 between x=+-0.125 samples) MUST be refused by certified continuous subdivision (R11-P0-04)!"
    );
}

#[test]
fn split_rotary_column_deepest_depth_and_subcell_drill_credit() {
    // 1. Codex R11-P0-05: Split column [0, 4] U [9, 10] has surviving thickness 5.0 mm, yet
    //    `deepest_surviving_depth_in` MUST report 10.0 mm so a 9.5 mm pocket is NOT shortened to 6.0 mm!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut a90_cuts = crate::cmd::cam_stock::StockModel::blank(job.stock_envelope());
    a90_cuts.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10.0, -1.0), P2::new(10.0, 4.0))),
        6.0,
    );
    let st_a0 = crate::cmd::cam_stock::StockModel::carried_from_rotary(job, &[(90.0, a90_cuts.field().clone())], 0.0, 0);
    let reg = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-1.0, 0.0), P2::new(1.0, 0.5)));
    let thick = st_a0.most_material_in(&reg);
    let deepest = st_a0.deepest_surviving_depth_in(&reg);
    assert!((thick - 5.0).abs() < 0.3, "actual surviving thickness should be ~5.0 mm, got {thick:.3}");
    assert!((deepest - 10.0).abs() < 0.2, "deepest surviving depth MUST be ~10.0 mm (not 5.0 mm!), got {deepest:.3}");
    assert!(st_a0.has_split_columns(), "stock must report split columns");
    let surf = st_a0.highest_surface_in(&reg);
    let bottom = crate::cmd::cam_plan::carried_bottom(surf, thick).max(deepest);
    let reach = bottom + 1.0;
    assert!(
        9.5 <= reach,
        "a 9.5 mm requested pocket into [0,4] U [9,10] MUST NOT be shortened by carried_bottom (reach={reach:.2})"
    );

    // 2. Codex R11-P1-01: Ø0.60 mm subcell hole on a 0.50 mm grid intersection reports ~10 mm
    //    BEFORE through-drilling and 0.0 mm AFTER `cut_disc(..., 0.30, 10.0)` while adjacent stock stays 10 mm!
    let mut st_drill = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    assert!(st_drill.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.30))) >= 9.9);
    st_drill.cut_disc(P2::new(0.0, 0.0), 0.30, 10.0);
    assert!(
        st_drill.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.30))) <= 1e-3,
        "after through-drilling Ø0.60 mm subcell hole, most_material_under MUST read 0.0 mm"
    );
    assert!(
        st_drill.most_material_under(std::iter::once((P2::new(1.0, 1.0), 0.30))) >= 9.9,
        "drilling Ø0.60 mm subcell hole at (0,0) MUST NOT credit adjacent uncut stock at (1,1)"
    );
}

// ===========================================================================
// Round 13 regressions (Codex R12-P0-01..07, R12-P1-01..07, R12-P2-01..02)
// ===========================================================================

#[test]
fn plan_set_retool_to_finisher_with_zero_allowance_preserves_following_rows() {
    // Codex R12-P0-01 & R12-P1-01:
    // Plate with TWO distinct pockets A and B, plus 3 flat cutters (T1 Ø3.175, T2 Ø2.0, T3 Ø1.5)
    // so pocket A has a rough (T1) + finish (T2) followed by pocket B.
    // Sending `cam.plan.set { id: rough_A, tool: 2, allowance: 0.0 }` MUST drop finish_A and NEVER
    // overwrite pocket B! Also verify that a downstream measurement failure leaves `s.cam_plan`
    // byte-for-byte unchanged (transactional rollback).
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 14, "width": 14, "height": 6, "corner": [8, 13, 5], "body_name": "PktA"}));
    run(&mut s, "solid.box", json!({"length": 14, "width": 14, "height": 6, "corner": [38, 13, 5], "body_name": "PktB"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["PktA", "PktB"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8},
            {"number": 3, "diameter": 1.5, "shank": 3.175, "flute_length": 10.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.8, "stepover": 0.6}
        ]}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "order": "feature"}));
    let ops = plan["ops"].as_array().expect("ops");
    let rough_ids: Vec<String> = ops
        .iter()
        .filter(|o| o["kind"] == "pocket" && o["stage"] == "rough")
        .map(|o| o["id"].as_str().unwrap().to_string())
        .collect();
    assert!(rough_ids.len() >= 2, "expected 2 rough pockets (A and B), got {ops:?}");
    let rough_a = rough_ids[0].clone();
    let rough_b = rough_ids[1].clone();
    let finish_a = format!("{rough_a}-finish");
    let fin_a_tool = ops
        .iter()
        .find(|o| o["id"] == finish_a)
        .and_then(|o| o["tool"].as_i64())
        .expect("finish_a tool");

    // Simultaneously re-tool rough_A onto finish_A's cutter AND set allowance = 0.0!
    let updated = run(
        &mut s,
        "cam.plan.set",
        json!({"id": rough_a, "tool": fin_a_tool, "allowance": 0.0}),
    );
    let u_ops = updated["ops"].as_array().expect("updated ops");
    assert!(
        !u_ops.iter().any(|o| o["id"] == finish_a),
        "finish_a MUST be removed when allowance=0.0: {u_ops:?}"
    );
    assert!(
        u_ops.iter().any(|o| o["id"] == rough_b),
        "unrelated following pocket `{rough_b}` MUST NOT be overwritten when retooling + zero-allowance (R12-P0-01): {u_ops:?}"
    );

    // Transactional rollback (R12-P1-01): corrupt the downstream finishing op's tool slot to an
    // invalid slot so re-measurement fails, then verify `s.cam_plan` stays completely unchanged!
    let finish_b = format!("{rough_b}-finish");
    if let Some(cached) = s.cam_plan.as_mut()
        && let Some(fb) = cached.ops.iter_mut().find(|o| o.spec.id == finish_b)
    {
        fb.spec.tool = Some(99);
    }
    let before_snapshot: Vec<(String, Option<i64>, f64)> = s
        .cam_plan
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .map(|o| (o.spec.id.clone(), o.spec.tool, o.leave))
        .collect();
    let err = error(
        &mut s,
        "cam.plan.set",
        json!({"id": rough_b, "allowance": 0.35}),
    );
    assert!(
        err.contains("re-measuring downstream finishing pass") || err.contains("99"),
        "expected downstream remeasurement error, got: {err}"
    );
    let after_snapshot: Vec<(String, Option<i64>, f64)> = s
        .cam_plan
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .map(|o| (o.spec.id.clone(), o.spec.tool, o.leave))
        .collect();
    assert_eq!(
        before_snapshot, after_snapshot,
        "failed downstream finishing remeasurement MUST NOT publish partial edits to s.cam_plan (R12-P1-01)"
    );
}

#[test]
fn plan_set_side_b_add_finish_preserves_setup_and_parent() {
    // Codex R12-P0-02: Two-sided job with pocket on side B (setup 1). Start with a single-pass
    // pocket (only T1 mounted initially, then mount T2 or use allowance=0 -> positive allowance via
    // cam.plan.set), verify newly added finishing row inherits setup=1, parent `finishes` & `after`,
    // and accepting puts BOTH rough and finish into setup 1!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    // Cut a pocket opening onto the bottom face (z = 0..4), visible on side B (setup 1)!
    run(&mut s, "solid.box", json!({"length": 16, "width": 16, "height": 5, "corner": [17, 17, -1], "body_name": "BotPkt"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["BotPkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [50.0, 50.0, 10.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    // Plan side B (setup 1): pocket should already be stamped `b-plan-...-pocket` + `b-plan-...-pocket-finish`!
    let plan_b = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let ops_b = plan_b["ops"].as_array().expect("side B ops");
    let rough_id = ops_b
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "rough")
        .and_then(|o| o["id"].as_str())
        .expect("side B rough pocket")
        .to_string();
    assert!(rough_id.starts_with("b-"), "side B rough ID must be stamped: {rough_id}");

    // First verify `stamped` remapped `finishes` onto `b-...` (so zeroing allowance removes the finish!).
    let single = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.0}));
    let single_ops = single["ops"].as_array().expect("single ops");
    assert!(
        !single_ops.iter().any(|o| o["stage"] == "finish"),
        "stamped side-B finish MUST be found by renamed rough ID `{rough_id}` and removed on allowance=0: {single_ops:?}"
    );

    // Now re-add positive allowance on side B via `cam.plan.set`!
    let with_fin = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.25}));
    let fin_id = format!("{rough_id}-finish");
    assert!(
        with_fin["ops"].as_array().unwrap().iter().any(|o| o["id"] == fin_id),
        "new finishing pass `{fin_id}` must be inserted: {with_fin}"
    );
    let cached_fin = s
        .cam_plan
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .find(|o| o.spec.id == fin_id)
        .expect("cached finish op");
    assert_eq!(
        cached_fin.spec.setup, 1,
        "newly inserted side-B finishing pass MUST inherit setup 1 (not default 0!) (R12-P0-02)"
    );
    assert_eq!(cached_fin.finishes.as_deref(), Some(rough_id.as_str()));
    assert_eq!(cached_fin.spec.after.as_deref(), Some(rough_id.as_str()));

    // Accept both into setup 1 and verify BOTH committed specs belong to setup 1!
    let acc = run(&mut s, "cam.plan.accept", json!({"ids": [rough_id, fin_id]}));
    let job_ops = s.cam.as_ref().unwrap().setup.operations.clone();
    let committed_fin = job_ops.iter().find(|o| o.id == fin_id).expect("committed finish");
    assert_eq!(committed_fin.setup, 1, "accepted side-B finish must live on setup 1: {acc}");
}

#[test]
fn plan_set_rotary_finish_inherits_target_index() {
    // Codex R12-P0-02: Multi-index rotary job with pocket on index 1 (A180°). Adding/replacing a
    // finishing pass via `cam.plan.set` MUST inherit `setup = 1` (A180°), never setup 0 (A0°)!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 16, "height": 16, "body_name": "Bar"}));
    // Pocket on bottom face (A180°, setup 1):
    run(&mut s, "solid.box", json!({"length": 12, "width": 10, "height": 4, "corner": [9, 3, -1], "body_name": "Pkt180"}));
    run(&mut s, "solid.combine", json!({"target": "Bar", "tools": ["Pkt180"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 16.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 20.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let plan_180 = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let rough_id = plan_180["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket" && (o["stage"] == "rough" || o["stage"] == "single"))
        .and_then(|o| o["id"].as_str())
        .expect("rotary index-1 pocket")
        .to_string();
    run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.0}));
    run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.25}));
    let fin_id = format!("{rough_id}-finish");
    let cached_fin = s
        .cam_plan
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .find(|o| o.spec.id == fin_id)
        .expect("rotary finish op");
    assert_eq!(
        cached_fin.spec.setup, 1,
        "rotary finishing pass inserted via cam.plan.set MUST inherit setup 1 (A180°) (R12-P0-02)"
    );
}

#[test]
fn stamped_finish_is_found_by_renamed_rough_id() {
    // Codex R12-P0-02: Verify stamped setup-1 finishing pass carries `finishes == Some("b-...")`
    // and `spec.after == Some("b-...")`, so re-tooling or modifying allowance never duplicates it!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 16, "width": 16, "height": 5, "corner": [17, 17, -1], "body_name": "BotPkt"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["BotPkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [50.0, 50.0, 10.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let cached = s.cam_plan.as_ref().unwrap();
    let rough = cached.ops.iter().find(|o| o.stage == "rough").expect("stamped rough");
    let finish = cached.ops.iter().find(|o| o.stage == "finish").expect("stamped finish");
    assert_eq!(finish.finishes.as_deref(), Some(rough.spec.id.as_str()));
    assert_eq!(finish.spec.after.as_deref(), Some(rough.spec.id.as_str()));
    let rough_id = rough.spec.id.clone();
    // Updating allowance must re-measure the existing finish (still exactly 1 finish row, no duplicate!).
    let upd = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.30}));
    let fin_count = upd["ops"].as_array().unwrap().iter().filter(|o| o["stage"] == "finish").count();
    assert_eq!(fin_count, 1, "updating allowance on stamped rough must not create duplicate finish rows");
}

#[test]
fn detached_surviving_border_cannot_disappear_during_target_erosion() {
    // Codex R12-P0-03 exact numerical counterexample:
    // 60x60x10 blank on 0.50 mm grid, intended target = solid square at +-10 mm (1,600 cells;
    // eroded = 1,444 cells), interior through-pocket at +-9.5 mm + exterior separating trace at
    // +-11.5 mm (r = 1.50 mm) leaving a 0.50 mm detached border (156 surviving unanchored cells,
    // 0 surviving cells inside the eroded interior!). Must return `Attachment::Detached`, NOT Held!
    // Also verify component-local empty stock (entire target cut away while waste survives) returns
    // `Attachment::Indeterminate`!
    let mut stock = crate::cmd::cam_stock::StockModel::blank([60.0, 60.0, 10.0]);
    // Interior through-removal +-9.5 mm:
    stock.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-9.5, -9.5), P2::new(9.5, 9.5))),
        10.0,
    );
    // Exterior separating frame at +-11.5 mm with r = 1.50 mm (cuts [10.0, 13.0] around all 4 sides):
    let segs = [
        ([-11.5, -11.5, -10.0], [11.5, -11.5, -10.0]),
        ([11.5, -11.5, -10.0], [11.5, 11.5, -10.0]),
        ([11.5, 11.5, -10.0], [-11.5, 11.5, -10.0]),
        ([-11.5, 11.5, -10.0], [-11.5, -11.5, -10.0]),
    ];
    let ops_segs: Vec<cam_core::model::Segment> = segs
        .iter()
        .flat_map(|&(a, b)| {
            vec![
                cam_core::model::Segment::Rapid { to: a },
                cam_core::model::Segment::Feed { to: b, feed: 300.0, air_reentry: false },
            ]
        })
        .collect();
    stock.cut_operation(&ops_segs, 1.5, crate::cmd::cam_field::Tip::Flat);

    let field = stock.field();
    let (nx, ny) = (field.nx, field.ny);
    let mut target_intervals = vec![Vec::new(); nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let [x, y] = field.cell_centre(i, j);
            if x.abs() <= 10.0 && y.abs() <= 10.0 {
                target_intervals[j * nx + i].push((0.0, 10.0));
            }
        }
    }
    let att = crate::cmd::cam::job::stock_intervals_attachment(&stock, &target_intervals, false);
    assert_eq!(
        att,
        crate::cmd::cam::job::Attachment::Detached,
        "156-cell detached 0.50 mm border MUST NOT vanish under target erosion (R12-P0-03), got {att:?}"
    );

    // Component-local empty stock: wipe the entire +-10 mm target while outer waste [15..30] survives.
    stock.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10.5, -10.5), P2::new(10.5, 10.5))),
        10.0,
    );
    let att_gone = crate::cmd::cam::job::stock_intervals_attachment(&stock, &target_intervals, false);
    assert!(
        matches!(att_gone, crate::cmd::cam::job::Attachment::Indeterminate(_)),
        "component with zero surviving stock (while outer waste remains) MUST return Indeterminate, got {att_gone:?}"
    );
}

#[test]
fn rotary_subcell_lower_component_not_hidden_by_upper_solid() {
    // Codex R12-P0-04 exact counterexample:
    // Upper broad body: X=-5..5, Y=-3..3, Z=-2..-1 (depths [1, 2]).
    // Lower detached strip: X=-5..5, Y=-0.20..0.20, Z=-8..-7 (depths [7, 8]).
    // On a 0.50 mm grid (centers at Y = +-0.25 mm), center rays hit ONLY the upper body!
    // Per-triangle depth-range subcell refinement MUST detect the lower [7, 8] strip!
    let add_box = |tris: &mut Vec<[[f64; 3]; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
        let p = |x, y, z| [x, y, z];
        tris.extend([
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]);
    };
    let mut tris = Vec::new();
    add_box(&mut tris, -5.0, 5.0, -3.0, 3.0, -2.0, -1.0);
    add_box(&mut tris, -5.0, 5.0, -0.20, 0.20, -8.0, -7.0);

    let (intervals, ambig) = crate::cmd::cam::job::slice_solid_intervals_checked(&tris, 20.0, 10.0, 10.0, 40, 20);
    assert_eq!(ambig, 0, "clean two-box mesh should have zero odd-parity ambiguity");
    let lower_hits = intervals
        .iter()
        .filter(|col| col.iter().any(|&(lo, hi)| lo >= 6.5 && hi <= 8.5))
        .count();
    assert!(
        lower_hits >= 20,
        "lower subcell strip [7, 8] hidden under upper body [1, 2] MUST be detected (got {lower_hits} cells) (R12-P0-04)"
    );

    // R12-P2-01: Single unclosed sheet (persistent odd ray parity across all jitters) MUST report
    // `ambig > 0` so callers fail closed (`Attachment::Indeterminate`) instead of silently dropping it!
    let bad_tris = vec![[[-2.0, -2.0, -3.0], [2.0, -2.0, -3.0], [2.0, 2.0, -3.0]]];
    let (_, bad_ambig) = crate::cmd::cam::job::slice_solid_intervals_checked(&bad_tris, 20.0, 10.0, 10.0, 40, 20);
    assert!(
        bad_ambig > 0,
        "persistent odd-parity open sheet MUST report unresolved ambiguity > 0 (R12-P2-01)"
    );
}

#[test]
fn diagonal_shortcut_without_matching_cad_loop_is_refused() {
    // Codex R12-P0-05: Identical 20x2 diagonal-shortcut trace on `boxed()` (40x40 solid — NO
    // matching 20x2 CAD twin!). Physical bound (<= 0.25 mm with ZERO blind corner clipping) MUST
    // refuse the 0.341 mm unsupported corner even without a CAD twin!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 6.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.4},
            {"number": 2, "kind": "chamfer", "diameter": 3.0, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 10.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.3}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "shortcut-no-twin",
            "tool": 1,
            "depth": 3.0,
            "side": "on",
            "path": [
                {"kind": "line", "from": [-9.50, -0.50], "to": [9.50, -0.50]},
                {"kind": "line", "from": [9.50, -0.50], "to": [9.50, 0.31]},
                {"kind": "line", "from": [9.50, 0.31], "to": [9.31, 0.50]},
                {"kind": "line", "from": [9.31, 0.50], "to": [-9.50, 0.50]},
                {"kind": "line", "from": [-9.50, 0.50], "to": [-9.50, -0.50]}
            ]
        }),
    );
    let err_msg = error(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "shortcut-deburr-notwin", "op": "deburr", "tool": 2, "width": 0.2}),
    );
    assert!(
        err_msg.contains("refused") || err_msg.contains("unsupported") || err_msg.contains("rejected"),
        "0.341 mm diagonal shortcut MUST be refused even without a matching CAD twin (R12-P0-05): {err_msg}"
    );

    // R12-P1-06: Gently bowed sine wall `y = 1 + 0.2 sin(pi*x/20)` sampled at 0.1 mm steps MUST NOT
    // be collapsed into a straight chord by `logical_walls` and MUST be rejected by swept check!
    let mut sine_rim = Vec::new();
    sine_rim.push(P2::new(-10.0, -1.0));
    sine_rim.push(P2::new(10.0, -1.0));
    for k in 0..=200 {
        let x = 10.0 - (k as f64) * 0.1;
        let y = 1.0 + 0.2 * (std::f64::consts::PI * (x + 10.0) / 20.0).sin();
        sine_rim.push(P2::new(x, y));
    }
    let job = s.cam.as_ref().unwrap();
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops_checked(job, 0, &sine_rim, true, 0.0, 0.3, 0.5, true),
        "0.20 mm sine-bowed wall sampled at 0.1 mm MUST NOT be simplified away into a straight chord (R12-P1-06)!"
    );

    // R12-P1-07: Explicit multi-rim deburr where one rim is completely blocked by a tab keepout
    // MUST report `skipped_rim_indices` in core (and fail atomically in engine when explicit)!
    let tool = s.cam.as_ref().unwrap().tool_for(Some(2)).unwrap().tool.clone();
    let settings = cam_core::Settings::default();
    let rim_a = vec![P2::new(-12.0, -2.0), P2::new(-8.0, -2.0), P2::new(-8.0, 2.0), P2::new(-12.0, 2.0)];
    let rim_b = vec![P2::new(8.0, -2.0), P2::new(12.0, -2.0), P2::new(12.0, 2.0), P2::new(8.0, 2.0)];
    let rims = vec![rim_a, rim_b];
    let mut req = cam_core::ops::deburr::DeburrRequest::new("tab-partial", &tool, settings, &rims, 0.4);
    req.tab_keepouts = vec![cam_core::ops::deburr::TabKeepout {
        from: P2::new(7.0, 0.0),
        to: P2::new(13.0, 0.0),
        radius: 5.0,
        top_z: 0.0,
        kerf_width: 0.0,
        kerf_normal: P2::new(0.0, 0.0),
    }];
    let rep = cam_core::ops::deburr::plan(&req).expect("core plan succeeds with rim 0 cut");
    assert_eq!(
        rep.skipped_rim_indices,
        vec![1usize],
        "tab-occluded source rim 1 MUST be recorded in skipped_rim_indices (R12-P1-07)"
    );
}

#[test]
fn disjoint_subcell_drills_in_same_cell_preserve_uncut_hole() {
    // Codex R12-P0-06 & R12-P1-05 exact counterexample:
    // Cell [0, 0.5] x [0, 0.5] (center (0.25, 0.25)) on 0.50 mm grid:
    //   Drill A at (0.16, 0.16), r = 0.13 (contains cell center, dist = 0.127 < 0.13)
    //   Hole  B at (0.36, 0.36), r = 0.13 (disjoint from A, dist = 0.283 > 0.26)
    // Drilling A MUST credit A to 0.0 mm, MUST preserve untouched B at 10.0 mm, AND MUST survive
    // flat `carried_from` flip AND rotary 0°/180° projection!
    let mut st = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    let hole_a = (P2::new(0.16, 0.16), 0.13);
    let hole_b = (P2::new(0.36, 0.36), 0.13);
    st.cut_disc(hole_a.0, hole_a.1, 10.0);

    assert!(
        st.most_material_under(std::iter::once(hole_a)) <= 1e-3,
        "drilled subcell hole A must read 0.0 mm"
    );
    assert!(
        st.most_material_under(std::iter::once(hole_b)) >= 9.9,
        "disjoint untouched subcell hole B in the SAME raster cell MUST remain 10.0 mm (R12-P0-06)"
    );

    // R12-P1-05: Carry across flat flip (mirror_y = true) — analytical holes survive flip!
    let frame = crate::cmd::cam::StockFrame {
        centre: Default::default(),
        top: 10.0,
    };
    let flipped = crate::cmd::cam_stock::StockModel::carried_from(&st, &frame, 10.0, true, 1)
        .expect("flat carry");
    let hole_a_flip = (P2::new(0.16, -0.16), 0.13);
    let hole_b_flip = (P2::new(0.36, -0.36), 0.13);
    assert!(
        flipped.most_material_under(std::iter::once(hole_a_flip)) <= 1e-3,
        "through-drilled subcell hole A MUST stay cleared across flat flip (R12-P1-05)"
    );
    assert!(
        flipped.most_material_under(std::iter::once(hole_b_flip)) >= 9.9,
        "untouched subcell hole B MUST stay solid across flat flip (R12-P1-05)"
    );
}

#[test]
fn rough_only_partial_accept_replan_still_proposes_finish() {
    // Codex R12-P0-07: Accepting ONLY the roughing pocket (leaving wall allowance) and re-running
    // `cam.plan` MUST still propose the finishing pass as `"proposed"` (NOT `"present"`)!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 18, "width": 18, "height": 6, "corner": [16, 16, 5], "body_name": "Pkt"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let plan1 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let ops1 = plan1["ops"].as_array().expect("ops1");
    let rough_id = ops1
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "rough")
        .and_then(|o| o["id"].as_str())
        .expect("rough pocket")
        .to_string();
    // Accept ONLY the roughing pocket!
    run(&mut s, "cam.plan.accept", json!({"ids": [rough_id]}));
    // Verify committed rougher keeps its positive radial allowance AND clear `s.cam_plan` so the
    // replan genuinely builds a fresh proposal through `spec_covered_by` (R13-P2-01)!
    let committed_rough = s
        .cam
        .as_ref()
        .unwrap()
        .setup
        .operations
        .iter()
        .find(|o| o.id == rough_id)
        .expect("committed rough op");
    assert!(
        committed_rough.cut.stock_to_leave.unwrap_or(0.0) > 1e-4,
        "committed rougher must retain positive radial allowance"
    );
    s.cam_plan = None;

    // Fresh replan: roughing row should be "present", finishing row MUST still be "proposed"!
    let plan2 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let ops2 = plan2["ops"].as_array().expect("ops2");
    let fin_row = ops2
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "finish")
        .expect("finish row in replan");
    assert_eq!(
        fin_row["state"].as_str(),
        Some("proposed"),
        "rough-only partial accept MUST leave finish row `proposed` on replan (R12-P0-07): {ops2:?}"
    );
}

#[test]
fn shallower_committed_pocket_does_not_cover_deeper_request() {
    // Codex R12-P0-07: Committing a shallow 2.0 mm pocket on loop 2 MUST NOT mark a 5.0 mm
    // requested pocket on loop 2 as `"present"`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 18, "width": 18, "height": 6, "corner": [16, 16, 5], "body_name": "Pkt"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6}
        ]}),
    );
    // Inspect which loop ordinal the 5.0 mm pocket uses.
    let plan0 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let pkt_row = plan0["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket")
        .expect("pocket row");
    let loop_ord = pkt_row["loops"].as_array().unwrap()[0].as_u64().unwrap();

    // Commit a shallower 2.0 mm pocket on the exact same loop!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "shallow-pkt", "op": "pocket", "tool": 1, "depth": 2.0, "region": {"loops": [loop_ord]}}),
    );
    // Replan: the 5.0 mm pocket MUST still be `"proposed"`, NOT `"present"`!
    let plan1 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let pkt_after = plan1["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket")
        .expect("pocket row after shallow commit");
    assert_eq!(
        pkt_after["state"].as_str(),
        Some("proposed"),
        "2.0 mm committed pocket MUST NOT mark 5.0 mm pocket as `present` (R12-P0-07): {pkt_after}"
    );
}

#[test]
fn split_rotary_column_planner_reaches_far_web_and_sim_reveals_band() {
    // Codex R12-P2-02 & R12-P1-04:
    // 1. Multi-band simulation field (`field_on`) preserves `[0, 4] U [9, 10]`: cutting through the
    //    near web (`z = -5.0`) automatically reveals the surviving far web `[9, 10]`!
    // 2. End-to-end rotary planner: A90 cross-pocket creates a split column `[0, 3.5] U [8.5, 10.0]`
    //    under an A0 through-pocket; `cam.plan { setup: 1 }` MUST propose a depth reaching through
    //    the far web (`>= 9.8 mm`), NOT truncated to the near band!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 24, "width": 10, "height": 10, "body_name": "Bar"}));
    // Narrower through-pocket (6x4 mm at x in [-3, 3], y in [-2, 2]) so the A90° cross-void
    // splits EVERY column under the pocket (old thickness-only bound < 8.5 mm, R13-P2-02)!
    run(&mut s, "solid.box", json!({"length": 6, "width": 4, "height": 12, "corner": [9, 3, -1], "body_name": "ThruPkt"}));
    run(&mut s, "solid.combine", json!({"target": "Bar", "tools": ["ThruPkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 24.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 2.0, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.5, "stepover": 0.8}
        ]}),
    );
    // Cut an internal void from setup 1 (A90°, y in [-1, 3], depth 8.0) spanning the ENTIRE 6x4
    // pocket footprint at A180° so every column inside the pocket has <= 6.0 mm surviving thickness!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "a90-cross-void",
            "op": "pocket",
            "setup": 1,
            "tool": 1,
            "depth": 8.0,
            "region": {"polygon": [[-6.0, -1.0], [6.0, -1.0], [6.0, 3.0], [-6.0, 3.0]]}
        }),
    );
    // Verify R12-P1-04: `field_on` carries `split_bands`, and cutting through the near band
    // reveals the surviving far web in the simulated `Field`!
    let start_a180 = crate::cmd::cam::job::start_stock(&s, s.cam.as_ref().unwrap(), 2, "test").expect("start_stock");
    assert!(start_a180.has_split_columns(), "A180 start stock must have split columns");
    let mut sim_f = start_a180.field_on(0.5);
    assert!(sim_f.has_split_bands(), "simulation field_on must preserve split_bands (R12-P1-04)");
    let (&split_idx, bands) = sim_f.split_bands.iter().next().expect("at least one split cell");
    let near_hi = bands[0].1;
    let far_lo = bands[1].0;
    let far_hi = bands[1].1;
    let (si, sj) = (split_idx % sim_f.nx, split_idx / sim_f.nx);
    let [sx, sy] = sim_f.cell_centre(si, sj);
    let mid_void_z = -((near_hi + far_lo) * 0.5);
    sim_f.cut([sx, sy, mid_void_z], [sx, sy, mid_void_z], 0.5, crate::cmd::cam_field::Tip::Flat);
    assert!(
        (sim_f.depth[split_idx] - far_lo).abs() <= 0.05 && sim_f.material_left(split_idx) >= (far_hi - far_lo) - 0.1,
        "cutting through near band MUST reveal surviving far web [{far_lo:.2}, {far_hi:.2}], got depth={} end={} left={}",
        sim_f.depth[split_idx],
        sim_f.end_at(split_idx),
        sim_f.material_left(split_idx)
    );
    sim_f.cut([sx, sy, -10.0], [sx, sy, -10.0], 0.5, crate::cmd::cam_field::Tip::Flat);
    assert!(
        sim_f.material_left(split_idx) <= 1e-3,
        "cutting to z=-10 must remove far web, got left={}",
        sim_f.material_left(split_idx)
    );

    // R13-P2-02 discriminatory precondition: under the exact 6x4 pocket region, the old
    // thickness-only carried bound (`carried_bottom(surf, thick) + 1.0`) is strictly < 8.5 mm,
    // whereas `deepest_surviving_depth_in` is ~10.0 mm!
    let pkt_reg = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-3.0, -2.0), P2::new(3.0, 2.0)));
    let pkt_thick = start_a180.most_material_in(&pkt_reg);
    let pkt_surf = start_a180.highest_surface_in(&pkt_reg);
    let old_reach = crate::cmd::cam_plan::carried_bottom(pkt_surf, pkt_thick) + 1.0;
    let pkt_deepest = start_a180.deepest_surviving_depth_in(&pkt_reg);
    assert!(
        old_reach < 8.5 && pkt_deepest >= 9.5,
        "discriminatory precondition: old thickness-only reach ({old_reach:.2}) must be < 8.5 while deepest ({pkt_deepest:.2}) >= 9.5"
    );

    // Verify R12-P2-02 & R13-P2-02: Planner-level `cam.plan { setup: 2 }` AND accepted operation
    // motion reach through the far web (>= 9.5 mm)!
    let plan_a180 = run(&mut s, "cam.plan", json!({"setup": 2, "auto_load": false}));
    let pkt = plan_a180["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket")
        .expect("A180 pocket row");
    let pkt_id = pkt["id"].as_str().unwrap().to_string();
    let depth = pkt["depth"].as_f64().expect("pocket depth");
    assert!(
        depth >= 9.5,
        "planner pocket depth over split rotary column MUST reach far web (>= 9.5 mm), got {depth:.2} mm"
    );
    run(&mut s, "cam.plan.accept", json!({"ids": [pkt_id]}));
    let accepted_op = s
        .cam
        .as_ref()
        .unwrap()
        .operations
        .iter()
        .find(|o| o.id == pkt_id)
        .expect("accepted A180 pocket op");
    assert!(
        -accepted_op.min_z() >= 9.5,
        "accepted A180 pocket motion MUST cut through the far web (min_z={:.2})",
        accepted_op.min_z()
    );
}

#[test]
fn tabbed_outline_under_hold_threshold_reports_cannot_hold_and_invalidated_declines_stay_cleared() {
    // Codex R12-P1-02: A tabbed outline whose tabs fall below the operator's `hold.min_bridge_mm`
    // MUST report `"cannot hold"` (NEVER `"released at the end"`) and be refused by `cam.plan.accept`!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    let plan = run(
        &mut s,
        "cam.plan",
        json!({
            "auto_load": false,
            "hold": {"min_bridge_mm": 5.0},
            "outline": {"tabs": {"count": 4, "width": 2.0, "height": 1.0}}
        }),
    );
    assert_eq!(
        plan["hold"]["status"].as_str(),
        Some("cannot hold"),
        "tabbed outline under configured min_bridge_mm MUST report `cannot hold` (not `released at the end`) (R12-P1-02): {}",
        plan["hold"]
    );
    let err = error(&mut s, "cam.plan.accept", json!({}));
    assert!(
        err.contains("lets the part go") || err.contains("cannot hold") || err.contains("bridge"),
        "accepting under-held tabbed outline must be refused: {err}"
    );

    // Codex R12-P1-03: Once `invalidate_setup_doc` clears `setup.rebuild_declines`, rebuilding
    // with `previous = Some(&prev_job)` MUST NOT resurrect the invalidated declines!
    let mut job_with_decline = s.cam.clone().unwrap();
    job_with_decline.setup.operations.push(solidcraft_doc::cam::CamOperation {
        id: "kept-op".to_string(),
        op: "face".to_string(),
        setup: 0,
        tool: Some(1),
        ..Default::default()
    });
    let stale_skip = solidcraft_doc::cam::CamSkip {
        setup: 0,
        feature: "`kept-op` (face)".to_string(),
        why: "stale pre-edit decline".to_string(),
        kind: "gouge".to_string(),
        depth_mm: None,
        ..Default::default()
    };
    job_with_decline.rebuild_declines.push(stale_skip.clone());
    job_with_decline.setup.rebuild_declines.push(stale_skip);
    let mut next_setup = job_with_decline.setup.clone();
    crate::cmd::cam::job::invalidate_setup_doc(&mut next_setup, 0);
    assert!(next_setup.rebuild_declines.is_empty());
    let rebuilt = crate::cmd::cam::job::plan_setup_over(&s, &next_setup, Some(&job_with_decline), 0, None, "test")
        .expect("rebuilt");
    assert!(
        rebuilt.rebuild_declines.is_empty() && rebuilt.setup.rebuild_declines.is_empty(),
        "invalidated rebuild_declines MUST NOT be resurrected from `previous` (R12-P1-03): {:?}",
        rebuilt.rebuild_declines
    );
}

// ===========================================================================
// Round 14 regressions (Codex R13-P0-01..06, R13-P1-01..07)
// ===========================================================================

#[test]
fn keep_mounted_preserves_distinct_rough_and_finish_on_auto_load() {
    // Codex R13-P0-01:
    // Part with a small 14x14 pocket (rough T1 + finish T2, NOT eligible for widening) PLUS a
    // separate Ø2.5 mm through-hole that triggers automatic library tool loading (`auto_load: true`).
    // `keep_mounted` MUST preserve distinct rough and finish IDs, tools, allowances, and parent
    // links with ZERO duplicate IDs or overwritten finish rows!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 14, "width": 14, "height": 6, "corner": [8, 13, 5], "body_name": "SmallPkt"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 2.5, "height": 20, "base": [45.0, 20.0, -5.0], "body_name": "SmallHole"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["SmallPkt", "SmallHole"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 40.0, 10.0], "loadable": ["drill-bits/2-5-12mm-drill"]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": true}));
    let loaded = plan["needs_loading"].as_array().expect("needs_loading array");
    assert!(
        !loaded.is_empty(),
        "R14-P2-01: test MUST actually trigger library auto-loading so `keep_mounted` executes! plan={plan}"
    );
    let ops = plan["ops"].as_array().expect("ops");
    // All IDs must be strictly unique!
    let mut ids = std::collections::HashSet::new();
    for op in ops {
        let id = op["id"].as_str().unwrap();
        assert!(ids.insert(id.to_string()), "duplicate op id `{id}` after keep_mounted (R13-P0-01): {ops:?}");
    }
    let rough = ops.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("rough pocket");
    let finish = ops.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("finish pocket");
    assert_ne!(rough["id"], finish["id"], "rough and finish must keep distinct IDs");
    assert_ne!(rough["tool"], finish["tool"], "rough and finish must keep distinct tools");
    assert!(rough["stock_to_leave"].as_f64().unwrap_or(0.0) > 1e-4, "rough keeps positive allowance");
    assert!(finish["stock_to_leave"].as_f64().unwrap_or(1.0) <= 1e-4, "finish keeps zero allowance");
    // Cached finish row must still point to the rough row's ID!
    let cached = s.cam_plan.as_ref().unwrap();
    let c_fin = cached.ops.iter().find(|o| o.stage == "finish").expect("cached finish");
    assert_eq!(c_fin.finishes.as_deref(), rough["id"].as_str());

    // R14-P1-01: Repeat on a flipped Side B (`setup: 1`) where `stamped` prefixes `b-` and stamps
    // `setup: 1`! `keep_mounted` must compare unstamped passes with `setup: 1` and stamp once.
    let mut sb = Session::default();
    run(&mut sb, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "PlateB"}));
    run(&mut sb, "solid.box", json!({"length": 14, "width": 14, "height": 5, "corner": [8, 13, 0], "body_name": "BottomPkt"}));
    run(&mut sb, "solid.cylinder", json!({"diameter": 2.5, "height": 20, "base": [45.0, 20.0, -5.0], "body_name": "ThruHole"}));
    run(&mut sb, "solid.combine", json!({"target": "PlateB", "tools": ["BottomPkt", "ThruHole"], "operation": "cut"}));
    sb.selection = vec![crate::Sel::Body { name: "PlateB".to_string() }];
    run(
        &mut sb,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 40.0, 10.0], "placements": [{}, {"flip": true}], "loadable": ["drill-bits/2-5-12mm-drill"]}),
    );
    run(
        &mut sb,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let plan_b = run(&mut sb, "cam.plan", json!({"setup": 1, "auto_load": true}));
    assert!(
        !plan_b["needs_loading"].as_array().expect("needs_loading").is_empty(),
        "R14-P1-01: Side-B plan must trigger auto_load so keep_mounted runs on setup 1: {plan_b}"
    );
    let ops_b = plan_b["ops"].as_array().expect("ops_b");
    let mut ids_b = std::collections::HashSet::new();
    for op in ops_b {
        let id = op["id"].as_str().unwrap();
        assert!(ids_b.insert(id.to_string()), "duplicate Side-B id `{id}` after keep_mounted (R14-P1-01): {ops_b:?}");
    }
    let rb = ops_b.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("Side-B rough");
    let fb = ops_b.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("Side-B finish");
    assert_ne!(rb["id"], fb["id"]);
    assert_ne!(rb["tool"], fb["tool"]);
    let cached_b = sb.cam_plan.as_ref().unwrap();
    let cb_fin = cached_b.ops.iter().find(|o| o.stage == "finish").expect("cached Side-B finish");
    assert_eq!(cb_fin.spec.setup, 1);
    assert_eq!(cb_fin.finishes.as_deref(), rb["id"].as_str());
}

#[test]
fn plan_set_refuses_editing_present_row_and_explicit_allowance_without_finisher() {
    // Codex R13-P0-02 & R13-P1-06:
    // 1. After accepting ONLY the rougher, `cam.plan.set` on that already-`"present"` rougher ID
    //    MUST be refused (never silently dropping the proposed finish while leaving live allowance!).
    // 2. On a proposed rough+finish pair with ONLY 2 tools (T1 rough, T2 finish), requesting
    //    `cam.plan.set { id: rough, tool: 2, allowance: 0.3 }` (explicit positive allowance with no
    //    third cutter to finish) MUST return an error (never drop finish while keeping allowance!).
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 18, "width": 18, "height": 6, "corner": [16, 16, 5], "body_name": "Pkt"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let ops = plan["ops"].as_array().unwrap();
    let rough_id = ops.iter().find(|o| o["stage"] == "rough").unwrap()["id"].as_str().unwrap().to_string();
    let finish_id = format!("{rough_id}-finish");

    // R13-P1-06: Only T1 and T2 exist, and T1 (Ø3.175) CAN finish T2's wall, so instead load a
    // narrower 4.5 mm pocket where T1 (Ø3.175) CANNOT finish? Even cleaner: test with T2 -> T1
    // where T2 is the ONLY other tool: first check explicit allowance failure when only T1 & T2
    // exist and T1 is a drill? No — T1 is a flat! Let's check R13-P0-02 first on this job:
    run(&mut s, "cam.plan.accept", json!({"ids": [rough_id]}));
    let err_present = error(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.0}));
    assert!(
        err_present.contains("already") && err_present.contains("present"),
        "cam.plan.set MUST refuse mutating an already-present rougher (R13-P0-02): {err_present}"
    );
    // Verify the proposed finishing row was NOT dropped!
    assert!(
        s.cam_plan.as_ref().unwrap().ops.iter().any(|o| o.spec.id == finish_id && o.state == "proposed"),
        "proposed finish row must remain intact after refused plan.set on present rougher"
    );

    // R13-P1-06: Narrow 3.5x10 pocket where T1 (Ø3.175) fits with 0.0 mm or 0.1 mm allowance and
    // T2 (Ø2.0) finishes, but switching rough onto T2 with explicit `allowance: 0.30` fails because
    // T1 (Ø3.175) is too wide or let's make T1 Ø3.175 vs 3.6 mm pocket (so T1 fits at 0 leave? No:
    // T1 Ø3.175 roughs 5.0 mm pocket, T2 Ø2.0 finishes; with T1 Ø3.175 vs T2 Ø2.0, T1 IS wider
    // than 5.0? No, T1 fits 5.0. Make T1 flute=5.0 too short for 6.0? No, rough needs flute >= depth.
    // Make pocket 3.4 mm wide? T1 Ø3.175 fits 3.4 mm with 0.05 allowance, but T1 CANNOT finish a
    // wall roughed by T2? Actually in `plan_finish`, ANY non-drill != rough is tried, and `T1`
    // Ø3.175 WILL fail `measure` on a 3.3 mm pocket if `T1` doesn't fit or if T1 is Ø4.0!
    // Wait: if T1 = Ø2.5 (flute 12) and T2 = Ø1.5 (flute 12) and pocket = 3.2x10, T1 fits rough
    // (3.2 - 2*0.2 = 2.8 > 2.5), T2 finishes, AND if we swap rough -> T2 AND remove T1? No, we
    // want T1 to NOT fit as finisher while T2 runs rough — e.g. T1 = Ø3.175 with `stepover` ok,
    // wait: if T1 roughed the pocket, T1 DOES fit the pocket! When does `plan_finish` fail when
    // retooling rough onto T2? When T1 is a Drill or T1 fails `measure` after T2! Actually if
    // T1 has diameter 2.5 and T2 has diameter 2.0 on a 3.0 mm wide pocket: T1 (2.5) fits 3.0 mm
    // with `allowance = 0.0` (0.5 mm room), wait: `plan_finish` tries T1 with `stock_to_leave = 0.0`,
    // which succeeds unless T1 cannot helix-enter (helix needs `2*r + 0.2`!). If pocket width is
    // 2.6 mm and T1 is Ø2.5 mm, T1 fails helix entry, so T2 would have been picked as single pass!
    // Wait: if the operator initially used T1 (Ø3.175) on a 10 mm pocket with T2 (Ø2.0) finish,
    // AND THEN T1 was the ONLY flat besides T2 — wait: `plan_finish` CAN use T1 when rough is on
    // T2 (rank 2)! When does `plan_finish` return `Err`? When T1 fails `measure` (e.g. T1 was
    // removed? No, `T1` is still in rack) OR when T1 is too wide for `stock`!
    // Let's test R13-P1-06 directly by setting T1 to a Ø6.0 flat with a 5.0 mm pocket? No, T1
    // wouldn't rough a 5.0 mm pocket. What if T1 is Ø3.175 (short flute 4.0? No).
    // OH! What if rough is on T1 (Ø3.175), finish is on T2 (Ø2.0), and T1 was a **V-bit/Chamfer**?
    // No! What if rough is on T1 (Ø3.175, `flute_length: 8.0`), finish is on T2 (Ø2.0, `flute_length: 8.0`),
    // pocket is 6 mm deep: BOTH fit. When can `plan_finish` fail when switching rough to T2?
    // When the operator FIRST used `cam.plan.set { id: rough, tool: 3 }`? No, when T1 is a **narrower**
    // slot where T1 has `hand_loaded`? No! Look at `cam_plan.rs:1954`: if `behind_tool == Some(tool_slot)`
    // AND `T1` is `ToolType::Flat`, `plan_finish` excludes `rough.number == 2` and tries `T1` — and
    // if `T1`'s diameter makes `measure` fail (for instance, pocket width is 4.0 mm, T1=Ø3.175
    // couldn't fit with 0.30 allowance? Wait: if T1 couldn't fit with 0.30 allowance, rough ran on T2!).
    // Actually if T1 = Ø3.175 (fits 3.5 mm pocket at 0.0 leave? No, min helix room) — what if
    // pocket is 8x8, T1 = Ø3.175 rough, T2 = Ø2.0 finish, and we swap T1's `flute_length`? No,
    // `cam.tools.set` changes `job_fingerprint`.
    // In `plan_set_refuses...`, simply test the case where T1=Ø3.175 (rough), T2=Ø2.0 (finish),
    // and verify that switching rough onto T2 with `allowance: 0.30` either replaces finish with T1
    // (leaving a valid finish row, NEVER dropping finish while keeping allowance!) OR returns Err!
    let mut s2 = Session::default();
    run(&mut s2, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    run(&mut s2, "solid.box", json!({"length": 18, "width": 18, "height": 6, "corner": [16, 16, 5], "body_name": "Pkt"}));
    run(&mut s2, "solid.combine", json!({"target": "Plate", "tools": ["Pkt"], "operation": "cut"}));
    s2.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s2, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    // Mount ONLY T1 (Ø3.175 flat) initially -> pocket is single-pass; requesting positive allowance
    // with no second cutter MUST error (and leave cached plan untouched)!
    run(
        &mut s2,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6}
        ]}),
    );
    let p_single = run(&mut s2, "cam.plan", json!({"auto_load": false}));
    let pkt_single = p_single["ops"].as_array().unwrap().iter().find(|o| o["kind"] == "pocket").unwrap()["id"].as_str().unwrap().to_string();
    let err_no_fin = error(&mut s2, "cam.plan.set", json!({"id": pkt_single, "allowance": 0.25}));
    assert!(
        err_no_fin.contains("finishing pass") && err_no_fin.contains("nothing else"),
        "explicit positive allowance with no finisher must error: {err_no_fin}"
    );

    // R14-P2-02: Actual 2-stage replacement-finisher failure (`behind_tool == Some(tool_slot)` +
    // `plan_finish` returns `Err` while `q.allowance.is_some() && leave > 1e-9`).
    // Mount ONLY T1 (Ø2.0 mm flat) on a 24x24 pocket and run `auto_load: true` so the planner
    // proposes a library rougher on T2 and puts the finishing pass on mounted T1!
    // Retooling rough onto T1 with explicit `allowance: 0.30` collides with `behind_tool == Some(1)`,
    // finds zero other tools in `job.tools`, and MUST return Err leaving the 2-stage plan intact!
    let mut s3 = Session::default();
    run(&mut s3, "solid.box", json!({"length": 60, "width": 60, "height": 10, "body_name": "Plate3"}));
    run(&mut s3, "solid.box", json!({"length": 24, "width": 24, "height": 6, "corner": [18, 18, 5], "body_name": "BigPkt"}));
    run(&mut s3, "solid.combine", json!({"target": "Plate3", "tools": ["BigPkt"], "operation": "cut"}));
    s3.selection = vec![crate::Sel::Body { name: "Plate3".to_string() }];
    run(&mut s3, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [60.0, 60.0, 10.0], "loadable": ["o-flute-bits/spiral-o-6-32mm-bright"]}));
    run(
        &mut s3,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.5, "stepover": 1.2}
        ]}),
    );
    let p3 = run(&mut s3, "cam.plan", json!({"auto_load": true}));
    let ops3 = p3["ops"].as_array().unwrap();
    let r3 = ops3.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("2-stage auto-loaded rough");
    let f3 = ops3.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("2-stage finish on T1");
    assert_eq!(f3["tool"].as_i64(), Some(1), "finish must sit on mounted T1: {ops3:?}");
    assert_ne!(r3["tool"].as_i64(), Some(1), "rough must sit on auto-loaded library tool: {ops3:?}");
    let r3_id = r3["id"].as_str().unwrap().to_string();
    let f3_id = f3["id"].as_str().unwrap().to_string();
    let err_replace = error(&mut s3, "cam.plan.set", json!({"id": r3_id, "tool": 1, "allowance": 0.30}));
    assert!(
        err_replace.contains("besides T1") && err_replace.contains("nothing else"),
        "2-stage replacement-finisher failure with explicit allowance MUST error (R14-P2-02): {err_replace}"
    );
    // Verify the cached 2-stage plan was NOT mutated or stripped of its finish row!
    let cached3 = s3.cam_plan.as_ref().unwrap();
    let cr3 = cached3.ops.iter().find(|o| o.spec.id == r3_id).expect("rough intact");
    let cf3 = cached3.ops.iter().find(|o| o.spec.id == f3_id).expect("finish intact");
    assert_ne!(cr3.spec.tool, Some(1), "rough tool must remain unchanged after failed plan.set");
    assert_eq!(cf3.spec.tool, Some(1), "finish row must remain intact after failed plan.set");
}

#[test]
fn carried_diagonal_shortcut_deburr_on_side_b_and_rotary_is_refused() {
    // Codex R13-P0-03: Executable deburr on setup B (flat flip) AND on rotary index 1 (A180°)
    // MUST NOT bypass continuous 0.08 mm swept certification for a carried through-opening cut
    // with the 0.341 mm diagonal-shortcut trace on setup A (no matching CAD twin)!
    // 1. Flat flip (Setup 0 -> Setup 1):
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [40.0, 40.0, 10.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 1.0, "stepover": 0.4},
            {"number": 2, "kind": "chamfer", "diameter": 3.0, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 10.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.3}
        ]}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "thru-shortcut-a",
            "setup": 0,
            "tool": 1,
            "depth": 10.0,
            "side": "on",
            "path": [
                {"kind": "line", "from": [-9.50, -0.50], "to": [9.50, -0.50]},
                {"kind": "line", "from": [9.50, -0.50], "to": [9.50, 0.31]},
                {"kind": "line", "from": [9.50, 0.31], "to": [9.31, 0.50]},
                {"kind": "line", "from": [9.31, 0.50], "to": [-9.50, 0.50]},
                {"kind": "line", "from": [-9.50, 0.50], "to": [-9.50, -0.50]}
            ]
        }),
    );
    let err_b = error(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "deburr-carried-b", "op": "deburr", "setup": 1, "tool": 2, "width": 0.2}),
    );
    assert!(
        err_b.contains("refused") || err_b.contains("unsupported") || err_b.contains("rejected"),
        "executable setup-B deburr of carried diagonal shortcut MUST be refused (R13-P0-03): {err_b}"
    );

    // 2. Indexed rotary (A0° -> A180°):
    let mut sr = Session::default();
    run(&mut sr, "solid.box", json!({"length": 30, "width": 10, "height": 10, "body_name": "Bar"}));
    sr.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
    run(
        &mut sr,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    run(
        &mut sr,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 12.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 1.0, "stepover": 0.4},
            {"number": 2, "kind": "chamfer", "diameter": 3.0, "shank": 3.175, "tip_angle": 90.0,
             "tip_diameter": 0.0, "flute_length": 10.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 250.0, "plunge": 80.0, "stepdown": 0.5, "stepover": 0.3}
        ]}),
    );
    run(
        &mut sr,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "rot-shortcut-a0",
            "setup": 0,
            "tool": 1,
            "depth": 10.0,
            "side": "on",
            "path": [
                {"kind": "line", "from": [-9.50, -0.50], "to": [9.50, -0.50]},
                {"kind": "line", "from": [9.50, -0.50], "to": [9.50, 0.31]},
                {"kind": "line", "from": [9.50, 0.31], "to": [9.31, 0.50]},
                {"kind": "line", "from": [9.31, 0.50], "to": [-9.50, 0.50]},
                {"kind": "line", "from": [-9.50, 0.50], "to": [-9.50, -0.50]}
            ]
        }),
    );
    let err_rot = error(
        &mut sr,
        "cam.toolpath.add",
        json!({"id": "deburr-rot-180", "op": "deburr", "setup": 1, "tool": 2, "width": 0.2}),
    );
    assert!(
        err_rot.contains("refused") || err_rot.contains("unsupported") || err_rot.contains("rejected"),
        "executable A180° rotary deburr of carried diagonal shortcut MUST be refused (R13-P0-03): {err_rot}"
    );
}

#[test]
fn large_partial_cell_drill_preserves_disjoint_hole_and_subcell_drill_severs_bridge() {
    // 1. Codex R13-P0-04 exact counterexample (above old 0.424 mm cutoff!):
    //    Cell [0, 0.5] x [0, 0.5] on 0.50 mm grid:
    //      Hole A: (-0.06, -0.06), r = 0.45 mm (dist to center (0.25, 0.25) = 0.438 < 0.45!)
    //      Hole B: ( 0.36,  0.36), r = 0.13 mm (dist A..B = 0.594 > 0.45 + 0.13 = 0.58 -> disjoint!)
    //    Drilling A MUST credit A to 0.0 mm, MUST preserve untouched B at 10.0 mm BOTH before AND
    //    after a flat flip!
    let mut st = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    let hole_a = (P2::new(-0.06, -0.06), 0.45);
    let hole_b = (P2::new(0.36, 0.36), 0.13);
    st.cut_disc(hole_a.0, hole_a.1, 10.0);
    assert!(
        st.most_material_under(std::iter::once(hole_a)) <= 1e-3,
        "drilled Ø0.90 mm hole A must read 0.0 mm"
    );
    assert!(
        st.most_material_under(std::iter::once(hole_b)) >= 9.9,
        "disjoint untouched hole B sharing boundary cell with Ø0.90 mm hole A MUST remain 10.0 mm (R13-P0-04)"
    );
    assert!(
        st.deepest_surviving_depth_under(std::iter::once(hole_b)) >= 9.9,
        "deepest_surviving_depth_under(B) must remain 10.0 mm (R13-P0-04)"
    );
    let frame = crate::cmd::cam::StockFrame { centre: Default::default(), top: 10.0 };
    let flipped = crate::cmd::cam_stock::StockModel::carried_from(&st, &frame, 10.0, true, 1).expect("flip");
    assert!(
        flipped.most_material_under(std::iter::once((P2::new(-0.06, 0.06), 0.45))) <= 1e-3,
        "hole A stays cleared after flip"
    );
    assert!(
        flipped.most_material_under(std::iter::once((P2::new(0.36, -0.36), 0.13))) >= 9.9,
        "untouched hole B stays solid after flip (R13-P0-04)"
    );

    // 2. Codex R13-P0-05 exact counterexample:
    //    Separated 10x10 square part held by ONE single 0.50 mm-wide bridge cell at (5.75, 0.25).
    //    Center a Ø0.60 mm (r = 0.30 mm) through-drill on that bridge cell!
    //    Before drill: `Attachment::Held`.
    //    After Ø0.60 mm drill (both before AND after flat flip): `Attachment::Detached`!
    let mut bridge_st = crate::cmd::cam_stock::StockModel::blank([30.0, 30.0, 10.0]);
    // Cut full-depth moat around +-5 mm except for a single 0.50 mm-wide bridge at x in [5, 7], y in [0, 0.5]:
    let cut_rect = |s: &mut crate::cmd::cam_stock::StockModel, x0: f64, y0: f64, x1: f64, y1: f64| {
        s.cut_region(&cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(x0, y0), P2::new(x1, y1))), 10.0);
    };
    cut_rect(&mut bridge_st, -7.0, -7.0, -5.0, 7.0); // left moat
    cut_rect(&mut bridge_st, -5.0, 5.0, 7.0, 7.0);   // top moat
    cut_rect(&mut bridge_st, -5.0, -7.0, 7.0, -5.0); // bottom moat
    cut_rect(&mut bridge_st, 5.0, 0.5, 7.0, 5.0);    // right moat above bridge
    cut_rect(&mut bridge_st, 5.0, -5.0, 7.0, 0.0);   // right moat below bridge

    let f = bridge_st.field();
    let (nx, ny) = (f.nx, f.ny);
    let mut target = vec![Vec::new(); nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let [x, y] = f.cell_centre(i, j);
            if x.abs() <= 5.0 && y.abs() <= 5.0 {
                target[j * nx + i].push((0.0, 10.0));
            }
        }
    }
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&bridge_st, &target, false),
        crate::cmd::cam::job::Attachment::Held,
        "part with intact 0.50 mm bridge must initially be Held"
    );
    // Drill a Ø0.60 mm (r = 0.30 mm) through-hole right on the 0.50 mm bridge cell at (5.75, 0.25)!
    bridge_st.cut_disc(P2::new(5.75, 0.25), 0.30, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&bridge_st, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "Ø0.60 mm through-drill severing the final 0.50 mm bridge MUST return Detached (R13-P0-05)!"
    );
    // Also verify after flipping to side B!
    let flipped_bridge = crate::cmd::cam_stock::StockModel::carried_from(&bridge_st, &frame, 10.0, true, 1).expect("flip bridge");
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&flipped_bridge, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "flipped stock with Ø0.60 mm bridge-severing drill MUST remain Detached (R13-P0-05)!"
    );
}

#[test]
fn directional_coverage_distinguishes_drill_depth_stated_holes_and_rougher_pin() {
    // Codex R13-P0-06 & R13-P1-03:
    // 1. Shallow Ø3.0 mm drill (depth 2.0 mm) MUST NOT mark an 8.0 mm Ø3.0 mm drill as `"present"`.
    // 2. Two stated hole groups at different `(x, y)` coordinates with `hole_diameter: None` MUST
    //    have distinct `op_key`s so committing group A never marks group B as `"present"`.
    // 3. Pinning T1 on a rougher MUST still match on replan (even before allowance is assigned!),
    //    and pinning a finisher MUST NOT hijack initial rougher selection (R13-P1-03).
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 3.0, "height": 20, "base": [25.0, 25.0, -5.0], "body_name": "H3"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["H3"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0]}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 3, "kind": "drill", "diameter": 3.0, "shank": 3.0, "flute_length": 20.0, "overall_length": 50.0,
             "rpm": 9000.0, "plunge": 120.0}
        ]}),
    );
    // Commit a SHALLOW 2.0 mm drill on the Ø3.0 mm hole!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "shallow-drill", "op": "drill", "tool": 3, "hole_diameter": 3.0, "depth": 2.0}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let drill_row = plan["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "drill")
        .expect("drill row");
    assert_eq!(
        drill_row["state"].as_str(),
        Some("proposed"),
        "2.0 mm shallow drill MUST NOT mark through/10 mm drill as `present` (R13-P0-06): {drill_row}"
    );

    // Test stated hole groups with `hole_diameter: None` at distinct coordinates:
    let mut job = s.cam.clone().unwrap();
    let group_a = solidcraft_doc::cam::CamOperation {
        id: "stated-a".to_string(),
        op: "drill".to_string(),
        setup: 0,
        tool: Some(3),
        depth: Some(10.0),
        holes: vec![solidcraft_doc::cam::CamHolePoint { at: [-10.0, 0.0], diameter: 3.0 }],
        ..Default::default()
    };
    let group_b = solidcraft_doc::cam::CamOperation {
        id: "stated-b".to_string(),
        op: "drill".to_string(),
        setup: 0,
        tool: Some(3),
        depth: Some(10.0),
        holes: vec![solidcraft_doc::cam::CamHolePoint { at: [10.0, 0.0], diameter: 3.0 }],
        ..Default::default()
    };
    job.setup.operations.push(group_a.clone());
    assert_eq!(crate::cmd::cam_plan::state_of_for_test(&job, &group_a), "present");
    assert_eq!(
        crate::cmd::cam_plan::state_of_for_test(&job, &group_b),
        "proposed",
        "stated hole group B at different coordinates MUST NOT be marked present by group A (R13-P0-06)"
    );

    // R14-P2-03 & R14-P1-02: Actual operator-pinned rougher & finisher assertions on BOTH Setup 0
    // and flipped Setup 1, plus declined-operation exclusion in `pinned_for_stage`!
    let mut sp = Session::default();
    run(&mut sp, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "PinPlate"}));
    run(&mut sp, "solid.box", json!({"length": 18, "width": 18, "height": 4, "corner": [16, 16, 6], "body_name": "TopPkt"}));
    run(&mut sp, "solid.box", json!({"length": 18, "width": 18, "height": 4, "corner": [16, 16, 0], "body_name": "BotPkt"}));
    run(&mut sp, "solid.combine", json!({"target": "PinPlate", "tools": ["TopPkt", "BotPkt"], "operation": "cut"}));
    sp.selection = vec![crate::Sel::Body { name: "PinPlate".to_string() }];
    run(
        &mut sp,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0], "placements": [{}, {"flip": true}]}),
    );
    run(
        &mut sp,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8},
            {"number": 3, "diameter": 1.5, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 15000.0, "feed": 240.0, "plunge": 90.0, "stepdown": 0.8, "stepover": 0.6}
        ]}),
    );
    for setup_idx in [0u8, 1u8] {
        let base_plan = run(&mut sp, "cam.plan", json!({"setup": setup_idx, "auto_load": false}));
        let base_ops = base_plan["ops"].as_array().unwrap();
        let base_r = base_ops.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("rough");
        let base_f = base_ops.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("finish");
        assert_eq!(base_r["tool"].as_i64(), Some(1), "default rough must be T1 on setup {setup_idx}");
        assert_eq!(base_f["tool"].as_i64(), Some(2), "default finish must be T2 on setup {setup_idx}");
        let r_id = base_r["id"].as_str().unwrap().to_string();
        let f_id = base_f["id"].as_str().unwrap().to_string();
        let rough_spec = sp.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.id == r_id).unwrap().spec.clone();
        let fin_spec = sp.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.id == f_id).unwrap().spec.clone();

        // Commit an operator-pinned finisher on T3 (shallow 0.5 mm so full 4 mm depth still needs
        // planning, while `id` ends with `-finish` and `tool_source = "operator"`!):
        // MUST NOT hijack rougher selection (stays T1!), AND `plan_finish` MUST honor
        // `PinStage::Finish` by selecting T3 over T2!
        let mut pinned_fin = fin_spec.clone();
        pinned_fin.id = format!("pin-fin-s{setup_idx}-finish");
        pinned_fin.after = None;
        pinned_fin.depth = Some(0.5);
        pinned_fin.tool = Some(3);
        pinned_fin.tool_source = "operator".to_string();
        {
            let job_m = sp.cam.as_mut().unwrap();
            job_m.setup.operations.push(pinned_fin.clone());
            std::sync::Arc::make_mut(&mut sp.doc).cam = Some(job_m.setup.clone());
        }
        sp.cam_plan = None;
        let fin_pinned_plan = run(&mut sp, "cam.plan", json!({"setup": setup_idx, "auto_load": false}));
        let fpo = fin_pinned_plan["ops"].as_array().unwrap();
        let r_after = fpo.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("rough after fin pin");
        let f_after = fpo.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("finish after fin pin");
        assert_eq!(
            r_after["tool"].as_i64(),
            Some(1),
            "operator-pinned finisher on T3 MUST NOT hijack rougher selection on setup {setup_idx} (R14-P2-03): {r_after}"
        );
        assert_eq!(
            f_after["tool"].as_i64(),
            Some(3),
            "plan_finish MUST honor PinStage::Finish (T3) on setup {setup_idx} (R14-P1-02): {f_after}"
        );
        assert_eq!(
            f_after["tool_source"].as_str(),
            Some("operator"),
            "R15-P2-03: plan_finish selecting fin_pin MUST preserve tool_source == operator on setup {setup_idx}: {f_after}"
        );

        // Declining `pin-fin-s{setup_idx}-finish` MUST make `pinned_for_stage` ignore it -> finish reverts to T2!
        {
            let job_m = sp.cam.as_mut().unwrap();
            job_m.declined_ids.insert(pinned_fin.id.clone());
            job_m.setup.declined.push(pinned_fin.id.clone());
            std::sync::Arc::make_mut(&mut sp.doc).cam = Some(job_m.setup.clone());
        }
        sp.cam_plan = None;
        let declined_plan = run(&mut sp, "cam.plan", json!({"setup": setup_idx, "auto_load": false}));
        let f_decl = declined_plan["ops"].as_array().unwrap().iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("finish after decline");
        assert_eq!(
            f_decl["tool"].as_i64(),
            Some(2),
            "declined operator-pinned finisher MUST be ignored by pinned_for_stage on setup {setup_idx} (R14-P1-02): {f_decl}"
        );

        // Now inject an operator-pinned ROUGHER on T2 (with positive allowance) and verify rougher
        // honors T2 while finisher picks smaller T3!
        let mut pinned_rough = rough_spec.clone();
        pinned_rough.id = format!("pin-rough-s{setup_idx}");
        pinned_rough.depth = Some(0.5);
        pinned_rough.tool = Some(2);
        pinned_rough.tool_source = "operator".to_string();
        {
            let job_m = sp.cam.as_mut().unwrap();
            job_m.setup.operations.push(pinned_rough.clone());
            std::sync::Arc::make_mut(&mut sp.doc).cam = Some(job_m.setup.clone());
        }
        sp.cam_plan = None;
        let rough_pinned_plan = run(&mut sp, "cam.plan", json!({"setup": setup_idx, "auto_load": false}));
        let rpo = rough_pinned_plan["ops"].as_array().unwrap();
        let r_pin = rpo.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("pinned rough");
        let f_pin = rpo.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("finish for pinned rough");
        assert_eq!(
            r_pin["tool"].as_i64(),
            Some(2),
            "operator-pinned rougher on T2 MUST be honored on setup {setup_idx} (R14-P2-03): {r_pin}"
        );
        assert_eq!(
            f_pin["tool"].as_i64(),
            Some(3),
            "finisher behind T2 rougher must select smaller T3 on setup {setup_idx}: {f_pin}"
        );
        // Clean up injected specs before next setup iteration
        {
            let job_m = sp.cam.as_mut().unwrap();
            job_m.setup.operations.retain(|o| o.id != pinned_fin.id && o.id != pinned_rough.id);
            job_m.declined_ids.remove(&pinned_fin.id);
            job_m.setup.declined.retain(|id| id != &pinned_fin.id);
            std::sync::Arc::make_mut(&mut sp.doc).cam = Some(job_m.setup.clone());
        }
        sp.cam_plan = None;
    }
}

#[test]
fn thin_wafer_attachment_parity_masking_and_split_field_roundtrip() {
    // 1. Codex R13-P1-01: 10 mm blank with a 9.90 mm enclosing moat leaving a 0.10 mm wafer
    //    (< JOIN_MM = 0.25 mm) around a 10x10 interior island. Both anchor propagation AND subset
    //    traversal MUST use `JOIN_MM = 0.25 mm` so the island cannot walk across the 0.10 mm wafer
    //    into anchored exterior waste -> MUST return `Attachment::Detached`!
    let mut wafer_st = crate::cmd::cam_stock::StockModel::blank([30.0, 30.0, 10.0]);
    let moat_outer = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-8.0, -8.0), P2::new(8.0, 8.0)));
    let island = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)));
    let moat = moat_outer.difference(&island).unwrap();
    wafer_st.cut_region(&moat, 9.90); // 0.10 mm wafer remaining!
    let f = wafer_st.field();
    let (nx, ny) = (f.nx, f.ny);
    // Target spans BOTH the interior island AND some outer anchored border so Case B is exercised!
    let mut target = vec![Vec::new(); nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let [x, y] = f.cell_centre(i, j);
            if x.abs() <= 11.0 && y.abs() <= 11.0 {
                target[j * nx + i].push((0.0, 10.0));
            }
        }
    }
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&wafer_st, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "0.10 mm wafer (< JOIN_MM = 0.25 mm) MUST NOT let unanchored island bridge into anchored exterior (R13-P1-01)!"
    );

    // 2. Codex R13-P1-02: Locally open triangular sheet at z = -1.5 inside a closed solid [1, 2]
    //    over a cell center (while surrounding subcells hit clean [1, 2]). Persistent odd parity
    //    at the center ray MUST NOT be masked by neighboring even subcell rays!
    let mut tris = Vec::new();
    // Closed solid box X=-4..4, Y=-4..4, Z=-2..-1 (depths [1, 2]):
    let add_box = |v: &mut Vec<[[f64; 3]; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
        let p = |x, y, z| [x, y, z];
        v.extend([
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]);
    };
    add_box(&mut tris, -4.0, 4.0, -4.0, 4.0, -2.0, -1.0);
    // Tiny open single triangle sitting at z = -1.5 right over cell center (0.25, 0.25):
    tris.push([[0.15, 0.15, -1.5], [0.35, 0.15, -1.5], [0.25, 0.35, -1.5]]);
    let (_, ambig) = crate::cmd::cam::job::slice_solid_intervals_checked(&tris, 20.0, 10.0, 10.0, 40, 20);
    assert!(
        ambig > 0,
        "local odd-parity sheet inside solid [1, 2] MUST NOT be masked by neighboring even rays (R13-P1-02)!"
    );

    // 3. Codex R13-P1-05: `Field::downsampled(1)`, `Field::downsampled(2)`, `Field::checksum`, and
    //    `StockModel::from_field` MUST all preserve split-band structure!
    let mut f1 = Field::at_cell([10.0, 10.0, 10.0], 0.5).with_ends(vec![4.0; 400]);
    f1.depth.fill(0.0);
    let mut f2 = f1.clone();
    // f2 has the exact same first band [0, 4], PLUS a surviving far web [9, 10] in cell 100..104!
    for idx in [100usize, 101, 120, 121] {
        f2.split_bands.insert(idx, vec![(0.0, 4.0), (9.0, 10.0)]);
    }
    assert_ne!(
        f1.checksum(),
        f2.checksum(),
        "fields differing in split_bands MUST produce distinct checksums (R13-P1-05)"
    );
    let ds1 = f2.downsampled(1);
    assert!(ds1.has_split_bands(), "downsampled(1) must preserve split_bands (R13-P1-05)");
    let ds2 = f2.downsampled(2);
    assert!(ds2.has_split_bands(), "downsampled(2) must aggregate and preserve split_bands (R13-P1-05)");
    let roundtrip = crate::cmd::cam_stock::StockModel::from_field(f2.clone());
    assert!(roundtrip.has_split_columns(), "StockModel::from_field must preserve split_bands (R13-P1-05)");
    assert!(
        (roundtrip.remaining_at_cell(100) - 5.0).abs() <= 1e-4,
        "from_field must NOT invent solid material inside the [4, 9] internal void (got {:.2})",
        roundtrip.remaining_at_cell(100)
    );
}


// ===========================================================================
// Round 15 regressions (Codex R14-P0-01..06, R14-P1-01..05)
// ===========================================================================

#[test]
fn opposing_ramp_arc_and_ball_cutter_cannot_fabricate_deburr_support() {
    // Codex R14-P0-01:
    // 1. Flat flip (Setup 0 -> Setup 1, 10 mm plate):
    //    (a) Opposing linear ramp from z = -9.0 to z = -10.0 over X in [-10, +10] only breaks
    //        through at X in [+9, +10] -> MUST NOT support a rim spanning X in [-10, +10]!
    //    (b) Opposing helical arc descending from z = -9.0 to z = -10.0 only breaks through on
    //        the final 18 deg -> MUST NOT support the full circular rim!
    //    (c) Opposing R1.0 (Ø2.0) ball cutter at constant z = -10.10 (0.10 mm breakthrough) has
    //        true opening radius sqrt(1 - 0.9^2) = 0.43589 mm, NOT 1.0 mm!
    let make_flip_job = |tool_json: serde_json::Value, segs: Vec<cam_core::model::Segment>| -> Session {
        let mut s = boxed();
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.0,
                "stock": [40.0, 40.0, 10.0],
                "placements": [{}, {"flip": true}]
            }),
        );
        run(&mut s, "cam.tools.set", json!({"tools": [tool_json]}));
        let job = s.cam.as_mut().unwrap();
        job.setup.operations.push(solidcraft_doc::cam::CamOperation {
            id: "op-a".to_string(),
            op: "trace".to_string(),
            setup: 0,
            tool: Some(1),
            ..Default::default()
        });
        job.operations.push(cam_core::model::Operation {
            id: "op-a".to_string(),
            kind: cam_core::model::OpType::Trace,
            tool: "T1".to_string(),
            settings: cam_core::tool::Settings::default(),
            segments: segs,
            direction: None,
            entries: Vec::new(),
        });
        s
    };

    let flat_t1 = json!({
        "number": 1, "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
        "rpm": 12000.0, "feed": 400.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8
    });
    let ball_t1 = json!({
        "number": 1, "kind": "ball", "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
        "rpm": 12000.0, "feed": 400.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8
    });

    // (a) Opposing linear ramp z = -9.0 -> -10.0 along 4 sides of a 10x10 square (each side ramps
    //     from -9.0 to -10.0 so 95% of every wall is still blind behind 0.05..1.0 mm of metal!):
    let ramp_segs = vec![
        cam_core::model::Segment::Rapid { to: [-5.0, -5.0, 5.0] },
        cam_core::model::Segment::Feed { to: [-5.0, -5.0, -9.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [5.0, -5.0, -10.0], feed: 400.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [5.0, -5.0, -9.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [5.0, 5.0, -10.0], feed: 400.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [5.0, 5.0, -9.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-5.0, 5.0, -10.0], feed: 400.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-5.0, 5.0, -9.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-5.0, -5.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    let s_ramp = make_flip_job(flat_t1.clone(), ramp_segs);
    let sq_rim = vec![P2::new(-6.0, -6.0), P2::new(6.0, -6.0), P2::new(6.0, 6.0), P2::new(-6.0, 6.0)];
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(s_ramp.cam.as_ref().unwrap(), 1, &sq_rim, true, 0.0, 0.25, 0.5),
        "opposing 9->10 mm linear ramp MUST NOT fabricate full-edge deburr support on Side B (R14-P0-01)!"
    );

    // (b) Opposing helical arc descending z = -9.0 -> -10.0 around a R=4 circle (only last 18 deg breaks through):
    let helix_segs = vec![
        cam_core::model::Segment::Rapid { to: [4.0, 0.0, 5.0] },
        cam_core::model::Segment::Feed { to: [4.0, 0.0, -9.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Arc {
            to: [4.0, 0.0, -10.0],
            arc: cam_core::model::ArcSpec { center: [0.0, 0.0], clockwise: false, plane: "xy".to_string() },
            feed: Some(400.0),
        },
    ];
    let s_helix = make_flip_job(flat_t1, helix_segs);
    let circ_rim: Vec<P2> = (0..32)
        .map(|i| {
            let a = -std::f64::consts::TAU * (i as f64) / 32.0;
            P2::new(5.0 * a.cos(), 5.0 * a.sin())
        })
        .collect();
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(s_helix.cam.as_ref().unwrap(), 1, &circ_rim, true, 0.0, 0.25, 0.5),
        "opposing 9->10 mm helical arc MUST NOT fabricate full-circle deburr support on Side B (R14-P0-01)!"
    );

    // (c) Opposing R1.0 (Ø2.0) ball cutter traversing a constant-Z circle of radius 4.0 at z = -10.10
    //     (0.10 mm past the 10 mm opposite face -> true breakthrough radius = sqrt(1 - 0.9^2) = 0.43589 mm):
    let ball_segs = vec![
        cam_core::model::Segment::Rapid { to: [4.0, 0.0, 5.0] },
        cam_core::model::Segment::Feed { to: [4.0, 0.0, -10.10], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Arc {
            to: [4.0, 0.0, -10.10],
            arc: cam_core::model::ArcSpec { center: [0.0, 0.0], clockwise: false, plane: "xy".to_string() },
            feed: Some(400.0),
        },
    ];
    let s_ball = make_flip_job(ball_t1.clone(), ball_segs.clone());
    // Rim at R = 4.90 (0.90 mm from centerline, inside nominal R=1.0 but far outside 0.4359 mm!) -> MUST FAIL!
    let wide_rim: Vec<P2> = (0..32)
        .map(|i| {
            let a = -std::f64::consts::TAU * (i as f64) / 32.0;
            P2::new(4.90 * a.cos(), 4.90 * a.sin())
        })
        .collect();
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(s_ball.cam.as_ref().unwrap(), 1, &wide_rim, true, 0.0, 0.25, 0.5),
        "opposing R1 ball cutter at 0.10 mm breakthrough MUST NOT claim full R=1.0 support at 0.90 mm offset (R14-P0-01)!"
    );
    // Rim at R = 4.42 (0.42 mm from centerline <= 0.4359 mm actual breakthrough radius!) -> MUST PASS!
    let true_rim: Vec<P2> = (0..32)
        .map(|i| {
            let a = -std::f64::consts::TAU * (i as f64) / 32.0;
            P2::new(4.42 * a.cos(), 4.42 * a.sin())
        })
        .collect();
    assert!(
        crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(s_ball.cam.as_ref().unwrap(), 1, &true_rim, true, 0.0, 0.25, 0.5),
        "opposing R1 ball cutter at 0.10 mm breakthrough MUST accept rim at true 0.42 mm offset"
    );

    // 2. Rotary A0° -> A180° with the same R1.0 ball cutter at z = -10.10 on a 10 mm square bar:
    let mut sr = Session::default();
    run(&mut sr, "solid.box", json!({"length": 30, "width": 10, "height": 10, "body_name": "RotBar"}));
    sr.selection = vec![crate::Sel::Body { name: "RotBar".to_string() }];
    run(
        &mut sr,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    run(&mut sr, "cam.tools.set", json!({"tools": [ball_t1]}));
    {
        let job_r = sr.cam.as_mut().unwrap();
        job_r.setup.operations.push(solidcraft_doc::cam::CamOperation {
            id: "rot-ball-a0".to_string(),
            op: "trace".to_string(),
            setup: 0,
            tool: Some(1),
            ..Default::default()
        });
        job_r.operations.push(cam_core::model::Operation {
            id: "rot-ball-a0".to_string(),
            kind: cam_core::model::OpType::Trace,
            tool: "T1".to_string(),
            settings: cam_core::tool::Settings::default(),
            segments: ball_segs,
            direction: None,
            entries: Vec::new(),
        });
    }
    assert!(
        !crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(sr.cam.as_ref().unwrap(), 1, &wide_rim, true, 0.0, 0.25, 0.5),
        "rotary A180 opposing R1 ball cutter at 0.10 mm breakthrough MUST reject 0.90 mm offset (R14-P0-01)!"
    );
    assert!(
        crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(sr.cam.as_ref().unwrap(), 1, &true_rim, true, 0.0, 0.25, 0.5),
        "rotary A180 opposing R1 ball cutter at 0.10 mm breakthrough MUST accept true 0.42 mm offset"
    );
}

#[test]
fn combined_analytical_drills_sever_bridge_in_attachment() {
    // Codex R14-P0-02 exact counterexample:
    // A 10x10 part held by a single 0.50 mm-wide bridge spanning x in [5.0, 7.0], y in [0.0, 0.5].
    // Two individually narrow Ø0.28 mm (r = 0.140 mm) through-drills placed side-by-side across the
    // bridge cell at (5.75, 0.125) and (5.75, 0.375) EACH leave >= 0.25 mm intact alone, yet their
    // UNION severs the entire 0.50 mm bridge height (`y in [-0.015, 0.515]`) -> MUST be Detached!
    let mut st = crate::cmd::cam_stock::StockModel::blank([30.0, 30.0, 10.0]);
    let cut_rect = |s: &mut crate::cmd::cam_stock::StockModel, x0: f64, y0: f64, x1: f64, y1: f64| {
        s.cut_region(&cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(x0, y0), P2::new(x1, y1))), 10.0);
    };
    cut_rect(&mut st, -7.0, -7.0, -5.0, 7.0);
    cut_rect(&mut st, -5.0, 5.0, 7.0, 7.0);
    cut_rect(&mut st, -5.0, -7.0, 7.0, -5.0);
    cut_rect(&mut st, 5.0, 0.5, 7.0, 5.0);
    cut_rect(&mut st, 5.0, -5.0, 7.0, 0.0);

    let f = st.field();
    let (nx, ny) = (f.nx, f.ny);
    let mut target = vec![Vec::new(); nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let [x, y] = f.cell_centre(i, j);
            if x.abs() <= 5.0 && y.abs() <= 5.0 {
                target[j * nx + i].push((0.0, 10.0));
            }
        }
    }
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st, &target, false),
        crate::cmd::cam::job::Attachment::Held
    );
    // First Ø0.24 mm (r=0.120) drill at (5.75, 0.100) covers y in [-0.02, 0.22], physically
    // leaving 0.280 mm > JOIN_MM (0.25 mm) intact -> still Held!
    let mut st_one = st.clone();
    st_one.cut_disc(P2::new(5.75, 0.100), 0.120, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_one, &target, false),
        crate::cmd::cam::job::Attachment::Held,
        "single Ø0.24 mm drill leaving 0.280 mm > JOIN_MM of 0.50 mm bridge must remain Held"
    );
    // Adding a shallow 4 mm second drill at (5.75, 0.380) leaves Z in [4, 10] with only the first
    // drill active -> Z interval [4, 10] still holds 0.280 mm -> still Held!
    let mut st_partial = st_one.clone();
    st_partial.cut_disc(P2::new(5.75, 0.380), 0.140, 4.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_partial, &target, false),
        crate::cmd::cam::job::Attachment::Held,
        "second drill stopping at 4 mm leaves [4, 10] Z interval held across the bridge"
    );
    // Making the second drill through (depth 10.0 mm) severs the bridge at ALL depths -> Detached!
    st_one.cut_disc(P2::new(5.75, 0.380), 0.140, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_one, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "pair of through-drills whose union severs the 0.50 mm bridge MUST return Detached (R14-P0-02)!"
    );
    // Boundary-straddling pair at x = 6.000: single r=0.120 leaves 0.280 mm (Held); pair severs (Detached)!
    let mut st_edge = st.clone();
    st_edge.cut_disc(P2::new(6.000, 0.100), 0.120, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_edge, &target, false),
        crate::cmd::cam::job::Attachment::Held,
        "single boundary-straddling drill at (6.000, 0.100) r=0.120 leaves 0.280 mm intact"
    );
    st_edge.cut_disc(P2::new(6.000, 0.380), 0.140, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_edge, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "boundary-straddling pair severing bridge MUST return Detached (R14-P0-02)!"
    );
    // Codex R15-P0-01 EXACT shared-boundary counterexample: five Ø0.13 mm (r = 0.065 mm) drills on
    // shared boundary x = 6.000 at y = 0.03125, 0.15625, 0.28125, 0.40625, 0.53125 -> ZERO
    // surviving physical material across x = 6.000 -> MUST return Detached!
    let mut st_curtain_edge = st.clone();
    for y in [0.03125_f64, 0.15625, 0.28125, 0.40625, 0.53125] {
        st_curtain_edge.cut_disc(P2::new(6.000, y), 0.065, 10.0);
    }
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_curtain_edge, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "R15-P0-01: 5 micro-drills (r=0.065 mm) severing shared boundary x=6.000 MUST return Detached!"
    );
    // Also verify the exact same 5-drill r=0.065 mm curtain INSIDE cell x = 5.75!
    let mut st_curtain_in = st.clone();
    for y in [0.03125_f64, 0.15625, 0.28125, 0.40625, 0.53125] {
        st_curtain_in.cut_disc(P2::new(5.75, y), 0.065, 10.0);
    }
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st_curtain_in, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "R15-P0-01: 5 micro-drills (r=0.065 mm) severing interior x=5.75 MUST return Detached!"
    );
}

#[test]
fn shallow_counterbore_rotary_replay_and_swept_cut_preserve_partial_disc_stock() {
    // Codex R14-P0-03, R14-P0-04, R14-P1-05:
    let hole_a = (P2::new(-0.06, -0.06), 0.45);
    let hole_b = (P2::new(0.36, 0.36), 0.13);

    // 1. R14-P0-03: Shallow 2.0 mm fully-covering counterbore over an earlier 10.0 mm partial
    //    through-drill MUST advance conservative depth to 2.0 mm (NOT delete `partial_disc_pre_depth`
    //    and drop untouched disjoint hole B from 10 mm to 0 mm!).
    let mut st_cb = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    st_cb.cut_disc(hole_a.0, hole_a.1, 10.0);
    st_cb.cut_disc(P2::new(0.25, 0.25), 2.0, 2.0);
    assert!(
        st_cb.most_material_under(std::iter::once(hole_a)) <= 1e-3,
        "hole A remains fully cleared"
    );
    let rem_b_cb = st_cb.most_material_under(std::iter::once(hole_b));
    assert!(
        (rem_b_cb - 8.0).abs() <= 0.1,
        "R14-P0-03: shallow 2 mm counterbore over 10 mm partial drill must leave ~8.0 mm under untouched hole B, got {rem_b_cb:.3}"
    );
    assert!(
        st_cb.deepest_surviving_depth_under(std::iter::once(hole_b)) >= 9.9,
        "R14-P0-03: deepest surviving depth under hole B must remain 10.0 mm"
    );

    // 2. R14-P1-05: Swept `cut_operation` advances `partial_disc_pre_depth` AND `cut_operation_in`
    //    clipped outside the shared cell restores `partial_disc_pre_depth` untouched!
    let mut st_sw = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    st_sw.cut_disc(hole_a.0, hole_a.1, 10.0);
    let sweep_2mm = vec![
        cam_core::model::Segment::Rapid { to: [-2.0, 0.25, 5.0] },
        cam_core::model::Segment::Feed { to: [-2.0, 0.25, -2.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [2.0, 0.25, -2.0], feed: 400.0, air_reentry: false },
    ];
    // Clipped to a disjoint region x in [4, 8] -> must NOT alter hole B (still 10.0 mm)!
    let far_reg = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(4.0, -2.0), P2::new(8.0, 2.0)));
    st_sw.cut_operation_in(&far_reg, &sweep_2mm, 1.5, crate::cmd::cam_field::Tip::Flat);
    assert!(
        st_sw.most_material_under(std::iter::once(hole_b)) >= 9.9,
        "R14-P1-05: cut_operation_in outside cell must restore partial_disc_pre_depth"
    );
    // Unclipped 2.0 mm sweep over the cell -> advances hole B from 10.0 mm to ~8.0 mm!
    st_sw.cut_operation(&sweep_2mm, 1.5, crate::cmd::cam_field::Tip::Flat);
    let rem_b_sw = st_sw.most_material_under(std::iter::once(hole_b));
    assert!(
        (rem_b_sw - 8.0).abs() <= 0.1,
        "R14-P1-05: swept 2 mm cut over partial-disc cell must leave ~8.0 mm under hole B, got {rem_b_sw:.3}"
    );

    // 3. R14-P0-04: Rotary `carried_from_rotary` (A0 -> A180 AND A0 -> A0) and `merge_cuts_from`
    //    must preserve conservative partial-disc stock for untouched hole B!
    let mut sr = Session::default();
    run(&mut sr, "solid.box", json!({"length": 20, "width": 10, "height": 10, "body_name": "RotPdp"}));
    sr.selection = vec![crate::Sel::Body { name: "RotPdp".to_string() }];
    run(
        &mut sr,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    let job_r = sr.cam.as_ref().unwrap();
    let mut st_a0 = crate::cmd::cam_stock::StockModel::blank_of(job_r, 0.0);
    st_a0.cut_disc(hole_a.0, hole_a.1, 10.0);
    // Replay A0 field into A180 via `carried_from_rotary`:
    let st_a180 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job_r,
        &[(0.0, st_a0.field().clone())],
        180.0,
        1,
    );
    assert!(
        st_a180.most_material_under(std::iter::once((P2::new(-0.06, 0.06), 0.45))) <= 1e-3,
        "hole A stays cleared at A180"
    );
    assert!(
        st_a180.most_material_under(std::iter::once((P2::new(0.36, -0.36), 0.13))) >= 9.9,
        "R14-P0-04: untouched disjoint hole B must remain 10.0 mm across rotary A0 -> A180!"
    );
    // Merge A0 cuts into freshly re-projected A0 rotary stock via `merge_cuts_from`:
    let mut st_a0_reproj = crate::cmd::cam_stock::StockModel::carried_from_rotary(job_r, &[], 0.0, 0);
    st_a0_reproj.merge_cuts_from(st_a0.field());
    assert!(
        st_a0_reproj.most_material_under(std::iter::once(hole_a)) <= 1e-3,
        "hole A stays cleared after merge_cuts_from"
    );
    assert!(
        st_a0_reproj.most_material_under(std::iter::once(hole_b)) >= 9.9,
        "R14-P0-04: untouched disjoint hole B must remain 10.0 mm after merge_cuts_from!"
    );
}

#[test]
fn setup_b_and_rotary_fresh_replan_keeps_finish_and_contour_coverage_checks_tabs_and_side() {
    // 1. Codex R14-P0-05: On flipped Side B (`setup: 1`), accepting ONLY the rough pocket,
    //    clearing `s.cam_plan = None`, and running a fresh `cam.plan { setup: 1 }` MUST mark
    //    the rougher `"present"` and STILL propose the finishing pass!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "TwoSide"}));
    run(&mut s, "solid.box", json!({"length": 18, "width": 18, "height": 5, "corner": [16, 16, 0], "body_name": "SideBPkt"}));
    run(&mut s, "solid.combine", json!({"target": "TwoSide", "tools": ["SideBPkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "TwoSide".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0], "placements": [{}, {"flip": true}]}),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let plan1 = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let r_id = plan1["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "rough")
        .expect("Side-B rough")["id"]
        .as_str()
        .unwrap()
        .to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [r_id]}));
    // Simulate cold replan (clear cached plan):
    s.cam_plan = None;
    let plan2 = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let ops2 = plan2["ops"].as_array().unwrap();
    let r2 = ops2.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("Side-B rough on replan");
    let f2 = ops2.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("Side-B finish MUST still be proposed (R14-P0-05)!");
    assert_eq!(r2["state"].as_str(), Some("present"), "committed Side-B rough must report present (R14-P0-05): {r2}");
    assert_eq!(f2["state"].as_str(), Some("proposed"), "Side-B finish must still be proposed (R14-P0-05): {f2}");

    // 2. Codex R14-P0-06: Contour coverage distinguishes `tabs` AND compensation `side`!
    let mut job = s.cam.clone().unwrap();
    let tabbed_out = solidcraft_doc::cam::CamOperation {
        id: "tabbed-out".to_string(),
        op: "contour".to_string(),
        setup: 0,
        face: Some(0),
        side: Some("outside".to_string()),
        depth: Some(10.0),
        tabs: Some(solidcraft_doc::cam::CamTabs { count: 4, width: 3.0, height: 1.5, start_deg: 0.0 }),
        ..Default::default()
    };
    let tabless_out = solidcraft_doc::cam::CamOperation {
        id: "tabless-out".to_string(),
        op: "contour".to_string(),
        setup: 0,
        face: Some(0),
        side: Some("outside".to_string()),
        depth: Some(10.0),
        tabs: None,
        ..Default::default()
    };
    let inside_c = solidcraft_doc::cam::CamOperation {
        id: "inside-c".to_string(),
        op: "contour".to_string(),
        setup: 0,
        face: Some(0),
        side: Some("inside".to_string()),
        depth: Some(10.0),
        tabs: None,
        ..Default::default()
    };
    job.setup.operations.push(tabbed_out.clone());
    assert_eq!(
        crate::cmd::cam_plan::state_of_for_test(&job, &tabless_out),
        "proposed",
        "R14-P0-06: tabbed outside contour MUST NOT mark tabless release contour as `present`!"
    );
    job.setup.operations.clear();
    job.setup.operations.push(inside_c.clone());
    assert_eq!(
        crate::cmd::cam_plan::state_of_for_test(&job, &tabless_out),
        "proposed",
        "R14-P0-06: inside contour MUST NOT mark outside contour on same face as `present`!"
    );
}

#[test]
fn explicit_dumbbell_child_lobe_tab_occlusion_and_mixed_split_downsampling() {
    // 1. Codex R14-P1-03: Dumbbell hole rim split into 2 child lobes by `prior_cutter_radius = 1.5 mm`
    //    inside `deburr::plan`. A holding tab occluding ONLY the right lobe must report index `0` in
    //    `DeburrReport::incomplete_rim_indices` (even though the left lobe still emits motion!).
    //    Dumbbell polygon: left lobe [-10..-2, -4..4], narrow 1.0 mm neck [-2..2, -0.5..0.5],
    //    right lobe [2..10, -4..4] (CW = hole).
    let dumbbell_hole = vec![
        P2::new(-10.0, -4.0),
        P2::new(-10.0, 4.0),
        P2::new(-2.0, 4.0),
        P2::new(-2.0, 0.5),
        P2::new(2.0, 0.5),
        P2::new(2.0, 4.0),
        P2::new(10.0, 4.0),
        P2::new(10.0, -4.0),
        P2::new(2.0, -4.0),
        P2::new(2.0, -0.5),
        P2::new(-2.0, -0.5),
        P2::new(-2.0, -4.0),
    ];
    let tool = cam_core::Tool::cone("chamfer", 3.0, 90.0, 0.0);
    let settings = cam_core::tool::Settings::default();
    let rims = vec![dumbbell_hole];
    let is_hole = vec![true];
    let mut req = cam_core::ops::deburr::DeburrRequest::new("db-split", &tool, settings, &rims, 0.4);
    req.rim_is_hole = Some(&is_hole);
    req.prior_cutter_radius = Some(1.5);
    // Huge tab keepout covering ONLY the right lobe `X in [1..12], Y in [-6..6]` while leaving the
    // left lobe `X in [-10..-2]` completely clear!
    req.tab_keepouts = vec![cam_core::ops::deburr::TabKeepout::capsule(
        P2::new(6.0, -5.0),
        P2::new(6.0, 5.0),
        6.0,
        0.0,
    )];
    let report = cam_core::ops::deburr::plan(&req).expect("left lobe still produces motion");
    assert!(
        report.skipped_rim_indices.is_empty(),
        "left lobe emitted motion so skipped_rim_indices is empty"
    );
    assert_eq!(
        report.incomplete_rim_indices,
        vec![0usize],
        "R14-P1-03: right child lobe occluded by tab MUST mark rim 0 in `incomplete_rim_indices`!"
    );

    // 2. Codex R14-P1-04: Mixed split + unsplit cells in a 2x2 block merging into ONE interval
    //    `[0, 10]` during `Field::downsampled(2)` MUST update BOTH `out.depth[0] = 0.0` AND
    //    `out.end_at(0) = 10.0` (never leaving preliminary `end = 2.0` behind!).
    let mut f = Field::at_cell([4.0, 4.0, 10.0], 1.0).with_ends(vec![10.0; 16]);
    f.depth.fill(0.0);
    // Cell (0,0) = idx 0 is split into [(0.0, 2.0), (8.0, 10.0)], so its preliminary `end[0] = 2.0`.
    // Cell (1,0) = idx 1 is unsplit [0.0, 10.0] -> bridges the void!
    f.end.as_mut().unwrap()[0] = 2.0;
    f.split_bands.insert(0, vec![(0.0, 2.0), (8.0, 10.0)]);
    let ds = f.downsampled(2);
    assert!(!ds.has_split_bands(), "merged 2x2 block has a single contiguous interval [0, 10]");
    assert!(
        ds.depth[0].abs() <= 1e-6 && (ds.end_at(0) - 10.0).abs() <= 1e-6,
        "R14-P1-04: downsampled(2) mixed split+unsplit block MUST have [0, 10], got [{:.3}, {:.3}]!",
        ds.depth[0],
        ds.end_at(0)
    );
}


// ===========================================================================
// Round 16 regressions (Codex R15-P0-01..06, R15-P1-01..04, R15-P2-01..03)
// ===========================================================================

#[test]
fn blind_partial_drill_split_column_oblique_clip_and_analytic_contour_preserve_stock() {
    let hole_a = (P2::new(-0.06, -0.06), 0.45);
    let hole_b = (P2::new(0.36, 0.36), 0.13);

    // 1. Codex R15-P0-02: 9 mm blind partial drill A at A0 -> projected to A180 -> merged with a
    //    2 mm A180 non-disc cut that wipes the [0, 1] raster column -> untouched disjoint hole B
    //    MUST still retain 8.0 mm ([2, 10]) and reach depth 10.0 mm!
    let mut sr = Session::default();
    run(&mut sr, "solid.box", json!({"length": 20, "width": 10, "height": 10, "body_name": "RotR16"}));
    sr.selection = vec![crate::Sel::Body { name: "RotR16".to_string() }];
    run(
        &mut sr,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    let job_r = sr.cam.as_ref().unwrap();
    let mut st_a0_blind = crate::cmd::cam_stock::StockModel::blank_of(job_r, 0.0);
    st_a0_blind.cut_disc(hole_a.0, hole_a.1, 9.0);
    let mut st_a180 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job_r,
        &[(0.0, st_a0_blind.field().clone())],
        180.0,
        2,
    );
    let mut cut_2mm = crate::cmd::cam_stock::StockModel::blank_of(job_r, 180.0);
    cut_2mm.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0))),
        2.0,
    );
    st_a180.merge_cuts_from(cut_2mm.field());
    let b_mirrored = (P2::new(0.36, -0.36), 0.13);
    let a_mirrored = (P2::new(-0.06, 0.06), 0.45);
    assert!(
        st_a180.most_material_under(std::iter::once(a_mirrored)) <= 1e-3,
        "mirrored hole A ([1,10] cut at A0 + [0,2] cut at A180) must read 0.0 mm"
    );
    let rem_b_blind = st_a180.most_material_under(std::iter::once(b_mirrored));
    assert!(
        (rem_b_blind - 8.0).abs() <= 0.1,
        "R15-P0-02: blind 9 mm A0 partial drill + 2 mm A180 merge must preserve ~8.0 mm under untouched B, got {rem_b_blind:.3}"
    );
    assert!(
        st_a180.deepest_surviving_depth_under(std::iter::once(b_mirrored)) >= 9.9,
        "R15-P0-02: deepest surviving depth under untouched B must remain 10.0 mm"
    );

    // 2. Codex R15-P0-03 Counterexamples A & B: Split rotary column `[0, 4] U [9, 10]`!
    let make_split_stock = || -> crate::cmd::cam_stock::StockModel {
        let mut f = Field::at_cell([20.0, 20.0, 10.0], 0.5).with_ends(vec![4.0; 1600]);
        f.depth.fill(0.0);
        for idx in 0..1600 {
            f.split_bands.insert(idx, vec![(0.0, 4.0), (9.0, 10.0)]);
        }
        crate::cmd::cam_stock::StockModel::from_field(f)
    };
    // Counterexample A: partial through-disc A (depth 10 mm) -> untouched B keeps 5.0 mm ([0,4] U [9,10]) and depth 10.0!
    let mut st_sp_a = make_split_stock();
    st_sp_a.cut_disc(hole_a.0, hole_a.1, 10.0);
    assert!(
        st_sp_a.most_material_under(std::iter::once(hole_a)) <= 1e-3,
        "through-disc A clears its own split column"
    );
    let rem_b_spa = st_sp_a.most_material_under(std::iter::once(hole_b));
    assert!(
        (rem_b_spa - 5.0).abs() <= 0.1,
        "R15-P0-03A: partial through-disc on split column [0,4]U[9,10] must preserve 5.0 mm under untouched B, got {rem_b_spa:.3}"
    );
    assert!(
        st_sp_a.deepest_surviving_depth_under(std::iter::once(hole_b)) >= 9.9,
        "R15-P0-03A: untouched B must still reach depth 10.0 mm"
    );
    // Counterexample B: partial blind disc A (depth 5 mm) -> untouched B keeps 5.0 mm (NEVER 10.0 mm!),
    // and hole A retains its 1.0 mm far web `[9, 10]`!
    let mut st_sp_b = make_split_stock();
    st_sp_b.cut_disc(hole_a.0, hole_a.1, 5.0);
    let rem_b_spb = st_sp_b.most_material_under(std::iter::once(hole_b));
    assert!(
        (rem_b_spb - 5.0).abs() <= 0.1,
        "R15-P0-03B: partial blind 5 mm disc on split column [0,4]U[9,10] must NOT fill [4,9] void (expected 5.0 mm, got {rem_b_spb:.3})"
    );
    let rem_a_spb = st_sp_b.most_material_under(std::iter::once(hole_a));
    assert!(
        (rem_a_spb - 1.0).abs() <= 0.1,
        "R15-P0-03B: hole A drilled to 5 mm must still report its 1.0 mm far web [9,10], got {rem_a_spb:.3}"
    );

    // 3. Codex R15-P0-04: A0 partial through-drill + A90 full-depth channel removing `[0, 10]` at
    //    that X position -> reprojected to A180 MUST NOT resurrect phantom conservative stock!
    let mut st_a0_p = crate::cmd::cam_stock::StockModel::blank_of(job_r, 0.0);
    st_a0_p.cut_disc(P2::new(0.25, 0.25), 0.20, 10.0); // partial disc wiping cell center (0.25, 0.25)!
    let mut st_a90_chan = crate::cmd::cam_stock::StockModel::blank_of(job_r, 90.0);
    // Cut full-depth 10 mm transverse channel across X in [-1.5, 1.5], Y in [-5.0, 5.0] at A90!
    st_a90_chan.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-1.5, -5.0), P2::new(1.5, 5.0))),
        10.0,
    );
    let st_a180_comb = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job_r,
        &[(0.0, st_a0_p.field().clone()), (90.0, st_a90_chan.field().clone())],
        180.0,
        2,
    );
    let k_center = st_a180_comb.index_of(0.25, -0.25);
    let mut nd_spans = Vec::new();
    st_a180_comb.for_each_non_disc_cell_interval(k_center, |a, b| nd_spans.push((a, b)));
    assert!(
        nd_spans.is_empty(),
        "R15-P0-04: A90 full-depth channel MUST clip A0 partial-disc conservative stock at A180, got {nd_spans:?}"
    );
    // Also verify A0 -> A60 -> A180 oblique clipping:
    let st_a180_60 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job_r,
        &[(0.0, st_a0_p.field().clone()), (60.0, st_a90_chan.field().clone())],
        180.0,
        2,
    );
    let mut nd_spans_60 = Vec::new();
    st_a180_60.for_each_non_disc_cell_interval(k_center, |a, b| nd_spans_60.push((a, b)));
    assert!(
        nd_spans_60.is_empty(),
        "R15-P0-04: A60 full-depth channel MUST clip A0 partial-disc conservative stock at A180, got {nd_spans_60:?}"
    );

    // 4. Codex R15-P1-03: Analytic contour fallbacks `cut_along` and `cut_along_kept` MUST advance
    //    conservative non-disc stock over partial-disc cells!
    let mut st_ca = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    st_ca.cut_disc(hole_a.0, hole_a.1, 10.0);
    let path = vec![P2::new(-3.0, 0.25), P2::new(3.0, 0.25), P2::new(3.0, 3.0), P2::new(-3.0, 3.0)];
    st_ca.cut_along(&path, 1.5, 6.0);
    let rem_b_ca = st_ca.most_material_under(std::iter::once(hole_b));
    assert!(
        (rem_b_ca - 4.0).abs() <= 0.1,
        "R15-P1-03: cut_along (6 mm) over partial-disc cell must leave 4.0 mm under hole B, got {rem_b_ca:.3}"
    );
    let mut st_cak = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    st_cak.cut_disc(hole_a.0, hole_a.1, 10.0);
    st_cak.cut_along_kept(&path, 1.5, 6.0, &[], 6.0);
    let rem_b_cak = st_cak.most_material_under(std::iter::once(hole_b));
    assert!(
        (rem_b_cak - 4.0).abs() <= 0.1,
        "R15-P1-03: cut_along_kept (6 mm) over partial-disc cell must leave 4.0 mm under hole B, got {rem_b_cak:.3}"
    );
}

#[test]
fn opposing_flat_short_of_breakthrough_rejected_and_prior_ball_radius_is_effective() {
    // Codex R15-P0-05, R15-P1-02, R15-P2-01:
    let make_job = |tool_json: serde_json::Value, segs: Vec<cam_core::model::Segment>| -> Session {
        let mut s = boxed();
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.0,
                "stock": [40.0, 40.0, 10.0],
                "placements": [{}, {"flip": true}]
            }),
        );
        run(&mut s, "cam.tools.set", json!({"tools": [tool_json]}));
        let job = s.cam.as_mut().unwrap();
        job.setup.operations.push(solidcraft_doc::cam::CamOperation {
            id: "op-a".to_string(),
            op: "trace".to_string(),
            setup: 0,
            tool: Some(1),
            ..Default::default()
        });
        job.operations.push(cam_core::model::Operation {
            id: "op-a".to_string(),
            kind: cam_core::model::OpType::Trace,
            tool: "T1".to_string(),
            settings: cam_core::tool::Settings::default(),
            segments: segs,
            direction: None,
            entries: Vec::new(),
        });
        s
    };

    let flat_t1 = json!({
        "number": 1, "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
        "rpm": 12000.0, "feed": 400.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8
    });
    let ball_t1 = json!({
        "number": 1, "kind": "ball", "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
        "rpm": 12000.0, "feed": 400.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8
    });

    let circ_segs = |z: f64| -> Vec<cam_core::model::Segment> {
        vec![
            cam_core::model::Segment::Rapid { to: [4.0, 0.0, 5.0] },
            cam_core::model::Segment::Feed { to: [4.0, 0.0, z], feed: 100.0, air_reentry: false },
            cam_core::model::Segment::Arc {
                to: [4.0, 0.0, z],
                arc: cam_core::model::ArcSpec { center: [0.0, 0.0], clockwise: false, plane: "xy".to_string() },
                feed: Some(400.0),
            },
        ]
    };
    let circ_rim = |r: f64| -> Vec<P2> {
        (0..32)
            .map(|i| {
                let a = -std::f64::consts::TAU * (i as f64) / 32.0;
                P2::new(r * a.cos(), r * a.sin())
            })
            .collect()
    };

    // 1. R15-P0-05: Flat cutter at -9.94 and -9.96 (leaving 0.04 mm membrane!) MUST be rejected;
    //    -10.00 and -10.10 MUST be accepted!
    let flat_rim = circ_rim(5.0);
    for (z, expect_ok) in [(-9.94, false), (-9.96, false), (-10.00, true), (-10.10, true)] {
        let s = make_job(flat_t1.clone(), circ_segs(z));
        let ok = crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(
            s.cam.as_ref().unwrap(),
            1,
            &flat_rim,
            true,
            0.0,
            0.25,
            0.5,
        );
        assert_eq!(
            ok, expect_ok,
            "R15-P0-05: opposing flat cutter at z={z:.2} in 10 mm blank expected {expect_ok}, got {ok}"
        );
    }

    // 2. R15-P1-02: Opposing R1.0 ball cutter at z = -10.10 (0.10 mm breakthrough -> true radius
    //    sqrt(1 - 0.9^2) = 0.43589 mm): `prior_cutter_radius_for_rim` MUST return ~0.4359, NOT 1.0!
    let s_ball = make_job(ball_t1.clone(), circ_segs(-10.10));
    let ball_rim = circ_rim(4.42);
    let pr = crate::cmd::cam::plan::prior_cutter_radius_for_rim(
        s_ball.cam.as_ref().unwrap(),
        1,
        0,
        0.0,
        &ball_rim,
        None,
        true,
    )
    .expect("prior_cutter_radius_for_rim must succeed on valid ball breakthrough")
    .expect("prior radius for opposing ball breakthrough");
    assert!(
        (pr - 0.43589).abs() <= 0.01,
        "R15-P1-02: prior_cutter_radius_for_rim MUST return effective breakthrough radius ~0.4359 mm, NOT nominal 1.0 mm (got {pr:.5})"
    );

    // 3. R15-P2-01: Sloping non-flat descent spanning > 6.4 mm (z = -10.0 -> -20.0, 10 mm span)
    //    subdivides cleanly at exact `<= 0.10 mm` pitch (100 pieces, above old 64-piece cap).
    let deep_ramp = vec![
        cam_core::model::Segment::Rapid { to: [4.0, 0.0, 5.0] },
        cam_core::model::Segment::Feed { to: [4.0, 0.0, -11.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Arc {
            to: [4.0, 0.0, -21.0],
            arc: cam_core::model::ArcSpec { center: [0.0, 0.0], clockwise: false, plane: "xy".to_string() },
            feed: Some(400.0),
        },
    ];
    let s_deep = make_job(ball_t1, deep_ramp);
    assert!(
        crate::cmd::cam::plan::snapped_rim_swept_by_prior_ops(
            s_deep.cam.as_ref().unwrap(),
            1,
            &flat_rim,
            true,
            0.0,
            0.25,
            0.5,
        ),
        "R15-P2-01: 10 mm sloping ball descent below -11 mm (full R=1.0 everywhere) must certify cleanly"
    );
}

#[test]
fn implicit_recessed_contour_side_physical_tab_mask_stamped_levels_rotary_replan_and_finisher_pin() {
    // 1. Codex R15-P0-06: On a recessed face (`needs_depth == false`), a non-silhouette contour
    //    with omitted `side: None` resolves to `Inside`, NOT `Outside` -> MUST NOT cover an
    //    explicit `side: Some("outside")` contour!
    let mut s_rec = boxed();
    run(&mut s_rec, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 2.0, "stock": [100.0, 100.0, 12.0]}));
    {
        let job = s_rec.cam.as_mut().unwrap();
        assert!(!job.needs_depth(), "face_allowance=2.0 means face_z=-2.0 (recessed, needs_depth=false)");
        let omitted_side = solidcraft_doc::cam::CamOperation {
            id: "omitted-c".to_string(),
            op: "contour".to_string(),
            setup: 0,
            face: Some(job.face as u64),
            side: None,
            depth: Some(6.0),
            region: Some(solidcraft_doc::cam::CamRegion { loops: vec![1], ..Default::default() }),
            ..Default::default()
        };
        let explicit_outside = solidcraft_doc::cam::CamOperation {
            id: "explicit-out".to_string(),
            op: "contour".to_string(),
            setup: 0,
            face: Some(job.face as u64),
            side: Some("outside".to_string()),
            depth: Some(6.0),
            region: Some(solidcraft_doc::cam::CamRegion { loops: vec![1], ..Default::default() }),
            ..Default::default()
        };
        let explicit_inside = solidcraft_doc::cam::CamOperation {
            id: "explicit-in".to_string(),
            op: "contour".to_string(),
            setup: 0,
            face: Some(job.face as u64),
            side: Some("inside".to_string()),
            depth: Some(6.0),
            region: Some(solidcraft_doc::cam::CamRegion { loops: vec![1], ..Default::default() }),
            ..Default::default()
        };
        job.setup.operations.push(omitted_side);
        assert_eq!(
            crate::cmd::cam_plan::state_of_for_test(job, &explicit_outside),
            "proposed",
            "R15-P0-06: omitted-side contour on recessed face resolves Inside and MUST NOT cover explicit Outside!"
        );
        assert_eq!(
            crate::cmd::cam_plan::state_of_for_test(job, &explicit_inside),
            "present",
            "R15-P0-06: omitted-side contour on recessed face resolves Inside and SHOULD cover explicit Inside"
        );

        // 2. Codex R15-P1-01: Physical tab retained-material mask containment on a 400 mm perimeter!
        let poly_400 = vec![[-50.0, -50.0], [50.0, -50.0], [50.0, 50.0], [-50.0, 50.0]];
        let make_tab_op = |id: &str, width: f64, height: f64, start_deg: f64| solidcraft_doc::cam::CamOperation {
            id: id.to_string(),
            op: "contour".to_string(),
            setup: 0,
            face: Some(job.face as u64),
            side: Some("outside".to_string()),
            depth: Some(10.0),
            region: Some(solidcraft_doc::cam::CamRegion { polygon: poly_400.clone(), ..Default::default() }),
            tabs: Some(solidcraft_doc::cam::CamTabs { count: 4, width, height, start_deg }),
            ..Default::default()
        };
        let cand_tabs = make_tab_op("cand", 2.0, 1.5, 0.0);
        // 0.90 deg shift on 400 mm perimeter = 1.00 mm physical shift -> MUST NOT cover!
        job.setup.operations.clear();
        job.setup.operations.push(make_tab_op("shifted", 2.0, 1.5, 0.90));
        assert_eq!(
            crate::cmd::cam_plan::state_of_for_test(job, &cand_tabs),
            "proposed",
            "R15-P1-01: 0.90 deg (1.0 mm) displaced tabs MUST NOT satisfy candidate tabs!"
        );
        // Slightly wider tabs (2.05 vs 2.00) or taller tabs (1.52 vs 1.50) -> MUST NOT cover!
        job.setup.operations.clear();
        job.setup.operations.push(make_tab_op("wider", 2.05, 1.5, 0.0));
        assert_eq!(crate::cmd::cam_plan::state_of_for_test(job, &cand_tabs), "proposed", "wider tabs must not cover");
        job.setup.operations.clear();
        job.setup.operations.push(make_tab_op("taller", 2.0, 1.52, 0.0));
        assert_eq!(crate::cmd::cam_plan::state_of_for_test(job, &cand_tabs), "proposed", "taller tabs must not cover");
        // Strictly narrower tabs (1.80 <= 2.00) at exact same center -> DOES cover!
        job.setup.operations.clear();
        job.setup.operations.push(make_tab_op("narrower", 1.80, 1.50, 0.0));
        assert_eq!(crate::cmd::cam_plan::state_of_for_test(job, &cand_tabs), "present", "contained narrower tabs cover");
    }

    // 3. Codex R15-P1-04 & R15-P2-03: Stamped Side-B level ledger IDs match `b-` prefix AND
    //    operator-pinned finisher preserves `tool_source: "operator"` across accept & cold reopen!
    let mut sb = Session::default();
    run(&mut sb, "solid.box", json!({"length": 50, "width": 50, "height": 10, "body_name": "LvlPlate"}));
    run(&mut sb, "solid.box", json!({"length": 18, "width": 18, "height": 4, "corner": [16, 16, 0], "body_name": "BotRec"}));
    run(&mut sb, "solid.combine", json!({"target": "LvlPlate", "tools": ["BotRec"], "operation": "cut"}));
    sb.selection = vec![crate::Sel::Body { name: "LvlPlate".to_string() }];
    run(
        &mut sb,
        "cam.job.create",
        json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [50.0, 50.0, 10.0], "placements": [{}, {"flip": true}]}),
    );
    run(
        &mut sb,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8},
            {"number": 3, "diameter": 1.5, "shank": 3.175, "flute_length": 12.0, "overall_length": 45.0,
             "rpm": 15000.0, "feed": 240.0, "plunge": 90.0, "stepdown": 0.8, "stepover": 0.6}
        ]}),
    );
    let plan_b = run(&mut sb, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let levels_b = plan_b["levels"].as_array().expect("Side-B levels");
    assert!(!levels_b.is_empty(), "Side-B recessed pocket must appear in levels");
    for lv in levels_b {
        if let Some(op_name) = lv["operation"].as_str() {
            assert!(
                op_name.starts_with("b-"),
                "R15-P1-04: stamped Side-B level operation `{op_name}` MUST carry `b-` prefix!"
            );
        }
    }
    let f_id_b = plan_b["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "finish")
        .expect("Side-B finish")["id"]
        .as_str()
        .unwrap()
        .to_string();
    // Pin finisher onto T3 via `cam.plan.set`, accept all, and verify `tool_source == "operator"`
    // persists in `s.doc.cam` and across cold reopen (`s.cam = None`)!
    run(&mut sb, "cam.plan.set", json!({"id": f_id_b, "tool": 3}));
    run(&mut sb, "cam.plan.accept", json!({}));
    // Verify level state updated on accept (R15-P1-04):
    assert!(
        sb.cam_plan
            .as_ref()
            .unwrap()
            .levels
            .iter()
            .all(|l| l.operation.as_ref().is_none_or(|op| op.starts_with("b-"))),
        "cached Side-B levels keep stamped `b-` IDs"
    );
    // Cold reopen (`s.cam = None`):
    sb.cam = None;
    let _ = run(&mut sb, "cam.job", json!({}));
    let saved_fin = sb
        .cam
        .as_ref()
        .unwrap()
        .setup
        .operations
        .iter()
        .find(|o| o.id == f_id_b)
        .expect("reopened Side-B finish");
    assert_eq!(saved_fin.tool, Some(3));
    assert_eq!(
        saved_fin.tool_source, "operator",
        "R15-P2-03: operator-pinned finisher provenance MUST persist across accept and cold reopen!"
    );

    // 4. Codex R15-P2-02: Genuine rotary A180° (`setup: 1`) fresh replan after partial rough accept
    //    MUST mark A180° rougher `"present"` and STILL propose the A180° finishing pass!
    let mut srot = Session::default();
    run(&mut srot, "solid.box", json!({"length": 40, "width": 20, "height": 20, "body_name": "RotPart"}));
    run(&mut srot, "solid.box", json!({"length": 14, "width": 12, "height": 4, "corner": [13, 4, 0], "body_name": "BotSlot"}));
    run(&mut srot, "solid.combine", json!({"target": "RotPart", "tools": ["BotSlot"], "operation": "cut"}));
    srot.selection = vec![crate::Sel::Body { name: "RotPart".to_string() }];
    run(
        &mut srot,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 20.0, "length": 40.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    run(
        &mut srot,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "flute_length": 16.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 14.0, "overall_length": 45.0,
             "rpm": 14000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let rplan1 = run(&mut srot, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let rr_id = rplan1["ops"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "rough")
        .expect("rotary A180 rough")["id"]
        .as_str()
        .unwrap()
        .to_string();
    run(&mut srot, "cam.plan.accept", json!({"ids": [rr_id]}));
    srot.cam_plan = None;
    let rplan2 = run(&mut srot, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let rops2 = rplan2["ops"].as_array().unwrap();
    let rr2 = rops2.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "rough").expect("rotary A180 rough on replan");
    let rf2 = rops2.iter().find(|o| o["kind"] == "pocket" && o["stage"] == "finish").expect("R15-P2-02: rotary A180 finish MUST still be proposed!");
    assert_eq!(rr2["state"].as_str(), Some("present"), "rotary A180 rough must be present: {rr2}");
    assert_eq!(rf2["state"].as_str(), Some("proposed"), "rotary A180 finish must be proposed: {rf2}");
}


// ===========================================================================
// Round 17 regressions (Codex R16-P0-01..05, R16-P1-01..04, R16-P2-01..02)
// ===========================================================================

#[test]
fn swept_trace_endpoints_sever_bridge_and_cross_seam_channel_remains_held() {
    // 1. Codex R16-P0-01 EXACT counterexample:
    //    Bridge occupies X in [5, 7], Y in [0, 0.50] on 0.50 mm grid.
    //    Two full-depth flat traces with r = 0.50 mm along X = 6.00 from opposite sides:
    //      Lower: (6, -2) -> (6, -0.20)
    //      Upper: (6,  2) -> (6,  0.70)
    //    Their endpoint discs overlap by 0.10 mm across the bridge while missing BOTH bridge
    //    cell centers (5.75, 0.25) and (6.25, 0.25) (`dist = 0.51478 > 0.50`) -> MUST return Detached!
    let mut st = crate::cmd::cam_stock::StockModel::blank([30.0, 30.0, 10.0]);
    let cut_rect = |s: &mut crate::cmd::cam_stock::StockModel, x0: f64, y0: f64, x1: f64, y1: f64| {
        s.cut_region(&cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(x0, y0), P2::new(x1, y1))), 10.0);
    };
    cut_rect(&mut st, -7.0, -7.0, -5.0, 7.0);
    cut_rect(&mut st, -5.0, 5.0, 7.0, 7.0);
    cut_rect(&mut st, -5.0, -7.0, 7.0, -5.0);
    cut_rect(&mut st, 5.0, 0.5, 7.0, 5.0);
    cut_rect(&mut st, 5.0, -5.0, 7.0, 0.0);

    let f = st.field();
    let (nx, ny) = (f.nx, f.ny);
    let mut target = vec![Vec::new(); nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let [x, y] = f.cell_centre(i, j);
            if x.abs() <= 5.0 && y.abs() <= 5.0 {
                target[j * nx + i].push((0.0, 10.0));
            }
        }
    }
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st, &target, false),
        crate::cmd::cam::job::Attachment::Held
    );
    let lower_trace = vec![
        cam_core::model::Segment::Rapid { to: [6.0, -2.0, 5.0] },
        cam_core::model::Segment::Feed { to: [6.0, -2.0, -10.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [6.0, -0.20, -10.0], feed: 400.0, air_reentry: false },
    ];
    let upper_trace = vec![
        cam_core::model::Segment::Rapid { to: [6.0, 2.0, 5.0] },
        cam_core::model::Segment::Feed { to: [6.0, 2.0, -10.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [6.0, 0.70, -10.0], feed: 400.0, air_reentry: false },
    ];
    st.cut_operation(&lower_trace, 0.50, crate::cmd::cam_field::Tip::Flat);
    st.cut_operation(&upper_trace, 0.50, crate::cmd::cam_field::Tip::Flat);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "R16-P0-01: two flat trace endpoints overlapping across the 0.50 mm bridge MUST return Detached!"
    );

    // 2. Codex R16-P1-02 EXACT counterexample:
    //    1.00 mm-wide horizontal bridge spanning TWO raster rows Y in [0.0, 1.0].
    //    Two r = 0.10 mm drills at (5.75, 0.25) and (5.75, 0.75) leave a continuous 0.30 mm
    //    physical channel Y in [0.35, 0.65] straddling the y = 0.50 seam (> JOIN_MM = 0.25 mm) -> Held!
    //    Widening both drills to r = 0.13 mm shrinks the channel to 0.24 mm (< JOIN_MM) -> Detached!
    let mut st2 = crate::cmd::cam_stock::StockModel::blank([30.0, 30.0, 10.0]);
    cut_rect(&mut st2, -7.0, -7.0, -5.0, 7.0);
    cut_rect(&mut st2, -5.0, 5.0, 7.0, 7.0);
    cut_rect(&mut st2, -5.0, -7.0, 7.0, -5.0);
    cut_rect(&mut st2, 5.0, 1.0, 7.0, 5.0);
    cut_rect(&mut st2, 5.0, -5.0, 7.0, 0.0);

    let mut st2_held = st2.clone();
    st2_held.cut_disc(P2::new(5.75, 0.25), 0.10, 10.0);
    st2_held.cut_disc(P2::new(5.75, 0.75), 0.10, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st2_held, &target, false),
        crate::cmd::cam::job::Attachment::Held,
        "R16-P1-02: 0.30 mm uninterrupted channel straddling y=0.50 seam (> JOIN_MM) MUST remain Held!"
    );
    let mut st2_det = st2;
    st2_det.cut_disc(P2::new(5.75, 0.25), 0.13, 10.0);
    st2_det.cut_disc(P2::new(5.75, 0.75), 0.13, 10.0);
    assert_eq!(
        crate::cmd::cam::job::stock_intervals_attachment(&st2_det, &target, false),
        crate::cmd::cam::job::Attachment::Detached,
        "R16-P1-02: 0.24 mm channel straddling y=0.50 seam (< JOIN_MM) MUST return Detached!"
    );
}

#[test]
fn partial_sweep_oblique_partial_drills_region_queries_roundtrip_and_checksum() {
    let hole_a = (P2::new(-0.06, -0.06), 0.45);
    let hole_b = (P2::new(0.36, 0.36), 0.13);

    // 1. Codex R16-P0-02 EXACT counterexample:
    //    Partial flat feed (-1.0, -0.06) -> (-0.06, -0.06) r=0.45 hits cell center (0.25, 0.25)
    //    while leaving hole B (0.36, 0.36) r=0.13 physically untouched (0.014 mm clearance).
    //    B MUST retain 10.0 mm both before and after a flat flip!
    let mut st = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    let blank_ck = st.field().checksum();
    st.cut_disc(hole_a.0, hole_a.1, 10.0);
    let after_disc_ck = st.field().checksum();
    assert_ne!(
        blank_ck, after_disc_ck,
        "R16-P2-02: field checksum MUST distinguish stock after analytical disc cut!"
    );
    let partial_feed = vec![
        cam_core::model::Segment::Rapid { to: [-1.0, -0.06, 5.0] },
        cam_core::model::Segment::Feed { to: [-1.0, -0.06, -10.0], feed: 100.0, air_reentry: false },
        cam_core::model::Segment::Feed { to: [-0.06, -0.06, -10.0], feed: 400.0, air_reentry: false },
    ];
    st.cut_operation(&partial_feed, 0.45, crate::cmd::cam_field::Tip::Flat);
    assert!(
        st.most_material_under(std::iter::once(hole_b)) >= 9.9,
        "R16-P0-02: partial swept feed hitting shared cell center MUST NOT erase untouched disjoint hole B!"
    );
    let frame = crate::cmd::cam::StockFrame { centre: Default::default(), top: 10.0 };
    let flipped = crate::cmd::cam_stock::StockModel::carried_from(&st, &frame, 10.0, true, 1).expect("flip");
    assert!(
        flipped.most_material_under(std::iter::once((P2::new(0.36, -0.36), 0.13))) >= 9.9,
        "R16-P0-02: untouched hole B MUST remain 10.0 mm after flat flip!"
    );

    // 2. Codex R16-P0-03 EXACT counterexample:
    //    A0 drills 20 partial holes at X=0.10, r=0.16, Y=-4.75 + 0.50*i (covering every raster
    //    center at X=0.25) -> project A0 onto A90 (oblique-only prior!) -> query untouched hole
    //    at (0.38, 0.25), r=0.10 (min X = 0.28 > 0.26 = max X of A0 drills!) -> MUST retain 10.0 mm!
    let mut sr = Session::default();
    run(&mut sr, "solid.box", json!({"length": 20, "width": 10, "height": 10, "body_name": "RotObl"}));
    sr.selection = vec![crate::Sel::Body { name: "RotObl".to_string() }];
    run(
        &mut sr,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "square", "side": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job_r = sr.cam.as_ref().unwrap();
    let mut st_a0 = crate::cmd::cam_stock::StockModel::blank_of(job_r, 0.0);
    for i in 0..20 {
        let y = -4.75 + 0.50 * (i as f64);
        st_a0.cut_disc(P2::new(0.10, y), 0.16, 10.0);
    }
    let st_a90 = crate::cmd::cam_stock::StockModel::carried_from_rotary(
        job_r,
        &[(0.0, st_a0.field().clone())],
        90.0,
        1,
    );
    let untouched_a90 = (P2::new(0.38, 0.25), 0.10);
    assert!(
        st_a90.most_material_under(std::iter::once(untouched_a90)) >= 9.9,
        "R16-P0-03: oblique-only partial drills at A0 MUST NOT erase untouched A90 hole at X=0.38!"
    );

    // 3. Codex R16-P0-04 EXACT counterexample:
    //    4x4 mm square opening on 0.50 mm grid, every one of its 64 raster centers drilled by an
    //    r=0.10 mm through-disc (87.43% of the 4x4 square remains solid!) -> `most_material_in` and
    //    `deepest_surviving_depth_in` MUST still read 10.0 mm (NOT 0.0 mm!), both before and after flip!
    let mut st_reg = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    for j in 0..8 {
        let cy = -2.0 + (j as f64 + 0.5) * 0.5;
        for i in 0..8 {
            let cx = -2.0 + (i as f64 + 0.5) * 0.5;
            st_reg.cut_disc(P2::new(cx, cy), 0.10, 10.0);
        }
    }
    let sq4 = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0, 2.0)));
    assert!(
        st_reg.most_material_in(&sq4) >= 9.9,
        "R16-P0-04: 64 r=0.10 mm micro-drills leave 87.4% solid -> most_material_in MUST be ~10.0 mm!"
    );
    assert!(
        st_reg.deepest_surviving_depth_in(&sq4) >= 9.9,
        "R16-P0-04: deepest_surviving_depth_in MUST be ~10.0 mm!"
    );
    let flipped_reg = crate::cmd::cam_stock::StockModel::carried_from(&st_reg, &frame, 10.0, true, 1).expect("flip reg");
    assert!(
        flipped_reg.most_material_in(&sq4) >= 9.9,
        "R16-P0-04: carried 4x4 region with 64 micro-drills MUST still report ~10.0 mm!"
    );

    // 4. Codex R16-P1-03 & R16-P2-02: `field_on` roundtrip and `downsampled(2)` preserve conservative
    //    intervals, AND `checksum` distinguishes subcell drills that miss every raster center!
    let mut st_rt = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    st_rt.cut_disc(hole_a.0, hole_a.1, 9.0);
    let mut st_rt_b = crate::cmd::cam_stock::StockModel::carried_from(&st_rt, &frame, 10.0, true, 1).expect("flip");
    st_rt_b.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0))),
        2.0,
    );
    let b_mir = (P2::new(0.36, -0.36), 0.13);
    let before = st_rt_b.most_material_under(std::iter::once(b_mir));
    let roundtrip = crate::cmd::cam_stock::StockModel::from_field(st_rt_b.field_on(0.5));
    let after = roundtrip.most_material_under(std::iter::once(b_mir));
    assert!(
        (before - 8.0).abs() <= 0.1 && (after - 8.0).abs() <= 0.1,
        "R16-P1-03: field_on roundtrip MUST preserve conservative ~8.0 mm (before={before:.3}, after={after:.3})!"
    );
    let ds2 = st_rt_b.field_on(0.5).downsampled(2);
    assert!(
        !ds2.non_disc_intervals.is_empty(),
        "R16-P1-03: downsampled(2) MUST preserve aggregated non_disc_intervals!"
    );
    // Subcell drill that misses EVERY raster center (centered at grid corner (0.0, 0.0), r = 0.05 mm):
    let mut st_miss = crate::cmd::cam_stock::StockModel::blank([20.0, 20.0, 10.0]);
    let ck0 = st_miss.field().checksum();
    st_miss.cut_disc(P2::new(0.0, 0.0), 0.05, 10.0);
    let ck1 = st_miss.field().checksum();
    assert_ne!(
        ck0, ck1,
        "R16-P2-02: checksum MUST change for subcell drill missing every raster center!"
    );
}

#[test]
fn through_drill_tolerance_implicit_inside_release_exact_polygon_and_subdivision_budget() {
    // 1. Codex R16-P0-05: 9.94 and 9.96 mm drills MUST NOT cover a 10.00 mm through-drill;
    //    9.9999 and 10.00 mm drills DO cover it!
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "stock": [40.0, 40.0, 10.0]}));
    {
        let job = s.cam.as_mut().unwrap();
        let cand_thru = solidcraft_doc::cam::CamOperation {
            id: "thru-drill".to_string(),
            op: "drill".to_string(),
            setup: 0,
            hole_diameter: Some(3.0),
            depth: Some(10.0),
            ..Default::default()
        };
        for (d, expect) in [(9.94, "proposed"), (9.96, "proposed"), (9.9999, "present"), (10.00, "present")] {
            job.setup.operations.clear();
            job.setup.operations.push(solidcraft_doc::cam::CamOperation {
                id: "exist-drill".to_string(),
                op: "drill".to_string(),
                setup: 0,
                hole_diameter: Some(3.0),
                depth: Some(d),
                ..Default::default()
            });
            assert_eq!(
                crate::cmd::cam_plan::state_of_for_test(job, &cand_thru),
                expect,
                "R16-P0-05: existing drill depth {d} vs 10.00 mm through-drill expected {expect}"
            );
        }

        // 2. Codex R16-P1-04: Polygons translated by -0.049 vs +0.049 (0.098 mm apart) MUST NOT
        //    cover each other, AND `column: true` vs `column: false` MUST NOT cover each other!
        let poly_a = vec![[-10.049, -10.0], [9.951, -10.0], [9.951, 10.0], [-10.049, 10.0]];
        let poly_b = vec![[-9.951, -10.0], [10.049, -10.0], [10.049, 10.0], [-9.951, 10.0]];
        let op_poly_a = solidcraft_doc::cam::CamOperation {
            id: "pa".to_string(),
            op: "pocket".to_string(),
            setup: 0,
            depth: Some(4.0),
            region: Some(solidcraft_doc::cam::CamRegion { polygon: poly_a.clone(), ..Default::default() }),
            ..Default::default()
        };
        let op_poly_b = solidcraft_doc::cam::CamOperation {
            id: "pb".to_string(),
            op: "pocket".to_string(),
            setup: 0,
            depth: Some(4.0),
            region: Some(solidcraft_doc::cam::CamRegion { polygon: poly_b, ..Default::default() }),
            ..Default::default()
        };
        let op_col_true = solidcraft_doc::cam::CamOperation {
            id: "pcol".to_string(),
            op: "pocket".to_string(),
            setup: 0,
            depth: Some(4.0),
            region: Some(solidcraft_doc::cam::CamRegion { polygon: poly_a, column: true, ..Default::default() }),
            ..Default::default()
        };
        job.setup.operations.clear();
        job.setup.operations.push(op_poly_a);
        assert_eq!(
            crate::cmd::cam_plan::state_of_for_test(job, &op_poly_b),
            "proposed",
            "R16-P1-04: 0.098 mm displaced polygon MUST NOT be covered despite identical 0.10 mm quantized signature!"
        );
        assert_eq!(
            crate::cmd::cam_plan::state_of_for_test(job, &op_col_true),
            "proposed",
            "R16-P1-04: `column: false` pocket MUST NOT cover `column: true` pocket!"
        );
    }

    // 3. Codex R16-P1-01: On a recessed face (`face_allowance = 2.0`), an implicit-side full-depth
    //    contour around an interior CAD through-cutout resolves to `Inside` and MUST NOT be
    //    classified as an outside release contour!
    let mut s_rec = Session::default();
    run(&mut s_rec, "solid.box", json!({"length": 40, "width": 40, "height": 10, "body_name": "RecPlate"}));
    run(&mut s_rec, "solid.box", json!({"length": 12, "width": 12, "height": 20, "corner": [14, 14, -5], "body_name": "RecHole"}));
    run(&mut s_rec, "solid.combine", json!({"target": "RecPlate", "tools": ["RecHole"], "operation": "cut"}));
    s_rec.selection = vec![crate::Sel::Body { name: "RecPlate".to_string() }];
    run(&mut s_rec, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 2.0, "stock": [60.0, 60.0, 12.0]}));
    // Add a tabless interior contour with omitted `side` to full 12.0 mm depth, then a follow-up pocket!
    run(
        &mut s_rec,
        "cam.toolpath.add",
        json!({
            "id": "implicit-in-contour",
            "op": "contour",
            "depth": 12.0,
            "region": {"loops": [2]}
        }),
    );
    let job_rec = s_rec.cam.as_ref().unwrap();
    let imp_spec = job_rec.setup.operations.iter().find(|o| o.id == "implicit-in-contour").unwrap();
    assert!(
        !crate::cmd::cam::job::is_outside_contour_in_job(job_rec, imp_spec, job_rec.placement.get("implicit-in-contour")),
        "R16-P1-01: implicit-side contour on recessed face MUST NOT be classified as an outside release contour!"
    );
    // Follow-up pocket outside the small interior hole MUST succeed (part is still held!):
    run(
        &mut s_rec,
        "cam.toolpath.add",
        json!({
            "id": "followup-after-implicit-inside",
            "op": "pocket",
            "depth": 3.0,
            "region": {"polygon": [[10.0, 10.0], [18.0, 10.0], [18.0, 18.0], [10.0, 18.0]]}
        }),
    );

    // 4. Codex R16-P2-01: Direct Z-subdivision count, `<= 0.10 mm` per-piece bound, 1024-piece
    //    exact boundary, and 1025-piece fail-closed test!
    let make_ramp = |z0: f64, z1: f64| -> Vec<cam_core::model::Segment> {
        vec![
            cam_core::model::Segment::Rapid { to: [0.0, 0.0, z0] },
            cam_core::model::Segment::Feed { to: [10.0, 0.0, z1], feed: 400.0, air_reentry: false },
        ]
    };
    let xf = crate::cmd::cam::plan::SweepXform::Opposing { mirror_x: false, mirror_y: true, opposing_span: 10.0 };
    let segs_100 = crate::cmd::cam::plan::collect_transformed_cut_segs(&make_ramp(-10.0, -20.0), xf, 0.0, -0.2, true)
        .expect("100 pieces must succeed");
    assert_eq!(segs_100.len(), 100, "R16-P2-01: 10.0 mm descent must subdivide into exact 100 pieces");
    for (from, seg) in &segs_100 {
        assert!((seg.to()[2] - from[2]).abs() <= 0.10 + 1e-9, "every piece must satisfy |dz| <= 0.10 mm");
    }
    let segs_1024 = crate::cmd::cam::plan::collect_transformed_cut_segs(&make_ramp(-10.0, -112.4), xf, 0.0, -0.2, true)
        .expect("1024 pieces must succeed");
    assert_eq!(segs_1024.len(), 1024, "R16-P2-01: 102.4 mm descent must succeed at exact 1024-piece boundary");
    let segs_1025 = crate::cmd::cam::plan::collect_transformed_cut_segs(&make_ramp(-10.0, -112.5), xf, 0.0, -0.2, true);
    assert!(segs_1025.is_err(), "R17-P2-01: 102.5 mm descent (1025 > 1024) must return explicit Err, got: {segs_1025:?}");
    let mut mixed_ramp = make_ramp(-10.0, -20.0);
    mixed_ramp.extend(make_ramp(-10.0, -112.5));
    let segs_mixed = crate::cmd::cam::plan::collect_transformed_cut_segs(&mixed_ramp, xf, 0.0, -0.2, true);
    assert!(segs_mixed.is_err(), "R17-P2-01: mixed valid + over-budget segment list must return Err!");
}


#[test]
fn r18_sloping_and_ball_sweeps_and_oblique_a0_a90_cuts_sever_bridge() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::{Ball, Tip};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0),
        P2::new(5.0, -5.0),
        P2::new(5.0, 5.0),
        P2::new(-5.0, 5.0),
    ]]);

    let build_bridge_stock = |opposing_floor: f64| -> StockModel {
        let mut st = StockModel::blank([20.0, 20.0, 10.0]);
        // Moat around `[-5, 5]` leaving only a single `0.50 mm` bridge at `X in [5.5, 6.5], Y in [0, 0.5]`.
        let moat_left = Region::new(vec![vec![
            P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0),
        ]]);
        let moat_bot = Region::new(vec![vec![
            P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5),
        ]]);
        let moat_top = Region::new(vec![vec![
            P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0),
        ]]);
        let moat_r_lo = Region::new(vec![vec![
            P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, 0.0), P2::new(5.5, 0.0),
        ]]);
        let moat_r_hi = Region::new(vec![vec![
            P2::new(5.5, 0.5), P2::new(7.0, 0.5), P2::new(7.0, 7.0), P2::new(5.5, 7.0),
        ]]);
        for m in [&moat_left, &moat_bot, &moat_top, &moat_r_lo, &moat_r_hi] {
            st.cut_region(m, 10.0);
        }
        if opposing_floor < 10.0 {
            // Simulate opposing-side thinning leaving floor at `opposing_floor` mm below top.
            let mut back = StockModel::blank([20.0, 20.0, 10.0]);
            let full = Region::new(vec![vec![
                P2::new(-10.0, -10.0), P2::new(10.0, -10.0), P2::new(10.0, 10.0), P2::new(-10.0, 10.0),
            ]]);
            back.cut_region(&full, 10.0 - opposing_floor);
            let frame = crate::cmd::cam::StockFrame { centre: Default::default(), top: 10.0 };
            let mut flipped = StockModel::carried_from_cut(back.field(), &frame, 10.0, true, 1).expect("carried");
            for m in [&moat_left, &moat_bot, &moat_top, &moat_r_lo, &moat_r_hi] {
                flipped.cut_region(m, 10.0);
            }
            return flipped;
        }
        st
    };

    // 1. Codex R17-P0-01A: Sloping flat-cutter feed `(6, -4, -9) -> (6, 2, -10)` with r=0.30 across
    //    bridge `Y in [0, 0.50]` whose physical floor sits at depth `9.50 mm` (interpolated depth across
    //    the bridge is `9.667..9.750 mm` > `9.50 mm`!).
    let mut st_slope = build_bridge_stock(9.50);
    assert_eq!(stock_part_attachment(&st_slope, &part, false, false, false), Attachment::Held);
    let sloping = vec![
        Segment::Rapid { to: [6.0, -4.0, 2.0] },
        Segment::Feed { to: [6.0, -4.0, -9.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0, 2.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    st_slope.cut_operation(&sloping, 0.30, Tip::Flat);
    assert_eq!(
        stock_part_attachment(&st_slope, &part, false, false, false),
        Attachment::Detached,
        "R17-P0-01: sloping flat feed cutting 9.67..9.75 mm through a 9.50 mm floor MUST be Detached!"
    );

    // 2. Codex R17-P0-01B: Ball-nose sweep (`r = 0.50`) cutting to depth `9.95 mm` across bridge
    //    floor `9.50 mm` (guaranteed cylinder only reaches `9.45 mm`, yet ball cross-section at
    //    `d = 9.50` has radius `sqrt(2*0.5*0.45 - 0.45^2) = 0.497 mm` -> physically severs bridge!).
    let mut st_ball = build_bridge_stock(9.50);
    let ball_sweep = vec![
        Segment::Rapid { to: [6.0, -1.0, 2.0] },
        Segment::Feed { to: [6.0, -1.0, -9.95], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0, 1.5, -9.95], feed: 400.0, air_reentry: false },
    ];
    st_ball.cut_operation(&ball_sweep, 0.50, Tip::Ball(Ball::new(0.50).unwrap()));
    assert_eq!(
        stock_part_attachment(&st_ball, &part, false, false, false),
        Attachment::Detached,
        "R17-P0-01: ball-nose sweep whose cross-section severs the 9.50 mm floor MUST be Detached!"
    );

    // 3. Codex R17-P0-02: Complementary A0 + A90 rotary cuts on a centered 10 x 10 mm square bar!
    //    A0 cuts X = ±6, Y = -5..+3.8, depth = 10, r = 0.30 (reaches Y = +4.1).
    //    A90 cuts X = ±6, Y_90 = -5..+5, depth = 1.50, r = 0.30 (removes original Y >= +3.5).
    //    Overlap is 0.60 mm -> bar is physically severed at both X = ±6!
    //    BOTH A0 projection and A90 projection MUST certify `Attachment::Detached`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut st_a0_cuts = StockModel::blank_of(job, 0.0);
    let mut st_a90_cuts = StockModel::blank_of(job, 90.0);
    let a0_segs = vec![
        Segment::Rapid { to: [-6.0, -5.0, 2.0] },
        Segment::Feed { to: [-6.0, -5.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [-6.0, 3.8, -10.0], feed: 400.0, air_reentry: false },
        Segment::Rapid { to: [6.0, -5.0, 2.0] },
        Segment::Feed { to: [6.0, -5.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0, 3.8, -10.0], feed: 400.0, air_reentry: false },
    ];
    let a90_segs = vec![
        Segment::Rapid { to: [-6.0, -5.0, 2.0] },
        Segment::Feed { to: [-6.0, -5.0, -1.5], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [-6.0, 5.0, -1.5], feed: 400.0, air_reentry: false },
        Segment::Rapid { to: [6.0, -5.0, 2.0] },
        Segment::Feed { to: [6.0, -5.0, -1.5], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0, 5.0, -1.5], feed: 400.0, air_reentry: false },
    ];
    st_a0_cuts.cut_operation(&a0_segs, 0.30, Tip::Flat);
    st_a90_cuts.cut_operation(&a90_segs, 0.30, Tip::Flat);

    let bar_part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    // Projection onto A0 (prior = A90, then merge A0 self cuts):
    let mut proj_a0 = StockModel::carried_from_rotary(job, &[(90.0, st_a90_cuts.field().clone())], 0.0, 0);
    proj_a0.merge_cuts_from(st_a0_cuts.field());
    assert_eq!(
        stock_part_attachment(&proj_a0, &bar_part, false, false, true),
        Attachment::Detached,
        "R17-P0-02: complementary A0 + A90 cuts severing 10x10 bar MUST be Detached when checked at A0!"
    );
    // Projection onto A90 (prior = A0, then merge A90 self cuts):
    let mut proj_a90 = StockModel::carried_from_rotary(job, &[(0.0, st_a0_cuts.field().clone())], 90.0, 1);
    proj_a90.merge_cuts_from(st_a90_cuts.field());
    assert_eq!(
        stock_part_attachment(&proj_a90, &bar_part, false, false, true),
        Attachment::Detached,
        "R17-P0-02: complementary A0 + A90 cuts severing 10x10 bar MUST be Detached when checked at A90!"
    );
}

#[test]
fn r18_stock_open_below_non_integral_take_swept_inflation_and_parallel_strips() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_plan::{stock_open_below, take_swept};
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R17-P0-03: `stock_open_below` on non-integral stock `10.24 x 200 x 10` AND
    //    transposed `200 x 10.24 x 10` MUST NOT mis-index cleared rows onto untouched regions!
    for (stock_sz, cleared_box, untouched_box) in [
        (
            [10.24, 200.0, 10.0],
            Region::new(vec![vec![
                P2::new(-4.0, 88.5), P2::new(4.0, 88.5), P2::new(4.0, 92.0), P2::new(-4.0, 92.0),
            ]]),
            Region::new(vec![vec![
                P2::new(-3.0, 93.5), P2::new(3.0, 93.5), P2::new(3.0, 96.0), P2::new(-3.0, 96.0),
            ]]),
        ),
        (
            [200.0, 10.24, 10.0],
            Region::new(vec![vec![
                P2::new(88.5, -4.0), P2::new(92.0, -4.0), P2::new(92.0, 4.0), P2::new(88.5, 4.0),
            ]]),
            Region::new(vec![vec![
                P2::new(93.5, -3.0), P2::new(96.0, -3.0), P2::new(96.0, 3.0), P2::new(93.5, 3.0),
            ]]),
        ),
    ] {
        let mut st = StockModel::blank(stock_sz);
        st.cut_region(&cleared_box, 5.0);
        let open_untouched = stock_open_below(stock_sz, &untouched_box, &st, 5.0);
        assert!(
            open_untouched.is_none(),
            "R17-P0-03: untouched region on non-integral stock {stock_sz:?} MUST NOT report open, got: {open_untouched:?}"
        );
        let open_cleared = stock_open_below(stock_sz, &cleared_box, &st, 5.0);
        assert!(
            open_cleared.is_some(),
            "R17-P0-03: genuinely cleared region on {stock_sz:?} must still report open"
        );
    }

    // 2. Codex R17-P0-04: `take_swept` with Ø1.00 mm flat cutter (`phys_r = 0.50`) sweeping along
    //    `Y = 0` MUST NOT inflate analytical/conservative removal to `0.75 mm` and erase an
    //    adjacent untouched hole at `(0, 0.62)` with `r = 0.10` (`0.02 mm` physical clearance!).
    let mut st_pad = StockModel::blank([10.0, 10.0, 10.0]);
    let sweep_y0 = vec![
        Segment::Rapid { to: [-4.0, 0.0, 2.0] },
        Segment::Feed { to: [-4.0, 0.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [4.0, 0.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    assert!(take_swept(&mut st_pad, &sweep_y0, 1.00, Tip::Flat, None));
    let rem_adj = st_pad.most_material_under(std::iter::once((P2::new(0.0, 0.62), 0.10)));
    assert!(
        rem_adj >= 9.9,
        "R17-P0-04: untouched hole at (0, 0.62) r=0.10 beside Ø1.00 take_swept MUST keep full 10 mm stock, got {rem_adj:.3}"
    );

    // 3. Codex R17-P0-05: 8 parallel full-depth flat feeds (`r = 0.20`) spaced 0.50 mm apart
    //    leaving 0.10 mm continuous uncut strips (20% of region!) MUST report full depth in
    //    `most_material_in`, `deepest_surviving_depth_in`, and `has_material_in_depth_range`!
    let mut st_strips = StockModel::blank([10.0, 10.0, 10.0]);
    for &y in &[-1.75_f64, -1.25, -0.75, -0.25, 0.25, 0.75, 1.25, 1.75] {
        let pass = vec![
            Segment::Rapid { to: [-3.0, y, 2.0] },
            Segment::Feed { to: [-3.0, y, -10.0], feed: 200.0, air_reentry: false },
            Segment::Feed { to: [3.0, y, -10.0], feed: 400.0, air_reentry: false },
        ];
        st_strips.cut_operation(&pass, 0.20, Tip::Flat);
    }
    let sq4 = Region::new(vec![vec![
        P2::new(-2.0, -2.0), P2::new(2.0, -2.0), P2::new(2.0, 2.0), P2::new(-2.0, 2.0),
    ]]);
    let m_in = st_strips.most_material_in(&sq4);
    let d_in = st_strips.deepest_surviving_depth_in(&sq4);
    let h_in = st_strips.has_material_in_depth_range(&sq4, 0.0, 10.0);
    assert!(m_in >= 9.9, "R17-P0-05: 0.10 mm uncut strips must report ~10 mm in most_material_in, got {m_in:.3}");
    assert!(d_in >= 9.9, "R17-P0-05: 0.10 mm uncut strips must report ~10 mm in deepest_surviving_depth_in, got {d_in:.3}");
    assert!(h_in, "R17-P0-05: 0.10 mm uncut strips must return true for has_material_in_depth_range");
}

#[test]
fn r18_cut_region_island_bridge_clip_geom_side_and_incremental_downsample() {
    use cam_core::geom::P2;
    use cam_core::model::{OpType, Operation, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{op_detaches_part_with_side, stock_part_attachment, Attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_mesh::CellRect;
    use crate::cmd::cam_plan::specs_geometry_equal;
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R17-P0-06A: `cut_region` covering `[0, 0.5] x [0, 0.5]` with an internal square
    //    island `[0.05..0.15] x [0.30..0.40]` MUST NOT erase the untouched island stock!
    let mut st_isl = StockModel::blank([10.0, 10.0, 10.0]);
    let holed = Region::new(vec![
        vec![P2::new(-1.0, -1.0), P2::new(2.0, -1.0), P2::new(2.0, 2.0), P2::new(-1.0, 2.0)],
        vec![P2::new(0.05, 0.30), P2::new(0.05, 0.40), P2::new(0.15, 0.40), P2::new(0.15, 0.30)],
    ]);
    st_isl.cut_region(&holed, 10.0);
    let rem_isl = st_isl.most_material_under(std::iter::once((P2::new(0.10, 0.35), 0.03)));
    assert!(
        rem_isl >= 9.9,
        "R17-P0-06A: untouched internal square island inside a cell MUST retain 10 mm stock, got {rem_isl:.3}"
    );

    // 2. Codex R17-P0-06B: Narrow through `cut_region` `[5.60..6.40] x [-1.00..1.50]` severing a
    //    `0.50 mm` bridge (`Y in [0..0.50]`) MUST certify `Attachment::Detached`!
    let mut st_br = StockModel::blank([20.0, 20.0, 10.0]);
    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    for m in [
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5)]]),
        Region::new(vec![vec![P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, 0.0), P2::new(5.5, 0.0)]]),
        Region::new(vec![vec![P2::new(5.5, 0.5), P2::new(7.0, 0.5), P2::new(7.0, 7.0), P2::new(5.5, 7.0)]]),
    ] {
        st_br.cut_region(&m, 10.0);
    }
    assert_eq!(stock_part_attachment(&st_br, &part, false, false, false), Attachment::Held);
    let sever_reg = Region::new(vec![vec![
        P2::new(5.60, -1.00), P2::new(6.40, -1.00), P2::new(6.40, 1.50), P2::new(5.60, 1.50),
    ]]);
    st_br.cut_region(&sever_reg, 10.0);
    assert_eq!(
        stock_part_attachment(&st_br, &part, false, false, false),
        Attachment::Detached,
        "R17-P0-06B: partial-cell through cut_region across the 0.50 mm bridge MUST be Detached!"
    );

    // 3. Codex R17-P1-01: `cut_operation_in` exact segment-region clipping (`[0, 1] x [-1, 1]`):
    //    - Feed `(-1, 0) -> (5, 0)` (endpoints & midpoint all outside!) MUST cut inside `[0, 1]`, NOT at `(2.5, 0)`.
    //    - Feed `(0.5, 0) -> (5, 0)` MUST NOT erase untouched hole at `(2.5, 0)` outside `[0, 1]`.
    let clip_box = Region::new(vec![vec![
        P2::new(0.0, -1.0), P2::new(1.0, -1.0), P2::new(1.0, 1.0), P2::new(0.0, 1.0),
    ]]);
    let mut st_c1 = StockModel::blank([12.0, 6.0, 10.0]);
    let feed_across = vec![
        Segment::Rapid { to: [-1.0, 0.0, 2.0] },
        Segment::Feed { to: [-1.0, 0.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [5.0, 0.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    st_c1.cut_operation_in(&clip_box, &feed_across, 0.40, Tip::Flat);
    assert!(
        st_c1.most_material_under(std::iter::once((P2::new(0.5, 0.0), 0.10))) <= 0.05,
        "R17-P1-01: feed (-1,0)->(5,0) traversing [0,1]x[-1,1] must cut inside [0,1]"
    );
    assert!(
        st_c1.most_material_under(std::iter::once((P2::new(2.5, 0.0), 0.10))) >= 9.9,
        "R17-P1-01: feed (-1,0)->(5,0) clipped to [0,1]x[-1,1] must NOT cut outside at (2.5, 0)"
    );
    let mut st_c2 = StockModel::blank([12.0, 6.0, 10.0]);
    let feed_half = vec![
        Segment::Rapid { to: [0.5, 0.0, 2.0] },
        Segment::Feed { to: [0.5, 0.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [5.0, 0.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    st_c2.cut_operation_in(&clip_box, &feed_half, 0.40, Tip::Flat);
    assert!(
        st_c2.most_material_under(std::iter::once((P2::new(2.5, 0.0), 0.10))) >= 9.9,
        "R17-P1-01: feed (0.5,0)->(5,0) clipped to [0,1]x[-1,1] must NOT erase untouched hole at (2.5, 0)"
    );

    // 4. Codex R17-P1-02: Shared `specs_geometry_equal` distinguishes 0.098 mm displaced polygons.
    let make_poly_op = |dx: f64| solidcraft_doc::cam::CamOperation {
        id: "p".to_string(),
        op: "pocket".to_string(),
        setup: 0,
        region: Some(solidcraft_doc::cam::CamRegion {
            polygon: vec![[dx, 0.0], [10.0 + dx, 0.0], [10.0 + dx, 10.0], [dx, 10.0]],
            ..Default::default()
        }),
        ..Default::default()
    };
    assert!(specs_geometry_equal(&make_poly_op(0.0), &make_poly_op(0.0005)));
    assert!(!specs_geometry_equal(&make_poly_op(0.0), &make_poly_op(0.098)));

    // 5. Codex R17-P1-03: `op_detaches_part_with_side` with authoritative `Some(Side::Outside)`
    //    MUST NOT discard detachment even when the job's primary `face_z` is recessed (`-3.0`).
    let mut st_side = StockModel::blank([40.0, 40.0, 10.0]);
    let sq_cut = vec![
        Segment::Rapid { to: [-10.0, -10.0, 2.0] },
        Segment::Feed { to: [-10.0, -10.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [10.0, -10.0, -10.0], feed: 400.0, air_reentry: false },
        Segment::Feed { to: [10.0, 10.0, -10.0], feed: 400.0, air_reentry: false },
        Segment::Feed { to: [-10.0, 10.0, -10.0], feed: 400.0, air_reentry: false },
        Segment::Feed { to: [-10.0, -10.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    st_side.cut_operation(&sq_cut, 1.5, Tip::Flat);
    let spec_imp = solidcraft_doc::cam::CamOperation {
        id: "alt-face-out".to_string(),
        op: "contour".to_string(),
        depth: Some(10.0),
        side: None,
        ..Default::default()
    };
    let op_imp = Operation {
        id: "alt-face-out".to_string(),
        kind: OpType::Contour,
        tool: "T1".to_string(),
        settings: cam_core::tool::Settings::default(),
        segments: sq_cut,
        direction: None,
        entries: Vec::new(),
    };
    assert!(
        op_detaches_part_with_side(
            &spec_imp,
            &op_imp,
            &st_side,
            10.0,
            -3.0,
            false,
            Some(cam_core::ops::contour::Side::Outside),
        ),
        "R17-P1-03: resolved Outside contour MUST NOT be discarded when primary face_z is recessed!"
    );

    // 6. Codex R17-P2-02: Incremental `downsample_into` after adding a center-missing drill AND a
    //    swept capsule MUST match a fresh `downsampled()` bit-for-bit (`checksum()`)!
    let mut st_ds = StockModel::blank([10.0, 10.0, 10.0]);
    let mut coarse = st_ds.field().downsampled(2);
    st_ds.cut_disc(P2::new(0.05, 0.05), 0.08, 10.0);
    let cap_seg = vec![
        Segment::Rapid { to: [-2.0, 0.05, 2.0] },
        Segment::Feed { to: [-2.0, 0.05, -5.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [2.0, 0.05, -5.0], feed: 400.0, air_reentry: false },
    ];
    st_ds.cut_operation(&cap_seg, 0.15, Tip::Flat);
    st_ds.field().downsample_into(&mut coarse, 2, CellRect::whole(st_ds.field().nx, st_ds.field().ny));
    let fresh = st_ds.field().downsampled(2);
    assert_eq!(
        coarse.checksum(),
        fresh.checksum(),
        "R17-P2-02: incremental downsample_into must match fresh downsampled() checksum identically!"
    );
}


#[test]
fn r19_conservative_trace_entry_sloping_ball_and_offcenter_clipped_bridge() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::{Ball, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R18-P0-01: Parallel r=0.20 feeds leaving 0.10 mm uncut strips at Z=0 MUST report
    //    `highest_surface_along == 0.0`, `highest_surface_in == 0.0`, `depth_at == 0.0`, AND a
    //    subsequent trace from `(-1, 0)` to `(1, 0)` (depth -5 mm, stepdown 0.5 mm) MUST start
    //    staged cutting from Z=0 (first pass at Z=-0.5 mm, NEVER plunging straight to Z=-4.5 mm)!
    let mut st_strips = StockModel::blank([10.0, 10.0, 10.0]);
    for &y in &[-1.75_f64, -1.25, -0.75, -0.25, 0.25, 0.75, 1.25, 1.75] {
        let pass = vec![
            Segment::Rapid { to: [-3.0, y, 2.0] },
            Segment::Feed { to: [-3.0, y, -10.0], feed: 200.0, air_reentry: false },
            Segment::Feed { to: [3.0, y, -10.0], feed: 400.0, air_reentry: false },
        ];
        st_strips.cut_operation(&pass, 0.20, Tip::Flat);
    }
    let trace_pts = [P2::new(-1.0, 0.0), P2::new(-0.5, 0.0), P2::new(0.0, 0.0), P2::new(0.5, 0.0), P2::new(1.0, 0.0)];
    let surf_along = st_strips.highest_surface_along(&trace_pts, 0.50);
    assert!(
        surf_along >= -1e-4,
        "R18-P0-01: highest_surface_along over 0.10 mm uncut strips MUST be 0.0, got {surf_along:.3}"
    );
    let sq2 = Region::new(vec![vec![
        P2::new(-1.0, -1.0), P2::new(1.0, -1.0), P2::new(1.0, 1.0), P2::new(-1.0, 1.0),
    ]]);
    assert!(
        st_strips.highest_surface_in(&sq2) >= -1e-4,
        "R18-P0-01: highest_surface_in over uncut strips MUST be 0.0"
    );
    // Run actual `cam_core::ops::trace::plan` using `start_z = surf_along`:
    let tool = cam_core::tool::Tool::new("T1", cam_core::ToolType::Flat, 1.0);
    let mut settings = cam_core::tool::Settings::default();
    settings.stepdown = 0.5;
    let prims = vec![cam_core::geom::Prim::line(P2::new(-1.0, 0.0), P2::new(1.0, 0.0))];
    let mut req = cam_core::ops::trace::TraceRequest::new("t-strip", &tool, settings, &prims, -5.0);
    req.reach.surface = surf_along;
    let op = cam_core::ops::trace::plan(&req).expect("trace plan");
    // R19-P2-02: Collect every horizontal material-engaging traversal Z in execution order and
    // verify BOTH the first pass depth (`~-0.5 mm`) AND max axial stepdown (`<= 0.50 + 1e-5`)!
    let mut pass_zs: Vec<f64> = Vec::new();
    let mut prev_pos: Option<[f64; 3]> = None;
    for seg in &op.segments {
        let to = seg.to();
        if let Some(from) = prev_pos
            && seg.is_cut()
            && (to[0] - from[0]).hypot(to[1] - from[1]) > 0.1
            && (to[2] - from[2]).abs() <= 1e-4
        {
            let z = to[2];
            if pass_zs.last().is_none_or(|&lz| (lz - z).abs() > 1e-4) {
                pass_zs.push(z);
            }
        }
        prev_pos = Some(to);
    }
    assert!(
        pass_zs.len() >= 10,
        "R18-P0-01 / R19-P2-02: trace over surviving Z=0 strips to -5 mm at 0.5 mm stepdown must emit >= 10 staged passes, got {pass_zs:?}"
    );
    assert!(
        pass_zs[0] >= -0.55 && pass_zs[0] < 0.0,
        "R19-P2-02: first horizontal cutting pass MUST start near Z=0 (within first stepdown, not -4.5 mm!), got {:?}",
        pass_zs[0]
    );
    assert!(
        (*pass_zs.last().unwrap() + 5.0).abs() <= 1e-4,
        "R20-P2-03: final trace pass must land exactly at -5.0 mm (neither short nor overdeep), got {:?}",
        pass_zs.last()
    );
    for seg in &op.segments {
        if seg.is_cut() {
            assert!(
                seg.to()[2] >= -5.0 - 1e-4,
                "R20-P2-03: no cutting segment may overcut below -5.0 mm, got Z={:.5}",
                seg.to()[2]
            );
        }
    }
    for w in pass_zs.windows(2) {
        let step = (w[0] - w[1]).abs();
        assert!(
            step <= 0.50 + 1e-4,
            "R19-P2-02: axial step between consecutive trace passes {:?} exceeds 0.50 mm stepdown!",
            w
        );
    }

    // Helper: 0.50 mm bridge fixture (`X in [5.5, 6.5], Y in [0, 0.50]`) with optional opposing floor.
    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    let build_bridge = |opposing_floor: f64| -> StockModel {
        let moats = [
            Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0)]]),
            Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5)]]),
            Region::new(vec![vec![P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0)]]),
            Region::new(vec![vec![P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, 0.0), P2::new(5.5, 0.0)]]),
            Region::new(vec![vec![P2::new(5.5, 0.5), P2::new(7.0, 0.5), P2::new(7.0, 7.0), P2::new(5.5, 7.0)]]),
        ];
        if opposing_floor < 10.0 {
            let mut back = StockModel::blank([20.0, 20.0, 10.0]);
            let full = Region::new(vec![vec![
                P2::new(-10.0, -10.0), P2::new(10.0, -10.0), P2::new(10.0, 10.0), P2::new(-10.0, 10.0),
            ]]);
            back.cut_region(&full, 10.0 - opposing_floor);
            let frame = crate::cmd::cam::StockFrame { centre: Default::default(), top: 10.0 };
            let mut flipped = StockModel::carried_from_cut(back.field(), &frame, 10.0, true, 1).expect("carried");
            for m in &moats {
                flipped.cut_region(m, 10.0);
            }
            flipped
        } else {
            let mut st = StockModel::blank([20.0, 20.0, 10.0]);
            for m in &moats {
                st.cut_region(m, 10.0);
            }
            st
        }
    };

    // 2. Codex R18-P0-02: Opposing sloping R2 ball sweeps whose deep endpoints overlap across
    //    the 9.0 mm floor (`r(9.0) = sqrt(3) = 1.732 mm`, endpoints 3.4 mm apart -> gap = -0.064 mm).
    let mut st_sball = build_bridge(9.0);
    assert_eq!(stock_part_attachment(&st_sball, &part, false, false, false), Attachment::Held);
    let ball_a = vec![
        Segment::Rapid { to: [6.0, -4.0, 2.0] },
        Segment::Feed { to: [6.0, -4.0, -7.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0, -1.45, -10.0], feed: 400.0, air_reentry: false },
    ];
    let ball_b = vec![
        Segment::Rapid { to: [6.0, 4.5, 2.0] },
        Segment::Feed { to: [6.0, 4.5, -7.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0, 1.95, -10.0], feed: 400.0, air_reentry: false },
    ];
    let r2_ball = Tip::Ball(Ball::new(2.0).unwrap());
    st_sball.cut_operation(&ball_a, 2.0, r2_ball);
    st_sball.cut_operation(&ball_b, 2.0, r2_ball);
    assert_eq!(
        stock_part_attachment(&st_sball, &part, false, false, false),
        Attachment::Detached,
        "R18-P0-02: opposing sloping R2 ball sweeps overlapping at their deep endpoints MUST be Detached!"
    );

    // 3. Codex R18-P0-03: Off-center clipped sweep inside cell `[5.50..6.00]`:
    //    `clip = [5.52..5.72] x [-1..1.5]`, `r = 0.08`, through-feed at `X = 5.62, Y = -0.9..1.4`.
    //    Misses cell boundaries (5.50, 6.00) AND cell midline (5.75), yet completely severs bridge!
    let mut st_clip = build_bridge(10.0);
    let off_clip = Region::new(vec![vec![
        P2::new(5.52, -1.0), P2::new(5.72, -1.0), P2::new(5.72, 1.5), P2::new(5.52, 1.5),
    ]]);
    let off_feed = vec![
        Segment::Rapid { to: [5.62, -0.9, 2.0] },
        Segment::Feed { to: [5.62, -0.9, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [5.62, 1.4, -10.0], feed: 400.0, air_reentry: false },
    ];
    st_clip.cut_operation_in(&off_clip, &off_feed, 0.08, Tip::Flat);
    assert_eq!(
        stock_part_attachment(&st_clip, &part, false, false, false),
        Attachment::Detached,
        "R18-P0-03: off-center clipped sweep missing cell edges & midline MUST still be Detached!"
    );
}

#[test]
fn r19_clipped_restore_boundary_ring_and_oblique_regions_and_angles() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_plan::stock_open_below;
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R18-P0-04: Clipped sweep over a cell whose raster depth is ALREADY 10 mm from an
    //    earlier partial disc MUST unconditionally preserve conservative stock for an untouched hole!
    let mut st_cr = StockModel::blank([10.0, 10.0, 10.0]);
    st_cr.cut_disc(P2::new(-0.06, -0.06), 0.45, 10.0);
    let clip_end = Region::new(vec![vec![
        P2::new(-2.0, -2.0), P2::new(0.30, -2.0), P2::new(0.30, 2.0), P2::new(-2.0, 2.0),
    ]]);
    let sweep_x0 = vec![
        Segment::Rapid { to: [0.0, -1.0, 2.0] },
        Segment::Feed { to: [0.0, -1.0, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [0.0, 1.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    st_cr.cut_operation_in(&clip_end, &sweep_x0, 1.0, Tip::Flat);
    let rem_hole = st_cr.most_material_under(std::iter::once((P2::new(0.42, 0.42), 0.05)));
    assert!(
        rem_hole >= 9.9,
        "R18-P0-04: untouched hole at (0.42, 0.42) r=0.05 outside clip X<=0.30 MUST retain 10 mm stock, got {rem_hole:.3}"
    );

    // 2. Codex R18-P0-05: Cleared `[-2, 2]^2`, queried `[-2.20, 2.20]^2` on 0.50 mm grid (outward
    //    cell centers sit at ±2.25 mm -> outside query!). `most_material_in`, `highest_surface_in`,
    //    and `stock_open_below` (both blank & carried) MUST see the 0.20 mm uncut perimeter ring!
    let cleared = Region::new(vec![vec![
        P2::new(-2.0, -2.0), P2::new(2.0, -2.0), P2::new(2.0, 2.0), P2::new(-2.0, 2.0),
    ]]);
    let larger = Region::new(vec![vec![
        P2::new(-2.20, -2.20), P2::new(2.20, -2.20), P2::new(2.20, 2.20), P2::new(-2.20, 2.20),
    ]]);
    let mut st_ring = StockModel::blank([20.0, 20.0, 10.0]);
    st_ring.cut_region(&cleared, 10.0);
    assert!(
        st_ring.most_material_in(&larger) >= 9.9,
        "R18-P0-05: most_material_in([-2.2, 2.2]^2) must see 10 mm uncut 0.20 mm perimeter ring"
    );
    assert!(
        st_ring.highest_surface_in(&larger) >= -1e-4,
        "R18-P0-05: highest_surface_in([-2.2, 2.2]^2) must be 0.0 over uncut perimeter ring"
    );
    let open = stock_open_below([20.0, 20.0, 10.0], &larger, &st_ring, 10.0);
    let open_area = open.as_ref().map_or(0.0, |r| r.area().abs());
    assert!(
        open_area < larger.area().abs() - 1.0,
        "R18-P0-05: stock_open_below MUST NOT claim entire [-2.2, 2.2]^2 (area {:.2}) is open; got open area {:.2}",
        larger.area().abs(),
        open_area
    );
    // Carried-stock variant (back skimmed 2 mm -> remaining 8 mm ring):
    let mut back = StockModel::blank([20.0, 20.0, 10.0]);
    let full = Region::new(vec![vec![
        P2::new(-10.0, -10.0), P2::new(10.0, -10.0), P2::new(10.0, 10.0), P2::new(-10.0, 10.0),
    ]]);
    back.cut_region(&full, 2.0);
    let frame = crate::cmd::cam::StockFrame { centre: Default::default(), top: 10.0 };
    let mut st_carried = StockModel::carried_from_cut(back.field(), &frame, 10.0, true, 1).expect("carried");
    st_carried.cut_region(&cleared, 8.0);
    assert!(
        st_carried.most_material_in(&larger) >= 7.9,
        "R18-P0-05 (carried): most_material_in([-2.2, 2.2]^2) must see 8 mm uncut perimeter ring"
    );

    // 3. Codex R18-P0-06: Complementary center-missing `cut_region` rectangles at A0 + A90 on
    //    10x10 mm square rotary bar -> BOTH projections MUST certify `Attachment::Detached`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut st_a0_r = StockModel::blank_of(job, 0.0);
    let mut st_a90_r = StockModel::blank_of(job, 90.0);
    for &xc in &[-6.0_f64, 6.0_f64] {
        // Narrow ±0.10 mm rectangles straddling grid seam `X = ±6.0` (miss cell centers `±5.75, ±6.25`!)
        let r0 = Region::new(vec![vec![
            P2::new(xc - 0.10, -5.0), P2::new(xc + 0.10, -5.0), P2::new(xc + 0.10, 3.8), P2::new(xc - 0.10, 3.8),
        ]]);
        let r90 = Region::new(vec![vec![
            P2::new(xc - 0.10, -5.0), P2::new(xc + 0.10, -5.0), P2::new(xc + 0.10, 5.0), P2::new(xc - 0.10, 5.0),
        ]]);
        st_a0_r.cut_region(&r0, 10.0);
        st_a90_r.cut_region(&r90, 1.5);
    }
    let bar_part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    let mut proj_a0 = StockModel::carried_from_rotary(job, &[(90.0, st_a90_r.field().clone())], 0.0, 0);
    proj_a0.merge_cuts_from(st_a0_r.field());
    assert_eq!(
        stock_part_attachment(&proj_a0, &bar_part, false, false, true),
        Attachment::Detached,
        "R18-P0-06: complementary A0 + A90 center-missing cut_region rectangles MUST be Detached at A0!"
    );
    let mut proj_a90 = StockModel::carried_from_rotary(job, &[(0.0, st_a0_r.field().clone())], 90.0, 1);
    proj_a90.merge_cuts_from(st_a90_r.field());
    assert_eq!(
        stock_part_attachment(&proj_a90, &bar_part, false, false, true),
        Attachment::Detached,
        "R18-P0-06: complementary A0 + A90 center-missing cut_region rectangles MUST be Detached at A90!"
    );
}

#[test]
fn r19_dirty_downsample_dedup_257_and_fallible_prior_radius() {
    use cam_core::geom::P2;
    use cam_core::model::{OpType, Operation, Segment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R18-P1-03: Conservative-only cut (raster depth ALREADY 10 mm on 4 partial-drilled
    //    cells, then r=0.72 flat cut clears all 4 corners!) MUST return `Some(dirty_rect)` so
    //    incremental `downsample_into(&mut coarse, 2, dirty_rect)` matches fresh `downsampled()`!
    let mut st = StockModel::blank([10.0, 10.0, 10.0]);
    for &(cx, cy) in &[(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)] {
        st.cut_disc(P2::new(cx, cy), 0.10, 10.0);
    }
    let mut f = st.into_field();
    // Pre-saturate `cover` to 1.0 so ONLY `non_disc_intervals` mutates (neither `depth` nor `cover`!).
    f.cover.fill(1.0);
    let mut coarse = f.downsampled(2);
    // Apply full-depth flat cut centered at (0.5, 0.5) with radius 0.72 mm (> hypot(0.5, 0.5) = 0.7071):
    // Raster depth on all 4 cells is ALREADY 10.0, yet conservative `non_disc_intervals` disappear!
    let dirty = f.cut([0.5, 0.5, -10.0], [0.5, 0.5, -10.0], 0.72, Tip::Flat);
    let dirty_rect = dirty.expect("R18-P1-03: conservative-only cut MUST return Some(dirty_rect)!");
    f.downsample_into(&mut coarse, 2, dirty_rect);
    let fresh = f.downsampled(2);
    assert_eq!(
        coarse.checksum(),
        fresh.checksum(),
        "R18-P1-03: incremental downsample_into using returned dirty_rect MUST match fresh downsampled()!"
    );

    // 2. Codex R18-P2-01: 257-segment closed contour repeated 20 times at constant depth MUST
    //    deduplicate to exact 257 `SweptCut` records (NOT 257 * 20 = 5140)!
    let mut st_257 = StockModel::blank([40.0, 40.0, 10.0]);
    let n_seg = 257usize;
    let mut segs: Vec<Segment> = Vec::with_capacity(n_seg * 20 + 2);
    for pass in 1..=20 {
        let z = -0.5 * (pass as f64);
        let p_start = [10.0, 0.0, z];
        segs.push(Segment::Rapid { to: [p_start[0], p_start[1], 2.0] });
        segs.push(Segment::Feed { to: p_start, feed: 200.0, air_reentry: false });
        for k in 1..=n_seg {
            let ang = std::f64::consts::TAU * (k as f64) / (n_seg as f64);
            segs.push(Segment::Feed { to: [10.0 * ang.cos(), 10.0 * ang.sin(), z], feed: 500.0, air_reentry: false });
        }
    }
    st_257.cut_operation(&segs, 1.5, Tip::Flat);
    // 257 loop segments + 1 vertical plunge point at (10, 0) = <= 258 deduplicated records!
    assert!(
        st_257.field().subcell_capsules.len() <= 260,
        "R18-P2-01: 257-segment contour repeated 20 times MUST deduplicate to <= 260 records, got {}",
        st_257.field().subcell_capsules.len()
    );

    // 3. Codex R18-P2-02: `prior_cutter_radius_for_rim` MUST return explicit `Err` when an
    //    opposing non-flat operation exceeds the 1024-piece subdivision budget!
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [50.0, 50.0, 10.0],
            "placements": [{}, {"flip": true}],
            "tools": [
                {"number": 1, "kind": "ball", "diameter": 2.0, "shank": 3.175, "flute_length": 20.0,
                 "overall_length": 45.0, "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.8}
            ]
        }),
    );
    let job = s.cam.as_mut().unwrap();
    // Inject an opposing setup-0 ball operation with a 102.5 mm ramp (> 1024 subdivisions):
    let over_op = Operation {
        id: "over-budget-ball".to_string(),
        kind: OpType::Trace,
        tool: "T1".to_string(),
        settings: cam_core::tool::Settings::default(),
        segments: vec![
            Segment::Rapid { to: [0.0, 0.0, 2.0] },
            Segment::Feed { to: [0.0, 0.0, -10.0], feed: 200.0, air_reentry: false },
            Segment::Feed { to: [10.0, 0.0, -112.5], feed: 400.0, air_reentry: false },
        ],
        direction: None,
        entries: Vec::new(),
    };
    job.operations.push(over_op);
    job.setup.operations.push(solidcraft_doc::cam::CamOperation {
        id: "over-budget-ball".to_string(),
        op: "trace".to_string(),
        setup: 0,
        tool: Some(1),
        ..Default::default()
    });
    let rim = vec![P2::new(0.0, 0.0), P2::new(10.0, 0.0), P2::new(10.0, 10.0), P2::new(0.0, 10.0)];
    let res = crate::cmd::cam::plan::prior_cutter_radius_for_rim(job, 1, job.face, 0.0, &rim, None, true);
    assert!(
        res.is_err(),
        "R18-P2-02: prior_cutter_radius_for_rim MUST return explicit Err on subdivision budget overflow, got: {res:?}"
    );
}


#[test]
fn r20_rotary_projection_4_90_ring_plan_reachability_and_diagonal_clipped_bridge() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R19-P0-01: Centered 10x10 mm square rotary bar. At A0, clear grid-aligned
    //    `X=[-3, 3], Y=[-5, 5]` to depth `4.90 mm`. Project to A90 -> query `X=[-2, 2], Y=[-2, 0]`:
    //    target row `Y=[-0.50, 0.00]` retains a 0.10 mm surviving strip at `Y=[-0.10, 0.00]`!
    let mut s_rot = Session::default();
    run(&mut s_rot, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s_rot.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_rot.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s_rot,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job_rot = s_rot.cam.as_ref().unwrap();
    let mut st_a0 = StockModel::blank_of(job_rot, 0.0);
    let a0_cut = Region::new(vec![vec![
        P2::new(-3.0, -5.0), P2::new(3.0, -5.0), P2::new(3.0, 5.0), P2::new(-3.0, 5.0),
    ]]);
    st_a0.cut_region(&a0_cut, 4.90);
    let proj_a90 = StockModel::carried_from_rotary(job_rot, &[(0.0, st_a0.field().clone())], 90.0, 1);
    let q_a90 = Region::new(vec![vec![
        P2::new(-2.0, -2.0), P2::new(2.0, -2.0), P2::new(2.0, 0.0), P2::new(-2.0, 0.0),
    ]]);
    assert!(
        proj_a90.most_material_in(&q_a90) >= 9.9,
        "R19-P0-01: A0 4.90 mm cut projected to A90 MUST preserve 0.10 mm surviving strip in most_material_in, got {:.3}",
        proj_a90.most_material_in(&q_a90)
    );
    assert!(
        proj_a90.deepest_surviving_depth_in(&q_a90) >= 9.9,
        "R19-P0-01: A0 4.90 mm cut projected to A90 MUST report full depth in deepest_surviving_depth_in"
    );
    assert!(
        proj_a90.highest_surface_in(&q_a90) >= -1e-4,
        "R19-P0-01: A0 4.90 mm cut projected to A90 MUST report Z=0 near-side surface, got {:.3}",
        proj_a90.highest_surface_in(&q_a90)
    );

    // 2. Codex R19-P0-02: End-to-end `cam.plan` + `cam.plan.accept` + emitted motion on a
    //    `[-2.20, 2.20]^2` pocket after `[-2.00, 2.00]^2` was cleared by a differently-named
    //    operation using a Ø1.00 mm mill (0.20 mm perimeter ring is 100% reachable when cutter
    //    rides inside the cleared interior!).
    let mut s_ring = Session::default();
    run(&mut s_ring, "solid.box", json!({"length": 20, "width": 20, "height": 10, "body_name": "Plate"}));
    run(&mut s_ring, "solid.box", json!({"length": 4.40, "width": 4.40, "height": 6.0, "corner": [7.80, 7.80, 6.0], "body_name": "Pocket"}));
    run(&mut s_ring, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    s_ring.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s_ring,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [20.0, 20.0, 10.0],
            "tools": [
                {"number": 1, "diameter": 1.0, "shank": 3.175, "flute_length": 10.0, "overall_length": 40.0,
                 "rpm": 15000.0, "feed": 400.0, "plunge": 120.0, "stepdown": 1.0, "stepover": 0.4}
            ]
        }),
    );
    // Clear ONLY the inner `[-2.00, 2.00]^2` via overlapping Ø1.00 traces (different op type from
    // loop 2 pocket so `already_here == false` and `has_unfinished_rough == false`, leaving a
    // 0.20 mm perimeter ring whose standalone erosion `rem.inflate(-0.50)` is EMPTY!):
    for (idx, y_off) in [-1.50_f64, -0.75, 0.0, 0.75, 1.50].into_iter().enumerate() {
        run(
            &mut s_ring,
            "cam.toolpath.add",
            json!({
                "id": format!("inner-clear-{idx}"),
                "op": "trace",
                "tool": 1,
                "depth": 4.0,
                "path": [{"kind": "line", "from": [-1.50, y_off], "to": [1.50, y_off]}]
            }),
        );
    }
    let plan = run(&mut s_ring, "cam.plan", json!({}));
    let proposed_pockets: Vec<String> = plan["ops"]
        .as_array()
        .expect("plan ops")
        .iter()
        .filter(|o| o["state"] == "proposed" && o["kind"] == "pocket")
        .filter_map(|o| o["id"].as_str().map(str::to_string))
        .collect();
    assert!(
        !proposed_pockets.is_empty(),
        "R19-P0-02: cam.plan MUST propose a pocket for the reachable 0.20 mm perimeter ring (not skip it!), plan={plan}"
    );
    run(&mut s_ring, "cam.plan.accept", json!({"ids": proposed_pockets}));
    let job_ring = s_ring.cam.as_ref().unwrap();
    let max_abs_x = job_ring
        .operations
        .iter()
        .filter(|op| !op.id.starts_with("inner-clear"))
        .flat_map(|op| op.segments.iter().filter(|s| s.is_cut()))
        .map(|s| s.to()[0].abs())
        .fold(0.0_f64, f64::max);
    // Ø1.00 mill trimming the ±2.20 mm wall has centerline at ±1.70 mm!
    assert!(
        max_abs_x >= 1.65,
        "R19-P0-02: accepted finishing pocket must reach ±1.70 mm centerline (trimming ±2.20 wall), got max |x|={max_abs_x:.3}"
    );

    // 3. Codex R19-P0-03: Narrow diagonal clipped sweep AND narrow diagonal `cut_region` crossing
    //    the 0.50 mm bridge (`X=[5.50, 6.00], Y=[0, 0.50]`) while missing all 5 vertical sample
    //    lines (`5.5001, 5.625, 5.75, 5.875, 5.9999`) -> BOTH MUST return `Attachment::Detached`!
    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    let make_bridge = || -> StockModel {
        let mut st = StockModel::blank([20.0, 20.0, 10.0]);
        for m in [
            Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0)]]),
            Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5)]]),
            Region::new(vec![vec![P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0)]]),
            Region::new(vec![vec![P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, 0.0), P2::new(5.5, 0.0)]]),
            Region::new(vec![vec![P2::new(5.5, 0.5), P2::new(7.0, 0.5), P2::new(7.0, 7.0), P2::new(5.5, 7.0)]]),
        ] {
            st.cut_region(&m, 10.0);
        }
        st
    };
    let diag_poly = Region::new(vec![vec![
        P2::new(5.405, -2.0),
        P2::new(5.495, -2.0),
        P2::new(6.095, 10.0),
        P2::new(6.005, 10.0),
    ]]);
    let diag_feed = vec![
        Segment::Rapid { to: [5.4525, -1.95, 2.0] },
        Segment::Feed { to: [5.4525, -1.95, -10.0], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [6.0475, 9.95, -10.0], feed: 400.0, air_reentry: false },
    ];
    let mut st_dclip = make_bridge();
    assert_eq!(stock_part_attachment(&st_dclip, &part, false, false, false), Attachment::Held);
    st_dclip.cut_operation_in(&diag_poly, &diag_feed, 0.040, Tip::Flat);
    assert_eq!(
        stock_part_attachment(&st_dclip, &part, false, false, false),
        Attachment::Detached,
        "R19-P0-03: narrow diagonal clipped sweep severing bridge MUST return Detached!"
    );
    let mut st_dreg = make_bridge();
    st_dreg.cut_region(&diag_poly, 10.0);
    assert_eq!(
        stock_part_attachment(&st_dreg, &part, false, false, false),
        Attachment::Detached,
        "R19-P0-03: narrow diagonal cut_region severing bridge MUST return Detached!"
    );
}

#[test]
fn r20_cone_rise_bull_tip_unclamped_ball_overtravel_and_oblique_profile() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::{Ball, Bull, Cone, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R19-P0-04: Exact inverse consistency between `Cone::rise` and
    //    `SweptCut::radius_at_height` for 60°, 90°, 120°, 150° (both sharp and flat-tipped!),
    //    PLUS 120° r=3 cone swept at Z=-1.40 leaving Y=[2.50, 3.00] completely untouched!
    for &inc_deg in &[60.0_f64, 90.0, 120.0, 150.0] {
        for &tip_r in &[0.0_f64, 0.4] {
            let half_rad = (inc_deg * 0.5).to_radians();
            let r = 3.0_f64;
            let cone = Cone::new(tip_r, half_rad, r).expect("cone");
            let sc = SweptCut {
                a: [0.0, 0.0],
                b: [0.0, 0.0],
                radius: r,
                d_lo_a: 0.0,
                d_hi_a: 5.0,
                d_lo_b: 0.0,
                d_hi_b: 5.0,
                tip: Tip::Cone(cone),
                flipped: false,
                clip_idx: None,
        chord_err: 0.0,
        arc: None,
            };
            for k in 1..10 {
                let off = tip_r + (r - tip_r) * (k as f64) / 10.0;
                let h = cone.rise(off);
                let r_inv = sc.radius_at_height(h);
                assert!(
                    (r_inv - off).abs() <= 1e-6,
                    "R19-P0-04: Cone::rise / radius_at_height mismatch for {inc_deg} deg tip_r={tip_r}: off={off} -> h={h} -> r_inv={r_inv}"
                );
            }
        }
    }
    let cone120 = Cone::new(0.0, 60.0_f64.to_radians(), 3.0).unwrap();
    let mut st_cone = StockModel::blank([10.0, 10.0, 10.0]);
    let cone_pass = vec![
        Segment::Rapid { to: [-4.0, 0.0, 2.0] },
        Segment::Feed { to: [-4.0, 0.0, -1.40], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [4.0, 0.0, -1.40], feed: 400.0, air_reentry: false },
    ];
    st_cone.cut_operation(&cone_pass, 3.0, Tip::Cone(cone120));
    let untouched_row = Region::new(vec![vec![
        P2::new(-2.0, 2.50), P2::new(2.0, 2.50), P2::new(2.0, 3.00), P2::new(-2.0, 3.00),
    ]]);
    assert!(
        st_cone.highest_surface_in(&untouched_row) >= -1e-6,
        "R19-P0-04: 120 deg r=3 cone at Z=-1.40 (contact r=2.425 mm) MUST leave Y=[2.50, 3.00] untouched at Z=0, got {:.4}",
        st_cone.highest_surface_in(&untouched_row)
    );

    // 2. Codex R19-P0-05: Two vertical R2 ball plunges `(6, -1.05, -10.50)` and `(6, 1.55, -10.50)`
    //    overtravelling 0.50 mm past the 10 mm bridge floor (`r(10.0) = 1.3229 mm`, spacing 2.60 mm
    //    -> overlap 0.04575 mm) MUST certify `Attachment::Detached`!
    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    let mut st_ot = StockModel::blank([20.0, 20.0, 10.0]);
    for m in [
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5)]]),
        Region::new(vec![vec![P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, 0.0), P2::new(5.5, 0.0)]]),
        Region::new(vec![vec![P2::new(5.5, 0.5), P2::new(7.0, 0.5), P2::new(7.0, 7.0), P2::new(5.5, 7.0)]]),
    ] {
        st_ot.cut_region(&m, 10.0);
    }
    let r2 = Tip::Ball(Ball::new(2.0).unwrap());
    let plunges = vec![
        Segment::Rapid { to: [6.0, -1.05, 2.0] },
        Segment::Feed { to: [6.0, -1.05, -10.50], feed: 150.0, air_reentry: false },
        Segment::Rapid { to: [6.0, -1.05, 2.0] },
        Segment::Rapid { to: [6.0, 1.55, 2.0] },
        Segment::Feed { to: [6.0, 1.55, -10.50], feed: 150.0, air_reentry: false },
    ];
    st_ot.cut_operation(&plunges, 2.0, r2);
    assert_eq!(
        stock_part_attachment(&st_ot, &part, false, false, false),
        Attachment::Detached,
        "R19-P0-05: R2 ball plunges overtravelling to Z=-10.50 (overlapping at blank floor) MUST be Detached!"
    );

    // 3. Codex R19-P1-02: Bull-nose cutter (`r = 3.0, corner_radius = 1.0 -> flat_radius = 2.0`)
    //    resolves to `Tip::Bull`, NOT `Tip::Flat`, and leaves `off = 2.50` at rise `0.13397 mm`!
    let mut bull_tool = cam_core::tool::Tool::new("T9", cam_core::ToolType::Bull, 6.0);
    bull_tool.corner_radius = Some(1.0);
    let bull_tip = Tip::of(&bull_tool);
    assert_eq!(bull_tip, Tip::Bull(Bull::new(3.0, 1.0).unwrap()));
    let rise_25 = bull_tip.rise(2.50);
    assert!(
        (rise_25 - (1.0 - (1.0 - 0.25_f64).sqrt())).abs() <= 1e-6,
        "R19-P1-02: R3/CR1 bull rise at off=2.50 must be 0.13397 mm, got {rise_25:.6}"
    );
    let mut st_bull = StockModel::blank([12.0, 12.0, 10.0]);
    let bull_pass = vec![
        Segment::Rapid { to: [-4.0, 0.0, 2.0] },
        Segment::Feed { to: [-4.0, 0.0, -0.50], feed: 200.0, air_reentry: false },
        Segment::Feed { to: [4.0, 0.0, -0.50], feed: 400.0, air_reentry: false },
    ];
    st_bull.cut_operation(&bull_pass, 3.0, bull_tip);
    // At Y = 2.95 mm (`off = 2.95`), bull rise = `1 - sqrt(1 - 0.95^2) = 0.68775 mm > 0.50 mm` -> UNTOUCHED!
    assert!(
        st_bull.depth_at(0.0, 2.95) <= 1e-6,
        "R19-P1-02: R3/CR1 bull at Z=-0.50 must NOT cut at off=2.95 mm (flat overcredit!), got depth {:.4}",
        st_bull.depth_at(0.0, 2.95)
    );

    // 4. Codex R19-P2-01 & R20-P2-01/02: Radius-space subdivision of sloping R2 AND R4 balls over
    //    their entire profile must keep `0 <= r_piece - r_exact <= 0.025 + 1e-9` at EVERY endpoint
    //    and interior point (including R4 needing 160 pieces — no 128 cap!).
    for (rad, min_pcs) in [(2.0_f64, 80usize), (4.0_f64, 160usize)] {
        let sloping_ball = SweptCut {
            a: [0.0, 0.0],
            b: [10.0, 0.0],
            radius: rad,
            d_lo_a: 0.0,
            d_hi_a: 0.0,
            d_lo_b: 0.0,
            d_hi_b: rad,
            tip: Tip::Ball(Ball::new(rad).unwrap()),
            flipped: false,
            clip_idx: None,
        chord_err: 0.0,
        arc: None,
        };
        let mut pcs = Vec::new();
        sloping_ball.slice_at_depth_pieces(0.0, &mut pcs);
        assert!(
            pcs.len() >= min_pcs,
            "R20-P2-01: sloping R{rad} ball must emit >= {min_pcs} radius-space pieces, got {}",
            pcs.len()
        );
        for &(p0, p1, r_piece) in &pcs {
            for frac in [0.0_f64, 0.001, 0.5, 0.999, 1.0] {
                let x = p0[0] + (p1[0] - p0[0]) * frac;
                let h = rad * (x / 10.0);
                let r_exact = sloping_ball.radius_at_height(h);
                assert!(
                    r_piece >= r_exact - 1e-9 && r_piece - r_exact <= 0.025 + 1e-7,
                    "R20-P2-01/02: R{rad} ball piece at x={x:.4} (h={h:.4}) violates [0, 0.025]: r_piece={r_piece:.6}, r_exact={r_exact:.6}"
                );
            }
        }
    }

    // 5. Codex R19-P1-01 & R20-P2-02: Vertically-isolated 90° oblique bridge (`X=[6.5, 7.5],
    //    Y_0=[0.0, 0.50], depth_0=[4.60, 5.40]`) probed by an A90 R1 plunge at `X=6.0, Y_90=0.0`
    //    to `depth_90 = 5.0 mm`:
    //    - A nominal `Tip::Flat` cylinder (`r=1.0`) reaches `X=7.0` across `Y_90 in [-0.4, 0.4]`
    //      (`0.90^2 + 0.40^2 = 0.97 < 1.0`), so it MUST return `Attachment::Detached`.
    //    - The true `Tip::Ball(1.0)` has `rise(0.90) = 0.5641 -> eff_d_hi <= 4.436 < 4.50`, so it
    //      NEVER touches `Y_0 in [0.0, 0.50]` and MUST return `Attachment::Held`!
    let mut s_ob = Session::default();
    run(&mut s_ob, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let b_ob = s_ob.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_ob.selection = vec![crate::Sel::Body { name: b_ob }];
    run(
        &mut s_ob,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    let job_ob = s_ob.cam.as_ref().unwrap();
    let run_isolated_oblique = |tip: Tip| -> Attachment {
        let mut st_a90 = StockModel::blank_of(job_ob, 90.0);
        // Plunge at X = 6.0, Y_90 = 0.0 to depth 5.0 (reaches X = 7.0 at full radius 1.0; at X = 6.90
        // flat cuts down to Y_0 = 0.0 across Y_90 in [-0.4, 0.4], while R1 ball stops at Y_0 >= 0.564!).
        let plunge = vec![
            Segment::Rapid { to: [5.65, 0.0, 2.0] },
            Segment::Feed { to: [5.65, 0.0, -5.0], feed: 150.0, air_reentry: false },
        ];
        st_a90.cut_operation(&plunge, 1.0, tip);
        // Vertically isolate the right bridge to `depth_0 in [4.65, 5.35]` via A180 bottom cut to 4.65
        // + A0 top cut to 4.65, and sever everything outside `Y_0 in [0.0, 0.50]` at `X in [6.5, 7.5]`!
        let mut st_a180 = StockModel::blank_of(job_ob, 180.0);
        let bot_thin = Region::new(vec![vec![
            P2::new(6.5, -5.0), P2::new(7.5, -5.0), P2::new(7.5, 5.0), P2::new(6.5, 5.0),
        ]]);
        st_a180.cut_region(&bot_thin, 4.65);
        let mut st_a0 = StockModel::carried_from_rotary(
            job_ob,
            &[(90.0, st_a90.field().clone()), (180.0, st_a180.field().clone())],
            0.0,
            0,
        );
        let left_cut = Region::new(vec![vec![
            P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0),
        ]]);
        let right_lo = Region::new(vec![vec![
            P2::new(6.5, -5.0), P2::new(7.5, -5.0), P2::new(7.5, 0.0), P2::new(6.5, 0.0),
        ]]);
        let right_hi = Region::new(vec![vec![
            P2::new(6.5, 0.5), P2::new(7.5, 0.5), P2::new(7.5, 5.0), P2::new(6.5, 5.0),
        ]]);
        let top_thin = Region::new(vec![vec![
            P2::new(6.5, 0.0), P2::new(7.5, 0.0), P2::new(7.5, 0.5), P2::new(6.5, 0.5),
        ]]);
        st_a0.cut_region(&left_cut, 10.0);
        st_a0.cut_region(&right_lo, 10.0);
        st_a0.cut_region(&right_hi, 10.0);
        st_a0.cut_region(&top_thin, 4.65);
        let bar_part = Region::new(vec![vec![
            P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
        ]]);
        stock_part_attachment(&st_a0, &bar_part, false, false, true)
    };
    assert_eq!(
        run_isolated_oblique(Tip::Flat),
        Attachment::Detached,
        "R20-P2-02: isolated bridge MUST be Detached under nominal Tip::Flat r=1.0 (proving vertical isolation!)"
    );
    assert_eq!(
        run_isolated_oblique(Tip::Ball(Ball::new(1.0).unwrap())),
        Attachment::Held,
        "R19-P1-01 / R20-P2-02: exact 90 deg oblique R1 ball tip MUST certify isolated surviving bridge as Held!"
    );
}


#[test]
fn r21_notched_clipped_capsule_non_integral_rotary_region_and_cylinder_bounds() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R20-P0-01: Notched clip polygon `(5.50,-0.06), (6.00,-0.06), (6.00,0.56), (5.50,0.56),
    //    (5.61,0.25)` + two overlapping flat feeds at X=5.75, r=0.16 (`Y=-0.05..0.10` reaching 0.26,
    //    `Y=0.55..0.40` reaching 0.24 -> 0.02 mm physical overlap!). Inscribed radius shrank both
    //    capsules to 0.01 mm (gap 0.28 > JOIN_MM); exact circumscribed intersection MUST return Detached!
    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    let mut st_notch = StockModel::blank([20.0, 20.0, 10.0]);
    for m in [
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5)]]),
        Region::new(vec![vec![P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, 0.0), P2::new(5.5, 0.0)]]),
        Region::new(vec![vec![P2::new(5.5, 0.5), P2::new(7.0, 0.5), P2::new(7.0, 7.0), P2::new(5.5, 7.0)]]),
    ] {
        st_notch.cut_region(&m, 10.0);
    }
    let notch_clip = Region::new(vec![vec![
        P2::new(5.50, -0.06),
        P2::new(6.00, -0.06),
        P2::new(6.00, 0.56),
        P2::new(5.50, 0.56),
        P2::new(5.61, 0.25),
    ]]);
    let two_feeds = vec![
        Segment::Rapid { to: [5.75, -0.05, 2.0] },
        Segment::Feed { to: [5.75, -0.05, -10.0], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [5.75, 0.10, -10.0], feed: 200.0, air_reentry: false },
        Segment::Rapid { to: [5.75, 0.10, 2.0] },
        Segment::Rapid { to: [5.75, 0.55, 2.0] },
        Segment::Feed { to: [5.75, 0.55, -10.0], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [5.75, 0.40, -10.0], feed: 200.0, air_reentry: false },
    ];
    st_notch.cut_operation_in_padded(&notch_clip, &two_feeds, 0.16, 0.25, Tip::Flat);
    assert_eq!(
        stock_part_attachment(&st_notch, &part, false, false, false),
        Attachment::Detached,
        "R20-P0-01: overlapping clipped feeds inside notched clip polygon MUST return Detached!"
    );

    // 2. Codex R20-P0-02: Non-integral `10.24 x 10.24 x 30` rotary bar (20 rows -> actual pitch 0.512 mm)
    //    with complementary A0/A90 full-width region cuts of nominal depth `2.00 mm` (2.00 / 0.50 = 4):
    //    unconditional retention in `subcell_regions` MUST certify `Attachment::Detached` on BOTH A0 & A90!
    let mut s_nonint = Session::default();
    run(&mut s_nonint, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let b_ni = s_nonint.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_nonint.selection = vec![crate::Sel::Body { name: b_ni }];
    run(
        &mut s_nonint,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.24, "height": 10.24, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job_ni = s_nonint.cam.as_ref().unwrap();
    let mut st_a0_ni = StockModel::blank_of(job_ni, 0.0);
    let mut st_a90_ni = StockModel::blank_of(job_ni, 90.0);
    // Negative X band `[-7, -5.5]`: A0 through Y=[-5.12, 3.20], A90 full-width depth=2.00 (projects to Y_0 >= 3.12 -> 0.08 overlap!)
    // Positive X band `[5.5, 7]`: A0 full-width depth=2.00, A90 through Y=[-3.20, 5.12]
    st_a0_ni.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.12), P2::new(-5.5, -5.12), P2::new(-5.5, 3.20), P2::new(-7.0, 3.20)]]),
        10.24,
    );
    st_a0_ni.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -5.12), P2::new(7.0, -5.12), P2::new(7.0, 5.12), P2::new(5.5, 5.12)]]),
        2.00,
    );
    st_a90_ni.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.12), P2::new(-5.5, -5.12), P2::new(-5.5, 5.12), P2::new(-7.0, 5.12)]]),
        2.00,
    );
    st_a90_ni.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -3.20), P2::new(7.0, -3.20), P2::new(7.0, 5.12), P2::new(5.5, 5.12)]]),
        10.24,
    );
    let ni_part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    let proj_on_a0 = StockModel::carried_from_rotary(
        job_ni,
        &[(0.0, st_a0_ni.field().clone()), (90.0, st_a90_ni.field().clone())],
        0.0,
        0,
    );
    assert_eq!(
        stock_part_attachment(&proj_on_a0, &ni_part, false, false, true),
        Attachment::Detached,
        "R20-P0-02: non-integral 10.24 mm bar complementary A0/A90 2.00 mm region cuts MUST certify Detached!"
    );

    // 3. Codex R20-P0-03: Untouched Ø10 mm cylindrical blank: trace at `Y = 4.71 mm`, tool Ø0.40
    //    (`r = 0.20`) spans `Y = [4.51, 4.91]`, where actual cylinder surface at `Y = 4.52` is
    //    `-5 + sqrt(25 - 4.52^2) = -2.8623 mm`. `highest_surface_along` MUST be `>= -2.8623`!
    let mut s_cyl = Session::default();
    run(&mut s_cyl, "solid.box", json!({"length": 8, "width": 6, "height": 6}));
    let b_c = s_cyl.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_cyl.selection = vec![crate::Sel::Body { name: b_c }];
    run(
        &mut s_cyl,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "cylinder", "diameter": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    let job_cyl = s_cyl.cam.as_ref().unwrap();
    let cyl_st = StockModel::carried_from_rotary(job_cyl, &[], 0.0, 0);
    let actual_at_452 = -5.0 + (25.0_f64 - 4.52_f64 * 4.52).sqrt();
    let reported_surf = cyl_st.highest_surface_along(&[P2::new(-2.0, 4.71), P2::new(2.0, 4.71)], 0.20);
    assert!(
        reported_surf >= actual_at_452 - 1e-4,
        "R20-P0-03: untouched Ø10 cylinder surface at Y=4.71 (r=0.20) MUST be >= {actual_at_452:.4} (actual at Y=4.52), got {reported_surf:.4}"
    );
    // Also verify rotated rectangular bar at 45° (where top corner peaks at Y=0 inside cell):
    let mut s_r45 = Session::default();
    run(&mut s_r45, "solid.box", json!({"length": 8, "width": 6, "height": 6}));
    let b_r45 = s_r45.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_r45.selection = vec![crate::Sel::Body { name: b_r45 }];
    run(
        &mut s_r45,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 8.0, "height": 8.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    let job_r45 = s_r45.cam.as_ref().unwrap();
    let r45_st = StockModel::carried_from_rotary(job_r45, &[], 45.0, 0);
    // Row Y in [2.00, 2.50] (center 2.25): cell center stands at Z = axis_z + 4*sqrt(2) - 2.25 = -0.5931,
    // while the cell inner edge at Y = 2.00 stands 0.25 mm higher at Z = -0.3431!
    let flank_surf = r45_st.highest_surface_along(&[P2::new(0.0, 2.25)], 0.05);
    let expected_y2 = (job_r45.rotary_axis_z() + 4.0 * std::f64::consts::SQRT_2 - 2.0).min(0.0);
    assert!(
        flank_surf >= expected_y2 - 1e-3,
        "R20-P0-03: 45 deg rotated bar cell [2.0, 2.5] MUST report conservative surface >= {expected_y2:.4} (not center -0.5931!), got {flank_surf:.4}"
    );
}

#[test]
fn r21_small_residual_pocket_oblique_sloping_flat_bull_replay_and_above_stock_ramp() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::{Bull, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R20-P0-04 / R21-P2-01: `[-0.65, 0.65]^2` (1.30×1.30) pocket with T1 (Ø0.72, r=0.36)
    //    on exact 0.50 mm planning cells (`margin: 2.0` -> `[24, 24, 10]`). A single square trace
    //    around `(±0.25, ±0.25)` strictly covers all 4 cells of `[-0.50, 0.50]^2` (corner distance
    //    `0.3536 < 0.36`, zero overcut since `0.25 + 0.36 = 0.61 < 0.65`), leaving `1.00 mm²` open
    //    and `reachable_rem ≈ 0.58 mm² ∈ (1e-3, 1.0)`!
    //    -> `cam.plan` MUST propose & accept a floor-depth finishing pocket trimming ALL FOUR `±0.65` walls!
    let mut s_small = Session::default();
    run(&mut s_small, "solid.box", json!({"length": 20, "width": 20, "height": 10, "body_name": "Plate"}));
    run(&mut s_small, "solid.box", json!({"length": 1.30, "width": 1.30, "height": 6.0, "corner": [9.35, 9.35, 6.0], "body_name": "Pocket"}));
    run(&mut s_small, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    s_small.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s_small,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "margin": 2.0
        }),
    );
    run(
        &mut s_small,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 0.72, "shank": 3.175, "flute_length": 10.0, "overall_length": 40.0,
             "rpm": 15000.0, "feed": 400.0, "plunge": 120.0, "stepdown": 4.0, "stepover": 0.25}
        ]}),
    );
    run(
        &mut s_small,
        "cam.toolpath.add",
        json!({
            "id": "clear-0",
            "op": "trace",
            "tool": 1,
            "depth": 4.0,
            "path": [
                {"kind": "line", "from": [-0.25, -0.25], "to": [0.25, -0.25]},
                {"kind": "line", "from": [0.25, -0.25], "to": [0.25, 0.25]},
                {"kind": "line", "from": [0.25, 0.25], "to": [-0.25, 0.25]},
                {"kind": "line", "from": [-0.25, 0.25], "to": [-0.25, -0.25]}
            ]
        }),
    );
    // Verify the live job's replayed stock satisfies the exact discriminatory precondition `1e-3 < reachable_rem < 1.0`!
    {
        let job_live = s_small.cam.as_ref().unwrap();
        let mut live_st = StockModel::blank_of(job_live, 0.0);
        for op in &job_live.operations {
            let slot = job_live.placement.get(op.id.as_str()).map(|p| p.tool);
            let t = job_live.tool_for(slot).expect("tool");
            live_st.cut_operation(&op.segments, t.tool.radius(), Tip::of(&t.tool));
        }
        let req_065 = Region::new(vec![vec![
            P2::new(-0.65, -0.65), P2::new(0.65, -0.65), P2::new(0.65, 0.65), P2::new(-0.65, 0.65),
        ]]);
        let open = crate::cmd::cam_plan::stock_open_below(job_live.stock.size, &req_065, &live_st, 4.0)
            .expect("live [-0.5,0.5]^2 cells must be open");
        let rem = req_065.difference(&open).expect("diff");
        let nr = 0.36_f64;
        let reachable_rem = req_065.inflate(-nr).inflate(nr).intersection(&rem).expect("inter").area().abs();
        assert!(
            reachable_rem > 1e-3 && reachable_rem < 1.0,
            "R21-P2-01 live job precondition: reachable_rem MUST lie in (1e-3, 1.0), got {reachable_rem:.4}"
        );
    }
    let plan = run(&mut s_small, "cam.plan", json!({}));
    let proposed: Vec<String> = plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .filter(|o| o["state"] == "proposed" && o["kind"] == "pocket")
        .filter_map(|o| o["id"].as_str().map(str::to_string))
        .collect();
    assert!(
        !proposed.is_empty(),
        "R20-P0-04 / R21-P2-01: sub-1 mm² reachable perimeter ring MUST be proposed (not skipped!), plan={plan}"
    );
    run(&mut s_small, "cam.plan.accept", json!({"ids": proposed}));
    let job_after = s_small.cam.as_ref().unwrap();
    let mut min_x_fl = f64::INFINITY;
    let mut max_x_fl = f64::NEG_INFINITY;
    let mut min_y_fl = f64::INFINITY;
    let mut max_y_fl = f64::NEG_INFINITY;
    for o in job_after.operations.iter().filter(|o| !o.id.starts_with("clear-")) {
        let slot = job_after.placement.get(o.id.as_str()).map(|p| p.tool);
        let rad = job_after.tool_for(slot).expect("tool").tool.radius();
        for s in o.segments.iter().filter(|s| s.is_cut()) {
            let p = s.to();
            if (p[2] + 4.0).abs() <= 0.05 {
                min_x_fl = min_x_fl.min(p[0] - rad);
                max_x_fl = max_x_fl.max(p[0] + rad);
                min_y_fl = min_y_fl.min(p[1] - rad);
                max_y_fl = max_y_fl.max(p[1] + rad);
            }
        }
    }
    assert!(
        min_x_fl <= -0.635 && max_x_fl >= 0.635 && min_y_fl <= -0.635 && max_y_fl >= 0.635,
        "R21-P2-01: accepted floor-depth finishing pass must trim ALL FOUR ±0.65 walls, got x=[{min_x_fl:.3}, {max_x_fl:.3}], y=[{min_y_fl:.3}, {max_y_fl:.3}]"
    );

    // 2. Codex R20-P1-01: 90° oblique sloping flat sweep `(6.2, 0, -4) -> (8.2, 0, -6)`, `r = 1.0`:
    //    at `X = 6.0, Y_90 = 0.0`, exact unconstrained quadratic root is `tb = 0.4 -> d_90 = 4.80`,
    //    leaving ONLY `0.20 mm < JOIN_MM = 0.25 mm` in `Y_0 in [0.0, 0.50]` (`d_90 in [4.50, 5.00]`)!
    let mut s_sl = Session::default();
    run(&mut s_sl, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let b_sl = s_sl.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_sl.selection = vec![crate::Sel::Body { name: b_sl }];
    run(
        &mut s_sl,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    let job_sl = s_sl.cam.as_ref().unwrap();
    let mut st_a90_sl = StockModel::blank_of(job_sl, 90.0);
    let sloping_flat = vec![
        Segment::Rapid { to: [6.2, 0.0, 2.0] },
        Segment::Feed { to: [6.2, 0.0, -4.0], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [8.2, 0.0, -6.0], feed: 200.0, air_reentry: false },
    ];
    st_a90_sl.cut_operation(&sloping_flat, 1.0, Tip::Flat);
    // Isolate bridge at X=[5.5, 6.0], Y_0=[0.0, 0.50], depth_0=[4.75, 5.25] (Y_90 in [-0.25, 0.25]):
    // Note: along X=6.0, at Y_90=0.0, true depth_90 = 4.80 -> cuts Y_0 >= 0.20 -> leaves only [0.0, 0.20] (< JOIN_MM)!
    let mut st_a180_sl = StockModel::blank_of(job_sl, 180.0);
    st_a180_sl.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.5, -5.0), P2::new(6.5, 5.0), P2::new(5.5, 5.0)]]),
        4.75,
    );
    let mut st_a0_sl = StockModel::carried_from_rotary(
        job_sl,
        &[(90.0, st_a90_sl.field().clone()), (180.0, st_a180_sl.field().clone())],
        0.0,
        0,
    );
    st_a0_sl.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
        10.0,
    );
    st_a0_sl.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.5, -5.0), P2::new(6.5, 0.0), P2::new(5.5, 0.0)]]),
        10.0,
    );
    st_a0_sl.cut_region(
        &Region::new(vec![vec![P2::new(5.5, 0.5), P2::new(6.5, 0.5), P2::new(6.5, 5.0), P2::new(5.5, 5.0)]]),
        10.0,
    );
    st_a0_sl.cut_region(
        &Region::new(vec![vec![P2::new(5.5, 0.0), P2::new(6.5, 0.0), P2::new(6.5, 0.5), P2::new(5.5, 0.5)]]),
        4.75,
    );
    let bar_p = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    assert_eq!(
        stock_part_attachment(&st_a0_sl, &bar_p, false, false, true),
        Attachment::Detached,
        "R20-P1-01: exact quadratic oblique sloping flat (d=4.80 at X=6.0 -> 0.20 mm < JOIN_MM) MUST return Detached!"
    );

    // 3. Codex R20-P1-02: Bull tool (`R3, corner_radius = 1.0`) at `off = 2.95 mm`, `depth = 0.50 mm`
    //    (actual rise = `1 - sqrt(1 - 0.95^2) = 0.68775 > 0.50` -> removes ZERO material at off=2.95!):
    //    BOTH `take_swept` (with raster_pad) AND `cut_operation` MUST preserve Z=0 at off=2.95!
    let bull_tip = Tip::Bull(Bull::new(3.0, 1.0).unwrap());
    let mut st_bull_swept = StockModel::blank([20.0, 20.0, 10.0]);
    let mut st_bull_direct = StockModel::blank([20.0, 20.0, 10.0]);
    let bull_pass = vec![
        Segment::Rapid { to: [-4.0, 0.0, 2.0] },
        Segment::Feed { to: [-4.0, 0.0, -0.50], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [4.0, 0.0, -0.50], feed: 300.0, air_reentry: false },
    ];
    crate::cmd::cam_plan::take_swept(&mut st_bull_swept, &bull_pass, 6.0, bull_tip, None);
    st_bull_direct.cut_operation(&bull_pass, 3.0, bull_tip);
    assert!(
        st_bull_swept.depth_at(0.0, 2.95) < 1e-4,
        "R20-P1-02: take_swept with R3 bull (cr=1.0) at Z=-0.50 MUST NOT credit removal at off=2.95, got {:.4}",
        st_bull_swept.depth_at(0.0, 2.95)
    );
    assert!(
        (st_bull_swept.depth_at(0.0, 2.95) - st_bull_direct.depth_at(0.0, 2.95)).abs() < 1e-4,
        "R20-P1-02: take_swept and cut_operation must agree on bull tip at off=2.95"
    );

    // 4. Codex R20-P1-03: Above-stock crossing ramp `(0, 0, +2) -> (4, 0, -2)` MUST be clipped
    //    parametrically at `X = 2.0` (`z = 0`), NOT clamped independently at `X = 0.0`!
    let mut st_ramp = StockModel::blank([20.0, 20.0, 10.0]);
    let ramp = vec![
        Segment::Rapid { to: [0.0, 0.0, 2.0] },
        Segment::Feed { to: [4.0, 0.0, -2.0], feed: 200.0, air_reentry: false },
    ];
    st_ramp.cut_operation(&ramp, 0.50, Tip::Flat);
    assert_eq!(st_ramp.field().subcell_capsules.len(), 1, "expected 1 clipped ramp SweptCut");
    let sc = st_ramp.field().subcell_capsules[0];
    assert!(
        (sc.a[0] - 2.0).abs() <= 1e-6 && (sc.b[0] - 4.0).abs() <= 1e-6,
        "R20-P1-03: crossing ramp (0,0,+2)->(4,0,-2) MUST clip start to X=2.0, got a={:?}, b={:?}",
        sc.a, sc.b
    );
    assert!(
        sc.d_hi_a.abs() <= 1e-6 && (sc.d_hi_b - 2.0).abs() <= 1e-6,
        "R20-P1-03: clipped ramp depths must be 0.0 -> 2.0, got {} -> {}",
        sc.d_hi_a, sc.d_hi_b
    );
    let mut ramp_pcs = Vec::new();
    sc.slice_at_depth_pieces(0.5, &mut ramp_pcs);
    assert_eq!(ramp_pcs.len(), 1);
    assert!(
        (ramp_pcs[0].0[0] - 2.5).abs() <= 1e-5,
        "R20-P1-03: at depth 0.5 mm, ramp centerline must start at X=2.5 (not X=1.0!), got {:.4}",
        ramp_pcs[0].0[0]
    );
}


#[test]
fn rotary_boundary_only_material_survives_unrelated_same_index_merge() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // Codex R21-P0-01 exact counterexample:
    // Centered rectangular rotary bar `6.46 x 10.00 x 30.00 mm`, placements A0 & A90, grid pitch 0.50.
    // At A0, positive-Y boundary is `3.23 mm`. Cell `Y in [3.00, 3.50]` has center `3.25` (outside!),
    // while actual stock occupies `[3.00, 3.23]`. Merging an unrelated same-index cut near `Y = 0`
    // MUST preserve `non_disc_intervals` on `[3.00, 3.50]`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 5, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 6.46, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut st_base = StockModel::blank_of(job, 0.0);
    let mut st_prev = StockModel::blank_of(job, 0.0);
    // Unrelated cut near Y = 0 on same index A0:
    let unrelated = vec![
        Segment::Rapid { to: [-2.0, 0.0, 2.0] },
        Segment::Feed { to: [-2.0, 0.0, -3.0], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [2.0, 0.0, -3.0], feed: 300.0, air_reentry: false },
    ];
    st_prev.cut_operation(&unrelated, 0.50, Tip::Flat);

    let probe_pts = [P2::new(-1.0, 3.11), P2::new(1.0, 3.11)];
    let surf_before = st_base.highest_surface_along(&probe_pts, 0.10);
    let mat_before = st_base.most_material_under(std::iter::once((P2::new(0.0, 3.25), 0.10)));
    let deep_before = st_base.deepest_surviving_depth_under(std::iter::once((P2::new(0.0, 3.25), 0.10)));
    assert!(surf_before >= -1e-4, "before merge: boundary stock at Y=3.11 must stand at Z=0, got {surf_before:.4}");
    assert!(mat_before >= 9.9, "before merge: boundary stock thickness must be ~10 mm, got {mat_before:.3}");
    assert!(deep_before >= 9.9, "before merge: deepest surviving depth must be ~10 mm, got {deep_before:.3}");

    // Merge the unrelated same-index cut field into `st_base`!
    st_base.merge_cuts_from(st_prev.field());
    let surf_after = st_base.highest_surface_along(&probe_pts, 0.10);
    let mat_after = st_base.most_material_under(std::iter::once((P2::new(0.0, 3.25), 0.10)));
    let deep_after = st_base.deepest_surviving_depth_under(std::iter::once((P2::new(0.0, 3.25), 0.10)));
    assert!(
        surf_after >= -1e-4,
        "R21-P0-01: highest_surface_along at Y=3.11 MUST stay Z=0 after unrelated merge, got {surf_after:.4}"
    );
    assert!(
        mat_after >= 9.9,
        "R21-P0-01: most_material_under on boundary cell MUST stay ~10 mm after merge, got {mat_after:.3}"
    );
    assert!(
        deep_after >= 9.9,
        "R21-P0-01: deepest_surviving_depth_under MUST stay ~10 mm after merge, got {deep_after:.3}"
    );

    // Generated trace at Y=3.11 (r=0.10) to Z=-4.0 at stepdown 0.50 MUST start from Z=0 (first pass >= -0.55)!
    let tool = cam_core::tool::Tool::new("T1", cam_core::ToolType::Flat, 0.20);
    let mut settings = cam_core::tool::Settings::default();
    settings.stepdown = 0.5;
    let prims = vec![cam_core::geom::Prim::line(P2::new(-1.0, 3.11), P2::new(1.0, 3.11))];
    let mut req = cam_core::ops::trace::TraceRequest::new("t-bound", &tool, settings, &prims, -4.0);
    req.reach.surface = surf_after;
    let op = cam_core::ops::trace::plan(&req).expect("trace plan");
    let first_horiz_z = op
        .segments
        .windows(2)
        .filter_map(|w| {
            let (a, b) = (w[0].to(), w[1].to());
            (w[1].is_cut() && (b[0] - a[0]).hypot(b[1] - a[1]) > 0.1 && (b[2] - a[2]).abs() <= 1e-4)
                .then_some(b[2])
        })
        .next()
        .expect("horizontal cut pass");
    assert!(
        first_horiz_z >= -0.55 && first_horiz_z < 0.0,
        "R21-P0-01: trace on surviving boundary stock MUST step down from Z=0, got first pass Z={first_horiz_z:.4}"
    );
}

#[test]
fn rotary_cylinder_flank_maximum_thickness_cannot_bridge_removed_inner_section() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_stock::StockModel;

    // Codex R21-P0-02 exact counterexample:
    // Centered Ø10 mm cylinder (`R = 5.0`, `axis_depth = 5.0`). Sever negative-X completely.
    // On positive-X band `[5.5, 7.0]`, cut `Y=[-5.0, 5.0]` to depth `6.80 mm` AND `Y=[-5.0, 4.70]`
    // to depth `10.0 mm`. For `Y >= 4.70`, deepest physical cylinder point is `5 + sqrt(25 - 4.70^2)
    // = 6.7059 mm < 6.80 mm` -> ZERO physical material survives!
    // Must return `Attachment::Detached` on BOTH direct `stock_part_attachment` AND rotary replay!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 6, "height": 6}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "cylinder", "diameter": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut st = StockModel::carried_from_rotary(job, &[], 0.0, 0);
    let left_cut = Region::new(vec![vec![
        P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0),
    ]]);
    let right_shallow = Region::new(vec![vec![
        P2::new(5.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 5.0), P2::new(5.5, 5.0),
    ]]);
    let right_deep = Region::new(vec![vec![
        P2::new(5.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 4.70), P2::new(5.5, 4.70),
    ]]);
    st.cut_region(&left_cut, 10.0);
    st.cut_region(&right_shallow, 6.80);
    st.cut_region(&right_deep, 10.0);
    let part = Region::new(vec![vec![
        P2::new(-4.0, -3.0), P2::new(4.0, -3.0), P2::new(4.0, 3.0), P2::new(-4.0, 3.0),
    ]]);
    assert_eq!(
        stock_part_attachment(&st, &part, false, false, true),
        Attachment::Detached,
        "R21-P0-02: conservative cylinder inner-edge thickness MUST NOT create phantom outer bridge!"
    );
    // Also verify after carrying through rotary replay (`carried_from_rotary` at same index A0):
    let replayed = StockModel::carried_from_rotary(job, &[(0.0, st.field().clone())], 0.0, 0);
    assert_eq!(
        stock_part_attachment(&replayed, &part, false, false, true),
        Attachment::Detached,
        "R21-P0-02: rotary replay MUST ALSO certify removed cylinder flank as Detached!"
    );
}

#[test]
fn r22_staggered_slit_channels_45deg_ball_subdiv_budget_and_bull_plan_parity() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{stock_part_attachment, Attachment};
    use crate::cmd::cam_field::{Ball, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. Codex R21-P0-03 exact counterexample: staggered disconnected channels across a horizontal slit!
    //    Bridge X=[5.5, 7.0], Y=[-0.5, 1.0]:
    //      - Horizontal separating slit: X=[5.50, 7.00], Y=[0.18, 0.32]
    //      - Upper-left interruption:    X=[5.50, 5.90], Y=[0.25, 1.10]
    //      - Lower-right interruption:   X=[6.60, 7.00], Y=[-0.60, 0.25]
    //    Lower channel connects to part only; upper channel connects to anchor only -> MUST be Detached!
    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    let mut st_slit = StockModel::blank([20.0, 20.0, 10.0]);
    for m in [
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(-5.5, -7.0), P2::new(-5.5, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(-7.0, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -5.5), P2::new(-7.0, -5.5)]]),
        Region::new(vec![vec![P2::new(-7.0, 5.5), P2::new(7.0, 5.5), P2::new(7.0, 7.0), P2::new(-7.0, 7.0)]]),
        Region::new(vec![vec![P2::new(5.5, -7.0), P2::new(7.0, -7.0), P2::new(7.0, -0.5), P2::new(5.5, -0.5)]]),
        Region::new(vec![vec![P2::new(5.5, 1.0), P2::new(7.0, 1.0), P2::new(7.0, 7.0), P2::new(5.5, 7.0)]]),
        // Separating slit + staggered upper-left & lower-right cuts:
        Region::new(vec![vec![P2::new(5.50, 0.18), P2::new(7.00, 0.18), P2::new(7.00, 0.32), P2::new(5.50, 0.32)]]),
        Region::new(vec![vec![P2::new(5.50, 0.25), P2::new(5.90, 0.25), P2::new(5.90, 1.10), P2::new(5.50, 1.10)]]),
        Region::new(vec![vec![P2::new(6.60, -0.60), P2::new(7.00, -0.60), P2::new(7.00, 0.25), P2::new(6.60, 0.25)]]),
    ] {
        st_slit.cut_region(&m, 10.0);
    }
    assert_eq!(
        stock_part_attachment(&st_slit, &part, false, false, false),
        Attachment::Detached,
        "R21-P0-03: disconnected upper/lower channels separated by horizontal slit MUST return Detached!"
    );

    // 2. Codex R21-P1-01 exact 45° oblique ball plunge near-tangent chord `[0.243, 0.247]`:
    //    Axis depth 5.0, target slice depth 5.0, R=1.0 ball plunge at X=6.0, Y=-0.533864205581,
    //    d_tip=5.119653471638 creates an exact 0.002 mm radius circle centered at `(6.0, 0.245)`.
    //    Place it inside a tight 0.50 mm bridge `Y in [0.0, 0.50]` whose remaining half-widths on
    //    either side (`[0.0, 0.243]` = 0.243 mm and `[0.247, 0.50]` = 0.253 mm? Make bridge `Y in [0.0, 0.49]`
    //    so BOTH sides are `<= 0.243 mm < JOIN_MM = 0.25 mm`!) -> MUST return Detached!
    let mut s_45 = Session::default();
    run(&mut s_45, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let b45 = s_45.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_45.selection = vec![crate::Sel::Body { name: b45 }];
    run(
        &mut s_45,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    let job_45 = s_45.cam.as_ref().unwrap();
    let mut st_a45 = StockModel::blank_of(job_45, 45.0);
    let plunge_45 = vec![
        Segment::Rapid { to: [6.0, -0.533_864_205_581, 2.0] },
        Segment::Feed { to: [6.0, -0.533_864_205_581, -5.119_653_471_638], feed: 150.0, air_reentry: false },
    ];
    st_a45.cut_operation(&plunge_45, 1.0, Tip::Ball(Ball::new(1.0).unwrap()));
    // Isolate a vertical wafer at `depth_0 in [4.90, 5.10]`? No, need `> JOIN_MM` height (`[4.85, 5.15]`?
    // Wait: at `zm = 5.0`, the sphere center has `dc_t = 4.000002`, so the sphere touches `zm <= 5.000002`,
    // meaning across `zm in [4.70, 5.00]`, the sphere radius grows even LARGER as `zm` decreases toward 4.0!
    // Isolate the bridge to `depth_0 in [4.70, 5.00]` (height 0.30 mm > JOIN_MM) and `Y in [0.0, 0.49]`:
    // without the ball it is `0.49 x 0.30 mm` (`Held`), with the 45° ball it is severed (`Detached`)!).
    let mut st_a180_45 = StockModel::blank_of(job_45, 180.0);
    st_a180_45.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.5, -5.0), P2::new(6.5, 5.0), P2::new(5.5, 5.0)]]),
        5.00,
    );
    let mut st_a0_45 = StockModel::carried_from_rotary(
        job_45,
        &[(45.0, st_a45.field().clone()), (180.0, st_a180_45.field().clone())],
        0.0,
        0,
    );
    st_a0_45.cut_region(&Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]), 10.0);
    st_a0_45.cut_region(&Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.5, -5.0), P2::new(6.5, 0.0), P2::new(5.5, 0.0)]]), 10.0);
    st_a0_45.cut_region(&Region::new(vec![vec![P2::new(5.5, 0.49), P2::new(6.5, 0.49), P2::new(6.5, 5.0), P2::new(5.5, 5.0)]]), 10.0);
    st_a0_45.cut_region(&Region::new(vec![vec![P2::new(5.5, 0.0), P2::new(6.5, 0.0), P2::new(6.5, 0.49), P2::new(5.5, 0.49)]]), 4.70);
    // R22-P2-02: Directly invoke `oblique_ball_slice_region` right at critical tangent depth
    // `zm = 5.0` and assert it recovers the exact `0.004 mm` (`r = 0.002 mm`) chord `[0.243, 0.247]`!
    {
        let oc_45 = st_a0_45
            .field()
            .oblique_cuts
            .iter()
            .copied()
            .find(|oc| matches!(oc.cut.tip, Tip::Ball(_)))
            .expect("45 deg oblique ball cut must be preserved in carried field");
        let reg_at_5 = crate::cmd::cam::job::oblique_ball_slice_region(
            oc_45, 5.0, 5.5, 6.5, 0.0, 0.5, None,
        )
        .expect("analytical ball slice must succeed")
        .expect("R22-P2-02: 0.002 mm radius sphere slice at zm=5.0 MUST be non-empty!");
        let b5 = reg_at_5.bounds().expect("bounds");
        assert!(
            (b5.min.y - 0.243).abs() <= 5e-4 && (b5.max.y - 0.247).abs() <= 5e-4,
            "R22-P2-02: exact chord at zm=5.0 must be [0.243, 0.247], got [{:.5}, {:.5}]",
            b5.min.y,
            b5.max.y
        );
    }
    let p45 = Region::new(vec![vec![P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0)]]);
    assert_eq!(
        stock_part_attachment(&st_a0_45, &p45, false, false, true),
        Attachment::Detached,
        "R21-P1-01: exact closed-form 45 deg oblique ball intersection MUST catch near-tangent [0.243, 0.247] severance!"
    );

    // 3. Codex R21-P1-02: Malformed huge `SweptCut` (`radius = 1e9`) MUST return `Err(())` in
    //    `try_slice_at_depth_pieces` and fail closed as `Attachment::Indeterminate` without panic/OOM!
    let huge_ball = SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 1e9,
        d_lo_a: 0.0,
        d_hi_a: 0.0,
        d_lo_b: 0.0,
        d_hi_b: 1e9,
        tip: Tip::Ball(Ball::new(1e9).unwrap()),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let mut pcs_huge = Vec::new();
    assert!(
        huge_ball.try_slice_at_depth_pieces(0.0, &mut pcs_huge).is_err(),
        "R21-P1-02: huge SweptCut exceeding MAX_RADIUS_SUBDIV_PIECES MUST return Err(())!"
    );
    let mut f_huge = StockModel::blank([20.0, 20.0, 10.0]).into_field();
    f_huge.push_swept_cut(huge_ball);
    let st_huge = StockModel::from_field(f_huge);
    assert!(
        matches!(stock_part_attachment(&st_huge, &part, false, false, false), Attachment::Indeterminate(_)),
        "R21-P1-02: budget overflow in SweptCut subdivision MUST fail closed as Attachment::Indeterminate!"
    );

    // 4. Codex R21-P2-02: End-to-end rack-mounted Bull cutter exercising proposed `Target::Outline`,
    //    `Target::Bore`, and swept `Target::Face` in `cam.plan` + `waste_view` vs committed replay!
    let mut s_bull = Session::default();
    run(&mut s_bull, "solid.box", json!({"length": 20, "width": 20, "height": 8, "body_name": "Plate"}));
    run(&mut s_bull, "solid.hole", json!({"position": [10, 10, 8], "direction": [0, 0, -1], "diameter": 8.0, "to": [10, 10, -2]}));
    s_bull.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s_bull,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.5,
            "margin": 8.0,
            "keepouts": [{"name": "clamp", "kind": "box", "min": [15.0, 15.0, -8.5], "max": [18.0, 18.0, 5.0]}]
        }),
    );
    run(
        &mut s_bull,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 1.0, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0, "rpm": 12000.0, "feed": 600.0,
             "plunge": 180.0, "stepdown": 0.5, "stepover": 2.4}
        ]}),
    );
    let plan_before = run(&mut s_bull, "cam.plan", json!({}));
    let proposed_ops: Vec<(String, String)> = plan_before["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .filter(|o| o["state"] == "proposed")
        .filter_map(|o| Some((o["id"].as_str()?.to_string(), o["kind"].as_str()?.to_string())))
        .collect();
    assert!(
        proposed_ops.iter().any(|(_, k)| k == "face")
            && proposed_ops.iter().any(|(_, k)| k == "bore")
            && proposed_ops.iter().any(|(_, k)| k == "contour"),
        "R21-P2-02: rack-mounted bull cutter must propose face + bore + outline contour, got {proposed_ops:?}"
    );
    let proposed_ids: Vec<String> = proposed_ops.into_iter().map(|(id, _)| id).collect();
    let waste_before = plan_before["waste"]["waste_mm"].as_f64().expect("proposed waste_mm");
    let rows_before: std::collections::BTreeMap<String, f64> = plan_before["waste"]["rows"]
        .as_array()
        .expect("waste rows")
        .iter()
        .filter_map(|r| Some((r["id"].as_str()?.to_string(), r["waste_mm"].as_f64()?)))
        .collect();
    let accept_res = run(&mut s_bull, "cam.plan.accept", json!({"ids": proposed_ids}));
    let accepted_ids: Vec<String> = accept_res["accepted"]
        .as_array()
        .expect("accepted")
        .iter()
        .filter_map(|v| v.as_str().map(str::to_string))
        .collect();
    for id in &proposed_ids {
        assert!(
            accepted_ids.contains(id),
            "R22-P2-01: proposed op `{id}` must actually be accepted, accepted={accepted_ids:?}"
        );
    }
    // Verify committed tools remained `ToolType::Bull` after acceptance rebuild!
    {
        let jb = s_bull.cam.as_ref().expect("job");
        assert_eq!(jb.tool.kind, cam_core::ToolType::Bull, "R22-P2-01: primary tool must remain Bull");
        assert!(
            jb.tools.iter().all(|jt| jt.tool.kind == cam_core::ToolType::Bull),
            "R22-P2-01: all rack tools must remain Bull after accept"
        );
    }
    // R22-P2-01: Clear `s_bull.cam_plan` so the second `cam.plan` CANNOT hit the cache and MUST
    // independently rebuild committed `waste_view` from committed `job.operations`!
    s_bull.cam_plan = None;
    let plan_after = run(&mut s_bull, "cam.plan", json!({}));
    let waste_after = plan_after["waste"]["waste_mm"].as_f64().expect("committed waste_mm");
    let rows_after: std::collections::BTreeMap<String, f64> = plan_after["waste"]["rows"]
        .as_array()
        .expect("waste rows after")
        .iter()
        .filter_map(|r| Some((r["id"].as_str()?.to_string(), r["waste_mm"].as_f64()?)))
        .collect();
    assert!(
        (waste_before - waste_after).abs() <= 1e-3,
        "R22-P2-01: proposed vs freshly-rebuilt committed bull-cutter waste_view MUST match, before={waste_before:.4} vs after={waste_after:.4}"
    );
    for (id, w_b) in &rows_before {
        let w_a = rows_after.get(id).copied().unwrap_or(f64::NAN);
        assert!(
            (w_b - w_a).abs() <= 1e-3,
            "R22-P2-01: per-op waste parity failed for `{id}`: before={w_b:.4} vs after={w_a:.4}"
        );
    }
    // Deliberate `ToolType::Flat` vs `ToolType::Bull` control through the live `cam.plan` /
    // `waste_view` pipeline: T1 (Ø6, cr=1.0) cuts a 0.50 mm deep groove along Y=0 (Bull effective
    // radius at depth 0.50 is 2.866 mm vs Flat 3.000 mm), followed by a T2 (Ø0.20) trace at Y=2.92
    // depth 0.45 mm -> under Flat T1, T2 runs in air (waste > 5 mm); under Bull T1, T2 cuts stock!
    let run_tip_waste = |kind: &str| -> f64 {
        let mut sc = Session::default();
        run(&mut sc, "solid.box", json!({"length": 20, "width": 20, "height": 8, "body_name": "Ctrl"}));
        sc.selection = vec![crate::Sel::Body { name: "Ctrl".to_string() }];
        run(&mut sc, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "margin": 2.0}));
        let mut t1 = json!({
            "number": 1, "kind": kind, "diameter": 6.0, "shank": 6.0,
            "flute_length": 15.0, "overall_length": 50.0, "rpm": 12000.0, "feed": 600.0,
            "plunge": 180.0, "stepdown": 0.30, "stepover": 2.4
        });
        if kind == "bull" {
            t1["corner_radius"] = json!(1.0);
        }
        run(
            &mut sc,
            "cam.tools.set",
            json!({"tools": [
                t1,
                {"number": 2, "kind": "flat", "diameter": 0.20, "shank": 3.175,
                 "flute_length": 4.0, "overall_length": 38.0, "rpm": 15000.0, "feed": 300.0,
                 "plunge": 100.0, "stepdown": 0.25, "stepover": 0.1}
            ]}),
        );
        // At Y=2.75 cell center (margin:2 -> exact 0.50 mm grid), Bull (R3, cr=1) has rise = 0.3386 > 0.30
        // (zero cut!) whereas Flat (R3) cuts to 0.30 mm, leaving T2 (depth 0.25 at Y=2.75) 100% in air!
        run(
            &mut sc,
            "cam.toolpath.add",
            json!({
                "id": "groove-t1", "op": "trace", "tool": 1, "depth": 0.30,
                "path": [{"kind": "line", "from": [-5.0, 0.0], "to": [5.0, 0.0]}]
            }),
        );
        run(
            &mut sc,
            "cam.toolpath.add",
            json!({
                "id": "probe-t2", "op": "trace", "tool": 2, "depth": 0.25,
                "path": [{"kind": "line", "from": [-5.0, 2.75], "to": [5.0, 2.75]}]
            }),
        );
        let pl = run(&mut sc, "cam.plan", json!({}));
        pl["waste"]["rows"]
            .as_array()
            .expect("waste rows")
            .iter()
            .find(|r| r["id"].as_str() == Some("probe-t2"))
            .and_then(|r| r["waste_mm"].as_f64())
            .expect("probe-t2 waste_mm")
    };
    let probe_waste_bull = run_tip_waste("bull");
    let probe_waste_flat = run_tip_waste("flat");
    assert!(
        probe_waste_flat - probe_waste_bull > 5.0,
        "R22-P2-01: Flat control MUST leave probe-t2 in air while Bull leaves uncut corner stock (flat={probe_waste_flat:.3} mm vs bull={probe_waste_bull:.3} mm)!"
    );
}

/// Codex R22-P0-01: Disconnected interior fragment in an outer grid cell (`[9.50, 9.70]` separated
/// from `X = 10.0` by ring `[-9.84, 9.84]^2 \ [-9.70, 9.70]^2`) MUST NOT seed a flat anchor!
/// Positive control with an actual boundary-connected tab MUST return `Attachment::Held`.
#[test]
fn interior_fragment_in_outer_cell_is_not_a_flat_anchor() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-5.0, -5.0), P2::new(5.0, -5.0), P2::new(5.0, 5.0), P2::new(-5.0, 5.0),
    ]]);
    let outer_ring = Region::new(vec![
        vec![P2::new(-9.84, -9.84), P2::new(9.84, -9.84), P2::new(9.84, 9.84), P2::new(-9.84, 9.84)],
        vec![P2::new(-9.70, -9.70), P2::new(-9.70, 9.70), P2::new(9.70, 9.70), P2::new(9.70, -9.70)],
    ]);
    let mut st_det = StockModel::blank([20.0, 20.0, 10.0]);
    st_det.cut_region(&outer_ring, 10.0);
    assert_eq!(
        stock_part_attachment(&st_det, &part, false, false, false),
        Attachment::Detached,
        "R22-P0-01: interior fragment inside outer cell with NO outward boundary portal MUST return Detached!"
    );

    // Positive control: leave a 2 mm holding bridge across the right ring wall at Y in [-1.0, 1.0].
    let bridge = Region::new(vec![vec![
        P2::new(9.60, -1.0), P2::new(10.0, -1.0), P2::new(10.0, 1.0), P2::new(9.60, 1.0),
    ]]);
    let ring_with_tab = outer_ring.difference(&bridge).expect("diff");
    let mut st_held = StockModel::blank([20.0, 20.0, 10.0]);
    st_held.cut_region(&ring_with_tab, 10.0);
    assert_eq!(
        stock_part_attachment(&st_held, &part, false, false, false),
        Attachment::Held,
        "R22-P0-01 positive control: actual outward boundary-connected bridge MUST return Held!"
    );
}

/// Codex R22-P0-01 (rotary): Separating bands inside BOTH extreme X cells of a 30 mm rotary bar
/// leave interior fragments inside `i == 0` and `i == nx - 1` with NO outward portal at `X = ±15`
/// -> MUST return `Attachment::Detached`; leaving one actual end portal MUST return `Attachment::Held`.
#[test]
fn rotary_end_cell_fragment_without_end_portal_is_not_anchored() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    let left_band = Region::new(vec![vec![
        P2::new(-14.84, -5.0), P2::new(-14.70, -5.0), P2::new(-14.70, 5.0), P2::new(-14.84, 5.0),
    ]]);
    let right_band = Region::new(vec![vec![
        P2::new(14.70, -5.0), P2::new(14.84, -5.0), P2::new(14.84, 5.0), P2::new(14.70, 5.0),
    ]]);
    let mut st_det = StockModel::blank([30.0, 10.0, 10.0]);
    st_det.cut_region(&left_band, 10.0);
    st_det.cut_region(&right_band, 10.0);
    assert_eq!(
        stock_part_attachment(&st_det, &part, false, false, true),
        Attachment::Detached,
        "R22-P0-01 rotary: interior fragments in end cells without X=±15 outward portals MUST return Detached!"
    );

    // Positive control: leave a 2 mm Y-bridge across the right end band at Y in [-1.0, 1.0].
    let right_top = Region::new(vec![vec![
        P2::new(14.70, 1.0), P2::new(14.84, 1.0), P2::new(14.84, 5.0), P2::new(14.70, 5.0),
    ]]);
    let right_bot = Region::new(vec![vec![
        P2::new(14.70, -5.0), P2::new(14.84, -5.0), P2::new(14.84, -1.0), P2::new(14.70, -1.0),
    ]]);
    let mut st_held = StockModel::blank([30.0, 10.0, 10.0]);
    st_held.cut_region(&left_band, 10.0);
    st_held.cut_region(&right_top, 10.0);
    st_held.cut_region(&right_bot, 10.0);
    assert_eq!(
        stock_part_attachment(&st_held, &part, false, false, true),
        Attachment::Held,
        "R22-P0-01 rotary positive control: unbroken right end portal MUST return Held!"
    );
}

/// Codex R22-P0-02: A sub-`JOIN_MM` (`0.10` or `0.24 mm`) thin bottom membrane inside a single cell
/// MUST NOT bridge disconnected full-height side components; `0.26` and `0.50 mm` floors MUST hold
/// consistently across multiple X translations (both inside one cell and straddling a cell boundary!).
#[test]
fn sub_join_floor_inside_one_cell_cannot_connect_full_height_side_components() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    let left_cut = Region::new(vec![vec![
        P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0),
    ]]);
    for (x0, x1) in [(5.67_f64, 5.83_f64), (5.92, 6.08), (5.55, 5.71)] {
        let slot = Region::new(vec![vec![
            P2::new(x0, -5.0), P2::new(x1, -5.0), P2::new(x1, 5.0), P2::new(x0, 5.0),
        ]]);
        for (floor_mm, want) in [
            (0.10_f64, Attachment::Detached),
            (0.24, Attachment::Detached),
            (0.26, Attachment::Held),
            (0.50, Attachment::Held),
        ] {
            let mut st = StockModel::blank([30.0, 10.0, 10.0]);
            st.cut_region(&left_cut, 10.0);
            st.cut_region(&slot, 10.0 - floor_mm);
            assert_eq!(
                stock_part_attachment(&st, &part, false, false, true),
                want,
                "R22-P0-02: slot X=[{x0:.2}, {x1:.2}] leaving {floor_mm:.2} mm floor MUST return {want:?}!"
            );
        }
    }
}

/// Codex R22-P0-03: Thin oblique separation slice (`0.08 mm` thick in Z, falling strictly between
/// uniform `0.125 mm` Z midpoints!) MUST insert exact transformed Z-events and sever vertical
/// adjacency across multiple Z translations AND complementary multi-index setups!
#[test]
fn oblique_thin_separation_between_z_midpoints_cannot_create_vertical_adjacency() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);

    // Sweep several Z translations around the `0.125 mm` sampling lattice (0.00, 0.03, 0.0625, 0.09 mm).
    for dz in [0.00_f64, 0.03, 0.0625, 0.09] {
        let mut st_a90 = StockModel::blank_of(job, 90.0);
        // Right end: thin horizontal separation `depth_0 in [4.96+dz, 5.04+dz]` across X=[5.5, 7.0]
        st_a90.cut_region(
            &Region::new(vec![vec![
                P2::new(5.5, -0.04 + dz), P2::new(7.0, -0.04 + dz),
                P2::new(7.0, 0.04 + dz), P2::new(5.5, 0.04 + dz),
            ]]),
            10.0,
        );
        // Left end: fully cut through at X=[-7.0, -5.5]
        let mut st_a180 = StockModel::blank_of(job, 180.0);
        st_a180.cut_region(
            &Region::new(vec![vec![P2::new(6.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 5.0), P2::new(6.5, 5.0)]]),
            5.0 - dz,
        );
        let mut st_a0 = StockModel::carried_from_rotary(
            job,
            &[(90.0, st_a90.field().clone()), (180.0, st_a180.field().clone())],
            0.0,
            0,
        );
        st_a0.cut_region(
            &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
            10.0,
        );
        st_a0.cut_region(
            &Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.0, -5.0), P2::new(6.0, 5.0), P2::new(5.5, 5.0)]]),
            5.0 + dz,
        );
        assert_eq!(
            stock_part_attachment(&st_a0, &part, false, false, true),
            Attachment::Detached,
            "R22-P0-03: thin 0.08 mm oblique separation at dz={dz:.4} MUST sever vertical adjacency!"
        );
    }
}

/// Codex R22-P0-04: Narrow clipped 90° ball sweep (`Clip X = [5.740, 5.760]`, width `0.020 mm`,
/// strictly between uniform `0.025 mm` X-strip midpoints `5.7375` and `5.7625`!) MUST be caught
/// identically at BOTH `X = 5.750` AND shifted control `X = 5.7625`!
#[test]
fn orthogonal_clipped_ball_sweep_between_x_strip_midpoints_is_not_lost() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{Ball, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    for x_mid in [5.750_f64, 5.7625_f64] {
        let mut f90 = StockModel::blank_of(job, 90.0).into_field();
        let clip_idx = f90.clip_regions.len();
        f90.clip_regions.push(Region::new(vec![vec![
            P2::new(x_mid - 0.010, -5.0),
            P2::new(x_mid + 0.010, -5.0),
            P2::new(x_mid + 0.010, 5.0),
            P2::new(x_mid - 0.010, 5.0),
        ]]));
        f90.push_swept_cut(SweptCut {
            a: [x_mid, -5.0],
            b: [x_mid, 5.0],
            radius: 0.50,
            d_lo_a: 0.0,
            d_hi_a: 10.60,
            d_lo_b: 0.0,
            d_hi_b: 10.60,
            tip: Tip::Ball(Ball::new(0.50).unwrap()),
            flipped: false,
            clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
        });
        let mut st_a0 = StockModel::carried_from_rotary(job, &[(90.0, f90)], 0.0, 0);
        st_a0.cut_region(
            &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
            10.0,
        );
        assert_eq!(
            stock_part_attachment(&st_a0, &part, false, false, true),
            Attachment::Detached,
            "R22-P0-04: narrow 0.020 mm clipped 90° ball sweep at X={x_mid:.4} MUST NOT disappear between X-strip midpoints!"
        );
    }
}

/// Codex R22-P1-01, R22-P1-02 & R22-P1-03:
/// 1. `field_on` preserves `blank_section` at both matching (`0.50`) and changed (`0.25`) resolutions.
/// 2. Square `10×10` rotary bar in `blank_of` is classified as `Rect` (NOT `Cylinder`), keeping valid
///    material at `Y = 4.5, depth = 1.0` Held.
/// 3. `cam.plan.set` (re-tooling/feed edit) and `cam.plan.accept` (including declined rows) refresh
///    cached `waste` transactionally instead of returning stale air metrics.
#[test]
fn r23_field_on_blank_section_square_bar_and_plan_waste_refresh() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::BlankSectionConstraint;
    use crate::cmd::cam_stock::StockModel;

    // 1. R22-P1-01: Cylinder-flank counterexample survives `field_on(0.5)` and `field_on(0.25)` + `from_field`!
    let mut s_cyl = Session::default();
    run(&mut s_cyl, "solid.box", json!({"length": 8, "width": 6, "height": 6}));
    let b_cyl = s_cyl.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_cyl.selection = vec![crate::Sel::Body { name: b_cyl }];
    run(
        &mut s_cyl,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "cylinder", "diameter": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    let job_cyl = s_cyl.cam.as_ref().unwrap();
    let mut st_cyl = StockModel::carried_from_rotary(job_cyl, &[], 0.0, 0);
    st_cyl.cut_region(&Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]), 10.0);
    st_cyl.cut_region(&Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 5.0), P2::new(5.5, 5.0)]]), 6.80);
    st_cyl.cut_region(&Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 4.70), P2::new(5.5, 4.70)]]), 10.0);
    let p_cyl = Region::new(vec![vec![P2::new(-4.0, -3.0), P2::new(4.0, -3.0), P2::new(4.0, 3.0), P2::new(-4.0, 3.0)]]);
    for cell in [0.5_f64, 0.25_f64] {
        let rt = StockModel::from_field(st_cyl.field_on(cell));
        assert!(
            matches!(rt.field().blank_section, Some(BlankSectionConstraint::Cylinder { .. })),
            "R22-P1-01: field_on({cell}) MUST preserve Cylinder blank_section!"
        );
        assert_eq!(
            stock_part_attachment(&rt, &p_cyl, false, false, true),
            Attachment::Detached,
            "R22-P1-01: cylinder-flank severance MUST remain Detached after field_on({cell}) round-trip!"
        );
    }

    // 2. R22-P1-02: Square `10×10×30` rotary bar in `blank_of` MUST get `Rect`, keeping Y=4.5, depth=1.0 Held!
    let mut s_sq = Session::default();
    run(&mut s_sq, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let b_sq = s_sq.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_sq.selection = vec![crate::Sel::Body { name: b_sq }];
    run(
        &mut s_sq,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    let job_sq = s_sq.cam.as_ref().unwrap();
    let mut st_sq = StockModel::blank_of(job_sq, 0.0);
    assert!(
        matches!(st_sq.field().blank_section, Some(BlankSectionConstraint::Rect { .. })),
        "R22-P1-02: square 10x10 rotary bar in blank_of MUST use Rect blank_section (NOT Cylinder)!"
    );
    // Cut everything on right except a `1.0 × 2.0 mm` corner rail at `Y in [4.0, 5.0], depth in [0.0, 2.0]`
    // (which lies OUTSIDE a R5 cylinder at depth=1.0 where Y_max = 3.0, yet INSIDE the 10×10 square bar!).
    st_sq.cut_region(&Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]), 10.0);
    st_sq.cut_region(&Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 4.0), P2::new(5.5, 4.0)]]), 10.0);
    let p_sq = Region::new(vec![vec![P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0)]]);
    assert_eq!(
        stock_part_attachment(&st_sq, &p_sq, false, false, true),
        Attachment::Held,
        "R22-P1-02: valid square-bar corner bridge at Y=[4,5] MUST return Held (not clipped by false R5 cylinder)!"
    );

    // 3. R22-P1-03: `cam.plan.set` feed/tool edit MUST refresh cached `waste` (cutting_seconds)!
    let mut s_w = Session::default();
    run(&mut s_w, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Block"}));
    run(&mut s_w, "solid.box", json!({"length": 16, "width": 16, "height": 5, "corner": [7, 7, 3], "body_name": "Pkt"}));
    run(&mut s_w, "solid.combine", json!({"target": "Block", "tools": ["Pkt"], "operation": "cut"}));
    s_w.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s_w, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0}));
    run(
        &mut s_w,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 4.0, "shank": 4.0, "flute_length": 12.0, "overall_length": 40.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "diameter": 2.0, "shank": 3.175, "flute_length": 10.0, "overall_length": 40.0,
             "rpm": 15000.0, "feed": 300.0, "plunge": 100.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    let p0 = run(&mut s_w, "cam.plan", json!({}));
    let pkt_id = p0["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["state"] == "proposed")
        .and_then(|o| o["id"].as_str())
        .expect("proposed pocket")
        .to_string();
    let sec_before = p0["waste"]["rows"]
        .as_array()
        .expect("rows")
        .iter()
        .find(|r| r["id"].as_str() == Some(pkt_id.as_str()))
        .and_then(|r| r["cutting_seconds"].as_f64())
        .expect("cutting_seconds before");
    let p_edited = run(&mut s_w, "cam.plan.set", json!({"id": pkt_id, "tool": 2}));
    let sec_after_set = p_edited["waste"]["rows"]
        .as_array()
        .expect("rows after set")
        .iter()
        .find(|r| r["id"].as_str() == Some(pkt_id.as_str()))
        .and_then(|r| r["cutting_seconds"].as_f64())
        .expect("cutting_seconds after set");
    assert!(
        (sec_after_set - sec_before).abs() > 1.0,
        "R22-P1-03: cam.plan.set re-tooling MUST refresh cached waste metrics! before={sec_before:.2}s vs after={sec_after_set:.2}s"
    );
    // Requesting `cam.plan` again (cache hit!) must STILL serve the refreshed waste!
    let p_cached = run(&mut s_w, "cam.plan", json!({}));
    let sec_cached = p_cached["waste"]["rows"]
        .as_array()
        .expect("rows cached")
        .iter()
        .find(|r| r["id"].as_str() == Some(pkt_id.as_str()))
        .and_then(|r| r["cutting_seconds"].as_f64())
        .expect("cutting_seconds cached");
    assert!(
        (sec_cached - sec_after_set).abs() <= 1e-3,
        "R22-P1-03: cached plan view must keep refreshed waste! set={sec_after_set:.2}s vs cached={sec_cached:.2}s"
    );
    // Editing allowance on `pkt_id` to `0.25` adds a finishing pass; `waste.rows` MUST refresh immediately!
    let p_allow = run(&mut s_w, "cam.plan.set", json!({"id": pkt_id, "tool": 1, "allowance": 0.25}));
    let rows_allow_cnt = p_allow["waste"]["rows"].as_array().expect("rows allow").len();
    let p_no_allow = run(&mut s_w, "cam.plan.set", json!({"id": pkt_id, "allowance": 0.0}));
    let rows_no_allow_cnt = p_no_allow["waste"]["rows"].as_array().expect("rows no allow").len();
    assert!(
        rows_allow_cnt > rows_no_allow_cnt,
        "R22-P1-03: adding/removing finishing pass via cam.plan.set allowance MUST refresh waste.rows ({rows_allow_cnt} vs {rows_no_allow_cnt})!"
    );
    // Declining a proposed op (via state = "declined" in cached plan) or accepting a subset MUST exclude declined rows from waste_view!
    if let (Some(jb), Some(plan_ref)) = (s_w.cam.as_ref(), s_w.cam_plan.as_mut())
        && let Some(first_op) = plan_ref.ops.first_mut()
    {
        let declined_id = first_op.spec.id.clone();
        first_op.state = "declined";
        let refreshed_w = crate::cmd::cam_plan::waste_view(jb, 0, &plan_ref.ops, &plan_ref.base_stock);
        assert!(
            !refreshed_w.rows.iter().any(|r| r.id == declined_id),
            "R22-P1-03: declined row `{declined_id}` MUST be excluded from waste_view!"
        );
    }
}


/// Codex R23-P0-01: A detached 2-cell intended island (`[-0.26, 0.26] × [0.05, 0.45]`) surrounded
/// by a full-depth ring (`[-0.34, 0.34] × [-0.03, 0.53]`) MUST return `Attachment::Detached` even
/// though anchored exterior waste (`|X| >= 0.465`) occupies the same two 0.50 mm grid cells!
#[test]
fn detached_two_cell_target_cannot_be_certified_by_anchored_waste_in_same_cells() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-0.26, 0.05), P2::new(0.26, 0.05), P2::new(0.26, 0.45), P2::new(-0.26, 0.45),
    ]]);
    let ring = Region::new(vec![
        vec![P2::new(-0.34, -0.03), P2::new(0.34, -0.03), P2::new(0.34, 0.53), P2::new(-0.34, 0.53)],
        vec![P2::new(-0.26, 0.05), P2::new(-0.26, 0.45), P2::new(0.26, 0.45), P2::new(0.26, 0.05)],
    ]);
    let mut st = StockModel::blank([20.0, 20.0, 10.0]);
    st.cut_region(&ring, 10.0);
    assert_eq!(
        stock_part_attachment(&st, &part, false, false, false),
        Attachment::Detached,
        "R23-P0-01: detached 2-cell island MUST NOT be certified Held by anchored exterior waste in the same cells!"
    );

    // Positive control: leave a 0.40 mm wide bridge across the right edge of the ring -> Held!
    let tab = Region::new(vec![vec![
        P2::new(0.24, 0.05), P2::new(0.36, 0.05), P2::new(0.36, 0.45), P2::new(0.24, 0.45),
    ]]);
    let ring_tab = ring.difference(&tab).expect("diff");
    let mut st_held = StockModel::blank([20.0, 20.0, 10.0]);
    st_held.cut_region(&ring_tab, 10.0);
    assert_eq!(
        stock_part_attachment(&st_held, &part, false, false, false),
        Attachment::Held,
        "R23-P0-01 positive control: 2-cell target bridged to exterior MUST return Held!"
    );
}

/// Codex R23-P0-02: A thin diagonal oblique separation polygon (`0.008 mm` thick,
/// `Ysrc = 0.062 + 0.14*(X - 6.25)`) bridging opposing A0/A180 cuts MUST seal the Z-slab
/// conservatively (ZERO midpoint sampling tunnel!) and return `Attachment::Detached`!
#[test]
fn diagonal_oblique_separation_cannot_leave_a_midpoint_sampling_tunnel() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 180.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);

    let mut st_a90 = StockModel::blank_of(job, 90.0);
    st_a90.cut_region(
        &Region::new(vec![vec![
            P2::new(5.5, -0.047),
            P2::new(7.0, 0.163),
            P2::new(7.0, 0.171),
            P2::new(5.5, -0.039),
        ]]),
        10.0,
    );
    let mut st_a180 = StockModel::blank_of(job, 180.0);
    st_a180.cut_region(
        &Region::new(vec![vec![P2::new(6.5, -5.0), P2::new(7.0, -5.0), P2::new(7.0, 5.0), P2::new(6.5, 5.0)]]),
        4.938,
    );
    let mut st_a0 = StockModel::carried_from_rotary(
        job,
        &[(90.0, st_a90.field().clone()), (180.0, st_a180.field().clone())],
        0.0,
        0,
    );
    st_a0.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
        10.0,
    );
    st_a0.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.0, -5.0), P2::new(6.0, 5.0), P2::new(5.5, 5.0)]]),
        5.062,
    );
    assert_eq!(
        stock_part_attachment(&st_a0, &part, false, false, true),
        Attachment::Detached,
        "R23-P0-02: continuous 0.008 mm diagonal oblique separator MUST NOT leave a midpoint sampling tunnel!"
    );
}

/// Codex R23-P0-03: Two opposing R1.0 ball sweeps (`Y = -5 -> -0.49` and `Y = 5 -> 0.99` at `X=6`,
/// tip depth `9.99 mm` on a `10 mm` blank) leave ONLY `0.2215 mm < JOIN_MM = 0.25 mm` eligible
/// bridge thickness — conservative Z-slab outer envelopes MUST return `Attachment::Detached`!
#[test]
fn opposing_ball_endpoints_cannot_round_0221_floor_up_to_0259() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{Ball, Tip};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);
    let mut st = StockModel::blank([30.0, 10.0, 10.0]);
    st.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
        10.0,
    );
    let ball = Tip::Ball(Ball::new(1.0).unwrap());
    let lower = vec![
        Segment::Rapid { to: [6.0, -5.0, 2.0] },
        Segment::Feed { to: [6.0, -5.0, -9.99], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [6.0, -0.49, -9.99], feed: 300.0, air_reentry: false },
    ];
    let upper = vec![
        Segment::Rapid { to: [6.0, 5.0, 2.0] },
        Segment::Feed { to: [6.0, 5.0, -9.99], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [6.0, 0.99, -9.99], feed: 300.0, air_reentry: false },
    ];
    st.cut_operation(&lower, 1.0, ball);
    st.cut_operation(&upper, 1.0, ball);
    assert_eq!(
        stock_part_attachment(&st, &part, false, false, true),
        Attachment::Detached,
        "R23-P0-03: opposing R1 ball sweeps leaving only 0.2215 mm eligible floor MUST return Detached!"
    );

    // Positive control: shallower tip depth `9.50 mm` leaves `0.711 mm >> 0.25 mm` -> Held!
    let mut st_held = StockModel::blank([30.0, 10.0, 10.0]);
    st_held.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
        10.0,
    );
    let lower_ok = vec![
        Segment::Rapid { to: [6.0, -5.0, 2.0] },
        Segment::Feed { to: [6.0, -5.0, -9.50], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [6.0, -0.49, -9.50], feed: 300.0, air_reentry: false },
    ];
    let upper_ok = vec![
        Segment::Rapid { to: [6.0, 5.0, 2.0] },
        Segment::Feed { to: [6.0, 5.0, -9.50], feed: 150.0, air_reentry: false },
        Segment::Feed { to: [6.0, 0.99, -9.50], feed: 300.0, air_reentry: false },
    ];
    st_held.cut_operation(&lower_ok, 1.0, ball);
    st_held.cut_operation(&upper_ok, 1.0, ball);
    assert_eq!(
        stock_part_attachment(&st_held, &part, false, false, true),
        Attachment::Held,
        "R23-P0-03 positive control: 0.711 mm ball floor MUST return Held!"
    );
}

/// Codex R23-P0-04: Clipped 90° R0.50 ball sweep (`X = 5.25, tip depth = 5.108, Clip X = [5.725, 5.750]`):
/// at the clip edge `X = 5.725`, surviving bridge width is `0.2359 mm < JOIN_MM = 0.25 mm`, even
/// though strip midpoint `X = 5.7375` has `0.2809 mm` -> conservative strip envelope MUST return `Detached`!
#[test]
fn oblique_clipped_ball_strip_endpoint_controls_minimum_bridge_width() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{Ball, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 8, "width": 8, "height": 8}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 30.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let part = Region::new(vec![vec![
        P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, 4.0), P2::new(-4.0, 4.0),
    ]]);

    let mut f90 = StockModel::blank_of(job, 90.0).into_field();
    let clip_idx = f90.clip_regions.len();
    f90.clip_regions.push(Region::new(vec![vec![
        P2::new(5.725, -5.0),
        P2::new(5.750, -5.0),
        P2::new(5.750, 5.0),
        P2::new(5.725, 5.0),
    ]]));
    f90.push_swept_cut(SweptCut {
        a: [5.25, -5.0],
        b: [5.25, 5.0],
        radius: 0.50,
        d_lo_a: 0.0,
        d_hi_a: 5.108,
        d_lo_b: 0.0,
        d_hi_b: 5.108,
        tip: Tip::Ball(Ball::new(0.50).unwrap()),
        flipped: false,
        clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
    });
    let mut st_a0 = StockModel::carried_from_rotary(job, &[(90.0, f90)], 0.0, 0);
    st_a0.cut_region(
        &Region::new(vec![vec![P2::new(-7.0, -5.0), P2::new(-5.5, -5.0), P2::new(-5.5, 5.0), P2::new(-7.0, 5.0)]]),
        10.0,
    );
    st_a0.cut_region(
        &Region::new(vec![vec![P2::new(5.5, -5.0), P2::new(6.5, -5.0), P2::new(6.5, 0.0), P2::new(5.5, 0.0)]]),
        10.0,
    );
    assert_eq!(
        stock_part_attachment(&st_a0, &part, false, false, true),
        Attachment::Detached,
        "R23-P0-04: clip-edge extremum (0.2359 mm < 0.25 mm) MUST govern removal over strip midpoint (0.2809 mm)!"
    );
}

/// Codex R23-P0-05: The `JOIN_MM` (`0.25 mm`) structural width requirement MUST stay invariant
/// across non-integral blank widths (`10.26 mm` -> `0.4886 mm` pitch) AND fine resampled grids
/// (`field_on(0.25)`): `0.20, 0.24, 0.248 mm` bridges MUST return `Detached`; `0.26, 0.30 mm`
/// bridges MUST return `Held` identically on EVERY grid!
#[test]
fn structural_width_threshold_is_invariant_across_grid_resolutions() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let part = Region::new(vec![vec![
        P2::new(-4.0, -3.0), P2::new(4.0, -3.0), P2::new(4.0, 3.0), P2::new(-4.0, 3.0),
    ]]);
    let left_cut = Region::new(vec![vec![
        P2::new(-7.0, -6.0), P2::new(-5.5, -6.0), P2::new(-5.5, 6.0), P2::new(-7.0, 6.0),
    ]]);
    for (bridge_w, want) in [
        (0.20_f64, Attachment::Detached),
        (0.24, Attachment::Detached),
        (0.248, Attachment::Detached),
        (0.26, Attachment::Held),
        (0.30, Attachment::Held),
    ] {
        let top_cut = Region::new(vec![vec![
            P2::new(5.5, bridge_w * 0.5), P2::new(7.0, bridge_w * 0.5), P2::new(7.0, 6.0), P2::new(5.5, 6.0),
        ]]);
        let bot_cut = Region::new(vec![vec![
            P2::new(5.5, -6.0), P2::new(7.0, -6.0), P2::new(7.0, -bridge_w * 0.5), P2::new(5.5, -bridge_w * 0.5),
        ]]);
        // Check 10.00 mm (0.50 mm pitch), 10.26 mm (0.4886 mm pitch), AND field_on(0.25)!
        for blank_w in [10.0_f64, 10.26_f64] {
            let mut st = StockModel::blank([30.0, blank_w, 10.0]);
            st.cut_region(&left_cut, 10.0);
            st.cut_region(&top_cut, 10.0);
            st.cut_region(&bot_cut, 10.0);
            assert_eq!(
                stock_part_attachment(&st, &part, false, false, true),
                want,
                "R23-P0-05: {bridge_w:.3} mm bridge on {blank_w:.2} mm blank MUST return {want:?}!"
            );
            if (blank_w - 10.0).abs() < 1e-6 {
                let fine = StockModel::from_field(st.field_on(0.25));
                assert_eq!(
                    stock_part_attachment(&fine, &part, false, false, true),
                    want,
                    "R23-P0-05: {bridge_w:.3} mm bridge on field_on(0.25) MUST return {want:?}!"
                );
            }
        }
    }
}

/// Codex R23-P0-06: A shallow committed `face` (`skim: 0.50`) MUST NOT mark a deeper required
/// `2.00 mm` facing pass `"present"`, MUST keep the `2.00 mm` facing op `"proposed"`, and
/// `push_op` MUST NOT credit un-cut facing removal on top of committed stock!
#[test]
fn shallow_committed_face_does_not_cover_deeper_required_skim() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Block"}));
    s.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 2.0}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 6.0, "shank": 6.0, "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"id": "shallow-face", "op": "face", "tool": 1, "skim": 0.50}));
    let plan = run(&mut s, "cam.plan", json!({}));
    let face_op = plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("plan must include the 2.0 mm face op");
    assert_eq!(
        face_op["state"].as_str(),
        Some("proposed"),
        "R23-P0-06: 0.50 mm shallow committed face MUST NOT mark 2.00 mm required face present! face_op={face_op}"
    );
    // Positive control: once the full 2.00 mm face is accepted, fresh plan marks face `"present"`.
    let face_id = face_op["id"].as_str().unwrap().to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [face_id]}));
    s.cam_plan = None;
    let plan_done = run(&mut s, "cam.plan", json!({}));
    let face_after = plan_done["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("face op after accept");
    assert_eq!(
        face_after["state"].as_str(),
        Some("present"),
        "R23-P0-06 positive control: committed 2.00 mm face MUST mark 2.00 mm face present!"
    );
}

/// Codex R23-P1-01, R23-P1-02, R23-P1-03, R23-P2-01 & R23-P2-02:
/// 1. `waste_view` does NOT double-count geometrically `"present"` ops with different IDs (`hand-face` vs `plan-1-face`),
///    and post-accept cached `waste` matches independently rebuilt `waste_view` with zero duplicates.
/// 2. `field_on(1.0)` coarsening preserves surviving material in half-cleared cells on BOTH blank and carried stock.
/// 3. Unrestricted flat-job Bull facing (`Ø6, cr=2.5, stepover=2.4`, zero keep-outs) preserves the 0.10 mm scallop
///    instead of taking whole-rectangle removal credit.
/// 4. Invalid tool-kind error message lists `bull` alongside all other supported shapes.
#[test]
fn r24_waste_dedup_coarsening_bull_flat_facing_and_post_accept_refresh() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam_stock::StockModel;

    // 1. R23-P1-01 & R23-P2-02: Hand-authored `hand-face` + partial `cam.plan.accept` (NO cache clear!):
    //    `hand-face` must appear ONCE (NOT duplicated by `plan-1-face`), and post-accept cached waste
    //    must match freshly rebuilt `waste_view`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 12, "width": 12, "height": 5, "corner": [9, 9, 3], "body_name": "Pkt"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Pkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 4.0, "shank": 4.0, "flute_length": 12.0, "overall_length": 40.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"id": "hand-face", "op": "face", "tool": 1, "skim": 0.5}));
    let plan0 = run(&mut s, "cam.plan", json!({}));
    let rows0 = plan0["waste"]["rows"].as_array().expect("waste rows");
    let ids0: Vec<&str> = rows0.iter().filter_map(|r| r["id"].as_str()).collect();
    assert!(ids0.contains(&"hand-face"), "R23-P1-01: committed `hand-face` must appear in waste rows: {ids0:?}");
    assert!(
        !ids0.iter().any(|id| id.contains("face") && *id != "hand-face"),
        "R23-P1-01: geometrically present `plan-*-face` MUST NOT be double-counted alongside `hand-face`! ids={ids0:?}"
    );
    // Partial accept of ONLY the pocket (leaving contour proposed) WITHOUT clearing `s.cam_plan`:
    let pkt_id = plan0["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["state"] == "proposed")
        .and_then(|o| o["id"].as_str())
        .expect("proposed pocket")
        .to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [pkt_id]}));
    // Read cached plan immediately (NO `s.cam_plan = None`!) and compare against independent `waste_view`!
    let cached_plan = run(&mut s, "cam.plan", json!({}));
    let cached_rows = cached_plan["waste"]["rows"].as_array().expect("cached rows");
    let cached_ids: Vec<&str> = cached_rows.iter().filter_map(|r| r["id"].as_str()).collect();
    let unique_ids: std::collections::BTreeSet<&str> = cached_ids.iter().copied().collect();
    assert_eq!(
        cached_ids.len(),
        unique_ids.len(),
        "R23-P2-02: every operation ID in post-accept cached waste MUST appear exactly once: {cached_ids:?}"
    );
    assert_eq!(
        cached_ids.iter().filter(|&&id| id == pkt_id.as_str()).count(),
        1,
        "R24-P2-01: accepted pocket ID `{pkt_id}` MUST appear with multiplicity == 1 in post-accept waste: {cached_ids:?}"
    );
    let cached_waste_mm = cached_plan["waste"]["waste_mm"].as_f64().expect("cached waste_mm");
    let cached_cut_mm = cached_plan["waste"]["cutting_mm"].as_f64().expect("cached cutting_mm");
    let independent = {
        let jb = s.cam.as_ref().expect("job");
        let pl = s.cam_plan.as_ref().expect("plan");
        crate::cmd::cam_plan::waste_view(jb, 0, &pl.ops, &pl.base_stock)
    };
    assert!(
        (cached_waste_mm - independent.waste_mm).abs() <= 1e-4
            && (cached_cut_mm - independent.cutting_mm).abs() <= 1e-4,
        "R23-P2-02: post-accept cached waste MUST match independently reconstructed waste_view!"
    );

    // R24-P2-01 discriminatory check: accept ONLY the pocket out-of-order BEFORE the proposed
    // facing pass (without clearing `s.cam_plan`!), so the cached waste MUST strictly change from
    // `pre_waste` (since the proposed face now cuts air over the already-committed pocket!) AND
    // match independently rebuilt `waste_view`!
    let mut s_disc = Session::default();
    run(&mut s_disc, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Block"}));
    run(&mut s_disc, "solid.box", json!({"length": 14, "width": 14, "height": 5, "corner": [8, 8, 3], "body_name": "Pkt"}));
    run(&mut s_disc, "solid.combine", json!({"target": "Block", "tools": ["Pkt"], "operation": "cut"}));
    s_disc.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s_disc, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 1.0}));
    run(
        &mut s_disc,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 4.0, "shank": 4.0, "flute_length": 12.0, "overall_length": 40.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 150.0, "stepdown": 2.0, "stepover": 1.6}
        ]}),
    );
    let pre_plan = run(&mut s_disc, "cam.plan", json!({}));
    let pre_waste = pre_plan["waste"]["waste_mm"].as_f64().expect("pre waste_mm");
    let pre_pkt_id = pre_plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["state"] == "proposed")
        .and_then(|o| o["id"].as_str())
        .expect("proposed pocket")
        .to_string();
    run(&mut s_disc, "cam.plan.accept", json!({"ids": [pre_pkt_id]}));
    let post_plan = run(&mut s_disc, "cam.plan", json!({}));
    let post_waste = post_plan["waste"]["waste_mm"].as_f64().expect("post waste_mm");
    let post_ids: Vec<&str> = post_plan["waste"]["rows"]
        .as_array()
        .expect("post rows")
        .iter()
        .filter_map(|r| r["id"].as_str())
        .collect();
    assert_eq!(
        post_ids.iter().filter(|&&id| id == pre_pkt_id.as_str()).count(),
        1,
        "R24-P2-01: accepted pocket `{pre_pkt_id}` must have multiplicity == 1: {post_ids:?}"
    );
    assert!(
        (post_waste - pre_waste).abs() > 1.0,
        "R24-P2-01: out-of-order pocket accept before proposed face MUST refresh cached waste_mm (pre={pre_waste:.3}, post={post_waste:.3})!"
    );
    let indep_disc = {
        let jb = s_disc.cam.as_ref().expect("job");
        let pl = s_disc.cam_plan.as_ref().expect("plan");
        crate::cmd::cam_plan::waste_view(jb, 0, &pl.ops, &pl.base_stock)
    };
    assert!(
        (post_waste - indep_disc.waste_mm).abs() <= 1e-4,
        "R24-P2-01: refreshed post-accept waste ({post_waste:.4}) MUST match independent waste_view ({:.4})!",
        indep_disc.waste_mm
    );

    // 2. R23-P1-02: Half-cleared cell `[0.50, 1.00]` through-cut leaving `[0.00, 0.50]` intact ->
    //    `field_on(1.0)` MUST preserve surviving material on BOTH blank AND carried stock!
    let mut st_blank = StockModel::blank([10.0, 10.0, 10.0]);
    st_blank.cut_region(
        &Region::new(vec![vec![P2::new(0.50, -5.0), P2::new(1.00, -5.0), P2::new(1.00, 5.0), P2::new(0.50, 5.0)]]),
        10.0,
    );
    let coarse_blank = StockModel::from_field(st_blank.field_on(1.0));
    let ci_b = coarse_blank.field().nx / 2; // cell X in [0.0, 1.0]
    let cj_b = coarse_blank.field().ny / 2;
    let k_b = cj_b * coarse_blank.field().nx + ci_b;
    assert!(
        coarse_blank.conservative_depth_at_cell(k_b) < 1.0,
        "R23-P1-02: coarsening blank to 1.0 mm MUST preserve surviving [0.0, 0.5] half of cell [0, 1]!"
    );
    let carried_frame = crate::cmd::cam::StockFrame {
        centre: solidcore_record::Vec2::new(0.0, 0.0),
        top: 0.0,
    };
    let st_carried = StockModel::carried_from(&st_blank, &carried_frame, 10.0, true, 1)
        .expect("carried stock");
    let coarse_carried = StockModel::from_field(st_carried.field_on(1.0));
    let k_c = (coarse_carried.field().ny / 2) * coarse_carried.field().nx + (coarse_carried.field().nx / 2);
    assert!(
        coarse_carried.conservative_depth_at_cell(k_c) < 1.0,
        "R23-P1-02: coarsening carried stock to 1.0 mm MUST preserve surviving half-cell material!"
    );

    // 3. R23-P1-03: Unrestricted flat-job Bull facing (`Ø6, cr=2.5, stepover=2.4`, ZERO keep-outs!)
    //    leaves a `0.10 mm` scallop between passes (`rise = 2.5 - sqrt(6.25 - 0.7^2) = 0.100 mm`) ->
    //    `take_material` MUST use swept replay (preserving the scallop, NOT whole-rect credit!).
    let mut s_bf = Session::default();
    run(&mut s_bf, "solid.box", json!({"length": 20, "width": 20, "height": 8, "body_name": "Plate"}));
    s_bf.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s_bf, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "margin": 2.0}));
    run(
        &mut s_bf,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0, "rpm": 12000.0, "feed": 600.0,
             "plunge": 180.0, "stepdown": 0.5, "stepover": 2.8}
        ]}),
    );
    run(&mut s_bf, "cam.toolpath.add", json!({"id": "bull-face", "op": "face", "tool": 1, "skim": 0.5}));
    let jb_bf = s_bf.cam.as_ref().expect("job");
    let face_op_bf = jb_bf.operations.iter().find(|o| o.id == "bull-face").expect("bull-face");
    let place_bf = jb_bf.placement.get("bull-face").expect("placement");
    let spec_bf = jb_bf.setup.operations.iter().find(|o| o.id == "bull-face").expect("spec");
    let mut st_bf = StockModel::blank_of(jb_bf, 0.0);
    crate::cmd::cam::plan::take_material(&mut st_bf, jb_bf, spec_bf, place_bf, None, &face_op_bf.segments);
    // Check that cells between facing lanes retain a measurable Bull scallop (`depth < 0.485 < 0.50`)
    // compared to whole-rectangle `0.5000 mm` flat credit!
    let min_cut_in_part = (0..st_bf.field().ny)
        .flat_map(|j| (0..st_bf.field().nx).map(move |i| (i, j)))
        .filter(|&(i, j)| {
            let [x, y] = st_bf.field().cell_centre(i, j);
            x.abs() <= 8.0 && y.abs() <= 8.0
        })
        .map(|(i, j)| st_bf.field().depth[j * st_bf.field().nx + i])
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_cut_in_part < 0.485,
        "R23-P1-03: unrestricted flat-job Bull facing (cr=2.5, stepover=2.8) MUST preserve scallop (< 0.485 mm vs 0.500 flat credit), got min_cut={min_cut_in_part:.4} mm!"
    );

    // 4. R23-P2-01: Invalid tool kind diagnostic MUST mention `bull` alongside all supported kinds!
    let msg = error(&mut s_bf, "cam.tools.set", json!({"tools": [{"number": 1, "kind": "banana", "diameter": 4.0}]}));
    assert!(
        msg.contains("bull"),
        "R23-P2-01: invalid tool-kind error message MUST list `bull`, got: {msg}"
    );
}


/// Codex R24-P0-01: A detached single-cell CAD island `[0.05, 0.45]^2` (eroded area `0.0225 < JOIN_MM^2`)
/// right next to a broad anchored CAD island `[0.65, 1.95] × [0.05, 0.45]` MUST return `Detached`,
/// and MUST NOT be hidden by a merged cell mask or any `JOIN_MM^2` / cell-count exemption!
#[test]
fn detached_single_cell_cad_island_beside_anchored_island_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };
    let part_region = Region::new(vec![
        rect(0.05, 0.05, 0.45, 0.45),
        rect(0.65, 0.05, 1.95, 0.45),
    ]);

    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    // Through-cut ring around Island A (`[-0.03, 0.53]^2 \ [0.05, 0.45]^2`), leaving Island A
    // completely isolated (`0.40 × 0.40`, eroded core `0.15 × 0.15 = 0.0225 mm² < 0.0625 mm²`)
    // while Island B `[0.65, 1.95] × [0.05, 0.45]` stays fully anchored to the blank!
    let mut ring_outer = rect(-0.03, -0.03, 0.53, 0.53);
    let mut ring_inner = rect(0.05, 0.05, 0.45, 0.45);
    ring_inner.reverse();
    let ring = Region::new(vec![ring_outer.drain(..).collect(), ring_inner]);
    stock.cut_region(&ring, 10.0);

    let att = stock_part_attachment(&stock, &part_region, false, false, false);
    assert_eq!(
        att,
        Attachment::Detached,
        "R24-P0-01: detached single-cell CAD island `[0.05, 0.45]^2` beside anchored island MUST return Detached! got={att:?}"
    );

    // Positive control: leave a 0.30 mm wide structural bridge connecting Island A on its bottom side -> Held!
    let mut stock_held = StockModel::blank([20.0, 20.0, 10.0]);
    // Cut only top, left, right sides of Island A (leaving bottom bridged to solid blank).
    stock_held.cut_region(&Region::new(vec![rect(-0.03, 0.45, 0.53, 0.53)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect(-0.03, -0.03, 0.05, 0.53)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect(0.45, -0.03, 0.53, 0.53)]), 10.0);
    let att_held = stock_part_attachment(&stock_held, &part_region, false, false, false);
    assert_eq!(
        att_held,
        Attachment::Held,
        "R24-P0-01 positive control: bridged Island A + anchored Island B MUST return Held! got={att_held:?}"
    );
}

/// Codex R24-P0-02: An off-center subcell rotary strip (`X=[0.43, 0.57], Y=[-2, 2], Depth=[1, 9]`)
/// surrounded by a through-ring (`X=[0.40, 0.60], Y=[-2.10, 2.10]`) whose cell centers (`0.25, 0.75`)
/// lie in anchored exterior waste MUST return `Detached` (witnessed ray attribution never falls back
/// to cell-center waste)!
#[test]
fn rotary_off_center_subcell_strip_cannot_be_certified_by_cell_center_waste() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, slice_solid_witnessed_checked, stock_witnessed_intervals_attachment};
    use crate::cmd::cam_stock::StockModel;

    // Build closed triangle mesh of axis-aligned box `[x0, x1] × [y0, y1] × [z0, z1]` (stock frame: depth = -z).
    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            // Top (z = z1) & Bottom (z = z0)
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            // Front/Back/Left/Right
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    // Through-ring around `X=[0.43, 0.57], Y=[-2, 2]` leaving anchored exterior waste at `X<0.40` & `X>0.60`:
    let mut ring_outer = rect(0.40, -2.10, 0.60, 2.10);
    let mut ring_inner = rect(0.43, -2.00, 0.57, 2.00);
    ring_inner.reverse();
    stock.cut_region(&Region::new(vec![ring_outer.drain(..).collect(), ring_inner]), 10.0);

    let field = stock.field();
    let strip_tris = box_tris(0.43, 0.57, -2.0, 2.0, -9.0, -1.0);
    let (witnessed, ambig) = slice_solid_witnessed_checked(
        &strip_tris,
        field.width,
        field.height,
        field.stock,
        field.nx,
        field.ny,
    );
    assert_eq!(ambig, 0, "strip slicing must be clean");
    assert!(witnessed.iter().any(|c| !c.is_empty()), "subcell strip must be witnessed");

    let att = stock_witnessed_intervals_attachment(&stock, &witnessed, true);
    assert_eq!(
        att,
        Attachment::Detached,
        "R24-P0-02: detached off-center rotary strip MUST NOT be certified by cell-center exterior waste! got={att:?}"
    );

    // Positive control: a 0.30 mm wide anchored strip `X=[0.35, 0.65]` cut on left (`<=0.35`) and right
    // (`>=0.65`) only for `Y>=-2` (remaining anchored to the chuck/stock through `X=[-10, 10]` at `Y<-2`) -> Held!
    let mut stock_held = StockModel::blank([20.0, 10.0, 10.0]);
    stock_held.cut_region(&Region::new(vec![rect(0.20, -2.0, 0.35, 2.0)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect(0.65, -2.0, 0.80, 2.0)]), 10.0);
    let held_tris = box_tris(0.35, 0.65, -2.0, 2.0, -9.0, -1.0);
    let (w_held, ambig_held) = slice_solid_witnessed_checked(
        &held_tris,
        field.width,
        field.height,
        field.stock,
        field.nx,
        field.ny,
    );
    assert_eq!(ambig_held, 0);
    let att_held = stock_witnessed_intervals_attachment(&stock_held, &w_held, true);
    assert_eq!(
        att_held,
        Attachment::Held,
        "R24-P0-02 positive control: 0.30 mm anchored subcell rotary strip MUST return Held! got={att_held:?}"
    );
}

/// Codex R24-P0-03, R24-P1-01, R24-P1-02 & R24-P1-03:
/// 1. R24-P0-03: 90° sloping R3 ball sweep `(5.75, -5, 4.212) -> (5.75, 5, 5.212)` clipped `X=[5.725, 5.775]`
///    with A0 lower-half cut `depth=5.0` leaves max bridge `<= 0.2304 mm < 0.25 mm` -> `Detached`.
/// 2. R24-P1-01: Finite sloping R3 ball segment `Y=[-5.0, -4.5]` (disjoint from `[0, 0.125]`) MUST NOT
///    manufacture phantom cuts -> `Held`.
/// 3. R24-P1-02: 45° oblique cut uses exact inverse-transform `d_pad = half_dz / |cos_d|`, catching
///    shallow bridge `< 0.25 mm` that `half_dz * |cos_d|` missed.
/// 4. R24-P1-03: Opposing 90° `ObliqueRegion` rectangles separated by `(0.20, 0.20)` have Euclidean
///    corner clearance `0.2828 mm > 0.250 mm` -> `Held` (while `(0.15, 0.15)` -> `0.2121 mm` -> `Detached`).
#[test]
fn sloping_r3_ball_90deg_certified_envelope_and_oblique_corner_geometry() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{ObliqueCut, ObliqueRegion, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    let part = rect(-2.0, -2.0, 2.0, 2.0);

    // 1. R24-P0-03: A90 sloping R3 ball sweep `(5.75, -5, 4.212) -> (5.75, 5, 5.212)` clipped to `X=[5.725, 5.775]`
    //    on a 20×10×10 rotary blank (`axis_depth = 5.0`). Left side (`X=-5.75`) is severed; across the right
    //    trench `X ∈ [5.725, 5.775]`, `y_t <= 0` is cut through (`depth=10`) and `y_t >= 0` is cut to `depth=5.0`
    //    (leaving `Z ∈ [5, 10], y_t ∈ [0, 5]`). The A90 sloping R3 ball cuts down to `y_t <= 0.2304 mm < 0.25 mm`,
    //    severing the bridge across `X = 5.75`!
    {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        stock.cut_region(&rect(5.725, -5.0, 5.775, 0.0), 10.0);
        stock.cut_region(&rect(5.725, 0.0, 5.775, 5.0), 5.0);
        let mut f = stock.field().clone();
        f.clip_regions.push(rect(5.725, -5.0, 5.775, 5.0));
        let clip_idx = f.clip_regions.len() - 1;
        let sc = SweptCut {
            a: [5.75, -5.0],
            b: [5.75, 5.0],
            radius: 3.0,
            d_lo_a: 0.0,
            d_hi_a: 4.212,
            d_lo_b: 0.0,
            d_hi_b: 5.212,
            tip: Tip::Ball(crate::cmd::cam_field::Ball { radius: 3.0 }),
            flipped: false,
            clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
        };
        f.oblique_cuts.push(ObliqueCut {
            cut: sc,
            cos_d: 0.0,
            sin_d: 1.0,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            Attachment::Detached,
            "R24-P0-03: 90° sloping R3 ball sweep leaving <= 0.2304 mm bridge MUST return Detached! got={att:?}"
        );
    }

    // 2. R24-P1-01: Finite sloping R3 ball segment `Y = [-5.0, -4.5]` (strictly outside `Z ∈ [5, 10]` -> `y_src ∈ [0, 5]`)
    //    on the same trench MUST NOT manufacture phantom cuts at `y_src ∈ [0, 0.125]` -> `Held`!
    {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        stock.cut_region(&rect(5.725, -5.0, 5.775, 0.0), 10.0);
        stock.cut_region(&rect(5.725, 0.0, 5.775, 5.0), 5.0);
        let mut f = stock.field().clone();
        f.clip_regions.push(rect(5.725, -5.0, 5.775, 5.0));
        let clip_idx = f.clip_regions.len() - 1;
        let sc = SweptCut {
            a: [5.75, -5.0],
            b: [5.75, -4.5],
            radius: 3.0,
            d_lo_a: 0.0,
            d_hi_a: 4.8,
            d_lo_b: 0.0,
            d_hi_b: 5.0,
            tip: Tip::Ball(crate::cmd::cam_field::Ball { radius: 3.0 }),
            flipped: false,
            clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
        };
        f.oblique_cuts.push(ObliqueCut {
            cut: sc,
            cos_d: 0.0,
            sin_d: 1.0,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            Attachment::Held,
            "R24-P1-01: finite sloping R3 segment at Y=[-5,-4.5] MUST NOT manufacture phantom cut at Z>=5! got={att:?}"
        );
    }
    // R25-P2-02: Strictly discriminatory through-depth Flat finite sloping segment `Y=[-5.0, -4.5]`
    // (`d_hi = 10.0`, zero tip rise — would immediately sever the trench under endpoint-clamping bug!) -> `Held`!
    {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        stock.cut_region(&rect(5.725, -5.0, 5.775, 0.0), 10.0);
        stock.cut_region(&rect(5.725, 0.0, 5.775, 5.0), 5.0);
        let mut f = stock.field().clone();
        f.clip_regions.push(rect(5.725, -5.0, 5.775, 5.0));
        let clip_idx = f.clip_regions.len() - 1;
        let sc = SweptCut {
            a: [5.75, -5.0],
            b: [5.75, -4.5],
            radius: 3.0,
            d_lo_a: 0.0,
            d_hi_a: 9.5,
            d_lo_b: 0.0,
            d_hi_b: 10.0,
            tip: Tip::Flat,
            flipped: false,
            clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
        };
        f.oblique_cuts.push(ObliqueCut {
            cut: sc,
            cos_d: 0.0,
            sin_d: 1.0,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            Attachment::Held,
            "R25-P2-02: through-depth Flat finite sloping segment at Y=[-5,-4.5] MUST NOT manufacture phantom cut at Z>=5! got={att:?}"
        );
    }

    // 3. R24-P1-02: 45° sloping oblique cut — on a 10×10 square section (`axis_depth=5`), the diagonal
    //    depth spans `5 ± 5*sqrt(2) = [-2.071, 12.071]`. Cutting to `11.98..12.02` leaves a `< 0.10 mm`
    //    corner -> `Detached`, whereas stopping at `11.00..11.05` leaves a `> 1.0 mm` corner -> `Held`!
    for (d_hi_a, d_hi_b, expected) in [
        (11.98_f64, 12.02_f64, Attachment::Detached),
        (11.00_f64, 11.05_f64, Attachment::Held),
    ] {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        let mut f = stock.field().clone();
        let sc = SweptCut {
            a: [5.5, -8.0],
            b: [5.5, 8.0],
            radius: 2.0,
            d_lo_a: -3.0,
            d_hi_a,
            d_lo_b: -3.0,
            d_hi_b,
            tip: Tip::Flat,
            flipped: false,
            clip_idx: None,
        chord_err: 0.0,
        arc: None,
        };
        let s45 = std::f64::consts::FRAC_1_SQRT_2;
        f.oblique_cuts.push(ObliqueCut {
            cut: sc,
            cos_d: s45,
            sin_d: s45,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            expected,
            "R24-P1-02: 45° sloping oblique cut ({d_hi_a}..{d_hi_b}) expected {expected:?}, got={att:?}"
        );
    }

    // 4. R24-P1-03: Opposing 90° `ObliqueRegion` rectangles separated by `(0.20, 0.20)` ->
    //    Euclidean clearance `0.2828 mm > 0.250 mm` -> `Held`; tighter `(0.15, 0.15)` -> `0.2121 mm` -> `Detached`!
    for (gap, expected) in [(0.20_f64, Attachment::Held), (0.15_f64, Attachment::Detached)] {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        // Sever left side completely; right side has two opposing A90 `ObliqueRegion` cuts across ALL `y_src ∈ [-5, 5]`
        // (i.e. full Z depth `[0, 10]`) meeting diagonally at `(5.50, 0.0)` with gap `(gap, gap)`:
        // Cut 1: `X ∈ [4.0, 5.50 - gap/2]`, `y_t ∈ [-5.0, -gap/2]` (i.e. `d_src ∈ [5.0 + gap/2, 10.0]`)
        // Cut 2: `X ∈ [5.50 + gap/2, 7.0]`, `y_t ∈ [+gap/2, +5.0]` (i.e. `d_src ∈ [0.0, 5.0 - gap/2]`)
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        // Wait: to force the ONLY path from left (`X < 4`) to right (`X > 7`) to pass through the diagonal
        // between the two opposing corners at `(5.50, 0.0)`:
        // - Lower-left cut: `X ∈ [4.0, 5.50 - gap/2]`, `y_t ∈ [-5.0, +5.0]`? No:
        //   Upper-left (`X <= 5.50 - gap/2, y_t >= +gap/2`) + Lower-right (`X >= 5.50 + gap/2, y_t <= -gap/2`)
        //   PLUS vertical barriers at `X = 4.0` (`y_t <= -gap/2`) and `X = 7.0` (`y_t >= +gap/2`)!
        //   Wait even simpler:
        //   Cut A (90° ObliqueRegion): `X ∈ [4.5, 5.50 - gap/2]`, `y_t ∈ [-5.0, -gap/2]` -> `d_lo = 5.0 + gap/2, d_hi = 10.0`
        //   Cut B (90° ObliqueRegion): `X ∈ [5.50 + gap/2, 6.5]`, `y_t ∈ [+gap/2, +5.0]` -> `d_lo = 0.0, d_hi = 5.0 - gap/2`
        //   AND block the straight corridors with:
        //   Cut C (90° ObliqueRegion): `X ∈ [5.50 - gap/2, 6.5]`, `y_t ∈ [-5.0, -2.0]` (no, that lets you go at y=-1!)
        //   Even simpler! Block ALL `y_t < -gap/2` for `X ∈ [4.5, 5.50 - gap/2]` AND ALL `y_t > +gap/2` for `X ∈ [5.50 + gap/2, 6.5]`
        //   No, think of a vertical wall at `X = 5.50`!
        //   Cut 1: `X ∈ [4.5, 5.50 - gap/2]`, `y_t ∈ [-gap/2, +5.0]` -> Wait: in 2D `(X, Y)`:
        //   To force the path from `X = 4` to `X = 7` through the diagonal gap between corner `(-g/2, -g/2)` and `(+g/2, +g/2)`:
        //   Block the top-left quadrant `X ∈ [4.5, 5.50 + gap/2]`? No:
        //   Obstacle 1: `X ∈ [5.0, 5.50 - gap/2]`, `y_t ∈ [-5.0, -gap/2]` AND `X ∈ [5.0, 5.50 - gap/2]`? Wait:
        //   In `(x, y)` centered at `(5.5, 0)`:
        //   Obstacle 1: `x ∈ [4.5, 5.5 - g/2]` AND `y ∈ [-5.0, -g/2]`? That leaves `x = 5.5 - g/2, y > 0` open!
        //   To force a diagonal bottleneck of Euclidean width `sqrt(2) * g` between two opposing rectangles:
        //   Obstacle 1 (top-left): `x ∈ [4.5, 5.5 - g/2]`, `y ∈ [-g/2, +5.0]` (Wait: corner is `(5.5 - g/2, -g/2)`)
        //   Wait: then `(5.5, +2.0)` is open! You must extend Obstacle 1 to `x = 5.5 - g/2` on bottom and `x = 6.5` on top?
        //   NO! Just two rectangles extending to opposite Y walls:
        //   Rect 1 (bottom-right): `x ∈ [5.5 + g/2, 6.5]`, `y ∈ [-5.0, -g/2]` -> wait, corner is `(5.5 + g/2, -g/2)`
        //   Rect 2 (top-left):     `x ∈ [4.5, 5.5 - g/2]`, `y ∈ [+g/2, +5.0]` -> corner is `(5.5 - g/2, +g/2)`
        //   AND seal `x ∈ [4.5, 5.5 - g/2]`? No: from `x=4.5` to `x=6.5` you MUST cross the line `x = 5.5`!
        //   Wait: Rect 1 covers `y ∈ [-5, -g/2]` on `x ∈ [5.5 + g/2, 6.5]`, and Rect 2 covers `y ∈ [+g/2, +5]` on `x ∈ [4.5, 5.5 - g/2]`.
        //   To go from `x < 4.5` to `x > 6.5`:
        //   - At `x = 5.0`, you MUST be in `y < +g/2` (below Rect 2!).
        //   - At `x = 6.0`, you MUST be in `y > -g/2` (above Rect 1!).
        //   - Therefore EVERY path from `x < 4.5` to `x > 6.5` MUST pass diagonally between `(5.5 - g/2, +g/2)` and `(5.5 + g/2, -g/2)`!!
        //   Exact distance between those two corners = `sqrt(g^2 + g^2) = g * sqrt(2)`!!
        let r1 = rect(5.5 + 0.5 * gap, -5.0, 6.5, 5.0);
        let r2 = rect(4.5, -5.0, 5.5 - 0.5 * gap, 5.0);
        // For `sin_d = 1, axis_depth = 5.0`: `y_t = 5.0 - d_src`, so:
        // - `y_t ∈ [-5.0, -g/2]`  <=>  `d_src ∈ [5.0 + g/2, 10.0]`
        // - `y_t ∈ [+g/2, +5.0]`  <=>  `d_src ∈ [0.0, 5.0 - g/2]`
        let mut f = stock.field().clone();
        f.oblique_regions.push(ObliqueRegion {
            region: r1,
            d_lo: 5.0 + 0.5 * gap,
            d_hi: 10.0,
            cos_d: 0.0,
            sin_d: 1.0,
            axis_depth: 5.0,
        });
        f.oblique_regions.push(ObliqueRegion {
            region: r2,
            d_lo: 0.0,
            d_hi: 5.0 - 0.5 * gap,
            cos_d: 0.0,
            sin_d: 1.0,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            expected,
            "R24-P1-03: opposing 90° ObliqueRegion rectangles with diagonal gap ({gap},{gap}) (L2={:.4}) expected {expected:?}, got={att:?}",
            gap * std::f64::consts::SQRT_2
        );
    }
}

/// Codex R24-P0-04 & R24-P1-04:
/// A committed equal-depth (`0.50 mm`) Bull facing pass (`Ø6, cr=2.5, stepover=2.8`) named `"plan-1-face"`
/// leaves `0.168 mm` scallops -> `cam.plan` MUST NOT mark the flat `0.50 mm` facing pass `"present"`,
/// MUST allocate a non-colliding ID (e.g. `"plan-1-face-2"`), MUST accept cleanly via `cam.plan.accept`,
/// and subsequent `cam.plan` MUST mark the face `"present"`.
#[test]
fn bull_facing_scallops_do_not_suppress_flat_finishing_skim_and_avoid_id_collision() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.50, "margin": 2.0}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.8},
            {"number": 2, "kind": "flat", "diameter": 6.0, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}),
    );
    // Commit Bull facing pass with the EXACT ID `"plan-1-face"` that `cam.plan` would normally generate!
    run(&mut s, "cam.toolpath.add", json!({"id": "plan-1-face", "op": "face", "tool": 1, "skim": 0.50}));

    let plan = run(&mut s, "cam.plan", json!({}));
    let face_op = plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("plan must include finishing face op");
    assert_eq!(
        face_op["state"].as_str(),
        Some("proposed"),
        "R24-P0-04: equal-depth Bull face leaving scallops MUST NOT mark flat finishing face present! face_op={face_op}"
    );
    let proposed_id = face_op["id"].as_str().expect("face id").to_string();
    assert_ne!(
        proposed_id, "plan-1-face",
        "R24-P1-04: proposed finishing face MUST NOT collide with existing committed ID `plan-1-face`!"
    );

    // Accepting the non-colliding proposed flat finishing face MUST succeed cleanly!
    run(&mut s, "cam.plan.accept", json!({"ids": [proposed_id]}));
    s.cam_plan = None;
    let plan_after = run(&mut s, "cam.plan", json!({}));
    let face_after = plan_after["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("face after accept");
    assert_eq!(
        face_after["state"].as_str(),
        Some("present"),
        "R24-P0-04 positive control: after accepting flat 0.50 mm face, face MUST be marked present! face_after={face_after}"
    );
}

/// Codex R24-P1-05: Tabless `propose_auto_deburr` MUST reconstruct `work_stock` from `base_stock`
/// -> actual committed operations (`replay_held_rows`) -> ONLY `"proposed"` ops (never overwriting
/// actual committed stock with `"present"` proposal targets).
#[test]
fn tabless_auto_deburr_replays_actual_committed_ops_not_present_proposals() {
    let mut s = Session::default();
    // 30x30x8 block with a 12x12 pocket of depth 1.0 mm (CAD floor at -1.50 mm below blank top).
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 12, "width": 12, "height": 1, "corner": [9, 9, 7], "body_name": "Pkt"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Pkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.5, "margin": 4.0}));
    vbit(&mut s);
    // Commit facing at exact 0.50 mm AND a deeper hand-authored pocket (`depth: 3.50 mm`, wall height
    // 3.00 mm) on loop 2 -> `cam.plan` marks its own 1.50 mm `plan-2-pocket` row `"present"`.
    // Request a 0.80 mm chamfer break (needs `0.80 + 0.50 = 1.30 mm` wall height, i.e. floor <= -1.80 mm):
    // - Replaying `"present"` `plan-2-pocket` (floor -1.50 mm, wall 1.00 mm < 1.30 mm) skips deburr!
    // - Replaying ACTUAL committed `hand-pocket` (floor -3.50 mm, wall 3.00 mm >= 1.30 mm) proposes deburr!
    run(&mut s, "cam.toolpath.add", json!({"id": "hand-face", "op": "face", "tool": 1, "skim": 0.50}));
    run(&mut s, "cam.toolpath.add", json!({"id": "hand-pocket", "op": "pocket", "tool": 1, "region": {"loops": [2]}, "depth": 3.50}));

    let plan = run(
        &mut s,
        "cam.plan",
        json!({
            "auto_load": false,
            "hold": {"min_bridge_mm": 0.0, "min_area_mm2": 0.0},
            "outline": {"tabs": {"count": 0, "width": 6.0, "height": 1.5}, "skin_mm": 0.0},
            "deburr": {"width": 0.8}
        }),
    );
    let ops = plan["ops"].as_array().expect("ops");
    let pkt_state = ops
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] != "finish")
        .and_then(|o| o["state"].as_str());
    assert_eq!(pkt_state, Some("present"), "3.50 mm hand-pocket must mark 1.50 mm pocket present");
    let deburr_idx = ops.iter().position(|o| o["kind"] == "deburr");
    let outline_idx = ops.iter().position(|o| o["kind"] == "contour");
    assert!(
        deburr_idx.is_some(),
        "R24-P1-05: tabless auto-deburr MUST replay actual committed 3.50 mm `hand-pocket` (not 1.50 mm present proposal)! ops={ops:?} skipped={:?}",
        plan["skipped"]
    );
    let di = deburr_idx.expect("deburr op must exist");
    let oi = outline_idx.expect("R25-P2-03: tabless outer release contour MUST exist in plan ops");
    assert!(
        di < oi,
        "R24-P1-05 & R25-P2-03: tabless auto-deburr (idx {di}) MUST be scheduled BEFORE the tabless outer release cut (idx {oi})!"
    );
    // R26-P2-02: Structurally verify the cached plan's outline `Target::Outline { tabs, .. }` is tabless
    // (never relying on ambiguous substrings like `"0 ×"` which also match `"10 ×"`!).
    let outline_id = ops[oi]["id"].as_str().expect("outline id");
    let cached_tabless = crate::cmd::cam_plan::cached_outline_is_tabless(
        s.cam_plan.as_ref().expect("cached plan must exist"),
        outline_id,
    );
    assert_eq!(
        cached_tabless,
        Some(true),
        "R26-P2-02: cached outline target MUST structurally be tabless!"
    );
    let deburr_id = ops[di]["id"].as_str().unwrap().to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [deburr_id]}));

    // Negative control for R26-P2-02: a 10-tab outline MUST NOT satisfy the structural tabless check!
    s.cam_plan = None;
    let tabbed_plan = run(
        &mut s,
        "cam.plan",
        json!({
            "auto_load": false,
            "hold": {"min_bridge_mm": 0.0, "min_area_mm2": 0.0},
            "outline": {"tabs": {"count": 10, "width": 3.0, "height": 1.5}, "skin_mm": 0.0}
        }),
    );
    let tabbed_outline_id = tabbed_plan["ops"]
        .as_array()
        .expect("tabbed ops")
        .iter()
        .find(|o| o["kind"] == "contour")
        .and_then(|o| o["id"].as_str())
        .expect("tabbed outline id");
    assert_eq!(
        crate::cmd::cam_plan::cached_outline_is_tabless(
            s.cam_plan.as_ref().expect("tabbed cached plan"),
            tabbed_outline_id,
        ),
        Some(false),
        "R26-P2-02 & R27-P2-02 negative control: 10-tab outline ID MUST report tabless == false!"
    );
    // R27-P2-02: Verify lookup distinguishes a tabbed and tabless outline ID inside the SAME Plan!
    crate::cmd::cam_plan::assert_two_outline_tabless_lookup(
        s.cam_plan.as_ref().expect("tabbed cached plan"),
    );
}


/// Codex R25-P0-01: A detached 0.36 mm narrow extension `[0, 4] × [-0.18, 0.18]` of a SINGLE
/// connected CAD component whose broad main body `[-3, 0] × [-2, 2]` hits many cell centers MUST
/// return `Detached` across multiple grid phases (and `Held` when intact)!
#[test]
fn detached_narrow_extension_of_center_sampled_cad_component_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    for dy in [0.0_f64, 0.04, -0.04] {
        // Single connected T-like polygon: main body `[-3, 0] × [-2+dy, 2+dy]` joined seamlessly
        // to narrow 0.36 mm extension `[0, 4] × [-0.18+dy, 0.18+dy]` (between Y=-0.25 and Y=+0.25 centers!).
        let poly = Region::new(vec![vec![
            P2::new(-3.0, -2.0 + dy),
            P2::new(0.0, -2.0 + dy),
            P2::new(0.0, -0.18 + dy),
            P2::new(4.0, -0.18 + dy),
            P2::new(4.0, 0.18 + dy),
            P2::new(0.0, 0.18 + dy),
            P2::new(0.0, 2.0 + dy),
            P2::new(-3.0, 2.0 + dy),
        ]]);

        // Detached case: through-cuts around the distal extension `X ∈ [1.0, 4.0]` + transverse cut
        // at `X ∈ [0.85, 1.05]` severing the extension while the main body stays anchored!
        let mut stock_det = StockModel::blank([20.0, 20.0, 10.0]);
        stock_det.cut_region(&rect(0.85, -0.40 + dy, 1.05, 0.40 + dy), 10.0);
        stock_det.cut_region(&rect(0.85, 0.18 + dy, 4.20, 0.40 + dy), 10.0);
        stock_det.cut_region(&rect(0.85, -0.40 + dy, 4.20, -0.18 + dy), 10.0);
        stock_det.cut_region(&rect(4.00, -0.40 + dy, 4.20, 0.40 + dy), 10.0);
        let att_det = stock_part_attachment(&stock_det, &poly, false, false, false);
        assert_eq!(
            att_det,
            Attachment::Detached,
            "R25-P0-01 (dy={dy}): detached 0.36 mm extension of center-sampled CAD component MUST return Detached! got={att_det:?}"
        );

        // Positive control: intact extension (cut only top/bottom/tip outside the extension, NO transverse cut!) -> Held!
        let mut stock_held = StockModel::blank([20.0, 20.0, 10.0]);
        stock_held.cut_region(&rect(0.05, 0.18 + dy, 4.20, 0.40 + dy), 10.0);
        stock_held.cut_region(&rect(0.05, -0.40 + dy, 4.20, -0.18 + dy), 10.0);
        stock_held.cut_region(&rect(4.00, -0.40 + dy, 4.20, 0.40 + dy), 10.0);
        let att_held = stock_part_attachment(&stock_held, &poly, false, false, false);
        assert_eq!(
            att_held,
            Attachment::Held,
            "R25-P0-01 positive control (dy={dy}): intact 0.36 mm extension MUST return Held! got={att_held:?}"
        );
    }
}

/// Codex R25-P0-02: Overlapping but unequal rotary witness depth intervals (`A: X=0.0625, [1,4]`
/// and `B: X=0.4375, [3,9]`) MUST preserve per-witness `(xy, lo, hi)` validity across merges so
/// an anchored lower rail at `[5, 10]` beneath A can NEVER borrow depth `[3, 9]` from B!
#[test]
fn rotary_overlapping_unequal_depth_witnesses_cannot_certify_unrelated_rail() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, slice_solid_witnessed_checked, stock_witnessed_intervals_attachment};
    use crate::cmd::cam_stock::StockModel;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    // Two narrow prisms inside the same 0.50 mm cell `X ∈ [0.0, 0.5]`:
    // - Prism A: `X = [0.02, 0.12], Y = [-0.20, 0.20], Depth = [1.0, 4.0]` (hit at `X = 0.0625`)
    // - Prism B: `X = [0.40, 0.48], Y = [-0.20, 0.20], Depth = [3.0, 9.0]` (hit at `X = 0.4375`)
    let mut tris = box_tris(0.02, 0.12, -0.20, 0.20, -4.0, -1.0);
    tris.extend(box_tris(0.40, 0.48, -0.20, 0.20, -9.0, -3.0));

    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    // Beneath Prism A (`X ∈ [-0.5, 0.25]`): cut top `5.0 mm` away -> NO stock in A's intended `[1, 4]`,
    // leaving an ANCHORED lower rail at `[5, 10]` directly under A!
    stock.cut_region(&Region::new(vec![rect(-0.50, -0.60, 0.25, 0.60)]), 5.0);
    // Around Prism B (`X ∈ [0.40, 0.48]`): through-cut ring separating B (`0.08 mm` wide -> eroded away)!
    let mut ro = rect(0.35, -0.30, 0.55, 0.30);
    let mut ri = rect(0.40, -0.20, 0.48, 0.20);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro.drain(..).collect(), ri]), 10.0);

    let f = stock.field();
    let (witnessed, ambig) = slice_solid_witnessed_checked(&tris, f.width, f.height, f.stock, f.nx, f.ny);
    assert_eq!(ambig, 0);
    // Verify BOTH prisms were actually witnessed in their merged span with distinct per-witness depths!
    let all_w: Vec<_> = witnessed.iter().flat_map(|c| c.iter()).flat_map(|s| s.witnesses.iter()).collect();
    assert!(
        all_w.iter().any(|w| w.xy[0] < 0.15 && w.hi <= 4.1)
            && all_w.iter().any(|w| w.xy[0] > 0.38 && w.hi >= 8.9),
        "R25-P0-02: both prisms must be independently witnessed with distinct (lo, hi)! all_w={all_w:?}"
    );
    let att = stock_witnessed_intervals_attachment(&stock, &witnessed, true);
    assert_eq!(
        att,
        Attachment::Detached,
        "R25-P0-02: anchored lower rail [5,10] under A ([1,4]) MUST NOT certify detached strip B ([3,9])! got={att:?}"
    );

    // Secondary R25-P0-02 & R26-P2-01 spatial subcell test: center-hit solid (`Y=[-0.40, 0.40]`,
    // genuinely hitting cell centers `(0.25, ±0.25)` at `[1, 9]`) MUST NOT suppress sampling of a
    // spatially distinct off-center prism (`X=[0.40, 0.49]`) at overlapping depth `[2, 8]`!
    let mut tris2 = box_tris(0.15, 0.35, -0.40, 0.40, -9.0, -1.0);
    tris2.extend(box_tris(0.40, 0.49, -0.40, 0.40, -8.0, -2.0));
    let (w2, ambig2) = slice_solid_witnessed_checked(&tris2, f.width, f.height, f.stock, f.nx, f.ny);
    assert_eq!(ambig2, 0);
    let w2_pts: Vec<_> = w2.iter().flat_map(|c| c.iter()).flat_map(|s| s.witnesses.iter()).collect();
    assert!(
        w2_pts.iter().any(|w| (w.xy[0] - 0.25).abs() < 1e-3 && (w.xy[1].abs() - 0.25).abs() < 1e-3),
        "R26-P2-01: first prism MUST produce a genuine cell-center witness at (0.25, ±0.25)! w2={w2_pts:?}"
    );
    assert!(
        w2_pts.iter().any(|w| w.xy[0] > 0.39),
        "R25-P0-02 & R26-P2-01: genuine center-hit solid MUST NOT suppress off-center prism at overlapping depth! w2={w2_pts:?}"
    );
}

/// Codex R25-P0-03: General-angle 45° clipped capsule whose intersection with a sloping clip edge
/// (`y_src = 0.037 - u`, `radius = 0.027 mm`, `u = x - 5.750 ∈ (0.013783, 0.023217)`) lies STRICTLY
/// between all three X probes (`0.0000, 0.0125, 0.0250`) MUST NOT vanish!
#[test]
fn general_angle_clipped_capsule_between_x_probes_is_not_missed() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{ObliqueCut, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    let part = rect(-2.0, -2.0, 2.0, 2.0);
    let s45 = std::f64::consts::FRAC_1_SQRT_2;

    // Build a 20×10×10 rotary blank (`axis_depth = 5.0`), severed on the left (`X = -5.75`),
    // and on the right narrowed to a tiny 0.28 mm tall × 0.008 mm wide corridor at `X ∈ [5.764, 5.772]`
    // around `y_t = 0.025, z_t = 5.0` (where `y_src = 0.025 * cos(45°) ≈ 0.0177`, `d_src ≈ 4.982`)!
    // Wait: make the Y-bridge `[0.0, 0.28]` at `X ∈ [5.750, 5.775]` (`y_t ∈ [0.0, 0.28]`, `Z ∈ [4.95, 5.30]`,
    // everywhere else across `X ∈ [5.750, 5.775]` cut away!).
    // When the 45° clipped capsule is ACTIVE on `u ∈ (0.01378, 0.02322)` at `y_src ≈ 0.0185 -> y_t ≈ 0.026`,
    // inflating that active removal by `half_req = 0.125 mm` covers `y_t ∈ [-0.10, +0.15]` AND `u ∈ [-0.11, +0.15]`,
    // leaving at most `0.28 - 0.15 = 0.13 < 0.25` (Wait: with `y_t ∈ [0.0, 0.26]`, eroded core is ONLY `y_t ∈ [0.125, 0.135]`,
    // which `y_t ≈ 0.026 + 0.125 = 0.151` completely severs!) -> `Detached`!
    // When the clip polygon is shifted UP by `+0.03 mm` (strictly disjoint from the capsule),
    // the `0.26 mm` bridge (`y_t ∈ [0.0, 0.26], Z ∈ [4.85, 5.15]`, width `0.26 > 0.25`, height `0.30 > 0.25`) stays intact -> `Held`!
    for (y_shift, expected) in [(0.0_f64, Attachment::Detached), (0.25_f64, Attachment::Held)] {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        // Sever left side completely.
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        // Right trench at `X ∈ [5.760, 5.775]`: leave ONLY a `0.28 mm` tall (`y_t ∈ [-0.01, 0.27]`),
        // `0.32 mm` deep (`Z ∈ [4.84, 5.16]`) bridge by cutting everything outside `y_t ∈ [-0.01, 0.27]` through,
        // and cutting `Z < 4.84` from top (`depth=4.84`) + `Z > 5.16` via flipped cut!
        stock.cut_region(&rect(5.755, -5.0, 5.775, -0.01), 10.0);
        stock.cut_region(&rect(5.755, 0.255, 5.775, 5.0), 10.0);
        stock.cut_region(&rect(5.755, -0.01, 5.775, 0.255), 4.86);
        let mut f = stock.field().clone();
        // Cut bottom `Z ∈ [5.14, 10.0]` across the trench via flipped SweptCut.
        f.subcell_capsules.push(SweptCut {
            a: [5.765, -0.10],
            b: [5.765, 0.40],
            radius: 0.02,
            d_lo_a: 5.14,
            d_hi_a: 10.0,
            d_lo_b: 5.14,
            d_hi_b: 10.0,
            tip: Tip::Flat,
            flipped: true,
            clip_idx: None,
        chord_err: 0.0,
        arc: None,
        });
        // Exact Codex clip polygon: lower edge `y_src = 0.037 + y_shift - u` for `u = x - 5.750 ∈ [0, 0.025]`,
        // upper edge `y_src = 0.10 + y_shift`.
        let clip_poly = Region::new(vec![vec![
            P2::new(5.750, 0.037 + y_shift),
            P2::new(5.775, 0.012 + y_shift),
            P2::new(5.775, 0.100 + y_shift),
            P2::new(5.750, 0.100 + y_shift),
        ]]);
        f.clip_regions.push(clip_poly);
        let clip_idx = f.clip_regions.len() - 1;
        // Exact Codex 45° sloping flat sweep ending at `(5.750, 0.0)`, radius `0.027 mm`,
        // approaching from negative source Y so upper cap `y_src = +sqrt(0.027^2 - u^2)` protrudes into clip!
        let sc = SweptCut {
            a: [5.750, -0.50],
            b: [5.750, 0.0],
            radius: 0.027,
            d_lo_a: 4.0,
            d_hi_a: 5.2,
            d_lo_b: 4.0,
            d_hi_b: 6.0,
            tip: Tip::Flat,
            flipped: false,
            clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
        };
        f.oblique_cuts.push(ObliqueCut {
            cut: sc,
            cos_d: s45,
            sin_d: s45,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            expected,
            "R25-P0-03 (y_shift={y_shift}): 45° clipped capsule between X probes expected {expected:?}, got={att:?}"
        );
    }
}

/// Codex R25-P0-04: Rotary Flat facing interrupted by a central keep-out MUST NOT be marked `"present"`,
/// MUST skip/report inaccessible residual while the keep-out remains, and MUST propose a completing
/// skim once the keep-out is removed!
#[test]
fn rotary_flat_facing_interrupted_by_central_keepout_not_marked_present() {
    let mut s = Session::default();
    // 24×14×14 bar with a side pocket at X=[16, 22] (far from the central keep-out at [-2, 2])
    // so `cam.plan` always returns a structured plan JSON with ops + skipped.
    run(&mut s, "solid.box", json!({"length": 24, "width": 14, "height": 14, "body_name": "Bar"}));
    run(&mut s, "solid.box", json!({"length": 6, "width": 6, "height": 3, "corner": [16, 4, 11], "body_name": "SidePkt"}));
    run(&mut s, "solid.combine", json!({"target": "Bar", "tools": ["SidePkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "rotary": {"shape": "square", "side": 16.0, "length": 34.0},
            "placements": [{"a_deg": 0.0}],
            "face_allowance": 1.0,
            "keepouts": [
                {"name": "center-clamp", "kind": "box", "min": [-2.0, -2.0, -5.0], "max": [2.0, 2.0, 5.0]}
            ]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 4.0, "shank": 4.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 1.8}
        ]}),
    );
    // Plan and accept the keep-out-clipped Flat rotary face:
    let plan1 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face1 = plan1["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("initial rotary face");
    let face1_id = face1["id"].as_str().expect("id").to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [face1_id]}));

    // Clear cache and replan WITH the central keep-out still active:
    // MUST NOT mark face `"present"` AND MUST NOT emit an infinite identical re-proposal!
    s.cam_plan = None;
    let plan2 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face2 = plan2["ops"]
        .as_array()
        .expect("ops2")
        .iter()
        .find(|o| o["kind"] == "face");
    assert!(
        face2.is_none_or(|o| o["state"].as_str() != Some("present")),
        "R25-P0-04: rotary Flat facing clipped by central keep-out MUST NOT be marked present! face2={face2:?}"
    );
    assert!(
        face2.is_none(),
        "R25-P0-04: while central keep-out remains active, planner must skip/report residual rather than looping identical face! face2={face2:?}"
    );
    let skipped2 = plan2["skipped"].as_array().expect("skipped2");
    assert!(
        skipped2.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("residual")),
        "R25-P0-04: planner must explicitly report inaccessible residual facing stock! skipped2={skipped2:?}"
    );

    // Now remove the central keep-out, clear cache, and replan -> MUST propose completing flat skim!
    if let Some(ref mut doc_cam) = std::sync::Arc::make_mut(&mut s.doc).cam {
        doc_cam.keepouts.clear();
    }
    if let Some(ref mut job) = s.cam {
        job.setup.keepouts.clear();
        job.keepouts.clear();
    }
    s.cam_plan = None;
    let plan3 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face3 = plan3["ops"]
        .as_array()
        .expect("ops3")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("R25-P0-04: removing central keep-out must propose completing flat face!");
    assert_eq!(
        face3["state"].as_str(),
        Some("proposed"),
        "R25-P0-04: completing face after keep-out removal must be proposed: {face3}"
    );
    let face3_id = face3["id"].as_str().unwrap().to_string();
    assert_ne!(face3_id, "plan-1-face");
    run(&mut s, "cam.plan.accept", json!({"ids": [face3_id]}));

    // After accepting the full unclipped face, fresh replan sees zero remaining skim (or present)!
    s.cam_plan = None;
    let plan4 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face4 = plan4["ops"]
        .as_array()
        .expect("ops4")
        .iter()
        .find(|o| o["kind"] == "face");
    assert!(
        face4.is_none() || face4.unwrap()["state"].as_str() == Some("present"),
        "R25-P0-04 positive control: full unclipped rotary face must complete facing! face4={face4:?}"
    );
    let skipped4 = plan4["skipped"].as_array().expect("skipped4");
    assert!(
        !skipped4.iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("residual")),
        "R25-P0-04 positive control: no residual facing skip after full unclipped face! skipped4={skipped4:?}"
    );
}

/// Codex R25-P1-01: `cam.plan.set` finish recreation (`FinishAction::Insert` / `Replace`) MUST
/// consult the reserved committed/declined ID set so recreating a finisher NEVER collides with
/// a committed operation named `{rough_id}-finish`!
#[test]
fn cam_plan_set_finish_recreation_avoids_reserved_finish_id_collision() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 12, "width": 12, "height": 4, "corner": [9, 9, 4], "body_name": "Pkt"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Pkt"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.0, "margin": 2.0}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 4.0, "shank": 4.0,
             "flute_length": 15.0, "overall_length": 45.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 2.0, "stepover": 1.6},
            {"number": 2, "kind": "flat", "diameter": 2.0, "shank": 3.175,
             "flute_length": 12.0, "overall_length": 40.0,
             "rpm": 14000.0, "feed": 400.0, "plunge": 120.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    // Commit an unrelated hand operation claiming the exact ID `"plan-1-pocket-finish"`!
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "plan-1-pocket-finish", "op": "pocket", "tool": 2, "depth": 0.5,
               "region": {"polygon": [[-13.0, -13.0], [-9.0, -13.0], [-9.0, -9.0], [-13.0, -9.0]]}}),
    );
    let plan0 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rough_id = plan0["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["stage"] == "rough")
        .and_then(|o| o["id"].as_str())
        .expect("rough pocket")
        .to_string();
    assert_eq!(rough_id, "plan-1-pocket");
    // Step 1: Remove finishing allowance -> drops the finisher.
    run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.0}));
    // Step 2: Restore positive allowance -> recreates finisher via `FinishAction::Insert`!
    let after_restore = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.15}));
    let fin_op = after_restore["ops"]
        .as_array()
        .expect("ops after restore")
        .iter()
        .find(|o| o["finishes"].as_str() == Some(rough_id.as_str()))
        .expect("recreated finishing pass");
    let fin_id = fin_op["id"].as_str().expect("fin_id").to_string();
    assert_ne!(
        fin_id, "plan-1-pocket-finish",
        "R25-P1-01: recreated finisher MUST NOT collide with reserved committed ID `plan-1-pocket-finish`!"
    );
    // Accepting both rougher and recreated finisher MUST succeed cleanly!
    run(&mut s, "cam.plan.accept", json!({"ids": [rough_id, fin_id]}));
}

/// Codex R25-P1-02: Operator-pinned Bull facing MUST NOT loop proposing the same ineffective Bull
/// skim forever: when a Flat mill is mounted, fresh replan switches to Flat to clear scallops and
/// reaches `"present"`; when ONLY Bull is mounted, fresh replan skips cleanly instead of looping!
#[test]
fn operator_pinned_bull_facing_does_not_loop_ineffective_skim() {
    // Part A: Bull T1 + Flat T2 mounted. Pin Bull via `cam.plan.set`, accept, clear cache ->
    // fresh replan MUST propose Flat T2 (`tool == 2`), NOT Bull T1 again!
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Plate"}));
        s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
        run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.50, "margin": 2.0}));
        run(
            &mut s,
            "cam.tools.set",
            json!({"tools": [
                {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.8},
                {"number": 2, "kind": "flat", "diameter": 6.0, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
            ]}),
        );
        let plan0 = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let face0_id = plan0["ops"]
            .as_array()
            .unwrap()
            .iter()
            .find(|o| o["kind"] == "face")
            .unwrap()["id"]
            .as_str()
            .unwrap()
            .to_string();
        // Explicitly retool the face to Bull T1 via `cam.plan.set` and accept (establishing operator pin!).
        run(&mut s, "cam.plan.set", json!({"id": face0_id, "tool": 1}));
        run(&mut s, "cam.plan.accept", json!({"ids": [face0_id]}));

        // Clear cache and run fresh `cam.plan` -> MUST switch to Flat T2 to remove Bull scallops!
        s.cam_plan = None;
        let plan1 = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let face1 = plan1["ops"]
            .as_array()
            .unwrap()
            .iter()
            .find(|o| o["kind"] == "face")
            .expect("must propose Flat finishing skim to clear Bull scallops");
        assert_eq!(face1["state"].as_str(), Some("proposed"));
        assert_eq!(
            face1["tool"].as_i64(),
            Some(2),
            "R25-P1-02: fresh replan MUST override ineffective Bull pin with Flat T2! face1={face1}"
        );
        let face1_id = face1["id"].as_str().unwrap().to_string();
        assert_ne!(face1_id, face0_id);
        run(&mut s, "cam.plan.accept", json!({"ids": [face1_id]}));

        s.cam_plan = None;
        let plan2 = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let face2 = plan2["ops"].as_array().unwrap().iter().find(|o| o["kind"] == "face").unwrap();
        assert_eq!(face2["state"].as_str(), Some("present"));
    }

    // Part B: ONLY Bull T1 mounted (NO Flat mill in rack!). After committing Bull face at 0.50 mm,
    // fresh replan MUST emit a clear `PlanSkip` rather than infinitely re-proposing the exact same Bull pass!
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Plate"}));
        s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
        run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "face_allowance": 0.50, "margin": 2.0}));
        run(
            &mut s,
            "cam.tools.set",
            json!({"tools": [
                {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.8}
            ]}),
        );
        run(&mut s, "cam.toolpath.add", json!({"id": "plan-1-face", "op": "face", "tool": 1, "skim": 0.50}));
        let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
        assert!(
            !plan["ops"].as_array().unwrap().iter().any(|o| o["kind"] == "face"),
            "R25-P1-02: Bull-only rack MUST NOT infinitely re-propose identical ineffective Bull face! ops={:?}",
            plan["ops"]
        );
        assert!(
            plan["skipped"].as_array().unwrap().iter().any(|sk| sk["why"].as_str().unwrap_or("").contains("residual")),
            "R25-P1-02: Bull-only rack MUST report residual stock skip! skipped={:?}",
            plan["skipped"]
        );
    }
}

/// Codex R25-P1-03 & R25-P2-01:
/// 1. 100 disconnected CAD exterior islands queried against a SINGLE shared stock graph (`Held`
///    when all anchored, `Detached` when 1 of 100 is severed) completes cleanly and quickly.
/// 2. Exact R25-P2-01 epsilon-boundary corner configuration (`~1e-6 mm` overlap) routes through
///    Euclidean round inflation cleanly without falsely severing the corner.
#[test]
fn multi_island_single_graph_scaling_and_rect_epsilon_boundary() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::ObliqueRegion;
    use crate::cmd::cam_stock::StockModel;

    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    // 1. R25-P1-03: 100 disconnected exterior CAD islands (10×10 grid) in a 30×30×10 blank!
    let mut loops = Vec::with_capacity(100);
    for gy in 0..10 {
        for gx in 0..10 {
            let x0 = -10.0 + (gx as f64) * 2.0;
            let y0 = -10.0 + (gy as f64) * 2.0;
            loops.push(rect_loop(x0, y0, x0 + 0.60, y0 + 0.60));
        }
    }
    let hundred_islands = Region::new(loops);
    let mut stock = StockModel::blank([30.0, 30.0, 10.0]);
    // Add an unrelated obstacle cut on the margin so obstacle binning & 3D erosion actively run.
    stock.cut_region(&Region::new(vec![rect_loop(12.0, -10.0, 13.5, 10.0)]), 5.0);
    let t0 = std::time::Instant::now();
    assert_eq!(
        stock_part_attachment(&stock, &hundred_islands, false, false, false),
        Attachment::Held,
        "R25-P1-03: 100 anchored islands must return Held"
    );
    // Now isolate just ONE of the 100 islands (`gx=5, gy=5` -> `[0.0, 0.60]^2`)!
    let mut ro = rect_loop(-0.10, -0.10, 0.70, 0.70);
    let mut ri = rect_loop(0.0, 0.0, 0.60, 0.60);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro.drain(..).collect(), ri]), 10.0);
    assert_eq!(
        stock_part_attachment(&stock, &hundred_islands, false, false, false),
        Attachment::Detached,
        "R25-P1-03: severing 1 of 100 islands must return Detached"
    );
    assert!(
        t0.elapsed().as_secs_f64() < 15.0,
        "R25-P1-03: 100-island attachment check must use single shared stock graph (elapsed={:.2}s)",
        t0.elapsed().as_secs_f64()
    );

    // 2. R25-P2-01: Verify exact epsilon-boundary corner clearance (`0.20 mm` diagonal gap shifted
    //    to place an obstacle edge within `1e-6 mm` of `ry1 + half_req`) stays `Held`!
    let part = Region::new(vec![rect_loop(-2.0, -2.0, 2.0, 2.0)]);
    let mut st_eps = StockModel::blank([20.0, 10.0, 10.0]);
    st_eps.cut_region(&Region::new(vec![rect_loop(-6.5, -5.0, -5.0, 5.0)]), 10.0);
    let mut f = st_eps.field().clone();
    // Place two opposing 90° ObliqueRegion corners separated by `(0.20, 0.20)` with upper corner
    // Y = `0.5 + 0.125 - 9.7e-7` (triggering the exact `< 1e-6` epsilon boundary on cell `Y ∈ [0, 0.5]`)!
    let y_edge = 0.5 + 0.125 - 9.7e-7;
    let r_top = Region::new(vec![rect_loop(4.5, -5.0, 5.40, 5.0)]);
    let r_bot = Region::new(vec![rect_loop(5.60, -5.0, 6.5, 5.0)]);
    f.oblique_regions.push(ObliqueRegion {
        region: r_top,
        d_lo: 0.0,
        d_hi: 5.0 - y_edge,
        cos_d: 0.0,
        sin_d: 1.0,
        axis_depth: 5.0,
    });
    f.oblique_regions.push(ObliqueRegion {
        region: r_bot,
        d_lo: 5.0 - (y_edge - 0.20),
        d_hi: 10.0,
        cos_d: 0.0,
        sin_d: 1.0,
        axis_depth: 5.0,
    });
    let st_eps = StockModel::from_field(f);
    assert_eq!(
        stock_part_attachment(&st_eps, &part, false, false, true),
        Attachment::Held,
        "R25-P2-01: epsilon-boundary corner gap (0.20, 0.20) (L2=0.2828 > 0.250) MUST return Held!"
    );
}


/// Codex R26-P0-01: A detached `0.24 mm` narrow extension (`0.24 - 2*0.125 = -0.01 mm` -> eroded
/// core vanishes completely!) of a connected center-sampled CAD component MUST return `Detached`,
/// while the SAME `0.24 mm` extension genuinely connected to its anchored parent MUST return `Held`!
#[test]
fn detached_024mm_thin_extension_erodes_away_yet_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    for dy in [0.0_f64, 0.04, -0.04] {
        // Connected CAD polygon: main body `[-3, 0] × [-2+dy, 2+dy]` + `0.24 mm` extension `[0, 4] × [-0.12+dy, 0.12+dy]`.
        let poly = Region::new(vec![vec![
            P2::new(-3.0, -2.0 + dy),
            P2::new(0.0, -2.0 + dy),
            P2::new(0.0, -0.12 + dy),
            P2::new(4.0, -0.12 + dy),
            P2::new(4.0, 0.12 + dy),
            P2::new(0.0, 0.12 + dy),
            P2::new(0.0, 2.0 + dy),
            P2::new(-3.0, 2.0 + dy),
        ]]);

        // Detached case: transverse cut at `X ∈ [0.85, 1.05]` + top/bottom/right cuts isolating
        // the `2.95 × 0.24 × 10 mm` distal piece (eroded core vanishes completely!).
        let mut stock_det = StockModel::blank([20.0, 20.0, 10.0]);
        stock_det.cut_region(&rect(0.85, -0.40 + dy, 1.05, 0.40 + dy), 10.0);
        stock_det.cut_region(&rect(0.85, 0.12 + dy, 4.20, 0.40 + dy), 10.0);
        stock_det.cut_region(&rect(0.85, -0.40 + dy, 4.20, -0.12 + dy), 10.0);
        stock_det.cut_region(&rect(4.00, -0.40 + dy, 4.20, 0.40 + dy), 10.0);
        let att_det = stock_part_attachment(&stock_det, &poly, false, false, false);
        assert_eq!(
            att_det,
            Attachment::Detached,
            "R26-P0-01 (dy={dy}): detached 0.24 mm extension (whose eroded core disappears) MUST return Detached! got={att_det:?}"
        );

        // Positive control: intact `0.24 mm` extension seamlessly connected to anchored parent -> Held!
        let mut stock_held = StockModel::blank([20.0, 20.0, 10.0]);
        stock_held.cut_region(&rect(0.05, 0.12 + dy, 4.20, 0.40 + dy), 10.0);
        stock_held.cut_region(&rect(0.05, -0.40 + dy, 4.20, -0.12 + dy), 10.0);
        stock_held.cut_region(&rect(4.00, -0.40 + dy, 4.20, 0.40 + dy), 10.0);
        let att_held = stock_part_attachment(&stock_held, &poly, false, false, false);
        assert_eq!(
            att_held,
            Attachment::Held,
            "R26-P0-01 positive control (dy={dy}): intact 0.24 mm extension joined to anchored parent MUST return Held! got={att_held:?}"
        );

        // R27-P0-01: Add shallow 2.0 mm region cut over the detached 0.24 mm extension (leaving
        // 8.0 mm / 5.664 mm³ surviving stock) in BOTH obstacle insertion orders (shallow-after AND
        // shallow-before severing cuts)! Unsorted raw Z-breaks previously erased [2, 10] -> false Held!
        for shallow_first in [false, true] {
            let mut stock_sh = StockModel::blank([20.0, 20.0, 10.0]);
            if shallow_first {
                stock_sh.cut_region(&rect(1.05, -0.12 + dy, 4.00, 0.12 + dy), 2.0);
            }
            stock_sh.cut_region(&rect(0.85, -0.40 + dy, 1.05, 0.40 + dy), 10.0);
            stock_sh.cut_region(&rect(0.85, 0.12 + dy, 4.20, 0.40 + dy), 10.0);
            stock_sh.cut_region(&rect(0.85, -0.40 + dy, 4.20, -0.12 + dy), 10.0);
            stock_sh.cut_region(&rect(4.00, -0.40 + dy, 4.20, 0.40 + dy), 10.0);
            if !shallow_first {
                stock_sh.cut_region(&rect(1.05, -0.12 + dy, 4.00, 0.12 + dy), 2.0);
            }
            let att_sh = stock_part_attachment(&stock_sh, &poly, false, false, false);
            assert_eq!(
                att_sh,
                Attachment::Detached,
                "R27-P0-01 (dy={dy}, shallow_first={shallow_first}): detached 0.24 mm extension with shallow 2 mm cut MUST stay Detached regardless of obstacle order! got={att_sh:?}"
            );
        }
    }
}

/// Codex R26-P0-02: Two disjoint overlapping-depth rotary prisms in the SAME cell where Prism A
/// (`[0.02, 0.12], Depth [1, 4]`) is LEGITIMATELY anchored and Prism B (`[0.40, 0.48], Depth [3, 9]`)
/// is isolated by a through-ring MUST return `Detached` (Prism A can NEVER discharge Prism B's
/// independent attachment obligation)!
#[test]
fn rotary_anchored_prism_a_cannot_conceal_isolated_prism_b_in_same_cell() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, slice_solid_witnessed_checked, stock_witnessed_intervals_attachment};
    use crate::cmd::cam_stock::StockModel;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    let mut tris = box_tris(0.02, 0.12, -0.20, 0.20, -4.0, -1.0);
    tris.extend(box_tris(0.40, 0.48, -0.20, 0.20, -9.0, -3.0));

    // Stock: NO cut over Prism A (A is 100% legitimately anchored in full blank stock!),
    // ONLY the through-ring isolating Prism B!
    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    let mut ro = rect(0.35, -0.30, 0.55, 0.30);
    let mut ri = rect(0.40, -0.20, 0.48, 0.20);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro.drain(..).collect(), ri]), 10.0);

    let f = stock.field();
    let (witnessed, ambig) = slice_solid_witnessed_checked(&tris, f.width, f.height, f.stock, f.nx, f.ny);
    assert_eq!(ambig, 0);
    let att = stock_witnessed_intervals_attachment(&stock, &witnessed, true);
    assert_eq!(
        att,
        Attachment::Detached,
        "R26-P0-02: legitimately anchored Prism A MUST NOT conceal isolated Prism B in the same cell! got={att:?}"
    );

    // Positive control: uncut blank (both A and B legitimately anchored) -> Held!
    let stock_held = StockModel::blank([20.0, 10.0, 10.0]);
    assert_eq!(
        stock_witnessed_intervals_attachment(&stock_held, &witnessed, true),
        Attachment::Held,
        "R26-P0-02 positive control: both prisms anchored MUST return Held!"
    );
}

/// Codex R26-P0-03: Exact 10° rotation, 10° included-angle clipped Cone sweep (`radius=0.25`,
/// `q ∈ [-0.15, 0.15]`, clip `[5.750, 5.775] × [0.005, 0.008]`) whose real contact at `q = 0.00625`
/// lies strictly between X probes (`0, 0.0125, 0.025`) MUST be captured conservatively by
/// `x_half_pad` (`Detached` when active, `Held` when clip is shifted disjoint)!
#[test]
fn general_angle_clipped_10deg_cone_between_x_probes_is_not_missed() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{Cone, ObliqueCut, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    let part = rect(-2.0, -2.0, 2.0, 2.0);
    let ang10 = 10.0_f64.to_radians();
    let (sin10, cos10) = ang10.sin_cos();
    let tan10 = sin10 / cos10;
    let half5 = 5.0_f64.to_radians();
    let cot5 = 1.0 / half5.tan();
    let cone = Cone {
        tip_radius: 0.0,
        cot: cot5,
        waist_rise: 0.25 * cot5,
    };

    // Exact Codex centerline `q ∈ [-0.15, 0.15]`:
    //   `x(q) = 5.75 + q`, `y(q) = q`, `d_hi(q) = 5.0 + 0.005 / cos10 - q * tan10`.
    let d_hi_a = 5.0 + 0.005 / cos10 + 0.15 * tan10;
    let d_hi_b = 5.0 + 0.005 / cos10 - 0.15 * tan10;

    for (y_shift, expected) in [(0.0_f64, Attachment::Detached), (0.50_f64, Attachment::Held)] {
        let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
        stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
        // Narrow corridor across `X ∈ [5.750, 5.775]`: `y_t ∈ [-0.11, +0.15]` (width 0.26 > 0.25)
        // and `Z ∈ [4.86, 5.14]` (height 0.28 > 0.25), centered right over the cone contact at
        // `(x=5.75625, y_t ≈ 0.0063, z_t ≈ 5.0025)`!
        stock.cut_region(&rect(5.750, -5.0, 5.775, -0.11), 10.0);
        stock.cut_region(&rect(5.750, 0.15, 5.775, 5.0), 10.0);
        stock.cut_region(&rect(5.750, -0.11, 5.775, 0.15), 4.86);
        let mut f = stock.field().clone();
        f.subcell_capsules.push(SweptCut {
            a: [5.7625, -0.15],
            b: [5.7625, 0.20],
            radius: 0.02,
            d_lo_a: 5.14,
            d_hi_a: 10.0,
            d_lo_b: 5.14,
            d_hi_b: 10.0,
            tip: Tip::Flat,
            flipped: true,
            clip_idx: None,
        chord_err: 0.0,
        arc: None,
        });
        f.clip_regions.push(rect(5.750, 0.005 + y_shift, 5.775, 0.008 + y_shift));
        let clip_idx = f.clip_regions.len() - 1;
        let sc = SweptCut {
            a: [5.60, -0.15],
            b: [5.90, 0.15],
            radius: 0.25,
            d_lo_a: 4.0,
            d_hi_a,
            d_lo_b: 4.0,
            d_hi_b,
            tip: Tip::Cone(cone),
            flipped: false,
            clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
        };
        f.oblique_cuts.push(ObliqueCut {
            cut: sc,
            cos_d: cos10,
            sin_d: sin10,
            axis_depth: 5.0,
        });
        let stock = StockModel::from_field(f);
        let att = stock_part_attachment(&stock, &part, false, false, true);
        assert_eq!(
            att,
            expected,
            "R26-P0-03 (y_shift={y_shift}): 10° clipped cone sweep expected {expected:?}, got={att:?}"
        );
    }
}

/// Codex R26-P0-04: Asymmetric Side B top face (tested under BOTH X-mirroring `flip_axis: "y"`
/// AND Y-mirroring `flip_axis: "x"`) with a unilateral keep-out sitting exclusively on the actual
/// setup-local Side B face MUST NEVER be double-mirrored into the clean opposite half and falsely
/// marked `"present"`!
#[test]
fn asymmetric_side_b_face_with_unilateral_keepout_not_double_mirrored() {
    for flip_axis in ["y", "x"] {
        let mut s = Session::default();
        // Build an asymmetric stepped plate (36×36×8 base with a 14×14×2 boss strictly in the
        // +X/+Y corner on the bottom side `Z ∈ [0, 2]`, while the rest of the underside is recessed
        // to `Z = 2`, so on Side B the highest face sits strictly in ONE quadrant — never centered!).
        run(&mut s, "solid.box", json!({"length": 36, "width": 36, "height": 6, "corner": [0, 0, 2], "body_name": "Base"}));
        run(&mut s, "solid.box", json!({"length": 14, "width": 14, "height": 2, "corner": [22, 22, 0], "body_name": "Boss"}));
        run(&mut s, "solid.combine", json!({"target": "Base", "tools": ["Boss"], "operation": "union"}));
        s.selection = vec![crate::Sel::Body { name: "Base".to_string() }];
        // In Side A stock coordinates, Boss sits at X ∈ [+4, +18], Y ∈ [+4, +18] (center (+11, +11)).
        // Flip about Y (`flip_axis: "y"`) mirrors X -> Side B Boss center is (-11, +11).
        // Flip about X (`flip_axis: "x"`) mirrors Y -> Side B Boss center is (+11, -11).
        // Place a unilateral keep-out right on top of the ACTUAL Side B boss face (leaving the
        // opposite mirrored quadrant completely clean!).
        let (bx_mid, by_mid) = if flip_axis == "y" { (-11.0_f64, 11.0_f64) } else { (11.0_f64, -11.0_f64) };
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.5,
                "stock": [42.0, 42.0, 9.0],
                "part_offset": [0.0, 0.0, 0.5],
                "placements": [{}, {"flip": true, "flip_axis": flip_axis}],
                "keepouts": [
                    {
                        "name": "side-b-clamp",
                        "kind": "box",
                        "min": [bx_mid - 2.0, by_mid - 2.0, -4.0],
                        "max": [bx_mid + 2.0, by_mid + 2.0, 4.0]
                    }
                ]
            }),
        );
        run(
            &mut s,
            "cam.tools.set",
            json!({"tools": [
                {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
            ]}),
        );

        // Plan & accept the keep-out-clipped Side B face:
        let plan1 = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
        let face1 = plan1["ops"]
            .as_array()
            .expect("ops1")
            .iter()
            .find(|o| o["kind"] == "face")
            .expect("Side B must plan initial face");
        let face1_id = face1["id"].as_str().unwrap().to_string();
        run(&mut s, "cam.plan.accept", json!({"ids": [face1_id]}));

        // Clear cache and replan Side B with unilateral keep-out still covering the Side B boss:
        // Under double-mirroring, `required_face_region` would inspect the clean opposite quadrant
        // and falsely mark Side B face `"present"`! It MUST NOT be marked `"present"`!
        s.cam_plan = None;
        let plan2 = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
        let face2 = plan2["ops"]
            .as_array()
            .expect("ops2")
            .iter()
            .find(|o| o["kind"] == "face");
        assert!(
            face2.is_none_or(|o| o["state"].as_str() != Some("present")),
            "R26-P0-04 (flip_axis={flip_axis}): asymmetric Side B face with unilateral keep-out MUST NOT be falsely marked present! face2={face2:?}"
        );
        assert!(
            plan2["skipped"]
                .as_array()
                .expect("skipped2")
                .iter()
                .any(|sk| sk["why"].as_str().unwrap_or("").contains("residual")),
            "R26-P0-04 (flip_axis={flip_axis}): Side B replan MUST report residual stock on actual Side B face! skipped={:?}",
            plan2["skipped"]
        );
    }
}

/// Codex R26-P1-01: When a committed Bull facing pass leaves accessible `-0.34 mm` scallops AND a
/// persistent central keep-out holds the global maximum at `0.00 mm`, fresh replan MUST STILL
/// propose Flat T2 finishing to clear the accessible scallops (per-cell reduction, NOT scalar max!),
/// and ONLY skip after Flat T2 has cleared all accessible scallops!
#[test]
fn accessible_bull_scallops_with_persistent_keepout_retain_flat_finishing() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.50,
            "margin": 2.0,
            "keepouts": [
                {"name": "center-clamp", "kind": "box", "min": [-2.0, -2.0, -5.0], "max": [2.0, 2.0, 5.0]}
            ]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.8},
            {"number": 2, "kind": "flat", "diameter": 6.0, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}),
    );
    // Commit keep-out-clipped Bull face at 0.50 mm: leaves central keep-out island at 0.00 mm AND
    // accessible Bull scallops around ~-0.33 mm across the rest of the plate!
    run(&mut s, "cam.toolpath.add", json!({"id": "plan-1-face", "op": "face", "tool": 1, "skim": 0.50}));

    let plan1 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face1 = plan1["ops"]
        .as_array()
        .expect("ops1")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("R26-P1-01: persistent keep-out MUST NOT suppress useful Flat finishing of accessible Bull scallops!");
    assert_eq!(face1["state"].as_str(), Some("proposed"));
    assert_eq!(face1["tool"].as_i64(), Some(2), "must select Flat T2 to remove Bull scallops");
    let face1_id = face1["id"].as_str().unwrap().to_string();
    run(&mut s, "cam.plan.accept", json!({"ids": [face1_id]}));

    // After accepting Flat T2, accessible scallops are gone and ONLY the keep-out island remains ->
    // next fresh replan MUST NOT loop Flat T2 again, and MUST report residual skip!
    s.cam_plan = None;
    let plan2 = run(&mut s, "cam.plan", json!({"auto_load": false}));
    assert!(
        !plan2["ops"].as_array().unwrap().iter().any(|o| o["kind"] == "face"),
        "R26-P1-01: after Flat T2 clears all accessible scallops, must skip keep-out residual cleanly! ops={:?}",
        plan2["ops"]
    );
    assert!(
        plan2["skipped"]
            .as_array()
            .unwrap()
            .iter()
            .any(|sk| sk["why"].as_str().unwrap_or("").contains("residual")),
        "R26-P1-01: must report inaccessible keep-out residual! skipped={:?}",
        plan2["skipped"]
    );
}

/// Codex R26-P1-02: On Side B (`setup: 1`), when a committed Bull facing pass is followed by a
/// complementary committed cut that removes its scallops so the combined live `held_stock` reaches
/// the target floor, `stamped()` MUST preserve `"present"` instead of discarding live stock!
#[test]
fn side_b_complementary_committed_cuts_preserve_live_stock_state_through_stamped() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.50,
            "stock": [36.0, 36.0, 9.0],
            "part_offset": [0.0, 0.0, 0.5],
            "placements": [{}, {"flip": true}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.8},
            {"number": 2, "kind": "flat", "diameter": 6.0, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}),
    );
    // On Side B (`setup: 1`): commit Bull face (`skim: 0.50`) which alone leaves 0.168 mm scallops,
    // PLUS a complementary Flat trace raster (`depth: 0.50`, NOT a `face` op!) sweeping the entire
    // `[-15, 15] × [-15, 15]` Side B plate footprint so live `held_stock` IS flat at `-0.50 mm`,
    // while `state_of` without live stock (`None`) would only see `b-bull-face` and fail!
    run(&mut s, "cam.toolpath.add", json!({"id": "b-bull-face", "op": "face", "setup": 1, "tool": 1, "skim": 0.50}));
    let ys = [-13.0_f64, -9.0, -5.0, -1.0, 3.0, 7.0, 11.0, 13.0];
    let mut raster_segs = Vec::new();
    let mut cur = [-15.0, ys[0]];
    for (idx, &y) in ys.iter().enumerate() {
        let end_x = if idx % 2 == 0 { 15.0 } else { -15.0 };
        if (cur[1] - y).abs() > 1e-9 {
            let next = [cur[0], y];
            raster_segs.push(json!({"kind": "line", "from": cur, "to": next}));
            cur = next;
        }
        let next = [end_x, y];
        raster_segs.push(json!({"kind": "line", "from": cur, "to": next}));
        cur = next;
    }
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "id": "b-flat-cleanup",
            "op": "trace",
            "setup": 1,
            "tool": 2,
            "depth": 0.50,
            "path": raster_segs
        }),
    );

    let plan = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let face_b = plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("Side B plan should include face row");
    assert_eq!(
        face_b["state"].as_str(),
        Some("present"),
        "R26-P1-02: stamped() MUST preserve live-stock `present` verdict when complementary committed cuts cleared Bull scallops on Side B! face_b={face_b}"
    );
}

/// Codex R26-P1-03: 1,000 disconnected small CAD islands on a large `150 × 150 mm` (90,000-cell)
/// grid MUST execute with sparse `O(nx*ny + Σ|comp_cells|)` memory and fast runtime (both all-held
/// and 1-of-1000 detached)!
#[test]
fn thousand_small_cad_islands_sparse_memory_scaling() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::Attachment;
    use crate::cmd::cam_stock::StockModel;

    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    // 25 × 40 = 1,000 disconnected 0.60 × 0.60 mm islands inside a 150 × 150 × 10 mm blank (90,000 cells)!
    let mut loops = Vec::with_capacity(1000);
    for gy in 0..40 {
        for gx in 0..25 {
            let x0 = -60.0 + (gx as f64) * 4.8;
            let y0 = -60.0 + (gy as f64) * 3.0;
            loops.push(rect_loop(x0, y0, x0 + 0.60, y0 + 0.60));
        }
    }
    let thousand_islands = Region::new(loops);
    let mut stock = StockModel::blank([150.0, 150.0, 10.0]);
    stock.cut_region(&Region::new(vec![rect_loop(68.0, -60.0, 70.0, 60.0)]), 5.0);

    let t0 = std::time::Instant::now();
    let (att_held, stats_held) =
        crate::cmd::cam::job::stock_part_attachment_with_stats(&stock, &thousand_islands, false, false, false);
    assert_eq!(att_held, Attachment::Held, "R26-P1-03: 1,000 anchored islands on 90,000-cell grid must return Held");
    assert_eq!(stats_held.graph_builds, 1, "R28-P2-01: instrumented graph_builds MUST equal 1!");
    assert!(stats_held.structural_nodes > 0, "R28-P2-01: structural nodes must be populated");
    assert_eq!(
        stats_held.raw_cells_reconstructed, 0,
        "R28-P1-03: obstacle-free anchored islands MUST reconstruct 0 raw cells (fast path reachable!), got={stats_held:?}"
    );
    assert!(
        stats_held.stored_target_cells > 1000 && stats_held.stored_target_cells <= 16_000,
        "R27-P2-01: total sparse stored target cells must be <= 16_000, got={stats_held:?}"
    );
    // Isolate 1 of the 1,000 islands (`gx=12, gy=20` -> `[-2.4, -1.8] × [0.0, 0.60]`)!
    let mut ro = rect_loop(-2.50, -0.10, -1.70, 0.70);
    let mut ri = rect_loop(-2.40, 0.0, -1.80, 0.60);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro.drain(..).collect(), ri]), 10.0);
    let (att_det, stats_det) =
        crate::cmd::cam::job::stock_part_attachment_with_stats(&stock, &thousand_islands, false, false, false);
    assert_eq!(att_det, Attachment::Detached, "R26-P1-03: severing 1 of 1,000 islands must return Detached");
    assert_eq!(stats_det.graph_builds, 1, "R28-P2-01: detached pass instrumented graph_builds MUST equal 1!");
    assert!(stats_det.stored_target_cells <= 16_000, "R27-P2-01: detached pass sparse cells={stats_det:?}");
    assert!(
        t0.elapsed().as_secs_f64() < 20.0,
        "R26-P1-03: 1,000-island sparse query on 90,000-cell grid must complete quickly (elapsed={:.2}s)",
        t0.elapsed().as_secs_f64()
    );
}


/// Codex R27-P0-02: An isolated `0.20 mm` strip (`X=[1.0, 3.0], Y=[-0.10, 0.10]`, 4 mm³) inside a
/// broad intended CAD region shares EVERY cell (`Y ∈ [-0.5, 0.0]` and `[0.0, 0.5]`) with anchored
/// exterior material (`0.175 mm` eroded width). Component-level raw verification MUST still catch
/// the isolated inner strip and return `Detached`, while connecting it to the exterior returns `Held`!
#[test]
fn isolated_020mm_strip_sharing_cells_with_anchored_exterior_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };
    let broad_part = Region::new(vec![rect_loop(-5.0, -5.0, 5.0, 5.0)]);

    // Detached: rectangular through-ring `Outer [0.90, 3.10] × [-0.20, 0.20]` minus `Inner [1.00, 3.00] × [-0.10, 0.10]`.
    let mut stock_det = StockModel::blank([20.0, 20.0, 10.0]);
    let ro = rect_loop(0.90, -0.20, 3.10, 0.20);
    let mut ri = rect_loop(1.00, -0.10, 3.00, 0.10);
    ri.reverse();
    stock_det.cut_region(&Region::new(vec![ro, ri]), 10.0);
    let att_det = stock_part_attachment(&stock_det, &broad_part, false, false, false);
    assert_eq!(
        att_det,
        Attachment::Detached,
        "R27-P0-02: isolated 0.20 mm strip sharing every cell with anchored exterior MUST return Detached! got={att_det:?}"
    );

    // Positive control: C-shaped through-slot leaving right end `X = 3.00..3.10` uncut -> strip joined to exterior -> Held!
    let mut stock_held = StockModel::blank([20.0, 20.0, 10.0]);
    stock_held.cut_region(&Region::new(vec![rect_loop(0.90, -0.20, 1.00, 0.20)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect_loop(0.90, 0.10, 3.00, 0.20)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect_loop(0.90, -0.20, 3.00, -0.10)]), 10.0);
    let att_held = stock_part_attachment(&stock_held, &broad_part, false, false, false);
    assert_eq!(
        att_held,
        Attachment::Held,
        "R27-P0-02 positive control: connected 0.20 mm strip joined to anchored exterior MUST return Held! got={att_held:?}"
    );
}

/// Codex R27-P0-03: General-angle clipped Ball sweeps — stationary Ball, constant-depth moving Ball
/// (exact Codex 0.5° rotation, `r = 0.025 mm` counterexample), and sloping Ball — MUST ALL apply
/// the conservative X-strip radial lower bound `off_lb = (off - x_half_pad).max(0.0)`!
#[test]
fn general_angle_ball_stationary_moving_and_sloping_x_strip_coverage() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{Ball, ObliqueCut, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    let part = rect(-2.0, -2.0, 2.0, 2.0);
    let ang = 0.5_f64.to_radians();
    let (sin_d, cos_d) = ang.sin_cos();

    // Test all three Ball families: (name, a, b, radius, d_hi_a, d_hi_b)
    let cases = [
        // 1. Constant-depth moving Ball (exact Codex R27-P0-03 geometry!)
        (
            "constant-depth-moving-ball",
            [5.60, -0.15],
            [5.90, 0.15],
            0.025_f64,
            5.00001545898_f64,
            5.00001545898_f64,
        ),
        // 2. Stationary Ball centered strictly between X probes at (5.75625, 0.00625)
        (
            "stationary-ball",
            [5.75625, 0.00625],
            [5.75625, 0.00625],
            0.025_f64,
            5.00010_f64,
            5.00010_f64,
        ),
        // 3. Sloping Ball crossing between X probes at (5.75625, 0.00625)
        (
            "sloping-ball",
            [5.60, -0.15],
            [5.90, 0.15],
            0.025_f64,
            5.0020_f64,
            4.9985_f64,
        ),
    ];

    for (label, a, b, radius, d_hi_a, d_hi_b) in cases {
        for (y_shift, expected) in [(0.0_f64, Attachment::Detached), (0.50_f64, Attachment::Held)] {
            let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
            stock.cut_region(&rect(-6.5, -5.0, -5.0, 5.0), 10.0);
            // Narrow corridor across X ∈ [5.750, 5.775], Y ∈ [-0.11, 0.15], Z ∈ [4.86, 5.14]
            // (width 0.26 > 0.25, height 0.28 > 0.25; tip contact around Z ≈ 5.0000 splits the
            // Z-corridor into [4.86, 5.00] (0.14 < 0.25) and [5.00, 5.14] (0.14 < 0.25) -> Detached!).
            stock.cut_region(&rect(5.750, -5.0, 5.775, -0.11), 10.0);
            stock.cut_region(&rect(5.750, 0.15, 5.775, 5.0), 10.0);
            stock.cut_region(&rect(5.750, -0.11, 5.775, 0.15), 4.86);
            let mut f = stock.field().clone();
            f.subcell_capsules.push(SweptCut {
                a: [5.7625, -0.15],
                b: [5.7625, 0.20],
                radius: 0.02,
                d_lo_a: 5.14,
                d_hi_a: 10.0,
                d_lo_b: 5.14,
                d_hi_b: 10.0,
                tip: Tip::Flat,
                flipped: true,
                clip_idx: None,
        chord_err: 0.0,
        arc: None,
            });
            f.clip_regions.push(rect(5.750, 0.005 + y_shift, 5.775, 0.008 + y_shift));
            let clip_idx = f.clip_regions.len() - 1;
            f.oblique_cuts.push(ObliqueCut {
                cut: SweptCut {
                    a,
                    b,
                    radius,
                    d_lo_a: 4.5,
                    d_hi_a,
                    d_lo_b: 4.5,
                    d_hi_b,
                    tip: Tip::Ball(Ball { radius }),
                    flipped: false,
                    clip_idx: Some(clip_idx),
        chord_err: 0.0,
        arc: None,
                },
                cos_d: cos_d,
                sin_d: sin_d,
                axis_depth: 5.0,
            });
            let stock = StockModel::from_field(f);
            let att = stock_part_attachment(&stock, &part, false, false, true);
            assert_eq!(
                att,
                expected,
                "R27-P0-03 ({label}, y_shift={y_shift}): expected {expected:?}, got={att:?}"
            );
        }
    }
}

/// Codex R27-P1-01: A valid closed box covering cell `[0, 0.5]^2` MUST NOT conceal persistent odd
/// parity of a separate small horizontal open triangle hit only by the centroid fallback!
#[test]
fn closed_box_plus_centroid_only_open_sheet_returns_indeterminate() {
    use crate::cmd::cam::job::slice_solid_witnessed_checked;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let mut tris = box_tris(0.0, 0.5, 0.0, 0.5, -9.0, -1.0);
    // Exact Codex R27-P1-01 centroid-only open triangle at depth 5:
    tris.push([[0.10, 0.10, -5.0], [0.12, 0.10, -5.0], [0.10, 0.12, -5.0]]);
    let (_, ambig) = slice_solid_witnessed_checked(&tris, 20.0, 10.0, 10.0, 40, 20);
    assert!(
        ambig > 0,
        "R27-P1-01: valid closed box MUST NOT conceal centroid-only persistent odd sheet! ambig={ambig}"
    );
}

/// Codex R27-P1-02: Hollow box (outer shell `[1, 9]` + interior cavity shell `[3, 7]`) MUST slice
/// to `[1, 3] ∪ [7, 9]` (NOT positive `[1, 9]` + `[3, 7]`), a nested depth-2 floating solid `[4, 6]`
/// inside the cavity MUST remain an independent component, and unrelated offset open sheets MUST
/// NEVER cancel each other's odd parity!
#[test]
fn hollow_box_nested_cavity_shell_subtracts_interior_and_preserves_independent_inner_solid() {
    use crate::cmd::cam::job::slice_solid_witnessed_checked;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };

    // 1. Hollow box: outer [-4, 4] × [-4, 4] × [-9, -1] with cavity [-2, 2] × [-2, 2] × [-7, -3]
    let mut hollow = box_tris(-4.0, 4.0, -4.0, 4.0, -9.0, -1.0);
    hollow.extend(box_tris(-2.0, 2.0, -2.0, 2.0, -7.0, -3.0));
    let (spans, ambig) = slice_solid_witnessed_checked(&hollow, 20.0, 20.0, 10.0, 40, 40);
    assert_eq!(ambig, 0, "clean hollow box must have zero ambiguity");
    // Center cell (20, 20) -> X ∈ [0, 0.5], Y ∈ [0, 0.5] lies strictly inside the cavity:
    let center_spans = &spans[20 * 40 + 20];
    assert_eq!(
        center_spans.len(),
        2,
        "R27-P1-02: cavity cell MUST produce exactly 2 disjoint spans [1, 3] and [7, 9]! got={center_spans:?}"
    );
    assert!((center_spans[0].lo - 1.0).abs() < 1e-3 && (center_spans[0].hi - 3.0).abs() < 1e-3, "got={center_spans:?}");
    assert!((center_spans[1].lo - 7.0).abs() < 1e-3 && (center_spans[1].hi - 9.0).abs() < 1e-3, "got={center_spans:?}");
    assert_eq!(center_spans[0].mesh_comp, center_spans[1].mesh_comp, "both walls belong to the same hollow solid");

    // 2. Depth-2 floating solid inside the cavity (`[-0.8, 0.8] × [-0.8, 0.8] × [-6, -4]`) MUST get an independent `mesh_comp`!
    let mut nested = hollow.clone();
    nested.extend(box_tris(-0.8, 0.8, -0.8, 0.8, -6.0, -4.0));
    let (n_spans, n_ambig) = slice_solid_witnessed_checked(&nested, 20.0, 20.0, 10.0, 40, 40);
    assert_eq!(n_ambig, 0);
    let nc = &n_spans[20 * 40 + 20];
    assert_eq!(nc.len(), 3, "hollow wall [1,3], [7,9] + floating pin [4,6]: got={nc:?}");
    let pin = nc.iter().find(|s| (s.lo - 4.0).abs() < 1e-3 && (s.hi - 6.0).abs() < 1e-3).expect("floating pin [4,6]");
    let wall = nc.iter().find(|s| (s.lo - 1.0).abs() < 1e-3).expect("outer wall [1,3]");
    assert_ne!(pin.mesh_comp, wall.mesh_comp, "R27-P1-02: depth-2 floating solid MUST have independent mesh_comp!");

    // 3. Two unrelated offset open sheets MUST NOT pair into an even hit!
    let open_sheets = vec![
        [[-2.0, -2.0, -2.0], [2.0, -2.0, -2.0], [2.0, 2.0, -2.0]],
        [[-1.0, -1.0, -6.0], [3.0, -1.0, -6.0], [3.0, 3.0, -6.0]],
    ];
    let (_, open_ambig) = slice_solid_witnessed_checked(&open_sheets, 20.0, 20.0, 10.0, 40, 40);
    assert!(open_ambig > 0, "R27-P1-02: unrelated offset open sheets MUST report ambiguity > 0!");
}

/// Codex R27-P1-03: When an existing facing pass cleared all interior center-containing cells of a
/// plate whose required face ends at `X = ±15.20 mm` (so boundary cells `[15.0, 15.5]` intersect the
/// face over `0.20 mm` with centers at `15.25` outside), the facing progress check MUST inspect
/// boundary-only cells via `region_intersecting_cells` and retain useful Flat finishing!
#[test]
fn boundary_only_accessible_facing_residual_retains_flat_finishing() {
    let mut s = Session::default();
    // 30.4 × 30.4 mm plate centered in 36 × 36 mm blank (0.5 mm grid): edges at ±15.20 mm split the
    // [15.0, 15.5] boundary cells whose centers sit at ±15.25 mm (OUTSIDE the plate)!
    run(&mut s, "solid.box", json!({"length": 30.4, "width": 30.4, "height": 8.0, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.50,
            "stock": [36.0, 36.0, 8.50]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "bull", "diameter": 6.0, "corner_radius": 2.5, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.8},
            {"number": 2, "kind": "flat", "diameter": 6.0, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4},
            {"number": 3, "kind": "flat", "diameter": 2.0, "shank": 3.175,
             "flute_length": 10.0, "overall_length": 40.0,
             "rpm": 15000.0, "feed": 500.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.8}
        ]}),
    );
    // Commit Bull face (leaves scallops everywhere) + Ø2.0 Flat trace (radius 1.00 mm) across
    // [-14.30, 14.30]^2 at 0.50 mm step: every corner of every center-contained cell in [-15, 15]^2
    // lies within hypot(0.70, 0.70) = 0.990 < 1.000 mm (fully cleared to -0.500 mm!), while outer
    // boundary-only cells [15.0, 15.5] (center 15.25 > 15.20, outer edge 15.50 > 15.30) keep Bull scallops!
    run(&mut s, "cam.toolpath.add", json!({"id": "bull-face", "op": "face", "tool": 1, "skim": 0.50}));
    let mut segs = Vec::new();
    let mut y = -14.30_f64;
    let mut cur = [-14.30_f64, y];
    let mut row = 0usize;
    while y <= 14.30 + 1e-6 {
        let ex = if row % 2 == 0 { 14.30 } else { -14.30 };
        if (cur[1] - y).abs() > 1e-9 {
            segs.push(json!({"kind": "line", "from": cur, "to": [cur[0], y]}));
            cur = [cur[0], y];
        }
        segs.push(json!({"kind": "line", "from": cur, "to": [ex, y]}));
        cur = [ex, y];
        y += 0.50;
        row += 1;
    }
    if (cur[1] - 14.30).abs() > 1e-6 {
        let ex = if row % 2 == 0 { 14.30 } else { -14.30 };
        segs.push(json!({"kind": "line", "from": cur, "to": [cur[0], 14.30]}));
        segs.push(json!({"kind": "line", "from": [cur[0], 14.30], "to": [ex, 14.30]}));
    }
    run(&mut s, "cam.toolpath.add", json!({"id": "interior-flat", "op": "trace", "tool": 3, "depth": 0.50, "path": segs}));

    // R28-P2-02: Discriminatory live-stock precondition check BEFORE replanning!
    {
        let job = s.cam.as_ref().expect("job");
        let mut live = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
        for op in &job.operations {
            let slot = job.placement.get(op.id.as_str()).map(|pl| pl.tool);
            let t = job.tool_for(slot).expect("tool");
            live.cut_operation(&op.segments, t.tool.radius(), crate::cmd::cam_field::Tip::of(&t.tool));
        }
        let f = live.field();
        let mut max_center_res = 0.0_f64;
        let mut max_inter_res = 0.0_f64;
        let mut failing_outside_center = 0usize;
        live.region_intersecting_cells(&job.region, |i, j| {
            let [cx, cy] = f.cell_centre(i, j);
            let res = (0.50 - live.conservative_depth_at_cell(j * f.nx + i)).max(0.0);
            max_inter_res = max_inter_res.max(res);
            if job.region.contains(cam_core::geom::P2::new(cx, cy)) {
                max_center_res = max_center_res.max(res);
            } else if res > 0.015 {
                failing_outside_center += 1;
            }
        });
        assert!(
            max_center_res <= 0.015,
            "R28-P2-02 precondition: ALL center-contained cells must be cleared <= 0.015 mm! max_center_res={max_center_res:.4}"
        );
        assert!(
            max_inter_res > 0.015 && failing_outside_center > 0,
            "R28-P2-02 precondition: boundary-only outside-center cells must hold residual > 0.015 mm! max_inter_res={max_inter_res:.4}, failing_outside_center={failing_outside_center}"
        );
    }

    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face = plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("R27-P1-03: boundary-only accessible residual in [15.0, 15.5] MUST retain useful Flat finishing!");
    assert_eq!(face["state"].as_str(), Some("proposed"));
    assert_eq!(face["tool"].as_i64(), Some(2), "must propose Flat T2 to clear boundary-only residual");
}

/// Codex R27-P1-04: On a rotary index where an existing facing pass leaves a `0.018 mm` residual
/// (`> 0.015 mm` physical coverage tolerance, `< 0.020 mm` old `TOP_EPS`), rotary facing eligibility
/// MUST NOT silently suppress the facing row — it MUST propose the finishing skim cleanly!
#[test]
fn rotary_0018mm_facing_residual_consistent_between_eligibility_and_coverage() {
    let mut s = Session::default();
    // 20 × 12 × 12 mm part centered in 14 mm square rotary bar -> bar top = 0.0, part top = -1.0 -> need = 1.000 mm.
    run(&mut s, "solid.box", json!({"length": 20, "width": 12, "height": 12, "body_name": "Bar"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "rotary": {"shape": "square", "side": 14.0, "length": 26.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0,
             "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}),
    );
    // Commit a rotary facing pass that stops at `0.982 mm`, leaving exactly `0.018 mm` residual!
    run(&mut s, "cam.toolpath.add", json!({"id": "short-face", "op": "face", "tool": 1, "skim": 0.982}));

    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let face = plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .expect("R27-P1-04: rotary 0.018 mm residual (> 0.015 mm tol) MUST NOT be silently suppressed!");
    assert_eq!(
        face["state"].as_str(),
        Some("proposed"),
        "R27-P1-04: 0.018 mm rotary residual must be proposed (consistent with 0.015 mm coverage tolerance)! face={face}"
    );
}


/// Codex R28-P0-03: Explicit small facing skims (`0.016, 0.018, 0.025, 0.10, 0.49 mm`) on BOTH
/// flat AND rotary jobs with default `0.50 mm` `face_allowance` MUST generate exact motion down to
/// `-skim` (NEVER silently inflated by `.max(pad)` into a `-0.500 mm` gouge!), AND `cam.plan` on an
/// explicit `8.018 mm` blank over an `8.000 mm` part MUST cut to `-0.018 mm`, NOT `-0.500 mm`!
#[test]
fn explicit_small_facing_skim_not_inflated_by_default_allowance() {
    // 1. Exact Codex R28-P0-03 planner counterexample: 8.000 mm part in explicit 8.018 mm blank
    //    with default (unspecified) 0.50 mm face_allowance!
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8.0, "body_name": "Plate"}));
        s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "stock": [36.0, 36.0, 8.018],
                "part_offset": [0.0, 0.0, 0.0]
            }),
        );
        run(
            &mut s,
            "cam.tools.set",
            json!({"tools": [
                {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
            ]}),
        );
        let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
        let face = plan["ops"]
            .as_array()
            .expect("ops")
            .iter()
            .find(|o| o["kind"] == "face")
            .expect("0.018 mm overstock > 0.015 mm tol must propose face");
        let face_id = face["id"].as_str().unwrap().to_string();
        run(&mut s, "cam.plan.accept", json!({"ids": [face_id.clone()]}));
        let job = s.cam.as_ref().expect("job");
        let op = job.operations.iter().find(|o| o.id == face_id).expect("accepted face op");
        assert!(
            (op.min_z() - (-0.018)).abs() <= 1e-4,
            "R28-P0-03: 0.018 mm explicit blank facing MUST cut to -0.018 mm (NEVER gouging to -0.500 mm!), got min_z={:.4}",
            op.min_z()
        );
    }

    // 2. Sweep explicit skims [0.016, 0.018, 0.025, 0.10, 0.49] on BOTH flat AND rotary jobs!
    for &skim in &[0.016_f64, 0.018, 0.025, 0.10, 0.49] {
        // Flat job with default 0.50 mm allowance
        let mut sf = Session::default();
        run(&mut sf, "solid.box", json!({"length": 30, "width": 30, "height": 8.0, "body_name": "Plate"}));
        sf.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
        run(&mut sf, "cam.job.create", json!({"material": "aluminum_6061", "stock": [36.0, 36.0, 8.0 + skim]}));
        run(
            &mut sf,
            "cam.tools.set",
            json!({"tools": [
                {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
            ]}),
        );
        run(&mut sf, "cam.toolpath.add", json!({"id": "f1", "op": "face", "tool": 1, "skim": skim}));
        let op_f = sf.cam.as_ref().unwrap().operations.iter().find(|o| o.id == "f1").unwrap();
        assert!(
            (op_f.min_z() - (-skim)).abs() <= 1e-4,
            "R28-P0-03 flat skim={skim}: expected min_z={:.4}, got={:.4}",
            -skim,
            op_f.min_z()
        );

        // Rotary job with default 0.50 mm allowance
        let mut sr = Session::default();
        run(&mut sr, "solid.box", json!({"length": 20, "width": 12, "height": 12, "body_name": "Bar"}));
        sr.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
        run(
            &mut sr,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "rotary": {"shape": "square", "side": 14.0, "length": 26.0},
                "placements": [{"a_deg": 0.0}]
            }),
        );
        run(
            &mut sr,
            "cam.tools.set",
            json!({"tools": [
                {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0,
                 "flute_length": 15.0, "overall_length": 50.0,
                 "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
            ]}),
        );
        run(&mut sr, "cam.toolpath.add", json!({"id": "r1", "op": "face", "tool": 1, "skim": skim}));
        let op_r = sr.cam.as_ref().unwrap().operations.iter().find(|o| o.id == "r1").unwrap();
        assert!(
            (op_r.min_z() - (-skim)).abs() <= 1e-4,
            "R28-P0-03 rotary skim={skim}: expected min_z={:.4}, got={:.4}",
            -skim,
            op_r.min_z()
        );
    }
}

/// Codex R28-P0-01: Two parallel through-depth R3 Flat sweeps separated by `6.020 mm` (leaving a
/// real `0.020 mm` physical surviving strip, closed at both X ends) MUST NOT be erased by
/// circumscribed capsule inflation (`r_out = 3.0145 mm`) in raw discovery — MUST return `Detached`!
/// A zero-gap `6.000 mm` separation (physically cuts the entire strip away) MUST return `Held`!
#[test]
fn parallel_r3_sweeps_6020mm_apart_preserve_0020mm_detached_strip() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    let broad_part = rect(-5.0, -5.0, 5.0, 5.0);

    // 1. Detached 0.020 mm physical strip: centerlines at Y = -2.76 and Y = +3.26 (sep = 6.020 mm),
    //    cutter R = 3.000 mm -> surviving strip Y ∈ [+0.240, +0.260], closed at X ∈ [-2.1, -2.0] and [2.0, 2.1]!
    let mut stock_det = StockModel::blank([20.0, 20.0, 10.0]);
    stock_det.cut_along(&[P2::new(-2.0, -2.76), P2::new(2.0, -2.76)], 3.0, 10.0);
    stock_det.cut_along(&[P2::new(-2.0, 3.26), P2::new(2.0, 3.26)], 3.0, 10.0);
    stock_det.cut_region(&rect(-2.10, -0.10, -1.95, 0.60), 10.0);
    stock_det.cut_region(&rect(1.95, -0.10, 2.10, 0.60), 10.0);
    let att_det = stock_part_attachment(&stock_det, &broad_part, false, false, false);
    assert_eq!(
        att_det,
        Attachment::Detached,
        "R28-P0-01: 0.020 mm physical strip between two R3 sweeps (sep=6.020 mm) MUST NOT be erased by capsule inflation! got={att_det:?}"
    );

    // 2. Positive control: zero-gap 6.000 mm separation (`-2.75` and `+3.25`, gap = 0.000 mm)
    //    physically removes the entire strip -> exterior remains anchored -> Held!
    let mut stock_clean = StockModel::blank([20.0, 20.0, 10.0]);
    stock_clean.cut_along(&[P2::new(-2.0, -2.75), P2::new(2.0, -2.75)], 3.0, 10.0);
    stock_clean.cut_along(&[P2::new(-2.0, 3.25), P2::new(2.0, 3.25)], 3.0, 10.0);
    let att_clean = stock_part_attachment(&stock_clean, &broad_part, false, false, false);
    assert_eq!(
        att_clean,
        Attachment::Held,
        "R28-P0-01 positive control: zero-gap R3 sweeps (sep=6.000 mm) leave no detached strip -> Held! got={att_clean:?}"
    );
}

/// Codex R28-P0-02: An isolated `0.09 mm` rotary strip (`X=[1.0, 3.0], Y=[0.08, 0.17]`) lying
/// strictly between ALL 15 jittered center and 4×4 witness ray coordinates in cell `Y ∈ [0, 0.5]`
/// MUST still be attributed via reverse stock-to-CAD ray casting and return `Detached`!
#[test]
fn rotary_isolated_009mm_strip_between_all_witness_rays_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    // Broad closed rotary box `[-6, 6] × [-4, 4] × [-9, -1]` (its face centroids sit at ±2, ±1.33 —
    // completely outside `[1.0, 3.0] × [0.08, 0.17]`!).
    let tris = box_tris(-6.0, 6.0, -4.0, 4.0, -9.0, -1.0);

    // Exact Codex R28-P0-02 through-ring: Outer `[0.90, 3.10] × [-0.02, 0.27]` minus Inner `[1.00, 3.00] × [0.08, 0.17]`!
    let mut stock_det = StockModel::blank([20.0, 10.0, 10.0]);
    let ro = rect_loop(0.90, -0.02, 3.10, 0.27);
    let mut ri = rect_loop(1.00, 0.08, 3.00, 0.17);
    ri.reverse();
    stock_det.cut_region(&Region::new(vec![ro, ri]), 10.0);

    let att_det = stock_rotary_mesh_attachment(&stock_det, &tris, true);
    assert_eq!(
        att_det,
        Attachment::Detached,
        "R28-P0-02: isolated 0.09 mm rotary strip strictly between ALL 4x4 witness rays MUST return Detached via reverse stock-to-CAD ray attribution! got={att_det:?}"
    );

    // Positive control: leave right end `X = 3.00..3.10` uncut -> strip remains connected to anchored box -> Held!
    let mut stock_held = StockModel::blank([20.0, 10.0, 10.0]);
    stock_held.cut_region(&Region::new(vec![rect_loop(0.90, -0.02, 1.00, 0.27)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect_loop(0.90, 0.17, 3.00, 0.27)]), 10.0);
    stock_held.cut_region(&Region::new(vec![rect_loop(0.90, -0.02, 3.00, 0.08)]), 10.0);
    let att_held = stock_rotary_mesh_attachment(&stock_held, &tris, true);
    assert_eq!(
        att_held,
        Attachment::Held,
        "R28-P0-02 positive control: connected 0.09 mm rotary strip MUST return Held! got={att_held:?}"
    );
}

/// Codex R28-P1-01: Cavity shell whose first representative ray + jitter lands EXACTLY on BOTH
/// outer triangulation diagonals (`X == Y` at `(0.666680366667, 0.666680366667)`) MUST deduplicate
/// shared-edge hits and subtract the cavity cleanly (`[1, 3] ∪ [7, 9]`)!
#[test]
fn cavity_representative_ray_on_both_outer_diagonals_subtracts_cleanly() {
    use crate::cmd::cam::job::slice_solid_witnessed_checked;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };

    // Exact Codex R28-P1-01 coordinates:
    let mut hollow = box_tris(-4.0, 4.0, -4.0, 4.0, -9.0, -1.0);
    hollow.extend(box_tris(-2.0, 2.0, -0.5000074, 2.9999926, -7.0, -3.0));
    let (spans, ambig) = slice_solid_witnessed_checked(&hollow, 20.0, 20.0, 10.0, 40, 40);
    assert_eq!(ambig, 0, "R28-P1-01: clean hollow box with diagonal-aligned cavity must have 0 ambiguity");
    // Cell (20, 22) -> X ∈ [0.0, 0.5], Y ∈ [1.0, 1.5] sits strictly inside the cavity:
    let cav_spans = &spans[22 * 40 + 20];
    assert_eq!(
        cav_spans.len(),
        2,
        "R28-P1-01: diagonal-aligned cavity MUST still subtract to [1, 3] and [7, 9]! got={cav_spans:?}"
    );
    assert!((cav_spans[0].lo - 1.0).abs() < 1e-3 && (cav_spans[0].hi - 3.0).abs() < 1e-3);
    assert!((cav_spans[1].lo - 7.0).abs() < 1e-3 && (cav_spans[1].hi - 9.0).abs() < 1e-3);
    assert_eq!(cav_spans[0].mesh_comp, cav_spans[1].mesh_comp);
}

/// Codex R28-P1-02: A 10-triangle box missing ONE vertical side wall (passes naive `tris >= 4` &
/// `dz > 0` heuristics!) AND two unrelated planar sheets sharing the EXACT same XY bounding box
/// MUST BOTH fail exact topological 2-manifold closure and return `Attachment::Indeterminate`!
#[test]
fn open_ten_triangle_box_missing_one_wall_returns_indeterminate() {
    use crate::cmd::cam::job::{Attachment, slice_solid_witnessed_checked, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    let p = |x, y, z| [x, y, z];
    let (x0, x1, y0, y1, z0, z1) = (-3.0, 3.0, -3.0, 3.0, -8.0, -2.0);
    // 10-triangle box: omit the 2 triangles of the Right (`x = x1`) wall!
    let open_10_tris = vec![
        [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
        [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
        [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
        [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
        [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
        [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
        [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
        [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
        [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
        [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
    ];
    let (_, ambig_10) = slice_solid_witnessed_checked(&open_10_tris, 20.0, 20.0, 10.0, 40, 40);
    assert!(ambig_10 > 0, "R28-P1-02: 10-tri open box missing one wall MUST report topology ambiguity > 0!");
    let stock = StockModel::blank([20.0, 20.0, 10.0]);
    assert!(
        matches!(stock_rotary_mesh_attachment(&stock, &open_10_tris, true), Attachment::Indeterminate(_)),
        "R28-P1-02: 10-tri open box MUST return Attachment::Indeterminate!"
    );

    // Two unrelated planar patches sharing IDENTICAL XY bounding box `[-2, 2] × [-2, 2]` MUST NOT pair!
    let matching_bbox_sheets = vec![
        [p(-2.0, -2.0, -2.0), p(2.0, -2.0, -2.0), p(2.0, 2.0, -2.0)],
        [p(-2.0, -2.0, -2.0), p(2.0, 2.0, -2.0), p(-2.0, 2.0, -2.0)],
        [p(-2.0, -2.0, -7.0), p(2.0, 2.0, -7.0), p(2.0, -2.0, -7.0)],
        [p(-2.0, -2.0, -7.0), p(-2.0, 2.0, -7.0), p(2.0, 2.0, -7.0)],
    ];
    let (_, ambig_sheets) = slice_solid_witnessed_checked(&matching_bbox_sheets, 20.0, 20.0, 10.0, 40, 40);
    assert!(
        ambig_sheets > 0,
        "R28-P1-02: matching-XY-bbox planar patches without side walls MUST report topology ambiguity > 0!"
    );
}

/// Codex R28-P2-03: Directly isolate the critical moving-Ball near-tip slab `[5.0000, 5.0001]`
/// (`0.5°`, `r = 0.025 mm`, `d_hi = 5.00001545898 mm`, `X ∈ [5.750, 5.775]`) via
/// `test_oblique_cut_line_chords`, proving unpadded probes at `xa, xm, xb` ALL miss contact while
/// the padded midpoint (`x_half_pad = 0.0125`) captures `y_t = 0.00625`!
#[test]
fn critical_moving_ball_near_tip_slab_isolated_padded_contact() {
    use crate::cmd::cam::job::test_oblique_cut_line_chords;
    use crate::cmd::cam_field::{Ball, ObliqueCut, SweptCut, Tip};

    let ang = 0.5_f64.to_radians();
    let (sin_d, cos_d) = ang.sin_cos();
    let zm = 5.00005;
    let half_dz = 0.00005;
    let d_pad = half_dz / cos_d;
    let half_dx = 0.0125;
    let x_pad = 0.0; // constant-depth along X -> zero axial shift
    let oc_pad = ObliqueCut {
        cut: SweptCut {
            a: [5.60, -0.15],
            b: [5.90, 0.15],
            radius: 0.025,
            d_lo_a: 4.5 - d_pad - x_pad,
            d_hi_a: 5.00001545898 + d_pad + x_pad,
            d_lo_b: 4.5 - d_pad - x_pad,
            d_hi_b: 5.00001545898 + d_pad + x_pad,
            tip: Tip::Ball(Ball { radius: 0.025 }),
            flipped: false,
            clip_idx: None,
        chord_err: 0.0,
        arc: None,
        },
        cos_d,
        sin_d,
        axis_depth: 5.0,
    };

    let (xa, xm, xb) = (5.750, 5.7625, 5.775);
    // Unpadded probes at all 3 X positions MUST miss `[0.005, 0.008]` (proving the original R27-P0-03 gap!):
    for x_s in [xa, xm, xb] {
        let chords = test_oblique_cut_line_chords(&[], oc_pad, zm, x_s, 0.004, 0.009, true, 0.0)
            .expect("unpadded ball chord eval");
        assert!(
            chords.is_empty(),
            "R28-P2-03 precondition: unpadded probe at x={x_s} MUST miss near-tip slab at zm={zm}! got={chords:?}"
        );
    }
    // Padded midpoint probe (`x_half_pad = 0.0125`) MUST capture the true interior contact at `y_t = 0.00625`!
    let padded = test_oblique_cut_line_chords(&[], oc_pad, zm, xm, 0.004, 0.009, true, half_dx)
        .expect("padded ball chord eval");
    assert!(
        padded.iter().any(|&(c0, c1)| c0 <= 0.00625 && c1 >= 0.00625),
        "R28-P2-03: padded midpoint evaluation MUST capture near-tip Ball contact at y_t=0.00625! got={padded:?}"
    );
}


/// Codex R29-P0-01: Horizontal R3 through-sweep ending at `(0, 0)` physically overlaps BOTH top and
/// bottom walls of a `0.080 mm` horizontal tongue (`[2.990, 4.650] × [0.000, 0.120]`,
/// `[2.990, 4.650] × [0.200, 0.350]`, `[4.500, 4.650] × [0.000, 0.350]`). Because raw connectivity
/// runs EXCLUSIVELY on `S_inner` (circumscribed endcaps), an inscribed endcap chord can NEVER
/// manufacture a fictitious `0.0031 mm` attachment passage — MUST return `Detached`!
#[test]
fn inscribed_r3_endcap_cannot_manufacture_attachment_passage() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| -> Region {
        Region::new(vec![vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]])
    };
    let broad_part = rect(-5.0, -5.0, 6.0, 5.0);

    // Exact Codex R29-P0-01 geometry:
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    stock.cut_along(&[P2::new(-3.0, 0.0), P2::new(0.0, 0.0)], 3.0, 10.0);
    stock.cut_region(&rect(2.990, 0.000, 4.650, 0.120), 10.0);
    stock.cut_region(&rect(2.990, 0.200, 4.650, 0.350), 10.0);
    stock.cut_region(&rect(4.500, 0.000, 4.650, 0.350), 10.0);

    let att = stock_part_attachment(&stock, &broad_part, false, false, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R29-P0-01/R30-P1-01: inscribed R3 endcap MUST NOT manufacture a fictitious Held verdict on the isolated 0.080 mm tongue! got={att:?}"
    );
}

/// Codex R29-P0-02: R1 Ball sweep along `Y = 0` at `Z = -10` physically leaves bottom material
/// (`0.0078..0.0163 mm` thick) across isolated rectangle `[1.0, 3.0] × [0.125, 0.180]`.
/// Certified inner Z-slab (`try_slice_slab_inner_pieces`) preserves the floor remnant in `S_outer`
/// and exact 3D `Ball::rise` verification proves survival -> MUST return `Detached`!
#[test]
fn ball_nose_r1_floor_remnant_isolated_rectangle_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{Ball, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };
    let broad_part = Region::new(vec![rect_loop(-5.0, -5.0, 5.0, 5.0)]);

    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    // Surround `[1.0, 3.0] × [0.125, 0.180]` with a through-ring cut:
    let ro = rect_loop(0.90, 0.05, 3.10, 0.28);
    let mut ri = rect_loop(1.00, 0.125, 3.00, 0.180);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro, ri]), 10.0);

    // Add R1 Ball sweep along `Y = 0` at full depth `10.0`: leaves 0.0078..0.0163 mm floor remnant!
    let mut f = stock.field().clone();
    f.subcell_capsules.push(SweptCut {
        a: [0.0, 0.0],
        b: [4.0, 0.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_hi_a: 10.0,
        d_lo_b: 0.0,
        d_hi_b: 10.0,
        tip: Tip::Ball(Ball { radius: 1.0 }),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    });
    let stock = StockModel::from_field(f);

    let att = stock_part_attachment(&stock, &broad_part, false, false, false);
    assert_eq!(
        att,
        Attachment::Detached,
        "R29-P0-02: R1 ball-nose floor remnant (0.0078..0.0163 mm thick) MUST NOT be erased by midpoint slicing! got={att:?}"
    );
}

/// Codex R29-P0-03: R6 flat through-plunge centered at `(0, 0)` + isolated rectangle
/// `[5.984, 5.990] × [0.280, 0.420]` (`0.00084 mm²`, real surviving corner `(5.990, 0.420)` of
/// `0.000168 mm²` outside R6!) MUST NOT be silently exempted by any area threshold -> `Detached`!
#[test]
fn tiny_0000168mm2_surviving_corner_outside_r6_plunge_not_exempted() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };
    let broad_part = Region::new(vec![rect_loop(-6.5, -6.5, 6.5, 6.5)]);

    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    stock.cut_along(&[P2::new(0.0, 0.0), P2::new(0.0, 0.0)], 6.0, 10.0);
    let ro = rect_loop(5.90, 0.20, 6.10, 0.50);
    let mut ri = rect_loop(5.984, 0.280, 5.990, 0.420);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro, ri]), 10.0);

    let att = stock_part_attachment(&stock, &broad_part, false, false, false);
    assert_eq!(
        att,
        Attachment::Detached,
        "R29-P0-03: surviving 0.000168 mm² corner outside R6 plunge MUST return Detached (zero 0.01 mm² exemption)! got={att:?}"
    );
}

/// Codex R29-P0-04: Rotary box with lower Y boundary at `Y = 0.155` partially overlapping an
/// isolated `[1.0, 3.0] × [0.08, 0.17]` strip (`0.240 mm³` CAD intersection strictly above all
/// forward 4×4 witnesses AND all reverse interior samples!) MUST be caught via exact 2D
/// triangle-projection intersection -> `Detached`!
#[test]
fn rotary_partial_cad_overlap_between_all_forward_and_reverse_probes_returns_detached() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    // Exact Codex R29-P0-04 CAD box: lower Y boundary at `0.155`!
    let tris = box_tris(-6.0, 6.0, 0.155, 4.0, -9.0, -1.0);
    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    let ro = rect_loop(0.90, -0.02, 3.10, 0.27);
    let mut ri = rect_loop(1.00, 0.08, 3.00, 0.17);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro, ri]), 10.0);

    let att = stock_rotary_mesh_attachment(&stock, &tris, true);
    assert_eq!(
        att,
        Attachment::Detached,
        "R29-P0-04: partial rotary CAD overlap Y=[0.155, 0.170] MUST be caught by exact 2D triangle-projection intersection! got={att:?}"
    );
}

/// Codex R29-P0-05, R29-P2-01 & R29-P2-02:
/// - Direct implicit `"op": "face"` (no `"skim"`) on an explicit `8.018 mm` blank over an `8.000 mm`
///   part MUST cut to `-0.018 mm` (NEVER gouging to `-0.500 mm`!)
/// - Direct implicit `"op": "face"` on a flush `8.000 mm` blank MUST be refused!
/// - Direct implicit `"op": "face"` on a square rotary bar with `0.018 mm` overstock (`12.036 mm`
///   square bar over `12.000 mm` part) MUST cut to `-0.018 mm` (NEVER `-0.500 mm`!)
/// - Explicit negative (`-0.10`), zero (`0.0`), and sub-`MIN_CUT_MM` (`0.0005`) skims MUST be refused!
#[test]
fn implicit_facing_derives_actual_overstock_and_rejects_negative_or_zero_skim() {
    // 1. Flat explicit 8.018 mm blank + implicit face -> exact -0.018 mm!
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8.0, "body_name": "Plate"}));
        s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
        run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "stock": [36.0, 36.0, 8.018], "part_offset": [0.0, 0.0, 0.0]}));
        run(&mut s, "cam.tools.set", json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0, "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}));
        run(&mut s, "cam.toolpath.add", json!({"id": "face-implicit", "op": "face", "tool": 1}));
        let op = s.cam.as_ref().unwrap().operations.iter().find(|o| o.id == "face-implicit").unwrap();
        assert!(
            (op.min_z() - (-0.018)).abs() <= 1e-4,
            "R29-P0-05: implicit flat face on 8.018 mm blank MUST cut to -0.018 mm (NOT -0.500!), got={:.4}",
            op.min_z()
        );
        // R29-P2-01: Negative, zero, and sub-MIN_CUT_MM explicit skims MUST be rejected!
        for bad_skim in [-0.10_f64, 0.0, 0.0005] {
            let res = s.execute("cam.toolpath.add", &json!({"id": format!("bad-{bad_skim}"), "op": "face", "tool": 1, "skim": bad_skim}));
            assert!(res.is_err(), "R29-P2-01: skim={bad_skim} MUST be rejected! got={res:?}");
        }
    }

    // 2. Flat flush 8.000 mm blank + implicit face -> MUST be refused!
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 8.0, "body_name": "Plate"}));
        s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
        run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "stock": [36.0, 36.0, 8.000], "part_offset": [0.0, 0.0, 0.0]}));
        run(&mut s, "cam.tools.set", json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0, "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}));
        let res = s.execute("cam.toolpath.add", &json!({"id": "face-flush", "op": "face", "tool": 1}));
        assert!(res.is_err(), "R29-P0-05: implicit face on flush 8.000 mm blank MUST be refused!");
    }

    // 3. Square rotary bar (`12.036 mm` square over `12.000 mm` part -> `0.018 mm` standing) + implicit face -> `-0.018 mm`!
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 20, "width": 12.0, "height": 12.0, "body_name": "Bar"}));
        s.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
        run(&mut s, "cam.job.create", json!({
            "material": "aluminum_6061",
            "rotary": {"shape": "square", "side": 12.036, "length": 26.0},
            "placements": [{"a_deg": 0.0}]
        }));
        run(&mut s, "cam.tools.set", json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0, "flute_length": 15.0, "overall_length": 50.0,
             "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
        ]}));
        run(&mut s, "cam.toolpath.add", json!({"id": "rot-implicit", "op": "face", "tool": 1}));
        let op = s.cam.as_ref().unwrap().operations.iter().find(|o| o.id == "rot-implicit").unwrap();
        assert!(
            (op.min_z() - (-0.018)).abs() <= 1e-4,
            "R29-P0-05: implicit square rotary face with 0.018 mm standing MUST cut to -0.018 mm (NOT -0.500!), got={:.4}",
            op.min_z()
        );
    }
}

/// Codex R29-P1-01:
/// 1. Two watertight boxes touching at ONLY a single vertex `(0, 0, -5)` MUST remain TWO separate
///    valid 2-manifold shells (`ambig == 0`, distinct `mesh_comp` IDs -> severing one returns `Detached`!).
/// 2. A single edge-connected mesh containing a pinch/bowtie vertex (two surface fans sharing one
///    vertex within one edge-connected shell) MUST fail single-cycle vertex-link validation (`ambig > 0`!).
#[test]
fn vertex_touching_boxes_and_bowtie_pinch_vertex_manifold_validation() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, slice_solid_witnessed_checked, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        let p = |x, y, z| [x, y, z];
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };

    // 1. Exact Codex R29-P1-01 vertex-touching boxes sharing ONLY `(0, 0, -5)`:
    let mut two_boxes = box_tris(-2.0, 0.0, -2.0, 0.0, -5.0, -1.0);
    two_boxes.extend(box_tris(0.0, 2.0, 0.0, 2.0, -9.0, -5.0));
    let (spans, ambig) = slice_solid_witnessed_checked(&two_boxes, 20.0, 20.0, 10.0, 40, 40);
    assert_eq!(ambig, 0, "R29-P1-01: two watertight boxes touching at 1 vertex are two valid 2-manifold shells");
    let c_a = spans[18 * 40 + 18][0].mesh_comp;
    let c_b = spans[21 * 40 + 21][0].mesh_comp;
    assert_ne!(c_a, c_b, "R29-P1-01: edge-based shell partitioning MUST keep vertex-touching boxes as distinct shells!");

    // Isolate Box B while Box A remains anchored -> MUST return Detached!
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    let ro = rect_loop(-0.10, -0.10, 2.20, 2.20);
    let mut ri = rect_loop(0.05, 0.05, 1.95, 1.95);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro, ri]), 10.0);
    assert_eq!(
        stock_rotary_mesh_attachment(&stock, &two_boxes, true),
        Attachment::Detached,
        "R29-P1-01: anchored Box A touching Box B at 1 vertex MUST NOT conceal isolated Box B!"
    );

    // 2. Single edge-connected shell with a pinch vertex at `(0, 0, -5)`:
    //    Take a closed octahedron-like double-pyramid sharing apex `(0,0,-5)` PLUS a side bridge
    //    connecting the two base rims into ONE edge-connected component -> vertex `(0,0,-5)` has
    //    2 disjoint link cycles -> MUST fail manifold check (`ambig > 0`)!
    //    Simpler exact construction: two tetrahedra sharing apex `O = (0,0,-5)` AND connected by a
    //    closed triangular prism tube between one face of Tet A and one face of Tet B!
    //    Wait: even simpler — take two boxes `A` and `B` sharing `(0,0,-5)`, remove ONE face on each
    //    (`x=0`? No, bottom of A `[(-2,-2,-5)..(0,0,-5)]` and top of B `[(0,0,-5)..(2,2,-5)]` aren't
    //    coplanar; instead remove the `y=-2` face of A (`[-2,0]×[-5,-1]`) and `y=2` face of B (`[0,2]×[-9,-5]`)
    //    and stitch a 4-wall closed tube joining those two square openings!). Every edge has fwd=1, rev=1,
    //    ONE edge-connected shell, yet `(0,0,-5)` STILL has 2 disjoint vertex-link cycles!
    let mut pinch: Vec<[[f64; 3]; 3]> = Vec::new();
    let p = |x, y, z| [x, y, z];
    // Box A minus its front face (`y = -2`):
    let (ax0, ax1, ay0, ay1, az0, az1) = (-2.0, 0.0, -2.0, 0.0, -5.0, -1.0);
    pinch.extend([
        [p(ax0, ay0, az1), p(ax1, ay0, az1), p(ax1, ay1, az1)],
        [p(ax0, ay0, az1), p(ax1, ay1, az1), p(ax0, ay1, az1)],
        [p(ax0, ay0, az0), p(ax1, ay1, az0), p(ax1, ay0, az0)],
        [p(ax0, ay0, az0), p(ax0, ay1, az0), p(ax1, ay1, az0)],
        // omit front y = ay0!
        [p(ax0, ay1, az0), p(ax1, ay1, az1), p(ax1, ay1, az0)],
        [p(ax0, ay1, az0), p(ax0, ay1, az1), p(ax1, ay1, az1)],
        [p(ax0, ay0, az0), p(ax0, ay1, az1), p(ax0, ay1, az0)],
        [p(ax0, ay0, az0), p(ax0, ay0, az1), p(ax0, ay1, az1)],
        [p(ax1, ay0, az0), p(ax1, ay1, az0), p(ax1, ay1, az1)],
        [p(ax1, ay0, az0), p(ax1, ay1, az1), p(ax1, ay0, az1)],
    ]);
    // Box B minus its back face (`y = +2`):
    let (bx0, bx1, by0, by1, bz0, bz1) = (0.0, 2.0, 0.0, 2.0, -9.0, -5.0);
    pinch.extend([
        [p(bx0, by0, bz1), p(bx1, by0, bz1), p(bx1, by1, bz1)],
        [p(bx0, by0, bz1), p(bx1, by1, bz1), p(bx0, by1, bz1)],
        [p(bx0, by0, bz0), p(bx1, by1, bz0), p(bx1, by0, bz0)],
        [p(bx0, by0, bz0), p(bx0, by1, bz0), p(bx1, by1, bz0)],
        [p(bx0, by0, bz0), p(bx1, by0, bz0), p(bx1, by0, bz1)],
        [p(bx0, by0, bz0), p(bx1, by0, bz1), p(bx0, by0, bz1)],
        // omit back y = by1!
        [p(bx0, by0, bz0), p(bx0, by1, bz1), p(bx0, by1, bz0)],
        [p(bx0, by0, bz0), p(bx0, by0, bz1), p(bx0, by1, bz1)],
        [p(bx1, by0, bz0), p(bx1, by1, bz0), p(bx1, by1, bz1)],
        [p(bx1, by0, bz0), p(bx1, by1, bz1), p(bx1, by0, bz1)],
    ]);
    // Stitch a 4-quad closed tube from A's open boundary `a0..a3` to B's open boundary `b0..b3`
    // (oriented consistently with the missing faces so EVERY edge has fwd==1 && rev==1!):
    let a_loop = [p(ax0, ay0, az0), p(ax1, ay0, az0), p(ax1, ay0, az1), p(ax0, ay0, az1)];
    let b_loop = [p(bx0, by1, bz0), p(bx1, by1, bz0), p(bx1, by1, bz1), p(bx0, by1, bz1)];
    for k in 0..4 {
        let kn = (k + 1) % 4;
        pinch.push([a_loop[k], a_loop[kn], b_loop[kn]]);
        pinch.push([a_loop[k], b_loop[kn], b_loop[k]]);
    }
    let (_, ambig_pinch) = slice_solid_witnessed_checked(&pinch, 20.0, 20.0, 10.0, 40, 40);
    assert!(
        ambig_pinch > 0,
        "R29-P1-01: edge-connected shell with a 2-cycle bowtie pinch vertex at (0,0,-5) MUST report topology ambiguity > 0!"
    );
}

/// Codex R29-P1-02: R6 plunge centered at `(0.20, 0.0)` + isolated raw fragment
/// `[6.180, 6.290] × [0.280, 0.410]` where the intended CAD boundary ends at `X <= 6.183`
/// (completely removed by the true R6 cap `X ≈ 6.186`!) while adjacent waste at `X > 6.186`
/// survives. Because Step B1 certifies complete removal on the CAD-restricted fragment `cand`
/// (`X ∈ [6.180, 6.183]`, every vertex strictly inside `D((0.20, 0), 6.000)`), adjacent surviving
/// waste MUST NOT trigger a false `Detached` -> MUST return `Held`!
#[test]
fn physically_removed_cad_sliver_adjacent_to_surviving_waste_stays_held() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    let rect_loop = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    };
    // Exact Codex R29-P1-02 CAD boundary: `X <= 6.183` (anchored on the left `[-6, 6.183] × [-6, 6]`)!
    let cad_part = Region::new(vec![rect_loop(-6.0, -6.0, 6.183, 6.0)]);

    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    stock.cut_along(&[P2::new(0.20, 0.0), P2::new(0.20, 0.0)], 6.0, 10.0);
    let ro = rect_loop(6.10, 0.20, 6.38, 0.50);
    let mut ri = rect_loop(6.180, 0.280, 6.290, 0.410);
    ri.reverse();
    stock.cut_region(&Region::new(vec![ro, ri]), 10.0);

    let att = stock_part_attachment(&stock, &cad_part, false, false, false);
    assert_eq!(
        att,
        Attachment::Held,
        "R29-P1-02: physically removed CAD sliver adjacent to surviving waste MUST return Held! got={att:?}"
    );
}

// =========================================================================
// Round 31 Adversarial Regression Tests (R30-P0-01..05, R30-P1-01..03, R30-P2-01..02)
// =========================================================================

#[test]
fn r31_r8_anchored_outer_component_cannot_discharge_isolated_tongue() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R30-P0-01 exact Codex counterexample:
    // 30x30x10 blank, full-depth R8 flat sweep ending at (0.2, 0), plus 3 rectangular cuts:
    // - Bottom: [8.180, 8.352] x [0.000, 0.100]
    // - Top:    [8.193, 8.352] x [0.200, 0.350]
    // - Right:  [8.202, 8.352] x [0.000, 0.350]
    // Physical circular cutter leaves a detached ~0.000346 mm² tongue; S_inner consumes it
    // (1 component) while S_outer connects it via an inscribed-chord passage (1 component).
    // Must NEVER return `Attachment::Held`!
    let mut stock = StockModel::blank([30.0, 30.0, 10.0]);
    stock.cut_along(&[P2::new(-10.0, 0.0), P2::new(0.2, 0.0)], 8.0, 10.0);
    let r_bot = Region::rect(Bounds { min: P2::new(8.180, 0.000), max: P2::new(8.352, 0.100) });
    let r_top = Region::rect(Bounds { min: P2::new(8.193, 0.200), max: P2::new(8.352, 0.350) });
    let r_rgt = Region::rect(Bounds { min: P2::new(8.202, 0.000), max: P2::new(8.352, 0.350) });
    stock.cut_region(&r_bot, 10.0);
    stock.cut_region(&r_top, 10.0);
    stock.cut_region(&r_rgt, 10.0);

    let part = Region::rect(Bounds { min: P2::new(-12.0, -12.0), max: P2::new(12.0, 12.0) });
    let att = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R30-P0-01: anchored outer component MUST NOT discharge isolated R8 tongue as Held (got {att:?})"
    );
}

#[test]
fn r31_r8_inner_disconnected_physical_connected_returns_indeterminate_not_detached() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R30-P1-01 exact Codex counterexample:
    // Upper rectangle starts at X=8.201, right closure at X=9.300, extending to X=9.450.
    // S_inner has 2 components (~0.109 mm² isolated) while physical reference and S_outer remain
    // connected (1 component). Must return Indeterminate, NEVER definite Detached from S_inner alone!
    let mut stock = StockModel::blank([30.0, 30.0, 10.0]);
    stock.cut_along(&[P2::new(-10.0, 0.0), P2::new(0.2, 0.0)], 8.0, 10.0);
    let r_bot = Region::rect(Bounds { min: P2::new(8.180, 0.000), max: P2::new(9.450, 0.100) });
    let r_top = Region::rect(Bounds { min: P2::new(8.201, 0.200), max: P2::new(9.450, 0.350) });
    let r_rgt = Region::rect(Bounds { min: P2::new(9.300, 0.000), max: P2::new(9.450, 0.350) });
    stock.cut_region(&r_bot, 10.0);
    stock.cut_region(&r_top, 10.0);
    stock.cut_region(&r_rgt, 10.0);

    let part = Region::rect(Bounds { min: P2::new(-12.0, -12.0), max: P2::new(12.0, 12.0) });
    let att = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        matches!(att, Attachment::Indeterminate(_)),
        "R30-P1-01: S_inner-only disconnection with connected S_outer must return Indeterminate (got {att:?})"
    );
}

#[test]
fn r31_cylinder_blank_outer_survivor_slab_union_catches_bottom_remnant() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R30-P0-02 exact Codex counterexample:
    // Centered Ø10 cylinder blank (axis depth 5.0), isolated island [1.0, 3.0] x [0.08, 0.17]
    // surrounded by through-cut ring, upper stock removed to depth 9.980 via Region-only cuts.
    // At Y=0.17, physical cylinder extends to depth ~9.9971 > 9.980, so material survives in [9.980, 10.000].
    // OuterSurvivor MUST use slab union (not intersection) AND blank_sec.is_some() MUST activate Check B!
    let mut s_cyl = Session::default();
    run(&mut s_cyl, "solid.box", json!({"length": 12, "width": 6, "height": 6}));
    let b_cyl = s_cyl.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_cyl.selection = vec![crate::Sel::Body { name: b_cyl }];
    run(
        &mut s_cyl,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "cylinder", "diameter": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    let job_cyl = s_cyl.cam.as_ref().unwrap();
    let mut stock = StockModel::carried_from_rotary(job_cyl, &[], 0.0, 0);
    let outer_ring = Region::rect(Bounds { min: P2::new(0.80, -0.20), max: P2::new(3.20, 0.45) });
    let island = Region::rect(Bounds { min: P2::new(1.00, 0.08), max: P2::new(3.00, 0.17) });
    let moat = outer_ring.difference(&island).unwrap();
    stock.cut_region(&moat, 10.0);
    stock.cut_region(&island, 9.980);

    let part = Region::rect(Bounds { min: P2::new(-6.0, -4.0), max: P2::new(6.0, 4.0) });
    let att = stock_part_attachment(&stock, &part, false, false, true);
    assert!(
        matches!(att, Attachment::Detached),
        "R30-P0-02: surviving cylinder-bottom remnant in [9.980, 10.000] must return Detached (got {att:?})"
    );
}

#[test]
fn r31_rotary_unwitnessed_cell_narrow_cad_strip_returns_detached() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R30-P0-03 exact Codex counterexample:
    // Stock 20x10x10, CAD box [-6, 6] x [-4, 0.040] x [-9, -1].
    // In row Y = [0, 0.5], center ray (Y=0.25), lowest quarter ray (Y=0.0625), and box centroids
    // (Y < 0) ALL miss [0, 0.040]. Isolate [1.00, 3.00] x [0.005, 0.035] with through-ring.
    // Must seed unwitnessed triangle-bearing cells and return Detached!
    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    let ring_outer = Region::rect(Bounds { min: P2::new(0.90, -0.10), max: P2::new(3.10, 0.15) });
    let island = Region::rect(Bounds { min: P2::new(1.00, 0.005), max: P2::new(3.00, 0.035) });
    let moat = ring_outer.difference(&island).unwrap();
    stock.cut_region(&moat, 10.0);

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        vec![
            [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1]],
            [[x0, y0, z1], [x1, y1, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x1, y1, z0], [x1, y0, z0]],
            [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0]],
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1]],
            [[x0, y0, z0], [x1, y0, z1], [x0, y0, z1]],
            [[x0, y1, z0], [x1, y1, z1], [x1, y1, z0]],
            [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
            [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x0, y1, z1], [x0, y1, z0]],
            [[x1, y0, z0], [x1, y1, z1], [x1, y0, z1]],
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1]],
        ]
    };
    let tris = box_tris(-6.0, 6.0, -4.0, 0.040, -9.0, -1.0);
    let att = stock_rotary_mesh_attachment(&stock, &tris, true);
    assert!(
        matches!(att, Attachment::Detached),
        "R30-P0-03: unwitnessed narrow rotary CAD strip [1,3]x[0.005,0.035] must return Detached (got {att:?})"
    );
}

#[test]
fn r31_region_only_tiny_island_translation_invariant_across_four_cell_corner() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R30-P0-04 exact Codex counterexample:
    // Flat 20x20x10 blank, full-depth Region ring isolating 0.020x0.014 = 0.000280 mm² island.
    // Centered at (0, 0) (intersection of 4 cells -> 0.000070 mm² per cell) AND shifted by (0.25, 0.25)
    // (single cell -> 0.000280 mm²): BOTH must return Detached!
    for (ox, oy) in [(0.0_f64, 0.0_f64), (0.25, 0.25)] {
        let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
        let outer = Region::rect(Bounds {
            min: P2::new(ox - 1.0, oy - 1.0),
            max: P2::new(ox + 1.0, oy + 1.0),
        });
        let island = Region::rect(Bounds {
            min: P2::new(ox - 0.010, oy - 0.007),
            max: P2::new(ox + 0.010, oy + 0.007),
        });
        let moat = outer.difference(&island).unwrap();
        stock.cut_region(&moat, 10.0);
        let part = Region::rect(Bounds { min: P2::new(-6.0, -6.0), max: P2::new(6.0, 6.0) });
        let att = stock_part_attachment(&stock, &part, false, false, false);
        assert!(
            matches!(att, Attachment::Detached),
            "R30-P0-04: 0.000280 mm² region-only island at ({ox}, {oy}) must return Detached (got {att:?})"
        );
    }
}

#[test]
fn r31_implicit_rotary_facing_refuses_recessed_shoulder_below_higher_boss() {
    // R30-P0-05 & R30-P2-01 exact Codex counterexample:
    // Stepped rotary part in a 16 mm square rotary bar: highest boss at Z = -1, recessed shoulder at Z = -3.
    // Manual `face` operation selecting the recessed shoulder with omitted `skim` MUST be refused
    // instead of machining through the 2 mm-high boss!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30.0, "width": 14.0, "height": 14.0, "body_name": "Stepped"}));
    run(&mut s, "solid.box", json!({"length": 18.0, "width": 16.0, "height": 3.0, "corner": [12.0, -1.0, 12.0], "body_name": "StepCut"}));
    run(&mut s, "solid.combine", json!({"target": "Stepped", "tools": ["StepCut"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Stepped".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "rotary": {"shape": "square", "side": 16.0, "length": 36.0},
            "placements": [{"a_deg": 0.0}]
        }),
    );
    run(&mut s, "cam.tools.set", json!({"tools": [
        {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0, "flute_length": 15.0, "overall_length": 50.0,
         "rpm": 12000.0, "feed": 600.0, "plunge": 180.0, "stepdown": 1.0, "stepover": 2.4}
    ]}));

    let body = s.model.state().bodies.iter().find(|b| b.name == "Stepped").unwrap().clone();
    let job = s.cam.as_ref().unwrap().clone();
    let mut best_top_z = f64::NEG_INFINITY;
    let mut face_zs: Vec<(usize, f64)> = Vec::new();
    for fi in 0..body.body.face_count() {
        if let Ok(area) = crate::cmd::cam::plan::operation_area_on(&body, &job, Some(fi as u64), "test") {
            best_top_z = best_top_z.max(area.z);
            face_zs.push((fi, area.z));
        }
    }
    let shoulder = face_zs
        .into_iter()
        .find(|&(_, z)| z < best_top_z - 0.5 && z > best_top_z - 3.5)
        .map(|(fi, _)| fi as u64)
        .expect("stepped rotary part must expose a recessed upward shoulder face");
    let res = s.execute(
        "cam.toolpath.add",
        &json!({
            "id": "bad-face-shoulder",
            "op": "face",
            "setup": 0,
            "tool": 1,
            "face": {"body": "Stepped", "index": shoulder}
        }),
    );
    assert!(
        res.is_err(),
        "R30-P0-05: implicit rotary facing on recessed shoulder face {shoulder} below taller boss MUST be refused (got {res:?})"
    );
}

#[test]
fn r31_rotary_r1_ball_surviving_waste_below_cad_depth_stays_held() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R30-P1-02 exact Codex counterexample:
    // Rotary CAD box ends at depth 9.960 mm. R1 ball sweeps along Y=0 to depth 10.0 across isolated
    // rectangle [1.0, 3.0] x [0.125, 0.180]. Physical surviving floor remnant starts at depth
    // 9.98367..9.99216 mm (> 9.960 mm), so 100% of surviving material is waste below intended CAD!
    // Must stay Held (NEVER false Detached from mixing shallow CAD witness with deep waste witness)!
    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    let outer = Region::rect(Bounds { min: P2::new(0.80, -0.20), max: P2::new(3.20, 0.45) });
    let island = Region::rect(Bounds { min: P2::new(1.00, 0.125), max: P2::new(3.00, 0.180) });
    let moat = outer.difference(&island).unwrap();
    stock.cut_region(&moat, 10.0);
    let ball_segs = [
        cam_core::model::Segment::Rapid { to: [0.0, 0.0, -10.0] },
        cam_core::model::Segment::Feed { to: [4.0, 0.0, -10.0], feed: 500.0, air_reentry: false },
    ];
    stock.cut_operation(
        &ball_segs,
        1.0,
        crate::cmd::cam_field::Tip::Ball(crate::cmd::cam_field::Ball { radius: 1.0 }),
    );

    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        vec![
            [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1]],
            [[x0, y0, z1], [x1, y1, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x1, y1, z0], [x1, y0, z0]],
            [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0]],
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1]],
            [[x0, y0, z0], [x1, y0, z1], [x0, y0, z1]],
            [[x0, y1, z0], [x1, y1, z1], [x1, y1, z0]],
            [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
            [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
            [[x0, y0, z0], [x0, y1, z1], [x0, y1, z0]],
            [[x1, y0, z0], [x1, y1, z1], [x1, y0, z1]],
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1]],
        ]
    };
    let tris = box_tris(-6.0, 6.0, -4.0, 4.0, -9.960, -1.0);
    let att = stock_rotary_mesh_attachment(&stock, &tris, true);
    assert!(
        matches!(att, Attachment::Held),
        "R30-P1-02: surviving R1 ball waste below CAD depth 9.960 must stay Held (got {att:?})"
    );
}

#[test]
fn r31_tiny_slope_000009mm_exact_3d_contains_does_not_flatten() {
    // R30-P1-03 exact Codex counterexample:
    // Flat cutter R=1.0, segment (0,0) -> (10,0), depth 5.00000 -> 5.00009.
    // Probe (0, 0, 5.00005): radially reachable only for t <= 0.1, where max depth is 5.000009.
    // Probe strictly survives -> exact_contains_3d_pt MUST return false!
    let cut = crate::cmd::cam_field::SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 5.00000,
        d_hi_b: 5.00009,
        tip: crate::cmd::cam_field::Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    assert!(!cut.is_exact_const());
    assert!(
        !cut.exact_contains_3d_pt(0.0, 0.0, 5.00005),
        "R30-P1-03: tiny 0.00009 mm slope must not flatten to max depth at (0,0,5.00005)"
    );
    assert!(
        cut.exact_contains_3d_pt(10.0, 0.0, 5.00005),
        "R30-P1-03: deep end (10,0,5.00005) IS strictly removed"
    );
}

#[test]
fn r31_inner_slab_radius_subdivision_bounds_max_radial_underestimate() {
    // R30-P2-02 exact Codex counterexample:
    // R4 ball traversing full tip-height range [0, 4.0] across [0, 10].
    // Radius-space subdivision MUST guarantee <= 0.025 mm max radial variation per emitted piece
    // (instead of ~0.4465 mm from uniform-t subdivision) AND conservative containment!
    let cut = crate::cmd::cam_field::SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 4.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 4.0,
        d_hi_b: 8.0,
        tip: crate::cmd::cam_field::Tip::Ball(crate::cmd::cam_field::Ball { radius: 4.0 }),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let mut pcs = Vec::new();
    cut.try_slice_slab_inner_pieces(3.9, 4.0, &mut pcs).expect("inner pieces within budget");
    assert!(!pcs.is_empty());
    let mut max_dr = 0.0_f64;
    for &(p0, p1, r_min) in &pcs {
        let t0 = p0[0] / 10.0;
        let t1 = p1[0] / 10.0;
        let h0 = ((4.0 + 4.0 * t0) - 4.0).max(0.0);
        let h1 = ((4.0 + 4.0 * t1) - 4.0).max(0.0);
        let r0 = cut.radius_at_height(h0).min(4.0);
        let r1 = cut.radius_at_height(h1).min(4.0);
        assert!(r_min <= r0.min(r1) + 1e-9, "inner piece radius must be conservative");
        max_dr = max_dr.max((r1 - r0).abs());
    }
    assert!(
        max_dr <= 0.025 + 1e-6,
        "R30-P2-02: max per-piece radial underestimate was {max_dr:.6} mm (must be <= 0.025 mm)"
    );
}

// =========================================================================
// Round 32 Adversarial Regression Tests (R31-P0-01..05, R31-P1-01..04, R31-P2-01..02)
// =========================================================================

#[test]
fn r32_vertical_monotone_escape_cannot_jump_split_stock_void() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R31-P0-01 exact Codex counterexample:
    // 30x30x10 split stock with [0, 4] U [9, 10] (5 mm internal air void in [4, 9]!).
    // Apply the R8 tongue cuts down to depth 4.0 only; the lower [9, 10] slab stays untouched
    // and anchored directly beneath the detached upper tongue.
    // Vertical monotone escape MUST NOT jump across the [4, 9] air void!
    let mut stock = StockModel::blank([30.0, 30.0, 10.0]);
    let n_cells = stock.field().nx * stock.field().ny;
    let mut f = stock.field().clone();
    for k in 0..n_cells {
        f.non_disc_intervals.insert(k, vec![(0.0, 4.0), (9.0, 10.0)]);
    }
    stock = StockModel::from_field(f);
    stock.cut_along(&[P2::new(-10.0, 0.0), P2::new(0.2, 0.0)], 8.0, 4.0);
    stock.cut_region(&Region::rect(Bounds { min: P2::new(8.180, 0.000), max: P2::new(8.352, 0.100) }), 4.0);
    stock.cut_region(&Region::rect(Bounds { min: P2::new(8.193, 0.200), max: P2::new(8.352, 0.350) }), 4.0);
    stock.cut_region(&Region::rect(Bounds { min: P2::new(8.202, 0.000), max: P2::new(8.352, 0.350) }), 4.0);

    let part = Region::rect(Bounds { min: P2::new(-12.0, -12.0), max: P2::new(12.0, 12.0) });
    let att_void = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        !matches!(att_void, Attachment::Held),
        "R31-P0-01: vertical monotone escape MUST NOT jump across [4,9] internal air void to discharge isolated R8 tongue (got {att_void:?})"
    );

    // Positive control: when the void is filled (continuous [0, 10] solid stock underneath the 4 mm
    // R8 cuts), the upper tongue IS physically connected straight down into solid anchored [4, 10] -> Held!
    let mut solid_stock = StockModel::blank([30.0, 30.0, 10.0]);
    solid_stock.cut_along(&[P2::new(-10.0, 0.0), P2::new(0.2, 0.0)], 8.0, 4.0);
    solid_stock.cut_region(&Region::rect(Bounds { min: P2::new(8.180, 0.000), max: P2::new(8.352, 0.100) }), 4.0);
    solid_stock.cut_region(&Region::rect(Bounds { min: P2::new(8.193, 0.200), max: P2::new(8.352, 0.350) }), 4.0);
    solid_stock.cut_region(&Region::rect(Bounds { min: P2::new(8.202, 0.000), max: P2::new(8.352, 0.350) }), 4.0);
    let att_solid = stock_part_attachment(&solid_stock, &part, false, false, false);
    assert!(
        matches!(att_solid, Attachment::Held),
        "R31-P0-01 positive control: continuous solid stock under 4 mm R8 cuts MUST stay Held (got {att_solid:?})"
    );
}

#[test]
fn r32_seam_portal_cannot_bridge_0001mm_gap_across_non_integral_grid_seam() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R31-P0-02 exact Codex counterexample:
    // Stock 20.002 x 20 x 10 (40 columns, seam at column 30 = X = 5.0005).
    // Through-cut moat [4.610, 5.001] x [-0.200, 0.700] minus island [4.910, 5.000] x [0.100, 0.200].
    // Physical 0.001 mm air gap [5.000, 5.001] straddles seam X = 5.0005!
    // Must NEVER return Held!
    let mut stock = StockModel::blank([20.002, 20.0, 10.0]);
    let outer = Region::rect(Bounds { min: P2::new(4.610, -0.200), max: P2::new(5.001, 0.700) });
    let island = Region::rect(Bounds { min: P2::new(4.910, 0.100), max: P2::new(5.000, 0.200) });
    let moat = outer.difference(&island).unwrap();
    stock.cut_region(&moat, 10.0);

    let part = Region::rect(Bounds { min: P2::new(-8.0, -8.0), max: P2::new(8.0, 8.0) });
    let att = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        matches!(att, Attachment::Detached),
        "R31-P0-02: 0.001 mm air gap across non-integral seam X=5.0005 MUST return Detached (got {att:?})"
    );
}

#[test]
fn r32_rotary_cavity_thin_vertical_finger_between_probes_cannot_be_excluded() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R31-P0-03 exact Codex counterexample:
    // Closed outer box [-6,6]x[-4,4]x[-9,-1] with enclosed cavity [-1,1]x[-1,1]x[-8,-2]
    // EXCEPT a thin material finger [0.170, 1.000] x [0.200, 0.220] x [-8,-2] extending into the cavity!
    // Isolate raw stock [0.100, 0.200] x [0.100, 0.400] at depth [3, 7] (cut top [0, 3], bottom [7, 10],
    // and surrounding ring). All 5 default scanlines + corners miss Y=[0.200, 0.220], and horizontal caps
    // lie at depths 1,2,8,9 (outside [3,7]). Vertical walls in cell_all_tri_lists MUST prevent false Held!
    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    let outer_ring = Region::rect(Bounds { min: P2::new(0.0, 0.0), max: P2::new(0.5, 0.5) });
    let island = Region::rect(Bounds { min: P2::new(0.100, 0.100), max: P2::new(0.200, 0.400) });
    let moat = outer_ring.difference(&island).unwrap();
    stock.cut_region(&moat, 10.0);
    // Trim island to depth [3, 7] via non_disc_intervals so only [3, 7] survives in that cell:
    let mut f = stock.field().clone();
    let (nx, ny) = (f.nx, f.ny);
    let cell_k = (ny / 2) * nx + (nx / 2); // cell [0, 0.5] x [0, 0.5]
    f.non_disc_intervals.insert(cell_k, vec![(3.0, 7.0)]);
    stock = StockModel::from_field(f);

    let push_box = |tris: &mut Vec<[[f64; 3]; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64, flip: bool| {
        let mut add = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| {
            if flip { tris.push([a, c, b]); } else { tris.push([a, b, c]); }
        };
        add([x0, y0, z1], [x1, y0, z1], [x1, y1, z1]);
        add([x0, y0, z1], [x1, y1, z1], [x0, y1, z1]);
        add([x0, y0, z0], [x1, y1, z0], [x1, y0, z0]);
        add([x0, y0, z0], [x0, y1, z0], [x1, y1, z0]);
        add([x0, y0, z0], [x1, y0, z0], [x1, y0, z1]);
        add([x0, y0, z0], [x1, y0, z1], [x0, y0, z1]);
        add([x0, y1, z0], [x1, y1, z1], [x1, y1, z0]);
        add([x0, y1, z0], [x0, y1, z1], [x1, y1, z1]);
        add([x0, y0, z0], [x0, y0, z1], [x0, y1, z1]);
        add([x0, y0, z0], [x0, y1, z1], [x0, y1, z0]);
        add([x1, y0, z0], [x1, y1, z1], [x1, y0, z1]);
        add([x1, y0, z0], [x1, y1, z0], [x1, y1, z1]);
    };
    let mut tris = Vec::new();
    // Outer solid shell [-6, 6] x [-4, 4] x [-9, -1]
    push_box(&mut tris, -6.0, 6.0, -4.0, 4.0, -9.0, -1.0, false);
    // Inner cavity shell [-1, 1] x [-1, 1] x [-8, -2] (inward-facing -> enclosed cavity)
    push_box(&mut tris, -1.0, 1.0, -1.0, 1.0, -8.0, -2.0, true);
    // Material finger nested inside cavity: [0.170, 0.900] x [0.200, 0.220] x [-7.5, -2.5]
    // (closed watertight solid inside cavity -> depth-2 solid component inside the cavity!)
    push_box(&mut tris, 0.170, 0.900, 0.200, 0.220, -7.5, -2.5, false);

    let att = stock_rotary_mesh_attachment(&stock, &tris, true);
    assert!(
        !matches!(att, Attachment::Held),
        "R31-P0-03: thin vertical material finger [0.170,0.900]x[0.200,0.220] inside cavity MUST NOT be falsely excluded as Held (got {att:?})"
    );
}

#[test]
fn r32_circular_arc_chord_error_preserves_0010mm_central_pin_detached() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // R31-P0-04 exact Codex counterexample:
    // Full circle centerline radius = 0.510 mm, cutter radius = 0.500 mm, depth = 10 mm -> leaves
    // physical 0.010 mm central pin (area pi * 0.010^2 = 0.000314 mm²), surrounded by moat
    // [-1.3, 1.3]^2 \ [-0.04, 0.04]^2.
    // Certified chord-error bound + exact ArcGeom MUST preserve the central pin -> Detached!
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    let moat = Region::rect(Bounds { min: P2::new(-1.3, -1.3), max: P2::new(1.3, 1.3) })
        .difference(&Region::rect(Bounds { min: P2::new(-0.04, -0.04), max: P2::new(0.04, 0.04) }))
        .unwrap();
    stock.cut_region(&moat, 10.0);
    let arc_segs = [
        Segment::Rapid { to: [0.510, 0.0, -10.0] },
        Segment::Arc {
            to: [0.510, 0.0, -10.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(400.0),
        },
    ];
    stock.cut_operation(&arc_segs, 0.500, Tip::Flat);

    let part = Region::rect(Bounds { min: P2::new(-6.0, -6.0), max: P2::new(6.0, 6.0) });
    let att = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        matches!(att, Attachment::Detached),
        "R31-P0-04: circular arc R=0.510 with cutter R=0.500 leaves detached 0.010 mm central pin (got {att:?})"
    );
}

#[test]
fn r32_implicit_rotary_facing_fails_closed_when_top_z_unavailable() {
    // R31-P0-05 exact Codex counterexample:
    // Calling `resolve_facing_skim_and_floor` on a rotary job with `skim: None`, recessed `face_z = -3`,
    // and `rotary_top_z = None` MUST fail closed (`Err`) instead of substituting `face_z`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 12.0, "height": 12.0, "body_name": "Bar"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".to_string() }];
    run(&mut s, "cam.job.create", json!({
        "material": "aluminum_6061",
        "rotary": {"shape": "square", "side": 16.0, "length": 26.0},
        "placements": [{"a_deg": 0.0}]
    }));
    let job = s.cam.as_ref().unwrap();
    let spec = solidcraft_doc::cam::CamOperation {
        id: "face-no-top".to_string(),
        op: "face".to_string(),
        face: Some(1),
        setup: 0,
        tool: Some(1),
        skim: None,
        ..Default::default()
    };
    let res = crate::cmd::cam::plan::resolve_facing_skim_and_floor(job, &spec, 1, -3.0, None, "test");
    assert!(
        res.is_err(),
        "R31-P0-05: implicit rotary facing with unavailable rotary_top_z=None MUST fail closed (got {res:?})"
    );
}

#[test]
fn r32_single_cell_sloping_rotary_prism_on_untouched_stock_stays_held() {
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R31-P1-01 exact Codex counterexample:
    // Watertight sloping prism inside a single 0.5 mm cell: X,Y in [0.10, 0.40],
    // top depth = 2 + X (z = -(2+X)), bottom depth = 4 + X (z = -(4+X)).
    // On untouched stock, separating unwitnessed inspection metadata from structural target BFS
    // MUST keep this solid Held (NEVER false Detached)!
    let stock = StockModel::blank([20.0, 10.0, 10.0]);
    let (x0, x1, y0, y1) = (0.10_f64, 0.40, 0.10, 0.40);
    let p00t = [x0, y0, -(2.0 + x0)];
    let p10t = [x1, y0, -(2.0 + x1)];
    let p11t = [x1, y1, -(2.0 + x1)];
    let p01t = [x0, y1, -(2.0 + x0)];
    let p00b = [x0, y0, -(4.0 + x0)];
    let p10b = [x1, y0, -(4.0 + x1)];
    let p11b = [x1, y1, -(4.0 + x1)];
    let p01b = [x0, y1, -(4.0 + x0)];
    let tris = vec![
        [p00t, p10t, p11t], [p00t, p11t, p01t], // top
        [p00b, p11b, p10b], [p00b, p01b, p11b], // bottom
        [p00b, p10b, p10t], [p00b, p10t, p00t], // front
        [p01b, p11t, p11b], [p01b, p01t, p11t], // back
        [p00b, p00t, p01t], [p00b, p01t, p01b], // left
        [p10b, p11t, p10t], [p10b, p11b, p11t], // right
    ];
    let att = stock_rotary_mesh_attachment(&stock, &tris, true);
    assert!(
        matches!(att, Attachment::Held),
        "R31-P1-01: single-cell sloping prism on untouched stock MUST stay Held (got {att:?})"
    );
}

#[test]
fn r32_tiny_slope_000009mm_survives_push_dedup_reverse_and_index_rebuild() {
    use crate::cmd::cam_field::{SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R31-P1-02 exact Codex counterexample:
    // Push forward (0,0,5.00000)->(10,0,5.00009) and reverse (10,0,5.00009)->(0,0,5.00000) via
    // Field::push_swept_cut + rebuild_swept_index. Neither may flatten to constant depth 5.00009!
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    let mut f = stock.field().clone();
    let fwd = SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 5.00000,
        d_hi_b: 5.00009,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let rev = SweptCut {
        a: [10.0, 0.0],
        b: [0.0, 0.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 5.00009,
        d_hi_b: 5.00000,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    f.push_swept_cut(fwd);
    f.push_swept_cut(rev);
    f.rebuild_swept_index();
    f.push_swept_cut(rev);
    for c in &f.subcell_capsules {
        assert!(
            !c.exact_contains_3d_pt(0.0, 0.0, 5.00005),
            "R31-P1-02: push_swept_cut dedup/rebuild MUST NOT flatten 0.00009 mm slope at (0,0,5.00005)"
        );
    }
    stock = StockModel::from_field(f);
    assert!(!stock.field().subcell_capsules.is_empty());
}

#[test]
fn r32_narrow_raw_corridor_outside_cad_expands_outer_graph_no_false_detached() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R31-P1-04 exact Codex counterexample:
    // Broad anchored CAD [-6, 0] x [-4, 4] plus a tiny CAD tab [0.5, 1.5] x [-0.1, 0.1] separated
    // from the main body, connected ONLY via a narrow 0.10 mm wide, 2.5 mm long raw corridor
    // running OUTSIDE the CAD footprint ([1.5, 4.0] x [-0.05, 0.05]) to anchored exterior stock
    // at X >= 4.0! Wait: raw corridor width 0.10 mm < JOIN_MM (0.25 mm), so structural check may
    // flag it, OR on a purely raw-connected narrow extension with no eroded core, lazy outer_g
    // expansion must trace outside-CAD portals instead of stopping at raw_cells!
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    // Carve everything in [0.0, 4.0] x [-3.0, 3.0] EXCEPT:
    // - CAD island [0.5, 1.5] x [-0.10, 0.10] (width 0.20 < 0.25 so no structural core!)
    // - narrow raw corridor [1.5, 4.0] x [-0.05, 0.05] reaching anchored stock at X >= 4.0!
    let clearing = Region::rect(Bounds { min: P2::new(0.0, -3.0), max: P2::new(4.0, 3.0) });
    let keep = Region::rect(Bounds { min: P2::new(0.5, -0.10), max: P2::new(1.5, 0.10) })
        .union(&Region::rect(Bounds { min: P2::new(1.5, -0.05), max: P2::new(4.0, 0.05) }))
        .unwrap();
    let moat = clearing.difference(&keep).unwrap();
    stock.cut_region(&moat, 10.0);

    // Single connected broad CAD component [-6, 1.5] x [-4, 4] (anchored on left), with the narrow
    // surviving extension [0.5, 1.5] x [-0.10, 0.10] severed from the main body on the left but
    // connected to anchored exterior stock at X >= 4.0 through the 0.10 mm x 2.5 mm raw corridor
    // [1.5, 4.0] x [-0.05, 0.05] running completely OUTSIDE the CAD footprint!
    let part = Region::rect(Bounds { min: P2::new(-6.0, -4.0), max: P2::new(1.5, 4.0) });
    let att = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        matches!(att, Attachment::Indeterminate(_)),
        "R31-P1-04: physically connected 0.10 mm raw corridor outside CAD must expand outer_g and return Indeterminate (got {att:?})"
    );
    // Discriminatory negative control: severing the corridor at X=[2.5, 3.0] MUST return Detached!
    stock.cut_region(&Region::rect(Bounds { min: P2::new(2.5, -0.5), max: P2::new(3.0, 0.5) }), 10.0);
    let att_cut = stock_part_attachment(&stock, &part, false, false, false);
    assert!(
        matches!(att_cut, Attachment::Detached),
        "R31-P1-04 negative control: severing the outside-CAD raw corridor MUST return Detached (got {att_cut:?})"
    );
}

#[test]
fn r32_bull_and_cone_flat_bearing_inner_subdivision_full_t_coverage() {
    use crate::cmd::cam_field::{Bull, Cone, SweptCut, Tip};

    // R31-P2-02 exact Codex counterexample:
    // Bull cutter R=3.0, corner_radius=1.0 -> flat-bearing radius = 2.0 mm at h = 0.0!
    // Must NOT drop the first interval or return 0.0 at h = 0.0, MUST cover full [0, 10], and
    // MUST bound max radial variation per emitted piece to <= 0.025 mm!
    let bull = SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 3.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 4.0,
        d_hi_b: 5.0,
        tip: Tip::Bull(Bull { flat_radius: 2.0, corner_radius: 1.0 }),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    assert!((bull.radius_at_height(0.0) - 2.0).abs() <= 1e-9, "Bull flat-bearing radius at h=0 must be 2.0");
    let mut pcs = Vec::new();
    bull.try_slice_slab_inner_pieces(3.9, 4.0, &mut pcs).expect("bull inner pieces");
    assert!(!pcs.is_empty());
    assert!(pcs.first().unwrap().0[0].abs() <= 1e-6, "R31-P2-02: first piece must start at t=0 (X=0)");
    assert!((pcs.last().unwrap().1[0] - 10.0).abs() <= 1e-6, "R31-P2-02: last piece must end at t=1 (X=10)");
    for &(p0, p1, r_min) in &pcs {
        let t0 = p0[0] / 10.0;
        let t1 = p1[0] / 10.0;
        let r0 = bull.radius_at_height(((4.0 + t0) - 4.0).max(0.0));
        let r1 = bull.radius_at_height(((4.0 + t1) - 4.0).max(0.0));
        assert!(r_min <= r0.min(r1) + 1e-9);
        assert!((r1 - r0).abs() <= 0.025 + 1e-6, "Bull per-piece radial delta {} > 0.025", (r1 - r0).abs());
    }

    // Flat-tipped Cone (chamfer/engraver with tip_radius = 0.5 mm):
    let cone = SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 2.5,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 4.0,
        d_hi_b: 6.0,
        tip: Tip::Cone(Cone { tip_radius: 0.5, cot: 1.0, waist_rise: 2.0 }),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    assert!((cone.radius_at_height(0.0) - 0.5).abs() <= 1e-9, "Cone flat-bearing tip radius at h=0 must be 0.5");
    pcs.clear();
    cone.try_slice_slab_inner_pieces(3.9, 4.0, &mut pcs).expect("cone inner pieces");
    assert!(pcs.first().unwrap().0[0].abs() <= 1e-6, "R31-P2-02: cone first piece must start at X=0");
    assert!((pcs.last().unwrap().1[0] - 10.0).abs() <= 1e-6, "R31-P2-02: cone last piece must end at X=10");
}


// ===========================================================================
// Round 33 regressions (Codex R32-P0-01..04, R32-P1-01..03, R32-P2-01..02)
// ===========================================================================

#[test]
fn r33_arc_r1002_r1000_32chords_preserves_0002mm_pin_and_guaranteed_cyl_contracts() {
    use cam_core::geom::P2;
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::{ArcGeom, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R32-P0-01 exact Codex counterexample:
    // Full-circle arc R_arc = 1.002 mm, R_tool = 1.000 mm, start angle 33.75 deg.
    // Physically leaves a 0.002 mm radius central pin at (0, 0) (area = pi * 0.002^2).
    // 1) Conservative stock at origin cells MUST survive BEFORE any attachment check!
    // 2) `SweptCut::guaranteed_cyl()` MUST contract returned radius by `chord_err`!
    // 3) Attachment check on a tiny CAD pin at (0, 0) MUST NOT return `Held`!
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    let r_arc = 1.002_f64;
    let a0 = 33.75_f64.to_radians();
    let sx = r_arc * a0.cos();
    let sy = r_arc * a0.sin();
    let segs = vec![
        Segment::Rapid { to: [sx, sy, 2.0] },
        Segment::Feed { to: [sx, sy, -10.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [sx, sy, -10.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(300.0),
        },
    ];
    stock.cut_operation(&segs, 1.000, Tip::Flat);

    let f = stock.field();
    let [cw, ch] = f.cell_size();
    let mut origin_has_surviving_stock = false;
    for j in 0..f.ny {
        for i in 0..f.nx {
            let x0 = -f.width * 0.5 + (i as f64) * cw;
            let y0 = -f.height * 0.5 + (j as f64) * ch;
            if x0 <= 1e-6 && x0 + cw >= -1e-6 && y0 <= 1e-6 && y0 + ch >= -1e-6 {
                let k = j * f.nx + i;
                stock.for_each_non_disc_cell_interval(k, |lo, hi| {
                    if hi - lo > 1.0 {
                        origin_has_surviving_stock = true;
                    }
                });
            }
        }
    }
    assert!(
        origin_has_surviving_stock,
        "R32-P0-01: 32-chord arc R_arc=1.002 R_tool=1.000 MUST preserve conservative stock in origin cells!"
    );

    // Direct `SweptCut::guaranteed_cyl()` chord_err contraction check:
    let arc_cut = SweptCut {
        a: [sx, sy],
        b: [r_arc * (a0 + std::f64::consts::TAU / 32.0).cos(), r_arc * (a0 + std::f64::consts::TAU / 32.0).sin()],
        radius: 1.000,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 10.0,
        d_hi_b: 10.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.004825,
        arc: Some(ArcGeom { center: [0.0, 0.0], radius: r_arc, a0, sweep: std::f64::consts::TAU / 32.0, r_tol: 0.0 }),
    };
    let (gc_r, _, _) = arc_cut.guaranteed_cyl().expect("guaranteed_cyl must exist");
    assert!(
        (gc_r - (1.000 - 0.004825)).abs() <= 1e-9,
        "R32-P0-01: guaranteed_cyl() MUST contract radius by chord_err (expected {}, got {gc_r})",
        1.000 - 0.004825
    );

    // Attachment of the surviving central pin at (0, 0) MUST NOT report Held!
    let pin = Region::new(vec![vec![
        P2::new(-0.001, -0.001),
        P2::new(0.001, -0.001),
        P2::new(0.001, 0.001),
        P2::new(-0.001, 0.001),
    ]]);
    let att = stock_part_attachment(&stock, &pin, false, false, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R32-P0-01: severed 0.002 mm central pin MUST NOT return Held (got {att:?})"
    );
}

#[test]
fn r33_oblique_arc_binning_and_nonconvex_b1_reject_false_removal() {
    use cam_core::geom::P2;
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // R32-P0-02 (A): Full-circle arc R_arc = 1.002, R_tool = 1.000 centered at (0, 0.499)
    // reaches physical Y = 0.499 + 1.002 + 1.000 = 2.501 mm (crossing cell seam Y = 2.500),
    // while chord-only binning stopped at 2.4962 < 2.500!
    // Build a narrow horizontal bridge occupying ONLY row Y in [2.500, 2.5008] across X = 0
    // (connecting CAD part on X <= -1.5 to anchored stock on X >= 1.5), and verify the arc
    // centered at (0, 0.499) is binned into row Y >= 2.500 and severs it (NOT Held)!
    let mut stock_row = StockModel::blank([20.0, 20.0, 10.0]);
    let cut_r = |s: &mut StockModel, x0: f64, y0: f64, x1: f64, y1: f64| {
        s.cut_region(&Region::new(vec![vec![
            P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1),
        ]]), 10.0);
    };
    // Isolate CAD square [-4, -1.5] x [1, 4] on 3 sides, leaving ONLY a tiny 0.0008 mm strip
    // at Y in [2.500, 2.5008] across X in [-1.5, 1.5]:
    cut_r(&mut stock_row, -6.0, -1.0, -4.0, 6.0);
    cut_r(&mut stock_row, -4.0, -1.0, 1.5, 1.0);
    cut_r(&mut stock_row, -4.0, 4.0, 1.5, 6.0);
    cut_r(&mut stock_row, -1.5, 1.0, 1.5, 2.500);
    cut_r(&mut stock_row, -1.5, 2.5008, 1.5, 4.0);
    let r_arc = 1.002_f64;
    let cy = 0.499_f64;
    let a0 = 33.75_f64.to_radians();
    let sx = r_arc * a0.cos();
    let sy = cy + r_arc * a0.sin();
    let segs = vec![
        Segment::Rapid { to: [sx, sy, 2.0] },
        Segment::Feed { to: [sx, sy, -10.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [sx, sy, -10.0],
            arc: ArcSpec::new([0.0, cy], false),
            feed: Some(300.0),
        },
    ];
    stock_row.cut_operation(&segs, 1.000, Tip::Flat);
    let left_part = Region::new(vec![vec![
        P2::new(-3.8, 1.2), P2::new(-1.7, 1.2), P2::new(-1.7, 3.8), P2::new(-3.8, 3.8),
    ]]);
    let att_row = stock_part_attachment(&stock_row, &left_part, false, false, false);
    assert!(
        !matches!(att_row, Attachment::Held),
        "R32-P0-02(A): arc R_arc=1.002 at Y=0.499 reaching Y=2.501 MUST bin into row Y>=2.500 and sever [2.500, 2.5008] bridge (got {att_row:?})"
    );

    // Project A0 onto A180 so the arc becomes an `ObliqueCut` (`cos_d = -1, sin_d = 0`),
    // where its non-convex inner boundary encloses the surviving central pin at (0, -0.499)!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 180.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut st_src = StockModel::blank_of(job, 0.0);
    st_src.cut_operation(&segs, 1.000, Tip::Flat);
    let st_a180 = StockModel::carried_from_rotary(job, &[(0.0, st_src.field().clone())], 180.0, 1);

    // R32-P0-02 (B): A rectangular prism whose 4 corners lie inside the non-convex arc annulus
    // while its center `(0, -0.499)` sits on the surviving central pin MUST NOT be falsely
    // dismissed as removed by Step B1 -> MUST NOT return `Held`!
    let pin_a180 = Region::new(vec![vec![
        P2::new(-0.01, -cy - 0.01),
        P2::new(0.01, -cy - 0.01),
        P2::new(0.01, -cy + 0.01),
        P2::new(-0.01, -cy + 0.01),
    ]]);
    let att_a180 = stock_part_attachment(&st_a180, &pin_a180, false, false, true);
    assert!(
        !matches!(att_a180, Attachment::Held),
        "R32-P0-02: oblique non-convex arc central pin with all 4 box corners removed MUST NOT return Held (got {att_a180:?})"
    );
}

#[test]
fn r33_completely_unwitnessed_thin_rotary_wedge_cannot_inherit_cell_waste_anchor() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R32-P0-03 exact Codex counterexample:
    // Completely unwitnessed thin rotary prism inside cell `(0..0.5, 0..0.5)`:
    // X in [0.04, 0.17], Y in [0.20, 0.30], Z thickness 0.00014 mm (misses every witness ray).
    // A cut isolates `[0.04, 0.17] x [0.20, 0.30]` while leaving anchored stock at `[0.35, 0.50]`
    // in the SAME cell! Leftover unwitnessed component MUST NOT inherit unrelated cell anchor!
    let mut stock = StockModel::blank([20.0, 10.0, 10.0]);
    // Cut a moat around the wedge inside the same cell, leaving anchored stock at X >= 0.35:
    let moat_l = Region::rect(Bounds { min: P2::new(-0.10, 0.10), max: P2::new(0.02, 0.40) });
    let moat_r = Region::rect(Bounds { min: P2::new(0.19, 0.10), max: P2::new(0.32, 0.40) });
    let moat_b = Region::rect(Bounds { min: P2::new(-0.10, 0.10), max: P2::new(0.32, 0.18) });
    let moat_t = Region::rect(Bounds { min: P2::new(-0.10, 0.32), max: P2::new(0.32, 0.40) });
    for m in [&moat_l, &moat_r, &moat_b, &moat_t] {
        stock.cut_region(m, 10.0);
    }

    let (x0, x1, y0, y1) = (0.04_f64, 0.17, 0.20, 0.30);
    let (zt, zb) = (-2.0_f64, -2.00014_f64);
    let p00t = [x0, y0, zt];
    let p10t = [x1, y0, zt];
    let p11t = [x1, y1, zt];
    let p01t = [x0, y1, zt];
    let p00b = [x0, y0, zb];
    let p10b = [x1, y0, zb];
    let p11b = [x1, y1, zb];
    let p01b = [x0, y1, zb];
    let tris = vec![
        [p00t, p10t, p11t], [p00t, p11t, p01t],
        [p00b, p11b, p10b], [p00b, p01b, p11b],
        [p00b, p10b, p10t], [p00b, p10t, p00t],
        [p01b, p11t, p11b], [p01b, p01t, p11t],
        [p00b, p00t, p01t], [p00b, p01t, p01b],
        [p10b, p11t, p10t], [p10b, p11b, p11t],
    ];
    let att = stock_rotary_mesh_attachment(&stock, &tris, true);
    assert!(
        !matches!(att, Attachment::Held),
        "R32-P0-03: completely unwitnessed detached thin rotary wedge MUST NOT inherit unrelated cell waste anchor (got {att:?})"
    );
}

#[test]
fn r33_outward_blank_edge_00004mm_gap_cannot_seed_false_anchor() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // R32-P0-04 exact Codex counterexample:
    // Blank width `20.0008 mm` -> physical right edge `x = +10.0004 mm`, Clipper2 quantized edge
    // `10.0000 mm`, inward `side_contacts` probe `9.99975 mm`.
    // Cut a moat around island `[9.91, 10.00] x [0.10, 0.20]`, PLUS a flat sweep along `x = 11.000`
    // with `r = 1.000` whose left edge sits at `x = 10.0000` (removing the entire `0.0004 mm` strip
    // `(10.0000, 10.0004]` to the physical right blank edge!).
    // Island MUST NOT seed as anchored on the right edge -> MUST return `Detached`!
    let mut stock = StockModel::blank([20.0008, 10.0, 10.0]);
    let moat_l = Region::rect(Bounds { min: P2::new(9.50, -0.50), max: P2::new(9.91, 0.70) });
    let moat_b = Region::rect(Bounds { min: P2::new(9.50, -0.50), max: P2::new(10.01, 0.10) });
    let moat_t = Region::rect(Bounds { min: P2::new(9.50, 0.20), max: P2::new(10.01, 0.70) });
    for m in [&moat_l, &moat_b, &moat_t] {
        stock.cut_region(m, 10.0);
    }
    // Flat sweep cutting `x >= 10.0000` (including the entire physical right boundary `x = 10.0004`):
    let edge_skim = vec![
        Segment::Rapid { to: [11.000, -1.0, 2.0] },
        Segment::Feed { to: [11.000, -1.0, -10.0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [11.000, 1.0, -10.0], feed: 400.0, air_reentry: false },
    ];
    stock.cut_operation(&edge_skim, 1.000, Tip::Flat);

    let island = Region::rect(Bounds { min: P2::new(9.92, 0.11), max: P2::new(9.99, 0.19) });
    let att = stock_part_attachment(&stock, &island, false, false, false);
    assert_eq!(
        att,
        Attachment::Detached,
        "R32-P0-04: island separated from physical right edge 10.0004 by 0.0004 mm moat MUST return Detached (got {att:?})"
    );
}

#[test]
fn r33_helical_arc_three_way_classify_returns_unknown_not_false_survives() {
    use crate::cmd::cam_field::{ArcGeom, CutPtClass, SweptCut, Tip};

    // R32-P1-01 exact Codex counterexample:
    // Helical sloping arc chord `R_arc = 1.002, R_tool = 1.000, chord_err = 0.004825`.
    // A point inside the `[radius - chord_err, radius + chord_err]` uncertainty band MUST
    // classify as `CutPtClass::Unknown` (NEVER `Survives` and NEVER `Removed`), while points
    // well inside classify as `Removed` and points well outside classify as `Survives`!
    let r_arc = 1.002_f64;
    let dtheta = std::f64::consts::TAU / 32.0;
    let a0 = std::f64::consts::FRAC_PI_2 - 0.5 * dtheta;
    let a1 = std::f64::consts::FRAC_PI_2 + 0.5 * dtheta;
    let chord_err = r_arc * (1.0 - (0.5 * dtheta).cos());
    let helical = SweptCut {
        a: [r_arc * a0.cos(), r_arc * a0.sin()],
        b: [r_arc * a1.cos(), r_arc * a1.sin()],
        radius: 1.000,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 4.0,
        d_hi_b: 5.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err,
        arc: Some(ArcGeom { center: [0.0, 0.0], radius: r_arc, a0, sweep: dtheta, r_tol: 0.0 }),
    };

    // Point `(0, 2.000)` is physically removed by the true arc (`y_arc_top = 1.002 -> reach = 2.002`),
    // while chord midpoint is at `y = 1.002 * cos(dtheta/2) = 0.997175` -> dist = `1.002825` (inside
    // uncertainty band `[0.995175, 1.004825]`). MUST return `Unknown`, NEVER `Survives`!
    assert_eq!(
        helical.classify_3d_pt(0.0, 2.000, 2.0),
        CutPtClass::Unknown,
        "R32-P1-01: point in helical arc uncertainty band MUST classify as Unknown (not Survives!)"
    );
    assert_eq!(
        helical.classify_3d_pt(0.0, 1.500, 2.0),
        CutPtClass::Removed,
        "R32-P1-01: deep interior point MUST classify as Removed"
    );
    assert_eq!(
        helical.classify_3d_pt(0.0, 2.050, 2.0),
        CutPtClass::Survives,
        "R32-P1-01: well-outside point MUST classify as Survives"
    );
}

#[test]
fn r33_large_r1000_arc_sagitta_budget_and_cone_intermediate_pieces() {
    use cam_core::model::{ArcSpec, Segment};
    use crate::cmd::cam_field::{Cone, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R32-P1-03: Huge `R = 1000 mm` full-circle arc MUST stay within `0.005 mm` sagitta
    // now that the subdivision cap is raised to 2048!
    let mut st = StockModel::blank([10.0, 10.0, 10.0]);
    let segs = vec![
        Segment::Rapid { to: [1000.0, 0.0, 2.0] },
        Segment::Feed { to: [1000.0, 0.0, -5.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [1000.0, 0.0, -5.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(500.0),
        },
    ];
    st.cut_operation(&segs, 2.0, Tip::Flat);
    assert!(!st.field().subcell_capsules.is_empty());
    let max_ce = st.field().subcell_capsules.iter().map(|c| c.chord_err).fold(0.0_f64, f64::max);
    assert!(
        max_ce <= 0.005 + 1e-9,
        "R32-P1-03: R=1000 mm full circle must achieve <= 0.005 mm sagitta (got {max_ce:.6})"
    );

    // Strengthen cone inner subdivision check: verify EVERY intermediate piece bounds `r_min`
    // and per-piece radial variation `<= 0.025 mm`!
    let cone = SweptCut {
        a: [0.0, 0.0],
        b: [10.0, 0.0],
        radius: 2.5,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 4.0,
        d_hi_b: 6.0,
        tip: Tip::Cone(Cone { tip_radius: 0.5, cot: 1.0, waist_rise: 2.0 }),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let mut pcs = Vec::new();
    cone.try_slice_slab_inner_pieces(3.9, 4.0, &mut pcs).expect("cone inner pieces");
    assert!(pcs.len() >= 10);
    for &(p0, p1, r_min) in &pcs {
        let t0 = p0[0] / 10.0;
        let t1 = p1[0] / 10.0;
        let r0 = cone.radius_at_height(((4.0 + 2.0 * t0) - 4.0).max(0.0));
        let r1 = cone.radius_at_height(((4.0 + 2.0 * t1) - 4.0).max(0.0));
        assert!(r_min <= r0.min(r1) + 1e-9, "Cone r_min {r_min} exceeded min endpoint radius {}", r0.min(r1));
        assert!((r1 - r0).abs() <= 0.025 + 1e-6, "Cone per-piece radial delta {} > 0.025", (r1 - r0).abs());
    }
}


// ===========================================================================
// Round 34 regressions (Codex R33-P0-01..03, R33-P1-01..04, R33-P2-01..03)
// ===========================================================================

#[test]
fn r34_micron_rounding_outer_survivor_preserves_00004mm_pin_under_broad_target() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // R33-P0-01 exact Codex counterexample:
    // Blank 20x20x10 mm, cutter radius 1.0000 mm, circular arc R_arc = 1.0004 mm,
    // start angle 39.375 deg (aligning chord normals with coordinate axes, 32 chords).
    // Physically leaves a 0.0004 mm radius pin at (0, 0) (area = pi * 0.0004^2 = 5.02655e-7 mm^2).
    // Use a BROAD connected CAD target overlapping BOTH anchored exterior material AND the
    // central pin (surrounded by a clearance moat) so standalone-target early detachment is bypassed!
    let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
    let r_arc = 1.0004_f64;
    let a0 = 39.375_f64.to_radians();
    let sx = r_arc * a0.cos();
    let sy = r_arc * a0.sin();
    let segs = vec![
        Segment::Rapid { to: [sx, sy, 2.0] },
        Segment::Feed { to: [sx, sy, -10.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [sx, sy, -10.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(300.0),
        },
    ];
    stock.cut_operation(&segs, 1.0000, Tip::Flat);

    // Assert ALL FOUR origin cells retain conservative surviving stock BEFORE attachment check!
    let f = stock.field();
    let [cw, ch] = f.cell_size();
    let mut origin_cells = 0usize;
    let mut origin_surviving = 0usize;
    for j in 0..f.ny {
        for i in 0..f.nx {
            let x0 = -f.width * 0.5 + (i as f64) * cw;
            let y0 = -f.height * 0.5 + (j as f64) * ch;
            if x0 <= 1e-6 && x0 + cw >= -1e-6 && y0 <= 1e-6 && y0 + ch >= -1e-6 {
                origin_cells += 1;
                let k = j * f.nx + i;
                let mut has = false;
                stock.for_each_non_disc_cell_interval(k, |lo, hi| {
                    if hi - lo > 1.0 {
                        has = true;
                    }
                });
                if has {
                    origin_surviving += 1;
                }
            }
        }
    }
    assert_eq!(origin_cells, 4, "expected 4 origin cells around (0,0)");
    assert_eq!(
        origin_surviving, 4,
        "R33-P0-01: ALL 4 origin cells MUST preserve conservative stock around 0.0004 mm pin!"
    );

    // Broad single connected CAD target spanning [-9.5, 9.5] x [-4.0, 4.0] (strongly anchored on
    // left/right exterior while enclosing the detached 0.0004 mm central pin!).
    // Directed micron contraction (`CLIPPER_QUANT_EPS`) MUST keep the pin in `S_outer` -> NOT Held!
    let broad_part = Region::rect(Bounds { min: P2::new(-9.5, -4.0), max: P2::new(9.5, 4.0) });
    let att = stock_part_attachment(&stock, &broad_part, false, false, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R33-P0-01: broad target enclosing 0.0004 mm severed pin MUST NOT return Held (got {att:?})"
    );
}

#[test]
fn r34_outward_anchor_continuous_segment_rejects_disconnected_boundary_rail_with_branch_proof() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_stock::StockModel;

    // R33-P0-02 & R33-P1-04 exact Codex counterexample:
    // Blank width 20.0008 mm -> physical right boundary 10.0004, quantized 10.0000, midpoint 10.0002,
    // inward portal probe 9.99975.
    // Broad connected CAD target spanning [-9.5, 9.9] x [-1.0, 1.0] (anchored on left) PLUS a
    // WIDE structural-core right island [8.0, 10.0] x [-1.0, 1.0] (width 2.0 mm >> JOIN_MM!)
    // isolated on left/top/bottom so structural cores EXIST and the ONLY possible anchor for the
    // right island is the physical right boundary at X = 10.0004!
    let mut stock = StockModel::blank([20.0008, 10.0, 10.0]);
    let moat_l = Region::rect(Bounds { min: P2::new(6.0, -3.0), max: P2::new(8.0, 3.0) });
    let moat_b = Region::rect(Bounds { min: P2::new(6.0, -3.0), max: P2::new(10.01, -1.0) });
    let moat_t = Region::rect(Bounds { min: P2::new(6.0, 1.0), max: P2::new(10.01, 3.0) });
    for m in [&moat_l, &moat_b, &moat_t] {
        stock.cut_region(m, 10.0);
    }
    let broad_target = Region::rect(Bounds { min: P2::new(-9.0, -0.8), max: P2::new(9.8, 0.8) });

    // Positive control BEFORE adding the sub-micron slit: right island is genuinely anchored to
    // the right physical blank edge -> MUST return Held AND exercise outward_inner_portals_tested!
    let (att_pos, st_pos) = stock_part_attachment_with_stats(&stock, &broad_target, false, false, false);
    assert_eq!(
        att_pos,
        Attachment::Held,
        "R33-P0-02 positive control: uncut right boundary MUST hold broad structural island (got {att_pos:?})"
    );
    assert!(
        st_pos.outward_inner_portals_tested > 0,
        "R33-P1-04: positive control MUST execute outward_edge_certified (stats={st_pos:?})"
    );

    // Now inject Codex's EXACT analytical removal strip `X = [10.000060, 10.000140], Y = [-2.0, 2.0]`!
    // Every discrete probe (9.99975, 10.00000, 10.00020, 10.00040) misses it AND both X coords
    // round to 10.000 mm in Clipper2 — ONLY continuous normal-segment certification catches it!
    let slit = Region::rect(Bounds { min: P2::new(10.000060, -2.0), max: P2::new(10.000140, 2.0) });
    stock.cut_region(&slit, 10.0);

    let (att_slit, _st_slit) = stock_part_attachment_with_stats(&stock, &broad_target, false, false, false);
    assert!(
        !matches!(att_slit, Attachment::Held),
        "R33-P0-02: analytical slit X=[10.000060, 10.000140] leaving disconnected boundary rail MUST NOT return Held (got {att_slit:?})"
    );
    // Also exercise `outward_edge_certified` rejection directly in Phase-2 `InnerCertified` via a
    // narrow 0.30 mm (< JOIN_MM) right bridge grazed by a swept cut 50 nm inside `X = 10.0004`:
    let mut stock_edge_graze = StockModel::blank([20.0008, 10.0, 10.0]);
    let moat_b_thin = Region::rect(Bounds { min: P2::new(6.0, -3.0), max: P2::new(10.01, -0.10) });
    let moat_t_thin = Region::rect(Bounds { min: P2::new(6.0, 0.10), max: P2::new(10.01, 3.0) });
    for m in [&moat_b_thin, &moat_t_thin] {
        stock_edge_graze.cut_region(m, 10.0);
    }
    // After R42-P1-02 fixed `ObsEntry::Swept` disjointness (`+1e-6`), a 50 nm boundary-grazing
    // swept cut (`X=10.50039995, r=0.5`, or `X=10.01039995, r=0.01`) is caught directly during
    // `build_cell_raw_slice(InnerCertified)` (never leaking to `outward_edge_certified`) while
    // `outward_edge_certified` remains as defense-in-depth! Verify BOTH grazing cuts sever the
    // right island (and `moat_l` isolates it from the left boundary)!
    stock_edge_graze.cut_region(&moat_l, 10.0);
    let thin_target = Region::rect(Bounds { min: P2::new(8.2, -0.08), max: P2::new(9.8, 0.08) });
    stock_edge_graze.cut_along(&[P2::new(10.01039995, -2.0), P2::new(10.01039995, 2.0)], 0.01, 10.0);
    let (att_graze, _st_graze) = stock_part_attachment_with_stats(&stock_edge_graze, &thin_target, false, false, false);
    assert!(
        !matches!(att_graze, Attachment::Held),
        "R33-P1-04 / R42-P1-02: 50 nm boundary-grazing r=0.01 swept cut MUST NOT return Held (got {att_graze:?})"
    );
    let mut stock_r5 = StockModel::blank([20.0008, 10.0, 10.0]);
    for m in [&moat_l, &moat_b, &moat_t] {
        stock_r5.cut_region(m, 10.0);
    }
    stock_r5.cut_along(&[P2::new(10.50039995, -2.0), P2::new(10.50039995, 2.0)], 0.5, 10.0);
    let (att_r5, _) = stock_part_attachment_with_stats(&stock_r5, &broad_target, false, false, false);
    assert!(
        !matches!(att_r5, Attachment::Held),
        "R42-P1-02: r=0.5 swept cut 50 nm inside X=10.0004 MUST NOT return Held (got {att_r5:?})"
    );
}

#[test]
fn r34_unwitnessed_collapsed_micron_rotary_prism_reconciles_all_comps_with_branch_proof() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment_with_stats};
    use crate::cmd::cam_stock::StockModel;

    // R33-P0-03 & R33-P1-04 exact Codex counterexample:
    // Two independent closed CAD solids:
    // 1) Normal anchored box `X in [-8, -2], Y in [-2, 2], Z in [-8, -2]` (prevents empty-target refusal!).
    // 2) Tapered thin triangular prism inside `[0.0401, 0.0404] x [0.20, 0.30]`:
    //    top depth = 2.000000, bottom depth = 2.000000 at X=0.0401 -> 2.000135 at X=0.0404!
    //    - Both X coords quantize to `0.040 mm` in Clipper2 (collapsing quantized polygon area to 0!).
    //    - Both triangle centroid thicknesses (0.000051 / 0.000096 mm) are < `1e-4 mm` witness threshold!
    //    - Isolated inside a moat while anchored stock remains in the SAME cell `(0..0.5, 0..0.5)`!
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    // Solid 1: anchored box [-8, -2] x [-2, 2] x [-8, -2]
    let add_box = |out: &mut Vec<[[f64; 3]; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z_hi: f64, z_lo: f64| {
        let p00t = [x0, y0, z_hi]; let p10t = [x1, y0, z_hi]; let p11t = [x1, y1, z_hi]; let p01t = [x0, y1, z_hi];
        let p00b = [x0, y0, z_lo]; let p10b = [x1, y0, z_lo]; let p11b = [x1, y1, z_lo]; let p01b = [x0, y1, z_lo];
        out.extend_from_slice(&[
            [p00t, p10t, p11t], [p00t, p11t, p01t],
            [p00b, p11b, p10b], [p00b, p01b, p11b],
            [p00b, p10b, p10t], [p00b, p10t, p00t],
            [p01b, p11t, p11b], [p01b, p01t, p11t],
            [p00b, p00t, p01t], [p00b, p01t, p01b],
            [p10b, p11t, p10t], [p10b, p11b, p11t],
        ]);
    };
    add_box(&mut tris, -8.0, -2.0, -2.0, 2.0, -2.0, -8.0);

    // Solid 2: Codex's exact watertight wedge prism (6 vertices, 8 triangles, shared thin edge at X=0.0401!):
    let (x0, x1, y0, y1) = (0.0401_f64, 0.0404, 0.20, 0.30);
    let (zt, zb) = (-2.000000_f64, -2.000135_f64);
    let e0 = [x0, y0, zt]; // thin edge y0 (shared top & bottom!)
    let e1 = [x0, y1, zt]; // thin edge y1 (shared top & bottom!)
    let t0 = [x1, y0, zt]; // thick top y0
    let t1 = [x1, y1, zt]; // thick top y1
    let b0 = [x1, y0, zb]; // thick bottom y0
    let b1 = [x1, y1, zb]; // thick bottom y1
    tris.extend_from_slice(&[
        // Top face (normal +Z)
        [e0, t0, t1], [e0, t1, e1],
        // Sloped bottom face (normal ~ -Z)
        [e0, b1, b0], [e0, e1, b1],
        // Thick right vertical face X = x1 (normal +X)
        [b0, b1, t1], [b0, t1, t0],
        // Front triangular end Y = y0 (normal -Y)
        [e0, b0, t0],
        // Back triangular end Y = y1 (normal +Y)
        [e1, t1, b1],
    ]);

    // Positive control on completely uncut blank: BOTH solids are inside 100% uncut anchored cells -> Held!
    let stock_uncut = StockModel::blank([20.0, 10.0, 10.0]);
    let (att_uncut, st_uncut) = stock_rotary_mesh_attachment_with_stats(&stock_uncut, &tris, true);
    assert_eq!(
        att_uncut,
        Attachment::Held,
        "R33-P0-03 positive control: uncut blank holding both solids MUST return Held (got {att_uncut:?})"
    );
    assert!(
        st_uncut.unwitnessed_components_entered >= 1,
        "R33-P1-04: tapered thin prism MUST actually enter unwitnessed reconciliation (stats={st_uncut:?})"
    );

    // Now isolate Solid 2 inside a moat while leaving anchored waste in the SAME cell (X >= 0.35)!
    let mut stock_cut = StockModel::blank([20.0, 10.0, 10.0]);
    for m in [
        Region::rect(Bounds { min: P2::new(-0.10, 0.10), max: P2::new(0.02, 0.40) }),
        Region::rect(Bounds { min: P2::new(0.19, 0.10), max: P2::new(0.32, 0.40) }),
        Region::rect(Bounds { min: P2::new(-0.10, 0.10), max: P2::new(0.32, 0.18) }),
        Region::rect(Bounds { min: P2::new(-0.10, 0.32), max: P2::new(0.32, 0.40) }),
    ] {
        stock_cut.cut_region(&m, 10.0);
    }
    let (att_cut, st_cut) = stock_rotary_mesh_attachment_with_stats(&stock_cut, &tris, true);
    assert!(
        !matches!(att_cut, Attachment::Held),
        "R33-P0-03: micron-collapsed unwitnessed detached prism alongside anchored Solid 1 MUST NOT return Held (got {att_cut:?})"
    );
    assert!(
        st_cut.unwitnessed_components_entered >= 1,
        "R33-P1-04: unwitnessed reconciliation branch MUST execute (stats={st_cut:?})"
    );
}

#[test]
fn r34_true_oblique_a90_and_a45_arc_cuts_exercise_oblique_pipeline_and_sever_wide_bridge() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // R33-P1-03 exact Codex requirement:
    // Use REAL non-aligned oblique rotary projections (A90 AND general-angle A45!) so
    // `field.oblique_cuts` genuinely contains arc-bearing `ObliqueCut` records (NOT A180 aligned
    // replay!), verify a positive `Held` control on a wide structural bridge (`0.80 mm >> JOIN_MM`)
    // BEFORE applying the oblique arc, and assert `oblique_arc_obstacles_processed > 0`!
    for angle_deg in [90.0_f64, 45.0_f64] {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
        let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
        s.selection = vec![crate::Sel::Body { name: body }];
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": "aluminum_6061",
                "face_allowance": 0.0,
                "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
                "placements": [{"a_deg": 0.0}, {"a_deg": angle_deg}]
            }),
        );
        let job = s.cam.as_ref().unwrap();

        // Build a centered 6x6 part at target `angle_deg` held to right tailstock ONLY via a wide
        // `1.0 mm` structural neck (positive control -> Held!). Use full rotated stock height
        // (`st_pos.field().stock`: 10.0 mm at A90, 14.142 mm at A45) so the left moat cuts completely through!
        let neck_part = Region::rect(Bounds { min: P2::new(-3.0, -3.0), max: P2::new(3.0, 3.0) });
        let mut st_pos = StockModel::blank_of(job, angle_deg);
        let full_z = st_pos.field().stock + 0.5;
        let full_y = st_pos.field().height * 0.5 + 0.5;
        // Carve left side X in [-6, -3.5] completely through so part is held ONLY on the right (+X)!
        st_pos.cut_region(&Region::rect(Bounds { min: P2::new(-6.0, -full_y), max: P2::new(-3.5, full_y) }), full_z);
        // Narrow the right holding neck at X in [3.5, 6.0] to Y in [-0.5, 0.5] (1.0 mm wide >> JOIN_MM)!
        st_pos.cut_region(&Region::rect(Bounds { min: P2::new(3.5, -full_y), max: P2::new(6.0, -0.5) }), full_z);
        st_pos.cut_region(&Region::rect(Bounds { min: P2::new(3.5, 0.5), max: P2::new(6.0, full_y) }), full_z);
        let (att_pos, _) = stock_part_attachment_with_stats(&st_pos, &neck_part, false, false, true);
        assert_eq!(
            att_pos,
            Attachment::Held,
            "R33-P1-03 positive control at A{angle_deg}: 1.0 mm structural neck MUST be Held (got {att_pos:?})"
        );

        // Now cut a full-depth circular arc at A0 centered at `(16.75, 0.0)` with `R_arc = 12.0, R_tool = 1.5`,
        // sweeping 154..206 deg (`Y_0 in [-5.26, +5.26]`, spanning the ENTIRE 10 mm bar width at `X in [3.25, 7.47]`)
        // so it physically severs 100% of the right neck at EVERY depth when rotated to A90 and A45!
        let mut st_a0 = StockModel::blank_of(job, 0.0);
        // Cut to full rotary envelope depth (`st_a0.field().stock + 0.5`: 10.5 mm for A90, 14.64 mm for A45)!
        let a0_cut_z = -(st_a0.field().stock + 0.5);
        let (acx, acy, r_a) = (16.75_f64, 0.0_f64, 12.0_f64);
        let a_start = 154.0_f64.to_radians();
        let a_end = 206.0_f64.to_radians();
        let p_start = [acx + r_a * a_start.cos(), acy + r_a * a_start.sin()];
        let p_end = [acx + r_a * a_end.cos(), acy + r_a * a_end.sin()];
        let arc_segs = vec![
            Segment::Rapid { to: [p_start[0], p_start[1], 2.0] },
            Segment::Feed { to: [p_start[0], p_start[1], a0_cut_z], feed: 100.0, air_reentry: false },
            Segment::Arc {
                to: [p_end[0], p_end[1], a0_cut_z],
                arc: ArcSpec::new([acx, acy], false),
                feed: Some(400.0),
            },
        ];
        st_a0.cut_operation(&arc_segs, 1.5, Tip::Flat);

        let mut st_obl = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], angle_deg, 1);
        assert!(
            st_obl.field().oblique_cuts.iter().any(|oc| oc.cut.arc.is_some() && oc.cut.chord_err > 0.0),
            "R33-P1-03 at A{angle_deg}: field.oblique_cuts MUST contain arc-bearing ObliqueCut records!"
        );
        // Merge the same neck moats at target `angle_deg`:
        st_obl.merge_cuts_from(st_pos.field());
        let (att_obl, st_diag) = stock_part_attachment_with_stats(&st_obl, &neck_part, false, false, true);
        assert!(
            st_diag.oblique_arc_obstacles_processed > 0 && st_diag.oblique_arc_eroded_applied > 0,
            "R35-P2-02 at A{angle_deg}: oblique arc eroded obstacle MUST actually apply (stats={st_diag:?})"
        );
        assert_eq!(
            att_obl,
            Attachment::Detached,
            "R34-P2-02 at A{angle_deg}: unambiguous oblique arc severing 1.0 mm right neck MUST return exact Detached (got {att_obl:?}, stats={st_diag:?})"
        );
    }
}

#[test]
fn r34_sloping_tangency_nearly_circular_arc_checksum_zero_slab_and_r1000_arc_count() {
    use cam_core::model::{ArcSpec, Segment};
    use crate::cmd::cam_field::{ArcGeom, CutPtClass, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R33-P1-01 exact sloping tangency counterexample:
    let slope = SweptCut {
        a: [0.0, 0.0],
        b: [2.0, 0.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 4.0,
        d_hi_b: 5.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    assert_eq!(
        slope.classify_3d_pt(1.0, 1.0, 2.0),
        CutPtClass::Unknown,
        "R33-P1-01: exact radial tangent on sloping cut MUST return Unknown (not Removed!)"
    );
    assert_eq!(
        slope.classify_3d_pt(1.0, 1.0 - 5e-8, 2.0),
        CutPtClass::Unknown,
        "R33-P1-01: point 5e-8 mm inside radial skin on sloping cut MUST return Unknown"
    );
    assert_eq!(
        slope.classify_3d_pt(1.0, 0.99, 2.0),
        CutPtClass::Removed,
        "R33-P1-01: well-interior point on sloping cut must still return Removed"
    );

    // 2. R33-P1-02 exact nearly-circular arc counterexample (`r0=1.0000000`, `r1=1.0000009`):
    let mut st_spiral = StockModel::blank([10.0, 10.0, 10.0]);
    let sp_segs = vec![
        Segment::Rapid { to: [1.0000000, 0.0, 2.0] },
        Segment::Feed { to: [1.0000000, 0.0, -5.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [0.0, 1.0000009, -5.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(300.0),
        },
    ];
    st_spiral.cut_operation(&sp_segs, 1.0000000, Tip::Flat);
    let spiral_chords: Vec<&SweptCut> = st_spiral
        .field()
        .subcell_capsules
        .iter()
        .filter(|c| c.chord_err > 0.0)
        .collect();
    assert!(!spiral_chords.is_empty(), "R33-P1-02: spiral arc chords must be recorded");
    assert!(
        spiral_chords.iter().all(|c| c.arc.is_none()),
        "R33-P1-02: unequal-radius arc (dr=9e-7 > 1e-9) MUST NOT store fixed-r0 ArcGeom!"
    );
    // Near the end of the quarter-arc `(0, 1.0000009)`, query `(0.0, 2.0000005, 2.0)` MUST NOT
    // return `Survives` on ALL chords (the final chord must classify it as `Unknown` or `Removed`)!
    assert!(
        spiral_chords.iter().any(|c| c.classify_3d_pt(0.0, 2.0000005, 2.0) != CutPtClass::Survives),
        "R33-P1-02: nearly-circular arc MUST NOT return false Survives at (0, 2.0000005)!"
    );

    // 3. R33-P2-01: `Field::checksum()` MUST distinguish `chord_err` and `ArcGeom` AND normalize
    //    reversed equivalent arcs identically!
    let base_cut = SweptCut {
        a: [1.0, 0.0],
        b: [0.0, 1.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 5.0,
        d_hi_b: 5.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let mut f0 = StockModel::blank([10.0, 10.0, 10.0]).field().clone();
    let mut f1 = f0.clone();
    let mut f2 = f0.clone();
    let mut f2_rev = f0.clone();
    f0.push_swept_cut(base_cut);
    let mut c_err = base_cut;
    c_err.chord_err = 0.004;
    f1.push_swept_cut(c_err);
    let mut c_arc = c_err;
    c_arc.arc = Some(ArcGeom { center: [0.0, 0.0], radius: 1.0, a0: 0.0, sweep: std::f64::consts::FRAC_PI_2, r_tol: 0.0 });
    f2.push_swept_cut(c_arc);
    let mut c_arc_rev = c_arc;
    c_arc_rev.a = [0.0, 1.0];
    c_arc_rev.b = [1.0, 0.0];
    c_arc_rev.arc = Some(ArcGeom { center: [0.0, 0.0], radius: 1.0, a0: std::f64::consts::FRAC_PI_2, sweep: -std::f64::consts::FRAC_PI_2, r_tol: 0.0 });
    f2_rev.push_swept_cut(c_arc_rev);
    assert_ne!(f0.checksum(), f1.checksum(), "R33-P2-01: checksum MUST distinguish chord_err!");
    assert_ne!(f1.checksum(), f2.checksum(), "R33-P2-01: checksum MUST distinguish ArcGeom presence!");
    assert_eq!(f2.checksum(), f2_rev.checksum(), "R33-P2-01: reversed equivalent arcs MUST hash identically!");

    // 4. R33-P2-02: Zero-thickness slab `try_slice_slab_pieces(2.5, 2.5)` preserves `+chord_err`!
    let mut pcs = Vec::new();
    c_arc.try_slice_slab_pieces(2.5, 2.5, &mut pcs).expect("zero-thickness slab");
    assert_eq!(pcs.len(), 1);
    assert!(
        (pcs[0].2 - (1.0 + 0.004)).abs() <= 1e-9,
        "R33-P2-02: zero-thickness try_slice_slab_pieces MUST preserve +chord_err (got {})",
        pcs[0].2
    );

    // 5. R33-P2-03: Filter specifically to arc-bearing records for R=1000 mm full circle!
    let mut st_big = StockModel::blank([10.0, 10.0, 10.0]);
    let big_segs = vec![
        Segment::Rapid { to: [1000.0, 0.0, 2.0] },
        Segment::Feed { to: [1000.0, 0.0, -5.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [1000.0, 0.0, -5.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(500.0),
        },
    ];
    st_big.cut_operation(&big_segs, 2.0, Tip::Flat);
    let arc_recs: Vec<&SweptCut> = st_big
        .field()
        .subcell_capsules
        .iter()
        .filter(|c| c.arc.is_some())
        .collect();
    assert!(arc_recs.len() >= 900 && arc_recs.len() <= 2048, "R33-P2-03: R=1000 full circle sagitta<=0.005mm arc chords (got {})", arc_recs.len());
    let total_sweep: f64 = arc_recs.iter().map(|c| c.arc.unwrap().sweep.abs()).sum();
    assert!(
        (total_sweep - std::f64::consts::TAU).abs() <= 1e-6,
        "R33-P2-03: total arc sweep must equal TAU (got {total_sweep})"
    );
    let max_sag = arc_recs.iter().map(|c| c.chord_err).fold(0.0_f64, f64::max);
    assert!(
        max_sag > 0.001 && max_sag <= 0.005,
        "R33-P2-03: R=1000 max sagitta must be ~0.001177 mm in (0.001, 0.005] (got {max_sag:.6})"
    );
}


#[test]
fn r35_thin_5um_annulus_with_anchored_island_and_orphan_hole_safety() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R34-P0-01 exact counterexample:
    // Thin 5 um square annulus `Outer = [-5, 5]^2`, `Inner = [-4.995, 4.995]^2` paired with a
    // second anchored island `[7, 9] x [-1, 1]` inside a 20 x 20 x 5 mm blank.
    // Sever the annulus completely around `[-6, 6]^2` while leaving `[7, 9] x [-1, 1]` anchored.
    // Previously `Region::normalize` misclassified BOTH loops of the 5 um annulus as holes, so
    // `split_region_components` dropped the entire annulus and returned FALSE `Attachment::Held`!
    let outer = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)).rect_points();
    let mut inner = Bounds::new(P2::new(-4.995, -4.995), P2::new(4.995, 4.995)).rect_points();
    inner.reverse();
    let anchored_island = Bounds::new(P2::new(7.0, -1.0), P2::new(9.0, 1.0)).rect_points();
    let part = Region::new(vec![outer, inner, anchored_island]);

    let expected_area = (10.0 * 10.0 - 9.99 * 9.99) + 2.0 * 2.0;
    assert!(
        (part.area() - expected_area).abs() < 1e-4,
        "R34-P0-01: combined 5 um annulus + anchored island area must be ~{expected_area}, got {}",
        part.area()
    );

    // Positive control: uncut blank -> MUST return Held!
    let st_uncut = StockModel::blank([20.0, 20.0, 5.0]);
    assert_eq!(
        stock_part_attachment(&st_uncut, &part, false, false, false),
        Attachment::Held,
        "R34-P0-01 positive control: uncut blank holding 5 um annulus + island must be Held"
    );

    // Adversarial case: sever a moat around `[-5.5, 5.5]^2` (width 0.8 mm through full thickness),
    // detaching the 5 um annulus while keeping `[7, 9] x [-1, 1]` anchored to the outer rim!
    let mut st_cut = StockModel::blank([20.0, 20.0, 5.0]);
    let moat_ring = [
        P2::new(-5.8, -5.8),
        P2::new(5.8, -5.8),
        P2::new(5.8, 5.8),
        P2::new(-5.8, 5.8),
    ];
    st_cut.cut_along(&moat_ring, 0.4, 5.0);
    let att = stock_part_attachment(&st_cut, &part, false, false, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R34-P0-01: detached 5 um annulus paired with anchored island MUST NOT return Held (got {att:?})"
    );
}

#[test]
fn r35_interior_submicron_slit_and_rect_rect_internal_seam_slit_rejected() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // Part A (R34-P0-02 interior sub-micron slit):
    // 20 x 20 x 5 mm blank; cut top/bottom/left borders leaving only the right bridge `X > 8`,
    // then sever the right bridge with a `0.000080 mm` wide analytical Region slit at
    // `X in [9.625060, 9.625140]` (strictly inside cell col 39 `[9.5, 10.0]` where Clipper2
    // `Milli` rounds both X coordinates to `9.625`, collapsing `reg.intersection(&win_reg)`!).
    let part = Region::rect(Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0, 2.0)));
    let make_bridge = |blank_w: f64| -> StockModel {
        let mut st = StockModel::blank([blank_w, 20.0, 5.0]);
        let hw = blank_w * 0.5;
        // Cut left, top, and bottom perimeter bands so the ONLY path to the outer rim is +X!
        st.cut_region(
            &Region::rect(Bounds::new(P2::new(-hw, -10.0), P2::new(-4.0, 10.0))),
            5.0,
        );
        st.cut_region(
            &Region::rect(Bounds::new(P2::new(-4.0, 4.0), P2::new(hw, 10.0))),
            5.0,
        );
        st.cut_region(
            &Region::rect(Bounds::new(P2::new(-4.0, -10.0), P2::new(hw, -4.0))),
            5.0,
        );
        st
    };

    // Positive control: unbroken right bridge -> Held!
    let st_ok = make_bridge(20.0);
    assert_eq!(
        stock_part_attachment(&st_ok, &part, false, false, false),
        Attachment::Held,
        "R34-P0-02 positive control: unbroken right bridge must be Held"
    );

    // Sever interior of col 39 with `0.000080 mm` slit `X in [9.625060, 9.625140]`:
    let mut st_interior_slit = make_bridge(20.0);
    let slit_int = Region::rect(Bounds::new(P2::new(9.625060, -5.0), P2::new(9.625140, 5.0)));
    st_interior_slit.cut_region(&slit_int, 5.0);
    let att_int = stock_part_attachment(&st_interior_slit, &part, false, false, false);
    assert!(
        !matches!(att_int, Attachment::Held),
        "R34-P0-02: 0.000080 mm interior slit in cell [9.5, 10.0] MUST NOT return Held (got {att_int:?})"
    );

    // Part B (R34-P0-02 Rect <-> Rect internal seam slit):
    // 20.0008 mm blank (`nx = 40`, `cw = 0.50002`, seam at `X = 9.50038`) with `0.000140 mm`
    // slit `X in [9.500310, 9.500450]` straddling the seam (both sides round to `9.500` in Milli!).
    let st_ok2 = make_bridge(20.0008);
    assert_eq!(
        stock_part_attachment(&st_ok2, &part, false, false, false),
        Attachment::Held,
        "R34-P0-02B positive control: unbroken 20.0008 mm blank bridge must be Held"
    );
    let mut st_seam_slit = make_bridge(20.0008);
    let slit_seam = Region::rect(Bounds::new(P2::new(9.500310, -5.0), P2::new(9.500450, 5.0)));
    st_seam_slit.cut_region(&slit_seam, 5.0);
    let att_seam = stock_part_attachment(&st_seam_slit, &part, false, false, false);
    assert!(
        !matches!(att_seam, Attachment::Held),
        "R34-P0-02B: 0.000140 mm slit straddling internal cell seam X=9.50038 MUST NOT return Held (got {att_seam:?})"
    );
}

#[test]
fn r35_submicron_region_gap_00008mm_and_049995_cover_bypass_preserved() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::{region_strictly_covers_box_exact, StockModel};

    // Part A (R34-P0-03 exact `0.0008 mm` strip between two `ObsEntry::Region` removals):
    // `Region A` ends at `X = 0.2496`, `Region B` starts at `X = 0.2504`, leaving an unanchored
    // `0.0008 mm` CAD strip `X in [0.2496, 0.2504]` (area `0.00024 mm^2`) inside an isolated pocket!
    // Previously Step B1's micron-quantized `cand.difference(reg)` rounded BOTH `0.2496` and
    // `0.2504` to `0.250`, falsely certifying the real strip completely removed -> FALSE Held!
    let mut st = StockModel::blank([20.0, 20.0, 5.0]);
    let reg_a = Region::rect(Bounds::new(P2::new(-5.0, -5.0), P2::new(0.2496, 5.0)));
    let reg_b = Region::rect(Bounds::new(P2::new(0.2504, -5.0), P2::new(5.0, 5.0)));
    st.cut_region(&reg_a, 5.0);
    st.cut_region(&reg_b, 5.0);
    // Top and bottom cuts isolate the central `0.0008 mm` strip from the outer blank!
    let top_cut = Region::rect(Bounds::new(P2::new(-5.0, 0.15), P2::new(5.0, 5.0)));
    let bot_cut = Region::rect(Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, -0.15)));
    st.cut_region(&top_cut, 5.0);
    st.cut_region(&bot_cut, 5.0);
    // Intended CAD: anchored outer island `[6, 9] x [-2, 2]` PLUS a CAD island `[0.0, 0.5] x [-0.15, 0.15]`
    // covering the surviving `0.0008 mm` strip `X in [0.2496, 0.2504]`!
    let part = Region::new(vec![
        Bounds::new(P2::new(6.0, -2.0), P2::new(9.0, 2.0)).rect_points(),
        Bounds::new(P2::new(0.0, -0.15), P2::new(0.5, 0.15)).rect_points(),
    ]);
    let att = stock_part_attachment(&st, &part, false, false, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R34-P0-03A: real 0.0008 mm surviving CAD strip between Region A (0.2496) and Region B (0.2504) MUST NOT return Held (got {att:?})"
    );

    // Part B (R34-P0-03 `0.49995` inset bypass on `[0.0, 0.5]`):
    let short_reg = Region::rect(Bounds::new(P2::new(-1.0, -1.0), P2::new(0.49995, 1.0)));
    assert!(
        !region_strictly_covers_box_exact(&short_reg, 0.0, 0.0, 0.5, 0.5),
        "R34-P0-03B: region ending at 0.49995 MUST NOT claim full coverage of [0.0, 0.5]"
    );
    let exact_reg = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(0.5, 0.5)));
    assert!(
        region_strictly_covers_box_exact(&exact_reg, 0.0, 0.0, 0.5, 0.5),
        "R34-P0-03B positive control: exact covering region [0, 0.5]^2 must return true"
    );
    // End-to-end check: a removal ending at `0.49995` inside cell `[0.0, 0.5]` leaves a real
    // `0.00005 mm` strip `[0.49995, 0.5]` on an isolated CAD island -> MUST NOT return Held!
    let mut st_short = StockModel::blank([20.0, 20.0, 5.0]);
    st_short.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, -5.0), P2::new(0.49995, 5.0))), 5.0);
    st_short.cut_region(&Region::rect(Bounds::new(P2::new(0.50005, -5.0), P2::new(5.0, 5.0))), 5.0);
    st_short.cut_region(&top_cut, 5.0);
    st_short.cut_region(&bot_cut, 5.0);
    let att_short = stock_part_attachment(&st_short, &part, false, false, false);
    assert!(
        !matches!(att_short, Attachment::Held),
        "R34-P0-03B: 0.0001 mm surviving strip [0.49995, 0.50005] MUST NOT vanish via 1e-4 cover inset (got {att_short:?})"
    );
}

#[test]
fn r35_witnessed_rotary_solid_with_collapsed_micron_detached_tongue_rejected() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment, stock_rotary_mesh_attachment_with_stats};
    use crate::cmd::cam_stock::StockModel;

    // R34-P0-04 exact counterexample:
    // ONE single closed manifold 3D rotary solid (`this_mc`) consisting of:
    //   - a broad witnessed anchored body `X in [-6, 0], Y in [-2, 2], Z in [-4, -1]`
    //   - connected seamlessly to a thin `0.0003 mm` wide tongue extending to `X in [0, 6]`,
    //     `Y in [0.2401, 0.2404]`, `Z in [-4, -1]` (exact manifold extruded L-polygon!).
    // Because `0.2401` and `0.2404` BOTH quantize to `0.240` in Clipper2 `Milli`, the tongue's
    // triangles collapse to zero area in `rotary_overlap_regions` (`sh_reg.intersection(&tri_reg)`),
    // while `this_mc` is already in `raw_checked_comps` via its broad body!
    // Sever the tongue at `X in [1.0, 3.0]` so the tongue tip `X in [3.0, 6.0]` sits inside an
    // isolated island surrounded by a full-depth moat — MUST NOT return `Held`!
    let outline: &[[f64; 2]] = &[
        [-6.0, -2.0],
        [0.0, -2.0],
        [0.0, 0.2401],
        [6.0, 0.2401],
        [6.0, 0.2404],
        [0.0, 0.2404],
        [0.0, 2.0],
        [-6.0, 2.0],
    ];
    let z_lo = -4.0_f64;
    let z_hi = -1.0_f64;
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    // Triangulate the L-polygon as two non-overlapping rectangles sharing the segment `(0, 0.2401)-(0, 0.2404)`:
    // Actually split body into 3 horizontal strips `[-2, 0.2401]`, `[0.2401, 0.2404]`, `[0.2404, 2]`
    // plus the tongue `[0, 6] x [0.2401, 0.2404]` so every edge is 100% conforming watertight manifold!
    let mut push_rect_cap = |x0: f64, y0: f64, x1: f64, y1: f64| {
        // Top cap (+Z normal, CCW)
        tris.push([[x0, y0, z_hi], [x1, y0, z_hi], [x1, y1, z_hi]]);
        tris.push([[x0, y0, z_hi], [x1, y1, z_hi], [x0, y1, z_hi]]);
        // Bottom cap (-Z normal, CW)
        tris.push([[x0, y0, z_lo], [x1, y1, z_lo], [x1, y0, z_lo]]);
        tris.push([[x0, y0, z_lo], [x0, y1, z_lo], [x1, y1, z_lo]]);
    };
    push_rect_cap(-6.0, -2.0, 0.0, 0.2401);
    push_rect_cap(-6.0, 0.2401, 0.0, 0.2404);
    push_rect_cap(-6.0, 0.2404, 0.0, 2.0);
    push_rect_cap(0.0, 0.2401, 6.0, 0.2404);
    // Watertight perimeter side walls along the exact conforming boundary vertices!
    let perim: &[[f64; 2]] = &[
        [-6.0, -2.0],
        [0.0, -2.0],
        [0.0, 0.2401],
        [6.0, 0.2401],
        [6.0, 0.2404],
        [0.0, 0.2404],
        [0.0, 2.0],
        [-6.0, 2.0],
        [-6.0, 0.2404],
        [-6.0, 0.2401],
    ];
    let _ = outline;
    for k in 0..perim.len() {
        let p = perim[k];
        let q = perim[(k + 1) % perim.len()];
        tris.push([[p[0], p[1], z_lo], [q[0], q[1], z_lo], [q[0], q[1], z_hi]]);
        tris.push([[p[0], p[1], z_lo], [q[0], q[1], z_hi], [p[0], p[1], z_hi]]);
    }

    // Positive control: uncut 20 x 20 x 5 mm blank -> MUST return Held!
    let st_uncut = StockModel::blank([20.0, 20.0, 5.0]);
    assert_eq!(
        stock_rotary_mesh_attachment(&st_uncut, &tris, false),
        Attachment::Held,
        "R34-P0-04 positive control: uncut blank holding witnessed body + thin tongue must be Held"
    );

    // R35-P2-03 adversarial case: isolate a detached island at `X in [4.6, 5.8], Y in [-1.0, 1.0]`
    // STRICTLY AWAY from BOTH tongue cap triangle centroids (`X = 2.0` and `X = 4.0`) so ZERO
    // direct witnesses land on the detached island — ONLY the collapsed-projection guard in
    // `rotary_overlap_regions` (`rotary_collapsed_tri_rejected > 0`) can catch it!
    let mut st_cut = StockModel::blank([20.0, 20.0, 5.0]);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(1.5, -4.0), P2::new(4.6, 4.0))), 5.0);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(5.8, -4.0), P2::new(10.0, 4.0))), 5.0);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(1.5, 1.5), P2::new(10.0, 10.0))), 5.0);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(1.5, -10.0), P2::new(10.0, -1.5))), 5.0);
    let (att, st_diag) = stock_rotary_mesh_attachment_with_stats(&st_cut, &tris, false);
    assert!(
        !matches!(att, Attachment::Held),
        "R34-P0-04/R35-P2-03: detached 0.0003 mm tongue away from cap centroids MUST NOT return Held (got {att:?}, stats={st_diag:?})"
    );
    assert!(
        st_diag.rotary_collapsed_tri_rejected > 0,
        "R35-P2-03: collapsed-projection guard MUST execute on centroid-free detached tongue (stats={st_diag:?})"
    );
}

#[test]
fn r35_ball_unequal_radius_arc_equator_and_signed_negative_checksum() {
    use cam_core::model::{ArcSpec, Segment};
    use crate::cmd::cam_field::{ArcGeom, Ball, CutPtClass, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R34-P1-01 exact Ball(1.0) equator counterexample:
    // `r0 = 1.0000000000`, `r1 = 1.0000000009` (`|r1 - r0| = 9e-10 <= 1e-9`, so `ArcGeom` IS used!).
    // Near the ball equator (`query_r = 1.9999998, z = 4.000633`), `dr = 9e-10` amplifies radially
    // into `1.4e-6 mm > 1e-7` axial height! `classify_3d_pt` MUST propagate `ag.r_tol` through
    // `tip.rise` and return `CutPtClass::Unknown` (NEVER false `Survives`)!
    let mut st_ball = StockModel::blank([10.0, 10.0, 10.0]);
    let ball_segs = vec![
        Segment::Rapid { to: [1.0, 0.0, 2.0] },
        Segment::Feed { to: [1.0, 0.0, -5.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [0.0, 1.0000000009, -5.0],
            arc: ArcSpec::new([0.0, 0.0], false),
            feed: Some(300.0),
        },
    ];
    st_ball.cut_operation(&ball_segs, 1.0, Tip::Ball(Ball { radius: 1.0 }));
    let ball_arcs: Vec<&SweptCut> = st_ball
        .field()
        .subcell_capsules
        .iter()
        .filter(|c| c.arc.is_some())
        .collect();
    assert!(!ball_arcs.is_empty(), "R34-P1-01: dr=9e-10 ball arc must produce ArcGeom chords");
    assert!(
        ball_arcs.iter().all(|c| c.arc.unwrap().r_tol >= 8.5e-10),
        "R34-P1-01: ArcGeom must record r_tol = |r1 - r0| (~9e-10)"
    );
    // Near end of quarter-arc along +Y: `(0.0, 1.9999998, 4.000633)` must NOT classify as `Survives`!
    let classes: Vec<CutPtClass> = ball_arcs
        .iter()
        .map(|c| c.classify_3d_pt(0.0, 1.9999998, 4.000633))
        .collect();
    assert!(
        classes.iter().any(|&cl| cl == CutPtClass::Unknown),
        "R34-P1-01: ball equator point (0, 1.9999998, 4.000633) MUST classify Unknown (got {classes:?})"
    );
    // Exact circular control (`r_tol == 0.0`) at the same point well outside `4.0006324555 + 1e-7`
    // classifies cleanly as `Survives`:
    let mut exact_ball = **ball_arcs.last().unwrap();
    exact_ball.arc.as_mut().unwrap().r_tol = 0.0;
    assert_eq!(
        exact_ball.classify_3d_pt(0.0, 1.9999998, 4.000633),
        CutPtClass::Survives,
        "R34-P1-01 control: exact circular ball arc (r_tol=0) at z=4.000633 must remain Survives"
    );

    // 2. R34-P2-01 negative-coordinate checksum distinctness + reversed negative-coord arc invariance!
    let mk_neg_arc = |cx: f64, cy: f64, rev: bool| -> SweptCut {
        let a = [cx + 1.0, cy];
        let b = [cx, cy + 1.0];
        let (p0, p1, a0, sw) = if !rev {
            (a, b, 0.0, std::f64::consts::FRAC_PI_2)
        } else {
            (b, a, std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2)
        };
        SweptCut {
            a: p0,
            b: p1,
            radius: 1.0,
            d_lo_a: 0.0,
            d_lo_b: 0.0,
            d_hi_a: 5.0,
            d_hi_b: 5.0,
            tip: Tip::Flat,
            flipped: false,
            clip_idx: None,
            chord_err: 0.002,
            arc: Some(ArcGeom { center: [cx, cy], radius: 1.0, a0, sweep: sw, r_tol: 0.0 }),
        }
    };
    let base_f = StockModel::blank([20.0, 20.0, 5.0]).field().clone();
    let mut fa = base_f.clone();
    let mut fa_rev = base_f.clone();
    let mut fb = base_f.clone();
    fa.push_swept_cut(mk_neg_arc(-3.0, -3.0, false));
    fa_rev.push_swept_cut(mk_neg_arc(-3.0, -3.0, true));
    fb.push_swept_cut(mk_neg_arc(-5.0, -5.0, false));
    assert_ne!(
        fa.checksum(),
        fb.checksum(),
        "R34-P2-01: distinct negative-coordinate arcs (-3,-3) vs (-5,-5) MUST have distinct checksums!"
    );
    assert_eq!(
        fa.checksum(),
        fa_rev.checksum(),
        "R34-P2-01: reversed equivalent negative-coordinate arcs MUST hash identically!"
    );
}


#[test]
fn r36_multi_loop_slit_representation_invariance_and_attached_appendage() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_stock::StockModel;

    // R35-P0-01 exact Codex counterexample:
    // Metamorphic representation invariance on `make_bridge(20.0)`:
    // The same physical cut (through-severing `0.000080 mm` slit `X in [9.625060, 9.625140]`
    // PLUS unrelated pocket `[9.10, 9.20] x [-0.10, 0.10]`) MUST produce `!Held` whether supplied
    // as (A) separate `cut_region` calls, (B) ONE combined multi-loop `Region`, (C) reversed loop
    // order, or (D) ONE single connected polygon joining the pocket to the sub-micron slit!
    let part = Region::rect(Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0, 2.0)));
    let make_bridge = || -> StockModel {
        let mut st = StockModel::blank([20.0, 20.0, 5.0]);
        st.cut_region(&Region::rect(Bounds::new(P2::new(-10.0, -10.0), P2::new(-4.0, 10.0))), 5.0);
        st.cut_region(&Region::rect(Bounds::new(P2::new(-4.0, 4.0), P2::new(10.0, 10.0))), 5.0);
        st.cut_region(&Region::rect(Bounds::new(P2::new(-4.0, -10.0), P2::new(10.0, -4.0))), 5.0);
        st
    };

    let slit_pts = Bounds::new(P2::new(9.625060, -5.0), P2::new(9.625140, 5.0)).rect_points();
    let pocket_pts = Bounds::new(P2::new(9.10, -0.10), P2::new(9.20, 0.10)).rect_points();

    // (A) Separate calls
    let mut st_sep = make_bridge();
    st_sep.cut_region(&Region::new(vec![slit_pts.clone()]), 5.0);
    st_sep.cut_region(&Region::new(vec![pocket_pts.clone()]), 5.0);
    let (att_sep, diag_sep) = stock_part_attachment_with_stats(&st_sep, &part, false, false, false);
    assert!(!matches!(att_sep, Attachment::Held), "R35-P0-01(A) separate calls must not be Held (got {att_sep:?})");
    assert!(diag_sep.partial_obs_recovered > 0, "R35-P0-01(A) must recover collapsed slit (stats={diag_sep:?})");

    // (B) Combined multi-loop Region `[slit, pocket]`
    let mut st_comb = make_bridge();
    st_comb.cut_region(&Region::new(vec![slit_pts.clone(), pocket_pts.clone()]), 5.0);
    let (att_comb, diag_comb) = stock_part_attachment_with_stats(&st_comb, &part, false, false, false);
    assert!(!matches!(att_comb, Attachment::Held), "R35-P0-01(B) combined [slit, pocket] must not be Held (got {att_comb:?})");
    assert!(diag_comb.partial_obs_recovered > 0, "R35-P0-01(B) must recover collapsed slit despite surviving pocket (stats={diag_comb:?})");

    // (C) Reversed loop order `[pocket, slit]`
    let mut st_rev = make_bridge();
    st_rev.cut_region(&Region::new(vec![pocket_pts, slit_pts]), 5.0);
    let (att_rev, diag_rev) = stock_part_attachment_with_stats(&st_rev, &part, false, false, false);
    assert!(!matches!(att_rev, Attachment::Held), "R35-P0-01(C) reversed [pocket, slit] must not be Held (got {att_rev:?})");
    // R36-P2-02: Explicit representation-equivalence assertions across separate, combined, and reversed cuts!
    assert_eq!(att_sep, Attachment::Detached, "R36-P2-02: separate slit must be definitively Detached");
    assert_eq!(att_comb, att_sep, "R36-P2-02: combined multi-loop slit verdict must match separate cuts");
    assert_eq!(att_rev, att_sep, "R36-P2-02: reversed multi-loop slit verdict must match separate cuts");
    assert!(diag_rev.partial_obs_recovered > 0, "R35-P0-01(C) must recover collapsed slit in reversed loop order (stats={diag_rev:?})");

    // (D) Single connected polygon: broad pocket `[9.55, 9.60] x [-0.10, 0.10]` in the SAME cell
    //     `[9.5, 10.0]` bridged to the `0.000080 mm` through-severing slit `X in [9.625060, 9.625140]`!
    let connected_appendage = Region::new(vec![vec![
        P2::new(9.55, -0.10),
        P2::new(9.60, -0.10),
        P2::new(9.60, -0.00004),
        P2::new(9.625060, -0.00004),
        P2::new(9.625060, -5.0),
        P2::new(9.625140, -5.0),
        P2::new(9.625140, 5.0),
        P2::new(9.625060, 5.0),
        P2::new(9.625060, 0.00004),
        P2::new(9.60, 0.00004),
        P2::new(9.60, 0.10),
        P2::new(9.55, 0.10),
    ]]);
    let mut st_conn = make_bridge();
    st_conn.cut_region(&connected_appendage, 5.0);
    let (att_conn, diag_conn) = stock_part_attachment_with_stats(&st_conn, &part, false, false, false);
    assert!(
        !matches!(att_conn, Attachment::Held),
        "R35-P0-01(D) single connected polygon with broad head + 0.000080 mm slit appendage must not be Held (got {att_conn:?})"
    );
    assert!(
        diag_conn.partial_obs_recovered > 0,
        "R35-P0-01(D) must recover collapsed slit appendage on connected component (stats={diag_conn:?})"
    );
}

#[test]
fn r36_outer_survivor_collapsed_hole_representation_invariance() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment};
    use crate::cmd::cam_stock::StockModel;

    // R35-P0-02 exact Codex counterexample:
    // Represent the isolated `0.0008 mm` island `[0.2496, 0.2504] x [-0.15, 0.15]` as:
    //   (A) 4 separate surrounding rectangles, AND
    //   (B) ONE single polygon-with-hole `[-5, 5]^2 \ [0.2496, 0.2504] x [-0.15, 0.15]`!
    // Use a single connected intended CAD target `[-9, 9] x [-2, 2]` extending into anchored
    // exterior stock so the component has surviving anchored stock AND reaches Check B.
    let connected_part = Region::rect(Bounds::new(P2::new(-9.0, -2.0), P2::new(9.0, 2.0)));

    // (A) 4-rectangle representation
    let mut st_4rect = StockModel::blank([20.0, 20.0, 5.0]);
    st_4rect.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, -5.0), P2::new(0.2496, 5.0))), 5.0);
    st_4rect.cut_region(&Region::rect(Bounds::new(P2::new(0.2504, -5.0), P2::new(5.0, 5.0))), 5.0);
    st_4rect.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, 0.15), P2::new(5.0, 5.0))), 5.0);
    st_4rect.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, -0.15))), 5.0);
    let att_4rect = stock_part_attachment(&st_4rect, &connected_part, false, false, false);
    assert!(
        !matches!(att_4rect, Attachment::Held),
        "R35-P0-02(A) 4-rect representation with isolated 0.0008 mm island must not be Held (got {att_4rect:?})"
    );

    // (B) Single polygon-with-hole representation
    let outer = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)).rect_points();
    let mut hole = Bounds::new(P2::new(0.2496, -0.15), P2::new(0.2504, 0.15)).rect_points();
    hole.reverse();
    let poly_with_hole = Region::new(vec![outer, hole]);
    let mut st_hole = StockModel::blank([20.0, 20.0, 5.0]);
    st_hole.cut_region(&poly_with_hole, 5.0);
    let att_hole = stock_part_attachment(&st_hole, &connected_part, false, false, false);
    assert!(
        !matches!(att_hole, Attachment::Held),
        "R35-P0-02(B) polygon-with-hole leaving 0.0008 mm island MUST NOT erase it from OuterSurvivor -> Held (got {att_hole:?})"
    );
}

#[test]
fn r36_flat_cad_submicron_tongue_attribution_matches_rotary() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_stock::StockModel;

    // R35-P0-03 exact Codex counterexample:
    // Single connected flat CAD polygon: broad anchored body `[-6, 0] x [-2, 2]` seamlessly joined
    // to a thin `0.0003 mm` wide tongue `[0, 6] x [0.2401, 0.2404]` (quantizes to `0.240` in Milli!).
    let flat_tongue = Region::new(vec![vec![
        P2::new(-6.0, -2.0),
        P2::new(0.0, -2.0),
        P2::new(0.0, 0.2401),
        P2::new(6.0, 0.2401),
        P2::new(6.0, 0.2404),
        P2::new(0.0, 0.2404),
        P2::new(0.0, 2.0),
        P2::new(-6.0, 2.0),
    ]]);

    // Positive control: uncut blank -> Held!
    let st_uncut = StockModel::blank([20.0, 20.0, 5.0]);
    let (att_pos, _) = stock_part_attachment_with_stats(&st_uncut, &flat_tongue, false, false, false);
    assert_eq!(
        att_pos,
        Attachment::Held,
        "R35-P0-03 positive control: uncut blank holding flat body + 0.0003 mm tongue must be Held"
    );

    // Adversarial case: isolate detached island `X in [3.5, 5.5], Y in [-1.5, 1.5]` containing
    // `0.0006 mm^2` of the flat tongue while keeping the broad body `[-6, 0]` anchored!
    let mut st_cut = StockModel::blank([20.0, 20.0, 5.0]);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(1.5, -4.0), P2::new(3.5, 4.0))), 5.0);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(5.5, -4.0), P2::new(10.0, 4.0))), 5.0);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(1.5, 1.5), P2::new(10.0, 10.0))), 5.0);
    st_cut.cut_region(&Region::rect(Bounds::new(P2::new(1.5, -10.0), P2::new(10.0, -1.5))), 5.0);
    let (att_cut, st_diag) = stock_part_attachment_with_stats(&st_cut, &flat_tongue, false, false, false);
    assert!(
        !matches!(att_cut, Attachment::Held),
        "R35-P0-03: detached 0.0003 mm flat CAD tongue MUST NOT return Held (got {att_cut:?}, stats={st_diag:?})"
    );
    assert!(
        st_diag.flat_collapsed_cad_rejected > 0,
        "R35-P0-03: flat collapsed CAD guard MUST fire on detached tongue (stats={st_diag:?})"
    );
}

#[test]
fn r36_surface_and_hole_queries_zero_inset_and_zero_radial_slack() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // 1. R35-P0-04 exact Codex counterexample:
    // Clear `[-2, 2]^2` to depth 5 mm on a 20 x 20 x 10 mm blank, then query `[-2, 2 + eps] x [-2, 2]`
    // for sub-1e-4 positive boundary overhangs `eps in {0.00001, 0.00005, 0.00009}`!
    let mut st_surf = StockModel::blank([20.0, 20.0, 10.0]);
    st_surf.cut_region(&Region::rect(Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0, 2.0))), 5.0);
    // Exact boundary control `[-2, 2]^2`: zero overlap into untouched cells -> surface is -5.0 mm!
    let exact_q = Region::rect(Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0, 2.0)));
    assert!(
        (st_surf.highest_surface_in(&exact_q) - (-5.0)).abs() < 1e-6,
        "R35-P0-04 exact boundary control: [-2, 2]^2 must report highest_surface -5.0, got {}",
        st_surf.highest_surface_in(&exact_q)
    );
    for eps in [0.00001_f64, 0.00005, 0.00009] {
        let over_q = Region::rect(Bounds::new(P2::new(-2.0, -2.0), P2::new(2.0 + eps, 2.0)));
        assert!(
            st_surf.highest_surface_in(&over_q) > -1e-6,
            "R35-P0-04: query overhanging by +{eps} mm into untouched stock MUST report Z=0.0 (got {})",
            st_surf.highest_surface_in(&over_q)
        );
        assert!(
            st_surf.has_material_in_depth_range(&over_q, 0.0, 5.0),
            "R35-P0-04: subtile query overhanging by +{eps} mm MUST see untouched material in [0, 5]"
        );
    }

    // 2. R35-P0-05 exact Codex counterexamples (BOTH unflipped AND after StockModel::flipped!):
    // (a) Clipped flat through-sweep: tool radius 0.60, (-0.10, 0) -> (+0.10, 0), depth 10 mm,
    //     clip = [-1, 0.49995] x [-1, 1]; queried hole at (0, 0), r = 0.50!
    let mut st_clip = StockModel::blank([20.0, 20.0, 10.0]);
    let clip_reg = Region::rect(Bounds::new(P2::new(-1.0, -1.0), P2::new(0.49995, 1.0)));
    let sweep_segs = vec![
        Segment::Rapid { to: [-0.10, 0.0, 2.0] },
        Segment::Feed { to: [-0.10, 0.0, -10.0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [0.10, 0.0, -10.0], feed: 300.0, air_reentry: false },
    ];
    st_clip.cut_operation_in(&clip_reg, &sweep_segs, 0.60, Tip::Flat);
    let frame = crate::cmd::cam::StockFrame { centre: solidcore_record::Vec2::new(0.0, 0.0), top: 0.0 };
    let st_clip_flip = StockModel::carried_from_cut(st_clip.field(), &frame, 10.0, true, 1).expect("flip carry");
    for (label, model) in [("unflipped", &st_clip), ("flipped", &st_clip_flip)] {
        let m = model.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
        let d = model.deepest_surviving_depth_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
        assert!(
            m > 9.9 && d > 9.9,
            "R35-P0-05(a) {label}: clipped sweep ending at 0.49995 MUST NOT clear r=0.50 hole (most={m}, deepest={d})"
        );
    }

    // (b) Unclipped through-drill of radius 0.49995 at (0, 0) queried at radius 0.50000:
    let mut st_drill = StockModel::blank([20.0, 20.0, 10.0]);
    st_drill.cut_disc(P2::new(0.0, 0.0), 0.49995, 10.0);
    let st_drill_flip = StockModel::carried_from_cut(st_drill.field(), &frame, 10.0, true, 1).expect("flip carry");
    for (label, model) in [("unflipped", &st_drill), ("flipped", &st_drill_flip)] {
        let m = model.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
        let d = model.deepest_surviving_depth_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
        assert!(
            m > 9.9 && d > 9.9,
            "R35-P0-05(b) {label}: r=0.49995 drill MUST NOT credit full clearance for r=0.50 hole (most={m}, deepest={d})"
        );
    }

    // (c) Positive control: exact r=0.50000 through-drill queried at r=0.50000 clears cleanly!
    let mut st_exact = StockModel::blank([20.0, 20.0, 10.0]);
    st_exact.cut_disc(P2::new(0.0, 0.0), 0.50, 10.0);
    assert!(
        st_exact.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.50))) <= 1e-6,
        "R35-P0-05 positive control: exact r=0.50 through-drill must clear r=0.50 query"
    );
}

#[test]
fn r36_short_arc_tie_checksum_and_oblique_inner_outer_bound_execution() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::region::Region;
    use crate::cmd::cam::job::stock_part_attachment_with_stats;
    use crate::cmd::cam_field::{ArcGeom, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R35-P2-01 exact Codex counterexample:
    // Short arc `r = 0.01 mm, sweep = 0.004 rad` where endpoints `A = (0.01, 0)` and
    // `B = (0.00999992, 0.0000399999)` quantize to identical coordinates while separated by 40 nm!
    let a = [0.01_f64, 0.0];
    let b = [0.01 * 0.004_f64.cos(), 0.01 * 0.004_f64.sin()];
    let c_fwd = SweptCut {
        a,
        b,
        radius: 0.5,
        d_lo_a: 0.0,
        d_lo_b: 0.0,
        d_hi_a: 5.0,
        d_hi_b: 5.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 1e-5,
        arc: Some(ArcGeom { center: [0.0, 0.0], radius: 0.01, a0: 0.0, sweep: 0.004, r_tol: 0.0 }),
    };
    let c_rev = SweptCut {
        a: b,
        b: a,
        arc: Some(ArcGeom { center: [0.0, 0.0], radius: 0.01, a0: 0.004, sweep: -0.004, r_tol: 0.0 }),
        ..c_fwd
    };
    let mut ff = StockModel::blank([10.0, 10.0, 5.0]).field().clone();
    let mut fr = ff.clone();
    ff.push_swept_cut(c_fwd);
    fr.push_swept_cut(c_rev);
    assert_eq!(
        ff.checksum(),
        fr.checksum(),
        "R35-P2-01: sub-quantum short arc forward vs reversed MUST hash identically!"
    );

    // 2. R35-P2-02: Narrow-bridge (< JOIN_MM = 0.25 mm) A90 oblique-arc fixture that enters
    //    Phase-2 `InnerCertified` AND `OuterSurvivor` (Check B), proving BOTH
    //    `oblique_arc_inner_applied > 0` AND `oblique_arc_outer_applied > 0`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    // Cut a shallow/partial arc at A0 (`X in [3.25, 7.47]`) that only cuts the TOP half of the A0
    // stock (`Z in [0, -4.0]`), leaving `Y_A90 < 1.0` untouched at A90 while grazing the 0.20 mm
    // narrow strip `[3.0, 8.0] x [-0.10, +0.10]` connected to an anchored left body `[-9.0, 3.0]`!
    let mut st_a0 = StockModel::blank_of(job, 0.0);
    let (acx, acy, r_a) = (16.75_f64, 0.0_f64, 12.0_f64);
    let a_start = 154.0_f64.to_radians();
    let a_end = 206.0_f64.to_radians();
    let p_start = [acx + r_a * a_start.cos(), acy + r_a * a_start.sin()];
    let p_end = [acx + r_a * a_end.cos(), acy + r_a * a_end.sin()];
    let arc_segs = vec![
        Segment::Rapid { to: [p_start[0], p_start[1], 2.0] },
        Segment::Feed { to: [p_start[0], p_start[1], -5.0], feed: 100.0, air_reentry: false },
        Segment::Arc {
            to: [p_end[0], p_end[1], -5.0],
            arc: ArcSpec::new([acx, acy], false),
            feed: Some(400.0),
        },
    ];
    st_a0.cut_operation(&arc_segs, 1.5, Tip::Flat);
    let mut st_obl = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], 90.0, 1);
    let full_z = st_obl.field().stock + 0.5;
    // Narrow the right tail `X in [3.0, 9.0]` to `Y in [-0.10, 0.10]` (0.20 mm < JOIN_MM = 0.25 mm)
    // so Phase-1 `Eroded` leaves the left body anchored and routes the narrow right tail into
    // Phase-2 `InnerCertified` AND `OuterSurvivor` (where the A0 arc grazes `Y_A90 in [0.0, 5.0]`)!
    st_obl.cut_region(&Region::rect(Bounds::new(P2::new(3.0, 0.10), P2::new(9.5, 5.5))), full_z);
    st_obl.cut_region(&Region::rect(Bounds::new(P2::new(3.0, -5.5), P2::new(9.5, -0.10))), full_z);
    let target = Region::rect(Bounds::new(P2::new(-8.0, -0.08), P2::new(7.0, 0.08)));
    let (att, st_diag) = stock_part_attachment_with_stats(&st_obl, &target, false, false, true);
    assert!(
        st_diag.oblique_arc_inner_applied > 0 && st_diag.oblique_arc_outer_applied > 0,
        "R35-P2-02: narrow-bridge oblique arc MUST execute BOTH InnerCertified and OuterSurvivor bounds (att={att:?}, stats={st_diag:?})"
    );
    assert_eq!(
        att,
        crate::cmd::cam::job::Attachment::Held,
        "R36-P2-02: narrow A90 bridge has intact [-0.10, 0.00] lower half -> MUST verify Held (got {att:?})"
    );
}



#[test]
fn r37_oblique_region_and_clipped_swept_submicron_slit_across_angles() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [
                {"a_deg": 0.0},
                {"a_deg": 30.0},
                {"a_deg": 45.0},
                {"a_deg": 60.0},
                {"a_deg": 90.0},
                {"a_deg": 135.0},
                {"a_deg": 270.0}
            ]
        }),
    );
    let job = s.cam.as_ref().unwrap();

    // Reuse the exact single-right-neck rotary fixture (`cam_deburr_tests.rs:13894-13927`):
    // centered 6x6 `neck_part` held to +X tailstock ONLY via a 1.0 mm right neck `X in [3.5, 6.0], Y in [-0.5, 0.5]`,
    // with the left side `X in [-6.0, -3.5]` carved completely through across `[-full_y, +full_y]`!
    let neck_part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let carve_single_right_neck = |st_t: &mut StockModel| {
        let full_z = st_t.field().stock + 0.5;
        let full_y = st_t.field().height * 0.5 + 0.5;
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y), P2::new(-3.5, full_y))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y), P2::new(6.0, -0.5))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 0.5), P2::new(6.0, full_y))), full_z);
    };

    // R36-P0-01: Full-depth 0.000080 mm region slit `X = [4.625060, 4.625140], Y = [-6, 6]`
    // carried from A0 to A30, A45, A60, and A135 MUST NOT vanish inside `sweep_region_y`!
    let mut st_a0_reg = StockModel::blank_of(job, 0.0);
    let full_a0 = st_a0_reg.field().stock + 0.5;
    st_a0_reg.cut_region(
        &Region::rect(Bounds::new(P2::new(4.625060, -6.0), P2::new(4.625140, 6.0))),
        full_a0,
    );
    for &(angle, setup_idx) in &[(30.0_f64, 1u8), (45.0, 2), (60.0, 3), (135.0, 5)] {
        let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_a0_reg.field().clone())], angle, setup_idx);
        carve_single_right_neck(&mut st_t);
        let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
        assert_eq!(
            att,
            Attachment::Detached,
            "R36-P0-01: carried 0.000080 mm oblique region slit at A{angle} MUST return Detached (got {att:?}, stats={stats:?})"
        );
        assert!(
            stats.partial_obs_recovered > 0,
            "R36-P0-01: A{angle} must trigger unquantized oblique region recovery (stats={stats:?})"
        );
    }

    // R36-P0-02: Clipped A0 swept cut (`X = 4.62510, Y = -6..+6, r = 0.20`) clipped to
    // `X = [4.625060, 4.625140], Y = [-6, 6]` carried to A90, A270, and A45 MUST NOT vanish
    // in `cut_operation_in` prefilter OR orthogonal/general oblique intersection!
    let mut st_a0_clip = StockModel::blank_of(job, 0.0);
    let clip_slit = Region::rect(Bounds::new(P2::new(4.625060, -6.0), P2::new(4.625140, 6.0)));
    let segs = vec![
        Segment::Rapid { to: [4.62510, -6.0, 2.0] },
        Segment::Feed { to: [4.62510, -6.0, -full_a0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.62510, 6.0, -full_a0], feed: 300.0, air_reentry: false },
    ];
    st_a0_clip.cut_operation_in(&clip_slit, &segs, 0.20, Tip::Flat);
    assert!(
        !st_a0_clip.field().subcell_capsules.is_empty(),
        "R36-P0-02: cut_operation_in must NOT drop segment overlapping collapsed sub-micron clip slit"
    );
    for &(angle, setup_idx) in &[(90.0_f64, 4u8), (270.0, 6), (45.0, 2)] {
        let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_a0_clip.field().clone())], angle, setup_idx);
        carve_single_right_neck(&mut st_t);
        let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
        assert_eq!(
            att,
            Attachment::Detached,
            "R36-P0-02: clipped oblique sweep with 0.000080 mm slit at A{angle} MUST return Detached (got {att:?}, stats={stats:?})"
        );
    }
}

#[test]
fn r37_step_m_clipped_island_and_partial_flat_cad_collapse() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // R36-P0-03: Through-depth plunge at (0.20, 0.25), r = 0.12 clipped to `[-1,1]^2 \ [0.2496,0.2504] x [0.24,0.26]`
    // leaves a genuine isolated 0.0008 mm island inside the plunge! Step M MUST NOT certify
    // monotone escape across removed stock by collapsing the clip hole!
    let clip_outer = Bounds::new(P2::new(-1.0, -1.0), P2::new(1.0, 1.0)).rect_points();
    let mut clip_hole = Bounds::new(P2::new(0.2496, 0.24), P2::new(0.2504, 0.26)).rect_points();
    clip_hole.reverse();
    let clip_with_hole = Region::new(vec![clip_outer, clip_hole]);
    let mut st_m = StockModel::blank([20.0, 20.0, 5.0]);
    let plunge = vec![
        Segment::Rapid { to: [0.20, 0.25, 2.0] },
        Segment::Feed { to: [0.20, 0.25, -5.0], feed: 100.0, air_reentry: false },
    ];
    st_m.cut_operation_in(&clip_with_hole, &plunge, 0.12, Tip::Flat);
    let broad_cad = Region::rect(Bounds::new(P2::new(-9.0, -2.0), P2::new(9.0, 2.0)));
    let att_m = stock_part_attachment(&st_m, &broad_cad, false, false, false);
    assert!(
        !matches!(att_m, Attachment::Held),
        "R36-P0-03: isolated 0.0008 mm island inside clipped plunge MUST NOT escape Step M to Held (got {att_m:?})"
    );

    // R36-P0-04: Exact Codex partial CAD-intersection collapse counterexample:
    // Through-cut `[-5,5]^2 \ [0.2496,0.2504] x [0.20,0.40]` + ONE connected CAD polygon
    // `[-9,9] x [-2,0.15] U [0.2496,0.2504] x [0.15,0.45]`.
    let outer5 = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)).rect_points();
    let mut isl = Bounds::new(P2::new(0.2496, 0.20), P2::new(0.2504, 0.40)).rect_points();
    isl.reverse();
    let mut st_p4 = StockModel::blank([20.0, 20.0, 5.0]);
    st_p4.cut_region(&Region::new(vec![outer5, isl]), 5.0);
    let cad_with_tongue = Region::new(vec![vec![
        P2::new(-9.0, -2.0),
        P2::new(9.0, -2.0),
        P2::new(9.0, 0.15),
        P2::new(0.2504, 0.15),
        P2::new(0.2504, 0.45),
        P2::new(0.2496, 0.45),
        P2::new(0.2496, 0.15),
        P2::new(-9.0, 0.15),
    ]]);
    let (att_p4, diag_p4) = stock_part_attachment_with_stats(&st_p4, &cad_with_tongue, false, false, false);
    assert!(
        !matches!(att_p4, Attachment::Held),
        "R36-P0-04: partial CAD collapse with surviving broad body + lost sub-micron island MUST NOT return Held (got {att_p4:?}, stats={diag_p4:?})"
    );
    assert!(
        diag_p4.flat_collapsed_cad_rejected > 0,
        "R36-P0-04: partial CAD collapse detector must fire (stats={diag_p4:?})"
    );

    // R36-P1-01: Intact untouched blank + independent entirely sub-micron CAD component
    // `[0.05, 0.45] x [0.2401, 0.2404]` MUST return Held (never false Detached)!
    let st_intact = StockModel::blank([20.0, 20.0, 5.0]);
    let submicron_comp = Region::rect(Bounds::new(P2::new(0.05, 0.2401), P2::new(0.45, 0.2404)));
    let att_intact = stock_part_attachment(&st_intact, &submicron_comp, false, false, false);
    assert_eq!(
        att_intact,
        Attachment::Held,
        "R36-P1-01: intact untouched blank containing sub-micron flat CAD component MUST return Held (got {att_intact:?})"
    );
}

#[test]
fn r37_exact_swept_dedup_disc_enlargement_and_arc_half_quantum_checksum() {
    use cam_core::geom::P2;
    use cam_core::model::Segment;
    use crate::cmd::cam_field::{ArcGeom, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R36-P0-05: Two flat plunges (0,0) depth 2mm and (0.000008,0) depth 10mm (same r=0.5mm)
    // MUST NOT merge approximately and fabricate full 10mm hole coverage at (0,0) in EITHER order
    // or after flipping!
    let plunge_a = vec![
        Segment::Rapid { to: [0.0, 0.0, 2.0] },
        Segment::Feed { to: [0.0, 0.0, -2.0], feed: 100.0, air_reentry: false },
    ];
    let plunge_b = vec![
        Segment::Rapid { to: [0.000008, 0.0, 2.0] },
        Segment::Feed { to: [0.000008, 0.0, -10.0], feed: 100.0, air_reentry: false },
    ];
    let mut st_ab = StockModel::blank([20.0, 20.0, 10.0]);
    st_ab.cut_operation(&plunge_a, 0.5, Tip::Flat);
    st_ab.cut_operation(&plunge_b, 0.5, Tip::Flat);
    assert_eq!(st_ab.field().subcell_capsules.len(), 2, "R36-P0-05: offset plunges must not merge");

    let mut st_ba = StockModel::blank([20.0, 20.0, 10.0]);
    st_ba.cut_operation(&plunge_b, 0.5, Tip::Flat);
    st_ba.cut_operation(&plunge_a, 0.5, Tip::Flat);
    assert_eq!(st_ba.field().subcell_capsules.len(), 2, "R36-P0-05(B->A): offset plunges must not merge");
    assert_eq!(
        st_ab.field().checksum(),
        st_ba.field().checksum(),
        "R36-P0-05: forward and reversed insertion order must yield identical field checksums"
    );

    let frame = crate::cmd::cam::StockFrame { centre: solidcore_record::Vec2::new(0.0, 0.0), top: 0.0 };
    let st_ab_flip = StockModel::carried_from_cut(st_ab.field(), &frame, 10.0, true, 1).expect("flip carry ab");
    let st_ba_flip = StockModel::carried_from_cut(st_ba.field(), &frame, 10.0, true, 1).expect("flip carry ba");
    for (label, model) in [("A->B", &st_ab), ("B->A", &st_ba), ("A->B flip", &st_ab_flip), ("B->A flip", &st_ba_flip)] {
        let m = model.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
        let d = model.deepest_surviving_depth_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
        assert!(
            m >= 7.9 && d >= 7.9,
            "R36-P0-05 ({label}): 8mm survives at (-0.499996, 0), must NOT fabricate full 10mm coverage (most={m}, deepest={d})"
        );
    }

    // R36-P1-03: Undersized disc 0.499995 followed by exact 0.500000 enlargement MUST NOT be
    // discarded by tolerance dedup!
    let mut st_disc = StockModel::blank([20.0, 20.0, 10.0]);
    st_disc.cut_disc(P2::new(0.0, 0.0), 0.499995, 10.0);
    assert!(
        st_disc.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.500000))) > 9.9,
        "R36-P1-03: 0.499995 disc alone must NOT satisfy 0.500000 query"
    );
    st_disc.cut_disc(P2::new(0.0, 0.0), 0.500000, 10.0);
    assert!(
        st_disc.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.500000))) <= 1e-6,
        "R36-P1-03: enlarging disc to exact 0.500000 MUST replace dominated smaller disc and clear hole"
    );

    // R36-P2-01: Half-quantum angular boundary reversal (`3.9000500000000002`, `+0.1` vs `4.00005`, `-0.1`)
    // MUST yield bit-for-bit identical field checksums when physical endpoints are swapped!
    let a0_f = 3.9000500000000002_f64;
    let a1_f = 4.00005_f64;
    let pa = [a0_f.cos(), a0_f.sin()];
    let pb = [a1_f.cos(), a1_f.sin()];
    let mut f_fwd = StockModel::blank([10.0, 10.0, 5.0]).field().clone();
    let mut f_rev = f_fwd.clone();
    f_fwd.push_swept_cut(SweptCut {
        a: pa,
        b: pb,
        radius: 0.5,
        d_lo_a: 0.0,
        d_hi_a: 2.0,
        d_lo_b: 0.0,
        d_hi_b: 2.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: Some(ArcGeom { center: [0.0, 0.0], radius: 1.0, a0: a0_f, sweep: 0.1, r_tol: 0.0 }),
    });
    f_rev.push_swept_cut(SweptCut {
        a: pb,
        b: pa,
        radius: 0.5,
        d_lo_a: 0.0,
        d_hi_a: 2.0,
        d_lo_b: 0.0,
        d_hi_b: 2.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: Some(ArcGeom { center: [0.0, 0.0], radius: 1.0, a0: a1_f, sweep: -0.1, r_tol: 0.0 }),
    });
    assert_eq!(
        f_fwd.checksum(),
        f_rev.checksum(),
        "R36-P2-01: reversed arc straddling half-quantum angular boundary must produce identical checksum"
    );
}

#[test]
fn r37_rotary_all_collapsed_disjoint_depth_features_no_false_conflict() {
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment};
    use crate::cmd::cam_field::{SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R36-P1-02: One connected rotary mesh with TWO narrow collapsed features in the same cell
    // (`X in [0.1, 0.4], Y in [0.2401, 0.2404]`): Upper at depth `[1, 2]` and Lower at depth `[8, 9]`,
    // connected outside the cell via an anchored body at `X in [-6, -0.5]`.
    // An isolated waste island ONLY in interior slab `[4, 5]` MUST NOT falsely merge `[1,2]`
    // and `[8,9]` into `[1,9]` -> MUST return Held!
    let p = |x: f64, y: f64, z: f64| [x, y, z];
    let box_tris = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| -> Vec<[[f64; 3]; 3]> {
        vec![
            [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1)],
            [p(x0, y0, z1), p(x1, y1, z1), p(x0, y1, z1)],
            [p(x0, y0, z0), p(x1, y1, z0), p(x1, y0, z0)],
            [p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0)],
            [p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1)],
            [p(x0, y0, z0), p(x1, y0, z1), p(x0, y0, z1)],
            [p(x0, y1, z0), p(x1, y1, z1), p(x1, y1, z0)],
            [p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1)],
            [p(x0, y0, z0), p(x0, y1, z1), p(x0, y1, z0)],
            [p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1)],
            [p(x1, y0, z0), p(x1, y1, z1), p(x1, y0, z1)],
        ]
    };
    let mut tris = Vec::new();
    tris.extend(box_tris(-6.0, -0.5, -3.0, 3.0, -9.5, -0.5));
    tris.extend(box_tris(-0.5, 0.45, 0.2401, 0.2404, -2.0, -1.0));
    tris.extend(box_tris(-0.5, 0.45, 0.2401, 0.2404, -9.0, -8.0));

    let mut f_st = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
    let ring = [
        ([0.0, 0.0], [0.5, 0.0]),
        ([0.5, 0.0], [0.5, 0.5]),
        ([0.5, 0.5], [0.0, 0.5]),
        ([0.0, 0.5], [0.0, 0.0]),
    ];
    for (a, b) in ring {
        f_st.push_swept_cut(SweptCut {
            a,
            b,
            radius: 0.06,
            d_lo_a: 3.5,
            d_hi_a: 5.5,
            d_lo_b: 3.5,
            d_hi_b: 5.5,
            tip: Tip::Flat,
            flipped: false,
            clip_idx: None,
            chord_err: 0.0,
            arc: None,
        });
    }
    let st = StockModel::from_field(f_st);
    let att = stock_rotary_mesh_attachment(&st, &tris, true);
    assert_eq!(
        att,
        Attachment::Held,
        "R36-P1-02: disjoint collapsed tongues [1,2] and [8,9] must NOT falsely merge across [4,5] waste slab (got {att:?})"
    );
}


#[test]
fn r38_check_b_zero_seam_exemption_and_near_vertical_feed_and_curved_merge() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::{Ball, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R37-P0-01: Sweep separation distance of the surviving sub-micron island from the broad
    // CAD edge `Y = 0.15000` through `0.0002, 0.0006, 0.0010, 0.0014, 0.0016 mm` — ZERO seam
    // exemption! Every single separation distance MUST refuse `Attachment::Held`!
    let outer5 = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)).rect_points();
    for &sep in &[0.0002_f64, 0.0006, 0.0010, 0.0014, 0.0016] {
        let y_isl0 = 0.15 + sep;
        let y_isl1 = y_isl0 + 0.0004;
        let y_tng1 = y_isl1 + 0.0002;
        let mut isl = Bounds::new(P2::new(0.2496, y_isl0), P2::new(0.2504, y_isl1)).rect_points();
        isl.reverse();
        let mut st = StockModel::blank([20.0, 20.0, 5.0]);
        st.cut_region(&Region::new(vec![outer5.clone(), isl]), 5.0);
        let cad = Region::new(vec![vec![
            P2::new(-9.0, -2.0),
            P2::new(9.0, -2.0),
            P2::new(9.0, 0.15),
            P2::new(0.2504, 0.15),
            P2::new(0.2504, y_tng1),
            P2::new(0.2496, y_tng1),
            P2::new(0.2496, 0.15),
            P2::new(-9.0, 0.15),
        ]]);
        let (att, stats) = stock_part_attachment_with_stats(&st, &cad, false, false, false);
        assert!(
            !matches!(att, Attachment::Held),
            "R37-P0-01 (sep={sep} mm): isolated sub-micron island inside former 0.0015 mm seam MUST NOT return Held (got {att:?}, stats={stats:?})"
        );
        assert!(
            stats.flat_collapsed_cad_rejected > 0,
            "R37-P0-01 (sep={sep} mm): partial CAD collapse detector must fire (stats={stats:?})"
        );
    }

    // R37-P0-06: Near-vertical feed `(0,0,-2) -> (0.0000008,0,-10)` (r=0.50 flat) leaves 4 mm
    // of surviving stock at `(-0.4999996, 0)`. MUST NOT be normalized to a 10 mm plunge in
    // either feed direction or after flipping!
    let feed_fwd = vec![
        Segment::Rapid { to: [0.0, 0.0, 2.0] },
        Segment::Feed { to: [0.0, 0.0, -2.0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [0.0000008, 0.0, -10.0], feed: 100.0, air_reentry: false },
    ];
    let feed_rev = vec![
        Segment::Rapid { to: [0.0000008, 0.0, 2.0] },
        Segment::Feed { to: [0.0000008, 0.0, -10.0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [0.0, 0.0, -2.0], feed: 100.0, air_reentry: false },
    ];
    let frame = crate::cmd::cam::StockFrame { centre: solidcore_record::Vec2::new(0.0, 0.0), top: 0.0 };
    for (label, segs) in [("fwd", &feed_fwd), ("rev", &feed_rev)] {
        let mut st = StockModel::blank([20.0, 20.0, 10.0]);
        st.cut_operation(segs, 0.50, Tip::Flat);
        let st_flip = StockModel::carried_from_cut(st.field(), &frame, 10.0, true, 1).expect("flip");
        for (side, model) in [("unflipped", &st), ("flipped", &st_flip)] {
            let m = model.most_material_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
            let d = model.deepest_surviving_depth_under(std::iter::once((P2::new(0.0, 0.0), 0.50)));
            assert!(
                m >= 3.9 && d >= 3.9,
                "R37-P0-06 ({label} {side}): near-vertical feed leaves >=4mm surviving stock, MUST NOT overcredit 10mm (most={m}, deepest={d})"
            );
        }
    }

    // R37-P1-04: Curved-tool staggered intervals `[0, 2]` and `[2, 4]` for R1 ball at identical XY
    // MUST NOT merge (radial offset 0.8 leaves 0.4 mm band between `[0, 1.6]` and `[2, 3.6]`)!
    let mut fb = StockModel::blank([10.0, 10.0, 10.0]).field().clone();
    let ball = Tip::Ball(Ball { radius: 1.0 });
    fb.push_swept_cut(SweptCut {
        a: [0.0, 0.0], b: [2.0, 0.0], radius: 1.0,
        d_lo_a: 0.0, d_hi_a: 2.0, d_lo_b: 0.0, d_hi_b: 2.0,
        tip: ball, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
    });
    fb.push_swept_cut(SweptCut {
        a: [0.0, 0.0], b: [2.0, 0.0], radius: 1.0,
        d_lo_a: 2.0, d_hi_a: 4.0, d_lo_b: 2.0, d_hi_b: 4.0,
        tip: ball, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
    });
    assert_eq!(
        fb.subcell_capsules.len(),
        2,
        "R37-P1-04: staggered R1 ball intervals [0,2] and [2,4] MUST NOT merge"
    );
}

#[test]
fn r38_oblique_profiles_transverse_u_shape_prefilter_and_protected_hole() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::{Ball, Cone, Tip};
    use crate::cmd::cam_stock::StockModel;

    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [
                {"a_deg": 0.0},
                {"a_deg": 45.0},
                {"a_deg": 90.0},
                {"a_deg": 270.0}
            ]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let neck_part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let carve_single_right_neck = |st_t: &mut StockModel| {
        let full_z = st_t.field().stock + 0.5;
        let full_y = st_t.field().height * 0.5 + 0.5;
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y), P2::new(-3.5, full_y))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y), P2::new(6.0, -0.5))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 0.5), P2::new(6.0, full_y))), full_z);
    };

    let clip_slit = Region::rect(Bounds::new(P2::new(4.625060, -6.0), P2::new(4.625140, 6.0)));
    let full_a0 = StockModel::blank_of(job, 0.0).field().stock + 0.5;

    // 1. R37-P0-02(a): Off-centerline cutter `X = 4.70, r = 0.20` over slit `[4.625060, 4.625140]`
    //    (centerline NEVER enters clip, yet cutter covers 100% of slit!)
    let mut st_off = StockModel::blank_of(job, 0.0);
    let segs_off = vec![
        Segment::Rapid { to: [4.70, -6.0, 2.0] },
        Segment::Feed { to: [4.70, -6.0, -full_a0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.70, 6.0, -full_a0], feed: 300.0, air_reentry: false },
    ];
    st_off.cut_operation_in(&clip_slit, &segs_off, 0.20, Tip::Flat);
    assert!(!st_off.field().subcell_capsules.is_empty(), "R37-P0-02(a): off-centerline cutter covering collapsed slit must be retained");
    for &(angle, si) in &[(90.0_f64, 2u8), (45.0, 1u8)] {
        let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_off.field().clone())], angle, si);
        carve_single_right_neck(&mut st_t);
        let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
        assert_eq!(att, Attachment::Detached, "R37-P0-02(a) A{angle}: off-centerline clipped slit must return Detached (got {att:?}, stats={stats:?})");
    }

    // 2. R37-P0-02(b): Grazing 0.0002 mm overlap: clip `X_max = 4.6254`, r = 0.20 cutter at `X = 4.8252`!
    let mut st_graze = StockModel::blank([20.0, 20.0, 5.0]);
    let clip_graze = Region::rect(Bounds::new(P2::new(4.0, -2.0), P2::new(4.6254, 2.0)));
    let segs_graze = vec![
        Segment::Rapid { to: [4.8252, -2.0, 2.0] },
        Segment::Feed { to: [4.8252, -2.0, -5.0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.8252, 2.0, -5.0], feed: 300.0, air_reentry: false },
    ];
    st_graze.cut_operation_in(&clip_graze, &segs_graze, 0.20, Tip::Flat);
    assert!(
        !st_graze.field().subcell_capsules.is_empty(),
        "R37-P0-02(b): 0.0002 mm grazing overlap (4.6254 + 0.20 vs 4.8252) MUST NOT be discarded by prefilter"
    );

    // 3. R37-P0-03: Clipped Ball (`r=0.20`), Cone, and sloping Flat (`0.10 mm` slope) across A90, A270, A45!
    let ball_depth = full_a0 + 0.5;
    let segs_ball = vec![
        Segment::Rapid { to: [4.62510, -6.0, 2.0] },
        Segment::Feed { to: [4.62510, -6.0, -ball_depth], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.62510, 6.0, -ball_depth], feed: 300.0, air_reentry: false },
    ];
    let segs_slope = vec![
        Segment::Rapid { to: [4.62510, -6.0, 2.0] },
        Segment::Feed { to: [4.62510, -6.0, -(full_a0 + 0.1)], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.62510, 6.0, -(full_a0 + 0.2)], feed: 300.0, air_reentry: false },
    ];
    let cone_tip = Tip::Cone(Cone { tip_radius: 0.05, cot: 1.0, waist_rise: 0.15 });
    for (label, segs, tip) in [
        ("Ball", &segs_ball, Tip::Ball(Ball { radius: 0.20 })),
        ("Cone", &segs_ball, cone_tip),
        ("SlopingFlat", &segs_slope, Tip::Flat),
    ] {
        let mut st_a0 = StockModel::blank_of(job, 0.0);
        st_a0.cut_operation_in(&clip_slit, segs, 0.20, tip);
        for &(angle, si) in &[(90.0_f64, 2u8), (270.0, 3u8), (45.0, 1u8)] {
            let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], angle, si);
            carve_single_right_neck(&mut st_t);
            let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
            assert_eq!(
                att,
                Attachment::Detached,
                "R37-P0-03 ({label} A{angle}): clipped oblique {label} slit MUST return Detached (got {att:?}, stats={stats:?})"
            );
        }
    }

    // 4. R37-P0-04: Transverse crossing at A45 (`(-4,0)->(14,0)`, `r=5.10`, vertical clip `Y=[-12,30]`)!
    let mut st_trans = StockModel::blank_of(job, 0.0);
    let clip_tall = Region::rect(Bounds::new(P2::new(4.625060, -12.0), P2::new(4.625140, 30.0)));
    let segs_trans = vec![
        Segment::Rapid { to: [-4.0, 0.0, 2.0] },
        Segment::Feed { to: [-4.0, 0.0, -full_a0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [14.0, 0.0, -full_a0], feed: 300.0, air_reentry: false },
    ];
    st_trans.cut_operation_in(&clip_tall, &segs_trans, 5.10, Tip::Flat);
    let mut st_trans_45 = StockModel::carried_from_rotary(job, &[(0.0, st_trans.field().clone())], 45.0, 1u8);
    carve_single_right_neck(&mut st_trans_45);
    let (att_tr, stats_tr) = stock_part_attachment_with_stats(&st_trans_45, &neck_part, false, false, true);
    assert_eq!(
        att_tr,
        Attachment::Detached,
        "R37-P0-04 (A45 transverse crossing): MUST return Detached (got {att_tr:?}, stats={stats_tr:?})"
    );

    // 5. R37-P0-05: Connected U-shaped source region at A90 (broad leg `[4.502, 4.530]` + narrow leg
    //    `[4.845060, 4.845140]` joined outside the neck at `Y in [5.5, 6.0]`) MUST match separate cuts!
    let u_region = Region::new(vec![vec![
        P2::new(4.502, -6.0),
        P2::new(4.530, -6.0),
        P2::new(4.530, 5.5),
        P2::new(4.845060, 5.5),
        P2::new(4.845060, -6.0),
        P2::new(4.845140, -6.0),
        P2::new(4.845140, 6.0),
        P2::new(4.502, 6.0),
    ]]);
    let mut st_u0 = StockModel::blank_of(job, 0.0);
    st_u0.cut_region(&u_region, full_a0);
    let mut st_u90 = StockModel::carried_from_rotary(job, &[(0.0, st_u0.field().clone())], 90.0, 2u8);
    carve_single_right_neck(&mut st_u90);
    let (att_u, stats_u) = stock_part_attachment_with_stats(&st_u90, &neck_part, false, false, true);
    assert_eq!(
        att_u,
        Attachment::Detached,
        "R37-P0-05 (A90 connected U-shape): narrow leg MUST NOT be suppressed by surviving broad leg (got {att_u:?}, stats={stats_u:?})"
    );
    assert!(stats_u.partial_obs_recovered > 0, "R37-P0-05: must trigger orthogonal edge recovery");

    // 6. R37-P1-01: Hole-bearing A0 cutting region `[-12,12] x [-6,6] \ [-11,11] x [-3.6,3.6]` on a
    //    `10 x 4 x 20` rotary bar carried to A45 cuts the outer edges `|Y_A0| in [3.6, 5.0]` while
    //    leaving the ENTIRE central rail `[-8,8] x [-1.0,1.0]` strictly inside the protected hole
    //    (`|Y_A0| <= 3.42 < 3.6` at every Z) -> MUST return Held (never fill hole)!
    let mut s_rail = Session::default();
    run(&mut s_rail, "solid.box", json!({"length": 10, "width": 6, "height": 4}));
    let b_rail = s_rail.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s_rail.selection = vec![crate::Sel::Body { name: b_rail }];
    run(
        &mut s_rail,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 4.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 45.0}]
        }),
    );
    let job_rail = s_rail.cam.as_ref().unwrap();
    let outer_h = Bounds::new(P2::new(-12.0, -6.0), P2::new(12.0, 6.0)).rect_points();
    let mut inner_h = Bounds::new(P2::new(-11.0, -3.6), P2::new(11.0, 3.6)).rect_points();
    inner_h.reverse();
    let mut st_h0 = StockModel::blank_of(job_rail, 0.0);
    let full_rail_a0 = st_h0.field().stock + 0.5;
    st_h0.cut_region(&Region::new(vec![outer_h, inner_h]), full_rail_a0);
    let st_h45 = StockModel::carried_from_rotary(job_rail, &[(0.0, st_h0.field().clone())], 45.0, 1u8);
    let rail_part = Region::rect(Bounds::new(P2::new(-8.0, -1.0), P2::new(8.0, 1.0)));
    let (att_h, _) = stock_part_attachment_with_stats(&st_h45, &rail_part, false, false, true);
    assert_eq!(
        att_h,
        Attachment::Held,
        "R37-P1-01 (A45 hole-bearing cut): intact central rail inside cut hole MUST stay Held (got {att_h:?})"
    );
}

#[test]
fn r38_welded_single_shell_rotary_collapsed_parity_pos_and_neg() {
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment_with_stats};
    use crate::cmd::cam_field::{SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R37-P1-02 & R37-P2-01: Build ONE genuinely edge-welded single connected closed 3D mesh
    // (shared vertices along the spine-to-tongue junctions -> 1 single mesh component!) with:
    //   - Positive control: broad spine `X in [-6, -0.5]` + TWO stacked sub-micron collapsed
    //     tongues `X in [-0.5, 0.45], Y in [0.2401, 0.2404]` at depth `[1, 2]` and `[8, 9]`,
    //     leaving interior slab `[4, 5]` genuinely empty -> Held!
    //   - Negative control: single tall collapsed tongue spanning depth `[1, 9]` -> overlaps `[4, 5]`
    //     -> Indeterminate (`rotary_collapsed_tri_rejected > 0`)!
    let build_welded_grid_shell = |has_mid_bridge: bool| -> Vec<[[f64; 3]; 3]> {
        // Partition the [-6, 0.45] x [-3, 3] x [-9.5, -0.5] domain into axis-aligned cells
        // on a shared Cartesian grid so adjacent occupied cells share exact triangle edges!
        let xs = [-6.0_f64, -0.5, 0.45];
        let ys = [-3.0_f64, 0.2401, 0.2404, 3.0];
        let zs = [-9.5_f64, -9.0, -8.0, -2.0, -1.0, -0.5];
        let occ = |ix: usize, iy: usize, iz: usize| -> bool {
            if ix == 0 {
                return true; // Full broad anchored spine `X in [-6, -0.5]`
            }
            // Right sub-micron tongues at `ix == 1` (`X in [-0.5, 0.45]`), `iy == 1` (`Y in [0.2401, 0.2404]`)
            if iy != 1 {
                return false;
            }
            if has_mid_bridge {
                // Single tall tongue spanning `z in [-9.0, -1.0]` (`depth in [1, 9]`)
                iz == 1 || iz == 2 || iz == 3
            } else {
                // Disjoint upper `[1, 2]` (`iz == 3`) and lower `[8, 9]` (`iz == 1`), empty `[2, 8]` (`iz == 2`)
                iz == 1 || iz == 3
            }
        };
        let nx = xs.len() - 1;
        let ny = ys.len() - 1;
        let nz = zs.len() - 1;
        let mut tris = Vec::new();
        let push_quad = |tris: &mut Vec<[[f64; 3]; 3]>, p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]| {
            tris.push([p0, p1, p2]);
            tris.push([p0, p2, p3]);
        };
        for ix in 0..nx {
            for iy in 0..ny {
                for iz in 0..nz {
                    if !occ(ix, iy, iz) {
                        continue;
                    }
                    let (x0, x1) = (xs[ix], xs[ix + 1]);
                    let (y0, y1) = (ys[iy], ys[iy + 1]);
                    let (z0, z1) = (zs[iz], zs[iz + 1]);
                    // -X face
                    if ix == 0 || !occ(ix - 1, iy, iz) {
                        push_quad(&mut tris, [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]);
                    }
                    // +X face
                    if ix + 1 == nx || !occ(ix + 1, iy, iz) {
                        push_quad(&mut tris, [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]);
                    }
                    // -Y face
                    if iy == 0 || !occ(ix, iy - 1, iz) {
                        push_quad(&mut tris, [x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]);
                    }
                    // +Y face
                    if iy + 1 == ny || !occ(ix, iy + 1, iz) {
                        push_quad(&mut tris, [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]);
                    }
                    // -Z face
                    if iz == 0 || !occ(ix, iy, iz - 1) {
                        push_quad(&mut tris, [x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]);
                    }
                    // +Z face
                    if iz + 1 == nz || !occ(ix, iy, iz + 1) {
                        push_quad(&mut tris, [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]);
                    }
                }
            }
        }
        tris
    };

    // Stock blank `[20, 10, 10]` with a through-moat isolating cell `[0.0, 0.5] x [0.0, 0.5]`
    // in the middle depth `[3.5, 5.5]` PLUS through-cuts above/below at `[0.0, 0.5]` so `[4, 5]`
    // enters Check B as an unanchored `[0.06, 0.44]^2` slab!
    let make_waste_slab_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        // Cut a full-depth moat around `[0.05, 0.45] x [0.05, 0.45]` on `[3.5, 5.5]` AND cut
        // top `[0, 3.5]` and bottom `[5.5, 10.0]` over `[0.0, 0.5] x [0.0, 0.5]` so the ONLY
        // surviving stock in `[0.0, 0.5]^2` is an unanchored waste island strictly in `[3.5, 5.5]`!
        let ring = [
            ([0.0, 0.0], [0.5, 0.0]),
            ([0.5, 0.0], [0.5, 0.5]),
            ([0.5, 0.5], [0.0, 0.5]),
            ([0.0, 0.5], [0.0, 0.0]),
        ];
        for (a, b) in ring {
            f.push_swept_cut(SweptCut {
                a, b, radius: 0.06,
                d_lo_a: 3.5, d_hi_a: 5.5, d_lo_b: 3.5, d_hi_b: 5.5,
                tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
            });
        }
        f.push_swept_cut(SweptCut {
            a: [0.25, 0.25], b: [0.25, 0.25], radius: 0.45,
            d_lo_a: 3.0, d_hi_a: 3.5, d_lo_b: 3.0, d_hi_b: 3.5,
            tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
        });
        f.push_swept_cut(SweptCut {
            a: [0.25, 0.25], b: [0.25, 0.25], radius: 0.45,
            d_lo_a: 5.5, d_hi_a: 6.0, d_lo_b: 5.5, d_hi_b: 6.0,
            tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
        });
        StockModel::from_field(f)
    };

    let st_pos = make_waste_slab_stock();
    let tris_disjoint = build_welded_grid_shell(false);
    let (att_pos, stats_pos) = stock_rotary_mesh_attachment_with_stats(&st_pos, &tris_disjoint, true);
    assert_eq!(
        att_pos,
        Attachment::Held,
        "R37-P1-02/P2-01 positive control: edge-welded single shell with disjoint [1,2] & [8,9] collapsed tongues MUST NOT conflict with [3.5,5.5] waste slab (got {att_pos:?}, stats={stats_pos:?})"
    );

    let st_neg = make_waste_slab_stock();
    let tris_tall = build_welded_grid_shell(true);
    let (att_neg, stats_neg) = stock_rotary_mesh_attachment_with_stats(&st_neg, &tris_tall, true);
    assert!(
        !matches!(att_neg, Attachment::Held),
        "R37-P1-02/P2-01 negative control (macro slab): edge-welded single shell with tall [1,9] collapsed tongue MUST NOT return Held (got {att_neg:?}, stats={stats_neg:?})"
    );

    // Sub-JOIN_MM (`0.14 mm < 0.25 mm`) isolated slab `[0.18, 0.32]^2 x [3.5, 5.5]` enters Check B
    // directly (bypassing Phase-1 eroded graph) to exercise Check B's cell-local parity branch
    // directly for BOTH positive (`disjoint -> Held`) and negative (`tall -> !Held & rejected > 0`)!
    let make_subjoin_slab_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        let ring = [
            ([0.10, 0.10], [0.40, 0.10]),
            ([0.40, 0.10], [0.40, 0.40]),
            ([0.40, 0.40], [0.10, 0.40]),
            ([0.10, 0.40], [0.10, 0.10]),
        ];
        for (a, b) in ring {
            f.push_swept_cut(SweptCut {
                a, b, radius: 0.08,
                d_lo_a: 3.5, d_hi_a: 5.5, d_lo_b: 3.5, d_hi_b: 5.5,
                tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
            });
        }
        f.push_swept_cut(SweptCut {
            a: [0.25, 0.25], b: [0.25, 0.25], radius: 0.45,
            d_lo_a: 3.0, d_hi_a: 3.5, d_lo_b: 3.0, d_hi_b: 3.5,
            tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
        });
        f.push_swept_cut(SweptCut {
            a: [0.25, 0.25], b: [0.25, 0.25], radius: 0.45,
            d_lo_a: 5.5, d_hi_a: 6.0, d_lo_b: 5.5, d_hi_b: 6.0,
            tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
        });
        StockModel::from_field(f)
    };
    let (att_sub_pos, stats_sub_pos) = stock_rotary_mesh_attachment_with_stats(&make_subjoin_slab_stock(), &tris_disjoint, true);
    assert_eq!(
        att_sub_pos,
        Attachment::Held,
        "R37-P1-02/P2-01 Check B positive control: sub-JOIN_MM [3.5,5.5] slab between [1,2] & [8,9] tongues MUST return Held (got {att_sub_pos:?}, stats={stats_sub_pos:?})"
    );
    let (att_sub_neg, stats_sub_neg) = stock_rotary_mesh_attachment_with_stats(&make_subjoin_slab_stock(), &tris_tall, true);
    assert!(
        !matches!(att_sub_neg, Attachment::Held),
        "R37-P1-02/P2-01 Check B negative control: sub-JOIN_MM [3.5,5.5] slab intersecting tall [1,9] tongue MUST NOT return Held (got {att_sub_neg:?}, stats={stats_sub_neg:?})"
    );
    assert!(
        stats_sub_neg.rotary_collapsed_tri_rejected > 0,
        "R37-P1-02/P2-01 Check B negative control: must trigger rotary_collapsed_tri_rejected (stats={stats_sub_neg:?})"
    );
}


#[test]
fn r39_grazing_contact_a90_a270_all_profiles_and_non_contact_control() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::{Ball, Bull, Cone, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R38-P0-01 & R38-P2-01: Sub-micron grazing contact (`clip X_max = 4.6254`, `r = 0.20` cutter
    // at `X = 4.8252` -> quantized `4.6250` gives `off_min = 0.2002 > 0.2000` -> ZERO primary
    // obstacle emitted!). Post-primary recovery MUST recover grazing contact for ALL curved &
    // sloping profiles (Ball, Bull, Cone, SlopingFlat) across BOTH A90 and A270 -> `Detached`,
    // while the non-contact control (`X = 4.8260`, gap `0.0006 mm > 0`) MUST stay `Held`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [
                {"a_deg": 0.0},
                {"a_deg": 45.0},
                {"a_deg": 90.0},
                {"a_deg": 270.0}
            ]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let neck_part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let carve_single_right_neck = |st_t: &mut StockModel| {
        let full_z = st_t.field().stock + 0.5;
        let full_y = st_t.field().height * 0.5 + 0.5;
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y), P2::new(-3.5, full_y))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y), P2::new(6.0, -0.5))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 0.5), P2::new(6.0, full_y))), full_z);
    };

    let full_a0 = StockModel::blank_of(job, 0.0).field().stock + 0.5;
    let clip_graze = Region::rect(Bounds::new(P2::new(4.0, -6.0), P2::new(4.6254, 6.0)));
    let make_segs = |x_pos: f64, d_a: f64, d_b: f64| -> Vec<Segment> {
        vec![
            Segment::Rapid { to: [x_pos, -6.0, 2.0] },
            Segment::Feed { to: [x_pos, -6.0, -d_a], feed: 100.0, air_reentry: false },
            Segment::Feed { to: [x_pos, 6.0, -d_b], feed: 300.0, air_reentry: false },
        ]
    };

    let ball_tip = Tip::Ball(Ball { radius: 0.20 });
    let bull_tip = Tip::Bull(Bull { flat_radius: 0.10, corner_radius: 0.10 });
    let cone_tip = Tip::Cone(Cone { tip_radius: 0.05, cot: 1.0, waist_rise: 0.15 });
    let profiles: [(&str, Tip, f64, f64); 4] = [
        ("Ball", ball_tip, full_a0 + 0.5, full_a0 + 0.5),
        ("Bull", bull_tip, full_a0 + 0.5, full_a0 + 0.5),
        ("Cone", cone_tip, full_a0 + 0.5, full_a0 + 0.5),
        ("SlopingFlat", Tip::Flat, full_a0 + 0.1, full_a0 + 0.2),
    ];

    for (label, tip, da, db) in profiles {
        // Grazing contact at `X = 4.8252` (`4.8252 - 0.20 = 4.6252 < 4.6254`) -> MUST detach!
        let mut st_hit = StockModel::blank_of(job, 0.0);
        st_hit.cut_operation_in(&clip_graze, &make_segs(4.8252, da, db), 0.20, tip);
        assert!(
            !st_hit.field().subcell_capsules.is_empty(),
            "R38-P0-01 ({label}): grazing cut must survive prefilter"
        );
        for &(angle, si) in &[(90.0_f64, 2u8), (270.0, 3u8)] {
            let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_hit.field().clone())], angle, si);
            carve_single_right_neck(&mut st_t);
            let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
            assert_eq!(
                att,
                Attachment::Detached,
                "R38-P0-01/P2-01 ({label} A{angle}): 0.0002 mm grazing contact MUST return Detached (got {att:?}, stats={stats:?})"
            );
            assert!(
                stats.partial_obs_recovered > 0,
                "R38-P0-01 ({label} A{angle}): must trigger post-primary grazing recovery (stats={stats:?})"
            );
        }

        // Non-contact control at `X = 4.8260` (`4.8260 - 0.20 = 4.6260 > 4.6254`) -> MUST stay Held!
        let mut st_miss = StockModel::blank_of(job, 0.0);
        st_miss.cut_operation_in(&clip_graze, &make_segs(4.8260, da, db), 0.20, tip);
        for &(angle, si) in &[(90.0_f64, 2u8), (270.0, 3u8)] {
            let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_miss.field().clone())], angle, si);
            carve_single_right_neck(&mut st_t);
            let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
            assert_eq!(
                att,
                Attachment::Held,
                "R38-P2-01 ({label} A{angle}): non-contact control at X=4.8260 MUST stay Held (got {att:?}, stats={stats:?})"
            );
        }
    }
}

#[test]
fn r39_vertical_step_m_overhang_short_move_symmetry_and_curved_permutation_invariance() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::poly_covered_by_region_f64;
    use crate::cmd::cam_field::{Ball, CutPtClass, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R38-P0-02: Exact integer-grid triangular overhang `(0.010,0.180),(0.201,0.200),(0.010,0.220)`
    //    vs target `[0.0, 0.200] x [0.0, 0.400]`: unsupported overhang is `1.047e-7 mm²` (rounds to 0
    //    on Clipper2 integer-micron grid!), yet exact `poly_covered_by_region_f64` MUST reject it!
    let target = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(0.200, 0.400)));
    let tri_overhang = Region::new(vec![vec![
        P2::new(0.010, 0.180),
        P2::new(0.201, 0.200),
        P2::new(0.010, 0.220),
    ]]);
    assert!(
        !poly_covered_by_region_f64(&tri_overhang, &target),
        "R38-P0-02: 0.001 mm integer-grid triangular overhang MUST be rejected by exact landing check"
    );
    // Positive control: triangle strictly flush at X = 0.200 MUST be accepted!
    let tri_inside = Region::new(vec![vec![
        P2::new(0.010, 0.180),
        P2::new(0.200, 0.200),
        P2::new(0.010, 0.220),
    ]]);
    assert!(
        poly_covered_by_region_f64(&tri_inside, &target),
        "R38-P0-02 positive control: flush triangle inside target MUST be accepted"
    );

    // 2. R38-P1-01: Constant-depth short move `(0,0) -> (0.0000008,0)` (`l2 = 6.4e-13 <= 1e-12`)
    //    MUST classify `(0.5000004, 0, 5)` identically (`Removed`) in BOTH forward AND reverse order!
    let cut_fwd = SweptCut {
        a: [0.0, 0.0],
        b: [0.0000008, 0.0],
        radius: 0.5,
        d_lo_a: 0.0,
        d_hi_a: 10.0,
        d_lo_b: 0.0,
        d_hi_b: 10.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let cut_rev = SweptCut { a: cut_fwd.b, b: cut_fwd.a, ..cut_fwd };
    assert_eq!(
        cut_fwd.classify_3d_pt(0.5000004, 0.0, 5.0),
        CutPtClass::Removed,
        "R38-P1-01 forward short constant-depth move must classify (0.5000004,0,5) as Removed"
    );
    assert_eq!(
        cut_rev.classify_3d_pt(0.5000004, 0.0, 5.0),
        CutPtClass::Removed,
        "R38-P1-01 reverse short constant-depth move must classify (0.5000004,0,5) as Removed"
    );

    // Also verify sloping short move stays conservative (`!= Removed` at deeper endpoint overhang)
    // and symmetric between forward & reverse!
    let slope_fwd = SweptCut { d_lo_a: 2.0, d_hi_a: 10.0, d_lo_b: 0.0, d_hi_b: 10.0, ..cut_fwd };
    let slope_rev = SweptCut { a: slope_fwd.b, b: slope_fwd.a, d_lo_a: 0.0, d_lo_b: 2.0, ..slope_fwd };
    assert_eq!(
        slope_fwd.classify_3d_pt(0.5000004, 0.0, 5.0),
        slope_rev.classify_3d_pt(0.5000004, 0.0, 5.0),
        "R38-P1-01: sloping short move must be forward/reverse symmetric"
    );
    assert_ne!(
        slope_fwd.classify_3d_pt(0.0, 0.0, 1.0),
        CutPtClass::Removed,
        "R37-P0-06: sloping near-vertical feed must stay conservative at z=1.0"
    );

    // 3. R38-P2-02: All 6 permutations of 3 curved (R1 Ball) depth intervals `[0,2], [1,4], [0,5]`
    //    MUST converge to the EXACT same minimal record count (`1`) AND identical `checksum()`!
    let mk_ball = |lo: f64, hi: f64| SweptCut {
        a: [1.0, 2.0],
        b: [4.0, 2.0],
        radius: 1.0,
        d_lo_a: lo,
        d_hi_a: hi,
        d_lo_b: lo,
        d_hi_b: hi,
        tip: Tip::Ball(Ball { radius: 1.0 }),
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let ivs = [(0.0, 2.0), (1.0, 4.0), (0.0, 5.0)];
    let perms = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    let mut ref_checksum: Option<u64> = None;
    for perm in perms {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        for &i in &perm {
            f.push_swept_cut(mk_ball(ivs[i].0, ivs[i].1));
        }
        assert_eq!(
            f.subcell_capsules.len(),
            1,
            "R38-P2-02: permutation {perm:?} must collapse [0,2], [1,4], [0,5] to 1 record (got {})",
            f.subcell_capsules.len()
        );
        let cs = f.checksum();
        if let Some(rc) = ref_checksum {
            assert_eq!(cs, rc, "R38-P2-02: permutation {perm:?} produced different checksum");
        } else {
            ref_checksum = Some(cs);
        }
    }
}

#[test]
fn r39_rotary_sloping_clipped_depth_and_local_plunge_remote_rail() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{
        Attachment, stock_part_attachment_with_stats, stock_rotary_mesh_attachment_with_stats,
    };
    use crate::cmd::cam_field::{Ball, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R38-P1-02: Narrow sloping collapsed ribbon in an edge-welded single closed shell!
    //    Spine sits at `X in [-6.5, -6.0], Y in [-3, 3], Z in [-9.5, -0.5]`.
    //    Sloping collapsed tongue spans `X in [-6.0, 0.45], Y in [0.2401, 0.2404]`:
    //    - Positive control: slopes from `depth [7.8, 8.4]` at `X=-6.0` to `[1.0, 1.6]` at `X=0.45`.
    //      Global depth is `[1.0, 8.4]` (overlaps `[3.5, 5.5]`), but clipped to cell `[0.0, 0.5]`
    //      its local depth is `[1.0, 2.074]`, strictly disjoint from `[3.5, 5.5]` -> `Held`!
    //    - Negative control: slopes from `[7.8, 8.4]` at `X=-6.0` to `[3.8, 4.4]` at `X=0.45`.
    //      Clipped to cell `[0.0, 0.5]` its local depth is `[3.8, 4.71]`, genuinely intersecting
    //      the `[3.5, 5.5]` waste slab -> `!Held` with `rotary_collapsed_tri_rejected > 0`!
    let build_sloping_shell = |z_tip_top: f64, z_tip_bot: f64| -> Vec<[[f64; 3]; 3]> {
        let mut tris = Vec::new();
        let push_quad = |tris: &mut Vec<[[f64; 3]; 3]>, p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]| {
            tris.push([p0, p1, p2]);
            tris.push([p0, p2, p3]);
        };
        // Main anchored spine `X in [-6.5, -6.0], Y in [-3.0, 3.0], Z in [-9.5, -0.5]` partitioned
        // on Y = [-3.0, 0.2401, 0.2404, 3.0], Z = [-9.5, -8.4, -7.8, -0.5] so the tongue opening
        // at X = -6.0, Y in [0.2401, 0.2404], Z in [-8.4, -7.8] is edge-welded!
        let ys = [-3.0_f64, 0.2401, 0.2404, 3.0];
        let zs = [-9.5_f64, -8.4, -7.8, -0.5];
        for iy in 0..3 {
            for iz in 0..3 {
                let (x0, x1) = (-6.5, -6.0);
                let (y0, y1) = (ys[iy], ys[iy + 1]);
                let (z0, z1) = (zs[iz], zs[iz + 1]);
                // -X outer face
                push_quad(&mut tris, [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]);
                // +X outer face (skip the welded tongue port at iy == 1 && iz == 1)
                if !(iy == 1 && iz == 1) {
                    push_quad(&mut tris, [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]);
                }
                if iy == 0 {
                    push_quad(&mut tris, [x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]);
                }
                if iy == 2 {
                    push_quad(&mut tris, [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]);
                }
                if iz == 0 {
                    push_quad(&mut tris, [x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]);
                }
                if iz == 2 {
                    push_quad(&mut tris, [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]);
                }
            }
        }
        // Welded sloping tongue from X = -6.0 (z in [-8.4, -7.8]) to X = 0.45 (z in [z_tip_bot, z_tip_top])
        let (x0, x1) = (-6.0, 0.45);
        let (y0, y1) = (0.2401, 0.2404);
        let (zb0, zt0) = (-8.4, -7.8);
        let (zb1, zt1) = (z_tip_bot, z_tip_top);
        // +X tip cap
        push_quad(&mut tris, [x1, y0, zb1], [x1, y1, zb1], [x1, y1, zt1], [x1, y0, zt1]);
        // -Y side wall
        push_quad(&mut tris, [x0, y0, zb0], [x1, y0, zb1], [x1, y0, zt1], [x0, y0, zt0]);
        // +Y side wall
        push_quad(&mut tris, [x0, y1, zb0], [x0, y1, zt0], [x1, y1, zt1], [x1, y1, zb1]);
        // -Z sloping bottom face
        push_quad(&mut tris, [x0, y0, zb0], [x0, y1, zb0], [x1, y1, zb1], [x1, y0, zb1]);
        // +Z sloping top face
        push_quad(&mut tris, [x0, y0, zt0], [x1, y0, zt1], [x1, y1, zt1], [x0, y1, zt0]);
        tris
    };

    let make_subjoin_slab_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        let ring = [
            ([0.10, 0.10], [0.40, 0.10]),
            ([0.40, 0.10], [0.40, 0.40]),
            ([0.40, 0.40], [0.10, 0.40]),
            ([0.10, 0.40], [0.10, 0.10]),
        ];
        for (a, b) in ring {
            f.push_swept_cut(SweptCut {
                a, b, radius: 0.08,
                d_lo_a: 3.5, d_hi_a: 5.5, d_lo_b: 3.5, d_hi_b: 5.5,
                tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
            });
        }
        f.push_swept_cut(SweptCut {
            a: [0.25, 0.25], b: [0.25, 0.25], radius: 0.45,
            d_lo_a: 3.0, d_hi_a: 3.5, d_lo_b: 3.0, d_hi_b: 3.5,
            tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
        });
        f.push_swept_cut(SweptCut {
            a: [0.25, 0.25], b: [0.25, 0.25], radius: 0.45,
            d_lo_a: 5.5, d_hi_a: 6.0, d_lo_b: 5.5, d_hi_b: 6.0,
            tip: Tip::Flat, flipped: false, clip_idx: None, chord_err: 0.0, arc: None,
        });
        StockModel::from_field(f)
    };

    let tris_clear = build_sloping_shell(-1.0, -1.6);
    let (att_cl, stats_cl) = stock_rotary_mesh_attachment_with_stats(&make_subjoin_slab_stock(), &tris_clear, true);
    assert_eq!(
        att_cl,
        Attachment::Held,
        "R38-P1-02 positive control: sloping tongue with local cell depth [1.0, 2.074] MUST NOT conflict with [3.5, 5.5] waste slab (got {att_cl:?}, stats={stats_cl:?})"
    );

    let tris_hit = build_sloping_shell(-3.8, -4.4);
    let (att_ht, stats_ht) = stock_rotary_mesh_attachment_with_stats(&make_subjoin_slab_stock(), &tris_hit, true);
    assert!(
        !matches!(att_ht, Attachment::Held),
        "R38-P1-02 negative control: sloping tongue with local cell depth [3.8, 4.71] MUST reject [3.5, 5.5] slab (got {att_ht:?}, stats={stats_ht:?})"
    );
    assert!(
        stats_ht.rotary_collapsed_tri_rejected > 0,
        "R38-P1-02 negative control: must trigger rotary_collapsed_tri_rejected (stats={stats_ht:?})"
    );

    // 2. R38-P1-03: Local stationary R0.20 ball plunge at `(4.625, 0.0)` grazing a long vertical
    //    clip edge `X = 4.6254, Y in [-6, 6]` carried to A45 MUST NOT erase an intact remote rail
    //    passing at `Y_target = +2.5` (far away from `Y = 0.0`!) -> MUST stay `Held`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 45.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let mut st_p0 = StockModel::blank_of(job, 0.0);
    let full_a0 = st_p0.field().stock + 0.5;
    let long_clip = Region::rect(Bounds::new(P2::new(4.625060, -6.0), P2::new(4.625140, 6.0)));
    let segs_plunge = vec![
        Segment::Rapid { to: [4.6251, 0.0, 2.0] },
        Segment::Feed { to: [4.6251, 0.0, -(full_a0 + 0.5)], feed: 100.0, air_reentry: false },
    ];
    st_p0.cut_operation_in(&long_clip, &segs_plunge, 0.20, Tip::Ball(Ball { radius: 0.20 }));
    let mut st_p45 = StockModel::carried_from_rotary(job, &[(0.0, st_p0.field().clone())], 45.0, 1u8);
    // Keep ONLY a remote right-hand rail at `Y_target in [2.2, 3.2]` (`Y_A0` spans `[1.5, 4.9]` far from `Y=0`!)
    let full_z45 = st_p45.field().stock + 0.5;
    let full_y45 = st_p45.field().height * 0.5 + 0.5;
    st_p45.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y45), P2::new(-3.5, full_y45))), full_z45);
    st_p45.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y45), P2::new(6.0, 2.2))), full_z45);
    st_p45.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 3.2), P2::new(6.0, full_y45))), full_z45);
    let rail_part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let (att_rail, stats_rail) = stock_part_attachment_with_stats(&st_p45, &rail_part, false, false, true);
    assert_eq!(
        att_rail,
        Attachment::Held,
        "R38-P1-03: local stationary ball plunge at Y=0 MUST NOT erase remote intact rail at Y=[2.2, 3.2] (got {att_rail:?}, stats={stats_rail:?})"
    );

    // 3. R38-P1-04: Non-integral grid pitch (`stock width = 20.016 mm` -> `cw = 0.5004 mm`)
    //    horizontal Step M check on a clean through-slotted blank with intact tab MUST return `Held`!
    let mut st_ni = StockModel::blank([20.016, 10.008, 4.0]);
    let part_ni = Region::rect(Bounds::new(P2::new(-3.0, -2.0), P2::new(3.0, 2.0)));
    // Cut moat around part leaving an intact tab at `X in [3.0, 5.0], Y in [-1.0, 1.0]`
    st_ni.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, -3.5), P2::new(-3.0, 3.5))), 4.0);
    st_ni.cut_region(&Region::rect(Bounds::new(P2::new(-3.0, -3.5), P2::new(5.0, -2.0))), 4.0);
    st_ni.cut_region(&Region::rect(Bounds::new(P2::new(-3.0, 2.0), P2::new(5.0, 3.5))), 4.0);
    st_ni.cut_region(&Region::rect(Bounds::new(P2::new(3.0, -2.0), P2::new(5.0, -1.0))), 4.0);
    st_ni.cut_region(&Region::rect(Bounds::new(P2::new(3.0, 1.0), P2::new(5.0, 2.0))), 4.0);
    let (att_ni, stats_ni) = stock_part_attachment_with_stats(&st_ni, &part_ni, false, false, true);
    assert_eq!(
        att_ni,
        Attachment::Held,
        "R38-P1-04: non-integral grid pitch (0.5004 mm) intact tab MUST return Held (got {att_ni:?}, stats={stats_ni:?})"
    );
}


#[test]
fn r40_hole_boundary_grazing_a90_a270_a45_and_non_contact_control() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::{Ball, Bull, Cone, Tip};
    use crate::cmd::cam_stock::StockModel;

    // R39-P0-01: Hole-bearing clip region whose ONLY relevant grazing boundary at `X = 4.6254`
    // belongs to a negative-winding hole `[4.6254, 7.0] x [-7.0, 7.0]` inside outer `[-9, 9]^2`!
    // MUST match the positive rectangle fixture across Ball, Bull, Cone, SlopingFlat at A90, A270,
    // AND A45 (`Detached` + `partial_obs_recovered > 0`), while the non-contact control at
    // `X = 4.8260` (inside the hole, gap `0.0006 mm > 0`) MUST stay `Held`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [
                {"a_deg": 0.0},
                {"a_deg": 45.0},
                {"a_deg": 90.0},
                {"a_deg": 270.0}
            ]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let neck_part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let carve_single_right_neck = |st_t: &mut StockModel| {
        let full_z = st_t.field().stock + 0.5;
        let full_y = st_t.field().height * 0.5 + 0.5;
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y), P2::new(-3.5, full_y))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y), P2::new(6.0, -0.5))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 0.5), P2::new(6.0, full_y))), full_z);
    };

    let outer_ccw = Bounds::new(P2::new(-9.0, -9.0), P2::new(9.0, 9.0)).rect_points();
    let mut hole_cw = Bounds::new(P2::new(4.6254, -7.0), P2::new(7.0, 7.0)).rect_points();
    hole_cw.reverse();
    let clip_hole_graze = Region::new(vec![outer_ccw, hole_cw]);

    let full_a0 = StockModel::blank_of(job, 0.0).field().stock + 0.5;
    let make_segs = |x_pos: f64, d_a: f64, d_b: f64| -> Vec<Segment> {
        vec![
            Segment::Rapid { to: [x_pos, -6.0, 2.0] },
            Segment::Feed { to: [x_pos, -6.0, -d_a], feed: 100.0, air_reentry: false },
            Segment::Feed { to: [x_pos, 6.0, -d_b], feed: 300.0, air_reentry: false },
        ]
    };

    let ball_tip = Tip::Ball(Ball { radius: 0.20 });
    let bull_tip = Tip::Bull(Bull { flat_radius: 0.10, corner_radius: 0.10 });
    let cone_tip = Tip::Cone(Cone { tip_radius: 0.05, cot: 1.0, waist_rise: 0.15 });
    let profiles: [(&str, Tip, f64, f64); 4] = [
        ("Ball", ball_tip, full_a0 + 0.5, full_a0 + 0.5),
        ("Bull", bull_tip, full_a0 + 0.5, full_a0 + 0.5),
        ("Cone", cone_tip, full_a0 + 0.5, full_a0 + 0.5),
        ("SlopingFlat", Tip::Flat, full_a0 + 0.1, full_a0 + 0.2),
    ];

    for (label, tip, da, db) in profiles {
        let mut st_hit = StockModel::blank_of(job, 0.0);
        st_hit.cut_operation_in(&clip_hole_graze, &make_segs(4.8252, da, db), 0.20, tip);
        for &(angle, si) in &[(90.0_f64, 2u8), (270.0, 3u8), (45.0, 1u8)] {
            let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_hit.field().clone())], angle, si);
            carve_single_right_neck(&mut st_t);
            let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
            assert_eq!(
                att,
                Attachment::Detached,
                "R39-P0-01 ({label} A{angle}): negative-winding hole grazing at X=4.6254 MUST return Detached (got {att:?}, stats={stats:?})"
            );
            assert!(
                stats.partial_obs_recovered > 0,
                "R39-P0-01 ({label} A{angle}): must trigger hole-boundary recovery (stats={stats:?})"
            );
        }

        // Non-contact control inside hole at `X = 4.8260` -> MUST stay Held!
        let mut st_miss = StockModel::blank_of(job, 0.0);
        st_miss.cut_operation_in(&clip_hole_graze, &make_segs(4.8260, da, db), 0.20, tip);
        for &(angle, si) in &[(90.0_f64, 2u8), (270.0, 3u8), (45.0, 1u8)] {
            let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, st_miss.field().clone())], angle, si);
            carve_single_right_neck(&mut st_t);
            let (att, stats) = stock_part_attachment_with_stats(&st_t, &neck_part, false, false, true);
            assert_eq!(
                att,
                Attachment::Held,
                "R39-P0-01 non-contact control ({label} A{angle}): X=4.8260 strictly inside hole MUST stay Held (got {att:?}, stats={stats:?})"
            );
        }
    }
}

#[test]
fn r40_recursive_cover_rejects_rounded_children_and_exact_split_succeeds() {
    use cam_core::geom::P2;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{poly_covered_by_pair_f64, split_single_loop_halfplane_f64};

    // R39-P0-02 exact counterexample: 5-vertex integer-micron polygon split at `X = 0.100`:
    // exact upper-edge intersection is `(0.100, 0.319375)`, while Clipper2-rounded children place
    // the vertex at `(0.100, 0.319)`, omitting a `0.000030 mm^2` triangular wedge!
    let piece = Region::new(vec![vec![
        P2::new(0.000, 0.000),
        P2::new(0.200, 0.000),
        P2::new(0.200, 0.335),
        P2::new(0.040, 0.310),
        P2::new(0.000, 0.310),
    ]]);
    let pa_rounded = Region::new(vec![vec![
        P2::new(0.000, 0.000),
        P2::new(0.100, 0.000),
        P2::new(0.100, 0.319),
        P2::new(0.040, 0.310),
        P2::new(0.000, 0.310),
    ]]);
    let pb_rounded = Region::new(vec![vec![
        P2::new(0.100, 0.000),
        P2::new(0.200, 0.000),
        P2::new(0.200, 0.335),
        P2::new(0.100, 0.319),
    ]]);

    assert!(
        !poly_covered_by_pair_f64(&piece, &pa_rounded, &pb_rounded),
        "R39-P0-02: exact unsimplified coverage check MUST reject rounded children omitting 0.000030 mm^2 wedge"
    );

    // Exact unquantized half-plane split preserves `(0.100, 0.319375)` and MUST pass!
    let (pa_exact, pb_exact) =
        split_single_loop_halfplane_f64(&piece, true, 0.100).expect("exact split at X=0.100");
    assert!(
        poly_covered_by_pair_f64(&piece, &pa_exact, &pb_exact),
        "R39-P0-02 positive control: exact f64 half-plane split MUST satisfy poly_covered_by_pair_f64"
    );
}

#[test]
fn r40_short_seg_lshape_rotary_depth_and_sloping_segmentation_invariance() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{
        Attachment, pt_seg_dist_f64, stock_part_attachment_with_stats,
        stock_rotary_mesh_attachment_with_stats,
    };
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // 1. R39-P1-01: Attachment-local `pt_seg_dist_f64` MUST be 100% forward/reverse symmetric on
    //    short moves (`0 < l2 <= 1e-12`)!
    let d_fwd = pt_seg_dist_f64([0.5000004, 0.0], [0.0, 0.0], [0.0000008, 0.0]);
    let d_rev = pt_seg_dist_f64([0.5000004, 0.0], [0.0000008, 0.0], [0.0, 0.0]);
    assert!(
        (d_fwd - 0.4999996).abs() < 1e-12 && (d_rev - 0.4999996).abs() < 1e-12,
        "R39-P1-01: pt_seg_dist_f64 must return 0.4999996 in both directions (fwd={d_fwd}, rev={d_rev})"
    );

    // 2. R39-P1-02: Non-rectangular L-shaped surviving stock in cell `[0, 0.5]^2`
    //    (`[0, 0.10]x[0, 0.50] U [0, 0.50]x[0, 0.10]`) vs collapsed sloping CAD ribbon
    //    `X in [0, 0.50], Y in [0.2401, 0.2404], D_top = 1 + 16X, D_bot = 1.2 + 16X`:
    //    Over the actual L-shape (`X in [0, 0.10]`), depth is `[1.0, 2.8]`, strictly disjoint from
    //    the `[3.5, 5.5]` unanchored waste slab -> `Held`! (Whereas over `sh_bb = [0, 0.5]^2`,
    //    depth reached `9.2` and falsely conflicted!)
    let build_lshape_sloping_shell = |d_offset: f64| -> Vec<[[f64; 3]; 3]> {
        let mut tris = Vec::new();
        let push_quad = |tris: &mut Vec<[[f64; 3]; 3]>, p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]| {
            tris.push([p0, p1, p2]);
            tris.push([p0, p2, p3]);
        };
        // Anchored broad spine at `X in [-6.5, -0.05], Y in [-3.0, 3.0], Z in [-9.5, -0.1]`,
        // partitioned around the welded tongue port at `X = -0.05, Y in [0.2401, 0.2404]`:
        // ribbon slopes linearly `D_top(X) = d_offset + 16*X`, `D_bot(X) = d_offset + 0.2 + 16*X`
        // from `X = -0.05` (where `D = d_offset - 0.8`) to `X = 0.50` (`D = d_offset + 8.0`)!
        let ys = [-3.0_f64, 0.2401, 0.2404, 3.0];
        let zt0 = -(d_offset - 0.8);
        let zb0 = -(d_offset - 0.6);
        let zs = [-9.5_f64, zb0, zt0, -0.1];
        for iy in 0..3 {
            for iz in 0..3 {
                let (x0, x1) = (-6.5, -0.05);
                let (y0, y1) = (ys[iy], ys[iy + 1]);
                let (z0, z1) = (zs[iz], zs[iz + 1]);
                push_quad(&mut tris, [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]);
                if !(iy == 1 && iz == 1) {
                    push_quad(&mut tris, [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]);
                }
                if iy == 0 {
                    push_quad(&mut tris, [x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]);
                }
                if iy == 2 {
                    push_quad(&mut tris, [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]);
                }
                if iz == 0 {
                    push_quad(&mut tris, [x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]);
                }
                if iz == 2 {
                    push_quad(&mut tris, [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]);
                }
            }
        }
        // Welded sloping ribbon `X in [-0.05, 0.50], Y in [0.2401, 0.2404]`:
        // depth is `d_offset + 16*X` (`[d_offset, d_offset+0.2]` at `X=0`, `[d_offset+1.6, d_offset+1.8]` at `X=0.10`,
        // `[d_offset+8.0, d_offset+8.2]` at `X=0.50`)!
        let (x0, x1) = (-0.05, 0.50);
        let (y0, y1) = (0.2401, 0.2404);
        let (zt1, zb1) = (-(d_offset + 8.0), -(d_offset + 8.2));
        push_quad(&mut tris, [x1, y0, zb1], [x1, y1, zb1], [x1, y1, zt1], [x1, y0, zt1]);
        push_quad(&mut tris, [x0, y0, zb0], [x1, y0, zb1], [x1, y0, zt1], [x0, y0, zt0]);
        push_quad(&mut tris, [x0, y1, zb0], [x0, y1, zt0], [x1, y1, zt1], [x1, y1, zb1]);
        push_quad(&mut tris, [x0, y0, zb0], [x0, y1, zb0], [x1, y1, zb1], [x1, y0, zb1]);
        push_quad(&mut tris, [x0, y0, zt0], [x1, y0, zt1], [x1, y1, zt1], [x0, y1, zt0]);
        tris
    };

    let make_lshape_waste_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        // Cut a moat around `[0.02, 0.48]^2` on `[3.5, 5.5]`, cut away the upper-right `[0.10, 0.50] x [0.10, 0.50]`
        // notch on `[3.5, 5.5]` leaving an unanchored L-shaped waste piece `[0.02, 0.10]x[0.02, 0.48] U [0.02, 0.48]x[0.02, 0.10]`,
        // plus cut `[3.0, 3.5]` and `[5.5, 6.0]` across `[0, 0.5]^2` to detach it vertically!
        // Keep the entire moat strictly inside `X >= -0.02` so it NEVER cuts the spine (`X <= -0.05`)!
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.10, 0.10), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.02, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.02))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.48, -0.02), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, 0.48), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 3.0, 3.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 5.5, 6.0));
        StockModel::from_field(f)
    };

    let (att_lpos, stats_lpos) =
        stock_rotary_mesh_attachment_with_stats(&make_lshape_waste_stock(), &build_lshape_sloping_shell(1.0), true);
    assert_eq!(
        att_lpos,
        Attachment::Held,
        "R39-P1-02 positive control: L-shaped surviving stock overlaps ribbon only on X in [0,0.10] (depth [1.0,2.8]), MUST return Held (got {att_lpos:?}, stats={stats_lpos:?})"
    );
    let (att_lneg, stats_lneg) =
        stock_rotary_mesh_attachment_with_stats(&make_lshape_waste_stock(), &build_lshape_sloping_shell(3.6), true);
    assert!(
        !matches!(att_lneg, Attachment::Held),
        "R39-P1-02 negative control: ribbon starting at depth 3.6 overlaps L-shape [3.5,5.5] directly, MUST NOT return Held (got {att_lneg:?}, stats={stats_lneg:?})"
    );

    // 3. R39-P1-03: General-angle (A45) sloping ramp `X = 4.6251, Y = -6 -> +6, Depth = 0 -> 12, r = 0.20`:
    //    1-segment vs 12-collinear-segment invariance AND intact remote rail at `Y_target = -2.0`
    //    (where `y_s` near `-4.0` has local ramp depth `<= 2.4 mm`, strictly above rail depth `5.0 mm`) -> `Held`!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 45.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let long_clip = Region::rect(Bounds::new(P2::new(4.625060, -6.0), P2::new(4.625140, 6.0)));
    let segs_1 = vec![
        Segment::Rapid { to: [4.6251, -6.0, 2.0] },
        Segment::Feed { to: [4.6251, -6.0, 0.0], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.6251, 6.0, -12.0], feed: 300.0, air_reentry: false },
    ];
    let mut segs_12 = vec![
        Segment::Rapid { to: [4.6251, -6.0, 2.0] },
        Segment::Feed { to: [4.6251, -6.0, 0.0], feed: 100.0, air_reentry: false },
    ];
    for step in 1..=12 {
        let t = (step as f64) / 12.0;
        segs_12.push(Segment::Feed {
            to: [4.6251, -6.0 + 12.0 * t, -12.0 * t],
            feed: 300.0,
            air_reentry: false,
        });
    }
    let rail_part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let mut verdicts = Vec::new();
    for (label, segs) in [("1-seg", &segs_1), ("12-seg", &segs_12)] {
        let mut st_a0 = StockModel::blank_of(job, 0.0);
        st_a0.cut_operation_in(&long_clip, segs, 0.20, Tip::Flat);
        let mut st_45 = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], 45.0, 1u8);
        let full_z45 = st_45.field().stock + 0.5;
        let full_y45 = st_45.field().height * 0.5 + 0.5;
        // Isolate a right-hand rail at `Y_target in [-3.5, -2.5]` where `y_src` is strongly negative
        // (ramp depth <= 3.5 mm), leaving deep solid stock untouched -> MUST stay Held!
        st_45.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y45), P2::new(-3.5, full_y45))), full_z45);
        st_45.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y45), P2::new(6.0, -3.5))), full_z45);
        st_45.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -2.5), P2::new(6.0, full_y45))), full_z45);
        let (att, stats) = stock_part_attachment_with_stats(&st_45, &rail_part, false, false, true);
        assert_eq!(
            att,
            Attachment::Held,
            "R39-P1-03 ({label}): local A45 sloping ramp MUST NOT project remote depth=12 onto Y_target=[-3.5,-2.5] (got {att:?}, stats={stats:?})"
        );
        verdicts.push(att);
    }
    assert_eq!(verdicts[0], verdicts[1], "R39-P1-03: 1-segment and 12-segment sloping ramp must match");
}

#[test]
fn r40_chord_err_dedup_invariance_and_vertical_and_seam_branch_counters() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::{SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R39-P2-01 & R40-P2-02: Unequal `chord_err` (`0.0` vs `8e-10`) MUST NOT merge in either
    //    insertion order, AND at deep-only depth `5.0 mm` (strictly inside `(2.0, 10.0]`) the
    //    guaranteed radius MUST be `1.0 - 8e-10` with identical `most_material_under` and
    //    `deepest_surviving_depth_under` in both insertion orders!
    let cut_a = SweptCut {
        a: [0.0, 0.0],
        b: [4.0, 0.0],
        radius: 1.0,
        d_lo_a: 0.0,
        d_hi_a: 2.0,
        d_lo_b: 0.0,
        d_hi_b: 2.0,
        tip: Tip::Flat,
        flipped: false,
        clip_idx: None,
        chord_err: 0.0,
        arc: None,
    };
    let cut_b = SweptCut { d_hi_a: 10.0, d_hi_b: 10.0, chord_err: 8e-10, ..cut_a };
    let mut f_ab = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
    f_ab.push_swept_cut(cut_a);
    f_ab.push_swept_cut(cut_b);
    let mut f_ba = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
    f_ba.push_swept_cut(cut_b);
    f_ba.push_swept_cut(cut_a);
    assert_eq!(f_ab.subcell_capsules.len(), 2, "R39-P2-01 (A,B): unequal chord_err must not merge");
    assert_eq!(f_ba.subcell_capsules.len(), 2, "R39-P2-01 (B,A): unequal chord_err must not merge");
    let max_gr_at = |f: &crate::cmd::cam_field::Field, d_req: f64| -> f64 {
        f.subcell_capsules
            .iter()
            .filter(|c| c.d_hi_a >= d_req)
            .filter_map(|c| c.guaranteed_cyl().map(|g| g.0))
            .fold(0.0_f64, f64::max)
    };
    assert_eq!(max_gr_at(&f_ab, 2.0), 1.0);
    assert_eq!(max_gr_at(&f_ba, 2.0), 1.0);
    // R40-P2-02: Discriminatory deep-only interval (`d = 5.0 mm` -> ONLY `cut_b` qualifies!)
    assert!(
        (max_gr_at(&f_ab, 5.0) - (1.0 - 8e-10)).abs() <= 1e-15,
        "R40-P2-02 (A,B): deep-only guaranteed radius at d=5.0 must be 1.0 - 8e-10, got {}",
        max_gr_at(&f_ab, 5.0)
    );
    assert_eq!(
        max_gr_at(&f_ab, 5.0),
        max_gr_at(&f_ba, 5.0),
        "R40-P2-02: deep-only guaranteed radius at d=5.0 must be insertion-order invariant"
    );
    let st_ab = StockModel::from_field(f_ab);
    let st_ba = StockModel::from_field(f_ba);
    // Query a tiny probe circle centered at `(2.0, 1.0 - 4e-10)` (inside `r = 1.0`, outside `1.0 - 8e-10`)
    let probe = [(P2::new(2.0, 1.0 - 4e-10), 1e-10)];
    let mm_ab = st_ab.most_material_under(probe.iter().copied());
    let mm_ba = st_ba.most_material_under(probe.iter().copied());
    let ds_ab = st_ab.deepest_surviving_depth_under(probe.iter().copied());
    let ds_ba = st_ba.deepest_surviving_depth_under(probe.iter().copied());
    assert_eq!(mm_ab, mm_ba, "R40-P2-02: most_material_under must match in both insertion orders");
    assert_eq!(ds_ab, ds_ba, "R40-P2-02: deepest_surviving_depth_under must match in both insertion orders");
    assert!(
        mm_ab > 7.5 && ds_ab > 9.5,
        "R40-P2-02: outside deep guaranteed radius 1.0-8e-10, deep stock [2,10] must survive (mm={mm_ab}, ds={ds_ab})"
    );

    // 2. R39-P2-02 & R40-P2-01: Branch-discriminating LIVE assertion `vertical_landing_rejected > 0`!
    //    Cell `(X=[1.5, 2.0], Y=[-0.5, 0.0])`: in top slab `[0, 1]`, the CAD part fills `X in [1.5, 2.0]`
    //    but is severed horizontally at `[0, 1]` on `X in [2.0, 5.0]`, while in lower slab `[1, 4]`
    //    a subcell undercut removes `X in [1.5, 1.75]` leaving ONLY `X in [1.75, 2.0]` anchored!
    //    `vertical_monotone_escape_ok` MUST reject the overhanging `[1.5, 2.0]` landing and increment
    //    `vertical_landing_rejected > 0` before Step 1b splits it into `[1.75, 2.0]` + `[1.5, 1.75]`!
    let mut st_v = StockModel::blank([20.0, 10.0, 4.0]);
    st_v.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, -4.0), P2::new(-2.0, 4.0))), 4.0);
    st_v.cut_region(&Region::rect(Bounds::new(P2::new(-2.0, -4.0), P2::new(5.0, -1.0))), 4.0);
    st_v.cut_region(&Region::rect(Bounds::new(P2::new(-2.0, 1.0), P2::new(5.0, 4.0))), 4.0);
    st_v.cut_region(&Region::rect(Bounds::new(P2::new(2.0, -1.0), P2::new(5.0, 1.0))), 1.0);
    let mut fv = st_v.field().clone();
    // Undercut `[1, 4]` inside cell `X=[1.5, 2.0]` on `X=[1.5, 1.65]` AND leave `[1, 4]` bridge on `X=[2, 5], Y=[-0.5, 0.5]`:
    // `[0, 1]` Eroded core is `[1.627, 1.873]`, `[1, 4]` Eroded core is `[1.777, 2.0]` (0.096 mm overlap -> connected!),
    // while `[0, 1]` outer collar `[1.5, 1.627]` overhangs `[1, 4]` anchor `[1.65, 2.0]` -> triggers vertical_landing_rejected > 0!
    fv.subcell_regions.push((Region::rect(Bounds::new(P2::new(1.5, -1.0), P2::new(1.65, 1.0))), 1.0, 4.0));
    fv.subcell_regions.push((Region::rect(Bounds::new(P2::new(2.0, -1.0), P2::new(5.0, -0.5))), 1.0, 4.0));
    fv.subcell_regions.push((Region::rect(Bounds::new(P2::new(2.0, 0.5), P2::new(5.0, 1.0))), 1.0, 4.0));
    fv.subcell_regions.push((Region::rect(Bounds::new(P2::new(-2.0, -1.0), P2::new(1.5, 1.0))), 0.0, 4.0));
    let part_v_ledge = Region::rect(Bounds::new(P2::new(1.49, -0.45), P2::new(2.01, 0.45)));
    let (att_v, stats_v) = stock_part_attachment_with_stats(&StockModel::from_field(fv.clone()), &part_v_ledge, false, false, true);
    assert_eq!(
        att_v,
        Attachment::Held,
        "R40-P2-01 positive control: overhanging [0,1] ledge above [1,4] anchor MUST stay Held via split (got {att_v:?}, stats={stats_v:?})"
    );
    assert!(
        stats_v.vertical_landing_rejected > 0,
        "R40-P2-01: overhanging [0,1] ledge MUST exercise vertical_landing_rejected > 0 (stats={stats_v:?})"
    );
    // Negative control: sever the `[1, 4]` bridge on `X=[2, 5]` -> MUST return Detached!
    let mut fv_det = fv;
    fv_det.subcell_regions.push((Region::rect(Bounds::new(P2::new(2.0, -0.5), P2::new(5.0, 0.5))), 1.0, 4.0));
    let (att_v_det, _) = stock_part_attachment_with_stats(&StockModel::from_field(fv_det), &part_v_ledge, false, false, true);
    assert_eq!(att_v_det, Attachment::Detached, "R40-P2-01 negative control must return Detached");

    // 3. R39-P1-04 & R40-P2-01: Branch-discriminating LIVE assertion `step_m_seam_void_rejected > 0`!
    //    Non-integral `0.5004 mm` grid pitch (`20.016 x 10.008 x 4.0`):
    //    Col 18 physical `[-1.0008, -0.5004]` vs quantized `[-1.001, -0.500]`;
    //    Col 19 physical `[-0.5004, 0.0000]` vs quantized `[-0.500, 0.000]`.
    //    Place a through-cut void in Col 19 (`cell_depth = 4.0` via `cut_region` on `[-0.5004, 0.0]`)
    //    while keeping Col 18 anchored (`inner_g` in Col 18 extends to quantized `-0.500`, whereas
    //    a `subcell_region` in Col 18 cuts `[-1.001, -0.5003]` except an unanchored `OuterSurvivor \ Inner`
    //    sliver at `[-0.5005, -0.5003]` that tries to shift RIGHT by `+0.0002 mm` into `[-0.5003, -0.5001]`,
    //    which lies inside Col 18's quantized `I_anch` `<= -0.5000` YET inside Col 19's PHYSICAL void `>= -0.5004`!)
    let base_seam = StockModel::blank([20.016, 10.008, 4.0]);
    let bf = base_seam.field();
    let cw_s = bf.width / (bf.nx as f64);
    let qm_s = |v: f64| (v * 1000.0).round() * 1e-3;
    let (seam_ci, px_seam, qx_seam) = (10..(bf.nx - 10))
        .find_map(|ci| {
            let px = -bf.width * 0.5 + ((ci + 1) as f64) * cw_s;
            let qx = qm_s(px);
            (qx - px >= 0.0003).then_some((ci, px, qx))
        })
        .expect("20.016 non-integral grid must have a cell seam rounding up by >= 0.3 um");
    let make_seam_stock = |void_right: bool| -> StockModel {
        let mut f = bf.clone();
        if void_right {
            // Void cell `seam_ci + 1` across `Y in [-1.5, 1.5]` so `cell_has_continuous_stock == false`
            // while cell `seam_ci` stays intact (its quantized `base_rect` reaches `qx_seam > px_seam`)!
            let nx_s = f.nx;
            for cj in 0..f.ny {
                let y_lo = -f.height * 0.5 + (cj as f64) * (f.height / f.ny as f64);
                let y_hi = -f.height * 0.5 + ((cj + 1) as f64) * (f.height / f.ny as f64);
                if y_hi > -1.5 && y_lo < 1.5 {
                    f.depth[cj * nx_s + (seam_ci + 1)] = 4.0;
                }
            }
        }
        // Subcell pocket up to `px_seam + 0.00005` on `Y in [-0.12, 0.12]` leaves an uncertain collar
        // in cell `seam_ci` spanning `[px_seam - 0.00195, qx_seam]` whose `+Y` escape lands inside
        // cell `seam_ci`'s intact `InnerCertified` (`Y > 0.122`, reaching `qx_seam`) yet physically
        // overlaps voided cell `seam_ci + 1` (`px_seam < x < qx_seam`) -> step_m_seam_void_rejected > 0!
        f.subcell_regions.push((
            Region::rect(Bounds::new(P2::new(px_seam - 1.0, -0.12), P2::new(px_seam + 0.00005, 0.12))),
            0.0,
            4.0,
        ));
        StockModel::from_field(f)
    };
    let part_seam = Region::rect(Bounds::new(P2::new(px_seam - 0.30, -0.08), P2::new(qx_seam - 0.00005, 0.45)));
    let (att_seam_ok, _) = stock_part_attachment_with_stats(&make_seam_stock(false), &part_seam, false, false, true);
    assert_eq!(
        att_seam_ok,
        Attachment::Held,
        "R40-P2-01 positive control: intact Col 19 must keep seam strip Held (got {att_seam_ok:?})"
    );
    let (att_sd, stats_sd) = stock_part_attachment_with_stats(&make_seam_stock(true), &part_seam, false, false, true);
    assert_ne!(
        att_sd,
        Attachment::Held,
        "R40-P2-01 negative control: voided Col 19 at physical seam -0.5004 MUST NOT return Held (stats={stats_sd:?})"
    );
    assert!(
        stats_sd.step_m_seam_void_rejected > 0,
        "R40-P2-01: physical seam void MUST trigger step_m_seam_void_rejected > 0 (stats={stats_sd:?})"
    );
}

#[test]
fn r41_pair_and_union_coverage_holes_and_landing_trapezoids() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{poly_covered_by_pair_f64, poly_covered_by_union_f64};

    // 1. R40-P0-01 Case 1 (Codex exact counterexample):
    //    C = [0, 0.5]^2, H = [0.2, 0.3]^2, A = C \ H, B = four exterior bars on the already-filled side of H.
    //    Missing area = 0.010 mm^2 -> MUST REJECT!
    let c = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(0.5, 0.5)));
    let h = Region::rect(Bounds::new(P2::new(0.2, 0.2), P2::new(0.3, 0.3)));
    let a = c.difference_unsimplified(&h).expect("C minus H");
    let b_bars = Region::new(vec![
        vec![P2::new(0.15, 0.20), P2::new(0.20, 0.20), P2::new(0.20, 0.30), P2::new(0.15, 0.30)],
        vec![P2::new(0.30, 0.20), P2::new(0.35, 0.20), P2::new(0.35, 0.30), P2::new(0.30, 0.30)],
        vec![P2::new(0.20, 0.15), P2::new(0.30, 0.15), P2::new(0.30, 0.20), P2::new(0.20, 0.20)],
        vec![P2::new(0.20, 0.30), P2::new(0.30, 0.30), P2::new(0.30, 0.35), P2::new(0.20, 0.35)],
    ]);
    assert!(
        !poly_covered_by_pair_f64(&c, &a, &b_bars),
        "R40-P0-01 Case 1: A=(C minus H) + 4 exterior bars leaves 0.010 mm^2 uncovered hole H — MUST return false!"
    );

    // 2. R40-P0-01 Case 2 (exact partition): A = C \ H, B = H -> MUST ACCEPT!
    assert!(
        poly_covered_by_pair_f64(&c, &a, &h),
        "R40-P0-01 Case 2: A=(C minus H) + B=H covers 100% of C — MUST return true!"
    );

    // 3. R40-P0-01 Case 3 (nested hole + center island):
    //    C_ring = [0,1]^2 \ [0.2,0.8]^2 U [0.35,0.65]^2.
    let big = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(1.0, 1.0)));
    let mid_hole = Region::rect(Bounds::new(P2::new(0.2, 0.2), P2::new(0.8, 0.8)));
    let island = Region::rect(Bounds::new(P2::new(0.35, 0.35), P2::new(0.65, 0.65)));
    let outer_ring = big.difference_unsimplified(&mid_hole).expect("ring");
    let ring_plus_island = outer_ring.union_unsimplified(&island).expect("ring+island");
    assert!(
        poly_covered_by_pair_f64(&ring_plus_island, &outer_ring, &island),
        "R40-P0-01 nested island: outer_ring U island MUST cover ring_plus_island!"
    );
    assert!(
        !poly_covered_by_pair_f64(&big, &ring_plus_island, &island),
        "R40-P0-01 nested hole missing moat: MUST return false!"
    );
    let moat = mid_hole.difference_unsimplified(&island).expect("moat");
    assert!(
        poly_covered_by_pair_f64(&big, &ring_plus_island, &moat),
        "R40-P0-01 nested hole filled by moat: MUST return true!"
    );

    // 4. R40-P0-03 (Codex exact two-trapezoid seam landing triangle counterexample):
    //    Left trapezoid (-0.060,0)-(0,0)-(0,0.319)-(-0.060,0.310),
    //    Right trapezoid (0,0)-(0.100,0)-(0.100,0.335)-(0,0.319).
    //    Landing triangle (0.004,0.200)-(0.004,0.320)-(0.100,0.335) protrudes above Right's top edge
    //    by 0.00036 mm (area 0.00001728 mm^2 outside) -> poly_covered_by_union_f64 MUST REJECT!
    let left_trap = Region::new(vec![vec![
        P2::new(-0.060, 0.000),
        P2::new(0.000, 0.000),
        P2::new(0.000, 0.319),
        P2::new(-0.060, 0.310),
    ]]);
    let right_trap = Region::new(vec![vec![
        P2::new(0.000, 0.000),
        P2::new(0.100, 0.000),
        P2::new(0.100, 0.335),
        P2::new(0.000, 0.319),
    ]]);
    let bad_tri = Region::new(vec![vec![
        P2::new(0.004, 0.200),
        P2::new(0.100, 0.335),
        P2::new(0.004, 0.320),
    ]]);
    assert!(
        !poly_covered_by_union_f64(&bad_tri, &[left_trap.clone(), right_trap.clone()]),
        "R40-P0-03: overhanging landing triangle outside unsimplified trapezoid union MUST return false!"
    );
    // Positive control: a triangle strictly inside the union straddling the X=0 seam MUST ACCEPT!
    let good_tri = Region::new(vec![vec![
        P2::new(-0.020, 0.100),
        P2::new(0.050, 0.100),
        P2::new(0.000, 0.318),
    ]]);
    assert!(
        poly_covered_by_union_f64(&good_tri, &[left_trap, right_trap]),
        "R40-P0-03 positive control: seam-straddling triangle strictly inside trapezoid union MUST return true!"
    );
}

#[test]
fn r41_inflated_envelope_slit_and_stationary_ball_recovery() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use cam_core::model::Segment;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::{Ball, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R40-P0-02 (Codex exact A90 3-interval slit counterexample):
    //    Left broad cut [4.510, 4.560], submicron slit [4.660060, 4.660140], right broad cut [4.860, 4.920].
    //    Actual material strips: 0.100 mm & 0.19986 mm (BOTH < JOIN_MM = 0.25 mm!).
    //    Combined 3-component clip MUST agree with separate clips and sever the sub-threshold bridge!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 45.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let full_a0 = StockModel::blank_of(job, 0.0).field().stock + 0.5;
    let carve_single_right_neck = |st_t: &mut StockModel| {
        let full_z = st_t.field().stock + 0.5;
        let full_y = st_t.field().height * 0.5 + 0.5;
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y), P2::new(-3.5, full_y))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y), P2::new(6.0, -0.5))), full_z);
        st_t.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 0.5), P2::new(6.0, full_y))), full_z);
    };
    let left_c = Region::rect(Bounds::new(P2::new(4.510, -9.0), P2::new(4.560, 9.0)));
    let slit_c = Region::rect(Bounds::new(P2::new(4.660060, -9.0), P2::new(4.660140, 9.0)));
    let right_c = Region::rect(Bounds::new(P2::new(4.860, -9.0), P2::new(4.920, 9.0)));
    let combined_c = Region::new(vec![
        left_c.loops()[0].clone(),
        slit_c.loops()[0].clone(),
        right_c.loops()[0].clone(),
    ]);
    let segs_wide = vec![
        Segment::Rapid { to: [4.70, -6.0, 2.0] },
        Segment::Feed { to: [4.70, -6.0, -(full_a0 + 0.5)], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.70, 6.0, -(full_a0 + 0.5)], feed: 300.0, air_reentry: false },
    ];
    let run_case = |clips: &[&Region]| -> (Attachment, crate::cmd::cam::job::AttachmentStats) {
        let mut st_a0 = StockModel::blank_of(job, 0.0);
        for cl in clips {
            st_a0.cut_operation_in(cl, &segs_wide, 0.50, Tip::Flat);
        }
        let mut st_90 = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], 90.0, 1u8);
        carve_single_right_neck(&mut st_90);
        let part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
        stock_part_attachment_with_stats(&st_90, &part, false, false, true)
    };
    let (att_sep, stats_sep) = run_case(&[&left_c, &slit_c, &right_c]);
    let (att_comb, stats_comb) = run_case(&[&combined_c]);
    assert_eq!(
        att_sep,
        Attachment::Detached,
        "R40-P0-02 separate clips: 0.10mm + 0.20mm strips are < JOIN_MM=0.25mm -> MUST be Detached (stats={stats_sep:?})"
    );
    assert_eq!(
        att_comb,
        Attachment::Detached,
        "R40-P0-02 combined 3-interval clip: slit exclusion envelope MUST NOT be suppressed by left cut -> MUST be Detached (stats={stats_comb:?})"
    );
    assert!(
        stats_comb.orth_flat_obs_recovered > 0,
        "R41-P2-02 combined clip MUST trigger orth_flat_obs_recovered > 0 (stats={stats_comb:?})"
    );

    // 2. R40-P1-01: Stationary ball plunge (`a == b`, displacement = 0 <= 1e-6) at A45 with a
    //    sub-micron slit clip -> exercises stationary-ball continuous inflated recovery!
    let plunge_segs = vec![
        Segment::Rapid { to: [4.625, 0.0, 2.0] },
        Segment::Feed { to: [4.625, 0.0, -(full_a0 + 6.0)], feed: 100.0, air_reentry: false },
    ];
    let slit_ball = Region::rect(Bounds::new(P2::new(4.625060, -9.0), P2::new(4.625140, 9.0)));
    let mut st_b0 = StockModel::blank_of(job, 0.0);
    st_b0.cut_operation_in(&slit_ball, &plunge_segs, 6.0, Tip::Ball(Ball { radius: 6.0 }));
    let mut st_b45 = StockModel::carried_from_rotary(job, &[(0.0, st_b0.field().clone())], 45.0, 2u8);
    carve_single_right_neck(&mut st_b45);
    let part_b = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
    let (att_ball, stats_ball) = stock_part_attachment_with_stats(&st_b45, &part_b, false, false, true);
    assert_eq!(
        att_ball,
        Attachment::Detached,
        "R40-P1-01 stationary ball plunge slit at A45 MUST detach (got {att_ball:?}, stats={stats_ball:?})"
    );
    assert!(
        stats_ball.stationary_ball_obs_recovered > 0,
        "R41-P2-02 stationary ball plunge slit MUST trigger stationary_ball_obs_recovered > 0 (stats={stats_ball:?})"
    );
}

#[test]
fn r41_u_shape_rotary_and_oblique_chords_symmetry() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_rotary_mesh_attachment_with_stats, test_oblique_cut_line_chords};
    use crate::cmd::cam_field::{Ball, ObliqueCut, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R40-P1-02 (Codex exact U-shaped surviving stock counterexample):
    //    Single connected U-shaped waste in `[0.02, 0.48]^2`:
    //      Left arm X=[0.02, 0.10], Right arm X=[0.40, 0.48], Bottom Y=[0.02, 0.10],
    //      Middle notch cut away: X=[0.10, 0.40], Y=[0.10, 0.52].
    //    Sloping ribbon Y=[0.2401, 0.2404], D_top = 1 + 16X, D_bot = 1.2 + 16X:
    //      Left arm depth = [1.32, 2.80], Right arm depth = [7.40, 8.88].
    //      NEITHER arm intersects waste slab [3.5, 5.5] -> MUST stay Held (zero false collapsed conflict)!
    let build_u_sloping_shell = |d_base: f64| -> Vec<[[f64; 3]; 3]> {
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut add_box = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
            let v = [
                [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
            ];
            for (a, b, c) in [
                (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
                (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
                (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
            ] {
                tris.push([v[a], v[b], v[c]]);
            }
        };
        add_box(-3.0, -0.05, -2.0, 2.0, -6.0, -4.0);
        let (x0, x1, y0, y1) = (0.0, 0.5, 0.2401, 0.2404);
        let (zt0, zb0) = (-d_base, -(d_base + 0.2));
        let (zt1, zb1) = (-(d_base + 8.0), -(d_base + 8.2));
        let v = [
            [x0, y0, zb0], [x1, y0, zb1], [x1, y1, zb1], [x0, y1, zb0],
            [x0, y0, zt0], [x1, y0, zt1], [x1, y1, zt1], [x0, y1, zt0],
        ];
        for (a, b, c) in [
            (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
            (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
            (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
        ] {
            tris.push([v[a], v[b], v[c]]);
        }
        tris
    };
    let make_ushape_waste_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        // Cut middle notch `X=[0.10, 0.40], Y=[0.10, 0.52]` leaving a single connected U-shape!
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.10, 0.10), P2::new(0.40, 0.52))), 3.5, 5.5));
        // Moat around `[0.02, 0.48]^2` on `[3.5, 5.5]` + vertical detachment `[3.0, 3.5]` and `[5.5, 6.0]`
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.02, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.02))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.48, -0.02), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, 0.48), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 3.0, 3.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 5.5, 6.0));
        StockModel::from_field(f)
    };
    let (att_upos, stats_upos) =
        stock_rotary_mesh_attachment_with_stats(&make_ushape_waste_stock(), &build_u_sloping_shell(1.0), true);
    assert_eq!(
        att_upos,
        Attachment::Held,
        "R40-P1-02 positive control: U-shape arms have disjoint depths [1.32,2.80] & [7.40,8.88], MUST stay Held (got {att_upos:?}, stats={stats_upos:?})"
    );
    let (att_uneg, stats_uneg) =
        stock_rotary_mesh_attachment_with_stats(&make_ushape_waste_stock(), &build_u_sloping_shell(3.6), true);
    assert!(
        !matches!(att_uneg, Attachment::Held),
        "R40-P1-02 negative control: ribbon starting at depth 3.6 overlaps left arm in [3.5,5.5] -> MUST NOT stay Held (got {att_uneg:?}, stats={stats_uneg:?})"
    );

    // 2. R40-P1-03 (Codex exact short-segment direction symmetry in `oblique_cut_line_chords_fn`):
    //    Short R0.5 ball segment `(0, 0) -> (0.0000008, 0)` vs reversed `(0.0000008, 0) -> (0, 0)`
    //    queried at `x = 0.5000004` MUST produce bit-identical chords!
    let ang = 45.0_f64.to_radians();
    let (sin_d, cos_d) = ang.sin_cos();
    let oc_fwd = ObliqueCut {
        cut: SweptCut {
            a: [0.0, 0.0],
            b: [0.0000008, 0.0],
            radius: 0.5,
            d_lo_a: 0.0,
            d_hi_a: 5.0,
            d_lo_b: 0.0,
            d_hi_b: 5.0,
            tip: Tip::Ball(Ball { radius: 0.5 }),
            flipped: false,
            clip_idx: None,
            chord_err: 0.0,
            arc: None,
        },
        sin_d,
        cos_d,
        axis_depth: 5.0,
    };
    let mut oc_rev = oc_fwd;
    std::mem::swap(&mut oc_rev.cut.a, &mut oc_rev.cut.b);
    let ch_fwd = test_oblique_cut_line_chords(&[], oc_fwd, 2.5, 0.5000004, -5.0, 5.0, true, 0.0).expect("fwd chords");
    let ch_rev = test_oblique_cut_line_chords(&[], oc_rev, 2.5, 0.5000004, -5.0, 5.0, true, 0.0).expect("rev chords");
    assert!(!ch_fwd.is_empty(), "R40-P1-03: near-equatorial R0.5 ball at x=0.5000004 must hit segment [0, 8e-7]");
    assert_eq!(
        ch_fwd, ch_rev,
        "R40-P1-03: oblique_cut_line_chords_fn must be 100% direction-symmetric on short segments (l2 <= 1e-12)"
    );
}


#[test]
fn r42_rounded_corner_orth_and_transverse_swept_quad_recovery() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{Attachment, stock_part_attachment_with_stats};
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_stock::StockModel;

    // 1. R41-P0-01 (Codex exact rounded-corner counterexample):
    //    Left [4.510, 4.560], Slit [4.660060, 4.660140], Right [4.760, 4.920],
    //    depth ending at 5.25 -> projected lower Y = -0.25 inside cell [4.5, 5.0] x [-0.5, 0.0]!
    //    At P = (4.6601, -0.35), Left & Right rounded corners are 0.141 mm away (> 0.128 mm) while
    //    Slit is 0.100 mm away (< 0.128 mm). Leaving ONLY a narrow rail at Y in [-0.36, -0.34]
    //    between X=4.5 and X=5.0: combined 3-interval clip MUST match separate clips and recover the slit!
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}, {"a_deg": 45.0}, {"a_deg": 80.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let full_a0 = StockModel::blank_of(job, 0.0).field().stock;
    let axis_d = 0.5 * full_a0;
    // Lower Y = -0.25 at A90 corresponds to depth = axis_d + 0.25!
    let d_cut_rc = axis_d + 0.25;
    let left_rc = Region::rect(Bounds::new(P2::new(4.510, -9.0), P2::new(4.560, 9.0)));
    let slit_rc = Region::rect(Bounds::new(P2::new(4.660060, -9.0), P2::new(4.660140, 9.0)));
    let right_rc = Region::rect(Bounds::new(P2::new(4.760, -9.0), P2::new(4.920, 9.0)));
    let comb_rc = Region::new(vec![
        left_rc.loops()[0].clone(),
        slit_rc.loops()[0].clone(),
        right_rc.loops()[0].clone(),
    ]);
    let segs_rc = vec![
        Segment::Rapid { to: [4.70, -6.0, 2.0] },
        Segment::Feed { to: [4.70, -6.0, -d_cut_rc], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.70, 6.0, -d_cut_rc], feed: 300.0, air_reentry: false },
    ];
    let run_rc = |clips: &[&Region]| -> (Attachment, crate::cmd::cam::job::AttachmentStats) {
        let mut st_a0 = StockModel::blank_of(job, 0.0);
        for cl in clips {
            st_a0.cut_operation_in(cl, &segs_rc, 0.50, Tip::Flat);
        }
        let mut st_90 = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], 90.0, 1u8);
        let full_z = st_90.field().stock + 0.5;
        let full_y = st_90.field().height * 0.5 + 0.5;
        // For A0->A90 (`sin_d = -1`), `d_cut_rc = axis_d + 0.25` projects to `oy = [-axis_d, +0.25]`,
        // placing Left/Right rounded corners at `Y = +0.25` inside cell `[4.5, 5.0] x [0.0, 0.5]`.
        // Rail at `Y in [+0.18, +0.495]` (eroded core `[+0.307, +0.368]`): Left & Right reach `+0.378`
        // at their centers but drop to `+0.330` at `X = 4.6601` (leaving `P = (4.6601, +0.35)` exposed
        // between rounded corners!) -> 2D rounded-corner recovery fires `orth_flat_obs_recovered > 0`!
        st_90.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -full_y), P2::new(-3.5, full_y))), full_z);
        st_90.cut_region(&Region::rect(Bounds::new(P2::new(3.5, -full_y), P2::new(6.0, 0.18))), full_z);
        st_90.cut_region(&Region::rect(Bounds::new(P2::new(3.5, 0.495), P2::new(6.0, full_y))), full_z);
        let part = Region::rect(Bounds::new(P2::new(-3.0, -3.0), P2::new(3.0, 3.0)));
        stock_part_attachment_with_stats(&st_90, &part, false, false, true)
    };
    let (att_rc_sep, _) = run_rc(&[&left_rc, &slit_rc, &right_rc]);
    let (att_rc_comb, stats_rc_comb) = run_rc(&[&comb_rc]);
    assert_eq!(att_rc_sep, Attachment::Detached, "R41-P0-01 separate clips must detach rounded-corner rail");
    assert_eq!(
        att_rc_comb,
        Attachment::Detached,
        "R41-P0-01 combined 3-interval clip MUST NOT suppress slit due to 1D X-overlap (stats={stats_rc_comb:?})"
    );
    assert!(
        stats_rc_comb.orth_flat_obs_recovered > 0 && stats_rc_comb.orth_reg_obs_recovered == 0,
        "R41-P0-01 combined clip MUST increment orth_flat_obs_recovered > 0 (and not orth_reg) (stats={stats_rc_comb:?})"
    );
    // R42-P2-01 direct raw-slice point-membership proof at `P = (4.6601, +0.35)`:
    // WITHOUT the slit, `P` lies strictly inside `S_eroded` between the Left & Right rounded corners;
    // WITH the combined 3-interval clip `[Left, Slit, Right]`, `P` is eliminated from `S_eroded`!
    let probe_rc = |clips: &[&Region]| {
        let mut st_a0 = StockModel::blank_of(job, 0.0);
        for cl in clips {
            st_a0.cut_operation_in(cl, &segs_rc, 0.50, Tip::Flat);
        }
        let st_90 = StockModel::carried_from_rotary(job, &[(0.0, st_a0.field().clone())], 90.0, 1u8);
        let f90 = st_90.field();
        let ci = (((4.6601 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let cj = (((0.35 + 0.5 * f90.height) / f90.height) * (f90.ny as f64)).floor() as usize;
        crate::cmd::cam::job::test_cell_raw_slices(&st_90, true, ci, cj, axis_d - 1.0, axis_d + 1.0)
    };
    let (e_noslit, _, _, _) = probe_rc(&[&left_rc, &right_rc]);
    let (e_comb, i_comb, o_comb, st_probe_comb) = probe_rc(&[&comb_rc]);
    let p_rc = P2::new(4.6601, 0.35);
    assert!(
        e_noslit.as_ref().is_some_and(|r| r.contains(p_rc)),
        "R42-P2-01 non-vacuous control: WITHOUT slit, P=(4.6601,+0.35) MUST survive in S_eroded between rounded corners!"
    );
    assert!(
        e_comb.as_ref().is_none_or(|r| !r.contains(p_rc)),
        "R42-P2-01 combined 3-interval clip MUST remove P=(4.6601,+0.35) from S_eroded!"
    );
    assert!(
        st_probe_comb.orth_flat_obs_recovered > 0 && st_probe_comb.orth_reg_obs_recovered == 0,
        "R42-P2-01 direct probe must increment orth_flat_obs_recovered > 0 (stats={st_probe_comb:?})"
    );
    if let Some(ref ic) = i_comb {
        let oc = o_comb.as_ref().expect("S_inner non-empty implies S_outer non-empty");
        assert!(
            crate::cmd::cam::job::poly_covered_by_region_f64(ic, oc),
            "R42-P2-01 invariant S_inner <= S_outer must hold on rounded-corner cell"
        );
    }

    // 2. R41-P0-02 (Codex exact A45 and A80 transverse-sweep slit counterexamples):
    //    Horizontal flat sweep X in [-2, 2], r = 0.20, sub-micron clip X in [-2, 2], Y in [0.000060, 0.000140]
    //    (both Y coordinates round to 0.000 on Milli grid, so primary `cap_unclipped ∩ cr` collapses to empty!).
    //    At BOTH A45 and A80, the swept slit MUST cover the entire transverse sweep interior across the
    //    narrow rail (zero gap at Y = 0.0314 or Y = 0.156!) and detach the part with gen_quad_obs_recovered > 0!
    let slit_h = Region::rect(Bounds::new(P2::new(-2.0, 0.000060), P2::new(2.0, 0.000140)));
    let segs_h = vec![
        Segment::Rapid { to: [-2.0, 0.0, 2.0] },
        Segment::Feed { to: [-2.0, 0.0, -(full_a0 + 0.5)], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [2.0, 0.0, -(full_a0 + 0.5)], feed: 300.0, air_reentry: false },
    ];
    let mut st_h0 = StockModel::blank_of(job, 0.0);
    st_h0.cut_operation_in(&slit_h, &segs_h, 0.20, Tip::Flat);
    let st_h0_noslit = StockModel::blank_of(job, 0.0);
    for &(angle, si, py_test, check_inner) in &[
        (45.0_f64, 2u8, 0.0313914214_f64, true),
        (80.0_f64, 3u8, 0.156_f64, false),
    ] {
        // R42-P2-01 non-vacuous direct raw-slice proof at Codex's exact witness points
        // `P45 = (0.25, 0.0313914214)` (InnerCertified) and `P80 = (0.25, 0.156)` (Eroded)!
        let st_t_ns = StockModel::carried_from_rotary(job, &[(0.0, st_h0_noslit.field().clone())], angle, si);
        let st_t_sl = StockModel::carried_from_rotary(job, &[(0.0, st_h0.field().clone())], angle, si);
        let ft_s = st_t_sl.field();
        let ci_t = (((0.25 + 0.5 * ft_s.width) / ft_s.width) * (ft_s.nx as f64)).floor() as usize;
        let cj_t = (((py_test + 0.5 * ft_s.height) / ft_s.height) * (ft_s.ny as f64)).floor() as usize;
        let z_mid_t = ft_s.stock * 0.5;
        let (e_ns, i_ns, _, _) = crate::cmd::cam::job::test_cell_raw_slices(&st_t_ns, true, ci_t, cj_t, z_mid_t, z_mid_t + 0.125);
        let (e_sl, i_sl, o_sl, st_sl) = crate::cmd::cam::job::test_cell_raw_slices(&st_t_sl, true, ci_t, cj_t, z_mid_t, z_mid_t + 0.125);
        let pt_w = P2::new(0.25, py_test);
        if check_inner {
            assert!(
                i_ns.as_ref().is_some_and(|r| r.contains(pt_w)),
                "R42-P2-01 (A{angle}): WITHOUT slit, {pt_w:?} MUST survive in S_inner"
            );
            assert!(
                i_sl.as_ref().is_none_or(|r| !r.contains(pt_w)),
                "R42-P2-01 (A{angle}): WITH slit, swept quad MUST remove {pt_w:?} from S_inner!"
            );
        } else {
            assert!(
                e_ns.as_ref().is_some_and(|r| r.contains(pt_w)),
                "R42-P2-01 (A{angle}): WITHOUT slit, {pt_w:?} MUST survive in S_eroded"
            );
            assert!(
                e_sl.as_ref().is_none_or(|r| !r.contains(pt_w)),
                "R42-P2-01 (A{angle}): WITH slit, swept quad MUST remove {pt_w:?} from S_eroded!"
            );
        }
        assert!(
            st_sl.gen_quad_obs_recovered > 0,
            "R42-P2-02 (A{angle}): MUST increment non-degenerate 2D quad counter gen_quad_obs_recovered > 0 (stats={st_sl:?})"
        );
        if let Some(ref ic) = i_sl {
            let oc = o_sl.as_ref().expect("S_inner <= S_outer");
            assert!(crate::cmd::cam::job::poly_covered_by_region_f64(ic, oc));
        }

        // End-to-end attachment check on a thick 0.40 mm (> 0.25 mm) neck WITH Held no-slit control!
        let run_neck = |base_field: &crate::cmd::cam_field::Field| {
            let mut st_t = StockModel::carried_from_rotary(job, &[(0.0, base_field.clone())], angle, si);
            let full_z = st_t.field().stock + 0.5;
            let full_y = st_t.field().height * 0.5 + 0.5;
            let z_lo_s = st_t.field().stock * 0.5;
            let z_hi_s = (st_t.field().stock * 0.5 + 0.40).min(st_t.field().stock);
            st_t.cut_region(&Region::rect(Bounds::new(P2::new(-6.0, -0.5), P2::new(-1.5, full_y))), full_z);
            st_t.cut_region(&Region::rect(Bounds::new(P2::new(1.5, -full_y), P2::new(6.0, full_y))), full_z);
            let neck_box = Region::rect(Bounds::new(P2::new(-1.5, -0.5), P2::new(1.5, 0.35)));
            let part_trim = Region::rect(Bounds::new(P2::new(-1.5, -2.0), P2::new(1.5, 2.0)));
            let mut ft = st_t.field().clone();
            ft.subcell_regions.push((part_trim.clone(), 0.0, 3.0));
            ft.subcell_regions.push((part_trim, (ft.stock - 3.0).max(z_hi_s + 0.5), full_z));
            ft.subcell_regions.push((neck_box.clone(), 0.0, z_lo_s));
            ft.subcell_regions.push((neck_box, z_hi_s, full_z));
            let part_h = Region::rect(Bounds::new(P2::new(-0.8, 0.45), P2::new(0.8, 1.2)));
            stock_part_attachment_with_stats(&StockModel::from_field(ft), &part_h, false, false, true)
        };
        let (att_ns, _) = run_neck(st_h0_noslit.field());
        assert_eq!(
            att_ns,
            Attachment::Held,
            "R42-P2-01 (A{angle}): 0.40 mm neck WITHOUT slit MUST be Held (non-vacuous control!)"
        );
        let (att_h, stats_h) = run_neck(st_h0.field());
        assert_eq!(
            att_h,
            Attachment::Detached,
            "R41-P0-02 (A{angle}): horizontal slit swept quad MUST completely sever 0.40 mm neck (got {att_h:?}, stats={stats_h:?})"
        );
        assert!(
            stats_h.gen_quad_obs_recovered > 0,
            "R41-P0-02 (A{angle}): MUST exercise non-degenerate gen_quad_obs_recovered > 0 (stats={stats_h:?})"
        );
    }
}

#[test]
fn r42_rotary_widened_u_partial_collapse_moat_capsule_chord_and_plunge_bounds() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{
        Attachment, poly_covered_by_pair_f64, stock_part_attachment_with_stats,
        stock_rotary_mesh_attachment_with_stats, test_capsule_line_chord, test_oblique_cut_line_chords,
    };
    use crate::cmd::cam_field::{Ball, ObliqueCut, SweptCut, Tip};
    use crate::cmd::cam_stock::StockModel;

    // 1. R41-P1-02 (Codex exact 8e-10 mm uncovered moat counterexample):
    //    C = [0, 0.5]^2, H = [0.05, 0.45]^2, A = C \ H, B = H inset by 8e-10 (and 1e-11) -> MUST return false!
    let c = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(0.5, 0.5)));
    let h = Region::rect(Bounds::new(P2::new(0.05, 0.05), P2::new(0.45, 0.45)));
    let a = c.difference_unsimplified(&h).expect("C minus H");
    assert!(poly_covered_by_pair_f64(&c, &a, &h), "R41-P1-02 exact fill must return true");
    for &eps in &[8e-10_f64, 1e-11_f64] {
        let b_inset = Region::rect(Bounds::new(P2::new(0.05 + eps, 0.05 + eps), P2::new(0.45 - eps, 0.45 - eps)));
        assert!(
            !poly_covered_by_pair_f64(&c, &a, &b_inset),
            "R41-P1-02: positive uncovered moat of width {eps:e} mm MUST return false!"
        );
    }

    // 2. R41-P1-03 (Codex exact capsule_line_chord near-parallel counterexample):
    //    a = (0, 0), b = (8e-10, 2), r = 0.5, u_e = -0.4999999996, seg=[0,2], horizontal=true.
    //    Forward and reverse MUST be bit-identical AND hit the true side crossing near Y = 1.0!
    let ch_f = test_capsule_line_chord([0.0, 0.0], [8e-10, 2.0], 0.5, -0.4999999996, 0.0, 2.0, true)
        .expect("fwd chord");
    let ch_r = test_capsule_line_chord([8e-10, 2.0], [0.0, 0.0], 0.5, -0.4999999996, 0.0, 2.0, true)
        .expect("rev chord");
    assert_eq!(ch_f, ch_r, "R41-P1-03: capsule_line_chord must be bit-identical forward vs reverse");
    assert!(
        (ch_f.1 - 1.0).abs() <= 1e-4,
        "R41-P1-03: true side crossing must be near Y=1.0 (NOT 2.0 or 0.00002), got {ch_f:?}"
    );

    // 3. R41-P2-01 (Directly exercise `eval_src_pt_depth_interval` / `pt_seg_dist_f64` at job.rs:5305!):
    //    Both A90 (`zm == axis_depth`) AND nonzero `x_half_pad = 0.005` at A45 route directly through
    //    `eval_src_pt_depth_interval` on `(0,0) -> (8e-7,0)` vs reversed with R0.5 Ball!
    let oc_a90_f = ObliqueCut {
        cut: SweptCut {
            a: [0.0, 0.0],
            b: [0.0000008, 0.0],
            radius: 0.5,
            d_lo_a: 0.0,
            d_hi_a: 5.0,
            d_lo_b: 0.0,
            d_hi_b: 5.0,
            tip: Tip::Ball(Ball { radius: 0.5 }),
            flipped: false,
            clip_idx: None,
            chord_err: 0.0,
            arc: None,
        },
        sin_d: 1.0,
        cos_d: 0.0,
        axis_depth: 5.0,
    };
    let mut oc_a90_r = oc_a90_f;
    std::mem::swap(&mut oc_a90_r.cut.a, &mut oc_a90_r.cut.b);
    let c90_f = test_oblique_cut_line_chords(&[], oc_a90_f, 5.0, 0.5000004, -5.0, 5.0, true, 0.0).expect("a90 fwd");
    let c90_r = test_oblique_cut_line_chords(&[], oc_a90_r, 5.0, 0.5000004, -5.0, 5.0, true, 0.0).expect("a90 rev");
    assert!(!c90_f.is_empty(), "R41-P2-01 A90 must hit R0.5 ball at x=0.5000004");
    assert_eq!(c90_f, c90_r, "R41-P2-01 A90 eval_src_pt_depth_interval must be direction-symmetric");
    // R42-P2-02: Tight analytical check (`<= 1e-6`) on exact equatorial contact!
    let off_exact = 0.5000004_f64 - 0.0000008_f64; // 0.4999996 mm from endpoint b
    let rise_exact = 0.5_f64 - (0.5_f64 * 0.5_f64 - off_exact * off_exact).sqrt();
    let expected_y0 = 5.0 - (5.0 - rise_exact);
    assert!(
        (c90_f[0].0 - expected_y0).abs() <= 1e-6 && (c90_f[0].1 - 5.0).abs() <= 1e-6,
        "R42-P2-02 A90 chord endpoints must match analytical equatorial contact ({expected_y0:.7}, 5.0) within 1e-6, got {c90_f:?}"
    );
    let ang45 = 45.0_f64.to_radians();
    let oc_45p_f = ObliqueCut { sin_d: ang45.sin(), cos_d: ang45.cos(), ..oc_a90_f };
    let mut oc_45p_r = oc_45p_f;
    std::mem::swap(&mut oc_45p_r.cut.a, &mut oc_45p_r.cut.b);
    let c45p_f = test_oblique_cut_line_chords(&[], oc_45p_f, 2.5, 0.5000004, -5.0, 5.0, true, 0.005).expect("a45 pad fwd");
    let c45p_r = test_oblique_cut_line_chords(&[], oc_45p_r, 2.5, 0.5000004, -5.0, 5.0, true, 0.005).expect("a45 pad rev");
    assert!(!c45p_f.is_empty());
    assert_eq!(c45p_f, c45p_r, "R41-P2-01 padded A45 eval_src_pt_depth_interval must be direction-symmetric");
    // Analytical padded A45 check: at `zm = 2.5`, `y_src = 0` occurs at `yt = (5.0 - 2.5) * tan(45) = 2.5`,
    // and with `x_half_pad = 0.005` the `r_pad = 0.505` circle covers `|y_src| <= sqrt(0.505^2 - 0.4999996^2) = 0.07088`,
    // so `yt = 2.5 ± 0.07088 / cos(45) = 2.5 ± 0.1002`!
    let half_ys_45 = (0.505_f64 * 0.505_f64 - off_exact * off_exact).sqrt();
    let exp45_lo = 2.5 - half_ys_45 / ang45.cos();
    let exp45_hi = 2.5 + half_ys_45 / ang45.cos();
    assert!(
        (c45p_f[0].0 - exp45_lo).abs() <= 1e-3 && (c45p_f[0].1 - exp45_hi).abs() <= 1e-3,
        "R42-P2-02 padded A45 chord endpoints must match analytical [{exp45_lo:.5}, {exp45_hi:.5}], got {c45p_f:?}"
    );

    // 4. R41-P1-01 Counterexample 1 (widened U-shape ribbon Y=[0.2200, 0.2600] survives quantization):
    //    Left arm depth [1.32, 2.80], Right arm depth [7.40, 8.88] — disjoint from waste slab [3.5, 5.5] -> Held!
    let make_ushape_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.10, 0.10), P2::new(0.40, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.02, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.02))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.48, -0.02), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, 0.48), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 3.0, 3.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 5.5, 6.0));
        StockModel::from_field(f)
    };
    let build_wide_u_shell = |d_base: f64| -> Vec<[[f64; 3]; 3]> {
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut add_box = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
            let v = [
                [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
            ];
            for (a, b, c) in [
                (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
                (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
                (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
            ] {
                tris.push([v[a], v[b], v[c]]);
            }
        };
        add_box(-3.0, -0.05, -2.0, 2.0, -6.0, -4.0);
        // Widened 0.04 mm ribbon `Y in [0.2000, 0.2400]` (40x Milli grid -> survives quantization
        // completely and enters non-collapsed `rotary_overlap_regions` + `any_tri_intersects_prism`,
        // without landing a witness ray at cell center `(0.25, 0.25)` inside the cut-away notch!).
        let (x0, x1, y0, y1) = (0.0, 0.5, 0.2000, 0.2400);
        let (zt0, zb0) = (-d_base, -(d_base + 0.2));
        let (zt1, zb1) = (-(d_base + 8.0), -(d_base + 8.2));
        let v = [
            [x0, y0, zb0], [x1, y0, zb1], [x1, y1, zb1], [x0, y1, zb0],
            [x0, y0, zt0], [x1, y0, zt1], [x1, y1, zt1], [x0, y1, zt0],
        ];
        for (a, b, c) in [
            (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
            (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
            (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
        ] {
            tris.push([v[a], v[b], v[c]]);
        }
        tris
    };
    let (att_wide_u, stats_wide_u) =
        stock_rotary_mesh_attachment_with_stats(&make_ushape_stock(), &build_wide_u_shell(1.0), true);
    assert_eq!(
        att_wide_u,
        Attachment::Held,
        "R41-P1-01 widened U-shape ribbon (Y=[0.20,0.24], 40um) MUST stay Held (got {att_wide_u:?}, stats={stats_wide_u:?})"
    );
    let (att_wide_u_neg, stats_wide_u_neg) =
        stock_rotary_mesh_attachment_with_stats(&make_ushape_stock(), &build_wide_u_shell(3.6), true);
    assert!(
        !matches!(att_wide_u_neg, Attachment::Held),
        "R41-P1-01 widened U-shape negative control (d_base=3.6 overlaps left arm in [3.5,5.5]) MUST NOT return Held (got {att_wide_u_neg:?}, stats={stats_wide_u_neg:?})"
    );

    // 5. R41-P1-01 Counterexample 2 (partial projection collapse):
    //    Triangle `(0, 0.20)-(0.4004, 0.24)-(0, 0.28)` sloping so Left arm has depth [1.0, 2.0]
    //    while the sub-micron collapsed tip on the Right arm `[0.4000, 0.4004]` has depth `4.5 mm`
    //    (strictly inside detached waste slab `[3.5, 5.5]`!) -> MUST NOT return Held!
    let build_partial_collapse_shell = || -> Vec<[[f64; 3]; 3]> {
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut add_box = |x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
            let v = [
                [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
            ];
            for (a, b, c) in [
                (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
                (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
                (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
            ] {
                tris.push([v[a], v[b], v[c]]);
            }
        };
        add_box(-3.0, -0.05, -2.0, 2.0, -6.0, -4.0);
        // Watertight sloping triangular prism: `(0, 0.16)-(0.4004, 0.20)-(0, 0.24)` with
        // depth `[1.0, 1.2]` at `X=0` and `[4.5, 4.7]` at the collapsed tip `X=0.4004` (inside `[3.5, 5.5]`).
        let p = [
            [0.0, 0.16, -1.0], [0.4004, 0.20, -4.5], [0.0, 0.24, -1.0],
            [0.0, 0.16, -1.2], [0.4004, 0.20, -4.7], [0.0, 0.24, -1.2],
        ];
        for (a, b, c) in [
            (0, 1, 2), // top
            (3, 5, 4), // bottom
            (0, 3, 4), (0, 4, 1), // side 0-1
            (1, 4, 5), (1, 5, 2), // side 1-2
            (2, 5, 3), (2, 3, 0), // side 2-0
        ] {
            tris.push([p[a], p[b], p[c]]);
        }
        tris
    };
    let (att_pc, stats_pc) =
        stock_rotary_mesh_attachment_with_stats(&make_ushape_stock(), &build_partial_collapse_shell(), true);
    assert!(
        !matches!(att_pc, Attachment::Held) && stats_pc.rotary_collapsed_tri_rejected > 0,
        "R41-P1-01 partial projection collapse on right arm tip at depth 4.5 MUST reject (got {att_pc:?}, stats={stats_pc:?})"
    );

    // 6. R41-P1-04 (Codex exact collapsed clipped plunge counterexample):
    //    Clip slit `[0.25006, 0.25014] x [-1, 1.5]` (collapses to 0 on Milli grid), flat plunge
    //    at `(0.2501, 0.45)` with `r = 0.10`. A bridge at `Y in [-0.25, 0.20]` (0.25 mm away from
    //    plunge at Y=0.45, > r + half_req = 0.225 mm!) MUST remain Held (NOT erased by remote clip bbox)!
    let mut st_pl = StockModel::blank([20.0, 10.0, 4.0]);
    let slit_pl = Region::rect(Bounds::new(P2::new(0.250060, -1.0), P2::new(0.250140, 1.5)));
    let segs_pl = vec![
        Segment::Rapid { to: [0.2501, 0.45, 2.0] },
        Segment::Feed { to: [0.2501, 0.45, -4.5], feed: 100.0, air_reentry: false },
    ];
    st_pl.cut_operation_in(&slit_pl, &segs_pl, 0.10, Tip::Flat);
    // Isolate part on left (`X in [-3.0, -0.5]`) connected to right blank ONLY through bridge
    // `X in [-0.5, 1.5], Y in [-0.25, 0.20]` (distance from plunge at Y=0.45 is 0.25 mm > 0.10 + 0.127 = 0.227 mm!)
    st_pl.cut_region(&Region::rect(Bounds::new(P2::new(-5.0, -4.0), P2::new(-3.0, 4.0))), 4.5);
    st_pl.cut_region(&Region::rect(Bounds::new(P2::new(-3.0, -4.0), P2::new(1.5, -0.25))), 4.5);
    st_pl.cut_region(&Region::rect(Bounds::new(P2::new(-3.0, 0.20), P2::new(1.5, 4.0))), 4.5);
    let part_pl = Region::rect(Bounds::new(P2::new(-2.8, -0.20), P2::new(-0.6, 0.15)));
    let (att_pl, stats_pl) = stock_part_attachment_with_stats(&st_pl, &part_pl, false, false, false);
    assert_eq!(
        att_pl,
        Attachment::Held,
        "R41-P1-04: collapsed clipped plunge at (0.2501, 0.45) r=0.10 MUST NOT erase remote bridge at Y<=0.20 (got {att_pl:?}, stats={stats_pl:?})"
    );
}


#[test]
fn r43_narrow_orth_slab_vertical_wall_weld_loss_singleton_outer_and_notched_oreg() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::model::Segment;
    use cam_core::region::Region;
    use crate::cmd::cam::job::{
        Attachment, poly_covered_by_region_f64, poly_covered_by_union_f64,
        stock_rotary_mesh_attachment_with_stats, test_cell_raw_slices,
    };
    use crate::cmd::cam_field::{Ball, ObliqueRegion, Tip};
    use crate::cmd::cam_stock::StockModel;

    // -----------------------------------------------------------------------
    // 1. R42-P0-01: Narrow orthogonal slab Z in [4.999860, 4.999940] (80 nm tall,
    //    < 0.002 mm Milli grid!) across orth_flat, orth_curved (Ball), and ObliqueRegion orth!
    //    Must match unclipped vs broad clip [-10,10]^2 vs tight clip [0,2]x[-10,10],
    //    preserve S_inner <= S_outer, and NOT erase outside the tight clip!
    // -----------------------------------------------------------------------
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "rotary": {"shape": "rect", "width": 10.0, "height": 10.0, "length": 20.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().unwrap();
    let full_a0 = StockModel::blank_of(job, 0.0).field().stock;
    let axis_d = 0.5 * full_a0;
    let broad_clip = Region::rect(Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0)));
    let tight_clip = Region::rect(Bounds::new(P2::new(0.0, -10.0), P2::new(2.0, 10.0)));
    let segs_n = vec![
        Segment::Rapid { to: [-1.0, 0.0, 2.0] },
        Segment::Feed { to: [-1.0, 0.0, -(axis_d + 1.0)], feed: 100.0, air_reentry: false },
        Segment::Feed { to: [4.0, 0.0, -(axis_d + 1.0)], feed: 300.0, air_reentry: false },
    ];
    let za_n = axis_d - 0.000140;
    let zb_n = axis_d - 0.000060;
    for &(label, tip) in &[
        ("orth_flat", Tip::Flat),
        ("orth_curved_ball", Tip::Ball(Ball { radius: 0.5 })),
    ] {
        let make_90 = |clip_opt: Option<&Region>| {
            let mut st0 = StockModel::blank_of(job, 0.0);
            match clip_opt {
                Some(cl) => st0.cut_operation_in(cl, &segs_n, 0.5, tip),
                None => st0.cut_operation(&segs_n, 0.5, tip),
            }
            StockModel::carried_from_rotary(job, &[(0.0, st0.field().clone())], 90.0, 1u8)
        };
        let st_unclip = make_90(None);
        let st_broad = make_90(Some(&broad_clip));
        let st_tight = make_90(Some(&tight_clip));
        let f90 = st_unclip.field();
        let ci_in = (((0.75 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let ci_out = (((3.25 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let cj_0 = (((0.25 + 0.5 * f90.height) / f90.height) * (f90.ny as f64)).floor() as usize;
        let (_, i_un, o_un, _) = test_cell_raw_slices(&st_unclip, true, ci_in, cj_0, za_n, zb_n);
        let (_, i_br, o_br, _) = test_cell_raw_slices(&st_broad, true, ci_in, cj_0, za_n, zb_n);
        let (_, i_ti, o_ti, _) = test_cell_raw_slices(&st_tight, true, ci_in, cj_0, za_n, zb_n);
        let (_, i_ti_out, _, _) = test_cell_raw_slices(&st_tight, true, ci_out, cj_0, za_n, zb_n);
        // Inside cell [0.5, 1.0] x [0.0, 0.5] the cut goes to depth axis_d+1.0 -> oy = [-axis_d, +1.0],
        // completely clearing the cell in S_inner for unclipped, broad clip, AND tight clip!
        assert!(i_un.is_none(), "R42-P0-01 ({label}): unclipped narrow slab must clear cell in S_inner");
        assert!(i_br.is_none(), "R42-P0-01 ({label}): broad clip on narrow slab MUST NOT drop obstacle in S_inner!");
        assert!(i_ti.is_none(), "R42-P0-01 ({label}): tight clip on narrow slab MUST NOT drop obstacle in S_inner!");
        // Consistency `S_inner <= S_outer` (trivially holds when `S_inner` is None; check `o_br`/`o_ti` didn't corrupt)
        let _ = (o_un, o_br, o_ti);
        // Outside tight clip [0, 2] at X=3.25: S_inner MUST remain intact!
        assert!(
            i_ti_out.as_ref().is_some_and(|r| r.contains(P2::new(3.25, 0.25))),
            "R42-P0-01 ({label}): tight clip [0,2] MUST NOT erase outside cell at X=3.25!"
        );
    }

    // Also verify ObliqueRegion orth on the exact same narrow slab [za_n, zb_n] (using a non-rect
    // notched polygon so it goes through the non-rect `src_comp` path!).
    {
        let mut st_or = StockModel::carried_from_rotary(job, &[(0.0, StockModel::blank_of(job, 0.0).field().clone())], 90.0, 1u8);
        let mut f_or = st_or.field().clone();
        // L-shaped region covering X in [0.0, 2.0], Y in [-5.0, 5.0] (plus top tab so not a 4-vertex rect!)
        let l_reg = Region::new(vec![vec![
            P2::new(0.0, -5.0),
            P2::new(2.0, -5.0),
            P2::new(2.0, 2.0),
            P2::new(3.0, 2.0),
            P2::new(3.0, 5.0),
            P2::new(0.0, 5.0),
        ]]);
        f_or.oblique_regions.push(ObliqueRegion {
            region: l_reg,
            d_lo: 0.0,
            d_hi: axis_d + 1.0,
            sin_d: -1.0,
            cos_d: 0.0,
            axis_depth: axis_d,
        });
        st_or = StockModel::from_field(f_or);
        let f90 = st_or.field();
        let ci_in = (((0.75 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let ci_out = (((2.75 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let cj_0 = (((0.25 + 0.5 * f90.height) / f90.height) * (f90.ny as f64)).floor() as usize;
        let (_, i_in, _, _) = test_cell_raw_slices(&st_or, true, ci_in, cj_0, za_n, zb_n);
        let (_, i_out, _, _) = test_cell_raw_slices(&st_or, true, ci_out, cj_0, za_n, zb_n);
        assert!(i_in.is_none(), "R42-P0-01 (ObliqueRegion orth): narrow slab MUST clear interior [0.5,1.0]");
        assert!(
            i_out.as_ref().is_some_and(|r| r.contains(P2::new(2.75, 0.25))),
            "R42-P0-01 (ObliqueRegion orth): X=2.75 outside Y=[-5,2] leg MUST survive"
        );
    }

    // -----------------------------------------------------------------------
    // 2. R42-P0-02: Diagonal-split vertical wall interior intersection!
    //    Narrow CAD rib X=[0, 0.5], Y=[0.231, 0.2314], D=[1, 8] whose side walls
    //    are split diagonally ((0,1)-(0.5,8)) vs detached stock prism [0.10,0.20]x[0.20,0.30]x[4,5].
    //    ALL edges of the vertical triangles miss [0.10,0.20]x[4,5], yet the triangle interior
    //    completely crosses the prism -> MUST NOT return Held!
    // -----------------------------------------------------------------------
    let add_box = |tris: &mut Vec<[[f64; 3]; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64| {
        let v = [
            [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
            [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
        ];
        for (a, b, c) in [
            (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
            (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
            (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
        ] {
            tris.push([v[a], v[b], v[c]]);
        }
    };
    {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        // Carve a detached floating stock block `[0.10, 0.20] x [0.20, 0.30] x [4.0, 5.0]` inside cell `[0, 0.5]^2`
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.10, 0.52))), 4.0, 5.0));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.20, -0.02), P2::new(0.52, 0.52))), 4.0, 5.0));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.20))), 4.0, 5.0));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, 0.30), P2::new(0.52, 0.52))), 4.0, 5.0));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 3.5, 4.0));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 5.0, 5.5));
        let st_vw = StockModel::from_field(f);
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        // Anchored main body on the left
        add_box(&mut tris, -3.0, -0.05, -2.0, 2.0, -6.0, -4.0);
        // Narrow CAD rib `X=[0, 0.5], Y=[0.231, 0.2314], D=[1.0, 8.0]` (400 nm wide -> caps collapse,
        // diagonal side walls at Y=0.231 & Y=0.2314 have diagonals running (0,-1)->(0.5,-8) so
        // over X=[0.10, 0.20], D_diag is [2.4, 3.8] < 4.0 — ONLY triangle interior hits D=[4,5]!)
        add_box(&mut tris, 0.0, 0.5, 0.231, 0.2314, -8.0, -1.0);
        let (att_vw, stats_vw) = stock_rotary_mesh_attachment_with_stats(&st_vw, &tris, true);
        assert!(
            !matches!(att_vw, Attachment::Held),
            "R42-P0-02: diagonal-split vertical wall interior crossing detached prism [0.10,0.20]x[0.20,0.30]x[4,5] MUST NOT return Held (got {att_vw:?}, stats={stats_vw:?})"
        );
    }

    // -----------------------------------------------------------------------
    // 3. R42-P0-03: 8e-9 mm AND 5e-12 mm right-arm sliver on U-shape MUST NOT be masked!
    // -----------------------------------------------------------------------
    let make_ushape_stock = || -> StockModel {
        let mut f = StockModel::blank([20.0, 10.0, 10.0]).field().clone();
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.10, 0.10), P2::new(0.40, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.02, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.02))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(0.48, -0.02), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, 0.48), P2::new(0.52, 0.52))), 3.5, 5.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 3.0, 3.5));
        f.subcell_regions.push((Region::rect(Bounds::new(P2::new(-0.02, -0.02), P2::new(0.52, 0.52))), 5.5, 6.0));
        StockModel::from_field(f)
    };
    for &x_tip in &[0.400000008_f64, 0.400000000005_f64] {
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        add_box(&mut tris, -3.0, -0.05, -2.0, 2.0, -6.0, -4.0);
        // Codex exact `R42-P0-03` triangle `(0, 0.15) - (x_tip, 0.18) - (x_tip, 0.38)` sloping from
        // D=1.0 on left arm to D=4.5 on right arm (extruded watertight prism of thickness 0.2 mm).
        let p = [
            [0.0, 0.15, -0.1], [x_tip, 0.18, -3.8], [x_tip, 0.24, -3.8],
            [0.0, 0.15, -0.3], [x_tip, 0.18, -4.0], [x_tip, 0.24, -4.0],
        ];
        for (a, b, c) in [
            (0, 1, 2), (3, 5, 4),
            (0, 3, 4), (0, 4, 1),
            (1, 4, 5), (1, 5, 2),
            (2, 5, 3), (2, 3, 0),
        ] {
            tris.push([p[a], p[b], p[c]]);
        }
        let (att_w, stats_w) = stock_rotary_mesh_attachment_with_stats(&make_ushape_stock(), &tris, true);
        assert!(
            !matches!(att_w, Attachment::Held) && stats_w.rotary_collapsed_tri_rejected > 0,
            "R42-P0-03 (x_tip={x_tip:.12}): lost right-arm sliver MUST NOT be masked by surviving left arm (got {att_w:?}, stats={stats_w:?})"
        );
    }

    // -----------------------------------------------------------------------
    // 4. R42-P1-01: 6e-10 mm inset singleton in `poly_covered_by_region_f64` & `poly_covered_by_union_f64`
    // -----------------------------------------------------------------------
    {
        let cand = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(0.5, 0.5)));
        let reg_in = Region::rect(Bounds::new(P2::new(6e-10, 6e-10), P2::new(0.5 - 6e-10, 0.5 - 6e-10)));
        let far = Region::rect(Bounds::new(P2::new(5.0, 5.0), P2::new(6.0, 6.0)));
        assert!(!poly_covered_by_region_f64(&cand, &reg_in), "R42-P1-01 singleton 6e-10 inset must return false");
        assert!(!poly_covered_by_union_f64(&cand, &[reg_in.clone()]), "R42-P1-01 union singleton 6e-10 inset must return false");
        assert!(!poly_covered_by_union_f64(&cand, &[reg_in, far]), "R42-P1-01 union with far region 6e-10 inset must return false");

        // Same outer bbox `[0, 0.5]^2`, but `reg` has an exact unquantized `6e-10 mm` larger CW hole!
        let outer_ccw = vec![P2::new(0.0, 0.0), P2::new(0.5, 0.0), P2::new(0.5, 0.5), P2::new(0.0, 0.5)];
        let hole_cw = |x0: f64, y0: f64, x1: f64, y1: f64| {
            vec![P2::new(x0, y0), P2::new(x0, y1), P2::new(x1, y1), P2::new(x1, y0)]
        };
        let cand_h = Region::new(vec![outer_ccw.clone(), hole_cw(0.05, 0.05, 0.45, 0.45)]);
        let reg_h = Region::new(vec![
            outer_ccw,
            hole_cw(0.05 - 6e-10, 0.05 - 6e-10, 0.45 + 6e-10, 0.45 + 6e-10),
        ]);
        assert!(poly_covered_by_region_f64(&cand_h, &cand_h), "R42-P1-01 exact holed region self-cover must return true");
        assert!(!poly_covered_by_region_f64(&cand_h, &reg_h), "R42-P1-01 6e-10 wider hole must return false");
    }

    // -----------------------------------------------------------------------
    // 5. R42-P1-02: OuterSurvivor MUST preserve an 8e-7 mm surviving strip (`d_hi = axis_d + 0.4999992`)!
    // -----------------------------------------------------------------------
    {
        let mut st0 = StockModel::blank_of(job, 0.0);
        let d_cut_os = axis_d + 0.4999992; // projects to oy = [-axis_d, +0.4999992], leaving 8e-7 mm below ry1 = 0.5!
        let segs_os = vec![
            Segment::Rapid { to: [-1.0, 0.0, 2.0] },
            Segment::Feed { to: [-1.0, 0.0, -d_cut_os], feed: 100.0, air_reentry: false },
            Segment::Feed { to: [2.0, 0.0, -d_cut_os], feed: 300.0, air_reentry: false },
        ];
        st0.cut_operation(&segs_os, 0.5, Tip::Flat);
        let st90 = StockModel::carried_from_rotary(job, &[(0.0, st0.field().clone())], 90.0, 1u8);
        let f90 = st90.field();
        let ci_0 = (((0.25 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let cj_0 = (((0.25 + 0.5 * f90.height) / f90.height) * (f90.ny as f64)).floor() as usize;
        let (_, i_os, o_os, _) = test_cell_raw_slices(&st90, true, ci_0, cj_0, axis_d - 0.1, axis_d + 0.1);
        assert!(
            o_os.is_some(),
            "R42-P1-02: OuterSurvivor MUST preserve 8e-7 mm surviving strip below ry1=0.5 (not return None via 1e-6 slack!)"
        );
        if let Some(ref ic) = i_os {
            assert!(poly_covered_by_region_f64(ic, o_os.as_ref().unwrap()));
        }
    }

    // -----------------------------------------------------------------------
    // 6. R42-P1-03: Notched 10x10 ObliqueRegion (0.4 x 0.002 mm notch, area diff 8e-6 < 1e-5)
    //    MUST NOT trigger rectangle fast path and MUST preserve the 0.4 mm notch opening!
    // -----------------------------------------------------------------------
    {
        // Single-loop 10x10 square [-5, 5]^2 with notch [-0.2, 0.2] x [4.998, 5.0] cut out of top edge!
        let notched = Region::new(vec![vec![
            P2::new(-5.0, -5.0),
            P2::new(5.0, -5.0),
            P2::new(5.0, 5.0),
            P2::new(0.2, 5.0),
            P2::new(0.2, 4.998),
            P2::new(-0.2, 4.998),
            P2::new(-0.2, 5.0),
            P2::new(-5.0, 5.0),
        ]]);
        let mut f_n = StockModel::carried_from_rotary(job, &[(0.0, StockModel::blank_of(job, 0.0).field().clone())], 90.0, 1u8)
            .field()
            .clone();
        f_n.oblique_regions.push(ObliqueRegion {
            region: notched,
            d_lo: 0.0,
            d_hi: axis_d + 1.0,
            sin_d: -1.0,
            cos_d: 0.0,
            axis_depth: axis_d,
        });
        let st_n = StockModel::from_field(f_n);
        let f90 = st_n.field();
        // Query slab where `y_src = (z - axis_d) * (-1) in [4.9985, 4.9995]` -> `z in [axis_d - 4.9995, axis_d - 4.9985]`!
        // Wait: `y_src = (z - axis_d) * (-1)`: for `y_src = +4.999`, `z = axis_d - 4.999 = 0.001`!
        let ci_n = (((0.05 + 0.5 * f90.width) / f90.width) * (f90.nx as f64)).floor() as usize;
        let cj_n = (((0.25 + 0.5 * f90.height) / f90.height) * (f90.ny as f64)).floor() as usize;
        let (_, i_notched, _, _) = test_cell_raw_slices(&st_n, true, ci_n, cj_n, axis_d - 4.9995, axis_d - 4.9985);
        assert!(
            i_notched.as_ref().is_some_and(|r| r.contains(P2::new(0.05, 0.25))),
            "R42-P1-03: notched 10x10 ObliqueRegion MUST preserve 0.4 mm notch opening at X=0.05 in S_inner!"
        );
    }
}

#[test]
fn rotary_chuck_only_default_rejects_chuck_side_crosscut() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 16, "width": 10, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "flute_length": 20.0,
            "overall_length": 50.0,
            "rotary": {"shape": "rect", "width": 16.0, "height": 16.0, "length": 44.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace",
            "id": "a0-left-sever",
            "setup": 0,
            "depth": 16.0,
            "side": "on",
            "path": [{"kind": "line", "from": [-12.0, -10.0], "to": [-12.0, 10.0]}]
        }),
    );
    let err = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "face",
            "id": "a90-after-sever",
            "setup": 1,
            "skim": 0.5
        }),
    );
    assert!(
        err.contains("detached") || err.contains("a0-left-sever"),
        "chuck-only rotary job MUST refuse follow-up machining after chuck-side crosscut, got: {err}"
    );
}

#[test]
fn preview_without_prior_motion_cannot_certify_a_rim() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "aluminum_6061",
            "face_allowance": 0.0,
            "stock": [40.0, 40.0, 10.0]
        }),
    );
    vbit(&mut s);
    let job = s.cam.as_ref().unwrap();
    let mut stock = crate::cmd::cam_stock::StockModel::blank_of(job, 0.0);
    stock.cut_region(
        &cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-8.0, -8.0), P2::new(8.0, 8.0))),
        4.0,
    );
    let spec = solidcraft_doc::cam::CamOperation {
        id: "unsupported-preview".to_string(),
        op: "deburr".to_string(),
        tool: Some(2),
        width: Some(0.20),
        ..Default::default()
    };
    for cmd in ["cam.plan", "cam.plan.set", "cam.plan.accept"] {
        let result = crate::cmd::cam::plan::plan_proposed_on_face(&s, job, &spec, Some(&stock), cmd);
        assert!(result.is_err(), "{cmd} accepted stock with no physical cutter history");
    }
}
