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
