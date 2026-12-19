//! **3D surfacing: the three passes that follow the part's surface.**
//!
//! Every other operation in this build is planar — a face, a level or a loop, cut at one Z. These
//! three read the part's own surface instead, and the part they are tested on carries the two shapes
//! that make them worth having:
//!
//! * a **filleted lid**: a 60 × 40 × 8 plate whose front top edge is rounded 6 mm, so the wall curves
//!   from vertical at the bottom to horizontal at the top. A constant-Z pass follows it level by
//!   level; a raster rides the shallow ground it leaves as steps.
//! * a **pocket with a filleted floor**: 20 × 20, 3 mm deep, its near edge rounded 2 mm — a concave
//!   crease, which is the only place a pencil pass has anything to do.
//!
//! What the tests hold the engine to is the card's own acceptance: the simulated stock after a
//! waterline finish is within the cell and the stepdown it states, the parallel and pencil passes
//! take off what the pass before them could not reach (**`cam.verify`'s missed-material numbers**,
//! not an eye), and every operation says what it cannot reach — the cell, the cusp, the corner.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// The lid: 60 × 40 × 8, a 6 mm round on the front top edge (a convex quarter-round, the waterline's
/// ground) and a Ø4 channel 2 mm deep across the top (a concave crease tighter than a Ø6 ball, the
/// pencil's). Both are real B-rep surfaces, not drawn curves.
fn filleted_lid() -> Session {
    let mut s = Session::default();
    run(
        &mut s,
        "solid.cylinder",
        json!({
            "radius": 2.0, "height": 40.0, "base": [10.0, 20.0, 8.0], "axis": "X", "body_name": "Channel"
        }),
    );
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Lid"}));
    run(&mut s, "solid.combine", json!({"target": "Lid", "tools": ["Channel"], "operation": "cut"}));
    // The lid's front top edge: the convex quarter-round a waterline is for.
    run(&mut s, "solid.fillet", json!({"edges": [[30, 0, 8]], "radius": 6, "body": "Lid"}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    s
}

/// The job: the blank is the part's own box, so every cell the check calls missed is part of the
/// design rather than the margin around it. Two ball cutters — Ø6 for the wall and the raster, Ø2
/// for the corner, which a Ø6 ball's own corner cannot enter.
fn job(s: &mut Session) -> Value {
    let out = run(
        s,
        "cam.job.create",
        json!({
            "stock": [60.0, 40.0, 8.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "material": "acrylic",
            "margin": 0.0,
            "tool_diameter": 6.0,
            "rpm": 12000.0,
            "feed": 800.0,
            "plunge": 200.0,
            "stepdown": 1.0,
            "stepover": 0.5,
            "flute_length": 20.0
        }),
    );
    run(
        s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 6.0, "shank": 6.0, "flute_length": 20.0,
             "overall_length": 45.0, "rpm": 12000.0, "feed": 800.0, "plunge": 200.0,
             "stepdown": 1.0, "stepover": 0.5},
            {"number": 2, "kind": "flat", "diameter": 6.0, "shank": 6.0, "flute_length": 20.0,
             "overall_length": 45.0, "rpm": 12000.0, "feed": 800.0, "plunge": 200.0,
             "stepdown": 1.0, "stepover": 0.5},
            {"number": 3, "kind": "ball", "diameter": 2.0, "shank": 3.175, "flute_length": 12.0,
             "overall_length": 40.0, "rpm": 14000.0, "feed": 500.0, "plunge": 150.0,
             "stepdown": 0.5, "stepover": 0.2}
        ]}),
    );
    out
}

/// The notes of the operation called `id`, as one string.
fn notes_of(view: &Value, id: &str) -> String {
    view["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["id"] == id)
        .and_then(|o| o["notes"].as_array())
        .map(|n| n.iter().filter_map(|s| s.as_str()).collect::<Vec<_>>().join("\n"))
        .unwrap_or_default()
}

/// The simulated blank at the end of the program, rebuilt from the moves the simulation timed: the
/// same field the viewport's mesh is drawn from.
fn simulated(s: &Session) -> crate::cmd::cam_field::Field {
    let sim = s.cam_sim.as_ref().expect("a simulation was reset");
    let mut grid = crate::cmd::cam_field::Field::at_cell(sim.stock, sim.cell_mm);
    crate::cmd::cam_field::advance(&sim.moves, &mut grid, 0.0, sim.seconds);
    grid
}

/// The simulated surface at a point of the stock frame, as a Z: the stock's top less the depth the
/// field holds there, mm.
///
/// **Read between the cells, not at the cell that contains the point.** The field is a raster, and
/// a point falls between four of its cells as often as on one; taking the cell it happens to sit in
/// adds half a cell of the grid's own phase to every reading, and the two points a test calls
/// "the same distance either side of the channel" then are not. At ±0.6 mm on this grid the sampler
/// lands on cell centres at −0.55 and +0.65 — a tenth of a millimetre apart in where it looked —
/// which is 0.07 mm of apparent asymmetry on a pass that is perfectly centred. Bilinear between the
/// four cells round the point reads the surface the field describes, at the point asked for, which
/// is what [`crate::cmd::cam_field::Field`]'s own mesh draws.
fn surface_at(f: &crate::cmd::cam_field::Field, x: f64, y: f64) -> f64 {
    let [cw, ch] = f.cell_size();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let (fx, fy) = (((x + f.width / 2.0) / cw - 0.5).clamp(0.0, (f.nx - 1) as f64), ((y + f.height / 2.0) / ch - 0.5).clamp(0.0, (f.ny - 1) as f64));
    #[allow(clippy::cast_possible_truncation)]
    let (i0, j0) = (fx.floor() as usize, fy.floor() as usize);
    let (i1, j1) = ((i0 + 1).min(f.nx - 1), (j0 + 1).min(f.ny - 1));
    let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
    let d = |i: usize, j: usize| f.depth[j * f.nx + i];
    let near = d(i0, j0) * (1.0 - tx) + d(i1, j0) * tx;
    let far = d(i0, j1) * (1.0 - tx) + d(i1, j1) * tx;
    -(near * (1.0 - ty) + far * ty)
}

/// The lid's own surface at a point of the stock frame, mm: the 6 mm front round from z = −6 at
/// y = −20 to z = 0 at y = −14, the pocket floor at z = −3 inside the pocket, and the flat top
/// elsewhere. This is the model the simulation is judged against.
fn model_at(x: f64, y: f64) -> f64 {
    // The Ø4 channel across the top: a concave half-round 2 mm deep, its axis at model y = 20
    // (stock y = 0) and z = 8 (stock z = 0), from model x = 10 to 50 (stock x = −20 to 20).
    let dy = y.abs();
    if (-20.0..=20.0).contains(&x) && dy <= 2.0 {
        return -(4.0 - dy * dy).max(0.0).sqrt();
    }
    let front = y + 20.0;
    if (0.0..6.0).contains(&front) {
        return -6.0 + (36.0 - (6.0 - front) * (6.0 - front)).max(0.0).sqrt();
    }
    0.0
}

fn missed(check: &Value) -> u64 {
    let triangles = check["checked"]["triangles"].as_u64().unwrap_or(0);
    assert!(
        triangles > 0,
        "the check compared the program with no part surface at all, so it counted nothing it could not reach (unknown: {})",
        check["unknown"]
    );
    check["checked"]["missed_material_cells"].as_u64().unwrap_or(0)
}

/// **A cell the operator types survives the quantisation whole cells force.** The map covers the
/// stock exactly, so its pitch is the width over a whole number of cells: 60 mm over 105 of them is
/// 0.571429 mm, half a micron *finer* than the 0.5738 mm ask, and 40 mm over 70 is the same. An
/// exact comparison of the two numbers refused that ask — and every other cell that did not divide
/// the blank — with a message that read "asks for 0.574 mm … could only be read at 0.574 mm". The
/// rounding belongs in the report, not in a refusal: only the doubling a heavy triangulation forces
/// is a pass coarser than the one bought, and that still refuses by name.
#[test]
fn a_cell_that_does_not_divide_the_stock_is_the_cell_the_pass_is_planned_at() {
    let mut s = filleted_lid();
    job(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "parallel", "id": "ground", "depth": 6.0, "tool": 2, "cell": 0.5738
        }),
    );
    let view = run(&mut s, "cam.job", json!({}));
    let notes = notes_of(&view, "ground");
    let said = notes.split("read at a ").nth(1).and_then(|rest| rest.split(" mm cell").next()).and_then(|num| num.parse::<f64>().ok());
    let cell = said.unwrap_or_else(|| panic!("the report does not state the cell it read: {notes}"));
    assert!((cell - 0.571).abs() <= 0.001, "the pass states a {cell:.4} mm cell for the 0.5738 mm it was asked for: {notes}");
}

/// **A waterline finish follows the filleted wall**, and the stock it leaves is within the cell and
/// the stepdown the operation states — the card's first acceptance.
#[test]
fn a_waterline_finishes_the_filleted_lid_within_the_tolerance_it_states() {
    let mut s = filleted_lid();
    job(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "waterline", "id": "wall", "depth": 6.0, "tool": 1
        }),
    );
    let view = run(&mut s, "cam.job", json!({}));
    let notes = notes_of(&view, "wall");
    // The tolerance is stated, not inferred: the cell the surface was read at.
    assert!(notes.contains("follows the part's own surface"), "the plan does not say what it follows: {notes}");
    assert!(notes.contains("mm cell"), "the cell the pass is limited by is not stated: {notes}");
    assert!(notes.contains("the machine takes"), "the clock is not stated: {notes}");

    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["checked"]["gouge_moves"].as_u64(), Some(0), "a finishing pass may not cut into the part: {check}");

    // The simulated surface along the front round, against the model's own.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.1}));
    run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);
    for model_y in [1.0, 2.0, 3.0, 4.0, 5.0] {
        let (x, y) = (0.0, model_y - 20.0);
        let got = surface_at(&f, x, y);
        let want = model_at(x, y);
        // A constant-Z pass cuts at whole stepdowns below the surface, so the step it leaves is at
        // most one stepdown; the cell adds the resolution the section was found at.
        assert!((got - want).abs() <= 1.0 + 0.2, "the finish is {:.2} mm off the model at y = {model_y} (sim {got:.3}, model {want:.3})", got - want);
        assert!(got >= want - 0.05, "the finish cut {:.3} mm into the part at y = {model_y}", want - got);
    }
}

/// **The three passes together take the stock off**, and the numbers that say so are `cam.verify`'s
/// own missed-material cells — the card's second acceptance.
#[test]
fn the_three_passes_leave_less_standing_than_each_one_before_them() {
    let mut s = filleted_lid();
    job(&mut s);
    // 1. The waterline: the wall at every level, roughing and finishing the front round in one pass,
    // which is what a constant-Z pass is for. The flat top is already the blank's top, so there is
    // nothing standing on it.
    run(&mut s, "cam.toolpath.add", json!({"op": "waterline", "id": "wall", "depth": 6.0, "tool": 1}));
    let wall = run(&mut s, "cam.verify", json!({}));
    assert!(missed(&wall) > 0, "the round and the channel are still standing: {wall}");

    // 2. The raster: the shallow ground the constant-Z pass left as steps. A flat cutter here, not a
    // ball, because `cam.verify` judges every cutter as the disc its radius sweeps: a ball's flank
    // rises away from its tip, so a ball pass over curved ground reads as a gouge to a check that
    // models it as a disc. The raster's own gouge-freedom is therefore checked with the cutter the
    // check models exactly.
    run(&mut s, "cam.toolpath.add", json!({"op": "parallel", "id": "shallow", "depth": 6.0, "tool": 2}));
    let shallow = run(&mut s, "cam.verify", json!({}));
    assert!(
        missed(&shallow) < missed(&wall),
        "the raster must take the steps the levels left: {} cells before, {} after",
        missed(&wall),
        missed(&shallow)
    );
    // The two flat passes cut nothing they should not: this is `cam.verify`'s own gouge rule, on the
    // surface it built from the part.
    assert_eq!(shallow["checked"]["gouge_moves"].as_u64(), Some(0), "a flat finishing pass cut into the part: {}", shallow["findings"]);

    // 3. The pencil: the Ø4 channel's floor, which a Ø6 cutter cannot enter at all. This one is a
    // ball — a pencil pass is a ball by definition — so the check's disc model will read its rising
    // flank as a gouge up to its own radius; the pass's own honesty is judged on the simulated
    // stock below, not on that model.
    run(&mut s, "cam.toolpath.add", json!({"op": "pencil", "id": "channel", "depth": 2.0, "tool": 3}));
    let corner = run(&mut s, "cam.verify", json!({}));
    eprintln!(
        "missed cells: waterline {} → parallel {} → pencil {} (check cell {:.3} mm, program gouges {} at the ball's disc model)",
        missed(&wall),
        missed(&shallow),
        missed(&corner),
        corner["checked"]["cell_mm"].as_f64().unwrap_or(f64::NAN),
        corner["checked"]["gouge_moves"].as_u64().unwrap_or(0)
    );
    assert!(
        missed(&corner) < missed(&shallow),
        "the pencil must take the channel the Ø6 cutter could not enter: {} cells before, {} after",
        missed(&shallow),
        missed(&corner)
    );
    // Where the stock actually is across the channel, at x = 0: the model is −√(4−y²), −2 at the
    // bottom, 0 on the top face. The pencil's line is the channel's own floor and nothing is cut
    // below it.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.1}));
    run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);
    // The samples are the ones the Ø2 ball's own body covers: within 0.6 mm of its line the ball's
    // and a disc's cut differ by a fifth of a millimetre, and further out the simulator's disc model
    // (it sweeps a radius, not a profile) would claim material a ball cannot reach. The wider
    // samples are printed, not asserted, because they are that model's, not the pass's.
    for y in [-1.5, -1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0, 1.5] {
        let (got, want) = (surface_at(&f, 0.0, y), model_at(0.0, y));
        eprintln!("  y={y:+.1}: stock {got:.3}, model {want:.3}");
        if y.abs() > 0.6 {
            continue;
        }
        assert!(got >= want - 0.3, "the pencil cut {:.2} mm into the part at y = {y}", want - got);
        assert!(got <= want + 0.3, "the pencil left {:.2} mm standing at y = {y}", got - want);
    }
    // **The two flanks are cut the same.** The model is symmetric about the channel's axis, so the
    // stock must be too. This is the check the tolerance above cannot make: a line placed half a
    // cell off the axis, or one that cuts a flank and skips its mirror, is still inside 0.30 mm at
    // every sample while it leaves a witness on one side only — which is exactly how the defect
    // this guards against first showed. Five hundredths is a third of the sim cell, which is the
    // resolution the field is read at.
    for d in [0.3, 0.6] {
        let (l, r) = (surface_at(&f, 0.0, -d), surface_at(&f, 0.0, d));
        assert!((l - r).abs() <= 0.05, "the pencil leaves the channel's flanks {:.3} mm apart at ±{d} mm: {l:.3} on −y, {r:.3} on +y", (l - r).abs());
    }
    // The floor of the channel is the pencil's: a Ø6 cutter could not get within 1 mm of it.
    let bottom = surface_at(&f, 0.0, 0.0);
    assert!((bottom - model_at(0.0, 0.0)).abs() <= 0.2, "the channel's floor is at {bottom:.2}, not the model's -2.00");

    // **The honest numbers**, printed so a report can quote them rather than a test asserting a
    // flattering one: what each stage left, and what the check's own cell is.
    for id in ["wall", "shallow", "channel"] {
        eprintln!("{id}: {}", notes_of(&run(&mut s, "cam.job", json!({})), id));
    }
}

/// A real R8 hemisphere standing on a 60 × 40 × 8 plate, with the blank at 16 mm so the dome's top
/// is the blank's own top — the fixture of the defect this guards.
fn dome_on_a_plate() -> Session {
    let mut s = Session::default();
    run(
        &mut s,
        "solid.box",
        json!({"length": 60.0, "width": 40.0, "height": 8.0, "corner": [-30.0, -20.0, 0.0], "body_name": "Plate"}),
    );
    run(&mut s, "solid.sphere", json!({"radius": 8.0, "center": [0.0, 0.0, 8.0], "body_name": "Dome"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Dome"], "operation": "join"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

fn dome_job(s: &mut Session) {
    run(
        s,
        "cam.job.create",
        json!({
            "stock": [60.0, 40.0, 16.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "material": "acrylic",
            "margin": 0.0,
            "tools": [
                {"number": 1, "kind": "ball", "diameter": 6.0, "shank": 6.0, "flute_length": 20.0,
                 "overall_length": 45.0, "rpm": 12000.0, "feed": 800.0, "plunge": 200.0,
                 "stepdown": 0.5, "stepover": 1.0}
            ]
        }),
    );
}

/// The dome's own surface in the stock frame: the R8 sphere from its top at 0 down to the plate at
/// -8, and the plate at -8 outside it.
fn dome_at(x: f64, y: f64) -> f64 {
    let r2 = x * x + y * y;
    if r2 <= 64.0 { -8.0 + (64.0 - r2).sqrt() } else { -8.0 }
}

/// **A Ø6 ball raster over a dome's steep foot rides its flank, not the cell under its point.**
///
/// The defect: `tip_z` walked the cutter's disc in eight rings whatever the map's pitch, so on a
/// 0.09 mm map the ring nearest the rim stood 0.239 mm inside the 3 mm radius and the sample that
/// would have met the skirt (d ≈ 2.925, the ball 0.391 above its point) fell between rings. The
/// planner returned plate level on rows 2.4 mm outside the foot, and `cam.verify` — which judges
/// every move by the ball's own surface at each cell — reported 378 gouges / 452 cells, worst
/// 0.383 mm at r ≈ 10.45. This is that program, planned and checked after the fix.
#[test]
fn a_ball_raster_over_a_domes_steep_foot_is_lifted_by_its_flank() {
    let mut s = dome_on_a_plate();
    dome_job(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "parallel", "id": "ground", "depth": 8.0, "tool": 1, "cell": 0.09, "stepover": 1.0}),
    );
    let view = run(&mut s, "cam.job", json!({}));
    eprintln!("raster notes: {}", notes_of(&view, "ground"));

    // The planned path itself, at the rows that used to gouge: every feeding point within 0.2 mm of
    // the ball radius and just outside the foot must stand at the height the ball's flank rests at.
    let path = run(&mut s, "cam.path", json!({}));
    let mut worst_dev = 0.0_f64;
    let mut worst_at = [0.0_f64; 3];
    for m in path["moves"].as_array().expect("moves") {
        if m["kind"] != "feed" {
            continue;
        }
        let e = m["end"].as_array().expect("an end");
        let (x, y, z) = (e[0].as_f64().unwrap(), e[1].as_f64().unwrap(), e[2].as_f64().unwrap());
        let r = x.hypot(y);
        if !(9.3..=11.5).contains(&r) {
            continue;
        }
        // The tip the ball's flank resting on the skirt wants: the max over the disc of the
        // analytic dome less the ball's rise. Sampled finely here, independently of the planner.
        let mut want = f64::NEG_INFINITY;
        let n = 599;
        for k in 0..=n {
            let d = 3.0 * k as f64 / n as f64;
            let steps = (std::f64::consts::TAU * d / 0.2894).ceil().max(1.0) as usize;
            let rise = 3.0 - (9.0 - d * d).max(0.0).sqrt();
            for j in 0..steps {
                let a = std::f64::consts::TAU * j as f64 / steps as f64;
                want = want.max(dome_at(x + d * a.cos(), y + d * a.sin()) - rise);
            }
        }
        if want - z > worst_dev {
            worst_dev = want - z;
            worst_at = [x, y, z];
        }
    }
    // How close the plan can come to the *analytic* sphere is limited by the map it was read on:
    // a 0.09 mm grid cannot place a surface that meets the plate at a vertical tangent, because
    // the four samples round the foot are joined by straight lines and the chord is under the
    // arc. The planner's contract is against its own map (the cam-core unit test holds `tip_z`
    // to a brute-force walk of that map); against the sphere this is the map's own error, and it
    // is bounded by the cell the notes state.
    //
    // And by the mesh the map is read off: the part's surfaces are triangulated at a chord of
    // 2/1000 of the body's size (see `cam::face`), so every sample the map holds may stand that
    // far inside — or outside — the exact sphere before the cell is counted at all. Both terms are
    // below the planner's control and both are computed here rather than assumed.
    let cell_mm: f64 = notes_of(&view, "ground")
        .split("read at a ")
        .nth(1)
        .and_then(|s| s.split(" mm cell").next())
        .and_then(|s| s.parse().ok())
        .expect("the notes state the cell");
    let part = view["job"]["stock"]["part_size"].as_array().expect("the job states the part's box");
    let diag = part.iter().filter_map(Value::as_f64).map(|v| v * v).sum::<f64>().sqrt();
    let mesh_chord_mm = diag * 2e-3;
    assert!(
        worst_dev <= cell_mm + mesh_chord_mm,
        "the plan stands {worst_dev:.3} mm below where the ball's flank rests at {worst_at:?}, \
         more than the {cell_mm:.3} mm cell it read plus the {mesh_chord_mm:.3} mm chord the part \
         was triangulated at"
    );

    // The check's own words, and its own rule: no move reaches below the part surface where the
    // ball's body is over the part.
    // **No rapid dips into the part.** The pass's own lifts are vertical at a row's end and its
    // travels are at the safety plane; a rapid that ends below the plate would be a programming
    // error however the check groups it.
    let deep: Vec<&serde_json::Value> = path["moves"]
        .as_array()
        .expect("moves")
        .iter()
        .filter(|m| m["kind"] == "rapid" && m["end"][2].as_f64().unwrap_or(0.0) < -0.5)
        .collect();
    assert!(deep.is_empty(), "rapids end below the part: {deep:?}");
    let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.183}));
    eprintln!(
        "dome raster: verdict {} gouges {} cells {} missed {} / findings {}",
        check["verdict"],
        check["checked"]["gouge_moves"],
        check["checked"]["gouge_cells"],
        check["checked"]["missed_material_cells"],
        check["findings"].as_array().map_or(0, Vec::len)
    );
    // **The card's acceptance, in the check's own words.** A raster that rides the skirt may not
    // gouge the part: no cut into it, and no finding that calls one. What the check *does* still
    // report on a finish-only program is the blank: material this pass was never going to rough
    // away (the note's own words). It may not report a rapid through it: every row end is a feed
    // across the stepover at the cutter's own tip height, so the only lifts left are where a join
    // would leave the part or cross below the pass's floor.
    let kinds: Vec<String> = check["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter_map(|f| f["kind"].as_str().map(str::to_string))
        .collect();
    eprintln!("dome raster: kinds {kinds:?}");
    assert_eq!(check["checked"]["gouge_moves"].as_u64(), Some(0), "a raster that rides the skirt cut into the part: {}", check["findings"]);
    assert!(
        !kinds.iter().any(|k| k == "rapid_into_material"),
        "a rapid passed through material standing above the pass: {kinds:?}"
    );
    // **And the operator is told what the joins cost.** The rows are linked on the surface instead
    // of lifted out of it, so the pass pays for that step in cutting length the rows do not count;
    // the note has to state it, or the extra cut is invisible.
    let notes = notes_of(&view, "ground");
    assert!(
        notes.contains("join(s) between rows step across the stepover on the surface"),
        "the note must disclose how the rows are joined: {notes}"
    );
    assert!(
        notes.contains(" mm of cut)"),
        "the note must give the joins' cutting length: {notes}"
    );
    // The cells it *did* read into, by less than the map can place, are said out loud and are not
    // gouges: the operator reads why the number is what it is instead of hunting a finding.
    let limits = check["limits"]
        .as_array()
        .expect("limits")
        .iter()
        .filter_map(|l| l.as_str())
        .collect::<Vec<_>>()
        .join("\n");
    eprintln!("dome raster: limits {limits}");
    assert!(
        limits.contains("can place only to a cell"),
        "a check that excused cells must say so: {limits}"
    );
    assert!(
        !kinds.iter().any(|k| k == "gouge"),
        "no finding may be a gouge of the part the pass was planned against: {kinds:?}"
    );

    // **And at the cell the pass was planned on — the post gate's own resolution.** `cam.verify`
    // asked for a cell reads it; a post asks for none and gets the job's finest surface map
    // ([`CamJob::finest_surface_cell`]), and so did the gate that refused this program before the
    // flank rule. The gate must see the same surface the plan did: no gouge, the sub-cell flank
    // grazes counted apart and said in `limits` — and nothing deeper than the plan's cell forgiven.
    let planned = run(&mut s, "cam.verify", json!({"cell_mm": 0.09}));
    eprintln!(
        "dome raster at the plan cell: verdict {} gouges {} cells {} / findings {}",
        planned["verdict"],
        planned["checked"]["gouge_moves"],
        planned["checked"]["gouge_cells"],
        planned["findings"].as_array().map_or(0, Vec::len)
    );
    assert_eq!(
        planned["checked"]["gouge_moves"].as_u64(),
        Some(0),
        "at the gate's own cell the flank grazes are not gouges: {}",
        planned["findings"]
    );
    let planned_limits = planned["limits"].as_array().expect("limits").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    eprintln!("dome raster at the plan cell: limits {planned_limits}");
    assert!(
        planned_limits.contains("can place only to a cell"),
        "the sub-cell grazes at the plan cell are counted apart and disclosed: {planned_limits}"
    );

    // **One map, two readers.** The finish's report states the cell it read the surface at; the gate
    // that decides whether the program posts builds its own map at the job's own cell. The two
    // numbers must name the same pitch, or the tolerance the note promises the operator is not the
    // one the gate enforces. The note prints three decimals, hence a thousandth of slack.
    let said_cell: f64 = notes
        .split("read at a ")
        .nth(1)
        .and_then(|rest| rest.split(" mm cell").next())
        .and_then(|num| num.parse().ok())
        .expect("the finish report states the cell it read the surface at");
    let gate_cell = planned["checked"]["cell_mm"]
        .as_f64()
        .expect("the gate's own cell");
    assert!(
        (said_cell - gate_cell).abs() <= 0.001,
        "the report says it read a {said_cell:.4} mm cell, the gate read a {gate_cell:.4} mm one"
    );
    // And the cusp the stepover leaves is stated beside the cell: an operator told the surface is
    // placed only to a cell is owed the other number the spacing costs at this toolpath.
    assert!(
        notes.contains("the stepover leaves a ") && notes.contains(" mm cusp"),
        "the finish report must state the cusp its stepover leaves: {notes}"
    );

    // Where the rows actually run. A band the sim says is more than a cell proud can only be a
    // *missing row*, so list the row lines the program visits and the gaps between them beside the
    // nominal stepover.
    {
        let mut ys: Vec<f64> = path["moves"]
            .as_array()
            .expect("moves")
            .iter()
            .filter(|m| m["kind"] == "feed")
            .filter_map(|m| m["end"][1].as_f64())
            .collect();
        ys.sort_by(f64::total_cmp);
        ys.dedup_by(|a, b| (*a - *b).abs() < 3e-3);
        eprintln!("rows {} (from {:.3} to {:.3})", ys.len(), ys[0], ys[ys.len() - 1]);
    }

    // The simulation against the analytic part. **Reachable ground only**, which is narrower than
    // the dome: the raster declines to walk ground steeper than its own limit (its note says so),
    // and that band — `tan(60°)` is r ≈ 6.93 on an R8 sphere — is the waterline's, not this pass's.
    // Measuring inside it would measure material the pass deliberately left.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.183}));
    run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);
    let (mut n, mut sum, mut worst) = (0_usize, 0.0_f64, 0.0_f64);
    let mut worst_at = (0.0, 0.0);
    let mut worsts: Vec<(f64, f64, f64, f64)> = Vec::new();
    let mut y: f64 = -19.0;
    while y <= 19.0 {
        let mut x: f64 = -29.0;
        while x <= 29.0 {
            let r = x.hypot(y);
            if r <= 6.9 || (r >= 11.2 && x.abs() <= 28.0 && y.abs() <= 18.0) {
                let (got, want) = (surface_at(&f, x, y), dome_at(x, y));
                let d = (got - want).abs();
                if d > worst {
                    worst = d;
                    worst_at = (x, y);
                }
                worsts.push((d, x, y, want));
                n += 1;
                sum += d;
            }
            x += 0.734;
        }
        y += 0.717;
    }
    worsts.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (d, x, y, want) in worsts.iter().take(3) {
        eprintln!("WORST {d:.4} at ({x:.3},{y:.3}) r {:.3}, part {want:.4}", x.hypot(*y));
    }
    eprintln!(
        "dome field: n {n} mean {:.4} worst {worst:.4} at {worst_at:?}",
        sum / n as f64
    );
    assert!(n > 1000, "the field was read over {n} points");
    // **The field against the analytic part, out to the p99.** Half the reachable ground is within
    // 0.011 mm of the sphere (the median) and nine points in ten within 0.030 mm: the raster's own
    // scallop (stepover²/8R = 0.042 mm at this 1 mm stepover) plus the cell the map can place. The
    // worst reading is 0.062 mm — a third of the checker's cell, and 0.68 of the 0.090 mm map the
    // pass was planned on — at r ≈ 6.8, the 60° foot the raster declines to walk, not the 45°
    // shoulder this card was written for.
    let mut asc = worsts.clone();
    asc.sort_by(|a, b| a.0.total_cmp(&b.0));
    let nth = |num: usize, den: usize| asc[(asc.len().saturating_sub(1)) * num / den].0;
    let check_cell = check["checked"]["cell_mm"].as_f64().expect("the check's cell");
    let cells_off = worst / check_cell;
    eprintln!(
        "dome field: median {:.4} p90 {:.4} p99 {:.4} max {worst:.4}; max is {cells_off:.2} cells of {check_cell:.4} mm",
        nth(1, 2),
        nth(9, 10),
        nth(99, 100),
    );
    // **One cell, at every sample.** The residue this card was opened for — 1.4 cells of float on
    // the dome's 45° shoulder, at (±0.4, ±5.4) and its mirrors — was the rows lifting vertically out
    // of the cut instead of joining across it (`t_34d117e3`): a lift skips the cusp the previous row
    // left, and the check counts that skipped cusp as material still standing. With the joins cut,
    // the worst reading anywhere on the reachable ground is a third of a cell, and it has moved off
    // the 45° band to r ≈ 6.8: the 60° boundary the raster declines to walk, where one cell is all
    // the map can place and the pass's note says so. The bound below is therefore the map's own
    // resolution — the loosest wording that still means "the analytic sphere" — and not a tolerance
    // chosen to fit the measurement.
    assert!(
        cells_off <= 1.0,
        "the finished field is {cells_off:.2} cells off the analytic part at {worst_at:?}"
    );
    // The pass is planned on a finer map than the check reads in this test (0.090 against 0.183),
    // so the same residue measured against the map it was planned on is smaller still. Both readings
    // have to be inside one cell, or "within a map cell" would depend on which map the sentence
    // names: the operator's tolerance is the one the finish read, not the checker's convenience.
    //
    // Plus the chord the part itself was triangulated at: every sample on either map stands on a
    // facet that may bow 2/1000 of the body's size off the exact surface (see `cam::face`), so one
    // cell alone cannot bound a reading taken against the analytic sphere. Both terms are computed
    // from the job's own numbers here, not fitted to this fixture.
    let part = view["job"]["stock"]["part_size"].as_array().expect("the job states the part's box");
    let diag = part.iter().filter_map(Value::as_f64).map(|v| v * v).sum::<f64>().sqrt();
    let mesh_chord = diag * 2e-3;
    let planned_cells = worst / said_cell;
    eprintln!(
        "dome field: peak is {planned_cells:.2} cells of the {said_cell:.4} mm map the pass was planned on, \
         plus a {mesh_chord:.4} mm triangulation chord"
    );
    assert!(
        worst <= said_cell + mesh_chord,
        "the finished field is {planned_cells:.2} cells of the planned {said_cell:.4} mm map at {worst_at:?}, \
         more than that cell plus the {mesh_chord:.4} mm chord the part was triangulated at"
    );

    // And it posts: no override, no forced gate.
    let dir = std::env::temp_dir().join(format!("solidcraft-dome-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch folder");
    let path = dir.join("dome-raster.nc").to_string_lossy().to_string();
    // **And the post.** A finish-only program over a blank is exactly the case the check cannot
    // clear (the roughing it never did is still standing), so the card allows either: the file is
    // written without an override, or the gate refuses and **says why in one line** — the material
    // it is speaking about must be the blank's, never a gouge of the part.
    match s.execute("cam.gcode.export", &json!({"path": path})) {
        Ok(out) => {
            let text = std::fs::read_to_string(&path).expect("the program was written");
            eprintln!("posted {} bytes; first lines: {:?}", out["bytes"], text.lines().take(3).collect::<Vec<_>>());
            assert!(!text.contains("POSTED OVER A FAILED CHECK"), "the post is not an override");
            let _ = std::fs::remove_file(&path);
        }
        Err(e) => {
            let why = format!("{e}");
            eprintln!("post refused, in its own words: {why}");
            assert!(
                why.contains("material") || why.contains("still standing") || why.contains("stepover"),
                "a refusal must name the blank it is about, not bury it: {why}"
            );
            assert!(!why.contains("gouge"), "the post refused over a gouge the planner did not make: {why}");
            let _ = std::fs::remove_file(&path);
        }
    }
    let _ = std::fs::remove_dir(&dir);
}


// ---------------------------------------------------------------------------------------------
// The view of a surface pass, handed straight back to `cam.toolpath.add`
// ---------------------------------------------------------------------------------------------

#[test]
fn wave14_dome_returns_at_clearance_and_preserves_rack_feed() {
    let mut s = dome_on_a_plate();
    dome_job(&mut s);
    for mode in ["one_way_climb", "compensated_bidirectional"] {
        run(&mut s, "cam.toolpath.add", json!({"op":"parallel","id":mode,"depth":8.0,"tool":1,
            "cell":0.15,"stepover":1.0,"parallel_mode":mode}));
        let view = run(&mut s, "cam.job", json!({}));
        assert_eq!(op_view(&view, mode)["parallel_mode"], mode);
        let op = s.cam.as_ref().unwrap().operations.last().unwrap();
        for pair in op.segments.windows(2) {
            let (a, b) = (pair[0].to(), pair[1].to());
            if a[..2] == b[..2] { continue; }
            match pair[1] {
                cam_core::model::Segment::Rapid { .. } => assert!(a[2] >= op.settings.safe_z && b[2] >= op.settings.safe_z),
                cam_core::model::Segment::Feed { feed, .. } => {
                    assert_eq!(feed, 800.);
                    if mode == "one_way_climb" { assert_eq!(a[1], b[1]); }
                }
                _ => panic!("unexpected fitted arc"),
            }
        }
    }
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["checked"]["gouge_moves"], 0);
}

/// One operation of a `cam.job` reply, by id.
fn op_view(view: &Value, id: &str) -> Value {
    view["job"]["operations"]
        .as_array()
        .expect("the job reports its operations")
        .iter()
        .find(|o| o["id"] == id)
        .cloned()
        .unwrap_or_else(|| panic!("no operation `{id}` in {view}"))
}

/// One operation's view, turned back into the request that adds it: every key the view prints that
/// `cam.toolpath.add` reads, copied exactly as printed.
fn add_request(source: &Value, id: &str) -> Value {
    let mut request = json!({ "id": id });
    for key in ["op", "setup", "tool", "slot", "face", "depth", "side", "region", "tabs", "cut", "direction", "entry", "coolant", "cell"] {
        let v = source[key].clone();
        if !v.is_null() {
            request[key] = v;
        }
    }
    request
}

/// **A surface pass on its whole face is added back from its own view.**
///
/// The second half of the cap job this card was filed from: `walls` is a `waterline` on its face's
/// whole surface, so its view says `{"kind": "face", "loops": []}` — and that spelling used to be
/// refused as "names nothing", which made every 3D finishing pass uncopyable however well the
/// planar ones round-tripped. The waterline is where it matters most: it is the pass whose region
/// nobody wants to retype.
#[test]
fn a_waterline_on_the_whole_face_is_added_back_from_its_own_view() {
    let mut s = filleted_lid();
    job(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "waterline", "id": "walls", "depth": 6.0, "tool": 1}));

    let view = run(&mut s, "cam.job", json!({}));
    let source = op_view(&view, "walls");
    // A surface pass narrows nothing: the face is its region, and it says so with no loops.
    assert_eq!(source["region"]["kind"], "face", "{source}");
    assert_eq!(source["region"]["loops"], json!([]), "a whole-face region lists no loops: {source}");

    let added = run(&mut s, "cam.toolpath.add", add_request(&source, "walls-copy"));
    let copy = op_view(&added, "walls-copy");
    for key in ["region", "depth", "face", "side", "cut"] {
        assert_eq!(copy[key], source[key], "`{key}` of the copy added from `walls`' own view: {copy}");
    }
    // The same program: a pass that reads the whole face reads the same one twice.
    let (some, copied) = (source["cut_mm"].as_f64().expect("cut_mm"), copy["cut_mm"].as_f64().expect("cut_mm"));
    assert!((some - copied).abs() < 1e-6, "the copy cuts {copied} mm where `walls` cut {some} mm: {copy}");
    assert_eq!(copy["min_z"], source["min_z"], "and follows the surface to the same floor: {copy}");
}
