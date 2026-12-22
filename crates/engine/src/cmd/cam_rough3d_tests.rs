//! **3D roughing: Z levels stepped down through the part's own surface.**
//!
//! The relief on the bench is a **dome standing on a plate**: a 60 × 40 × 8 plate with a
//! Ø16 hemisphere on top, 66 mm square-ish of blank around a 8 mm rise. It is the shape the
//! finishing passes are written for and the one this pass exists to make safe for them: before it,
//! the first waterline or parallel pass meets a wall of material as tall as the dome.
//!
//! What the tests hold the engine to:
//!
//! * the pass is **planned off the map the finishing passes read** — one height map, one cell — and
//!   reports its levels, its cut and the material its cutter cannot enter;
//! * the simulated blank after it is a **staircase**: never below the part's own surface (no gouge),
//!   never more than one axial step above it, and the plate ring cleared to its floor with the
//!   allowance it was asked to leave;
//! * `cam.verify` finds no cutting move inside the part.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// The relief: a 60 × 40 × 8 plate with a Ø16 hemisphere on top of it — a dome 8 mm proud of its
/// own base, which is what a level-set roughing has to terrace.
fn relief() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Relief"}));
    run(
        &mut s,
        "solid.sphere",
        json!({
            "center": [30.0, 20.0, 8.0], "radius": 8.0, "body_name": "Dome"
        }),
    );
    run(&mut s, "solid.combine", json!({"target": "Relief", "tools": ["Dome"], "operation": "union"}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    s
}

/// The job: the blank is the relief's own box, so every cell the check measures is design.
fn job(s: &mut Session) -> Value {
    run(
        s,
        "cam.job.create",
        json!({
            "stock": [60.0, 40.0, 16.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "material": "aluminum_6061",
            "margin": 0.0,
            "tool_diameter": 3.175,
            "rpm": 12000.0,
            "feed": 620.0,
            "plunge": 160.0,
            "stepdown": 2.0,
            "stepover": 1.2,
            "flute_length": 12.0
        }),
    );
    run(
        s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 12.0,
             "overall_length": 40.0, "rpm": 12000.0, "feed": 620.0, "plunge": 160.0,
             "stepdown": 2.0, "stepover": 1.2}
        ]}),
    )
}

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

/// The simulated blank at the end of the program: the same field the viewport draws.
fn simulated(s: &Session) -> crate::cmd::cam_field::Field {
    let sim = s.cam_sim.as_ref().expect("a simulation was reset");
    let mut grid = crate::cmd::cam_field::Field::at_cell(sim.stock, sim.cell_mm);
    crate::cmd::cam_field::advance(&sim.moves, &mut grid, 0.0, sim.seconds);
    grid
}

/// The simulated surface at a point of the stock frame, as a Z, bilinear between the four cells
/// round it — the reading the field's own mesh draws (see the finish tests for why not one cell).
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

/// The relief's own surface at a point of the stock frame: the dome (pole at the stock's top,
/// its foot on the plate at z = −8) inside r = 8, and the plate's face outside it.
fn part_at(x: f64, y: f64) -> f64 {
    let r2 = x * x + y * y;
    if r2 <= 64.0 { -8.0 + (64.0 - r2).max(0.0).sqrt() } else { -8.0 }
}

/// A greyscale picture of the field, when the operator asks for one: the same numbers, drawn, so a
/// human can look at the staircase instead of reading a height field. White is the untouched top of
/// the blank and black is the deepest cut, scaled to the deepest cell so a relief reads as relief.
fn dump(f: &crate::cmd::cam_field::Field, path: &str) {
    let span = f.deepest().max(1e-3);
    let mut out = format!("P5\n{} {}\n255\n", f.nx, f.ny).into_bytes();
    for j in (0..f.ny).rev() {
        for i in 0..f.nx {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let shade = (255.0 * (1.0 - (f.depth[j * f.nx + i] / span).clamp(0.0, 1.0))) as u8;
            out.push(shade);
        }
    }
    std::fs::write(path, out).expect("write the field picture");
}

/// **A relief is roughed in levels off the part's own map, and what it leaves is a staircase.**
/// The reported numbers say how many levels ran and how long the cut is; the simulated stock says
/// the material is gone above every level that passed, no cut reached the part, and the ground the
/// dome stands on is cleared to its floor with the allowance the pass was given.
#[test]
fn a_rough3d_pass_steps_down_the_dome_and_leaves_a_staircase_of_terraces() {
    let mut s = relief();
    job(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "rough3d", "id": "bulk", "depth": 8.0, "tool": 1, "cell": 0.15,
            "stock_to_leave": 0.2, "stepdown": 1.5
        }),
    );
    let view = run(&mut s, "cam.job", json!({}));
    let notes = notes_of(&view, "bulk");
    // **What the pass is, in numbers a caller can check.** Its levels, the cell its map was read
    // at, the depth it reached and the allowance it left — never "finished".
    assert!(notes.contains("level-set roughing"), "the plan does not say what it is: {notes}");
    assert!(notes.contains("level(s) stepped down"), "the level count is not stated: {notes}");
    assert!(notes.contains("0.150 mm cell"), "the cell is not stated: {notes}");
    // **Six levels of 1.5 mm down to -7.8**: the operator's stepdown is the terrace height, and a
    // pass that fell back to the crate's 2 × diameter rule would say two here.
    assert!(notes.contains("6 level(s) stepped down"), "the terrace height was not followed: {notes}");
    assert!(notes.contains("0.200 mm is left standing"), "the allowance is not stated: {notes}");
    assert!(notes.contains("the machine takes"), "the clock is not stated: {notes}");

    let verify = run(&mut s, "cam.verify", json!({}));
    assert!(verify["checked"]["triangles"].as_u64().unwrap_or(0) > 0, "no part surface was read: {verify}");
    assert_eq!(verify["checked"]["gouge_moves"].as_u64(), Some(0), "a roughing pass may not cut into the part: {verify}");

    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.12}));
    let state = run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);
    if let Some(path) = std::env::var_os("SC_ROUGH3D_PGM") {
        // The numbers behind the picture, so a handoff can quote the report it looked at.
        eprintln!("--- bulk notes ---\n{notes}");
        eprintln!("--- sim ---\n{state}");
        dump(&f, &path.to_string_lossy());
    }

    // **The plate ring is cleared to its floor**, less the allowance the pass was asked to leave.
    for (x, y) in [(22.0, 0.0), (-22.0, 0.0), (0.0, 15.0), (15.0, 12.0)] {
        let got = surface_at(&f, x, y);
        assert!(
            (got + 7.8).abs() <= 0.25,
            "the ground at ({x}, {y}) is {got:.3} mm, and the blank there is stock down to the \
             floor less 0.2: report {state}"
        );
    }
    // **Nothing reached the dome's own pole**, which stands at the stock's top.
    let pole = surface_at(&f, 0.0, 0.0);
    assert!(pole >= -0.15, "the roughing took {:.3} mm off the dome's pole", -pole);

    // **The staircase.** Between the pole and the plate the ground steps down level by level: never
    // below the design surface (a gouge), and never more than the allowance plus one axial step
    // above it — the allowance is material this pass promised the finish, and the step is the
    // level above's floor where that level could not reach. A pass that skipped a level would leave
    // a wall taller than both.
    let step = 1.5_f64;
    let allowance = 0.2_f64;
    // Two ways a sample can stand higher than the cut really left it, neither of them a skipped
    // level: the read is bilinear across a cell, so a sample within a cell of a 1.5 mm cliff sees
    // part of the terrace above it; and the part's own surface is triangulated at a chord of
    // 2/1000 of the body's size, so `part_at` (the analytic surface) and the surface the planner
    // read may differ by that chord under every sample. Both measured, not assumed.
    let part = view["job"]["stock"]["part_size"].as_array().expect("the job states the part's box");
    let diag = part.iter().filter_map(Value::as_f64).map(|v| v * v).sum::<f64>().sqrt();
    let cell = 0.12_f64;
    let mesh_chord = diag * 2e-3;
    let mut last = 0.0_f64;
    // Radii picked mid-terrace, not on a terrace edge: the field is bilinear, so a sample within a
    // cell of a 1.5 mm cliff reads part-way down it and is a statement about the cell, not the cut.
    for r in [0.5, 2.0, 3.5, 5.4, 6.5, 7.5, 8.5, 12.0] {
        let got = surface_at(&f, r, 0.0);
        let want = part_at(r, 0.0);
        assert!(got >= want - 0.15, "at r = {r} the pass cut {:.3} mm into the part ({got:.3} against {want:.3})", want - got);
        assert!(
            got <= want + allowance + step + cell + mesh_chord,
            "at r = {r} the stock stands {:.3} mm above the part — more than the allowance, one \
             axial step, a cell of the read and the chord the part was triangulated at ({mesh_chord:.3} mm), \
             so a level was not cut",
            got - want
        );
        assert!(got <= last + 0.2, "the terraces are not descending from the pole: {got:.3} at r = {r} above {last:.3}");
        last = got;
    }
    // **The terraces are the levels, not a smoothed slope.** Each of these radii is well inside the
    // band a level's own region covers, and the ground there must be that level's floor: -1.5 at
    // r = 5.8, -3.0 at 7.0, -4.5 at 7.65 (the bands run 5.1–6.4, 6.6–7.3, 7.5–7.8 measured on the
    // simulated field). If the pass cleared the whole relief in fewer levels, or let one level cut
    // another level's ground, these are the numbers that move.
    for (r, z) in [(5.8, -1.5), (7.0, -3.0), (7.65, -4.5)] {
        let got = surface_at(&f, r, 0.0);
        assert!((got - z).abs() <= 0.12, "at r = {r} the terrace is at {got:.3} mm and level {z} planned a floor there");
    }
    // The blank was really cut: a pass that planned air would leave the field untouched.
    let removed = state["removed_pct"].as_f64().unwrap_or(0.0);
    assert!(removed > 40.0, "only {removed} % of the blank came off on a relief this size: {state}");
}

/// **The refusals are the engine's, in the engine's words.** A `rough3d` pass is a surface pass, so
/// it takes no region; and its numbers are held where every operation's are.
#[test]
fn a_rough3d_pass_refuses_a_region_and_a_full_width_bite_by_name() {
    let mut s = relief();
    job(&mut s);
    let region = s.execute(
        "cam.toolpath.add",
        &json!({
            "op": "rough3d", "id": "bulk", "depth": 8.0, "tool": 1,
            "region": {"polygon": [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]]}
        }),
    );
    let said = region.expect_err("a relief pass takes no region").to_string();
    assert!(said.contains("region"), "{said}");

    let full = s.execute("cam.toolpath.add", &json!({"op": "rough3d", "id": "bulk", "depth": 8.0, "tool": 1, "stepover": 4.0}));
    let said = full.expect_err("a full-width bite is not a roughing pass").to_string();
    assert!(said.contains("4") && said.contains("3.175"), "the cutter's own size is not named: {said}");
}

#[test]
fn wave17_rough3d_controls_round_trip_and_verify_on_live_stock() {
    let mut s = relief();
    job(&mut s);
    let original = solidcraft_doc::cam::CamOperation::default();
    let old = serde_json::to_value(&original).unwrap();
    for key in ["step_up_mm", "rest_3d", "residual_tolerance_mm", "clip_shelves"] {
        assert!(old.get(key).is_none());
    }
    let mut op = json!({
        "op": "rough3d", "id": "shelves", "depth": 8., "tool": 1, "cell": 0.15,
        "stock_to_leave": 0.2, "stepdown": 2., "rest_3d": true,
        "step_up_mm": -1., "residual_tolerance_mm": 0.02
    });
    assert!(s.execute("cam.toolpath.add", &op).is_err());
    op["step_up_mm"] = json!(1.);
    run(&mut s, "cam.toolpath.add", op);
    let view = run(&mut s, "cam.job", json!({}));
    let row = &view["job"]["operations"][0];
    assert_eq!(row["rest_3d"], true);
    assert_eq!(row["step_up_mm"], 1.);
    assert_eq!(row["residual_tolerance_mm"], 0.02);
    assert!(notes_of(&view, "shelves").contains("ascending intermediate"));
    let check = run(&mut s, "cam.verify", json!({}));
    for key in ["gouge_moves", "clearance_moves", "fixture_moves", "obstacle_moves"] {
        assert_eq!(check["checked"][key], 0, "{key}");
    }
}

#[test]
fn wave18_automatic_relief_roughing_and_steep_finish() {
    let mut s = relief();
    job(&mut s);
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 12.,
             "overall_length": 40., "rpm": 12000., "feed": 620., "plunge": 160., "stepdown": 1., "stepover": 0.5},
            {"number": 5, "kind": "ball", "diameter": 2., "shank": 3.175, "flute_length": 12.,
             "overall_length": 40., "rpm": 12000., "feed": 500., "plunge": 160., "stepdown": 0.3, "stepover": 0.25}
        ]}),
    );
    let plan = run(&mut s, "cam.plan", json!({"setup":0}));
    let ops = plan["ops"].as_array().unwrap();
    let kinds: Vec<_> = ops.iter().map(|op| op["kind"].as_str().unwrap()).collect();
    for kind in ["rough3d", "waterline", "parallel"] {
        assert!(kinds.contains(&kind), "{kinds:?} {}", plan["warnings"]);
    }
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let row = job["job"]["operations"].as_array().unwrap().iter().find(|r| r["kind"] == "rough3d" || r["op"] == "rough3d").unwrap();
    assert_eq!(row["step_up_mm"], 0.5);
    assert_eq!(row["rest_3d"], true);
}

#[test]
fn wave18_short_flute_cannot_enter_uncleared_relief() {
    let mut s = relief();
    job(&mut s);
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 5, "kind": "ball", "diameter": 2., "shank": 3.175, "flute_length": 2.,
             "overall_length": 40., "rpm": 12000., "feed": 500., "plunge": 160., "stepdown": 0.3, "stepover": 0.25}
        ]}),
    );
    // The target is deep enough, but there is still a blank around the
    // dome. An unlimited reach would drive the unfluted shaft into it.
    run(&mut s, "cam.toolpath.add", json!({"op":"parallel", "tool":5, "depth":8., "rest_3d":true}));
    let view = run(&mut s, "cam.job", json!({}));
    let bottom = view["job"]["operations"][0]["min_z"].as_f64().unwrap();
    assert!((-2.0..-0.5).contains(&bottom), "lowest tip {bottom}");
}
