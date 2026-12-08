//! Deburring in the Manufacture panel: the chip, the rims the cut left, the break and the bit.
//!
//! `t_8d154237` put the machining half in — `cam.edges` reads the rims a cut leaves, `cam.toolpath.add
//! {op: "deburr", width}` plans a contoured pass over them at the depth the cutter's own flank
//! gives, and `cam.verify` measures the bevel on the simulated stock. None of it was reachable from
//! the panel: the job in the evidence screenshot carried an operation called `break` at z −0.25
//! that no chip on the form could produce.
//!
//! What these tests hold is the other half: that an operator can ask for a deburr at all — the
//! chip, the **edge picker** fed by `cam.edges`, the bit whose flank makes the bevel, and the
//! number the operation states — that the row prints the break the plan made, that the picture in
//! the Simulate panel is the bevel and not a square notch, and that a break past what the bit's
//! flank reaches comes back as `cam.verify`'s `edge_left` finding on the POST card in the warning
//! colour.
//!
//! They live beside `manufacture_lettering_tests` because they drive the panel's form rather than
//! the frame: nothing here reads a pixel, and none of it changes when the camera does.

use super::*;

/// The point a handle was drawn at last frame, or `None` when the frame did not draw it.
fn handle_at(h: &mut crate::scenario::Harness, name: &str) -> Option<[f64; 2]> {
    let reply = h.call("ui.handles", json!({ "prefix": "manufacture:" }));
    let list = reply.get("result").cloned().unwrap_or(reply);
    list.as_array().and_then(|a| a.iter().find(|r| r["name"] == json!(name))).map(|r| [r["x"].as_f64().expect("x"), r["y"].as_f64().expect("y")])
}

fn click_handle(h: &mut crate::scenario::Harness, name: &str) {
    let p = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}`"));
    h.call("ui.move", json!({ "x": p[0], "y": p[1] }));
    h.frames(1);
    let p = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}` after moving onto it"));
    h.call("ui.click", json!({ "x": p[0], "y": p[1] }));
    h.frames(3);
}

/// Type into a panel field the way a person does: click it, select all, type, press Enter.
fn type_handle(h: &mut crate::scenario::Harness, name: &str, text: &str) {
    click_handle(h, name);
    h.call("ui.key", json!({ "key": "A", "ctrl": true }));
    h.frames(1);
    h.call("ui.text", json!({ "text": text }));
    h.frames(1);
    h.call("ui.key", json!({ "key": "Enter" }));
    h.frames(3);
}

/// Wheel the panel until a handle is inside the window. An operation's card sits below the
/// hand-built form, and a handle that exists below the fold is a click at a point the window does
/// not have.
fn scroll_to(h: &mut crate::scenario::Harness, name: &str) {
    const TOP: f64 = 70.0;
    const BOTTOM: f64 = 1340.0;
    for _ in 0..80 {
        let [x, y] = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}`"));
        if (TOP..BOTTOM).contains(&y) {
            return;
        }
        let delta = if y >= BOTTOM { -120.0 } else { 120.0 };
        h.call("ui.scroll", json!({ "x": x, "y": 700.0, "delta": delta }));
        h.frames(2);
    }
}

fn panel_job(h: &mut crate::scenario::Harness) -> Value {
    h.call("engine.execute", json!({ "command": "cam.job", "params": {} }))["result"]["job"].clone()
}

/// Every drawn text on the last frame: a label is one accessibility node with the whole string on
/// it, so \"is the sentence on screen\" is a substring question.
fn drawn_text(h: &crate::scenario::Harness) -> Vec<String> {
    h.output
        .accesskit_update
        .as_ref()
        .map(|tree| tree.nodes.iter().filter_map(|(_, n)| n.label().or(n.value()).map(str::to_string)).collect())
        .unwrap_or_default()
}

fn drawn(h: &crate::scenario::Harness, needle: &str) -> bool {
    drawn_text(h).iter().any(|text| text.contains(needle))
}

/// The sentence the last frame **painted** that contains `needle`, and the colour it painted it in.
///
/// The accessibility tree and the painted galley are not the same text: a node carries the words a
/// screen reader announces, and for a label wider than the panel that can be the row that fitted,
/// while the galley holds the whole sentence the operator reads across its wraps. And a label
/// **below the fold** has a node and no ink at all. A question about a finding — is the whole
/// sentence there, and is it in the warning colour — has to be asked of the paint.
fn painted(h: &crate::scenario::Harness, needle: &str) -> Option<(String, egui::Color32)> {
    fn walk(shape: &egui::Shape, needle: &str, out: &mut Option<(String, egui::Color32)>) {
        match shape {
            egui::Shape::Text(text) => {
                let full = text.galley.job.text.as_str();
                if full.contains(needle) {
                    let color = text.galley.job.sections.first().map_or(text.fallback_color, |section| section.format.color);
                    let color = if color == egui::Color32::PLACEHOLDER { text.fallback_color } else { color };
                    *out = Some((full.to_string(), color));
                }
            }
            egui::Shape::Vec(inner) => {
                for shape in inner {
                    walk(shape, needle, out);
                }
            }
            _ => {}
        }
    }
    let mut out = None;
    for clipped in &h.shapes {
        walk(&clipped.shape, needle, &mut out);
    }
    out
}

/// The same, with the window grown until the card the sentence is on has been painted.
///
/// An operation's card sits below the hand-built form, and a window 1 408 points tall shows the
/// form and the first card's head — the sentence a finding is written in is under it. Growing the
/// window is what brings it onto the screen; `ui.scroll` does not move this sidebar.
fn painted_after_growing(h: &mut crate::scenario::Harness, needle: &str) -> (String, egui::Color32) {
    for height in [1408.0, 1900.0, 2400.0, 2900.0, 3400.0] {
        h.call("ui.resize", json!({ "width": 2501, "height": height }));
        h.frames(2);
        if let Some(found) = painted(h, needle) {
            return found;
        }
    }
    panic!("nothing containing `{needle}` was ever painted, at any window height");
}

fn scratch_dir(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch directory");
    dir
}

/// A 40 × 30 × 10 plate whose top face has been pocketed 3 mm deep, and a rack of two: the flat the
/// job was set up with and the Ø2 90° chamfer mill a bevel needs.
///
/// The pocket is what leaves a rim: a blank with no cut in it has no cut edge at all (`cam.edges`
/// answers `count: 0`), which is the case the form has to say so about rather than offering an
/// empty list.
fn pocketed_job(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({ "length": 40, "width": 30, "height": 10 })).expect("a box");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app
        .run(
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "aluminum_6061",
                "tools": [
                    {"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 12000,
                     "feed": 800, "plunge": 200, "stepdown": 1.0, "stepover": 2.0},
                    {"number": 2, "kind": "chamfer", "diameter": 2.0, "shank": 3.175,
                     "tip_angle": 90.0, "tip_diameter": 0.0, "flute_length": 15.0, "overall_length": 45.0,
                     "rpm": 12000, "feed": 400, "plunge": 150, "stepdown": 1.0, "stepover": 0.4}
                ]
            }),
        )
        .expect("a job");
    h.app.run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.0, "tool": 1, "id": "floor" })).expect("a pocket");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    // The size the card is verified at: a 360 pt panel on a tall window holds the whole form.
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
}

/// The rims `cam.edges` reports for the page's job, as the form was handed them.
fn rims(h: &crate::scenario::Harness) -> Vec<Value> {
    h.app.manufacture.deburr_rims.clone()
}

/// A 40 × 30 × 10 plate with a Ø6 through bore: the face pocketed 3 mm round the bore and the bore
/// drilled by the program, which is **two** rims — the pocket's outline and the bore's mouth.
///
/// This is the fixture a rim *choice* needs. On the plain pocket there is one rim, so "every top
/// rim" and "the rim I ticked" are the same pass and no number on the card can tell them apart.
/// Here they are a 140 mm outline and a Ø6 circle, and the plan's own cut distance says which one
/// the pass followed.
fn bored_job(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({ "length": 40, "width": 30, "height": 10 })).expect("a plate");
    h.app
        .run("solid.hole", json!({ "position": [20, 15, 10], "direction": [0, 0, -1], "diameter": 6, "to": [20, 15, -5], "name": "Bore" }))
        .expect("a through bore");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    let job = h
        .app
        .run(
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "aluminum_6061",
                "tools": [
                    {"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 12000,
                     "feed": 800, "plunge": 200, "stepdown": 1.0, "stepover": 2.0},
                    {"number": 2, "kind": "chamfer", "diameter": 2.0, "shank": 3.175,
                     "tip_angle": 90.0, "tip_diameter": 0.0, "flute_length": 15.0, "overall_length": 45.0,
                     "rpm": 12000, "feed": 400, "plunge": 150, "stepdown": 1.0, "stepover": 0.4},
                    {"number": 3, "kind": "drill", "diameter": 6.0, "shank": 6.0, "flutes": 2,
                     "rpm": 6000, "feed": 200, "plunge": 100, "stepdown": 3.0, "stepover": 6.0}
                ]
            }),
        )
        .expect("a job");
    // The face the job was made on is the plate's top, and a plate with a hole in it has two
    // loops there. A job that landed on another face would leave no bore rim to choose.
    let loops = job["job"]["face_loops"].as_u64().unwrap_or_default();
    assert_eq!(loops, 2, "the job did not land on the bored top face: {}", job["job"]["face"]);
    // The pocket is the face minus the bore, so its rim is the outline; the drill is what leaves
    // the bore's mouth standing in the field `cam.edges` reads.
    h.app
        .run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.0, "tool": 1, "id": "floor", "region": { "loops": [1] } }))
        .expect("a pocket round the bore");
    h.app.run("cam.toolpath.add", json!({ "op": "drill", "depth": 10.0, "tool": 3, "id": "hole" })).expect("the bore, drilled");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    // Tall enough that both rim chips, the break and Add are on the screen at once: a click at a
    // point the window does not have lands on nothing and says nothing.
    h.call("ui.resize", json!({ "width": 2501, "height": 1900 }));
    h.frames(3);
    // The rims are `cam.edges` read **for the deburr form**: the page asks only while that form is
    // the one on screen, so the chip is pressed here rather than assuming a read that never ran.
    click_handle(h, "manufacture:kind:deburr");
}

/// Play the page's program to its end in the Simulate panel and hand back the field it drew.
fn play_to_the_end(h: &mut crate::scenario::Harness) -> solidcraft_engine::cmd::cam_field::Field {
    h.call("ui.manufacture", json!({ "enter": true, "panel": "simulate" }));
    h.frames(2);
    h.call("ui.manufacture", json!({ "at": 1.0e9 }));
    let total = h.app.manufacture.path.as_ref().map_or(0.0, |p| p.seconds);
    assert!(total > 0.0, "the page has no program to play: {:?}", h.app.manufacture.error);
    for _ in 0..1200 {
        h.frames(1);
        let sim = &h.app.manufacture.sim;
        if sim.shown.is_some() && sim.shown_time + 1e-3 >= total {
            return sim.shown.clone().expect("a drawn field");
        }
    }
    panic!("the simulation never reached the end: shown at {:.3} of {total:.3} s", h.app.manufacture.sim.shown_time);
}
/// Add a deburr from the form: the chip, the rim to break (if one is ticked), the break, press Add.
/// Hands back the operation's id, and panics on a refusal with the engine's sentence.
fn add_deburr(h: &mut crate::scenario::Harness, width: &str, tick: Option<&str>) -> String {
    click_handle(h, "manufacture:kind:deburr");
    if let Some(rim) = tick {
        click_handle(h, &format!("manufacture:edge:{rim}"));
    }
    type_handle(h, "manufacture:field:deburr_width", width);
    click_handle(h, "manufacture:add_toolpath");
    let job = panel_job(h);
    let op = job["operations"]
        .as_array()
        .and_then(|ops| ops.last())
        .cloned()
        .unwrap_or_else(|| panic!("nothing was added: {:?}", h.app.manufacture.error));
    assert_eq!(op["op"], "deburr", "the job did not gain a deburr: {job}");
    op["id"].as_str().expect("an id").to_string()
}

/// **A deburr is made in the panel, over the rim it was ticked for.** The form offers the rims
/// `cam.edges` reports (id, kind, dihedral and length), takes the tick, states the break, and posts
/// one `deburr` whose depth is the relation's — 0.5 mm across a 90° point is 0.25 mm deep. The card
/// then prints the plan's sentence, which nothing before this card showed anywhere.
#[test]
fn a_deburr_is_added_from_the_panel_over_the_rim_it_was_ticked_for() {
    let mut h = crate::scenario::Harness::new();
    pocketed_job(&mut h);
    click_handle(&mut h, "manufacture:kind:deburr");
    assert_eq!(h.app.manufacture.op, Op::Deburr);
    // **No depth row.** The break is the number this operation states; at a given point angle the
    // depth is the same fact spelled twice, and the engine refuses a `depth` on a deburr by name.
    assert!(handle_at(&mut h, "manufacture:field:depth").is_none(), "a deburr still has a depth row");

    // The rims the cut left are on the form: the id, what the rim bounds, the dihedral through the
    // material and the rim's own length — `cam.edges`'s own four numbers.
    let found = rims(&h);
    assert_eq!(found.len(), 1, "the pocket's rim is the only cut edge here: {found:?}");
    let rim = &found[0];
    let id = rim["id"].as_str().expect("an id").to_string();
    let words = format!(
        "{id} · {} · {:.0}° · {:.1} mm",
        rim["kind"].as_str().unwrap_or_default(),
        rim["dihedral_deg"].as_f64().unwrap_or(0.0),
        rim["length"].as_f64().unwrap_or(0.0)
    );
    assert!(drawn(&h, &words), "the rim list does not print `{words}`: {:?}", drawn_text(&h));
    assert!(handle_at(&mut h, &format!("manufacture:edge:{id}")).is_some(), "the rim has no tick");

    click_handle(&mut h, &format!("manufacture:edge:{id}"));
    assert_eq!(h.app.manufacture.deburr_edges, vec![id.clone()], "the tick did not take");
    assert!(drawn(&h, &format!("Breaking {id}")), "the form does not say which rims are ticked");

    // The bit: the pointed shape is listed first and is what the form starts on, with its shape on
    // the chip — `type_name` calls a V-bit a flat, and the shape is the word that tells them apart.
    assert_eq!(h.app.manufacture.deburr_tool, Some(2), "the form did not start on the chamfer mill");
    assert!(drawn(&h, "· chamfer"), "the bit picker does not say which cutter can break an edge");

    type_handle(&mut h, "manufacture:field:deburr_width", "0.5");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(2), "the deburr was refused: {:?} — {job}", h.app.manufacture.error);
    let op = &job["operations"][1];
    assert_eq!(op["op"], "deburr", "{job}");
    assert_eq!(op["slot"], 2, "the chamfer mill was not the cutter it ran with: {job}");
    assert!((op["width"].as_f64().expect("a width") - 0.5).abs() < 1e-9, "the break is not the one typed: {job}");
    // `cam.job` does not echo the ids a deburr was ticked for — it reports how many rims the plan
    // broke, in its note. Here there is one rim in the stock, so the count cannot tell a tick from
    // the default; `the_tick_chooses_which_rim_the_pass_follows` is the test that holds the ids to
    // the geometry they select.
    assert_eq!(op["notes"].as_array().map(Vec::len), Some(1), "one sentence for one rim: {job}");
    assert!(op["depth"].is_null(), "a depth was posted to a deburr: {job}");
    // 0.5 mm across a 90° point with no flat: (0.25 − 0) / tan 45° = 0.25 mm.
    let deepest = op["min_z"].as_f64().expect("a depth");
    assert!((deepest + 0.25).abs() < 0.01, "the pass is cut to {deepest} mm, not the relation's 0.250: {job}");

    let notes = op["notes"].as_array().expect("the plan's notes").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("a 0.500 mm edge break on 1 rim"), "the plan does not say what it breaks: {notes}");
    assert!(notes.contains("0.250 mm deep"), "the depth is not the formula's: {notes}");
    // The sentence of what the pass does is not a finding: it prints as text, not as a warning.
    assert!(!note_is_finding(&notes.split('\n').next().unwrap_or_default()), "the break's own sentence reads as a finding: {notes}");

    // The row names itself, and the card prints the plan's sentence.
    let id = op["id"].as_str().expect("an id").to_string();
    let row = format!("{} · {id}", solidcraft_ui_text::tr("ui.manufacture_op_deburr"));
    assert!(h.widget(&row).is_some(), "the row is not named a deburr: {job}");
    scroll_to(&mut h, "manufacture:op1");
    assert!(drawn(&h, "a 0.500 mm edge break on 1 rim"), "the card does not print the break it cuts");
    // The ticks are that pass's: the next deburr starts from the engine's own default.
    assert!(h.app.manufacture.deburr_edges.is_empty(), "the ticks outlived the pass they were made for");
}

/// **The tick chooses the rim the pass follows.** Two rims in the stock — the pocket's 140 mm
/// outline and a Ø6 bore's mouth — and the same form twice: with no tick the pass takes every top
/// rim (the outline), and with the bore ticked it takes the bore. The plan's own cut distance is
/// what says which one it followed, so this is the assertion that the ids the form was handed are
/// the ids it posted.
#[test]
fn the_tick_chooses_which_rim_the_pass_follows() {
    let mut h = crate::scenario::Harness::new();
    bored_job(&mut h);
    let found = rims(&h);
    assert_eq!(found.len(), 2, "the pocket and the bore leave two rims: {found:?}");
    assert!(found.iter().any(|r| r["kind"] == json!("pocket")), "the pocket's rim is not listed: {found:?}");
    let hole = found
        .iter()
        .find(|r| r["kind"] == json!("through"))
        .and_then(|r| r["id"].as_str().map(str::to_string))
        .unwrap_or_else(|| panic!("the bore's rim is not listed: {found:?}"));

    // No tick: every top rim, which here is the outline round the pocket.
    let every = add_deburr(&mut h, "0.5", None);
    let job = panel_job(&mut h);
    let outline_mm = job["operations"]
        .as_array()
        .and_then(|ops| ops.iter().find(|op| op["id"] == json!(every)))
        .and_then(|op| op["cut_mm"].as_f64())
        .unwrap_or_default();
    assert!(outline_mm > 150.0, "with no tick the pass does not follow the 140 mm outline: {outline_mm} mm of cut");

    // The same fixture, with the bore's own rim ticked.
    let mut h = crate::scenario::Harness::new();
    bored_job(&mut h);
    let ticked = add_deburr(&mut h, "0.5", Some(&hole));
    let job = panel_job(&mut h);
    let bore_mm = job["operations"]
        .as_array()
        .and_then(|ops| ops.iter().find(|op| op["id"] == json!(ticked)))
        .and_then(|op| op["cut_mm"].as_f64())
        .unwrap_or_default();
    assert!(bore_mm < outline_mm / 2.0, "the ticked pass cuts {bore_mm} mm against the outline's {outline_mm}: the tick did not choose {hole}");
}

/// **The bevel is in the picture the Simulate panel draws.** The panel's simulator sweeps the
/// cutter's real shape — a cone for a V-bit — so a deburr pass leaves a sloped band on the stock
/// rather than the square notch a cylinder of the same waist would. That band is the bevel, and it
/// is where an operator sees it: no other cut in this job stands part of the way down.
#[test]
fn the_bevel_the_deburr_left_is_in_the_field_the_simulate_panel_draws() {
    let mut h = crate::scenario::Harness::new();
    pocketed_job(&mut h);
    add_deburr(&mut h, "0.5", Some("e1"));

    let field = play_to_the_end(&mut h);
    assert_eq!(h.app.manufacture.panel, Panel::Simulate, "the program was not played in the Simulate panel");
    // The bevel: cells the cone's flank took part of the way down. A flat cutter leaves none — the
    // field's cells are either untouched or at the pass's own depth — so a band at a partial depth
    // is the slope itself.
    let band: Vec<f64> = field.depth.iter().copied().filter(|depth| *depth > 0.05 && *depth < 0.6).collect();
    assert!(band.len() > 100, "the drawn field has no sloped band: {} cells stand between 0.05 and 0.6 mm deep", band.len());
    let deepest = band.iter().copied().fold(0.0_f64, f64::max);
    assert!((deepest - 0.25).abs() < 0.12, "the bevel's deepest cell is {deepest:.3} mm; a 0.5 mm break on a 90° point cuts 0.250 mm");
    // And the panel's own numbers agree that material came off, down to the pass.
    assert!(h.app.manufacture.sim.removed > 0.0, "the picture removed nothing");
    assert!(
        h.app.manufacture.sim.min_z <= -2.9,
        "the deepest point in the picture is {} mm, not the pocket's 3 mm floor",
        h.app.manufacture.sim.min_z
    );
}

/// **A break past what the bit's flank reaches is said before the press and measured after it.**
/// A 4 mm break from a Ø2 90° chamfer mill asks for 2 mm of depth, and the cone reaches its waist
/// 1 mm below the point: past that the flank is a cylinder and the arris above it stays square. The
/// plan says so (`waist`), the card prints it in the warning colour, and the card's *Check the
/// edges* press hands back `cam.verify`'s measurement of the bevel it left and its `edge_left`
/// finding — naming the rim and the length still standing — in the same warning colour.
#[test]
fn a_break_past_the_bits_waist_is_a_warning_and_the_check_names_the_edge_left() {
    let mut h = crate::scenario::Harness::new();
    pocketed_job(&mut h);
    let id = add_deburr(&mut h, "4.0", Some("e1"));

    let job = panel_job(&mut h);
    let op = &job["operations"][1];
    let deepest = op["min_z"].as_f64().expect("a depth");
    assert!((deepest + 2.0).abs() < 1e-6, "the relation still gives 2 mm of depth: {job}");
    let notes = op["notes"].as_array().expect("the plan's notes").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("waist"), "the plan says the flank runs out before the break does: {notes}");
    assert!(note_is_finding(&notes), "the waisted flank is not a finding: {notes}");

    // The card prints it in the panel's warning colour. The sentence is on the card, below the
    // hand-built form, so the window is grown until it has actually been painted.
    let (waist, ink) = painted_after_growing(&mut h, "waist");
    assert_eq!(ink, solidcraft_theme::Tokens::get().warning, "the waisted flank is not drawn in the panel's warning colour: {waist}");

    // **Check the edges**: the check the post runs, asked for from the card.
    click_handle(&mut h, "manufacture:op1:check_edges");
    let found = h.app.manufacture.edges_check.clone().unwrap_or_else(|| panic!("the check's answer on the card: {:?}", h.app.manufacture.error));
    assert_eq!(found.op, id, "the answer is not about this operation");
    assert!(found.said.iter().any(|line| line.contains("the bevel it left")), "the check does not say what it measured: {found:?}");
    assert_eq!(found.left.len(), 1, "one rim, one finding that it is still sharp: {found:?}");
    assert_eq!(found.left[0].0, "e1", "the finding names the rim: {found:?}");
    assert!(found.left[0].1.contains("square corner over"), "and how much of it is left standing: {found:?}");

    // Drawn on the card, in the warning colour, naming the rim and the length still standing.
    let (left, ink) = painted_after_growing(&mut h, "square corner over");
    assert!(left.contains("e1"), "the sentence does not name the rim: {left}");
    assert!(left.contains(solidcraft_ui_text::tr("ui.manufacture_deburr_left")), "it is not marked as an edge left: {left}");
    assert_eq!(ink, solidcraft_theme::Tokens::get().warning, "the edge_left finding is not drawn in the panel's warning colour: {left}");
}

/// **A deburr on a flat is refused, naming what to mount.** A flat has no flank: it cuts a slot of
/// its own width at any depth, so a break on one is a step with the arris still standing either
/// side of it. The form says so in the warning colour as soon as the dull bit is picked — naming
/// the V-bit and the ball nose — and the engine's own refusal names the same shapes.
#[test]
fn a_deburr_on_a_flat_is_refused_in_the_warning_colour_naming_what_to_mount() {
    let mut h = crate::scenario::Harness::new();
    pocketed_job(&mut h);
    click_handle(&mut h, "manufacture:kind:deburr");
    // The flat the job was set up with.
    click_handle(&mut h, "manufacture:next_tool:1");
    assert_eq!(h.app.manufacture.deburr_tool, Some(1));
    let warning = solidcraft_theme::Tokens::get().warning;
    let (said, ink) =
        painted(&h, "square-bottomed slot").unwrap_or_else(|| panic!("the form does not say the flat cannot break an edge: {:?}", drawn_text(&h)));
    assert_eq!(ink, warning, "the dull-bit sentence is not in the warning colour: {said}");
    assert!(said.contains("V-bit"), "the warning does not name the V-bit: {said}");
    assert!(said.contains("ball nose"), "the warning does not name the ball nose: {said}");

    type_handle(&mut h, "manufacture:field:deburr_width", "0.5");
    click_handle(&mut h, "manufacture:add_toolpath");
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(1), "a deburr on a flat was added anyway");
    let error = h.app.manufacture.error.clone().expect("the engine's refusal on the panel");
    assert!(error.contains("square-bottomed slot"), "the refusal does not say why a flat cannot: {error}");
    assert!(error.contains("V-bit") && error.contains("ball nose"), "the refusal does not name what to mount: {error}");
}

/// The two notes the card colours are read from the engine's own findings: a statement of what the
/// operation cuts is dim text, and a place the cut does not reach a warning — including the three a
/// deburr writes.
#[test]
fn only_the_deburrs_findings_are_drawn_as_warnings() {
    assert!(!note_is_finding(
        "a 0.500 mm edge break on 1 rim: tool T2 is a 90° cone point so the pass is 0.250 mm deep, the \
         top face loses 0.250 mm and the wall 0.250 mm — the tip runs on the edge, so the bevel straddles it"
    ));
    assert!(note_is_finding(
        "a 4.000 mm break on tool T2 needs 2.000 mm of depth, and its cone reaches its Ø2.000 mm waist \
         1.000 mm below the point: past that the flank is a cylinder and the bevel is 1.000 mm deep \
         however much deeper the pass goes"
    ));
    assert!(note_is_finding(
        "`e1`'s wall is only 0.500 mm tall and the break needs 1.000 mm: the pass reaches past its floor \
         and cuts into the material under it"
    ));
    assert!(note_is_finding(
        "`e2`'s rim was read off the stock's own height field, not the drawing: it follows the cut to \
         within a cell, and a break this size wants the exact line"
    ));
}
