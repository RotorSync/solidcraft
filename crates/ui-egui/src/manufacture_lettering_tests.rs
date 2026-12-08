//! Lettering in the Manufacture panel: the two cone operations are **choices**, and the numbers
//! they state are the panel's.
//!
//! `cam.toolpath.add` has taken `engrave` and `vcarve` since `t_d16a4860`, and the engine's own
//! suite (`cmd::cam::lettering_tests`) holds the cut to the cone's outline. What these tests hold is
//! the other half: that an operator can ask for one at all — the chip, the sketch it follows, the
//! bit that cuts it, the groove width an engrave states — and that the operation's card says what
//! the plan did with those numbers, including the finding when the geometry is narrower than the
//! bit's point.
//!
//! They live beside `manufacture_view_tests` rather than in it because they drive the panel's one
//! form, not the frame: nothing here reads a pixel, and none of it changes when the camera does.

use super::*;

/// The point a handle was drawn at last frame, or `None` when the frame did not draw it.
fn handle_at(h: &mut crate::scenario::Harness, name: &str) -> Option<[f64; 2]> {
    let reply = h.call("ui.handles", json!({ "prefix": "manufacture:" }));
    let list = reply.get("result").cloned().unwrap_or(reply);
    list.as_array()
        .and_then(|a| a.iter().find(|r| r["name"] == json!(name)))
        .map(|r| [r["x"].as_f64().expect("x"), r["y"].as_f64().expect("y")])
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
/// it, so "is the sentence on screen" is a substring question.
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

/// The colour the last frame painted `needle` in, when it painted it at all.
///
/// A finding has to be in the panel's **warning** colour and not the dim text the sentences around
/// it use: the whole point of printing it is that it is not a description of the cut but a place the
/// cut does not reach. Reading the galley's own format is the only way to hold a label to its colour
/// — the accessibility tree carries the words, not the ink.
fn drawn_color(h: &crate::scenario::Harness, needle: &str) -> Option<egui::Color32> {
    fn walk(shape: &egui::Shape, needle: &str, out: &mut Option<egui::Color32>) {
        match shape {
            egui::Shape::Text(text) => {
                if text.galley.job.text.contains(needle) {
                    let color = text
                        .galley
                        .job
                        .sections
                        .first()
                        .map_or(text.fallback_color, |section| section.format.color);
                    *out = Some(if color == egui::Color32::PLACEHOLDER { text.fallback_color } else { color });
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

/// A 60 × 40 × 10 plate whose top face carries a text sketch, and a rack of two: the flat the job
/// was set up with and the 30° engraving bit with a 0.2 mm flat at its point that lettering needs.
///
/// The drawing is at z = 10 in the model, which is the plate's own top face — the frame the job
/// machines, and the height the engine refuses a text at any other z of by name.
fn lettered_job(h: &mut crate::scenario::Harness) -> u64 {
    h.app.run("solid.box", json!({ "length": 60, "width": 40, "height": 10 })).expect("a box");
    let sketch = h
        .app
        .run("sketch.create", json!({ "name": "Label", "plane": "XY", "offset": "10" }))
        .expect("a sketch")["sketch"]
        .as_u64()
        .expect("a sketch id");
    h.app
        .run("sketch.text", json!({ "text": "HI", "at": [22.0, 16.0], "height": 6.0 }))
        .expect("a text");
    h.app.run("sketch.finish", json!({})).expect("a finished sketch");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app
        .run(
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "acrylic",
                "tools": [
                    {"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 12000,
                     "feed": 800, "plunge": 200, "stepdown": 1.0, "stepover": 2.0},
                    {"number": 2, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
                     "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
                     "rpm": 12000, "feed": 400, "plunge": 150, "stepdown": 5.0, "stepover": 0.1}
                ]
            }),
        )
        .expect("a job");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    // The size the card is verified at: a 360 pt panel on a tall window holds the whole form.
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    sketch
}

/// **An engrave is made in the panel, and the card says what it cuts.** Pick the sketch, pick the
/// pointed bit, state the groove width, press Add: one `engrave` on the job whose region is the
/// drawing and whose depth is the width's own. The card then prints the plan's sentence — the two
/// numbers an operator checks the cut by — which nothing before this card showed anywhere.
#[test]
fn an_engrave_is_added_from_the_panel_and_the_card_prints_its_groove() {
    let mut h = crate::scenario::Harness::new();
    let sketch = lettered_job(&mut h);

    click_handle(&mut h, "manufacture:kind:engrave");
    assert_eq!(h.app.manufacture.op, Op::Engrave);
    // **No depth row.** An engrave's depth follows from the groove width, so a second field for it
    // would be two controls that can disagree about one number.
    assert!(handle_at(&mut h, "manufacture:field:depth").is_none(), "an engrave still has a depth row");
    // The drawing is the region, and the pointed bit is on the picker with its shape beside it.
    assert!(
        handle_at(&mut h, &format!("manufacture:region_sketch:{sketch}")).is_some(),
        "the sketch is not offered as a region"
    );
    assert!(drawn(&h, "· engraving"), "the tool picker does not say which cutter is a V-bit");
    click_handle(&mut h, &format!("manufacture:region_sketch:{sketch}"));
    click_handle(&mut h, "manufacture:next_tool:2");
    type_handle(&mut h, "manufacture:field:lettering_width", "0.6");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    assert_eq!(
        job["operations"].as_array().map(Vec::len),
        Some(1),
        "the engrave was refused: {:?} — {job}",
        h.app.manufacture.error
    );
    let op = &job["operations"][0];
    assert_eq!(op["op"], "engrave", "{job}");
    assert_eq!(op["region"]["kind"], "sketch", "the region is not the drawing: {job}");
    assert_eq!(op["slot"], 2, "the engraving bit was not the cutter it ran with: {job}");
    assert!((op["width"].as_f64().expect("a width") - 0.6).abs() < 1e-9, "{job}");
    // 0.6 mm from a 30° point with a 0.2 mm flat: (0.3 − 0.1) / tan 15° = 0.7464 mm.
    let deepest = op["min_z"].as_f64().expect("a depth");
    assert!((deepest + 0.7464).abs() < 0.01, "the groove is cut to {deepest} mm, not the width's 0.746: {job}");

    let notes = op["notes"].as_array().expect("the plan's notes").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("0.600 mm wide groove"), "the plan does not say what it cuts: {notes}");
    assert!(notes.contains("0.746 mm deep"), "the depth is not the formula's: {notes}");

    // The row names itself, and the card prints the plan's sentence.
    let id = op["id"].as_str().expect("an id").to_string();
    let row = format!("{} · {id}", solidcraft_ui_text::tr("ui.manufacture_op_engrave"));
    assert!(h.widget(&row).is_some(), "the row is not named an engrave: {job}");
    scroll_to(&mut h, &format!("manufacture:op0"));
    assert!(drawn(&h, "0.600 mm wide groove"), "the card does not print the groove it cuts");
    // The region the panel reads back is the drawing, and it says so rather than "whole face".
    let loops = op["region"]["loops"].as_array().map_or(0, Vec::len);
    assert!(
        drawn(&h, &solidcraft_ui_text::format("ui.manufacture_region_sketch", &[("loops", &loops.to_string())])),
        "the card does not say the region is the drawing ({loops} loops)"
    );
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_region_face")), "an engrave's card says it cuts the whole face");
}

/// **A V-carve's card shows the depths its passes stand at.** The carve's depth follows the region's
/// own width, so its passes are one level each; a summary that showed only `Z deep … 0` would read
/// like a trench cut to the deepest point. The count is the engine's own moves, read back through
/// the page's `cam.path`.
#[test]
fn a_vcarve_shows_the_depths_its_passes_stand_at() {
    let mut h = crate::scenario::Harness::new();
    let sketch = lettered_job(&mut h);
    click_handle(&mut h, "manufacture:kind:vcarve");
    assert_eq!(h.app.manufacture.op, Op::VCarve);
    click_handle(&mut h, &format!("manufacture:region_sketch:{sketch}"));
    click_handle(&mut h, "manufacture:next_tool:2");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    assert_eq!(
        job["operations"].as_array().map(Vec::len),
        Some(1),
        "the carve was refused: {:?} — {job}",
        h.app.manufacture.error
    );
    let op = &job["operations"][0];
    assert_eq!(op["op"], "vcarve", "{job}");
    assert_eq!(op["region"]["kind"], "sketch", "{job}");
    assert!(op["flat_depth"].is_null(), "no cap was typed, so none was posted: {job}");
    let notes = op["notes"].as_array().expect("the plan's notes").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("depth varies"), "the plan does not say its depth varies: {notes}");

    scroll_to(&mut h, "manufacture:op0");
    let line = drawn_text(&h)
        .into_iter()
        .find(|text| text.contains(&solidcraft_ui_text::tr("ui.manufacture_z_levels")) && text.contains("·"))
        .expect("the card does not count the depths the carve cuts at");
    let levels: usize = line.split_whitespace().next().and_then(|n| n.parse().ok()).expect("a count");
    assert!(levels > 2, "the carve's card says {levels} level(s): {line}");
    // The range the row states is the engine's own deepest and shallowest pass, to a hundredth,
    // written the way the program runs: the top of the cut first, the floor last.
    let numbers: Vec<f64> = line
        .split_whitespace()
        .skip(1)
        .filter_map(|word| word.parse::<f64>().ok())
        .collect();
    assert_eq!(numbers.len(), 2, "the card does not state the range: {line}");
    let deepest = op["min_z"].as_f64().expect("a depth");
    assert!((numbers[1] - deepest).abs() < 0.01, "the card's deepest level {} is not the plan's {deepest}: {line}", numbers[1]);
    assert!(numbers[0] > numbers[1], "the range runs the wrong way — the top comes first: {line}");
}

/// **A groove narrower than the flat at the bit's point is said before the press, in the warning
/// colour, naming the width and the bit** — and pressing Add anyway is the engine's own refusal
/// with the same two numbers in it. A row that silently cut a groove the bit cannot enter is the
/// bug this holds against.
#[test]
fn a_groove_narrower_than_the_bits_flat_is_a_warning_and_then_a_refusal() {
    let mut h = crate::scenario::Harness::new();
    let sketch = lettered_job(&mut h);
    click_handle(&mut h, "manufacture:kind:engrave");
    click_handle(&mut h, &format!("manufacture:region_sketch:{sketch}"));
    click_handle(&mut h, "manufacture:next_tool:2");
    type_handle(&mut h, "manufacture:field:lettering_width", "0.1");

    let warning = solidcraft_theme::Tokens::get().warning;
    assert_eq!(
        drawn_color(&h, "0.100 mm groove"),
        Some(warning),
        "the narrow-groove sentence is not drawn in the panel's warning colour"
    );
    assert!(drawn(&h, "Ø0.200"), "the warning does not name the flat at the bit's point");
    assert!(drawn(&h, "T2"), "the warning does not name the bit");

    click_handle(&mut h, "manufacture:add_toolpath");
    assert_eq!(
        panel_job(&mut h)["operations"].as_array().map(Vec::len),
        Some(0),
        "a groove the bit cannot enter was added anyway"
    );
    let error = h.app.manufacture.error.clone().expect("the engine's refusal on the panel");
    assert!(error.contains("narrower than the Ø0.200 mm flat"), "the refusal does not name the two numbers: {error}");
    assert!(error.contains("T2"), "the refusal does not name the bit: {error}");
}

/// **A flat cutter is refused by name, and the refusal names what to mount.** The rack's first
/// pocket is a flat, and the engine says what it is and what would cut lettering — which is only
/// useful because the picker beside it lists the pointed bits by shape.
#[test]
fn a_flat_cutter_is_refused_by_name_and_the_message_says_what_to_mount() {
    let mut h = crate::scenario::Harness::new();
    let sketch = lettered_job(&mut h);
    click_handle(&mut h, "manufacture:kind:engrave");
    click_handle(&mut h, &format!("manufacture:region_sketch:{sketch}"));
    click_handle(&mut h, "manufacture:next_tool:1");
    type_handle(&mut h, "manufacture:field:lettering_width", "0.6");
    click_handle(&mut h, "manufacture:add_toolpath");

    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(0), "a flat cutter engraved");
    let error = h.app.manufacture.error.clone().expect("a refusal");
    assert!(error.contains("T1 is a flat"), "the refusal does not name the cutter's shape: {error}");
    assert!(error.contains("Mount a V-bit"), "the refusal does not say what to mount: {error}");
}

/// **A cone operation with no sketch picked says which chip is missing.** The engine's own answer to
/// an engrave with no region is that there is no line to engrave, which does not tell an operator
/// that the letters are a drawing he has not chosen.
#[test]
fn a_cone_operation_with_no_sketch_picked_names_the_chip() {
    let mut h = crate::scenario::Harness::new();
    lettered_job(&mut h);
    click_handle(&mut h, "manufacture:kind:engrave");
    type_handle(&mut h, "manufacture:field:lettering_width", "0.6");
    click_handle(&mut h, "manufacture:add_toolpath");
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(0), "an operation was added with no drawing");
    assert_eq!(
        h.app.manufacture.error.as_deref(),
        Some(solidcraft_ui_text::tr("ui.manufacture_lettering_pick")),
        "the refusal does not name the chip"
    );
}

/// **A text drawn off the face's height is refused by name**, and the panel's blurb says the height
/// before the operator picks: the engine's sentence names both z values, which is the number the
/// drawing has to be moved to.
#[test]
fn a_text_drawn_off_the_face_height_is_refused_with_both_heights() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("solid.box", json!({ "length": 60, "width": 40, "height": 10 })).expect("a box");
    // 20 mm up, not 10: parallel to the face, but not on it.
    let sketch = h
        .app
        .run("sketch.create", json!({ "name": "Floating", "plane": "XY", "offset": "20" }))
        .expect("a sketch")["sketch"]
        .as_u64()
        .expect("a sketch id");
    h.app.run("sketch.text", json!({ "text": "HI", "at": [22.0, 16.0], "height": 6.0 })).expect("a text");
    h.app.run("sketch.finish", json!({})).expect("a finished sketch");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app
        .run(
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "acrylic",
                "tools": [
                    {"number": 2, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
                     "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
                     "rpm": 12000, "feed": 400, "plunge": 150, "stepdown": 5.0, "stepover": 0.1}
                ]
            }),
        )
        .expect("a job");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    click_handle(&mut h, "manufacture:kind:engrave");
    // The blurb names the height the drawing has to be at, before anything is picked.
    assert!(drawn(&h, "z = 0.00 mm"), "the form does not say the face's height");
    click_handle(&mut h, &format!("manufacture:region_sketch:{sketch}"));
    type_handle(&mut h, "manufacture:field:lettering_width", "0.6");
    click_handle(&mut h, "manufacture:add_toolpath");
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(0), "a drawing off the face was cut");
    let error = h.app.manufacture.error.clone().expect("a refusal");
    assert!(error.contains("z = 10.000 mm") && error.contains("z = 0.000 mm"), "the refusal does not name both heights: {error}");
}

/// The two notes the panel colours are read from the engine's own findings: a statement of what the
/// operation cuts is dim text, and a place the cut does not reach is a warning.
#[test]
fn only_the_findings_are_drawn_as_warnings() {
    assert!(!note_is_finding(
        "a 0.600 mm wide groove 0.746 mm deep: tool T2 at a 30° point, so the depth is (width/2 − \
         tip_radius) / tan(α/2) and the walls are its own slope"
    ));
    assert!(!note_is_finding("depth varies with the region's own width: 0.373 mm at its narrowest pass where the cone enters"));
    assert!(note_is_finding(
        "the region is 0.20 mm across at its narrowest and a 30° cone: 1.20 mm² of it (3.1 % of the \
         area) is narrower than the flat at the bit's point, so no pass reaches it and it is left uncut"
    ));
    assert!(note_is_finding("flat_depth 1.000 mm caps it, so the bottom is a 0.734 mm wide flat instead of the point of the bit"));
}

/// **A V-carve's cap is the form's, and the card says the flat bottom it leaves.** `flat_depth`
/// is how deep the carve may go: without one the carve follows the region's own width, with one the
/// bottom is a flat as wide as the cone is at that depth. The engine says which of the two it did,
/// and the sentence is a *finding* — the carve did not cut to the point the drawing asks for, which
/// is the one thing on that card an operator has to see — so the panel prints it in the warning
/// colour.
#[test]
fn a_vcarve_cap_is_posted_from_the_panel_and_its_flat_bottom_is_a_warning() {
    let mut h = crate::scenario::Harness::new();
    let sketch = lettered_job(&mut h);
    click_handle(&mut h, "manufacture:kind:vcarve");
    click_handle(&mut h, &format!("manufacture:region_sketch:{sketch}"));
    click_handle(&mut h, "manufacture:next_tool:2");
    // 0.5 mm is shallower than the region's own 1.413 mm, so the cap is what the carve runs at.
    type_handle(&mut h, "manufacture:field:lettering_flat_depth", "0.5");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    assert_eq!(
        job["operations"].as_array().map(Vec::len),
        Some(1),
        "the carve was refused: {:?} — {job}",
        h.app.manufacture.error
    );
    let op = &job["operations"][0];
    assert_eq!(op["op"], "vcarve", "{job}");
    assert!(
        (op["flat_depth"].as_f64().expect("the cap") - 0.5).abs() < 1e-9,
        "the typed cap was not posted: {job}"
    );
    let deepest = op["min_z"].as_f64().expect("a depth");
    assert!(
        (deepest + 0.5).abs() < 1e-6,
        "the carve runs to {deepest} mm, not the 0.500 mm cap: {job}"
    );
    let notes = op["notes"].as_array().expect("the plan's notes").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("0.500 mm caps it"), "the plan does not say what capped it: {notes}");
    assert!(note_is_finding(&notes), "the capped bottom is not a finding: {notes}");

    scroll_to(&mut h, "manufacture:op0");
    let warning = solidcraft_theme::Tokens::get().warning;
    let capped = drawn_text(&h)
        .into_iter()
        .find(|text| text.contains("0.500 mm caps it"))
        .unwrap_or_else(|| panic!("the card does not print the cap: {:?}", drawn_text(&h)));
    assert_eq!(
        drawn_color(&h, &capped),
        Some(warning),
        "the cap's flat bottom is not drawn in the panel's warning colour"
    );
}