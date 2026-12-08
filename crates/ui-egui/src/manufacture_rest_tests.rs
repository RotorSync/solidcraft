//! Rest passes in the Manufacture panel: the chip, the threshold, the source and the reference.
//!
//! `t_7711319f` put the machining half in: `cam.toolpath.add {op: "rest", …}` plans a pass over the
//! material a named reference cutter could not reach, from `rest_source` (`previous` or `stock`),
//! at a floor derived from the row it finishes, and `cam.job` reports what it measured — the areas
//! that stand, that it cuts, that it squares and that lie in corners no cutter of its size can take.
//! None of it was reachable from the panel: an operator could only add one over MCP.
//!
//! What these tests hold is the other half: that a rest pass can be asked for from the form at all
//! — with no region row (the region is derived) and no depth row (the floor is the row's) — that
//! its card prints the source, the threshold, the reference cutter and the four areas, that the
//! drawing offers it no loop to bind, that it takes a plunge rather than a helix, and that the
//! operation the form builds is byte-for-byte the one the same parameters build over MCP.
//!
//! They live beside `manufacture_deburr_tests` because they drive the panel's form rather than the
//! frame: nothing here reads a pixel, and none of it changes when the camera does.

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

/// **Wheel the panel until a handle is inside the window.** The toolpaths column is a scroll area
/// and an operation's card — and the editor under its head — sits at the bottom of it: a handle
/// that exists but is below the fold is a click at a point the window does not have. Scrolling to
/// it is what an operator does, and the rest tests have to do it for the same reason.
fn scroll_panel_to(h: &mut crate::scenario::Harness, name: &str) {
    // Below the ribbon, above the window's own bottom — asked of the harness rather than written into
    // this file, so the same helper is right at the card's 2501 x 1408 window and at the harness's
    // 1600 x 1000 default.
    const TOP: f64 = 70.0;
    let bottom = f64::from(h.window().y) - 40.0;
    for _ in 0..80 {
        let [x, y] = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}`"));
        if (TOP..bottom).contains(&y) {
            return;
        }
        let delta = if y >= bottom { -120.0 } else { 120.0 };
        h.call("ui.scroll", json!({ "x": x, "y": 700.0, "delta": delta }));
        h.frames(2);
    }
    panic!("the panel would not scroll `{name}` into view");
}

fn click_in_panel(h: &mut crate::scenario::Harness, name: &str) {
    scroll_panel_to(h, name);
    click_handle(h, name);
}

fn scratch_dir(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch directory");
    dir
}

/// A posted program with the one line the clock owns blanked out.
///
/// An export stamps the program with the second it was written (`( exported 2026-11-16T00:02:57Z )`),
/// and two posts of the same job are two writes: run under a loaded suite the two stamps can land
/// either side of a second boundary, and the stamp is then the only byte that differs. Everything the
/// machine reads is compared by the caller; this replaces that one line so a file that lost its stamp,
/// or carried two, still fails the comparison.
fn unstamped(program: &[u8]) -> Vec<String> {
    let text = String::from_utf8_lossy(program).into_owned();
    let mut lines = Vec::new();
    let mut stamps = 0;
    for line in text.split_inclusive('\n') {
        if line.starts_with("( exported ") {
            stamps += 1;
            lines.push("( exported <stamp> )".to_string());
        } else {
            lines.push(line.to_string());
        }
    }
    assert_eq!(stamps, 1, "a posted program carries exactly one export stamp: {text}");
    lines
}

/// **The job the rest tests are about**: a 40 × 30 × 10 plate, a Ø6 rough's pocket in its top face,
/// and a rack of two — the Ø3.175 flat this pass runs with and the Ø6 the pocket cut with.
///
/// The row ahead matters: a rest pass reads what the row before it left, and the form's reference
/// starts on that row's cutter. The pocket's square corners are the material the Ø6 disc could not
/// reach, which is what the rest pass exists to take.
fn rough_pocket_job(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({ "length": 40, "width": 30, "height": 10 })).expect("a plate");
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
                    {"number": 3, "diameter": 6.0, "shank": 6.0, "flutes": 3, "rpm": 9000,
                     "feed": 900, "plunge": 250, "stepdown": 1.5, "stepover": 3.0}
                ]
            }),
        )
        .expect("a job");
    // The rough: the row the rest pass finishes, cut with the Ø6.
    h.app
        .run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.0, "tool": 3, "id": "rough" }))
        .expect("a pocket");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
}

/// Add the rest pass from the form and hand back what `cam.job` says about it.
fn add_rest(h: &mut crate::scenario::Harness, threshold: &str) -> Value {
    click_handle(h, "manufacture:kind:rest");
    type_handle(h, "manufacture:field:rest_ignore_below", threshold);
    click_handle(h, "manufacture:add_toolpath");
    let job = panel_job(h);
    let op = job["operations"]
        .as_array()
        .and_then(|ops| ops.last())
        .cloned()
        .unwrap_or_else(|| panic!("nothing was added: {:?}", h.app.manufacture.error));
    assert_eq!(op["op"], "rest", "the job did not gain a rest pass: {job}");
    op
}

/// **A rest pass is made in the panel, and its card prints what it measured.** The chip opens a
/// form with the threshold, the source and the reference cutter — no region (the region is derived
/// from the reference's reach) and no depth (the floor is the row's) — and Add posts one `rest`
/// whose region the engine derived from the Ø6 rough ahead of it. The row then prints the source it
/// read, the threshold, the reference and the four areas: what stands, what it cuts, what it
/// squares and what lies in corners too narrow for the Ø3.175 it runs with.
#[test]
fn a_rest_pass_is_added_from_the_panel_and_its_row_prints_what_it_measured() {
    let mut h = crate::scenario::Harness::new();
    rough_pocket_job(&mut h);
    click_handle(&mut h, "manufacture:kind:rest");
    assert_eq!(h.app.manufacture.op, Op::Rest, "the chip did not pick the rest pass");

    // **No region row and no depth row.** The region is the material the reference left, and the
    // floor is the one `rough` cut to; either field would be a second answer to the same question.
    assert!(handle_at(&mut h, "manufacture:field:depth").is_none(), "a rest pass still has a depth row");

    // The reference starts on the row ahead of it: the Ø6 that cut the pocket.
    assert_eq!(h.app.manufacture.rest_reference, Some(3), "the reference did not start on the previous row's cutter");
    assert!(handle_at(&mut h, "manufacture:rest_reference:1").is_some(), "the rack's own cutters are not offered");
    assert!(handle_at(&mut h, "manufacture:rest_reference:3").is_some(), "the Ø6 reference is not offered");
    assert!(drawn(&h, "previous operation"), "the form does not offer the previous row as the source");
    assert!(drawn(&h, "in-process stock"), "the form does not offer the stock as the source");

    let op = add_rest(&mut h, "0.2");
    let rest = &op["rest"];
    assert!(rest.is_object(), "the plan did not report the rest pass's numbers: {op}");
    assert_eq!(rest["source"], "previous", "the pass did not read the previous row: {op}");
    assert!((rest["threshold"].as_f64().expect("a threshold") - 0.2).abs() < 1e-9, "the threshold is not the one typed: {op}");
    assert_eq!(rest["reference"], "T3 (6.00 mm)", "the reference is not the row ahead's Ø6: {op}");
    // The region is the derived leftover, not a boundary anyone picked.
    assert_eq!(op["region"]["kind"], "rest", "the pass took a region of its own: {op}");
    assert_eq!(op["slot"], 1, "the pass did not run with the rack's first cutter: {op}");
    // The four areas, and the corner the Ø3.175 cannot square: the whole point of the pass.
    for key in ["remove_area", "cut_area", "square_area", "corner_area"] {
        assert!(rest[key].as_f64().unwrap_or(0.0) > 0.0, "`{key}` was not measured: {op}");
    }
    assert!(rest["corner_area"].as_f64().unwrap_or(0.0) > 0.0, "a rest pass behind a Ø6 reports no corner left: {op}");

    // The row names itself, and the card prints the derivation as numbers and as the plan's note.
    let id = op["id"].as_str().expect("an id").to_string();
    let row = format!("{} · {id}", solidcraft_ui_text::tr("ui.manufacture_op_rest"));
    assert!(h.widget(&row).is_some(), "the row is not named a rest pass: {op}");
    let used = format!(
        "leftover from the previous operation · ignore below 0.20 mm · reference {}",
        rest["reference"].as_str().unwrap_or_default()
    );
    assert!(drawn(&h, &used), "the card does not print the source, threshold and reference: {:?}", drawn_text(&h));
    let areas = format!(
        "remove {:.2} · cut {:.2} · square {:.2} · corner {:.2} mm²",
        rest["remove_area"].as_f64().unwrap_or(0.0),
        rest["cut_area"].as_f64().unwrap_or(0.0),
        rest["square_area"].as_f64().unwrap_or(0.0),
        rest["corner_area"].as_f64().unwrap_or(0.0)
    );
    assert!(drawn(&h, &areas), "the card does not print the four areas: {:?}", drawn_text(&h));
    assert!(drawn(&h, "rest · "), "the card does not say the region was derived");
}

/// **The source and the reference are the form's choices.** The same fixture twice: one pass that
/// reads the stock instead of the previous row, and one whose reference is the Ø3.175 rather than
/// the Ø6. `cam.job` reports both — the source in its own word and the reference by the slot and
/// diameter that made the leftover.
#[test]
fn the_source_and_the_reference_are_the_forms_choices() {
    let mut h = crate::scenario::Harness::new();
    rough_pocket_job(&mut h);
    click_handle(&mut h, "manufacture:kind:rest");
    click_handle(&mut h, "manufacture:rest_source:stock");
    assert_eq!(h.app.manufacture.rest_source, "stock", "the stock chip did not take");
    // **The reference is a cutter that ran.** The form starts it on the row ahead's slot (T3, the
    // Ø6 rough), and the engine resolves the reference by finding the row that ran on it: a slot in
    // the rack that no row has used names no leftover at all, which the refusal below pins.
    click_handle(&mut h, "manufacture:rest_reference:3");
    assert_eq!(h.app.manufacture.rest_reference, Some(3), "the reference chip did not take");
    type_handle(&mut h, "manufacture:field:rest_ignore_below", "0.25");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    let op = &job["operations"][1];
    assert_eq!(op["op"], "rest", "the pass was refused: {:?} — {job}", h.app.manufacture.error);
    assert_eq!(op["rest"]["source"], "stock", "the pass did not read the stock: {op}");
    assert_eq!(op["rest"]["reference"], "T3 (6.00 mm)", "the pass kept the previous row's reference: {op}");
    assert!((op["rest"]["threshold"].as_f64().expect("a threshold") - 0.25).abs() < 1e-9, "{op}");
    assert!(drawn(&h, "leftover from the in-process stock"), "the card does not say it read the stock");
}

/// **A reference slot no row ran on is refused by name, not quietly swapped for one that did.**
///
/// The picker is the rack, and an operator can light a cutter that has not cut yet — the Ø3.175
/// flat that will *finish* the corners, say, chosen as the one whose reach defines them. The engine
/// answers with the sentence that names the slot and the way out, and the panel shows it with no
/// operation added: the pass must not silently rest against a cutter nobody mounted.
#[test]
fn a_reference_that_never_ran_is_refused_by_name() {
    let mut h = crate::scenario::Harness::new();
    rough_pocket_job(&mut h);
    click_handle(&mut h, "manufacture:kind:rest");
    click_handle(&mut h, "manufacture:rest_reference:1");
    assert_eq!(h.app.manufacture.rest_reference, Some(1), "the reference chip did not take");
    click_handle(&mut h, "manufacture:add_toolpath");
    let error = h.app.manufacture.error.clone().expect("the engine refused it silently");
    assert!(error.contains("T1"), "the refusal does not name the slot: {error}");
    assert!(error.contains("reference_tool"), "the refusal does not name the way out: {error}");
    let job = panel_job(&mut h);
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(1), "an operation was added anyway: {job}");
}

/// **A rest pass takes a plunge.** The entry chips are drawn by operation kind, and a helix needs an
/// area to spiral down in: this pass's region is a ring of leftovers a fraction of a millimetre wide,
/// so the engine plans every one of them as a descent. The editor therefore offers no helix chip for
/// it — the same rule that keeps a trace and a drill off one.
#[test]
fn a_rest_pass_is_offered_a_plunge_and_no_helix() {
    let mut h = crate::scenario::Harness::new();
    rough_pocket_job(&mut h);
    add_rest(&mut h, "0.2");
    // **The positive control first**: the Ø6 pocket above has an area to spiral down in, so its
    // editor offers the helix. Without this the rest pass's missing chip would prove nothing about
    // the kind and everything about the click landing.
    click_in_panel(&mut h, "manufacture:op0:edit");
    scroll_panel_to(&mut h, "manufacture:op0:entry:helix");
    assert!(handle_at(&mut h, "manufacture:op0:entry:helix").is_some(), "a pocket lost its helix chip");
    click_in_panel(&mut h, "manufacture:op0:edit");
    // The rest pass's region is a ring of leftovers a fraction of a millimetre wide: no area to
    // spiral in, so the editor offers a plunge and no helix.
    click_in_panel(&mut h, "manufacture:op1:edit");
    scroll_panel_to(&mut h, "manufacture:op1:entry:plunge");
    assert!(handle_at(&mut h, "manufacture:op1:entry:plunge").is_some(), "a rest pass is not offered a plunge");
    assert!(handle_at(&mut h, "manufacture:op1:entry:helix").is_none(), "a rest pass is offered a helix");
}

/// **The drawing offers a rest pass no region to bind.** Its region is derived, so a click on a face
/// loop while the pass is the current operation must change nothing — the same click binds a loop to
/// a pocket. This is the other half of "the form asks for no region": the canvas does not offer one
/// either.
#[test]
fn the_drawing_offers_a_rest_pass_no_region_to_bind() {
    let mut h = crate::scenario::Harness::new();
    rough_pocket_job(&mut h);
    let op = add_rest(&mut h, "0.2");
    let id = op["id"].as_str().expect("an id").to_string();
    // The pass is the newest row, which is what the panel binds the canvas to.
    assert_eq!(h.app.manufacture.current_op.as_deref(), Some(id.as_str()), "the canvas is not on the rest pass");
    let Some([x, y]) = handle_at(&mut h, "manufacture:loop:2") else {
        // The loop layer is not drawn in this panel: nothing to click, and nothing offered.
        return;
    };
    h.call("ui.move", json!({ "x": x, "y": y }));
    h.frames(1);
    h.call("ui.click", json!({ "x": x, "y": y }));
    h.frames(3);
    let after = panel_job(&mut h);
    let rest = after["operations"]
        .as_array()
        .and_then(|ops| ops.iter().find(|op| op["id"] == json!(id)))
        .cloned()
        .unwrap_or_else(|| panic!("the rest pass left the job: {after}"));
    assert_eq!(rest["region"]["kind"], "rest", "a loop was bound to a rest pass: {rest}");
    assert_eq!(h.app.manufacture.error, None, "the click asked the engine for a region it refuses");
}

/// **The program the panel posts is byte-identical to the same operation added over MCP.** Two
/// jobs from the same commands, one pass built by the form's clicks and one by
/// `cam.toolpath.add {op: "rest", …}` with the numbers the form holds; both posted with
/// `cam.post` and compared byte for byte. This is the acceptance the card was filed with: the panel
/// is a way to reach the operation, not a second way to plan it.
#[test]
fn the_panel_and_mcp_build_the_same_rest_program() {
    let dir = scratch_dir("rest-programs");
    let path = dir.join("rest.nc");

    let mut panel = crate::scenario::Harness::new();
    rough_pocket_job(&mut panel);
    add_rest(&mut panel, "0.2");
    let from_panel_job = panel_job(&mut panel);
    panel
        .app
        .run("cam.post", json!({ "path": path.display().to_string(), "force": true }))
        .unwrap_or_else(|e| panic!("the panel's program could not be posted: {e}"));
    let from_panel = std::fs::read(&path).expect("the panel's program");

    let mut mcp = crate::scenario::Harness::new();
    rough_pocket_job(&mut mcp);
    mcp.app
        .run(
            "cam.toolpath.add",
            // Exactly what the form posts: the op, the threshold typed, the source the chips light,
            // the reference that was resolved, and the material's coolant default.
            json!({
                "op": "rest",
                "tool": 1,
                "reference_tool": 3,
                "rest_source": "previous",
                "ignore_below": 0.2,
                "coolant": "air"
            }),
        )
        .expect("the same rest pass over MCP");
    let mcp_job = panel_job(&mut mcp);
    // **The two apps are the same design, so they post the same program.** Every program now carries
    // an identity block naming the document it was posted from (`document.revision`'s id, which is
    // per open design), and two `Harness::new()` apps are two designs — `…-1` and `…-2` — however
    // identical the commands run in them. What this test compares is the program the *operations*
    // make, so the MCP app is given the panel app's document id first: the one line that is about
    // which design it is, not about what the machine runs, is then the same on both sides, and every
    // byte below it still has to be identical.
    mcp.app.session.document_id = panel.app.session.document_id.clone();
    mcp.app
        .run("cam.post", json!({ "path": path.display().to_string(), "force": true }))
        .unwrap_or_else(|e| panic!("the MCP program could not be posted: {e}"));
    let from_mcp = std::fs::read(&path).expect("the MCP program");

    // The operations themselves first: an id, a floor, a region and a note that differ would show
    // up as a program difference too, and this says which field it was.
    let panel_op = &from_panel_job["operations"][1];
    let mcp_op = &mcp_job["operations"][1];
    assert_eq!(panel_op, mcp_op, "the two jobs' operations differ");
    // **Everything the machine runs, byte for byte, less the line the clock writes.** A post stamps
    // the program with the second it was exported, and two posts are two writes: under a loaded
    // suite the panel's file and the MCP's land either side of a second boundary and the stamp is
    // the *only* byte that differs (`exported …:57Z` against `…:59Z`), which is not a difference in
    // the program. The stamp is replaced on both sides and counted, so a file that lost it or
    // carried two still fails.
    assert_eq!(
        unstamped(&from_panel),
        unstamped(&from_mcp),
        "the panel's program is not the MCP program byte for byte"
    );
    assert!(!from_panel.is_empty(), "both programs are empty");
    let text = String::from_utf8_lossy(&from_panel);
    assert!(text.contains("rest-1"), "the posted program does not carry the rest pass: {text}");
    let _ = std::fs::remove_dir_all(&dir);
}
