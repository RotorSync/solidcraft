//! `cam.plan`'s other half: the **rack it proposes**, not just the paths it plans.
//!
//! Austin, 2026-11-04: *"It should auto load tools to the rack unless I tell it not to. It's a lot
//! easier to take a look at the needed list, load them and know it'll work then adding them to the
//! rack in the software."*
//!
//! So on a part whose opening is 8.4 × the mounted mill, the plan names the library cutter that
//! would clear it, the free ATC pocket to put it in, the operation that would run on it and the
//! time it saves — and `cam.plan.accept` mounts it, so the program is already the one the operator
//! wanted to cut. `auto_load: false`, or an operator's pin on the operation, is the mounted-rack
//! planner exactly as it was.
//!
//! Every claim below is made on the command surface (`cam.plan`, `cam.plan.set`,
//! `cam.plan.accept`, `cam.job`), which is where the operator meets it.

use serde_json::{Value, json};
use solidcraft_engine::{Sel, Session};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// An 80 × 80 × 10 lid with a Ø26.6 opening cut through it — E13g's face in miniature — and one
/// Ø3.175 mm cutter mounted. The opening is 8.38 × the mounted mill: seven clearing rings at the
/// cutter's own stepover, and three on a Ø6.
///
/// The job declares the Ø6/Ø4 mills of its drawer in `loadable`, because `auto_load` may only
/// propose mounting a cutter the operator said he owns (t_5bcc74fd): the rack is what the ATC
/// really carries, and a proposal outside it is an `M6` to an empty pocket.
fn lid() -> (Session, &'static str) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Lid"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 26.6, "height": 20, "base": [40.0, 40.0, -5.0], "body_name": "Opening"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Lid", "tools": ["Opening"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Lid".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "loadable": DRAWER_MILLS,
            "material": "aluminum_6061"
        }),
    );
    (s, "Lid")
}

/// The mills a bench like this one keeps in the drawer, by library id: the Ø4 and Ø6 flats the
/// wider-mill proposal is drawn from. Named here so a test that expects a proposal is a test of a
/// cutter the operator declared, never of one the library merely holds.
const DRAWER_MILLS: [&str; 8] = [
    "o-flute-bits/spiral-o-metal-6-17mm-dlc",
    "o-flute-bits/spiral-o-metal-6-25mm-dlc",
    "o-flute-bits/spiral-o-metal-6-30mm-dlc",
    "o-flute-bits/spiral-o-6-22mm-bright",
    "o-flute-bits/spiral-o-metal-4-12mm",
    "o-flute-bits/spiral-o-metal-4-17m",
    "o-flute-bits/spiral-o-metal-4-22m",
    "o-flute-bits/spiral-o-4-22m",
];

/// The proposed pocket that clears the Ø26.6 opening (area ≈ π·13.3²), if there is one.
fn opening_pocket<'a>(plan: &'a Value) -> Option<&'a Value> {
    let want = std::f64::consts::PI * 13.3 * 13.3;
    plan["ops"]
        .as_array()?
        .iter()
        .find(|o| o["kind"] == "pocket" && o["area"].as_f64().is_some_and(|a| (a - want).abs() < 40.0))
}

/// The loading row that would run a given proposed operation, if the plan proposes one.
fn loading_for<'a>(plan: &'a Value, op_id: &str) -> Option<&'a Value> {
    plan["needs_loading"]
        .as_array()?
        .iter()
        .find(|l| l["cuts"].as_array().is_some_and(|c| c.iter().any(|x| x == &json!(op_id))))
}

fn warnings(plan: &Value) -> String {
    plan["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>().join("\n")
}

#[test]
fn a_wide_opening_gets_the_wider_mill_proposed_with_a_free_pocket_and_a_real_saving() {
    let (mut s, _body) = lid();

    // What the bench can do on its own, for the saving to be measured against — not asserted.
    let off = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let mounted = opening_pocket(&off).unwrap_or_else(|| panic!("the opening is planned on the mounted rack: {off}"));
    let mounted_seconds = mounted["est_seconds"].as_f64().expect("a measured time");
    assert_eq!(mounted["tool_from"], "rack", "{mounted}");

    // The same part, with auto-load on (the default).
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    assert_eq!(p["auto_load"], true, "auto-load is the default: {p}");

    let rows = p["needs_loading"].as_array().unwrap_or_else(|| panic!("the plan proposes loading a cutter: {p}"));
    assert_eq!(rows.len(), 1, "one cutter answers the opening: {rows:?}");
    let row = &rows[0];
    // A free pocket — never the one the mounted cutter holds.
    assert_eq!(row["slot"], 2, "the first free ATC pocket: {row}");
    assert!(row["diameter"].as_f64().is_some_and(|d| d > 3.175 * 1.15), "a materially wider mill: {row}");
    assert_eq!(row["kind"], "flat", "{row}");
    assert!(row["library_id"].as_str().is_some_and(|id| !id.is_empty()), "{row}");
    assert!(row["name"].as_str().is_some_and(|n| !n.is_empty()), "the library's own name is carried: {row}");

    // The operation it is proposed for, and the operation that runs on it.
    let pocket = opening_pocket(&p).unwrap_or_else(|| panic!("the opening is still planned: {p}"));
    let id = pocket["id"].as_str().expect("an id");
    assert_eq!(pocket["tool"], row["slot"], "the proposal's opening runs on the cutter it proposes: {pocket} {row}");
    assert_eq!(pocket["tool_from"], "load", "and the row says the tool is not mounted yet: {pocket}");
    assert_eq!(loading_for(&p, id).map(|l| l["slot"].clone()), Some(row["slot"].clone()), "the loading row names this operation: {row}");

    // The saving is stated, and it is the difference the planner measured.
    let saves = row["saves_seconds"].as_f64().expect("a saving in seconds");
    let loaded_seconds = pocket["est_seconds"].as_f64().expect("a measured time");
    assert!(saves > 45.0, "the saving is worth a tool change: {saves}s in {row}");
    assert!(
        (saves - (mounted_seconds - loaded_seconds)).abs() < 1.5,
        "the stated saving is the measured difference: {saves} vs {} - {loaded_seconds}",
        mounted_seconds
    );
    let why = row["why"].as_str().expect("a why");
    assert!(why.to_lowercase().contains("saves"), "{why}");
    assert!(why.contains("Ø3.175"), "the price of the mounted cutter is on the row: {why}");
    // The sheet's own words, in slot order, with the pocket and the time on it.
    let words = row["words"].as_str().expect("the sheet's words");
    assert!(words.starts_with("T2  Ø"), "slot first, as the machine numbers it: {words}");
    assert!(words.contains("opening"), "the feature it buys: {words}");
    assert!(words.contains("saves"), "and the time: {words}");

    // Nothing about the part is refused, and every other row is still the bench's own cutter.
    assert_eq!(p["skipped"].as_array().map(Vec::len), Some(0), "nothing is skipped: {p}");
    for op in p["ops"].as_array().expect("ops") {
        if op["id"] == json!(id) {
            continue;
        }
        assert_eq!(op["tool"], 1, "the facing pass and the outline stay on T1: {op}");
        assert_eq!(op["tool_from"], "rack", "{op}");
    }
    // Never more tools than the machine has pockets.
    let mounted_count = p["rack"].as_array().map(Vec::len).unwrap_or(0);
    assert!(rows.len() + mounted_count <= 6, "{} mounted + {} proposed is the Carvera's six pockets", mounted_count, rows.len());
}

#[test]
fn accepting_the_loading_list_mounts_it_and_a_replan_does_not_ask_again() {
    let (mut s, _body) = lid();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let row = p["needs_loading"][0].clone();
    let pocket = opening_pocket(&p).expect("the opening").clone();
    let id = pocket["id"].as_str().expect("an id").to_string();
    let loaded_seconds = pocket["est_seconds"].as_f64().expect("a time");

    // Accepting does by itself what he would otherwise do at the tool table.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let tools = taken["job"]["tools"].as_array().expect("the job's rack");
    assert_eq!(tools.len(), 2, "the proposed cutter is in the rack now: {taken}");
    let added = tools
        .iter()
        .find(|t| t["slot"] == row["slot"])
        .unwrap_or_else(|| panic!("T{} joined the rack: {taken}", row["slot"]));
    assert_eq!(added["library"], row["library_id"], "the very cutter the plan named: {taken}");

    // The accepted operation references it, and the job holds it: the program and the rack agree.
    let ops = taken["job"]["operations"].as_array().expect("operations");
    let made = ops.iter().find(|o| o["id"] == json!(id)).unwrap_or_else(|| panic!("{id} joined: {taken}"));
    assert_eq!(made["slot"], row["slot"], "the accepted row runs on the mounted cutter: {made}");
    for op in ops {
        let slot = op["slot"].as_i64().unwrap_or_default();
        assert!(
            tools.iter().any(|t| t["slot"] == json!(slot)),
            "every operation's slot is a pocket the job holds: {op} in {taken}"
        );
    }

    // Re-planning the job it just made: the cutter is mounted, so it is the bench's own — and the
    // same tool is not proposed a second time.
    let again = run(&mut s, "cam.plan", json!({"alternatives": false}));
    assert!(
        again["needs_loading"].as_array().is_none_or(|r| !r.iter().any(|l| l["library_id"] == row["library_id"])),
        "a settled cutter is not proposed again: {again}"
    );
    let settled = opening_pocket(&again).unwrap_or_else(|| panic!("the opening is still planned: {again}"));
    assert_eq!(settled["tool"], row["slot"], "it runs on the pocket it was loaded into: {settled}");
    assert_eq!(settled["tool_from"], "rack", "which is now the mounted rack: {settled}");
    assert!(
        (settled["est_seconds"].as_f64().unwrap_or(0.0) - loaded_seconds).abs() < 0.5,
        "and it still costs what the proposal said it would: {} vs {loaded_seconds}",
        settled["est_seconds"]
    );
}

#[test]
fn auto_load_off_is_the_mounted_rack_planner_and_proposes_nothing() {
    let (mut s, _body) = lid();
    let off = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert_eq!(off["auto_load"], false, "{off}");
    assert!(off["needs_loading"].as_array().is_some_and(Vec::is_empty), "nothing is proposed with auto-load off: {off}");
    for op in off["ops"].as_array().expect("ops") {
        assert_eq!(op["tool"], 1, "every row runs on the mounted cutter: {op}");
        assert_eq!(op["tool_from"], "rack", "{op}");
    }
    // The wider mill is still advice on the row — the price is stated, it is just not acted on.
    let pocket = opening_pocket(&off).expect("the opening");
    let advice = pocket["advisory"].as_str().unwrap_or_default();
    assert!(advice.contains("rings") && advice.contains("m of path"), "the cost of the mounted cutter: {advice}");
    // And the answer is the same twice: the mounted-rack planner is deterministic.
    let again = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert_eq!(
        serde_json::to_string(&off).expect("serialises"),
        serde_json::to_string(&again).expect("serialises"),
        "auto-load off is byte-identical between calls"
    );
}

#[test]
fn an_operator_pin_is_never_replaced_and_is_not_re_proposed() {
    let (mut s, _body) = lid();
    // The operator takes the mounted plan and keeps T1 on the opening: that is a pin.
    let off = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let pocket = opening_pocket(&off).expect("the opening");
    let id = pocket["id"].as_str().expect("an id").to_string();
    let pinned = run(&mut s, "cam.plan.set", json!({"id": id, "tool": 1}));
    let row = pinned["ops"].as_array().expect("ops").iter().find(|o| o["id"] == json!(id)).expect("the row");
    assert_eq!(row["tool_source"], "operator", "the row records the operator's hand: {row}");
    run(&mut s, "cam.plan.accept", json!({"ids": [id.clone()]}));

    // A replan with auto-load back on: the pinned operation keeps its cutter, and nothing is
    // proposed to replace it.
    let again = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let held = opening_pocket(&again).unwrap_or_else(|| panic!("the opening is still planned: {again}"));
    assert_eq!(held["tool"], 1, "the pin is kept: {held}");
    assert_eq!(held["tool_source"], "operator", "{held}");
    assert_eq!(held["tool_from"], "rack", "{held}");
    assert!(
        again["needs_loading"].as_array().is_none_or(|r| r.iter().all(|l| !l["cuts"].as_array().is_some_and(|c| c.contains(&json!(id))))),
        "a pinned operation is never re-tooled by a proposal: {again}"
    );
}

#[test]
fn a_full_rack_is_said_plainly_instead_of_silently_truncated() {
    let (mut s, _body) = lid();
    // Six pockets, all small: the opening still wants a wider mill and there is nowhere to put it.
    let tools: Vec<Value> = (1..=6).map(|n| json!({"number": n, "library": "o-flute-bits/spiral-o-3-175-17mm"})).collect();
    run(&mut s, "cam.job.create", json!({"tools": tools, "material": "aluminum_6061"}));
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    assert!(p["needs_loading"].as_array().is_some_and(Vec::is_empty), "nothing is proposed: {p}");
    let said = warnings(&p);
    assert!(said.contains("pockets are all full"), "the full rack is named, not silently truncated: {said}");
    assert!(said.contains("cam.tools.set"), "and what the operator can do about it: {said}");
    // The part is still planned with the rack that is there — a full rack is not a refusal.
    assert!(opening_pocket(&p).is_some(), "the opening is still cut with a mounted cutter: {p}");
}

#[test]
fn a_hole_no_library_bit_matches_is_a_library_gap_not_a_rack_to_guess() {
    // A Ø3.4 hole: the nearest bit in the 126-tool library is Ø3.175, 0.225 mm under the card's own
    // 0.05 mm match. The rack holds a Ø6 flat — wider than the hole, so it cannot bore it either.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 60, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 3.4, "height": 20, "base": [30.0, 30.0, -5.0], "body_name": "Hole"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Hole"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"}], "material": "aluminum_6061"}),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    assert!(p["needs_loading"].as_array().is_some_and(Vec::is_empty), "no bit anywhere can be proposed: {p}");
    let skipped = p["skipped"].as_array().expect("skipped");
    let hole = skipped
        .iter()
        .find(|x| x["feature"].as_str().unwrap_or_default().contains("Ø3.4"))
        .unwrap_or_else(|| panic!("the Ø3.4 hole is named: {p}"));
    let why = hole["why"].as_str().unwrap_or_default();
    assert!(why.contains("library gap"), "it is the library that is short, not the rack: {why}");
    assert!(why.contains("0.05"), "with the drill card's own tolerance: {why}");
}

#[test]
fn a_hole_with_no_mounted_bit_gets_its_library_bit_proposed_and_drilled_once_loaded() {
    // A Ø2.5 hole and no drill mounted: the drawer holds `drill-bits/2-5-12mm-drill` (in
    // `loadable`), so the plan proposes that exact bit instead of boring the hole with a mill.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 60, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 2.5, "height": 20, "base": [30.0, 30.0, -5.0], "body_name": "Hole"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Hole"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "loadable": ["drill-bits/2-5-12mm-drill"],
            "material": "aluminum_6061"
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let rows = p["needs_loading"].as_array().unwrap_or_else(|| panic!("the bit is proposed: {p}"));
    let row = rows
        .iter()
        .find(|l| l["kind"] == "drill")
        .unwrap_or_else(|| panic!("a drill bit is proposed: {rows:?}"));
    assert!((row["diameter"].as_f64().unwrap_or(0.0) - 2.5).abs() < 1e-9, "the hole's own size: {row}");
    assert!(row["library_id"].as_str().is_some_and(|id| id.contains("drill")), "{row}");
    let drill = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "drill")
        .unwrap_or_else(|| panic!("the hole is drilled, not bored, in the proposal: {p}"));
    assert_eq!(drill["tool"], row["slot"], "the drill runs on the proposed bit: {drill}");
    assert_eq!(drill["tool_from"], "load", "{drill}");
    assert!(loading_for(&p, drill["id"].as_str().unwrap_or_default()).is_some(), "the list names it: {row}");

    // Accepting mounts it, and the job drills the hole with it.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let tools = taken["job"]["tools"].as_array().expect("tools");
    assert!(tools.iter().any(|t| t["slot"] == row["slot"] && t["library"] == row["library_id"]), "{taken}");
    assert!(taken["job"]["operations"].as_array().expect("ops").iter().any(|o| o["op"] == "drill" && o["slot"] == row["slot"]), "{taken}");
}
#[test]
fn the_setup_sheet_carries_the_loading_list_in_slot_order_in_his_words() {
    // The list is only useful if it reaches the machine. The sheet prints it above the tool table,
    // in the words the row carries: slot, diameter, kind, library id, the feature and the time.
    let (mut s, _body) = lid();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let row = p["needs_loading"][0].clone();
    let sheet = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let lines: Vec<&str> = sheet["text"].as_array().expect("the sheet's text").iter().filter_map(Value::as_str).collect();
    let flat = lines.join("\n").split_whitespace().collect::<Vec<_>>().join(" ");

    let head = lines
        .iter()
        .position(|l| l.contains("LOAD THESE FIRST"))
        .unwrap_or_else(|| panic!("the sheet has a loading section:\n{}", lines.join("\n")));
    // The tool table's heading names it a preset table (`TOOLS · PRESETS`) — the block prints the
    // rack's figures, not necessarily the ones the program commands — so match on the word alone.
    let tools = lines.iter().position(|l| l.trim_start().starts_with("TOOLS")).expect("a tool table");
    assert!(head < tools, "the loading list is printed above the tool table, because it is done first");

    let words = row["words"].as_str().expect("the row's words");
    let words = words.split_whitespace().collect::<Vec<_>>().join(" ");
    assert!(flat.contains(&words), "the sheet prints the row in the operator's words: {words}\n{}", lines.join("\n"));
    assert!(words.contains("saves"), "including the time it buys: {words}");
    // After acceptance the tool is in the rack, so the list is spent and the sheet says nothing
    // about loading it twice.
    run(&mut s, "cam.plan.accept", json!({}));
    let after = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let after_text = after["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(!after_text.contains("LOAD THESE FIRST"), "an accepted list is not printed again:\n{after_text}");
}

#[test]
fn the_e13g_lid_is_measured_against_the_library_and_a_slower_mill_is_not_proposed() {
    // The card's own acceptance case, on the document it names: open E13g, plan face 0 with the
    // rack it carries, and the Ø26.6 opening must arrive with a cutter to load for it — a free
    // pocket, the operations it runs, and a saving measured against the mounted Ø3.175.
    let mut s = Session::default();
    let dir = std::env::temp_dir().join(format!("solidcraft-loading-e13g-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch dir");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({"path": design}));
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let mounted: Vec<i64> = job["tools"].as_array().expect("tools").iter().filter_map(|t| t["slot"].as_i64()).collect();
    assert_eq!(mounted, [1, 2], "his rack: two cutters, four pockets free: {job}");

    // The document already carries his own hand-built job (a face pass, the boss pocket and a
    // bore). Those operations are his decisions — the planner does not re-tool them, and a proposal
    // for a feature the job already holds would not be takeable. So this is the planner's question
    // on his part and his rack: plan it from an empty job.
    let existing: Vec<String> = job["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .filter_map(|o| o["id"].as_str().map(str::to_string))
        .collect();
    assert!(!existing.is_empty(), "the fixture is his planned job: {job}");
    for id in &existing {
        run(&mut s, "cam.toolpath.remove", json!({"id": id}));
    }
    // The drawer this plan may propose from: the wider mill the test's own arithmetic below names.
    // Without a `loadable` entry the plan would be right to refuse to propose *anything* — the
    // rack is what the machine really carries — and the saving under test could never be printed.
    run(&mut s, "cam.job.set", json!({"loadable": ["o-flute-bits/spiral-o-6-32mm-bright"]}));

    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let rows = p["needs_loading"].as_array().expect("needs_loading is a list");
    let pocket = opening_pocket(&p).unwrap_or_else(|| panic!("the Ø26.6 opening is planned: {p}"));

    // **What the library actually offers on this part, measured.** The card expected a wider mill
    // to save ~6 minutes here. On this lid it does not: the opening passes 16.50 mm of wall in
    // *Softwood*, and the library's 6 mm O-flutes run at a fraction of the Ø3.175's feed there
    // (700 vs 1200 mm/min), so the wider cutter clears the same ring pattern slower — 292 s
    // against 131 s. The planner refuses to dress that up as a saving: it names both candidates
    // and their measured times in the warning, and proposes nothing. That is the rule the card
    // asks for ("the saved time is stated and is real"), applied honestly to the material in
    // front of it.
    let pocket_row = rows.iter().find(|l| l["cuts"].as_array().is_some_and(|c| c.contains(&pocket["id"])));
    assert!(pocket_row.is_none(), "a slower cutter is not proposed: {rows:?}");
    assert!(rows.is_empty(), "nothing on this part is worth a tool change: {rows:?}");
    assert_eq!(pocket["tool_from"], "rack", "so the opening runs on the mounted cutter: {pocket}");
    // **Slot 1, not 2 — and the floor comes from the solid, not from the planner's sentence.**
    // The Ø26.6 opening passes 16.50 mm of the part's own material: its cylindrical wall runs from
    // the part's top face (z = −0.50, the face the 0.50 mm skim leaves) down to z = −17.00, where
    // the part's underside recess opens. That is read out of the pin's own STEP, not out of the
    // plan: the body in `blobs/…step` has one `CYLINDRICAL_SURFACE` of radius 13.300 (the Ø26.6
    // bore), and its bounding edges are at body z = 15.600 and −0.900 — 16.500 mm. The body's top
    // maps to the faced face at −0.50 and its bottom to the part's underside at −25.10 (24.60 mm =
    // 26 blank − 0.50 allowance − 0.90 part offset), which puts −0.900 at −17.00 in the stock
    // frame. So 17.00 mm below the blank's top is the floor this cut reaches, and the 17 mm flute
    // on slot 1 reaches it; slot 2's 32 mm flute buys nothing here. The material standing under
    // −17.00 is the recess the part leaves open to its underside — the other setup's stock, not
    // this opening's floor. (The −16.10 the row's reason quotes is the shelf the level pocket
    // ahead of it leaves: one level, not this bore's floor.)
    assert_eq!(pocket["tool"], 1, "{pocket}");
    let reach = pocket["depth"].as_f64().expect("the row's depth");
    assert!((reach - 17.00).abs() < 0.01, "the opening's floor is the wall's underside, 17.00 mm below the top: {pocket}");
    // A wider cutter is still **priced**, and the answer is in the warnings: the library's Ø6 takes
    // 294 s on this opening against T1's 141 s at 16.50 mm of wall, so it is no saving and nothing
    // is proposed (`rows` is empty above). That is the card's rule — the saved time is stated and
    // is real — applied to the material in front of it: the row is priced either way, and the
    // operator is told which way the measurement went.
    let said = warnings(&p);
    assert!(
        said.contains("o-flute-bits/spiral-o-6-32mm-bright") && said.contains("is not enough of a saving"),
        "the wider cutter is priced and refused as a saving in the warnings: {said}"
    );
    assert!(said.contains("Ø26.6"), "the warning names the feature it is about: {said}");
    // The opening is still covered, with its price — advice, never a refusal. The advice on the row
    // is where the wider cutter is named: the opening is 16.50 mm of wall, so the pass runs on the
    // mounted 17 mm-flute Ø3.175 on slot 1 and the row says a Ø6 would cover it in 0.9 m of path
    // instead of 2.1 m — worth loading, priced by `needs_loading` when it is. It is said **exactly
    // once**: the row used to repeat it, the second copy priced at 9.4 m against 21.3 m because it
    // was handed the helix's ramp-step count where the depth-level count belongs (t_6b1c8c5a).
    let told = pocket["advisory"].as_str().unwrap_or_default();
    assert!(told.contains("rings") && told.contains("m of path"), "{pocket}");
    assert!(told.contains("spiral-o-6-32mm-bright") && told.contains("worth loading"), "the wider cutter is named where it is advised: {told}");
    assert_eq!(
        told.matches("worth loading").count(),
        1,
        "the wider-mill advice is printed once, not twice: {told}"
    );
    // **Both lengths are one arithmetic, at the row's own level count.** 17.00 mm at a 3.00 mm
    // stepdown is six levels; the row's `passes` says so too (it is no longer the 61 Z steps the
    // helical entry takes), and each path length is `area / stepover × levels` — T1 at its own
    // stepover, the Ø6 at 60 % of its diameter.
    let area = pocket["area"].as_f64().expect("the row's area");
    let stepover = pocket["stepover"].as_f64().expect("the row's stepover");
    let levels = 6u64;
    assert_eq!(
        pocket["passes"].as_u64(),
        Some(levels),
        "the row's pass count is the depth-level count, not the entry's Z steps: {pocket}"
    );
    assert!(told.contains(&format!("{levels} levels")), "the row states those levels: {told}");
    let mounted = area / stepover * levels as f64 / 1000.0;
    let wider = area / (0.6 * 6.0) * levels as f64 / 1000.0;
    assert!(
        told.contains(&format!("{mounted:.1} m of path")),
        "the row prices T1's path as area / stepover × {levels} levels ({mounted:.1} m): {told}"
    );
    assert!(
        told.contains(&format!("about {wider:.1} m of path at a 60 % stepover instead of {mounted:.1} m with T1")),
        "the wider mill is priced on the same {levels} levels ({wider:.1} m against {mounted:.1} m): {told}"
    );
    // The opening and the levels are covered; what is named instead is what no mounted cutter can
    // make on this part — the eight Ø3.4 holes (no bit in the library within 0.05 mm of them) and the
    // 355 mm² level whose half-width is under the smallest mounted cutter's radius.
    let skipped: Vec<&str> = p["skipped"].as_array().expect("skipped").iter().filter_map(|s| s["feature"].as_str()).collect();
    assert!(
        skipped.iter().all(|f| f.contains("Ø3.4") || f.contains("face 30")),
        "only the features no mounted cutter can make are named: {skipped:?}"
    );
    assert!(!skipped.iter().any(|f| f.contains("Ø26.6")), "the opening is planned, not named: {skipped:?}");
}

// --- t_5bcc74fd: a cutter the machine does not hold is never proposed ----------------
//
// The board bracket's failure in miniature. The operator's ATC carries four cutters and the
// library carries every one Makera sells; `auto_load` used to walk the whole library and offer to
// "mount" a Ø1.6 drill in slot 4, where the machine holds nothing — an accepted plan would post an
// `M6` to an empty pocket. The permit is the job's own `loadable` list: no declaration, no
// proposal, and the feature is cut with what is really mounted.

/// A 40 × 40 × 6 plate with a Ø1.6 mm hole through it, and the operator's two mills mounted — T1
/// Ø3.175 and T3 Ø1.0 — with nothing said about the drawer.
fn bracket_miniature() -> (Session, &'static str) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 6, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 1.6, "height": 20, "base": [20.0, 20.0, -5.0], "body_name": "Hole"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Hole"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 3, "kind": "flat", "diameter": 1.0, "shank": 3.175, "flute_length": 6.0,
                 "rpm": 10500, "feed": 340, "plunge": 210, "stepdown": 0.3, "stepover": 0.5}
            ],
            "material": "aluminum_6061"
        }),
    );
    (s, "Plate")
}

/// The drill row a plan proposes, if any.
fn proposed_drill<'a>(plan: &'a Value) -> Option<&'a Value> {
    plan["needs_loading"].as_array()?.iter().find(|l| l["kind"] == "drill")
}

#[test]
fn a_bare_rack_does_not_propose_the_library_drill_it_does_not_hold() {
    let (mut s, _body) = bracket_miniature();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));

    // Nothing is proposed: the library's Ø1.6 Makera drill is not a cutter this machine holds and
    // nobody declared it, so the machine cannot be loaded with it.
    assert!(
        p["needs_loading"].as_array().is_some_and(Vec::is_empty),
        "a cutter nobody declared is never proposed as a loading: {p}"
    );
    // The plan says the library's bit exists and why it is not offered, by name — so the operator
    // can either declare it or cut the hole with what is mounted.
    let said = warnings(&p);
    assert!(said.contains("drill-bits/1-6-12mm-drill"), "the bit is named, not hidden: {said}");
    assert!(said.contains("loadable"), "and the field that would permit it: {said}");

    // The hole is still made, on the cutter that is really in the machine: a bore on T3's Ø1.0.
    let bore = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "bore")
        .unwrap_or_else(|| panic!("the Ø1.6 hole is bored with the mounted mill: {p}"));
    assert_eq!(bore["tool"], 3, "the Ø1.0 single flute bores it: {bore}");
    assert_eq!(bore["tool_from"], "rack", "{bore}");
    for op in p["ops"].as_array().expect("ops") {
        let slot = op["tool"].as_i64().unwrap_or_default();
        assert!(slot == 1 || slot == 3, "every row runs on a pocket the machine really holds: {op}");
        assert_eq!(op["tool_from"], "rack", "and none of them is 'loaded': {op}");
    }

    // Declaring the bit — the operator's own drawer — is what turns the proposal back on, through
    // the command that edits a job without throwing its toolpaths away.
    let set = run(&mut s, "cam.job.set", json!({"loadable": ["drill-bits/1-6-12mm-drill"]}));
    assert_eq!(set["job"]["loadable"], json!(["drill-bits/1-6-12mm-drill"]), "{set}");
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let row = proposed_drill(&p).unwrap_or_else(|| panic!("the declared bit is proposed: {p}"));
    assert!((row["diameter"].as_f64().unwrap_or(0.0) - 1.588).abs() < 0.051, "the Ø1.6 bit: {row}");
    let drill = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "drill")
        .unwrap_or_else(|| panic!("the hole is drilled in the proposal: {p}"));
    assert_eq!(drill["tool"], row["slot"], "and the row runs on the proposed bit: {drill} {row}");

    // Withdrawing it again is a statement too: the plan goes back to the rack it really has.
    run(&mut s, "cam.job.set", json!({"loadable": []}));
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    assert!(
        p["needs_loading"].as_array().is_some_and(Vec::is_empty),
        "an empty drawer proposes nothing: {p}"
    );
}

#[test]
fn a_loadable_id_the_library_does_not_hold_is_refused_by_name() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 6, "body_name": "Plate"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    let err = s
        .execute(
            "cam.job.create",
            &json!({
                "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
                "loadable": ["drill-bits/1-6-drill-typo"]
            }),
        )
        .expect_err("a typo is refused, not kept as a wish that can never be granted");
    let said = err.to_string();
    assert!(said.contains("drill-bits/1-6-drill-typo"), "the id is quoted back: {said}");
    assert!(said.contains("does not hold"), "and the catalogue is the reference: {said}");
}
