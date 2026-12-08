//! Tests for `cam.job.set`: the job's blank, the part's place in it, where it is clamped and the
//! clearance heights, edited **in place**.
//!
//! The card this suite exists for: the Manufacture panel's stock fields only ever reached the
//! engine through `cam.job.create`, so correcting a blank size re-created the job and took every
//! toolpath, the work origin and the rack's flute lengths with it. Measured on a live instance,
//! `cam.job.create {stock: [50, 28, 10.025]}` on a job holding one contour answered
//! `ops [] · origin "bottom-left corner" · tools [(1, None, None)]`.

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

fn job(s: &mut Session) -> Value {
    run(s, "cam.job", json!({}))["job"].clone()
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn op_ids(job: &Value) -> Vec<String> {
    job["operations"].as_array().into_iter().flatten().filter_map(|o| o["id"].as_str().map(str::to_string)).collect()
}

/// A 40 × 22 × 10 plate with a job on its top face, one contour, an explicit blank and the rack
/// entry an operator would have typed — the flute and overall lengths the post's banner and
/// `cam.verify`'s shank clearance are read from.
fn contoured_job() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 22, "height": 10, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [47.824, 25.672, 10.025],
            "tools": [{
                "number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 12000,
                "flute_length": 17.0, "overall_length": 38.0,
            }],
        }),
    );
    run(&mut s, "cam.job.origin", json!({"kind": "stock_corner", "corner": "front_right", "side": "top"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    s
}

/// **The card's own acceptance.** On a job holding a contour, the blank goes from
/// 47.824 × 25.672 × 10.025 to 50 × 28 × 10.05 and the contour, its depth, the work origin and the
/// rack's two lengths are all still there — and `cam.verify` re-runs on the blank as it now is.
#[test]
fn changing_the_blank_keeps_the_contour_the_origin_and_the_rack() {
    let mut s = contoured_job();
    let before = job(&mut s);
    assert_eq!(op_ids(&before), vec!["contour-1".to_string()], "the fixture holds one contour: {before}");
    let origin_before = before["origin"]["label"].as_str().expect("an origin label").to_string();
    assert!(origin_before.contains("front-right"), "the fixture's zero is the blank's front-right corner: {origin_before}");
    let verify_before = run(&mut s, "cam.verify", json!({}));
    let cells_before = verify_before["checked"]["cells"].as_u64().expect("cells");

    let after = run(&mut s, "cam.job.set", json!({"stock": [50.0, 28.0, 10.05]}))["job"].clone();

    let size = after["stock"]["size"].as_array().expect("stock size");
    assert!(near(size[0].as_f64().unwrap(), 50.0, 1e-9), "{size:?}");
    assert!(near(size[1].as_f64().unwrap(), 28.0, 1e-9), "{size:?}");
    assert!(near(size[2].as_f64().unwrap(), 10.05, 1e-9), "{size:?}");

    // **The toolpath is still the toolpath.** Not just "an operation": the same id, the same kind
    // and the same floor, so the program the operator cut is the one the new blank carries.
    assert_eq!(op_ids(&after), op_ids(&before), "the contour was dropped by the blank edit: {after}");
    assert_eq!(after["operations"][0]["op"], "contour", "{after}");
    let old_depth = before["operations"][0]["min_z"].as_f64().expect("min_z");
    let new_depth = after["operations"][0]["min_z"].as_f64().expect("min_z");
    assert!(near(old_depth, new_depth, 1e-9), "the contour's floor moved from {old_depth} to {new_depth}");

    // **The zero is where the operator put it.** The blank grew by 2.176 mm in X, so a zero that
    // had been re-resolved onto some other corner would show as a moved label, not a moved number.
    assert_eq!(
        after["origin"]["label"].as_str().expect("an origin label"),
        origin_before,
        "the work origin was re-resolved by a blank edit: {after}"
    );

    // **The rack keeps what the operator told it.** These two are what the post's banner and the
    // shank-and-holder clearance are read from; re-creating the job lost both.
    let tool = &after["tools"][0];
    assert!(near(tool["flute_length"].as_f64().expect("a flute length"), 17.0, 1e-9), "{tool}");
    assert!(near(tool["overall_length"].as_f64().expect("an overall length"), 38.0, 1e-9), "{tool}");
    assert_eq!(tool["slot"].as_i64(), Some(1));

    // **`cam.verify` re-runs on the new blank.** Its height field is the blank's footprint, so a
    // wider and longer blank is more cells: a cached verdict from the old blank would report the
    // old count.
    let verify_after = run(&mut s, "cam.verify", json!({}));
    let cells_after = verify_after["checked"]["cells"].as_u64().expect("cells");
    // The field is as wide as the blank it swept, and the cell is the same nominal 0.15 mm: the
    // grid's own cell is `width / round(width / 0.15)`, so it shifts in the last digits when the
    // blank changes — what proves the new blank was rasterised is the cell count following the
    // footprint. 50 × 28 = 1400 mm² against 47.824 × 25.672 = 1227.8 mm² is +14.0 %; both counts
    // are integers over their own grid, so the ratio is the footprint's to within a percent.
    assert!(
        near(verify_after["checked"]["target_cell_mm"].as_f64().expect("a target cell"), 0.15, 0.005),
        "the check's target cell is not the 0.15 mm the check asks for: {verify_after}"
    );
    let ratio = cells_after as f64 / cells_before as f64;
    let footprint = (50.0 * 28.0) / (47.824 * 25.672);
    assert!(
        (ratio - footprint).abs() < 0.01 * footprint,
        "the check did not re-rasterise the bigger blank: {cells_before} cells before, {cells_after} after \
         (ratio {ratio:.4}, footprint ratio {footprint:.4})"
    );
    assert!(verify_after["unknown"].as_array().is_none_or(Vec::is_empty), "the check could not read the new job: {verify_after}");
}

/// The same edit, on a job with two operations and a re-ordered run: what survives is the
/// **sequence**, not just a count. A blank edit that re-planned the operations in the planner's
/// order would move the facing pass after the pocket it is supposed to precede.
#[test]
fn the_run_order_survives_a_blank_edit() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 22, "height": 10, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"stock": [47.824, 25.672, 10.025]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "id": "skim"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "clear"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0, "id": "part-off"}));
    // The operator's own order: the parting cut first, then the skim, then the pocket.
    run(&mut s, "cam.toolpath.move", json!({"id": "part-off", "to": 0}));
    let before = op_ids(&job(&mut s));
    assert_eq!(before, vec!["part-off".to_string(), "skim".to_string(), "clear".to_string()]);

    let after = run(&mut s, "cam.job.set", json!({"stock": [50.0, 28.0, 10.05]}))["job"].clone();
    assert_eq!(op_ids(&after), before, "the run order was re-derived from the setup: {after}");
}

/// **A blank that cannot hold the part is refused, and the refusal costs nothing.**
///
/// This is the half of the card that makes the command safe to reach from a form: the setup is
/// planned before anything is written, so a stock the part stands through leaves the job — the
/// contour, the origin, the rack — exactly as it was.
#[test]
fn a_blank_the_part_does_not_fit_is_refused_and_the_job_is_untouched() {
    let mut s = contoured_job();
    let before = job(&mut s);

    // Narrower than the 40 mm part.
    let why = error(&mut s, "cam.job.set", json!({"stock": [30.0, 25.672, 10.025]}));
    assert!(why.contains("does not fit"), "the refusal names the fit: {why}");
    assert!(why.contains("stock"), "and the field to change: {why}");
    // Thinner than the 10 mm part.
    let why = error(&mut s, "cam.job.set", json!({"stock": [47.824, 25.672, 5.0]}));
    assert!(why.contains("more than the") || why.contains("does not reach"), "the thickness is named: {why}");

    let after = job(&mut s);
    assert_eq!(op_ids(&after), op_ids(&before), "a refused blank dropped the operations: {after}");
    assert_eq!(after["stock"]["size"], before["stock"]["size"], "a refused blank still moved the blank: {after}");
    assert_eq!(after["origin"]["label"], before["origin"]["label"]);

    // And the job still plans: the refusal left a usable setup, not a half-written one.
    let verify = run(&mut s, "cam.verify", json!({}));
    assert!(verify["verdict"].as_str().is_some(), "the job is still checkable: {verify}");
}

/// The rest of the form's fields: the part's place in the blank, where the blank is clamped, the
/// two clearance heights and the material. Each lands on the job, and none of them costs the
/// contour.
#[test]
fn the_part_place_the_clamp_the_clearance_and_the_material_are_set_in_place() {
    let mut s = contoured_job();
    run(
        &mut s,
        "cam.job.set",
        json!({
            // 0.02 mm, not 0.5: the part is 10 mm tall in a 10.025 mm blank, so a half-millimetre
            // lift would stand its top 0.475 mm proud of the blank — the refusal the card asks
            // for, in a test about the fields that are accepted.
            "part_offset": [1.5, -1.0, 0.02],
            "blank_xy": [150.0, 100.0],
            "safe_z": 8.0,
            "retract_z": 20.0,
            "material": "pvc_foam",
        }),
    );
    let v = job(&mut s);
    assert_eq!(op_ids(&v), vec!["contour-1".to_string()], "the contour went with the edit: {v}");
    let offset = v["stock"]["part_offset"].as_array().expect("part_offset");
    assert!(near(offset[0].as_f64().unwrap(), 1.5, 1e-9) && near(offset[1].as_f64().unwrap(), -1.0, 1e-9) && near(offset[2].as_f64().unwrap(), 0.02, 1e-9), "{offset:?}");
    let blank = v["stock"]["blank_xy"].as_array().expect("blank_xy");
    assert!(near(blank[0].as_f64().unwrap(), 150.0, 1e-9) && near(blank[1].as_f64().unwrap(), 100.0, 1e-9), "{blank:?}");
    assert!(near(v["clearance"]["safe_z"].as_f64().unwrap(), 8.0, 1e-9), "{v}");
    assert!(near(v["clearance"]["retract_z"].as_f64().unwrap(), 20.0, 1e-9), "{v}");
    assert_eq!(v["stock"]["material"], "pvc_foam", "the blank's material is a field of the job: {v}");
    // **And the numbers follow it.** The rack row states no cut of its own, so it is priced by the
    // blank; a material of another family re-prices it (the PVC band's Ø3.175 flat row at the
    // 12 000 rpm this job runs), and the 800 mm/min it was created at is the aluminium number it
    // may no longer cut at.
    let feed = v["tools"][0]["feed"].as_f64().unwrap_or(0.0);
    assert!(near(feed, 1216.0, 0.5), "the rack was not re-priced for pvc_foam: {v}");
}

/// A park below the height the rapids fly at is the collision `safe_z` exists to prevent, and the
/// engine says so rather than writing it.
#[test]
fn a_retract_below_the_safe_height_is_refused() {
    let mut s = contoured_job();
    let why = error(&mut s, "cam.job.set", json!({"safe_z": 30.0, "retract_z": 10.0}));
    assert!(why.contains("retract_z") && why.contains("safe_z"), "{why}");
    // The job kept the heights it had.
    let v = job(&mut s);
    assert!(near(v["clearance"]["safe_z"].as_f64().unwrap(), 5.0, 1e-9), "{v}");
}

/// A call that names nothing is a typo, not an edit: it says what the command takes instead of
/// answering with the unchanged job as if something had been set.
#[test]
fn setting_nothing_is_refused_and_names_the_fields() {
    let mut s = contoured_job();
    let why = error(&mut s, "cam.job.set", json!({}));
    assert!(why.contains("nothing to set"), "{why}");
    assert!(why.contains("stock") && why.contains("cam.job.create"), "the refusal points at the fields and at the command it is not: {why}");
    // A field the command does not take is a parameter error, not a silent no-op.
    let why = error(&mut s, "cam.job.set", json!({"margin": 4.0}));
    assert!(why.contains("margin"), "an unknown field is named: {why}");
}

/// There is nothing to set before there is a job — and the command says so in the words the other
/// job commands use, rather than planning a job nobody asked for.
#[test]
fn without_a_job_it_says_so() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 5}));
    let why = error(&mut s, "cam.job.set", json!({"stock": [30.0, 30.0, 6.0]}));
    assert!(why.contains("no CAM job"), "{why}");
    assert!(why.contains("cam.job.create"), "{why}");
}

/// **A second `cam.job.create` that names no cutter keeps the rack, and with it the holder.**
///
/// The card's last acceptance point. The rack command puts a real cutter in the pocket — 17 mm of
/// flute, 38 mm overall — and then a second `cam.job.create` starts the job again on the blank it
/// really has. Naming no cutter is not naming a *default* cutter: the lengths are facts about the
/// steel in the collet, and a job that lost them would report `flutes 1, flute_length None,
/// overall_length None` — and a job with no overall length has no height to place the holder at,
/// so the machine's whole measured nose would quietly drop out of the collision check.
#[test]
fn a_second_job_create_naming_no_cutter_keeps_the_rack_and_its_holder() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 22, "height": 10, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"stock": [47.824, 25.672, 10.025]}));
    // The operator mounts a cutter and tells the engine what it is.
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{
            "number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 12000,
            "flute_length": 17.0, "overall_length": 38.0,
        }]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    let mounted = job(&mut s);
    assert!(near(mounted["tools"][0]["overall_length"].as_f64().expect("an overall length"), 38.0, 1e-9), "{mounted}");

    // The second create: a blank, and no cutter of its own.
    let again = run(&mut s, "cam.job.create", json!({"stock": [47.824, 25.672, 10.025]}))["job"].clone();
    let tool = &again["tools"][0];
    assert_eq!(tool["flutes"], 2, "the flute count is a fact about the cutter, not the blank: {tool}");
    assert!(
        near(tool["flute_length"].as_f64().expect("a flute length"), 17.0, 1e-9),
        "the rack's flute length was dropped to a default: {tool}"
    );
    assert!(
        near(tool["overall_length"].as_f64().expect("an overall length"), 38.0, 1e-9),
        "the rack's overall length was dropped to a default: {tool}"
    );

    // And that length is what puts the machine's nose in the check: with it, the collar has a
    // height to begin at and is named with its own gap.
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    let v = run(&mut s, "cam.verify", json!({}));
    let lines: Vec<&str> = v["clearance"].as_array().expect("clearance").iter().filter_map(Value::as_str).collect();
    let line = lines.iter().find(|l| l.contains("T1 (")).unwrap_or_else(|| panic!("the cutter is measured: {lines:?}"));
    assert!(
        line.contains("the Ø16.6 mm collet collar clears by "),
        "the inherited 38 mm puts the collar where the check can measure it: {line}"
    );
    assert!(
        !line.contains("the collet and holder were not measured"),
        "the holder is in the check, not excused for a missing length: {line}"
    );
}

/// A 40 x 22 x 10 plate with its body selected and no job yet: what the pocket tests create from.
fn plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 22, "height": 10, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// **The job's pocket reads the program's own word.**
///
/// `tool_number: "t10"` used to be refused as `invalid type: string "t10", expected i64`: only an
/// operation's `tool` was read through the widening reader, so the `T` word died in serde wherever
/// a pocket was named. A pocket is one kind of value — `10`, `T10`, `t10` are one slot — and the
/// three readings build the same job, not merely the same number.
#[test]
fn a_tool_number_reads_the_program_word_too() {
    let mut s = plate();
    let numeric = run(&mut s, "cam.job.create", json!({"tool_number": 10}));
    let word = run(&mut s, "cam.job.create", json!({"tool_number": "T10"}));
    let lower = run(&mut s, "cam.job.create", json!({"tool_number": "t10"}));
    for (given, job) in [("10", &numeric), ("T10", &word), ("t10", &lower)] {
        assert_eq!(job["job"]["tools"][0]["slot"], json!(10), "`{given}` did not read as slot 10: {job}");
    }
    assert_eq!(numeric["job"]["tools"], word["job"]["tools"], "the T word built a different cutter");
    assert_eq!(numeric["job"]["tools"], lower["job"]["tools"], "the lower-case T built a different cutter");

    // The rack form of the same field: a `cam.job.create` row names its pocket the same two ways.
    let by_row = run(&mut s, "cam.job.create", json!({"tools": [{"number": "T10", "diameter": 3.175, "shank": 3.175}]}));
    assert_eq!(by_row["job"]["tools"][0]["slot"], json!(10), "a rack row did not read the T word: {by_row}");
}

/// **A word that is neither form is a sentence, not a type error.** The operator is told the two
/// forms a pocket has and handed back the word they typed — the same reader names both everywhere,
/// so the job's field and a rack row refuse one word in one voice.
#[test]
fn a_word_that_is_not_a_pocket_names_both_accepted_forms() {
    let mut s = plate();
    let why = error(&mut s, "cam.job.create", json!({"tool_number": "ten"}));
    assert_eq!(
        why,
        "invalid parameters for `cam.job.create`: a tool is a slot number (`10`) or its program word (`T10`), not `ten`"
    );
    assert!(!why.contains("invalid type"), "serde's type error reached the operator: {why}");

    let why = error(&mut s, "cam.job.create", json!({"tools": [{"number": "ten", "diameter": 3.175}]}));
    assert!(
        why.contains("a tool is a slot number (`10`) or its program word (`T10`), not `ten`"),
        "a rack row's slot is the same pocket and says the same thing: {why}"
    );
    assert!(!why.contains("invalid type"), "serde's type error reached the operator: {why}");
}

/// **The rack rule is unchanged by the wider reading.** A cutter outside the rack is a manual
/// change a person makes at the door, and a multi-tool program leans on it the same way: the `T`
/// word is read, the tool is marked a hand change, and the program posts its own `M6` — the stop
/// the operator fits the bit at (see
/// `a_multi_tool_job_takes_cutters_above_the_rack_as_manual_changes`, which pins the contract from
/// the program text). What the rack still refuses is the ambiguous rack, not the hand change.
///
/// This test was written for the older reading, which refused `T10` in a multi-tool job; the code
/// and the three tests around it never took that reading, so the test follows them.
#[test]
fn a_multi_tool_out_of_rack_job_plans_as_a_manual_change() {
    let mut s = plate();
    let one = run(&mut s, "cam.job.create", json!({"tools": [{"number": "T10", "diameter": 3.175, "shank": 3.175}]}));
    assert_eq!(one["job"]["tools"][0]["slot"], json!(10), "one cutter outside the rack plans: {one}");
    let view = run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175},
            {"number": "T10", "diameter": 3.175, "shank": 3.175},
        ]}),
    );
    let tools = view["job"]["tools"].as_array().expect("tools");
    assert_eq!(tools.len(), 2, "{view}");
    assert_eq!(tools[1]["slot"], json!(10), "the T word is the slot: {view}");
    assert_eq!(tools[1]["manual_change"], true, "outside the rack is a hand change: {view}");
    let notes = tools[1]["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("manual change") && notes.contains("will stop for it"), "{notes}");
}

/// **Renaming the job's single cutter is `cam.tools.set`, and a rack row reads the T word.**
///
/// `cam.job.set` edits the blank, never the rack; the rack's own command is what renumbers a
/// pocket. Once an operation runs on that cutter the rename is refused by name rather than
/// silently re-pointing a toolpath, and the sentence says how to move the operation first.
#[test]
fn a_rack_row_reads_the_program_word_and_renames_the_cutter() {
    let mut s = plate();
    run(&mut s, "cam.job.create", json!({"tool_number": 1, "tool_diameter": 3.175, "shank": 3.175}));
    let set = run(&mut s, "cam.tools.set", json!({"tools": [{"number": "T3", "diameter": 3.175, "shank": 3.175, "flutes": 1}]}));
    assert_eq!(set["job"]["tools"][0]["slot"], json!(3), "a rack row's T word did not reach the job: {set}");
    assert_eq!(set["job"]["tools"][0]["name"], json!("T3"), "the rack names the pocket it now holds: {set}");

    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 2.0}));
    let why = error(&mut s, "cam.tools.set", json!({"tools": [{"number": "T4", "diameter": 3.175, "shank": 3.175, "flutes": 1}]}));
    assert!(why.contains("this rack puts T4 first"), "the operation on T3 is named as stranded: {why}");
    assert!(why.contains("cam.toolpath.set"), "and the sentence says how to move it: {why}");
}
/// **A new blank material re-prices the rack the old one priced, and the program moves with it.**
///
/// `cam.job.create` resolves a row's numbers once, from the blank's material, and writes them into
/// the setup — so before this, `cam.job.set {material}` wrote `stock.material` and left the program
/// cutting at the old material's feeds. A PVC blank cut at the aluminium 800 mm/min while the
/// panel, the setup sheet and the program's header all said PVC: the header lied about the pricing.
///
/// The move is the card's, on the Ø3.175 flat at 15000 rpm — the PVC row's own published
/// numbers — and setting the material back returns every one of them, because the rule is the
/// material family and not the direction of the edit.
#[test]
fn a_blank_material_change_reprices_a_rack_row_that_states_no_cut() {
    let mut s = plate();
    run(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "diameter": 3.175, "flutes": 2, "rpm": 15000.0}]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let base = cam_core::Settings::default();
    let alu = job(&mut s);
    assert_eq!(alu["stock"]["material"], "aluminum_6061", "{alu}");
    assert!(near(alu["tools"][0]["feed"].as_f64().expect("feed"), base.feed, 1e-9), "the aluminium job starts at the build's number: {}", alu["tools"][0]["feed"]);
    let alu_seconds = alu["operations"][0]["seconds"].as_f64().expect("a duration");

    run(&mut s, "cam.job.set", json!({"material": "PVC"}));
    let pvc = job(&mut s);
    assert_eq!(pvc["stock"]["material"], "PVC");
    let row = &pvc["tools"][0];
    assert!(near(row["feed"].as_f64().expect("feed"), 1520.0, 1e-6), "the PVC preset's feed: {}", row["feed"]);
    assert!(near(row["plunge"].as_f64().expect("plunge"), 300.0, 1e-6), "the PVC preset's plunge: {}", row["plunge"]);
    assert!(near(row["stepover"].as_f64().expect("stepover"), 0.4536, 1e-6), "the PVC preset's stepover: {}", row["stepover"]);
    assert!(near(row["stepdown"].as_f64().expect("stepdown"), 1.0, 1e-6), "the PVC preset's stepdown: {}", row["stepdown"]);
    let pvc_seconds = pvc["operations"][0]["seconds"].as_f64().expect("a duration");
    // The plan is re-estimated, not merely relabelled: the PVC row also halves the stepdown, so the
    // pass takes *more* than the aluminium one despite the faster feed — more passes, shorter each.
    assert!(pvc_seconds != alu_seconds, "the facing pass is re-estimated for the new numbers: {pvc_seconds} vs {alu_seconds}");
    assert!(pvc_seconds > 0.0, "and it is still a pass: {pvc_seconds}");
    // The row no longer claims the old material's preset: it now follows the blank.
    assert!(row.get("material").is_none(), "the repriced row states no material of its own: {row}");

    run(&mut s, "cam.job.set", json!({"material": "aluminum_6061"}));
    let back = job(&mut s);
    assert!(near(back["tools"][0]["feed"].as_f64().expect("feed"), base.feed, 1e-9), "aluminium returns the build's number: {}", back["tools"][0]["feed"]);
    assert!(near(back["tools"][0]["stepover"].as_f64().expect("stepover"), base.stepover, 1e-9), "{}", back["tools"][0]["stepover"]);
    assert!(near(back["tools"][0]["plunge"].as_f64().expect("plunge"), base.plunge, 1e-9), "{}", back["tools"][0]["plunge"]);
    assert!(near(back["operations"][0]["seconds"].as_f64().expect("a duration"), alu_seconds, 1e-6), "the program is the one it was: {}", back["operations"][0]);
}

/// **A row that names its own material preset stays pinned to it** — the panel card's scope item 4.
///
/// One rack, two cutters: a typed Ø3.175 that states nothing, and a library O-flute that names
/// Hardwood on a PVC blank. A PVC → CPVC edit re-prices the silent row (whose `PVC` only said where
/// its numbers came from) while the named row keeps both its material and its numbers.
#[test]
fn a_row_that_names_its_own_material_keeps_it_across_a_blank_material_change() {
    let mut s = plate();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "PVC",
            "tools": [
                {"number": 1, "diameter": 3.175, "flutes": 2},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-17mm", "material": "Hardwood"},
            ],
        }),
    );
    let before = job(&mut s);
    assert_eq!(before["tools"][0]["material"], json!("PVC"), "the silent row says where its pricing came from: {before}");
    let pinned = before["tools"][1].clone();
    assert_eq!(pinned["material"], json!("Hardwood"), "{before}");

    run(&mut s, "cam.job.set", json!({"material": "CPVC"}));
    let after = job(&mut s);
    assert!(after["tools"][0].get("material").is_none(), "the silent row stops claiming PVC: {after}");
    assert_ne!(after["tools"][0]["feed"], before["tools"][0]["feed"], "the silent row follows the new blank: {after}");
    assert_eq!(after["tools"][1]["material"], json!("Hardwood"), "the pinned row keeps the material it names: {after}");
    assert!(near(after["tools"][1]["feed"].as_f64().expect("feed"), pinned["feed"].as_f64().expect("feed"), 1e-9), "a pinned row's feed does not move: {after}");
    assert!(near(after["tools"][1]["stepover"].as_f64().expect("stepover"), pinned["stepover"].as_f64().expect("stepover"), 1e-9), "{after}");
}
