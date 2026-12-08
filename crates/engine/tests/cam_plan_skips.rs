//! **A level `cam.plan` only partly clears is written into the job's `skipped` list.**
//!
//! The planner has always had two ways to say a level is not fully cut. A level **no** mounted mill
//! can be planned on at all goes into `skipped` (the `(None, None)` arm of the level loop). A level
//! it *does* clear, whose own passage a wider cutter cannot enter and no narrower mill in the rack
//! can take down, only got a sentence in `warnings` — and `warnings` is a field of one reply, not of
//! the job. So the program that left the passage standing read, in `cam.job`, in the Toolpaths and
//! Simulate panels and on the printed setup sheet, as a program that cuts the whole part.
//!
//! The card's live case is `e13g-lid-wood-2setup.sc`: twelve 1.2 mm passages 17.36 mm deep left
//! standing by `b-plan-46-pocket`/`b-plan-45-pocket`, with the setup's `skipped` empty for both
//! sides. This is the same failure in miniature, on a part whose numbers a reader can check.
//!
//! The part is a stepped tower: an 80 × 80 × 12 plate, a 40 × 40 shelf standing 2 mm out of its top,
//! a **1.20 mm arm** 15 mm long lying on the plate at the shelf's own height and welded to the
//! shelf's edge, and a 10 × 10 boss on the shelf. The boss's top is the machined face; the shelf's
//! top is a level of the part, 520 mm² of it, with the arm making one place of that level 1.20 mm
//! across — 2.675 mm narrower than the only cutter mounted (Ø3.175).
//!
//! What is pinned here is that the statement reaches the operator wherever he reads it:
//!
//! * the plan names the level under `skipped`, at the level's own depth, with the same sentence it
//!   warns in — `level_finish_row`'s wording, not a second paraphrase;
//! * a row for the level is in the same plan, so the entry is not a claim that nothing was planned;
//! * `cam.plan.accept` saves it with the job, and `cam.job` reports it beside the rows;
//! * a second `cam.plan` on the same design reports it again.

use serde_json::{json, Value};
use solidcraft_engine::{Sel, Session};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// A plate with a shelf on it, a 1.20 mm arm at the shelf's height, and a boss whose top is the
/// machined face — so the shelf round the boss is a level the plan has to clear, with one passage a
/// Ø3.175 cutter cannot enter.
fn shelf_with_an_arm() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    // The shelf: 40 × 40, from the plate's top at z = 12 to z = 14.
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 2, "corner": [20, 20, 12], "body_name": "Shelf"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Shelf"], "operation": "join"}));
    // The arm: 1.20 mm across and 15 mm long, at the shelf's own height and welded to its edge at
    // x = 60. Its top is part of the shelf's level and is 1.0875 mm narrower than half the cutter.
    run(&mut s, "solid.box", json!({"length": 15.0, "width": 1.2, "height": 2.0, "corner": [60, 30, 12], "body_name": "Arm"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Arm"], "operation": "join"}));
    // The boss: 10 × 10 on the shelf, its top (z = 16) the machined face. It is smaller than the
    // shelf, which is what makes the shelf a level rather than ground the face already covers.
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 2, "corner": [35, 35, 14], "body_name": "Boss"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Boss"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    // **One cutter, and only the one mounted**: Ø3.175 clears the shelf's widest place and cannot
    // enter the arm, and with nothing narrower in the rack and nothing proposed for loading, the arm
    // is material no cutter in the rack can take.
    run(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "softwood"}));
    s
}

/// The entries a level's standing material is recorded as: the ones whose feature says the level
/// keeps part of its own area. The `(None, None)` arm's entries are worded differently and are not
/// what this test is about.
fn kept_standing(list: &[Value]) -> Vec<&Value> {
    list.iter().filter(|e| e["feature"].as_str().is_some_and(|f| f.contains("which keeps"))).collect()
}

#[test]
fn a_level_the_plan_only_partly_clears_is_named_under_skipped_and_saved_with_the_job() {
    let mut s = shelf_with_an_arm();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let ops: Vec<&Value> = plan["ops"].as_array().expect("ops").iter().collect();

    // 1. Each level that keeps material is named under `skipped`, **once per level** — not once
    //    per passage, and not once per row. The fixture stands two levels proud of the machined
    //    face (the shelf, 2.50 mm down, whose arm leaves a 17.10 mm² column; and the plate under it,
    //    4.50 mm down, which keeps 2.04 mm²), so the list is read rather than its length assumed:
    //    what is pinned is that a level's own area stands in exactly one entry, at its own depth.
    let skipped: Vec<Value> = plan["skipped"].as_array().expect("skipped").clone();
    let named = kept_standing(&skipped);
    assert!(!named.is_empty(), "no level's standing material is named at all: {skipped:?}");
    let mut mentioned: Vec<u64> = Vec::new();
    for entry in &named {
        let depth = entry["depth_mm"].as_f64().expect("a level's skip carries its depth");
        let feature = entry["feature"].as_str().expect("a feature");
        assert!(
            feature.contains(&format!("a level of the part {depth:.2} mm below the top of the blank")),
            "the feature names the level and its depth: {feature}"
        );
        assert!(feature.contains("mm²"), "and the area it is about: {feature}");
        assert!(feature.contains("which keeps"), "and says it keeps part of that area: {feature}");
        let face = entry["face"].as_u64().unwrap_or_else(|| panic!("a level's refusal names its face: {entry}"));
        assert!(feature.contains(&format!("face {face}")), "the feature and the field name one face: {feature}");
        assert!(!mentioned.contains(&face), "face {face} is named twice — one entry per level: {named:?}");
        mentioned.push(face);

        // 2. The reason is `level_finish_row`'s own sentence, word for word, in both places.
        let why = entry["why"].as_str().expect("a reason");
        assert!(
            why.contains("cannot enter") && why.contains("no narrower mill in the rack"),
            "the reason is the planner's own sentence for a passage nothing mounted fits: {why}"
        );
        let warnings: Vec<&str> = plan["warnings"].as_array().expect("warnings").iter().filter_map(|w| w.as_str()).collect();
        assert!(warnings.contains(&why), "the reply warns in exactly the words it records: {warnings:?} against {why:?}");

        // 3. **Partly.** The same level is planned as a row of its own at the same depth, so the
        //    entry is not the other arm's (a level nothing can be planned on at all) and the program
        //    does cut most of the level. This is the claim the card is about: a row *and* a skip for
        //    one level.
        let level_rows: Vec<&&Value> = ops.iter().filter(|o| o["depth"].as_f64().is_some_and(|d| (d - depth).abs() < 1e-9)).collect();
        assert!(
            !level_rows.is_empty(),
            "face {face}'s level is planned as a row and named as partly standing at the same depth {depth:.2}: {}",
            ops.iter().filter_map(|o| o["id"].as_str()).collect::<Vec<_>>().join(", ")
        );
    }

    // 4. Accepting saves them beside the rows, for this setup.
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let saved: Vec<Value> = job["skipped"].as_array().expect("the job carries the list").clone();
    let saved_levels: Vec<&Value> = saved.iter().filter(|s| s["kind"] == "level").collect();
    assert_eq!(saved_levels.len(), named.len(), "the accepted job still says which levels keep material: {saved:?}");
    for entry in &named {
        let same = saved_levels
            .iter()
            .find(|s| s["feature"] == entry["feature"])
            .unwrap_or_else(|| panic!("`{}` was not saved with the job: {saved:?}", entry["feature"]));
        assert_eq!(same["why"], entry["why"], "with the planner's reason, word for word");
        assert_eq!(same["depth_mm"], entry["depth_mm"], "at the level's own depth");
        assert_eq!(same["kind"], entry["kind"], "typed the same way");
        assert_eq!(same["face"], entry["face"], "about the same face");
        assert_eq!(same["area_mm2"], entry["area_mm2"], "standing over the same area");
        assert_eq!(same["setup"].as_u64(), Some(0), "against the setup it was planned for");
    }
    assert!(!job["operations"].as_array().expect("operations").is_empty(), "and beside the rows, not instead of them: {job}");

    // 5. A second plan on the same design says it again — a list only the first run of a command
    //    produces is a list the operator loses on the next keystroke.
    let again = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let repeated: Vec<Value> = again["skipped"].as_array().expect("skipped").clone();
    assert_eq!(kept_standing(&repeated).len(), named.len(), "a replan reports the same standing levels: {repeated:?}");
    // And `cam.job` — the reply both panels read — has it after that replan too.
    let still = run(&mut s, "cam.job", json!({}))["job"].clone();
    assert_eq!(still["skipped"].as_array().map(Vec::len), Some(saved.len()), "the job still reports what its program is not: {still}");
}

/// **Every level the plan detects is accounted for, in one list an operator can enumerate.**
///
/// The card's second report — *whole levels were never attempted: the central opening, the 3.4 mm
/// level, the side B recess and the rib tops, each added by hand* — is about a plan that enumerated
/// the part's levels and then said nothing about some of them. `cam.plan` now answers that question
/// itself: `levels[]` carries one entry per detected level with what became of it, and every
/// `declined` entry is a refusal in `skipped` carrying the same face, area, height and sentence. This
/// pins the three claims that make the list usable:
///
/// * every state is one of the five the planner can mean, and a row-planned level names its
///   operation while a declined one carries its reason;
/// * one entry per face, not one per pass or per level of a pocket;
/// * the ledger and the refusal list agree, entry for entry, in both directions — a refusal the
///   ledger does not know and a ledger entry with no refusal are both failures.
#[test]
fn every_level_the_plan_detects_is_accounted_for_in_one_list() {
    let mut s = shelf_with_an_arm();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let levels: Vec<Value> = plan["levels"].as_array().expect("the plan enumerates the part's levels").clone();
    assert!(!levels.is_empty(), "the shelf and the boss are levels of this part: {plan}");

    let vocabulary = ["planned", "present", "covered", "declined", "empty"];
    for level in &levels {
        let face = level["face"].as_u64().expect("a face number");
        let state = level["state"].as_str().expect("a state");
        assert!(vocabulary.contains(&state), "face {face} is in an unknown state `{state}`: {level}");
        assert!(level["area_mm2"].as_f64().is_some_and(|a| a >= 0.0), "face {face} states its area, mm²: {level}");
        assert!(level["depth_mm"].as_f64().is_some(), "face {face} states its height: {level}");
        if state == "planned" || state == "present" {
            assert!(level["operation"].is_string(), "face {face} is {state}, so it names the operation: {level}");
        }
        if state == "declined" {
            assert!(level["why"].is_string(), "face {face} is declined, so it says why: {level}");
        }
    }

    // One entry per detected face: a level is not enumerated twice.
    let mut faces: Vec<u64> = levels.iter().filter_map(|l| l["face"].as_u64()).collect();
    faces.sort_unstable();
    let mut unique = faces.clone();
    unique.dedup();
    assert_eq!(faces, unique, "one ledger entry per face, not one per pass: {levels:?}");

    let skipped: Vec<Value> = plan["skipped"].as_array().cloned().unwrap_or_default();

    // A declined level is a refusal in the list, with the same numbers and the same sentence.
    for level in levels.iter().filter(|l| l["state"] == "declined") {
        let face = level["face"].as_u64().expect("a face number");
        let entry = skipped
            .iter()
            .find(|s| s["face"].as_u64() == Some(face) && matches!(s["kind"].as_str(), Some("level" | "face")))
            .unwrap_or_else(|| panic!("face {face} is declined in the ledger and absent from `skipped`: {skipped:?}"));
        assert_eq!(entry["why"], level["why"], "the ledger and the refusal say the same thing about face {face}");
        assert_eq!(entry["area_mm2"], level["area_mm2"], "and stand on the same area");
        assert_eq!(entry["depth_mm"], level["depth_mm"], "at the same height");
    }

    // And the other way: a refusal about a level or a face is a level the ledger knows about.
    for entry in skipped.iter().filter(|s| matches!(s["kind"].as_str(), Some("level" | "face"))) {
        let face = entry["face"].as_u64().unwrap_or_else(|| panic!("a level or face refusal names its face: {entry}"));
        assert!(
            levels.iter().any(|l| l["face"].as_u64() == Some(face)),
            "face {face} is refused in `skipped` and missing from the ledger: {levels:?}"
        );
    }
}

/// **An operation the job already holds is named in the ledger, not proposed a second time.**
///
/// The card's fourth acceptance point: *where an addition covers a level already planned, that must
/// be visible rather than duplicated*. An accepted row (whether this planner's or one an operator
/// added by hand through `cam.toolpath.add`) means the level is spoken for; a second `cam.plan` must
/// say so — `present`, with the operation's id — rather than propose the same cut again under a new
/// id. Before the ledger, the only sign was a row whose `state` read `present`, which says nothing
/// about *which* level of the part it accounts for.
#[test]
fn a_level_the_job_already_cuts_is_present_in_the_ledger_and_never_proposed_twice() {
    let mut s = shelf_with_an_arm();
    run(&mut s, "cam.plan", json!({"auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));

    let planned = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let levels: Vec<Value> = planned["levels"].as_array().expect("the ledger").clone();
    let refusals: Vec<Value> = planned["skipped"].as_array().cloned().unwrap_or_default();
    let present: Vec<&Value> = levels.iter().filter(|l| l["state"] == "present").collect();
    assert!(
        !present.is_empty(),
        "the accepted rows are levels of this part, so the second plan reports them as spoken for: levels={levels:?} ops={:?} refused={refusals:?}",
        planned["ops"]
    );
    let ops: Vec<Value> = planned["ops"].as_array().expect("ops").clone();
    for level in present {
        let face = level["face"].as_u64().expect("a face number");
        let op = level["operation"].as_str().expect("the operation that covers it");
        assert!(
            ops.iter().any(|o| o["id"].as_str() == Some(op) && o["state"] == "present"),
            "face {face} is `present` and names `{op}`, which the plan reports as a present row: {ops:?}"
        );
        // One row for that face at that op: a level is not proposed twice.
        let rows = ops.iter().filter(|o| o["id"].as_str() == Some(op)).count();
        assert_eq!(rows, 1, "`{op}` appears once in the proposal, not once per pass: {rows}");
    }
}

/// **An operation the operator added himself is the level's entry — not a second row beside it.**
///
/// The operator's own words for this card's second half: *"whole levels were never attempted … I
/// added each by hand."* Those additions live in the job, planned by `cam.toolpath.add` and not by
/// this proposal, and the ledger is what has to notice them: the level they cover reads `present`,
/// names the operator's operation, and the planner proposes nothing over it. A ledger that missed
/// them would tell the operator his own work is still owed — which is the same silence, pointed the
/// other way.
#[test]
fn a_level_the_operator_covered_by_hand_is_present_and_names_his_operation() {
    let mut s = shelf_with_an_arm();
    // The proposal is read, not accepted: what goes into the job is the operator's own operation.
    let first = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let levels: Vec<Value> = first["levels"].as_array().expect("the ledger").clone();
    let mine = levels.iter().find(|l| l["state"] == "planned").unwrap_or_else(|| panic!("one of the levels is planned as a row: {levels:?}")).clone();
    let face = mine["face"].as_u64().expect("a face number");
    let depth = mine["depth_mm"].as_f64().expect("a depth");

    // The operator's hand-added pocket, over the same face at the same floor — the shape a note in
    // his own plan would carry.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "face": face, "tool": 1, "depth": depth, "id": "by-hand"}));

    let again = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let levels: Vec<Value> = again["levels"].as_array().expect("the ledger").clone();
    let entry =
        levels.iter().find(|l| l["face"].as_u64() == Some(face)).unwrap_or_else(|| panic!("face {face} is still a level of the part: {levels:?}"));
    assert_eq!(entry["state"], "present", "the job already cuts it, so the ledger says so: {entry}");
    assert_eq!(entry["operation"], "by-hand", "and names the operation the operator added: {entry}");
    let ops: Vec<Value> = again["ops"].as_array().expect("ops").clone();
    let proposals = ops.iter().filter(|o| o["state"] == "proposed" && o["face"].as_u64() == Some(face)).count();
    assert_eq!(proposals, 0, "nothing is proposed for a level the job already cuts: {ops:?}");
}

/// **A refused passage states the width that keeps every mounted mill out of it.**
///
/// The check that judges the ground after the program runs reads a height-field grid, and one cell
/// credits a passage narrower than a mill with half a cell of clearance per flank — the E13g lid's
/// ring read as cuttable there and the plan's refusal was overruled six times (t_67ec2a83). The
/// plan's own measurement is the answer, in the record beside the words, so it can be held to it.
/// Nothing in the sentence may be left to a reader's inference: the number the check reads and the
/// number the sentence prints are the same number.
#[test]
fn a_refused_passage_records_the_width_no_mounted_mill_can_enter() {
    let mut s = shelf_with_an_arm();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let skips: Vec<Value> = plan["skipped"].as_array().expect("the skip list").clone();
    let mut stated = 0;
    for e in skips.iter().filter(|e| e["kind"] == "level") {
        let Some(width) = e["width_mm"].as_f64() else { continue };
        stated += 1;
        // The only cutter mounted in this fixture is Ø3.175 mm, so a passage that quotes a width at
        // all must be one it cannot enter.
        assert!(width > 0.0 && width < 3.175, "a passage declared narrower than the only mill mounted: {e}");
        let why = e["why"].as_str().unwrap_or_default();
        let said = format!("{width:.2} mm");
        assert!(why.contains(&said), "the sentence prints the number the record carries ({said}): {why}");
    }
    assert!(stated > 0, "the arm this fixture welds on is a passage no mounted mill can enter, and the plan says how wide it is: {skips:?}");
}
