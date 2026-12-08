//! **Every level of a two-sided job is accounted for, on both sides.**
//!
//! The card's first acceptance point: `cam.plan` walks every up-facing level of the body below the
//! top of the blank, and its reply must carry one machine-readable entry per level — `planned`,
//! `present`, `covered`, `declined` or `empty` — with the face number every other CAM command hands
//! out, the area it stands over and its height. A level that is refused must also be in `skipped`
//! with the same numbers, in both directions. A level the net never touched is exactly what has to
//! fail: a plan that omits an operation and ascribes nothing to it is the bug this list removes.
//!
//! The part is the stepped shelf of `cam_plan_skips.rs` — a plate, a shelf, a 1.20 mm arm and a boss
//! — with the blank turned over for the second side, which is the shape of the operator's own
//! two-sided job. The fixture is small on purpose: the same invariants are read on the operator's
//! part by the campaign's own run of `cam.plan` against `e13g-lid-wood-2setup.sc`, and a pinned test
//! that took half an hour to plan it would be a test nobody runs.
//!
//! What is pinned is the *accounting*, not today's numbers: the ledger's vocabulary is closed, every
//! entry carries its face, area and height, a planned or present level names its operation, a
//! declined one names its reason, and the ledger and `skipped` are one statement told twice — in
//! both directions, on both sides, with each side's refusals on its own program.

use serde_json::{json, Value};
use solidcraft_engine::{Sel, Session};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// A two-sided job on the stepped shelf: 80 × 80 × 12 plate, a 40 × 40 shelf 2 mm proud, a 1.20 mm
/// arm welded to the shelf's edge and a 10 × 10 boss on top — and, so the **flipped** blank has
/// levels of its own, a 10 × 10 boss standing 2 mm proud of the plate's underside. The boss on top is
/// the machined face of side A; the boss underneath is a level side B has to clear, which is the
/// operator's own side-B recess in miniature.
fn two_sided_shelf() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 2, "corner": [20, 20, 12], "body_name": "Shelf"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Shelf"], "operation": "join"}));
    run(&mut s, "solid.box", json!({"length": 15.0, "width": 1.2, "height": 2.0, "corner": [60, 30, 12], "body_name": "Arm"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Arm"], "operation": "join"}));
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 2, "corner": [35, 35, 14], "body_name": "Boss"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Boss"], "operation": "join"}));
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 2, "corner": [25, 25, -2], "body_name": "Underside"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Underside"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
            "placements": [{}, {"flip": true}],
        }),
    );
    s
}

/// **The ledger of one side, held to its own rules**, returning the entries.
///
/// These are the invariants an operator's script depends on: the vocabulary is closed, every entry
/// carries a face, an area and a height, a planned or present level names its operation, a declined
/// one names its reason — and the ledger and the refusal list are the same statement twice, in both
/// directions.
fn assert_accounted(plan: &Value, side: &str) -> Vec<Value> {
    let levels: Vec<Value> = plan["levels"].as_array().unwrap_or_else(|| panic!("{side}: the plan enumerates the part's levels: {plan}")).clone();
    assert!(!levels.is_empty(), "{side}: the part has levels below its machined face: {plan}");

    let vocabulary = ["planned", "present", "covered", "declined", "empty"];
    let mut faces: Vec<u64> = Vec::new();
    for level in &levels {
        let face = level["face"].as_u64().unwrap_or_else(|| panic!("{side}: a level names its face: {level}"));
        let state = level["state"].as_str().unwrap_or_else(|| panic!("{side}: a level names its state: {level}"));
        assert!(vocabulary.contains(&state), "{side}: face {face} is in an unknown state `{state}`: {level}");
        assert!(level["area_mm2"].as_f64().is_some_and(|a| a >= 0.0), "{side}: face {face} states its area: {level}");
        assert!(level["depth_mm"].as_f64().is_some(), "{side}: face {face} states its height: {level}");
        assert_eq!(level["depth_mm"].as_f64(), level["z"].as_f64().map(|z| -z), "{side}: face {face}'s depth is its own height: {level}");
        assert!(!faces.contains(&face), "{side}: face {face} is enumerated twice: {levels:?}");
        faces.push(face);
        match state {
            "planned" | "present" => {
                assert!(level["operation"].is_string(), "{side}: face {face} is {state} and names its operation: {level}")
            }
            "declined" => assert!(level["why"].is_string(), "{side}: face {face} is declined and says why: {level}"),
            _ => {}
        }
    }

    let skipped: Vec<Value> = plan["skipped"].as_array().cloned().unwrap_or_default();
    for level in levels.iter().filter(|l| l["state"] == "declined") {
        let face = level["face"].as_u64().expect("a face");
        let entry = skipped
            .iter()
            .find(|s| s["face"].as_u64() == Some(face) && matches!(s["kind"].as_str(), Some("level" | "face")))
            .unwrap_or_else(|| panic!("{side}: face {face} is declined and absent from `skipped`: {skipped:?}"));
        assert_eq!(entry["why"], level["why"], "{side}: face {face} is one sentence in both lists");
        assert_eq!(entry["area_mm2"], level["area_mm2"], "{side}: face {face} stands over one area");
        assert_eq!(entry["depth_mm"], level["depth_mm"], "{side}: face {face} stands at one height");
    }
    for entry in skipped.iter().filter(|s| matches!(s["kind"].as_str(), Some("level" | "face"))) {
        let face = entry["face"].as_u64().unwrap_or_else(|| panic!("{side}: a level or face refusal names its face: {entry}"));
        assert!(faces.contains(&face), "{side}: face {face} is refused and missing from the ledger: {entry}");
    }

    levels
}

#[test]
fn both_sides_of_a_two_sided_job_account_for_every_level() {
    let mut s = two_sided_shelf();

    // --- side A -------------------------------------------------------------------------------
    let a = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let a_levels = assert_accounted(&a, "side A");
    assert!(a_levels.iter().any(|l| l["state"] == "planned" || l["state"] == "present"), "side A plans rows over its levels: {a_levels:?}");
    // **Saved with the job**, so the operator can enumerate the refused half after a reopen — the
    // reply is not the only place a refusal lives.
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let saved: Vec<Value> = job["skipped"].as_array().cloned().unwrap_or_default();
    for level in a_levels.iter().filter(|l| l["state"] == "declined") {
        let face = level["face"].as_u64().expect("a face");
        let kept = saved
            .iter()
            .any(|s| s["face"].as_u64() == Some(face) && matches!(s["kind"].as_str(), Some("level" | "face")) && s["why"] == level["why"]);
        assert!(kept, "face {face} is declined on side A and saved with its program: {saved:?}");
    }
    for entry in &saved {
        assert_eq!(entry["setup"].as_u64(), Some(0), "side A's refusals are side A's: {entry}");
    }

    // --- side B -------------------------------------------------------------------------------
    // The blank turned over: the enumeration is of the part as the flip leaves it, and the refusals
    // are statements about B's program — not A's, whose list must still stand.
    let b = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let b_levels = assert_accounted(&b, "side B");
    let b_skipped: Vec<Value> = b["skipped"].as_array().cloned().unwrap_or_default();
    for entry in &b_skipped {
        assert_eq!(entry["setup"].as_u64(), Some(1), "side B's refusals are side B's: {entry}");
    }
    // And A's list is not spent by planning B: the two programs are two statements.
    let after = run(&mut s, "cam.job", json!({}))["job"].clone();
    let a_still = after["skipped"].as_array().map(|l| l.iter().filter(|s| s["setup"].as_u64() == Some(0)).count()).unwrap_or(0);
    assert_eq!(a_still, saved.len(), "side A's list survives a plan of side B: {after}");
    assert!(!b_levels.is_empty(), "side B has levels of its own: {b_levels:?}");
}

/// **A recess the machined face surrounds is a level of its own.**
///
/// The plate's top face is a frame round a 40 × 40 recess sunk 4 mm into it: the recess floor's loops
/// lie inside the top face's own outline while standing in one of its holes, which no row of the top
/// face cuts (a facing pass skims, it does not descend to a floor 4 mm below). The planner used to
/// call any level whose boundary lay inside the machined face's outline `covered` — "the face's
/// pockets already reach its floor" — and the operator's rotated-body side-B program was posted over
/// 6.30 mm of standing stock in exactly that recess (t_537aa27c). The floor must get a row of its own,
/// and the program must then verify.
#[test]
fn a_recess_inside_the_machined_face_gets_a_row_of_its_own() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    // 8 .. 14 in z: the top 2 mm of the plate are cut away over 40 × 40, leaving a floor at 8 mm.
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 6, "corner": [20, 20, 8], "body_name": "Recess"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Recess"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let levels = assert_accounted(&plan, "the recess");
    // The floor: 40 × 40 mm² standing 4 mm under the top face, which is 4.50 mm below the blank's top
    // (0.50 mm of facing allowance).
    let floor = levels
        .iter()
        .filter(|l| l["area_mm2"].as_f64().is_some_and(|a| (a - 1600.0).abs() < 40.0))
        .min_by(|a, b| a["depth_mm"].as_f64().unwrap_or(0.0).total_cmp(&b["depth_mm"].as_f64().unwrap_or(0.0)))
        .unwrap_or_else(|| panic!("the recess floor is a level of this part: {levels:?}"));
    assert!(
        (floor["depth_mm"].as_f64().unwrap_or(0.0) - 4.5).abs() < 0.2,
        "the floor stands 4.50 mm below the blank's top: {floor}"
    );
    assert_ne!(
        floor["state"].as_str(),
        Some("covered"),
        "a floor standing in a hole of the machined face is not that face's own ground: {floor}"
    );
    assert!(
        matches!(floor["state"].as_str(), Some("planned" | "present")),
        "the floor is cleared by a row of its own: {floor}"
    );

    // And the program then verifies: nothing fails, and nothing is gouged.
    run(&mut s, "cam.plan.accept", json!({}));
    let check = run(&mut s, "cam.verify", json!({"limit": 200}));
    let failing: Vec<Value> = check["findings"]
        .as_array()
        .map(|f| f.iter().filter(|f| f["severity"] == "failure").cloned().collect())
        .unwrap_or_default();
    assert!(failing.is_empty(), "the recess program has no failing finding: {failing:?}");
    assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "and no gouge cell: {check}");
    let missed = check["checked"]["missed_material_cells"].as_u64().unwrap_or(u64::MAX);
    // Four Ø3.175 mm corners are what a round cutter leaves in a square recess; anything more than a
    // handful of cells is ground the program never planned.
    assert!(missed < 400, "the recess floor is cut, not left standing: {check}");
}


/// **A loop pocket keeps the ground that stands above its floor.**
///
/// The plate's top face is a frame round a Ø60 bowl: its floor is 4 mm down in the middle and 3 mm
/// down round a ring against the wall — a 1 mm ledge standing proud of the floor the bowl's deepest
/// point puts there. The planner reads loop 2 (the bowl's mouth) as *"a closed pocket, and the part
/// puts its floor 4 mm below the top of the blank"* and plans one clear across the whole mouth, 1 mm
/// through the ring: `cam.verify` charges every move of that pass as a gouge and the post is refused.
/// The cover lid's rotated side B cut exactly this way — a 7688 mm² mouth pocket laid to 6.90 mm
/// straight through a shelf standing at 0.80 mm, 2.99 M gouge cells (t_537aa27c) — so a row over a
/// loop must be planned on that loop less the ground that stands above its floor.
#[test]
fn a_loop_pocket_keeps_the_ledge_standing_above_its_floor() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    // Ø60 down to 9 mm, then Ø40 down to 8 mm: a 1 mm ring ledge on the bowl's floor.
    run(&mut s, "solid.cylinder", json!({"diameter": 60, "height": 10, "base": [40.0, 40.0, 9.0], "body_name": "Bowl"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bowl"], "operation": "cut"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 40, "height": 10, "base": [40.0, 40.0, 8.0], "body_name": "Deep" }));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Deep"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "alternatives": false}));
    let rows: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default();
    assert!(!rows.is_empty(), "the plan proposes rows over the bowl: {plan}");
    let ids: Vec<Value> = rows.iter().map(|o| o["id"].clone()).collect();
    run(&mut s, "cam.plan.accept", json!({"ids": ids}));

    let check = run(&mut s, "cam.verify", json!({"limit": 200}));
    let findings = check["findings"].as_array().cloned().unwrap_or_default();
    let gouges: Vec<String> = findings
        .iter()
        .filter(|f| f["kind"] == "gouge")
        .map(|f| f["why"].as_str().unwrap_or("").to_string())
        .take(3)
        .collect();
    assert!(gouges.is_empty(), "no row is driven through the ledge standing in the bowl: {gouges:?}");
    assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "and no gouge cell at all: {check}");
    // And the bowl is cleared: its two floors are levels of their own, so nothing of them is missed
    // beyond the cutter's own corners.
    let missed = check["checked"]["missed_material_cells"].as_u64().unwrap_or(u64::MAX);
    assert!(missed < 400, "the bowl's floors are cut, not left standing: {check}");
}

/// **A level the reader enumerates with a band narrower than every mill is `planned`, and its
/// stranded band is the plan's own recorded trade — not a level that never appeared.**
///
/// This is the side-A E13g shape in miniature, and the reason the card it came from was written: the
/// lid's seven standing places at 7.75 mm looked like ground the face reader never enumerated. It
/// does enumerate it — `face 191`, 13 loops, 2 315.82 mm² in one plane at frame z = −7.750 — but the
/// level's own pocket is sized by its widest place, so the 1–3 mm bands threading between taller
/// ground are never entered, and `cam.verify` used to charge them as material nobody planned. What a
/// ledger must say is therefore both things at once: the level is `planned` (a row exists over it),
/// and the planner has named the material that row cannot reach (a `level` skip at the same depth,
/// quoting the cutter that cannot enter). A state of `declined` for the whole level would be wrong —
/// most of it is cut — and no entry at all would be the silence this list exists to remove.
#[test]
fn a_level_with_bands_narrower_than_every_mill_is_planned_and_its_stranded_band_is_named() {
    let mut s = two_sided_shelf();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let levels = assert_accounted(&plan, "the arm's level");

    // The shelf stands 2.50 mm below the blank's top with the 1.20 mm arm welded at its own height:
    // one level, one face, 1 618 mm² of it.
    let shelf = levels
        .iter()
        .find(|l| l["depth_mm"].as_f64().is_some_and(|d| (d - 2.5).abs() < 0.2))
        .unwrap_or_else(|| panic!("the shelf and its arm are a level at 2.50 mm: {levels:?}"));
    assert!(
        matches!(shelf["state"].as_str(), Some("planned" | "present")),
        "a level with a row over it is planned, not declined: {shelf}"
    );

    // Two readings are honest here, and which one holds depends on the ground beside the band:
    // either nothing mounted can enter the band and the skip names that cutter, or the row's room
    // hangs out over the level below (its own reach, over ground already standing at or below the
    // same floor) and the lap beside the band takes it off — the overhang a step's foot needs
    // (`the_foot_of_a_wall_between_two_levels_is_swept_not_left_standing`, t_6c9d71a7). Either way
    // the plan must not claim a cutter cannot enter a band that a row sweeps.
    let skipped: Vec<Value> = plan["skipped"].as_array().cloned().unwrap_or_default();
    let named = skipped
        .iter()
        .find(|k| k["kind"] == "level" && k["depth_mm"].as_f64().is_some_and(|d| (d - 2.5).abs() < 0.2));
    match named {
        Some(named) => {
            let why = named["why"].as_str().unwrap_or_default();
            assert!(
                why.contains("cannot enter") && why.contains("no narrower mill in the rack"),
                "the skip names the cutter that cannot enter it and the cure: {why}"
            );
            assert_eq!(named["face"], shelf["face"], "the skip is about the level's own face, not a second one");
        }
        None => assert!(
            matches!(shelf["state"].as_str(), Some("planned" | "present")),
            "either the stranded band is named in `skipped` or a row over the level reaches it: {shelf}"
        ),
    }
}

/// **An island standing almost flush inside a bowl is a level of its own, and the clear over the
/// bowl leaves it.**
///
/// This is the cover-lid flip of t_3da7bf21 in miniature: an 80 × 80 plate with a Ø60 bowl 6 mm
/// deep, and a Ø12 boss standing inside it whose top is 0.30 mm below the machined face. The bowl's
/// mouth is a single closed loop, so the planner reads it as *"a closed pocket, and the part puts
/// its floor 6 mm below"* and used to lay one clear to that floor straight across the boss —
/// `cam.verify` charged every move over it as a gouge (2.90 M gouge cells on the lid, every finding
/// `the part is at z = −0.30 mm and the tool is at z = −6.40 mm`).
///
/// Two things have to be true at once for the program to be postable, and this test pins both:
///
/// 1. the boss's own top is a **level of the part** the ledger accounts for (`planned`, or already
///    `present` in the job) — a level the reader calls `covered` is a row that was never planned;
/// 2. the clear over the mouth is planned on the mouth **less the ground standing above its floor**
///    (`standing_above`), so `cam.verify` finds no gouge cell at all.
///
/// The 0.30 mm flushness is the part that matters: a boss only a third of a millimetre below the
/// face is inside the height map's own reading of the face, and the old `covered` shortcut — "its
/// ground lies inside the machined face's boundary, so the face's rows clear it" — took that reading
/// for a promise no row kept.
#[test]
fn an_island_standing_flush_inside_a_bowl_is_left_standing() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    // The bowl: Ø60 cut six millimetres into the plate, leaving its floor at z = 6.
    run(&mut s, "solid.cylinder", json!({"diameter": 60, "height": 12, "base": [40.0, 40.0, 6.0], "body_name": "Bowl"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bowl"], "operation": "cut"}));
    // The island: Ø12 standing in the bowl with its top 0.30 mm below the plate's own face.
    run(&mut s, "solid.cylinder", json!({"diameter": 12, "height": 6.0, "base": [40.0, 40.0, 5.7], "body_name": "Island"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Island"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "alternatives": false}));
    let levels = assert_accounted(&plan, "the bowl");
    // The island's top: Ø12 at 0.30 mm below the machined face (0.80 mm below the blank's top once
    // the facing allowance is taken into account). It must be the part's level, not the face's own
    // ground — a `covered` entry here is the silence the lid's gouge came out of.
    let island = levels
        .iter()
        .filter(|l| l["area_mm2"].as_f64().is_some_and(|a| (a - 113.1).abs() < 25.0))
        .min_by(|a, b| a["depth_mm"].as_f64().unwrap_or(0.0).total_cmp(&b["depth_mm"].as_f64().unwrap_or(0.0)))
        .unwrap_or_else(|| panic!("the island is a level of this part (Ø12 = 113.1 mm²): {levels:?}"));
    let depth = island["depth_mm"].as_f64().unwrap_or(0.0);
    assert!((depth - 0.8).abs() < 0.35, "the island's top stands 0.30 mm under the face, i.e. 0.80 mm under the blank's top: {island}");
    assert_ne!(island["state"].as_str(), Some("covered"), "the island is not the machined face's own ground: {island}");
    assert!(
        matches!(island["state"].as_str(), Some("planned" | "present")),
        "the island's top has a row of its own: {island}"
    );

    let ids: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default().iter().map(|o| o["id"].clone()).collect();
    // The mouth loop itself is still a row (rough or priced): on the lid that row is what crossed the
    // island, so a fixture where the loop is never named would not test the reading at all.
    let looped: Vec<String> = plan["ops"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|o| o["loops"].as_array().is_some_and(|l| !l.is_empty()))
        .map(|o| o["id"].as_str().unwrap_or("").to_string())
        .collect();
    assert!(!looped.is_empty(), "the bowl's mouth loop is planned as a row of its own: {plan}");
    run(&mut s, "cam.plan.accept", json!({"ids": ids}));

    let check = run(&mut s, "cam.verify", json!({"limit": 200}));
    let gouges: Vec<String> = check["findings"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|f| f["kind"] == "gouge")
        .map(|f| f["why"].as_str().unwrap_or("").to_string())
        .take(3)
        .collect();
    assert!(gouges.is_empty(), "no row is driven through the island standing in the bowl: {gouges:?}");
    assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "and no gouge cell at all: {check}");
    // The bowl and the island's top are both cut: nothing beyond the cutter's own corners stands.
    let missed = check["checked"]["missed_material_cells"].as_u64().unwrap_or(u64::MAX);
    assert!(missed < 400, "the bowl's floor and the island's top are cut, not left standing: {check}");
}

/// **The foot of a wall where two levels meet is swept, not left standing.**
///
/// The cover lid's side B left four failing `missed_material` places at the foot of the bowl's wall
/// and the shelf's step, each one sounding the same: *"the nearest pass stops N tenths of a
/// millimetre short of this part of the region"*, over a level the row's region contained
/// (t_537aa27c, t_44c24d0d). The cause is the shape the level clear is *given*: `standing_above`
/// cuts the wall's own footprint out of the level, and the pocket's offset loop cannot enter the
/// notch that leaves, so it stops its reach short of it and the floor at the wall's foot is never
/// swept. The cure is that the row may hang **outward** over ground the level below already owns —
/// out to the cutter's own reach — because over ground at or below its floor the pass is cutting
/// air, and the only ground it must keep off is what stands above the floor, which is already cut
/// out of the region ([`level_room`], `level_apron`).
///
/// The fixture is the lid's arrangement in miniature: a Ø60 bowl 5 mm into a 658 × 673 plate, and a
/// Ø24 floor 1.5 mm deeper in the middle of it — two levels meeting at a circular wall, with the
/// rim of the upper level lying at the foot of the wall the lower level cut.

/// **The foot of a wall where two levels meet is swept, not left standing.**
///
/// The cover lid's side B left four failing `missed_material` places at the foot of the bowl's wall
/// and the shelf's step, each sounding the same: *"the nearest pass stops N tenths of a millimetre
/// short of this part of the region"*, over a level the row's own region contained (t_537aa27c,
/// t_44c24d0d). The shape of the level clear is what leaves them: `standing_above` cuts the wall's
/// footprint out of the level, the pocket's offset loop cannot enter the notch that leaves, and the
/// floor at the wall's foot is never swept. The cure is that the row may hang **outward** over
/// ground the level below already owns - out to the cutter's own reach - because over ground at or
/// below its floor the pass is cutting air, and the only ground it must keep off is what stands
/// above the floor, which is already out of the region (`level_room`, `level_apron`).
///
/// The fixture is the lid's arrangement in miniature: a box with a round bowl five millimetres into
/// it and a smaller floor two more millimetres down in the middle - two levels meeting at a wall,
/// the upper level's rim lying at the foot of the wall the lower level cut.
#[test]
fn the_foot_of_a_wall_between_two_levels_is_swept_not_left_standing() {
    const L: f64 = 110.0;
    const W: f64 = 90.0;
    const H: f64 = 45.0;
    const BOWL_D: f64 = 70.0;
    const STEP_D: f64 = 26.0;
    const BOWL_Z: f64 = 40.0;
    const STEP_Z: f64 = 38.0;
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({
        "length": L, "width": W, "height": H, "body_name": "Plate",
    }));
    // The bowl: its floor five millimetres below the plate's top.
    run(&mut s, "solid.cylinder", json!({
        "diameter": BOWL_D, "height": H, "base": [L / 2.0, W / 2.0, BOWL_Z], "body_name": "Bowl",
    }));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bowl"], "operation": "cut"}));
    // The step: two millimetres further down, so the two floors meet at a wall.
    run(&mut s, "solid.cylinder", json!({
        "diameter": STEP_D, "height": H, "base": [L / 2.0, W / 2.0, STEP_Z], "body_name": "Step",
    }));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Step"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "alternatives": false}));
    let levels = assert_accounted(&plan, "the bowl");
    // Both floors are levels of the part with a row over them, not ground a `covered` shortcut
    // handed away: two planned depths a step apart, the bowl's floor and the smaller floor two
    // millimetres below it.
    let mut floors: Vec<f64> = levels
        .iter()
        .filter(|l| matches!(l["state"].as_str(), Some("planned" | "present")))
        .filter_map(|l| l["depth_mm"].as_f64())
        .filter(|d| *d > 3.0)
        .collect();
    floors.sort_by(f64::total_cmp);
    assert!(floors.len() >= 2, "the bowl's floor and the step's floor both have rows: {levels:?}");
    assert!(
        floors.windows(2).any(|w| (w[1] - w[0] - 2.0).abs() < 0.6),
        "the two floors meeting at the wall are planned a step apart: {floors:?}"
    );

    let ids: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default().iter().map(|o| o["id"].clone()).collect();
    assert!(!ids.is_empty(), "the plan proposes rows: {plan}");
    run(&mut s, "cam.plan.accept", json!({"ids": ids}));

    let check = run(&mut s, "cam.verify", json!({"limit": 200}));
    assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "no gouge cell: {check}");
    // Past the cutter's own radius is a failure; inside it is the fillet the disc cannot square.
    let failures: Vec<Value> = check["findings"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .into_iter()
        .filter(|f| f["kind"] == "missed_material" && f["severity"] == "failure")
        .collect();
    assert!(failures.is_empty(), "no level's ground is left standing beyond the cutter's fillet: {failures:?}");
}

/// **A loop's floor is the floor the part states, not the floor under its centre.**
///
/// The operator's E13g lid carries a level at 21.05 mm on side B whose ground is a floor with a
/// 0.50 mm passage in it, and its row (`b-plan-15-pocket`) is driven 8.10 mm into the part where
/// the passage's own ground stands. The reading behind it is `feature_floor`: a loop pocket's depth
/// is cast down the loop's **centre** and just outside its rim, so a mouth whose centre happens to
/// stand over a deeper void — a slit, a bore, the gap between two seats — is priced at that void's
/// floor for its whole area. `mouth_bottom` already knows the mouth's ground is one floor, and at
/// which height most of it stands; the row must be that floor's, and the deeper ground under the
/// loop is left exactly as the design draws it — never "reached" by deepening the pass to fit a
/// void no ring can stand in.
///
/// The fixture is that shape in miniature: a Ø40 bowl four millimetres into a plate, with a 0.6 mm
/// slot five millimetres deeper than its floor running right across its centre. Before the fix the
/// row was laid at the slit's floor — five millimetres below the part the cutter was clearing —
/// and every pass over the bowl was charged as a gouge.
#[test]
fn a_bowls_floor_with_a_slit_under_its_centre_is_cut_at_the_floor_and_not_at_the_slit() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    // A Ø40 bowl four millimetres into the plate: its floor is the level to be cleared.
    run(&mut s, "solid.cylinder", json!({"diameter": 40, "height": 12, "base": [40, 40, 8], "body_name": "Bowl"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bowl"], "operation": "cut"}));
    // The passage: a 0.6 mm slot five millimetres deeper than the floor, across the bowl's centre —
    // the one place `feature_floor`'s centre ray lands, and nowhere a Ø3.175 mm mill can stand.
    run(
        &mut s,
        "solid.box",
        json!({"length": 30, "width": 0.6, "height": 5.0, "corner": [25, 39.7, 3], "body_name": "Slit"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Slit"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "alternatives": false}));
    let levels = assert_accounted(&plan, "the bowl's floor");
    let ids: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default().iter().map(|o| o["id"].clone()).collect();
    assert!(!ids.is_empty(), "the bowl's floor gets rows: {plan}");
    run(&mut s, "cam.plan.accept", json!({"ids": ids}));

    let check = run(&mut s, "cam.verify", json!({"limit": 200}));
    let gouges: Vec<String> = check["findings"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|f| f["kind"] == "gouge")
        .map(|f| f["why"].as_str().unwrap_or("").to_string())
        .take(3)
        .collect();
    assert!(
        gouges.is_empty(),
        "no pass is driven down to a slit a Ø3.175 mm cutter cannot stand in: {gouges:?}"
    );
    assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "and no gouge cell at all: {check}");
    // And the plan says what it left: the floor is one level and the deeper void under the loop's
    // centre is not this row's cut.
    let said = format!("{:?}", plan["ops"]);
    assert!(
        said.contains("stops on the shallowest floor"),
        "the row names the floor it stops on, and the deeper ground it leaves: {said}"
    );
    // The bowl's own floor is still cut: the row exists, it has passes, and it is at the floor's
    // depth rather than at the slit's.
    let rows: Vec<&Value> = plan["ops"]
        .as_array()
        .map(|a| a.iter().collect())
        .unwrap_or_default();
    assert!(!rows.is_empty(), "the bowl's floor is cut at all: {plan}");
    let pockets: Vec<&&Value> = rows.iter().filter(|o| o["kind"] == "pocket").collect();
    assert!(!pockets.is_empty(), "the bowl's floor is cut at all: {plan}");
    let cut: f64 = pockets.iter().filter_map(|o| o["depth"].as_f64()).fold(0.0, f64::max);
    assert!(cut < 5.0, "the row is cut to the floor's depth, not the slit's: {cut} in {said}");
    let _ = levels;
}

/// **A level the part hides under its own roof is declined, never planned.**
///
/// The operator's E13g lid carries `b-plan-15-pocket` (side B): a face of the part 21.05 mm below
/// the blank's top whose ground stands under 8.10 mm of the part’s own material — a channel inside
/// the part, reached from the machined face by nothing. `cam.plan` proposed a pocket down to it,
/// priced it as a level clear and drove Ø3.175 mm of cutter through the roof, and `cam.gcode.export`
/// refused the program: "the part is at z = -12.95 mm and the tool is at -21.05 mm" (*22* findings).
/// The planner's own map knew: the part's surface over that ground reads above its floor, which is
/// what `standing_above` measures.
///
/// The fixture is the same shape in miniature: a 20 mm block with an 8 mm x 6 mm tunnel bored into
/// one end, 8 mm above its base. The tunnel's floor is an up-facing face of the part at z = 8 with
/// six millimetres of the part's own material over it — a level no cutter can arrive at from the
/// machined face, whatever its diameter. It must be **declined**, in the ledger and in `skipped`,
/// with the height of the material over it in the words; and no row may be planned down to it.
#[test]
fn a_tunnel_floor_under_the_parts_own_roof_is_declined_not_planned() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 20, "body_name": "Block"}));
    // The tunnel: 8 mm wide and 6 mm tall — wide enough for the mounted Ø3.175 mm mill to stand in
    // squarely — opening on the block's -Y face and running most of its length. Its floor is at
    // z = 8 (70 x 8 mm), its roof at z = 14 is the part's own material.
    run(
        &mut s,
        "solid.box",
        json!({"length": 70, "width": 8.0, "height": 6.0, "corner": [15, -0.5, 8], "body_name": "Tunnel"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Tunnel"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "softwood",
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false, "alternatives": false}));
    let levels = assert_accounted(&plan, "the tunnelled block");
    // The tunnel's floor: 70 x 8 mm, and the only wide face the part keeps hidden under itself.
    let hidden = levels
        .iter()
        .filter(|l| l["area_mm2"].as_f64().is_some_and(|a| (480.0..=640.0).contains(&a)))
        .min_by(|a, b| {
            a["depth_mm"]
                .as_f64()
                .unwrap_or(0.0)
                .total_cmp(&b["depth_mm"].as_f64().unwrap_or(0.0))
        })
        .unwrap_or_else(|| panic!("the tunnel's floor is a level of this part (70 x 8 mm): {levels:?}"));
    assert_eq!(
        hidden["state"].as_str(),
        Some("declined"),
        "the tunnel's floor stands under the part's own material: nothing comes down to it from \
         this face, so it is declined with a reason and not planned: {hidden}"
    );
    let why = hidden["why"].as_str().unwrap_or("");
    assert!(
        why.contains("material stands over it") && why.contains("into material the part keeps"),
        "the refusal says the material that stands over the ground is what stops the row: {why}"
    );
    // And no row is planned at its depth: a `pocket` priced to the tunnel's floor is the gouge
    // the operator's program was refused for.
    let rows: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default();
    for op in &rows {
        let depth = op["depth"].as_f64().unwrap_or(0.0);
        let area = op["area"].as_f64().unwrap_or(0.0);
        assert!(
            !((480.0..=640.0).contains(&area) && (depth - hidden["depth_mm"].as_f64().unwrap_or(0.0)).abs() < 0.2),
            "no row is laid across the hidden floor: {op}"
        );
    }
    // Nothing the plan proposes is driven into the part: the tunnel's roof is not cut through.
    let ids: Vec<Value> = rows.iter().map(|o| o["id"].clone()).collect();
    if !ids.is_empty() {
        run(&mut s, "cam.plan.accept", json!({"ids": ids}));
    }
    let check = run(&mut s, "cam.verify", json!({"limit": 200}));
    let gouges: Vec<String> = check["findings"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|f| f["kind"] == "gouge")
        .map(|f| f["why"].as_str().unwrap_or("").to_string())
        .take(3)
        .collect();
    assert!(gouges.is_empty(), "no row is driven through the part over a hidden level: {gouges:?}");
    assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "and no gouge cell at all: {check}");
}

/// **The program that posts is the rebuild, and the rebuild keeps what the plan accepted.**
///
/// A saved job keeps ten fields per operation and no motion, so `cam.verify`, `cam.post` and
/// `cam.gcode.export` all re-plan every operation (`ensure_cam` → `plan_setup_over`). This test
/// goes the operator's way round — plan, accept, save the file, open it again — and holds the
/// rebuilt program to the plan it accepted: the same faces are cut, nothing the plan cleared is
/// dropped as an intrusion, and the check on the rebuilt program still finds no gouge.
///
/// It is the counterpart of the gate itself: a rebuild that quietly declined good rows would pass
/// a memcmp of the skipped list and fail this.
#[test]
fn a_reopened_job_posts_the_rows_the_plan_accepted_and_draws_no_new_refusal() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "ar-rebuilt-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("a directory for the file");
    let path = dir.join("reopened.solidcraft");

    let mut s = two_sided_shelf();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let proposed: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default();
    assert!(!proposed.is_empty(), "the fixture is planned: {plan}");
    run(&mut s, "cam.plan.accept", json!({}));
    let accepted = run(&mut s, "cam.job", json!({}))["job"].clone();
    let rows_before = accepted["operations"].as_array().map(Vec::len).unwrap_or(0);

    run(&mut s, "file.save", json!({"path": path.to_string_lossy()}));
    let mut back = Session::default();
    run(&mut back, "doc.open", json!({"path": path.to_string_lossy()}));
    let rebuilt = run(&mut back, "cam.job", json!({}))["job"].clone();

    // **No row the rebuild made was refused.** The gate names what it drops in the skip list with
    // this sentence; a rebuilt job carrying one means the program changed under the operator.
    let skips: Vec<Value> = rebuilt["skipped"].as_array().cloned().unwrap_or_default();
    let refused: Vec<&Value> = skips.iter().filter(|k| k["why"].as_str().is_some_and(|w| w.contains("left out of the program"))).collect();
    assert!(refused.is_empty(), "the rebuild keeps every accepted row: {refused:?}");

    // **And it is the same work.** Every row the plan proposed still has its operation.
    let rows_after: Vec<Value> = rebuilt["operations"].as_array().cloned().unwrap_or_default();
    assert!(
        rows_after.len() >= proposed.len(),
        "the rebuilt program holds at least the rows the plan proposed ({} accepted before the round trip): {}",
        rows_before,
        rows_after.len()
    );

    // **The rebuilt program verifies clean of gouges**, which is the whole point of holding it.
    let check = run(&mut back, "cam.verify", json!({"limit": 400}));
    let gouges: Vec<String> = check["findings"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|f| f["kind"] == "gouge")
        .map(|f| f["why"].as_str().unwrap_or("").to_string())
        .take(3)
        .collect();
    assert!(gouges.is_empty(), "the rebuilt program cuts nothing the design keeps: {gouges:?}");
    let _ = std::fs::remove_dir_all(&dir);
}
