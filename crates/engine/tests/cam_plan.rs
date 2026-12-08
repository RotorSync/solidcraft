//! `cam.plan`: the operations a part needs, proposed with a reason each, and the operator's hand on
//! the tool before anything joins the job.
//!
//! These are integration tests on the **command surface**, not on the planner's internals: every
//! claim the card makes is a claim about what `cam.plan`, `cam.plan.set` and `cam.plan.accept`
//! answer, so that is what is exercised. It also means the tests compile without the engine's
//! `#[cfg(test)]` modules, which several cards edit at once.
//!
//! The part is the shape the drill card's cross-check found on E13g's own face 26: 13 loops, a Ø2.5
//! hole at (44.81, 19.35) and a Ø3.4 at (43.09, 55.85), and no drill in the 126-tool library within
//! 0.05 mm of Ø3.4. A plate with a pocket, one hole a bit matches and one it does not is the same
//! case in miniature; the live E13g run is the other half of the acceptance.
//!
//! What each test is for:
//!
//! * the plan names every feature and **accounts for the one it cannot cut** — silence about a
//!   feature is the failure mode that matters, because a hole nobody notices is not in the program;
//! * the same part and rack give the same proposal, byte for byte;
//! * accepting produces the same G-code as building the operations by hand;
//! * an operator's re-tooled cutter is kept across a replan, and a swap that cannot cut is refused
//!   with the name of the widest cutter that can.

use serde_json::{Value, json};
use solidcraft_engine::{Sel, Session};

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

fn scratch(name: &str) -> std::path::PathBuf {
    // **One directory per call, not per process.** These tests run in parallel threads of one
    // binary, so a pid-only name is shared by every test that asks for the same one: two `e13g()`
    // callers wrote and read the same STEP path at once, and the reader saw a half-written file
    // ("STEP syntax error at line 1: expected a keyword") instead of the fixture. The counter is
    // the test's own, so the paths are still reproducible within a run and differ between them.
    use std::sync::atomic::{AtomicUsize, Ordering};
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "solidcraft-plan-{}-{}-{name}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

/// The part: an 80 x 80 x 10 plate with a 20 x 20 pocket cut 5 mm into it, a Ø2.5 hole through it at
/// `(44.81, 19.35)` and a Ø3.4 at `(43.09, 55.85)` — the two holes and the sizes the drill card's
/// E13g cross-check found, on a blank every one of them sits inside.
fn holed_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Plate"}));
    // The pocket's cutter reaches past the top face: a cut that ends exactly on it leaves a
    // coplanar face behind, and the face this test wants is the plate's own top.
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 6, "corner": [10, 10, 5], "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    for (name, dia, x, y) in [("Bit25", 2.5, 44.81, 19.35), ("Bit34", 3.4, 43.09, 55.85)] {
        run(&mut s, "solid.cylinder", json!({"diameter": dia, "height": 20, "base": [x, y, -5.0], "body_name": name}));
        run(&mut s, "solid.combine", json!({"target": "Plate", "tools": [name], "operation": "cut"}));
    }
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

/// The rack: a 3.175 and a 6 mm flat cutter, the Ø2.5 drill the small hole needs, and the Ø3.175
/// drill that is 0.225 mm too small for the Ø3.4 hole. Nothing in it is within 0.05 mm of Ø3.4 —
/// the case the drill card found, and the one the plan has to name rather than skip silently.
fn rack() -> Value {
    json!([{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
           {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
           {"number": 3, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
           {"number": 4, "library": "drill-bits/3-175-12mm-drill"}])
}

/// The plate with a job on its top face (from the selection) and that rack mounted.
fn jobbed_plate() -> Session {
    let mut s = holed_plate();
    run(&mut s, "cam.job.create", json!({"tools": rack(), "material": "aluminum_6061"}));
    s
}

fn plan(s: &mut Session) -> Value {
    run(s, "cam.plan", json!({}))
}

fn ops<'a>(plan: &'a Value, kind: &str) -> Vec<&'a Value> {
    plan["ops"].as_array().expect("ops").iter().filter(|o| o["kind"] == kind).collect()
}

fn op_ids(plan: &Value) -> Vec<String> {
    plan["ops"].as_array().expect("ops").iter().map(|o| o["id"].as_str().expect("an id").to_string()).collect()
}

/// The FNV-1a the other CAM pins use, so a checksum here means what it means there.
fn program_checksum(text: &str) -> String {
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    for b in text.as_bytes() {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{h:016x}")
}

/// **The program's own text**, from its first banner line (`( solidcraft-cam … )`) onward.
///
/// Before that banner the post writes the preamble that names the *run*: the build hash, the
/// per-open document identity (`… document f64697940bdea563-34`), the revision's own save clock and
/// the export stamp. Two postings of one unchanged program differ there and nowhere else — same
/// moves, same Z words, four preamble lines apart — so a checksum taken from byte 0 answers a
/// different digest for the same cut on every run of the same code. A pin in this file is over the
/// program, not over which session posted it: hashing starts here.
fn program_body(text: &str) -> &str {
    let at = text.find("( solidcraft-cam").unwrap_or(0);
    &text[at..]
}

/// The program with the lines that record **which run posted it** dropped: the build hash, the
/// document identity with its per-open counter, the revision's save clock and the export stamp.
///
/// Two sessions posting one program cannot agree on those — a fresh document open gets its own
/// `…-NN` and each export its own clock — so comparing the whole files compares the run, not the
/// cut. Everything else in the preamble (version, file role) is kept: those are properties of the
/// post, and a test that rebuilt the post differently should see them move.
fn without_run_stamps(text: &str) -> String {
    const RUN: [&str; 4] = ["( build ", "( job ", "( revision ", "( exported "];
    text.lines()
        .filter(|line| !RUN.iter().any(|prefix| line.starts_with(prefix)))
        .collect::<Vec<_>>()
        .join("\n")
}

/// The program with each operation's **id** replaced by one placeholder, which is the only thing that
/// differs between a planned operation (`plan-1-face`) and the same one built by hand (`face-1`).
/// The ids appear in three places — the per-operation comment, the tool line and, when the program
/// is posted over a `cam.verify` finding, the header — so they are replaced by name everywhere.
fn without_ids(text: &str, ids: &[String]) -> String {
    let mut out = text.to_string();
    // Longest first: an id that is a prefix of another (`plan-3-pocket` of `plan-3-pocket-finish`)
    // would otherwise eat the longer one's tail and leave `OP-finish` behind.
    let mut ids: Vec<&String> = ids.iter().collect();
    ids.sort_by_key(|id| std::cmp::Reverse(id.len()));
    for id in ids {
        out = out.replace(id.as_str(), "OP");
    }
    out
}

#[test]
fn the_plan_names_the_face_pass_the_holes_and_the_pocket_and_names_the_hole_no_bit_fits() {
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    assert_eq!(p["body"], "Plate", "{p}");
    assert_eq!(p["material"], "aluminum_6061");
    assert_eq!(p["created_job"], false, "the job was already there: {p}");

    // Facing first: the blank stands 0.5 mm above the face, and the widest flat cutter takes it.
    let face = ops(&p, "face");
    assert_eq!(face.len(), 1, "one facing pass: {p}");
    assert_eq!(face[0]["tool"], 3, "the 6 mm flat cutter, not the 3.175: {p}");
    let face_reason = face[0]["reason"].as_str().expect("a reason");
    assert!(face_reason.contains("facing"), "{face_reason}");
    assert!(face_reason.contains("T3") && face_reason.contains("Ø6"), "the reason names the cutter: {face_reason}");
    // …and the row's depth is the material the pass takes off, not the missing `depth` field of a
    // face op: a row reading 0.0 beside a sentence reading half a millimetre is a row an operator
    // cannot check the part against.
    let face_depth = face[0]["depth"].as_f64().expect("a depth");
    assert!((face_depth - 0.5).abs() < 1e-9, "the facing row reports the 0.5 mm skim: {face_depth} in {p}");
    assert!(face_reason.contains("0.50 mm"), "and the sentence quotes the same number: {face_reason}");

    // The Ø2.5 hole is drilled by the Ø2.5 bit, and the op says which hole.
    let drills = ops(&p, "drill");
    assert_eq!(drills.len(), 1, "one drill for the one hole a bit matches: {p}");
    assert_eq!(drills[0]["tool"], 2);
    let holes = drills[0]["holes"].as_array().expect("holes").clone();
    assert_eq!(holes.len(), 1, "the Ø2.5 hole joins the drill op, and the Ø3.4 does not: {holes:?}");
    let drilled = holes[0].as_str().expect("a hole");
    assert!(drilled.starts_with("Ø2.5"), "{drilled}");
    assert!(drilled.contains("44.81") && drilled.contains("19.35"), "the hole's own centre, on the part: {drilled}");

    // The pocket is one operation, narrowed to its own loop, on the widest cutter that clears it —
    // and the pass behind it is the finishing pass on another cutter, over the same loop.
    let pockets: Vec<&Value> = ops(&p, "pocket").into_iter().filter(|o| o["stage"] != "finish").collect();
    assert_eq!(pockets.len(), 1, "one pocket for the one closed loop that is not a hole: {p}");
    assert!(!pockets[0]["loops"].as_array().expect("loops").is_empty(), "the pocket names its loop: {p}");
    assert_eq!(pockets[0]["tool"], 3, "a 20 x 20 pocket takes the 6 mm cutter: {p}");
    assert!(pockets[0]["passes"].as_u64().unwrap_or(0) > 0, "it says how many passes: {p}");
    assert!(pockets[0]["est_seconds"].as_f64().unwrap_or(0.0) > 0.0, "and what it costs: {p}");
    let finishing: Vec<&Value> = ops(&p, "pocket").into_iter().filter(|o| o["stage"] == "finish").collect();
    assert_eq!(finishing.len(), 1, "and the finish that takes its allowance off: {p}");

    // The Ø3.4 hole has no bit its size — and no mounted mill can bore it either: a Ø3.175 mill
    // leaves 0.11 mm of wall, and the helix entry needs 0.63 mm. So it is **named**, with the
    // cutter that would fit — not "load a bigger mill", and not silence.
    assert!(ops(&p, "bore").is_empty(), "no mounted mill can bore a Ø3.4 hole: {p}");
    let skipped = p["skipped"].as_array().expect("skipped");
    let big = skipped
        .iter()
        .find(|x| x["feature"].as_str().unwrap_or_default().contains("Ø3.4"))
        .unwrap_or_else(|| panic!("the Ø3.4 hole is named under `skipped`: {p}"));
    let why = big["why"].as_str().unwrap_or_default();
    assert!(why.contains("Ø2.35") || why.contains("2.35"), "it names the cutter that would bore it: {why}");
    assert!(why.contains("bore") && why.contains("0.05"), "and why the mounted one cannot: {why}");

    // Run order: **one block per cutter**, which is what the pass is for, and the finishing pass
    // still immediately behind the rough it takes its allowance from — the pair is carried as one
    // unit because the 0.15 mm it is planned from is finer than the field the safety proof reads.
    // Every row was proved against the stock before it moved: a pocket that would have buried a
    // hole is refused, not reordered (see `a_grouping_that_would_bury_a_row_is_refused_...`).
    let rows: Vec<&Value> = p["ops"].as_array().expect("ops").iter().collect();
    let kinds: Vec<&str> = rows.iter().map(|o| o["kind"].as_str().unwrap_or("")).collect();
    let mut present = kinds.clone();
    present.sort_unstable();
    assert_eq!(present, ["contour", "drill", "face", "pocket", "pocket"], "{kinds:?}");
    let mut changes = 0;
    for pair in rows.windows(2) {
        if pair[0]["tool"] != pair[1]["tool"] {
            changes += 1;
        }
    }
    let mut tools: Vec<i64> = rows.iter().filter_map(|o| o["tool"].as_i64()).collect();
    tools.dedup();
    assert_eq!(changes, tools.len() - 1, "every cutter runs one block, so changes = cutters - 1: {kinds:?}");
    let finish_at = rows.iter().position(|o| o["stage"] == "finish").expect("a finishing pass");
    let rough_at = rows[..finish_at]
        .iter()
        .rposition(|o| o["stage"] == "rough" && o["loops"] == rows[finish_at]["loops"])
        .expect("its rough ahead of it");
    assert_eq!(finish_at, rough_at + 1, "the finish runs straight after its rough: {kinds:?}");

    for op in p["ops"].as_array().expect("ops") {
        let reason = op["reason"].as_str().unwrap_or_default();
        assert!(reason.len() > 40, "every op carries a sentence, not a code: {reason}");
        assert!(reason.ends_with('.'), "and it is a sentence: {reason}");
        let slot = op["tool"].as_i64().unwrap_or_default();
        assert!((1..=4).contains(&slot), "every op names a mounted pocket: {op}");
    }
}

#[test]
fn the_same_part_and_rack_give_the_same_proposal_byte_for_byte() {
    // A plan an operator can pin has to be reproducible: two sessions, the same commands, the same
    // bytes. Anything that leaked a hash-order, a pointer or a wall-clock would show up here.
    let mut a = jobbed_plate();
    let mut b = jobbed_plate();
    let first = plan(&mut a);
    let second = plan(&mut b);
    let fa = serde_json::to_string(&first).expect("the proposal serialises");
    let fb = serde_json::to_string(&second).expect("the proposal serialises");
    assert_eq!(fa, fb, "the same part and rack produced two different proposals");
    // And asking twice in one session answers with the same proposal rather than a new one.
    let again = serde_json::to_string(&plan(&mut a)).expect("the proposal serialises");
    assert_eq!(fa, again);
}

#[test]
fn accepting_a_proposal_cuts_the_same_program_as_building_the_operations_by_hand() {
    // The proposal and a hand-built operation go through the same planner (`plan_proposed`), so the
    // program cannot differ. Two jobs, the same rack and material: one planned, one built by hand
    // with `cam.toolpath.add` and the same numbers the plan proposed.
    let mut planned = jobbed_plate();
    let p = plan(&mut planned);
    let accepted = run(&mut planned, "cam.plan.accept", json!({}));
    assert_eq!(accepted["accepted"].as_array().map(Vec::len), Some(p["ops"].as_array().map(Vec::len).unwrap_or(0)));
    let planned_path = scratch("planned").join("program.nc");
    // Posted over the plate's clamp holes, which this fixture's blank sits on: the new `cam.verify`
    // finding is the operator's to overrule here, and `force` records it in the program's header —
    // identically on both sides, since the toolpaths are identical. What this test measures is the
    // G-code, not the fixture's seating.
    run(&mut planned, "cam.gcode.export", json!({"path": planned_path.to_string_lossy(), "force": true}));
    let planned_nc = std::fs::read_to_string(&planned_path).expect("the planned program");
    let planned_job = run(&mut planned, "cam.job", json!({}))["job"].clone();

    let mut by_hand = jobbed_plate();
    for op in p["ops"].as_array().expect("ops") {
        let mut add = json!({"op": op["kind"], "tool": op["tool"], "depth": op["depth"]});
        // **The row states its own boundary, and it is handed back whole.** Until it did, a row
        // whose region is not one of the face's loops could not be built by hand at all: a through
        // opening's mouth is a ring the machined face does not carry, so the copy had nothing to
        // clip to and cleared the whole face at the row's depth — a 5.00 mm gouge over the part,
        // posted over 16 637 failures (`t_9cba40c0`). `region` is the same object `cam.job` prints,
        // including `column`, which `cam.toolpath.add` re-proves against the part rather than
        // believing; `loops` is the fallback for a row that names none (a whole-face row).
        if let Some(region) = op.get("region").filter(|r| !r.is_null()) {
            add["region"] = region.clone();
        } else if let Some(loops) = op["loops"].as_array().filter(|l| !l.is_empty()) {
            add["region"] = json!({ "loops": loops });
        }
        if let Some(d) = op["hole_diameter"].as_f64() {
            add["hole_diameter"] = json!(d);
        }
        // **The face the row is about.** A level pocket cuts *another* face of the part; the same
        // numbers on the job's own face clear it at the level's depth right through the part — the
        // 5.00 mm gouge this test found (`t_9cba40c0`). The row states it, so the copy runs on it.
        // NOTE: the through-column defect the card was filed for is *not* reachable on this fixture
        // (no `*-through` rows are proposed for `jobbed_plate`); the same class of omission — a
        // stated cut the row carried but the hand copy dropped — was what actually differed here,
        // and both spellings are now taken from the row itself.
        if let Some(face) = op["face"].as_u64() {
            add["face"] = json!(face);
        }
        if op["kind"] == "face" {
            // A face op takes its skim from the job's own allowance, as the plan does.
            add = json!({"op": "face", "tool": op["tool"]});
        }
        if op["kind"] == "contour" {
            // A finishing pass runs *inside* the pocket wall and takes the roughing allowance
            // off; the outline runs outside it, releases the part, and carries the holding tabs.
            if op["stage"] == "finish" {
                add["side"] = json!("inside");
            } else {
                add["side"] = json!("outside");
                add["tabs"] = json!({"count": 4, "width": 6.0, "height": 1.5, "start_deg": 0.0});
            }
        }
        // A finishing pass runs at the numbers its own row reports — the light engagement the plan
        // chose for that cutter — so a hand-built copy of the row is the same operation, and the
        // operator who reads `stepover` off the row gets the pass the plan measured.
        if op["stage"] == "finish" {
            add["stepover"] = json!(op["stepover"]);
        }
        // The roughing pass's allowance is part of the operation, not a note about it: the hand-built
        // op carries the same `stock_to_leave` the plan's row names, and the finishing pass carries
        // the 0 that takes it off.
        if let Some(leave) = op["stock_to_leave"].as_f64().filter(|l| *l > 0.0) {
            add["stock_to_leave"] = json!(leave);
        }
        run(&mut by_hand, "cam.toolpath.add", add);
    }
    let hand_path = scratch("by-hand").join("program.nc");
    run(&mut by_hand, "cam.gcode.export", json!({"path": hand_path.to_string_lossy(), "force": true}));
    let hand_nc = std::fs::read_to_string(&hand_path).expect("the hand-built program");
    let hand_job = run(&mut by_hand, "cam.job", json!({}))["job"].clone();

    // The ids themselves are the one thing allowed to differ, and they appear in the header's
    // findings as well as the op comments, so both are replaced by name rather than by shape.
    let ids = |job: &Value| -> Vec<String> {
        job["operations"].as_array().into_iter().flatten().filter_map(|o| o["id"].as_str()).map(str::to_string).collect()
    };
    let planned_ids = ids(&planned_job);
    let hand_ids = ids(&hand_job);
    assert_eq!(planned_ids.len(), hand_ids.len());
    assert!(planned_ids.iter().any(|i| i.starts_with("plan-")), "the plan's own ids: {planned_ids:?}");
    let a_clean = without_run_stamps(&without_ids(&planned_nc, &planned_ids));
    let b_clean = without_run_stamps(&without_ids(&hand_nc, &hand_ids));
    if a_clean != b_clean {
        let diffs: Vec<String> = a_clean
            .lines()
            .zip(b_clean.lines())
            .enumerate()
            .filter(|(_, (x, y))| x != y)
            .take(6)
            .map(|(i, (x, y))| format!("line {i}: planned `{x}` · hand `{y}`"))
            .collect();
        panic!("the accepted proposal and the hand-built operations cut different programs: {diffs:?}");
    }
    // The same bytes after the id comments, so the same checksum: that is the acceptance.
    assert_eq!(program_checksum(&a_clean), program_checksum(&b_clean));
    // The only difference the two programs are allowed is the operation's id, in a comment: with the
    // ids left in place the bodies differ, which is what makes the equality above a statement about
    // ids rather than about two files both reduced to nothing.
    assert_ne!(
        program_checksum(program_body(&planned_nc)),
        program_checksum(program_body(&hand_nc)),
        "the ids are the difference, and only the ids"
    );

    // And the job keeps the reason each operation was proposed for.
    let operations = planned_job["operations"].as_array().expect("the job's operations");
    assert_eq!(operations.len(), p["ops"].as_array().map(Vec::len).unwrap_or(0));
    let reasons: Vec<&str> = operations.iter().map(|o| o["reason"].as_str().unwrap_or_default()).collect();
    let proposed: Vec<&str> = p["ops"].as_array().expect("ops").iter().map(|o| o["reason"].as_str().unwrap_or("")).collect();
    assert_eq!(reasons, proposed, "each operation keeps the reason it was proposed for");
    assert!(reasons.iter().all(|r| !r.is_empty()));
}

#[test]
fn the_setup_sheet_lists_the_accepted_operations_in_run_order_with_their_reasons() {
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    run(&mut s, "cam.plan.accept", json!({}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let raw = sheet["text"].as_array().expect("the sheet's lines").iter().map(|l| l.as_str().unwrap_or("")).collect::<Vec<_>>().join("\n");
    // The page is fixed-width and wraps a long reason across lines with a continuation indent, so
    // the comparison collapses runs of whitespace on both sides: the words, in order, are the claim.
    let squeeze = |text: &str| text.split_whitespace().collect::<Vec<_>>().join(" ");
    let text = squeeze(&raw);
    let mut at = 0usize;
    for op in p["ops"].as_array().expect("ops") {
        let reason = squeeze(op["reason"].as_str().expect("a reason"));
        let found = text[at..].find(&reason).unwrap_or_else(|| panic!("the sheet does not print `{reason}` after {at}:\n{raw}"));
        at += found + reason.len();
        let id = op["id"].as_str().expect("an id");
        assert!(raw.contains(id), "the sheet lists {id} by name:\n{raw}");
    }
    let whys = raw.matches("why:").count();
    assert_eq!(whys, p["ops"].as_array().map(Vec::len).unwrap_or(0), "{whys} `why:` lines on the sheet:\n{raw}");
}

#[test]
fn a_pocket_re_tooled_onto_a_cutter_that_cannot_clear_it_is_refused_with_the_widest_that_can() {
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let pocket = ops(&p, "pocket")[0]["id"].as_str().expect("an id").to_string();
    // A drill is not a mill: the pocket refuses it by name, and the answer names the cutter that
    // does clear it rather than leaving the operator to guess.
    let why = error(&mut s, "cam.plan.set", json!({"id": pocket, "tool": 4}));
    assert!(why.contains("will not cut"), "{why}");
    assert!(why.contains("T4"), "the cutter asked for is named: {why}");
    assert!(why.contains("T3") || why.contains("T1"), "and the widest one that does fit: {why}");
    // A slot the rack does not hold is refused as a rack error, not silently used.
    let why = error(&mut s, "cam.plan.set", json!({"id": pocket, "tool": 9}));
    assert!(why.contains("not in this job's rack"), "{why}");
    // An id the plan does not propose is refused with the ids it does.
    let why = error(&mut s, "cam.plan.set", json!({"id": "pocket-99", "tool": 1}));
    assert!(why.contains("no operation of this plan"), "{why}");
}

#[test]
fn a_re_tooled_pocket_keeps_the_operators_cutter_and_the_rest_of_the_plan_is_unmoved() {
    let mut s = jobbed_plate();
    let before = plan(&mut s);
    let pocket = ops(&before, "pocket")[0]["id"].as_str().expect("an id").to_string();
    assert_eq!(ops(&before, "pocket")[0]["tool"], 3, "the plan's own choice: {before}");

    // "I don't like that tool": the 3.175 mm cutter instead of the 6 mm one.
    let after = run(&mut s, "cam.plan.set", json!({"id": pocket, "tool": 1}));
    let retooled = ops(&after, "pocket")[0];
    assert_eq!(retooled["tool"], 1, "{after}");
    assert_eq!(retooled["tool_source"], "operator", "{after}");
    // **The finishing pass is replanned with it**, because it was running on T1 — the cutter the
    // operator has just named for the rough — and a finishing pass never runs on the rougher. It
    // moves to the only other mill in the rack (T3, the Ø6 the rough had), and the row says that a
    // smaller or ball-nose cutter would finish the wall better than either.
    let finish = after["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["stage"] == "finish")
        .unwrap_or_else(|| panic!("the sequence survived the re-tool: {after}"));
    assert_eq!(finish["finishes"], json!(pocket), "{finish}");
    assert_ne!(finish["tool"], json!(1), "the finishing pass does not run on the rougher: {finish}");
    assert_eq!(finish["tool"], json!(3), "it takes the other mill in the rack: {finish}");
    let told = finish["advisory"].as_str().unwrap_or_default();
    assert!(told.contains("not a smaller one") && told.contains("library"), "and says what it wanted: {told}");
    // Everything that is not this pocket or the pass that finishes it is unmoved.
    let others: Vec<Value> = after["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .filter(|o| o["id"] != pocket.as_str() && o["id"] != finish["id"])
        .cloned()
        .collect();
    let was: Vec<Value> = before["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .filter(|o| o["id"] != pocket.as_str() && o["finishes"] != json!(pocket))
        .cloned()
        .collect();
    assert_eq!(others, was, "re-tooling the pocket moved nothing but the pass that finishes it");
    // The numbers follow the cutter: the estimate is the new cutter's own, and the pass count is the
    // depth-level count its own stepdown gives — the row's own depth over its stepdown — never the
    // helix's ramp steps, which is what used to make it differ between two cutters and made the
    // wider-mill advice price a six-level pocket at sixty (t_6b1c8c5a). Two cutters that step down
    // by the same amount cut the same number of levels, so this is checked against the arithmetic
    // rather than against the other cutter's number.
    let depth = retooled["depth"].as_f64().expect("the row's depth");
    let stepdown = retooled["stepdown"].as_f64().expect("the row's stepdown");
    assert!(stepdown > 1e-9, "the row states its stepdown: {retooled}");
    assert_eq!(
        retooled["passes"].as_u64(),
        Some((depth / stepdown).ceil() as u64),
        "the re-tooled pocket's pass count is its depth over its own stepdown: {retooled}"
    );
    assert_ne!(
        retooled["est_seconds"].as_f64(),
        ops(&before, "pocket")[0]["est_seconds"].as_f64(),
        "the re-tooled pocket kept the 6 mm cutter's estimate"
    );
    // And the price of the cutter that was dropped is on the row, so the next click is informed.
    let alternatives = retooled["alternatives"].as_array().expect("alternatives");
    assert!(alternatives.iter().any(|a| a["tool"] == 3 && a["fits"] == true), "the 6 mm alternative is offered with its cost: {retooled}");

    // The override sticks: accepting it and replanning the job re-derives around it.
    run(&mut s, "cam.plan.accept", json!({"ids": [pocket.clone()]}));
    let replanned = plan(&mut s);
    let kept = ops(&replanned, "pocket")[0];
    assert_eq!(kept["tool"], 1, "the replan put its own 6 mm cutter back: {replanned}");
    assert_eq!(kept["tool_source"], "operator", "{replanned}");
    assert_eq!(kept["state"], "present", "the pocket is in the job, so accepting it again would cut it twice: {replanned}");
}

#[test]
fn a_plan_that_has_to_create_the_job_refuses_without_a_material() {
    // Feeds, stepdowns and chiploads all follow from the material, and defaulting to aluminium
    // because the demo job used it is how pine gets cut at aluminium's numbers. A plan with no job
    // and no material is refused by field, and nothing is created: the next test proves the same
    // call goes through once the material is given.
    let mut s = holed_plate();
    let why = error(&mut s, "cam.plan", json!({"body": "Plate", "tools": rack()}));
    assert!(why.contains("material"), "{why}");
    assert!(why.contains("required"), "{why}");
    let job = run(&mut s, "cam.job", json!({}));
    assert!(job["job"].is_null(), "the refused plan left no job behind: {job}");
}

#[test]
fn a_plan_creates_the_job_it_needs_and_holds_no_operation() {
    let mut s = holed_plate();
    let p = run(&mut s, "cam.plan", json!({"body": "Plate", "tools": rack(), "material": "aluminum_6061"}));
    assert_eq!(p["created_job"], true, "{p}");
    assert_eq!(p["body"], "Plate");
    assert!(!p["ops"].as_array().expect("ops").is_empty(), "{p}");
    // The job exists now, and holds no operation: a plan proposes, it does not cut.
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(0), "the plan cut nothing: {job}");
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(4));
}

#[test]
fn a_part_with_nothing_the_rack_can_cut_is_refused_with_a_sentence() {
    // A footwell of a rack: one drill on a plate with a pocket and two holes. Nothing can be milled
    // and neither hole matches the bit, so the answer has to be a sentence that names the reason —
    // not an empty proposal, which an operator would read as "nothing to do".
    let mut s = holed_plate();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "drill-bits/3-175-12mm-drill"}], "material": "aluminum_6061"}),
    );
    let why = error(&mut s, "cam.plan", json!({"auto_load": false}));
    assert!(why.contains("no operation can be planned"), "{why}");
    assert!(why.contains("face"), "{why}");
    assert!(why.contains("can be cut") || why.contains("clears it"), "{why}");
}

#[test]
fn accepting_one_operation_leaves_the_others_on_the_table() {
    // The operator takes three and drops one: the ids are the unit of acceptance, and the program
    // runs what was taken in the plan's own order, not the order the ids were listed in.
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let ids = op_ids(&p);
    assert!(ids.len() >= 3, "{ids:?}");
    let take: Vec<String> = vec![ids[2].clone(), ids[0].clone()];
    let accepted = run(&mut s, "cam.plan.accept", json!({"ids": take}));
    assert_eq!(accepted["accepted"], json!(take), "the ids taken, as given");
    let remaining = accepted["remaining"].as_array().expect("remaining");
    assert_eq!(remaining.len(), ids.len() - 2, "{accepted}");
    assert!(remaining.iter().any(|r| r == &json!(ids[1])), "the one not taken is still on the table: {accepted}");
    let job = accepted["job"].clone();
    let kinds: Vec<&str> = job["operations"].as_array().expect("operations").iter().map(|o| o["op"].as_str().unwrap_or("")).collect();
    let want = [p["ops"][0]["kind"].as_str().unwrap_or(""), p["ops"][2]["kind"].as_str().unwrap_or("")];
    assert_eq!(kinds, want, "the program runs the plan's order, not the id order: {job}");
    // Taking the rest is one more call, and then there is nothing left to take.
    let rest: Vec<String> = remaining.iter().map(|r| r.as_str().unwrap_or_default().to_string()).collect();
    let more = run(&mut s, "cam.plan.accept", json!({"ids": rest}));
    assert_eq!(more["remaining"].as_array().map(Vec::len), Some(0), "{more}");
    let why = error(&mut s, "cam.plan.accept", json!({}));
    assert!(why.contains("nothing to accept"), "{why}");
}
/// A 200 x 200 x 10 plate with two round openings nobody has a bit for: Ø40, which a mounted 6 mm
/// mill can orbit in a few rings, and Ø100, which it cannot take in a sane number of turns.
fn wide_openings() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 200, "width": 200, "height": 10, "body_name": "Plate"}));
    for (name, dia, x, y) in [("Forty", 40.0, 60.0, 60.0), ("Hundred", 100.0, 100.0, 145.0)] {
        run(&mut s, "solid.cylinder", json!({"diameter": dia, "height": 20, "base": [x, y, -5.0], "body_name": name}));
        run(&mut s, "solid.combine", json!({"target": "Plate", "tools": [name], "operation": "cut"}));
    }
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"tools": rack(), "material": "aluminum_6061"}));
    s
}

#[test]
fn an_opening_a_cutter_can_orbit_is_planned_as_a_pocket_and_one_it_cannot_measure_is_priced() {
    // A round void with no bit of its size is not automatically a hole to report. A Ø40 opening on
    // a 6 mm cutter is a pocket with a few rings, so the plan measures it and says what it costs; a
    // Ø100 opening is 26 rings at each level — too much work to generate while a panel waits — so
    // it is **priced** from its geometry and proposed anyway. Neither is refused: the old planner
    // dropped the wide one with "load a bigger mill", which for an operator without a bigger mill
    // is a feature missing from the program.
    let mut s = wide_openings();
    let p = plan(&mut s);

    let pockets = ops(&p, "pocket");
    let pocket = pockets
        .iter()
        .find(|o| o["area"].as_f64().is_some_and(|a| (a - std::f64::consts::PI * 400.0).abs() < 20.0))
        .unwrap_or_else(|| panic!("the Ø40 opening is a pocket the plan must cut: {p}"));
    let area = pocket["area"].as_f64().unwrap_or(0.0);
    assert!((area - std::f64::consts::PI * 400.0).abs() < 20.0, "the Ø40 opening's own area: {area:.1}");
    // Through the *blank*, not just the plate: this fixture's part stands 0.5 mm off the stock's
    // underside, and a column the design leaves empty is cut to the table (10.5 mm), which is also
    // the depth `cam.verify` measures it against. 10.50 is the depth the row states; the number is
    // what the planner's projection summed, so it is compared to a tolerance rather than exactly —
    // the same tolerance every other depth assertion in this file uses.
    let cut = pocket["depth"].as_f64().expect("the opening's depth");
    assert!(
        (cut - 10.5).abs() < 1e-9,
        "cut through the blank to the table, not stopped at a floor: {cut} in {pocket}"
    );
    // The opening that replaced a hole says so, on the row.
    let told = pocket["advisory"].as_str().unwrap_or_default();
    assert!(told.contains("Ø40") || told.contains("pocket"), "the substitution is called out: {told}");

    let wide = pockets
        .iter()
        .find(|o| o["area"].as_f64().is_some_and(|a| (a - std::f64::consts::PI * 2500.0).abs() < 300.0))
        .unwrap_or_else(|| panic!("the Ø100 opening is not proposed at all: {p}"));
    assert_eq!(wide["estimated"], true, "the Ø100 row is priced, not generated: {wide}");
    let why = wide["advisory"].as_str().expect("the priced row says its cost");
    assert!(why.contains("budget") && why.contains("rings"), "and which budget it broke: {why}");
    assert_eq!(p["skipped"].as_array().map(Vec::len), Some(0), "neither opening is refused: {p}");
}

#[test]
fn a_proposal_made_after_an_accept_and_a_re_created_job_is_still_takeable() {
    // The proposal is a cache, and a cache is only the answer when it was made for *this* job. The
    // sequence that broke it: accept everything (which moves the job under the plan and refreshes
    // the plan's fingerprint), then re-create the job — which puts the job back exactly as it was
    // when the plan was first made, so a request key alone said "this is your answer" while the
    // plan described a job with two operations in it. `cam.plan.set` then refused a proposal it had
    // just been handed.
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let first = p["ops"][0]["id"].as_str().expect("an id").to_string();
    run(&mut s, "cam.plan.accept", json!({}));
    run(&mut s, "cam.job.create", json!({"tools": rack(), "material": "aluminum_6061"}));
    let again = plan(&mut s);
    assert_eq!(again["ops"].as_array().map(Vec::len), Some(p["ops"].as_array().map(Vec::len).unwrap_or(0)), "a fresh proposal for the fresh job: {again}");
    let out = run(&mut s, "cam.plan.set", json!({"id": first, "tool": 1}));
    let got = out["ops"].as_array().expect("ops").iter().find(|o| o["id"] == json!(first)).expect("the row");
    assert_eq!(got["tool"], 1, "{got}");

    // And the other half of the same invariant: after an accept, the rows not taken are still
    // takeable without re-planning, because the proposal's fingerprint follows the job it moved.
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let ids = op_ids(&p);
    let kept = run(&mut s, "cam.plan.accept", json!({"ids": [ids[0]]}));
    assert_eq!(kept["remaining"].as_array().map(Vec::len), Some(ids.len() - 1), "{kept}");
    let rest: Vec<String> = kept["remaining"].as_array().expect("remaining").iter().map(|r| r.as_str().unwrap_or_default().to_string()).collect();
    let more = run(&mut s, "cam.plan.accept", json!({"ids": rest}));
    assert_eq!(more["remaining"].as_array().map(Vec::len), Some(0), "{more}");
}

#[test]
fn a_re_tooled_row_reports_the_numbers_its_new_cutter_will_run() {
    // Austin's rule, in code: "changing the tool re-derives the numbers that follow from it". The row
    // is what the operator decides on, so it must carry the cutter's own stepover/stepdown and not
    // the job's defaults — a 3.175 mm cutter shown at a 6 mm cutter's stepover is a row that lies
    // about the program behind it.
    //
    // PVC, because that is a material whose presets state a stepover per cutter (0.8571 mm for the
    // Ø6, 0.4536 mm for the Ø3.175). Aluminium's presets leave it null and the job's own 2 mm
    // default applies to both cutters, which is what `cam.toolpath.add` does too — so aluminium
    // cannot tell a re-derived number from a carried-over one, and the test would be asserting a
    // claim the library does not make.
    let mut s = holed_plate();
    run(&mut s, "cam.job.create", json!({"tools": rack(), "material": "PVC"}));
    let p = plan(&mut s);
    let pockets = ops(&p, "pocket");
    assert!(!pockets.is_empty(), "the fixture has a pocket: {p}");
    let pocket = pockets[0];
    let id = pocket["id"].as_str().expect("an id").to_string();
    let before = pocket["stepover"].as_f64().expect("a stepover");
    let out = run(&mut s, "cam.plan.set", json!({"id": id, "tool": 1}));
    let got = out["ops"].as_array().expect("ops").iter().find(|o| o["id"] == json!(id)).expect("the row").clone();
    assert_eq!(got["tool"], 1, "{got}");
    let after = got["stepover"].as_f64().expect("a stepover");
    assert!(after < before, "a 3.175 mm cutter takes a narrower step than a 6 mm one: {before} → {after}");

    // The number on the row is the number the program runs: the same operation built by hand with
    // the same cutter resolves to exactly what the row claims.
    let mut mut_add = json!({"op": "pocket", "tool": 1, "depth": got["depth"]});
    if let Some(loops) = got["loops"].as_array().filter(|l| !l.is_empty()) {
        mut_add["region"] = json!({ "loops": loops });
    }
    run(&mut s, "cam.toolpath.add", mut_add);
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let built = job["operations"].as_array().expect("operations").last().expect("the op just added").clone();
    assert_eq!(built["cut"]["stepover"], got["stepover"], "the row's stepover, as the job resolves it: {built}");
    assert_eq!(built["cut"]["stepdown"], got["stepdown"], "the row's stepdown: {built}");
    assert_eq!(built["cut"]["feed"], got["feed"], "the row's feed: {built}");
}

// --- the real part ---------------------------------------------------------

/// The pinned E13g STEP, imported, and the body it brings in.
///
/// The STEP rather than the `.solidcraft` saved beside it, deliberately: that document is **setup
/// A**, and it holds the part the other way up — its own job is on face 0 and its face 26 points at
/// −Z, so `cam.job.create` refuses a job on face 26 there ("a 2.5D job machines the top of a part")
/// before the planner is ever asked. The card's face is the STEP's face 26, which faces +Z: 12 447.7
/// mm² of material chaining into 13 loops, with the Ø2.5 and Ø3.4 holes the drill card's cross-check
/// found. Importing it here also means the test plans the part the operator actually loads, at the
/// orientation the importer gives it, rather than a fixture saved to match an assumption.
fn e13g() -> (Session, String) {
    let mut s = Session::default();
    let dir = scratch("e13g-step");
    let step = dir.join("E13g_r18_CPVC_head_floor_slot.step");
    std::fs::write(&step, include_bytes!("cam/e13g-face26.step")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": step }));
    let insp = run(&mut s, "document.inspect", json!({}));
    let body = insp["bodies"][0]["name"].as_str().expect("the STEP imports a body").to_string();
    (s, body)
}

/// `Ø2.500 @ (44.81, 19.35)` → `(2.5, 44.81, 19.35)`, so a hole is compared as a hole.
fn hole_of(text: &str) -> Option<(f64, f64, f64)> {
    let rest = text.trim_start().strip_prefix('Ø')?;
    let (dia, rest) = rest.split_once(" @ (")?;
    let (x, y) = rest.trim_end_matches(')').split_once(", ")?;
    Some((dia.trim().parse().ok()?, x.trim().parse().ok()?, y.trim().parse().ok()?))
}

#[test]
fn the_plan_for_e13g_face_26_names_the_face_the_holes_and_the_hole_no_bit_fits() {
    let (mut s, body) = e13g();
    // The rack: the Ø2.5 bit the small holes want, a Ø3.175 bit that is 0.225 mm too small for the
    // Ø3.4, a Ø6 flat and a second Ø3.175 drill. Nothing in it is within the drill card's 0.05 mm of
    // Ø3.4 — the case the card exists for.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": rack(),
            "material": "Softwood",
            // The blank the finished setup declares: 160 x 160 x 26 with the part standing 0.9 mm
            // off the floor. Passed explicitly so the plan is worked out for the blank the operator
            // has, not for a box this test invented.
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
        }),
    );
    // The face the card points at, before anything is planned: 13 loops and 12 462 mm². If the
    // STEP's face order ever moves, this fails here rather than in the assertions below where it
    // would read as a planner bug.
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    assert_eq!(job["face"], 26, "the job is on face 26: {job}");
    assert_eq!(job["face_loops"], 13, "face 26 chains into 13 loops: {job}");
    let area = job["face_area"].as_f64().unwrap_or(0.0);
    assert!((area - 12_462.0).abs() < 50.0, "the face is the 12 462 mm² one the card names: {area}");

    // The plan the **mounted rack** can run: `auto_load: false`, because proposing a cutter the
    // pockets do not hold is a different proposal. This is the plan the card's rules describe — the
    // rack is what it may choose from, and what the rack cannot cut is named, not dropped.
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    eprintln!("E13G FACE 26 PLAN:\n{}", serde_json::to_string_pretty(&p).expect("the plan serialises"));
    assert_eq!(p["body"], body);
    assert_eq!(p["face"], 26);
    assert_eq!(p["auto_load"], false, "the plan stayed inside the rack it was given: {p}");

    // 1. The facing pass: the blank stands above the face, so the widest flat cutter takes it.
    let face = ops(&p, "face");
    assert_eq!(face.len(), 1, "one facing pass on E13g's face 26: {p}");
    assert_eq!(face[0]["tool"], 3, "the Ø6 flat cutter, the widest mounted: {p}");
    assert!(face[0]["depth"].as_f64().unwrap_or(0.0) > 0.0, "and it takes material off: {p}");

    // 2. Face 26 is one outline, four Ø2.5 holes and eight Ø3.4 holes: every loop is a hole or the
    //    part's own edge, so this face has no pocket to clear and none is proposed. (A closed loop
    //    that is not a hole *is* planned as a pocket on its own region — the plate tests above prove
    //    that, and the live sub-region demo is it cut.)
    //    This face carries none of its own; the *levels* of the part are pocketed on the faces they
    //    belong to, so they come out of this check by their own row text.
    let own_pockets: Vec<&Value> = ops(&p, "pocket")
        .into_iter()
        .filter(|o| !o["reason"].as_str().unwrap_or_default().contains("is a level of the part"))
        .collect();
    assert!(own_pockets.is_empty(), "this face carries no pocket of its own: {own_pockets:?}");
    let levels: Vec<&Value> = ops(&p, "pocket")
        .into_iter()
        .filter(|o| o["reason"].as_str().unwrap_or_default().contains("is a level of the part"))
        .collect();
    assert!(!levels.is_empty(), "and the faces the machining face cannot reach are pocketed on their own rows: {p}");

    let drills = ops(&p, "drill");
    assert!(!drills.is_empty(), "the Ø2.5 holes are drilled: {p}");
    let all_holes: Vec<(f64, f64, f64)> = drills
        .iter()
        .flat_map(|d| d["holes"].as_array().into_iter().flatten())
        .filter_map(|h| h.as_str().and_then(hole_of))
        .collect();
    // The card names this hole at (44.81, 19.35), in the work frame its origin was set in. A plan
    // reports the part's own frame, which is that less the origin — 3.31 mm in x and 0.70 mm in y,
    // the offset both of the card's holes share — so the hole is at (41.50, 18.65) here. Asserted to
    // 0.01 mm, because it is the same physical hole either way.
    let small = all_holes
        .iter()
        .find(|(d, x, y)| (*d - 2.5).abs() < 1e-6 && (x - 41.50).abs() < 0.01 && (y - 18.65).abs() < 0.01)
        .unwrap_or_else(|| {
            panic!(
                "no drill row names the Ø2.5 hole at (41.50, 18.65) in the part's frame — (44.81, 19.35) in the card's work frame: {all_holes:?}"
            )
        });
    let drill_tool = drills
        .iter()
        .find(|d| {
            d["holes"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|h| h.as_str().and_then(hole_of))
                .any(|t| t == *small)
        })
        .expect("the row that drills it");
    assert_eq!(drill_tool["tool"], 2, "the Ø2.5 bit: {drill_tool}");

    // 3. The Ø3.4 holes: no bit of their size is mounted, and T1 (Ø3.175) is too tight to helix in
    //    one — 0.11 mm of wall where a helix wants 0.64 — so they are bored by ramping or plunging.
    //    **Nine millimetres, not twenty-six.** The column down the middle of each hole is empty
    //    (it opens into a cavity), so the material they pass is the wall's own thickness: 9.2 mm
    //    below the face, well inside T1's 17 mm flute. They used to be refused at 26.00 mm "through
    //    the blank" and the operator told to buy a Ø2.35 mill; the wall reading is what ended that.
    let bores = ops(&p, "bore");
    let small: Vec<&&Value> = bores
        .iter()
        .filter(|b| {
            b["holes"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|h| h.as_str())
                .any(|h| h.starts_with("Ø3.4"))
        })
        .collect();
    assert_eq!(small.len(), 1, "the eight Ø3.4 openings are one bore row: {p}");
    let snug = small[0];
    assert_eq!(snug["tool"], 1, "and it runs on the Ø3.175 mill that fits inside them: {snug}");
    let snug_why = snug["reason"].as_str().unwrap_or_default();
    assert!(snug_why.contains("9.20 mm below the surface"), "the row quotes the depth from the face it opens on: {snug_why}");
    assert!(snug_why.contains("z = -0.50"), "and the surface it is measured from: {snug_why}");
    // **The Ø26.6 bore is the card's own case, and it is not a refusal either.** It opens on the
    // −8.80 shelf, so its depth is measured from that surface and not from the top of the blank —
    // 16.50 mm, inside T3's 22 mm flute — and the advisory names the 10.3 mm of radial room that
    // makes the un-fluted shank irrelevant in a cavity that wide.
    let wide = bores
        .iter()
        .find(|b| b["hole_diameter"].as_f64().is_some_and(|d| (d - 26.6).abs() < 1e-6))
        .unwrap_or_else(|| panic!("the Ø26.6 bore is planned: {p}"));
    assert_eq!(wide["tool"], 3, "on the Ø6 mill with the 22 mm flute: {wide}");
    let wide_why = wide["reason"].as_str().unwrap_or_default();
    assert!(wide_why.contains("16.50 mm below the surface at z = -8.80"), "measured from the shelf the plan cuts first: {wide_why}");
    let wide_advice = wide["advisory"].as_str().unwrap_or_default();
    assert!(wide_advice.contains("10.300 mm of clearance"), "and the clearance the wide cavity gives the shank: {wide_advice}");
    assert!(
        !wide_advice.contains("load one") && !wide_advice.contains("bit to the library"),
        "a hole a Ø6 mill fits must not advise buying a bit: {wide_advice}"
    );
    let skipped = p["skipped"].as_array().expect("skipped");
    // The features the rack genuinely cannot cut are the six narrow levels (2.0–2.5 mm wide
    // against a Ø3.175 smallest cutter) and nothing else: every hole on this face is planned.
    assert!(
        !skipped.iter().any(|x| x["feature"].as_str().unwrap_or_default().contains("Ø3.4")),
        "no Ø3.4 hole is refused any more: {skipped:?}"
    );
    assert!(
        !skipped.iter().any(|x| x["feature"].as_str().unwrap_or_default().contains("Ø26.6")),
        "no Ø26.6 bore is refused any more: {skipped:?}"
    );
    // The holes that WERE drilled must not also be listed as skipped: a feature is either cut or
    // named as un-cuttable, never both. Checked by **position**, not by diameter: this part has
    // Ø2.5 holes on two faces — the four on the machined face and the three in the level at −8.80,
    // which are drilled 5.70 mm below that level's surface, inside the Ø2.5 bit's 12 mm flute.
    for (dia, x, y) in &all_holes {
        let at = format!("({x:.2}, {y:.2})");
        assert!(
            !skipped.iter().any(|s| s["feature"].as_str().unwrap_or_default().contains(&at)),
            "a drilled Ø{dia} hole at {at} is not also under `skipped`: {skipped:?}"
        );
    }

    // 4. Every feature of the face is accounted for: four Ø2.5 drilled, eight Ø3.4 bored, and the
    //    part's outline. The outline is the operator's call, so it is either **proposed** as the
    //    release contour (with a skin and tabs, or with the part's own stepped floor and tabs, and
    //    priced either way) or **named** under `skipped` with the depth and the reason nothing
    //    mounted reaches it — never silently dropped. On this four-tool rack the widest mill is a
    //    Ø6 with a 22 mm flute and the sampled floor is 24.90 mm, so which branch is taken depends
    //    on whether the probe is asked at a depth that mill can reach (t_7d74471c); both branches
    //    are legitimate, so this asserts what each must say rather than picking one.
    assert_eq!(all_holes.len(), 7, "seven Ø2.5 holes drilled — four on the face and three in the −8.80 level: {all_holes:?}");
    let outline = ops(&p, "contour").into_iter().next();
    match outline {
        Some(row) => {
            let told = row["advisory"].as_str().unwrap_or_default();
            assert!(told.contains("tab"), "the release contour says how the part is held: {told}");
            // A skin under the sampled floor when no step caps the loop; the part's own floor when
            // one does (the cut stops on the part, so there is no skin thickness to choose).
            assert!(
                told.contains("skin") || told.contains("steps deeper"),
                "and what holds it — a skin or the part's own stepped floor: {told}"
            );
            assert!(row["depth"].as_f64().unwrap_or(0.0) > 0.0, "and how deep it goes: {row}");
        }
        None => {
            let named = skipped
                .iter()
                .find(|x| x["feature"].as_str().unwrap_or_default().contains("outline"))
                .unwrap_or_else(|| panic!("the part's outline is neither proposed nor named: {p}"));
            let why = named["why"].as_str().unwrap_or_default();
            assert!(why.contains("mm deep"), "the outline names the depth it has to reach: {why}");
            assert!(
                why.contains("flute") || why.contains("deeper") || why.contains("Ø"),
                "and why nothing mounted reaches it: {why}"
            );
        }
    }

    // 5. Every operation carries a sentence an operator can argue with.
    for op in p["ops"].as_array().expect("ops") {
        let reason = op["reason"].as_str().unwrap_or_default();
        assert!(reason.len() > 40, "the reason is a sentence: {reason}");
        assert!(reason.ends_with('.'), "and it ends like one: {reason}");
    }

    // 6. The same part and rack give the same proposal, so it can be pinned.
    let first = serde_json::to_string(&p).expect("the plan serialises");
    let again = serde_json_to_string(&run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false})));
    assert_eq!(first, again, "E13g's proposal is not deterministic");

    // 7. Taking it puts those very operations in the job, in the proposal's run order, each with the
    //    reason it was proposed for — which is what the setup sheet prints.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let ids: Vec<&str> = taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .filter_map(|o| o["id"].as_str())
        .collect();
    let proposed: Vec<&str> = p["ops"].as_array().expect("ops").iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ids, proposed, "every proposed operation joined the job, in run order: {taken}");
    for (i, op) in p["ops"].as_array().expect("ops").iter().enumerate() {
        assert_eq!(
            taken["job"]["operations"][i]["reason"].as_str(),
            op["reason"].as_str(),
            "the operation keeps the reason it was proposed for"
        );
    }
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "nothing is left on the table: {taken}");

    // 8. **The clamps, re-measured against the stock each row meets** — and the answer is 18,
    //    because every one of them belongs to `plan-1-face`: the skimming pass is the *first* row,
    //    so the stock it meets at the blank's edge is the blank's top with 0.50 mm to come off. No
    //    row ahead of it exists that could have lowered that surface, and a clamp's arm stands where
    //    it was bolted — at the blank's top, not on whatever a later cut leaves under it — so
    //    `cam.verify`'s reading (`z` below the top at the hole's own reach) is already the right
    //    one for this row and Austin's in-process model does not move it. What the model does move
    //    is the *depth* of every row below, which is the rest of this card. Recorded against the
    //    measurement: all 18 on `plan-1-face`, all at z = -0.50 mm, over the blank's -80.00 mm edge
    //    within reach of the plate's own holes Q6 and Q7.
    //
    //    The count was 12 when this was recorded on 2026-11-05 and it is 18 on the same program
    //    today, with no row of this plan involved: measured at `cam_verify`'s own numbers, the band
    //    a clamp hole answers over is Ø5.5/2 + the C1 nose's 3.00 mm reach + half a 0.15 cell =
    //    5.825 mm, and the six extra advisories are the facing pass's margin ramps that sit 5.0000
    //    to 5.0249 mm from Q6/Q7 — the boundary family, not a new clash. (The twelve the count was
    //    recorded with are all within 4.04 mm.) The C1 nose and its hold-down envelopes were
    //    re-measured after that date (t_bda7d5b3, the head's 84.8 × 130 mm block, the Ø16.6 collar),
    //    and `reach_to` is what turns that geometry into this band.
    let verify = run(&mut s, "cam.verify", json!({}));
    let clamps: Vec<&serde_json::Value> = verify["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "clamp")
        .collect();
    assert_eq!(clamps.len(), 18, "the clamp advisories on this program: {clamps:?}");
    for c in &clamps {
        assert_eq!(c["op"], "plan-1-face", "every clamp advisory is the facing pass's: {c}");
        let at = c["at"].as_array().expect("a position");
        assert!(
            (at[2].as_f64().unwrap_or(0.0) + 0.50).abs() < 1e-6,
            "the 0.50 mm skim below the blank's top, beside the blank: {c}"
        );
        assert!(
            c["why"].as_str().unwrap_or("").contains("Q6") || c["why"].as_str().unwrap_or("").contains("Q7"),
            "the two plate holes the facing pass' lead-in runs past: {c}"
        );
    }
}

#[test]
fn the_release_contour_is_offered_on_a_mill_whose_flute_stops_short_of_the_sampled_floor() {
    // t_7d74471c. The same job, on the same four-tool rack, whose Ø6 flat has a 22 mm flute. The
    // sampled floor is 24.90 mm — deeper than that mill reaches — so the step reader used to be
    // asked at 24.90, fail on reach ("depth -24.900000000000002 is deeper than tool T3's 22 mm
    // flute length"), answer "no cap", and the caller then measured the row at that same
    // unreachable depth. The outline was skipped as out of reach by a rack whose widest mill could
    // cut it at 4.15 mm — the depth the loop actually admits, and the depth the six-tool rehearsal
    // rack's 25 mm mill gets on the very same part. Asking the reader at a depth the cutter can
    // reach is what makes the row appear.
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": rack(),
            "material": "Softwood",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let contour = ops(&p, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("the release contour is proposed, not skipped, on a 22 mm mill: {p}"));
    let depth = contour["depth"].as_f64().expect("the row states its depth");
    assert!(
        (depth - 4.15).abs() < 0.02,
        "the contour is offered at the depth the loop admits (4.15), not at the sampled 24.90: {contour}"
    );
    assert_eq!(contour["tool"], 3, "on the Ø6 flat, the widest mill the rack holds: {contour}");
    // The row is offered *instead of* being named out of reach, never both.
    let skipped = p["skipped"].as_array().expect("skipped");
    assert!(
        !skipped.iter().any(|x| x["feature"].as_str().unwrap_or_default().contains("outline")),
        "the outline is proposed, so it is not also named un-cuttable: {skipped:?}"
    );

    // A proposal is only worth anything if its own acceptance path takes it: one `cam.plan.accept
    // {}` and the contour cuts where it was offered.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "nothing is left on the table: {taken}");
    let cut = taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour")
        .expect("the contour joined the job");
    let bottom = cut["min_z"].as_f64().unwrap_or_else(|| panic!("the operation states how deep it goes: {cut}"));
    assert!((bottom + depth).abs() < 1e-6, "and it cuts where it was proposed: {bottom} vs -{depth}: {cut}");
}

#[test]
fn the_outline_the_plan_proposes_is_one_accept_takes_at_that_very_depth() {
    // The E13g rehearsal's own defect (t_08070cd5): `cam.plan` proposed the release contour at
    // 24.90 mm — the deepest the underside goes, read off 96 samples of the loop — while
    // `cam.plan.accept` measured the same loop against the part's rastered surface and refused it
    // ("the depth this floor allows is 9.50 mm"), and 9.50 was refused in turn at 4.15. A proposal
    // its own acceptance path will not take is not a proposal: the row must carry the depth that
    // path computes, and the acceptance path must then take it unchanged.
    //
    // The rack is the one thing the four-tool test above cannot supply: a Ø6 mill whose flute
    // reaches the part's underside (25 mm), so the release contour is *proposed* rather than named
    // as out of reach. CPVC is the material the rehearsal cut.
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc"}],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let row = ops(&p, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("the release contour is proposed: {p}"));
    let depth = row["depth"].as_f64().expect("the row states its depth");
    // Face 26 stands at z = -0.50 mm and the floor the loop crosses stands at z = -4.15 mm, so the
    // deepest depth that is right on both sides of the step is 4.15 mm below the top of the stock —
    // the number the refusal names, not the 24.90 the sampling found.
    assert!(
        (depth - 4.15).abs() < 0.02,
        "the proposed depth is the one the floor allows (4.15 mm), not the deepest the underside \
         goes (24.90): {depth} in {row}"
    );
    let reason = row["reason"].as_str().unwrap_or_default();
    assert!(
        !reason.contains("the shallowest its underside goes"),
        "24.90 is the deepest the underside goes, and this row cuts at 4.15: {reason}"
    );
    let told = row["advisory"].as_str().unwrap_or_default();
    assert!(
        told.contains("step") && told.contains("4.15") && told.contains("tab"),
        "the row says why the cut stops there, and what still holds the part: {told}"
    );

    // The claim the card is about: the plan is one its own acceptance path takes, unchanged.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let made = taken["job"]["operations"].as_array().expect("operations");
    let cut = made
        .iter()
        .find(|o| o["op"] == "contour")
        .unwrap_or_else(|| panic!("the release contour joined the job: {taken}"));
    let bottom = cut["min_z"].as_f64().unwrap_or_else(|| panic!("the operation states how deep it goes: {cut}"));
    assert!(
        (bottom + depth).abs() < 1e-6,
        "the job's contour runs at the depth the row proposed ({depth} mm, z = -{depth}): {bottom} in {cut}"
    );
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "nothing is left on the table: {taken}");
}

#[test]
fn the_rehearsal_racks_whole_plan_is_one_accept_takes_at_its_own_depths() {
    // The card's acceptance sentence, on the rack the E13g rehearsal used (t_dba922cc): six tools, so
    // every row the plan proposes is weighed against the same part, and the release contour is
    // chosen by the widest mill the rack holds. Before the fix this plan was unacceptable in one
    // pass: `plan-7-contour` asked for 24.90 mm and `cam.plan.accept` refused it, naming 9.50, which
    // was refused in turn at 4.15. The whole plan must now be one `cam.plan.accept {}` takes.
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
                {"number": 3, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 4, "library": "o-flute-bits/spiral-o-metal-4-12mm"},
                {"number": 5, "library": "ball-endmills/2-flute-ball-nose-3-175-22"},
                {"number": 6, "kind": "drill", "diameter": 3.4, "shank": 3.175, "flute_length": 30.0,
                 "overall_length": 50.0, "rpm": 9000, "plunge": 120}
            ],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let rows = p["ops"].as_array().expect("ops");
    assert!(!rows.is_empty(), "the rack cuts something: {p}");
    // The release contour is the row the card is about: it is proposed, on the widest mill, at the
    // depth the floor under its loop allows — not at the deepest the underside reaches.
    let contour = rows
        .iter()
        .find(|o| o["kind"] == "contour")
        .unwrap_or_else(|| panic!("the release contour is proposed, not skipped: {p}"));
    let depth = contour["depth"].as_f64().expect("the row states its depth");
    assert!((depth - 4.15).abs() < 0.02, "the contour is proposed at the floor's own depth, not 24.90: {contour}");
    assert_eq!(contour["tool"], 1, "the Ø6 mill, the widest the rack holds: {contour}");

    // Every proposed row is one the acceptance path takes, at the depth it was proposed at: one
    // `cam.plan.accept {}`, no ids, no edits, nothing left on the table.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let ids: Vec<&str> = taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .filter_map(|o| o["id"].as_str())
        .collect();
    let proposed: Vec<&str> = rows.iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ids, proposed, "every proposed row joined the job, in run order: {taken}");
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "nothing is left on the table: {taken}");
    let cut = taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour")
        .expect("the contour joined the job");
    let bottom = cut["min_z"].as_f64().unwrap_or_else(|| panic!("the operation states how deep it goes: {cut}"));
    assert!((bottom + depth).abs() < 1e-6, "and it cuts where it was proposed: {bottom} vs -{depth}: {cut}");
}

/// `serde_json::to_string` for a value that must serialise, with the same message every other test
/// here uses when it does not.
fn serde_json_to_string(v: &Value) -> String {
    serde_json::to_string(v).expect("the plan serialises")
}

// --- the second setup: E13g's release cut on the flipped blank -----------------------------
//
// The release cut cannot be made on side A alone. E13g's outside contour admits one depth on face
// 26 (4.15 mm) and that depth is a rim cut: the part stays on 0.2 mm of skin and four tabs, and the
// planner says so — the row's advisory and `contour_depth_refusal` both name a second setup as the
// way to release it. This test is that advice made followable: the same part, the same rack, with a
// second setup declared, planned on face B through `cam.plan {setup: 1}`, accepted with the same
// `cam.plan.accept {}` as side A, and posted as its own file whose header says which half of the
// job it cuts and that the re-zero after the flip is the operator's.

#[test]
fn the_release_cut_is_planned_on_the_flipped_blank_as_setup_b_and_posts_as_its_own_program() {
    let (mut s, body) = e13g();
    // The rehearsal rack from t_dba922cc, CPVC: the six tools the rack actually holds. The Ø6 mill
    // is the one that reaches the part's underside (25 mm flute), so side A's release contour is
    // proposed rather than named as out of reach.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
                {"number": 3, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 4, "library": "o-flute-bits/spiral-o-metal-4-12mm"},
                {"number": 5, "library": "ball-endmills/2-flute-ball-nose-3-175-22"},
                {"number": 6, "kind": "drill", "diameter": 3.4, "shank": 3.175, "flute_length": 30.0,
                 "overall_length": 50.0, "rpm": 9000, "plunge": 120}
            ],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
            "placements": [{}, {"flip": true}],
        }),
    );
    let view = run(&mut s, "cam.job", json!({}))["job"].clone();
    let setups = view["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2, "the job is cut on both sides: {view}");
    assert_eq!(setups[0]["setup"], "a");
    assert_eq!(setups[1]["setup"], "b");
    assert_eq!(setups[1]["flip"], true, "the second setup is the turned-over blank: {view}");

    // Side A plans exactly as it does on a one-setup job: same rows, same depths, same ids.
    let a = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert_eq!(a["setup"], 0, "a plan with no `setup` is side A: {a}");
    let a_contour = ops(&a, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("side A still proposes the release contour: {a}"));
    let a_depth = a_contour["depth"].as_f64().expect("side A's contour states its depth");
    assert!((a_depth - 4.15).abs() < 0.02, "and at the depth the loop admits: {a_contour}");
    let a_rows: Vec<String> = a["ops"].as_array().expect("ops").iter().filter_map(|o| o["id"].as_str().map(str::to_string)).collect();
    let a_taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(a_taken["remaining"].as_array().is_some_and(Vec::is_empty), "side A's plan is one accept takes: {a_taken}");

    // Side B: the same part read off the blank turned over. The plan names the setup it is for, and
    // every row it proposes carries that setup with an id that side A does not already hold.
    let b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    assert_eq!(b["setup"], 1, "the plan names the setup it is for: {b}");
    let b_rows: Vec<Value> = b["ops"].as_array().expect("ops").clone();
    assert!(!b_rows.is_empty(), "the flipped face has work on it — otherwise there is no second program: {b}");
    for row in &b_rows {
        let id = row["id"].as_str().expect("a row has an id");
        assert!(id.starts_with("b-"), "a side-B row is named as one, so it cannot collide with side A's: {id} in {b}");
        assert!(!a_rows.iter().any(|a| a == id), "and takes no id side A already holds: {id}");
    }
    // The one row the card is about, when the flipped face has the part's outline on it: the release
    // cut of the second setup, planned on the blank as it lies after the flip.
    if let Some(row) = ops(&b, "contour").into_iter().next() {
        assert!((row["depth"].as_f64().unwrap_or(0.0)).is_finite(), "the release row states its depth: {row}");
    }

    // `cam.plan.accept` takes them exactly as it takes side A's: one call, nothing left on the table,
    // and every row in the job marked as side B's.
    let b_ids: Vec<&str> = b_rows.iter().filter_map(|o| o["id"].as_str()).collect();
    let b_taken = match s.execute("cam.plan.accept", &json!({})) {
        Ok(v) => v,
        Err(e) => panic!("side B's plan is one accept takes: {e}\nPLAN: {b}"),
    };
    assert!(b_taken["remaining"].as_array().is_some_and(Vec::is_empty), "side B's plan is one accept takes: {b_taken}");
    let job_ops = b_taken["job"]["operations"].as_array().expect("operations");
    for id in &b_ids {
        let op = job_ops
            .iter()
            .find(|o| o["id"] == json!(id))
            .unwrap_or_else(|| panic!("`{id}` joined the job: {b_taken}"));
        assert_eq!(op["setup"], "b", "and it belongs to the second program, not the first: {op}");
    }
    // Side A's rows are still side A's: accepting B's plan did not re-home them.
    for id in &a_rows {
        let op = job_ops
            .iter()
            .find(|o| o["id"] == json!(id))
            .unwrap_or_else(|| panic!("side A's `{id}` is still in the job: {b_taken}"));
        assert_eq!(op["setup"], "a", "side A's operation stays in side A's program: {op}");
    }

    // **Two programs, and each says which one it is.** Posting a two-sided job without naming the
    // side is refused rather than silently writing half of it.
    let dir = scratch("e13g-two-setups");
    let said = error(&mut s, "cam.gcode.export", json!({"path": dir.join("whole.cnc").to_string_lossy(), "force": true}));
    assert!(said.contains("this job is two programs"), "half a job is not posted as if it were the whole: {said}");
    let a_path = dir.join("e13g-setup-a.nc");
    let b_path = dir.join("e13g-setup-b.nc");
    let a_post = run(&mut s, "cam.gcode.export", json!({"path": a_path.to_string_lossy(), "setup": "a", "force": true}));
    let b_post = run(&mut s, "cam.gcode.export", json!({"path": b_path.to_string_lossy(), "setup": "b", "force": true}));
    assert!(a_post["lines"].as_u64().unwrap_or(0) > 0, "{a_post}");
    assert!(b_post["lines"].as_u64().unwrap_or(0) > 0, "{b_post}");
    let a_text = std::fs::read_to_string(&a_path).expect("side A's program");
    let b_text = std::fs::read_to_string(&b_path).expect("side B's program");
    assert_ne!(a_text, b_text, "the two setups are two programs");
    let a_header = a_text.lines().take(30).collect::<Vec<_>>().join("\n");
    let b_header = b_text.lines().take(30).collect::<Vec<_>>().join("\n");
    assert!(a_header.contains("setup A of 2"), "side A's file says which half it is: {a_header}");
    assert!(b_header.contains("setup B of 2"), "and so does side B's: {b_header}");
    // **The check on the second program is made against the part the flip leaves.** Before
    // `judgement` turned the part for a later setup, side B's moves were compared with the part as
    // side A left it and every legitimate cut read as a gouge — 201 862 findings on this part,
    // printed above side A's page on the sheet. The rapids the rehearsal rack trips are side A's
    // own finding as well (`t_dba922cc` posted over 60 of them); a gouge is not.
    assert!(
        !b_header.contains("GOUGE"),
        "side B's cuts are judged against the flipped part, not against the part as side A left it: {b_header}"
    );
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let sheet_text = sheet["text"]
        .as_array()
        .map(|lines| lines.iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n"))
        .unwrap_or_default();
    assert!(
        !sheet_text.contains("GOUGE"),
        "and the sheet does not print a gouge the flipped setup does not make: {}",
        &sheet_text[..sheet_text.len().min(1200)]
    );
    // The header names the re-zero as the operator's, and says which corner and which face it is
    // measured from. Its words are `CamJob::setup_zero_sentence`'s — one sentence written from the
    // same `setup_zero` the post shifts every coordinate with, so the file cannot describe a corner
    // it does not use. The pin here used to name the *setup sheet*'s older phrasing ("new front-left
    // corner", "new top face"), which the header stopped carrying when the two were unified
    // (9d37e04f2, "one zero corner for the sheet, the header and the program").
    assert!(
        b_header.contains("BY HAND")
            && b_header.contains("corner as it lies for this setup")
            && b_header.contains("Z0 = the blank's top face"),
        "side B's file says the re-zero is the operator's, and where to touch off: {b_header}"
    );
    // A's file is side A only: no operation that belongs to B is in it.
    for id in &b_ids {
        assert!(!a_text.contains(id), "`{id}` is in side B's program, not side A's");
    }
}

// --- the carried stock: setup B is cut out of setup A's block, not a second blank ----------
//
// A two-sided job is one block cut twice. Setup A faces it, opens the Ø26.6 bore, takes the pockets;
// the plate the operator turns over is that result, not a fresh blank. So B's depths are measured
// from the face the flip leaves on top, the material under it is what A left standing, and a feature
// A already opened through is not cut again — a second drill down an open hole is air, and the tool
// rubs its way down a wall A finished.

/// The two-setup E13g job every carried-stock test starts from: face 26 on side A, the blank turned
/// over for side B, and the rehearsal rack the other two-setup tests use.
fn two_setup_e13g() -> Session {
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
                {"number": 3, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 4, "library": "o-flute-bits/spiral-o-metal-4-12mm"},
                {"number": 5, "library": "ball-endmills/2-flute-ball-nose-3-175-22"},
                {"number": 6, "kind": "drill", "diameter": 3.4, "shank": 3.175, "flute_length": 30.0,
                 "overall_length": 50.0, "rpm": 9000, "plunge": 120}
            ],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
            "placements": [{}, {"flip": true}],
        }),
    );
    s
}

#[test]
fn setup_b_states_the_stock_it_starts_from_and_it_is_setup_a_s_cut_block_turned_over() {
    let mut s = two_setup_e13g();
    let a = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    // Setup A is measured from the job's own blank, and says so: a page that stays silent about the
    // block leaves the operator nothing to check the plate against.
    let a_from = a["stock_from"].as_str().expect("side A states its stock");
    assert!(a_from.contains("the job's blank"), "side A starts on the blank, in its own words: {a_from}");
    assert!(a_from.contains("160.00 × 160.00 × 26.00"), "and gives its size: {a_from}");
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "side A is one accept takes: {taken}");

    let b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    // **What B is cut out of.** Setup A's result, turned over — with its dimensions, because the
    // operator checks the sentence against the plate in his hand.
    let from = b["stock_from"].as_str().expect("side B states its stock");
    assert!(from.contains("setup a's cut stock"), "side B starts on setup A's cut stock: {from}");
    assert!(from.contains("160.00 × 160.00 × 26.00"), "and gives the block's dimensions: {from}");
    assert!(from.contains("turned over"), "and says it came through the flip: {from}");
    assert_eq!(
        b["stock_size"],
        json!([160.0, 160.0, 26.0]),
        "the stock size it reports is the block it was measured against: {b}"
    );

    // **The openings are this setup's work, planned at a depth measured from the turned surface.**
    // Setup A took the Ø26.6 bore to its floor and drilled the eight Ø3.4 openings; from the turned
    // side those are mouths under blank standing on the shelf the flip leaves.
    //
    // Before `level_region` learned to tell a mouth from an island, a level clearing could not reach
    // them — its region had each opening as a hole, so its path ran round the rim and never over the
    // mouth — and crediting one to a level's pocket was the sentence this card was filed over:
    // `'b-plan-4-pocket' reaches this spot on its way past` while the simulation showed 25.50 mm of
    // stock standing at the mouths. The pocket sweeps its own mouths now, so that sentence can be
    // true; what this assertion still refuses is a credit the row's cut does not back. Names the row,
    // reads the material the sentence measures over the mouth, and requires the row to cut at least
    // that much. The facing pass is exempt for the reason given below — its membrane is 0.03 mm
    // thinner than the number the skim quotes.
    let skip_text = b["skipped"].as_array().expect("skipped").iter().filter_map(|s| s["why"].as_str()).collect::<Vec<_>>().join("\n");
    // **Every opening the plan declines to cut a second time, checked against the row it credits.**
    // The eight Ø3.4 mouths are read one by one, not as a family of one: they are eight columns of
    // blank and a pocket that swept seven of them would still be a program that leaves a hole shut.
    // `swept_by` and `over_the_openings` come out of these very sentences, so the row named below as
    // the openings' work is the row the plan credited and the depth it claims is the depth quoted.
    let mut swept_by = String::new();
    let mut over_the_openings = 0.0f64;
    let mut swept_openings = 0usize;
    for line in skip_text.split('\n').filter(|l| l.contains("reaches this spot")) {
        let opening = if line.contains("Ø3.4") {
            "Ø3.4"
        } else if line.contains("Ø26.6") {
            "Ø26.6"
        } else {
            continue;
        };
        let reach = line.split(" — ").nth(1).unwrap_or(line);
        let row = reach.split('`').nth(1).unwrap_or_default().to_string();
        let credited = b["ops"]
            .as_array()
            .expect("ops")
            .iter()
            .find(|o| o["id"].as_str() == Some(row.as_str()))
            .unwrap_or_else(|| panic!("the row a skip credits is in this plan: {reach}"));
        if credited["kind"] != "pocket" {
            continue;
        }
        let cut = credited["depth"].as_f64().unwrap_or(0.0);
        // Two shapes of honest sentence: the pocket met material on the mouth and the sentence
        // quotes its thickness, or it met none ("nothing left to cut") because its own cut emptied
        // the mouth for the rows behind — the simulation check below is what proves that half. Where
        // a thickness is quoted, the row must cut at least that much.
        let measured = reach
            .split("was ")
            .nth(1)
            .and_then(|r| r.split(' ').next())
            .and_then(|n| n.parse::<f64>().ok());
        match measured {
            Some(measured) => assert!(
                cut + 1e-6 >= measured,
                "a pocket may be credited with an {opening} opening only if its cut reaches \
                 the material the sentence measures over it: `{row}` cuts {cut} mm of the \
                 {measured} mm it claims — {line}"
            ),
            None => assert!(
                reach.contains("nothing left to cut"),
                "a pocket credited with an {opening} mouth says how much stood there, or \
                 that its own cut emptied it — {line}"
            ),
        }
        if opening == "Ø3.4" {
            assert!(
                swept_by.is_empty() || swept_by == row,
                "the eight Ø3.4 mouths are one row's work, not several: `{swept_by}` and `{row}`"
            );
            swept_by = row;
            over_the_openings = over_the_openings.max(measured.unwrap_or(cut));
            swept_openings += 1;
        }
    }
    assert_eq!(
        swept_openings, 8,
        "all eight Ø3.4 openings are accounted for by a row this plan credits: {skip_text}"
    );
    // The one honest credit is a membrane the *facing pass* takes: when the material over the Ø26.6
    // mouth stands within the skim, the pass really does cross it, and the sentence may say so with
    // that membrane's thickness — not the 16.30 mm of shelf, which no face pass reaches. The other
    // honest sentence is the other side's: A took it through and there is nothing to cut.
    if let Some(line) = skip_text.split('\n').find(|l| l.contains("Ø26.6")) {
        assert!(
            line.contains("setup a already opened it through")
                || (line.contains("`b-plan-1-face`") && line.contains("0.70 mm"))
                || (line.contains("`b-plan-4-pocket`") && line.contains("0.70 mm")),
            "the Ø26.6 opening is either setup A's work, through, or the facing pass's membrane — \
             never a pocket's and never the shelf: {line}"
        );
    }
    assert!(
        ops(&b, "bore").is_empty(),
        "the Ø26.6 opening setup A bored is not bored a second time: {b}"
    );

    // **The eight Ø3.4 openings are opened by the level pocket that sweeps their mouths.**
    //
    // They are not holes in the block's top: they sit in face 45, the plateau 16.50 mm below the
    // turned face, and after the flip they are columns of blank standing *on* that plateau — 16.30 mm
    // of material over every one of them when this setup started, which each skip above quotes as
    // `left_at_start`. The plateau's pocket takes its mouths with the rest of the shelf now
    // (`level_region`), so those columns are gone by the time a hole row would run and no drill of
    // this setup has anything left to cut. The row that used to exist here — one `drill` of eight
    // holes, 25.50 mm from the turned face — existed *because of* the pillar: planned from the
    // subtracted region the pocket routed round each mouth, the blank stood on it, and the only row
    // that could break it down was a drill from the top. A drill now would be a full pass in air
    // followed by a re-entry on the mouth the pocket just swept.
    assert!(
        ops(&b, "drill").is_empty(),
        "the openings' plateau is swept by a pocket, so this setup drills nothing: {:?}",
        op_ids(&b)
    );
    let sweep = b["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"] == json!(swept_by))
        .unwrap_or_else(|| panic!("the pocket credited with the openings is a row of this plan: {b}"));
    assert_eq!(sweep["kind"], "pocket", "and it is a clearance row, not a hole row: {sweep}");
    let sweep_depth = sweep["depth"].as_f64().unwrap_or(0.0);
    assert!(
        sweep_depth + 1e-6 >= over_the_openings,
        "the row credited with the eight mouths cuts at least the {over_the_openings:.2} mm that stood \
         over them when the setup started: it cuts {sweep_depth:.2} mm — {sweep}"
    );
    assert!(
        sweep["reason"].as_str().unwrap_or_default().contains("is a level of the part"),
        "the row is the plateau's level pocket, so the sentence says which face it clears: {sweep}"
    );

    // **A feature B must cut is measured from the surface the flip leaves**, and the row quotes it:
    // every level B clears stands a stated depth below *the turned face*, and states the material
    // over it as what setup A left on the other side.
    let level = b["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["advisory"].as_str().is_some_and(|a| a.contains("the flip leaves on top")))
        .unwrap_or_else(|| panic!("a level is planned with the surface it starts from: {b}"));
    let level_note = level["advisory"].as_str().unwrap_or_default();
    assert!(
        level_note.contains("mm below the surface at z =") && level_note.contains("the flip leaves on top"),
        "the level names the surface it is measured from: {level_note}"
    );
    assert!(
        level_note.contains("what setup a left on the other side"),
        "and the material over it as setup A's remnant: {level_note}"
    );
    // The release cut is the row whose Z0 the operator re-touches by hand: it states the face its
    // depths are measured from, which is the one the flip leaves — not the block A cut.
    let contour = ops(&b, "contour").into_iter().next().unwrap_or_else(|| panic!("B still releases the part: {b}"));
    let contour_note = contour["advisory"].as_str().unwrap_or_default();
    assert!(
        contour_note.contains("measured from the face the flip leaves on top (z = 0.00 mm"),
        "the release cut says which face its depth is measured from: {contour_note}"
    );
    assert!(
        contour_note.contains("not from the block setup a cut"),
        "and that it is not measured from setup A's block: {contour_note}"
    );

    // The sheet says the same thing in the same words: the page that travels to the machine names
    // the block the depths were taken from.
    let sheet = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let text = sheet["text"].as_array().expect("text").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(text.contains("SIDE B"), "the sheet has side B's page");
    assert!(
        text.contains("Starts from") && text.contains("setup a's cut stock"),
        "and says which stock side B starts from: {}",
        &text[text.find("SIDE B").unwrap_or(0)..]
    );
    let page = sheet["sheet"]["second"]["stock"].as_str().expect("the sheet's own field carries the sentence");
    assert_eq!(page, from, "the sheet and the proposal describe one block, word for word");

    // **The simulation on B starts from A's result.** `cam.sim.reset {setup: 1}` builds its field on
    // the carried stock: material A took is already gone before the program's first move, which is
    // what a blank-start field cannot show (removed_pct would be 0 at t = 0). B's rows are accepted
    // first because a side with no program in the job is not something there is a field to draw.
    let taken_b = run(&mut s, "cam.plan.accept", json!({}));
    assert!(taken_b["remaining"].as_array().is_some_and(Vec::is_empty), "side B is one accept takes: {taken_b}");
    let sim = run(&mut s, "cam.sim.reset", json!({"setup": 1, "cell_mm": 0.5}));
    assert_eq!(sim["setup"], 1, "the field is side B's: {sim}");
    assert_eq!(sim["stock_from"], json!(from), "and says which block it starts on: {sim}");
    let start_removed = sim["removed_pct"].as_f64().expect("removed_pct");
    assert!(
        start_removed > 0.5,
        "B's field starts with setup A's cuts already in it ({start_removed:.3} % removed at t = 0), not on a fresh blank: {sim}"
    );

    // **The openings the plan claims are open in the simulation, not merely on the page.** This is
    // the reading the card was filed over: `cam.sim.check {setup: 1}` answered *incomplete* with 13
    // places, the largest 25.50 mm of stock standing at (9.00, −12.60), while the plan's skips said
    // a pocket cleared the same spots. A place whose `why` says the design has no material there is
    // a hole still closed under standing stock; a program that cuts the openings cannot leave one.
    let check = run(&mut s, "cam.sim.check", json!({"setup": 1, "cell_mm": 0.4, "limit": 200}));
    let closed: Vec<String> = check["places"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|p| p["why"].as_str().is_some_and(|w| w.contains("the design has no material here")))
        .map(|p| format!("{} ({:?})", p["why"].as_str().unwrap_or(""), p["at"]))
        .collect();
    assert!(
        closed.is_empty(),
        "setup B's simulation leaves no opening under standing stock ({} places in all): {closed:#?}",
        check["places_found"]
    );
    eprintln!(
        "setup B's check: verdict {:?}, {} places, {} of them a closed hole",
        check["verdict"],
        check["places_found"],
        closed.len()
    );
    // **The card's own defect: a skin.** Facing with the blind 0.50 mm allowance left a sheet of
    // stock lying on the part's own face — `cam.sim.check` reported it at `into_mm ≈ 0.40` over
    // ~900 mm², the fourth of the places it answered and the one that measured every later row
    // 0.40 mm high. A place whose material stands *less than the simulation's own cell* above the
    // part is that sheet; a place that stands a whole pocket deep is a sliver the program's passes
    // could not reach, which the checker names with the pass that missed it and the radius that
    // could not have made it. So the assertion is on thickness: no thin sheet anywhere on B.
    let skins: Vec<String> = check["places"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .filter(|p| p["into_mm"].as_f64().is_some_and(|d| d > 0.0 && d < 1.0))
        .map(|p| format!("{:?} — {}", p["at"], p["why"].as_str().unwrap_or("")))
        .collect();
    assert!(
        skins.is_empty(),
        "no skin of stock is left lying on the plate after B's facing pass: {skins:#?}"
    );

    // **And it is the same material, not merely some.** A field that starts at nine per cent because
    // the pockets were carried while the facing skim and the release cut were not is a block 0.5 mm
    // thicker than the plate with the parting groove filled in — every depth B then plans measured
    // from material the previous setup removed, which is the failure this card exists to stop, and
    // it looks healthy: `removed_pct` is non-zero and B plans a program. So what is compared is the
    // material itself: the two fields as multisets of depths. The flip reorders the cells; it cannot
    // change how much stands in them.
    let depths = |field: &Value| -> Vec<f64> {
        // **The material the cell has lost, whoever's program took it.** A blank's column holds
        // `depth .. stock` (its material reaches the floor); a carried block's column hangs
        // `depth .. end` and is open below, because the previous setup's cut is what its bottom
        // half is. Both are the same subtraction — `stock − (end − depth)` — which is 0 for an
        // untouched cell of either field and `d` for one setup A cut `d` deep. Comparing only the
        // `depth` channel compares a blank against a turned block and reads every carried column as
        // untouched (they all start at the turned face, 0), which is the mix-up this card is about.
        let stock = field["stock"][2].as_f64().unwrap_or(0.0);
        field["samples"]
            .as_array()
            .map(|a| {
                a.iter()
                    .filter_map(|s| {
                        let d = s["depth"].as_f64()?;
                        let e = s["end"].as_f64().unwrap_or(stock);
                        Some(stock - (e - d))
                    })
                    .collect()
            })
            .unwrap_or_default()
    };
    let b_field = run(&mut s, "cam.sim.field", json!({"stride": 8}));
    let b_depths = depths(&b_field);
    // Side A's own program, simulated to its end: the block the plate really is after side A.
    let a_blank = run(&mut s, "cam.sim.reset", json!({"setup": 0, "cell_mm": 0.5}));
    assert_eq!(a_blank["removed_pct"].as_f64(), Some(0.0), "side A's field is the blank it always was: {a_blank}");
    let a_run = run(&mut s, "cam.sim.run", json!({}));
    let a_depths = depths(&run(&mut s, "cam.sim.field", json!({"stride": 8})));
    assert_eq!(a_depths.len(), b_depths.len(), "one cell for one cell: the two fields are read on the same grid");
    let count_at = |v: &[f64], d: f64, tol: f64| v.iter().filter(|x| (**x - d).abs() <= tol).count();
    let sum = |v: &[f64]| v.iter().sum::<f64>();
    // The facing skim: the pass that takes the blank's top down to the part, over the whole plate.
    // B's field is the block *before* its own program runs, so it holds exactly A's cuts, turned
    // over: the same 0.50 mm of blank is gone over the plate on both sides. What the flip changes is
    // **which face the material hangs from** — A's cells read `depth 0.50`, B's carry `depth 0` with
    // `end 25.50` (see the `depths` closure above), and both are 0.50 here. The band rather than a
    // single number because a cell's coverage of the rim spreads it either side of 0.50 by a
    // fraction of a cell.
    let in_band = |v: &[f64], lo: f64, hi: f64| v.iter().filter(|x| (lo..=hi).contains(*x)).count();
    let (skim_a, skim_b) = (in_band(&a_depths, 0.426, 0.548), in_band(&b_depths, 0.444, 0.566));
    assert!(skim_a > 400, "side A's facing pass leaves a skim over most of the plate ({skim_a} cells): {a_run}");
    assert!(
        (skim_b as f64 - skim_a as f64).abs() <= 0.03 * skim_a as f64,
        "the skim is carried into B's block: {skim_b} cells at it, against {skim_a} in the block A leaves"
    );
    // The release cut: the parting groove round the part's outline, one cutter wide and full depth.
    let (cut_a, cut_b) = (count_at(&a_depths, 4.15, 0.05), count_at(&b_depths, 4.15, 0.05));
    assert!(cut_a > 10, "side A's release cut leaves a kerf ({cut_a} cells): {a_run}");
    assert!(
        (cut_b as f64 - cut_a as f64).abs() <= 0.15 * cut_a as f64,
        "the kerf is carried into B's block: {cut_b} cells at it, against {cut_a} in the block A leaves"
    );
    // And the whole block, not only the two cuts named above. Two per cent, not zero: the carried
    // model resolves the release cut's one-cutter band on the planner's 0.5 mm grid and the
    // simulation resolves it on its own, so their rims differ by a fraction of a cell — 1.3 % of
    // the block's removed volume here, and never in the direction of claiming material that stands.
    assert!(
        (sum(&b_depths) - sum(&a_depths)).abs() <= 0.02 * sum(&a_depths),
        "B's block holds the material A's program left: {:.1} mm of depth summed against {:.1}",
        sum(&b_depths),
        sum(&a_depths)
    );
    eprintln!(
        "carried stock: skim {skim_b}/{skim_a} cells, release kerf {cut_b}/{cut_a}, depth total {:.1}/{:.1} mm, removed {start_removed:.3} % at t=0 against {:.3} % at A's end",
        sum(&b_depths),
        sum(&a_depths),
        a_run["removed_pct"].as_f64().unwrap_or(0.0)
    );

    // **The negative: take that row away and the openings come back.** With the pocket that sweeps
    // the plateau dropped the eight mouths are under 16.30 mm of blank again, and the check has to
    // say so — a check that stays quiet with the row removed is not measuring the openings at all,
    // and the clean reading above would prove nothing. The removed row is the one the plan itself
    // credited (`swept_by`), not a row this test chose.
    let removed = swept_by.clone();
    run(&mut s, "cam.toolpath.remove", json!({"id": removed}));
    let without = run(&mut s, "cam.sim.check", json!({"setup": 1, "cell_mm": 0.4, "limit": 200}));
    let reopened: Vec<serde_json::Value> = without["places"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .into_iter()
        .filter(|p| p["why"].as_str().is_some_and(|w| w.contains("the design has no material here")))
        .collect();
    assert!(
        !reopened.is_empty(),
        "with `{removed}` removed the openings stand closed again, and the check names them: {without}"
    );
    eprintln!(
        "without `{removed}`: {} places, {} of them a closed hole, the largest {:.2} mm deep",
        without["places_found"],
        reopened.len(),
        reopened.iter().filter_map(|p| p["into_mm"].as_f64()).fold(0.0_f64, f64::max)
    );
}

/// **A pocket that names a loop on the turned blank cuts that loop — and nothing wider.**
///
/// The turned E13g face carries the Ø26.6 opening as its one inner loop, and a row that names that
/// loop must be planned from it. It was not: a pocket or adaptive row on a later setup was handed
/// the level's whole cleared region, so the rings ran out of the loop the row had named and
/// `cam.plan.accept` refused the very row the panel had just offered — on the E13g lid's side B,
/// `b-plan-47-pocket` "leaves the region it was given: cutter at (0.070, -18.417) mm, 1.730 mm from
/// the region's boundary" (t_c881eb69). A level clear names no region and still sweeps its level;
/// a feature row names a loop, and the region a row names is the region it cuts — which is the only
/// reading under which a proposal is also an acceptance.
#[test]
fn a_pocket_naming_a_loop_on_the_turned_blank_cuts_that_loop() {
    let mut s = two_setup_e13g();
    // Loop 2 of the turned face is the Ø26.6 opening's mouth: the outline is loop 1, and this face
    // has exactly those two (the eight Ø3.4 mouths belong to the level under it).
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "side-b-mouth", "setup": 1, "tool": 3, "region": {"loops": [2]}, "depth": 10.0}),
    );

    let job = run(&mut s, "cam.job", json!({}));
    let op = job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["id"] == "side-b-mouth")
        .unwrap_or_else(|| panic!("the row joined the job: {job}"));
    let region = &op["region"];
    assert_eq!(region["kind"], "loops", "the region is the loop it names: {op}");
    assert_eq!(region["loops"], json!([2]), "{op}");
    let area = region["area"].as_f64().expect("the region states its area");
    assert!(
        (400.0..700.0).contains(&area),
        "the row's region is the Ø26.6 mouth (556 mm²), not the level it sits in (over 6 000): {op}"
    );

    // The path is inside it: every move that cuts — a rapid lifts over the work and is not held to
    // anything — ends inside the loop's own box, which the pocket's rings are inset from by a cutter
    // radius. Before the fix the rings were the whole level's, so the first of them was metres of
    // path outside this box, and the refusal fired before the row could join the job at all.
    let bounds = region["bounds"].as_array().expect("the region states its box");
    let (x0, y0) = (bounds[0].as_f64().unwrap(), bounds[1].as_f64().unwrap());
    let (x1, y1) = (bounds[2].as_f64().unwrap(), bounds[3].as_f64().unwrap());
    let path = run(&mut s, "cam.path", json!({"setup": 1}));
    let mut cutting = 0usize;
    for mv in path["moves"].as_array().expect("moves") {
        if mv["op"] != "side-b-mouth" {
            continue;
        }
        let end = mv["end"].as_array().expect("a move end");
        let (x, y, z) = (
            end[0].as_f64().unwrap(),
            end[1].as_f64().unwrap(),
            end[2].as_f64().unwrap(),
        );
        if z >= -1e-6 {
            continue;
        }
        cutting += 1;
        assert!(
            x >= x0 - 1e-6 && x <= x1 + 1e-6 && y >= y0 - 1e-6 && y <= y1 + 1e-6,
            "move {mv} cuts at ({x}, {y}) mm, outside the mouth's own box ({x0}, {y0})..({x1}, {y1}): {op}"
        );
    }
    assert!(cutting > 0, "the row cuts something, and every move of it is in the mouth's box: {}", path["clock"]);
}

/// **Evidence, not a gate.** Writes the field each setup's simulation starts on — and the field it
/// ends on — to `/tmp/solidcraft-two-setup-<setup>.json`, so the carried stock can be drawn and
/// looked at. Run by hand when the stock model changes:
///
/// ```text
/// cargo test -p solidcraft-engine --test cam_plan -- --ignored two_setup_field_evidence
/// ```
///
/// It is ignored rather than run with the suite: it writes files, and a passing test suite is not
/// a place to put a picture's worth of numbers.
#[test]
#[ignore = "writes a field dump to /tmp; run by hand when the stock model changes"]
fn two_setup_field_evidence() {
    let mut s = two_setup_e13g();
    run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));
    run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));
    for setup in 0..2u64 {
        let reset = run(&mut s, "cam.sim.reset", json!({"setup": setup, "cell_mm": 0.5}));
        let start = run(&mut s, "cam.sim.field", json!({"stride": 1}));
        // The field at the end of this setup's program too: what the two sides leave together.
        let end = run(&mut s, "cam.sim.run", json!({}));
        let done = run(&mut s, "cam.sim.field", json!({"stride": 1}));
        let path = format!("/tmp/solidcraft-two-setup-{setup}.json");
        let body = json!({"setup": setup, "reset": reset, "start": start, "end": end, "done": done});
        std::fs::write(&path, serde_json_to_string(&body)).expect("the evidence is written");
        eprintln!("{path}: {}", reset["stock_from"].as_str().unwrap_or_default());
    }
}

#[test]
fn a_hole_setup_a_took_through_is_not_planned_again_on_the_flipped_plate() {
    // The plate's two holes are through: side A drills them from its face to the blank's underside,
    // so the block turned over for side B holds nothing there. B must say so and must not drill
    // them again — a second pass down an open hole is air, and the re-entry rubs the wall A
    // finished. The pocket is only 5 mm of 10 mm deep, so it *is* B's work: the negative and the
    // positive on one part.
    let mut s = holed_plate();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": rack(), "material": "aluminum_6061", "placements": [{}, {"flip": true}]}),
    );
    let a = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let a_drills = ops(&a, "drill");
    assert!(!a_drills.is_empty(), "side A drills the plate's holes: {a}");
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "side A is one accept takes: {taken}");

    let b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    let said = b["skipped"].as_array().expect("skipped").iter().filter_map(|s| s["why"].as_str()).collect::<Vec<_>>().join("\n");
    assert!(
        said.contains("setup a already opened it through"),
        "the plate's through holes are named as setup A's work, not drilled again: {b}"
    );
    assert!(
        !ops(&b, "drill").iter().any(|o| {
            o["holes"]
                .as_array()
                .is_some_and(|h| h.iter().any(|s| s.as_str().is_some_and(|s| s.contains("Ø2.5"))))
        }),
        "and the Ø2.5 through hole is not in B's program: {b}"
    );
    // The pocket was cut into side A's face: from B it is a recess on the *far* side, which is not
    // a feature this setup can reach and not a feature it should plan. What B must not do is cut it
    // again from the solid — a row with the pocket's footprint measured from the blank's top.
    assert!(
        ops(&b, "pocket").is_empty(),
        "the pocket cut into side A's face is not planned again from B's side as if the block were solid: {b}"
    );
}

/// **A feature setup A only started, finished from the turned face with a stated overlap.**
///
/// A Ø6 hole through a 10 mm part on a 10.9 mm blank: side A bores it through the part and stops
/// on the blank's own floor, leaving 0.70 mm of material over an open hole. That membrane is B's
/// work, and B's facing pass takes 0.50 of it, so only 0.20 mm of blank stands over the opening's
/// mouth — but the row that opens it comes out at the opening's floor, not at the membrane: the check
/// reads a hole against the part's own underside at its rim, and a cut that stops on the membrane
/// leaves the opening reading short of it. That is the depth the depth reader gives for the opening
/// (the blank's own floor, since the hole passes through the whole block), and the row says the
/// material it meets so the number can be checked. The negative half of the pair (A took it through
/// and B does not cut it at all) is
/// `a_hole_setup_a_took_through_is_not_planned_again_on_the_flipped_plate`.
#[test]
fn a_hole_setup_a_only_started_is_finished_from_the_turned_face_with_the_overlap() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 10, "body_name": "Plate"}));
    // The cutter reaches past both faces: a cut that ends exactly on one leaves a coplanar face
    // behind, and an opening that does not pierce is invisible from the far side.
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 6.0, "height": 12.0, "base": [20.0, 20.0, -1.0], "body_name": "Hole"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Hole"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
            ],
            "material": "aluminum_6061",
            // 0.90 mm of blank under the part, the way the E13g job is set up: side A faces the
            // top, side B's face is 0.90 mm under the part's underside.
            "stock": [45.175_f64, 45.175, 10.9],
            "part_offset": [0.0, 0.0, 0.9],
            "placements": [{}, {"flip": true}],
        }),
    );
    let a = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let a_rows = a["ops"].as_array().expect("ops").clone();
    assert!(
        a_rows.iter().any(|o| o["kind"] == "bore" || o["kind"] == "pocket"),
        "side A opens the Ø6 hole: {a}"
    );
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "side A is one accept takes: {taken}");

    let b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));

    // **B faces the block 0.90 mm down, and that takes the membrane.** A cut 10.20 of the 10.90
    // blank, so 0.70 mm of blank stands over the mouth when the block is turned over — less than the
    // 0.90 the face pass takes, so the facing pass reaches the spot on its way past and the opening
    // is genuinely open when it is done. Measured, not argued: the skip says 0.70 at the start and
    // 0.00 now, and `cam.sim.check {setup: 1}` below puts no place over the hole's column at all.
    //
    // This is the case that had to be told apart from a *standing* remnant. Under the old field —
    // one height per cell, the carried stock hung at the far face — the check kept a plug that the
    // plan had already credited the face pass with removing, and the pair could not agree on any
    // skim: 0.50 left a 0.40 mm skin over the whole part, 0.90 claimed a hole the field still
    // showed closed. With the band field (`Field::end`) and the skim read off this setup's own
    // part offset, the two readings are one stock, and the answer here is the honest one: the hole
    // is open. What still has to be drilled is a membrane *deeper* than the skim — `setup_b_states…`
    // proves that on the E13g job, where 8 openings are cut 25.50 mm down.
    let face = b["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "face")
        .unwrap_or_else(|| panic!("side B faces the turned block: {b}"));
    assert!(
        (face["depth"].as_f64().unwrap_or(0.0) - 0.90).abs() < 1e-6,
        "the facing pass takes the 0.90 mm the flip leaves over the part, not a 0.50 mm allowance: {face}"
    );
    let skipped = b["skipped"].as_array().expect("skipped");
    let opening = skipped
        .iter()
        .find(|x| x["feature"].as_str().unwrap_or_default().contains("Ø6 opening"))
        .unwrap_or_else(|| panic!("the Ø6 opening is accounted for, by a row or by a skip: {b}"));
    let why = opening["why"].as_str().unwrap_or_default();
    assert!(
        why.contains("was 0.70 mm when this setup started") && why.contains("is 0.00 mm now"),
        "and quotes the membrane setup A left, so the claim can be checked: {why}"
    );
    assert!(
        why.contains("b-plan-1-face") && why.contains("reaches this spot"),
        "and names the row of *this* setup that takes it, not side A's row of the same number: {why}"
    );

    // **And the simulation shows it open — the negative proved on the plate it was measured on.**
    // Both programs are cut into a carried field, and the hole's own column is checked: no place may
    // hold material where the design has none. The plate is 40 × 40 in a 45.175 blank, centred, so
    // the hole at (20.00, 20.00) of the plate is the frame's own origin in the stock frame the
    // places are reported in.
    let taken_b = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken_b["remaining"].as_array().is_some_and(Vec::is_empty),
        "side B is one accept takes: {taken_b}"
    );
    let check = run(&mut s, "cam.sim.check", json!({"setup": 1, "cell_mm": 0.4, "limit": 200}));
    let places = check["places"].as_array().cloned().unwrap_or_default();
    // The plate is 40 × 40 in a 45.175 blank, centred, so the hole at (20.00, 20.00) of the plate is
    // the frame's own origin in the stock frame the places are reported in. What must not stand there
    // is material where the design has none — a plug in the opening. (The 0.40 mm skin of blank this
    // plate also carried is gone: B faces the offset the flip really leaves, and the assertion below
    // covers the whole plate, not only the hole's mouth.)
    let covers_origin = |p: &Value| {
        let b = p["bounds"].as_array().cloned().unwrap_or_default();
        let f = |i: usize| b.get(i).and_then(Value::as_f64).unwrap_or(0.0);
        f(0) - 0.2 <= 0.0 && 0.0 <= f(2) + 0.2 && f(1) - 0.2 <= 0.0 && 0.0 <= f(3) + 0.2
    };
    let over_hole: Vec<Value> = places
        .iter()
        .filter(|p| covers_origin(p) && p["why"].as_str().is_some_and(|w| w.contains("the design has no material here")))
        .cloned()
        .collect();
    assert!(
        over_hole.is_empty(),
        "the hole setup A only started is open in B's simulation — no place holds material at its \
         mouth ({} places in all): {over_hole:#?}",
        check["places_found"]
    );
    // And no sheet of the blank is left lying on the plate anywhere: the facing pass is the offset
    // the flip leaves, so the material over the part's own surface is the part's, not 0.40 of stock.
    let skins: Vec<String> = places
        .iter()
        .filter(|p| p["into_mm"].as_f64().is_some_and(|d| d > 0.0 && d < 1.0))
        .map(|p| format!("{:?} — {}", p["at"], p["why"].as_str().unwrap_or("")))
        .collect();
    assert!(
        skins.is_empty(),
        "no skin of stock lies on the plate after B's facing pass: {skins:#?}"
    );
    eprintln!(
        "the plate setup A only started: B's check is {}, {} places, none of them over the hole",
        check["verdict"],
        check["places_found"]
    );
}

#[test]
fn a_placement_that_does_not_flip_is_one_setup_and_setup_b_is_refused_not_planned_on_the_blank() {
    // `{flip: false}` is not a second side at all: `CamSetup::setup_count` counts a side B only
    // when a placement after the first flips, so this job is side A only. The planner says *that* —
    // it does not quietly plan the same face twice, and it does not fall back to the blank.
    //
    // The guard behind it (`carry_stock` refusing a placement that does not flip) is kept for a
    // document that names two sides without one, but `setup_count` never reports such a job, so the
    // refusal an operator actually meets is this one. What the card requires — B never silently
    // planned against the blank — is what both refusals are for; the pin-pair test below is the
    // other one, and it is reachable from the API.
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc"}],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
            "placements": [{}, {"flip": false}],
        }),
    );
    let said = error(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    assert!(
        said.contains("there is no setup 1 to plan") && said.contains("side A only"),
        "a placement that does not flip is not a second side, and the planner says so rather than planning the blank: {said}"
    );
    // The simulation refuses too: a field drawn on a block the plan could not name is a picture of
    // a plate that does not exist.
    let sim = error(&mut s, "cam.sim.reset", json!({"setup": 1}));
    assert!(
        sim.contains("does not exist") || sim.contains("no setup 1") || sim.contains("no toolpath"),
        "the simulation is refused for the same reason: {sim}"
    );
}

#[test]
fn a_pin_pair_the_plate_does_not_have_refuses_setup_b_by_name() {
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc"}],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
            "placements": [{}, {"flip": true, "pins": ["not-a-hole", "also-not-a-hole"]}],
        }),
    );
    let said = error(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    assert!(said.contains("not-a-hole"), "the refusal names the pins it was given: {said}");
    assert!(said.contains("the flip cannot be resolved"), "and says the flip cannot be resolved: {said}");
    assert!(
        said.contains("not planned against the blank either"),
        "and refuses the fallback explicitly: {said}"
    );
}

// --- the rack the plan proposes, not just the rack it finds ----------------
//
// These are the `needs_loading` half of the card: the planner names the cutters the part wants,
// the operator loads them, and accepting the plan mounts them in the job's rack so the program
// and the machine agree. Everything below is on the command surface, like the rest of the file.
//
// **The rule they all obey** (Austin, 2026-11-04): the planner plans with the rack that is
// mounted. A missing ideal cutter is advice, never a refusal — "load a bigger mill" is not a plan,
// and a feature a mounted cutter *can* reach is cut with it, with the price stated, before any
// loading is proposed at all.

fn warnings_of(plan: &Value) -> String {
    plan["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()).collect::<Vec<_>>().join("\n")
}

/// An 80 x 80 x 10 lid with a Ø26.6 opening through it, and one Ø3.175 mm cutter mounted: the
/// E13g lid's case in miniature. The opening is 8.38× the mounted mill — 1.2 mm past the old
/// "eight times the widest cutter" cap that used to drop it.
fn lid_with_26_6_opening() -> Session {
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
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "aluminum_6061"}),
    );
    s
}

/// One proposed pocket that clears the Ø26.6 opening (area ≈ π·13.3²), if the plan has one.
fn opening_pocket<'a>(plan: &'a Value) -> Option<&'a Value> {
    let want = std::f64::consts::PI * 13.3 * 13.3;
    plan["ops"]
        .as_array()?
        .iter()
        .find(|o| o["kind"] == "pocket" && o["area"].as_f64().is_some_and(|a| (a - want).abs() < 40.0))
}

#[test]
fn an_opening_8_38_times_the_widest_mounted_mill_is_planned_with_it_and_priced() {
    // Austin's reporter: "it roughs part of it out but doesn't finish everything it should". The
    // Ø26.6 opening is 8.38 × the Ø3.175 mill; the old planner dropped anything past 8 ×, missing
    // this feature by 1.2 mm. It is seven clearing rings — a routine pocket — so it is planned,
    // with the mounted cutter, and the operator is told what it costs.
    // The mounted rack's answer, exactly: `auto_load: false`, because this row is about the cutter
    // that is on the bench and the price it costs (the wider mill is t_4a830e1b's `needs_loading`).
    let mut s = lid_with_26_6_opening();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let opening = opening_pocket(&p).unwrap_or_else(|| panic!("the Ø26.6 opening is not in the proposal: {p}"));
    assert_eq!(opening["tool"], 1, "it runs on the cutter that is mounted: {opening}");
    assert_eq!(opening["tool_from"], "rack", "and not on a cutter the plan asks for: {opening}");
    assert!(opening["loops"].as_array().is_some_and(|l| l == &vec![json!(2)]), "it names its loop: {opening}");

    // The price, in the operator's units: rings, path and time. An advisory, beside the row.
    let advice = opening["advisory"].as_str().unwrap_or_else(|| panic!("the row states its cost: {opening}"));
    assert!(advice.contains("rings"), "{advice}");
    assert!(advice.contains("m of path"), "{advice}");
    assert!(advice.contains("Ø26.6") || advice.contains("pocket"), "{advice}");
    // And the wider cutter is advice, not a demand: the row still runs T1.
    assert!(advice.contains("cam.tools.set"), "the wider mill is named as a suggestion: {advice}");

    // Nothing about this opening is a refusal.
    let skipped = p["skipped"].as_array().expect("skipped");
    assert!(
        !skipped.iter().any(|x| x["feature"].as_str().unwrap_or_default().contains("Ø26.6")),
        "a feature that is planned must not also be under `skipped`: {skipped:?}"
    );

    // The plan says what it covered, in one line.
    let summary = p["summary"].as_str().expect("a summary");
    assert!(summary.contains("of") && summary.contains("features planned"), "{summary}");
}

#[test]
fn accepting_the_opening_builds_the_path_the_plan_priced() {
    // The row a panel draws and the operation the machine runs are the same operation: accept it
    // and the job holds a pocket on that loop, with the cutter the row named.
    let mut s = lid_with_26_6_opening();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let id = opening_pocket(&p)
        .unwrap_or_else(|| panic!("the Ø26.6 opening is not in the proposal: {p}"))["id"]
        .as_str()
        .expect("an id")
        .to_string();
    let accepted = run(&mut s, "cam.plan.accept", json!({"ids": [id.clone()]}));
    let ops = accepted["job"]["operations"].as_array().expect("the job's operations");
    let made = ops.iter().find(|o| o["id"] == json!(id)).unwrap_or_else(|| panic!("{id} joined the job: {accepted}"));
    assert_eq!(made["op"], "pocket", "{made}");
    assert_eq!(made["tool"], "T1", "{made}");
    assert!(made["segments"].as_u64().unwrap_or(0) > 100, "the path was generated on accept: {made}");
}

#[test]
fn a_nineteen_ring_opening_is_priced_and_named_not_dropped() {
    // The genuine pathological case the old cap was written for: a Ø114 opening on a Ø6 cutter.
    // At the cutter's own 2 mm stepover it is 29 rings at each of 10 levels and 51 m of path —
    // planning that path takes ~37 s of CPU, which a panel cannot spend. The row is still
    // proposed, priced from its geometry, with the coarsest stepover that brings the rings
    // closest to the budget; the path is made when the operator accepts it.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 200, "width": 200, "height": 10, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 114.0, "height": 20, "base": [100.0, 100.0, -5.0], "body_name": "Bore"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"}], "material": "aluminum_6061"}),
    );

    let start = std::time::Instant::now();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let took = start.elapsed();
    eprintln!("cam.plan on the Ø114 opening took {took:?}");
    // Planning stays interactive: the pathological feature never has its path generated inside
    // `cam.plan`, so the whole proposal is arithmetic. Measured, not assumed.
    assert!(took.as_secs_f64() < 5.0, "cam.plan on the Ø114 opening took {took:?}: {p}");

    let opening = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["area"].as_f64().is_some_and(|a| (a - std::f64::consts::PI * 57.0 * 57.0).abs() < 200.0))
        .unwrap_or_else(|| panic!("the Ø114 opening is not proposed at all: {p}"));
    assert_eq!(opening["estimated"], true, "the row is priced, not measured: {opening}");
    assert_eq!(opening["tool"], 1, "and it names the mounted cutter: {opening}");
    let advice = opening["advisory"].as_str().expect("a priced row says its cost");
    assert!(advice.contains("rings"), "the rings are named: {advice}");
    assert!(advice.contains("m of path"), "and the path: {advice}");
    assert!(advice.contains("budget"), "and which budget it broke: {advice}");
    let stepover = opening["stepover"].as_f64().expect("a stepover");
    assert!(stepover > 2.0, "the plan coarsens the stepover to bring the rings down (was 2.0): {stepover}");
    assert!(stepover <= 4.8 + 1e-9, "but never past 80 % of the Ø6 cutter: {stepover}");

    // The row still is a row: accepting it is the operator's call, and that is when the path is
    // generated. Nothing about it is under `skipped`.
    assert!(
        !p["skipped"].as_array().expect("skipped").iter().any(|x| x["feature"].as_str().unwrap_or_default().contains("Ø114")),
        "the pathological opening is proposed, not refused: {p}"
    );
}

#[test]
fn auto_load_off_is_the_mounted_rack_planner_byte_for_byte() {
    let mut s = lid_with_26_6_opening();
    let off = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert_eq!(off["auto_load"], false, "{off}");
    assert_eq!(off["needs_loading"].as_array().map(Vec::len), Some(0), "nothing is proposed with auto-load off: {off}");
    for op in off["ops"].as_array().expect("ops") {
        assert_eq!(op["tool_from"], "rack", "every operation runs on a mounted pocket: {op}");
        assert_eq!(op["tool"], 1, "and the only pocket is T1: {op}");
    }
    // Asking again asks the same question: the mounted-rack proposal is deterministic.
    let again = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert_eq!(
        serde_json::to_string(&off).expect("off serialises"),
        serde_json::to_string(&again).expect("again serialises")
    );
}

#[test]
fn the_e13g_lid_is_planned_in_full_the_facing_the_opening_and_the_outline() {
    // Austin's own document, opened from the pinned fixture: face 0, a 160 × 160 × 26 blank with
    // the part standing 0.9 mm off its floor, and the two Ø3.175 cutters his rack holds. The plan
    // used to be one facing pass and two refusals; it is now every level the part has and the
    // two things the rack cannot make, named rather than dropped.
    //
    // `cam/e13g-sequence.solidcraft` is the same file `e13g-setupA.solidcraft` was when this test was
    // written (byte-identical, `cmp` clean), kept under its own name because other cards rewrite
    // setup-A in place: a fixture under a name four cards share is not a pin.
    let mut s = Session::default();
    let dir = scratch("e13g-full");
    let design = dir.join("e13g-sequence.solidcraft");
    std::fs::write(&design, include_bytes!("cam/e13g-sequence.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    assert_eq!(job["face"], 0, "the fixture carries the job Austin had open: {job}");
    assert_eq!(job["face_loops"], 2, "two loops: the outline and the opening: {job}");
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(2), "{job}");

    // The plan the **mounted rack** can run — `auto_load: false`, because proposing a cutter the
    // pockets do not hold is the other half of the planner (`needs_loading`) and the whole point
    // of this card is that the rack on the bench finishes the part. This is the operator's own
    // instruction: plan it with what is mounted and state the price.
    let start = std::time::Instant::now();
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let took = start.elapsed();
    eprintln!("cam.plan on the E13g lid took {took:?}");
    // **A blow-up guard, not a benchmark.** This assertion was written when the lid's plan was
    // costing minutes rather than seconds, and it is the only thing that would catch a return to
    // that. It cannot be a tight number: the plan is a single-threaded walk over the part and it is
    // measured on a machine that also builds other cards — the same binary here has been observed
    // at 24.78 s and at 32.16 s for this very call within ten minutes, the difference being the
    // load, not the plan. 60 s still catches the regression it exists for (a combinatorial step in
    // the level/hole walk turning 25 s into minutes) without failing on a busy box.
    assert!(took.as_secs_f64() < 60.0, "the plan for his document took {took:?}: {p}");

    let ops_arr = p["ops"].as_array().expect("ops");
    let kinds: Vec<&str> = ops_arr.iter().map(|o| o["kind"].as_str().unwrap_or("")).collect();
    // Facing, the three levels, the eight Ø3.4 holes (bore), the nine through columns (the Ø26.6
    // opening + the eight Ø3.4 holes to the part's undersides), and the outline contour.
    assert_eq!(ops_arr.len(), 15, "15 rows: facing + 3 levels + 1 bore + 9 through columns + contour: {p}");
    assert_eq!(kinds.first(), Some(&"face"), "facing first: {kinds:?}");
    assert_eq!(kinds.last(), Some(&"contour"), "outline last: {kinds:?}");
    assert_eq!(kinds.iter().filter(|&&k| k == "bore").count(), 1, "one bore row: {kinds:?}");
    let through_rows: Vec<&serde_json::Value> =
        ops_arr.iter().filter(|o| o["id"].as_str().unwrap_or("").ends_with("-through")).collect();
    assert_eq!(through_rows.len(), 9, "nine through-column rows (Ø26.6 opening + 8× Ø3.4): {p}");

    // 1. The facing pass, on the widest mounted cutter.
    let face = &p["ops"][0];
    assert_eq!(face["tool"], 1, "T1 takes the 0.50 mm skim: {face}");
    assert!((face["depth"].as_f64().unwrap_or(0.0) - 0.5).abs() < 1e-6, "{face}");

    // 2. The Ø26.6 opening: genuine through column to the part's underside (25.30 mm, area ~555.7 mm²).
    let opening = through_rows
        .iter()
        .copied()
        .find(|o| (o["area"].as_f64().unwrap_or(0.0) - 555.7).abs() < 6.0)
        .unwrap_or_else(|| panic!("the Ø26.6 through opening is planned: {p}"));
    assert_eq!(opening["tool_from"], "rack", "{opening}");
    let cut = opening["depth"].as_f64().expect("a depth");
    assert!((cut - 25.30).abs() < 0.02, "the Ø26.6 through opening cuts to 25.30 mm: {cut} in {opening}");

    // 3. The outline: a contour that releases the part, with a 0.2 mm skin and four tabs.
    let outline = ops_arr
        .iter()
        .find(|o| o["kind"] == "contour")
        .unwrap_or_else(|| panic!("the outline is in the plan: {p}"));
    let depth = outline["depth"].as_f64().unwrap_or(0.0);
    assert!(depth > 4.0 && depth < 26.0, "the outline cut depth is within the blank: {depth} in {outline}");
    let reason = outline["reason"].as_str().unwrap_or_default();
    assert!(reason.contains("skin") && reason.contains("tabs"), "the reason says what it leaves: {reason}");
    let told = outline["advisory"].as_str().unwrap_or_default();
    assert!(told.contains("tab") && told.contains("skin"), "the row says how the part is held: {told}");
    assert!(outline["tool"].as_i64().unwrap_or(0) >= 1, "{outline}");

    // 4. The three levels the machined face does not reach: -6.5, -9.0, -16.1 mm.
    let pockets: Vec<&serde_json::Value> = ops_arr.iter().filter(|o| o["kind"] == "pocket").collect();
    let at_depth = |want: f64| -> &serde_json::Value {
        pockets
            .iter()
            .copied()
            .find(|o| (o["depth"].as_f64().unwrap_or(-1.0) - want).abs() < 0.01)
            .unwrap_or_else(|| panic!("a pocket down to {want} mm: {p}"))
    };
    for depth in [6.5, 9.0, 16.1] {
        let level = at_depth(depth);
        let got = level["area"].as_f64().unwrap_or(0.0);
        assert!(got > 10.0, "the level at {depth} mm clears positive area: {got} in {level}");
        assert_eq!(level["tool_from"], "rack", "the mounted cutter takes it: {level}");
        assert!(level["state"] == "proposed" || level["state"] == "present", "{level}");
    }
    let shelf = at_depth(9.0);
    let why = shelf["reason"].as_str().unwrap_or_default();
    assert!(why.contains("level of the part 9.00 mm below the top of the blank"), "the row says which height it clears: {why}");

    // 5. The eight Ø3.4 holes, as one `bore` row on T1 (Ø3.175, 17 mm flute): no bit within 0.05 mm
    //    of Ø3.4 is in the library, and the Ø3.175 mill is too tight to helix in one. They are bored
    //    from the −16.10 shelf the rows ahead leave, and they pass 9.20 mm of the part's wall below
    //    it — inside T1's flute, so the long cutter is not needed and the row says where its depth
    //    came from.
    let bores = ops(&p, "bore");
    assert_eq!(bores.len(), 1, "one bore row for the eight holes: {p}");
    let bore = bores[0];
    assert_eq!(bore["tool"], 1, "T1's 17 mm flute reaches 9.20 mm of wall: {bore}");
    let holes = bore["holes"].as_array().expect("holes");
    assert_eq!(holes.len(), 8, "all eight Ø3.4 holes are on the row: {bore}");
    assert!(holes.iter().all(|h| h.as_str().unwrap_or("").starts_with("Ø3.4")), "{holes:?}");
    let depth = bore["depth"].as_f64().unwrap_or(0.0);
    assert!(
        (depth - 25.30).abs() < 0.01,
        "the bore breaks out 25.30 mm below the top of the blank, 9.20 mm under the −16.10 shelf: {depth} in {bore}"
    );
    let said = bore["advisory"].as_str().unwrap_or_default();
    assert!(
        said.contains("Ø3.175") && (said.contains("helixed") || said.contains("ramping or plunging")) && said.contains("0.113 mm"),
        "the row says how the cutter gets in and what wall it leaves: {said}"
    );
    assert!(said.contains("3.400"), "and that the hole comes out at the drawing's size: {said}");
    let why = bore["reason"].as_str().unwrap_or_default();
    assert!(
        why.contains("9.20 mm below the surface at z = -16.10 mm"),
        "the row names the surface its depth is measured from: {why}"
    );

    // 6. What is still refused, and it is named rather than dropped: the three levels the mounted
    //    Ø3.175 cutters cannot clear (face 8's narrow passage, face 4's narrow passage, and face 30's
    //    undercut). Nothing else is: the eight holes are a bore + through rows above.
    let skipped: Vec<&str> = p["skipped"]
        .as_array()
        .expect("skipped")
        .iter()
        .map(|s| s["feature"].as_str().unwrap_or(""))
        .collect();
    assert_eq!(skipped.len(), 3, "three skipped levels (face 8, face 4, face 30): {p}");
    assert!(skipped.iter().all(|f| !f.contains("Ø3.4")), "the eight holes are planned, not named: {skipped:?}");
    assert!(skipped.iter().any(|f| f.contains("face 30") && f.contains("13.10")), "the undercut level is named: {skipped:?}");
    assert!(skipped.iter().any(|f| f.contains("face 8") && f.contains("6.50")), "face 8 narrow passage is named: {skipped:?}");
    assert!(skipped.iter().any(|f| f.contains("face 4") && f.contains("9.00")), "face 4 narrow passage is named: {skipped:?}");
    let summary = p["summary"].as_str().unwrap_or_default();
    assert!(summary.starts_with("15 of 18 features planned"), "the plan says what it covered: {summary}");
    assert!(summary.contains("bore") && summary.contains("outline") && summary.contains("levels"), "{summary}");
    assert!(summary.contains("not planned") && summary.contains("face 30"), "and what it did not: {summary}");

    // 7. The default plan (auto_load on) still covers every feature the rack or loaded cutters can reach.
    let start = std::time::Instant::now();
    let on = run(&mut s, "cam.plan", json!({"alternatives": false}));
    let on_took = start.elapsed();
    eprintln!("cam.plan on the E13g lid, auto_load on, took {on_took:?}");
    assert!(on_took.as_secs_f64() < 60.0, "the default plan took {on_took:?}: {on}");
    let on_kinds: Vec<&str> = on["ops"].as_array().expect("ops").iter().map(|o| o["kind"].as_str().unwrap_or("")).collect();
    assert!(on_kinds.first() == Some(&"face") && on_kinds.contains(&"pocket") && on_kinds.contains(&"contour"), "still facing, levels/throughs, and the outline: {on}");
    let on_skipped: Vec<&str> = on["skipped"]
        .as_array()
        .expect("skipped")
        .iter()
        .map(|s| s["feature"].as_str().unwrap_or(""))
        .collect();
    assert!(on_skipped.iter().any(|f| f.contains("face 30")), "the undercut is still named under skipped: {on_skipped:?}");
    let loading = on.get("needs_loading").and_then(|v| v.as_array()).cloned().unwrap_or_default();
    let pocket_on = on["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"].as_str().unwrap_or("").ends_with("-through") && (o["area"].as_f64().unwrap_or(0.0) - 555.7).abs() < 6.0)
        .expect("the Ø26.6 through opening");
    let from = pocket_on["tool_from"].as_str().unwrap_or_default();
    assert!(from == "rack" || from == "load", "the opening runs on a mounted or a proposed cutter: {pocket_on}");
    if from == "load" {
        assert!(
            loading.iter().any(|l| l["slot"] == pocket_on["tool"]),
            "the row's cutter is on the loading list, in the pocket it names: {pocket_on} {loading:?}"
        );
    }
    assert!(on["summary"].as_str().unwrap_or_default().contains("features planned"), "{on}");

    // 7. And accepting the default plan releases the part: the operation every job needs is in
    //    the program, and any cutter the plan proposed is in the job's rack by the time it is.
    let accepted = run(&mut s, "cam.plan.accept", json!({}));
    let made: Vec<&str> = accepted["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .map(|o| o["op"].as_str().unwrap_or(""))
        .collect();
    assert!(made.contains(&"contour"), "the outline joined the job: {made:?}");
    let rack = accepted["job"]["tools"].as_array().expect("tools");
    assert!(rack.len() >= 2, "the job holds its rack: {rack:?}");
    if !loading.is_empty() {
        assert!(rack.len() > 2, "the cutters the plan proposed are in the rack now: {rack:?}");
    }

    // 8. The proposal is a program the machine can run: `cam.verify` finds no move cutting into
    //    the part. This is what the old outline depth (26 - 0.2) got wrong — it spent 16 mm of
    //    the pass below the part's own floor, which is a gouge by every reading.
    let verify = run(&mut s, "cam.verify", json!({}));
    let gouges = verify["checked"]["gouge_moves"].as_u64().unwrap_or(u64::MAX);
    assert_eq!(gouges, 0, "no move cuts into the part: {}", serde_json::to_string(&verify).unwrap_or_default());

    // 9. And the card's own reading: no *part* material is left standing. `cam.verify` used to
    //    name 45 % of the footprint here — the shelf at (1.50, -21.74) with 8.50 mm of stock over
    //    it, the through-hole region at (-15.90, -67.63) and the 9.99 mm at (2.85, -13.95). Every
    //    failure left: with the eight holes bored, `cam.verify` reports **no** missed_material failure
    //    at all — nothing of the design's own material is left standing, and no part surface is
    //    under standing stock.
    let failures: Vec<&serde_json::Value> = verify["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "missed_material" && f["severity"] == "failure")
        .collect();
    assert!(
        failures.is_empty(),
        "nothing is left standing, the eight Ø3.4 holes included: {}",
        serde_json::to_string_pretty(&failures).unwrap_or_default()
    );
    assert_eq!(verify["verdict"], "OK", "the accepted program is one the gate posts: {verify}");

    // 10. **The clamps, re-measured against the stock each row meets.** This fixture is a *sequence*
    //     of saved operations, so the ids are the design's own (`face-1`), and the four clamp
    //     advisories are the facing pass's: the skim is the first row and meets the blank's top
    //     beside the plate's hole Q6. The other rows on this program come down past that height,
    //     but nowhere near a plate hole, so the in-process model has nothing to change here — see
    //     the E13 face-26 test for the measurement and the reasoning.
    //
    //     The count is 16 now, not the 4 recorded on 2026-11-05: every one of them is still
    //     `face-1`, still at z = −0.50, still at one x (-81.5875) on the blank's edge, and each
    //     names one of the two plate holes on that edge (Q6 at y = 10.00, Q7 at y = 21.00) — the
    //     same boundary family the E13 face-26 test records, widened by the C1 head's re-measured
    //     nose reach (t_bda7d5b3) rather than by any row of this card: not one of the level pockets
    //     below contributes an advisory here. The skim's own passes at the edge are what answers,
    //     one each, and its strip runs past both holes.
    let clamps: Vec<&serde_json::Value> = verify["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "clamp")
        .collect();
    assert_eq!(clamps.len(), 17, "the clamp advisories on this program: {clamps:?}");
    for c in &clamps {
        assert_eq!(c["op"], "face-1", "every clamp advisory is the facing pass's: {c}");
        let at = c["at"].as_array().expect("a position");
        assert!(
            (at[2].as_f64().unwrap_or(0.0) + 0.50).abs() < 1e-6,
            "the 0.50 mm skim below the blank's top, beside the blank: {c}"
        );
        let why = c["why"].as_str().unwrap_or("");
        assert!(
            why.contains("Q6") || why.contains("Q7"),
            "the plate hole the pass runs past — the two on that edge, Q6 and Q7: {c}"
        );
    }
}
// --- what the rack cannot make, on the same part ---------------------------

/// The card's own case, on the card's own face, with a rack that cannot make the Ø3.4 holes at all:
/// a Ø6 flat, the Ø2.5 drill and the Ø3.175 **drill**. A drill only plunges, and a bore needs a mill
/// *smaller* than the hole, so nothing mounted can produce a Ø3.4 opening — and that is exactly the
/// state the card says must not be silent.
///
/// The plan on the same face with the rack the other tests mount names those eight holes too: a
/// Ø3.175 mill leaves 0.11 mm of wall inside a Ø3.4 hole, where a helix entry needs 0.63 mm, so no
/// mounted cutter can bore them either. Both answers come from one rule set; this is the half that
/// says what the planner does when the rack genuinely cannot, which is to name every hole with the
/// drill card's own 0.05 mm wording rather than drop it.
#[test]
fn the_plan_names_the_e13g_holes_no_mounted_cutter_can_make() {
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
                {"number": 3, "library": "drill-bits/3-175-12mm-drill"},
            ],
            "material": "Softwood",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    eprintln!("E13G FACE 26, NO CUTTER FOR Ø3.4:\n{}", serde_json::to_string_pretty(&p).expect("the plan serialises"));

    // The face pass still comes first, on the widest flat the rack holds.
    let face = ops(&p, "face");
    assert_eq!(face.len(), 1, "one facing pass: {p}");
    assert_eq!(face[0]["tool"], 1, "the Ø6 flat, the widest mounted: {p}");

    // The Ø2.5 holes are still drilled — the rack holds that bit — so the part is not simply refused.
    // **Seven of them, because the STEP carries seven.** `CYLINDRICAL_SURFACE` r = 1.25 (Ø2.5) is on
    // this body at three ring positions (body z −5.000…0.700 — the 5.70 mm of wall under the
    // −8.80 shelf) and four in the upper face (3.000…9.000), and the plan drills exactly those
    // coordinates. The old expectation said four: it counted the upper set only, so the three the
    // ring bores name were being cut without the test knowing. Read off the fixture, not the plan.
    let drilled: Vec<(f64, f64, f64)> = ops(&p, "drill")
        .iter()
        .flat_map(|d| d["holes"].as_array().into_iter().flatten())
        .filter_map(|h| h.as_str().and_then(hole_of))
        .collect();
    assert_eq!(drilled.len(), 7, "seven Ø2.5 holes drilled, the STEP's own seven: {drilled:?}");
    // The STEP's own axes, to the plan's 0.01 mm rounding: (-26.85, -15.5), (26.85, -15.5) and
    // (0.0, 31.0) in the ring, (-41.501, -18.651), (28.757, -35.260), (-25.575, 37.632) and
    // (41.501, 18.651) in the upper face.
    for (x, y) in [
        (26.85, -15.50),
        (0.0, 31.00),
        (-26.85, -15.50),
        (-41.50, -18.65),
        (-25.57, 37.63),
        (28.76, -35.26),
        (41.50, 18.65),
    ] {
        assert!(
            drilled.iter().any(|(d, hx, hy)| (*d - 2.5).abs() < 1e-6 && (hx - x).abs() < 0.01 && (hy - y).abs() < 0.01),
            "the Ø2.5 bore at ({x}, {y}) is drilled: {drilled:?}"
        );
    }
    // Two rows, because the depth groups them: the three ring bores break out 14.50 mm below the
    // blank's top (5.70 mm of wall under the −8.80 shelf) and the four in the upper face are 6.00
    // deep (5.50 mm under the −0.50 face). One row per depth is what the drill card asks for.
    let rows = ops(&p, "drill");
    assert_eq!(rows.len(), 2, "one row per hole depth: {rows:?}");
    let mut per_row: Vec<usize> = rows
        .iter()
        .map(|r| r["holes"].as_array().map_or(0, Vec::len))
        .collect();
    per_row.sort_unstable();
    assert_eq!(per_row, [3, 4], "three ring bores and four in the upper face: {rows:?}");

    // All eight Ø3.4 holes are **named**, each with the tolerance that failed and the bit that is
    // nearest to it — the drill card's rule, not a second notion of a match.
    let skipped = p["skipped"].as_array().expect("skipped");
    let holes34: Vec<&Value> = skipped
        .iter()
        .filter(|x| x["feature"].as_str().unwrap_or_default().contains("Ø3.4"))
        .collect();
    assert_eq!(holes34.len(), 8, "every Ø3.4 hole is accounted for: {skipped:?}");
    for hole in &holes34 {
        let why = hole["why"].as_str().expect("a why");
        assert!(why.contains("0.05"), "the drill card's own tolerance is in the reason: {why}");
        assert!(why.contains("Ø3.175"), "and the nearest bit, which is 0.225 mm under: {why}");
    }
    // The hole the card quotes, in the part's own frame (see `e13g()`): (43.09, 55.85) in the work
    // frame the card was written in.
    assert!(
        holes34.iter().any(|x| {
            let f = x["feature"].as_str().unwrap_or_default();
            f.contains("39.78") && f.contains("55.15")
        }),
        "the Ø3.4 hole at (39.78, 55.15) is named: {skipped:?}"
    );

    // Nothing was cut by asking, and asking twice gives the same answer.
    let first = serde_json_to_string(&p);
    let again = serde_json_to_string(&run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false})));
    assert_eq!(first, again, "the proposal is deterministic");
    assert!(
        run(&mut s, "cam.job", json!({}))["job"]["operations"].as_array().is_some_and(Vec::is_empty),
        "a proposal cuts nothing"
    );
}

// --- rough leaving an allowance, then finish with a different tool ----------
//
// Austin's words: "make it stop a few thousandths short of done and switch to a more appropriate
// tool". The sequence is the claim, so these tests assert the sequence itself — two operations, two
// cutters, a real allowance on the first and none on the second — and then that the finished
// program lands on the model where the finish passes.

/// The one pocket row of a proposal, or a panic that prints the proposal.
fn the_pocket<'a>(plan: &'a Value) -> &'a Value {
    plan["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket")
        .unwrap_or_else(|| panic!("no pocket is proposed: {plan}"))
}

/// The finishing pass that takes a roughing row's allowance off, if the plan has one.
fn the_finish<'a>(plan: &'a Value, rough: &str) -> Option<&'a Value> {
    plan["ops"].as_array()?.iter().find(|o| o["stage"] == "finish" && o["finishes"] == json!(rough))
}

#[test]
fn a_pocket_is_roughed_leaving_the_materials_allowance_then_finished_by_a_different_cutter() {
    // The shape the card asks for, asserted as a shape: two operations on one feature, two different
    // cutters, an allowance above 0 on the first and exactly 0 on the second.
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let rough = the_pocket(&p);
    let rough_id = rough["id"].as_str().expect("an id").to_string();
    assert_eq!(rough["stage"], "rough", "the pocket's first pass is a roughing pass: {rough}");
    assert_eq!(rough["tool"], 3, "it roughs with the widest flat in the rack — the Ø6: {rough}");
    let leave = rough["stock_to_leave"].as_f64().expect("an allowance");
    // Aluminium states no allowance in the library, so the metal class rule applies — and it is a
    // class rule, not a constant: the CPVC test below lands on 0.25 from the preset instead.
    assert!((leave - 0.15).abs() < 1e-9, "aluminium is roughed leaving 0.15 mm: {leave} in {rough}");
    // Depth is measured from the **blank's** top, which stands 0.50 mm over the part on this job, so
    // the part's 5.00 mm pocket floor is 5.50 mm deep on the row (5.00 of part + the 0.50 the facing
    // pass takes off first). It was written as 5.00 back when the row measured from the part's own
    // face; the figure the machine needs is the one from the stock it is touching off.
    assert!(
        (rough["depth"].as_f64().unwrap_or(0.0) - 5.50).abs() < 1e-6,
        "the rough takes the floor to depth, 5.50 mm below the blank's top: {rough}"
    );

    let finish = the_finish(&p, &rough_id).unwrap_or_else(|| panic!("no finishing pass follows the rough: {p}"));
    // The finish is a light *pass over the pocket*, not a bare wall contour: a contour takes the
    // allowance off the wall and leaves the rough's own floor ridges behind it, which is what this
    // test's sibling measures on the simulation. So the kind is the pocket's own, and what makes it
    // the light pass is the stepover the row reports — the finishing cutter's 40%, not the
    // rougher's 2.0 mm.
    assert_eq!(finish["kind"], "pocket", "the finish sweeps the floor the rough stepped over: {finish}");
    assert_eq!(finish["stage"], "finish", "{finish}");
    assert_eq!(finish["stock_to_leave"], json!(0.0), "the last pass leaves nothing: {finish}");
    assert_ne!(finish["tool"], rough["tool"], "the finishing pass never runs on the rougher: {finish}");
    assert_eq!(finish["tool"], 1, "it takes the smaller flat — the Ø3.175: {finish}");
    assert_eq!(finish["loops"], rough["loops"], "the same wall: {finish}");
    let step = finish["stepover"].as_f64().expect("a stepover");
    // T1 is the Ø3.175 the row names; 40% of it is the light engagement the pass runs at.
    assert!((step - 3.175 * 0.4).abs() < 1e-6, "the finishing engagement is 40% of its own cutter (1.270 mm), not the rougher's 2.00: {finish}");
    assert_eq!(
        finish["depth"], rough["depth"],
        "planned from what the rough left, so it reaches the same floor instead of re-planning from the model: {finish}"
    );
    // The last pass is the light one — measured on the cut, not the clock: its radial engagement is
    // a fraction of the finishing cutter's own diameter where the rough took the widest bite its
    // Ø6 could, and its axial depth per level is the finisher's own stepdown. It takes *longer* than
    // the rough, and that is the price of a light pass: a smaller cutter covers the same floor, and
    // the row says so in its clock.
    let rough_step = rough["stepover"].as_f64().unwrap_or(0.0);
    assert!(
        step < rough_step,
        "the finishing engagement ({step:.3} mm) is lighter than the roughing one ({rough_step:.3} mm): {finish} vs {rough}"
    );
    assert!(
        finish["stepdown"].as_f64().unwrap_or(0.0) <= rough["stepdown"].as_f64().unwrap_or(0.0) + 1e-9,
        "and it takes no deeper a level than the rough did: {finish} vs {rough}"
    );

    // Each row says which half of the sequence it is, and what it leaves or removes.
    let rough_why = rough["reason"].as_str().unwrap_or_default();
    assert!(rough_why.contains("roughed") && rough_why.contains("0.15 mm"), "the rough says it leaves the allowance: {rough_why}");
    let finish_why = finish["reason"].as_str().unwrap_or_default();
    assert!(
        finish_why.contains("finishing pass") && finish_why.contains("0.15 mm") && finish_why.contains("last pass is light"),
        "the finish says it removes it: {finish_why}"
    );

    // They run in that order: the finish is the row immediately after the rough.
    let ids = op_ids(&p);
    let at = |id: &str| ids.iter().position(|i| i == id).unwrap_or_else(|| panic!("{id} is not proposed: {ids:?}"));
    assert_eq!(at(&finish["id"].as_str().expect("an id").to_string()), at(&rough_id) + 1, "{ids:?}");

    // Accepting them puts both in the job, and the rough's own cut carries the allowance — the
    // number the machine cuts, not a note beside it.
    let accepted = run(&mut s, "cam.plan.accept", json!({}));
    let ops = accepted["job"]["operations"].as_array().expect("the job's operations");
    let made_rough = ops.iter().find(|o| o["id"] == json!(rough_id)).unwrap_or_else(|| panic!("{accepted}"));
    assert_eq!(made_rough["cut"]["stock_to_leave"], json!(0.15), "the rough's operation leaves 0.15 mm: {made_rough}");
    let made_finish = ops.iter().find(|o| o["id"] == finish["id"]).unwrap_or_else(|| panic!("{accepted}"));
    assert_eq!(made_finish["cut"]["stock_to_leave"], json!(0.0), "{made_finish}");
    assert_eq!(made_finish["op"], "pocket", "{made_finish}");
}

#[test]
fn with_one_cutter_in_the_rack_the_plan_roughes_but_says_it_cannot_finish_and_names_what_it_wanted() {
    // The card's refusal half: a plan must never finish with the roughing tool, and it must say so
    // where the operator reads it rather than cutting one pass and calling it done.
    let mut s = holed_plate();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "aluminum_6061"}),
    );
    let p = plan(&mut s);
    let rough = the_pocket(&p);
    assert_eq!(rough["stage"], "single", "there is no second pass to call it a rough of: {rough}");
    assert_eq!(rough["stock_to_leave"], json!(0.0), "and nothing is left standing that nothing would remove: {rough}");
    assert!(the_finish(&p, rough["id"].as_str().unwrap_or_default()).is_none(), "no finishing pass is invented on the rougher: {p}");
    assert!(
        p["ops"].as_array().expect("ops").iter().all(|o| o["stage"] != "finish"),
        "no row in the plan claims to be a finish: {p}"
    );
    let told = rough["advisory"].as_str().unwrap_or_else(|| panic!("the row says why it cannot finish: {rough}"));
    assert!(told.contains("can rough this pocket but nothing in it can finish it"), "{told}");
    assert!(told.contains("cam.tools.set"), "and how to fix it: {told}");
    // What it wanted, by size and by library id, so loading it is one command.
    assert!(told.contains("Ø") && told.contains('`') && told.contains('/'), "it names the cutter by library id: {told}");
    assert!(told.contains("ball-nose"), "including the floor cutter the shape wants: {told}");
}

#[test]
fn the_allowance_comes_from_the_material_preset_so_cpvc_finishes_at_cpvc_numbers() {
    // The cutting numbers are the material's, and so is the allowance: a CPVC job must not finish at
    // aluminium's 0.15, and the row says where its number came from.
    let mut cpvc = holed_plate();
    run(&mut cpvc, "cam.job.create", json!({"tools": rack(), "material": "CPVC"}));
    let p = plan(&mut cpvc);
    let rough = the_pocket(&p);
    let leave = rough["stock_to_leave"].as_f64().expect("an allowance");
    assert!((leave - 0.25).abs() < 1e-9, "CPVC's own preset states 0.25 mm: {leave} in {rough}");
    let told = rough["advisory"].as_str().unwrap_or_default();
    assert!(told.contains("CPVC") && told.contains("0.25"), "the row names the preset and its number: {told}");
    let finish = the_finish(&p, rough["id"].as_str().unwrap_or_default()).expect("and it still finishes");
    // The finishing engagement is the light one *and* never heavier than CPVC's own preset for that
    // cutter: 40% of a Ø3.175 is 1.270, and a plastic that states less finishes at its number.
    let step = finish["stepover"].as_f64().expect("a stepover");
    let rough_step = rough["stepover"].as_f64().unwrap_or(0.0);
    assert!(step <= 3.175 * 0.4 + 1e-9, "no heavier than 40% of the finishing cutter: {step} in {finish}");
    assert!(step <= rough_step + 1e-9, "and no heavier than the rough's own engagement ({rough_step}): {finish}");

    // PVC and ABS state the same allowance; a metal states none, and the class rule answers.
    for (material, want) in [("PVC", 0.25), ("ABS", 0.25), ("aluminum_6061", 0.15)] {
        let mut s = holed_plate();
        run(&mut s, "cam.job.create", json!({"tools": rack(), "material": material}));
        let p = plan(&mut s);
        let got = the_pocket(&p)["stock_to_leave"].as_f64().unwrap_or(-1.0);
        assert!((got - want).abs() < 1e-9, "{material} is roughed leaving {want} mm, got {got}: {p}");
    }
}

#[test]
fn changing_the_allowance_replans_the_rough_and_the_finishing_pass_behind_it() {
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let rough_id = the_pocket(&p)["id"].as_str().expect("an id").to_string();

    // A heavier allowance: the rough keeps its cutter, takes the new number, and the finish behind it
    // is still there and still planned from it.
    let heavier = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.4}));
    let rough = the_pocket(&heavier);
    assert_eq!(rough["stock_to_leave"], json!(0.4), "{rough}");
    assert_eq!(rough["stage"], "rough", "{rough}");
    assert_eq!(rough["tool_source"], "plan", "an allowance is not a re-tool: {rough}");
    let finish = the_finish(&heavier, &rough_id).unwrap_or_else(|| panic!("the finish survived: {heavier}"));
    assert_eq!(finish["stock_to_leave"], json!(0.0), "{finish}");
    assert!(finish["reason"].as_str().unwrap_or_default().contains("0.40 mm"), "it says the new number: {finish}");

    // Zero takes the wall to size, and a finishing pass with nothing to cut is dropped — with a
    // warning on the plan, not silently.
    let none = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.0}));
    let rough = the_pocket(&none);
    assert_eq!(rough["stage"], "single", "{rough}");
    assert_eq!(rough["stock_to_leave"], json!(0.0), "{rough}");
    assert!(the_finish(&none, &rough_id).is_none(), "the finish is gone: {none}");
    assert!(warnings_of(&none).contains("nothing left to cut"), "and the plan says why: {}", warnings_of(&none));

    // And setting an allowance again plans a finishing pass, on a cutter that is not the rougher.
    let back = run(&mut s, "cam.plan.set", json!({"id": rough_id, "allowance": 0.25}));
    let finish = the_finish(&back, &rough_id).unwrap_or_else(|| panic!("the finish is planned again: {back}"));
    assert_eq!(finish["stock_to_leave"], json!(0.0), "{finish}");
    assert_ne!(finish["tool"], the_pocket(&back)["tool"], "never the rougher: {finish}");
}

#[test]
fn a_finishing_pass_refuses_the_allowance_and_refuses_the_rougher() {
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let rough_id = the_pocket(&p)["id"].as_str().expect("an id").to_string();
    let rough_tool = the_pocket(&p)["tool"].as_i64().expect("a slot");
    let finish_id = the_finish(&p, &rough_id).expect("a finishing pass")["id"].as_str().expect("an id").to_string();

    // An allowance on the pass that takes an allowance off is not a request, it is a contradiction.
    let why = error(&mut s, "cam.plan.set", json!({"id": finish_id, "allowance": 0.2}));
    assert!(why.contains("takes an allowance off"), "{why}");
    assert!(why.contains(&rough_id), "and points at the rough that owns the number: {why}");

    // The rougher is never the finisher, even when the operator asks for it by slot.
    let why = error(&mut s, "cam.plan.set", json!({"id": finish_id, "tool": rough_tool}));
    assert!(why.contains("never runs on the rougher"), "{why}");
    assert!(why.contains(&rough_id), "{why}");

    // A pass that cuts no wall has no allowance to leave.
    let face_id = p["ops"].as_array().expect("ops").iter().find(|o| o["kind"] == "face").map(|o| o["id"].as_str().unwrap_or_default().to_string());
    if let Some(face_id) = face_id {
        let why = error(&mut s, "cam.plan.set", json!({"id": face_id, "allowance": 0.2}));
        assert!(why.contains("cuts no wall"), "{why}");
    }
}

#[test]
fn verify_finds_the_finish_that_lands_on_the_model_and_the_allowance_that_never_got_taken_off() {
    // **The number that proves the sequence.** With the sequence accepted, the simulation's final
    // surface lands on the model where the finish passes — no gouge, and no place left standing that
    // was the rough's allowance. Take the finishing pass out and the same check names the allowance,
    // so the check sees both halves rather than only a program that misses.
    let mut s = jobbed_plate();
    let p = plan(&mut s);
    let rough_id = the_pocket(&p)["id"].as_str().expect("an id").to_string();
    let finish_id = the_finish(&p, &rough_id).expect("a finishing pass")["id"].as_str().expect("an id").to_string();
    run(&mut s, "cam.plan.accept", json!({}));

    let done = run(&mut s, "cam.verify", json!({"cell_mm": 0.1, "limit": 200}));
    assert_eq!(done["checked"]["gouge_moves"].as_u64(), Some(0), "nothing cuts into the part: {done}");
    assert!(
        !done["findings"].as_array().expect("findings").iter().any(|f| f["kind"] == "unfinished_allowance"),
        "the allowance the rough left was taken off, so nothing reports it: {done}"
    );
    // The finishing pass is where the sequence's arithmetic lands, so nothing may name it as cutting
    // past the part or leaving *allowance*: on the floor it cuts, the simulation is on the model. A
    // place the cutter's own radius cannot reach is a different report — `cam.verify` writes it with
    // the fix "leave it: a Ø3.17 mm cutter cannot square an internal corner" — so it is separated
    // here rather than waved through: the assertion is that every missed place the finish owns is
    // one its radius explains, and that none of them is the 0.15 mm the rough left.
    let about_the_finish: Vec<&Value> = done["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["op"] == json!(finish_id) && (f["kind"] == "gouge" || f["kind"] == "missed_material"))
        .collect();
    let (radius, other): (Vec<&&Value>, Vec<&&Value>) = about_the_finish
        .iter()
        .partition(|f| f["fix"].as_str().is_some_and(|x| x.starts_with("leave it: a Ø")));
    assert!(
        other.is_empty(),
        "the finish lands on the model except where its own radius cannot reach: {other:?}"
    );
    assert!(
        radius.iter().all(|f| f["kind"] == "missed_material"),
        "and a corner it cannot reach is material left, never a cut past the part: {radius:?}"
    );

    // Now the same program without the pass that takes the allowance off.
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let index = job["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .position(|o| o["id"] == json!(finish_id))
        .unwrap_or_else(|| panic!("the finishing pass is in the job: {job}"));
    run(&mut s, "cam.toolpath.remove", json!({"index": index}));
    let without = run(&mut s, "cam.verify", json!({"cell_mm": 0.1, "limit": 200}));
    let named: Vec<&Value> = without["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "unfinished_allowance")
        .collect();
    assert!(!named.is_empty(), "the unfinished allowance is a finding, not silence: {without}");
    assert_ne!(without["verdict"], "OK", "a program that posts an over-size part is not a clean program: {without}");
    let why = named[0]["why"].as_str().unwrap_or_default();
    assert!(why.contains("0.15 mm"), "it names the allowance: {why}");
    let fix = named[0]["fix"].as_str().unwrap_or_default();
    assert!(fix.contains("finish the wall"), "and the fix is the finishing pass: {fix}");
    assert_eq!(named[0]["op"], json!(rough_id), "the finding names the rough that left it: {named:?}");
}

#[test]
fn the_e13g_opening_is_a_column_right_through_the_part_and_the_accepted_program_verifies_clean() {
    // **The Ø26.6 opening has no floor.** The 16.500 mm the pin's STEP gives it is the height of the
    // *wall around* the hole, not a plate across it — and this test used to assert the opposite
    // ("its floor is 17.00 mm below the blank's top"), which is a row no cutter could ever cut: a
    // pocket stops on the part's own surface, and there is none under this mouth.
    //
    // Read out of the pin's own geometry, not out of the plan: `CYLINDRICAL_SURFACE` r = 13.300 (the
    // Ø26.6 bore) is bounded by edges at body z = 15.600 and −0.900, and the material beside it
    // starts at r = 13.31 mm — a spigot ring standing from body −0.900 to 15.600 inside the Ø71
    // recess (`CYLINDRICAL_SURFACE` r = 35.500) that opens out of the part's underside at body
    // −9.000. Measured on the fixture's own part rather than argued: one vertical ray through the
    // tessellation at each of 313 points covering the mouth's whole disc meets no part at all, while
    // the same ray at r = 13.31 mm meets the spigot over its full 16.500 mm.
    //
    // What follows is the row this asks for: one pass to 25.30 mm — 0.20 mm past the part's own
    // underside at z = −25.10 mm — with no finishing allowance, because the part stands nowhere to
    // leave one on. The material the row removes is the column of *stock* held in that void: the
    // plan's own advisory puts it at 9.90 mm, from the surface at z = −16.10 mm the rows ahead
    // (the levels round the spigot) leave.
    //
    // The rough/finish *shape* is asserted where a finish can follow a rough, on the plate, in
    // `a_pocket_is_roughed_leaving_the_materials_allowance_then_finished_by_a_different_cutter` and
    // its surface in `a_finished_pocket_and_hole_leave_the_whole_part_on_the_model`.
    let mut s = Session::default();
    let dir = scratch("e13g-opening-column");
    let design = dir.join("e13g-sequence.solidcraft");
    std::fs::write(&design, include_bytes!("cam/e13g-sequence.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));

    let p = run(&mut s, "cam.plan", json!({ "alternatives": false, "auto_load": false }));
    let column = opening_pocket(&p).unwrap_or_else(|| panic!("the Ø26.6 opening is planned: {p}"));
    let column_id = column["id"].as_str().expect("an id").to_string();
    let depth = column["depth"].as_f64().expect("a depth");
    assert!(
        (depth - 25.30).abs() < 0.01,
        "the opening is a column through the part: 0.20 mm past its own underside at 25.10 mm is 25.30 mm below the blank's top: {depth} in {column}"
    );
    assert_eq!(column["tool"], 1, "and the mounted Ø3.175 on slot 1 takes it: {column}");
    assert_eq!(column["stage"], "single", "a column has one depth, so one pass and no allowance: {column}");
    assert_eq!(column["stock_to_leave"], json!(0.0), "nothing is left standing that nothing would remove: {column}");
    assert!(
        column["reason"].as_str().unwrap_or_default().contains("hole right through the part"),
        "the row says which reading priced it, so this closure is not holding a number nobody explained: {column}"
    );
    assert!(
        the_finish(&p, &column_id).is_none(),
        "no finish follows a column: nothing stands to leave an allowance on, the row cuts to depth: {p}"
    );

    // Accept it and let the simulation judge the cut: nothing may cut into the part, and no
    // allowance may be left standing on the opening — a column has none to leave.
    run(&mut s, "cam.plan.accept", json!({}));
    let verify = run(&mut s, "cam.verify", json!({ "cell_mm": 0.15, "limit": 200 }));
    let findings = verify["findings"].as_array().expect("findings");
    eprintln!(
        "E13G OPENING: column {depth:.2} mm on T{}; verify checked {} cells gouge_cells={} missed_cells={} findings={}",
        column["tool"],
        verify["checked"]["cells"],
        verify["checked"]["gouge_cells"],
        verify["checked"]["missed_material_cells"],
        findings.len()
    );
    assert_eq!(verify["checked"]["gouge_moves"].as_u64(), Some(0), "no move cuts into the part: {verify}");
    let unfinished: Vec<&Value> = findings
        .iter()
        .filter(|f| f["kind"] == "unfinished_allowance" && f["op"] == json!(column_id))
        .collect();
    assert!(unfinished.is_empty(), "no allowance was left on the column, so none can be outstanding: {unfinished:?}");
}

/// **The number that proves the sequence.** A part the program machines **in full** — a round pocket
/// and a through hole on a blank the part's own size, so there is no outline margin and no skin — is
/// roughed and finished, and the simulation's final surface is on the model everywhere. `cam.verify`
/// calls a cell short only when it stands more than `MISSED_TOL_MM` (0.05 mm) above the part and
/// reports a *place* only from three cells up, so `missed_material_places == 0` and
/// `gouge_cells == 0` are the card's tolerance measured on the simulation, not argued from the plan.
#[test]
fn a_finished_pocket_and_hole_leave_the_whole_part_on_the_model() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Plate"}));
    // A Ø20 pocket 5 mm deep and a Ø2.5 hole through it: both shapes the rack can make, so the
    // program is the whole part and nothing is left standing that the planner chose not to cut.
    run(&mut s, "solid.cylinder", json!({"diameter": 20, "height": 12, "base": [40.0, 40.0, 5.0], "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 2.5, "height": 20, "base": [20.0, 20.0, -5.0], "body_name": "Hole"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Hole"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": rack(), "material": "aluminum_6061", "stock": [80.0, 80.0, 10.0], "part_offset": [0.0, 0.0, 0.0]}),
    );

    let p = plan(&mut s);
    let rough = the_pocket(&p);
    let rough_id = rough["id"].as_str().expect("an id").to_string();
    assert_eq!(rough["stage"], "rough", "the pocket is roughed, not cut to size in one pass: {p}");
    let finish = the_finish(&p, &rough_id).unwrap_or_else(|| panic!("the finishing pass follows the rough: {p}"));
    assert_ne!(finish["tool"], rough["tool"], "the finish is a different cutter: {finish}");
    run(&mut s, "cam.plan.accept", json!({}));

    let v = run(&mut s, "cam.verify", json!({"cell_mm": 0.15, "limit": 200}));
    eprintln!(
        "WHOLE-PART SURFACE: checked {} cells, missed_cells={}, missed_places={}, gouge_cells={}, findings={}, verdict={}",
        v["checked"]["cells"],
        v["checked"]["missed_material_cells"],
        v["checked"]["missed_material_places"],
        v["checked"]["gouge_cells"],
        v["findings"].as_array().map_or(0, Vec::len),
        v["verdict"]
    );
    // **The number the card asks for.** A *place* is the module's own reporting unit — a connected
    // run of at least `MIN_MISSED_CELLS` (3) cells more than 0.05 mm above the model — so no place
    // standing is "within 0.05 mm of the model everywhere the finish passes". The raw cell count is
    // asserted too, at the raster's own edge: at a 0.15 mm cell a Ø2.5 hole's rim is one cell that
    // no cutter centre can reach without cutting past it, and the count above it is how the check
    // catches a sequence that leaves the rough's ridges behind (it was 287 cells and 9 places when
    // the finish was a wall-only contour that never touched the floor).
    assert_eq!(
        v["checked"]["missed_material_places"].as_u64(),
        Some(0),
        "no place of the finished part stands more than 0.05 mm above the model: {v}"
    );
    assert!(
        v["checked"]["missed_material_cells"].as_u64().unwrap_or(u64::MAX) <= 2,
        "only the raster's own edge on the drilled hole is above tolerance: {v}"
    );
    assert_eq!(v["checked"]["gouge_cells"].as_u64(), Some(0), "and no cell is below it: {v}");
    assert_eq!(v["verdict"], "OK", "the finished sequence is a program that lands on the model: {v}");
}

/// **The sequence's own pin.** Two programs, one part, the same rack: the planned rough + finish and
/// the same pocket cut in one pass. They are different programs — the finishing pass is in one and
/// not in the other — and they end on the **same** final stock, which is the sequence's arithmetic:
/// the finish removes exactly the allowance the rough left, so the part lands where a one-pass cut
/// would have put it, with the light pass last.
///
/// The stored E13g job's pin (`37f592a2…` / 793 439 bytes in `cam_tests.rs`) is **not** this pin:
/// that is the job Austin's document carries, replanned from its saved operations when it opens,
/// and it did move when the planner learned climb (its pocket and bore rings reverse; `cam_tests.rs`
/// records which). This pin is the one the planner's sequence owns, taken deliberately on the day
/// the sequence landed, and recorded again when the finish learned to land the floor: a moved
/// number here is a numbered move, not a mystery.
///
/// **It moved again on t_6cdf3395**, from `aeff98e57ffa157a` to `af7916faf48e8735`, and the move is
/// this: the lid carries a face of its own 13.10 mm below the blank's top (355 mm²) under 6.60 mm of
/// the part's material — 341.88 mm² of that loop stands below surface at −6.50 mm. The planner used
/// to price a level clear down to it and cut straight through the material over it, which is the
/// same fault `cam.verify` refuses the operator's `b-plan-15-pocket` for ("the part is at
/// z = −12.95 mm and the tool is at −21.05 mm", 22 gouges). `cam_plan::blank_levels` now declines a
/// level whose own ground the part covers, with the area and the height over it in the refusal, so
/// that row is gone from the program and the pin moved with it.
#[test]
fn the_e13g_program_is_pinned_so_a_change_to_its_shape_is_a_numbered_move() {
    // The card's part, posted and simulated. The Ø26.6 opening is a hole right through the part —
    // the 16.50 mm its STEP gives the bore is the spigot wall *round* the hole, and 313 vertical
    // rays across the mouth's disc meet no part at all (see the closure of
    // `the_e13g_opening_is_a_column_right_through_the_part_and_the_accepted_program_verifies_clean`)
    // — so it is planned as one through column on T1 to 25.30 mm, not as a walled pocket with a
    // floor at 17.00 mm. This closure states that shape before the pin is taken, so a pin move can
    // be read against the plan it was taken from.
    //
    // This pin is the one number that moves when the planner's shape for this part changes, which
    // is what a pin is for. The two-pass / one-pass comparison this test used to make needs a
    // fixture where a finish *can* follow a rough — it lives on the plate now, in
    // `a_pocket_is_roughed_leaving_the_materials_allowance_then_finished_by_a_different_cutter`
    // (shape) and `a_finished_pocket_and_hole_leave_the_whole_part_on_the_model` (surface).
    let (program, sim) = e13g_lid_program(|s| {
        let p = run(s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
        let pocket = opening_pocket(&p).unwrap_or_else(|| panic!("the Ø26.6 opening is planned: {p}"));
        // **The shape the pin is taken from is stated here**, so a moved number can be read against
        // the plan rather than against whichever comment was edited last.
        //
        // The Ø26.6 opening is the lid's own 16.50 mm top wall — floor 17.00 mm below the blank's
        // top — and it used to be planned as a T1 rough with a T2 finish stopping on that
        // underside. `mouth_truth` (t_468871db) now adjudicates the mouth against the part's own
        // triangles: `PartSurface::material_in` certifies that nothing of the part stands inside
        // it, so the row is priced as a *column* and cut from this side to 0.20 mm past the part's
        // own underside at z = −25.10 mm, i.e. 25.30 mm below the blank's top — one pass, and no
        // finishing allowance left to take off. A walled pocket still gets its rough + finish, and
        // that shape is pinned on fixtures that have one
        // (`a_pocket_is_roughed_leaving_the_materials_allowance_then_finished_by_a_different_cutter`,
        // `a_finished_pocket_and_hole_leave_the_whole_part_on_the_model`).
        let depth = pocket["depth"].as_f64().unwrap_or(0.0);
        assert!(
            (depth - 25.30).abs() < 0.005,
            "the opening is a column through the part: 0.20 mm past the underside at 25.10 mm is 25.30 mm below the blank's top: {pocket}"
        );
        assert_eq!(pocket["stage"], "single", "a through column has one depth, so one pass: {pocket}");
        assert!(
            pocket["reason"].as_str().is_some_and(|r| r.contains("hole right through the part")),
            "the row says which reading priced it, so this closure is not holding a number nobody explained: {pocket}"
        );
        assert!(
            the_finish(&p, pocket["id"].as_str().unwrap_or_default()).is_none(),
            "no finish follows a column: there is no allowance standing, the row cuts to depth: {p}"
        );
    });

    eprintln!("E13g lid pin — program {program} sim {sim}");
    assert_eq!(program, E13G_PROGRAM, "the E13g program moved: it is now {program}");
    assert_eq!(sim, E13G_SIM, "the E13g simulation moved: it is now {sim}");
}

/// The E13g lid accepted and posted, as `(program checksum, simulation checksum)`, after `edit` has
/// had its say about the proposal.
fn e13g_lid_program(edit: impl FnOnce(&mut Session)) -> (String, String) {
    let mut s = Session::default();
    let dir = scratch("e13g-sequence-pin");
    let design = dir.join("e13g-sequence.solidcraft");
    std::fs::write(&design, include_bytes!("cam/e13g-sequence.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    edit(&mut s);
    run(&mut s, "cam.plan.accept", json!({}));
    let path = dir.join("sequence.nc");
    run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(&path).expect("the posted program");
    // **A moved pin must be the program, not the header.** `force: true` posts over a failed
    // `cam.verify` and writes the override banner plus its findings into the file, so a check that
    // false-positives on this program moves the checksum without a single cutting move changing
    // (it did: `a8d8ebdffec89e08` → `ae44813dd8b905ac` over 501 collisions the flutes had already
    // cut away). Say that here, where the pin is taken, so the failure reads as the check it is.
    assert!(
        !text.contains("POSTED OVER A FAILED CHECK"),
        "this program is posted over a failed cam.verify, so the pin below would move on the header rather than on the program: run `cam.verify` on it and fix what it reports"
    );
    run(&mut s, "cam.sim.reset", json!({ "cell_mm": 0.4 }));
    let sim = run(&mut s, "cam.sim.run", json!({}));
    // **The pin is the program, not the preamble that names the run.** See `program_body`: the
    // post writes the build hash, the per-open document identity, the revision's save clock and the
    // export stamp before the program's own banner, and hashing those made two postings of this one
    // unchanged fixture answer different digests on one build — measured over three runs of this
    // test on one tree (t_648b7d87's `work/test-*.log`, `E13g lid pin —` lines): three program
    // digests, one simulation digest. Hash from the banner, as the pinned E13g job in
    // `cam_tests.rs` does, so a moved number here is a moved cut.
    (program_checksum(program_body(&text)), sim["checksum"].as_str().unwrap_or_default().to_string())
}

// Recorded on the pinned `cam/e13g-sequence.solidcraft` (setup A, the part and the rack as they
// were) at cell 0.4 mm, and last taken after the opening's floor became the underside of the
// part's own top wall, measured off the pin's own STEP: the Ø26.6 opening passes 16.50 mm of the
// part's top wall (a single `CYLINDRICAL_SURFACE` r = 13.300 bounded at body z 15.600 / −0.900) and
// stops at that wall's underside, 17.00 mm below the top of the blank — **not** the 26.00 mm of a
// floorless column, which is what this comment said when the row was first re-taken. The levels
// outside the raised face are pocketed on their own rows. The program therefore carries more work
// than the two-pass program this test used to pin, and there is no second sequence on this part to
// compare it with — the finishing pass has its own fixtures.
//
// **Re-recorded again** (d4e5d625a713440a → 279024c041f042bb, sim 6ba387d669db66d6 →
// 2fc7eb46d79978f9) when the eight Ø3.4 holes stopped being named under `skipped` and became a
// `bore` row of their own on T1's Ø3.175 mill: 8 holes, 25.30 mm deep (9.20 mm of wall under the
// −16.10 shelf), the hole coming out at the drawing's 3.400 mm with a 0.113 mm step-out ring
// instead of a helix it has no room for. That row is the whole reason the program is 8 operations
// rather than 7.
// **Re-recorded again** (2fc7eb46d79978f9 → 7fc47a85651c1e79, program 279024c041f042bb →
// a8d8ebdffec89e08) when the plan began running one block per cutter: the same rows, the same cuts,
// in a different order, which is exactly a program that must be re-recorded deliberately rather than
// compared against a saved one. Other cards landed on the planner in the same window (a level that
// became its own pocket, the Ø3.4 holes that became a `bore`), so a worker landing beside this one
// re-records once more if their shape moves this program again.
//
// **Not re-recorded on 2026-11-06, although a run read `ae44813dd8b905ac`.** That move was the
// forced-post header, not the program: the 133 471 move lines are the ones `a8d8ebdffec89e08` was
// taken over, and the 25 extra lines were `POSTED OVER A FAILED CHECK` plus 24 of the 501
// `collision` findings `cam.verify` raised against `plan-5-bore`. Each Ø3.4 bore enters with
// `G1 X… Z-25.300` on T1's 17 mm flute — the flute's bottom is 17 mm below the tip, so the shank
// stands from Z −8.30 mm there, which is exactly the height those findings named — and the check
// was judging the shank against the column **before that move was swept**: the flutes cut that
// column and the shank then follows them into their own hole, so all 501 were false. `cam_verify`
// now reads what a cell holds after the move's own cutter has passed it (inside the flute disc,
// `off2 ≤ r²`, that is the tip's Z and not the column it arrived through); the findings are gone,
// the program posts with no failure header, and the pin is `a8d8ebdffec89e08` again with the same
// simulation.
//
// **Re-exported from an empty scratch directory on 2026-11-06 to check that**: 2 637 920 bytes,
// 134 443 lines of which 133 471 are moves and 972 are `( … )` comments, no `POSTED OVER A FAILED
// CHECK`, checksum `a8d8ebdffec89e08`, and the header rows name the 17.00 mm rough on T1
// (`plan-6-pocket`) and its T2 finish (`plan-6-pocket-finish`) — the shape measured above, not the
// old 26.00 mm single pass on the long flute. A genuine move of this pin must still be a numbered
// move: state which row changed, which block moved and why.
// **Re-recorded on 2026-11-06** (program `a8d8ebdffec89e08` → `3189d1f0202d6438`, sim unchanged at
// `7fc47a85651c1e79`) when the level boundary stopped lifting: `PathBuilder::reenter` used to lift
// to `safe_z` and plunge back down whenever it was called, even when the cutter was already standing
// on the arrival point — which is every closed contour, because a lap ends where it started. The
// program loses one `G0 Z<safe>` + `G1 Z<floor>` pair at each closed-loop level boundary and nothing
// else: the simulation checksum did not move, so no cell of material changed hands. The same change
// measured on the r43a blank job (`~/3d-design/r43a-blank`, 4 passes) removed 6 moves — three lifts
// and three plunges, all at one X/Y — with the posted cut curve identical to the last decimal.
// The shape this pin states is the same: same rows, same cuts, no air.
//
// **Re-recorded again on 2026-11-07** (program `3189d1f0202d6438` → `e79aedbd14ba13fa`, sim
// unchanged at `7fc47a85651c1e79`) for two changes it can name separately, neither of which moves a
// Z word:
//
// * the 18 per-operation banners now quote the rack, `( face-1 face :: tool T1, "Spiral O
//   3.175*17mm" · flat · Ø3.175 · 1 fl · flute 17 · 15000 rpm )` instead of `… tool T1, 3.175 mm
//   flat, 1 flutes, 15000 rpm )` (t_dd866b17, the posted header naming its cutter and reach).
//   Comment text only: the 133 470 move lines under those banners did not move for it;
// * `fit_arcs` now ends a ring that closes on its own start **on** the sampled point it began from
//   rather than on the fitted circle's parameterisation (t_2437b5b6, the tab-bridge round trip), so
//   each of this program's 18 arcs is sampled with 1–2 fewer chords at the same 0.003 mm
//   tolerance — 45→44, 68→67, 85→84, 100→98, 112→110, 123→121, 133→132, 139→137 — and the file
//   loses 31 move lines.
//
// What did **not** move, measured by diffing the pinned bytes against the posted ones: the nine
// operations and their order, every Z word (889 of them, the same sequence), the 972 comment lines
// (18 of them reworded, none added or dropped), and the simulation checksum. Same rows, same
// depths, same material: the chords simply sit on the same arcs a little more coarsely.
// **Re-recorded again on 2026-11-07 by t_0571e22f** (program `2cbcc8501283f927`, sim
// `590ee8d256bf6e0c`) for the level pockets that now sweep the mouths of the holes through them
// (`level_region`): the eight Ø3.4 bores are measured from the shelf they break out of instead of
// from the blank's top, so `plan-5-bore` stops trailing the program and sits with the level holes it
// belongs to — on T1, cutting 9.20 mm of wall, instead of last on T2 — and the level pockets' own
// moves cross the mouths the pillars used to stand on. The simulation checksum moves with it, which
// is the point: material the rows used to leave is now taken.
//
// Half of the program's move is not this card's. Reverting only the mouth classification
// (`level_region` back to `face.region`) still gives `8f450cc7956590e3` with the sim unchanged at
// `7fc47a85651c1e79` — a program-only drift already present in that day's 20:13 log, so it was owed
// before this card started: same rows, same cuts, different bytes. What this card moved on top of
// that is named above; what it did not touch is stated here rather than hidden in a new number.
// **Re-recorded on 2026-11-21 by t_53f95d89, and the basis of the number changed with it.** The
// pin used to be a checksum of the whole posted file, whose preamble carries the build hash, the
// per-open document identity (`… document 65a52e151cc78835-2`), the revision's save clock and the
// export stamp: three runs of this one unchanged test on one tree answered three program digests
// with one simulation digest, and no amount of care in re-pinning could make a moving number mean
// anything. It is now hashed from the program's own banner (`program_body`), as the pinned E13g job
// in `cam_tests.rs` does. Consequently the previous pair here — whole-file digests of an older
// tree — is not comparable in kind with this one; this record does not claim the new number is a
// directional move of the old.
//
// **What the program says now, measured from the posted file the pin is taken from** (17 rows,
// 231 583 `G0`/`G1` move lines, 5 164 922 bytes): 9 of the 17 rows are `*-through` —
// columns cut from this side through openings whose mouths this setup's face does not carry
// (`Target::Through`, t_b4be9a31) — and the Ø26.6 opening itself is the first of them, at 25.30 mm
// below the blank's top: 0.20 mm past the part's own underside. It used to be a T1 rough with a T2
// finish stopping on that wall's underside at 17.00 mm, so this row alone now takes the 554 mm²
// column's last 8.3 mm; the other eight columns are material the old plan left standing outright.
// Measured, not assumed: with `SC_CAM_NO_MOUTH_FLOOR=1` — the escape hatch for the face-loop mouth
// adjudication (t_468871db) — this program answers the same two digests, so this row is the
// certified through-opening's, not that reading's.
//
// **The simulation moved with it** (the pinned sim below is not the one the old pair carried), and
// that is what the through rows are for rather than a mystery: material that no earlier row of this
// setup cut is now cut from this side. Several changes landed between the old pair and this tree —
// the through columns (t_b4be9a31), the level fingers (t_648b7d87) and the release ring snapped onto
// the part's boundary (t_e0c65216) — and this record does not carve the move up between them,
// because the old numbers were taken over a whole-file text that has since been superseded and
// cannot be decomposed. What it does state is the shape the number is taken from, above, and that
// the number is stable: four consecutive runs of one built test binary answer the same program and
// simulation digests.
//
// **The column row, measured by taking it out** (t_802a510a). Removing `plan-15-through` from the
// accepted job and posting the same design again gives `a9947da71fe84219` against the pin's
// `aeff98e57ffa157a` — `15,229` move lines and `298,507` bytes fewer over
// `16` posted blocks instead of `17` — and `cam.verify` on that
// program reports MISSED_MATERIAL with `1` place, `5,781` cells: “the design has no
// material here at all — a hole through the part down to z = -17.00 mm, its own underside at the
// hole's rim — but 0.90 mm of stock is still standing over it”. So this row is not a cutter
// spending flute in air: it is the one row that takes the stock column out of a hole the part
// leaves open, and the 16.500 mm its STEP gives the bore is the spigot wall round the hole rather
// than a floor under it (measured with `313` vertical rays across the mouth's disc, none of
// which meets the part).
const E13G_PROGRAM: &str = "af7916faf48e8735";
const E13G_SIM: &str = "c1a83a78cee3023e";



/// **A skip an operator cannot see after reopening the file is a check nobody runs.**
///
/// The plan names the features it could not cut, and `cam.plan.accept` is the one command that
/// writes that list into the job — so the file carries it, and reopening the design still says
/// what the program is not. The list is per setup: a two-sided job planning the other side must
/// not erase what this side's program still cannot cut.
#[test]
fn the_features_a_plan_could_not_cut_are_saved_with_the_job_and_survive_a_reopen() {
    let dir = scratch("skips-saved");
    let path = dir.join("skips.solidcraft");
    let mut s = jobbed_plate();
    let proposal = plan(&mut s);
    let named = proposal["skipped"].as_array().expect("the plan names what it cannot cut");
    assert_eq!(named.len(), 1, "the one hole no bit fits is named: {proposal}");
    assert_eq!(named[0]["setup"].as_u64(), Some(0), "and it belongs to side A's program: {proposal}");

    run(&mut s, "cam.plan.accept", json!({}));
    let accepted = run(&mut s, "cam.job", json!({}));
    let saved = accepted["job"]["skipped"].as_array().expect("the job carries the list");
    assert_eq!(saved.len(), 1, "the accept saved what the plan named: {accepted}");
    assert_eq!(saved[0]["feature"], named[0]["feature"], "the same feature, word for word");
    assert_eq!(saved[0]["why"], named[0]["why"], "with the planner's reason");
    assert_eq!(saved[0]["setup"].as_u64(), Some(0), "against the setup it was planned for");

    // **Through the file and back.** A reopened design that lost the list would post the same
    // fragment with nothing on screen saying so.
    run(&mut s, "file.save", json!({ "path": path.to_string_lossy() }));
    let mut back = Session::default();
    run(&mut back, "doc.open", json!({ "path": path.to_string_lossy() }));
    let reopened = run(&mut back, "cam.job", json!({}));
    let again = reopened["job"]["skipped"].as_array().expect("the list survived the file");
    assert_eq!(again.len(), 1, "the reopened job still says what its program is not: {reopened}");
    assert_eq!(again[0]["feature"], named[0]["feature"], "word for word, after the round trip");

    // An edit that changes the program spends the list: it was a claim about that program. Dropping
    // the facing pass changes what the program covers, so the list it named is no longer about it.
    run(&mut back, "cam.toolpath.remove", json!({ "index": 0 }));
    let changed = run(&mut back, "cam.job", json!({}));
    assert_eq!(
        changed["job"]["skipped"].as_array().map(Vec::len),
        Some(0),
        "a different program is a different question, and the old list is not an answer to it: {}",
        changed["job"]["skipped"]
    );
}

/// **The verdict is a statement about the part, not a fraction of the blank.**
///
/// The miniature of the E13g job: a plate with a pocket, a hole a mounted drill matches and one it
/// does not. The plan cuts five of the six features, and the played-out field still has the Ø3.4
/// hole standing — so the end of this program is **not** the part, and the check says so, names
/// the place, and gives it a footprint a viewport can draw.
#[test]
fn the_played_out_field_of_a_fragment_is_judged_incomplete_and_the_place_is_named() {
    let mut s = jobbed_plate();
    plan(&mut s);
    run(&mut s, "cam.plan.accept", json!({}));
    let check = run(&mut s, "cam.sim.check", json!({ "cell_mm": 0.2 }));
    assert_eq!(check["verdict"], "incomplete", "a lid with a hole missing is not the part: {check}");
    let places = check["places"].as_array().expect("the places are listed");
    let found = check["places_found"].as_u64().expect("a count");
    assert!(found >= 1, "the hole nobody planned is a place the program never reached: {check}");
    // The hole is through the part, so the place is one the design wants void all the way down.
    assert!(
        places.iter().any(|p| p["why"].as_str().unwrap_or_default().contains("hole through the part")),
        "the uncut place is the hole, in the check's own words: {check}"
    );
    for place in places {
        let at = place["at"].as_array().expect("a position");
        assert_eq!(at.len(), 3, "{place}");
        let bounds = place["bounds"].as_array().expect("a footprint a viewport draws");
        assert_eq!(bounds.len(), 4, "{place}");
        assert!(bounds[0].as_f64() < bounds[2].as_f64(), "a box has width: {place}");
        assert!(bounds[1].as_f64() < bounds[3].as_f64(), "and height: {place}");
        assert_eq!(place["severity"], "failure", "material a program meant to cut: {place}");
    }
    // And the job's own list of what it could not plan is in the same reply: the field shows one
    // place, the plan named one feature, and both are the same hole.
    assert_eq!(check["skipped"].as_array().map(Vec::len), Some(1), "{check}");
    assert!(check["cells"].as_u64().unwrap_or(0) > 0, "cells still standing above the part: {check}");
    assert!(!check["checksum"].as_str().unwrap_or_default().is_empty(), "the field it judged: {check}");
}

/// **The honest case: a job that really finishes says complete.**
///
/// A warning that fires on everything is a warning nobody reads. A plain blank faced and
/// contoured off is the part at the end of its program — every cell the design wants void has
/// been cut — so the check must answer `complete`, with no place left standing and no warning
/// colour to draw.
#[test]
fn a_program_that_finishes_the_part_is_complete_with_no_place_left_standing() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Block"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({ "tools": rack(), "material": "aluminum_6061" }));
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    run(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 10.0 }));
    let check = run(&mut s, "cam.sim.check", json!({ "cell_mm": 0.2 }));
    assert_eq!(check["verdict"], "complete", "the faced and contoured blank is the part: {check}");
    assert_eq!(check["places_found"].as_u64(), Some(0), "nothing is left standing: {check}");
    assert_eq!(check["places"].as_array().map(Vec::len), Some(0), "{check}");
    assert_eq!(check["skipped"].as_array().map(Vec::len), Some(0), "nothing was skipped: {check}");
    assert!(check["unknown"].as_array().is_some_and(Vec::is_empty), "and the check could judge it: {check}");
    assert!(check["seconds"].as_f64().unwrap_or(0.0) > 0.0, "it swept a program: {check}");
}

// ---------------------------------------------------------------------------------------------
// The run order: one block per cutter, proved safe, and the operator's own order left alone.
//
// Austin's rule, and it is a rule about the machine rather than the clock: "no point changing
// tools if you don't need to. More chance of a programing or hardware hiccup." Every ATC call is
// a chance to seat the wrong tool, run a stale length offset, drop a pull-stud or trip the
// carousel, so the program is grouped by cutter — and grouped *safely*, held cell by cell to the
// material every row was planned to meet.
// ---------------------------------------------------------------------------------------------

/// An 80 x 80 x 10 block with a job on its top face and the rack mounted — a blank whose whole
/// top is material, so a test can put pockets anywhere on it without arguing with a hole.
fn plain_block() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Block"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(&mut s, "cam.job.create", json!({ "tools": rack(), "material": "aluminum_6061" }));
    s
}

/// The job's operations as `(id, tool)` pairs, in run order.
fn job_rows(s: &mut Session) -> Vec<(String, i64)> {
    let job = run(s, "cam.job", json!({}));
    job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .map(|o| (o["id"].as_str().unwrap_or_default().to_string(), o["slot"].as_i64().unwrap_or_default()))
        .collect()
}

/// One pocket over a square of the blank, `size` mm a side, at `(x, y)` in the stock frame.
fn add_square(s: &mut Session, x: f64, y: f64, size: f64, tool: i64, depth: f64) {
    let poly = json!([[x, y], [x + size, y], [x + size, y + size], [x, y + size]]);
    run(s, "cam.toolpath.add", json!({
        "op": "pocket", "depth": depth, "tool": tool, "region": { "polygon": poly }
    }));
}

#[test]
fn the_run_order_is_grouped_one_block_per_cutter_and_the_job_says_what_it_saved() {
    let mut s = plain_block();
    // Five pockets on five squares, alternating the two mills — T3, T1, T3, T1, T3: four tool
    // changes for no reason other than the order the rows were added in.
    for (i, (x, y)) in [(-36.0, -36.0), (-18.0, -36.0), (0.0, -36.0), (18.0, -36.0), (-36.0, -18.0)].into_iter().enumerate() {
        let tool = if i % 2 == 0 { 3 } else { 1 };
        add_square(&mut s, x, y, 18.0, tool, 2.0 + i as f64 * 0.1);
    }
    let before = job_rows(&mut s);
    assert_eq!(before.iter().map(|r| r.1).collect::<Vec<_>>(), [3, 1, 3, 1, 3], "the rows as added: {before:?}");
    let numbers = |s: &mut Session| -> Vec<(String, f64, f64)> {
        let job = run(s, "cam.job", json!({}));
        job["job"]["operations"]
            .as_array()
            .expect("operations")
            .iter()
            .map(|o| {
                (
                    o["id"].as_str().unwrap_or_default().to_string(),
                    o["cut"]["stepdown"].as_f64().unwrap_or(0.0),
                    o["min_z"].as_f64().unwrap_or(0.0),
                )
            })
            .collect()
    };
    let was = numbers(&mut s);
    assert_eq!(run(&mut s, "cam.job", json!({}))["job"]["totals"]["tool_changes"], 4, "four changes, as the program runs");

    // **A reading moves nothing**, and says what the pass would cost either way.
    let read = run(&mut s, "cam.order", json!({}));
    assert_eq!(read["order"]["changes_before"], 4, "{read}");
    assert_eq!(read["order"]["changes_after"], 1, "one block per cutter is one change: {read}");
    assert_eq!(read["order"]["moved"], true, "{read}");
    assert_eq!(job_rows(&mut s), before, "a reading is a reading: nothing in the job moved");
    assert!(read["order"]["words"].as_str().unwrap_or_default().contains("tool change"), "it says what it did: {read}");

    // **Applying it is a permutation**: the same rows, in one block per cutter, with their own
    // numbers — nothing dropped, nothing re-planned, nothing retimed by hand.
    let applied = run(&mut s, "cam.order", json!({ "apply": true }));
    assert_eq!(applied["order"]["pinned"], false, "{applied}");
    let after = job_rows(&mut s);
    assert_eq!(after.iter().map(|r| r.1).collect::<Vec<_>>(), [3, 3, 3, 1, 1], "grouped: {after:?}");
    let mut ids_before: Vec<String> = before.iter().map(|r| r.0.clone()).collect();
    let mut ids_after: Vec<String> = after.iter().map(|r| r.0.clone()).collect();
    ids_before.sort();
    ids_after.sort();
    assert_eq!(ids_before, ids_after, "the same operations, in some order");
    assert_eq!(after.len(), before.len(), "the op count in is the op count out");
    for (id, stepdown, min_z) in numbers(&mut s) {
        let (_, was_stepdown, was_min_z) = was.iter().find(|w| w.0 == id).expect("the same operation").clone();
        assert!((stepdown - was_stepdown).abs() < 1e-9, "`{id}` cuts at its own stepdown");
        assert!((min_z - was_min_z).abs() < 1e-9, "`{id}` cuts to its own depth");
    }
    assert_eq!(run(&mut s, "cam.job", json!({}))["job"]["totals"]["tool_changes"], 1, "and the job reports one change");
}

/// **A grouping that would bury a row is refused, and the row and the surface are named.**
///
/// Three rows over the same square: T3 opens it to 4 mm, T1 takes it to 8 mm, and T3 takes the
/// floor 1 mm deeper. Grouped by cutter, the second T3 row runs *before* the T1 row that opens the
/// floor, so it would meet the blank's top and cut 9 mm where its own numbers say 1 — the exact
/// failure the card names. The pass must refuse that, leave the order alone, and say which row,
/// where, and at what height — in numbers, not only in prose.
#[test]
fn a_grouping_that_would_bury_a_row_is_refused_and_the_surface_is_named() {
    let mut s = plain_block();
    add_square(&mut s, -20.0, -20.0, 12.0, 3, 4.0);
    add_square(&mut s, -20.0, -20.0, 12.0, 1, 8.0);
    add_square(&mut s, -20.0, -20.0, 12.0, 3, 9.0);
    let before = job_rows(&mut s);
    assert_eq!(before.iter().map(|r| r.1).collect::<Vec<_>>(), [3, 1, 3], "the rows as added: {before:?}");
    let answer = run(&mut s, "cam.order", json!({ "apply": true }));
    let order = &answer["order"];
    assert_eq!(order["changes_before"], 2, "{answer}");
    assert!(order["refused"].is_object(), "the grouping is unsafe and must be refused: {answer}");
    let refused = &order["refused"];
    let id = refused["operation"].as_str().unwrap_or_default();
    assert!(!id.is_empty(), "the row that would meet different material is named: {answer}");
    // It would meet the 4 mm floor the T3 row leaves, where it was planned to cut from the 8 mm
    // floor the T1 row opens — and that T1 row is the one the grouping moved behind it.
    assert!((refused["met"].as_f64().unwrap_or(1.0) + 4.0).abs() < 1e-6, "it meets the 4 mm floor: {answer}");
    assert!((refused["planned"].as_f64().unwrap_or(0.0) + 8.0).abs() < 1e-6, "it was planned against the 8 mm floor: {answer}");
    assert_eq!(refused["opener"].as_str(), Some("pocket-2"), "the row that opens it now runs after it: {answer}");
    let words = order["words"].as_str().unwrap_or_default();
    assert!(words.contains(id), "the sentence names the operation: {words}");
    assert!(words.contains("z ="), "and the surface: {words}");
    assert_eq!(order["moved"], false, "a refusal is not a partial reorder: {answer}");
    assert_eq!(job_rows(&mut s), before, "the job's order is exactly as it was: {answer}");
}

/// **An order the operator set by hand comes back untouched, and is not second-guessed.**
///
/// `cam.toolpath.move` is a decision: the row was put where the operator wants it. A pass that
/// re-sorted it would be overruling the one person who can see the machine — so the job is left
/// alone, the reply says so, and it says nothing about a cheaper order until it is asked.
#[test]
fn an_order_the_operator_moved_by_hand_comes_back_untouched() {
    let mut s = plain_block();
    add_square(&mut s, -20.0, -20.0, 8.0, 3, 2.0);
    add_square(&mut s, 5.0, -20.0, 8.0, 1, 2.0);
    add_square(&mut s, 20.0, -20.0, 8.0, 3, 2.0);
    // Three rows, two changes: grouping them would cost one. The operator moves the last row to
    // the front, which is his call.
    run(&mut s, "cam.toolpath.move", json!({ "index": 2, "to": 0 }));
    let his = job_rows(&mut s);
    assert_eq!(his.iter().map(|r| r.1).collect::<Vec<_>>(), [3, 3, 1], "the operator's order: {his:?}");
    let answer = run(&mut s, "cam.order", json!({ "apply": true }));
    assert_eq!(answer["order"]["pinned"], true, "the order is the operator's: {answer}");
    assert_eq!(answer["order"]["moved"], false, "{answer}");
    assert_eq!(job_rows(&mut s), his, "and it came back exactly as he left it: {answer}");
    let words = answer["order"]["words"].as_str().unwrap_or_default();
    assert!(!words.contains("instead of"), "no notice about a better order unless asked: {words}");
    assert!(!words.contains("tool change"), "not even the count of what he is spending: {words}");

    // Asked, it answers — and still does not move anything.
    let asked = run(&mut s, "cam.order", json!({ "apply": true, "advice": true }));
    assert_eq!(asked["order"]["pinned"], true, "{asked}");
    assert_eq!(asked["order"]["moved"], false, "{asked}");
    assert_eq!(job_rows(&mut s), his, "advice is advice: {asked}");
    assert!(asked["order"]["words"].as_str().unwrap_or_default().contains("instead of"), "asked, it says what grouping would cost: {asked}");

    // And a plan of a job whose order is the operator's keeps it, saying so only in its own words.
    let plan = run(&mut s, "cam.plan", json!({}));
    assert_eq!(plan["order"]["pinned"], true, "the planner sees the pin too: {plan}");
    assert_eq!(job_rows(&mut s), his, "and plans into it without re-sorting it: {plan}");
}

/// **The proposal is grouped before it is offered, and says what that saved.**
///
/// The same parts, planned both ways: `order: "feature"` is the planner as it was, and the default
/// groups the rows one block per cutter. Every row keeps its cutter and its depth — the order is
/// the only difference — and the count is on the reply either way.
#[test]
fn the_proposal_is_grouped_and_reports_the_order_before_and_after() {
    let mut s = jobbed_plate();
    let feature = run(&mut s, "cam.plan", json!({ "order": "feature" }));
    let grouped = run(&mut s, "cam.plan", json!({}));
    let ids = |p: &Value| -> Vec<String> { p["ops"].as_array().expect("ops").iter().map(|o| o["id"].as_str().unwrap_or_default().to_string()).collect() };
    let mut a = ids(&feature);
    let mut b = ids(&grouped);
    a.sort();
    b.sort();
    assert_eq!(a, b, "the same operations either way");
    assert_eq!(feature["order"]["before"], feature["order"]["after"], "the feature order is untouched: {feature}");
    assert_eq!(feature["order"]["moved"], false, "{feature}");
    let before = grouped["order"]["changes_before"].as_u64().expect("a count");
    let after = grouped["order"]["changes_after"].as_u64().expect("a count");
    assert!(after <= before, "grouping never costs more changes: {grouped}");
    assert_eq!(feature["order"]["changes_before"].as_u64(), Some(before), "the same feature order, counted the same way");
    for op in grouped["ops"].as_array().expect("ops") {
        let id = op["id"].as_str().unwrap_or_default();
        let same = feature["ops"]
            .as_array()
            .expect("ops")
            .iter()
            .find(|o| o["id"] == id)
            .unwrap_or_else(|| panic!("`{id}` is in both proposals"));
        assert_eq!(op["tool"], same["tool"], "`{id}` keeps its cutter");
        assert_eq!(op["depth"], same["depth"], "`{id}` keeps its depth");
    }
    assert!(grouped["order"]["words"].as_str().unwrap_or_default().contains("tool change"), "{grouped}");
}

// ---------------------------------------------------------------------------------------------
// The flute rule is about the wall the shank can bear on, not about the depth alone.
//
// A cut past the flutes only rubs where the gorge is close enough to the cutter for the un-fluted
// shank to touch it: a Ø6 mill in a Ø26.6 cavity has 10.3 mm of radial room and nothing to rub,
// while a Ø3.175 mill in a Ø3.4 hole has 0.11 mm and no room at all. The refusals these two tests
// pin are the two halves of that one rule — the wide case must be planned, the narrow one refused
// in the words of the clearance it failed.
// ---------------------------------------------------------------------------------------------

/// A square block `height` mm tall with one round hole of `opening` mm straight through it, and a
/// job on its top face.
fn block_with_hole(height: f64, opening: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": height, "body_name": "Block"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": opening, "height": height + 10.0, "base": [40.0, 40.0, -5.0], "body_name": "Opening"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Opening"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    s
}

#[test]
fn a_narrow_hole_deeper_than_the_flute_is_still_refused_and_the_clearance_is_named() {
    // A Ø3.4 hole through 30 mm of material on the Ø3.175 mill: the cut is 13 mm past the 17 mm
    // flute with 0.11 mm between the shank and the wall, so this is a rub in both terms. It is the
    // case the wide-cavity rule must NOT have deleted.
    let mut s = block_with_hole(30.0, 3.4);
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "aluminum_6061"}),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert!(ops(&p, "bore").is_empty(), "a 30 mm Ø3.4 hole is not bored on a 17 mm flute: {p}");
    let named = p["skipped"]
        .as_array()
        .expect("skipped")
        .iter()
        .find(|x| x["feature"].as_str().unwrap_or_default().contains("Ø3.4"))
        .unwrap_or_else(|| panic!("the Ø3.4 hole is named: {p}"));
    let why = named["why"].as_str().unwrap_or_default();
    assert!(why.contains("shank would rub"), "the refusal keeps its own words: {why}");
    assert!(why.contains("0.11 mm"), "and names the clearance the rule uses: {why}");
    assert!(why.contains("17 mm flute"), "and the flute it exceeds: {why}");
    eprintln!("NARROW REFUSAL: {why}");
}

#[test]
fn a_wide_cavity_deeper_than_the_flute_is_planned_because_the_shank_has_nothing_to_rub() {
    // The same 30 mm of material, opened to Ø26.6 and cut by the Ø6 mill with its 22 mm flute:
    // (26.6 − 6) / 2 = 10.3 mm of radial room, so the shank hangs in open air and the depth is not
    // a reach. This is the E13g bore's rule in miniature.
    let mut s = block_with_hole(30.0, 26.6);
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 3, "library": "o-flute-bits/spiral-o-6-22mm-bright"}], "material": "aluminum_6061"}),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    assert!(
        !p["skipped"]
            .as_array()
            .into_iter()
            .flatten()
            .any(|x| x["feature"].as_str().unwrap_or_default().contains("Ø26.6")),
        "the wide opening is not a refusal: {p}"
    );
    let row = ops(&p, "pocket")
        .into_iter()
        .chain(ops(&p, "bore"))
        .find(|o| o["tool"] == 3)
        .unwrap_or_else(|| panic!("the Ø26.6 opening is planned on the Ø6 mill: {p}"));
    let depth = row["depth"].as_f64().unwrap_or(0.0);
    assert!(depth > 22.0, "and it is the deep one this test is about: {row}");
    assert_eq!(row["tool"], 3, "the Ø6 mill with the 22 mm flute: {row}");
    eprintln!("WIDE ROW: {}", serde_json::to_string(&row).unwrap_or_default());
}

/// **The override is the operator's to give, and it is given by name.**
///
/// Four rows, two cutters, three changes. The operator moves the last row to the front — his call,
/// and now the order is his: the pass says nothing and moves nothing. `force: true` is the one thing
/// that changes that: the grouped order is taken, and the pin is spent, because what had to be
/// respected was his hand and he has just asked for the grouping.
#[test]
fn a_pinned_order_moves_only_when_the_operator_forces_it() {
    let mut s = plain_block();
    for (i, (x, y)) in [(-36.0, -36.0), (-18.0, -36.0), (0.0, -36.0), (18.0, -36.0)].into_iter().enumerate() {
        add_square(&mut s, x, y, 18.0, if i % 2 == 0 { 3 } else { 1 }, 2.0);
    }
    run(&mut s, "cam.toolpath.move", json!({ "index": 3, "to": 0 }));
    let his = job_rows(&mut s);
    assert_eq!(his.iter().map(|r| r.1).collect::<Vec<_>>(), [1, 3, 1, 3], "the operator's order: {his:?}");

    let quiet = run(&mut s, "cam.order", json!({ "apply": true }));
    assert_eq!(quiet["order"]["pinned"], true, "{quiet}");
    // `moved` is a statement about the proposal — it says grouping has something to offer — while
    // the words and the job itself say nothing was applied.
    assert_eq!(quiet["order"]["moved"], true, "{quiet}");
    assert!(quiet["order"]["words"].as_str().unwrap_or_default().contains("nothing was moved"), "{quiet}");
    assert_eq!(job_rows(&mut s), his, "not without being asked: {quiet}");

    let forced = run(&mut s, "cam.order", json!({ "apply": true, "force": true }));
    assert_eq!(forced["order"]["pinned"], false, "the pin is spent once the grouping is taken: {forced}");
    assert_eq!(forced["order"]["moved"], true, "{forced}");
    let now = job_rows(&mut s);
    let tools: Vec<i64> = now.iter().map(|r| r.1).collect();
    let mut sorted = tools.clone();
    sorted.sort_unstable();
    let mut was: Vec<i64> = his.iter().map(|r| r.1).collect();
    was.sort_unstable();
    assert_eq!(sorted, was, "the same rows, so none was dropped to get there: {tools:?}");
    for at in 1..tools.len() {
        if tools[at] != tools[at - 1] {
            assert!(
                !tools[..at].contains(&tools[at]),
                "every cutter runs one block, and T{} runs twice: {tools:?}",
                tools[at]
            );
        }
    }
}

/// A block whose top carries a 75.2 x 75.2 boss with a 2.4 mm wide, 23 mm deep shelf cut round it,
/// and a Ø1.8 hole through that shelf — on a rack whose smallest mill is a Ø1.5 with an 8 mm flute.
///
/// The shelf is a **level** outside the machined face's boundary, so the plan enumerates it, and no
/// cutter can clear it: 2.4 mm of width leaves a Ø1.5 mill 0.45 mm of room (under the 0.5 mm this
/// build needs) at 23.50 mm deep on an 8 mm flute — a narrow deep slot, refused in its own words.
/// The hole in its floor is therefore a hole whose level was never cleared: the stock over it is
/// still the blank's top, and it cannot be bored from there.
fn shelf_level_with_a_hole_in_it() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 40, "body_name": "Block"}));
    // Four trenches round a 75.2 x 75.2 boss: a 2.4 mm wide shelf, 23 mm deep, on all four sides.
    for (i, (x, y, w, h)) in [
        (0.0, 0.0, 80.0, 2.4),
        (0.0, 77.6, 80.0, 2.4),
        (0.0, 2.4, 2.4, 75.2),
        (77.6, 2.4, 2.4, 75.2),
    ]
    .into_iter()
    .enumerate()
    {
        let trench = format!("Trench{i}");
        run(
            &mut s,
            "solid.box",
            json!({"length": w, "width": h, "height": 23, "corner": [x, y, 17.0], "body_name": trench}),
        );
        run(&mut s, "solid.combine", json!({"target": "Block", "tools": [trench], "operation": "cut"}));
    }
    // A Ø1.8 hole through the shelf: too small for any bit in the library, so it is bored with the
    // Ø1.5 mill — which cannot reach 40.50 mm down on an 8 mm flute.
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 1.8, "height": 40, "base": [1.2, 40.0, -1.0], "body_name": "Bore"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "library": "o-flute-bits/spiral-o-1-5-8mm"},
            {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
            {"number": 3, "library": "o-flute-bits/spiral-o-6-22mm-bright"}
        ], "material": "aluminum_6061"}),
    );
    s
}

#[test]
fn a_hole_in_a_level_the_plan_could_not_clear_is_measured_from_the_blank_and_the_order_is_named() {
    // Austin's rule, at the edge of the sequence: a check consults the stock the rows ahead leave.
    // When the row that would have cleared the level is refused, the stock over the hole is still
    // the blank — so the hole is measured from the blank's top, and the refusal has to say that,
    // name the surface it opens on, and name the operation that has to run first. A bare 40.50 mm
    // refusal for a 17.00 mm cut is the defect this card exists for, one row earlier.
    let mut s = shelf_level_with_a_hole_in_it();
    let p = plan(&mut s);
    let skipped = p["skipped"].as_array().expect("skipped");

    // The level: 23.50 mm below the top, 2.4 mm wide on an 8 mm flute — refused, in its own words,
    // naming the clearance the shank would fail. Not deleted, and not silently proposed either.
    let level = skipped
        .iter()
        .find(|k| k["feature"].as_str().unwrap_or_default().contains("face 11"))
        .unwrap_or_else(|| panic!("the shelf level is refused: {p}"));
    let why = level["why"].as_str().unwrap_or_default();
    assert!(why.contains("deeper than its 8.00 mm flute"), "the level names the flute it cannot reach: {why}");
    assert_eq!(why.matches("wall stands only").count(), 1, "and the clearance it failed: {why}");
    assert!(why.contains("the shank would rub"), "in the rule's own words: {why}");
    eprintln!("LEVEL REFUSAL: {why}");

    // The hole in that level's floor: refused at the depth the *blank* gives, with the surface it
    // really opens on and the cut that would be possible if the level ran first.
    let hole = skipped
        .iter()
        .find(|k| k["feature"].as_str().unwrap_or_default().contains("Ø1.8"))
        .unwrap_or_else(|| panic!("the hole is refused: {p}"));
    let why = hole["why"].as_str().unwrap_or_default();
    assert!(why.contains("40.50 mm deep"), "the refusal is the blank's depth: {why}");
    assert!(why.contains("opens on the part's surface at z = -23.50 mm"), "and names the surface it opens on: {why}");
    assert!(why.contains("still stands at z = -0.50 mm"), "and the stock that was never cleared: {why}");
    assert!(why.contains("instead of 17.00 mm from the surface it opens on"), "and the cut the level would allow: {why}");
    assert!(why.contains("clear that level before this hole"), "and the ordering that fixes it: {why}");
    eprintln!("HOLE REFUSAL: {why}");
    assert_eq!(p["skipped"].as_array().map(Vec::len), Some(2), "nothing else is refused: {p}");
}


/// **A shelf under a boss with a five-millimetre passage cut through it.**
///
/// The machined face is the boss's top at z = 28; the shelf around it is a level 8 mm below the
/// blank's top, and the two walls on that shelf stand 5 mm apart. The widest mounted mill (Ø6) can
/// clear the shelf's wide places but not that passage — it is narrower than the cutter's diameter —
/// and it is the level's own area, so `cam.verify` is right to call the material it leaves missed.
/// The next cutter down (Ø3.175) enters it.
fn shelf_with_a_narrow_passage() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 40, "height": 20, "body_name": "Block"}));
    // The boss: 20 x 20, 8 mm above the shelf. Its top is the face this setup machines.
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 8, "corner": [30, 10, 20], "body_name": "Boss"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Boss"], "operation": "join"}));
    // Two walls 5 mm apart on the shelf, and two slots that leave the passage open at both ends:
    // a corridor, not a pit — the middle of it is more than the check's two cells from any wall.
    for (name, x) in [("WestWall", 5.0), ("EastWall", 20.0)] {
        run(&mut s, "solid.box", json!({"length": 10, "width": 14, "height": 4, "corner": [x, 12, 20], "body_name": name}));
        run(&mut s, "solid.combine", json!({"target": "Block", "tools": [name], "operation": "join"}));
    }
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
            {"number": 2, "library": "o-flute-bits/spiral-o-3-175-17mm"}
        ], "material": "aluminum_6061"}),
    );
    s
}

#[test]
fn a_level_with_a_passage_narrower_than_its_cutter_gets_the_next_cutter_down_and_clears() {
    // Austin's rule for the class, not for the job: every level whose own area has a passage under
    // its row's cutter leaves a sliver, and the fix belongs to the planner. The widest place of this
    // shelf decides its rough cutter (Ø6); the 5 mm passage is narrower than that cutter, so it is
    // cleared by a second row on the next cutter down, over the same face and floor — not by a row
    // hand-added to one part.
    let mut s = shelf_with_a_narrow_passage();
    let p = plan(&mut s);
    let finisher = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["advisory"].as_str().is_some_and(|a| a.contains("no disc of its radius can enter")))
        .unwrap_or_else(|| panic!("the shelf's passage is finished by a second row: {}", serde_json::to_string(&p).unwrap_or_default()));
    let depth = finisher["depth"].as_f64().expect("a depth");
    assert_eq!(finisher["tool"], 2, "the finisher is the Ø3.175 (T2), the only cutter that enters: {finisher}");
    // It is a **second row over the same level**: the row ahead of it cuts that floor on the other
    // cutter, and nothing else at this depth is proposed twice.
    let same: Vec<&Value> = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .filter(|o| o["kind"] == "pocket" && (o["depth"].as_f64().unwrap_or(f64::NAN) - depth).abs() < 1e-6)
        .collect();
    assert_eq!(same.len(), 2, "the level is cleared by a rough row and a finisher: {}", serde_json::to_string(&same).unwrap_or_default());
    assert_ne!(same[0]["tool"], same[1]["tool"], "on two different cutters: {}", serde_json::to_string(&same).unwrap_or_default());

    // Accepted, the program is one the gate posts: nothing of the design's own material is left
    // standing anywhere on this part — the shelf's passage included, which is what the row is for.
    run(&mut s, "cam.plan.accept", json!({}));
    let verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.2, "limit": 400}));
    let failures: Vec<&Value> = verify["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "missed_material" && f["severity"] == "failure")
        .collect();
    assert!(
        failures.is_empty(),
        "the passage is cut, not left standing: {}",
        serde_json::to_string_pretty(&failures).unwrap_or_default()
    );
    eprintln!("VERDICT {} after the finisher", verify["verdict"]);
}

/// **A wide block with a narrow pad standing on it**, the E13g lid's shape in miniature.
///
/// The machined face is the pad's top, so the *face's* own outer loop — loop 1, the loop the plan
/// used to follow without looking — is the pad's 20 × 20 footprint, and the part's body carries on
/// beside it out to 80 × 40 at the block's height. A release cut walks one loop at one depth and
/// rides its cutter **outside** that loop, so a cut round loop 1 rides through the body: on the E13g
/// lid's side B exactly that put 200 gouges, 17.40 mm deep, on one row of the program
/// (t_c0d77203). The loop that releases the part is the part's silhouette.
fn pad_on_a_block() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 40, "height": 10, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 6, "corner": [30, 10, 10], "body_name": "Pad"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Pad"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
            {"number": 2, "library": "o-flute-bits/spiral-o-3-175-17mm"}
        ], "material": "hardwood"}),
    );
    s
}

#[test]
fn a_release_contour_follows_the_part_when_the_machined_face_is_a_pad_inside_it() {
    // The face's own loop lies inside the part, so a release cut round it can only cut the part.
    // The row says which ring it walks — the part's silhouette — rather than naming a face loop it
    // is deliberately not following, and it walks the ring the check judges it on.
    let mut s = pad_on_a_block();
    let p = plan(&mut s);
    let row = ops(&p, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("the release contour is proposed: {p}"));
    let reason = row["reason"].as_str().unwrap_or_default();
    assert!(reason.contains("silhouette"), "the row names the ring it walks: {row}");
    assert_eq!(row["loops"], json!([]), "and it does not claim to be a face loop: {row}");
    // The cut reaches the blank's own floor: the ring stands outside the part at every depth, so
    // nothing of the part caps it, and the pass runs the whole thickness less the 0.20 mm skin.
    let depth = row["depth"].as_f64().expect("the row states its depth");
    let blank = p["stock_size"].as_array().expect("the plan states its stock").get(2).and_then(Value::as_f64);
    let blank = blank.expect("the stock's own thickness");
    assert!(
        (depth - (blank - 0.20)).abs() < 0.05,
        "the cut goes to the blank's floor ({blank} mm less the 0.20 mm skin), not to the shallowest \
         thing it is beside: {depth} in {row}"
    );

    // Accepted, the row is what the job posts, and the ring it stored is the silhouette: 80 × 40,
    // not the pad's 20 × 20.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let cut = taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour")
        .unwrap_or_else(|| panic!("the release contour joined the job: {taken}"));
    // The row the job now holds walks a **polygon**, not a face loop: `cam.job` prints it by its
    // bounds, and they are the part's silhouette (80 × 40), not the pad's 20 × 20 footprint.
    assert_eq!(cut["region"]["kind"], "polygon", "the stored row walks a ring, not a face loop: {cut}");
    let b = cut["region"]["bounds"].as_array().unwrap_or_else(|| panic!("the stored row states its extent: {cut}"));
    let v: Vec<f64> = b.iter().filter_map(Value::as_f64).collect();
    assert_eq!(v.len(), 4, "four bounds: {cut}");
    let (x0, y0, x1, y1) = (v[0], v[1], v[2], v[3]);
    assert!(
        (x1 - x0 - 80.0).abs() < 1.0 && (y1 - y0 - 40.0).abs() < 1.0,
        "the ring is the part's silhouette (80 × 40), not the pad's 20 × 20 footprint: \
         {x0}…{x1} by {y0}…{y1} in {cut}"
    );

    // And the check agrees with the plan: no move of the pass takes part material. Before the fix
    // every move of it did, at the body's own height.
    let verify = run(&mut s, "cam.verify", json!({"cell_mm": 0.2, "limit": 400}));
    let gouges: Vec<&Value> = verify["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "gouge" && f["severity"] == "failure")
        .collect();
    assert!(
        gouges.is_empty(),
        "the pass clears the body instead of cutting it: {}",
        serde_json::to_string_pretty(&gouges).unwrap_or_default()
    );
    eprintln!("VERDICT {} for the pad's release cut", verify["verdict"]);
}

/// **A two-sided part whose machined face on *both* sides is a pad inside its own silhouette.**
///
/// Block 80 × 40 × 10 with a 20 × 10 × 6 pad standing on it at x 10..30, y 5..15, and a 24 × 12 × 4
/// pad hanging under it at x 20..44, y 8..20: side A machines the top pad's face, side B — the blank
/// turned over — machines the under pad's face, and neither face's loop is the part's outline. That
/// is the E13g lid's shape in miniature (the lid turned over for setup B stands on a 52 mm pad), and
/// both pads are off-centre in x and in y, so a target that is flipped, mirrored about the wrong line
/// or shifted by the blank's placement does not land on them by accident.
fn pad_on_both_faces() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 40, "height": 10, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 10, "height": 6, "corner": [10, 5, 10], "body_name": "Pad"}));
    run(&mut s, "solid.box", json!({"length": 24, "width": 12, "height": 4, "corner": [20, 8, -4], "body_name": "Under"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Pad", "Under"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-17mm"}
            ],
            "material": "hardwood",
            // 5.5 mm of stock round each side, 2 mm of blank over the part's top and 2 mm under its bottom.
            "stock": [91.0f64, 51.0, 24.0],
            "part_offset": [0.0f64, 0.0, 2.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    s
}

/// **The release cut on the turned blank walks the part, and the check of that pass agrees with it
/// about where the part is.**
///
/// Setup B's machined face is the 24 × 12 under pad, standing inside an 80 × 40 part with the part's
/// own material out beyond it on every side. A parting cut round that pad's own loop runs many
/// millimetres inside the part and the check refuses it — rightly; the E13g job's stored
/// `b-plan-49-contour` still does exactly that (a Ø55 ring round the turned face's 52 mm pad, 200
/// gouges, measured against the STL: every one of the 200 sites has the tool's axis over design
/// material). What this pins is that the planner now proposes the *silhouette* on the turned blank
/// too, and that the raster the check judges the pass on is the same part the ring was traced from —
/// so the pass verifies clean instead of being refused. Both setups are asserted, and the ring's
/// footprint is the part's own, never a pad's.
/// refused. Both setups are asserted, and every number is the part's own (80 × 40), never a pad's.
#[test]
fn the_release_contour_follows_the_part_on_the_turned_blank_too() {
    let mut s = pad_on_both_faces();

    // --- side A: the top pad's face -------------------------------------------------------
    let a = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let a_row = ops(&a, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("side A is offered its release cut: {a}"));
    let a_reason = a_row["reason"].as_str().unwrap_or_default();
    assert!(a_reason.contains("silhouette"), "side A's ring is the part's, not the pad's: {a_row}");
    assert_eq!(a_row["loops"], json!([]), "and it does not claim to be a face loop: {a_row}");
    let taken_a = run(&mut s, "cam.plan.accept", json!({}));
    assert_eq!(taken_a["remaining"], json!([]), "side A is one accept takes: {taken_a}");

    // --- side B: the under pad's face, on the turned blank ---------------------------------
    let b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    let b_row = ops(&b, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("the turned blank is offered its release cut too: {b}"));
    let b_reason = b_row["reason"].as_str().unwrap_or_default();
    assert!(b_reason.contains("silhouette"), "and on the turned blank the ring is the part's own: {b_row}");
    assert_eq!(b_row["loops"], json!([]), "not the turned face's pad loop: {b_row}");

    // The depth is the blank's floor less the skin on both sides: a silhouette has no part under it
    // at any depth, so nothing of the part caps the cut.
    let meta = run(&mut s, "cam.job", json!({}))["job"]["stock"].clone();
    let stock_z = meta["size"].as_array().and_then(|v| v.get(2)).and_then(Value::as_f64).expect("the stock's thickness");
    let offset_z = meta["part_offset"].as_array().and_then(|v| v.get(2)).and_then(Value::as_f64).expect("the part's offset in the blank");
    let depth = b_row["depth"].as_f64().expect("the row states its depth");
    assert!(
        (depth - (stock_z - offset_z - 0.20)).abs() < 0.05,
        "the parting cut reaches the blank's floor less its skin ({stock_z} - {offset_z} offset - 0.20), \
         not a part surface: {depth} in {b_row}"
    );

    // **One footprint, read twice.** The silhouette the turned blank is parted on is the one side A
    // was parted on — the ring's area is the part's (80 × 40 = 3200 mm², plus the trace's own cell),
    // not either pad's (20 × 10 = 200, 24 × 12 = 288).
    let a_area = a_row["area"].as_f64().unwrap_or_default();
    let b_area = b_row["area"].as_f64().unwrap_or_default();
    // The ring is the cells the part stands in, read back as a boundary and then **drawn inside
    // itself** by the cell-path compensation (a cell mask cannot place a wall closer than half its
    // cell, and the marching-squares trace railed up to a cell outside it — the fin this card
    // removed). So on this fixture the ring encloses *less* than the 3200 mm² footprint, never
    // more: measured 3163.1 mm², i.e. 36.9 mm² under, which is the ring's own 239.0 mm perimeter
    // taken off at the 0.154 mm mean inset the compensation makes (about a cell and a half of this
    // job's 0.10 mm plan map). The footprint is therefore an upper bound the ring can no longer
    // cross, and the lower bound is that inset at its deepest, two cells.
    assert!(
        (3150.0..=3200.0).contains(&a_area),
        "side A's ring encloses the part, never outside it and no more than two cells inside: \
         {a_area} mm² in {a_row}"
    );
    assert!(
        (a_area - b_area).abs() < 1.0,
        "the footprint the turned blank is judged on is the one side A was parted on \
         ({a_area} vs {b_area} mm²) — a target built for setup b is side A's footprint, not a \
         different part and not a pad's edge"
    );

    let taken_b = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken_b["accepted"].as_array().is_some_and(|a| a.iter().any(|id| id.as_str().is_some_and(|s| s.ends_with("-contour")))),
        "the release row is accepted on side B, not left standing: {taken_b}"
    );
    assert_eq!(taken_b["remaining"], json!([]), "and nothing is left unaccepted: {taken_b}");

    // Stored, it is a polygon round the part — not a face loop naming the pad — and its extent is the
    // block's 80 × 40.
    let stored = taken_b["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour" && o["setup"] == "b")
        .unwrap_or_else(|| panic!("the accepted row joined side B's program: {taken_b}"))["region"]
        .clone();
    assert_eq!(stored["kind"], json!("polygon"), "the stored row walks a ring, not a face loop: {stored}");
    let bounds: Vec<f64> = stored["bounds"].as_array().map(|b| b.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
    assert_eq!(bounds.len(), 4, "four bounds: {stored}");
    let (width, height) = (bounds[2] - bounds[0], bounds[3] - bounds[1]);
    assert!(
        (79.0..81.5).contains(&width) && (39.0..41.5).contains(&height),
        "the ring is the part's silhouette (80 × 40), not the turned pad's 24 × 12: {width} × {height} in {stored}"
    );

    // --- and the check agrees, in both setups ----------------------------------------------
    // --- the two setups part the same part, one of them turned over ------------------------
    //
    // This is the registration question the E13g refusal turned on, asked where it can be answered:
    // the ring setup a walks and the ring setup b walks are read off the *stored program*, so they are
    // both toolpath-frame geometry. A blank turned over mirrors y and leaves x where it was, so the
    // two rings must have the same extent and their centres must mirror in y about the part's own
    // centre — a raster, placement or bed-origin slip that moved the part under one of the setups
    // would show up here as a shift that survives the mirror.
    let ra = stored_ring(&taken_a, "a");
    let rb = stored_ring(&taken_b, "b");
    let (ba, bb): (Vec<f64>, Vec<f64>) = (bounds_of(&ra, &taken_a), bounds_of(&rb, &taken_b));
    for (name, a, b) in [("width", ba[2] - ba[0], bb[2] - bb[0]), ("height", ba[3] - ba[1], bb[3] - bb[1])] {
        assert!((a - b).abs() < 0.5, "the two rings are the same shape in {name}: {a} vs {b} ({ba:?} / {bb:?})");
    }
    let (cxa, cya) = ((ba[0] + ba[2]) / 2.0, (ba[1] + ba[3]) / 2.0);
    let (cxb, cyb) = ((bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0);
    assert!((cxa - cxb).abs() < 1.0, "only y is turned over, so the centres agree in x: {cxa} vs {cxb} ({ba:?} / {bb:?})");
    assert!(
        (cya + cyb).abs() < 1.0,
        "and they mirror in y about the part's own centre: {cya} vs {cyb} ({ba:?} / {bb:?}) — a ring \
         traced from a raster registered off the flip's frame would sit at the same y in both setups"
    );

    for setup in ["a", "b"] {
        let v = run(&mut s, "cam.verify", json!({"setup": setup, "cell_mm": 0.2, "limit": 400}));
        let none: Vec<Value> = Vec::new();
        let gouges: Vec<&Value> = v["findings"]
            .as_array()
            .unwrap_or(&none)
            .iter()
            .filter(|f| f["kind"] == "gouge" && f["severity"] == "failure")
            .collect();
        assert!(
            gouges.is_empty(),
            "setup {setup}'s release pass clears the part instead of cutting it — the raster and the \
             ring are one reading of one part: {}",
            serde_json::to_string_pretty(&gouges).unwrap_or_default()
        );
        assert_eq!(v["checked"]["gouge_cells"], json!(0), "no cell of setup {setup}'s program is a gouge: {}", v["checked"]);
    }
}

/// The stored region of the accepted contour row on one side of the job.
fn stored_ring(taken: &Value, side: &str) -> Value {
    taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour" && o["setup"] == side)
        .unwrap_or_else(|| panic!("side {side} has an accepted contour in the stored program: {taken}"))["region"]
        .clone()
}

/// The four bounds of a stored ring, complaining with the row when it has none.
fn bounds_of(region: &Value, taken: &Value) -> Vec<f64> {
    let bounds: Vec<f64> = region["bounds"].as_array().map(|b| b.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
    assert_eq!(bounds.len(), 4, "the ring states its bounds: {region} from {taken}");
    bounds
}

/// **The same two-pad part, with the outline asymmetric about the line the blank is turned over.**
///
/// Every fixture above is symmetric in y: a box, or a pad-on-box whose silhouette is the box. That is
/// enough to catch a ring traced in the wrong *frame* — the marquee the mirrored raster must produce —
/// but not enough to catch a ring traced from the right frame and then **judged against the wrong
/// setup's part**: turning a symmetric silhouette over lands it exactly on itself, so side A's raster
/// and side B's agree everywhere the ring passes.
///
/// So a 10 × 10 mm tab stands the full height of the block at its +y corner (x 60..70, y 34..44). The
/// silhouette is now a y-asymmetric shape: side A sees the tab at +y, the turned blank at −y, and a
/// check that reads side A's raster for a side-B ring is asking about material 20 mm away from where
/// the cut runs.
fn pad_on_both_faces_with_a_tab_on_one_corner() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 40, "height": 10, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 10, "height": 6, "corner": [10, 5, 10], "body_name": "Pad"}));
    run(&mut s, "solid.box", json!({"length": 24, "width": 12, "height": 4, "corner": [20, 8, -4], "body_name": "Under"}));
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10, "corner": [60, 34, 0], "body_name": "Tab"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Pad", "Under", "Tab"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-17mm"}
            ],
            "material": "hardwood",
            // 5.5 mm of stock round each side, 2 mm of blank over the part's top and 2 mm under its
            // bottom — the same blank as the symmetric fixture, and the tab reaches 4 mm past the
            // block into the margin, which the stock already holds.
            "stock": [91.0f64, 51.0, 24.0],
            "part_offset": [0.0f64, 0.0, 2.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    s
}

/// **A side-B row is measured against the part as side B leaves it, not the face that lay on the
/// plate.**
///
/// A plan pass builds every row it offers with no `setup` on it — the setup is stamped onto the row
/// once the pass is finished (`cam_plan::stamped`) — so a row measured through the document's
/// `spec.setup` read `0` and was checked against **side A's** part. On a symmetric part that is
/// invisible; on the E13g lid it refused the release contour of the turned blank altogether
/// (t_35a0f7de): the ring traced round the turned silhouette ran under the openings of the face that
/// is now underneath, `contour_axis_in_material` found side-A material over its axis, and the row was
/// skipped with "would cut 17.60 mm into the part" although the ring is outside the part on side B.
///
/// This is the same defect in miniature. The tab stands at +y on side A and at −y on side B, so a
/// side-B ring judged against side A's raster passes over the tab's material — with tolerance for the
/// raster (`part.edge_here` forgives one cell) it still reads as a gouge — and the row is refused.
/// With the row measured against its own setup it is offered, accepted, and verifies clean.
#[test]
fn a_release_contour_on_the_turned_blank_is_judged_against_the_turned_part() {
    let mut s = pad_on_both_faces_with_a_tab_on_one_corner();

    // --- side A: the top pad's face -------------------------------------------------------
    let a = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let a_row = ops(&a, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("side A is offered its release cut: {a}"));
    assert!(
        a_row["reason"].as_str().unwrap_or_default().contains("silhouette"),
        "side A's ring is the part's own, tab and all: {a_row}"
    );
    let taken_a = run(&mut s, "cam.plan.accept", json!({}));
    assert_eq!(taken_a["remaining"], json!([]), "side A is one accept takes: {taken_a}");

    // --- side B: the under pad's face, on the turned blank --------------------------------
    let b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    let b_row = ops(&b, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| {
            panic!(
                "the turned blank is offered its release cut, and nothing about the tab is under it: {b}"
            )
        });
    let b_reason = b_row["reason"].as_str().unwrap_or_default();
    assert!(b_reason.contains("silhouette"), "the turned blank's ring is the part's own: {b_row}");
    assert_eq!(b_row["loops"], json!([]), "not the turned face's pad loop: {b_row}");
    assert!(
        b["skipped"].as_array().is_none_or(|s| !s.iter().any(|k| k["feature"]
            .as_str()
            .unwrap_or_default()
            .contains("silhouette"))),
        "the part's own silhouette is planned, not skipped: {}",
        serde_json::to_string_pretty(&b["skipped"]).unwrap_or_default()
    );

    // The cutting number is the parting cut's, not a step's: the blank's floor less the 0.20 mm skin.
    let meta = run(&mut s, "cam.job", json!({}))["job"]["stock"].clone();
    let stock_z = meta["size"].as_array().and_then(|v| v.get(2)).and_then(Value::as_f64).expect("the stock's thickness");
    let offset_z = meta["part_offset"].as_array().and_then(|v| v.get(2)).and_then(Value::as_f64).expect("the part's offset in the blank");
    let depth = b_row["depth"].as_f64().expect("the row states its depth");
    assert!(
        (depth - (stock_z - offset_z - 0.20)).abs() < 0.05,
        "the turned blank's parting cut runs to {:.2} mm, the blank's floor less its skin — not to a \
         surface found on the face that lay on the plate: {b_row}",
        stock_z - offset_z - 0.20
    );

    let taken_b = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken_b["accepted"].as_array().is_some_and(|a| a.iter().any(|id| id.as_str().is_some_and(|s| s.ends_with("-contour")))),
        "the release row is accepted on side B, not left standing: {taken_b}"
    );
    assert_eq!(taken_b["remaining"], json!([]), "and nothing is left unaccepted: {taken_b}");

    // --- the two rings are the two silhouttes, one of them turned over --------------------
    //
    // A turned blank mirrors y and leaves x alone. This fixture's outline is asymmetric on purpose,
    // so the mirror is a real test: the rings must differ in where they sit (the tab), and their
    // centres must still mirror about the frame's own centre.
    let (ra, rb) = (stored_ring(&taken_a, "a"), stored_ring(&taken_b, "b"));
    let (ba, bb) = (bounds_of(&ra, &taken_a), bounds_of(&rb, &taken_b));
    for (name, a, b) in [("width", ba[2] - ba[0], bb[2] - bb[0]), ("height", ba[3] - ba[1], bb[3] - bb[1])] {
        assert!((a - b).abs() < 0.5, "the two rings are the same shape in {name}: {a} vs {b} ({ba:?} / {bb:?})");
    }
    let (cxa, cya) = ((ba[0] + ba[2]) / 2.0, (ba[1] + ba[3]) / 2.0);
    let (cxb, cyb) = ((bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0);
    assert!((cxa - cxb).abs() < 1.0, "only y is turned over, so the centres agree in x: {cxa} vs {cxb} ({ba:?} / {bb:?})");
    assert!(
        (cya + cyb).abs() < 1.0,
        "and they mirror in y about the frame's own centre: {cya} vs {cyb} ({ba:?} / {bb:?})"
    );
    assert!(
        cya.abs() < 1.0,
        "the ring's own box is centred in the frame, which is built on the part's: {cya} in {ba:?} / {bb:?}"
    );
    // **The tab is in the silhouette, and it is what makes the two rasters differ.** The block is
    // 40 mm across in y; the ring runs 44.4 mm — the 40 mm of block, the tab's 4 mm standing proud at
    // one end, and the cell the ring is opened out by. A fixture without the tab measures 40.4 and
    // would pass whichever setup the row was judged against, so this asserts the asymmetry the test
    // is built on rather than trusting the block's numbers.
    let height = ba[3] - ba[1];
    assert!(
        (height - 44.0).abs() < 0.8,
        "the silhouette carries the tab: 40 mm of block + 4 mm of tab in y, and not less ({height} in {ba:?})"
    );

    // --- and the check agrees, in both setups ----------------------------------------------
    for setup in ["a", "b"] {
        let v = run(&mut s, "cam.verify", json!({"setup": setup, "cell_mm": 0.2, "limit": 400}));
        let none: Vec<Value> = Vec::new();
        let gouges: Vec<&Value> = v["findings"]
            .as_array()
            .unwrap_or(&none)
            .iter()
            .filter(|f| f["kind"] == "gouge" && f["severity"] == "failure")
            .collect();
        assert!(
            gouges.is_empty(),
            "setup {setup}'s release pass clears the part instead of cutting it — the ring and the \
             raster are one reading of one part: {}",
            serde_json::to_string_pretty(&gouges).unwrap_or_default()
        );
        assert_eq!(v["checked"]["gouge_cells"], json!(0), "no cell of setup {setup}'s program is a gouge: {}", v["checked"]);
    }
}

/// **The cutter's own published chip load is a planning number, not a postmortem.** A rack row
/// states the feed the job was created with; `cam.verify` holds every operation to
/// `rpm × flutes × max_chipload`, the heaviest chip any of that cutter's own library presets ever
/// takes. The Ø3.175 mm one-flute O-flute publishes 0.1267 mm a tooth, so at 15 000 rpm it tops out
/// at 1 900 mm/min — and the pinned two-setup E13g job's 61 failing findings were every T2 row at
/// the 2 670 mm/min its rack states.
///
/// A plan must not offer a row its own post gate refuses. It holds the feed at the ceiling, and the
/// operation it builds carries the sentence that says what the rack gave and what it feeds at.
#[test]
fn a_row_is_planned_at_the_cutters_published_chip_load_and_says_so() {
    let mut s = holed_plate();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-3-175-42mm", "material": "Softwood",
                 "kind": "flat", "diameter": 3.175, "flutes": 1, "flute_length": 42.0,
                 "rpm": 15000, "feed": 2670, "plunge": 602, "stepdown": 2.0, "stepover": 1.0,
                 "name": "1/8 in single flute O-flute, 42 mm flute"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill", "material": "Softwood",
                 "name": "2.5 mm drill, 12 mm flute"}
            ],
            "material": "softwood"
        }),
    );
    let p = plan(&mut s);
    let rows: Vec<&Value> = p["ops"].as_array().expect("ops").iter().filter(|o| o["tool"] == 1).collect();
    assert!(!rows.is_empty(), "the plate is cut with the O-flute: {p}");
    for row in &rows {
        let feed = row["feed"].as_f64().unwrap_or_else(|| panic!("the row states its feed: {row}"));
        assert!(
            (feed - 1900.0).abs() < 1e-6,
            "`{}` is planned at the 1 900 mm/min its cutter publishes, not the 2 670 its rack row states: {row}",
            row["id"]
        );
    }

    // Accepted, the operation that joins the job carries the same number, and the sentence that
    // says what the rack gave it and why the number came down — where the operator reads it.
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let ops = job["job"]["operations"].as_array().expect("operations");
    let held: Vec<&Value> = ops.iter().filter(|o| o["slot"] == 1).collect();
    assert!(!held.is_empty(), "the accepted program cuts with T1: {job}");
    for op in &held {
        assert!(
            (op["cut"]["feed"].as_f64().unwrap_or(0.0) - 1900.0).abs() < 1e-6,
            "the operation cuts at the ceiling too, so the row and the program agree: {op}"
        );
        let notes: Vec<&str> = op["notes"].as_array().map(|n| n.iter().filter_map(Value::as_str).collect()).unwrap_or_default();
        assert!(
            notes.iter().any(|n| n.contains("1900") && n.contains("2670") && n.contains("0.1780") && n.contains("0.1267")),
            "`{}` says what its rack row stated and what it feeds at: {notes:?}",
            op["id"]
        );
        assert!(
            !notes.iter().any(|n| n.contains("cam.verify` would refuse") && !n.contains("tops out")),
            "the note is a sentence about this row, not a dangling warning: {notes:?}"
        );
    }
}

/// A cutter that names no library entry publishes no chip load, so there is no ceiling to hold it
/// to and the rack's own number is what cuts: nothing is rewritten and nothing is said.
#[test]
fn a_cutter_without_a_published_chip_load_is_left_exactly_as_it_was_stated() {
    let mut s = holed_plate();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "kind": "flat", "diameter": 6.0, "flutes": 1, "rpm": 12000,
                        "feed": 2930, "plunge": 615, "stepdown": 2.0, "stepover": 2.4,
                        "name": "shop-ground 6 mm flat"}],
            "material": "softwood"
        }),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let job = run(&mut s, "cam.job", json!({}));
    let op = &job["job"]["operations"][0];
    assert_eq!(
        op["cut"]["feed"].as_f64(),
        Some(2930.0),
        "a cutter with no published numbers keeps the feed its rack states, even one no mill's presets would sanction: {job}"
    );
    let notes: Vec<&str> = op["notes"].as_array().map(|n| n.iter().filter_map(Value::as_str).collect()).unwrap_or_default();
    assert!(
        !notes.iter().any(|n| n.contains("per tooth")),
        "and nothing is said about a chip load the cutter never published: {notes:?}"
    );
}


// --------------------------------------------------------------------------------------------
// The outline's accuracy, and a loop that crosses a step (t_e0c65216)
// --------------------------------------------------------------------------------------------

/// **A disc with a pad on its top**: the machined face is the pad, so the face's own loop is the
/// pad's edge and the release cut has to follow the part's **silhouette** — a Ø50 outside diameter.
///
/// This is the operator's own case in miniature: a silhouette traced off the raster used to be cut
/// about 0.14 mm outside the true edge, which left a fin on the outside diameter.
fn disc_under_a_pad() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"diameter": 50, "height": 12, "base": [0, 0, 0], "body_name": "Disc"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 26, "height": 4, "base": [0, 0, 12], "body_name": "Pad"}));
    run(&mut s, "solid.combine", json!({"target": "Disc", "tools": ["Pad"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Disc".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-17mm"}
            ],
            "material": "hardwood",
            // 5 mm of stock round the part, 4 mm of blank over its top, and the part standing on
            // the blank's own floor.
            "stock": [60.0f64, 60.0, 20.0],
            "part_offset": [0.0f64, 0.0, 4.0]
        }),
    );
    s
}

/// **The outside diameter is cut on the modelled surface, and the row says within how much.** The
/// ring is traced off the same raster the check judges the program against, snapped back onto the
/// circle it was traced from, and cut; measured against the analytic curve the operator named, the
/// worst departure is reported in mm and held to the tolerance the row itself states.
#[test]
fn the_outline_of_a_turned_diameter_is_cut_on_it_and_the_row_states_the_tolerance() {
    let mut s = disc_under_a_pad();
    let p = plan(&mut s);
    let row = ops(&p, "contour")
        .into_iter()
        .next()
        .unwrap_or_else(|| panic!("the release contour is proposed: {p}"));
    let reason = row["reason"].as_str().unwrap_or_default().to_string();
    assert!(reason.contains("silhouette"), "the row walks the part's own silhouette: {reason}");
    // **The tolerance is a stated number, on the row** — and the ring is a reconstructed curve, not
    // the cell path it was traced at.
    assert!(reason.contains("within 0.040 mm"), "the row states the tolerance it is cut to: {reason}");
    assert!(reason.contains("arc"), "the ring is reconstructed as the circle it is: {reason}");
    assert!(
        reason.contains("worst fit against the trace"),
        "the row carries the evidence the tolerance rests on: {reason}"
    );

    // Accepted, the cut is measured against the analytic curve — Ø50, so a 25.00 mm radius.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    let id = taken["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour")
        .map(|o| o["id"].as_str().unwrap_or_default().to_string())
        .unwrap_or_else(|| panic!("the release contour joined the job: {taken}"));
    let path = run(&mut s, "cam.path", json!({"chord": 0.02}));
    let floor = path["moves"]
        .as_array()
        .expect("moves")
        .iter()
        .filter(|m| m["op"] == id.as_str())
        .filter_map(|m| m["end"][2].as_f64())
        .fold(f64::INFINITY, f64::min);
    // Every cutting move of the ring at the floor it reaches: the cutter's own edge against the
    // 25.00 mm the design asks for.
    let (mut worst, mut outside) = (0.0_f64, f64::NEG_INFINITY);
    let mut measured = 0_usize;
    for m in path["moves"].as_array().expect("moves").iter().filter(|m| m["op"] == id.as_str()) {
        if m["kind"] == "rapid" {
            continue;
        }
        let z = m["end"][2].as_f64().unwrap_or(0.0);
        if (z - floor).abs() > 0.01 {
            continue;
        }
        let (x, y) = (m["end"][0].as_f64().unwrap_or(0.0), m["end"][1].as_f64().unwrap_or(0.0));
        let radius = m["radius"].as_f64().unwrap_or(0.0);
        let wall = x.hypot(y) - radius;
        worst = worst.max((wall - 25.0).abs());
        outside = outside.max(wall);
        measured += 1;
    }
    assert!(measured > 50, "the ring is measured all the way round: {measured} moves at {floor:.3} mm");
    eprintln!("OD MEASUREMENT: worst |wall - 25.000| = {worst:.4} mm over {measured} moves; furthest out {outside:.4} mm");
    assert!(
        outside <= 25.0 + 0.040,
        "the cut never stands outside the modelled surface by more than the stated tolerance — furthest out {outside:.4} mm \
         against 25.000 mm, which is the fin the operator reported"
    );
    assert!(worst <= 0.044, "the cut lands on the modelled OD within the tolerance the row states: worst {worst:.4} mm");
}

/// **A block with a step across it**: 60 × 40 × 10, with the top 4 mm taken off for x ≥ 30 — a hook
/// step the operator's flange loop crosses. Under the loop the part's surface is the plateau at
/// 10 mm (stock z = -4), the rebate floor at 6 mm (stock z = -8), and, past the part's left edge,
/// nothing at all.
fn stepped_block() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 30, "width": 40, "height": 4, "corner": [30, 0, 6], "body_name": "Rebate"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Rebate"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "hardwood",
            "stock": [70.0f64, 50.0, 14.0],
            "part_offset": [0.0f64, 0.0, 4.0]
        }),
    );
    s
}

/// **A loop that crosses the step is cut in segments, not refused.** The contour names one loop at
/// one depth, and that depth cannot be right on both sides of the step; before this card it was
/// refused outright ("finish that step on a second setup"). It is now split where it crosses, each
/// segment is cut at the depth that is right for it, and the joins are named in the row's notes so
/// the setup sheet prints them.
#[test]
fn a_loop_that_crosses_a_step_is_split_into_segments_and_the_sheet_names_the_joins() {
    let mut s = stepped_block();
    // A loop round most of the part, running 3 mm past its left edge (over blank, where nothing is
    // the part), across the plateau, and across the step into the rebate. Stock-frame millimetres:
    // the part spans x -30…30, y -20…20, and the step is at x = 0.
    let outline = json!([[ -33.0, -10.0], [20.0, -10.0], [20.0, 10.0], [-33.0, 10.0]]);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "flange", "depth": 12.0, "side": "outside", "region": {"kind": "polygon", "polygon": outline}}),
    );
    let job = run(&mut s, "cam.job", json!({}));
    let op = &job["job"]["operations"][0];
    let notes: Vec<String> = op["notes"]
        .as_array()
        .map(|a| a.iter().filter_map(Value::as_str).map(str::to_string).collect())
        .unwrap_or_default();
    let said = notes.join(" | ");
    assert!(said.contains("segments"), "the row says it is cut in segments: {said}");
    assert!(said.contains("joins at"), "the row names the joins: {said}");
    assert!(said.contains("stopping on the part's own surface"), "and where each segment stops: {said}");

    // **Posted, not merely described**: the program has the segments at their own depths.
    let path = run(&mut s, "cam.path", json!({"chord": 0.02}));
    let mut flats: Vec<i64> = path["moves"]
        .as_array()
        .expect("moves")
        .iter()
        .filter(|m| m["op"] == "flange" && m["kind"] != "rapid")
        .filter_map(|m| m["end"][2].as_f64())
        .map(|z| (z * 100.0).round() as i64)
        .collect();
    flats.sort_unstable();
    flats.dedup();
    let depth = |tenths: i64| flats.iter().any(|f| (*f - tenths).abs() <= 1);
    assert!(depth(-1200), "a segment runs to the floor that was asked for (12.00 mm): {flats:?}");
    assert!(depth(-400), "a segment stops on the plateau at 4.00 mm deep: {flats:?}");
    assert!(depth(-800), "a segment stops on the rebate floor at 8.00 mm deep: {flats:?}");

    // **On the page that goes to the machine.** The setup sheet prints the row's notes under it.
    let sheet = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let text = sheet["text"]
        .as_array()
        .map(|a| a.iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n"))
        .unwrap_or_default();
    let found = text
        .lines()
        .find(|l| l.contains("joins at"))
        .unwrap_or_else(|| panic!("the sheet names where the loop was split: {text}"));
    assert!(found.contains("each starts and"), "and the sheet carries the joins' continuity: {found}");
    assert!(text.contains("4 segments"), "the sheet says how many pieces the loop became: {text}");
    assert!(
        (1..=4).all(|i| text.contains(&format!("segment {i}"))),
        "and each segment's length and depth is printed under the row"
    );
}

/// **A step that beats the split is refused by its intersections, after the attempt.** Six grooves
/// across the block put twelve crossings under one loop, more than a cutter can be entered into;
/// the refusal says the split was attempted and names what defeated it, rather than refusing in
/// the old one-depth words.
#[test]
fn a_loop_a_split_cannot_rescue_is_refused_after_the_attempt_was_made() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Block"}));
    let mut grooves: Vec<String> = Vec::new();
    for (k, x) in [4.0_f64, 14.0, 24.0, 34.0, 44.0, 52.0].iter().enumerate() {
        let name = format!("Groove{k}");
        run(&mut s, "solid.box", json!({"length": 2, "width": 40, "height": 3, "corner": [x, 0.0, 7.0], "body_name": name}));
        grooves.push(name);
    }
    let tools: Vec<&str> = grooves.iter().map(String::as_str).collect();
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": tools, "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
            "material": "hardwood",
            "stock": [70.0f64, 50.0, 14.0],
            "part_offset": [0.0f64, 0.0, 4.0]
        }),
    );
    let outline = json!([[-33.0, -10.0], [20.0, -10.0], [20.0, 10.0], [-33.0, 10.0]]);
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "groovy", "depth": 12.0, "side": "outside", "region": {"kind": "polygon", "polygon": outline}}),
    );
    assert!(
        why.contains("was attempted and failed"),
        "the refusal says the split was tried before the loop was given up on: {why}"
    );
    assert!(
        why.contains("crosses the part's own surface"),
        "and the sentence says which intersections defeated it: {why}"
    );
    assert!(why.contains("times"), "with how many crossings there were: {why}");
}

/// **A priced row never asks for a cut its cutter's flute cannot carry** (t_801a1904, defect 3).
///
/// A row over the planning budget is *priced* from geometry and never measured, and
/// `cam.plan.accept` builds every row it takes through `plan_operation`, whose
/// `flute_depth_refusal` holds a side cut to the depth below the top of the blank and forgives only
/// a proven `column`. Priced here from the local surface, with the loop's own radial room as the
/// excuse for a wide pocket, side B of the E13g lid offered `b-plan-9-pocket` at 30.35 mm on the
/// Ø12.7 (19.05 mm of flute) and accept threw the whole plan back — a plan nobody could take.
///
/// The well below is 25 mm deep and 100 x 100 mm: deep enough that the Ø6 mill's 22 mm flute stops
/// short, wide enough that the old rule excused it, and big enough with either cutter that the row
/// is priced rather than measured.
#[test]
fn a_priced_pocket_deeper_than_its_flute_falls_through_to_a_mill_that_reaches() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 120, "width": 120, "height": 30, "body_name": "Block"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 100, "width": 100, "height": 25, "corner": [10, 10, 5], "body_name": "Well"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Well"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-42mm"}
            ],
            "material": "hardwood",
            "stock": [120.0f64, 120.0, 30.0]
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));

    // Every row that reaches below the Ø6 mill's 22 mm flute runs on the cutter that reaches: the
    // 42 mm O-flute. The old planner priced the well on T1 and left accept to refuse it.
    let deep: Vec<&Value> = p["ops"]
        .as_array()
        .map(|ops| {
            ops.iter()
                .filter(|o| o["depth"].as_f64().is_some_and(|d| d > 22.0 + 1e-6))
                .collect()
        })
        .unwrap_or_default();
    assert!(!deep.is_empty(), "the 25 mm well must be proposed: {p}");
    for row in &deep {
        assert_ne!(
            row["tool"],
            json!(1),
            "no row deeper than T1's 22 mm flute may be priced on T1: {row}"
        );
        assert_eq!(row["tool"], 2, "it belongs on the 42 mm O-flute: {row}");
    }

    // And the plan accept takes: the point of the rule is that the two readers agree.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken["accepted"].as_array().is_some_and(|a| !a.is_empty()),
        "accept takes the plan the panel offered: {taken}"
    );
    let job = run(&mut s, "cam.job", json!({}));
    let ops = job["job"]["operations"].as_array().expect("the job's operations");
    assert!(
        ops.iter().any(|o| o["slot"] == json!(2) && o["depth"].as_f64().is_some_and(|d| d > 22.0)),
        "the well joins the job on the long-flute cutter: {job}"
    );
}

/// **A loop whose middle reads through is not a through opening when the part keeps a floor in
/// it** (t_468871db).
///
/// The mouth of a recess, with a hole straight through the middle of its floor: a ray down the
/// loop's own centre meets *no material at all*, so the planner read the loop as a hole right
/// through the part and priced it at the part's own underside. The loop is not a hole — the part
/// stands inside it, a floor around the bore — and `cam.verify`, which reads the whole map rather
/// than one column, charged every move of that row as a gouge (`the cutter is 10.00 mm below the
/// part's own surface here`). On the E13g lid's carried side B the same reading offered
/// `b-plan-47-pocket` at the part's underside over a loop that keeps a seat at −28.85 mm, and with
/// `column: true` experimentally set so acceptance would take it, the check reported 242 656 gouge
/// cells on one row.
///
/// So the row must stop on the highest ground the part keeps inside the loop — the seat, not the
/// underside — which is what makes the row both takeable and safe.
#[test]
fn a_loop_with_a_floor_inside_it_is_a_pocket_and_does_not_read_as_through() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 120, "width": 120, "height": 30, "body_name": "Block"}));
    // A 100 x 100 recess, 20 mm deep: its floor is the part's own ground.
    run(
        &mut s,
        "solid.box",
        json!({"length": 100, "width": 100, "height": 25, "corner": [10, 10, 10], "body_name": "Recess"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Recess"], "operation": "cut"}));
    // A Ø12 hole straight through the middle of that floor: the loop's centre is the one place
    // with no part material in it, so a single ray down the middle sees a hole right through.
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 12, "height": 40, "base": [60.0, 60.0, -5.0], "body_name": "Bore"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Block".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-42mm"}
            ],
            "material": "hardwood",
            "stock": [120.0f64, 120.0, 30.0]
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));

    // The recess's mouth is its own loop (10 000 mm², less the bore): the row that clears it must
    // stop on the floor the part keeps at 20 mm, not on the part's underside at 30 mm.
    let row = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["area"].as_f64().is_some_and(|a| a > 9000.0))
        .unwrap_or_else(|| panic!("the recess must be proposed: {p}"));
    let depth = row["depth"].as_f64().expect("a depth");
    assert!(
        (depth - 20.0).abs() < 0.2,
        "the loop's floor stands 20 mm under the blank's top; the row must stop there and not at \
         the part's underside: {row}"
    );
    let reason = row["reason"].as_str().unwrap_or("");
    assert!(
        reason.contains("the part puts its floor"),
        "the row must read as a pocket with a floor, not as an opening with no floor of its own: {reason}"
    );

    // And the plan its own acceptance takes: the row is a wall cut on a Ø6 with a 22 mm flute, so
    // this half proves the depth is measurable as well as right.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken["accepted"].as_array().is_some_and(|a| !a.is_empty()),
        "accept takes the plan the panel offered: {taken}"
    );

    // The invariant the card is about: a row the plan offers, once accepted, never cuts into the
    // part. Before this reading the same fixture was a 30 mm deep pocket across the seat, and every
    // move of it was a gouge.
    let v = run(&mut s, "cam.verify", json!({"cell_mm": 0.2, "limit": 400}));
    assert_eq!(
        v["checked"]["gouge_moves"].as_u64().unwrap_or(u64::MAX),
        0,
        "no accepted row cuts into the part: {}",
        serde_json::to_string(&v).unwrap_or_default()
    );
}

/// **A mouth with nothing in it is a column, and the plan says so** (t_468871db).
///
/// The other half of the same reading. A square opening right through a 30 mm plate is a void at
/// every height, so a row over it cuts a column of stock and not a wall: the cutter body above the
/// flutes has air all round it, and a Ø12.7 with 19.05 mm of flute may take the whole 30 mm.
/// `cam.plan.accept` forgives exactly that cut when the row's region carries `column: true`, and
/// refuses it as a wall cut when it does not — so a plan that offers the wide cutter without the
/// flag is a plan its own acceptance throws back, and one that offers the narrow long-flute cutter
/// instead spends two hours on a hole the wide one clears in minutes.
#[test]
fn a_mouth_with_nothing_in_it_is_marked_as_a_column_its_own_accept_forgives() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 100, "height": 30, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 40, "width": 40, "height": 40, "corner": [30, 30, -5], "body_name": "Opening"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Opening"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "user/freud-04-130-straight-1-2in"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-42mm"}
            ],
            "material": "hardwood",
            "stock": [100.0f64, 100.0, 30.0]
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let row = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["area"].as_f64().is_some_and(|a| a > 1000.0))
        .unwrap_or_else(|| panic!("the opening must be proposed: {p}"));
    assert_eq!(
        row["tool"],
        json!(1),
        "the void is cleared with the widest mill that fits, whose flutes are shorter than the \
         plate — which is what the column flag is for: {row}"
    );
    assert!(
        row["reason"].as_str().unwrap_or("").contains("no floor of its own"),
        "the opening is still a through cut, not a pocket with a floor: {row}"
    );
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken["accepted"].as_array().is_some_and(|a| !a.is_empty()),
        "accept takes the row its own region marks as a column: {taken}"
    );
    let job = run(&mut s, "cam.job", json!({}));
    let ops = job["job"]["operations"].as_array().expect("the job's operations");
    assert!(
        ops.iter().any(|o| o["slot"] == json!(1) && o["depth"].as_f64().is_some_and(|d| d > 19.05)),
        "the column joined the job on the wide, short-flute cutter: {job}"
    );
    let v = run(&mut s, "cam.verify", json!({"cell_mm": 0.2, "limit": 400}));
    assert_eq!(
        v["checked"]["gouge_moves"].as_u64().unwrap_or(u64::MAX),
        0,
        "cutting a proven column does not cut into the part: {}",
        serde_json::to_string(&v).unwrap_or_default()
    );
}

/// **A plan row is a request `cam.toolpath.add` can take back whole, `column` and all — and the
/// word buys nothing on a wall** (`t_9cba40c0`).
///
/// The hand-built twin of a row has to be the same operation for a program-equality test to mean
/// anything, and two things a row states were not reachable from a request at all:
///
/// * the **face** it is about (a level pocket cuts another face of the part; the same numbers on the
///   job's own face clear it through the part), and
/// * the **column** — a through opening's mouth, a ring the machined face's loops cannot name,
///   marked `column: true` so the on-face test and the flute-depth refusal are read the way the
///   planner read them. A copy that dropped it was either refused as a boundary over air or, worse,
///   fell back to the whole face at the row's depth.
///
/// So the row now prints both, and this proves both halves: the plan's own column goes back through
/// `cam.toolpath.add` and plans the same wide, short-flute cut; and the same word over material the
/// part keeps is refused by name rather than forgiving a wall.
#[test]
fn a_rows_column_region_goes_back_through_toolpath_add_and_a_wall_does_not() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 100, "height": 30, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 40, "width": 40, "height": 40, "corner": [30, 30, -5], "body_name": "Opening"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Opening"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": [
                {"number": 1, "library": "user/freud-04-130-straight-1-2in"},
                {"number": 2, "library": "o-flute-bits/spiral-o-3-175-42mm"}
            ],
            "material": "hardwood",
            "stock": [100.0f64, 100.0, 30.0]
        }),
    );
    let p = run(&mut s, "cam.plan", json!({"alternatives": false, "auto_load": false}));
    let row = p["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "pocket" && o["region"]["column"] == json!(true))
        .unwrap_or_else(|| panic!("the opening is proposed as a column: {p}"));
    let region = row["region"].clone();
    assert!(
        region["points"].as_array().is_some_and(|pts| pts.len() >= 4),
        "the row states the mouth's own ring, so the boundary can be handed back: {row}"
    );

    // **The row's own boundary, through the command a hand-built twin uses.** The wide cutter's
    // flutes are shorter than the plate, so this only plans at all if the word carries the same
    // forgiveness the plan's row has — the certificate is re-read off the part, not believed.
    let by_hand = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "tool": row["tool"], "depth": row["depth"], "region": region}),
    );
    let added = by_hand["job"]["operations"].as_array().expect("the job's operations");
    assert_eq!(added.len(), 1, "the hand-built column joined the job: {by_hand}");
    assert_eq!(added[0]["slot"], row["tool"], "on the cutter the row names");
    let hand_id = added[0]["id"].as_str().expect("an id").to_string();
    assert!(
        added[0]["depth"].as_f64().is_some_and(|d| d > 19.05),
        "and at a depth past that cutter's flutes, which only a proven column may take: {by_hand}"
    );
    let v = run(&mut s, "cam.verify", json!({"cell_mm": 0.2, "limit": 400}));
    assert_eq!(
        v["checked"]["gouge_moves"].as_u64().unwrap_or(u64::MAX),
        0,
        "the hand-built column cuts no part: {}",
        serde_json::to_string(&v).unwrap_or_default()
    );
    // Removed again, so the plan below is the plan of a job that holds no operations.
    run(&mut s, "cam.toolpath.remove", json!({"id": hand_id}));

    // **The same word over material the part keeps is not a column.** A square well inside the
    // plate's own face stands on part material from top to bottom: the certificate finds it and the
    // add is refused, instead of the boundary riding the column's exemptions into the wall.
    let wall: Vec<[f64; 2]> = vec![[-40.0, -40.0], [-30.0, -40.0], [-30.0, -30.0], [-40.0, -30.0]];
    let said = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 30.0, "region": {"points": wall, "column": true}}),
    );
    assert!(
        said.contains("material standing inside it"),
        "a column over the part's own material is refused in the part's own words: {said}"
    );

    // And the plan itself still accepts, so this check changed nothing about the plan's own row.
    let taken = run(&mut s, "cam.plan.accept", json!({}));
    assert!(
        taken["accepted"].as_array().is_some_and(|a| !a.is_empty()),
        "accept takes the plan the panel offered: {taken}"
    );
}

/// **A pocket that names a loop is planned on that loop — not over the level's whole ground.**
///
/// The carried side reads every row through `cleared_elsewhere`: the face's ground with the mouths
/// of the holes above it filled in. That region used to replace the one a row had *named*, so a
/// pocket handed to the planner was the whole level and the path it drew was graded — correctly —
/// against the loop the row declared. On the operator's side-B plan that is `b-plan-51-pocket`: it
/// names the Ø42.2 opening's own loop (1402.632 mm²), was planned over 1395.616 mm² of the whole
/// machined face, and `cam.plan.accept` refused the row the panel had offered — "cutter at
/// (0.831, -18.432) mm, 1.582 mm from the region's boundary" (t_9fb43ca8). The guard is right and
/// stays; the plan was wrong.
///
/// Face 4 of the turned E13g body is a level 6.90 mm below the machined face and its ground carries
/// the mouths of the holes above it, which is the recorded shape in miniature. A pocket that names
/// that level's own loop must be planned on its 437.782 mm² and nowhere else.
#[test]
fn a_pocket_that_names_its_loop_is_not_planned_over_the_whole_level() {
    let (mut s, body) = e13g();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body.clone(), "index": 26},
            "tools": [
                {"number": 1, "kind": "flat", "diameter": 6.35, "shank": 6.35, "flute_length": 22.0,
                 "overall_length": 50.0, "rpm": 12000, "plunge": 300},
                {"number": 2, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 17.0,
                 "overall_length": 50.0, "rpm": 12000, "plunge": 200}
            ],
            "material": "CPVC",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
            "placements": [{}, {"flip": true}],
        }),
    );
    // **The row that used to be refused.** Before the fix `cam.toolpath.add` answered "the plan for
    // `level-4` leaves the region it was given: cutter at (1.191, 0.000) mm, 16.334 mm from the
    // region's boundary" — 34 mm of the wrong path, on a row that declared one loop.
    let added = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "level-4", "setup": 1, "face": 4, "tool": 2,
               "region": {"loops": [1]}, "depth": 9.4}),
    );
    let job = run(&mut s, "cam.job", json!({}));
    let op = job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["id"] == "level-4")
        .unwrap_or_else(|| panic!("the row joined the job: {}", added["job"]["clock"]))
        .clone();
    let region = &op["region"];
    assert_eq!(region["kind"], "loops", "the row keeps the ground it named: {op}");
    assert_eq!(region["loops"], json!([1]), "{op}");
    let area = region["area"].as_f64().expect("the region states its area");
    assert!(
        (437.0..438.5).contains(&area),
        "the row's ground is the level's own loop (437.782 mm²), not the whole face: {op}"
    );

    // **And its path stays in it.** A cutting move is one below the stock's top; where it goes is
    // what the region it named is for. Before the fix the planner drew the whole face and every
    // such move bounded the level, not this loop.
    let bounds = region["bounds"].as_array().expect("the region states its box");
    let (x0, y0) = (bounds[0].as_f64().unwrap(), bounds[1].as_f64().unwrap());
    let (x1, y1) = (bounds[2].as_f64().unwrap(), bounds[3].as_f64().unwrap());
    let path = run(&mut s, "cam.path", json!({"setup": 1}));
    let mut cutting = 0usize;
    for mv in path["moves"].as_array().expect("moves") {
        if mv["op"] != "level-4" {
            continue;
        }
        let end = mv["end"].as_array().expect("a move end");
        let (x, y, z) = (
            end[0].as_f64().unwrap(),
            end[1].as_f64().unwrap(),
            end[2].as_f64().unwrap(),
        );
        if z >= -1e-6 {
            continue;
        }
        cutting += 1;
        assert!(
            x >= x0 - 1e-6 && x <= x1 + 1e-6 && y >= y0 - 1e-6 && y <= y1 + 1e-6,
            "move {mv} cuts at ({x}, {y}) mm, outside the loop the row named ({x0}, {y0})..({x1}, {y1}): {added}"
        );
    }
    assert!(cutting > 0, "the row cuts its own level: {}", path["clock"]);
}

/// **A plate carrying a modelled part number, in the shape a real face has**: a 0.222 mm wide,
/// 0.083 mm deep groove cut 12 mm across the top. Narrower than the narrowest mill the rack can
/// stand in, shallow enough that a 60° bit's point reaches the model's own floor — the operator's
/// bracket in miniature, where the same geometry is HH-HTS-05 cut into aluminium.
fn grooved_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 6, "body_name": "Plate"}));
    // The groove's cutter reaches past the top face: a cut that ends exactly on it leaves a
    // coplanar face behind, and the face the job machines has to be the plate's own top.
    run(
        &mut s,
        "solid.box",
        json!({"length": 12, "width": 0.222, "height": 1.0, "corner": [14.0, 14.889, 5.917], "body_name": "Groove"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Groove"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

/// A Ø3.175 mm flat and a Ø3.175 mm engraving bit with a Ø0.10 mm point at 60°: the rack an
/// operator mounts for a part number, and the one the bracket is planned with.
fn groove_rack() -> Value {
    json!([
        {"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 17.0,
         "overall_length": 50.0, "rpm": 9118, "feed": 458, "plunge": 280},
        {"number": 5, "kind": "engraving", "diameter": 3.175, "shank": 3.175, "tip_angle": 60.0,
         "tip_diameter": 0.10, "flute_length": 15.439, "overall_length": 41.323, "rpm": 8310,
         "feed": 421, "plunge": 118}
    ])
}

fn grooved_job(rack: Value) -> Session {
    let mut s = grooved_plate();
    run(&mut s, "cam.job.create", json!({"tools": rack, "material": "aluminum_6061"}));
    s
}

/// **A modelled groove is engraved from the face's own loop.** The groove is geometry, not a sketch
/// somebody retyped: the planner reads its mouth off the face, states the model's own width, and
/// lets the cone's point decide the depth. Before this the loop was declined in the pocket pass's
/// words — "no cutter in the rack clears it: the widest, 3.175 mm, refuses it" — even with an
/// engraving bit mounted, and the row existed nowhere in the program.
#[test]
fn a_modelled_groove_is_engraved_from_the_face_s_own_loop() {
    let mut s = grooved_job(groove_rack());
    let plan = plan(&mut s);
    let rows = ops(&plan, "engrave");
    assert_eq!(rows.len(), 1, "one modelled groove, one engrave row: {}", plan["summary"]);
    let row = rows[0];
    let id = row["id"].as_str().expect("the row names itself").to_string();
    assert_eq!(row["loops"], json!([2]), "the row follows the face's own hole loop: {row}");
    assert_eq!(row["tool"], json!(5), "the cone in the rack cuts it: {row}");
    let words = format!("{} {}", row["reason"], row["advisory"]);
    assert!(
        words.contains("0.222 mm across"),
        "the row states the model's own width, not a number chosen for the bit: {row}"
    );
    let depth = row["depth"].as_f64().unwrap_or_else(|| panic!("the row states its depth: {row}"));
    assert!(
        (0.05..0.12).contains(&depth),
        "the depth is what a 60° point reaches in a 0.222 mm groove — 0.083 mm — not the facing allowance beneath it: {row}"
    );
    // **Nothing declines it any more**, in either vocabulary: not the pocket pass's, and not the
    // level reader's about the groove's own floor.
    let skipped = plan["skipped"].as_array().expect("skipped");
    for skip in skipped {
        let why = skip["why"].as_str().unwrap_or("");
        assert!(
            !why.contains("no cutter in the rack clears it"),
            "the groove is planned, so nothing may decline it in the pocket pass's words: {why}"
        );
        let feature = skip["feature"].as_str().unwrap_or("");
        assert!(
            !(feature.contains("modelled groove") && feature.contains("loop 2")),
            "the groove's own loop is the engraving row's, not a skip's: {feature} — {why}"
        );
    }
    // **Its floor is the row's ground, not a level of its own.** The same 0.083 mm floor used to be
    // enumerated as an unclearable level; now it is recorded as covered by the engraving's row.
    let levels = plan["levels"].as_array().expect("levels");
    let covered = levels
        .iter()
        .find(|l| l["state"] == "covered" && l["operation"].as_str() == Some(id.as_str()))
        .unwrap_or_else(|| panic!("the groove's floor is covered by `{id}`: {}", plan["levels"]));
    let why = covered["why"].as_str().unwrap_or("");
    assert!(why.contains("groove loop 2"), "the level says whose ground it is: {why}");

    // **And it is a real row**: accepted, verified and posted, not a proposal that evaporates. The
    // posted program names it and the check has nothing to say against it.
    run(&mut s, "cam.plan.accept", json!({}));
    let verify = run(&mut s, "cam.verify", json!({}));
    assert_eq!(
        verify["verdict"], "OK",
        "the accepted program verifies clean, engraving included: {}",
        verify["findings"]
    );
    let path = scratch("groove").join("groove.nc");
    run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy()}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    assert!(
        text.contains(&format!("( {id} engrave")),
        "the posted program carries the engraving row `{id}`: {}",
        text.lines().take(12).collect::<Vec<_>>().join(" / ")
    );
}

/// **A groove with no engraving bit mounted says so in the words of the bit that would cut it.**
/// The rack cannot cut a 0.222 mm groove with any mill — a disc of any mounted radius is wider than
/// the groove — so the refusal names an engraving bit with a point under the groove's half-width,
/// instead of offering a smaller end mill that would not fit either.
#[test]
fn a_groove_with_no_engraver_in_the_rack_names_the_bit_that_would_cut_it() {
    let mut s = grooved_job(json!([
        {"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 17.0,
         "overall_length": 50.0, "rpm": 9118, "feed": 458, "plunge": 280}
    ]));
    let plan = plan(&mut s);
    assert!(ops(&plan, "engrave").is_empty(), "there is no cone to engrave with: {}", plan["summary"]);
    let skipped = plan["skipped"].as_array().expect("skipped");
    let groove = skipped
        .iter()
        .find(|s| s["why"].as_str().unwrap_or("").contains("modelled groove"))
        .unwrap_or_else(|| panic!("the groove is named under `skipped`: {}", plan["summary"]));
    let why = groove["why"].as_str().unwrap_or("");
    assert!(
        why.contains("engraving bit") && why.contains("mount one"),
        "the refusal names the cutter that would do it: {why}"
    );
    assert!(
        !why.contains("the widest, ") && !why.contains("refuses it"),
        "it is a groove, not a pocket a smaller mill would rescue: {why}"
    );
}

/// **A thin modelled groove whose floor is >= 0.08 mm deep floors engraving depth at 0.08 mm**
/// so thin strokes (e.g. 0.14 mm wide on a 60° / 0.10 mm tip V-bit, where raw width-derived depth
/// would be ~0.035 mm) still cut cleanly on real stock without exceeding the modelled groove floor.
#[test]
fn a_thin_modelled_groove_floors_engraving_depth_at_0_08_mm() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 6, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 12, "width": 0.140, "height": 1.0, "corner": [14.0, 14.93, 5.90], "body_name": "ThinGroove"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["ThinGroove"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"tools": groove_rack(), "material": "aluminum_6061"}));

    let p = plan(&mut s);
    let rows = ops(&p, "engrave");
    assert_eq!(rows.len(), 1, "one thin groove, one engrave row: {}", p["summary"]);
    let depth = rows[0]["depth"].as_f64().unwrap_or(0.0);
    assert!(
        (0.079..=0.101).contains(&depth),
        "thin groove depth is floored to >= 0.08 mm and never exceeds the 0.10 mm floor: {depth} in {}",
        rows[0]
    );
}
