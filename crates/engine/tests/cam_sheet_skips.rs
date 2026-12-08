//! **The printed sheet names what the program leaves standing.**
//!
//! `cam.plan` records a level it only partly clears (a passage its row's cutter cannot enter, with
//! no narrower mill in the rack) in the job's `skipped` list, and `cam.job` and both panels report
//! it. The setup sheet — the page an operator carries to the machine — printed nothing about it, so
//! the one copy that travels read as a program that cuts the whole part while the screen beside it
//! said otherwise. `sheet_of` now reads `job.setup.skipped` and prints it, per side, in a block of
//! its own; this test pins that a sheet for a job with a saved skip prints the entry in `cam.job`'s
//! own words, and that a job with an empty list prints no such heading at all.
//!
//! The part is the one `cam_plan_skips.rs` uses: an 80 × 80 × 12 plate, a 40 × 40 shelf 2 mm proud
//! of its top, a **1.20 mm arm** lying on the shelf's own level and welded to its edge, and a 10 × 10
//! boss on the shelf whose top is the machined face. The shelf round the boss is a level the plan
//! has to clear, and the arm's 1.20 mm passage is narrower than the only cutter mounted (Ø3.175) —
//! so the plan clears the level and keeps that part of it standing.

use serde_json::{json, Value};
use solidcraft_engine::{Sel, Session};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn shelf_with_an_arm() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 2, "corner": [20, 20, 12], "body_name": "Shelf"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Shelf"], "operation": "join"}));
    run(&mut s, "solid.box", json!({"length": 15.0, "width": 1.2, "height": 2.0, "corner": [60, 30, 12], "body_name": "Arm"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Arm"], "operation": "join"}));
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 2, "corner": [35, 35, 14], "body_name": "Boss"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Boss"], "operation": "join"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "softwood"}));
    s
}

/// The heading both renderings print, and that an empty list must not print.
const TEXT_HEADING: &str = "WHAT THIS PROGRAM LEAVES STANDING";
const HTML_HEADING: &str = "What this program leaves standing";

/// **Whether the page carries the block heading.** The phrase also appears inside the RESIDUAL
/// promise — which cites the block by name on every page — so a substring test would find it in a
/// job with nothing to report and drive the block out of the page it belongs to. The heading is a
/// line of its own, ruled above and below, and that is what is looked for.
fn has_heading(text: &str) -> bool {
    text.lines().any(|l| l.trim() == TEXT_HEADING)
}

/// The page `cam.setup.sheet` returns, its lines joined with `\n` — unwrapped, so a heading can be
/// looked for as the line it is and a reason as the sentence the page wraps.
fn page_lines(s: &mut Session, params: Value) -> String {
    let reply = run(s, "cam.setup.sheet", params);
    reply["text"].as_array().expect("lines").iter().map(|l| l.as_str().unwrap_or("")).collect::<Vec<_>>().join("\n")
}

/// The same, for one string copied off the job: `cam.job`'s own text with its gaps squared the way
/// the page's are.
fn words(v: &str) -> String {
    v.split_whitespace().collect::<Vec<_>>().join(" ")
}

#[test]
fn a_sheet_for_a_job_with_a_saved_skip_prints_what_the_program_leaves_standing() {
    let mut s = shelf_with_an_arm();

    // **Before any plan.** The job names nothing it cannot cut, so the page prints no block and no
    // heading over an empty list — the sheet a job with nothing to report has always produced.
    let before = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let before_text = before["text"].as_array().expect("lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(before_text.contains("SETUP SHEET"), "the sheet still prints: {before_text}");
    assert!(!has_heading(&before_text), "no heading over an empty list: {before_text}");
    assert!(before["sheet"]["skipped"].is_null(), "and nothing to print: {before}");

    // A plan, and accept it, so the skip is saved with the job — the state a sheet is printed from.
    run(&mut s, "cam.plan", json!({"auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let skipped: Vec<Value> = job["skipped"].as_array().expect("the accepted job carries the list").clone();
    assert!(!skipped.is_empty(), "the level keeps material standing: {job}");

    // **The text page.** Every entry `cam.job` reports is on it: the feature and the reason, in the
    // job's own words, under a heading of their own. The page wraps long sentences, so the two are
    // looked for in the page's text with its line breaks squared away — one space per gap, which is
    // what the job's own strings have.
    let sheet = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let text = sheet["text"].as_array().expect("lines").iter().map(|l| l.as_str().unwrap_or("")).collect::<Vec<_>>().join("\n");
    let flat = words(&text);
    assert!(has_heading(&text), "the page says what the program leaves standing: {text}");
    for entry in &skipped {
        let feature = entry["feature"].as_str().expect("a feature");
        let why = entry["why"].as_str().expect("a reason");
        assert!(flat.contains(&words(feature)), "the entry `{feature}` is on the page: {text}");
        assert!(flat.contains(&words(why)), "with its reason, word for word: {text}");
    }
    // The level's own sentence survives wrapping word for word: `1.20` mm of passage, no narrower
    // mill in the rack — the planner's reason, not a paraphrase.
    assert!(flat.contains("no narrower mill in the rack"), "the planner's own reason is printed: {text}");

    // **The numbers behind each refusal, as fields.** A level's skip carries its face, the area it
    // leaves standing and its height; the page prints them on a line of their own, so an operator can
    // compare them with the part in the vice without parsing the sentence above. The expected line is
    // built from the job's own reply, never typed, so the page and the fields cannot drift unnoticed.
    let level_entry = skipped.iter().find(|e| e["kind"] == "level").unwrap_or_else(|| panic!("the level's skip is typed: {skipped:?}"));
    let face = level_entry["face"].as_u64().expect("a refused level names its face");
    let area = level_entry["area_mm2"].as_f64().expect("and the area it stands over");
    let depth = level_entry["depth_mm"].as_f64().expect("and its height");
    let expected = format!("at: face {face}, {area:.2} mm² standing, {depth:.2} mm below the top of the blank");
    assert!(flat.contains(&words(&expected)), "the page prints the refusal's numbers as fields — `{expected}` — not only in prose: {text}");

    // The reply carries the same list, so a reader that never renders the page still gets it.
    let carried: Vec<Value> = sheet["sheet"]["skipped"].as_array().expect("the sheet view carries it").clone();
    assert_eq!(carried.len(), skipped.len(), "one entry per saved skip: {carried:?}");
    assert_eq!(carried[0]["feature"], skipped[0]["feature"], "the same feature");
    assert_eq!(carried[0]["why"], skipped[0]["why"], "the same reason");
    assert_eq!(carried[0]["setup"], skipped[0]["setup"], "about the same program");

    // **The printable page** carries the same block, with the same words. The reply's `text` is the
    // fixed-width page whichever format was asked for, so the page that gets printed is written to a
    // file and read back — the sheet an operator actually holds, not the text page's twin.
    let dir = std::env::temp_dir().join(format!("solidcraft-sheet-skips-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("scratch");
    let path = dir.join("sheet.html");
    let written = run(&mut s, "cam.setup.sheet", json!({"path": path.to_string_lossy(), "format": "html"}));
    assert_eq!(written["format"], "html");
    let html = std::fs::read_to_string(&path).expect("the page was written");
    assert!(html.contains(HTML_HEADING), "the A4 page names the block: {html}");
    assert!(html.contains("no narrower mill in the rack"), "with the planner's reason: {html}");
    // Printed above the operations table, so a reader meets it before the pass list it qualifies.
    let block = html.find(HTML_HEADING).expect("the block");
    let ops = html.find("Operations, in run order").expect("the operations table");
    assert!(block < ops, "the block comes before the operations it contradicts: {block} vs {ops}");
}

/// **Per side.** A skip is a statement about one program, and a two-page sheet prints each side's
/// entries on that side's page: side A's block is not carried onto the page an operator takes to the
/// flipped fixture, and the whole-job sheet still carries both.
#[test]
fn a_two_page_sheet_prints_each_sides_standing_material_on_its_own_page() {
    let mut s = shelf_with_an_arm();
    run(&mut s, "cam.plan", json!({"auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let a_feature =
        job["skipped"].as_array().and_then(|l| l.first()).and_then(|e| e["feature"].as_str()).expect("the accepted plan saved a skip").to_string();

    // A side B: the blank turned over, which the sheet prints as a second page of its own.
    run(&mut s, "cam.job.set", json!({"placements": [{}, {"flip": true}]}));
    let two = run(&mut s, "cam.job", json!({}))["job"].clone();
    assert_eq!(two["setups"].as_array().map(Vec::len), Some(2), "the job has two sides now: {two}");
    assert!(
        two["skipped"].as_array().is_some_and(|l| !l.is_empty()),
        "and adding the second fixture does not spend side A's list — it is still a statement about A's program: {two}"
    );

    let whole = words(&page_lines(&mut s, json!({"format": "text"})));
    let a_only = words(&page_lines(&mut s, json!({"format": "text", "setup": "a"})));
    let b_raw = page_lines(&mut s, json!({"format": "text", "setup": "b"}));
    let b_only = words(&b_raw);

    assert!(a_only.contains(&words(&a_feature)), "side A's page names what A leaves standing: {a_only}");
    assert!(whole.contains(&words(&a_feature)), "and the two-page sheet carries it: {whole}");
    assert!(!b_only.contains(&words(&a_feature)), "side B's page is the other program and does not carry A's entry: {b_only}");
    assert!(!has_heading(&b_raw), "nor a heading over a list that is not this page's: {b_raw}");
}
