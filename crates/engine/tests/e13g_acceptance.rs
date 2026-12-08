//! **The operator's saved job, opened and checked — the acceptance run the cards are judged by.**
//!
//! Everything else in this crate plans a fixture it also built, so a saved job read back from a
//! `.sc` file is the one path that proves a *rebuild* is what posts: `doc.open` restores ten fields
//! per operation and no motion, and `cam.verify` then re-plans every row (`ensure_cam` →
//! `plan_setup_over`) before it sweeps anything. That is the program the operator carries to the
//! machine, and it is not the program `cam.plan` proposed.
//!
//! Ignored by default because the file is the operator's own (an e13g level-lid job, ~760 kB, not
//! in this repository). Point it at a scene and run it by hand:
//!
//! ```text
//! SC_E13G_SCENE=/Users/user/e2e-t21/oldB.sc cargo test -p solidcraft-engine \
//!     --test e13g_acceptance -- --ignored --nocapture
//! ```
//!
//! `SC_E13G_SETUP` (default `b`) picks the program, `SC_E13G_CELL` (default 0.165) the check's
//! cell — the stock cell refuses on this blank (the grid exceeds the field cap), so the cell the
//! finding was first reproduced at is the default here.
use serde_json::{json, Value};
use solidcraft_engine::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

#[test]
#[ignore = "needs the operator's saved scene; see this file's header"]
fn a_saved_job_is_rebuilt_checked_and_names_what_it_drops() {
    let Ok(path) = std::env::var("SC_E13G_SCENE") else {
        eprintln!("SC_E13G_SCENE is not set: nothing to open");
        return;
    };
    let setup = std::env::var("SC_E13G_SETUP").unwrap_or_else(|_| "b".to_string());
    let cell: f64 = std::env::var("SC_E13G_CELL").ok().and_then(|c| c.parse().ok()).unwrap_or(0.165);

    let mut s = Session::default();
    run(&mut s, "doc.open", json!({ "path": path }));

    // **What the rebuild made of the saved rows**, before the check prices anything: the operations
    // and the rows the rebuild itself refused (a level row planned through the design's ground).
    let job = run(&mut s, "cam.job", json!({}))["job"].clone();
    let rows = job["operations"].as_array().map(Vec::len).unwrap_or(0);
    let skipped: Vec<Value> = job["skipped"].as_array().cloned().unwrap_or_default();
    println!("rebuilt operations: {rows}");
    println!("skipped by the rebuild: {}", skipped.len());
    for skip in &skipped {
        println!("  - {} :: {}", skip["feature"].as_str().unwrap_or("?"), skip["why"].as_str().unwrap_or("?"));
    }

    // **And what the program cuts**, read the way the operator's post reads it.
    let check = run(&mut s, "cam.verify", json!({ "setup": setup, "cell_mm": cell, "limit": 200 }));
    let verdict = check["verdict"].as_str().unwrap_or("?").to_string();
    let findings: Vec<Value> = check["findings"].as_array().cloned().unwrap_or_default();
    let mut kinds: std::collections::BTreeMap<String, usize> = Default::default();
    for f in &findings {
        *kinds.entry(f["kind"].as_str().unwrap_or("?").to_string()).or_default() += 1;
    }
    println!("verdict: {verdict}  cell: {cell}  setup: {setup}");
    println!("findings by kind: {kinds:?}");
    println!("checked: {}", check["checked"]);
    for kind in ["gouge", "missed_material", "clamp"] {
        let of_kind: Vec<&Value> = findings.iter().filter(|f| f["kind"].as_str() == Some(kind)).collect();
        println!("--- {kind}: {} findings", of_kind.len());
        for f in of_kind.iter().take(8) {
            println!("  - {} :: {}", f["id"].as_str().or_else(|| f["feature"].as_str()).unwrap_or("?"), f["why"].as_str().unwrap_or("?"));
        }
    }
    // **Who made the gouges.** The finding carries the operation it was charged to, which is the
    // one fact a repair needs and a summary hides.
    for f in findings.iter().filter(|f| f["kind"].as_str() == Some("gouge")).take(6) {
        println!("gouge raw: op={} at={} {}", f["op"], f["at"], f["why"]);
    }
    for f in findings.iter().take(4) {
        println!("raw finding: {f}");
    }

    // **The acceptance itself:** the program this rebuild writes must not cut the design. Before
    // the rebuild settled its own program this run printed `verdict: GOUGE` with ten findings and
    // `b-plan-13-pocket` 8.10 mm under a shelf; the row is now left out by name (above) and the
    // check charges no gouge at all. Any gouge here is this card's fault coming back.
    let gouges: Vec<&Value> = findings.iter().filter(|f| f["kind"].as_str() == Some("gouge")).collect();
    assert!(
        gouges.is_empty(),
        "the rebuilt program still cuts the design: {} gouge finding(s), first {:?}",
        gouges.len(),
        gouges.first()
    );
}
