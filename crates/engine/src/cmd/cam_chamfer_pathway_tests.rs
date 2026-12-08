//! **The chamfer-cutter pathway, end to end** (t_6f95ac44): a chamfer bit defined on the rack and
//! above it, saved, reloaded, planned, checked and posted.
//!
//! The plate and the countersink are the CAM suite's own modelled-countersink fixture; the chamfer
//! row's tip flat and shank come out of the built-in tool library at run time. Nothing here is a
//! measurement of any real bit — the row is named TEST, and this file is why the name matters: the
//! same machinery must carry the operator's measured numbers the day they arrive.
//!
//! Three things are held:
//!
//! * **The round trip.** Every field of the cutter — the full included angle, the tip flat, both
//!   diameters, the flute and overall lengths, the slot and the hand-loaded flag — must come back
//!   from the saved container unchanged, or a number the operator measured is lost silently.
//! * **The post.** A chamfer row is drilled: `M6 T2` fetches a pocketed bit, a bare `M6 T7` plus the
//!   manual-change line is a bit above the rack, and a `hand_loaded` bit is written with no `M6` at
//!   all. Each posts without `force` and reads back clean — which is the readback's own regression:
//!   a planned approach that shared the previous operation's last point used to be taken for a move
//!   with no block, leaving the file one block ahead (t_6f95ac44), and a hand-fitted cutter used to
//!   be charged as `T0` because the file never loads it.
//! * **The check.** `cam.verify` returns `OK` with the mouth cut by the chamfer row — nothing is
//!   left standing over the countersink, and nothing is charged to another operation.

use serde_json::{Value, json};

use crate::Session;

use super::countersink_tests::{job, plate_with_a_countersink, rack};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-chamfer-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

/// The library's chamfering bit, as the numbers a row may borrow from a published tool.
fn library_chamfer() -> Value {
    let path = format!("{}/tools/makera_tools.json", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let all: Value = serde_json::from_str(&text).unwrap_or_else(|e| panic!("{path}: {e}"));
    let rows = all["tools"].as_array().expect("the library holds tools");
    rows.iter()
        .find(|t| t["id"] == json!("other-tools/chamfering-bit-1-8-shank"))
        .cloned()
        .expect("the library's chamfering bit")
}

/// The fixture's rack with its spot cutter renamed as the TEST bit: the wall's own angle and a reach
/// that takes the tip to the apex, the library's tip flat, and whichever slot the case is about.
fn test_chamfer_rack(number: i64, hand_loaded: bool) -> Value {
    let lib = library_chamfer();
    let mut tools = rack(true).as_array().cloned().expect("a rack is a list");
    for t in tools.iter_mut() {
        let is_spot = t["kind"] == json!("chamfer");
        if !is_spot {
            continue;
        }
        t["number"] = json!(number);
        t["name"] = json!("TEST chamfer - pathway proof only, NOT the operator's bit");
        t["tip_diameter"] = lib["tip_diameter"].clone();
        t["shank"] = lib["shaft"].clone();
        if hand_loaded {
            t["hand_loaded"] = json!(true);
        }
    }
    Value::Array(tools)
}

/// The one chamfer row the plan proposed, by id.
fn chamfer_row(plan: &Value) -> String {
    let rows = plan["ops"].as_array().expect("the plan proposed rows");
    let row = rows
        .iter()
        .find(|o| o["id"].as_str().is_some_and(|id| id.ends_with("-chamfer")))
        .unwrap_or_else(|| panic!("the countersink is planned with a chamfer row: {plan}"));
    row["id"].as_str().expect("an id").to_string()
}

/// The document as the saved container keeps it, read back rather than taken from the session that
/// wrote it.
fn reloaded_document(path: &str) -> solidcraft_doc::Document {
    let (doc, saved) = solidcraft_io::read_design_file(path, None::<fn(solidcraft_io::DesignPreview)>)
        .unwrap_or_else(|e| panic!("{path}: {e}"));
    let _ = saved;
    doc
}

#[test]
fn a_chamfer_bit_survives_the_save_and_the_reopen_field_for_field() {
    let mut s = plate_with_a_countersink();
    job(&mut s, test_chamfer_rack(2, false));
    let before = serde_json::to_string(&s.cam.as_ref().expect("the job").setup).expect("the job serialises");
    let path = scratch("roundtrip").join("kit.solidcraft").to_string_lossy().to_string();
    run(&mut s, "file.save_as", json!({ "path": path }));

    let doc = reloaded_document(&path);
    let saved_setup = doc.cam.as_ref().unwrap_or_else(|| panic!("{path} came back without its CAM job"));
    let tools = serde_json::to_value(&saved_setup.tools).expect("the rack serialises");
    let tools = tools.as_array().expect("a rack");
    let bit = tools
        .iter()
        .find(|t| t["kind"] == json!("chamfer"))
        .unwrap_or_else(|| panic!("the chamfer bit came back: {tools:?}"));

    // The card's list, field for field: angle, tip flat, both diameters, flute length, the slot.
    assert_eq!(bit["number"], json!(2), "the slot: {bit}");
    assert_eq!(bit["tip_angle"], json!(90.0), "the full included angle: {bit}");
    assert_eq!(bit["tip_diameter"], json!(0.1), "the tip flat: {bit}");
    assert_eq!(bit["diameter"], json!(4.0), "the cutting diameter: {bit}");
    assert_eq!(bit["shank"], json!(3.175), "the shank: {bit}");
    assert_eq!(bit["flute_length"], json!(8.0), "the usable flute: {bit}");
    assert_eq!(bit["overall_length"], json!(16.0), "the overall length: {bit}");
    assert_eq!(bit["kind"], json!("chamfer"), "the shape: {bit}");

    // And the whole saved setup — stock, cut numbers, order, everything — is the same string.
    let same = serde_json::to_string(saved_setup).expect("serialises");
    assert_eq!(before, same, "the saved job is the reloaded job, byte for byte");
}

/// The same row, in a pocket and above the rack: each posts without `force`, reads back clean, and
/// the run that fetches it is not the run that asks the operator to fit it.
#[test]
fn a_chamfer_row_posts_from_a_pocket_and_from_a_hand_change() {
    for (number, hand_loaded) in [(2_i64, false), (7_i64, false)] {
        let mut s = plate_with_a_countersink();
        job(&mut s, test_chamfer_rack(number, hand_loaded));
        let plan = run(&mut s, "cam.plan", json!({ "auto_load": false }));
        let row = chamfer_row(&plan);
        run(&mut s, "cam.plan.accept", json!({}));

        let check = run(&mut s, "cam.verify", json!({ "limit": 20 }));
        assert_eq!(check["verdict"], json!("OK"), "T{number}: the accepted plan checks clean: {check}");
        assert_eq!(check["checked"]["missed_material_places"], json!(0), "nothing is left standing: {check}");
        assert_eq!(check["checked"]["gouge_moves"], json!(0), "{check}");

        let dir = scratch(&format!("post-{number}"));
        let path = dir.join("chamfer.nc").to_string_lossy().to_string();
        let out = run(&mut s, "cam.gcode.export", json!({ "path": path }));
        assert_eq!(out["written"], json!(true), "T{number} posts with no force: {out}");
        assert_eq!(out["readback"]["round_trip"], json!(true), "the file reads back: {out}");
        assert_eq!(out["readback"]["faults"], json!([]), "T{number} reads back clean: {out}");

        let text = std::fs::read_to_string(&path).expect("the program was written");
        assert!(text.contains(&row), "the program names its chamfer row:\n{text}");
        let change = format!("M6 T{number}");
        assert!(text.lines().any(|l| l == change), "the change `{change}` is in the file:\n{text}");
        let manual = format!("( manual change: T{number}");
        if number <= 6 {
            assert!(!text.contains("manual change: T"), "a pocketed bit is not fitted by hand:\n{text}");
        } else {
            let line = text
                .lines()
                .find(|l| l.starts_with(&manual))
                .unwrap_or_else(|| panic!("T{number} is staged by hand beside its M6:\n{text}"));
            assert!(line.contains("fit it by hand"), "{line}");
        }
    }
}

/// A cutter chucked by the operator: the fetch is removed, and the readback must not then accuse
/// every move of running under `T0`.
#[test]
fn a_hand_loaded_chamfer_row_posts_no_m6_and_reads_back_clean() {
    let mut s = plate_with_a_countersink();
    job(&mut s, test_chamfer_rack(7, true));
    let plan = run(&mut s, "cam.plan", json!({ "auto_load": false }));
    chamfer_row(&plan);
    run(&mut s, "cam.plan.accept", json!({}));

    let dir = scratch("hand-loaded");
    let path = dir.join("chamfer.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({ "path": path }));
    assert_eq!(out["written"], json!(true), "a hand-loaded bit posts with no force: {out}");
    assert_eq!(out["readback"]["round_trip"], json!(true), "{out}");
    assert_eq!(out["readback"]["faults"], json!([]), "{out}");
    let text = std::fs::read_to_string(&path).expect("the program was written");
    assert_eq!(
        text.lines().filter(|l| l.starts_with("M6 T7")).count(),
        0,
        "no change to the hand-fitted cutter:\n{text}"
    );
    assert!(text.contains("( hand-loaded T7 "), "the change block says what it is:\n{text}");
}
