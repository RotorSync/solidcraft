//! The 4th axis in the post: an index move between setups, and nothing at all when the job has no
//! rotary.
//!
//! The safe rotation is Makera's own (`Carvera.cps:1838-1840`, `yAxisSafePosition`): retract Z,
//! park Y in machine coordinates clear of the chuck, then turn. These tests pin the order, because
//! an `A` word with the cutter still in the work is a crash and an `A` word at the wrong Y is a
//! crash into the chuck.

use post::{load, CarveraPost, PostProcessor};

fn render(json: &str) -> Result<String, post::PostError> {
    let job = load(json).expect("job loads");
    CarveraPost::new().render(&job)
}

/// Two indexed setups on a 40 mm blank: the shape the engine writes for a rotary job.
fn two_setups() -> String {
    r#"{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": { "post": "carvera" },
  "stock": { "size": [60.0, 40.0, 40.0], "origin": "top_center", "material": "aluminium_6061" },
  "rotary": { "axis": "A", "safe_y": -100.0, "clearance": 25.0 },
  "tools": [
    { "id": "T1", "type": "flat", "diameter": 3.175, "flutes": 2, "rpm": 12000 }
  ],
  "operations": [
    {
      "id": "op1", "type": "pocket", "tool": "T1", "a": 0.0,
      "settings": { "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [-10.0, -10.0, 5.0] },
        { "kind": "feed", "to": [-10.0, -10.0, -2.0] },
        { "kind": "feed", "to": [10.0, -10.0, -2.0] },
        { "kind": "feed", "to": [10.0, 10.0, -2.0] },
        { "kind": "feed", "to": [-10.0, 10.0, -2.0] },
        { "kind": "feed", "to": [-10.0, -10.0, -2.0] }
      ]
    },
    {
      "id": "op2", "type": "pocket", "tool": "T1", "a": 90.0,
      "settings": { "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [10.0, -10.0, 5.0] },
        { "kind": "feed", "to": [10.0, -10.0, -2.0] },
        { "kind": "feed", "to": [10.0, 10.0, -2.0] }
      ]
    }
  ],
  "meta": { "generator": "rotary test", "generated_at": "2026-11-04", "warnings": [] }
}"#
    .to_string()
}

/// The pinned 3-axis document, unchanged: no rotary means no `A` word and no safe-park move, so
/// every program posted before a rotary existed posts the same bytes.
#[test]
fn a_job_with_no_rotary_writes_no_a_word() {
    let path = format!("{}/tests/fixtures/square20.json", env!("CARGO_MANIFEST_DIR"));
    let json = std::fs::read_to_string(&path).expect("the pinned fixture");
    let g = render(&json).expect("renders");
    assert!(!g.contains("G0 A"), "no index move: {g}");
    assert!(!g.contains("G53"), "no machine-coordinate park: {g}");
    assert!(!g.contains("4th axis"), "no rotary comment: {g}");
}

/// The index move is the reference post's: retract, park **Z then Y** in machine coordinates, turn
/// A, and then start the next operation's approach from a forgotten position.
///
/// The park is two blocks because one `G53 G0 Y… Z…` is a coordinated rapid: the tool would descend
/// to the travel top while traversing toward the park Y, and whether that diagonal clears the bar
/// is a function of the work-zero offset. Z first at the XY the retract left, then Y at that
/// height — the order the firmware's own clearance move uses.
#[test]
fn the_index_turn_parks_z_then_y_before_it_turns_a() {
    let g = render(&two_setups()).expect("renders");
    let lines: Vec<&str> = g.lines().collect();
    let a0 = lines.iter().position(|l| *l == "G0 A0.000").expect("the first index is stated");
    let a90 = lines.iter().position(|l| *l == "G0 A90.000").expect("the second index is stated");
    assert!(a0 < a90, "the indices run in order: {g}");
    let park_z: Vec<usize> = lines
        .iter()
        .enumerate()
        .filter(|(_, l)| l.starts_with("G53 G0 Z"))
        .map(|(i, _)| i)
        .collect();
    let park_y: Vec<usize> = lines
        .iter()
        .enumerate()
        .filter(|(_, l)| l.starts_with("G53 G0 Y"))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(park_z.len(), 2, "one Z leg per index, including the first: {g}");
    assert_eq!(park_y.len(), 2, "one Y leg per index, including the first: {g}");
    assert_eq!(lines[park_z[0]], "G53 G0 Z-3.000", "the firmware's clearance height is written: {g}");
    assert_eq!(lines[park_y[0]], "G53 G0 Y-100.000", "the machine-Y park: {g}");
    assert_eq!(a0, park_y[0] + 1, "the Y leg immediately precedes A0: {g}");
    assert_eq!(park_z[0], park_y[0] - 1, "Z is lifted before Y is traversed: {g}");
    assert_eq!(a90, park_y[1] + 1, "the Y leg immediately precedes A90: {g}");
    assert_eq!(park_z[1], park_y[1] - 1, "Z is lifted before Y is traversed: {g}");
    assert!(a0 < park_z[1], "A0 comes before the turn to A90: {g}");
    assert!(g.contains("4th axis :: index A to A90"), "the turn says what it is: {g}");
    // One block, never a diagonal: no line moves Y and Z together.
    assert!(
        !g.lines().any(|l| l.starts_with("G53 G0 Y") && l.contains(" Z")),
        "the park is not a coordinated Y+Z rapid: {g}"
    );
}

/// The park height is the document's, not a literal. `park_z` is the firmware's own
/// `coordinate.z_clearance`, which an operator can change; a post that remembered −3 would keep
/// writing it after the machine had been told something else, and the whole reason the turn is safe
/// is that the park is the top of travel.
#[test]
fn the_park_height_comes_from_the_document_and_moves_only_that_word() {
    let default = render(&two_setups()).expect("renders");
    let other = two_setups().replace(
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0 },",
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0, \"park_z\": -2.5 },",
    );
    assert_ne!(other, two_setups(), "the fixture was edited: the test would prove nothing");
    let moved = render(&other).expect("renders");
    let (a, b): (Vec<&str>, Vec<&str>) = (default.lines().collect(), moved.lines().collect());
    assert_eq!(a.len(), b.len(), "a park height moves one word, not the program shape");
    let diff: Vec<(&str, &str)> = a.iter().zip(&b).map(|(x, y)| (*x, *y)).filter(|(x, y)| x != y).collect();
    assert_eq!(
        diff,
        vec![("G53 G0 Z-3.000", "G53 G0 Z-2.500"), ("G53 G0 Z-3.000", "G53 G0 Z-2.500")],
        "exactly the two park heights differ: {diff:?}"
    );
    assert!(moved.contains("G53 G0 Y-100.000"), "the Y park did not move: {moved}");
}

/// The turn is a real retract first: the cutter is clear of the work before the part comes round.
#[test]
fn the_index_turn_retracts_z_before_it_parks_y() {
    let g = render(&two_setups()).expect("renders");
    let lines: Vec<&str> = g.lines().collect();
    let a90 = lines.iter().position(|l| *l == "G0 A90.000").expect("the second index");
    let retract = lines[..a90]
        .iter()
        .rposition(|l| *l == "G0 Z25.000")
        .expect("a retract to the clearance above the work");
    assert!(retract < a90 - 2, "the retract is before the park, not the turn itself: {g}");
}

/// The program says on its first page that it is a rotary program and why the controller's preview
/// will come up turned: an `A` word anywhere is what makes the Carvera classify the file 4-AXIS.
#[test]
fn a_rotary_program_declares_itself_in_the_header() {
    let g = render(&two_setups()).expect("renders");
    let header: Vec<&str> = g.lines().take(12).collect();
    let line = header
        .iter()
        .find(|l| l.contains("4th axis ::"))
        .unwrap_or_else(|| panic!("no rotary declaration in the header: {header:?}"));
    assert!(line.contains("A about X"), "the axis and its direction: {line}");
    assert!(line.contains("[A0 A90]"), "every index the program turns: {line}");
    assert!(line.contains("4-AXIS"), "and why the preview comes up turned: {line}");
    assert!(line.contains("safe Y -100.000"), "the park it uses: {line}");
    // A document that names no macros — every document written before the post could carry them —
    // writes the line it always did: the header grows only when the job says which macros it means.
    assert!(!line.contains("does not switch the module on"), "no macro sentence without macros: {line}");
}

/// The program turns the axis but never switches the module on, and the sheet that says to is a
/// separate page. A file that names the macros carries the step itself, in a comment, where a
/// program on an SD card still says it after the sheet has been left behind.
#[test]
fn a_program_that_names_the_macros_says_the_module_is_switched_on_by_hand() {
    let json = two_setups().replace(
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0 },",
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0, \"check\": \"check_4th\", \"enable\": \"enable_4th\" },",
    );
    let g = render(&json).expect("renders");
    let line = g
        .lines()
        .find(|l| l.contains("4th axis ::") && l.contains("run check_4th, then enable_4th"))
        .unwrap_or_else(|| panic!("no rotary macro declaration in the header: {g}"));
    assert!(line.starts_with('('), "it is a comment and nothing runs it: {line}");
    for header_line in g.lines().filter(|l| l.starts_with('(')) {
        assert!(
            header_line.len() <= 120,
            "rotary header comment exceeded 120 bytes ({} bytes): {header_line}",
            header_line.len()
        );
    }
    let long_json = two_setups().replace(
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0 },",
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0, \"check\": \"check_fourth_axis_module_hardware_interlock_verification_macro_v2_long_name_0123456789\", \"enable\": \"enable_fourth_axis_module_power_and_homing_sequence_macro_v2_long_name_0123456789\" },",
    );
    let long_g = render(&long_json).expect("long macro names render");
    for header_line in long_g.lines().filter(|l| l.starts_with('(')) {
        assert!(
            header_line.len() <= 120,
            "long rotary macro comment exceeded 120 bytes ({} bytes): {header_line}",
            header_line.len()
        );
    }
    // And the line is a comment, not a macro the file calls: no bare `enable_4th` block anywhere.
    assert!(
        !g.lines().any(|l| l.trim() == "enable_4th" || l.trim() == "check_4th"),
        "the program does not switch the module on: {g}"
    );
}

/// An index without a rotary block is refused: the post will not guess an axis or a park height.
#[test]
fn an_index_without_a_rotary_block_is_refused() {
    let json = two_setups().replace(
        "\"rotary\": { \"axis\": \"A\", \"safe_y\": -100.0, \"clearance\": 25.0 },",
        "",
    );
    let why = load(&json).err().expect("refused").to_string();
    assert!(why.contains("no rotary block"), "{why}");
}

/// An axis that is not A, B or C is refused rather than written.
#[test]
fn a_rotary_axis_that_is_not_a_b_or_c_is_refused() {
    let json = two_setups().replace("\"axis\": \"A\"", "\"axis\": \"D\"");
    let why = load(&json).err().expect("refused").to_string();
    assert!(why.contains("not one of A, B or C"), "{why}");
}
/// When an index turn coincides with a tool change (`T2` at A180 -> `T1` at A270), the tool
/// change already lifted to `z_change` (higher than `rotary.clearance`). `index_rotation` must
/// NOT plunge back down to `rotary.clearance` before parking in machine coordinates (`G53 G0 Z-3`,
/// `G53 G0 Y-100`, `G0 A270`).
#[test]
fn tool_change_before_index_never_plunges_before_machine_park() {
    let json = r#"{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": { "post": "carvera" },
  "stock": { "size": [45.0, 19.05, 19.05], "origin": "top_center", "material": "delrin" },
  "rotary": { "axis": "A", "safe_y": -100.0, "clearance": 10.0 },
  "tools": [
    { "id": "T1", "type": "flat", "diameter": 3.175, "flutes": 1, "rpm": 12000 },
    { "id": "T2", "type": "flat", "diameter": 2.0, "flutes": 1, "rpm": 12000 }
  ],
  "operations": [
    {
      "id": "op1", "type": "pocket", "tool": "T2", "a": 180.0,
      "settings": { "feed": 600.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [0.0, 0.0, 5.0] },
        { "kind": "feed", "to": [0.0, 0.0, -2.0] },
        { "kind": "feed", "to": [5.0, 0.0, -2.0] }
      ]
    },
    {
      "id": "op2", "type": "face", "tool": "T1", "a": 270.0,
      "settings": { "feed": 800.0, "plunge": 250.0, "safe_z": 5.0, "retract_z": 10.0 },
      "segments": [
        { "kind": "rapid", "to": [0.0, 0.0, 5.0] },
        { "kind": "feed", "to": [0.0, 0.0, -2.0] },
        { "kind": "feed", "to": [5.0, 0.0, -2.0] }
      ]
    }
  ],
  "meta": { "generator": "rotary test", "generated_at": "2026-12-10", "warnings": [] }
}"#;
    let g = render(json).expect("renders");
    let lines: Vec<&str> = g.lines().collect();
    let m6 = lines.iter().position(|l| *l == "M6 T1").expect("M6 T1");
    let a270 = lines.iter().position(|l| *l == "G0 A270.000").expect("A270");
    assert!(m6 < a270, "M6 precedes A270: {g}");
    let between = &lines[m6 + 1..a270];
    assert!(
        !between.iter().any(|l| l.starts_with("G0 Z")),
        "must not emit a work-frame G0 Z plunge between M6 T1 and G0 A270: {between:?}"
    );
    assert!(between.contains(&"G53 G0 Z-3.000"), "machine Z park present: {between:?}");
    assert!(between.contains(&"G53 G0 Y-100.000"), "machine Y park present: {between:?}");
}
