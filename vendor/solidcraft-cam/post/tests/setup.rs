//! What a *job* rather than a machine asks the post to do: the spindle speed an operation runs
//! at, the height it clears the work at, and where it parks. All three are pass-throughs — the
//! post writes the number the document carries and invents none — so a document that says
//! nothing about them must still post the program it posted before they existed.

use post::{load, CarveraPost, GrblPost, PostProcessor};

/// One cutter, two operations, over a 40 x 40 x 10 blank. The operations carry whatever
/// settings the caller puts in.
fn job(settings: [&str; 2]) -> post::Toolpath {
    let json = format!(
        r#"{{
          "schema": "solidcraft-cam/toolpath/1", "units": "mm",
          "stock": {{ "size": [40, 40, 10] }},
          "tools": [ {{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }} ],
          "operations": [
            {{ "id": "op1", "type": "pocket", "tool": "T1",
               "settings": {{ "feed": 800.0, "plunge": 200.0{0} }}, "segments": [
                 {{ "kind": "feed", "to": [10, 10, -1] }},
                 {{ "kind": "rapid", "to": [16, 16, -1] }} ] }},
            {{ "id": "op2", "type": "contour", "tool": "T1",
               "settings": {{ "feed": 600.0, "plunge": 150.0{1} }}, "segments": [ {{ "kind": "feed", "to": [20, 20, -2] }} ] }}
          ]
        }}"#,
        settings[0], settings[1]
    );
    load(&json).expect("the job loads")
}

fn lines<'a>(text: &'a str, prefix: &str) -> Vec<&'a str> {
    text.lines().filter(|l| l.starts_with(prefix)).collect()
}

/// Nothing new is said when nothing new is asked: one `M3`, the tool's own speed, at the change.
#[test]
fn a_job_with_no_per_operation_speed_writes_one_spindle_line() {
    let text = CarveraPost::new().render(&job(["", ""])).expect("renders");
    assert_eq!(lines(&text, "M3 "), vec!["M3 S12000"], "{text}");
}

/// An operation that runs faster than its tool gets an `M3` of its own, before its moves and
/// after the previous operation has finished, so the spindle is never changed mid-cut.
#[test]
fn an_operation_with_its_own_speed_writes_an_m3_before_its_first_move() {
    let text = CarveraPost::new().render(&job(["", r#", "rpm": 9000"#])).expect("renders");
    assert_eq!(lines(&text, "M3 "), vec!["M3 S12000", "M3 S9000"], "{text}");
    let second = text.find("op2 contour").expect("the second operation is announced");
    let m3 = text.find("M3 S9000").expect("its speed is written");
    let first_move = text.find("G1 X40.000").expect("its first move is in the file");
    assert!(m3 > second, "the spin-up belongs to the operation, after its comment:\n{text}");
    assert!(first_move > m3, "the speed is written before the operation's first move:\n{text}");
    assert!(!text[..m3].contains("G1 X40.000"), "the move is not written before its speed");
}

/// A speed equal to the tool's own is not written twice: the tool change already started it.
#[test]
fn a_speed_the_tool_already_runs_writes_nothing() {
    let text = CarveraPost::new().render(&job(["", r#", "rpm": 12000"#])).expect("renders");
    assert_eq!(lines(&text, "M3 "), vec!["M3 S12000"], "{text}");
}

/// The GRBL post reads the same field, with its own dwell word.
#[test]
fn the_grbl_post_honours_the_same_per_operation_speed() {
    let text = GrblPost::new().render(&job(["", r#", "rpm": 9000"#])).expect("renders");
    assert_eq!(lines(&text, "M3 "), vec!["M3 S12000", "M3 S9000"], "{text}");
}

/// The operation's `safe_z` is where it flies between cuts, so a clamp is cleared inside an
/// operation as well as at a tool change.
#[test]
fn an_operations_safe_z_is_the_height_it_hops_at() {
    let text = CarveraPost::new().render(&job([r#", "safe_z": 18.0"#, r#", "safe_z": 18.0"#])).expect("renders");
    assert!(text.contains("G0 Z18.000"), "the hop goes to the operation's own height:\n{text}");
    assert!(!text.contains("G0 Z5.000"), "not to the post's default:\n{text}");
}

/// The clearance the post parks at is the job's, raised above the proven 25 mm only when the
/// job asks for more — which is exactly the clamp case.
#[test]
fn the_clearance_height_the_job_asks_for_is_where_the_program_parks() {
    let default = CarveraPost::new().render(&job(["", ""])).expect("renders");
    assert!(default.ends_with("G0 Z25.000\nM496.1\nM2\n"), "the proven park height:\n{default}");
    assert_eq!(default.matches("G0 Z25.000").count(), 2, "the approach and the park:\n{default}");

    let raised = CarveraPost::new().with_clearance_z(30.0).render(&job(["", ""])).expect("renders");
    assert!(raised.ends_with("G0 Z30.000\nM496.1\nM2\n"), "a clamp at 30 mm is cleared:\n{raised}");
    assert_eq!(raised.matches("G0 Z30.000").count(), 2, "every lift uses it, not only the park:\n{raised}");
    assert!(!raised.contains("G0 Z25.000"), "nothing stays at the proven height:\n{raised}");
}

/// Below the proven height is not a request the post can honour: it parks no lower than 25 mm.
#[test]
fn a_clearance_below_the_proven_height_is_raised_to_it() {
    let text = CarveraPost::new().with_clearance_z(3.0).render(&job(["", ""])).expect("renders");
    assert!(text.ends_with("G0 Z25.000\nM496.1\nM2\n"), "{text}");
}

/// GRBL's park is its own number, and the same pass-through moves it.
#[test]
fn the_grbl_post_parks_at_the_requested_clearance() {
    let text = GrblPost::new().with_clearance_z(32.0).render(&job(["", ""])).expect("renders");
    assert!(text.ends_with("G0 Z32.000\nM30\n"), "{text}");
}