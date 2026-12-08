//! The parts of a program that come from the *machine* rather than the job: the collet operand
//! on `M6`, added with the machine profile so the profile drives the post instead of describing
//! it (`crates/engine/src/machine.rs` builds the [`MachineStyle`] this file tests).

use post::{load, CarveraPost, GrblPost, MachineStyle, PostProcessor};

/// Makera's own collet table: S1 3 mm, S2 1/8 in, S3 4 mm, S4 6 mm, S5 1/4 in, S6 8 mm.
fn carvera_c1() -> MachineStyle {
    MachineStyle {
        collets: vec![(1, 3.0), (2, 3.175), (3, 4.0), (4, 6.0), (5, 6.35), (6, 8.0)],
        // Community 2.2.0c clamps `S` to 1..=5, so an S6 change is dropped by the firmware.
        collet_change_max: 5,
    }
}

/// Two operations with two cutters, the second on a 6 mm shank, over one stock.
fn two_tools(first_shank: f64, second_shank: f64) -> post::Toolpath {
    let json = format!(
        r#"{{
          "schema": "solidcraft-cam/toolpath/1", "units": "mm",
          "stock": {{ "size": [40, 40, 10] }},
          "tools": [
            {{ "id": "T1", "type": "flat", "diameter": 3.175, "shank": {first_shank}, "rpm": 12000 }},
            {{ "id": "T2", "type": "flat", "diameter": 6.0, "shank": {second_shank}, "rpm": 9000 }}
          ],
          "operations": [
            {{ "id": "op1", "type": "contour", "tool": "T1",
               "settings": {{ "feed": 800.0, "plunge": 200.0 }}, "segments": [ {{ "kind": "feed", "to": [10, 10, -1] }} ] }},
            {{ "id": "op2", "type": "contour", "tool": "T2",
               "settings": {{ "feed": 600.0, "plunge": 150.0 }}, "segments": [ {{ "kind": "feed", "to": [20, 20, -2] }} ] }}
          ]
        }}"#
    );
    load(&json).expect("the two-tool job loads")
}

fn m6_lines(text: &str) -> Vec<&str> {
    text.lines().filter(|l| l.starts_with("M6")).collect()
}

/// `issueColletChangeOnShankSizeChange` in Makera's own post: the collet is changed when the
/// next tool's shank needs a different one — not for the first tool, whose collet the operator
/// fits when they load the rack.
#[test]
fn a_collet_operand_is_written_only_when_the_shank_of_the_next_tool_needs_one() {
    let job = two_tools(3.175, 6.0);
    let text = CarveraPost::new().with_machine(carvera_c1()).render(&job).expect("renders");
    assert_eq!(m6_lines(&text), vec!["M6 T1", "M6 T2 S4"], "{text}");

    // Two tools on one shank: no swap of any kind, so no operand at all.
    let same = two_tools(3.175, 3.175);
    let text = CarveraPost::new().with_machine(carvera_c1()).render(&same).expect("renders");
    assert_eq!(m6_lines(&text), vec!["M6 T1", "M6 T2"], "{text}");
}

/// A post built without a machine is the post of every machine-proven file: the bare `M6 T<n>`.
/// This is what keeps existing programs byte-identical when a profile says nothing about collets.
#[test]
fn a_post_without_a_machine_writes_no_collet_operand() {
    let job = two_tools(3.175, 6.0);
    let text = CarveraPost::new().render(&job).expect("renders");
    assert_eq!(m6_lines(&text), vec!["M6 T1", "M6 T2"], "{text}");
    assert_eq!(CarveraPost::new().machine, MachineStyle::default());
}

/// An `S6` (8 mm) change is outside what Community 2.2.0c acts on: writing it would put a line
/// in the file that the firmware silently drops, so the post writes nothing and the job is the
/// engine's to refuse or warn about.
#[test]
fn a_collet_index_the_firmware_drops_is_never_written() {
    let job = two_tools(3.175, 8.0);
    let text = CarveraPost::new().with_machine(carvera_c1()).render(&job).expect("renders");
    assert_eq!(m6_lines(&text), vec!["M6 T1", "M6 T2"], "{text}");
    assert_eq!(carvera_c1().collet_for(8.0), None, "S6 is clamped away");
    assert_eq!(carvera_c1().collet_for(3.175), Some(2));
}

/// A tool whose shank the document does not state is not guessed at: the collet becomes unknown
/// and the next change writes nothing rather than claiming the spindle already matches.
#[test]
fn an_unstated_shank_leaves_the_collet_unknown() {
    let job = load(
        r#"{
          "schema": "solidcraft-cam/toolpath/1", "units": "mm",
          "stock": { "size": [40, 40, 10] },
          "tools": [
            { "id": "T1", "type": "flat", "diameter": 3.175 },
            { "id": "T2", "type": "flat", "diameter": 6.0 }
          ],
          "operations": [
            { "id": "op1", "type": "contour", "tool": "T1", "settings": { "feed": 800.0, "plunge": 200.0 }, "segments": [{ "kind": "feed", "to": [10, 10, -1] }] },
            { "id": "op2", "type": "contour", "tool": "T2", "settings": { "feed": 600.0, "plunge": 150.0 }, "segments": [{ "kind": "feed", "to": [20, 20, -2] }] }
          ]
        }"#,
    )
    .expect("loads");
    let text = CarveraPost::new().with_machine(carvera_c1()).render(&job).expect("renders");
    assert_eq!(m6_lines(&text), vec!["M6 T1", "M6 T2"], "{text}");
}

/// GRBL has no collet operand, and its post says so by having no machine to ask.
#[test]
fn the_grbl_post_never_writes_a_collet_operand() {
    let job = two_tools(3.175, 6.0);
    let text = GrblPost::new().render(&job).expect("renders");
    assert_eq!(m6_lines(&text), vec!["M6 T1", "M6 T2"], "{text}");
}