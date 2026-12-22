//! The post-processors against the contract in `docs/BRIEF.md` and the machine-proven
//! dialect in `docs/carvera-dialect.md`.
//!
//! These are golden tests on purpose: a post-processor's whole job is the exact text it
//! writes, and "it compiles and looks plausible" is how a file that deletes itself from
//! the SD card (`M30`) reaches a machine.

use post::{load, CarveraPost, GrblPost, PostProcessor, ProbeConfig, ProbeStyle};

fn fixture(name: &str) -> String {
    let path = format!("{}/tests/fixtures/{name}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

fn render_carvera(json: &str) -> String {
    let job = load(json).expect("job loads");
    CarveraPost::new().render(&job).expect("renders")
}

fn render_grbl(json: &str) -> String {
    let job = load(json).expect("job loads");
    GrblPost::new().render(&job).expect("renders")
}

/// The dwell formatter, as both posts use it.
fn post_dwell(word: &str, seconds: f64) -> String {
    post::emit::dwell(word, seconds)
}

/// §8.1 of `docs/carvera-dialect.md`: the reference job, byte for byte.
#[test]
fn square_contour_matches_the_documented_carvera_sequence() {
    let expected = "\
( solidcraft-cam :: post carvera )
( schema solidcraft-cam/toolpath/1, units mm )
( stock 40.000 x 40.000 x 10.000 mm, origin top_center, aluminium_6061 )
( op1 contour :: tool T1, flat · Ø3.175 · 2 fl · flute 12 · 12000 rpm )
G21 G90 G94 G17
G0 Z25.000
M5
G4 S3
( tool change -> T1 Ø3.175 · 2 fl )
M6 T1
M3 S12000
G4 S3
( resume op1 contour :: tool T1, flat · Ø3.175 · 2 fl · flute 12 · 12000 rpm )
G0 X10.000 Y10.000 Z5.000
G1 Z-1.000 F200
G1 X30.000 F800
G1 Y30.000
G1 X10.000
G1 Y10.000
G0 Z10.000
M5
G4 S3
G0 Z25.000
M496.1
M2
";
    assert_eq!(render_carvera(&fixture("square20.json")), expected);
}

/// One contour, one cutter, as much of the cutter as the document states.
///
/// The banner is the line an operator loads a cutter by, so it is quoted from the document and
/// never filled in: the rack's name is printed when the document carries one, the flute length
/// (the reach the shank stops being the cutter at) when it states that, and a shape word when it
/// names a shape. Ø3.175 is the same body on an O-flute and a two-flute flat, which is why the
/// diameter alone is not enough to check a program against the rack.
fn contour_job(tools: &str) -> String {
    format!(
        r#"{{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": {{ "post": "carvera", "work_offset": "G54" }},
  "stock": {{ "size": [40.0, 40.0, 10.0], "origin": "top_center", "material": "aluminium_6061" }},
  "tools": [{tools}],
  "operations": [
    {{ "id": "contour-2", "type": "contour", "tool": "T1",
      "settings": {{ "stepover": 2.0, "stepdown": 1.0, "feed": 800.0, "plunge": 200.0, "safe_z": 5.0, "retract_z": 10.0 }},
      "segments": [
        {{ "kind": "rapid", "to": [-10.0, -10.0, 5.0] }},
        {{ "kind": "feed", "to": [-10.0, -10.0, -1.0] }}
      ] }}
  ],
  "meta": {{ "generator": "test", "generated_at": "2026-11-06", "warnings": [] }}
}}"#
    )
}

fn banner_of(tools: &str) -> String {
    let g = render_carvera(&contour_job(tools));
    g.lines()
        .find(|l| l.contains(":: tool T1,"))
        .unwrap_or_else(|| panic!("no tool banner:\n{g}"))
        .to_string()
}

/// The comment beside the `M6`, which no caller filters by operation id or slot.
fn tool_change_of(tools: &str) -> String {
    let g = render_carvera(&contour_job(tools));
    g.lines()
        .find(|l| l.starts_with("( tool change -> T1"))
        .unwrap_or_else(|| panic!("no tool change comment:\n{g}"))
        .to_string()
}

/// A cutter the operator fits by hand has no `M6`: the program must not stop for a change it asked
/// for, and must not touch the changer on that tool's behalf.
#[test]
fn a_hand_loaded_cutter_gets_no_m6_and_says_no_length_was_measured() {
    let tools = r#"{ "id": "T10", "name": "Freud 04-130", "type": "flat", "diameter": 12.7, "flutes": 2, "rpm": 9800, "hand_loaded": true }"#;
    let job = contour_job(tools).replace("\"tool\": \"T1\"", "\"tool\": \"T10\"");
    let g = render_carvera(&job);
    assert_eq!(g.lines().filter(|l| l.starts_with("M6")).count(), 0, "no change block fetches it:\n{g}");
    assert!(
        g.contains("( hand-loaded T10 \"Freud 04-130\" · Ø12.7 · 2 fl: no change, no length measurement )"),
        "{g}"
    );
    assert!(g.contains("no M6 and no tool-length measurement"), "the header says it too:\n{g}");
    // The block is still a stop and a start: `M5` before the comment, `M3 S` after it.
    let lines: Vec<&str> = g.lines().collect();
    let at = lines.iter().position(|l| l.starts_with("( hand-loaded T10 \"")).expect("the banner");
    assert!(lines[..at].iter().any(|l| l.starts_with("M5")), "the spindle is stopped:\n{g}");
    assert!(lines[at..].iter().any(|l| l.starts_with("M3 S9800")), "and started at the tool's speed:\n{g}");

    // The same document without the flag changes tools exactly as it always has.
    let atc = render_carvera(&contour_job(r#"{ "id": "T1", "name": "Freud 04-130", "type": "flat", "diameter": 12.7, "flutes": 2, "rpm": 9800 }"#));
    assert_eq!(atc.lines().filter(|l| l.starts_with("M6 T1")).count(), 1, "{atc}");
    assert!(!atc.contains("hand-loaded"), "{atc}");
}

#[test]
fn the_banner_quotes_the_cutter_the_document_describes() {
    let banner = banner_of(
        r#"{ "id": "T1", "name": "1/8 in spiral O-flute, 25 mm", "type": "flat",
             "diameter": 3.175, "flutes": 1, "flute_length": 25.0, "rpm": 12000 }"#,
    );
    assert_eq!(
        banner,
        "( contour-2 contour :: tool T1, \"1/8 in spiral O-flute, 25 mm\" · flat · Ø3.175 · 1 fl · flute 25 · 12000 rpm )"
    );
}

/// A document that never says what the cutter is has not said `flat`, and one that never measured
/// its flutes has not said 12 mm either: an absent field prints nothing rather than a default
/// wearing a cutter's clothes.
#[test]
fn a_cutter_the_document_barely_describes_says_only_what_it_states() {
    let banner = banner_of(r#"{ "id": "T1", "diameter": 3.175 }"#);
    assert_eq!(banner, "( contour-2 contour :: tool T1, Ø3.175 · 12000 rpm )", "no shape and no reach were invented: {banner}");
}

/// The other half of the banner's fact: the line beside the `M6`, which is the one an operator
/// reads standing at the changer. Same words — quoted rack name, body, flutes — so a program
/// cannot name one cutter two ways.
///
/// Shape, flute length and rpm are the banner's business, not this line's: `flat` over an O-flute
/// was the disagreement this test pins shut.
#[test]
fn the_tool_change_comment_quotes_the_same_rack_the_banner_does() {
    let change = tool_change_of(
        r#"{ "id": "T1", "name": "1/8 in spiral O-flute, 25 mm", "type": "flat",
             "diameter": 3.175, "flutes": 1, "flute_length": 25.0, "rpm": 12000 }"#,
    );
    assert_eq!(
        change,
        "( tool change -> T1 \"1/8 in spiral O-flute, 25 mm\" · Ø3.175 · 1 fl )"
    );
    // An entry nobody named still states the body and the flute count, and invents neither a
    // shape word nor a speed.
    let bare = tool_change_of(r#"{ "id": "T1", "diameter": 3.175 }"#);
    assert_eq!(bare, "( tool change -> T1 Ø3.175 )");
}

/// Acceptance for the double-named cutter: no comment in a posted program may name a cutter by
/// diameter and a shape word (`3.175 mm flat`) — the wording the changer comment carried while
/// the banner one screen up quoted the rack — and every `M6 T<n>` is announced by a comment that
/// names the rack the cutter came out of.
#[test]
fn no_comment_names_a_cutter_by_diameter_and_shape_alone() {
    const SHAPES: [&str; 4] = ["flat", "ball", "bull", "drill"];
    let g = render_carvera(&contour_job(
        r#"{ "id": "T1", "name": "1/8 in spiral O-flute, 25 mm", "type": "flat",
             "diameter": 3.175, "flutes": 1, "flute_length": 25.0, "rpm": 12000 }"#,
    ));
    for line in g.lines().filter(|l| l.starts_with('(')) {
        for shape in SHAPES {
            assert!(
                !line.contains(&format!(" mm {shape}")),
                "a comment still names the cutter by diameter and shape alone: {line}"
            );
        }
    }
    let lines: Vec<&str> = g.lines().collect();
    let changes: Vec<(usize, &str)> = lines
        .iter()
        .enumerate()
        .filter(|(_, l)| l.starts_with("M6 T"))
        .map(|(i, l)| (i, *l))
        .collect();
    assert!(!changes.is_empty(), "{g}");
    for (i, m6) in changes {
        let announce = lines[..i]
            .iter()
            .rev()
            .find(|l| l.starts_with("( tool change ->"))
            .unwrap_or_else(|| panic!("no change comment before `{m6}`:\n{g}"));
        assert!(
            announce.contains("\"1/8 in spiral O-flute, 25 mm\""),
            "the comment announcing `{m6}` does not name the rack: {announce}"
        );
    }
}

/// The Carvera post's end-of-program, work-offset and dwell choices, and the firmware
/// facts behind each one.
///
/// `M2` is not "the only safe code": on a grbl-mode build `M30` reaches the same
/// end-of-program path (`GcodeDispatch.cpp:254-266`) and a bare `M30` deletes nothing
/// (`SimpleShell.cpp:221-223` needs an argument *and* `!grbl_mode`). `M2` is emitted
/// because it does not *have* the file-deletion meaning at all. `G54` is omitted by
/// policy, not because the firmware lacks it (`Robot.cpp:649-651`), and `G4 S<n>` is the
/// default because integer `S` cannot be misread: `P` is seconds in grbl mode and
/// milliseconds otherwise.
#[test]
fn carvera_ends_with_m2_selects_no_offset_by_default_and_dwells_in_s() {
    let g = render_carvera(&fixture("square20.json"));
    assert!(!g.contains("M30"), "M30 has a file-deleting meaning on a reprap build: {g}");
    assert!(!g.contains("G54"), "the dialect selects no work offset by default: {g}");
    assert!(!g.contains("G4 P"), "P is only for a sub-second dwell: {g}");
    assert!(g.contains("M2"), "M2 is the program end");
    assert!(g.contains("G4 S3"), "the Carvera dwells in whole `S` seconds");
    assert!(g.trim_end().ends_with("M2"));
}

/// `G54` is available, but exactly once, right after the mode line, and nothing else is
/// accepted — `G55`-`G59` exist in the firmware (`Robot.cpp:649-651`) yet an unset one
/// machines at machine coordinates.
#[test]
fn carvera_emits_g54_when_asked_and_refuses_any_other_offset() {
    let job = load(&fixture("square20.json")).expect("job");
    let g = CarveraPost::new()
        .with_work_offset("G54")
        .render(&job)
        .expect("renders");
    let lines: Vec<&str> = g.lines().collect();
    let mode = lines.iter().position(|l| *l == "G21 G90 G94 G17").expect("mode line");
    assert_eq!(lines[mode + 1], "G54", "the offset follows the mode line: {g}");
    assert_eq!(g.matches("G54").count(), 1, "once, never twice: {g}");

    // The document's own `machine.work_offset` does not switch it on: a proven program
    // must not change coordinate systems because a JSON field says so.
    let with_offset_field = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "machine": { "post": "carvera", "work_offset": "G54" },
      "stock": { "size": [40, 40, 10], "origin": "top_center" },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }],
      "operations": [{
        "id": "op1", "type": "contour", "tool": "T1",
        "settings": { "feed": 800, "plunge": 200 },
        "segments": [ { "kind": "feed", "to": [10, 10, -1] } ]
      }]
    }"#;
    assert!(!render_carvera(with_offset_field).contains("G54"), "the document field alone selects nothing");

    for bad in ["G55", "G59", "G92", "g54.1"] {
        let why = CarveraPost::new()
            .with_work_offset(bad)
            .render(&job)
            .expect_err("refused");
        assert!(why.to_string().contains("work offset"), "{bad}: {why}");
    }
    assert_eq!(CarveraPost::new().work_offset, None, "no offset by default");
}

/// A dwell under a second is the one case where `P` is the right word: `S` is read with
/// `get_int`, so `G4 S0.5` is no dwell at all (`Robot.cpp:539-556`).
#[test]
fn a_sub_second_dwell_is_the_only_one_written_with_p() {
    assert_eq!(post_dwell("S", 3.0), "G4 S3");
    assert_eq!(post_dwell("P", 3.0), "G4 P3");
    assert_eq!(post_dwell("S", 0.25), "G4 P0.25");
    assert_eq!(post_dwell("P", 0.25), "G4 P0.25");
}

/// ...and the GRBL post must diverge in exactly those places.
#[test]
fn grbl_emits_g54_p_dwells_and_m30() {
    let g = render_grbl(&fixture("square20.json"));
    assert!(g.contains("G54"), "GRBL must select a coordinate system");
    assert!(g.contains("G4 P3"), "P is the GRBL dwell word");
    assert!(g.contains("M30"), "M30 is the GRBL program end");
    assert!(!g.contains("G4 S"), "S is not the GRBL dwell word");
    // The same geometry, so the same cutting moves.
    assert!(g.contains("G1 X30.000 F800"), "{g}");
    assert!(g.contains("G1 Y30.000"), "{g}");
}

/// A rapid that changes XY below the safe height must be split into lift / across / down,
/// never dragged sideways through the stock.
#[test]
fn a_rapid_below_safe_z_lifts_before_it_traverses() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center" },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }],
      "operations": [{
        "id": "op1", "type": "contour", "tool": "T1",
        "settings": { "feed": 800, "plunge": 200, "safe_z": 5, "retract_z": 10 },
        "segments": [
          { "kind": "rapid", "to": [0, 0, 2] },
          { "kind": "feed",  "to": [0, 0, -2] },
          { "kind": "rapid", "to": [10, 10, -2] },
          { "kind": "feed",  "to": [10, 10, -3] }
        ]
      }]
    }"#;
    let g = render_carvera(json);
    let lines: Vec<&str> = g.lines().collect();

    // The tool is at Z-2 and is then asked to rapid sideways at Z-2: that is a crash, so
    // it must come out as lift -> traverse -> descend, three blocks, in that order.
    let trio = ["G0 Z5.000", "G0 X30.000 Y30.000", "G0 Z-2.000"];
    let found = lines
        .windows(3)
        .position(|w| w == trio)
        .unwrap_or_else(|| panic!("no lift/traverse/descend trio in:\n{g}"));
    // and it must come after the cut that put the tool down there
    let cut = lines
        .iter()
        .position(|l| l.starts_with("G1 Z-2.000"))
        .expect("the plunge to -2");
    assert!(cut < found, "the trio must follow the cut, not precede it:\n{g}");
    // the traverse must never appear as "sideways at Z-2"
    assert!(
        !g.contains("G0 X30.000 Y30.000 Z-2.000"),
        "a lateral rapid below safe z:\n{g}"
    );
}

/// A feed move that only descends is a plunge: it runs at the operation's plunge rate,
/// and the following lateral move restores the cutting feed (`10-mobo-front-iso.nc:14-16`).
#[test]
fn a_plunge_runs_at_the_plunge_rate_and_the_cut_returns_to_feed() {
    let g = render_carvera(&fixture("square20.json"));
    assert!(g.contains("G1 Z-1.000 F200"), "plunge rate: {g}");
    assert!(g.contains("G1 X30.000 F800"), "cut feed: {g}");
}

/// Carvera linearises arcs (§6: no `G2`/`G3` in any Carvera file); GRBL interpolates.
#[test]
fn carvera_linearises_arcs_and_grbl_interpolates_them() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center" },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }],
      "operations": [{
        "id": "op1", "type": "contour", "tool": "T1",
        "settings": { "feed": 800, "plunge": 200, "safe_z": 5, "retract_z": 10 },
        "segments": [
          { "kind": "rapid", "to": [-5, 0, -1] },
          { "kind": "arc", "to": [5, 0, -1], "feed": 800,
            "arc": { "center": [0, 0], "clockwise": false } }
        ]
      }]
    }"#;

    let c = render_carvera(json);
    for line in c.lines() {
        let code = line.split_whitespace().next().unwrap_or("");
        assert!(
            code != "G2" && code != "G3",
            "the Carvera dialect has no arc interpolation: {line}"
        );
    }
    assert!(
        c.contains("( arc G3 linearised,"),
        "the linearisation must be announced: {c}"
    );
    assert!(c.matches("\nG1 ").count() >= 4, "several chords: {c}");

    let g = render_grbl(json);
    assert!(g.contains("G3"), "GRBL interpolates counter-clockwise: {g}");
    assert!(g.contains("I5.000 J0.000"), "I/J from the arc start: {g}");
    assert!(!g.contains("linearised"), "GRBL must not linearise: {g}");
}

/// Arcs are available behind `with_arcs`, and the `I`/`J` they emit describe the same
/// circle the chords approximated: the firmware reads `I`/`J` as offsets from the arc's
/// start (`Robot.cpp:1163-1168`), so a `G2`/`G3` block is the same cut with one block
/// instead of `n`.
#[test]
fn carvera_arcs_are_opt_in_and_carry_the_ij_offsets() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center" },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }],
      "operations": [{
        "id": "op1", "type": "contour", "tool": "T1",
        "settings": { "feed": 800, "plunge": 200, "safe_z": 5, "retract_z": 10 },
        "segments": [
          { "kind": "rapid", "to": [-5, 0, -1] },
          { "kind": "arc", "to": [5, 0, -1], "feed": 800,
            "arc": { "center": [0, 0], "clockwise": false } }
        ]
      }]
    }"#;
    let job = load(json).expect("job loads");
    let chords = CarveraPost::new().render(&job).expect("renders");
    let arcs = CarveraPost::new().with_arcs().render(&job).expect("renders");

    assert!(chords.contains("( arc G3 linearised,"), "{chords}");
    assert!(!arcs.contains("linearised"), "no linearising comment: {arcs}");
    // Work frame: the stock is 40 x 40 about its centre, so stock (0,0) is work (20,20).
    // The arc runs (15,20) -> (25,20) about (20,20): I = 20 - 15 = 5, J = 0. Z is unchanged,
    // so it is omitted, and the feed is set on the block that cuts.
    assert!(
        arcs.lines().any(|l| l == "G3 X25.000 I5.000 J0.000 F800"),
        "a real counter-clockwise arc with I/J: {arcs}"
    );
    // The same cut ends where the chord sequence ends, and the arcs file is smaller.
    assert!(chords.contains("G1 X25.000 Y20.000"), "{chords}");
    assert!(arcs.len() < chords.len(), "arcs are smaller: {} vs {}", arcs.len(), chords.len());
}
/// Two tools means two tool changes, with the spindle stopped between them, and the tool
/// number on the `M6` line (a bare `T<n>` is rejected by the ATC handler).
#[test]
fn two_tools_produce_two_tool_changes() {
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_center" },
      "tools": [
        { "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 },
        { "id": "T2", "type": "drill", "diameter": 2.0, "rpm": 8000 }
      ],
      "operations": [
        { "id": "op1", "type": "contour", "tool": "T1",
          "settings": { "feed": 800, "plunge": 200 },
          "segments": [ { "kind": "rapid", "to": [0, 0, 5] }, { "kind": "feed", "to": [0, 0, -1] } ] },
        { "id": "op2", "type": "drill", "tool": "T2",
          "settings": { "feed": 300, "plunge": 100 },
          "segments": [ { "kind": "rapid", "to": [5, 5, 5] }, { "kind": "feed", "to": [5, 5, -2] } ] }
      ]
    }"#;
    let g = render_carvera(json);
    assert_eq!(g.matches("M6 T1").count(), 1, "{g}");
    assert_eq!(g.matches("M6 T2").count(), 1, "{g}");
    assert!(g.contains("M3 S12000") && g.contains("M3 S8000"), "both speeds: {g}");
    // A tool change always lifts and stops first.
    let change = g.find("M6 T2").unwrap();
    let before = &g[..change];
    assert!(
        before.contains("M5\nG4 S3\n( tool change -> T2"),
        "stop and dwell before the change: {g}"
    );
    // The second operation retreats even though it declares no retract_z.
    assert!(g.contains("G0 Z10.000"), "default retract: {g}");
    // A bare `T<n>` line must never appear.
    for line in g.lines() {
        let bare_tool_line =
            line.len() > 1 && line.starts_with('T') && line[1..].chars().all(|c| c.is_ascii_digit());
        assert!(!bare_tool_line, "bare tool line: {line}");
    }
}

/// `bottom_left` stock origin needs no shift; `top_center` shifts by half the stock.
#[test]
fn stock_origin_decides_the_xy_shift() {
    let base = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 20, 10], "origin": "ORIGIN" },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }],
      "operations": [{
        "id": "op1", "type": "contour", "tool": "T1",
        "settings": { "feed": 800, "plunge": 200 },
        "segments": [ { "kind": "feed", "to": [10, 10, -1] } ]
      }]
    }"#;
    let centred = render_carvera(&base.replace("ORIGIN", "top_center"));
    let cornered = render_carvera(&base.replace("ORIGIN", "bottom_left"));
    assert!(centred.contains("X30.000 Y20.000"), "{centred}");
    assert!(cornered.contains("X10.000 Y10.000"), "{cornered}");
}

/// The probe sequences of §8.2 and §8.3, and the rule that the post emits neither by
/// default.
#[test]
fn wave20_prerun_stops_before_m495() {
    let job = load(&fixture("square20.json")).expect("job");
    let plain = CarveraPost::new();
    assert!(plain.prerun(&job).unwrap().is_empty(), "off by default");
    let text = plain.render(&job).unwrap();
    assert!(!text.contains("M495") && !text.contains("M493"), "no probe by default");

    let prerun = CarveraPost::new().with_probe(ProbeStyle::Prerun, ProbeConfig::default());
    assert_eq!(
        prerun.prerun(&job).unwrap(),
        vec![
            "M5".to_string(),
            "G4 S3".to_string(),
            "M495 X10.00 Y10.00 C30.00 D30.00".to_string(),
            "M495 X10.00 Y10.00 O0.00 F0.00".to_string(),
            "M495 X10.00 Y10.00 O0.00 F0.00 A20.00 B20.00 I5 J5 H2 P1".to_string(),
        ]
    );
    // ...and the pre-run lines do not leak into the file.
    assert!(!prerun.render(&job).unwrap().contains("M495"));

    // InFile bed-leveling embeds `M495 ... A.. B..`, whose A/B words cause Carvera Controller
    // to reclassify a 3-axis file as 4-AXIS (`carvera-dialect.md` §9.2); the post safety gate
    // must refuse it on 3-axis jobs (use `ProbeStyle::Prerun` sent over MDI instead).
    let in_file = CarveraPost::new().with_probe(ProbeStyle::InFile, ProbeConfig::default());
    let err = in_file
        .render(&job)
        .expect_err("InFile M495 A/B must be refused on 3-axis Carvera jobs");
    let msg = err.to_string();
    assert!(
        msg.contains("4-AXIS") || msg.contains("M495") || msg.contains("A20.00"),
        "expected 3-axis A/B refusal, got: {msg}"
    );
}

/// The cut box is what a probe should trace: the moves that cut, not the park position.
#[test]
fn the_cut_box_covers_the_cutting_moves_only() {
    let job = load(&fixture("square20.json")).expect("job");
    let post = CarveraPost::new();
    let b = post.cut_box(&job).unwrap().expect("a cut box");
    assert_eq!(b, [10.0, 10.0, 30.0, 30.0]);
}

/// A document the post cannot honestly cut is refused, by name.
#[test]
fn bad_documents_are_refused_with_a_named_field() {
    let unknown_tool = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10] },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175 }],
      "operations": [{ "id": "op1", "type": "contour", "tool": "T9",
        "segments": [{ "kind": "feed", "to": [0, 0, -1], "feed": 100 }] }]
    }"#;
    let err = load(unknown_tool).unwrap_err().to_string();
    assert!(err.contains("T9"), "{err}");

    let no_feed = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10] },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175 }],
      "operations": [{ "id": "op1", "type": "contour", "tool": "T1",
        "segments": [{ "kind": "feed", "to": [0, 0, -1] }] }]
    }"#;
    let err = render_result(no_feed).unwrap_err().to_string();
    assert!(err.contains("no rate"), "{err}");

    let bad_origin = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "top_right" },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175 }],
      "operations": [{ "id": "op1", "type": "contour", "tool": "T1",
        "segments": [{ "kind": "feed", "to": [0, 0, -1], "feed": 100 }] }]
    }"#;
    let err = render_result(bad_origin).unwrap_err().to_string();
    assert!(err.contains("top_right"), "{err}");

    let arc_without_start = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10] },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175 }],
      "operations": [{ "id": "op1", "type": "contour", "tool": "T1",
        "segments": [{ "kind": "arc", "to": [5, 5, -1], "feed": 100,
          "arc": { "center": [0, 0], "clockwise": false } }] }]
    }"#;
    let err = render_result(arc_without_start).unwrap_err().to_string();
    assert!(err.contains("arc"), "{err}");

    let unsupported_plane = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10] },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175 }],
      "operations": [{ "id": "op1", "type": "contour", "tool": "T1",
        "segments": [{ "kind": "arc", "to": [5, 5, -1], "feed": 100,
          "arc": { "center": [0, 0], "plane": "xz" } }] }]
    }"#;
    let err = load(unsupported_plane).unwrap_err().to_string();
    assert!(err.contains("xz"), "{err}");
}

fn render_result(json: &str) -> Result<String, post::PostError> {
    let job = load(json)?;
    CarveraPost::new().render(&job)
}
// ---------------------------------------------------------------- air cut: the same program, lifted

/// The X/Y/other words of a block, with every `Z` word taken out: what an air cut must not touch.
fn without_z(line: &str) -> String {
    line.split_whitespace()
        .filter(|w| !w.starts_with('Z'))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The `Z` word's number, if the block has one.
fn z_word(line: &str) -> Option<f64> {
    line.split_whitespace().find_map(|w| w.strip_prefix('Z').and_then(|n| n.parse::<f64>().ok()))
}

/// An air cut is the same program with one number added to every `Z`: the whole point is that
/// the file proves *this* post, so the lift is applied where the Z word is written and nowhere
/// else. Anything that changed here -- an X, a feed, a modal omission -- would mean the air cut
/// was a different program and proved nothing about the one that cuts.
#[test]
fn an_air_cut_is_the_identical_program_with_every_z_word_lifted() {
    const LIFT: f64 = 25.0;
    let json = fixture("square20.json");
    let job = load(&json).expect("job loads");
    let cut = CarveraPost::new().render(&job).expect("the cutting program");
    let air = CarveraPost::new().with_air_cut(LIFT).render(&job).expect("the air cut");

    // Said first, on its own line, in the operator's words.
    let mut air_lines = air.lines();
    assert_eq!(
        air_lines.next(),
        Some("(AIR CUT — nothing is cut, Z shifted +25 mm)"),
        "the air cut says so on its first line:\n{air}"
    );
    // ... and then it is the cutting program, line for line, from its own first line on.
    let cut_lines: Vec<&str> = cut.lines().collect();
    let lifted: Vec<&str> = air_lines.collect();
    assert_eq!(lifted.len(), cut_lines.len(), "one line for every line of the program, plus the banner above");
    let mut z_moves = 0;
    for (i, (l, c)) in lifted.iter().zip(&cut_lines).enumerate() {
        assert_eq!(without_z(l), without_z(c), "line {i}: an air cut may change a Z word and nothing else\ncut: {c}\nair: {l}");
        match (z_word(c), z_word(l)) {
            (Some(z0), Some(z1)) => {
                assert!((z1 - (z0 + LIFT)).abs() < 5e-4, "line {i}: Z{z0} + {LIFT} must be Z{z1}: {l}");
                z_moves += 1;
            }
            (None, None) => {}
            other => panic!("line {i}: the Z words must be on the same lines, got {other:?}\ncut: {c}\nair: {l}"),
        }
    }
    assert!(z_moves >= 4, "the job has Z words to lift: {z_moves}");
    // Same order, same tool changes, same feeds: nothing but the number after Z moved.
    assert_eq!(cut.matches('M').count(), air.matches('M').count(), "the M words are unchanged");
    assert_eq!(
        cut_lines.iter().filter(|l| l.starts_with("M6")).count(),
        lifted.iter().filter(|l| l.starts_with("M6")).count(),
        "the tool changes are unchanged"
    );
    // And the lifted program's lowest Z is the cutting one's, lifted by exactly the lift.
    let lowest = |text: &str| {
        text.lines()
            .filter(|l| !l.starts_with('('))
            .filter_map(z_word)
            .fold(f64::INFINITY, f64::min)
    };
    assert!((lowest(&air) - (lowest(&cut) + LIFT)).abs() < 5e-4, "{} vs {}", lowest(&air), lowest(&cut));
}

/// The GRBL post lifts the same way: one lift, one place, both dialects.
#[test]
fn the_grbl_post_lifts_its_z_words_too() {
    let job = load(&fixture("square20.json")).expect("job loads");
    let cut = GrblPost::new().render(&job).expect("the cutting program");
    let air = GrblPost::new().with_air_cut(12.5).render(&job).expect("the air cut");
    assert!(air.starts_with("(AIR CUT — nothing is cut, Z shifted +12.5 mm)"), "{air}");
    let cut_lines: Vec<&str> = cut.lines().collect();
    for (i, (l, c)) in air.lines().skip(1).zip(&cut_lines).enumerate() {
        assert_eq!(without_z(l), without_z(c), "line {i}\ncut: {c}\nair: {l}");
        if let (Some(z0), Some(z1)) = (z_word(c), z_word(l)) {
            assert!((z1 - (z0 + 12.5)).abs() < 5e-4, "line {i}: {l}");
        }
    }
}

/// A file with an in-file probe block is refused rather than posted half-lifted: the probe's Z
/// words are the probe's own and would still go down to the stock, so the file would not be the
/// same program with every Z shifted.
#[test]
fn an_air_cut_with_an_in_file_probe_block_is_refused() {
    let job = load(&fixture("square20.json")).expect("job loads");
    let post = CarveraPost {
        probe: ProbeConfig { style: ProbeStyle::InFile, ..ProbeConfig::default() },
        ..CarveraPost::new()
    }
    .with_air_cut(25.0);
    let err = post.render(&job).expect_err("no air cut over a probe block").to_string();
    assert!(err.contains("probe") && err.contains("air cut"), "{err}");
}

/// An operation id is data, never code: a line break in it must not end the comment carrying it.
///
/// The comment is written as a single line of the program, so `pocket\nG0 Z-999` used to post as
/// two — the second being a bare `G0 Z-999`, a rapid 999 mm down the Z axis. This was reachable
/// end to end: the control port kept the poisoned id on a *refused* request, and the post wrote it
/// into the file the machine reads.
#[test]
fn an_operation_id_cannot_end_its_comment_and_become_code() {
    let json = fixture("square20.json")
        .replace("\"id\": \"op1\"", "\"id\": \"pocket\\nG0 Z-999 (boom\"");
    assert!(json.contains("pocket\\nG0 Z-999"), "the id was not replaced in the fixture");

    let text = render_carvera(&json);
    for (i, line) in text.lines().enumerate() {
        if line.contains("Z-999") {
            assert!(
                line.trim_start().starts_with('('),
                "line {i} reaches the controller as code, not as a comment: {line}"
            );
        }
    }
    let carrier = text
        .lines()
        .find(|l| l.contains("pocket"))
        .expect("the operation's comment is still written");
    assert!(carrier.contains("boom"), "the whole id stayed on one comment line: {carrier}");
}

/// **A program identifies itself.** One comment per field, before the first G word, so a `grep`
/// for the version, the build, the job's revision or the file's role finds the field itself rather
/// than a sentence. A file carried to the machine has no session beside it: this block is the only
/// thing that says which build wrote it and whether it cuts.
#[test]
fn the_provenance_block_names_the_file_before_any_g_word() {
    let job = load(&fixture("square20.json")).expect("job loads");
    let provenance = post::Provenance {
        version: "0.27.0".into(),
        build: "v0.27.0-3-gabc1234-dirty".into(),
        job: "bracket".into(),
        document: "5f0c1e22-1".into(),
        revision: 7,
        updated: "2026-11-07T01:07:59Z".into(),
        exported: "2026-11-08T18:30:00Z".into(),
        role: post::Role::Cut,
    };
    let text = CarveraPost::new().with_provenance(provenance.clone()).render(&job).expect("renders");
    let lines: Vec<&str> = text.lines().collect();
    let first_g = lines.iter().position(|l| !l.trim_start().starts_with('(')).expect("a mode line");
    let header = lines[..first_g].to_vec();
    for line in provenance.lines() {
        let expected = format!("( {line} )");
        assert!(header.contains(&expected.as_str()), "the header lacks {expected:?}:\n{}", header.join("\n"));
    }
    assert!(header.iter().any(|l| *l == "( solidcraft-cam :: post carvera )"), "{header:?}");
    // One field per idea: the version is its own line, not a clause of the provenance line.
    assert!(header.iter().any(|l| *l == "( version 0.27.0 )"), "{header:?}");
    assert!(header.iter().any(|l| *l == "( build v0.27.0-3-gabc1234-dirty )"), "{header:?}");
    assert!(header.iter().any(|l| *l == "( file role cut )"), "{header:?}");
    // The summary is the same values in one line, for the card.
    let summary = provenance.summary();
    for part in ["0.27.0", "abc1234", "bracket", "rev 7", "cut", "2026-11-08T18:30:00Z"] {
        assert!(summary.contains(part), "{summary} lacks {part}");
    }
}

/// A dry run and a preview say so, with the lift the dry run carries: the role is the operator's
/// first question at the machine, and "every Z shifted +36 mm" is the whole answer.
#[test]
fn a_role_says_dry_run_or_preview_and_the_lift() {
    let job = load(&fixture("square20.json")).expect("job loads");
    let base = post::Provenance {
        version: "0.27.0".into(),
        build: "abc1234".into(),
        job: "bracket".into(),
        document: "id".into(),
        revision: 1,
        updated: "2026-11-07T01:07:59Z".into(),
        exported: "2026-11-08T18:30:00Z".into(),
        role: post::Role::Cut,
    };
    let dry = post::Provenance { role: post::Role::DryRun { lift_mm: 36.0 }, ..base.clone() };
    let text = CarveraPost::new().with_air_cut(36.0).with_provenance(dry).render(&job).expect("renders");
    assert!(text.contains("( file role dry run — nothing is cut, every Z word lifted +36 mm )"), "{text}");
    let preview = post::Provenance { role: post::Role::Preview, ..base };
    let text = CarveraPost::new().with_provenance(preview).render(&job).expect("renders");
    assert!(text.contains("( file role preview — the program the button would write, no file yet )"), "{text}");
}

/// **No identity, no lines.** A caller that has nothing to say gets the byte-identical program it
/// got before the feature existed, which is every pinned fixture and every program posted from a
/// build that predates it.
#[test]
fn a_render_without_provenance_writes_no_identity_lines() {
    let text = render_carvera(&fixture("square20.json"));
    for field in ["( version ", "( build ", "( job ", "( revision ", "( exported ", "( file role "] {
        assert!(!text.contains(field), "an unprovenanced render carries {field:?}:\n{text}");
    }
}

/// **The header advertises the speed the program commands.**
///
/// Every op banner — the manifest line at the top of the file and the `resume` line before the
/// operation's first move — used to quote the *tool's* nominal rpm while the body wrote the
/// operation's own speed as a `( <op> spindle <rpm> rpm )` comment and a matching `M3 S` word.
/// On the r8 cap job that was `15000` in the header over `M3 S12000` in the body of all four
/// socket operations. One cut has one spindle speed, and it is the operation's: that is the
/// number the `M3` — the word the machine obeys — is written from, so the header quotes it too.
///
/// The expectations are read out of the fixture itself, so this pins the *relationship* (four
/// lines, one number) rather than four hand-copied constants: each operation's speed must differ
/// from its cutter's nominal speed, or the test proves nothing and says so.
#[test]
fn an_op_banner_advertises_the_speed_its_m3_commands() {
    const SPINDLE_JOB: &str = r#"{
  "schema": "solidcraft-cam/toolpath/1",
  "units": "mm",
  "machine": { "post": "carvera", "work_offset": "G54" },
  "stock": { "size": [40.0, 40.0, 10.0], "origin": "top_center" },
  "tools": [
    { "id": "T1", "name": "Spiral O 3.175*25mm", "type": "flat", "diameter": 3.558, "flutes": 1,
      "flute_length": 643.719, "rpm": 8172.4631 },
    { "id": "T5", "name": "Engraver", "type": "engraving", "diameter": 893.914, "flutes": 3,
      "flute_length": 966.082, "rpm": 5840.2957 }
  ],
  "operations": [
    { "id": "rough", "type": "pocket", "tool": "T1",
      "settings": { "feed": 715.0984, "plunge": 289.6053, "rpm": 9861.7042 },
      "segments": [
        { "kind": "rapid", "to": [-709.0815, -632.7038, 637.5017] },
        { "kind": "feed", "to": [-666.9162, -593.0912, -733.6551] }
      ] },
    { "id": "letters", "type": "contour", "tool": "T5",
      "settings": { "feed": 664.6587, "plunge": 505.4993, "rpm": 7014.9608 },
      "segments": [
        { "kind": "rapid", "to": [-219.5445, -326.0216, 723.8398] },
        { "kind": "feed", "to": [-567.7434, -885.2123, -805.0793] }
      ] }
  ]
}"#;
    let g = render_carvera(SPINDLE_JOB);
    let lines: Vec<&str> = g.lines().collect();
    let doc: serde_json::Value = serde_json::from_str(SPINDLE_JOB).expect("the fixture is JSON");
    let ops = doc["operations"].as_array().expect("operations");
    let tools = doc["tools"].as_array().expect("tools");

    let mut checked = 0;
    for op in ops {
        let id = op["id"].as_str().expect("id");
        let kind = op["type"].as_str().expect("type");
        let tool_id = op["tool"].as_str().expect("tool");
        let op_rpm = op["settings"]["rpm"].as_f64().expect("this fixture states an op speed");
        let tool = tools.iter().find(|t| t["id"] == tool_id).expect("the op's tool");
        let nominal = tool["rpm"].as_f64().expect("the rack entry states a speed");
        assert!(
            (op_rpm - nominal).abs() > 1.0,
            "`{id}` runs at its cutter's nominal speed ({nominal}), so it cannot tell a header \
             reading the wrong field from a correct one"
        );

        // The two numbers each line can print, from the crate's own formatters: the banner and the
        // comment are prose (`trim_num`), the `S` word is a machine word (`emit::feed`).
        let said = post::model::trim_num(op_rpm);
        let word = post::emit::feed(op_rpm);

        let manifest_head = format!("( {id} {kind} :: tool {tool_id}, ");
        let manifest = lines
            .iter()
            .find(|l| l.starts_with(&manifest_head))
            .unwrap_or_else(|| panic!("no manifest line for `{id}`:\n{g}"));
        assert!(
            manifest.ends_with(&format!(" · {said} rpm )")),
            "manifest advertises another speed: {manifest}"
        );
        assert!(
            !manifest.contains(&format!("· {} rpm", post::model::trim_num(nominal))),
            "manifest still advertises the rack's nominal speed: {manifest}"
        );

        let resume_head = format!("( resume {id} {kind} :: tool {tool_id}, ");
        let at = lines
            .iter()
            .position(|l| l.starts_with(&resume_head))
            .unwrap_or_else(|| panic!("no resume line for `{id}`:\n{g}"));
        assert!(
            lines[at].ends_with(&format!(" · {said} rpm )")),
            "resume line advertises another speed: {}",
            lines[at]
        );
        assert_eq!(lines[at + 1], format!("( {id} spindle {said} rpm )").as_str(), "body comment:\n{g}");
        assert_eq!(lines[at + 2], format!("M3 S{word}").as_str(), "the word the machine obeys:\n{g}");
        checked += 1;
    }
    assert_eq!(checked, 2, "the fixture must exercise two cutters, or this is one tool's story:\n{g}");
}

#[test]
fn explicit_air_reentry_feed_is_honoured_and_unfed_plunge_uses_work_z() {
    // Round 3 [Finding 1]: ONLY a pure `-Z` move explicitly marked `air_reentry: true` may keep
    // its faster cutting feed (F800). An unmarked pure `-Z` move — EVEN when it carries `"feed": 800`
    // (as every cam-core `Segment::Feed` does!) — AND an unfed pure `-Z` move MUST BOTH be clamped
    // to `settings.plunge` (`F200`) using work-frame Z (`stock.zero[2]`).
    let json = r#"{
      "schema": "solidcraft-cam/toolpath/1", "units": "mm",
      "stock": { "size": [40, 40, 10], "origin": "face", "zero": [0, 0, -5.0] },
      "tools": [{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }],
      "operations": [{
        "id": "op1", "type": "contour", "tool": "T1",
        "settings": { "feed": 800, "plunge": 200, "safe_z": 5, "retract_z": 10 },
        "segments": [
          { "kind": "rapid", "to": [0, 0, 5] },
          { "kind": "feed", "to": [0, 0, -1], "feed": 800, "air_reentry": true },
          { "kind": "feed", "to": [0, 0, -2], "feed": 800 },
          { "kind": "feed", "to": [0, 0, -3] },
          { "kind": "feed", "to": [10, 0, -3], "feed": 800 }
        ]
      }]
    }"#;
    let g = render_carvera(json);
    // stock z=-1 with zero[2]=-5 -> work Z+4.000, air_reentry=true -> keeps F800
    assert!(g.contains("G1 Z4.000 F800"), "marked air_reentry=true must keep F800:\n{g}");
    // stock z=-2 -> work Z+3.000, unmarked with feed=800 -> MUST clamp to plunge F200!
    assert!(g.contains("G1 Z3.000 F200"), "unmarked pure -Z with feed=800 must clamp to F200:\n{g}");
    // stock z=-3 -> work Z+2.000, unfed -> stays at modal F200 (never F800)
    assert!(g.contains("G1 Z2.000\n") || g.contains("G1 Z2.000 F200"), "unfed plunge must run at F200:\n{g}");
    assert!(!g.contains("G1 Z2.000 F800"), "unfed plunge must not run at F800:\n{g}");
    // lateral cut resumes F800
    assert!(g.contains("G1 X10.000 F800"), "lateral cut must resume F800:\n{g}");
}

#[test]
fn carvera_validator_catches_unspaced_rotary_and_m1180() {
    // Finding 7: unspaced `G0A15` and `M1180 A15` must be caught in 3-axis programs; valid `M118` passes.
    let make = |block: &str| {
        format!(
            r#"{{
              "schema": "solidcraft-cam/toolpath/1", "units": "mm",
              "stock": {{ "size": [40, 40, 10], "origin": "top_center" }},
              "tools": [{{ "id": "T1", "type": "flat", "diameter": 3.175, "rpm": 12000 }}],
              "operations": [{{
                "id": "op1", "type": "contour", "tool": "T1",
                "settings": {{ "feed": 800, "plunge": 200 }},
                "before": ["{block}"],
                "segments": [
                  {{ "kind": "rapid", "to": [0, 0, 5] }},
                  {{ "kind": "feed", "to": [10, 0, -1], "feed": 800 }}
                ]
              }}]
            }}"#
        )
    };
    let doc_unspaced = load(&make("G0A15")).expect("parse");
    assert!(
        CarveraPost::new().render(&doc_unspaced).is_err(),
        "unspaced G0A15 in 3-axis program must be rejected!"
    );
    let doc_m1180 = load(&make("M1180 A15")).expect("parse");
    assert!(
        CarveraPost::new().render(&doc_m1180).is_err(),
        "M1180 A15 must NOT be excused by M118 prefix check!"
    );
    let doc_ok = load(&make("M118 About to cut side B")).expect("parse");
    assert!(
        CarveraPost::new().render(&doc_ok).is_ok(),
        "valid M118 message containing A/B words must be allowed!"
    );
}


#[test]
fn wave11_in_file_probe_cannot_start_a_hand_loaded_cutter() {
    let mut job = load(&fixture("square20.json")).unwrap();
    job.rotary = Some(Default::default());
    job.operations[0].a = Some(0.0);
    job.tools[0].hand_loaded = true;
    for drop_tool in [true, false] {
        let probe = ProbeConfig { drop_tool, ..ProbeConfig::default() };
        let post = CarveraPost::new().with_probe(ProbeStyle::InFile, probe);
        let err = post.render(&job).unwrap_err().to_string();
        assert!(err.contains("hand-loaded") && err.contains("in-file probing"), "{err}");
    }
    let normal = CarveraPost::new().render(&job).unwrap();
    assert!(!normal.lines().any(|l| l.starts_with("M6 ")));
}

#[test]
fn wave17_full_circle_and_helical_turn_have_explicit_endpoints() {
    let job = r#"{
        "schema":"solidcraft-cam/toolpath/1", "units":"mm",
        "stock":{"size":[40,40,10], "origin":"top_center"},
        "tools":[{"id":"T1","type":"flat","diameter":3,"rpm":12000}],
        "operations":[{"id":"op1","type":"bore","tool":"T1",
            "settings":{"feed":800,"plunge":200},
            "segments":[
                {"kind":"rapid","to":[-5,0,-1]},
                {"kind":"arc","to":[-5,0,-1],"arc":{"center":[0,0],"clockwise":true}},
                {"kind":"arc","to":[-5,0,-3],"arc":{"center":[0,0],"clockwise":false}}
            ]
        }]
    }"#;
    for g in [render_grbl(job), CarveraPost::new().with_arcs().render(&load(job).unwrap()).unwrap()] {
        let arcs: Vec<_> = g.lines().filter(|l| l.starts_with("G2 ") || l.starts_with("G3 ")).collect();
        assert_eq!(arcs, [
            "G2 X25.000 I5.000 J0.000 F800",
            "G2 X15.000 I-5.000 J0.000",
            "G3 X25.000 Z-2.000 I5.000 J0.000",
            "G3 X15.000 Z-3.000 I-5.000 J0.000",
        ]);
    }
}

#[test]
fn wave17_rounded_collapsed_or_inconsistent_arc_becomes_feed() {
    for end in ["[5,0.0002,-1]", "[0,5.003,-1]"] {
        let job = r#"{
            "schema":"solidcraft-cam/toolpath/1", "units":"mm",
            "stock":{"size":[40,40,10], "origin":"top_center"},
            "tools":[{"id":"T1","type":"flat","diameter":3,"rpm":12000}],
            "operations":[{"id":"op1","type":"contour","tool":"T1",
                "settings":{"feed":800,"plunge":200},
                "segments":[
                    {"kind":"rapid","to":[5,0,-1]},
                    {"kind":"arc","to":END,"arc":{"center":[0,0],"clockwise":false}}
                ]
            }]
        }"#.replace("END", end);
        let g = render_grbl(&job);
        assert!(g.contains("\nG1 "), "{g}");
        assert!(!g.contains("\nG3 "), "{g}");
    }
}

#[test]
fn wave17_collapsed_helix_clamps_linear_descent_to_plunge_feed() {
    let job = r#"{
        "schema":"solidcraft-cam/toolpath/1", "units":"mm",
        "stock":{"size":[40,40,10], "origin":"top_center"},
        "tools":[{"id":"T1","type":"flat","diameter":3,"rpm":12000}],
        "operations":[{"id":"op1","type":"bore","tool":"T1",
            "settings":{"feed":800,"plunge":200},
            "segments":[
                {"kind":"rapid","to":[5,0,-1]},
                {"kind":"arc","to":[5,0.0002,-3],"feed":800,"arc":{"center":[0,0],"clockwise":false}},
                {"kind":"feed","to":[6,0,-3]}
            ]
        }]
    }"#;
    for text in [render_grbl(job), render_carvera(job), CarveraPost::new().with_arcs().render(&load(job).unwrap()).unwrap()] {
        let mut feeds = text.lines().filter(|l| l.starts_with("G1 "));
        let descent = feeds.next().expect("linearized descent");
        assert!(descent.contains(" Z-") && descent.ends_with(" F200"), "{text}");
        assert!(feeds.any(|line| line.contains("X26.000") && line.ends_with(" F800")), "{text}");
    }
}
