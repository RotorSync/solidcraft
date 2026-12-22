//! Reading a posted program back: the check that gates on the file instead of the plan.
//!
//! `cam.verify` walks the toolpath IR; the post then writes text. Every decision between the two —
//! which moves were written, where the work zero was subtracted, what each move's rate is, which
//! tool was loaded, whether an arc stayed an arc, which `M` and `G` words the machine will see — is
//! unverified unless something reads the text. These tests are that something, in both directions:
//!
//! * the **unit** tests build a document, post it with the real post, and hold the text to it —
//!   including the text with a line deleted, a block inserted or a word changed, which is the only
//!   way to prove the reader notices rather than agrees;
//! * the **command-surface** tests post real jobs through `cam.gcode.export` and assert on the
//!   reply's readback numbers *and* on the emitted bytes, with the card's own rules written out
//!   here rather than borrowed from the reader.
//!
//! The two rules the card states as assertions on the text are implemented twice on purpose: once
//! in [`super::cam_readback`] where the gate uses them, and once here in the scanner at the bottom
//! of this file. A test that asked the reader whether the reader was right would prove nothing.

use serde_json::{Value, json};

use super::{self as cam_readback, Posted};
use crate::Session;

use cam_post::PostProcessor as _;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-readback-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

// -------------------------------------------------------------------------------------------------
// The text, as the card's rules see it.
// -------------------------------------------------------------------------------------------------

/// A line's code, with both comment spellings removed — the same rule the card states for the
/// axis-word scan, and the same one `cam_readback` applies before it reads a word.
fn code_of(line: &str) -> String {
    let mut out = String::new();
    let mut in_paren = false;
    for c in line.chars() {
        match c {
            '(' if !in_paren => in_paren = true,
            ')' if in_paren => in_paren = false,
            ';' if !in_paren => break,
            c if !in_paren => out.push(c),
            _ => {}
        }
    }
    out
}

/// The value of one axis word on a line's code, as the file spells it.
fn word(line: &str, letter: char) -> Option<f64> {
    let code = code_of(line);
    let bytes = code.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let c = (bytes[i] as char).to_ascii_uppercase();
        i += 1;
        let start = i;
        if i < bytes.len() && (bytes[i] == b'-' || bytes[i] == b'+') {
            i += 1;
        }
        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
            i += 1;
        }
        if c == letter
            && let Ok(v) = code[start..i].parse::<f64>()
        {
            return Some(v);
        }
    }
    None
}

/// Every `G` word of a line's code, as the numbers the file spells.
fn g_words(line: &str) -> Vec<f64> {
    let code = code_of(line);
    let bytes = code.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        if !bytes[i].is_ascii_alphabetic() {
            i += 1;
            continue;
        }
        let letter = (bytes[i] as char).to_ascii_uppercase();
        i += 1;
        let start = i;
        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
            i += 1;
        }
        if letter == 'G' && i > start {
            if let Ok(n) = code[start..i].parse::<f64>() {
                out.push(n);
            }
        }
    }
    out
}

/// The numbers the machine does not implement in a program — length and cutter compensation — as
/// `(line, word)`.
fn compensation_words(text: &str) -> Vec<(usize, f64)> {
    let mut out = Vec::new();
    for (i, line) in text.lines().enumerate() {
        for g in g_words(line) {
            if [43.0, 49.0, 41.0, 42.0].iter().any(|w| (w - g).abs() < 1e-9) {
                out.push((i + 1, g));
            }
        }
    }
    out
}

/// The card's own rule for a 4th-axis word: `(?<![A-Za-z0-9.])[AB]-?\d` on the code with its
/// comments stripped. `(line, letter, value)` for every match.
fn fourth_axis_words(text: &str) -> Vec<(usize, char, f64)> {
    let mut out = Vec::new();
    for (i, line) in text.lines().enumerate() {
        let code = code_of(line);
        let bytes = code.as_bytes();
        for (at, b) in bytes.iter().enumerate() {
            let letter = (*b as char).to_ascii_uppercase();
            if letter != 'A' && letter != 'B' {
                continue;
            }
            // The look-behind: not preceded by a letter, a digit or a decimal point.
            if at > 0 {
                let prev = bytes[at - 1] as char;
                if prev.is_ascii_alphanumeric() || prev == '.' {
                    continue;
                }
            }
            let mut j = at + 1;
            if j < bytes.len() && bytes[j] == b'-' {
                j += 1;
            }
            if !bytes.get(j).is_some_and(u8::is_ascii_digit) {
                continue;
            }
            let start = at + 1;
            let mut k = start;
            if bytes[k] == b'-' {
                k += 1;
            }
            while k < bytes.len() && (bytes[k].is_ascii_digit() || bytes[k] == b'.') {
                k += 1;
            }
            if let Ok(v) = code[start..k].parse::<f64>() {
                out.push((i + 1, letter, v));
            }
        }
    }
    out
}

// -------------------------------------------------------------------------------------------------
// A document to post, and the post's own text.
// -------------------------------------------------------------------------------------------------

/// A small program: one tool, one pocket, a rapid, three cuts and an optional arc.
///
/// Written as the post's own JSON rather than through a session, because these tests are about the
/// reader and the emitter's contract with it — nothing here has to be planned to be posted.
fn document_json(arc: bool) -> Value {
    let mut segments = vec![
        json!({"kind": "rapid", "to": [0.0, 0.0, 2.0]}),
        json!({"kind": "feed", "to": [0.0, 0.0, -1.0], "feed": 200.0}),
        json!({"kind": "feed", "to": [10.0, 0.0, -1.0], "feed": 800.0}),
    ];
    if arc {
        // A half circle of radius 5 about (10, 5), counter-clockwise, ending at (10, 10).
        segments.push(json!({
            "kind": "arc",
            "to": [10.0, 10.0, -1.0],
            "feed": 800.0,
            "arc": {"center": [10.0, 5.0], "clockwise": false}
        }));
    } else {
        segments.push(json!({"kind": "feed", "to": [10.0, 10.0, -1.0], "feed": 800.0}));
    }
    json!({
        "schema": "solidcraft-cam/toolpath/1",
        "units": "mm",
        "machine": {"post": "carvera"},
        "stock": {"size": [40.0, 40.0, 10.0], "origin": "top_center"},
        "tools": [{"id": "T1", "type": "flat", "diameter": 3.175, "flutes": 2, "rpm": 9000.0}],
        "operations": [{
            "id": "pocket-1",
            "type": "pocket",
            "tool": "T1",
            "settings": {"feed": 800.0, "plunge": 200.0},
            "segments": segments
        }]
    })
}

/// [`document_json`] as the post reads it.
fn document(arc: bool) -> cam_post::model::Toolpath {
    serde_json::from_value(document_json(arc)).expect("the document is the post's own shape")
}

/// The document posted by the Carvera post, in chords (its default) or in real `G2`/`G3`.
fn posted_text(doc: &cam_post::model::Toolpath, arcs: bool) -> String {
    let post = if arcs { cam_post::CarveraPost::default().with_arcs() } else { cam_post::CarveraPost::default() };
    post.render(doc).expect("the document posts")
}

/// An `X` word as the file spells a **stock-frame** X: through the document's own work zero.
///
/// The fixture stock is zeroed at the top centre (`zero_in_frame` = `−size/2`), so a planned X of
/// 10 is written 30 and a test that searched for the planned number would be testing the frame
/// rather than the reader.
fn file_x(doc: &cam_post::model::Toolpath, x: f64) -> String {
    let frame = cam_post::emit::Frame::for_stock(&doc.stock).expect("the stock has a zero");
    format!("X{}", cam_post::emit::coord(frame.xy([x, 0.0, 0.0]).0))
}

/// What the comparison needs of a document posted by [`posted_text`].
fn posted<'a>(doc: &'a cam_post::model::Toolpath, arcs: bool) -> Posted<'a> {
    Posted {
        doc,
        frame: cam_post::emit::Frame::for_stock(&doc.stock).expect("the stock has a zero"),
        arcs: if arcs { cam_post::ArcMode::G2G3 } else { cam_post::ArcMode::Chord },
        z_change: cam_post::carvera::Z_CHANGE,
        lift: 0.0,
    }
}

// -------------------------------------------------------------------------------------------------
// The round trip
// -------------------------------------------------------------------------------------------------

#[test]
fn the_program_the_post_writes_reads_back_as_the_moves_the_document_states() {
    let doc = document(false);
    let text = posted_text(&doc, false);
    let rb = cam_readback::read(&text);
    let p = posted(&doc, false);
    let trip = cam_readback::round_trip(&p, &rb);
    assert!(trip.faults.is_empty(), "the post's own program is not its own plan: {:#?}", trip.faults);
    assert_eq!(trip.segments, 4, "four planned segments");
    assert_eq!(trip.carried.len(), 4, "one entry per planned segment");
    assert!(trip.carried.iter().all(Option::is_some), "every planned move is in the file: {:?}", trip.carried);
    assert!(rb.faults().is_empty(), "nothing in the text is a fault of its own: {:?}", rb.faults());
    assert_eq!(rb.arcs, 0, "no arcs planned, none written");
    assert_eq!(rb.slots, vec![1], "the file loads T1, once");
    // The moves the file has are the plan's plus the post's own scaffolding: it can never be fewer.
    assert!(rb.moves.len() >= trip.segments, "{} file moves for {} planned", rb.moves.len(), trip.segments);
}

#[test]
fn a_planned_move_the_file_does_not_have_is_named_by_the_plan_and_the_line_it_diverged_at() {
    let doc = document(false);
    let text = posted_text(&doc, false);
    // Delete the line that carries the third planned move: the cut along X.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let cut = lines.iter().position(|l| code_of(l).contains(&file_x(&doc, 10.0)) && code_of(l).starts_with("G1")).expect("the file has the cut");
    lines.remove(cut);
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(!trip.ok(), "a program missing a cut is not the program");
    let said = trip.faults.join("\n");
    // The ordinal may be the plan's own ("the plan's move 3 ends at …", when the next block is a
    // different move) or the missing form ("planned move 3 … has no block in the file", when the
    // file has nothing left to offer). Both name the move; the test is that one of them does.
    assert!(said.contains("move 3"), "the missing move is named by its ordinal: {said}");
    assert!(said.contains("has no block in the file") || said.contains("ends at"), "and the plan is what the file is held to: {said}");
    assert!(said.contains(&format!("line {}", cut + 1)), "and the line where the two part company is named: {said}");
}

#[test]
fn a_block_the_plan_never_asked_for_is_refused_with_its_line() {
    let doc = document(false);
    let text = posted_text(&doc, false);
    // A cut the document does not state, spliced in after the first cutting move.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let at = lines.iter().position(|l| code_of(l).starts_with("G1") && code_of(l).contains("Z-1.000")).expect("the plunge is in the file");
    lines.insert(at + 1, "G1 X99.000 Y99.000 F800".to_string());
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(!trip.ok(), "a cut the plan never asked for is a fault");
    let said = trip.faults.join("\n");
    assert!(said.contains(&format!("line {}", at + 2)), "the inserted block's own line is named: {said}");
    assert!(said.contains("the plan"), "and the plan is what it is held to: {said}");
}

#[test]
fn a_lifted_block_reads_back_as_the_arc_it_is_and_a_straight_move_in_its_place_does_not() {
    let doc = document(true);
    // Real interpolation: the file carries the arc as `G3` with `I`/`J`.
    let text = posted_text(&doc, true);
    let rb = cam_readback::read(&text);
    assert_eq!(rb.arcs, 1, "the plan has one arc and the file has one:\n{text}");
    assert!(text.contains("G3"), "the arc is written as an arc:\n{text}");
    let trip = cam_readback::round_trip(&posted(&doc, true), &rb);
    assert!(trip.faults.is_empty(), "an arc survives the round trip: {:#?}", trip.faults);
    assert_eq!(trip.carried.len(), 4);
    assert!(trip.carried[3].is_some(), "the arc is carried by the `G3` block: {:?}", trip.carried);

    // The same text with the arc's block turned into a straight move: the fault is the regression
    // the card is about — an arc that came out as a chord, named by its line.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let arc = lines.iter().position(|l| code_of(l).starts_with("G3")).expect("the arc block");
    lines[arc] = "G1 X10.000 Y10.000 Z-1.000 F800".to_string();
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    let trip = cam_readback::round_trip(&posted(&doc, true), &rb);
    assert!(!trip.ok(), "an arc that came out as a straight move is not the program");
    let said = trip.faults.join("\n");
    assert!(said.contains(&format!("line {}", arc + 1)), "the arc's line is named: {said}");
    assert!(said.contains("an arc that came out as a straight move"), "and what happened to it: {said}");
}

#[test]
fn a_chorded_arc_reads_back_as_the_same_arc_and_not_as_free_geometry() {
    let doc = document(true);
    let text = posted_text(&doc, false);
    let rb = cam_readback::read(&text);
    assert_eq!(rb.arcs, 0, "in chord mode the file carries no `G2`/`G3`");
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(trip.faults.is_empty(), "the chords are on the planned circle: {:#?}", trip.faults);
    assert!(trip.carried[3].is_some(), "and they are the plan's fourth move: {:?}", trip.carried);
    // A chord that leaves the arc by more than the post linearises at is refused: move one of the
    // chords a millimetre off the circle and the chain stops being the arc.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let chord = lines
        .iter()
        .position(|l| code_of(l).trim_start().starts_with("G1") && word(l, 'X').is_some_and(|x| x > 10.2) && word(l, 'Y').is_some())
        .expect("the chords of the arc run past X10.2");
    lines[chord] = format!("{} X1.500", lines[chord].trim_end());
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(!trip.ok(), "a chord off its circle is not the arc the plan states");
}

#[test]
fn descending_ramp_after_chorded_arc_respects_plunge_limit() {
    let mut d = document_json(true);
    let op = &mut d["operations"][0];
    op["settings"] = json!({"feed": 450.0, "plunge": 240.0});

    let segments = op["segments"].as_array_mut().unwrap();
    segments.push(json!({
        "kind": "feed",
        "to": [10.085365, 9.993, -1.35],
        "feed": 450.0
    }));
    segments.push(json!({
        "kind": "feed",
        "to": [10.2, 9.993, -1.35],
        "feed": 450.0
    }));

    let doc = serde_json::from_value(d).unwrap();
    let text = posted_text(&doc, false);
    assert!(text.contains("F247.082"), "expected plunge-limited ramp feed F247.082 in:
{text}");

    let p = posted(&doc, false);
    let rb = cam_readback::read(&text);
    let trip = cam_readback::round_trip(&p, &rb);

    assert!(trip.ok(), "{:#?}", trip.faults);
    assert!(trip.carried.iter().all(Option::is_some));

    // A genuinely incorrect ramp feed must still fail.
    let broken = text.replacen("F247.082", "F450", 1);
    let rb = cam_readback::read(&broken);
    assert!(!cam_readback::round_trip(&p, &rb).ok());
}

// -------------------------------------------------------------------------------------------------
// The assertions the card states on the text itself
// -------------------------------------------------------------------------------------------------

#[test]
fn g43_g49_g41_and_g42_are_refused_and_their_lines_are_named() {
    let doc = document(false);
    let text = posted_text(&doc, false);
    assert!(compensation_words(&text).is_empty(), "the post writes none of them:\n{text}");
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let end = lines.iter().position(|l| code_of(l).trim() == "M2").expect("the program end");
    for (k, word) in ["G43 H1", "G49", "G41 D1", "G42 D1"].iter().enumerate() {
        lines.insert(end + k, (*word).to_string());
    }
    let broken = format!("{}\n", lines.join("\n"));
    let found = compensation_words(&broken);
    assert_eq!(found.len(), 4, "the scanner finds all four: {found:?}");
    let rb = cam_readback::read(&broken);
    let faults = rb.faults();
    let said: Vec<String> = faults.iter().filter(|f| f.what.contains("G4")).map(|f| f.line_text()).collect();
    assert_eq!(said.len(), 4, "each is a fault of its own: {said:#?}");
    for (i, g) in [43, 49, 41, 42].iter().enumerate() {
        let line = end + i + 1;
        assert!(
            said.iter().any(|s| s.starts_with(&format!("line {line}:")) && s.contains(&format!("`G{g}`"))),
            "G{g} on line {line} is named: {said:#?}"
        );
    }
    // The language the operator reads says why, not just that.
    assert!(said.iter().all(|s| s.contains("firmware-side")), "{said:#?}");
}

#[test]
fn a_fourth_axis_word_is_a_fault_outside_the_park_and_the_parks_own_is_not() {
    let doc = document(false);
    let text = posted_text(&doc, false);
    assert!(fourth_axis_words(&text).is_empty(), "a 3-axis program writes no A or B word:\n{text}");

    // The same program with an `A` word dropped in at the cut: the reader refuses it, and the
    // card's own scan agrees that there is one.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let at = lines.iter().position(|l| code_of(l).starts_with("G1") && code_of(l).contains(&file_x(&doc, 10.0))).expect("a cut");
    lines.insert(at, "G0 A90.000".to_string());
    let broken = format!("{}\n", lines.join("\n"));
    assert_eq!(fourth_axis_words(&broken).len(), 1, "the card's scan finds the word");
    let faults = cam_readback::read(&broken).faults();
    assert_eq!(faults.len(), 1, "{faults:#?}");
    assert_eq!(faults[0].line, at + 1);
    assert!(faults[0].what.contains("4th-axis word outside an index block"), "{}", faults[0].what);

    // A rotary document is the one program that may write one, and the post puts it after the
    // machine-coordinate park that clears the chuck: the reader accepts exactly that shape.
    let rotary: cam_post::model::Toolpath = serde_json::from_value(json!({
        "schema": "solidcraft-cam/toolpath/1",
        "units": "mm",
        "machine": {"post": "carvera"},
        "stock": {"size": [40.0, 40.0, 10.0], "origin": "top_center"},
        "tools": [{"id": "T1", "type": "flat", "diameter": 3.175}],
        "rotary": {"axis": "A", "safe_y": -100.0, "clearance": 25.0},
        "operations": [
            {"id": "pocket-1", "type": "pocket", "tool": "T1", "a": 0.0,
             "settings": {"feed": 800.0, "plunge": 200.0},
             "segments": [{"kind": "rapid", "to": [0.0, 0.0, 2.0]}, {"kind": "feed", "to": [0.0, 0.0, -1.0], "feed": 200.0}]},
            {"id": "pocket-2", "type": "pocket", "tool": "T1", "a": 90.0,
             "settings": {"feed": 800.0, "plunge": 200.0},
             "segments": [{"kind": "rapid", "to": [0.0, 0.0, 2.0]}, {"kind": "feed", "to": [0.0, 0.0, -1.0], "feed": 200.0}]}
        ]
    }))
    .expect("the rotary document");
    let rotary_text = posted_text(&rotary, false);
    let words = fourth_axis_words(&rotary_text);
    // The post writes the index of **every** operation, the first (`A0`) included: the program
    // states which index it starts in rather than assuming the machine is already there.
    assert_eq!(words.len(), 2, "two indexes, two `A` words:\n{rotary_text}");
    assert_eq!(words[0].2, 0.0, "the first setup's index");
    assert_eq!(words[1].2, 90.0, "the second setup's index");
    let rb = cam_readback::read(&rotary_text);
    assert!(rb.faults().is_empty(), "an index after the park is not a fault: {:#?}", rb.faults());
    assert_eq!(rb.indexes.len(), 2);
    assert!(rb.indexes.iter().all(|w| w.after_park), "each follows the park that clears the chuck: {:?}", rb.indexes);

    // And the two rules agree rather than merely coexist: an operation that carries an index with
    // no rotary block is refused by the post's own gate, so the file can never be written in the
    // shape the reader would have to refuse.
    let mut loose = document_json(false);
    loose["operations"][0]["a"] = json!(90.0);
    let loose: cam_post::model::Toolpath = serde_json::from_value(loose).expect("still the post's shape");
    assert!(cam_post::validate(&loose).is_err(), "an index without a rotary block is refused by the post");
}

#[test]
fn a_machine_coordinate_park_and_a_probe_variable_are_counted_and_not_read_as_moves() {
    let doc = document(false);
    let text = posted_text(&doc, false);
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let at = lines.iter().position(|l| code_of(l).starts_with("G0")).expect("the opening rapid");
    lines.splice(
        at..at,
        [
            "M5".to_string(),
            "G4 S3".to_string(),
            "#<probe_z> = -12.345".to_string(),
            "G38.2 Z-20.000 F60".to_string(),
            "G53 G0 Y-100.000 Z-3.000".to_string(),
            // The zero the routine writes: arithmetic over registers, which this reader cannot and
            // must not evaluate. It is the machine's own block, counted, never a fault.
            "G10 L2 P0 X[[#101+#102]/2] Y[[#103+#104]/2] Z[#101-#2000]".to_string(),
            "M6 T1".to_string(),
        ],
    );
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    assert!(rb.faults().is_empty(), "the machine's own blocks are not faults of the program: {:#?}", rb.faults());
    assert_eq!(rb.machine_blocks, 4, "each is counted");
}

// -------------------------------------------------------------------------------------------------
// The command surface: real jobs, posted, and the reply's own numbers
// -------------------------------------------------------------------------------------------------

/// A 100 x 60 x 10 box with a facing pass and a pocket: enough to post, small enough to run.
///
/// The export is **forced**: a pocket planned 2 mm into a solid blank is a gouge to `cam.verify`,
/// and the gate that refuses it is not what these tests are about — the readback is, and it must
/// run on the file that was actually written. The findings the plan carries are compared with the
/// findings the file carries below (`same_findings`), which is the check the card asks for.
fn posted_box(name: &str, params: Value) -> (Session, Value, String, std::path::PathBuf) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let mut job = json!({
        // The rack the toolpath is checked against: a plan's operation names the cutter the machine
        // holds, and a job with an empty rack is refused by the post before anything is rendered.
        "tools": [{"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "rpm": 9000.0, "plunge": 200.0}]
    });
    if let Some(map) = params.as_object() {
        for (k, v) in map {
            job[k] = v.clone();
        }
    }
    run(&mut s, "cam.job.create", job);
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let path = scratch(name).join(format!("{name}.nc"));
    let reply = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    (s, reply, std::fs::read_to_string(&path).expect("the program was written"), path)
}

#[test]
fn a_posted_job_says_what_reading_its_own_file_back_found() {
    let (mut s, reply, text, path) = posted_box("numbers", json!({}));
    let rb = &reply["readback"];
    assert_eq!(rb["round_trip"], true, "the file is the plan: {reply}");
    assert_eq!(rb["same_findings"], true, "and the check fires the same on it: {reply}");
    assert!(rb["faults"].as_array().is_some_and(Vec::is_empty), "{reply}");
    assert!(rb["lines"].as_u64().unwrap() > 0, "{reply}");
    assert!(rb["planned"].as_u64().unwrap() > 0, "{reply}");
    // The file's blocks are the plan's moves, plus the blocks the post writes on its own (the park
    // before the tool change and the park before `M2`), less any planned move whose target is
    // where the tool already stands — a rounding the emitter writes no words for, which the check
    // names if it was more than a rounding. Every planned move of this file is carried; that is
    // what `round_trip` above asserts. What is asserted here is the arithmetic around it, so a
    // post that invented a cut or lost one could not pass.
    let moves = rb["moves"].as_u64().unwrap();
    let planned = rb["planned"].as_u64().unwrap();
    assert!(
        moves.abs_diff(planned) <= 4,
        "the file has {moves} blocks for {planned} planned moves: only the post's own parks and the \
         roundings the file cannot state may differ: {reply}"
    );
    assert_eq!(rb["slots"].as_array().map(Vec::len), Some(1), "one tool, one slot: {reply}");
    // The assertions the card states, on the bytes rather children of the reply.
    assert!(compensation_words(&text).is_empty(), "no compensation word:\n{text}");
    assert!(fourth_axis_words(&text).is_empty(), "no 4th-axis word:\n{text}");
    assert!(text.contains("G21 G90 G94 G17"), "the dialect's mode line:\n{text}");
    // The numbers in the reply are the file's own.
    assert_eq!(reply["lines"].as_u64().unwrap() as usize, text.lines().count());
    let _ = std::fs::remove_file(&path);
    // The session is used, so a caller sees this exercised the command and not a helper.
    let _ = run(&mut s, "cam.job", json!({}));
}

#[test]
fn a_corner_zero_is_subtracted_into_every_coordinate_and_read_back_at_its_planned_place() {
    // The same job with the work zero moved from the middle of the top face to the blank's
    // bottom-left-bottom corner: every X, Y and Z word in the file shifts, and the readback has to
    // put them back where the plan states them. This is the offset subtraction the card names.
    let (_s, centred, centred_text, centred_path) = posted_box("zero-centred", json!({}));
    assert_eq!(centred["readback"]["round_trip"], true, "{centred}");
    let (mut s, _corner, _corner_text, corner_path) = posted_box("zero-corner", json!({}));
    run(&mut s, "cam.job.origin", json!({"kind": "stock_corner", "corner": "bottom_left", "side": "bottom"}));
    let again = run(&mut s, "cam.gcode.export", json!({"path": corner_path.to_string_lossy(), "force": true}));
    assert_eq!(again["readback"]["round_trip"], true, "a corner zero is subtracted, not mangled: {again}");
    assert_eq!(again["readback"]["same_findings"], true, "and the check fires on the file as on the plan: {again}");
    assert_eq!(again["readback"]["faults"].as_array().map(Vec::len), Some(0), "{again}");
    // The two programs are not the same bytes: the zero moved, which is the point of the test.
    let moved = std::fs::read_to_string(&corner_path).expect("the corner program");
    assert_ne!(moved, centred_text, "the zero moved and the numbers with it");
    // And the file is not in the stock frame any more: the plan's lowest cut is 2 mm below the top
    // of a 10 mm blank, so a zero at its bottom writes that cut at 8 mm, not at -2.
    assert!(!moved.contains("Z-2.000"), "the stock-frame number is not in the file:\n{moved}");
    let _ = std::fs::remove_file(&centred_path);
    let _ = std::fs::remove_file(&corner_path);
}

#[test]
fn an_air_cut_reads_back_as_the_same_program_with_every_z_lifted() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "rpm": 9000.0, "plunge": 200.0}]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let dir = scratch("air-cut");
    let cutting = dir.join("cutting.nc");
    let air = dir.join("air.nc");
    let first = run(&mut s, "cam.gcode.export", json!({"path": cutting.to_string_lossy(), "force": true}));
    assert_eq!(first["readback"]["round_trip"], true, "{first}");
    let lifted = run(&mut s, "cam.gcode.export", json!({"path": air.to_string_lossy(), "air_cut": true, "force": true}));
    assert_eq!(lifted["readback"]["round_trip"], true, "an air cut reads back as the same program: {lifted}");
    assert_eq!(lifted["readback"]["faults"].as_array().map(Vec::len), Some(0), "{lifted}");
    let cut_text = std::fs::read_to_string(&cutting).expect("the cutting program");
    let air_text = std::fs::read_to_string(&air).expect("the air-cut program");
    assert!(air_text.contains("AIR CUT"), "the file says what it is:\n{air_text}");
    assert_ne!(cut_text, air_text, "and it is not the cutting program");
}
#[test]
fn the_pinned_e13g_job_reads_back_move_for_move_and_the_check_fires_the_same_on_it() {
    // The card's own acceptance run, on the real part: the pinned E13g job — a facing pass, the
    // pocket round the boss and the bore, ~38 600 moves — posted, then read back. Everything below
    // is asserted on the **file** and on the reply's readback numbers, never on the plan alone.
    let mut s = Session::default();
    let dir = scratch("e13g-readback");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let j = run(&mut s, "cam.job", json!({}));
    let ops: Vec<&str> = j["job"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ops, vec!["face-1", "pocket-boss", "bore-1"], "the pinned job is restored whole: {j}");

    let path = dir.join("e13g.nc");
    // Forced, because the pinned job is not clean today (`cam.verify` finds uncut material on it,
    // gated by its own card). The plan's findings are the datum: the readback has to find the same
    // ones in the file. A gate that refused the write would hide the comparison this test is for.
    let reply = run(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    assert_eq!(reply["check"]["forced"], true, "the post was forced past the plan's own findings: {reply}");
    assert!(reply["check"]["failures"].as_array().is_some_and(|f| !f.is_empty()), "and the plan's findings are in the reply: {reply}");

    // What reading the file back found, in the reply's own numbers.
    let rb = &reply["readback"];
    assert_eq!(rb["round_trip"], true, "the file is the plan, move for move: {reply}");
    assert_eq!(rb["same_findings"], true, "and the check fires on it exactly as on the plan: {reply}");
    assert!(rb["faults"].as_array().is_some_and(Vec::is_empty), "no fault: {reply}");
    assert_eq!(rb["notes"].as_array().map(Vec::len), Some(0), "and nothing passed over: {reply}");
    let planned = rb["planned"].as_u64().expect("planned");
    let moves = rb["moves"].as_u64().expect("moves");
    assert!(planned > 30_000, "the pinned job is the big one: {planned} planned moves");
    assert!(moves >= planned, "{moves} file moves for {planned} planned: the post adds its own lifts, retracts and parks");
    assert_eq!(rb["slots"].as_array().and_then(|s| s.first()).and_then(Value::as_i64), Some(1), "one tool, slot 1: {reply}");

    // The assertions the card states, on the emitted text itself.
    assert!(compensation_words(&text).is_empty(), "no `G43`/`G49`/`G41`/`G42` in the program");
    assert!(fourth_axis_words(&text).is_empty(), "no `A`/`B` word outside an index in the program");
    // The post's own count and the file's agree: every planned arc is carried by one block (here,
    // a chain of chords, because this machine's post linearises), and the reply says how many.
    let planned_arcs = rb["planned_arcs"].as_u64().expect("planned_arcs");
    assert!(planned_arcs > 0, "the bore asks for arcs and the plan states them: {reply}");
    assert_eq!(rb["arcs"].as_u64(), Some(0), "the Carvera post linearises arcs by default: {reply}");

    // The same document through the post that keeps arcs as arcs: every planned arc is a `G2`/`G3`
    // block in the file, and it still reads back as the plan. This is the regression the card
    // names — an arc must not decay into a polygon during this work.
    let grbl_path = dir.join("e13g-grbl.nc");
    let arcs = run(&mut s, "cam.post", json!({"path": grbl_path.to_string_lossy(), "post": "grbl", "force": true}));
    let arc_text = std::fs::read_to_string(&grbl_path).expect("the grbl program was written");
    assert_eq!(arcs["readback"]["round_trip"], true, "arcs read back as arcs: {arcs}");
    assert_eq!(arcs["readback"]["same_findings"], true, "{arcs}");
    let doc = crate::cmd::cam::post::document_of(s.cam.as_ref().unwrap(), Some(0)).unwrap();
    let turns = doc.operations.iter().flat_map(|op| op.segments.windows(2))
        .filter(|pair| pair[1].kind == "arc" && (pair[0].to[0] - pair[1].to[0]).hypot(pair[0].to[1] - pair[1].to[1]) < 1e-9)
        .count() as u64;
    assert_eq!(arcs["readback"]["arcs"].as_u64(), Some(planned_arcs + turns), "two native blocks per whole turn: {arcs}");
    assert!(arc_text.contains("G2") || arc_text.contains("G3"), "the file carries real interpolation");
    assert!(compensation_words(&arc_text).is_empty(), "and still no compensation word");
    assert!(fourth_axis_words(&arc_text).is_empty(), "and still no 4th-axis word");
}

// ------------------------------------------------------------------------------------------------
// The tabbed sheet contour: a plan and a file that must pair by endpoint, not by ordinal
// ------------------------------------------------------------------------------------------------

/// The card's own job (t_2437b5b6): a 42.651 x 20.499 x 9.525 strip cut 10.025 deep — 0.5 mm
/// through its own underside — with four 5 mm holding tabs 0.762 mm high. The blank-0p5 sheet
/// program that `cam.post` refused, on a job whose `cam.verify` is clean.
///
/// Nothing about the geometry is special and nothing about it gouges. What it has is a **tab
/// bridge**, and the plan of a bridge carries moves a rounding apart — the one the file can state
/// and the one it cannot.
fn tabbed_strip(name: &str) -> (Session, std::path::PathBuf) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 42.651, "width": 20.499, "height": 9.525}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [47.824, 25.672, 10.025],
            "part_offset": [0.0, 0.0, 0.5],
            "material": "pvc",
            "tools": [{
                "number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flutes": 1,
                "flute_length": 17.0, "overall_length": 38.0, "rpm": 12000.0,
                "plunge": 200.0, "feed": 800.0, "stepdown": 3.0
            }]
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "side": "outside", "depth": 10.025, "stepdown": 3.0,
            "tabs": {"count": 4, "width": 5.0, "height": 0.762}
        }),
    );
    let path = scratch(name).join(format!("{name}.nc"));
    (s, path)
}

/// `tabbed_strip`'s tab top in the stock frame: the 10.025 cut less the 0.762 tab.
const TABBED_TAB_TOP: f64 = -10.025 + 0.762;

#[test]
fn a_tabbed_contour_posts_without_force_on_the_first_attempt_and_on_the_second() {
    let (mut s, path) = tabbed_strip("tabbed-post");
    let mut verdicts = Vec::new();
    let mut last = Value::Null;
    for attempt in 1..=2 {
        let reply = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
        assert_eq!(reply["check"]["verdict"], "OK", "attempt {attempt} refused a correct program: {reply}");
        assert_eq!(reply["check"]["forced"], false, "attempt {attempt} was not a forced post: {reply}");
        assert_eq!(reply["readback"]["round_trip"], true, "attempt {attempt}: {reply}");
        assert!(reply["readback"]["faults"].as_array().is_some_and(Vec::is_empty), "attempt {attempt}: {reply}");
        verdicts.push(reply["check"]["verdict"].as_str().unwrap_or_default().to_string());
        last = reply;
    }
    assert_eq!(verdicts[0], verdicts[1], "the same job must post the same verdict twice: {verdicts:?}");

    let text = std::fs::read_to_string(&path).expect("the program was written");
    // The bridge the check used to blame is in the file: the cutter lifts to the tab top and runs
    // along it, once per tab.
    let at_tab: Vec<&str> = text
        .lines()
        .filter(|l| word(l, 'Z').is_some_and(|z| (z - TABBED_TAB_TOP).abs() < 1e-6))
        .collect();
    assert!(at_tab.len() >= 4, "four tabs are cut at Z{TABBED_TAB_TOP} mm, found {}:\n{text}", at_tab.len());
    assert!(text.trim_end().ends_with("M2"), "the program ends with `M2`:\n{text}");
    // The reply's line count is the file's, not the post's idea of it.
    assert_eq!(last["lines"].as_u64().map(|n| n as usize), Some(text.lines().count()), "the reply counts the file it wrote: {last}");
}

#[test]
fn a_tabbed_contour_holds_no_move_shorter_than_the_program_can_state() {
    // A move that changes no axis by more than a micron writes words that say where the tool
    // already is, and a file cannot state it: the planner merges it into the move that follows so
    // the plan and the text agree by construction. A plan that kept one put the read-back a block
    // out of step and refused the program (t_2437b5b6).
    //
    // Measured on **the document the post reads**, not on `cam.path`'s view of it: the viewer
    // chords arcs into line segments for the picture, and the joints of those chords are the
    // viewer's arithmetic, not the plan's. The post is held to the segments below.
    let (s, _path) = tabbed_strip("tabbed-resolution");
    let job = s.cam.as_ref().expect("the job");
    let doc = crate::cmd::cam::post::document_of(job, Some(0)).expect("the document the post reads");
    let mut count = 0usize;
    let mut shortest = f64::INFINITY;
    let mut worst = String::new();
    for op in &doc.operations {
        let mut prev: Option<[f64; 3]> = None;
        for seg in &op.segments {
            count += 1;
            if let Some(from) = prev {
                let delta = (0..3).map(|k| (from[k] - seg.to[k]).abs()).fold(0.0_f64, f64::max);
                if delta < shortest {
                    shortest = delta;
                    worst = format!("`{}` {from:?} -> {:?} ({})", op.id, seg.to, seg.kind);
                }
            }
            prev = Some(seg.to);
        }
    }
    assert!(count > 100, "the contour is a real path: {count} moves");
    assert!(shortest > 1e-3, "the plan carries a {shortest:e} mm move the file cannot state: {worst}");
}

/// A tab bridge as the plan states it: down to depth, up over the tab, along it, and back down —
/// four moves a file must carry one block each.
///
/// The shape and the numbers are the card's, at a shallower depth so the document needs no stock
/// allowance under it. Written as the post's own JSON, because the check is what is under test
/// here: the planner's side of the fix is the test above.
fn tabbed_document() -> cam_post::model::Toolpath {
    serde_json::from_value(json!({
        "schema": "solidcraft-cam/toolpath/1",
        "units": "mm",
        "machine": {"post": "carvera"},
        "stock": {"size": [40.0, 40.0, 10.0], "origin": "top_center"},
        "tools": [{"id": "T1", "type": "flat", "diameter": 3.175, "flutes": 2, "rpm": 9000.0}],
        "operations": [{
            "id": "contour-1",
            "type": "contour",
            "tool": "T1",
            "settings": {"feed": 800.0, "plunge": 200.0},
            "segments": [
                {"kind": "rapid", "to": [0.0, 0.0, 2.0]},
                {"kind": "feed", "to": [0.0, 0.0, -5.0], "feed": 200.0},
                {"kind": "feed", "to": [16.495, 11.838, -5.0], "feed": 800.0},
                {"kind": "feed", "to": [15.042, 11.838, -4.0], "feed": 800.0},
                {"kind": "feed", "to": [10.042, 11.838, -4.0], "feed": 800.0},
                {"kind": "feed", "to": [7.542, 11.838, -5.0], "feed": 800.0},
                {"kind": "feed", "to": [0.0, 11.838, -5.0], "feed": 800.0}
            ]
        }]
    }))
    .expect("the document is the post's own shape")
}

/// The tab run's block in a posted [`tabbed_document`]: the one `G1` that moves in X at the tab
/// height and states no `Z` word.
fn tab_run_line(text: &str) -> usize {
    let want = format!("X{}", cam_post::emit::coord(10.042 + 20.0));
    text.lines()
        .position(|l| code_of(l).trim_start().starts_with("G1") && code_of(l).contains(&want) && word(l, 'Z').is_none())
        .expect("the tab run's block")
}

#[test]
fn a_planned_move_the_file_has_no_block_for_is_named_by_the_plan_and_the_rest_still_pairs() {
    let doc = tabbed_document();
    let text = posted_text(&doc, false);
    let rb = cam_readback::read(&text);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(trip.faults.is_empty(), "the bridge is the plan, move for move: {:#?}", trip.faults);
    assert_eq!(trip.segments, 7, "seven planned moves");
    assert!(trip.carried.iter().all(Option::is_some), "every one of them is in the file: {:?}", trip.carried);

    // One block gone: the tab run's. The plan still has the move, so the file is a move short and
    // every block after it is one place early in the ordinal pairing. The check has to name the
    // move that lost its block — move 5 — by the plan's own number, and keep pairing the rest.
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let tab = tab_run_line(&text);
    lines.remove(tab);
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert_eq!(trip.faults.len(), 1, "one block gone is one fault, not a wall of them: {:#?}", trip.faults);
    let said = &trip.faults[0];
    assert!(said.contains("the plan's move 5"), "the move the file has no block for is named by the plan: {said}");
    assert!(said.contains("has no block in the file"), "{said}");
    assert!(said.contains(&format!("line {}", tab + 1)), "and the line the file went straight on at: {said}");
    assert!(trip.carried[4].is_none(), "move 5 is not carried: {:?}", trip.carried);
    assert!(trip.carried[5..].iter().all(Option::is_some), "every move after it still pairs: {:?}", trip.carried);
}

#[test]
fn a_move_the_post_wrote_a_hundredth_of_a_millimetre_off_is_caught_and_its_line_is_named() {
    let doc = tabbed_document();
    let text = posted_text(&doc, false);
    let tab = tab_run_line(&text);
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    // The tab run now ends 0.01 mm further along X than the plan states. The feed is modal, so the
    // block needs no `F` word of its own.
    lines[tab] = format!("G1 X{}", cam_post::emit::coord(10.042 + 0.01 + 20.0));
    let broken = format!("{}\n", lines.join("\n"));
    let rb = cam_readback::read(&broken);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(!trip.ok(), "a program a hundredth of a millimetre off is not the program");
    let said = trip.faults.join("\n");
    assert!(said.contains(&format!("line {}", tab + 1)), "the offending line is named: {said}");
    assert!(said.contains("the plan's move 5"), "and the planned move it stands for: {said}");
    assert!(trip.faults.len() <= 2, "and the rest of the program still pairs: {:#?}", trip.faults);
}

/// **The identity banner is a comment like any other — and a file without one still reads.**
///
/// A posted program now opens with six lines naming its version, build, job revision, export time
/// and role. `cam_readback` must parse the file with them exactly as without them: same moves, same
/// tools, same operation list. The control is the same text with those six lines cut out, which is
/// what every program posted before this feature is; the readback that gates a post cannot start
/// refusing the files the shop already has.
#[test]
fn the_identity_banner_reads_back_untouched_and_a_bannerless_file_still_reads() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "rpm": 9000.0, "plunge": 200.0}]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let dir = scratch("identity-banner");
    let path = dir.join("bannered.nc");
    let reply = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    assert_eq!(reply["readback"]["round_trip"], true, "the bannered file round-trips: {reply}");
    let text = std::fs::read_to_string(&path).expect("the program");

    const FIELDS: [&str; 6] = ["( version ", "( build ", "( job ", "( revision ", "( exported ", "( file role "];
    let identity: Vec<&str> = text
        .lines()
        .filter(|line| FIELDS.iter().any(|field| line.starts_with(field)))
        .collect();
    assert_eq!(identity.len(), FIELDS.len(), "one line per field:\n{text}");
    // Every identity line is before the first G word, which is the post's own contract.
    let first_g = text.lines().position(|l| !l.trim_start().starts_with('(')).expect("a mode line");
    let last_field = text.lines().position(|l| l.starts_with("( file role ")).expect("the role line");
    assert!(last_field < first_g, "the identity block is above the program:\n{text}");

    let bare: String = text
        .lines()
        .filter(|line| !identity.contains(line))
        .map(|line| format!("{line}\n"))
        .collect();
    let bannered = cam_readback::read(&text);
    let plain = cam_readback::read(&bare);
    assert!(bannered.unreadable.is_empty(), "the banner is not prose the reader trips on: {:#?}", bannered.unreadable);
    assert_eq!(bannered.moves.len(), plain.moves.len(), "same motions");
    assert_eq!(bannered.slots, plain.slots, "same tools");
    for (with, without) in bannered.moves.iter().zip(&plain.moves) {
        assert_eq!(with.to, without.to, "same place");
        assert_eq!(with.kind, without.kind, "same move kind");
        assert_eq!(with.feed, without.feed, "same rate");
        assert_eq!(with.slot, without.slot, "same cutter");
        // Six comment lines above every motion: every line number moves by exactly that, which is
        // the offset the check's findings and the sheet's resume table count from.
        assert_eq!(with.line, without.line + identity.len(), "six header lines above every move");
    }

    // The same document posts both, so the operation each file move belongs to is the same list.
    let job = s.cam.as_ref().expect("the job");
    let doc = crate::cmd::cam::post::document_of(job, Some(0)).expect("the document");
    let frame = cam_post::emit::Frame::for_stock(&doc.stock).expect("a frame");
    let posted = Posted {
        doc: &doc,
        frame,
        arcs: cam_post::ArcMode::Chord,
        z_change: 25.0,
        lift: 0.0,
    };
    let one = cam_readback::round_trip(&posted, &bannered);
    let two = cam_readback::round_trip(&posted, &plain);
    assert!(one.ok(), "the bannered file is the plan: {:#?}", one.faults);
    assert!(two.ok(), "the banner-less file is the plan: {:#?}", two.faults);
    assert_eq!(one.op_of, two.op_of, "identical operation lists");
}

#[test]
fn helix_interpolates_from_start_and_missing_modal_rate_is_refused() {
    let pts = cam_readback::arc_points([5., 0., 1.], [-5., 0., -2.], [0., 0.], false, 0.01);
    for (k, p) in pts.iter().enumerate() {
        assert!((p[2] - (1.0 - 3.0 * (k + 1) as f64 / pts.len() as f64)).abs() < 1e-9);
    }
    let doc = document(false);
    let text = posted_text(&doc, false).replacen("F200", "", 1);
    let rb = cam_readback::read(&text);
    assert!(!cam_readback::round_trip(&posted(&doc, false), &rb).ok());
    assert!(!rb.faults().is_empty());
}

#[test]
fn degenerate_arc_requires_its_rate() {
    let doc = document(false);
    let post = posted(&doc, false);
    let rb = cam_readback::read(
        "G0 X0 Y0 Z0
G1 X1 F200
",
    );
    let k = rb.moves.len() - 1;
    let target = post.stock(rb.moves[k].to);
    for rate in [200.0, 400.0] {
        let result = cam_readback::chord_chain(
            &post,
            &rb,
            &mut k.clone(),
            &mut vec![0; k + 1],
            0,
            [0.; 3],
            target,
            [0.; 2],
            false,
            Some(rate),
        );
        assert_eq!(result.is_ok(), rate == 200.0);
    }
}

#[test]
fn full_circle_helix_direction_and_intermediate_z_are_verified() {
    for cw in [true, false] {
        let pts = cam_readback::arc_points([5., 0., 0.], [5., 0., -2.], [0., 0.], cw, 0.01);
        assert_eq!(pts[0][1] < 0., cw);
        assert!((pts.last().unwrap()[2] + 2.).abs() < 1e-9);
        let mut value = document_json(true);
        let arc = &mut value["operations"][0]["segments"][3];
        arc["to"] = json!([10.0, 0.0, -3.0]);
        arc["arc"]["clockwise"] = json!(cw);
        let doc = serde_json::from_value(value).unwrap();
        let post = posted(&doc, false);
        let mut rb = cam_readback::read(&posted_text(&doc, false));
        let trip = cam_readback::round_trip(&post, &rb);
        assert!(trip.ok(), "{:?}", trip.faults);
        let k = trip.carried[3].unwrap() - 2;
        rb.moves[k].to[2] += 0.15;
        let bad = cam_readback::round_trip(&post, &rb);
        assert!(bad.faults.iter().any(|f| f.contains("helix")), "{:?}", bad.faults);
    }
}

#[test]
fn wave9_spindle_timeline_checks_direction_position_and_dwell() {
    let mut doc = document(false);
    doc.machine.spindle = Some("m4".into());
    let text = posted_text(&doc, false);
    let check = |s: &str| cam_readback::round_trip(&posted(&doc, false), &cam_readback::read(s)).faults;
    let p = text.replace("G4 S3", "G4 P3");
    assert!(check(&text).is_empty());
    assert!(!check(&p).is_empty());
    assert!(check(&text.replace("G4 S3", "G4 P3000")).is_empty());
    assert!(cam_readback::read(&p).spindle.iter().any(|w| w.word.on && !w.word.clockwise && w.word.dwell_s == 0.003));
    let grbl = cam_readback::read_for_post(&p, "grbl");
    assert!(cam_readback::round_trip(&posted(&doc, false), &grbl).faults.is_empty());
    assert!(!check(&text.replace("M4 S", "M3 S")).is_empty());
    assert!(!check(&p.replacen("G4 P3", "G4 P0.3", 1)).is_empty());
    assert!(!check(&text.replacen("G4 S3", "G4 S3.5", 1)).is_empty());
    assert_eq!(cam_readback::read("M4 S5000\nG1 X1 F100\nG4 P3").spindle[0].word.dwell_s, 0.);
    let raw = cam_readback::read("M4 S5000\nS4500\nG1 X1 F100 M5");
    assert_eq!(raw.spindle[1].word.line(), "M4 S4500");
    assert!(!raw.spindle[2].word.on);
    assert!(!check(&text.replace("G4 S3", "G4 S3\nS4500")).is_empty());
}

#[test]
fn wave9_tool_change_must_precede_spindle_restart() {
    for direction in ["M3", "M4"] {
        let mut doc = document(false);
        doc.machine.spindle = Some(direction.to_lowercase());
        let text = posted_text(&doc, false);
        let check = |s: &str| cam_readback::round_trip(&posted(&doc, false), &cam_readback::read(s)).faults;
        assert!(check(&text).is_empty());
        let selected = text.replace("M6 T1", "T1");
        assert!(cam_readback::read(&selected).tool_changes.is_empty());
        assert!(!check(&selected).is_empty());
        let start = format!("{direction} S9000\nG4 S3");
        let moved = text.replace("M6 T1", "").replace(&start, &format!("{start}\nM6 T1"));
        assert!(check(&moved).iter().any(|e| e.contains("tool change timeline")));
    }
}

#[test]
fn wave9_carvera_in_file_probe_drop_precedes_cutting_tools() {
    let mut doc = document(false);
    // The Carvera post permits in-file M495 A/B words only in rotary programs.
    doc.rotary = Some(Default::default());
    doc.operations[0].a = Some(0.0);
    let text = cam_post::CarveraPost::default()
        .with_probe(cam_post::ProbeStyle::InFile, cam_post::ProbeConfig::default())
        .render(&doc)
        .unwrap();
    assert!(text.lines().any(|l| l == "M6 T-1"));
    let rb = cam_readback::read(&text);
    assert!(rb.faults().is_empty(), "{:?}", rb.faults());
    assert_eq!(rb.slots, vec![1]);
    assert_eq!(rb.indexes.len(), 1);
    let post = posted(&doc, false);
    let trip = cam_readback::round_trip(&post, &rb);
    assert!(trip.ok(), "{:?}", trip.faults);
    let extra = text.replacen("M6 T1", "M6 T1\nM6 T-1", 1);
    assert!(!cam_readback::round_trip(&post, &cam_readback::read(&extra)).ok());
}

#[test]
fn wave9_tool_change_dwell_cannot_satisfy_spindle_stop() {
    let doc = document(false);
    let text = posted_text(&doc, false)
        .replacen("G4 S3\n", "", 1)
        .replacen("M6 T1", "M6 T1 G4 S3", 1);
    let rb = cam_readback::read(&text);
    assert_eq!(rb.spindle[0].word.dwell_s, 0.0);
    let trip = cam_readback::round_trip(&posted(&doc, false), &rb);
    assert!(trip.faults.iter().any(|f| f.contains("spindle timeline expected M5")), "{:?}", trip.faults);
}

#[test]
fn wave11_probe_drop_invalidates_hand_loaded_first_cutter() {
    let mut doc = document(false);
    doc.rotary = Some(Default::default());
    doc.operations[0].a = Some(0.);
    let probe = cam_post::CarveraPost::default()
        .with_probe(cam_post::ProbeStyle::InFile, cam_post::ProbeConfig::default());
    let atc = probe.render(&doc).unwrap();
    assert!(atc.contains("M6 T-1"));
    doc.tools[0].hand_loaded = true;
    assert!(probe.render(&doc).is_err());
    let post = posted(&doc, false);
    let normal = cam_readback::read(&posted_text(&doc, false));
    assert!(cam_readback::round_trip(&post, &normal).ok());
    // Reproduce the old file and a bare probe drop without registration.
    for text in [atc.replacen("M6 T1", "", 1), format!("M6 T-1\n{}", posted_text(&doc, false))] {
        let rb = cam_readback::read(&text);
        assert!(rb.faults().iter().any(|f| f.what.contains("cutter load")));
        let trip = cam_readback::round_trip(&post, &rb);
        assert!(trip.faults.iter().any(|f| f.contains("hand-loaded")));
    }
}

#[test]
fn wave17_native_turn_replays_rounded_blocks_and_rejects_mutations() {
    for z in [-1.0, -3.0] {
        let mut value = document_json(true);
        let segments = &mut value["operations"][0]["segments"];
        segments[2]["to"] = json!([10.0003, 0.0, -1.0]);
        segments[3]["to"] = json!([10.0003, 0.0, z]);
        segments[3]["arc"]["center"] = json!([10.0003, 5.0002]);
        let doc = serde_json::from_value(value).unwrap();
        let post = posted(&doc, true);
        let text = posted_text(&doc, true);
        let rb = cam_readback::read(&text);
        let trip = cam_readback::round_trip(&post, &rb);
        assert!(trip.ok(), "{:?}", trip.faults);
        assert_eq!(rb.arcs, 2);
        let k = trip.carried[3].unwrap();
        let program = cam_readback::program_of(&Default::default(), &rb, &trip, &post, 0.01);
        for block in &rb.moves[k-1..=k] {
            let mut moves = program.moves.iter().filter(|m| m.line as usize == block.line);
            let first = moves.next().unwrap();
            assert_eq!(first.from, post.stock(block.from.unwrap()));
            assert_eq!(moves.last().unwrap().to, post.stock(block.to));
        }
        for changed in [
            text.replacen("J5.000", "J5.001", 1),
            text.replacen("J-5.000", "J-5.001", 1),
            text.replacen("G3 ", "G2 ", 1),
            text.replacen("Y30.000", "Y30.005", 1),
            text.replacen("Y30.000", "", 1),
        ] {
            assert_ne!(text, changed, "{text}");
            assert!(!cam_readback::round_trip(&post, &cam_readback::read(&changed)).ok(), "{changed}");
        }
        if z == -3.0 {
            let changed = text.replacen("Z-2.000", "Z-2.200", 1);
            assert!(!cam_readback::round_trip(&post, &cam_readback::read(&changed)).ok());
        }
    }
}

#[test]
fn wave17_collapsed_native_endpoint_reads_as_one_feed() {
    let mut value = document_json(true);
    value["operations"][0]["segments"][3]["to"] = json!([10.0002, 0.0, -1.0]);
    let doc = serde_json::from_value(value).unwrap();
    let rb = cam_readback::read(&posted_text(&doc, true));
    assert_eq!(rb.arcs, 0);
    let trip = cam_readback::round_trip(&posted(&doc, true), &rb);
    assert!(trip.ok(), "{:?}", trip.faults);
}

#[test]
fn wave17_tiny_sweep_helix_rejects_intermediate_z_excursion() {
    let mut value = document_json(true);
    value["operations"][0]["segments"][3]["to"] = json!([10.0002, 0.0, -3.0]);
    let doc = serde_json::from_value(value).unwrap();
    for native in [false, true] {
        let text = posted_text(&doc, native);
        let rb = cam_readback::read(&text);
        let post = posted(&doc, native);
        let trip = cam_readback::round_trip(&post, &rb);
        assert!(trip.ok(), "{:?}\n{text}", trip.faults);
        let first = trip.carried[2].unwrap() + 1;
        assert_eq!(rb.moves[first].feed, Some(200.0));
        let mut fast = rb.clone();
        fast.moves[first].feed = Some(800.0);
        assert!(!cam_readback::round_trip(&post, &fast).ok());
        if !native {
            assert_eq!(trip.carried[3], Some(first + 3));
            for z in [-9.5, -2.25] {
                let mut excursion = rb.clone();
                excursion.moves[first].to[2] = z;
                let bad = cam_readback::round_trip(&post, &excursion);
                assert!(bad.faults.iter().any(|f| f.contains("helix")), "{:?}", bad.faults);
            }
        }
    }
}

#[test]
fn wave20_every_probe_requires_stopped_spindle() {
    for code in ["G10 L2 P0 X[#101]M3", "M4 S[#100]", "M05 X[1]"] {
        let rb = cam_readback::read(code);
        assert!(!rb.faults().is_empty());
        assert_eq!(rb.spindle.len(), 1);
        assert_eq!(rb.spindle[0].word.on, !code.starts_with("M05"));
    }
    for unsafe_block in ["M3 S5000", "M4 S5000", "M3 S[#101]", "G10 L2 P0 X[#101]M4",
                         "#101=#5021 M05", "G38.2 Z-1 M3", "M03[#2]", "M3 S1\nM5"] {
        let program = format!("M5\nG4 S3\nM493.2 T999990\nG38.2 X1 F30\nM6 T1\n{unsafe_block}\nG38.2 Z-2 F40");
        assert!(!cam_readback::read(&program).faults().is_empty(), "{program}");
    }
    for nc in ["G38.2 Z-1", "G38.2 Z[#100]", "M495 X0", "M5\nG4 S2.9999999999\nG38.2 Z-1"] {
        assert!(!cam_readback::read(nc).faults().is_empty(), "{nc}");
    }
    assert!(cam_readback::read("M5\nG4 S3\nG38.2 X1 F20").faults().is_empty());
    let prerun = cam_post::CarveraPost::default()
        .with_probe(cam_post::ProbeStyle::Prerun, cam_post::ProbeConfig::default())
        .prerun(&document(false)).unwrap().join("\n");
    assert!(prerun.starts_with("M5\nG4 S3\nM495"));
    assert!(cam_readback::read(&prerun).faults().is_empty());
    assert!(!cam_readback::read(&prerun.replacen("M5", "M3", 1)).faults().is_empty());
}

#[test]
fn wave20_touch_invalidates_park_and_cutter() {
    let probe = "M5\nG4 S3\nG38.2 Z-1 F30";
    let faults = cam_readback::read(&format!("{probe}\nG0 A180\nM3 S5000")).faults();
    assert!(faults.iter().any(|f| f.line == 4 && f.what.contains("park")));
    assert!(faults.iter().any(|f| f.line == 5 && f.what.contains("cutter load")));
    let y_only_faults = cam_readback::read(&format!("{probe}\nG53 G0 Y-100\nG0 A180")).faults();
    assert!(y_only_faults.iter().any(|f| f.what.contains("park")), "Y-only G53 must not satisfy rotary park: {y_only_faults:?}");
    let parked = format!("{probe}\nG53 G0 Z-3\nG53 G0 Y-100\nG0 A180");
    for reload in ["", "M6 T999990"] {
        assert!(!cam_readback::read(&format!("{parked}\n{reload}\nM4 S5000")).faults().is_empty());
    }
    assert!(cam_readback::read(&format!("{parked}\nM6 T1\nM3 S5000")).faults().is_empty());
}
