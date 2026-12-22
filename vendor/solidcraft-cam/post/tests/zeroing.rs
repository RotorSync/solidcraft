//! The zeroing routine: the probing block a program starts with, against the firmware that runs it.
//!
//! Every assertion here is a statement about motion: which way the probe goes, how far it may go,
//! what stops it, and which one line sets the zero afterwards. The arithmetic the block writes is
//! *evaluated* — a tiny evaluator of the same expression grammar the controller implements
//! (`Gcode::parse_expression`, Community `Gcode.cpp:170-620`) runs the emitted text against hit
//! positions taken from a part whose centre is known, so a test shows the midpoint is the centre
//! rather than asserting that a string contains `+`.
//!
//! The firmware facts these tests stand on are cited in `src/zeroing.rs`.

use post::{CarveraPost, GrblPost, PostProcessor};

/// The reference job's document, with a zeroing block spliced in.
fn job_with(zeroing: &str) -> String {
    let path = format!("{}/tests/fixtures/square20.json", env!("CARGO_MANIFEST_DIR"));
    let base = std::fs::read_to_string(&path).expect("the reference job");
    let with = base.replacen(
        "\"meta\":",
        &format!("\"zeroing\": {zeroing},\n  \"meta\":"),
        1,
    );
    assert!(with.contains("\"zeroing\""), "the block was spliced into the document");
    with
}

fn render(zeroing: &str) -> String {
    let mut job = post::load(&job_with(zeroing)).expect("the document loads");
    if zeroing == ROTARY {
        // This fixture probes a 50 × 60 bar with the reference work zero.
        job.stock.size = [40., 50., 60.];
        job.stock.zero = Some([-20., -20., 0.]);
    }
    CarveraPost::new().with_register_zeroing().render(&job).expect("the program renders")
}

fn error(zeroing: &str) -> String {
    let job = post::load(&job_with(zeroing)).expect("the document loads");
    match CarveraPost::new().with_register_zeroing().render(&job) {
        Ok(text) => panic!("expected a refusal, got a program:\n{text}"),
        Err(e) => e.to_string(),
    }
}

/// The zeroing block alone, as the program writes it: every line between the mode line and the
/// first tool change.
fn block_of(program: &str) -> Vec<String> {
    let lines: Vec<&str> = program.lines().collect();
    let mode = lines
        .iter()
        .position(|l| *l == "G21 G90 G94 G17")
        .expect("the mode line");
    let first = lines
        .iter()
        .position(|l| l.starts_with("( tool change ->"))
        .or_else(|| lines.iter().position(|l| l.starts_with("G0 Z")))
        .expect("the first tool move");
    lines[mode + 1..first].iter().map(|s| (*s).to_string()).collect()
}

/// Every `G38.2` line of a block, as `(axis, distance, feed)`.
fn probe_hits(block: &[String]) -> Vec<(char, f64, f64)> {
    block
        .iter()
        .filter(|l| l.starts_with("G38.2 "))
        .map(|l| {
            let mut axis = '?';
            let mut dist = f64::NAN;
            let mut feed = f64::NAN;
            for word in l["G38.2 ".len()..].split_whitespace() {
                let mut chars = word.chars();
                let letter = chars.next().expect("a word");
                let value: f64 = chars.as_str().parse().expect("a number after the letter");
                match letter {
                    'F' => feed = value,
                    c => {
                        axis = c;
                        dist = value;
                    }
                }
            }
            (axis, dist, feed)
        })
        .collect()
}

/// The one `G10 L2` line of a block.
fn zero_line(block: &[String]) -> String {
    let found: Vec<&String> = block.iter().filter(|l| l.starts_with("G10 L2")).collect();
    assert_eq!(found.len(), 1, "exactly one work-offset write per routine: {block:#?}");
    found[0].clone()
}

/// Evaluate the `[...]` expression of a `G10 L2` line for a word, the way the controller does:
/// `#n` reads a register, and `+ - * /` and brackets are the operators it implements.
///
/// This is deliberately a second implementation: the test's job is to check that the *text* the
/// post wrote computes the right number, so it evaluates the text rather than rebuilding the answer.
fn eval_expr(bytes: &[u8], cursor: &mut usize, regs: &[(u32, f64)]) -> f64 {
    let mut value = eval_factor(bytes, cursor, regs);
    loop {
        while *cursor < bytes.len() && bytes[*cursor] == b' ' {
            *cursor += 1;
        }
        match bytes.get(*cursor) {
            Some(b'+') => {
                *cursor += 1;
                value += eval_factor(bytes, cursor, regs);
            }
            Some(b'-') => {
                *cursor += 1;
                value -= eval_factor(bytes, cursor, regs);
            }
            Some(b'*') => {
                *cursor += 1;
                value *= eval_factor(bytes, cursor, regs);
            }
            Some(b'/') => {
                *cursor += 1;
                value /= eval_factor(bytes, cursor, regs);
            }
            _ => return value,
        }
    }
}

fn eval_factor(bytes: &[u8], cursor: &mut usize, regs: &[(u32, f64)]) -> f64 {
    while *cursor < bytes.len() && bytes[*cursor] == b' ' {
        *cursor += 1;
    }
    match bytes.get(*cursor) {
        Some(b'[') => {
            *cursor += 1;
            let v = eval_expr(bytes, cursor, regs);
            if bytes.get(*cursor) == Some(&b']') {
                *cursor += 1;
            }
            v
        }
        Some(b'-') => {
            *cursor += 1;
            -eval_factor(bytes, cursor, regs)
        }
        Some(b'+') => {
            *cursor += 1;
            eval_factor(bytes, cursor, regs)
        }
        Some(b'#') => {
            *cursor += 1;
            let start = *cursor;
            while *cursor < bytes.len() && bytes[*cursor].is_ascii_digit() {
                *cursor += 1;
            }
            let n: u32 = std::str::from_utf8(&bytes[start..*cursor]).expect("digits").parse().expect("a register");
            regs.iter().find(|(r, _)| *r == n).map_or(f64::NAN, |(_, v)| *v)
        }
        _ => {
            let start = *cursor;
            while *cursor < bytes.len() && (bytes[*cursor].is_ascii_digit() || bytes[*cursor] == b'.') {
                *cursor += 1;
            }
            std::str::from_utf8(&bytes[start..*cursor]).expect("digits").parse().expect("a number")
        }
    }
}

/// A hit's machine coordinate, given the tip radius and where the surface is: the tip's *centre*
/// stops one radius clear of the face it touched.
fn hit(surface: f64, tip_r: f64, from_positive_side: bool) -> f64 {
    if from_positive_side { surface + tip_r } else { surface - tip_r }
}

const CORNER: &str = r#"{
  "kind": "corner", "corner": "bottom_left", "at": [-20.0, -20.0, 0.0],
  "gap": 2.0, "travel": 6.0, "feed": 60.0, "retract": 2.0, "clearance": 10.0, "tip": 3.175,
  "work_z": -2.0, "declare": "hand", "slot": 999990
}"#;

const FACE: &str = r#"{
  "kind": "face", "at": [0.0, 0.0, 0.0],
  "gap": 2.0, "travel": 6.0, "feed": 60.0, "retract": 2.0, "clearance": 10.0, "tip": 3.175
}"#;

const BORE: &str = r#"{
  "kind": "bore", "at": [0.0, 0.0, 0.0], "diameter": 12.0,
  "gap": 2.0, "travel": 6.0, "feed": 60.0, "retract": 2.0, "clearance": 10.0, "tip": 3.175,
  "work_z": -2.0, "slot": 999990
}"#;

const BOSS: &str = r#"{
  "kind": "boss", "at": [0.0, 0.0, 0.0], "diameter": 12.0,
  "gap": 2.0, "travel": 6.0, "feed": 60.0, "retract": 2.0, "clearance": 10.0, "tip": 3.175,
  "work_z": -2.0, "slot": 999990
}"#;

const ROTARY: &str = r#"{
  "kind": "rotary", "at": [0.0, 0.0, 0.0], "radius": [25.0, 30.0],
  "gap": 2.0, "travel": 6.0, "feed": 60.0, "retract": 2.0, "clearance": 60.0, "tip": 3.175,
  "index_deg": 180.0, "axis": "A", "slot": 999990
}"#;

// ------------------------------------------------------------------ the four routines

#[test]
fn wave20_corner_faces_preserve_cutting_origin() {
    // The card's first routine: two faces, X and Y. `M495.3` does the same job in one firmware call;
    // this writes the same motion out, so each hit is bounded and each is visible in the file.
    let program = render(CORNER);
    let block = block_of(&program);
    let hits = probe_hits(&block);
    assert_eq!(hits.len(), 2, "one hit per face: {block:#?}");
    // The probe stands off *outside* the corner and travels into each face, so both hits are
    // positive: from below-left it moves +X to meet the -X face, then +Y to meet the -Y face.
    assert_eq!(hits[0], ('X', 6.0, 60.0), "X is probed into the -X face at the routine's feed: {block:#?}");
    assert_eq!(hits[1], ('Y', 6.0, 60.0), "Y is probed into the -Y face, after X was captured");
    // The declaration, with no motion, and never `M6 T...` for a hand-loaded probe.
    assert!(block.contains(&"M493.2 T999990".to_string()), "{block:#?}");
    assert!(!block.iter().any(|l| l.starts_with("M6")), "a hand-loaded probe is declared, not fetched");
    // Each hit is captured from the machine position it stopped at...
    assert!(block.contains(&"#101=#5021".to_string()), "the X hit is captured: {block:#?}");
    assert!(block.contains(&"#102=#5022".to_string()), "the Y hit is captured");
    // The default frame names this very corner.
    let zero = zero_line(&block);
    let regs = [(101, 98.4125), (102, 198.4125)];
    assert!((eval_expr_in(&zero, 'X', &regs) - 100.).abs() < 0.001);
    assert!((eval_expr_in(&zero, 'Y', &regs) - 200.).abs() < 0.001);
    // Z is left alone: a corner routine measures X and Y and nothing else.
    assert!(!zero.contains('Z'), "a corner routine must not move Z0: {zero}");
}

#[test]
fn a_face_routine_writes_z_only_and_leaves_x_and_y_alone() {
    let program = render(FACE);
    let block = block_of(&program);
    let hits = probe_hits(&block);
    assert_eq!(hits, vec![('Z', -6.0, 60.0)], "one hit, straight down: {block:#?}");
    let zero = zero_line(&block);
    // `#2000` is the stored tool length, because `mcs2wcs` subtracts it from every Z.
    assert_eq!(zero, "G10 L2 P0 Z[#101-1.587-#2000]", "{zero}");
    assert!(!zero.contains('X') && !zero.contains('Y'), "a face routine must not move X0 Y0: {zero}");
}

#[test]
fn a_bore_routine_takes_four_hits_and_the_centre_is_their_midpoint() {
    let program = render(BORE);
    let block = block_of(&program);
    let hits = probe_hits(&block);
    assert_eq!(
        hits,
        vec![('X', 6.0, 60.0), ('X', -6.0, 60.0), ('Y', 6.0, 60.0), ('Y', -6.0, 60.0)],
        "four hits, opposed pairs, all bounded: {block:#?}"
    );
    assert_eq!(zero_line(&block), "G10 L2 P0 X[[#101+#102]/2] Y[[#103+#104]/2]");
    // The arithmetic, evaluated: a Ø12 bore whose wall is 3 mm off where the model said it is,
    // inside a part whose centre is at (12.5, -4.25). The two hits straddle the centre by the same
    // amount, so the midpoint is the centre — and the tip radius cancels exactly, which is why the
    // block writes no radius.
    let tip_r = 3.175 / 2.0;
    let (cx, cy, off) = (12.5, -4.25, 3.0);
    let radius = 12.0 / 2.0;
    // Probing *out* from inside: the tip's centre stops one radius short of the wall.
    let x_plus = hit(cx + off + radius, tip_r, false);
    let x_minus = hit(cx + off - radius, tip_r, true);
    let y_plus = hit(cy + off + radius, tip_r, false);
    let y_minus = hit(cy + off - radius, tip_r, true);
    let regs = [(101u32, x_plus), (102, x_minus), (103, y_plus), (104, y_minus)];
    let line = zero_line(&block);
    let line = line.as_str();
    let got_x = eval_expr_in(line, 'X', &regs);
    let got_y = eval_expr_in(line, 'Y', &regs);
    assert!((got_x - (cx + off)).abs() < 1e-9, "X zero {got_x} is the bore's centre {}", cx + off);
    assert!((got_y - (cy + off)).abs() < 1e-9, "Y zero {got_y} is the bore's centre {}", cy + off);
}

#[test]
fn a_boss_routine_probes_from_outside_and_lifts_between_hits() {
    let program = render(BOSS);
    let block = block_of(&program);
    let hits = probe_hits(&block);
    assert_eq!(
        hits,
        vec![('X', -6.0, 60.0), ('X', 6.0, 60.0), ('Y', -6.0, 60.0), ('Y', 6.0, 60.0)],
        "four hits from outside, moving in: {block:#?}"
    );
    // A boss has material where a bore has air: between opposed hits the probe lifts clear rather
    // than crossing at depth.
    let lifts = block.iter().filter(|l| l.starts_with("G0 Z")).count();
    assert!(lifts >= 4, "a boss routine lifts between hits: {block:#?}");
    assert_eq!(zero_line(&block), "G10 L2 P0 X[[#101+#102]/2] Y[[#103+#104]/2]");
}

#[test]
fn wave20_rotary_park_absolute_retract_and_touch_coordinates() {
    let program = render(ROTARY);
    let block = block_of(&program);
    let hits = probe_hits(&block);
    assert_eq!(
        hits,
        vec![('Z', -6.0, 60.0), ('Y', -6.0, 60.0), ('Z', -6.0, 60.0), ('Y', -6.0, 60.0)],
        "the same two probes before and after the index: {block:#?}"
    );
    // The index happens with the probe clear of the work: Z clear, Y clear, turn, Y back in, Z down.
    let at180 = block.iter().position(|l| l == "G0 A180").expect("the index to A180");
    let back0 = block.iter().rposition(|l| l == "G0 A0").expect("the index back to A0");
    assert!(at180 < back0, "it indexes to A180 and then back to A0: {block:#?}");
    for (i, line) in block.iter().enumerate() {
        if line.starts_with("G0 A") {
            assert_eq!(block[i-2], "G53 G0 Z-3.000");
            assert_eq!(block[i-1], "G53 G0 Y-100.000");
        } else if line.starts_with("G91") {
            assert_eq!(block[i+1], "G90");
        } else if line.starts_with("G38.2 Z") {
            assert_eq!(block[i-2], "G0 X20.000 Y20.000");
            assert!(block[i-1].starts_with("G0 Z33.58"));
        } else if line.starts_with("G38.2 Y") {
            assert!(block[i-2].starts_with("G0 Y48.58"));
            assert_eq!(block[i-1], "G0 Z0.000");
        }
    }
    // The zero is the midpoint of each opposed pair, less the part radius and the tip radius.
    let zero = zero_line(&block);
    assert_eq!(zero, "G10 L2 P0 Y[[#102+#104]/2-26.587] Z[[#101+#103]/2-31.587-#2000]", "{zero}");
    assert!(!zero.contains("X"), "the axis runs along X; only Y and Z are measured: {zero}");
}

#[test]
fn the_rotary_midpoint_is_the_axis_even_when_the_part_is_not_centred_in_the_chuck() {
    // The card's rotary case, as arithmetic: a part whose centre sits 4 mm above the axis and 1.5 mm
    // in front of it. Each hit is where the probe would actually stop — one surface, one tip radius,
    // one part radius from the axis — and the midpoint of the two hits has to give the axis back.
    let tip_r = 3.175 / 2.0;
    let (axis_y, axis_z) = (0.0_f64, 0.0_f64);
    let (ry, rz) = (25.0_f64, 30.0_f64);
    let (e_y, e_z) = (1.5_f64, 4.0_f64);
    // At A0 the +Y face is at centre + ry, and the top face at centre + rz; the probe comes from
    // the positive side and its centre stops one tip radius beyond the face.
    let z_a0 = hit(axis_z + e_z + rz, tip_r, true);
    let y_a0 = hit(axis_y + e_y + ry, tip_r, true);
    // At A180 the part has turned: the *same* face is now at centre - ry (and - rz), while the face
    // that presents itself to the probe is the opposite one, at centre + ry (and + rz) as measured.
    let z_a180 = hit(axis_z - e_z + rz, tip_r, true);
    let y_a180 = hit(axis_y - e_y + ry, tip_r, true);
    let tlo = 12.7_f64;
    let regs = [(101u32, z_a0), (102, y_a0), (103, z_a180), (104, y_a180), (2000, tlo)];
    let program = render(ROTARY);
    let block = block_of(&program);
    let line = zero_line(&block);
    let line = line.as_str();
    let got_y = eval_expr_in(line, 'Y', &regs);
    let got_z = eval_expr_in(line, 'Z', &regs);
    // The file writes its constants at the micron (`26.587` for `25 + 3.175/2`), so the arithmetic
    // lands on the axis to within half a micron of rounding — not to the last bit.
    assert!((got_y - axis_y).abs() < 2e-3, "Y0 {got_y} is the axis {}", axis_y);
    // `#2000` is the stored tool length, and `mcs2wcs` subtracts it from every Z it reports: so the
    // value the routine writes is the *machine* Z of the origin less that length. Add it back and
    // the line lands on the axis.
    let got_z = got_z + tlo;
    assert!((got_z - axis_z).abs() < 2e-3, "Z0 {got_z} is the axis {}", axis_z);
    // The eccentricity is gone: with the part 4 mm off the axis, the two hits are 8 mm apart, and
    // the midpoint still lands on the axis.
    assert!((z_a0 - z_a180).abs() > 1.0, "the two hits differ, so this is not a trivially centred part");
}

/// Evaluate one axis's `[...]` expression of a `G10 L2` line against the given registers.
fn eval_expr_in(line: &str, axis: char, regs: &[(u32, f64)]) -> f64 {
    let start = line
        .find(&format!("{axis}["))
        .unwrap_or_else(|| panic!("no `{axis}[` in {line}"));
    let open = start + 1;
    let mut depth = 0i32;
    let mut end = open;
    for (i, c) in line[open..].char_indices() {
        match c {
            '[' => depth += 1,
            ']' => {
                depth -= 1;
                if depth == 0 {
                    end = open + i;
                    break;
                }
            }
            _ => {}
        }
    }
    let mut cursor = 0usize;
    eval_expr(line[open..=end].as_bytes(), &mut cursor, regs)
}

// ------------------------------------------------------------------ the bounds

#[test]
fn every_hit_of_every_routine_is_bounded_by_the_travel_and_carries_the_feed() {
    for (name, json) in [("corner", CORNER), ("face", FACE), ("bore", BORE), ("boss", BOSS), ("rotary", ROTARY)] {
        let program = render(json);
        let block = block_of(&program);
        let hits = probe_hits(&block);
        assert!(!hits.is_empty(), "{name} probes something");
        for (axis, dist, feed) in &hits {
            assert!(
                dist.abs() <= 6.0 + 1e-9,
                "{name}: a {axis} hit of {dist} mm is past the 6 mm bound"
            );
            assert!(dist.abs() > 0.0, "{name}: a hit that does not move probes nothing");
            assert_eq!(*feed, 60.0, "{name}: every probe move names the slow feed");
        }
        // The bound is stated in the program, not only in the numbers: an operator reading the file
        // sees the feed and the travel before the first move.
        assert!(
            block.iter().any(|l| l.contains("60 mm/min") && l.contains("6.000 mm")),
            "{name}: the block names its feed and bound: {block:#?}"
        );
    }
}

#[test]
fn every_hit_is_captured_and_then_retracted_before_the_next_move() {
    // The card's third requirement, on every routine: each touch is *recorded* and then *backed
    // off*. A hit left pressed against the part would drag the tip along it on the next move, and a
    // hit nobody captured is a measurement the routine cannot use.
    for (name, json) in [("corner", CORNER), ("face", FACE), ("bore", BORE), ("boss", BOSS), ("rotary", ROTARY)] {
        let program = render(json);
        let block = block_of(&program);
        let mut hits = 0;
        for (i, line) in block.iter().enumerate() {
            if !line.starts_with("G38.2 ") {
                continue;
            }
            hits += 1;
            let capture = block.get(i + 1).unwrap_or_else(|| panic!("{name}: a hit with nothing after it: {block:#?}"));
            assert!(
                capture.starts_with('#') && capture.contains("=#50"),
                "{name}: the hit at {i} is captured from the probe register, not {capture}"
            );
            let retract = block.get(i + 2).unwrap_or_else(|| panic!("{name}: no retract after {capture}"));
            assert!(
                retract.starts_with("G91 G0 "),
                "{name}: the probe backs off its own distance after the hit, not {retract}"
            );
            let mm: f64 = retract.split_whitespace().next_back().expect("a distance")[1..]
                .parse()
                .expect("a number");
            assert!(mm.abs() > 0.0, "{name}: a retract of {mm} mm is no retract");
        }
        assert!(hits > 0, "{name} probes something");
    }
}

#[test]
fn a_probe_fed_at_a_mill_through_the_part_is_refused() {
    let why = error(r#"{"kind":"face","feed":800.0}"#);
    assert!(why.contains("800.0 mm/min"), "names the number: {why}");
    assert!(why.contains("60"), "names the firmware's own probing feed: {why}");
    assert!(why.contains("300"), "names the ceiling this post writes: {why}");
}

#[test]
fn a_travel_that_is_not_a_bound_is_refused() {
    let why = error(r#"{"kind":"face","travel":40.0}"#);
    assert!(why.contains("40.000 mm"), "{why}");
    assert!(why.contains("25"), "names the ceiling: {why}");
    assert!(why.contains("ALARM: Probe fail"), "says what the bound buys: {why}");
}

#[test]
fn a_stand_off_the_travel_cannot_cover_is_refused() {
    // The failure this refuses: the probe stands further clear than it may travel, so *every* hit
    // reaches its bound and the machine alarms before touching anything.
    let why = error(r#"{"kind":"face","gap":6.0,"travel":6.0}"#);
    assert!(why.contains("the gap has to be shorter than the travel"), "{why}");
    assert!(why.contains("6.000"), "{why}");
}

#[test]
fn a_bore_whose_wall_is_inside_the_stand_off_is_refused() {
    // Ø4 bore, Ø3.175 tip: 0.4125 mm between the wall and the tip's edge, which the 2 mm stand-off
    // alone spends — the probe would start against the wall and the first move would abort.
    let why = error(r#"{"kind":"bore","diameter":4.0,"tip":3.175,"gap":2.0}"#);
    assert!(why.contains("0.413"), "names the clearance there is: {why}");
    assert!(why.contains("Reduce the gap or probe a bigger hole"), "{why}");
}

#[test]
fn a_rotary_index_that_is_not_half_a_turn_is_refused() {
    let why = error(r#"{"kind":"rotary","radius":[25.0,30.0],"clearance":60.0,"index_deg":90.0}"#);
    assert!(why.contains("90.000"), "{why}");
    assert!(why.contains("half a turn"), "{why}");
}

#[test]
fn a_retract_longer_than_the_hit_that_it_undoes_is_refused() {
    let why = error(r#"{"kind":"face","travel":6.0,"retract":9.0}"#);
    assert!(why.contains("9.000"), "{why}");
    assert!(why.contains("no more than the travel"), "{why}");
}

// ------------------------------------------------------------------ where the block sits

#[test]
fn the_zeroing_block_is_at_the_head_before_the_first_tool_and_after_the_mode_line() {
    let program = render(CORNER);
    let lines: Vec<&str> = program.lines().collect();
    let mode = lines.iter().position(|l| *l == "G21 G90 G94 G17").expect("the mode line");
    let declare = lines.iter().position(|l| *l == "M493.2 T999990").expect("the probe declaration");
    let zero = lines.iter().position(|l| l.starts_with("G10 L2")).expect("the zero write");
    let tool = lines.iter().position(|l| l.starts_with("M6 T")).expect("the first tool change");
    assert!(mode < declare, "the block follows the mode line");
    assert!(declare < zero, "the zero is written after the hits");
    assert!(zero < tool, "the zero is written before the first tool: {lines:#?}");
    // Nothing spins and nothing is cut before the tool change: no spindle word above it.
    assert!(!lines[..tool].iter().any(|l| l.starts_with("M3")), "the spindle does not start for a probe");
    // The first move after the block names every axis: the emitter forgot where the probe left it.
    let after = &lines[tool..];
    let first_rapid = after.iter().find(|l| l.starts_with("G0 ")).expect("a rapid");
    assert!(first_rapid.matches('Z').count() == 1, "the first rapid after the block names Z: {first_rapid}");
}

#[test]
fn a_job_with_no_zeroing_block_posts_the_program_it_always_did() {
    let path = format!("{}/tests/fixtures/square20.json", env!("CARGO_MANIFEST_DIR"));
    let base = std::fs::read_to_string(&path).expect("the reference job");
    let job = post::load(&base).expect("loads");
    let text = CarveraPost::new().render(&job).expect("renders");
    assert!(!text.contains("G38.2"), "no probe block: {text}");
    assert!(!text.contains("G10"), "no zeroing write: {text}");
    assert!(!text.contains("M493.2"), "no probe declaration: {text}");
}

#[test]
fn the_grbl_post_refuses_a_zeroing_block_rather_than_translating_it() {
    let job = post::load(&job_with(CORNER)).expect("loads");
    let why = match GrblPost::new().render(&job) {
        Ok(text) => panic!("expected a refusal:\n{text}"),
        Err(e) => e.to_string(),
    };
    assert!(why.contains("#5061"), "says what GRBL's block is: {why}");
    assert!(why.contains("#5021"), "says what this block is: {why}");
}

#[test]
fn an_air_cut_of_a_program_that_probes_is_refused() {
    // The probe's own Z words are not the program's, so lifting them would leave the probe short of
    // the part — which is exactly the file an operator must not be handed as "the same program".
    let job = post::load(&job_with(CORNER)).expect("loads");
    let why = match CarveraPost::new().with_register_zeroing().with_air_cut(25.0).render(&job) {
        Ok(text) => panic!("expected a refusal:\n{text}"),
        Err(e) => e.to_string(),
    };
    assert!(why.contains("air cut"), "{why}");
    assert!(why.contains("probe"), "{why}");
}

#[test]
fn a_fetched_probe_is_written_as_a_tool_change_and_a_declared_one_is_not() {
    let hand = render(CORNER);
    assert!(hand.contains("M493.2 T999990"), "hand-loaded: declare it");
    let atc = render(&CORNER.replace("\"declare\": \"hand\"", "\"declare\": \"atc\""));
    let block = block_of(&atc);
    assert!(block.contains(&"M6 T999990".to_string()), "atc: fetch it from its slot: {block:#?}");
    assert!(!block.contains(&"M493.2 T999990".to_string()), "and do not also declare it");
}

#[test]
fn wireless_probe_t0_allows_z_face_and_refuses_xy_routines() {
    let face = render(FACE);
    assert!(face.contains("M493.2 T0"), "wireless T0 is valid for Z-only face probing");
    for kind in ["corner", "bore", "boss", "rotary"] {
        let json = match kind {
            "corner" => CORNER.replace("999990", "0"),
            "bore" => BORE.replace("999990", "0"),
            "boss" => BOSS.replace("999990", "0"),
            _ => ROTARY.replace("999990", "0"),
        };
        let why = error(&json);
        assert!(
            why.contains("Z-only") && why.contains("T0"),
            "{kind} with T0 must be refused as Z-only: {why}"
        );
    }
}

#[test]
fn wave20_corner_inset_and_shifted_frame() {
    // A job whose zero is the middle of the blank: the corner routine's stand-off is the blank's
    // corner *minus* the zero, so the block's first XY move is the corner in work coordinates.
    let json = job_with(CORNER).replace(
        "\"origin\": \"top_center\"",
        "\"origin\": \"top_center\", \"zero\": [0.0, 0.0, 0.0]",
    );
    let job = post::load(&json).expect("loads");
    let text = CarveraPost::new().with_register_zeroing().render(&job).expect("renders");
    let block = block_of(&text);
    let regs = [(101, 78.4125), (102, 178.4125)];
    let zero = zero_line(&block);
    assert!((eval_expr_in(&zero, 'X', &regs) - 100.).abs() < 0.001);
    assert!((eval_expr_in(&zero, 'Y', &regs) - 200.).abs() < 0.001);
    // The corner is at stock (−20, −20) and the zero is the stock centre, so work = stock: the
    // Stand off on the measured axis only. Cross at clearance between faces.
    assert!(
        block.iter().any(|l| l.starts_with("G0 X-23.58") && l.contains("Y-16.41"))
            && block.windows(2).any(|w| w[0].starts_with("G90 G0 Z11.58") && w[1].starts_with("G0 X-16.41") && w[1].contains("Y-23.58")),
        "the stand-off is the corner in work coordinates: {block:#?}"
    );
}
#[test]
fn wave20_post_axis_injection() {
    let mut z: post::Zeroing = serde_json::from_str(ROTARY).unwrap();
    for bad in ["", "a", " A", "A ", "A\nM3", "A\r", "AM4", "X", "Ａ"] {
        z.axis = bad.into();
        assert!(z.check().is_err());
    }
    for axis in ["A", "B", "C"] {
        z.axis = axis.into();
        assert!(z.check().is_ok());
    }
}

#[test]
fn wave20_corner_crossover_clears_six_mm_ball() {
    let mut z: post::Zeroing = serde_json::from_str(CORNER).unwrap();
    let frame = post::emit::Frame { dx: 0., dy: 0., dz: 0. };
    z.tip = 6.;
    z.gap = 1.;
    z.clearance = 2.5;
    assert!(post::zeroing::render(&z, &frame).is_err());
    z.clearance = 6.;
    let lines = post::zeroing::render(&z, &frame).unwrap();
    let cross = lines.iter().position(|s| s == "G0 X-16.000 Y-24.000").unwrap();
    assert_eq!(lines[cross - 1], "G90 G0 Z9.000");
    assert_eq!(lines.iter().filter(|s| *s == "G90 G0 Z9.000").count(), 3);
}
