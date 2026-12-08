//! Tests for the probing routine (`cam.probe`): what it is set to find, what the program says, and
//! what the sheet tells the operator.
//!
//! The routine's *arithmetic* is proved in the post crate (`post/tests/zeroing.rs`), which evaluates
//! the emitted `G10 L2` expressions against hits taken from a bore that is off-centre. This file
//! proves the engine's half: the routine is set and reported, the program carries it at its head and
//! the same `G10 L2` line, a job without one posts exactly the bytes it posted before, and the sheet
//! says the same steps in words.

use serde_json::{Value, json};

use crate::Session;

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
    let dir = std::env::temp_dir().join(format!("solidcraft-probe-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// The body's top face, as `cam.job.create` names faces.
fn top_face(s: &Session) -> u64 {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 2.0)
        .max_by(|a, b| a.centroid.z.partial_cmp(&b.centroid.z).expect("two heights compare"))
        .map(|f| f.index as u64)
        .expect("a top face")
}

/// A 40 × 30 × 6 plate with one Ø8 hole through it at model (12, 9) — deliberately **not** the blank's
/// centre — plus a job on its top face and the bit that cuts that hole.
///
/// The offset matters: a hole at the blank's centre would pass the concentricity test by luck.
fn bored_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 6, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [12, 9, -1], "radius": 4.0, "height": 8.0, "body_name": "Bore"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    let top = top_face(&s);
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top},
               "tools": [{"number": 2, "kind": "drill", "diameter": 8.0, "shank": 3.175, "rpm": 8000, "plunge": 100}]}),
    );
    s
}

/// The same plate with its zero on the bore's axis: the pick a probing routine confirms at the machine.
fn zeroed_on_the_bore() -> Session {
    let mut s = bored_plate();
    let top = top_face(&s);
    let view = run(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": 2}));
    assert_eq!(view["job"]["origin"]["kind"], "hole", "{view}");
    s
}

fn job(s: &mut Session) -> Value {
    run(s, "cam.job", json!({}))
}

fn exported(s: &mut Session, name: &str) -> String {
    let path = scratch(name).join("program.nc");
    // A drilling job does not face the plate it drills, so the uncut check refuses it; these
    // tests are about the probing routine in the program, so every post here is forced.
    run(s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    std::fs::read_to_string(&path).expect("the posted program")
}

// ------------------------------------------------------------------ setting the routine

#[test]
fn a_corner_routine_is_set_reported_and_leaves_the_operations_alone() {
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.job.origin", json!({"kind": "stock_corner"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    let view = run(&mut s, "cam.probe", json!({"kind": "corner", "slot": 999990}));
    let p = &view["job"]["probe"];
    assert_eq!(p["kind"], "corner", "{p}");
    assert_eq!(p["corner"], "front_left");
    assert_eq!(p["slot"], 999990, "lateral XY probing uses the wired 3D probe (T999990); wireless T0 is Z-only");
    assert_eq!(p["declare"], "hand", "a hand-loaded probe is declared, never fetched");
    assert_eq!(p["axes"], json!(["x", "y"]), "a corner measures X and Y: {p}");
    assert_eq!(p["feed"], 60.0, "the firmware's own probing feed");
    assert_eq!(p["travel"], 6.0);
    assert_eq!(p["gap"], 2.0);
    assert_eq!(p["tip"], 3.175, "the C1's own stylus, from the machine profile");
    assert!(
        p["zero_line"].as_str().expect("a zero line").starts_with("G10 L2 P0 X["),
        "the zero is written by the routine itself: {p}"
    );
    // The routine does not disturb the job: the operation that was there still is.
    assert_eq!(view["job"]["operations"].as_array().map(Vec::len), Some(1), "{view}");
    // And it is reported in the job view from then on, not only in the call's reply.
    assert_eq!(job(&mut s)["job"]["probe"]["kind"], "corner");
}

#[test]
fn a_face_routine_measures_z_alone_and_states_its_bound() {
    let mut s = zeroed_on_the_bore();
    let view = run(&mut s, "cam.probe", json!({"kind": "face"}));
    let p = &view["job"]["probe"];
    assert_eq!(p["kind"], "face");
    assert_eq!(p["axes"], json!(["z"]), "a face measures Z only: {p}");
    assert!(p["steps"].as_array().expect("steps").len() >= 4, "{p}");
    // A face routine touches off Z and nothing else: no X or Y word in the zero it writes, and the
    // stand-off and the bound it states are the job's own numbers.
    let zero = p["zero_line"].as_str().expect("a zero line");
    assert!(zero.contains(" Z[") && !zero.contains("X") && !zero.contains("Y"), "{zero}");
    assert_eq!(p["gap"], 2.0);
    assert_eq!(p["travel"], 6.0);
}

#[test]
fn a_bore_routine_reads_the_picked_hole_s_diameter_off_the_model() {
    let mut s = zeroed_on_the_bore();
    let view = run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    let p = &view["job"]["probe"];
    assert_eq!(p["kind"], "bore");
    assert!(
        near(p["diameter"].as_f64().expect("a diameter"), 8.0, 0.2),
        "the Ø8 hole is the routine's diameter, read from the face's loop: {p}"
    );
    assert_eq!(p["axes"], json!(["x", "y"]));
    assert_eq!(p["zero_line"], "G10 L2 P0 X[[#101+#102]/2] Y[[#103+#104]/2]", "{p}");
    // The point it probes is the zero the job was given, in both frames.
    assert!(near(p["at"][0].as_f64().expect("x"), 12.0, 1e-9), "{p}");
    assert!(near(p["at"][1].as_f64().expect("y"), 9.0, 1e-9), "{p}");
    assert!(near(p["in_stock"][0].as_f64().expect("stock x"), -8.0, 1e-9), "the stock frame is centred on the blank: {p}");
    assert!(near(p["in_stock"][1].as_f64().expect("stock y"), -6.0, 1e-9), "{p}");
}

#[test]
fn a_rotary_routine_reports_the_centreline_the_index_and_the_bound() {
    let mut s = bored_plate();
    let view = run(&mut s, "cam.probe", json!({"kind": "rotary", "slot": 999990, "radius": [15.0, 3.0], "clearance": 40.0}));
    let p = &view["job"]["probe"];
    assert_eq!(p["kind"], "rotary");
    assert_eq!(p["axes"], json!(["y", "z"]), "the axis centreline is Y and Z, not X: {p}");
    assert_eq!(p["index_deg"], 180.0);
    let zero = p["zero_line"].as_str().expect("a zero line");
    assert!(zero.contains("/2"), "the midpoint is computed in the program: {p}");
    assert!(zero.contains("#2000"), "and the stored tool length is taken off Z: {zero}");
    assert!(p["label"].as_str().unwrap_or("").contains("rotary"), "{p}");
}

#[test]
fn clearing_the_routine_puts_the_job_back_to_hand_zeroing() {
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    let view = run(&mut s, "cam.probe", json!({"clear": true}));
    assert_eq!(view["job"]["probe"]["kind"], "none", "{view}");
    assert_eq!(view["job"]["probe"]["steps"], json!([]), "no steps without a routine");
    assert_eq!(view["job"]["probe"]["zero_line"], "", "and no zero line");
}

// ------------------------------------------------------------------ the refusals

#[test]
fn a_probe_fed_faster_than_the_probe_can_stop_is_refused_with_the_numbers() {
    let mut s = zeroed_on_the_bore();
    let why = error(&mut s, "cam.probe", json!({"kind": "face", "feed": 900.0}));
    assert!(why.contains("900.0 mm/min"), "{why}");
    assert!(why.contains("60"), "names the firmware's probing feed: {why}");
    assert!(why.contains("300"), "and this build's ceiling: {why}");
}

#[test]
fn a_travel_past_the_ceiling_is_refused_and_says_what_the_bound_buys() {
    let mut s = zeroed_on_the_bore();
    let why = error(&mut s, "cam.probe", json!({"kind": "face", "travel": 60.0}));
    assert!(why.contains("60.000 mm"), "{why}");
    assert!(why.contains("ALARM: Probe fail"), "{why}");
}

#[test]
fn a_corner_routine_on_a_job_zeroed_at_a_hole_is_refused_by_name() {
    // The failure this prevents: the probe measures a blank's corner while the program's zero is a
    // hole's axis, so the cut runs in a frame nobody measured.
    let mut s = zeroed_on_the_bore();
    let why = error(&mut s, "cam.probe", json!({"kind": "corner"}));
    assert!(why.contains("corner"), "{why}");
    assert!(why.contains("zero is"), "says where the zero is instead: {why}");
    assert!(why.contains("cam.job.origin"), "and how to fix it: {why}");
}

#[test]
fn a_bore_routine_without_a_hole_or_a_diameter_says_which_number_it_needs() {
    let mut s = bored_plate();
    let why = error(&mut s, "cam.probe", json!({"kind": "bore"}));
    assert!(why.contains("diameter"), "{why}");
    assert!(why.contains("cam.job.origin"), "{why}");
}

#[test]
fn an_unknown_kind_is_refused_with_the_five_that_exist() {
    let mut s = zeroed_on_the_bore();
    let why = error(&mut s, "cam.probe", json!({"kind": "corner_and_face"}));
    assert!(why.contains("corner, face, bore, boss or rotary"), "{why}");
}

#[test]
fn a_routine_that_names_nothing_says_how_to_remove_one() {
    let mut s = zeroed_on_the_bore();
    let why = error(&mut s, "cam.probe", json!({}));
    assert!(why.contains("clear: true"), "{why}");
}

// ------------------------------------------------------------------ the program

#[test]
fn the_program_starts_with_the_probe_block_and_sets_the_zero_before_the_first_tool() {
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    let text = exported(&mut s, "bore");
    let lines: Vec<&str> = text.lines().collect();
    let mode = lines.iter().position(|l| *l == "G21 G90 G94 G17").expect("the mode line");
    let declare = lines.iter().position(|l| *l == "M493.2 T999990").expect("the probe declaration");
    let first_hit = lines.iter().position(|l| l.starts_with("G38.2 ")).expect("a probe move");
    let zero = lines.iter().position(|l| l.starts_with("G10 L2")).expect("the zero write");
    let tool = lines.iter().position(|l| l.starts_with("M6 T")).expect("the tool change");
    assert!(mode < declare && declare < first_hit, "declare, then probe: {lines:#?}");
    assert!(first_hit < zero, "the zero is written after the hits");
    assert!(zero < tool, "and before the first tool: {lines:#?}");
    // Every hit is bounded and names its feed; the block names the bound before the first move.
    let hits: Vec<&&str> = lines.iter().filter(|l| l.starts_with("G38.2 ")).collect();
    assert_eq!(hits.len(), 4, "a bore is four hits: {hits:#?}");
    for h in &hits {
        assert!(h.ends_with("F60"), "the slow feed is named on every hit: {h}");
        let word = h.split_whitespace().nth(1).expect("an axis word");
        let dist: f64 = word[1..].parse().expect("a distance");
        assert!(dist.abs() <= 6.0 + 1e-9, "a {dist} mm hit is past the 6 mm bound: {h}");
    }
    assert!(text.contains("60 mm/min"), "the block names the probing feed: {text}");
    assert!(text.contains("6.000 mm"), "and the bound before the first hit: {text}");
    // The zero line in the file is the zero line the job reports, character for character.
    let reported = job(&mut s)["job"]["probe"]["zero_line"].as_str().expect("a zero line").to_string();
    assert!(text.contains(&reported), "the file carries the reported line:\n{reported}\n{text}");
}

#[test]
fn a_job_with_no_routine_posts_exactly_the_program_it_posted_before() {
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    let before = exported(&mut s, "before");
    run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    let with = exported(&mut s, "with");
    run(&mut s, "cam.probe", json!({"clear": true}));
    let after = exported(&mut s, "after");
    assert_ne!(before, with, "the routine is in the program when it is set");
    // Setting and clearing the routine moves the document's revision, which the identity block
    // states; the program underneath is the one the job posted before the routine existed.
    assert_eq!(
        crate::cmd::cam::tests::program_body(&before),
        crate::cmd::cam::tests::program_body(&after),
        "and the program without it is byte-identical to the one before it"
    );
    assert!(!after.contains("G38.2"), "no probe move in a hand-zero version");
    assert!(!after.contains("M493.2"), "and no declaration");
}

#[test]
fn an_air_cut_of_a_probing_program_is_refused_rather_than_lifted() {
    // The probe's own Z words are not the program's, so lifting them would leave the probe short of
    // the part — exactly the file that must not be handed to an operator as "the same program".
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    let path = scratch("aircut").join("program.nc");
    let why = error(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "air_cut": true}));
    assert!(why.contains("air cut"), "{why}");
    assert!(why.contains("probe"), "{why}");
}

// ------------------------------------------------------------------ the sheet

#[test]
fn the_sheet_carries_the_routine_in_the_operator_s_language_and_what_each_error_means() {
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    let path = scratch("sheet").join("sheet.txt");
    let view = run(&mut s, "cam.setup.sheet", json!({"path": path.to_string_lossy()}));
    let text = std::fs::read_to_string(&path).expect("the sheet");
    assert!(text.contains("PROBING"), "{text}");
    // The prose is laid out to a column width, so read it unwrapped: a step that wrapped is still
    // the same step to an operator.
    let flat = text.replace('\n', " ");
    let flat = flat.split_whitespace().collect::<Vec<_>>().join(" ");
    assert!(flat.contains("T999990"), "the sheet says where the probe lives: {flat}");
    assert!(flat.contains("hand-loaded, M493.2 T999990"), "{flat}");
    assert!(flat.contains("G10 L2"), "and the line that sets the zero: {flat}");
    assert!(flat.contains("ALARM: Probe fail"), "and what a missed hit looks like: {flat}");
    assert!(flat.contains("Probe not calibrated"), "and the calibration error: {flat}");
    assert!(flat.contains("Machine has not been homed"), "and the homing error: {flat}");
    // The structured page carries the same steps, so a caller asserts instead of scraping.
    let steps = view["sheet"]["probe"]["steps"].as_array().expect("steps");
    assert!(steps.len() >= 4, "{steps:#?}");
    assert!(view["sheet"]["probe"]["probe"].as_str().unwrap_or("").contains("T999990"));
    assert!(near(view["sheet"]["probe"]["tolerance"].as_f64().expect("a tolerance"), 4.0, 1e-9));
    // The HTML carries it too, with the same numbers.
    let html_path = scratch("sheet-html").join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({"path": html_path.to_string_lossy(), "format": "html"}));
    let html = std::fs::read_to_string(&html_path).expect("the html sheet");
    assert!(html.contains("<h2>Probing</h2>"), "{html}");
    assert!(html.contains("If the routine stops"), "{html}");
}

#[test]
fn a_hand_zeroed_sheet_has_no_probing_page_at_all() {
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    let path = scratch("sheet-none").join("sheet.txt");
    run(&mut s, "cam.setup.sheet", json!({"path": path.to_string_lossy()}));
    let text = std::fs::read_to_string(&path).expect("the sheet");
    assert!(!text.contains("PROBING"), "no probing page on a job zeroed by hand: {text}");
}

// ------------------------------------------------------------------ the chain, end to end

#[test]
fn a_probed_bore_centre_is_zero_and_the_drill_at_zero_cuts_concentric_with_the_bore() {
    // The card's acceptance: probe a bore's centre, set zero there, drill at zero, and the hole is
    // concentric with the bore.
    //
    // What this proves, and what it does not:
    //
    // * the **program** drills at X0 Y0 — the zero the routine measured, not a number typed in;
    // * the **simulated stock** cuts that hole centred on the bore's axis, which in the stock frame
    //   is (−8, −6) because the bore was placed off the blank's centre on purpose;
    // * the **arithmetic** that turns four hits into that centre is proved where it can be, in the
    //   post crate's `zeroing` tests, which evaluate the emitted `G10 L2` expression against hits on
    //   an off-centre bore. The engine has no machine model, so it cannot replay a probe's reported
    //   offsets; this test plays the coordinates and the geometry, and does not pretend otherwise.
    let mut s = zeroed_on_the_bore();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 4.0}));
    let view = run(&mut s, "cam.probe", json!({"kind": "bore", "slot": 999990}));
    assert_eq!(view["job"]["probe"]["kind"], "bore");

    // (1) The drill is *at* zero in the program: walk the moves, carrying X and Y modally the way the
    // controller does, and check that every cutting move is at X0 Y0 whatever the line names.
    let text = exported(&mut s, "concentric");
    let (mut x, mut y) = (f64::NAN, f64::NAN);
    let mut cuts = 0;
    for line in text.lines() {
        let motion = line.split_whitespace().next().unwrap_or("");
        if motion != "G0" && motion != "G1" {
            continue;
        }
        for word in line.split_whitespace() {
            if let Some(rest) = word.strip_prefix('X') {
                x = rest.parse().expect("a coordinate");
            }
            if let Some(rest) = word.strip_prefix('Y') {
                y = rest.parse().expect("a coordinate");
            }
        }
        if motion == "G1" {
            assert!(x.abs() < 1e-6, "a cutting move at X{x}, not the probed zero: {line}");
            assert!(y.abs() < 1e-6, "a cutting move at Y{y}, not the probed zero: {line}");
            cuts += 1;
        }
    }
    // A single plunge, no peck: one G1 down the hole, and it is at zero.
    assert!(cuts >= 1, "the program cuts something at zero: {text}");

    // (2) The simulated hole is concentric with the bore.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
    let state = run(&mut s, "cam.sim.run", json!({}));
    assert!(
        state["min_z"].as_f64().expect("min z") < -3.0,
        "the drill reached below the face: {state}"
    );
    let field = run(&mut s, "cam.sim.field", json!({"z_min": 3.0, "stride": 1}));
    let cut = &field["cut"];
    let min = cut["min"].as_array().expect("cut min");
    let max = cut["max"].as_array().expect("cut max");
    let cx = (min[0].as_f64().unwrap() + max[0].as_f64().unwrap()) / 2.0;
    let cy = (min[1].as_f64().unwrap() + max[1].as_f64().unwrap()) / 2.0;
    // The stock frame is centred on the blank, and the bore is at model (12, 9) in a 40 × 30 plate,
    // so the bore's axis is at stock (−8, −6).
    assert!(near(cx, -8.0, 0.25), "the cut is centred on the bore's axis in X: {cut}");
    assert!(near(cy, -6.0, 0.25), "and in Y: {cut}");
    // A hole the bit's size, not a scratch: the cut's box is the Ø8 drill.
    let w = max[0].as_f64().unwrap() - min[0].as_f64().unwrap();
    let h = max[1].as_f64().unwrap() - min[1].as_f64().unwrap();
    assert!(near(w, 8.0, 0.6), "the hole is the bit's Ø8: {w} wide");
    assert!(near(h, 8.0, 0.6), "and {h} tall");
    // And the cut's own samples agree with its box: nothing deep outside the bit's radius.
    for sm in field["samples"].as_array().expect("samples") {
        let at = sm["at"].as_array().expect("at");
        let (x, y) = (at[0].as_f64().unwrap(), at[1].as_f64().unwrap());
        let r = ((x + 8.0).powi(2) + (y + 6.0).powi(2)).sqrt();
        assert!(r <= 4.5, "a cell {r:.2} mm from the probed centre cannot be cut: {sm}");
    }
}

#[test]
fn the_rack_reports_the_probe_at_t0_with_the_machine_s_own_tip() {
    let mut s = bored_plate();
    let machine = run(&mut s, "machine.get", json!({}));
    let probe = &machine["machine"]["probe"];
    assert_eq!(probe["tool_number"], 0, "the wireless probe is T0: {probe}");
    assert_eq!(probe["tip_mm"], 3.175, "and the rack carries its stylus size: {probe}");
    let view = run(&mut s, "cam.probe", json!({"kind": "face", "diameter": 0.0}));
    assert_eq!(view["job"]["probe"]["tip"], 3.175, "a routine reads that tip rather than assuming one");
    assert_eq!(view["job"]["probe"]["slot"], 0);
}

#[test]
fn wireless_probe_t0_refuses_lateral_probing_at_cam_probe_and_allows_face() {
    // Austin Rule O4: the Carvera wireless probe (T0) is Z-only (face probing). Any lateral X/Y
    // routine (corner, bore, boss, rotary) on T0 must be refused immediately by `cam.probe` so no
    // invalid probing routine can even be saved on the job.
    let mut s = zeroed_on_the_bore();
    for (kind, extra) in [
        ("bore", json!({})),
        ("boss", json!({"diameter": 12.0})),
        ("rotary", json!({"radius": [15.0, 3.0], "clearance": 40.0})),
    ] {
        let mut p = extra;
        p["kind"] = json!(kind);
        let why = error(&mut s, "cam.probe", p);
        assert!(
            why.contains("wireless probe") && why.contains("Z-only"),
            "T0 must refuse lateral `{kind}` probing: {why}"
        );
    }
    run(&mut s, "cam.job.origin", json!({"kind": "stock_corner"}));
    let why = error(&mut s, "cam.probe", json!({"kind": "corner"}));
    assert!(
        why.contains("wireless probe") && why.contains("Z-only"),
        "T0 must refuse lateral `corner` probing: {why}"
    );
    let ok = run(&mut s, "cam.probe", json!({"kind": "face"}));
    assert_eq!(ok["job"]["probe"]["kind"], "face");
    assert_eq!(ok["job"]["probe"]["slot"], 0);
}
