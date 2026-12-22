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
    let view = run(&mut s, "cam.probe", json!({"kind": "rotary", "slot": 999990, "clearance": 40.0}));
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
#[test]
fn wave20_reserved_slots_and_cutter_reload() {
    use crate::{cmd::cam_readback::read, machine};
    for id in ["carvera_c1", "carvera_c1_stock"] {
        let p = machine::profile(id).unwrap();
        for t in [-1, 0, 9999, 999990, 999999, 1000000, 1000001] {
            assert!(p.check_cutter(t, 3.175).is_err(), "{id} T{t}");
            let rb = read(&format!("M5\nG4 S3\nM493.2 T999990\nM6 T{t}\nM3 S5000\n"));
            assert!(!rb.faults().is_empty(), "T{t}");
        }
    }
    assert!(
        read("M5\nG4 S3\nM493.2 T999990\nM6 T1\nM3 S5000\n")
            .faults()
            .is_empty()
    );
    assert!(!read("M493.2 T9999\nM6 T1").faults().is_empty());
}

#[test]
fn wave20_corner_signs_stop_before_declaration() {
    let mut s = bored_plate();
    run(&mut s, "cam.job.origin", json!({"kind":"stock_corner"}));
    for (corner, x, y) in [
        ("front_left", -1., -1.),
        ("front_right", 1., -1.),
        ("top_left", -1., 1.),
        ("back_right", 1., 1.),
    ] {
        run(
            &mut s,
            "cam.probe",
            json!({"kind":"corner","corner":corner,"slot":9999}),
        );
        let block = super::block(s.cam.as_ref().unwrap()).unwrap();
        assert_eq!(block.corner_sides(), (x, y));
        let a = run(
            &mut s,
            "cam.probe.solve",
            json!({"kind":"corner","tip":2,"tolerance":0.02,"x":x,"y":y,"corner":corner}),
        );
        assert_eq!(a["result"]["corner"], json!([0., 0.]));
    }
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op":"drill","depth":4.0}),
    );
    let nc = exported(&mut s, "wave20");
    assert!(nc.contains("M5\nG4 S3\nM493.2 T9999"), "{nc}");
}

fn calibration() -> Value {
    json!({"dialect":"carvera_community","mode":"preview","slot":999990,
 "contacts":[{"axis":"X","direction":1,"at":[30,0,-2]}],
 "min":[-50,-50,-10],"max":[50,50,20],"top_z":0,"clearance":8,"gap":2,
 "uncertainty":0.25,"travel":3,"stopping":0.1,"overtravel":1.5,"radius":1,
 "search_feed":60,"precision_feed":15,"corridors_confirmed":true})
}

#[test]
fn wave20_strict_calibration_readback() {
    let mut s = Session::default();
    let v = calibration();
    let plan = run(&mut s, "cam.probe.plan", v.clone());
    let m = serde_json::from_value(v).unwrap();
    let p = crate::machine::profile("carvera_c1").unwrap();
    let nc = plan["gcode"].as_str().unwrap();
    for (a, b) in [
        ("M5", ""),
        ("M5", "M5M03"),
        ("T999990", "T0"),
        ("T999990", "T-1"),
        ("G0 Z8", "G0 Z-8"),
        ("X3.000 F60", "X30 F60"),
        ("F15", "F65"),
        ("G4 S1", "M4"),
        ("G4 S1", "M0 (confirm probe released before resume)"),
        ("G4 S1", ""),
        ("G4 S3", "G4 S2.9999999999"),
        ("G4 S3", "G4 S2.999999999999999999"),
        ("M2", "G10 L2"),
        ("M2", "G91"),
        ("M2", "M495"),
        ("M2", "#101=#5021"),
        ("G1 X28", "G1 X29"),
    ] {
        let altered = nc.replacen(a, b, 1);
        assert!(
            crate::cmd::cam_readback::validate_calibration(&altered, &m, &p).is_err(),
            "{a} -> {b} {nc}"
        );
    }
}

#[test]
fn wave20_modes_and_capability_guards() {
    let mut s = Session::default();
    let mut v = calibration();
    v["mode"] = json!("dry_run");
    assert_eq!(
        run(&mut s, "cam.probe.plan", v.clone())["gcode"],
        "(dry run - no motion)\n"
    );
    v["mode"] = json!("program");
    v["dialect"] = json!("grbl");
    v["slot"] = Value::Null;
    let a = run(&mut s, "cam.probe.plan", v.clone());
    assert!(
        a["gcode"]
            .as_str()
            .unwrap()
            .contains("G91\nG38.2 X3.000 F15.000\nG90")
    );
    v["dialect"] = json!("carvera_stock");
    v["slot"] = json!(0);
    error(&mut s, "cam.probe.plan", v.clone());
    v["stock_g38_confirmed"] = json!(true);
    error(&mut s, "cam.probe.plan", v.clone());
    v["contacts"] = json!([{"at":[0,0,1],"axis":"Z","direction":-1}]);
    run(&mut s, "cam.probe.plan", v);
    for (k, n) in [
        ("slot", -1),
        ("slot", 0),
        ("slot", 2),
        ("travel", 26),
        ("overtravel", 1),
        ("clearance", 1),
        ("stopping", 0),
        ("precision_feed", 60),
    ] {
        let mut v = calibration();
        v[k] = json!(n);
        error(&mut s, "cam.probe.plan", v);
    }
}

#[test]
fn wave20_rotary_park_jaw_guard() {
    let mut s = Session::default();
    let mut v = calibration();
    v["contacts"] = json!([{"axis":"Y","direction":1,"at":[30,0,-2],"a":0},{"axis":"Y","direction":1,"at":[30,0,-2],"a":180}]);
    v["chuck_face_x"] = json!(0);
    v["assembly_radius"] = json!(9);
    let a = run(&mut s, "cam.probe.plan", v.clone());
    let nc = a["gcode"].as_str().unwrap();
    assert_eq!(
        nc.matches("G53 G0 Z-3.000\nG53 G0 Y-100.000\nG0 A").count(),
        2
    );
    let m = serde_json::from_value(v.clone()).unwrap();
    let p = crate::machine::profile("carvera_c1").unwrap();
    assert!(
        crate::cmd::cam_readback::validate_calibration(
            &nc.replacen("G53 G0 Y-100.000", "", 1),
            &m,
            &p
        )
        .is_err()
    );
    v["chuck_face_x"] = json!(10);
    error(&mut s, "cam.probe.plan", v);
}

#[test]
fn wave20_axis_injection_rejected_before_mutation() {
    let mut s = bored_plate();
    let before = s.doc.cam.clone();
    for axis in ["", "a", " A", "A ", "A\nM3", "A\t", "AX", "X", "Ａ"] {
        error(&mut s, "cam.probe", json!({"kind":"rotary","slot":999990,"radius":[15.,3.],"clearance":40.,"axis":axis}));
        assert_eq!(s.doc.cam, before);
    }
}

#[test]
fn wave20_active_firmware_overrides_saved_setup() {
    let mut s = bored_plate();
    let before = s.doc.cam.clone();
    run(&mut s, "cam.probe.plan", calibration());
    run(&mut s, "machine.set", json!({"profile":"carvera_c1_stock"}));
    assert_eq!(before, s.doc.cam);
    assert!(error(&mut s, "cam.probe.plan", calibration()).contains("active machine"));
    run(&mut s, "machine.set", json!({"profile":"carvera_c1"}));
    run(&mut s, "cam.probe.plan", calibration());
}

#[test]
fn wave20_integer_dwell_and_carvera_release_gate() {
    let mut s = Session::default();
    let plan = run(&mut s, "cam.probe.plan", calibration());
    let nc = plan["gcode"].as_str().unwrap();
    assert!(nc.contains("G4 S1\nG38.2"));
    assert!(!nc.contains("M0"));
    let mut grbl = calibration();
    grbl["dialect"] = json!("grbl");
    grbl["slot"] = Value::Null;
    let plan = run(&mut s, "cam.probe.plan", grbl);
    assert!(plan["gcode"].as_str().unwrap().contains("M0 (confirm probe released before resume)"));
}

#[test]
fn wave20_rotary_defaults_to_midspan_and_axis_depth() {
    let mut s = bored_plate();
    run(&mut s, "cam.probe", json!({"kind":"rotary","slot":999990,"clearance":40.}));
    let job = s.cam.as_ref().unwrap();
    let z = super::block(job).unwrap();
    assert_eq!(z.at, [0., 0., -job.stock.size[2] / 2.]);
}

#[test]
fn wave20_unequal_round_rotary_stock_is_rejected() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":40, "width":20, "height":20, "body_name":"Bar"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".into() }];
    run(&mut s, "cam.job.create", json!({"rotary":{"diameter":40., "length":60.}}));
    let err = error(&mut s, "cam.job.set", json!({"stock": [60., 40., 30.]}));
    assert!(err.contains("equal Y and Z"), "unexpected error: {err}");
    // Even if loaded with unequal round stock, both cam.probe and export-time checked_block refuse it.
    std::sync::Arc::make_mut(&mut s.doc).cam.as_mut().unwrap().stock.size = [60., 40., 30.];
    let job = s.cam.as_mut().unwrap();
    job.stock.size = [60., 40., 30.];
    job.setup.stock.size = [60., 40., 30.];
    let err2 = error(&mut s, "cam.probe", json!({"kind":"rotary", "slot":999990, "tip":2., "gap":2.}));
    assert!(err2.contains("equal Y and Z"), "unexpected error: {err2}");
}

#[test]
fn wave20_rotary_rapid_uses_oversized_blank() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":40, "width":20, "height":20, "body_name":"Bar"}));
    s.selection = vec![crate::Sel::Body { name: "Bar".into() }];
    run(&mut s, "cam.job.create", json!({"rotary":{"diameter":40., "length":60.}}));
    let request = json!({"kind":"rotary", "slot":999990, "tip":2., "gap":2.});
    run(&mut s, "cam.probe", request.clone());
    let job = s.cam.as_ref().unwrap();
    let block = super::checked_block(job).unwrap().unwrap();
    assert_eq!(block.radius, [20., 20.]);
    let frame = cam_post::emit::Frame { dx: 0., dy: -block.at[1], dz: -block.at[2] };
    let lines = cam_post::zeroing::render(&block, &frame).unwrap();
    for approach in ["G0 Z23.000", "G0 Y23.000"] {
        assert_eq!(lines.iter().filter(|l| l.as_str() == approach).count(), 2);
    }
    for invalid in [[10., 10.], [20., 10.], [21., 20.]] {
        let mut bad = request.clone();
        bad["radius"] = json!(invalid);
        assert!(error(&mut s, "cam.probe", bad).contains("physical blank"));
    }
    // Restore an old routine measured against the part. Recheck at export.
    let job = s.cam.as_mut().unwrap();
    job.setup.probe.radius = [10., 10.];
    assert!(crate::cmd::cam::post::document_of(job, None).unwrap_err().to_string().contains("physical blank"));
}

#[test]
fn wave20_clear_probe_keeps_stock_machine() {
    let mut s = bored_plate();
    run(&mut s, "cam.probe", json!({"kind":"face"}));
    run(&mut s, "machine.set", json!({"profile":"carvera_c1_stock"}));
    assert_eq!(s.cam.as_ref().unwrap().setup.machine, "carvera_c1_stock");
    run(&mut s, "cam.probe", json!({"clear":true}));
    assert_eq!(run(&mut s, "machine.get", json!({}))["machine"]["id"], "carvera_c1_stock");
    assert_eq!(s.doc.cam.as_ref().unwrap().machine, "carvera_c1_stock");
    assert!(error(&mut s, "cam.probe.plan", calibration()).contains("active machine"));
}

#[test]
fn wave20_flipped_sheet_matches_exported_g10() {
    use crate::cmd::cam_sheet::{html_of, sheet_of, text_of};
    let mut s = bored_plate();
    let top = top_face(&s);
    let body = s.model.state().bodies.first().unwrap().body.clone();
    let bottom = body.faces(body.size() * 2e-3).unwrap().iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z <= -0.999))
        .max_by(|a, b| a.area.total_cmp(&b.area)).unwrap().index as u64;
    run(&mut s, "cam.job.create", json!({
        "face":{"body":"Plate","index":top}, "placements":[{},{"flip":true}],
        "tools":[{"number":2,"kind":"drill","diameter":8.,"shank":3.175,"rpm":8000,"plunge":100}]
    }));
    run(&mut s, "cam.toolpath.add", json!({"op":"drill","depth":2.,"setup":1,"face":{"body":"Plate","index":bottom}}));
    run(&mut s, "cam.probe", json!({"kind":"corner","slot":999990}));
    let path = scratch("flipped").join("side-b.nc");
    run(&mut s, "cam.gcode.export", json!({"path":path.to_string_lossy(),"setup":"b","force":true}));
    let nc = std::fs::read_to_string(path).unwrap();
    let line = nc.lines().find(|l| l.starts_with("G10 L2")).unwrap();
    let job = s.cam.as_ref().unwrap();
    let both = sheet_of(job, None, None, vec![], None, None);
    assert_ne!(both.probe.as_ref().unwrap().zero_line, line);
    assert_eq!(both.second.as_ref().unwrap().probe.as_ref().unwrap().zero_line, line);
    let b = sheet_of(job, None, None, vec![], None, Some(1));
    let probe = b.probe.as_ref().unwrap();
    assert_eq!(probe.zero_line, line);
    assert!(probe.steps.iter().any(|step| step.contains(line)));
    assert!(html_of(&b).contains(line));
    assert!(text_of(&b).join(" ").split_whitespace().collect::<Vec<_>>().join(" ").contains(line));
}

#[test]
fn wave20_stock_refuses_register_zeroing_even_for_t0() {
    use cam_post::PostProcessor as _;
    let mut s = bored_plate();
    run(&mut s, "cam.toolpath.add", json!({"op":"drill", "depth":4.}));
    run(&mut s, "cam.probe", json!({"kind":"face"}));
    let job = s.cam.as_ref().unwrap();
    let prepared = crate::cmd::cam::post::document_of(job, None).unwrap();
    let community = crate::cmd::cam::post::post_for(&job.machine);
    assert!(community.render(&prepared).unwrap().contains("#2000"));
    run(&mut s, "machine.set", json!({"profile":"carvera_c1_stock"}));
    let job = s.cam.as_ref().unwrap();
    let stock = crate::cmd::cam::post::post_for(&job.machine);
    assert!(stock.render(&prepared).unwrap_err().to_string().contains("Community firmware"));
    let why = crate::cmd::cam::post::document_of(job, None).unwrap_err().to_string();
    assert!(why.contains("Community firmware"), "{why}");
    assert!(super::view(job).zero_line.is_empty());
    assert!(super::view(job).steps.is_empty());
    assert!(error(&mut s, "cam.probe", json!({"kind":"face"})).contains("Community firmware"));
    run(&mut s, "cam.probe", json!({"clear":true}));
    assert!(crate::cmd::cam::post::document_of(s.cam.as_ref().unwrap(), None).unwrap().zeroing.is_none());
}
