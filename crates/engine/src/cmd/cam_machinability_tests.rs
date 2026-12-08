//! Tests for `cam.machinability`: the verdict a part gets before a toolpath exists.
//!
//! Three parts, and the questions the card asks of them. A clean plate must answer **nothing**
//! found and none skipped — a checker that always finds something is a checker nobody reads. The
//! deliberately bad body must catch each defect exactly once, with the number it measured. And the
//! E13g lid must name the cutter its rack does not hold rather than saying "a smaller tool is
//! needed".

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// The findings of one kind, as the reply wrote them.
fn of_kind<'a>(reply: &'a Value, kind: &str) -> Vec<&'a Value> {
    reply["findings"].as_array().into_iter().flatten().filter(|f| f["kind"] == kind).collect()
}

/// Every finding of one kind as one string, so a test can assert on the measurement and the rule
/// together (`the number is in the finding, not only the cutter name`).
fn said(reply: &Value, kind: &str) -> String {
    of_kind(reply, kind).iter().map(|f| f.to_string()).collect::<Vec<_>>().join("\n")
}

fn check_line<'a>(reply: &'a Value, name: &str) -> &'a Value {
    reply["checks"].as_array().into_iter().flatten().find(|c| c["check"] == name).unwrap_or_else(|| panic!("no `{name}` check in {reply}"))
}

/// A plain plate and the job the panel would make of it: one face, one cutter, nothing else.
fn clean_plate() -> (Session, Value) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60.0, "width": 40.0, "height": 10.0, "body_name": "Plate"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    let job = run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [60.0, 40.0, 10.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "flute_length": 25.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 1000.0,
            "plunge": 200.0,
            "stepdown": 3.0,
            "stepover": 0.452
        }),
    );
    (s, job)
}

#[test]
fn a_clean_plate_produces_no_findings() {
    let (mut s, _job) = clean_plate();
    let reply = run(&mut s, "cam.machinability", json!({}));
    assert_eq!(reply["status"], "ready", "a plain plate is ready: {reply}");
    assert_eq!(reply["findings"].as_array().map(Vec::len), Some(0), "and nothing is invented to justify the check: {reply}");
    assert_eq!(reply["verdict"], "Ready — nothing in this part needs a cutter the rack does not hold (7 checks ran).");
    // Every check looked, and said what it looked at: "nothing found" must not be an alias for
    // "did not run".
    for name in ["stock", "degenerate", "undercut", "wall", "corner", "narrow", "reach"] {
        let line = check_line(&reply, name);
        assert!(line["skipped"].is_null(), "`{name}` ran on a clean plate: {line}");
        assert!(line["looked_at"].as_str().is_some_and(|s| !s.is_empty()), "`{name}` says what it looked at: {line}");
    }
    assert!(reply["elapsed_ms"].as_f64().unwrap_or(f64::MAX) < 2000.0, "the panel asks this on open: {reply}");
}

#[test]
fn the_bad_body_is_caught_once_per_defect_with_its_own_number() {
    // A 60 × 40 × 10 plate carrying, on purpose:
    //  • a 14 × 14 pocket 6 mm deep whose four corners are square (no cutter on the rack leaves
    //    a square internal corner);
    //  • two 30 mm slots 5 mm deep with a 0.8 mm wall left standing between them;
    //  • a 1.2 mm wide slot 6 mm deep, narrower than the Ø3.175 the rack's narrowest cutter.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60.0, "width": 40.0, "height": 10.0, "body_name": "Bad"}));
    // The square-cornered pocket: cut from the top (z = 10) down to z = 4.
    run(&mut s, "solid.box", json!({"length": 14.0, "width": 14.0, "height": 6.1, "corner": [3.0, 3.0, 4.0], "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Bad", "tools": ["Pocket"], "operation": "cut"}));
    // Two slots leaving a 0.8 mm wall between them: y 4.6..14.6 and 15.4..25.4, 5 mm deep.
    run(&mut s, "solid.box", json!({"length": 30.0, "width": 10.0, "height": 5.1, "corner": [25.0, 4.6, 5.0], "body_name": "SlotA"}));
    run(&mut s, "solid.box", json!({"length": 30.0, "width": 10.0, "height": 5.1, "corner": [25.0, 15.4, 5.0], "body_name": "SlotB"}));
    run(&mut s, "solid.combine", json!({"target": "Bad", "tools": ["SlotA", "SlotB"], "operation": "cut"}));
    // The narrow slot: 1.2 mm wide, 6 mm deep.
    run(&mut s, "solid.box", json!({"length": 20.0, "width": 1.2, "height": 6.1, "corner": [25.0, 30.0, 4.0], "body_name": "Narrow"}));
    run(&mut s, "solid.combine", json!({"target": "Bad", "tools": ["Narrow"], "operation": "cut"}));

    s.selection = vec![crate::Sel::Body { name: "Bad".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [60.0, 40.0, 10.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "flute_length": 25.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 1000.0,
            "plunge": 200.0,
            "stepdown": 3.0,
            "stepover": 0.452
        }),
    );
    let reply = run(&mut s, "cam.machinability", json!({"wall_mm": 0.8}));
    println!("BAD BODY: {}", serde_json::to_string_pretty(&reply).unwrap_or_default());

    // Exactly once each: one corner finding (the pocket's four square corners are one admission
    // of the same defect, reported with the count), one wall, one narrow floor.
    assert_eq!(of_kind(&reply, "corner").len(), 1, "the square pocket is one corner finding: {reply}");
    let corner = said(&reply, "corner");
    assert!(corner.contains("radius 0.00"), "the sharp corner names its radius: {corner}");
    assert!(corner.contains("Ø3.175"), "and the cutter the rack's narrowest leaves: {corner}");

    assert_eq!(of_kind(&reply, "wall").len(), 1, "one wall, one finding: {reply}");
    let wall = said(&reply, "wall");
    assert!(wall.contains("0.8"), "the wall's own thickness is in the finding: {wall}");
    assert!(wall.contains("threshold 0.80") || wall.contains("0.80 mm"), "and the threshold it was held to: {wall}");

    assert_eq!(of_kind(&reply, "narrow").len(), 1, "one narrow slot, one finding: {reply}");
    let narrow = said(&reply, "narrow");
    assert!(narrow.contains("1.2"), "the slot's own width is in the finding: {narrow}");
    assert!(narrow.contains("Ø3.175"), "and the narrowest cutter the rack holds: {narrow}");

    // A defect is not reported twice under another name: nothing at all about stock, degenerate
    // geometry or undercuts on a plate that has none.
    for quiet in ["stock", "degenerate", "undercut"] {
        assert_eq!(of_kind(&reply, quiet).len(), 0, "no `{quiet}` finding on this body: {}", said(&reply, quiet));
    }
    assert_eq!(reply["status"], "cannot_cut", "the part cannot be cut as drawn: {reply}");
    assert_eq!(reply["wall_mm"], 0.8, "the reply prints the threshold it used: {reply}");
}

#[test]
#[ignore = "reads the operator's own cap job outside the repo; run it by hand with --ignored"]
fn the_cap_job_reports_what_a_machinist_can_act_on() {
    let path = "/home/austin/solidcraft-tools/jobs/mfp-cap-r8/mfp-pvc-pipe-bottom-cap-r8-ordered.solidcraft";
    let mut s = Session::default();
    run(&mut s, "doc.open", json!({"path": path}));
    let job = run(&mut s, "cam.job", json!({}));
    assert!(job["job"].is_object(), "the cap's own job plans back: {job}");
    let reply = run(&mut s, "cam.machinability", json!({}));
    println!("CAP: {}", serde_json::to_string_pretty(&reply).unwrap_or_default());
    // The lettering is engraved with a 60° point, so its floors are floors the point spans at the
    // fraction of a millimetre it descends: the part is not impossible and `narrow` has nothing
    // to say about glyphs narrower than the bit's waist.
    assert_ne!(reply["status"], "cannot_cut", "a cap whose lettering a V-bit cuts is not impossible: {reply}");
    assert_eq!(of_kind(&reply, "narrow").len(), 0, "no letter floor asks for a cutter the rack lacks: {}", said(&reply, "narrow"));
    // What is left about the lettering is a warning an operator can act on — the point's own
    // footprint drafts the glyph corners — and nothing in the part is a missing cutter.
    assert_eq!(reply["status"], "attention", "the cap is cuttable with care, not impossible: {reply}");
    for f in reply["findings"].as_array().into_iter().flatten() {
        assert_eq!(f["severity"], "warning", "nothing about this cap is a requirement: {f}");
    }
}

#[test]
fn repeated_narrow_floors_at_one_level_are_one_finding_with_their_count() {
    // Six 0.50 mm grooves, all 3 mm deep, in a plate cut only by a Ø3.175 flat cutter: one defect
    // repeated six times is one sentence with its count and its worst number, not six sentences
    // that bury whatever else the part has to say.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60.0, "width": 40.0, "height": 10.0, "body_name": "Plate"}));
    let mut tools: Vec<Value> = Vec::new();
    for k in 0..6 {
        let y = 6.0 + f64::from(k) * 5.0;
        let name = format!("Slot{k}");
        run(&mut s, "solid.box", json!({"length": 40.0, "width": 0.5, "height": 3.1, "corner": [30.0, y, 6.9], "body_name": name}));
        tools.push(json!(name));
    }
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": tools, "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [60.0, 40.0, 10.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "flute_length": 25.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 1000.0,
            "plunge": 200.0,
            "stepdown": 3.0,
            "stepover": 0.452
        }),
    );
    let reply = run(&mut s, "cam.machinability", json!({}));
    println!("REPEATS: {}", serde_json::to_string_pretty(&reply).unwrap_or_default());
    assert_eq!(of_kind(&reply, "narrow").len(), 1, "six grooves at one level are one finding: {reply}");
    let narrow = said(&reply, "narrow");
    assert!(narrow.contains("floors at this level"), "the finding counts the repeats: {narrow}");
    assert!(narrow.contains("0.50"), "and keeps the worst floor's own width: {narrow}");
    assert!(narrow.contains("Ø3.175"), "against the narrowest cutter the rack holds: {narrow}");
    assert!(narrow.contains(" face") || narrow.contains("faces"), "the finding says how many faces it speaks for: {narrow}");
}

#[test]
fn a_point_too_wide_for_the_floor_at_its_depth_still_refuses_with_the_number() {
    // A 0.050 mm groove three millimetres down in a plate, cut with nothing but a 60° V-bit:
    // at 3.1 mm below the rim the flanks are over three millimetres apart, so no depth the
    // drawing offers lets the point into a 0.050 mm floor. The refusal has to carry the number.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40.0, "width": 40.0, "height": 10.0, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 10.0, "width": 0.050, "height": 3.1, "corner": [20.0, 20.0, 6.9], "body_name": "Groove"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Groove"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [40.0, 40.0, 10.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "shank": 3.175,
            "kind": "engraving",
            "tip_angle": 60.0,
            "tip_diameter": 0.1,
            "flute_length": 8.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 300.0,
            "plunge": 100.0,
            "stepdown": 1.0
        }),
    );
    let reply = run(&mut s, "cam.machinability", json!({}));
    println!("POINT-FLOOR: {}", serde_json::to_string_pretty(&reply).unwrap_or_default());
    assert_eq!(reply["status"], "cannot_cut", "a 0.050 mm floor three millimetres down is unreachable: {reply}");
    let narrow = said(&reply, "narrow");
    assert!(narrow.contains("0.05"), "the floor's own width is in the refusal: {narrow}");
    assert!(narrow.contains("3.1") || narrow.contains("3.10"), "and the depth that makes it impossible: {narrow}");
    // The same pointed bit's square corner is spoken as a warning with the angle and the depth in
    // it — never as "open the corner to the tool radius", which is advice for a round cutter.
    let corner = said(&reply, "corner");
    assert!(corner.contains("\"severity\":\"warning\""), "a point's drafted corner is a warning, not a missing cutter: {corner}");
    assert!(corner.contains("smaller-angle bit"), "the remedy is a sharper point or a shallower cut: {corner}");
}

#[test]
fn a_wide_point_that_spans_the_floor_at_its_offered_depth_passes() {
    // A Ø4.00 round pocket 0.40 mm deep, cut with a 165° point: the cone stands about 6.08 mm
    // across there, clamped at the Ø3.175 shank, so the floor is comfortably spanned and no
    // cutter is asked for. A round floor has no square corner to confuse the verdict.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40.0, "width": 40.0, "height": 8.0, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"radius": 2.0, "height": 0.4, "base": [20.0, 20.0, 7.6], "body_name": "Bowl"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bowl"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [40.0, 40.0, 8.0],
            "part_offset": [0.0, 0.0, 0.0],
            "face_allowance": 0.0,
            "margin": 0.0,
            "material": "pvc",
            "tool_diameter": 3.175,
            "shank": 3.175,
            "kind": "engraving",
            "tip_angle": 165.0,
            "tip_diameter": 0.1,
            "flute_length": 8.0,
            "overall_length": 38.0,
            "rpm": 12000.0,
            "feed": 300.0,
            "plunge": 100.0,
            "stepdown": 1.0
        }),
    );
    let reply = run(&mut s, "cam.machinability", json!({}));
    println!("WIDE-POINT: {}", serde_json::to_string_pretty(&reply).unwrap_or_default());
    assert_eq!(of_kind(&reply, "narrow").len(), 0, "the 165° point spans the floor at 0.40 mm down: {reply}");
    assert_eq!(reply["status"], "ready", "nothing else about this bowl needs a cutter: {reply}");
}

#[test]
fn the_e13g_lid_names_the_cutter_its_rack_cannot_give_it() {
    let mut s = Session::default();
    let dir = std::env::temp_dir().join(format!("solidcraft-machinability-e13g-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch dir");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({"path": design}));
    // The document carries his own job (a face pass, the boss pocket, a bore); `cam.job` plans it
    // back, which is what makes the rack and the blank the check's own.
    let job = run(&mut s, "cam.job", json!({}));
    assert!(job["job"].is_object(), "the fixture's job was planned back: {job}");
    let reply = run(&mut s, "cam.machinability", json!({}));
    println!("E13G: {}", serde_json::to_string_pretty(&reply).unwrap_or_default());
    assert!(reply["elapsed_ms"].as_f64().unwrap_or(f64::MAX) < 5000.0, "the check has to be affordable on open: {reply}");
    assert_ne!(reply["status"], "ready", "the rack cannot cut this lid as drawn: {reply}");
    // By the numbers, not "a smaller tool is needed": the 1.00 mm annular land at 13.10 mm down
    // is the feature, the rack's Ø3.175 cannot enter it, and what would is a Ø1 cutter with
    // 13.10 mm of flute — none of which the rack holds.
    let narrow = said(&reply, "narrow");
    assert!(narrow.contains("1.00 mm wide"), "the land's own width is measured: {narrow}");
    assert!(narrow.contains("13.10 mm below the stock top"), "and the depth it sits at: {narrow}");
    assert!(narrow.contains("Ø3.175"), "against the narrowest cutter the rack does hold: {narrow}");
    assert!(narrow.contains("Ø1 cutter") && narrow.contains("13.10 mm of flute"), "and the cutter that would do it, in its own numbers: {narrow}");
    // The lid's inner roof leaves a band under a void as well: nothing on the rack reaches that
    // from this side, whatever the dimensions, and the finding says so with its area and depth.
    let under = said(&reply, "undercut");
    assert!(under.contains("mm² of material sits under a void"), "the hidden band is reported: {under}");
    assert!(reply["elapsed_ms"].as_f64().unwrap_or(f64::MAX) < 4500.0, "the check is affordable on open: {reply}");
}

// ── The gate: a body the tessellation check calls degenerate is not planned on ────────────────

/// `tests/step-regressions/faceted_lens_face.step`: the kernel's own lens-face regression fixture
/// (a 10 mm box with one no-area face), imported through the same command an operator uses.
fn lens_face_body(s: &mut Session) -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/step-regressions/faceted_lens_face.step");
    let reply = run(s, "file.insert_step", json!({"path": path.to_string_lossy()}));
    reply["created_bodies"][0].as_str().expect("the import names its body").to_string()
}

/// The face pointing straight up — the one a 2.5D job is built from — chosen from the face list
/// the way an operator reads it, so the test does not hard-code a number that a different STEP
/// reader would move.
fn upward_face(s: &mut Session, body: &str) -> u64 {
    let faces = run(s, "model.faces", json!({"body": body}));
    let up = |f: &Value| f["plane_normal"].as_array().and_then(|n| n.get(2)).and_then(Value::as_f64).is_some_and(|z| z > 0.999);
    let z = |f: &Value| f["centroid"].as_array().and_then(|c| c.get(2)).and_then(Value::as_f64).unwrap_or(f64::MIN);
    let face = faces["faces"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|f| up(f))
        .max_by(|a, b| z(a).total_cmp(&z(b)))
        .expect("the box has a face pointing up");
    face["index"].as_u64().expect("a face index")
}

/// **`cam.job.create` and `cam.plan` refuse a body `cam.machinability` calls degenerate**, quoting
/// that finding and naming the face, so a worker is told to re-export instead of discovering it in
/// `cam.verify` (`t_2d24a600`: the E13g cover lid planned cleanly on a body one no-area triangle
/// made unfit to measure, and every boolean against it failed in the kernel).
#[test]
fn a_degenerate_body_is_refused_at_creation_and_at_planning_naming_its_face() {
    let mut s = Session::default();
    let body = lens_face_body(&mut s);
    let face = upward_face(&mut s, &body);
    let job = json!({
        "face": {"body": body, "index": face},
        "material": "pvc",
        "tool_diameter": 3.0,
        "flute_length": 20.0,
        "overall_length": 35.0,
        "rpm": 12000.0,
        "feed": 900.0,
        "plunge": 200.0,
        "stepdown": 2.0,
        "stepover": 1.2
    });

    // 1. Creation refuses, quoting the check's own measurement and naming the face.
    let refused = s.execute("cam.job.create", &job).unwrap_err().to_string();
    assert!(refused.contains("is degenerate"), "the refusal says what it is: {refused}");
    assert!(refused.contains("carry zero area") || refused.contains("have no area"), "and quotes the measurement: {refused}");
    assert!(refused.contains("face "), "and names the face `model.faces` prints: {refused}");
    assert!(refused.contains("allow_degenerate"), "and states the one way past it: {refused}");
    assert!(refused.contains("cam.machinability"), "and ties the words to the check: {refused}");

    // 2. The way past it is deliberate and stated, and it works.
    let mut allowed = job.clone();
    allowed["allow_degenerate"] = json!(true);
    let created = run(&mut s, "cam.job.create", allowed);
    assert!(created["job"]["ops"].is_array() || created["job"].is_object(), "the job was built: {created}");

    // 3. `cam.plan` refuses the same body in the same words — before it proposes a row, and even
    //    though the job now exists (a cached or saved job does not defeat the gate).
    let planned = s.execute("cam.plan", &json!({})).unwrap_err().to_string();
    assert!(planned.contains("is degenerate"), "the planner refuses too: {planned}");
    assert!(planned.contains("carry zero area") || planned.contains("have no area"), "{planned}");

    // 4. `cam.machinability` is where the words came from: it reports the same defect, with the
    //    face in the measurement.
    let reply = run(&mut s, "cam.machinability", json!({}));
    assert_eq!(reply["status"], "cannot_cut", "{reply}");
    let degenerate = said(&reply, "degenerate");
    assert!(degenerate.contains("zero area"), "the finding names the defect: {degenerate}");
    assert!(degenerate.contains("face "), "the finding names the face: {degenerate}");
}

/// The gate is not a tax on healthy parts: a plain plate creates, plans and measures as it always
/// did, and nothing in the reply mentions tessellation defects.
#[test]
fn a_clean_body_passes_the_gate_without_a_word() {
    let (mut s, job) = clean_plate();
    assert!(job["job"].is_object(), "a plain plate still creates a job: {job}");
    let reply = run(&mut s, "cam.machinability", json!({}));
    assert_eq!(reply["status"], "ready", "{reply}");
    assert!(!said(&reply, "degenerate").contains("no area"), "nothing to say: {reply}");
}
