//! Tests for `cam.job.origin`: what the machine calls zero, the post that subtracts it, and the
//! two-setup story it exists for.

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
    let dir = std::env::temp_dir().join(format!("solidcraft-origin-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// A 60 x 40 x 10 plate with a Ø3.4 hole through it at (45, 12) — off centre on both axes, so a
/// zero on the hole's axis cannot be mistaken for a zero at the blank's centre.
fn plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [45, 12, -1], "radius": 1.7, "height": 12.0, "body_name": "Bore"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// The body's up-facing faces, highest first: `(index, z)`.
fn up_faces(s: &Session) -> Vec<(u64, f64)> {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    let mut up: Vec<(u64, f64)> =
        faces.iter().filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 2.0).map(|f| (f.index as u64, f.centroid.z)).collect();
    up.sort_by(|a, b| b.1.partial_cmp(&a.1).expect("two heights compare"));
    up
}

/// The up-facing face of the body as it stands now (after a flip, the other face is up).
fn top_face(s: &Session) -> u64 {
    up_faces(s).first().map(|(i, _)| *i).expect("an up-facing face")
}

/// A job on the plate's top face with a Ø3.4 drill in T1 and a 3.175 flat in T2.
fn job_on_top(s: &mut Session) -> Value {
    let top = top_face(s);
    let v = run(
        s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "tools": [
                {"number": 1, "kind": "drill", "diameter": 3.4, "shank": 3.175, "rpm": 9000, "plunge": 120},
                {"number": 2, "kind": "flat", "diameter": 3.175, "shank": 3.175, "rpm": 9000}
            ]
        }),
    );
    // `cam.job.create` answers with the job it made; the two-setup test reads `cam.job`'s own
    // envelope, so hand back the same thing both times: the job itself.
    v.get("job").cloned().unwrap_or(v)
}

/// The ordinal of the hole's loop on the job's face, as `cam.job` reports it.
fn hole_loop(job: &Value) -> u64 {
    job["loops"]
        .as_array()
        .expect("loops")
        .iter()
        .find(|l| l["hole"].as_bool() == Some(true))
        .and_then(|l| l["ordinal"].as_u64())
        .expect("a hole loop on the face")
}

/// Post the job and hand back the program.
///
/// Forced: the origin fixtures plan a pocket 2 mm down on a part whose top face sits 0.5 mm into
/// the blank, which is a real gouge and `cam.verify` refuses it — rightly. These tests are about
/// where the post puts zero, not about whether the cut is safe; the gate's refusals and overrides
/// have their own tests (`a_program_four_tenths_too_deep_…`, `forcing_past_a_gouge_…`).
fn post(s: &mut Session, name: &str) -> String {
    let path = scratch(name).join(format!("{name}.nc"));
    run(s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    std::fs::read_to_string(path).expect("the program was written")
}

/// Every commanded position in a program, in order, with the modal state a controller keeps.
fn moves(text: &str) -> Vec<[Option<f64>; 3]> {
    let mut cur: [Option<f64>; 3] = [None, None, None];
    let mut out = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('(') || line.starts_with('%') {
            continue;
        }
        let mut any = false;
        for word in line.split_whitespace() {
            let mut chars = word.chars();
            let Some(letter) = chars.next() else { continue };
            let slot = match letter {
                'X' => 0,
                'Y' => 1,
                'Z' => 2,
                _ => continue,
            };
            if let Ok(v) = chars.as_str().parse::<f64>() {
                cur[slot] = Some(v);
                any = true;
            }
        }
        if any {
            out.push(cur);
        }
    }
    out
}

/// The position a program drives to first below the stock top: where its cut starts.
fn first_cut(text: &str) -> [f64; 3] {
    moves(text)
        .into_iter()
        .find_map(|m| match m {
            [Some(x), Some(y), Some(z)] if z < -1e-9 => Some([x, y, z]),
            _ => None,
        })
        .expect("a move below the stock top")
}

/// The first position the program moves to, in XY only. A zero on the blank's bottom face puts
/// every Z above zero, so a test that asks *where* the cut is must not also require a negative Z.
fn first_xy(text: &str) -> [f64; 2] {
    moves(text)
        .into_iter()
        .find_map(|m| match m {
            [Some(x), Some(y), _] => Some([x, y]),
            _ => None,
        })
        .expect("a move in XY")
}

/// The lowest Z a program commands.
fn lowest(text: &str) -> f64 {
    moves(text).into_iter().filter_map(|m| m[2]).fold(f64::INFINITY, f64::min)
}

// ---------------------------------------------------------------- the default does not move

#[test]
fn a_job_that_picks_no_origin_posts_exactly_what_it_did_and_says_nothing_new() {
    let mut s = plate();
    job_on_top(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    let untouched = post(&mut s, "untouched");
    assert!(untouched.contains("origin top_center"), "{untouched}");
    assert!(!untouched.contains("zero at"), "a default job adds no line: {untouched}");
    // Saying `default` out loud is the same program, byte for byte.
    run(&mut s, "cam.job.origin", json!({"kind": "default"}));
    let said = post(&mut s, "said");
    // Under the identity block: `cam.job.origin` moves the document's revision, which the header
    // states, and the program it describes is what must not move.
    assert_eq!(crate::cmd::cam::tests::program_body(&said), crate::cmd::cam::tests::program_body(&untouched), "the default origin must not move a byte");
    let job = run(&mut s, "cam.job", json!({})).get("job").cloned().expect("a job");
    assert_eq_str(&job["origin"]["kind"], "stock_corner");
    assert_eq!(job["origin"]["default"], true, "{job}");
    let zero = job["origin"]["zero"].as_array().expect("zero");
    let size = job["stock"]["size"].as_array().expect("stock");
    assert!(near(zero[0].as_f64().unwrap(), -size[0].as_f64().unwrap() / 2.0, 1e-9), "{zero:?}");
    assert!(near(zero[1].as_f64().unwrap(), -size[1].as_f64().unwrap() / 2.0, 1e-9), "{zero:?}");
    assert!(near(zero[2].as_f64().unwrap(), 0.0, 1e-9), "{zero:?}");
}

// ---------------------------------------------------------------- each kind, by number

#[test]
fn every_corner_of_the_blank_and_both_of_its_faces_can_be_zero() {
    let mut s = plate();
    let job = job_on_top(&mut s);
    // A pocket on the top face, so there is a program to post: the corner picks are read off the
    // moves it makes, not guessed at.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "tool": 2}));
    let size: Vec<f64> = job["stock"]["size"].as_array().expect("stock").iter().filter_map(Value::as_f64).collect();
    let (w, h, t) = (size[0], size[1], size[2]);
    let base = moves(&post(&mut s, "corner-base"));
    for (corner, sx, sy) in [("front_left", -1.0, -1.0), ("front_right", 1.0, -1.0), ("back_left", -1.0, 1.0), ("back_right", 1.0, 1.0)] {
        for (side, dz) in [("top", 0.0), ("bottom", -t)] {
            let out = format!("corner-{corner}-{side}");
            let view = run(&mut s, "cam.job.origin", json!({"kind": "stock_corner", "corner": corner, "side": side}));
            let zero = view["job"]["origin"]["zero"].as_array().expect("zero");
            assert!(near(zero[0].as_f64().unwrap(), sx * w / 2.0, 1e-9), "{corner} {side}: {zero:?}");
            assert!(near(zero[1].as_f64().unwrap(), sy * h / 2.0, 1e-9), "{corner} {side}: {zero:?}");
            assert!(near(zero[2].as_f64().unwrap(), dz, 1e-9), "{corner} {side}: {zero:?}");
            let posted = post(&mut s, &out);
            let got = moves(&posted);
            // Work = stock − zero, so moving the zero by `d` moves **every** number the program
            // commands by `−d`: the cuts, the plunges and the clearance planes alike. Comparing the
            // whole program move by move is the honest form of that — a single first-cut check
            // passes a program whose second half was never shifted.
            // From the blank's bottom-left (X −w/2) to a corner at sx·w/2 the zero moves by
            // w/2·(sx + 1); the same in Y; and from Z0 to a face at dz it moves by dz.
            let shift = [w / 2.0 * (sx + 1.0), h / 2.0 * (sy + 1.0), dz];
            assert_eq!(got.len(), base.len(), "{out}: the program is the same length as the default's");
            for (i, (was, now)) in base.iter().zip(&got).enumerate() {
                for k in 0..3 {
                    let (Some(was), Some(now)) = (was[k], now[k]) else { continue };
                    assert!(
                        near(now, was - shift[k], 2e-3),
                        "{out}: move {i} axis {k} is {now} where the default had {was} − {}.\n{posted}",
                        shift[k]
                    );
                }
            }
            // The header line says where zero is whenever the pick moved it. The blank's front-left corner
            // on its top face *is* the default, so that pick prints nothing extra and posts the bytes
            // every program had — which is the guarantee the default has to keep.
            let is_default = corner == "front_left" && side == "top";
            let said = posted.contains(&format!("at the blank's {} corner", corner.replace('_', "-")));
            assert_eq!(said, !is_default, "{out}: the header line is printed exactly when the zero moved:\n{posted}");
        }
    }
    let why = error(&mut s, "cam.job.origin", json!({"kind": "stock_corner", "corner": "middle"}));
    assert!(why.contains("front_left, front_right, back_left or back_right"), "{why}");
    let why = error(&mut s, "cam.job.origin", json!({"kind": "stock_corner", "side": "left"}));
    assert!(why.contains("top or bottom"), "{why}");
}

#[test]
fn a_face_origin_puts_zero_at_that_face_centre_and_z_on_the_face() {
    let mut s = plate();
    let job = job_on_top(&mut s);
    let top = job["face"].as_u64().expect("the face");
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    let view = run(&mut s, "cam.job.origin", json!({"kind": "face", "face": top}));
    let origin = &view["job"]["origin"];
    assert_eq!(origin["kind"], "face", "{origin}");
    let zero = origin["zero"].as_array().expect("zero");
    // The centre of the face's *area*: the hole takes material out of a corner of the top face, so
    // its centre is a few hundredths off the box's centre. Asserted as a small offset, because a
    // face origin is the centre of the face and not of the body's bounding box.
    let cx = zero[0].as_f64().unwrap();
    let cy = zero[1].as_f64().unwrap();
    assert!(cx.abs() < 0.2 && cy.abs() < 0.2, "the face's centre is near the part's: {zero:?}");
    assert!(near(zero[2].as_f64().unwrap(), -0.5, 1e-6), "Z0 is on the face, half a millimetre under the blank's top: {zero:?}");
    let posted = post(&mut s, "face-origin");
    let cut = first_cut(&posted);
    // The drill stays over the hole: on a zero at the face's centre, the hole at model (45, 12) on
    // a 60 x 40 part is (15, −8) from the part's centre, less the small offset of the face's area
    // centre from the box's centre.
    assert!(near(cut[0], 15.0 - cx, 2e-3) && near(cut[1], -8.0 - cy, 2e-3), "{cut:?} vs zero {zero:?}");
    assert!(posted.contains("origin face"), "{posted}");
    // `depth` is measured from the **blank's top**, which is 0.5 mm above the face the zero sits
    // on, so the floor reads −9.5 in work coordinates rather than −10: the post subtracts the zero
    // and the file says where the floor is relative to it.
    assert!(near(lowest(&posted), -9.5, 1e-9), "the floor is {} in the program", lowest(&posted));
    let why = error(&mut s, "cam.job.origin", json!({"kind": "face", "face": 999}));
    assert!(why.contains("so there is no face 999"), "{why}");
}

#[test]
fn a_hole_origin_is_its_axis_and_the_program_zero_sits_on_it() {
    let mut s = plate();
    let job = job_on_top(&mut s);
    let (top, loop_) = (job["face"].as_u64().expect("face"), hole_loop(&job));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    let view = run(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": loop_}));
    let origin = &view["job"]["origin"];
    assert_eq!(origin["kind"], "hole", "{origin}");
    // The hole is at (45, 12) in the model on a part whose centre is (30, 20): its axis is stock
    // (15, -8), and that is the zero.
    let zero = origin["zero"].as_array().expect("zero");
    assert!(near(zero[0].as_f64().unwrap(), 15.0, 1e-6), "{zero:?}");
    assert!(near(zero[1].as_f64().unwrap(), -8.0, 1e-6), "{zero:?}");
    assert!(near(zero[2].as_f64().unwrap(), -0.5, 1e-6), "{zero:?}");
    let label = origin["label"].as_str().expect("label").to_string();
    assert!(label.contains("at hole Ø3.4"), "{label}");
    assert!(label.contains(&format!("on face {top}")), "{label}");
    let posted = post(&mut s, "hole-origin");
    let cut = first_cut(&posted);
    assert!(near(cut[0], 0.0, 1e-9) && near(cut[1], 0.0, 1e-9), "the hole is zero: {cut:?}");
    assert!(posted.contains(&format!("( zero {label}, X0 Y0 Z0 )")), "{posted}");
    assert!(posted.contains("origin hole"), "{posted}");
    let why = error(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": 99}));
    assert!(why.contains("so there is no hole 99"), "{why}");
    let why = error(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": 1}));
    assert!(why.contains("outline, not a hole"), "{why}");
}

#[test]
fn a_hole_of_the_machines_own_bed_can_be_the_origin() {
    let mut s = plate();
    let bed = run(&mut s, "machine.get", json!({ "profile": "carvera_c1" }));
    let hole = bed["machine"]["bed"]["holes"]
        .as_array()
        .expect("the plate's holes")
        .iter()
        .find(|h| h["id"] == "P3")
        .cloned()
        .expect("a P3 hole on the Carvera plate");
    let (hx, hy) = (hole["x"].as_f64().expect("x"), hole["y"].as_f64().expect("y"));
    // A job whose whole program is a pocket, so the zero is the only thing choosing its numbers.
    let job = |s: &mut Session, blank: Option<[f64; 2]>| {
        let top = top_face(s);
        let mut p = json!({
            "face": {"body": "Plate", "index": top},
            "tools": [{"number": 2, "kind": "flat", "diameter": 3.175, "shank": 3.175, "rpm": 9000}]
        });
        if let Some(b) = blank {
            p["blank_xy"] = json!(b);
        }
        run(s, "cam.job.create", p);
        run(s, "cam.job.origin", json!({"kind": "hole", "bed_hole": "P3"}))
    };
    let view = job(&mut s, None);
    let origin = &view["job"]["origin"];
    assert_eq!(origin["kind"], "hole", "{origin}");
    let blank = view["job"]["stock"]["blank_xy"].as_array().expect("blank");
    let size = view["job"]["stock"]["size"].as_array().expect("stock");
    let zero = origin["zero"].as_array().expect("zero");
    assert!(near(zero[0].as_f64().unwrap(), hx - blank[0].as_f64().unwrap(), 1e-9), "{zero:?}");
    assert!(near(zero[1].as_f64().unwrap(), hy - blank[1].as_f64().unwrap(), 1e-9), "{zero:?}");
    assert!(near(zero[2].as_f64().unwrap(), -size[2].as_f64().unwrap(), 1e-9), "Z0 is the plate's surface: {zero:?}");
    let label = origin["label"].as_str().expect("label").to_string();
    assert!(label.contains("bed hole P3"), "{label}");
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let first = first_xy(&post(&mut s, "bed-a"));
    // The zero is a point of the machine, so moving the blank moves the program: a dowel is a dowel.
    job(&mut s, Some([120.0, 80.0]));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let second = first_xy(&post(&mut s, "bed-b"));
    assert!((second[0] - first[0]).abs() > 1.0, "the blank moved, and the program with it: {first:?} -> {second:?}");
    let why = error(&mut s, "cam.job.origin", json!({"kind": "hole", "bed_hole": "ZZ9"}));
    assert!(why.contains("is not a hole of the"), "{why}");
    assert!(why.contains("P3"), "the refusal lists the plate's holes: {why}");
}

#[test]
fn an_edge_origin_is_the_midpoint_of_that_edge() {
    let mut s = plate();
    job_on_top(&mut s);
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let edges = body.edges(body.size() * 2e-3).expect("edges");
    let index = 0;
    let mid = edges[index].mid;
    let view = run(&mut s, "cam.job.origin", json!({"kind": "edge", "edge": index}));
    let origin = &view["job"]["origin"];
    assert_eq!(origin["kind"], "edge", "{origin}");
    let zero = origin["zero"].as_array().expect("zero");
    assert!(near(zero[0].as_f64().unwrap(), mid.x - 30.0, 1e-6), "{zero:?} vs {mid:?}");
    assert!(near(zero[1].as_f64().unwrap(), mid.y - 20.0, 1e-6), "{zero:?} vs {mid:?}");
    assert!(near(zero[2].as_f64().unwrap(), mid.z - 10.5, 1e-6), "{zero:?} vs {mid:?}");
    let label = origin["label"].as_str().expect("label");
    assert!(label.contains("at the midpoint of edge 0"), "{label}");
    let why = error(&mut s, "cam.job.origin", json!({"kind": "edge", "edge": 9999}));
    assert!(why.contains("so there is no edge 9999"), "{why}");
}

#[test]
fn a_feature_origin_names_the_feature_that_cut_the_point() {
    let mut s = plate();
    let job = job_on_top(&mut s);
    let top = job["face"].as_u64().expect("face");
    let feature = s.doc.features.iter().rev().map(|f| (f.id, f.name.clone())).next().expect("a feature");
    let view = run(&mut s, "cam.job.origin", json!({"kind": "feature", "feature": feature.0, "face": top}));
    let origin = &view["job"]["origin"];
    assert_eq!(origin["kind"], "feature", "{origin}");
    let label = origin["label"].as_str().expect("label").to_string();
    assert!(label.contains(&format!("`{}`", feature.1)), "the sheet can say which feature cut it: {label}");
    // The point is the face's centre, so it zeroes where a face origin on the same face would.
    run(&mut s, "cam.job.origin", json!({"kind": "face", "face": top}));
    let plain = run(&mut s, "cam.job", json!({})).get("job").cloned().expect("a job");
    assert_eq!(origin["zero"], plain["origin"]["zero"], "a feature's face zeroes where the face does");
}

// ---------------------------------------------------------------- the two-setup story

#[test]
fn a_flipped_setup_zeroed_on_the_same_hole_reproduces_the_first_ones_zero() {
    let mut s = plate();
    let job = job_on_top(&mut s);
    let (top, loop_) = (job["face"].as_u64().expect("face"), hole_loop(&job));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    // --- side A: zeroed on the hole, and the drill cuts at X0 Y0.
    let a = run(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": loop_}));
    let a_at = a["job"]["origin"]["at"].as_array().expect("at").iter().filter_map(Value::as_f64).collect::<Vec<_>>();
    let a_zero = a["job"]["origin"]["zero"].as_array().expect("zero").iter().filter_map(Value::as_f64).collect::<Vec<_>>();
    let a_program = post(&mut s, "flip-a");
    let a_cut = first_cut(&a_program);
    assert!(near(a_cut[0], 0.0, 1e-9) && near(a_cut[1], 0.0, 1e-9), "side A drills at its zero: {a_cut:?}");
    // What the corner zero would have said, for contrast: the hole is not at the corner.
    run(&mut s, "cam.job.origin", json!({"kind": "default"}));
    let a_corner_cut = first_cut(&post(&mut s, "flip-a-corner"));
    assert!((a_corner_cut[0] - a_cut[0]).abs() > 1.0, "the hole is off the blank's corner: {a_corner_cut:?}");
    run(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": loop_}));

    // --- the part is turned over: the operator flips it, the design does the same thing.
    run(&mut s, "solid.move", json!({"bodies": ["Plate"], "axis": [1.0, 0.0, 0.0], "angle": 180.0}));
    let side_b = top_face(&s);
    assert_ne!(side_b, top, "the face that is up now is the other side of the part: {side_b} vs {top}");
    // --- side B: the same hole, picked again on the face that is up now.
    let view = run(&mut s, "cam.job.create", json!({
        "face": {"body": "Plate", "index": side_b},
        "tools": [{"number": 1, "kind": "drill", "diameter": 3.4, "shank": 3.175, "rpm": 9000, "plunge": 120}]
    }));
    let b_loop = hole_loop(view.get("job").unwrap_or(&view));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    let b = run(&mut s, "cam.job.origin", json!({"kind": "hole", "face": side_b, "hole": b_loop}));
    let b_at = b["job"]["origin"]["at"].as_array().expect("at").iter().filter_map(Value::as_f64).collect::<Vec<_>>();
    let b_zero = b["job"]["origin"]["zero"].as_array().expect("zero").iter().filter_map(Value::as_f64).collect::<Vec<_>>();
    let b_program = post(&mut s, "flip-b");
    let b_cut = first_cut(&b_program);
    // The two programs agree on where the hole is in machine coordinates: both put it on zero.
    assert!(near(b_cut[0], a_cut[0], 1e-6), "side B puts the hole where side A did: {} vs {}", b_cut[0], a_cut[0]);
    assert!(near(b_cut[1], a_cut[1], 1e-6), "side B puts the hole where side A did: {} vs {}", b_cut[1], a_cut[1]);
    // The flip really moved the feature: the same hole sits at a different place in the model and at
    // a different zero in the stock frame, so this is not one program twice.
    assert!((a_at[1] - b_at[1]).abs() > 1.0, "the part moved: {a_at:?} vs {b_at:?}");
    assert!((a_at[2] - b_at[2]).abs() > 1.0, "the part moved: {a_at:?} vs {b_at:?}");
    assert!((a_zero[1] - b_zero[1]).abs() > 1.0, "the zero moved with it: {a_zero:?} vs {b_zero:?}");
    assert!(a_program.contains("at hole Ø3.4"), "{a_program}");
    assert!(b_program.contains("at hole Ø3.4"), "{b_program}");
}

// ---------------------------------------------------------------- the sheet

#[test]
fn the_setup_sheet_prints_the_origin_and_draws_it() {
    let mut s = plate();
    let job = job_on_top(&mut s);
    let (top, loop_) = (job["face"].as_u64().expect("face"), hole_loop(&job));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    run(&mut s, "cam.job.origin", json!({"kind": "hole", "face": top, "hole": loop_}));
    let text = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));
    let page = text["text"].as_array().expect("text lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(page.contains("at hole Ø3.4"), "the page says where zero is: {page}");
    let path = scratch("sheet").join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({"path": path.to_string_lossy()}));
    let html = std::fs::read_to_string(path).expect("the page was written");
    assert!(html.contains("<svg"), "the page draws the part and the zero: {html}");
    assert!(html.contains("at hole Ø3.4"), "{html}");
}

// ---------------------------------------------- a two-sided job: a zero that belongs to a side

/// A 100 × 60 × 10 block with two Ø6 through holes at (30, 12) and (30, 48) — a pattern **symmetric
/// about the blank's own Y mid-line**, so turning the blank over front-to-back maps the pattern onto
/// itself and "were the two sides registered on one corner?" is a question the numbers answer.
fn holed_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10, "body_name": "Plate"}));
    for (i, y) in [12.0, 48.0].iter().enumerate() {
        let name = format!("Hole{}", i + 1);
        run(&mut s, "solid.cylinder", json!({"base": [30, y, -1], "radius": 3.0, "height": 12.0, "body_name": name}));
        run(&mut s, "solid.combine", json!({"target": "Plate", "tools": [name], "operation": "cut"}));
    }
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// The down-facing face of the block: the side the turned-over blank shows the cutter.
fn bottom_face(s: &Session) -> u64 {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z <= -0.999) && f.area > 1.0)
        .max_by(|a, b| a.area.partial_cmp(&b.area).expect("areas compare"))
        .map(|f| f.index as u64)
        .expect("a down-facing face")
}

/// A two-setup job on the block: side A as clamped, side B turned over.
fn two_sided_job(s: &mut Session) -> Value {
    let top = top_face(s);
    run(
        s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "placements": [{}, {"flip": true}],
            "tools": [{"number": 1, "kind": "drill", "diameter": 6.0, "shank": 6.0, "rpm": 8000, "plunge": 100}]
        }),
    );
    run(s, "cam.job", json!({})).get("job").cloned().expect("a job")
}

/// Post one side of the job and hand back the program.
fn post_side(s: &mut Session, side: &str, name: &str) -> String {
    let path = scratch(name).join(format!("{name}-{side}.nc"));
    run(s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "setup": side, "force": true}));
    std::fs::read_to_string(path).expect("the program was written")
}

/// **The three artefacts agree, for every corner of both sides.**
///
/// The defect this test exists for: a side-B sheet and its anchor offsets named the blank's
/// back-left corner while the program beside them had been written from the front-left one — one
/// blank-length apart, and following the page cut the part 174.6 mm off. Here the same corner is
/// asked of the job, printed on the page, written into the program's header, and then **read back
/// out of the program's own coordinates**, and all four have to say the same thing. Drift in any one
/// of them — the page, the header, the anchor offset row, the emitted numbers — fails this test with
/// the corner it disagrees about.
#[test]
fn every_corner_either_side_posts_through_the_corner_its_sheet_names() {
    use solidcraft_doc::cam::CamCorner;
    let mut s = holed_plate();
    let job = two_sided_job(&mut s);
    let size: Vec<f64> = job["stock"]["size"].as_array().expect("stock").iter().filter_map(Value::as_f64).collect();
    let (w, h) = (size[0], size[1]);
    let centre = {
        let c = job["stock"]["blank_xy"].as_array().expect("blank_xy");
        [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")]
    };
    // Both setups drill their own side's holes, so each program has cuts to read the frame from.
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    let bottom = bottom_face(&s);
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1, "setup": 1, "face": {"body": "Plate", "index": bottom}}));

    for side in ["a", "b"] {
        for corner in CamCorner::ALL {
            let tag = format!("{side}-{}", corner.token());
            let view = run(&mut s, "cam.job.origin", json!({"setup": side, "corner": corner.token()}));
            let job = &view["job"];
            let index = if side == "b" { 1 } else { 0 };
            let setups = job["setups"].as_array().expect("setups");
            assert_eq!(setups[index]["zero_corner"], corner.token(), "{tag}: the job stored the corner it was given");
            // 1. The job's own answer: the plate point this side's X0 Y0 sits on.
            let signs = corner.signs();
            let want = [centre[0] + signs[0] * w / 2.0, centre[1] + signs[1] * h / 2.0];
            let zero = setups[index]["zero"].as_array().expect("zero");
            assert!(
                near(zero[0].as_f64().expect("x"), want[0], 1e-6) && near(zero[1].as_f64().expect("y"), want[1], 1e-6),
                "{tag}: the program's zero is the {corner:?} corner at {want:?}, not {zero:?}"
            );

            // 2. The page: which corner it says, and the sign convention it promises.
            let sheet = run(&mut s, "cam.setup.sheet", json!({}));
            let page = if side == "b" { sheet["sheet"]["second"]["zero"].clone() } else { sheet["sheet"]["origin"].clone() };
            let page = page.as_str().expect("the page's zero sentence").to_string();
            assert!(page.contains(corner.words()), "{tag}: the page names the corner the file uses: {page}");
            // The span it states is the span the numbers must obey: a zero on the right makes every
            // X negative, a zero at the back makes every Y negative, and the other way round.
            let span_x = -signs[0] * w;
            assert!(
                page.contains(&format!("{span_x:+.2}")),
                "{tag}: the page states the per-axis span the program implies ({span_x:+.2}): {page}"
            );

            // 3. The program: its header, and the numbers themselves. The one program that writes
            // no `zero` line is a one-program job on the historic implicit zero, whose `origin
            // top_center` line already says it — and a two-sided job states both sides, because the
            // same words there describe two programs written from different corners.
            let program = post_side(&mut s, side, &tag);
            assert!(
                program.contains(&format!("zero at the blank's {} corner", corner.words())),
                "{tag}: the file's own header names the corner it was posted through:\n{}",
                program.lines().take(20).collect::<Vec<_>>().join("\n")
            );
            // 4. The anchor offsets: the numbers the page prints and the numbers the file's header
            // carries are the same numbers, from the same zero. An operator typing one set off the
            // page into the controller while the other sits in the file is the same class of lie.
            let anchors = if side == "b" { sheet["sheet"]["second"]["anchors"].clone() } else { sheet["sheet"]["anchors"].clone() };
            for row in anchors.as_array().expect("anchor rows") {
                let offset = row["offset"].as_array().expect("offset");
                let (x, y) = (offset[0].as_f64().expect("x"), offset[1].as_f64().expect("y"));
                let line = format!("X Offset {}  Y Offset {}", cam_post::emit::signed(x), cam_post::emit::signed(y));
                assert!(
                    program.contains(&line),
                    "{tag}: the file's header carries the offsets the page prints ({line}):\n{}",
                    program.lines().filter(|l| l.contains("anchor")).collect::<Vec<_>>().join("\n")
                );
            }

            let band = moves(&program)
                .into_iter()
                .filter_map(|m| match m {
                    [Some(x), Some(y), _] => Some([x, y]),
                    _ => None,
                })
                .collect::<Vec<_>>();
            assert!(!band.is_empty(), "{tag}: a program with moves in it");
            for p in &band {
                // Every coordinate lies inside the blank measured from this corner: positive towards
                // the far edge on an axis that runs positive, negative on one that does not.
                let (lo_x, hi_x) = if signs[0] < 0.0 { (-0.5, w + 0.5) } else { (-w - 0.5, 0.5) };
                let (lo_y, hi_y) = if signs[1] < 0.0 { (-0.5, h + 0.5) } else { (-h - 0.5, 0.5) };
                assert!(
                    p[0] >= lo_x && p[0] <= hi_x && p[1] >= lo_y && p[1] <= hi_y,
                    "{tag}: ({}, {}) is outside the blank as this corner measures it: x {lo_x}…{hi_x}, y {lo_y}…{hi_y}",
                    p[0],
                    p[1]
                );
            }
        }
    }
}

/// **Reproducing the operator's 174.625 mm**, from the job at hand.
///
/// Moving one side's zero from the corner it was on to the corner the other side used is exactly a
/// blank-length shift of every Y word — the number the operator typed onto his sheet by hand
/// ("subtract 174.625 from Y"). The software has to be able to make that move *once*, deliberately,
/// and post a program that already contains it; what it must never do is claim one corner and post
/// the other.
#[test]
fn re_zeroing_a_side_moves_every_y_by_the_blank_length_exactly_once() {
    let mut s = holed_plate();
    let job = two_sided_job(&mut s);
    let h = job["stock"]["size"][1].as_f64().expect("height");
    let bottom = bottom_face(&s);
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1, "setup": 1, "face": {"body": "Plate", "index": bottom}}));

    run(&mut s, "cam.job.origin", json!({"setup": "b", "corner": "back_left"}));
    let back = post_side(&mut s, "b", "zero-back");
    run(&mut s, "cam.job.origin", json!({"setup": "b", "corner": "front_left"}));
    let front = post_side(&mut s, "b", "zero-front");

    let (a, b) = (moves(&back), moves(&front));
    assert_eq!(a.len(), b.len(), "the same program, zeroed twice");
    let mut saw_y = false;
    for (i, (was, now)) in a.iter().zip(&b).enumerate() {
        match (was, now) {
            ([Some(xa), Some(ya), za], [Some(xb), Some(yb), zb]) => {
                assert!(near(*xa, *xb, 1e-9), "move {i}: the move is a change of corner, not of X: {xa} vs {xb}");
                assert!(near(zb.unwrap_or_default(), za.unwrap_or_default(), 1e-9), "move {i}: Z does not move with X/Y");
                assert!(near(*yb, *ya + h, 2e-3), "move {i}: every Y shifts by exactly the blank length {h} (from the back row to the front): {ya} → {yb}");
                saw_y = true;
            }
            _ => {}
        }
    }
    assert!(saw_y, "the programs have coordinates in them");
    // And the corner each file names is the corner each was written through: one sentence, twice.
    assert!(back.contains("zero at the blank's back-left corner"), "{back}");
    assert!(front.contains("zero at the blank's front-left corner"), "{front}");
}

/// **Both sides address the same physical holes.** A pattern symmetric about the blank's mid-line is
/// the witness: side A drills it on the face it clamps, side B drills it on the face the flip leaves
/// up, and the two programs' coordinates, measured from their **own** zeros and mapped back onto the
/// plate, have to name the same points. A side that was posted through a corner other than the one
/// its sheet (and its anchors) name lands every one of those points a blank-length away — the
/// hand-shift defect, made arithmetic.
#[test]
fn both_sides_address_the_same_physical_holes_from_their_own_zero() {
    let mut s = holed_plate();
    let job = two_sided_job(&mut s);
    let centre = {
        let c = job["stock"]["blank_xy"].as_array().expect("blank_xy");
        [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")]
    };
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1}));
    let bottom = bottom_face(&s);
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1, "setup": 1, "face": {"body": "Plate", "index": bottom}}));
    // Neither side is given a corner: both inherit the job's own, carried through the flip — the
    // same physical corner of the block, which is the registration the operator made.
    let zero = |s: &mut Session, side: &str| -> [f64; 2] {
        let job = run(s, "cam.job", json!({})).get("job").cloned().expect("a job");
        let i = if side == "b" { 1 } else { 0 };
        let z = &job["setups"].as_array().expect("setups")[i]["zero"];
        [z[0].as_f64().expect("x"), z[1].as_f64().expect("y")]
    };
    let physical = |program: &str, zero: [f64; 2]| -> Vec<[f64; 2]> {
        // Every position the program cuts at, mapped back onto the plate through this side's own
        // zero: whatever the file's numbers are, this is the point in space the cutter goes to.
        let mut out: Vec<[f64; 2]> = moves(program)
            .into_iter()
            .filter_map(|m| match m {
                [Some(x), Some(y), Some(z)] if z < -1.0 => Some([
                    ((x + zero[0]) * 1000.0).round() / 1000.0,
                    ((y + zero[1]) * 1000.0).round() / 1000.0,
                ]),
                _ => None,
            })
            .collect();
        out.sort_by(|a, b| a[0].partial_cmp(&b[0]).expect("x compares").then(a[1].partial_cmp(&b[1]).expect("y compares")));
        out.dedup();
        out
    };
    let za = zero(&mut s, "a");
    let zb = zero(&mut s, "b");
    assert!(!near(za[1], zb[1], 1.0), "the two sides zero on different corners of the block: {za:?} vs {zb:?}");
    let a = physical(&post_side(&mut s, "a", "phys-a"), za);
    let b = physical(&post_side(&mut s, "b", "phys-b"), zb);
    assert!(a.len() >= 2 && b.len() >= 2, "both holes from both sides: {a:?} / {b:?}");
    // Every point one side cuts, the other side cuts too — the same two holes, addressed from two
    // different corners of the same block.
    let shares = |lhs: &[[f64; 2]], rhs: &[[f64; 2]]| lhs.iter().all(|p| rhs.iter().any(|q| near(p[0], q[0], 0.02) && near(p[1], q[1], 0.02)));
    assert!(
        shares(&a, &b) && shares(&b, &a),
        "side A and side B address the same physical holes: {a:?} vs {b:?}\n\
         plate centre {centre:?}, zeros {za:?} / {zb:?}"
    );
}

/// **The same choice by the other door.** A job carries its per-side zero in
/// `placements[].zero_corner`, and the call that creates the setups writes it there directly — the
/// `cam.job.origin {setup: …}` shorthand is a convenience over the same field, not a second store.
/// Whichever door the operator came in by, the page and the program read it.
#[test]
fn a_placement_can_name_its_own_zero_corner_when_the_job_is_made() {
    let mut s = holed_plate();
    let top = top_face(&s);
    let bottom = bottom_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "placements": [{}, {"flip": true, "zero_corner": "front_right"}],
            "tools": [{"number": 1, "kind": "drill", "diameter": 6.0, "shank": 6.0, "rpm": 8000, "plunge": 100}]
        }),
    );
    let view = run(&mut s, "cam.job", json!({})).get("job").cloned().expect("a job");
    assert_eq!(view["setups"][1]["zero_corner"], "front_right", "the side's own corner is what the view reports: {view}");
    assert_eq!(view["setups"][0]["zero_corner"], "front_left", "and the side that names none reports the corner it inherits: {view}");
    assert!(
        !view["setups"][0]["zero_note"].as_str().unwrap_or_default().contains("chosen"),
        "the inheriting side does not claim a choice: {view}"
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1, "face": {"body": "Plate", "index": top}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1, "setup": 1, "face": {"body": "Plate", "index": bottom}}));

    let page = run(&mut s, "cam.setup.sheet", json!({"setup": "b", "format": "text"}));
    let page = page["text"].as_array().expect("text lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    let page = page.split_whitespace().collect::<Vec<_>>().join(" ");
    assert!(page.contains("the blank's new front-right corner"), "the side-B page names the corner this side was given: {page}");
    assert!(page.contains("this side's own zero, chosen for it"), "and says the choice was the operator's: {page}");
    let program = post_side(&mut s, "b", "placement-zero");
    assert!(program.contains("zero at the blank's front-right corner"), "and the program was written through it:\n{program}");
}

/// **The page generates the paragraph the operator typed onto it by hand.** His note, dated on the
/// shipped sheet, says: the corner as it now sits; that it is the same physical corner side A was
/// zeroed on; that Z0 is the new top face; that every Y in the program is negative; and the
/// correction to apply ("subtract 174.625 from Y"). Every one of those clauses is a fact the job
/// already holds, so the page must state all of them, from the same zero the program is posted
/// through — and the presence of a hand-written preamble beside a generated page is itself the
/// failure this asserts against.
#[test]
fn the_page_generates_the_note_the_operator_typed_by_hand() {
    let mut s = holed_plate();
    let job = two_sided_job(&mut s);
    let h = job["stock"]["size"][1].as_f64().expect("height");
    let bottom = bottom_face(&s);
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 10.0, "tool": 1, "setup": 1, "face": {"body": "Plate", "index": bottom}}));

    let page = run(&mut s, "cam.setup.sheet", json!({"setup": "b", "format": "text"}));
    let page = page["text"].as_array().expect("text lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    let flat = page.split_whitespace().collect::<Vec<_>>().join(" ");

    // Which corner, as it now sits.
    assert!(flat.contains("X0 Y0 = the blank's back-left corner as it lies for this setup"), "the page names the corner this program was written through: {flat}");
    // The same physical corner side A was zeroed on — the mapping that made the hand correction necessary.
    assert!(flat.contains("the corner that was at the front-left before the flip, now the back-left one"), "the page says which corner of side A this is: {flat}");
    // Every Y negative, and the span of numbers the program actually carries — his "subtract 174.625".
    let span = format!("Y increases toward the FRONT and every Y word is -{h:.3} … 0.00 mm");
    assert!(flat.contains(&span), "the page states the Y convention and the span the program carries ({span}): {flat}");
    // Z on the new top face.
    assert!(flat.contains("Z0 = the blank's top face"), "the page says which face Z0 is on: {flat}");
    // And where that corner is on the plate, so the operator can find it without arithmetic.
    let view = run(&mut s, "cam.job", json!({}));
    let zero = view.get("job").map(|j| j["setups"][1]["zero"].clone()).expect("side B's zero");
    let (x, y) = (zero[0].as_f64().expect("x"), zero[1].as_f64().expect("y"));
    assert!(
        flat.contains(&format!("({x:.2}, {y:.2}) mm from the plate's front-left corner")),
        "the page locates the corner on the plate at ({x:.2}, {y:.2}): {flat}"
    );
}

/// A per-side zero is a corner of the blank and nothing else, and the refusals say so.
#[test]
fn a_per_side_zero_refuses_anything_but_a_corner_of_the_blank() {
    let mut s = holed_plate();
    let job = two_sided_job(&mut s);
    let top = job["face"].as_u64().expect("face");
    let said = error(&mut s, "cam.job.origin", json!({"setup": "b", "corner": "middle"}));
    assert!(said.contains("front_left, front_right, back_left or back_right"), "{said}");
    let said = error(&mut s, "cam.job.origin", json!({"setup": "b"}));
    assert!(said.contains("needs a `corner` of the blank"), "{said}");
    let said = error(&mut s, "cam.job.origin", json!({"setup": "b", "kind": "face", "face": top}));
    assert!(said.contains("cannot be one side's own zero"), "{said}");
    let said = error(&mut s, "cam.job.origin", json!({"setup": "c", "corner": "back_left"}));
    assert!(said.contains("setup C (2) does not exist"), "{said}");
    // The old spelling is an alias, not a second corner: it is stored in the page's own words.
    let view = run(&mut s, "cam.job.origin", json!({"setup": "b", "corner": "top_left"}));
    assert_eq!(view["job"]["setups"][1]["zero_corner"], "back_left", "{view}");
}

fn assert_eq_str(v: &Value, want: &str) {
    assert_eq!(v.as_str(), Some(want), "{v}");
}