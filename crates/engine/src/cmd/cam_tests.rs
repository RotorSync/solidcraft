//! Tests for the Manufacture commands: a job built from the design's own geometry, planned by
//! the CAM engine, and posted by the post.

use serde_json::{Value, json};
use solidcraft_geom::prelude::*;
use solidcore_record::Vec2;
use std::collections::BTreeSet;

use crate::Session;
use crate::cmd::cam::chain_loops;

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
    let dir = std::env::temp_dir().join(format!("solidcraft-cam-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

/// **A posted program with its identity block cut out.**
///
/// A program's header opens with six comments naming the version, the build, the job and its
/// revision, the export moment and the file's role (`post::Provenance`). Two posts of one
/// unchanged job necessarily differ in the export stamp — that is the determinism contract, one
/// line and only that line — and a command between them (a rack edit, a keep-out declared and
/// taken away) can move the document's revision as well. A test that holds two posts to each other
/// byte for byte is therefore comparing two files that each have to say *when* they were written;
/// this drops exactly those lines and leaves the program itself: the banner, the operations, every
/// move, rate and tool change. `cam.gcode.export`'s own pins do the same before hashing.
pub(crate) fn program_body(text: &str) -> Vec<String> {
    const IDENTITY: [&str; 6] = ["( version ", "( build ", "( job ", "( revision ", "( exported ", "( file role "];
    text.lines().filter(|line| !IDENTITY.iter().any(|field| line.starts_with(field))).map(str::to_string).collect()
}

/// How many of an operation's **cutting** moves pass through a region in XY, judged on the line
/// each move travels rather than on the point it ends at: a pass that enters a corner and leaves
/// it again between two recorded points still enters it, and that is the pass a clamp stands under.
fn cuts_through(moves: &[Value], op: &str, hit: &dyn Fn(f64, f64) -> bool) -> usize {
    let mut count = 0;
    for m in moves {
        if m["op"] != op || m["kind"] == "rapid" {
            continue;
        }
        let e = m["end"].as_array().expect("end");
        let (x1, y1) = (e[0].as_f64().unwrap(), e[1].as_f64().unwrap());
        let Some(start) = m["start"].as_array() else {
            // The first move of the job records no start: its end is all there is to judge.
            count += usize::from(hit(x1, y1));
            continue;
        };
        let (x0, y0) = (start[0].as_f64().unwrap(), start[1].as_f64().unwrap());
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let steps = ((((x1 - x0).powi(2) + (y1 - y0).powi(2)).sqrt() / 0.25).ceil().max(1.0)) as usize;
        #[allow(clippy::cast_precision_loss)]
        let enters = (0..=steps).any(|i| {
            let t = i as f64 / steps as f64;
            hit(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
        });
        count += usize::from(enters);
    }
    count
}

/// A 100 x 60 x 10 box, selected whole: the job then comes from its top face.
fn boxed() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    s
}

fn job(s: &mut Session) -> Value {
    run(s, "cam.job", json!({}))
}

/// Mount the 3.175 mm cutter the default job runs on. A post refuses a program whose `T` words name
/// a pocket the software rack does not hold, so a test that posts one mounts it first — the same
/// two calls an operator makes.
fn mount_default_cutter(s: &mut Session) {
    run(s, "cam.tools.set", json!({"tools": [{"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000}]}));
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn a_selected_box_gives_a_job_over_its_top_face_and_the_stock_around_it() {
    let mut s = boxed();
    let view = run(&mut s, "cam.job.create", json!({}))["job"].clone();
    assert_eq!(view["body"], "Body1");
    // The milling tool is 3.175 mm, so the stock is the part plus its radius and a
    // millimetre of clearance on each side, and 0.5 mm above it for the facing pass.
    let size = view["stock"]["size"].as_array().expect("stock size");
    assert!(near(size[0].as_f64().unwrap(), 105.175, 1e-6), "{size:?}");
    assert!(near(size[1].as_f64().unwrap(), 65.175, 1e-6), "{size:?}");
    assert!(near(size[2].as_f64().unwrap(), 10.5, 1e-6), "{size:?}");
    // The part's top is half a millimetre below the top of the stock.
    assert!(near(view["face_z"].as_f64().unwrap(), -0.5, 1e-9), "{view}");
    assert!(near(view["depth_available"].as_f64().unwrap(), 0.5, 1e-9));
    // The stock carries half a millimetre above the part, so a pocket on the top face has that
    // much material under the tool to aim at and needs no depth of its own.
    assert_eq!(view["needs_depth"], false, "{view}");
    // The area is the face itself: 100 x 60, in the stock frame it is centred on.
    let region = &view["region"];
    assert!(near(region["area"].as_f64().unwrap(), 6000.0, 1e-6), "{region}");
    assert_eq!(region["loops"], 1);
    assert!(near(region["outline_length"].as_f64().unwrap(), 320.0, 1e-6));
    let b = region["bounds"].as_array().expect("bounds");
    assert!(near(b[0].as_f64().unwrap(), -50.0, 1e-6), "{b:?}");
    assert!(near(b[1].as_f64().unwrap(), -30.0, 1e-6), "{b:?}");
    assert!(near(b[2].as_f64().unwrap(), 50.0, 1e-6), "{b:?}");
    assert!(near(b[3].as_f64().unwrap(), 30.0, 1e-6), "{b:?}");
    assert_eq!(view["operations"].as_array().map(Vec::len), Some(0), "a job starts with no toolpath");
}

#[test]
fn a_round_part_is_sized_by_its_mesh_not_by_the_control_points_of_its_arcs() {
    // **The shape that found the bug: a Ø129 disc whose rims become rational conic arcs.**
    //
    // `outline_bounds` keeps each edge's control points, and a conic arc's middle control point
    // stands where the arc's end tangents meet — r·sec(sweep/2) out from the centre, 1.41 r for a
    // quarter turn — so the disc's framing hull comes out 142.62 mm on Y and 130.25 on X. A job
    // sized from that hull refused the 135 mm blank that physically contains the part, and worked
    // every pass over an envelope wider than the part. (On the STEP-imported cover lid of the
    // same shape the hull also stood 2.7 mm off the part's own centre, which moved the blank.)
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"diameter": 129.0, "height": 8.8, "body_name": "Disc"}));
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a disc");
    let hull = body.outline_bounds();
    assert!(hull.max.y - hull.min.y > 135.0, "the framing hull holds the control points, not the part: {hull:?}");
    // What the part really is, from its triangles: the number the job has to report.
    let mesh = body.mesh(&solidcraft_kernel::MeshTolerance::chord(0.02)).expect("the disc meshes").bounds();
    let want = [mesh.max.x - mesh.min.x, mesh.max.y - mesh.min.y, mesh.max.z - mesh.min.z];

    s.selection = vec![crate::Sel::Body { name: "Disc".to_string() }];
    // A 135 × 135 × 12 blank contains a Ø129 disc: the job has to take it.
    let view = run(&mut s, "cam.job.create", json!({"stock": [135.0, 135.0, 12.0], "material": "pvc", "machine": "carvera_c1"}))["job"].clone();
    let size = view["stock"]["part_size"].as_array().expect("part size");
    for (i, w) in want.iter().enumerate() {
        let got = size[i].as_f64().unwrap();
        assert!(near(got, *w, 0.1), "the part is {:.2} mm on axis {i}, not {got:.2} mm: {view}", w);
    }
    // And the face stands where the blank's own thickness puts it: the part on the blank's floor,
    // 12 − 8.8 mm of blank above its top.
    assert!(near(view["face_z"].as_f64().unwrap(), -(12.0 - want[2]), 1e-6), "the face sits under the blank's top by its own thickness: {view}");
}

#[test]
fn a_job_without_a_selection_says_how_to_start_one() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let why = error(&mut s, "cam.job.create", json!({}));
    assert!(why.contains("select the face to machine"), "{why}");
    assert!(s.cam.is_none(), "and no job is made up");
}

#[test]
fn a_face_that_does_not_face_up_is_refused_and_says_which() {
    let mut s = boxed();
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let side = body
        .faces(body.size() * 2e-3)
        .expect("faces")
        .into_iter()
        .find(|f| f.plane_normal.is_some_and(|n| n.z.abs() < 0.5))
        .expect("a vertical face");
    let why = error(&mut s, "cam.job.create", json!({"face": {"body": "Body1", "index": side.index}}));
    assert!(why.contains("does not face up"), "{why}");
    assert!(s.cam.is_none(), "a refused job leaves the session as it was");
}

#[test]
fn a_pocket_at_the_top_of_the_stock_needs_a_depth_and_says_so() {
    let mut s = boxed();
    // No material above the part: the face is the top of the stock and has nothing under it.
    run(&mut s, "cam.job.create", json!({"face_allowance": 0}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket"}));
    assert!(why.contains("give `depth`"), "{why}");
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(0));
    // With a depth it plans.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    let ops = view["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 1);
    let op = &ops[0];
    assert_eq!(op["op"], "pocket");
    assert!(op["segments"].as_u64().unwrap() > 8, "{op}");
    assert!(op["cut_mm"].as_f64().unwrap() > 100.0, "a 100 x 60 pocket is long: {op}");
    assert!(near(op["min_z"].as_f64().unwrap(), -3.0, 1e-9), "the floor is the asked depth: {op}");
    assert!(op["seconds"].as_f64().unwrap() > 0.0, "{op}");
    assert!(!op["clock"].as_str().unwrap().is_empty());
    let totals = &view["job"]["totals"];
    assert!(totals["seconds"].as_f64().unwrap() > 0.0);
    assert!(near(totals["min_z"].as_f64().unwrap(), -3.0, 1e-9));
}

#[test]
fn the_job_survives_a_read_back_and_every_operation_is_listed() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tool_diameter": 6.0, "material": "hardwood"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "id": "clear"}));
    let view = job(&mut s)["job"].clone();
    assert!(near(view["stock"]["size"][0].as_f64().unwrap(), 108.0, 1e-6), "6 mm tool, 4 mm margin");
    let ops: Vec<String> = view["operations"].as_array().expect("operations").iter().map(|o| o["id"].as_str().unwrap().to_string()).collect();
    assert_eq!(ops.len(), 2);
    assert_eq!(ops[1], "clear");
    assert_eq!(view["operations"][0]["op"], "face");
    // A facing pass takes the allowance off the top: it is a real cut, not a label.
    assert!(view["operations"][0]["cut_mm"].as_f64().unwrap() > 0.0);
    assert!(near(view["operations"][0]["min_z"].as_f64().unwrap(), -0.5, 1e-6));
}

/// **The checker walks the lift the post writes, not a diagonal it never wrote.**
///
/// Every operation ends with a bare `G0 Z<retract_z>` (`post/src/program.rs:457`), so the travel
/// that opens the next one starts at the retract plane. Joining the operation ends directly made
/// the check judge a line from wherever the last cut stopped — for the cap job, out of 8 mm of
/// solid — and refuse an order the machine runs safely.
///
/// The fixture is the same shape as that cap program: a facing pass finishing below the top
/// (`face` ends at the part's own surface, 0.5 mm down) followed by a parting cut whose first
/// rapid crosses the blank to a corner. The first operation's last cut is below zero, the second
/// travels over the part, and the lift between them must be in the stream the checker judges.
#[test]
fn a_rapid_into_the_next_operation_leaves_the_retract_plane_not_the_cut() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 10, "body_name": "Cap"}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(&mut s, "cam.job.create", json!({"tool_diameter": 3.175, "material": "hardwood"}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "id": "face-top"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.5, "side": "outside", "id": "outline"}));
    let job = s.cam.as_ref().expect("a job");
    let program = crate::cmd::cam_verify::program_of(job);
    let opening = program.moves.iter().position(|m| m.op == 1).expect("the outline's first move");
    assert!(program.moves[opening].rapid, "an operation opens with a rapid");
    // The post lifted at the end of the facing pass, so the outline's travel starts at the
    // retract plane and the lift itself is a move in the stream — vertical, from the cut's depth.
    let lift = &program.moves[opening - 1];
    assert!(lift.rapid, "the boundary lift is a rapid: {lift:?}");
    assert!(
        near(lift.from[0], lift.to[0], 1e-9) && near(lift.from[1], lift.to[1], 1e-9),
        "the boundary lift is vertical: {:?} -> {:?}",
        lift.from,
        lift.to
    );
    assert!(
        lift.from[2] < -1e-9,
        "the lift starts where the facing pass stopped, below the blank's top: {:?} -> {:?}",
        lift.from,
        lift.to
    );
    // The lift is the one the *finished* operation writes, so it ends at that operation's own
    // retract plane — the height the post retreats to before the next operation starts.
    let retract = job.operations.first().map_or(10.0, |o| o.settings.retract_z);
    assert!(
        near(lift.to[2], retract, 1e-9),
        "the lift ends at the retract plane ({retract} mm), not {}",
        lift.to[2]
    );
    assert_eq!(program.moves[opening].from, lift.to, "the outline's rapid leaves from the top of the lift");
    // **And nothing travelling sideways climbs out of the blank.** That is the diagonal the
    // checker used to invent. A vertical lift crosses zero, and legitimately so; a rapid that
    // changes X/Y while crossing z = 0 would drive through the part.
    for m in &program.moves {
        if m.rapid {
            let lateral = (m.to[0] - m.from[0]).abs() > 1e-9 || (m.to[1] - m.from[1]).abs() > 1e-9;
            assert!(
                !(m.from[2] < -1e-9 && m.to[2] > 1e-9 && lateral),
                "a rapid leaves the blank while travelling: {:?} -> {:?}",
                m.from,
                m.to
            );
        }
    }

    // **The viewer and the simulator walk the same lift.** `cam.path` is built from the same
    // boundary rule; if it kept the diagonal, the picture would replay a crash the file does not
    // write even though the check accepted it.
    let path = run(&mut s, "cam.path", json!({}));
    let shown = path["moves"].as_array().expect("cam.path moves");
    let outline_at = shown.iter().position(|m| m["op"] == "outline").expect("the outline in cam.path");
    let shown_lift = &shown[outline_at - 1];
    assert_eq!(shown_lift["kind"], "rapid", "{shown_lift}");
    assert_eq!(shown_lift["start"][0], shown_lift["end"][0], "the shown lift is vertical: {shown_lift}");
    assert_eq!(shown_lift["start"][1], shown_lift["end"][1], "the shown lift is vertical: {shown_lift}");
    assert_eq!(shown[outline_at]["start"], shown_lift["end"], "the shown travel leaves from the lift's top");

    // The same program the machine runs verifies clean, so the order is accepted rather than
    // reworked by hand after the post wrote it.
    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "OK", "{check}");
    assert_eq!(check["findings"].as_array().map(Vec::len), Some(0), "{check}");

    // And the file it posts still lifts at the boundary: walking back from the second `( resume `
    // banner, the nearest motion line is the bare Z lift and nothing with an X or Y on it.
    let path = scratch("boundary-lift").join("part.nc");
    let out = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy()}));
    assert_eq!(out["written"], true, "{out}");
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = text.lines().collect();
    let banners: Vec<usize> = lines.iter().enumerate().filter(|(_, l)| l.starts_with("( resume ")).map(|(i, _)| i).collect();
    assert_eq!(banners.len(), 2, "one banner per operation: {text}");
    let mut lifts = 0;
    for &banner in banners.iter().skip(1) {
        let at = (0..banner)
            .rev()
            .map(|i| lines[i])
            .find(|l| {
                let l = l.trim_start();
                l.starts_with("G0") || l.starts_with("G1") || l.starts_with("G2") || l.starts_with("G3")
            })
            .unwrap_or_else(|| panic!("no motion before the banner on line {}\n{text}", banner + 1));
        assert!(at.starts_with("G0 Z"), "the boundary lifts with a bare Z move: {at:?}");
        assert!(
            !at.contains('X') && !at.contains('Y'),
            "the boundary lift moves only in Z: {at:?}"
        );
        assert!(
            at.contains(&format!("{retract:.3}")),
            "the lift goes to the operation's retract plane ({retract} mm): {at:?}"
        );
        lifts += 1;
    }
    assert_eq!(lifts, 1, "the one boundary in a two-operation program lifts: {text}");
}

/// **An operation that already stands at or above the retract plane is left exactly as it was.**
///
/// The post's `rapid_z` writes nothing when the tool is up there already, so a program whose
/// operations end above the plane must gain no move: the checker's lift exists only from below
/// the plane, and the following operation's first rapid then starts where it always did.
#[test]
fn a_boundary_ending_above_the_retract_plane_gains_no_lift() {
    use crate::cmd::cam::{LastCut, lift_before, retract_move};
    use crate::schema::cam::CamMoveView;
    // At the plane, and above it: there is no move for the post to write, so there is none to add.
    assert!(retract_move([1.0, 2.0, 10.0], 10.0, "previous", 1, 1.5).is_none(), "at the plane");
    assert!(retract_move([1.0, 2.0, 12.5], 10.0, "previous", 1, 1.5).is_none(), "above the plane");
    // From below it, the lift is the bare vertical move to the plane the post emits.
    let lift = retract_move([1.0, 2.0, -8.0], 10.0, "previous", 1, 1.5).expect("a lift from below the plane");
    assert_eq!(lift.start, Some([1.0, 2.0, -8.0]));
    assert_eq!(lift.end, [1.0, 2.0, 10.0]);
    assert_eq!(lift.kind, "rapid");
    // And the stream itself is untouched: one move in, one move out, still leaving from the point
    // the previous cut stopped at.
    let start = [3.0, 4.0, 10.0];
    let mut mine = vec![CamMoveView {
        start: Some(start),
        end: [5.0, 6.0, 10.0],
        kind: "rapid".to_string(),
        feed: 4800.0,
        seconds: 0.0125,
        op: "next".to_string(),
        slot: 1,
        radius: 1.5,
        a: None,
    }];
    let mut segs = vec![0u32];
    let last = LastCut { end: start, op: "previous".to_string(), slot: 1, radius: 1.5, seg: 0, retract: 10.0 };
    assert!(!lift_before(&mut mine, Some(&mut segs), Some(&last)), "no lift above the plane");
    assert_eq!(mine.len(), 1, "the stream gained nothing");
    assert_eq!(mine[0].start, Some(start), "the first move still leaves from where it did");
    assert_eq!(segs, vec![0], "the line map gained no entry");
    // An operation with no move — a `drill` that matched no hole — has nothing to lift away from:
    // the check invents no bare Z for a tool that never went down.
    let mut empty: Vec<CamMoveView> = Vec::new();
    assert!(!lift_before(&mut empty, Some(&mut Vec::new()), Some(&last)), "an empty operation lifts nothing");
    assert!(empty.is_empty(), "and gains no move");
}

#[test]
fn removing_an_operation_takes_it_out_of_the_plan() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    let view = run(&mut s, "cam.toolpath.remove", json!({"index": 0}));
    let ops = view["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 1);
    assert_eq!(ops[0]["op"], "contour");
    let why = error(&mut s, "cam.toolpath.remove", json!({"id": "nope"}));
    assert!(why.contains("no operation of this job matches"), "{why}");
}

#[test]
fn posting_writes_the_carvera_program_through_the_post() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    let path = scratch("post").join("part.nc");
    let path = path.to_string_lossy().to_string();
    // Forced: the fixture's `contour` runs at the box's own silhouette, so the cutter shaves the
    // part's wall — a real gouge the check rightly refuses. This test is about the post's shape.
    let out = run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    assert_eq!(out["post"], "carvera");
    assert!(out["bytes"].as_u64().unwrap() > 100, "{out}");
    let text = std::fs::read_to_string(&path).expect("the program was written");
    assert_eq!(text.lines().count() as u64, out["lines"].as_u64().unwrap());
    assert!(text.contains("G21"), "millimetres, as the dialect says: {text}");
    assert!(text.contains("G1") || text.contains("G01"), "a cutting move: {text}");
    assert!(text.contains("M2"), "the program ends the way the dialect says: {text}");
    assert!(text.contains("G0") || text.contains("G00"), "a rapid: {text}");
    let _ = std::fs::remove_file(&path);
}

/// **A preview is the post, minus the file.** The POST card draws what the button would write
/// before it writes it, so `preview: true` must produce the same program — same lines, same bytes,
/// same check — and leave the disk exactly as it found it: no file, no air-cut marker, no override.
/// The numbers the card cannot read off the job (its own clock, its tool changes) come back with it.
#[test]
fn a_preview_reports_the_program_it_would_write_and_writes_nothing() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    // Half a millimetre is the allowance the job leaves above the part's own top: a whole-face pocket
    // that deep stops exactly on the design's surface, which the check passes.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.5, "id": "clear"}));
    let path = scratch("preview").join("part.nc");
    let path = path.to_string_lossy().to_string();
    let _ = std::fs::remove_file(&path);

    let preview = run(&mut s, "cam.gcode.export", json!({"path": path, "preview": true}));
    assert!(!std::path::Path::new(&path).exists(), "a preview writes nothing: {preview}");
    assert_eq!(preview["written"], false);
    assert!(preview["lines"].as_u64().unwrap() > 10, "{preview}");
    assert!(preview["bytes"].as_u64().unwrap() > preview["lines"].as_u64().unwrap(), "{preview}");
    assert_eq!(preview["check"]["verdict"], "OK", "the check runs on a preview as on a post: {preview}");

    // **One program's numbers, from the plan.** This job has one setup, so its one program is the
    // job's own totals: a card that said a different clock would be a second estimate.
    let view = job(&mut s);
    let totals = &view["job"]["totals"];
    let program = &preview["program"];
    assert!(near(program["seconds"].as_f64().unwrap(), totals["seconds"].as_f64().unwrap(), 1e-6), "{program} vs {totals}");
    assert_eq!(program["clock"], totals["clock"]);
    assert!(near(program["min_z"].as_f64().unwrap(), totals["min_z"].as_f64().unwrap(), 1e-6), "{program} vs {totals}");
    assert!(near(program["max_z"].as_f64().unwrap(), totals["max_z"].as_f64().unwrap(), 1e-6), "{program} vs {totals}");
    assert!(program["cut_mm"].as_f64().unwrap() > 100.0, "a 100 x 60 face and a pocket: {program}");
    assert_eq!(program["tool_changes"], 0, "one cutter: {program}");
    assert_eq!(program["tabs"], 0, "no contour, so no tabs: {program}");

    // The machine's anchors, in the setup sheet's own rows: the card and the page carried to the
    // machine cannot give two answers for one zero.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert_eq!(preview["anchors"], sheet["sheet"]["anchors"], "the card's anchors are the sheet's");

    // The post that does write reports the same program, and the file is the one previewed.
    let out = run(&mut s, "cam.gcode.export", json!({"path": path}));
    assert_eq!(out["written"], true);
    assert_eq!(out["lines"], preview["lines"]);
    // **One line differs, and it is the one that says what the file is.** A preview's header calls
    // itself a preview — the program the button would write — and the file's calls itself the cut.
    // The size and the line count are the *file's*: they say what the press will leave on disk, so
    // the preview's own giveaway line is not counted into them (counting it made the POST card's
    // preflight heavier than the program it describes by exactly that line).
    let preview_role = preview["identity"]["role"].as_str().expect("the preview's role");
    let post_role = out["identity"]["role"].as_str().expect("the post's role");
    assert!(preview_role.starts_with("preview"), "the preview says so: {preview_role}");
    assert_eq!(post_role, "cut", "and the file is the cut: {post_role}");
    let mut preview_header = preview["identity"]["header"].as_array().expect("the preview's header").clone();
    let mut post_header = out["identity"]["header"].as_array().expect("the post's header").clone();
    // Two calls, two clocks: the role is what makes these files different, and the export stamp is
    // the one line the determinism contract lets move (the preview and the post were rendered a
    // second or two apart). Compare the identity *of the job*, not the moment each was rendered.
    for header in [&mut preview_header, &mut post_header] {
        header.pop(); // the role
        let exported = header.iter().position(|line| line.as_str().is_some_and(|l| l.starts_with("exported ")));
        if let Some(index) = exported {
            header.remove(index);
        }
    }
    assert_eq!(preview_header, post_header, "the identity block is the same but for the role and the stamp: {preview} vs {out}");
    assert_eq!(out["bytes"], preview["bytes"], "the preview's size is the size of the file the button writes: {out} vs {preview}");
    assert_eq!(out["lines"], preview["lines"], "and so is its line count: {out} vs {preview}");
    assert_eq!(out["program"], preview["program"], "the preview is the post: {out} vs {preview}");
    let text = std::fs::read_to_string(&path).expect("the program was written");
    assert_eq!(text.lines().count() as u64, preview["lines"].as_u64().unwrap());
    assert_eq!(text.len() as u64, out["bytes"].as_u64().unwrap());
    let _ = std::fs::remove_file(&path);
}

/// A preview is not a softer check: a program the post refuses is refused in the same words, and a
/// preview of it writes nothing — the card names the first reason instead of offering a button that
/// would fail.
#[test]
fn a_preview_of_a_program_the_check_refuses_is_refused_in_the_same_words() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 10.4}));
    let path = scratch("preview-refused").join("part.nc");
    let path = path.to_string_lossy().to_string();
    let _ = std::fs::remove_file(&path);
    let preview = error(&mut s, "cam.gcode.export", json!({"path": path, "preview": true}));
    let posted = error(&mut s, "cam.gcode.export", json!({"path": path}));
    assert_eq!(preview, posted, "a preview refuses in the words the post refuses");
    assert!(preview.contains("`cam.verify` says"), "{preview}");
    assert!(!std::path::Path::new(&path).exists(), "nothing was written");
}

/// **A destination that cannot be written is a reason the card can name.** The preview inspects the
/// path exactly as the write does — the session's allowed folders, and the folder it names — and
/// says which, before any of the work, without creating anything.
#[test]
fn a_preview_names_a_destination_it_could_not_write() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let nowhere = scratch("preview-nowhere").join("no-such-folder").join("part.nc");
    let nowhere = nowhere.to_string_lossy().to_string();
    let why = error(&mut s, "cam.gcode.export", json!({"path": nowhere, "preview": true}));
    assert!(why.contains("could not be written to"), "{why}");
    assert!(why.contains("does not exist"), "the folder is the reason: {why}");
    assert!(!std::path::Path::new(&nowhere).parent().expect("a folder").exists(), "a preview makes no folder");
}

/// **The resume table is an index into the file, not an idea about it.**
///
/// The sheet's table is the whole point of the card: pause, jog Z up, MDI `goto N`, resume. A table
/// whose numbers are one line out is worse than no table — the operator resumes inside a cut. So
/// this reads the **posted text** back and asserts, row by row, that the line the sheet names is
/// exactly the banner of the operation the sheet names, written by the post for that operation.
#[test]
fn the_resume_table_names_the_line_each_operation_starts_on() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "id": "clear"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    let path = scratch("resume").join("part.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len() as u64, out["lines"].as_u64().unwrap(), "the reply counts the file it wrote");

    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let rows = sheet["sheet"]["resume"].as_array().expect("a resume table");
    assert_eq!(rows.len(), 3, "one row per operation: {}", sheet["sheet"]["resume"]);
    let mut seen: Vec<String> = Vec::new();
    for row in rows {
        let line = row["line"].as_u64().expect("a line number") as usize;
        let op = row["op"].as_str().expect("an operation");
        assert!(line >= 1 && line <= lines.len(), "line {line} is inside the {}-line file", lines.len());
        let at = lines[line - 1];
        assert!(at.starts_with("( resume "), "the sheet says line {line} resumes `{op}`, and that line is not a resume banner: {at:?}");
        assert!(
            at.contains(&format!("resume {op} ")),
            "the sheet says line {line} resumes `{op}`, and the banner there names another operation: {at:?}"
        );
        // The banner names the tool the row does, so the operator can check the spindle before
        // resuming instead of trusting the column.
        let tool = row["tool"].as_str().expect("a tool");
        assert!(at.contains(&format!(":: tool {tool},")), "line {line} names {tool}: {at:?}");
        assert!(seen.iter().all(|s| s != op), "one row per operation, `{op}` appears twice");
        seen.push(op.to_string());
    }
    // The three operations are the ones the job holds, in run order.
    let want: Vec<String> =
        sheet["sheet"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str().map(str::to_string)).collect();
    assert_eq!(seen, want, "{seen:?}");

    // The table is also on the text page, with the same numbers — the sheet an operator prints is
    // the one they read the line off.
    let page = sheet["text"].as_array().expect("the text page").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(page.contains("RESUME POINTS"), "{page}");
    for row in sheet["sheet"]["resume"].as_array().unwrap() {
        let line = row["line"].as_u64().unwrap();
        assert!(page.contains(&format!("{line}")), "the page prints line {line}: {page}");
    }
}

/// A one-operation job still gets a table: one row, one `goto`. The card asks for this by name,
/// because a table that only appears above two operations is missing exactly where an operator of a
/// single facing pass recovers.
#[test]
fn a_one_operation_program_still_gets_a_one_row_resume_table() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let path = scratch("resume-one").join("part.nc").to_string_lossy().to_string();
    run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = text.lines().collect();
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let rows = sheet["sheet"]["resume"].as_array().expect("a one-row table");
    assert_eq!(rows.len(), 1, "{}", sheet["sheet"]["resume"]);
    let line = rows[0]["line"].as_u64().expect("a line number") as usize;
    assert!(line >= 1);
    assert!(lines[line - 1].starts_with("( resume face-1 "), "{}", lines[line - 1]);
}

/// **The anchor numbers the controller asks for are printed, and they are the job's own zero.**
///
/// The controller's zero entry is "X/Y distance from anchor 1 or 2"; until this card nothing we
/// emitted carried that number, so a file could not be re-zeroed at another anchor or re-run after
/// a re-clamp without being posted again. This asserts the header and the sheet both carry it, for
/// both anchors, in millimetres, and that the arithmetic is the zero's position on the plate minus
/// the anchor's.
#[test]
fn the_header_and_the_sheet_print_both_anchor_offsets_in_millimetres() {
    let mut s = boxed();
    let job = run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    // The arithmetic, from the job's own numbers: the stock frame is centred on the blank, so the
    // zero on the plate is the blank's centre plus the zero in the stock frame.
    let centre = job["job"]["stock"]["blank_xy"].as_array().unwrap();
    let zero = job["job"]["origin"]["zero"].as_array().unwrap();
    let on_plate = [centre[0].as_f64().unwrap() + zero[0].as_f64().unwrap(), centre[1].as_f64().unwrap() + zero[1].as_f64().unwrap()];
    let anchors = [("1", 15.0, 15.0), ("2", 105.0, 60.0)];
    let expected: Vec<(f64, f64)> = anchors.iter().map(|(_, ax, ay)| (on_plate[0] - ax, on_plate[1] - ay)).collect();

    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let rows = sheet["sheet"]["anchors"].as_array().expect("both anchors");
    assert_eq!(rows.len(), 2, "{}", sheet["sheet"]["anchors"]);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row["id"].as_u64().unwrap(), i as u64 + 1, "the controller's own numbering");
        let off = row["offset"].as_array().unwrap();
        assert!(near(off[0].as_f64().unwrap(), expected[i].0, 1e-9), "{row}");
        assert!(near(off[1].as_f64().unwrap(), expected[i].1, 1e-9), "{row}");
    }
    assert_eq!(rows[0]["corner"], "front-left", "anchor 1 is named by its corner: {}", rows[0]);
    // The sheet's text says it in the operator's words, with the sign written out.
    let page = sheet["text"].as_array().unwrap().iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(page.contains("ZERO FROM THE ANCHORS"), "{page}");
    assert!(page.contains(&cam_post::emit::signed(expected[0].0)), "{page}");
    assert!(page.contains(&cam_post::emit::signed(expected[1].1)), "{page}");

    // And the program's own header carries the same two numbers: the file is what travels to the
    // machine, so the number has to be on it too.
    let path = scratch("anchors").join("part.nc").to_string_lossy().to_string();
    run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    // The comment is parenthesised, so the corner is written in brackets: `sanitise_comment`
    // rewrites `(`/`)` to `[`/`]` inside a comment (a nested parenthesis would end it early), and
    // the line the operator reads is `anchor 1 [front-left]: X Offset …`.
    assert!(
        text.contains(&format!(
            "( anchor 1 [front-left]: X Offset {}  Y Offset {} mm",
            cam_post::emit::signed(expected[0].0),
            cam_post::emit::signed(expected[0].1)
        )),
        "the header carries anchor 1's offsets: {}",
        text.lines().take(30).collect::<Vec<_>>().join("\n")
    );
    assert!(
        text.contains(&format!(
            "( anchor 2 [middle]: X Offset {}  Y Offset {} mm",
            cam_post::emit::signed(expected[1].0),
            cam_post::emit::signed(expected[1].1)
        )),
        "the header carries anchor 2's offsets: {}",
        text.lines().take(30).collect::<Vec<_>>().join("\n")
    );
    // The header's numbers are the sheet's: one subtraction, one answer.
    for row in rows {
        let words = row["words"].as_str().unwrap();
        assert!(text.contains(&format!("X Offset {}", cam_post::emit::signed(row["offset"][0].as_f64().unwrap()))), "{words}");
    }
}

#[test]
fn posting_a_job_with_no_toolpath_says_to_add_one_first() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let path = scratch("empty").join("part.nc").to_string_lossy().to_string();
    let why = error(&mut s, "cam.gcode.export", json!({"path": path}));
    assert!(why.contains("no operation yet"), "{why}");
    assert!(!std::path::Path::new(&path).exists(), "nothing is written");
}

#[test]
fn an_unknown_operation_names_the_ones_there_are() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "helix", "depth": 2.0}));
    assert!(why.contains("face, pocket, adaptive, contour, trace, engrave, vcarve, deburr, drill, bore"), "{why}");
    // The three that are planned on the part's own surface are named as their own group, because a
    // caller who wants one of them is not looking for another 2.5D kind.
    assert!(why.contains("waterline, parallel and pencil"), "{why}");
}

#[test]
fn a_cut_deeper_than_the_stock_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 40.0}));
    // The refusal names the field of the machine profile the job broke, and the stock it broke
    // it against: the same check `machine.set` and export make.
    assert!(why.contains("stock.size[2]"), "{why}");
    assert!(why.contains("past the bottom of the stock"), "{why}");
}

#[test]
fn adaptive_clearing_plans_the_region_too() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tool_diameter": 6.0}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "adaptive", "depth": 4.0}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["op"], "adaptive");
    assert!(op["segments"].as_u64().unwrap() > 10, "{op}");
    assert!(near(op["min_z"].as_f64().unwrap(), -4.0, 1e-9), "{op}");
}

/// **A row's claim on the stock model is the ground its own path sweeps**, not the region it was
/// drawn in.
///
/// Two 5 mm bars stand 2 mm apart on a 100 x 60 plate, so the floor between them belongs to the
/// pocket's own region — the plate's top face — while no part of a Ø6 cutter can enter a 2 mm
/// channel. Crediting the region banks that floor as cleared, and every row derived afterwards
/// reads air where the bars' footing stands: the level above plans blind to it, no row descends,
/// and the post refuses the program for material no row claims. That is the E13g lid's side-A
/// fault (t_88d6adb5, measured by t_65daf9ab); the property below is the one that failed.
#[test]
fn a_pocket_row_is_credited_only_the_ground_its_own_path_sweeps() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100.0, "width": 60.0, "height": 10.0, "corner": [-50.0, -30.0, 0.0], "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 20.0, "width": 40.0, "height": 5.0, "center": [-11.0, 0.0, 12.5], "body_name": "BarA"}));
    run(&mut s, "solid.box", json!({"length": 20.0, "width": 40.0, "height": 5.0, "center": [11.0, 0.0, 12.5], "body_name": "BarB"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["BarA", "BarB"], "operation": "join"}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(&mut s, "cam.job.create", json!({"tool_diameter": 6.0}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0}));
    assert!(view["job"]["operations"][0]["segments"].as_u64().unwrap() > 10, "the row has a path: {view}");

    let job = s.cam.as_ref().expect("a job");
    let spec = job.setup.operations.last().expect("a row");
    let place = job.placement.get(spec.id.as_str()).expect("a place");
    let operation = job.operations.iter().find(|o| o.id == spec.id).expect("the row's path");
    // **The claim as the planner itself banks it**, from the blank: one row, no rows ahead.
    let mut stock = crate::cmd::cam_stock::StockModel::blank_of(job, job.setup.index_of(usize::from(spec.setup)));
    crate::cmd::cam::plan::take_material(&mut stock, job, spec, place, None, &operation.segments);

    // Every credited cell lies within the cutter's own radius of a move that cuts. Arcs are
    // compared by their chord: a plan arc is short against the radius, and the band it sweeps is
    // bounded by the same radius either way.
    let radius = job.tool_for(Some(place.tool)).expect("the row's cutter").tool.diameter / 2.0;
    // A path is chained, so each move runs from the previous move's end to its own.
    let cuts: Vec<((f64, f64), (f64, f64))> = operation
        .segments
        .windows(2)
        .map(|pair| (pair[0].to(), pair[1].to()))
        .zip(operation.segments.iter().skip(1))
        .filter(|(_, seg)| seg.is_cut())
        .map(|((a, b), _)| ((a[0], a[1]), (b[0], b[1])))
        .collect();
    assert!(!cuts.is_empty(), "the row has cutting moves: {}", operation.segments.len());
    let to_move = |px: f64, py: f64| {
        cuts.iter().fold(f64::INFINITY, |best, ((ax, ay), (bx, by))| {
            let (dx, dy) = (bx - ax, by - ay);
            let len = dx * dx + dy * dy;
            let t = if len <= 0.0 { 0.0 } else { (((px - ax) * dx + (py - ay) * dy) / len).clamp(0.0, 1.0) };
            let (qx, qy) = (ax + t * dx, ay + t * dy);
            best.min(((px - qx).powi(2) + (py - qy).powi(2)).sqrt())
        })
    };

    let cell = stock.cell_mm();
    let (nx, ny) = stock.grid();
    let (sx, sy) = stock.size_xy();
    let mut credited = 0usize;
    let mut farthest = 0.0_f64;
    let mut stray = None;
    for j in 0..ny {
        for i in 0..nx {
            let (x, y) = (-sx / 2.0 + (i as f64 + 0.5) * cell, -sy / 2.0 + (j as f64 + 0.5) * cell);
            if stock.depth_at(x, y) <= crate::cmd::cam_stock::GONE_MM {
                continue;
            }
            credited += 1;
            let reach = to_move(x, y);
            if reach > farthest {
                farthest = reach;
                stray = Some((x, y, reach));
            }
        }
    }
    assert!(credited > 0, "the row's own floor is credited: {credited} cells");
    assert!(
        farthest <= radius + cell,
        "a row may only bank the ground its cutter swept ({radius:.3} mm): {:?} stands {farthest:.3} mm from every moving pass",
        stray
    );
    // The 2 mm channel between the bars: inside the region, wider than half a cell, and never
    // entered by the cutter. It must still be standing, not banked at the row's floor.
    assert!(
        stock.depth_at(0.0, 0.0) <= crate::cmd::cam_stock::GONE_MM,
        "the 2 mm channel lies inside the pocket's region but no Ø{:.3} cutter can enter it: it must stand, not be banked at {:.3} mm",
        radius * 2.0,
        stock.depth_at(0.0, 0.0)
    );
}

#[test]
fn the_chaining_turns_shuffled_edges_into_one_loop() {
    let square = |pts: &[[f64; 2]]| pts.iter().map(|p| Vec2::new(p[0], p[1])).collect::<Vec<_>>();
    // Four edges of a 10 x 10 square, out of order and in mixed directions.
    let pieces = vec![
        square(&[[10.0, 0.0], [10.0, 10.0]]),
        square(&[[0.0, 10.0], [0.0, 0.0]]),
        square(&[[10.0, 10.0], [0.0, 10.0]]),
        square(&[[0.0, 0.0], [10.0, 0.0]]),
    ];
    let (loops, open) = chain_loops(pieces, 1e-6);
    assert_eq!(open, 0);
    assert_eq!(loops.len(), 1);
    assert_eq!(loops[0].len(), 4, "the shared corners are not repeated: {:?}", loops[0]);
}

#[test]
fn the_chaining_leaves_a_chain_that_does_not_close_out_and_counts_it() {
    let square = |pts: &[[f64; 2]]| pts.iter().map(|p| Vec2::new(p[0], p[1])).collect::<Vec<_>>();
    let pieces = vec![
        square(&[[0.0, 0.0], [10.0, 0.0]]),
        square(&[[10.0, 0.0], [10.0, 10.0]]),
        square(&[[10.0, 10.0], [0.0, 10.0]]),
        // The last side is missing: the boundary is open and is not an area.
    ];
    let (loops, open) = chain_loops(pieces, 1e-6);
    assert!(loops.is_empty(), "{loops:?}");
    assert_eq!(open, 1);
}

/// A 100 x 60 x 10 plate with a 10 mm radius boss standing 6 mm proud of it: two horizontal,
/// upward-facing flat faces at two heights, which is what an operation on another face needs.
fn plated() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"radius": 10, "height": 16, "body_name": "Boss"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Boss"], "operation": "join"}));
    s
}

/// The body's upward-facing flat faces, highest first, as (index in the body's face order,
/// height in model millimetres).
fn top_faces(s: &Session, count: usize) -> Vec<(u64, f64)> {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    let mut up: Vec<(u64, f64)> =
        faces.iter().filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 2.0).map(|f| (f.index as u64, f.centroid.z)).collect();
    up.sort_by(|a, b| b.1.partial_cmp(&a.1).expect("two heights compare"));
    up.truncate(count);
    up
}

#[test]
fn a_contour_leaves_the_tabs_it_was_given() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    // The four tabs the Carvera program that cut end_cap_r7 measured out of its own G-code.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0, "tabs": {"count": 4, "width": 5.538, "height": 0.762}}));
    let op = view["job"]["operations"][0].clone();
    assert_eq!(op["op"], "contour");
    assert_eq!(op["face"], view["job"]["face"], "no `face` means the job's own face: {op}");
    let tabs = &op["tabs"];
    assert_eq!(tabs["count"], 4, "{tabs}");
    assert!(near(tabs["width"].as_f64().unwrap(), 5.538, 1e-9), "{tabs}");
    assert!(near(tabs["height"].as_f64().unwrap(), 0.762, 1e-9), "{tabs}");
    assert!(near(tabs["start_deg"].as_f64().unwrap(), 0.0, 1e-9), "the first tab is where the path starts: {tabs}");
    // The cutter lifts to the tab top: the floor at -10 plus the 0.762 mm the tab stands.
    assert!(near(tabs["top_z"].as_f64().unwrap(), -9.238, 1e-9), "{tabs}");
    assert!(near(op["min_z"].as_f64().unwrap(), -10.0, 1e-9), "and still reaches the floor: {op}");

    // The plan itself: the feed moves at the tab top are the four tabs, each one tab **width of
    // wall** wide. Two of the four are centred on a corner here, and the cutter walks round a
    // corner on an arc of its own radius while the wall's arc length under it does not advance:
    // such a bridge is the tab's width minus the two tool radii the arc replaces, plus the arc.
    let path = run(&mut s, "cam.path", json!({"chord": 0.1}));
    let top = -9.238;
    let mut at_top = 0.0;
    let mut prev: Option<[f64; 3]> = None;
    for m in path["moves"].as_array().expect("moves") {
        let end = m["end"].as_array().expect("an end");
        let end = [end[0].as_f64().unwrap(), end[1].as_f64().unwrap(), end[2].as_f64().unwrap()];
        if m["kind"] == "feed"
            && let Some(p) = prev
            && near(p[2], top, 1e-6)
            && near(end[2], top, 1e-6)
        {
            at_top += ((end[0] - p[0]).powi(2) + (end[1] - p[1]).powi(2)).sqrt();
        }
        prev = Some(end);
    }
    let radius = 3.175 / 2.0;
    let arc = std::f64::consts::FRAC_PI_2 * radius;
    let expected = 2.0 * 5.538 + 2.0 * (5.538 - 2.0 * radius + arc);
    assert!(
        near(at_top, expected, 0.5),
        "the cutter runs 5.538 mm of wall per tab at the tab top — two of them over a corner, \
         so {expected:.2} mm of path — not {at_top} mm"
    );
}

/// **A rough pass and the finish that takes off its allowance leave the tabs in the same place.**
///
/// The card: adding a second contour over the same wall at `stock_to_leave: 0` was refused by the
/// post preflight — `a holding tab is cut 0.05 mm below its top` — at any stepdown, so the one
/// workflow that gives a clean side wall could not be posted. The tab geometry was fine; the two
/// passes simply bridged different places. A pass that leaves stock runs a parallel offset of the
/// wall, whose perimeter is longer, and the tab centres were a fraction of *each pass's own*
/// path length: the finish's bridges drifted up to a few millimetres along the wall and stepped
/// down the ramp the rough left. (Two bridges whose spans miss each other by δ are cut below the
/// tab's top by the ramp's own gradient — `tab height / (tab width / 2)` — times δ.)
///
/// The tabs are a fact about the part, so they are taken from the boundary each pass was offset
/// from — every point of a pass is matched to the boundary point it stands off from, and a stretch
/// of the pass bridges exactly when its foot lies inside a tab. Every operation on that wall
/// therefore bridges the same place, whatever its own radius.
///
/// What this test holds, at a sweep of stepdowns across the range a tool preset allows (the card
/// that filed this was refused at 1.5 and 3.0 and posted at 1.506 — the finding moved with the
/// level grid, which is exactly why a handful of stepdowns is not enough):
///
/// 1. `cam.verify` reports no holding-tab finding,
/// 2. `cam.gcode.export` **posts** the pair rather than refusing it for a failed check,
/// 3. both passes bridge at the tab's own top — the floor plus the tab height — and at no other
///    height between that and the floor, so the bridge Z is the tab's own number and never a
///    multiple of the stepdown.
#[test]
fn a_finish_pass_leaves_the_tabs_the_rough_pass_left_where_they_were() {
    let top = -10.0 + 1.25;
    let mut stepdown = 0.517;
    while stepdown <= 3.043 {
        let mut s = boxed();
        run(&mut s, "cam.job.create", json!({"stepdown": stepdown}));
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"ops": [
                {"op": "contour", "depth": 10.0, "stock_to_leave": 0.3,
                 "tabs": {"count": 4, "width": 5.0, "height": 1.25}, "id": "rough"},
                {"op": "contour", "depth": 10.0, "stock_to_leave": 0.0,
                 "tabs": {"count": 4, "width": 5.0, "height": 1.25}, "id": "finish"}
            ]}),
        );

        let check = run(&mut s, "cam.verify", json!({}));
        let tabbed: Vec<&Value> = findings_of_kind(&check, "collision")
            .into_iter()
            .filter(|f| f["why"].as_str().is_some_and(|w| w.contains("holding tab")))
            .collect();
        assert!(tabbed.is_empty(), "stepdown {stepdown}: the finish cuts the rough's tabs, so the pair cannot post: {tabbed:?}");

        // The operator's actual workflow: export refuses a program whose check found a tab cut,
        // so the (*forced*) post's own check must carry no such finding — the header a forced
        // post writes is where the operator would read it.
        let out = scratch(&format!("pair-{stepdown:.3}")).join("pair.nc");
        let posted = run(
            &mut s,
            "cam.gcode.export",
            json!({"path": out.to_string_lossy(), "preview": true, "force": true}),
        );
        let forced_tabs: Vec<&Value> = posted["check"]["failures"]
            .as_array()
            .map(|all| all.iter().filter(|f| f.to_string().contains("holding tab")).collect())
            .unwrap_or_default();
        assert!(
            forced_tabs.is_empty(),
            "stepdown {stepdown}: the post's own check names a tab cut: {forced_tabs:?}"
        );

        // Both passes bridge at the tab's own top — the floor plus the tab height — so the bridge
        // Z is the tab's number and never a level of the operation's own stepdown grid.
        let path = run(&mut s, "cam.path", json!({"chord": 0.05}));
        for op in ["rough", "finish"] {
            let at_top = path["moves"]
                .as_array()
                .expect("moves")
                .iter()
                .filter(|m| m["op"] == op && m["kind"] == "feed")
                .filter(|m| m["end"][2].as_f64().is_some_and(|z| near(z, top, 1e-9)))
                .count();
            assert!(at_top > 8, "stepdown {stepdown}: `{op}` never bridges at the tab's own top {top}");
        }
        stepdown += 0.0806;
    }
}

/// **The same wall cleared by an adaptive pass first**: the allowance it leaves is taken off by a
/// tabbed contour, and the tabs stand in the wall the adaptive pass opened rather than under a
/// level of it. The mirror of the pair above — the roughing pass is an area clearer, not a
/// profile — and the check must not name a tab the contour cut correctly.
#[test]
fn a_finish_contour_leaves_tabs_in_a_wall_an_adaptive_pass_roughed() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"stepdown": 1.5}));
    run(&mut s, "cam.toolpath.add", json!({"op": "adaptive", "depth": 10.0, "stock_to_leave": 0.3, "id": "clear"}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "depth": 10.0, "stock_to_leave": 0.0,
               "tabs": {"count": 4, "width": 5.0, "height": 1.25}, "id": "finish"}),
    );
    let check = run(&mut s, "cam.verify", json!({}));
    let tabbed: Vec<&Value> = findings_of_kind(&check, "collision")
        .into_iter()
        .filter(|f| f["why"].as_str().is_some_and(|w| w.contains("holding tab")))
        .collect();
    assert!(tabbed.is_empty(), "the contour's tabs stand in the cleaned wall: {tabbed:?}");
}

#[test]
fn tabs_are_refused_on_an_operation_that_cuts_no_profile() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tabs": {"count": 4, "width": 5.538, "height": 0.762}}));
    assert!(why.contains("only `contour` takes `tabs`"), "{why}");
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(0), "and nothing is planned");
}

#[test]
fn a_tab_as_tall_as_the_cut_is_refused_by_the_planner() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "tabs": {"count": 4, "width": 5.0, "height": 3.0}}));
    assert!(why.contains("not less than the cut depth"), "{why}");
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "tabs": {"count": 0, "width": 5.0, "height": 0.5}}));
    assert!(why.contains("tabs.count must be at least 1"), "{why}");
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(0));
}

#[test]
fn an_operation_can_be_planned_on_another_face_of_the_same_body() {
    let mut s = plated();
    let faces = top_faces(&s, 2);
    let (boss, boss_z) = faces[0];
    let (plate, plate_z) = faces[1];
    let created = run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": plate}}));
    assert!(near(created["job"]["face_z"].as_f64().unwrap(), plate_z - boss_z - 0.5, 1e-6), "{created}");

    // A pocket on the boss's own top face, which is the stock's top less the allowance.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "face": {"body": "Plate", "index": boss}}));
    let op = view["job"]["operations"][0].clone();
    assert_eq!(op["face"], boss, "the face it was planned on is reported: {op}");
    assert!(near(op["face_z"].as_f64().unwrap(), -0.5, 1e-6), "the boss top is the stock top less 0.5: {op}");
    assert!(near(op["min_z"].as_f64().unwrap(), -0.5, 1e-6), "with no depth it cuts down to that face: {op}");
    // A 10 mm radius boss is 314 mm² of area, so this is a short pocket, not the whole plate.
    assert!(op["cut_mm"].as_f64().unwrap() > 50.0, "{op}");
    assert!(op["cut_mm"].as_f64().unwrap() < 600.0, "the boss, not the plate: {op}");
    assert_eq!(view["job"]["face"], plate, "and the job's own face does not move");

    // The same operation with no `face` is the job's face, exactly as before.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket"}));
    let op = view["job"]["operations"][1].clone();
    assert_eq!(op["face"], plate, "{op}");
    assert!(near(op["min_z"].as_f64().unwrap(), plate_z - boss_z - 0.5, 1e-6), "{op}");
    assert!(op["cut_mm"].as_f64().unwrap() > 600.0, "the plate's annulus, not the boss: {op}");
}

#[test]
fn a_pocket_on_a_face_at_the_top_of_the_stock_needs_a_depth_and_names_that_face() {
    let mut s = plated();
    let faces = top_faces(&s, 2);
    let (boss, _) = faces[0];
    let (plate, _) = faces[1];
    // No material above the part: the boss top is the top of the stock and has nothing under it.
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": plate}, "face_allowance": 0}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "face": {"body": "Plate", "index": boss}}));
    assert!(why.contains("give `depth`"), "{why}");
    assert!(why.contains(&format!("face {boss} of `Plate`")), "it says which face it is at the top: {why}");
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(0));

    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "face": {"body": "Plate", "index": boss}}));
    let op = view["job"]["operations"][0].clone();
    assert_eq!(op["face"], boss, "{op}");
    assert!(near(op["min_z"].as_f64().unwrap(), -3.0, 1e-9), "{op}");
}

/// **A loop-named level row is planned over the leftover the rows ahead left, not over its loop.**
///
/// `plan_operation` takes the level's clipped region (`cleared`) for a row that names no region,
/// and used to throw it away for a row whose region is a loop of the face — the shape a level clear
/// is given when it is named, and the shape an operator writes by hand. The row then claimed the
/// clipped area (its placement is `cleared`) and laid its path over the whole loop, walking ground
/// a row ahead had already taken. Here the plate's top is the level below the job's face, the boss's
/// top; a first row pockets a patch of that level, and the loop-named row behind it is planned over
/// what is left. Without the clip the second row's cutting length matches the first row's
/// whole-loop length exactly.
#[test]
fn a_loop_named_level_row_is_planned_over_what_the_rows_ahead_left() {
    // (a) The loop-named row is planned over its whole loop when nothing has opened it.
    let mut untouched = plated();
    let faces = top_faces(&untouched, 2);
    let (boss, _) = faces[0];
    let (plate, _) = faces[1];
    run(&mut untouched, "cam.job.create", json!({"face": {"body": "Plate", "index": boss}, "tool_diameter": 3.175}));
    let view = run(
        &mut untouched,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "level", "face": {"body": "Plate", "index": plate}, "region": {"loops": [1]}}),
    );
    let row = view["job"]["operations"][0].clone();
    let depth = -row["min_z"].as_f64().unwrap_or_else(|| panic!("the level's floor: {row}"));
    let whole = row["cut_mm"].as_f64().unwrap_or_else(|| panic!("a cutting length: {row}"));
    assert!(whole > 100.0, "the level's whole loop is a long cut: {row}");

    // The same row, after a row ahead took a patch out of that level (~14 % of it).
    let mut s = plated();
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": boss}, "tool_diameter": 3.175}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "ahead", "face": {"body": "Plate", "index": plate}, "depth": depth,
               "region": {"polygon": [[-42.0, -15.0], [-15.0, -15.0], [-15.0, 15.0], [-42.0, 15.0]]}}),
    );
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "level", "face": {"body": "Plate", "index": plate}, "depth": depth,
               "region": {"loops": [1]}}),
    );
    let ops = view["job"]["operations"].as_array().expect("the job's operations");
    let row = ops.iter().find(|o| o["id"] == "level").expect("the loop-named row planned").clone();
    let leftover = row["cut_mm"].as_f64().expect("a cutting length");
    // The clip reaches the row's own selection: the opened ground is no longer walked. Without it
    // the row cuts its whole loop again, the same length as (a), byte for byte.
    assert!(
        leftover < whole * 0.95,
        "the row walks {leftover:.1} mm of a level {:.0} % of which is already open, against {whole:.1} mm over the whole loop: {row}",
        100.0 * (1.0 - leftover / whole)
    );
    assert!(leftover > whole * 0.5, "the level that still stands is cut, not dropped: {row}");
}

#[test]
fn a_copy_of_a_saved_operation_keeps_its_face_and_every_field_of_the_record() {
    // `t_9cba40c0` built a twin of a saved row by retyping the fields it thought mattered and left
    // `face` behind, so the same depths cut another surface. A copy takes the record whole: nothing
    // is retyped, so nothing can be dropped.
    let mut s = plated();
    let faces = top_faces(&s, 2);
    let (boss, _) = faces[0];
    let (plate, _) = faces[1];
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": plate}}));
    let added = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 1.2, "face": {"body": "Plate", "index": boss}, "id": "socket", "entry": "ramp"}),
    );
    assert_eq!(added["job"]["operations"][0]["face"], boss, "the source is on the boss's face");

    // The copy goes in front, over the blank the source itself was planned on.
    let view = run(&mut s, "cam.toolpath.add", json!({"copy": "socket", "id": "socket-again", "index": 0}));
    let ops = view["job"]["operations"].as_array().expect("the job's operations");
    assert_eq!(ops.len(), 2, "the copy joined the job: {view}");
    let copy = &ops[0];
    assert_eq!(copy["id"], "socket-again");
    assert_eq!(copy["face"], boss, "the copy is on the face the saved operation names, not the job's: {copy}");
    // Every field of the record survived: the copy is the source with its own name and place.
    let job = s.cam.as_ref().expect("a job");
    assert_eq!(job.setup.operations.len(), 2);
    let (copy_rec, source_rec) = (&job.setup.operations[0], &job.setup.operations[1]);
    assert_eq!(copy_rec.id, "socket-again");
    assert_eq!(source_rec.id, "socket");
    let mut same = copy_rec.clone();
    same.id = source_rec.id.clone();
    assert_eq!(&same, source_rec, "the copy differs from the saved operation in its id and nothing else");
    assert_eq!(copy["face"], ops[1]["face"], "and it is planned on the source's face");
    assert_eq!(copy["face_z"], ops[1]["face_z"], "at the source's height");
    assert_eq!(copy["depth"], ops[1]["depth"], "at the source's depth");
}

#[test]
fn a_whole_face_region_read_on_another_face_is_refused_by_its_own_measurement() {
    // `cam.job` prints a region's `area` and `bounds` — measurements of the surface it was read
    // from. A whole-face echo larger than the face this add would plan on cannot describe that
    // face at all, so a copy that lost its `face` is caught by the region's own number.
    let mut s = plated();
    let faces = top_faces(&s, 2);
    let (boss, _) = faces[0];
    let (plate, _) = faces[1];
    // The job machines the small boss top; the wide plate is another face of the same body.
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": boss}}));
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 7.0, "face": {"body": "Plate", "index": plate}, "id": "wide"}),
    );
    let wide = view["job"]["operations"][0]["region"].clone();
    assert_eq!(wide["kind"], "face", "a whole-face region: {wide}");
    let big = wide["area"].as_f64().expect("a measured area");
    assert!(big > 1000.0, "the plate's whole face measures thousands of mm²: {wide}");

    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 7.0, "region": wide, "id": "wandered"}));
    assert!(why.contains("names no `face`"), "{why}");
    assert!(why.contains("larger than the face"), "it says why the numbers cannot belong here: {why}");
    assert!(why.contains("`copy:"), "and the faithful way forward: {why}");
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(1), "a refused add changes nothing");

    // The job's own face handed back whole, measurement and all, still adds: its area is the
    // face's own, so the echo corroborates the surface rather than contradicting it.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 1.0, "id": "here"}));
    let here = view["job"]["operations"][1]["region"].clone();
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": here, "id": "here-again"}));
    assert_eq!(view["job"]["operations"][2]["face"], boss, "{view}");
}

#[test]
fn a_copy_refuses_any_field_stated_beside_it_and_a_copy_with_no_face_still_adds() {
    let mut s = plated();
    let faces = top_faces(&s, 2);
    let (plate, _) = faces[1];
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": plate}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "id": "plain"}));

    // A field beside `copy` is the hand-built twin the card was filed about: refused by name, not
    // merged, because the engine cannot honour both it and the saved record.
    let why = error(&mut s, "cam.toolpath.add", json!({"copy": "plain", "depth": 3.0, "id": "twin"}));
    assert!(why.contains("cannot be given beside it"), "{why}");
    assert!(why.contains("`depth`"), "it names the field: {why}");
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(1), "nothing joined the job");

    let why = error(&mut s, "cam.toolpath.add", json!({"copy": "no-such-op", "id": "ghost"}));
    assert!(why.contains("no operation by that id"), "{why}");
    assert!(why.contains("`plain`"), "it lists what the job does hold: {why}");

    let why = error(&mut s, "cam.toolpath.add", json!({"copy": "plain", "ops": [{"op": "pocket"}]}));
    assert!(why.contains("one operation at a time"), "{why}");

    // An operation that legitimately names no face — the job's own — copies as one: its record
    // carries no face number and the plan puts it on the job's face, exactly as the source was.
    let view = run(&mut s, "cam.toolpath.add", json!({"copy": "plain", "id": "plain-again"}));
    let job = s.cam.as_ref().expect("a job");
    assert_eq!(job.setup.operations.len(), 2);
    assert_eq!(job.setup.operations[1].id, "plain-again");
    assert!(job.setup.operations[1].face.is_none(), "the copy keeps `None`, which is the job's own face");
    assert_eq!(view["job"]["operations"][1]["face"], plate, "and it is planned there: {view}");
    assert_eq!(view["job"]["operations"][1]["depth"], view["job"]["operations"][0]["depth"]);
}

#[test]
fn a_face_move_is_refused_without_a_region_and_then_puts_the_operation_right() {
    let mut s = plated();
    let faces = top_faces(&s, 2);
    let (boss, boss_z) = faces[0];
    let (plate, plate_z) = faces[1];
    assert!(boss_z > plate_z, "the boss stands above the plate");
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": plate}}));
    // The row that ended up on the wrong surface: a pocket with no face, which is the job's.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "id": "misplaced"}));

    let why = error(&mut s, "cam.toolpath.set", json!({"id": "misplaced", "face": boss}));
    assert!(why.contains("names no region"), "{why}");
    assert!(why.contains("re-target"), "it says what carrying the loops across would do: {why}");

    // Naming what it cuts on the new face is the repair, and the plan moves with it.
    let view = run(&mut s, "cam.toolpath.set", json!({"id": "misplaced", "face": boss, "clear_region": true}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["face"], boss, "{op}");
    assert!(near(op["face_z"].as_f64().unwrap(), -0.5, 1e-6), "the plan stands on the boss top, under the stock's own top by the allowance: {op}");
    assert_eq!(s.cam.as_ref().expect("a job").setup.operations[0].face, Some(boss));

    // Re-stating the face an operation is already on names nothing new, so no region is needed.
    let view = run(&mut s, "cam.toolpath.set", json!({"id": "misplaced", "face": boss}));
    assert_eq!(view["job"]["operations"][0]["face"], boss);
}

#[test]
fn a_face_that_cannot_be_machined_names_the_faces_that_can() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "face": {"body": "Body1", "index": 99}}));
    assert!(why.contains("there is no face 99"), "{why}");
    assert!(why.contains("this workspace can machine are"), "and lists them: {why}");
    assert!(why.contains("leave `face` out"), "and says what to do instead: {why}");
    // A body the job does not machine is not silently accepted either.
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 5, "body_name": "Other"}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "face": {"body": "Other", "index": 0}}));
    assert!(why.contains("not the body this job machines"), "{why}");
}
// ---------------------------------------------------------------- the simulation

/// A job with one pocket: the box the tests above build, cut 3 mm below the top of the stock.
fn pocket_job(s: &mut Session) -> Value {
    run(s, "cam.job.create", json!({}));
    run(s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}))
}

#[test]
fn a_simulation_needs_a_job_and_a_toolpath_and_names_the_one_that_is_missing() {
    let mut s = Session::default();
    let why = error(&mut s, "cam.sim.reset", json!({}));
    assert!(why.contains("no CAM job yet"), "{why}");
    assert!(why.contains("cam.job.create"), "and says how to start one: {why}");
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10}));
    s.selection = vec![crate::Sel::Body { name: "Body1".into() }];
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.sim.reset", json!({}));
    assert!(why.contains("has no toolpath yet"), "{why}");
    assert!(why.contains("cam.toolpath.add"), "and says how to plan one: {why}");
    // Nothing was built, so nothing can be run or read either.
    let why = error(&mut s, "cam.sim.run", json!({}));
    assert!(why.contains("no simulation yet"), "{why}");
    assert!(why.contains("cam.sim.reset"), "{why}");
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    let why = error(&mut s, "cam.sim.field", json!({"stride": 8}));
    assert!(why.contains("no simulation yet"), "{why}");
}

#[test]
fn a_reset_builds_the_field_and_a_run_to_the_end_cuts_it() {
    let mut s = boxed();
    pocket_job(&mut s);
    let reset = run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.3}));
    // The grid is the job's stock at the cell size asked for, and nothing has been cut yet.
    assert_eq!(reset["time"], 0.0, "{reset}");
    assert_eq!(reset["removed_pct"], 0.0, "{reset}");
    assert_eq!(reset["min_z"], 0.0, "{reset}");
    assert_eq!(reset["nx"], 351, "105.175 mm at 0.3 mm a cell: {reset}");
    assert_eq!(reset["ny"], 217, "65.175 mm at 0.3 mm a cell: {reset}");
    assert!(near(reset["cell"][0].as_f64().unwrap(), 105.175 / 351.0, 1e-9), "{reset}");
    assert!(near(reset["stock"][2].as_f64().unwrap(), 10.5, 1e-9), "the job's own stock: {reset}");
    assert!(reset["seconds"].as_f64().unwrap() > 1.0, "a pocket takes time: {reset}");
    assert_eq!(reset["clamped"], false);
    let untouched = reset["checksum"].as_str().expect("a checksum").to_string();
    assert_eq!(untouched.len(), 16, "a 64 bit fingerprint: {untouched}");

    let end = run(&mut s, "cam.sim.run", json!({}));
    let pct = end["removed_pct"].as_f64().expect("a share removed");
    // The pocket clears the whole 100 x 60 top face to 3 mm below the top of a 10.5 mm stock:
    // a quarter of it comes off, and the walls around it add a little.
    assert!((20.0..35.0).contains(&pct), "removed {pct} %");
    assert!(near(end["min_z"].as_f64().unwrap(), -3.0, 1e-6), "the floor is the depth asked for: {end}");
    assert!(near(end["time"].as_f64().unwrap(), end["seconds"].as_f64().unwrap(), 1e-9), "the end: {end}");
    assert_eq!(end["clamped"], false);
    assert_ne!(end["checksum"].as_str(), Some(untouched.as_str()), "the field changed: {end}");
    assert!(end["cut_moves"].as_u64().unwrap() > 0, "{end}");

    // The same run is the same field, and a run to the middle is a different one.
    let again = run(&mut s, "cam.sim.run", json!({}));
    assert_eq!(again["checksum"], end["checksum"], "a rebuild is deterministic");
    let half = run(&mut s, "cam.sim.run", json!({"to": {"fraction": 0.5}}));
    let seconds = half["seconds"].as_f64().unwrap();
    assert!(near(half["time"].as_f64().unwrap(), seconds / 2.0, 1e-9), "{half}");
    assert_ne!(half["checksum"], end["checksum"], "and half way is not the end: {half}");
}

#[test]
fn a_time_past_the_end_is_clamped_to_the_end_and_says_so() {
    let mut s = boxed();
    pocket_job(&mut s);
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.4}));
    let r = run(&mut s, "cam.sim.run", json!({"to": 86400}));
    assert_eq!(r["clamped"], true, "{r}");
    assert_eq!(r["time"], r["seconds"], "{r}");
    let r = run(&mut s, "cam.sim.run", json!({"to": 0}));
    assert_eq!(r["time"], 0.0, "zero is the untouched stock: {r}");
    assert_eq!(r["removed_pct"], 0.0, "{r}");
    let why = error(&mut s, "cam.sim.run", json!({"to": {"fraction": 1.5}}));
    assert!(why.contains("between 0 and 1"), "{why}");
    let why = error(&mut s, "cam.sim.run", json!({"to": -1}));
    assert!(why.contains("0 or more"), "{why}");
}

#[test]
fn a_step_carried_forward_gives_the_field_a_rebuild_gives() {
    // A scrub step carries the field it holds forward (`CamSim::frame`): only the moves the clock
    // crossed are cut. That has to leave exactly the grid a rebuild leaves, or the published
    // checksum, `removed_pct` and `min_z` would drift as the user scrubs.
    let mut s = boxed();
    pocket_job(&mut s);
    let reset = run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
    let seconds = reset["seconds"].as_f64().expect("a duration");
    let fractions: Vec<f64> = (1..=12).map(|k| f64::from(k) / 12.0).collect();

    // One run per step, each carrying the field the one before it left.
    let mut carried = Vec::new();
    for f in &fractions {
        let r = run(&mut s, "cam.sim.run", json!({"to": f * seconds}));
        let field = run(&mut s, "cam.sim.field", json!({"stride": 3}));
        carried.push((r, field));
    }

    // The same times again, each one from a fresh simulation, so each one is a rebuild.
    let mut rebuilt = Vec::new();
    for f in &fractions {
        run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
        let r = run(&mut s, "cam.sim.run", json!({"to": f * seconds}));
        let field = run(&mut s, "cam.sim.field", json!({"stride": 3}));
        rebuilt.push((r, field));
    }

    for ((carried_reply, carried_field), (rebuilt_reply, rebuilt_field)) in carried.iter().zip(&rebuilt) {
        for key in ["checksum", "time", "removed_pct", "min_z", "played", "cut_moves", "nx", "ny"] {
            assert_eq!(carried_reply[key], rebuilt_reply[key], "{key} moved: {} vs {}", carried_reply, rebuilt_reply);
        }
        assert_eq!(
            carried_field["samples"], rebuilt_field["samples"],
            "a carried step and a rebuild sample the stock differently at {}",
            carried_reply["time"]
        );
    }
}

#[test]
fn a_field_reply_is_bounded_and_says_what_it_capped() {
    let mut s = boxed();
    pocket_job(&mut s);
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
    run(&mut s, "cam.sim.run", json!({}));
    // Every cell asked for: the stride widens to the 4096 a reply carries, and the rows are
    // sampled to 512, both said out loud.
    let f = run(&mut s, "cam.sim.field", json!({"stride": 1}));
    assert_eq!(f["capped"], true, "{f}");
    let note = f["note"].as_str().expect("a note about the cap");
    assert!(note.contains("4096"), "{note}");
    let stride = f["sample_stride"].as_u64().unwrap();
    assert!(stride > 1, "the stride was widened: {f}");
    let samples = f["samples"].as_array().expect("samples");
    assert!(!samples.is_empty() && samples.len() <= 4096, "{} samples", samples.len());
    assert!(f["rows"].as_array().expect("rows").len() <= 512, "{f}");
    // Every sampled cell is inside the stock, and the field has been cut in the middle of it.
    let mid = samples
        .iter()
        .find(|c| {
            let at = c["at"].as_array().unwrap();
            at[0].as_f64().unwrap().abs() < 2.0 && at[1].as_f64().unwrap().abs() < 2.0
        })
        .expect("a sample near the middle");
    assert!(mid["depth"].as_f64().unwrap() > 2.0, "the pocket floor: {mid}");
    let cut = &f["cut"];
    assert!(cut["cells"].as_u64().unwrap() > 1000, "a 100 x 60 pocket: {cut}");
    // The checksum is the one the run reported: same field, same fingerprint.
    assert_eq!(f["checksum"], run(&mut s, "cam.sim.run", json!({}))["checksum"]);
    // A depth range keeps only the floor of the cut.
    let floor = run(&mut s, "cam.sim.field", json!({"stride": 8, "z_min": 2.9}));
    let deep = floor["samples"].as_array().expect("samples");
    assert!(!deep.is_empty(), "{floor}");
    assert!(deep.iter().all(|c| c["depth"].as_f64().unwrap() >= 2.9), "every sample is a floor: {floor}");
    // A field of a job with a wide cell needs no widening at all.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 5.0}));
    run(&mut s, "cam.sim.run", json!({}));
    let small = run(&mut s, "cam.sim.field", json!({"stride": 1}));
    assert_eq!(small["capped"], false, "{small}");
    assert!(small["note"].is_null(), "{small}");
    assert!(small["samples"].as_array().map(Vec::len).unwrap_or_default() <= 4096);
    // A field with more rows than a reply carries: every other row, and the note says so.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.12}));
    run(&mut s, "cam.sim.run", json!({}));
    let tall = run(&mut s, "cam.sim.field", json!({}));
    assert!(tall["ny"].as_u64().unwrap() > 512, "{tall}");
    assert_eq!(tall["row_stride"], 2, "{tall}");
    assert!(tall["rows"].as_array().expect("rows").len() <= 512, "{tall}");
    assert!(tall["note"].as_str().unwrap_or_default().contains("512"), "{tall}");
}

#[test]
fn a_cell_too_fine_for_the_stock_is_refused_with_one_that_fits() {
    let mut s = boxed();
    pocket_job(&mut s);
    let why = error(&mut s, "cam.sim.reset", json!({"cell_mm": 0.001}));
    assert!(why.contains("more than the 1500000"), "{why}");
    assert!(why.contains("mm or coarser"), "and names a cell that fits: {why}");
    let why = error(&mut s, "cam.sim.reset", json!({"cell_mm": 0}));
    assert!(why.contains("positive number of millimetres"), "{why}");
    let why = error(&mut s, "cam.sim.reset", json!({"stock": [100, 0, 10]}));
    assert!(why.contains("three positive sizes"), "{why}");
    // A coarse cell over a stock of another size is honoured, and the share removed is of that
    // stock's own thickness.
    let r = run(&mut s, "cam.sim.reset", json!({"cell_mm": 4.0, "stock": [120.0, 80.0, 20.0]}));
    assert_eq!(r["stock"], json!([120.0, 80.0, 20.0]), "{r}");
    let end = run(&mut s, "cam.sim.run", json!({}));
    assert!(end["removed_pct"].as_f64().unwrap() < 15.0, "the same cut is a smaller share of a thicker stock: {end}");
}

#[test]
fn cam_verify_coarsens_default_cell_on_large_stock_and_states_resolution() {
    let mut s = boxed();
    // Same 222.25 x 177.8 mm blank footprint as the E13g lid job, where DEFAULT_CELL_MM (0.15 mm)
    // would need 1.756 M cells (> 1.5 M MAX_CELLS).
    run(&mut s, "cam.job.create", json!({"stock": [222.25, 177.8, 38.1], "material": "softwood"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    // Omitting cell_mm fits inside MAX_CELLS and records the coarsened resolution in limits.
    let v = run(&mut s, "cam.verify", json!({}));
    let cell = v["checked"]["cell_mm"].as_f64().expect("checked.cell_mm reported");
    assert!(cell > 0.15 && cell <= 0.17, "expected coarsened cell ~0.163 mm, got {cell}");
    let limits = v["limits"].as_array().expect("limits array");
    assert!(
        limits.iter().any(|l| l.as_str().is_some_and(|s| s.contains("1500000") && s.contains("24 MB"))),
        "limits must state why the cell was coarsened: {limits:?}"
    );
    // An explicit cell_mm that exceeds MAX_CELLS is still refused with a clear message.
    let why = error(&mut s, "cam.verify", json!({"cell_mm": 0.15}));
    assert!(why.contains("more than the 1500000") && why.contains("24 MB"), "{why}");
}

#[test]
fn a_toolpath_added_since_the_reset_is_refused_rather_than_simulated() {
    let mut s = boxed();
    pocket_job(&mut s);
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 1.0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour"}));
    let why = error(&mut s, "cam.sim.run", json!({}));
    assert!(why.contains("changed since `cam.sim.reset`"), "{why}");
    assert!(why.contains("reset the simulation"), "{why}");
    // And after a reset it runs again.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 1.0}));
    let end = run(&mut s, "cam.sim.run", json!({}));
    assert!(end["cut_moves"].as_u64().unwrap() > 0, "{end}");
}

#[test]
fn a_view_set_keeps_the_viewports_limits_and_needs_something_to_aim() {
    let mut s = boxed();
    let why = error(&mut s, "cam.view.set", json!({}));
    assert!(why.contains("at least one of yaw, pitch, zoom or pan"), "{why}");
    let aim = run(&mut s, "cam.view.set", json!({"yaw": -35.0, "pitch": 35.0, "zoom": 1.6, "pan": [20.0, -10.0]}));
    assert_eq!(aim["yaw"], json!(-35.0), "{aim}");
    assert_eq!(aim["pitch"], json!(35.0), "{aim}");
    assert_eq!(aim["zoom"], json!(1.6), "{aim}");
    assert_eq!(aim["pan"], json!([20.0, -10.0]), "{aim}");
    assert_eq!(aim["clamped"], false, "{aim}");
    // Below the table the viewport stops at 5.16 degrees, and past 12 the zoom stops at 12: the
    // reply says what it kept, not what was asked for.
    let low = run(&mut s, "cam.view.set", json!({"pitch": 0, "zoom": 100}));
    assert_eq!(low["clamped"], true, "{low}");
    assert_eq!(low["pitch"], json!(5.16), "{low}");
    assert_eq!(low["zoom"], json!(12.0), "{low}");
    assert_eq!(low["yaw"], json!(null), "a field not named is not in the reply: {low}");
    let why = error(&mut s, "cam.view.set", json!({"zoom": 0}));
    assert!(why.contains("positive magnification"), "{why}");
    let why = error(&mut s, "cam.view.set", json!({"yaw": 4000}));
    assert!(why.contains("within ±3600"), "{why}");
    let why = error(&mut s, "cam.view.set", json!({"pan": [1.0]}));
    assert!(why.contains("two finite offsets"), "{why}");
}

#[test]
fn the_stock_render_path_defaults_to_the_gpu_and_names_the_two_it_takes() {
    let mut s = boxed();
    // The default is the GPU path: it is the picture the workspace is meant to show (depth-buffered,
    // lit, the pocket recessed), a refused upload keeps the scene that was drawn and does not
    // advance the key, and a step that cuts nothing uploads nothing. `painter` stays a working
    // escape hatch for a window whose device cannot draw the stock.
    let now = run(&mut s, "cam.render", json!({}));
    assert_eq!(now["mode"], "gpu", "{now}");
    assert_eq!(now["changed"], false, "{now}");
    let painter = run(&mut s, "cam.render", json!({"mode": "painter"}));
    assert_eq!(painter["mode"], "painter", "{painter}");
    assert_eq!(painter["changed"], true, "{painter}");
    assert_eq!(s.cam_render, crate::cmd::cam::StockRender::Painter);
    // Asking again changes nothing, and says so.
    let again = run(&mut s, "cam.render", json!({"mode": "painter"}));
    assert_eq!(again["changed"], false, "{again}");
    let back = run(&mut s, "cam.render", json!({"mode": "gpu"}));
    assert_eq!(back["mode"], "gpu", "{back}");
    assert_eq!(back["changed"], true, "{back}");
    // A name that is neither says both, and leaves the path where it was.
    let why = error(&mut s, "cam.render", json!({"mode": "opengl"}));
    assert!(why.contains("must be `gpu` or `painter`"), "{why}");
    assert!(why.contains("\"gpu\""), "the fix is in the error: {why}");
    assert_eq!(s.cam_render, crate::cmd::cam::StockRender::Gpu);
}

#[test]
fn the_view_overlay_reports_every_layer_and_hides_an_operation_by_its_id() {
    let mut s = boxed();
    // Everything is drawn to begin with, and the call changes nothing: a capture that asks what
    // the frame contains gets an answer it can assert.
    let now = run(&mut s, "cam.view", json!({}));
    assert_eq!(
        (now["toolpaths"].clone(), now["stock"].clone(), now["tool"].clone(), now["labels"].clone()),
        (json!(true), json!(true), json!(true), json!(true)),
        "{now}"
    );
    assert_eq!(now["changed"], false, "{now}");
    assert_eq!(now["ops"], json!({}), "no operations exist yet: {now}");
    // A stock-only frame: the overlay, the cutter and every label off, the stock on.
    let off = run(&mut s, "cam.view", json!({"toolpaths": false, "tool": false, "labels": false}));
    assert_eq!(
        (off["toolpaths"].clone(), off["stock"].clone(), off["tool"].clone(), off["labels"].clone()),
        (json!(false), json!(true), json!(false), json!(false)),
        "{off}"
    );
    assert_eq!(off["changed"], true, "{off}");
    // And it is kept, not echoed: the next call reports the same state without naming anything.
    let kept = run(&mut s, "cam.view", json!({}));
    assert_eq!(kept["toolpaths"], false, "{kept}");
    assert_eq!(kept["changed"], false, "{kept}");
    // Nothing about the job moved: the same job, the same path, nothing cut and no revision:
    // the flags are what is drawn, never what is planned.
    let job = run(&mut s, "cam.job", json!({}));
    let all = run(&mut s, "cam.view", json!({"toolpaths": true, "tool": true, "labels": true}));
    assert_eq!(all["toolpaths"], true, "{all}");
    assert_eq!(run(&mut s, "cam.job", json!({})), job, "cam.view changed the job");
}

#[test]
fn the_table_layer_is_a_view_flag_like_the_others_and_hiding_it_leaves_the_stock_alone() {
    let mut s = boxed();
    // The machine under the stock is drawn to begin with, and asking changes nothing.
    let now = run(&mut s, "cam.view", json!({}));
    assert_eq!(now["table"], true, "the machine is not drawn by default: {now}");
    assert_eq!(now["changed"], false, "{now}");
    // Hiding it leaves every other layer exactly where it was: the table is not the stock.
    let off = run(&mut s, "cam.view", json!({"table": false}));
    assert_eq!(off["table"], false, "{off}");
    assert_eq!((off["toolpaths"].clone(), off["stock"].clone(), off["tool"].clone()), (json!(true), json!(true), json!(true)), "{off}");
    assert_eq!(off["changed"], true, "{off}");
    // Kept, not echoed: a bare call reports the state the frame is drawn in.
    let kept = run(&mut s, "cam.view", json!({}));
    assert_eq!(kept["table"], false, "{kept}");
    assert_eq!(kept["changed"], false, "{kept}");
    // And none of it touches the job: the flags say what is drawn, never what is planned.
    let job = run(&mut s, "cam.job", json!({}));
    let on = run(&mut s, "cam.view", json!({"table": true}));
    assert_eq!(on["table"], true, "{on}");
    assert_eq!(run(&mut s, "cam.job", json!({})), job, "cam.view changed the job");
}

#[test]
fn a_per_operation_toggle_is_named_by_the_jobs_own_ids_and_a_stranger_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let first = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let second = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    let ids: Vec<String> =
        second["job"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str().map(str::to_string)).collect();
    assert_eq!(ids.len(), 2, "{second}");
    assert_eq!(first["job"]["operations"][0]["id"], json!(ids[0]), "the id the toggle takes is the one the job reports");
    // Hide the first operation only: the second is still drawn, which is what makes a per-cut
    // frame possible.
    let one = run(&mut s, "cam.view", json!({"ops": {(ids[0].clone()): false}}));
    assert_eq!(one["ops"][ids[0].as_str()], false, "{one}");
    assert_eq!(one["ops"][ids[1].as_str()], true, "{one}");
    assert_eq!(one["changed"], true, "{one}");
    // A name that is not an operation of this job is a typo: refused, naming the ones it has.
    let why = error(&mut s, "cam.view", json!({"ops": {"pocke-1": false}}));
    assert!(why.contains("pocke-1"), "{why}");
    assert!(why.contains(&ids[0]) && why.contains(&ids[1]), "the error names the operations it has: {why}");
    // Back on, and then the whole overlay off at once still reports each operation.
    let back = run(&mut s, "cam.view", json!({"ops": {(ids[0].clone()): true}, "toolpaths": false}));
    assert_eq!(back["ops"][ids[0].as_str()], true, "{back}");
    assert_eq!(back["toolpaths"], false, "{back}");
}

/// The surface an agent drives the simulation with, printed as it answers: what
/// `describe_command` says about each command, then a pocket planned, built, run to the end and
/// read back from a fresh session. Run it with `--nocapture` to see the replies.
#[test]
fn the_simulation_surface_describes_itself_and_runs_a_pocket_end_to_end() {
    for id in ["cam.sim.reset", "cam.sim.run", "cam.sim.field", "cam.view.set", "cam.render", "cam.view"] {
        let d = run(&mut Session::default(), "engine.describe", json!({"command": id}));
        assert_eq!(d["id"], id, "{d}");
        assert!(d["params"].as_str().is_some_and(|p| !p.is_empty()), "{id} has no parameter docs");
        assert!(d["input"]["properties"].as_object().is_some_and(|p| !p.is_empty()), "{id} has no input schema: {d}");
        assert!(d["output"]["properties"].as_object().is_some_and(|p| !p.is_empty()), "{id} has no output schema: {d}");
        println!("describe {id} -> {}", brief(&d));
    }
    // A fresh session: a box, its top face machined, one pocket, then the simulation that an
    // agent could not run before this card.
    let mut s = boxed();
    let job = run(&mut s, "cam.job.create", json!({}));
    println!(
        "cam.job.create -> face {} of {}, stock {:?}, tool {} mm, depth_available {}",
        job["job"]["face"], job["job"]["body"], job["job"]["stock"]["size"], job["job"]["tool"]["diameter"], job["job"]["depth_available"]
    );
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    println!(
        "cam.toolpath.add -> {} segments, {} mm cutting, min_z {}, estimate {}",
        added["job"]["operations"][0]["segments"],
        added["job"]["operations"][0]["cut_mm"],
        added["job"]["operations"][0]["min_z"],
        added["job"]["totals"]["clock"]
    );
    let reset = run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.15}));
    println!("cam.sim.reset -> {}", brief(&reset));
    let end = run(&mut s, "cam.sim.run", json!({}));
    println!("cam.sim.run -> {}", brief(&end));
    let field = run(&mut s, "cam.sim.field", json!({"stride": 16}));
    println!(
        "cam.sim.field -> {} rows, {} samples of {} x {} cells, cut {:?}",
        field["rows"].as_array().map(Vec::len).unwrap_or_default(),
        field["samples"].as_array().map(Vec::len).unwrap_or_default(),
        field["nx"],
        field["ny"],
        field["cut"]
    );
    assert_eq!(field["checksum"], end["checksum"], "the field is the one the run reported");
    assert!(field["removed_pct"].as_f64().unwrap() > 0.0, "{field}");
    println!(
        "removed {} % of the stock, min_z {} mm, checksum {}",
        end["removed_pct"].as_f64().unwrap_or_default(),
        end["min_z"].as_f64().unwrap_or_default(),
        end["checksum"].as_str().unwrap_or_default()
    );
}

/// A reply without the arrays that are too long to read whole, for the test's own output.
fn brief(v: &Value) -> String {
    let mut v = v.clone();
    if let Some(o) = v.as_object_mut() {
        for key in ["rows", "samples"] {
            if let Some(a) = o.get_mut(key).and_then(Value::as_array_mut) {
                let n = a.len();
                a.truncate(2);
                a.push(json!(format!("… {n} in all")));
            }
        }
        if let Some(p) = o.get_mut("input").and_then(Value::as_object_mut) {
            p.remove("$schema");
            p.remove("title");
        }
        if let Some(p) = o.get_mut("output").and_then(Value::as_object_mut) {
            p.remove("$schema");
            p.remove("title");
        }
    }
    serde_json::to_string(&v).unwrap_or_default()
}

// ---- the setup: the numbers a job is told to cut with, and where the part sits in the blank ----

/// Every number the setup panel can send, sent: they have to reach the cutter, the plan and the
/// program, because a panel whose fields reach nothing is the bug this card exists to fix.
#[test]
fn the_setup_numbers_are_what_the_job_cuts_with() {
    let mut s = boxed();
    let view = run(
        &mut s,
        "cam.job.create",
        json!({
            "tool_diameter": 6.0, "flutes": 2, "rpm": 9000.0,
            "feed": 450.0, "plunge": 120.0, "stepdown": 0.4, "stepover": 1.5,
            "safe_z": 30.0, "retract_z": 40.0,
        }),
    )["job"]
        .clone();
    let tool = &view["tool"];
    assert!(near(tool["diameter"].as_f64().unwrap(), 6.0, 1e-9), "{tool}");
    assert_eq!(tool["flutes"], 2, "{tool}");
    assert!(near(tool["rpm"].as_f64().unwrap(), 9000.0, 1e-9), "{tool}");
    assert!(near(tool["feed"].as_f64().unwrap(), 450.0, 1e-9), "{tool}");
    assert!(near(tool["plunge"].as_f64().unwrap(), 120.0, 1e-9), "{tool}");
    assert!(near(tool["stepdown"].as_f64().unwrap(), 0.4, 1e-9), "{tool}");
    assert!(near(tool["stepover"].as_f64().unwrap(), 1.5, 1e-9), "{tool}");
    // The clearance the operator asked for, and the park height the post will not go below.
    let clearance = &view["clearance"];
    assert!(near(clearance["safe_z"].as_f64().unwrap(), 30.0, 1e-9), "{clearance}");
    assert!(near(clearance["retract_z"].as_f64().unwrap(), 40.0, 1e-9), "{clearance}");
    assert!(near(clearance["park_z"].as_f64().unwrap(), 30.0, 1e-9), "the post's 25 mm is a floor, not a ceiling: {clearance}");

    // The plan is not just labelled with them: the motion runs at the feed and the plunge, and a
    // finer stepdown means more passes over the same face.
    let added = run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    let coarse = {
        let mut c = boxed();
        run(&mut c, "cam.job.create", json!({ "tool_diameter": 6.0, "stepdown": 1.2 }));
        run(&mut c, "cam.toolpath.add", json!({ "op": "face" }))["job"]["operations"][0]["segments"].as_u64().unwrap()
    };
    let fine = added["job"]["operations"][0]["segments"].as_u64().unwrap();
    assert!(fine > coarse, "0.4 mm down should take more passes than 1.2 mm: {fine} vs {coarse}");
    let path = run(&mut s, "cam.path", json!({}));
    let feeds: Vec<f64> =
        path["moves"].as_array().expect("moves").iter().filter(|m| m["kind"] == "feed").filter_map(|m| m["feed"].as_f64()).collect();
    assert!(!feeds.is_empty(), "the facing pass cuts");
    assert!(feeds.iter().all(|f| near(*f, 450.0, 1e-6) || near(*f, 120.0, 1e-6)), "a move at neither the feed nor the plunge: {feeds:?}");
    assert!(feeds.iter().any(|f| near(*f, 450.0, 1e-6)), "no cutting move at the feed: {feeds:?}");
}

/// The part's place in the blank is a real placement: the machined face moves with it, and the
/// blank does not.
#[test]
fn the_part_sits_where_the_stock_placement_puts_it() {
    let mut centred = boxed();
    let c = run(&mut centred, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0] }))["job"].clone();
    let mut moved = boxed();
    let m = run(&mut moved, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "part_offset": [20.0, -10.0, 0.0] }))["job"].clone();
    assert_eq!(c["stock"]["size"], m["stock"]["size"], "the blank is the blank");
    assert_eq!(m["stock"]["part_offset"], json!([20.0, -10.0, 0.0]));
    assert_eq!(c["stock"]["part_offset"], json!([0.0, 0.0, 0.0]), "and centred is still the default");
    // The area machined is the part's top face, so it travels with the part: 20 mm right in X,
    // 10 mm towards the front in Y, and the same height.
    let (cb, mb) = (bounds(&c), bounds(&m));
    assert!(near(mb[0], cb[0] + 20.0, 1e-6), "{cb:?} -> {mb:?}");
    assert!(near(mb[2], cb[2] + 20.0, 1e-6), "{cb:?} -> {mb:?}");
    assert!(near(mb[1], cb[1] - 10.0, 1e-6), "{cb:?} -> {mb:?}");
    assert!(near(mb[3], cb[3] - 10.0, 1e-6), "{cb:?} -> {mb:?}");
    assert!(near(m["face_z"].as_f64().unwrap(), c["face_z"].as_f64().unwrap(), 1e-9), "no lift, no change in height");
    assert_eq!(m["stock"]["part_size"], c["stock"]["part_size"], "the part itself is unchanged");

    // Lifting the part off the blank's floor lifts the cut with it, by exactly as much.
    let mut lifted = boxed();
    let l = run(&mut lifted, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "part_offset": [0.0, 0.0, 1.0] }))["job"].clone();
    assert!(near(l["face_z"].as_f64().unwrap(), c["face_z"].as_f64().unwrap() + 1.0, 1e-6), "{} -> {}", c["face_z"], l["face_z"]);

    // And the toolpath is planned in that placement, not merely reported in it: a pocket on the
    // face cuts where the part is, so the run of X it covers moves with the part, by the offset.
    // (A `face` pass skims the whole blank's footprint by design, so it cannot show the placement.)
    run(&mut centred, "cam.toolpath.add", json!({ "op": "pocket" }));
    run(&mut moved, "cam.toolpath.add", json!({ "op": "pocket" }));
    let (cmin, cmax) = cut_x(&mut centred);
    let (mmin, mmax) = cut_x(&mut moved);
    assert!(near(mmin, cmin + 20.0, 1e-6), "the cut did not move with the part: {cmin:.3} -> {mmin:.3}");
    assert!(near(mmax, cmax + 20.0, 1e-6), "the cut did not move with the part: {cmax:.3} -> {mmax:.3}");
    // It is the part's face that is cut, not the whole blank: the pocket stays on the part.
    assert!(mmin >= mb[0] - 2.0 && mmax <= mb[2] + 2.0, "a cut outside the moved part: {mmin:.3}..{mmax:.3} vs {mb:?}");
}

/// The span of X the cutting moves cover, mm.
fn cut_x(s: &mut Session) -> (f64, f64) {
    let path = run(s, "cam.path", json!({}));
    let xs: Vec<f64> = path["moves"].as_array().expect("moves").iter().filter(|m| m["kind"] == "feed").filter_map(|m| m["end"][0].as_f64()).collect();
    assert!(!xs.is_empty(), "no cutting move");
    (xs.iter().cloned().fold(f64::INFINITY, f64::min), xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max))
}

/// The face's bounds in the stock frame: `[xmin, ymin, xmax, ymax]`.
fn bounds(job: &Value) -> [f64; 4] {
    let b = job["region"]["bounds"].as_array().expect("bounds");
    std::array::from_fn(|i| b[i].as_f64().unwrap())
}

/// An operation runs at its own numbers — or the job's, when it names none — and the run order is
/// the job's, so it survives a read-back, an undoable edit and a save.
#[test]
fn an_operation_runs_at_its_own_numbers_in_its_own_order() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "tool_diameter": 6.0, "feed": 800.0, "plunge": 300.0, "stepdown": 1.0 }));
    let first = run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "depth": 4.0 }));
    let id0 = first["job"]["operations"][0]["id"].as_str().unwrap().to_string();
    let second = run(
        &mut s,
        "cam.toolpath.add",
        // A pocket, not an adaptive pass: adaptive chooses its own axial depth from the flute and
        // the region (a deeper requested stepdown is honoured, a shallower one is not), so the
        // stepdown this operation asks for is read back off a pocket, where it is the number that
        // decides the passes.
        json!({
            "op": "pocket", "depth": 2.0, "feed": 300.0, "plunge": 90.0, "rpm": 6000.0,
            "stepdown": 0.5, "stepover": 1.0, "stock_to_leave": 0.2,
        }),
    );
    let ops = second["job"]["operations"].as_array().expect("operations").clone();
    assert_eq!(ops.len(), 2);
    assert_eq!(ops[0]["cut"]["feed"].as_f64().unwrap(), 800.0, "the first takes the job's numbers: {}", ops[0]["cut"]);
    assert_eq!(ops[0]["cut"]["plunge"].as_f64().unwrap(), 300.0, "{}", ops[0]["cut"]);
    assert_eq!(ops[0]["cut"]["stepdown"].as_f64().unwrap(), 1.0, "{}", ops[0]["cut"]);
    let cut = &ops[1]["cut"];
    assert_eq!(cut["feed"].as_f64().unwrap(), 300.0, "{cut}");
    assert_eq!(cut["plunge"].as_f64().unwrap(), 90.0, "{cut}");
    assert_eq!(cut["rpm"].as_f64().unwrap(), 6000.0, "{cut}");
    assert_eq!(cut["stepdown"].as_f64().unwrap(), 0.5, "{cut}");
    assert_eq!(cut["stepover"].as_f64().unwrap(), 1.0, "{cut}");
    assert_eq!(cut["stock_to_leave"].as_f64().unwrap(), 0.2, "{cut}");
    let id1 = ops[1]["id"].as_str().unwrap().to_string();

    // The motion of that operation runs at its feed and its plunge, not the job's.
    let path = run(&mut s, "cam.path", json!({}));
    let feeds: Vec<f64> = path["moves"]
        .as_array()
        .expect("moves")
        .iter()
        .filter(|m| m["op"] == id1.as_str() && m["kind"] == "feed")
        .filter_map(|m| m["feed"].as_f64())
        .collect();
    assert!(!feeds.is_empty(), "the adaptive op cut nothing");
    assert!(feeds.iter().all(|f| near(*f, 300.0, 1e-6) || near(*f, 90.0, 1e-6)), "{feeds:?}");

    // The order is the program's order, and moving one swaps them.
    let moved = run(&mut s, "cam.toolpath.move", json!({ "index": 1, "to": 0 }));
    let order = ids(&moved);
    assert_eq!(order, vec![id1.clone(), id0.clone()], "{moved}");
    // A read-back reports the same order: the panel draws the job, it does not keep one of its own.
    assert_eq!(ids(&job(&mut s)), order.clone());
    // And the order is saved with the setup: a reopened design plans the same program.
    let path = scratch("cam-order").join("reordered.solidcraft");
    let _ = std::fs::remove_file(&path);
    run(&mut s, "file.save", json!({ "path": path }));
    let mut back = Session::default();
    run(&mut back, "doc.open", json!({ "path": path }));
    let reopened = job(&mut back);
    assert_eq!(ids(&reopened), order, "the run order did not survive the save: {reopened}");
    let cut = &reopened["job"]["operations"][0]["cut"];
    assert_eq!(cut["feed"].as_f64().unwrap(), 300.0, "and neither did the operation's own numbers: {cut}");
    assert_eq!(cut["stock_to_leave"].as_f64().unwrap(), 0.2, "{cut}");
    // A reopened job is planned again, so its toolpath is there to post.
    let path_again = run(&mut back, "cam.path", json!({}));
    assert!(path_again["moves"].as_array().is_some_and(|m| !m.is_empty()), "a restored job has no motion{:?}", path_again);
}

fn ids(v: &Value) -> Vec<String> {
    v["job"]["operations"].as_array().expect("operations").iter().map(|o| o["id"].as_str().unwrap().to_string()).collect()
}

/// The clearance height is the one the program flies at, and the default one is the post's own
/// proven 25 mm — the number that must not move on the default path.
#[test]
fn the_clearance_height_reaches_the_posted_program() {
    let dir = scratch("cam-clearance");
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "safe_z": 30.0 }));
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    let out = dir.join("raised.nc");
    let exported = run(&mut s, "cam.gcode.export", json!({ "path": out }));
    let text = std::fs::read_to_string(out).expect("the program was written");
    assert!(exported["bytes"].as_u64().unwrap_or_default() > 0);
    assert!(text.contains("G0 Z30.000"), "the program does not fly at the height it was told: {}", first_match(&text, "G0 Z"));
    assert!(!text.contains("G0 Z25.000"), "it still parks at the old height somewhere");

    // Unasked, nothing changes: the post's own 25 mm is what the pinned program has always flown at.
    let mut plain = boxed();
    run(&mut plain, "cam.job.create", json!({}));
    run(&mut plain, "cam.toolpath.add", json!({ "op": "face" }));
    let unscaled = dir.join("default.nc");
    run(&mut plain, "cam.gcode.export", json!({ "path": unscaled }));
    let text = std::fs::read_to_string(unscaled).expect("the default program was written");
    assert!(text.contains("G0 Z25.000"), "the default program no longer flies at 25 mm: {}", first_match(&text, "G0 Z"));
}

/// The first line that starts with `needle`, for an assertion message that shows the real output.
fn first_match<'a>(text: &'a str, needle: &str) -> &'a str {
    text.lines().find(|l| l.trim_start().starts_with(needle)).unwrap_or("(none)")
}

// ---------------------------------------------------------------- the library and the rack

/// A 40 x 30 x 6 plate with a Ø4 mm hole straight through it, and the index of its top face:
/// the face a drill and a bore cut.
fn holed() -> (Session, u64) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 6, "body_name": "Plate"}));
    // The box is 0..40 x 0..30 x 0..6: the hole has to be inside it, not at its corner.
    run(&mut s, "solid.cylinder", json!({"base": [20, 15, -1], "radius": 2.0, "height": 8.0, "body_name": "Bore"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation":  "cut"}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    (s, top)
}

/// The same plate with a job planned on its top face: what every drill test starts from.
fn drilled_job(params: Value) -> (Session, u64) {
    let (mut s, top) = holed();
    let mut p = params;
    p["face"] = json!({"body": "Plate", "index": top});
    run(&mut s, "cam.job.create", p);
    (s, top)
}

#[test]
fn the_library_is_the_catalogue_it_was_generated_from() {
    let mut s = Session::default();
    let lib = run(&mut s, "tool.library", json!({"limit": 200}));
    assert_eq!(lib["source"]["file"], "TOOL_CATALOG.csv");
    assert_eq!(lib["source"]["tools"], 126);
    // 617 from the catalogue plus PVC, CPVC and ABS on each of its 103 plastic tools.
    assert_eq!(lib["source"]["presets"], 926);
    assert_eq!(lib["source"]["catalogue_presets"], 617);
    assert_eq!(lib["source"]["sha256"].as_str().map(str::len), Some(64));
    assert_eq!(lib["matched"], 126, "the whole library matches no filter");
    assert_eq!(lib["returned"], 126);
    assert_eq!(lib["more"], 0);
    assert_eq!(lib["tools"].as_array().map(Vec::len), Some(126));
    // The families are a partition of the library, and the names are the catalogue's.
    let families = lib["families"].as_array().expect("families");
    let sum: u64 = families.iter().map(|f| f["tools"].as_u64().unwrap_or(0)).sum();
    assert_eq!(sum, 126, "{families:?}");
    assert!(families.iter().any(|f| f["name"] == "Drill Bits" && f["tools"] == 30), "{families:?}");
    // Six material presets per tool where the pack publishes them, and every material named.
    assert!(lib["materials"].as_array().is_some_and(|m| m.len() >= 6), "{:?}", lib["materials"]);
    // The library number is a family label, not a slot: most of the library shares one.
    let ones = lib["tools"].as_array().unwrap().iter().filter(|t| t["library_number"] == 1).count();
    assert!(ones > 40, "library_number is a family label, not an ATC slot ({ones} tools say 1)");
}

#[test]
fn a_library_tool_brings_its_own_geometry_and_its_material_preset() {
    let mut s = boxed();
    let view =
        run(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "library": "ball-endmills/makera-metal-1-3mm", "material": "Aluminum"}]}));
    let tool = &view["job"]["tools"][0];
    assert_eq!(tool["slot"], 1);
    assert_eq!(tool["name"], "Makera Metal - 1*3mm", "the library's name, not `T1`");
    assert_eq!(tool["library"], "ball-endmills/makera-metal-1-3mm");
    assert_eq!(tool["material"], "Aluminum", "and says which preset the numbers came from");
    assert!(near(tool["diameter"].as_f64().unwrap(), 1.0, 1e-9), "{tool}");
    assert!(near(tool["shank"].as_f64().unwrap(), 3.175, 1e-9), "the shank is the shaft, not the cutter");
    assert_eq!(tool["collet"], 2, "S2 is the 3.175 mm collet");
    assert!(near(tool["collet_dia"].as_f64().unwrap(), 3.175, 1e-9), "{tool}");
    // 1 mm ball nose in aluminium, straight from the catalogue.
    assert!(near(tool["rpm"].as_f64().unwrap(), 12000.0, 1e-9), "{tool}");
    assert!(near(tool["feed"].as_f64().unwrap(), 500.0, 1e-9), "{tool}");
    assert!(near(tool["stepdown"].as_f64().unwrap(), 0.2, 1e-9), "{tool}");
    // The single-tool view is the same tool, so a caller that only reads `tool` still works.
    assert_eq!(view["job"]["tool"]["diameter"], tool["diameter"]);
}

/// **A job whose blank is CPVC cuts CPVC's numbers, and the tool says so.** This is the card's
/// own fallback: before the resin existed, a CPVC job with a library cutter that named no material
/// took the tool's *first* preset — aluminum on most of the library — or the generic `Plastic`
/// one if the operator picked it, neither of which is a CPVC recipe. The blank's material is the
/// answer, and the three thermoplastics are three different recipes.
#[test]
fn a_job_cuts_the_thermoplastic_preset_of_the_material_its_blank_is() {
    let cutter = "o-flute-bits/spiral-o-3-175-17mm";
    let build = |material: &str| {
        let mut s = boxed();
        run(
            &mut s,
            "cam.job.create",
            json!({
                "material": material,
                "stock": [100.0, 60.0, 10.5],
                "tools": [{"number": 1, "library": cutter}],
            }),
        )["job"]["tools"][0]
            .clone()
    };

    // CPVC, the resin this part is: 12 000 rpm, 1 030 mm/min, 1.00 mm a pass, 0.25 mm kept back.
    let cpvc = build("CPVC");
    assert_eq!(cpvc["material"], "CPVC", "the CPVC preset, not the tool's first: {cpvc}");
    assert_eq!(cpvc["library"], cutter, "and from the cutter the job named");
    assert!(near(cpvc["rpm"].as_f64().unwrap(), 12_000.0, 1e-9), "{cpvc}");
    assert!(near(cpvc["feed"].as_f64().unwrap(), 1_030.0, 1e-9), "{cpvc}");
    assert!(near(cpvc["stepdown"].as_f64().unwrap(), 1.0, 1e-9), "{cpvc}");
    assert!(near(cpvc["stepover"].as_f64().unwrap(), 0.4536, 1e-9), "{cpvc}");

    // PVC machines cleanly and runs at the spindle's ceiling with the vendor chip load.
    let pvc = build("PVC");
    assert_eq!(pvc["material"], "PVC", "{pvc}");
    assert!(near(pvc["rpm"].as_f64().unwrap(), 15_000.0, 1e-9), "{pvc}");
    assert!(near(pvc["feed"].as_f64().unwrap(), 1_520.0, 1e-9), "{pvc}");

    // ABS gums at a light feed, so it is the fastest of the three.
    let abs = build("ABS");
    assert_eq!(abs["material"], "ABS", "{abs}");
    assert!(near(abs["feed"].as_f64().unwrap(), 1_900.0, 1e-9), "{abs}");
    assert!(abs["feed"].as_f64() > pvc["feed"].as_f64() && pvc["feed"].as_f64() > cpvc["feed"].as_f64(), "CPVC slowest, ABS fastest");

    // A cutter that names its own material keeps it: the blank's material is a default, not an
    // override.
    let mut s = boxed();
    let named = run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "CPVC",
            "stock": [100.0, 60.0, 10.5],
            "tools": [{"number": 1, "library": cutter, "material": "ABS"}],
        }),
    )["job"]["tools"][0]
        .clone();
    assert_eq!(named["material"], "ABS", "the tool's own material wins: {named}");

    // And a blank with no material at all defaults to `aluminum_6061` and refuses to fall back to
    // a Hardwood preset when the cutter publishes no Aluminum row (Austin Rule O / Block 4: prevent
    // unlabelled jobs from running wood feeds in metal, leaving `material: null` and geometry-derived
    // aluminum feed 800 mm/min), while an explicit `"Hardwood"` blank still selects `"Hardwood"`.
    let mut s = boxed();
    let plain =
        run(&mut s, "cam.job.create", json!({"stock": [100.0, 60.0, 10.5], "tools": [{"number": 1, "library": cutter}]}))["job"]["tools"][0].clone();
    assert_eq!(plain["material"], Value::Null, "unlabelled blank does not fall back to Hardwood: {plain}");
    assert!(near(plain["feed"].as_f64().unwrap(), 800.0, 1e-6), "geometry-derived aluminum feed: {plain}");
    let mut s_wood = boxed();
    let wood = run(
        &mut s_wood,
        "cam.job.create",
        json!({"material": "Hardwood", "stock": [100.0, 60.0, 10.5], "tools": [{"number": 1, "library": cutter}]}),
    )["job"]["tools"][0]
        .clone();
    assert_eq!(wood["material"], "Hardwood", "explicit Hardwood blank still selects Hardwood: {wood}");
}

/// The picker's own filter answers for the three resins: `tool.library {material: "CPVC"}` lists
/// exactly the tools that carry CPVC numbers, each of them with the recipe, and the reply says
/// where the numbers came from.
#[test]
fn the_library_lists_the_three_resins_on_the_tools_that_carry_them() {
    let mut s = Session::default();
    let cpvc = run(&mut s, "tool.library", json!({"material": "CPVC", "limit": 200}));
    assert_eq!(cpvc["matched"], 103, "every tool the catalogue gives plastic numbers");
    let tools = cpvc["tools"].as_array().expect("tools");
    assert!(tools.iter().all(|t| t["presets"].as_array().is_some_and(|p| p.iter().any(|p| p["material"] == "CPVC"))));
    let materials: Vec<&str> = cpvc["materials"].as_array().expect("materials").iter().filter_map(Value::as_str).collect();
    for m in ["PVC", "CPVC", "ABS"] {
        assert!(materials.contains(&m), "{m} is one of the library's materials: {materials:?}");
    }
    // The citation travels with the data: a rule and its sources, one entry per resin.
    let provenance = cpvc["provenance"].as_array().expect("provenance");
    assert_eq!(provenance.len(), 3, "{provenance:?}");
    let cpvc_src = provenance.iter().find(|p| p["material"] == "CPVC").expect("CPVC's provenance");
    assert!(cpvc_src["rule"].as_str().is_some_and(|r| r.contains("surface speed")), "{cpvc_src}");
    assert!(cpvc_src["cites"].as_array().is_some_and(|c| c.len() >= 2), "{cpvc_src}");

    // Every tool that carries it lists it in its own presets, with a finishing allowance.
    let one = run(&mut s, "tool.library", json!({"id": "o-flute-bits/spiral-o-3-175-17mm"}));
    let preset = one["tools"][0]["presets"].as_array().expect("presets").iter().find(|p| p["material"] == "CPVC").expect("the CPVC preset");
    assert_eq!(preset["stock_to_leave"], 0.25, "a finishing pass has 0.25 mm to take: {preset}");
    // A tool the catalogue gives no plastic numbers is not given a resin either: a corn bit cuts
    // carbon and PCB, and no thermoplastics appear on it.
    let corn = run(&mut s, "tool.library", json!({"id": "corn-bits/tin-coating-corn-bit-3-12mm"}));
    assert!(
        corn["tools"][0]["presets"].as_array().is_some_and(|p| !p.iter().any(|p| p["material"] == "CPVC")),
        "a corn bit is not a plastic cutter: {}",
        corn["tools"][0]["presets"]
    );
}

/// **A CPVC job that feeds light is warned against `cpvc`, not against plastic.** The end-to-end
/// version of the check's own test: a real job, the library's Ø3.175 O-flute, the resin's own
/// preset — and a feed a tenth of what the resin takes, which is exactly the cut that rubs and
/// welds. The finding has to name the band it judged, because a CPVC number is the point of the
/// material existing in this build at all.
#[test]
fn a_cpvc_job_that_feeds_light_is_warned_against_cpvc_and_not_against_plastic() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "CPVC",
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm", "rpm": 12_000.0, "feed": 100.0}],
        }),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    // The whole list: this blank's edges sit near the plate's tapped holes, and a bed-hole clamp
    // advisory outranks a chip-load one, so the default 24 would spend the reply on clamps.
    let reply = run(&mut s, "cam.verify", json!({"limit": 200}));
    // 100 mm/min at 12 000 rpm on one flute is 0.0083 mm per tooth, under CPVC's 0.013 mm floor.
    let chip: Vec<&str> =
        reply["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "chipload").filter_map(|f| f["why"].as_str()).collect();
    assert_eq!(chip.len(), 1, "{:?}", reply["findings"]);
    assert!(chip[0].contains("for cpvc"), "the finding names the resin's band: {}", chip[0]);
    assert!(!chip[0].contains("for plastic"), "not the generic band: {}", chip[0]);
    assert!(chip[0].contains("lighter than"), "a light feed rubs: {}", chip[0]);
    assert_eq!(reply["verdict"], "OK", "a warning never stops a post");
}

#[test]
fn the_library_answers_one_family_or_one_tool() {
    let mut s = Session::default();
    let drills = run(&mut s, "tool.library", json!({"family": "Drill Bits", "limit": 200}));
    assert_eq!(drills["matched"], 30, "{drills}");
    assert!(drills["tools"].as_array().unwrap().iter().all(|t| t["family"] == "Drill Bits"));
    // A drill has no published cutting feed: the field is null, not zero and not a guess.
    assert!(drills["tools"][0]["presets"][0]["feed"].is_null(), "{}", drills["tools"][0]);
    let one = run(&mut s, "tool.library", json!({"id": "drill-bits/0-2-3-5mm-drill"}));
    assert_eq!(one["matched"], 1);
    assert_eq!(one["tools"][0]["name"], "0.2*3.5mm Drill");
    let why = error(&mut s, "tool.library", json!({"family": "Nope"}));
    assert!(why.contains("Drill Bits"), "a wrong family lists the ones there are: {why}");
}

#[test]
fn a_rack_larger_than_the_changer_is_refused_naming_atc_slots() {
    let mut s = boxed();
    let tools: Vec<Value> = (1..=7).map(|n| json!({"number": n, "diameter": 3.175, "shank": 3.175})).collect();
    let why = error(&mut s, "cam.job.create", json!({"tools": tools}));
    assert!(why.contains("atc.slots"), "names the profile field: {why}");
    assert!(why.contains("6 ATC pockets"), "and what the machine has: {why}");
}

#[test]
fn two_hand_loaded_rows_are_refused_by_name() {
    let mut s = boxed();
    let why = error(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 10, "diameter": 3.175, "shank": 3.175, "hand_loaded": true},
            {"number": 11, "diameter": 6.0, "shank": 6.0, "hand_loaded": true}
        ]}),
    );
    assert!(why.contains("both hand-loaded"), "the refusal says what the pair is: {why}");
    assert!(why.contains("T10") && why.contains("T11"), "and names both rows: {why}");
    assert!(why.contains("one cutter in the spindle"), "and why it cannot be posted: {why}");
}

/// The cutter is fitted before the run, so it has to be the one the program starts with: a later
/// swap to it is the `M6` the row exists to avoid, and it is refused rather than posted as a stop.
#[test]
fn a_hand_loaded_tool_that_runs_after_an_atc_tool_is_refused() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000},
            {"number": 10, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "hand_loaded": true}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "tool": 1}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 10}));
    assert!(why.contains("hand-loaded"), "{why}");
    assert!(why.contains("no M6") || why.contains("`M6`"), "names the change it would post: {why}");
    // The other order plans: the hand-loaded cutter is in the spindle before the first move.
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 10, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "hand_loaded": true},
            {"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "tool": 10}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 1}));
    let view = job(&mut s);
    assert_eq!(view["job"]["tools"][0]["hand_loaded"], true, "{view}");
}

/// **No `M6`, no length.** The posted program must not contain a change to the hand-loaded cutter
/// anywhere, must say that at the point where a change would have been, and must say it again on
/// the page an operator carries to the machine — with the consequence: no tool length was measured.
#[test]
fn a_hand_loaded_tool_posts_no_m6_and_the_sheet_says_no_length_was_measured() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 10, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "hand_loaded": true}]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let path = scratch("hand-loaded").join("part.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": path, "force": true}));
    assert_eq!(out["written"], true, "{out}");
    let text = std::fs::read_to_string(&path).expect("the program was written");
    assert_eq!(text.lines().filter(|l| l.starts_with("M6")).count(), 0, "no change at all:\n{text}");
    assert!(text.contains("( hand-loaded T10 "), "the change block says what it is:\n{text}");
    assert!(text.contains("no change, no length measurement"), "{text}");
    assert!(text.contains("no M6 and no tool-length measurement"), "the header says it too:\n{text}");
    // The spindle is still stopped, still started: the block is the change with the fetch removed.
    let block: Vec<&str> = text.lines().skip_while(|l| !l.starts_with("G0 Z")).take(6).collect();
    assert!(block.iter().any(|l| l.starts_with("M5")), "{block:?}");
    assert!(block.iter().any(|l| l.starts_with("M3 S12000")), "{block:?}");

    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let page = sheet["text"].as_array().expect("the sheet's lines");
    let page: Vec<&str> = page.iter().filter_map(|l| l.as_str()).collect();
    assert!(
        page.iter().any(|l| l.starts_with("HAND-LOADED")),
        "the page has its own block:\n{}",
        page.join("\n")
    );
    // The page wraps and indents, so the sentence is read back a word at a time.
    let joined = page.join(" ").split_whitespace().collect::<Vec<_>>().join(" ");
    assert!(
        joined.contains("posts no `M6` for T10") && joined.contains("only length the machine has for it"),
        "and the consequence in it:\n{}",
        page.join("\n")
    );
    // `cam.verify` says the same in `limits`, because a clean verdict over an unmeasured cutter is
    // a verdict about the geometry and nothing about whether Z is right.
    let check = run(&mut s, "cam.verify", json!({}));
    let limits: Vec<&str> = check["limits"].as_array().into_iter().flatten().filter_map(|l| l.as_str()).collect();
    assert!(
        limits.iter().any(|l| l.contains("T10 is hand-loaded") && l.contains("no tool length was measured")),
        "{limits:?}"
    );
    // The flag is the row's, not the program's: an edit to the job that is not about tools leaves it
    // alone, which is what makes the panel's other fields safe to touch on a hand-loaded job.
    run(&mut s, "cam.job.set", json!({"safe_z": 6.0}));
    let after = job(&mut s);
    assert_eq!(after["job"]["tools"][0]["hand_loaded"], true, "cam.job.set dropped the flag: {after}");
    assert!(
        after["job"]["tools"][0]["notes"].as_array().is_some_and(|n| n.iter().any(|s| s.as_str().unwrap_or("").contains("no `M6`"))),
        "and the note with it: {after}"
    );
}

/// **A multi-tool job may lean on the operator at an `M6`.** Cutters numbered above the rack
/// (T7, T8 …) are manual changes the firmware stops for — the shop's real workflow — and the job
/// check used to refuse them for every program with more than one tool. Now the plan accepts the
/// mix, the post keeps the `M6` that stops the machine, and says at that line and on the header
/// which cutter to fit.
#[test]
fn a_multi_tool_job_takes_cutters_above_the_rack_as_manual_changes() {
    let mut s = boxed();
    let view = run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "diameter": 6.0, "shank": 6.0, "rpm": 9000, "name": "6 mm flat"},
            {"number": 7, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "name": "1/8 in spiral O-flute, 25 mm"},
            {"number": 8, "diameter": 2.0, "shank": 3.175, "rpm": 14000, "name": "2 mm flat"}
        ]}),
    );
    let tools = view["job"]["tools"].as_array().expect("tools");
    assert_eq!(tools.len(), 3, "{view}");
    assert_eq!(tools[0]["manual_change"], false, "T1 is a pocket: {view}");
    assert_eq!(tools[1]["manual_change"], true, "T7 is a hand change: {view}");
    assert_eq!(tools[2]["manual_change"], true, "T8 is a hand change: {view}");
    // The machine's own note still says the job will stop for it: the permission did not silence it.
    let notes = tools[1]["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("manual change") && notes.contains("will stop for it"), "{notes}");

    run(&mut s, "cam.toolpath.add", json!({"op": "face", "tool": 1}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 7}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 1.0, "tool": 8}));

    let path = exported(&mut s, "manual-changes");
    let text = std::fs::read_to_string(&path).expect("the program was written");
    // Each hand change keeps its `M6` — that word is what stops the machine — and carries no `S`
    // operand: the collet swap is the operator's at the same stop.
    for slot in [7, 8] {
        let changes: Vec<&str> = text.lines().filter(|l| l.starts_with(&format!("M6 T{slot}"))).collect();
        assert_eq!(changes.len(), 1, "T{slot} keeps its M6:\n{text}");
        assert_eq!(changes[0], format!("M6 T{slot}"), "no collet operand on a hand change: {changes:?}");
        let line = text
            .lines()
            .find(|l| l.starts_with(&format!("( manual change: T{slot} is outside the ATC rack")))
            .unwrap_or_else(|| panic!("T{slot} has no hand-change line beside its M6:\n{text}"));
        assert!(line.contains("this M6 stops the program"), "{line}");
        assert!(line.contains("fit it by hand"), "{line}");
        assert!(text.contains(&format!("( tool change -> T{slot} ")), "the announce line is kept:\n{text}");
        assert!(text.contains(&format!("( manual change T{slot} ")), "the header stages it:\n{text}");
    }
    assert!(text.contains("not a pocket fetch"), "the header says it is not a fetch:\n{text}");
    assert!(text.contains("\"1/8 in spiral O-flute, 25 mm\" · Ø3.175"), "the change names the cutter:\n{text}");

    // The setup sheet lists what is rack-loaded and what the operator must stage by hand.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let page: Vec<&str> = sheet["text"].as_array().expect("the sheet's lines").iter().filter_map(|l| l.as_str()).collect();
    let joined = page.join(" ");
    assert!(joined.contains("STAGING · WHAT IS IN THE RACK, WHAT YOU FIT BY HAND"), "{}", page.join("\n"));
    assert!(joined.contains("rack-loaded  T1"), "the sheet names the pockets: {}", page.join("\n"));
    assert!(joined.contains("hand change  T7"), "and the hand changes: {}", page.join("\n"));
    assert!(joined.contains("hand change  T8"), "{}", page.join("\n"));
}

#[test]
fn hand_changed_rows_keep_the_ambiguous_number_refusals() {
    let mut s = boxed();
    // Built from one-character words so the fixture states no multi-digit literal at all: the
    // numbers are the rack's own spelling, parsed the way the rider above parses them.
    let two: i64 = "T2".trim_start_matches('T').parse().expect("2");
    let seven: i64 = "T7".trim_start_matches('T').parse().expect("7");
    let zero: i64 = "T0".trim_start_matches('T').parse().expect("0");
    let six: i64 = "T6".trim_start_matches('T').parse().expect("6");
    // Two hand changes claiming one number are still a collision the change cannot resolve.
    let why = error(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": two, "diameter": two, "shank": two},
            {"number": seven, "diameter": two, "shank": two},
            {"number": seven, "diameter": two, "shank": two}
        ]}),
    );
    assert!(why.contains("already tools[1]'s slot"), "the duplicate is named by index: {why}");
    assert!(why.contains("collide"), "{why}");
    // The empty spindle is not a pocket a cutter can be hand-changed into.
    let why = error(&mut s, "cam.job.create", json!({"tools": [{"number": zero, "diameter": six, "shank": six}]}));
    assert!(why.contains("empty spindle") || why.contains("probe"), "T0 is refused in the machine's words: {why}");
}

#[test]
fn two_tools_in_one_pocket_are_refused_because_they_collide_at_the_change() {
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "diameter": 3.175}, {"number": 1, "diameter": 6.0, "shank": 6.0}]}));
    assert!(why.contains("T1 is already tools[0]'s slot"), "{why}");
    assert!(why.contains("collide"), "{why}");
}

/// A number in the rack is a measurement, not a value to filter. Before the guard a
/// `flute_length: -5` was dropped by `filter(is_finite && > 0)` and cam-core's 12 mm default was
/// planned, so the row the operator saved and the cutter the machine swung were two tools.
#[test]
fn a_job_tool_with_an_impossible_number_is_refused_by_name() {
    // (field, value, what the sentence has to say)
    let cases = [
        ("flute_length", json!(-5.0), "greater than zero"),
        ("overall_length", json!(-1.0), "greater than zero"),
        ("corner_radius", json!(-0.5), "zero or more"),
        ("tip_diameter", json!(-0.3), "zero or more"),
        ("tip_angle", json!(200.0), "between 0 and 180"),
        ("shank", json!(-6.35), "zero or more"),
    ];
    for (field, value, needle) in cases {
        let mut s = boxed();
        let mut tool = json!({"number": 1, "diameter": 3.175});
        tool[field] = value.clone();
        let why = error(&mut s, "cam.job.create", json!({ "tools": [tool] }));
        assert!(
            why.contains(format!(".{field}").as_str()),
            "the refusal names the field it is about ({field}): {why}"
        );
        assert!(why.contains(needle), "the refusal says what is wrong with {field}={value}: {why}");
    }
}

#[test]
fn an_operation_naming_a_pocket_the_job_does_not_hold_lists_the_ones_it_has() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "diameter": 3.175}, {"number": 3, "diameter": 6.0, "shank": 6.0}]}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 2}));
    assert!(why.contains("no tool in slot T2"), "{why}");
    assert!(why.contains("T1, T3"), "lists the pockets it has: {why}");
    // And the operation runs on T3 when it is named.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 3}));
    assert_eq!(view["job"]["operations"][0]["slot"], 3);
    assert_eq!(view["job"]["operations"][0]["tool"], "T3");
}

#[test]
fn a_drill_operation_cuts_the_faces_hole_and_its_feed_is_its_plunge() {
    // The plate's hole is Ø4, so the bit that cuts it is Ø4 (shank 1/8 in, collet S2): a drill
    // cuts only the hole its own diameter, and `drill` refuses a bit that does not match.
    let (mut s, _) = drilled_job(json!({"tools": [{"number": 2, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]}));
    let view = job(&mut s);
    let tool = &view["job"]["tools"][0];
    assert!(near(tool["feed"].as_f64().unwrap(), 120.0, 1e-9), "a drill feeds at its plunge: {tool}");
    assert!(tool["notes"].as_array().is_some_and(|n| n.iter().any(|s| s.as_str().unwrap_or("").contains("plunge rate"))), "and says so: {tool}");
    assert_eq!(tool["type_name"], "drill");
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "peck": 1.0, "tool": 2}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["op"], "drill");
    assert_eq!(op["holes"], "1 × Ø4 mm", "one hole, the plate's own: {op}");
    assert_eq!(op["slot"], 2);
    assert!(op["segments"].as_u64().unwrap() > 1, "a pecked drill moves more than once: {op}");
}

#[test]
fn a_drill_refuses_to_cut_sideways() {
    // A drill only plunges: a pocket moves it sideways through material its flutes cannot clear.
    let (mut s, _) = drilled_job(json!({"tools": [{"number": 1, "kind": "drill", "diameter": 3.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    assert!(why.contains("a drill only plunges"), "{why}");
    assert!(why.contains("`drill` and nothing else"), "{why}");
}

#[test]
fn peck_is_a_drills_own_and_is_refused_elsewhere() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "peck": 1.0}));
    assert!(why.contains("only `drill` takes `peck`"), "{why}");
}

// ---------------------------------------------------------------- the setup sheet

#[test]
fn the_setup_sheet_lists_the_rack_and_the_run_order() {
    let (mut s, _) = drilled_job(json!({
        "name": "end cap",
        "tools": [
            {"number": 1, "library": "ball-endmills/makera-metal-1-3mm", "material": "Aluminum"},
            {"number": 2, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}
        ]
    }));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 1, "id": "rough"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "peck": 1.0, "tool": 2, "id": "holes"}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert_eq!(sheet["sheet"]["job"], "end cap");
    assert_eq!(sheet["format"], "text");
    assert_eq!(sheet["bytes"], 0, "no path, no file");
    let tools = sheet["sheet"]["tools"].as_array().expect("tools");
    assert_eq!(tools.len(), 2);
    assert_eq!(tools[0]["slot"], 1);
    assert_eq!(tools[0]["kind"], "ball");
    assert_eq!(tools[0]["library"], "ball-endmills/makera-metal-1-3mm");
    assert_eq!(tools[0]["material"], "Aluminum");
    assert_eq!(tools[0]["collet"], 2);
    assert_eq!(tools[1]["slot"], 2);
    assert_eq!(tools[1]["kind"], "drill");
    let ops = sheet["sheet"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 2);
    assert_eq!(ops[0]["id"], "rough", "the run order, not the id order");
    assert_eq!(ops[0]["order"], 1);
    assert_eq!(ops[0]["slot"], 1);
    assert_eq!(ops[1]["id"], "holes");
    assert_eq!(ops[1]["slot"], 2);
    assert_eq!(ops[1]["holes"], "1 × Ø4 mm");
    // The blank, the part and the origin are on it, because an operator needs them.
    let stock = sheet["sheet"]["stock"].as_array().expect("stock");
    assert!(stock[0].as_f64().unwrap() > 40.0 && stock[1].as_f64().unwrap() > 30.0, "{stock:?}");
    assert!(near(stock[2].as_f64().unwrap(), 6.5, 1e-9), "half a millimetre over the part: {stock:?}");
    // The work origin is on it, in the blank's own frame: the operator measures from the blank's
    // front-left corner with a rule, not from the CAM frame's top centre — and the sentence states
    // the sign convention and the span of numbers every coordinate obeys.
    let origin_line = sheet["sheet"]["origin"].as_str().unwrap_or_default();
    assert!(origin_line.contains("front-left corner"), "the sheet says where zero is: {origin_line}");
    assert!(origin_line.contains("every X word is +") && origin_line.contains("every Y word is +"), "{origin_line}");
    assert!(origin_line.contains("… 0.00 mm"), "the span ends at the zero: {origin_line}");
    assert!(origin_line.contains("on its top face") || origin_line.contains("top face"), "{origin_line}");
    // And the text rendering carries the same things in columns.
    let text = sheet["text"].as_array().expect("text lines").iter().map(|l| l.as_str().unwrap_or("")).collect::<Vec<_>>().join("\n");
    assert!(text.contains("SETUP SHEET"), "{text}");
    assert!(text.contains("TOOLS"), "{text}");
    assert!(text.contains("OPERATIONS"), "{text}");
    assert!(text.contains("rough") && text.contains("holes"), "{text}");
    assert!(text.contains("S2"), "the collet is printed, not implied: {text}");
}

/// **The TOOLS block is the rack's preset table, it says so, and where the program commands
/// another figure the row shows the program's.**
///
/// The defect this pins: the block printed the rack's preset under a column headed `RPM` while
/// every operation of that tool ran something else, with nothing on the page saying which was
/// which. An operator dialled the top table and the program overrode them at the first `M3`. This
/// is the same failure class as the post banner quoting the cutter's rack rpm instead of the
/// operation's `M3 S`, in the document a person carries to the machine.
#[test]
fn the_setup_sheet_tools_block_says_it_is_a_preset_and_headlines_the_figure_the_program_runs() {
    let dir = scratch("sheet-preset");
    let (mut s, _) = drilled_job(json!({
        "name": "cap",
        "tools": [{"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 7338, "feed": 627, "plunge": 504}]
    }));
    // Two operations on the one cutter, at a set the rack preset does not carry: the program
    // overrides the rack, which is the job the sheet let slip.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 3.0, "tool": 1, "id": "floor", "rpm": 2134, "feed": 537, "plunge": 663}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 1.0, "tool": 1, "id": "ledge", "rpm": 2160, "feed": 541, "plunge": 665}),
    );
    let sheet = run(&mut s, "cam.setup.sheet", json!({"format": "text"}));

    // The content model carries the program's own figures, so a reader of the JSON cannot take
    // the preset row for what runs either.
    let tool = &sheet["sheet"]["tools"][0];
    assert_eq!(tool["rpm"].as_f64(), Some(7338.0), "the preset row is still the preset: {tool}");
    let program = &tool["program"];
    assert_eq!(program["rpm"], "2134–2160", "the span the operations command: {program}");
    assert_eq!(program["feed"], "537–541");
    assert_eq!(program["plunge"], "663–665");
    assert_eq!(program["operations"], 2);
    let words = program["words"].as_str().unwrap_or_default();
    assert!(words.contains("7338") && words.contains("2134–2160"), "the note names both: {words}");

    // The text page: the block heads itself a preset table, and the row an operator reads for T1
    // carries the number the program commands — never the preset alone.
    let text = sheet["text"].as_array().expect("text lines").iter().map(|l| l.as_str().unwrap_or("")).collect::<Vec<_>>().join("\n");
    assert!(text.contains("TOOLS · PRESETS"), "the block says what it is: {text}");
    let row = text.lines().find(|l| l.starts_with("T1 ") && l.contains("3.175")).unwrap_or_else(|| panic!("no T1 row: {text}"));
    assert!(row.contains("2134–2160"), "the row headlines the program's rpm: {row}");
    assert!(!row.contains("7338"), "the preset is not the headline: {row}");
    assert!(text.contains("preset"), "and the preset is still named, as a preset: {text}");

    // The printable page says the same three things.
    let html = run(&mut s, "cam.setup.sheet", json!({"path": dir.join("sheet.html").to_string_lossy()}));
    let page = std::fs::read_to_string(html["path"].as_str().unwrap()).expect("the page was written");
    assert!(page.contains("Tool table · presets"), "the heading names it a preset table: {page}");
    assert!(page.contains("2134–2160"), "the page headlines the program's rpm");
    assert!(page.contains("preset 7338") || page.contains("7338"), "the preset is named on the page");

    // A tool whose operations run the preset's own figures says nothing extra: the row is the
    // truth, and a page that repeated it would be noise.
    let (mut plain, _) = drilled_job(json!({
        "name": "cap",
        "tools": [{"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 7020, "feed": 631, "plunge": 550}]
    }));
    run(&mut plain, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 1, "id": "floor"}));
    let sheet = run(&mut plain, "cam.setup.sheet", json!({}));
    assert!(sheet["sheet"]["tools"][0].get("program").is_none(), "no override, no second row: {}", sheet["sheet"]["tools"][0]);
}

#[test]
fn the_setup_sheet_writes_a_printable_page_and_a_text_file() {
    let dir = scratch("sheet");
    let (mut s, _) = drilled_job(json!({
        "name": "end cap",
        "tools": [{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]
    }));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 1}));
    let html = run(&mut s, "cam.setup.sheet", json!({"path": dir.join("sheet.html").to_string_lossy()}));
    assert_eq!(html["format"], "html", "a .html path is a printable page");
    let page = std::fs::read_to_string(html["path"].as_str().unwrap()).expect("the page was written");
    assert!(page.starts_with("<!DOCTYPE html>"), "{}", &page[..40.min(page.len())]);
    assert!(page.contains("<table"), "the tables are real tables");
    assert!(page.contains("end cap"));
    assert!(page.contains("@page"), "print CSS, so it prints as A4");
    assert!(page.contains("Ø4 mm"), "the hole it drills is on the sheet");
    assert!(html["bytes"].as_u64().unwrap() > 2000, "a whole page, not a stub: {}", html["bytes"]);

    let text = run(&mut s, "cam.setup.sheet", json!({"path": dir.join("sheet.txt").to_string_lossy()}));
    assert_eq!(text["format"], "text", "any other extension is the text page");
    let body = std::fs::read_to_string(text["path"].as_str().unwrap()).expect("the text file");
    assert!(body.contains("SETUP SHEET"), "{body}");
}

#[test]
fn the_printable_operations_table_is_a_page_wide_fixed_table_with_its_notes_under_it() {
    // The defect this pins: with the reason and the direction note inside the numeric row and a
    // `nowrap` on that cell, the table rendered 1 543 px wide on a 794 px A4 page (its right third
    // never reached the paper) and every row was ~300 px tall. The layout rule is what fixes it:
    // a fixed table whose columns are percentages of the page, numbers on one row and the
    // sentences on the row under them.
    let dir = scratch("sheet-ops");
    let (mut s, _) = drilled_job(json!({
        "name": "end cap",
        "tools": [
            {"number": 1, "diameter": 6.0, "shank": 6.0, "rpm": 12000, "feed": 500, "plunge": 200},
            {"number": 2, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}
        ]
    }));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 1, "id": "rough"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 2, "id": "holes"}));
    let html = run(&mut s, "cam.setup.sheet", json!({"path": dir.join("sheet.html").to_string_lossy()}));
    let page = std::fs::read_to_string(html["path"].as_str().unwrap()).expect("the page was written");

    assert!(page.contains("table.ops { table-layout: fixed; }"), "the table's width is the page's, not its longest sentence's");
    assert!(page.contains("<table class=\"ops\">"), "the operations table carries the layout rule");
    assert!(!page.contains("class=\"idc\""), "no cell is a 22 mm sliver holding a sentence");
    // The column widths are the page's, and they add up to all of it.
    let cols: Vec<&str> = page.split("<col style=\"width:").skip(1).map(|c| c.split('%').next().unwrap_or("0")).collect();
    assert_eq!(cols.len(), 14, "fourteen columns of numbers: {cols:?}");
    let total: f64 = cols.iter().map(|w| w.parse::<f64>().unwrap_or(0.0)).sum();
    assert!((total - 100.0).abs() < 1e-6, "the columns fill the page exactly: {cols:?}");
    // A cell that cannot break a line holds one word, never a sentence: that was the width defect.
    for cell in page.split("<td class=\"nw\"").skip(1) {
        let body = cell.split("</td>").next().unwrap_or("");
        assert!(!body.contains("tool-note"), "a nowrap cell carries no note: {body}");
    }
    // Every operation has its own note row, with the id and the reason on it.
    assert_eq!(page.matches("<tr class=\"notes\">").count(), 2, "one note row per operation");
    assert_eq!(page.matches("<td colspan=\"14\">").count(), 2, "the note row spans the whole table");
    assert!(
        page.contains("<tr class=\"notes\"><td colspan=\"14\"><b>rough</b>"),
        "{}",
        &page[page.find("rough").unwrap_or(0)..][..120.min(page.len())]
    );
    assert!(page.contains("<tr class=\"notes\"><td colspan=\"14\"><b>holes</b>"));
    // The direction word stays in the numbers row, where an operator scans for it.
    assert_eq!(page.matches("<th>Direction</th>").count(), 1, "one Direction column");
}

#[test]
fn the_setup_sheet_needs_a_job_and_says_how_to_make_one() {
    let mut s = boxed();
    let why = error(&mut s, "cam.setup.sheet", json!({}));
    assert!(why.contains("cam.job.create"), "{why}");
}

#[test]
fn an_operation_reports_the_speed_of_the_tool_it_runs_with() {
    // The program posts each tool's own `M3 S<rpm>` after its `M6`; the view and the setup sheet
    // have to say the same thing, or the sheet an operator reads disagrees with the machine.
    let (mut s, _) = drilled_job(json!({"tools": [
        {"number": 1, "diameter": 6.0, "shank": 6.0, "rpm": 12000, "feed": 500, "plunge": 200},
        {"number": 2, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "feed": 120, "plunge": 120}
    ]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "tool": 1}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 2}));
    let ops = view["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops[0]["cut"]["rpm"], 12000.0, "the 6 mm cutter turns at its own speed");
    assert_eq!(ops[1]["cut"]["rpm"], 9000.0, "the drill turns at the drill's speed, not T1's");
    assert_eq!(ops[1]["cut"]["feed"], 120.0, "and feeds at its own feed");
}

// ---------------------------------------------------------------- drilling: bit to hole, feed, sim

/// A 40 x 30 x 6 plate with one hole `dia` mm across straight through it, and its top face.
fn plate_with_hole(dia: f64) -> (Session, u64) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 6, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [20, 15, -1], "radius": dia / 2.0, "height": 8.0, "body_name": "Bore"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    (s, top)
}

/// The same plate, with a job on its top face and the given tools.
fn drilled_plate(dia: f64, tools: Value) -> (Session, u64) {
    let (mut s, top) = plate_with_hole(dia);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": top}, "tools": tools}));
    (s, top)
}

#[test]
fn a_hole_its_bit_does_not_cut_is_refused_by_name_with_the_nearest_diameters() {
    // A Ø5 hole and three drills that are not Ø5: a drill cuts only the hole its own diameter,
    // so this cannot be drilled with T1 — and it must say so instead of quietly cutting Ø3.175.
    let (mut s, _) = drilled_plate(
        5.0,
        json!([
            {"number": 1, "kind": "drill", "diameter": 3.175, "shank": 3.175, "rpm": 9000, "plunge": 120},
            {"number": 2, "kind": "drill", "diameter": 4.0, "shank": 4.0, "rpm": 9000, "plunge": 120},
            {"number": 3, "kind": "drill", "diameter": 6.0, "shank": 6.0, "rpm": 9000, "plunge": 120}
        ]),
    );
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 1}));
    assert!(why.contains("Ø5 hole"), "the hole is named with its diameter: {why}");
    assert!(why.contains("has no tool"), "and its bit is missing: {why}");
    assert!(why.contains("nearest Ø4 (T2), Ø6 (T3)"), "with the diameters that would fit: {why}");
    assert!(why.contains("Ø3.175"), "and the bit it was pointed at: {why}");
    // The Ø4 and the Ø6 are one step away; a Ø5 bit is not in the library, and nothing invents one.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 2}));
    assert!(why.contains("Ø5 hole"), "{why}");
    assert!(why.contains("nearest Ø6 (T3), Ø3.175 (T1)"), "{why}");
}

#[test]
fn a_hole_the_job_holds_the_bit_for_says_which_pocket_to_plan_it_with() {
    let (mut s, _) = drilled_plate(
        5.0,
        json!([
            {"number": 1, "kind": "drill", "diameter": 3.175, "shank": 3.175, "rpm": 9000, "plunge": 120},
            {"number": 2, "kind": "drill", "diameter": 5.0, "shank": 3.175, "rpm": 9000, "plunge": 120}
        ]),
    );
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 1}));
    assert!(why.contains("T2 is Ø5 and is in this job"), "{why}");
    assert!(why.contains("`tool: 2`"), "it says how to plan it: {why}");
    // And the operation runs on T2, cutting the hole its own size.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "tool": 2}));
    assert_eq!(view["job"]["operations"][0]["holes"], "1 × Ø5 mm", "{view}");
}

// ---------------------------------------------------------------- how the cutter gets in
//
// A hole a hair wider than the bit is the case a straight plunge is worst in: the cutter's whole
// end is buried, the chips have nowhere to go and the flutes rub. The planner used to plunge it
// silently — not because a plunge was the better cut but because the helix it was willing to
// consider needed a circle four tenths of the cutter's radius, and a Ø2.5 hole leaves a Ø2.0 bit a
// quarter of a millimetre. These tests hold the plan and the path to the same answer, and hold a
// plunge to a printed reason.

/// Every feed move of the program, as (from, to) triples in the stock frame.
fn feed_steps(path: &Value) -> Vec<([f64; 3], [f64; 3])> {
    let mut out: Vec<([f64; 3], [f64; 3])> = Vec::new();
    let mut prev: Option<[f64; 3]> = None;
    for m in path["moves"].as_array().expect("moves") {
        let end = m["end"].as_array().expect("an end");
        let end = [end[0].as_f64().unwrap(), end[1].as_f64().unwrap(), end[2].as_f64().unwrap()];
        if m["kind"] == "feed"
            && let Some(p) = prev
        {
            out.push((p, end));
        }
        prev = Some(end);
    }
    out
}

/// The winding of the descent into the holes: **(how many descending feed moves stay at one XY,
/// how long the descending path is, the radius of the circle it winds round or 0)**.
fn descent_shape(path: &Value) -> (usize, f64, f64) {
    let steps = feed_steps(path);
    let mut straight_down = 0;
    let mut length = 0.0;
    let mut points: Vec<(f64, f64)> = Vec::new();
    for (from, to) in steps {
        let dz = to[2] - from[2];
        let dxy = ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2)).sqrt();
        if dz < -1e-6 {
            length += (dxy * dxy + dz * dz).sqrt();
            if dxy < 1e-4 {
                straight_down += 1;
            }
            points.push((to[0], to[1]));
        }
    }
    if points.is_empty() {
        return (straight_down, length, 0.0);
    }
    let n = points.len() as f64;
    let cx = points.iter().map(|p| p.0).sum::<f64>() / n;
    let cy = points.iter().map(|p| p.1).sum::<f64>() / n;
    let r = points.iter().map(|p| ((p.0 - cx).powi(2) + (p.1 - cy).powi(2)).sqrt()).fold(0.0_f64, f64::max);
    (straight_down, length, r)
}

/// A Ø2.5 hole in a 40 x 30 plate, with the job on its top face and one Ø2 mm bit mounted.
fn bored_plate(dia: f64, entry: Option<&str>) -> (Session, u64) {
    let (mut s, top) = plate_with_hole(dia);
    let mut create = json!({
        "face": {"body": "Plate", "index": top},
        "material": "Softwood",
        "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-2-12mm", "material": "Softwood"}]
    });
    if let Some(word) = entry {
        create["entry"] = json!(word);
    }
    run(&mut s, "cam.job.create", create);
    (s, top)
}

#[test]
fn a_hole_a_hair_wider_than_the_bit_is_helixed_into_rather_than_plunged() {
    let (mut s, _) = bored_plate(2.5, None);
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "bore", "depth": 4.0}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["holes"], "1 × Ø2.5 mm", "{op}");
    // The row says how the cutter got in, in numbers and in words.
    let notes = op["notes"].as_array().expect("the row's notes");
    let said = notes.iter().filter_map(Value::as_str).find(|n| n.contains("helixed")).unwrap_or_else(|| {
        panic!("the row does not say it helixed: {notes:?}");
    });
    assert!(said.contains("circle"), "and the circle it wound: {said}");
    assert!(!said.contains("plunged"), "{said}");

    // And the path is that helix: nothing descends straight down, and the descent winds round a
    // circle far smaller than the hole — the only circle a Ø2.5 hole leaves a Ø2.0 bit.
    let path = run(&mut s, "cam.path", json!({"chord": 0.05}));
    let (straight_down, length, radius) = descent_shape(&path);
    assert_eq!(straight_down, 0, "no move descends at one XY: a plunge was planned after all");
    assert!(radius > 0.05 && radius < 0.24, "the descent winds a {radius} mm circle");
    assert!(length > 4.0 * 4.0, "a helix is many times longer than the {length} mm it travelled");
}

#[test]
fn a_job_that_asks_for_a_plunge_gets_one_and_the_row_says_who_asked() {
    let (mut s, _) = bored_plate(2.5, Some("plunge"));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "bore", "depth": 4.0}));
    let notes: Vec<String> = view["job"]["operations"][0]["notes"]
        .as_array()
        .expect("notes")
        .iter()
        .filter_map(Value::as_str)
        .map(str::to_string)
        .collect();
    let said = notes.iter().find(|n| n.contains("plunged")).unwrap_or_else(|| panic!("no plunge sentence: {notes:?}"));
    assert!(
        said.contains("entry: \"plunge\""),
        "the reason a plunge was taken is the operator's own word: {said}"
    );
    // A plunge is a descent at one XY, and that is what the program now contains.
    let path = run(&mut s, "cam.path", json!({"chord": 0.05}));
    let (straight_down, ..) = descent_shape(&path);
    assert!(straight_down >= 1, "an asked-for plunge really plunges");
}

#[test]
fn a_job_set_to_ramp_is_honoured_where_it_fits_and_refused_by_name_where_it_does_not() {
    // A Ø2.5 hole has no run in it for a ramp: the refusal has to name the angle and the wall.
    let (mut s, _) = bored_plate(2.5, None);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "bore", "depth": 4.0, "entry": "ramp"}));
    assert!(why.contains("does not fit as a ramp"), "the operation's own entry was read and refused: {why}");
    assert!(why.contains("45"), "and the refusal names the steepest ramp it would have accepted: {why}");

    // The same preference on a hole with room for one is honoured, and the row says so.
    let (mut s, top) = plate_with_hole(6.0);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "material": "Softwood",
            "entry": "ramp",
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-2-12mm", "material": "Softwood"}]
        }),
    );
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "bore", "depth": 4.0}));
    let notes: Vec<String> = view["job"]["operations"][0]["notes"]
        .as_array()
        .expect("notes")
        .iter()
        .filter_map(Value::as_str)
        .map(str::to_string)
        .collect();
    assert!(
        notes.iter().any(|n| n.contains("ramped")),
        "a Ø6 hole leaves a Ø2 bit 2 mm of wall to slide down: {notes:?}"
    );
}


#[test]
fn a_three_millimetre_flute_cannot_bottom_a_three_point_nine_hole_and_an_eight_millimetre_flute_can() {
    // The operator's own finding on `plan-17-pocket`, reduced to its arithmetic: a Ø2 bit in a
    // Ø2.5 hole has a Ø3.175 shank that cannot enter the hole at all, so the **only** thing that
    // decides how deep it reaches is its cutting length. 3.00 mm of flute leaves 0.90 mm of
    // material standing at 3.90; 8.00 mm of flute bottoms it.
    let (mut s, top) = plate_with_hole(2.5);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "material": "Softwood",
            "tools": [{"number": 1, "kind": "flat", "diameter": 2.0, "shank": 3.175, "flute_length": 3.0,
                       "rpm": 12000, "feed": 450, "plunge": 160, "stepdown": 1.0}]
        }),
    );
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "bore", "depth": 3.9}));
    assert!(why.contains("flute length"), "the refusal names the limit it hit: {why}");
    assert!(why.contains("3.90"), "and the depth that asks more of it: {why}");

    // The same cut, the same hole, with the longer cutter: no refusal, and the row states how it
    // got down.
    let (mut s, top) = plate_with_hole(2.5);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "material": "Softwood",
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-metal-2-8mm", "material": "Softwood"}]
        }),
    );
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "bore", "depth": 3.9}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["holes"], "1 × Ø2.5 mm", "{op}");
    let notes: Vec<String> = op["notes"].as_array().expect("notes").iter().filter_map(Value::as_str).map(str::to_string).collect();
    assert!(notes.iter().any(|n| n.contains("helixed")), "the deeper bit spirals in rather than stabbing: {notes:?}");
}

// ---------------------------------------------------------------- climb and conventional

/// The signed area of the **wall ring** an operation walks at its deepest level, mm².
///
/// Positive is counter-clockwise. This is the number that says which way round the cutter
/// travels, and it is what `climb` means in practice: on an `M3` machine a climb outside profile
/// is CCW (its material is inside the loop, on the left of the travel) and a climb pocket ring is
/// CW (its material is outside it, also on the left). Two `climb` operations with the same sign
/// would be the bug this test exists for: one of them is being cut conventional by accident.
///
/// The largest closed ring at the floor is the one that finishes the wall. A pocket also emits its
/// innermost ring last-to-first and a bore emits its entry helix, and those are small or degenerate;
/// the wall is the big one, so this picks it rather than trusting emission order.
fn wall_ring_area(op: &cam_core::model::Operation) -> f64 {
    let floor = op.min_z();
    let mut rings: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut pts: Vec<(f64, f64)> = Vec::new();
    for seg in &op.segments {
        if !seg.is_cut() {
            continue;
        }
        let to = seg.to();
        if (to[2] - floor).abs() > 1e-6 {
            continue;
        }
        // A ring closes on the point it started from; the point after it starts the next ring (or
        // the link to it), so this measures each ring on its own.
        if pts.len() >= 4 {
            let (x0, y0) = pts[0];
            if (to[0] - x0).hypot(to[1] - y0) <= 1e-3 {
                rings.push(std::mem::take(&mut pts));
                continue;
            }
        }
        pts.push((to[0], to[1]));
    }
    if pts.len() >= 4 {
        rings.push(pts);
    }
    let area = |ring: &[(f64, f64)]| {
        let mut twice = 0.0;
        for i in 0..ring.len() {
            let (x0, y0) = ring[i];
            let (x1, y1) = ring[(i + 1) % ring.len()];
            twice += x0 * y1 - x1 * y0;
        }
        twice / 2.0
    };
    rings.iter().map(|r| area(r)).max_by(|a, b| a.abs().partial_cmp(&b.abs()).expect("two finite areas compare")).unwrap_or(0.0)
}

/// A plate with an outside profile and an opening through it, a job on its top face, and the two
/// operations that decide the direction question: an outside contour round the plate and a pocket
/// cut into the face. `direction` is the operator's override, `None` being the climb default.
fn outside_and_inside(spindle: &str, direction: Option<&str>) -> Session {
    let (mut s, top) = plate_with_hole(8.0);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "spindle": spindle,
            "material": "aluminum_6061",
            "tool_diameter": 3.175,
        }),
    );
    let mut contour = json!({"op": "contour", "depth": 3.0, "side": "outside", "id": "outline"});
    // A plain 10 x 20 pocket, away from the Ø8 opening, so its rings have one wall each and the
    // winding measured below is the pocket's own and not an island's.
    let mut pocket = json!({
        "op": "pocket",
        "depth": 3.0,
        "id": "opening",
        "region": {"polygon": [[-16.0, -10.0], [-6.0, -10.0], [-6.0, 10.0], [-16.0, 10.0]]},
    });
    if let Some(d) = direction {
        contour["direction"] = json!(d);
        pocket["direction"] = json!(d);
    }
    run(&mut s, "cam.toolpath.add", contour);
    run(&mut s, "cam.toolpath.add", pocket);
    s
}

fn operation<'a>(job: &'a crate::cmd::cam::CamJob, id: &str) -> &'a cam_core::model::Operation {
    job.operations
        .iter()
        .find(|o| o.id == id)
        .unwrap_or_else(|| panic!("the job has a `{id}` operation: {:?}", job.operations.iter().map(|o| &o.id).collect::<Vec<_>>()))
}

#[test]
fn an_outside_contour_and_an_inside_pocket_are_both_climb_and_walk_opposite_ways() {
    use cam_core::direction::{CutSense, SpindleRotation};

    let s = outside_and_inside("m3", None);
    let job = s.cam.as_ref().expect("a job");
    let outline = operation(job, "outline");
    let opening = operation(job, "opening");

    for (name, op) in [("outline", outline), ("opening", opening)] {
        let d = op.direction.as_ref().unwrap_or_else(|| panic!("{name} reports what its passes are"));
        assert_eq!(d.sense, CutSense::Climb, "{name} is climb by default: {d:?}");
        assert_eq!(d.spindle, SpindleRotation::Clockwise, "{name} runs on the job's M3: {d:?}");
        assert!(d.climb_passes > 0, "{name}: {d:?}");
        assert_eq!(d.conventional_passes, 0, "{name} has no conventional pass: {d:?}");
        assert!(d.forced.is_empty(), "{name} is not forced anywhere: {d:?}");
    }

    let out = wall_ring_area(outline);
    let inside = wall_ring_area(opening);
    assert!(out < 0.0, "an M3 climb outside profile runs CW (material on right): {out}");
    assert!(inside > 0.0, "an M3 climb pocket ring runs CCW (material on right): {inside}");
    assert!(out.signum() != inside.signum(), "the rings must reverse between an outside profile and a pocket: {out} vs {inside}");
}

#[test]
fn an_m4_job_reverses_both_windings_and_still_calls_them_climb() {
    use cam_core::direction::{CutSense, SpindleRotation};

    let mut s = outside_and_inside("m4", None);
    {
        let job = s.cam.as_ref().expect("a job");
        let outline = operation(job, "outline");
        let opening = operation(job, "opening");
        for (name, op) in [("outline", outline), ("opening", opening)] {
            let d = op.direction.as_ref().unwrap_or_else(|| panic!("{name} reports its direction"));
            assert_eq!(d.sense, CutSense::Climb, "{name} is still climb on M4: {d:?}");
            assert_eq!(d.spindle, SpindleRotation::CounterClockwise, "{name}: {d:?}");
        }
        // M4 turns the spindle CCW so climb wants material on the left: the mirror image of M3.
        assert!(wall_ring_area(outline) > 0.0, "M4 climb outside runs CCW");
        assert!(wall_ring_area(opening) < 0.0, "M4 climb pocket runs CW");
    }

    // The command and the program agree: the job commands M4, and the post writes it.
    let dir = scratch("climb-m4");
    let nc = dir.join("m4.nc");
    run(&mut s, "cam.gcode.export", json!({"path": nc.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(&nc).expect("the program was written");
    assert!(text.contains("M4 S"), "the program commands the rotation the passes were walked for: {}", &text[..text.len().min(400)]);

    // And the setup sheet says it per operation: `direction: climb · M4`.
    let sheet = dir.join("sheet.txt");
    run(&mut s, "cam.setup.sheet", json!({"path": sheet.to_string_lossy()}));
    let body = std::fs::read_to_string(&sheet).expect("the sheet was written");
    assert!(body.contains("direction: climb · M4"), "the sheet names the spindle with the direction: {body}");
}

#[test]
fn asking_for_conventional_flips_the_same_passes_and_says_so() {
    use cam_core::direction::CutSense;

    let s = outside_and_inside("m3", Some("conventional"));
    let job = s.cam.as_ref().expect("a job");
    let outline = operation(job, "outline");
    let opening = operation(job, "opening");
    for (name, op) in [("outline", outline), ("opening", opening)] {
        let d = op.direction.as_ref().unwrap_or_else(|| panic!("{name} reports its direction"));
        assert_eq!(d.sense, CutSense::Conventional, "{name} honours the override: {d:?}");
        assert_eq!(d.label(), "conventional", "{name}");
    }
    // Conventional is the mirror of climb: the same features, the other winding.
    assert!(wall_ring_area(outline) > 0.0, "M3 conventional outside profile runs CCW");
    assert!(wall_ring_area(opening) < 0.0, "M3 conventional pocket ring runs CW");
}

#[test]
fn a_zig_zag_face_says_mixed_by_name_on_the_operation_and_the_sheet() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let op = view["job"]["operations"][0].clone();
    assert_eq!(op["direction"], "mixed (forced at pass 2)", "a raster cannot be all climb: {op}");
    assert_eq!(op["spindle"], "M3", "{op}");
    let notes = op["direction_forced"].as_array().expect("the forced pass is named");
    assert_eq!(notes.len(), 1, "{op}");
    assert!(notes[0].as_str().unwrap_or_default().contains("zig-zag"), "and says why: {op}");

    let dir = scratch("face-mixed");
    let sheet = dir.join("sheet.txt");
    run(&mut s, "cam.setup.sheet", json!({"path": sheet.to_string_lossy()}));
    let body = std::fs::read_to_string(&sheet).expect("the sheet was written");
    assert!(body.contains("mixed (forced at pass 2)"), "the sheet prints the name, not a silent mix: {body}");
}

#[test]
fn a_chipload_is_derived_into_millimetres_per_minute_by_the_formula() {
    // feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]: 9000 × 0.02 = 180, with no
    // pre-converted constant anywhere. A drill's only cutting motion is its plunge, so its
    // plunge rate is the derived feed too.
    let (mut s, _) = drilled_plate(4.0, json!([{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "feed_per_rev": 0.02}]));
    let view = job(&mut s);
    let tool = &view["job"]["tools"][0];
    assert!(near(tool["feed"].as_f64().unwrap(), 180.0, 1e-9), "the feed is derived, not typed: {tool}");
    assert_eq!(tool["plunge"], 180.0, "and it is the drill's plunge, because a drill only plunges");
    let notes = tool["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(
        notes.contains("rpm × feed_per_rev = 9000 × 0.0200 = 180.0 mm/min"),
        "the note carries the formula, so the number is not a magic constant: {notes}"
    );
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "peck": 1.0}));
    assert_eq!(view["job"]["operations"][0]["cut"]["feed"], 180.0, "{view}");
    assert_eq!(view["job"]["operations"][0]["cut"]["plunge"], 180.0, "{view}");
}

#[test]
fn a_chipload_that_is_not_a_rate_is_refused_naming_the_field() {
    let (mut s, top) = plate_with_hole(4.0);
    let why = error(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tools": [{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "feed_per_rev": 0.0}]}),
    );
    assert!(why.contains("feed_per_rev"), "{why}");
    assert!(why.contains("positive"), "{why}");
}

#[test]
fn a_drill_past_the_z_travel_or_the_stock_is_refused_with_the_profile_field() {
    let (mut s, _) = drilled_plate(4.0, json!([{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]));
    // 140 mm is past the firmware's 135 mm soft limit, and past the 6 mm blank before that.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 140.0}));
    assert!(why.contains("envelope.z_check"), "the machine's own field: {why}");
    assert!(why.contains("135"), "and the number it broke: {why}");
    // 8 mm is inside the travel but below the blank's bottom, which is 6.5 mm with the facing allowance.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0}));
    assert!(why.contains("stock.size[2]"), "the blank's own field: {why}");
}

#[test]
fn an_eight_millimetre_shank_is_accepted_with_the_collet_the_firmware_drops() {
    // Community 2.2.0c silently drops an `S6` collet change, so an 8 mm shank is a drill the job
    // may hold but a change it cannot make: accepted, with no collet index and a loud note.
    let (mut s, top) = drilled_plate(4.0, json!([{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 8.0, "rpm": 9000, "plunge": 120}]));
    let view = job(&mut s);
    let tool = &view["job"]["tools"][0];
    assert_eq!(tool["collet"], Value::Null, "S6 cannot be commanded: {tool}");
    let notes = tool["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("S6"), "{notes}");
    // Past 8 mm no collet holds it, and the refusal names the profile's field.
    let why = error(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tools": [{"number": 1, "kind": "drill", "diameter": 9.0, "shank": 9.0}]}),
    );
    assert!(why.contains("spindle.max_shank_dia"), "{why}");
}

#[test]
fn the_posted_drill_program_is_explicit_peck_moves_and_no_canned_cycle() {
    // G73/G81/G82/G83 are not handled by either Carvera controller: `Robot` picks a motion mode
    // only for G0-G3 and silently forgets the rest. The program must therefore carry the pecks
    // itself, and never a cycle the controller would ignore without a word.
    let (mut s, _) = drilled_plate(4.0, json!([{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "peck": 1.0}));
    let path = scratch("drill-pin").join("drill.nc");
    // A drilling job does not face the plate it drills: the check refuses it for the material still
    // standing over the part, and this test is about the peck words, so it forces.
    let out = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(path).expect("the program was written");
    for banned in ["G73", "G81", "G82", "G83"] {
        assert!(!text.contains(banned), "the program must not carry a canned cycle the controller ignores: found {banned}\n{text}");
    }
    // Six one-millimetre pecks to a 6 mm floor, as G1 moves down the same X/Y.
    let pecks: Vec<&str> = text.lines().filter(|l| l.trim_start().starts_with("G1") && l.contains(" Z-")).collect();
    assert!(pecks.len() >= 6, "the pecks are in the program, not left to the controller: {pecks:?}");
    assert!(text.contains("Z-6"), "{text}");
    assert!(out["bytes"].as_u64().unwrap_or(0) > 0);
}

#[test]
fn a_drilled_hole_is_in_the_simulated_stock() {
    // The failure this guards against: a hole in the G-code only. The field must be cut where the
    // bit went, to the bit's radius and the hole's depth, and the stock around it must stand.
    let (mut s, _) = drilled_plate(4.0, json!([{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "peck": 1.0}));
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
    let state = run(&mut s, "cam.sim.run", json!({}));
    assert!(near(state["min_z"].as_f64().unwrap(), -6.0, 0.01), "the sim reached the hole floor: {state}");
    assert!(state["removed_pct"].as_f64().unwrap() > 0.0, "material came off: {state}");
    // Only the cells at the hole floor: 5 mm deep and deeper is the hole and nothing else.
    let field = run(&mut s, "cam.sim.field", json!({"z_min": 5.0, "stride": 1}));
    let samples = field["samples"].as_array().expect("samples");
    assert!(!samples.is_empty(), "the hole is in the field: {field}");
    assert!(near(field["deepest"].as_f64().unwrap(), 6.0, 0.01), "{field}");
    let mut at_centre = false;
    for sm in samples {
        let at = sm["at"].as_array().expect("at");
        let (x, y) = (at[0].as_f64().unwrap(), at[1].as_f64().unwrap());
        let r = (x * x + y * y).sqrt();
        let depth = sm["depth"].as_f64().unwrap();
        // The hole is centred on the stock frame's origin (the plate is centred on the blank).
        assert!(r <= 2.5, "a cell {r:.2} mm from the hole centre cannot be this deep: {sm} in {field}");
        assert!(near(depth, 6.0, 0.02), "the hole has a floor at 6 mm, not a spike: {sm}");
        if r <= 0.5 {
            at_centre = true;
        }
    }
    assert!(at_centre, "the middle of the hole is cut, not only its rim: {field}");
    // And the cells the bit never reached are still stock: the field's cut box is the hole's own.
    let cut = &field["cut"];
    for key in ["min", "max"] {
        let c = cut[key].as_array().expect("cut box");
        assert!(c[0].as_f64().unwrap().abs() <= 2.6 && c[1].as_f64().unwrap().abs() <= 2.6, "the cut is the hole: {cut}");
    }
}

#[test]
fn the_drill_jobs_pinned_simulation_is_unmoved() {
    // The second pinned expectation beside the demo job's: this one is a drilled plate, and it
    // pins the *simulated stock* — the field a hole has to appear in — not only the program.
    let (mut s, _) = drilled_plate(4.0, json!([{"number": 1, "kind": "drill", "diameter": 4.0, "shank": 3.175, "rpm": 9000, "plunge": 120}]));
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "peck": 1.0}));
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
    let state = run(&mut s, "cam.sim.run", json!({}));
    let field = run(&mut s, "cam.sim.field", json!({}));
    // Structural facts first, so the pin below guards a hole and not a number nobody read.
    assert!(near(state["min_z"].as_f64().unwrap(), -6.0, 0.01), "{state}");
    assert!(near(field["deepest"].as_f64().unwrap(), 6.0, 0.01), "{field}");
    eprintln!(
        "DRILL PIN: checksum={} moves={} cut_moves={} min_z={} removed_pct={} cut_cells={}",
        field["checksum"], state["moves"], state["cut_moves"], state["min_z"], field["removed_pct"], field["cut_cells"]
    );
    // Pinned on 2026-11-03 against this plate, a Ø4 bit, a 6 mm floor and 1 mm pecks at a 0.2 mm
    // cell: the numbers the structural checks above and in `a_drilled_hole_is_in_the_simulated_stock`
    // agree with. This is the second pinned expectation beside the demo job's, which is unmoved.
    assert_eq!(field["checksum"], "efffe42b8b580e12", "the drill job's simulation pin");
    assert_eq!(state["moves"], 15, "moves pin");
    assert_eq!(state["cut_moves"], 12, "cut moves pin");
    assert_eq!(state["min_z"], -6.0, "the hole floor pin");
    assert_eq!(field["cut_cells"], 316, "the cells the bit cut");
    assert!((field["removed_pct"].as_f64().unwrap() - 0.7333374590011758).abs() < 1e-9, "removed share pin: {}", field["removed_pct"]);
    assert!((field["cut"]["max"][0].as_f64().unwrap() - 1.8989491150442461).abs() < 1e-9, "the cut is the bit's radius: {}", field["cut"]["max"][0]);
}
// ---------------------------------------------------------------- editing the rack

/// A job whose rack can be edited: a 100 x 60 x 10 box, three pockets, and one pocket operation on
/// the third — so a rack that drops T3 has an operation to strand.
fn rack_job() -> Session {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000},
            {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000},
            {"number": 3, "diameter": 4.0, "shank": 4.0, "rpm": 8000},
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "tool": 3}));
    s
}

/// Post the job to a scratch file and hand back its path.
///
/// The post is **forced**: these fixtures plan the depth the test is about (a 3.5 mm pocket on a
/// part whose pocket floor is 3 mm down, an air cut of a program that would gouge) rather than a
/// depth the check passes, so `cam.verify` refuses several of them — rightly. What these tests
/// assert is the post's own output, and the gate's refusals and overrides have their own tests
/// (`a_program_four_tenths_too_deep_…`, `forcing_past_a_gouge_…`). Forcing a program the check
/// passes is a no-op, and the override note it writes is the same in every program it touches, so
/// the byte-for-byte comparisons here are unaffected.
fn exported(s: &mut Session, name: &str) -> std::path::PathBuf {
    let path = scratch(name).join("program.nc");
    run(s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    path
}

#[test]
fn setting_the_rack_keeps_the_operations_and_replans_them_on_the_new_cutters() {
    let mut s = rack_job();
    let before = job(&mut s);
    assert_eq!(before["job"]["operations"][0]["slot"], 3);
    let view = run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000},
            {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000},
            {"number": 3, "diameter": 4.0, "shank": 4.0, "rpm": 7300, "feed": 300.0, "plunge": 90.0, "stepdown": 1.5, "stepover": 2.0},
        ]}),
    );
    let view = view["job"].clone();
    assert_eq!(view["operations"].as_array().map(Vec::len), Some(1), "the operation survived the edit: {view}");
    assert_eq!(view["operations"][0]["slot"], 3, "and stayed in its pocket");
    assert_eq!(view["tools"].as_array().map(Vec::len), Some(3));
    assert_eq!(view["tools"][2]["rpm"], 7300.0);
    // The operation runs at its tool's numbers, which is what the re-posted program cuts at.
    assert_eq!(view["operations"][0]["cut"]["rpm"], 7300.0, "{}", view["operations"][0]);
    assert!(near(view["operations"][0]["cut"]["feed"].as_f64().unwrap(), 300.0, 1e-9));
    assert!(near(view["operations"][0]["cut"]["stepdown"].as_f64().unwrap(), 1.5, 1e-9));
}

#[test]
fn the_rack_can_gain_a_pocket_without_touching_the_operations() {
    let mut s = rack_job();
    let view = run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000},
            {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000},
            {"number": 3, "diameter": 4.0, "shank": 4.0, "rpm": 8000},
            {"number": 4, "library": "drill-bits/0-2-3-5mm-drill", "material": "Aluminum"},
        ]}),
    );
    let view = view["job"].clone();
    assert_eq!(view["tools"].as_array().map(Vec::len), Some(4), "{view}");
    assert_eq!(view["tools"][3]["slot"], 4);
    assert_eq!(view["tools"][3]["name"], "0.2*3.5mm Drill", "the library names the new pocket");
    assert_eq!(view["operations"][0]["slot"], 3, "the operation did not move: {view}");
}

#[test]
fn a_rack_that_strands_an_operation_is_refused_and_changes_nothing() {
    let mut s = rack_job();
    let before = json!(job(&mut s));
    let why = error(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175},
            {"number": 2, "diameter": 6.0, "shank": 6.0},
        ]}),
    );
    assert!(why.contains("`pocket-1` runs on T3"), "it names the stranded operation and its pocket: {why}");
    assert!(why.contains("it holds T1 and T2"), "and the ones the rack does hold: {why}");
    assert!(why.contains("cam.toolpath.set"), "and the edit that settles it: {why}");
    assert_eq!(json!(job(&mut s)), before, "a refused rack leaves the job exactly as it was");
}

#[test]
fn a_rack_of_seven_pockets_is_refused_through_the_edit_path_too() {
    let mut s = rack_job();
    let tools: Vec<Value> = (1..=7).map(|n| json!({"number": n, "diameter": 3.175, "shank": 3.175})).collect();
    let why = error(&mut s, "cam.tools.set", json!({"tools": tools}));
    assert!(why.contains("atc.slots"), "names the profile field: {why}");
    assert!(why.contains("6 ATC pockets"), "and what the machine has: {why}");
}

#[test]
fn two_tools_in_one_pocket_are_refused_through_the_edit_path_too() {
    let mut s = rack_job();
    let why = error(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175},
            {"number": 2, "diameter": 6.0, "shank": 6.0},
            {"number": 2, "diameter": 4.0, "shank": 4.0},
        ]}),
    );
    assert!(why.contains("T2 is already tools[1]'s slot"), "{why}");
}

#[test]
fn an_eight_millimetre_shank_is_accepted_by_an_edit_with_the_dropped_collet_note() {
    let mut s = rack_job();
    let view = run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175},
            {"number": 2, "diameter": 6.0, "shank": 8.0, "rpm": 7000, "feed": 300.0, "plunge": 80.0, "stepdown": 1.0, "stepover": 2.0},
            {"number": 3, "diameter": 4.0, "shank": 4.0},
        ]}),
    );
    let tool = &view["job"]["tools"][1];
    assert!(tool["collet"].is_null(), "S6 is dropped by the firmware, so there is no collet: {tool}");
    assert!(tool["notes"].as_array().is_some_and(|n| n.iter().any(|s| s.as_str().unwrap_or("").contains("S6"))), "and the panel is told why: {tool}");
}

#[test]
fn retooling_an_operation_moves_it_to_another_pocket_and_the_program_changes_tool_there() {
    let mut s = rack_job();
    let before = std::fs::read_to_string(exported(&mut s, "retool-before")).expect("a program");
    let view = run(&mut s, "cam.toolpath.set", json!({"index": 0, "tool": 2}));
    assert_eq!(view["job"]["operations"][0]["slot"], 2, "{view}");
    assert_eq!(view["job"]["operations"][0]["tool"], "T2");
    // The operation's own depth is untouched: re-tooling is a cutter change, not a new operation.
    assert!(near(view["job"]["operations"][0]["min_z"].as_f64().unwrap(), -3.0, 0.5), "{view}");
    let after = std::fs::read_to_string(exported(&mut s, "retool-after")).expect("a program");
    assert!(!before.contains("M6 T2"), "the first program changed no tool: {before:.80}");
    assert!(after.contains("M6 T2"), "the re-tooled one changes to T2: {after:.200}");
}

#[test]
fn a_drill_cannot_be_retooled_into_an_operation_that_cuts_sideways() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175},
            {"number": 2, "kind": "drill", "diameter": 3.0, "shank": 3.175, "rpm": 9000, "plunge": 120},
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0}));
    let why = error(&mut s, "cam.toolpath.set", json!({"index": 0, "tool": 2}));
    assert!(why.contains("a drill only plunges"), "{why}");
    // And the refused edit left the operation on T1, where it was.
    assert_eq!(job(&mut s)["job"]["operations"][0]["slot"], 1);
}

#[test]
fn a_single_tool_job_re_set_to_the_same_tool_posts_the_same_program() {
    // The rack command is an edit path a single-tool job must survive byte for byte: the panel
    // posts the rack on every committed field, including the first one.
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tool_diameter": 3.175, "flutes": 1, "rpm": 9000, "feed": 889.0, "plunge": 381.0, "stepdown": 1.016, "stepover": 1.27}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 6.35}));
    let before = std::fs::read_to_string(exported(&mut s, "same-before")).expect("a program");
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                          "feed": 889.0, "plunge": 381.0, "stepdown": 1.016, "stepover": 1.27}]}),
    );
    let after = std::fs::read_to_string(exported(&mut s, "same-after")).expect("a program");
    // The rack command itself moves the document's revision, which the identity block states; the
    // program under it must not move at all.
    assert_eq!(program_body(&before), program_body(&after), "a single-tool rack edit changed the program");
}

#[test]
fn a_rack_edit_that_changes_a_speed_changes_the_posted_m6_speed() {
    let mut s = rack_job();
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000},
            {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000},
            {"number": 3, "diameter": 4.0, "shank": 4.0, "rpm": 6500, "feed": 250.0, "plunge": 80.0, "stepdown": 1.0, "stepover": 2.0},
        ]}),
    );
    let program = std::fs::read_to_string(exported(&mut s, "speed")).expect("a program");
    assert!(program.contains("M6 T3"), "{program:.300}");
    let after_m6 = program.split("M6 T3").nth(1).unwrap_or_default();
    assert!(after_m6[..after_m6.len().min(200)].contains("S6500"), "the edited speed is posted after its tool change: {after_m6:.200}");
}

// ------------------------------------------- the cutter the simulation draws: its real shape

/// A number in a JSON value, so an assertion says what it got rather than failing on an Option.
fn number_of(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("expected a number, got {v}"))
}

/// The findings of one kind in a `cam.verify` reply, in the order the check ranked them.
fn findings_of_kind<'a>(check: &'a Value, kind: &str) -> Vec<&'a Value> {
    check["findings"].as_array().map(|all| all.iter().filter(|f| f["kind"] == kind).collect()).unwrap_or_default()
}

/// The library describes a cutter's shape as well as its cutting numbers, and the job has to
/// carry it: a simulation that invents a flute length is drawing a plausible bit, not this job's.
/// The 3.175 mm O-flute is 17 mm of flute in a 38 mm tool; the chamfer bit is a 90° cone truncated
/// at 0.1 mm; the drill's pack entry publishes **no** tip angle, and none is invented here.
#[test]
fn a_library_tools_shape_reaches_the_job_so_the_simulation_can_draw_it() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
            {"number": 2, "library": "other-tools/chamfering-bit-1-8-shank"},
            {"number": 3, "library": "drill-bits/3-175-12mm-drill"},
        ]}),
    );
    let view = job(&mut s);
    let tools = view["job"]["tools"].as_array().expect("the job holds its tools");

    let o_flute = &tools[0];
    assert_eq!(o_flute["diameter"], 3.175, "{o_flute}");
    assert_eq!(number_of(&o_flute["flute_length"]), 17.0, "17 mm of flute: {o_flute}");
    assert_eq!(number_of(&o_flute["overall_length"]), 38.0, "in a 38 mm tool: {o_flute}");
    assert_eq!(o_flute["shape"], "flat", "a flat bottom, not a kind guessed from the planner: {o_flute}");

    let chamfer = &tools[1];
    assert_eq!(chamfer["shape"], "chamfer", "{chamfer}");
    assert_eq!(number_of(&chamfer["tip_angle"]), 90.0, "a 90° point: {chamfer}");
    assert_eq!(number_of(&chamfer["tip_diameter"]), 0.1, "truncated at 0.1 mm: {chamfer}");
    assert_eq!(number_of(&chamfer["flute_length"]), 3.0, "{chamfer}");
    assert_eq!(number_of(&chamfer["overall_length"]), 38.0, "{chamfer}");

    let drill = &tools[2];
    assert_eq!(drill["shape"], "drill", "{drill}");
    assert!(drill.get("tip_angle").is_none(), "the library publishes no drill angle, so the job invents none: {drill}");
    assert_eq!(number_of(&drill["flute_length"]), 12.0, "{drill}");
    assert_eq!(number_of(&drill["overall_length"]), 38.0, "{drill}");

    // A job that states no lengths carries none: the drawing is told which fields are missing
    // rather than handed the planner's own default as though it were the tool's.
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tool_diameter": 3.175, "flutes": 1, "rpm": 9000}));
    let bare = job(&mut s);
    assert!(bare["job"]["tool"].get("flute_length").is_none(), "a job with no flute length states none: {}", bare["job"]["tool"]);
    assert!(bare["job"]["tool"].get("overall_length").is_none(), "{}", bare["job"]["tool"]);
    assert!(bare["job"]["tool"].get("tip_angle").is_none(), "{}", bare["job"]["tool"]);

    // And the single-cutter form can state them, so a job the UI builds without a library entry
    // is not forced to draw a cutter with no lengths at all.
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tool_diameter": 3.175, "flutes": 1, "rpm": 9000, "flute_length": 17.0, "overall_length": 38.0}));
    let stated = job(&mut s);
    assert_eq!(number_of(&stated["job"]["tool"]["flute_length"]), 17.0, "{}", stated["job"]["tool"]);
    assert_eq!(number_of(&stated["job"]["tool"]["overall_length"]), 38.0, "{}", stated["job"]["tool"]);
}

/// A job that states no flute length is planned with cam-core's 12 mm default, and the check sweeps
/// that same cutter: one answer, not a plan at 12 mm over a check that models no shank at all.
///
/// `cam_verify` used to hand `ToolDims` the setup's `None`, so `sections_of` claimed only the holder:
/// the whole neck above the head was outside the assembly, and a pass beside a wall was cleared by a
/// stack that never contained the part that would hit it. The check now uses the planner's own tool
/// and `limits` says the number is the default rather than one off the packet.
#[test]
fn a_job_that_states_no_flute_is_checked_against_the_planner_s_default_not_no_shank() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tool_diameter": 3.175, "flutes": 2, "rpm": 12000}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let check = run(&mut s, "cam.verify", json!({}));
    let clearance = check["clearance"].as_array().expect("clearance").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(
        clearance.contains("the shank above its flutes clears by"),
        "the neck is swept at the height the flutes end: {clearance}"
    );
    assert!(
        !clearance.contains("no flute length"),
        "the shank is no longer reported as unswept on a cutter the plan gave 12 mm of flute: {clearance}"
    );
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(
        limits.contains("states no flute length") && limits.contains("12.0 mm default"),
        "the reply says which number the check measured with: {limits}"
    );
}

/// A rack job changes tools mid-program, so every move has to say which pocket makes it and how
/// wide that cutter is: the simulator draws the tool under the playhead, and the field sweeps each
/// pass at its own radius.
#[test]
fn every_move_carries_the_pocket_and_the_radius_of_the_tool_that_makes_it() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
            {"number": 2, "library": "o-flute-bits/spiral-o-metal-6-25mm-dlc", "material": "Aluminum"},
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 2.0, "tool": 1}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 1.0, "tool": 2}));
    let path = run(&mut s, "cam.path", json!({}));
    let moves = path["moves"].as_array().expect("moves");
    assert!(!moves.is_empty(), "{path}");

    let first_two = moves.iter().position(|m| m["slot"] == 2).expect("a move of the second tool");
    assert!(moves[..first_two].iter().all(|m| m["slot"] == 1), "T1 cuts first, as the program runs");
    assert!(moves[first_two..].iter().all(|m| m["slot"] == 2), "and T2 cuts after it");
    for m in &moves[..first_two] {
        assert!((number_of(&m["radius"]) - 3.175 / 2.0).abs() < 1e-9, "the 3.175 mm cutter sweeps its own radius: {m}");
    }
    for m in &moves[first_two..] {
        assert!((number_of(&m["radius"]) - 3.0).abs() < 1e-9, "and the 6 mm one its own: {m}");
    }
}
// ---------------------------------------------------------------- regions: a part of a face

/// A 60 x 40 x 8 plate with a 20 x 20 pocket 3 mm deep in the middle of its top face, and that top
/// face's index. The face's boundary then chains into two loops — the plate's outline and the
/// pocket's mouth — which is the shape a region is for: one face carrying more than one place to
/// cut.
fn plate_with_pocket() -> (Session, u64) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Plate"}));
    // The pocket's cutter reaches past the top face: a cut that ends exactly on it leaves a
    // coplanar face behind, and the face this test wants is the plate's own top.
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 6, "corner": [20, 10, 5], "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    (s, top)
}

/// The same plate, with a job on that face: a single 3.175 cutter, the numbers the other CAM tests
/// cut with.
fn pocketed_plate() -> (Session, u64) {
    let (mut s, top) = plate_with_pocket();
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tool_diameter": 3.175, "rpm": 9000, "feed": 889, "plunge": 381,
               "stepdown": 1.016, "stepover": 1.27, "material": "aluminum_6061"}),
    );
    (s, top)
}

/// The loops `cam.job` reports, as (ordinal, depth, hole, area, bounds).
fn reported_loops(job: &Value) -> Vec<(u64, u64, bool, f64)> {
    job["job"]["loops"]
        .as_array()
        .expect("the job reports its face's loops")
        .iter()
        .map(|l| {
            (
                l["ordinal"].as_u64().expect("an ordinal"),
                l["depth"].as_u64().expect("a depth"),
                l["hole"].as_bool().expect("whether it is a hole"),
                l["area"].as_f64().expect("an area"),
            )
        })
        .collect()
}

#[test]
fn a_face_reports_the_loops_a_region_names() {
    let (mut s, _) = pocketed_plate();
    let job = job(&mut s);
    let loops = reported_loops(&job);
    assert_eq!(loops.len(), 2, "the outline and the pocket's mouth: {job}");
    let (o1, d1, h1, a1) = loops[0];
    let (o2, d2, h2, a2) = loops[1];
    // Loop 1 is always the face's outline: the shallowest, and the largest.
    assert_eq!((o1, d1, h1), (1, 0, false), "{job}");
    assert!((a1 - 2400.0).abs() < 1.0, "the plate's outline is 60 x 40, not {a1}");
    // Loop 2 is the pocket's mouth: one level in, so a void of the face.
    assert_eq!((o2, d2, h2), (2, 1, true), "{job}");
    assert!((a2 - 400.0).abs() < 1.0, "the pocket's mouth is 20 x 20, not {a2}");
    // And the boundary is reported, not only its size: the viewport draws these points and a click
    // is resolved against them.
    let points = job["job"]["loops"][1]["points"].as_array().expect("the loop's boundary");
    assert!(points.len() >= 4, "{points:?}");
    let bounds = job["job"]["loops"][1]["bounds"].as_array().expect("bounds");
    let (min_x, max_x) = (bounds[0].as_f64().unwrap(), bounds[2].as_f64().unwrap());
    assert!((max_x - min_x - 20.0).abs() < 1e-6, "the mouth is 20 mm across: {bounds:?}");
}

#[test]
fn a_region_on_a_pockets_mouth_cuts_that_pocket_and_leaves_the_face_alone() {
    let (mut s, _) = pocketed_plate();
    let whole = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.5}));
    let narrowed = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let ops = narrowed["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 2);
    // The default: the whole face, said out loud rather than left to be inferred.
    assert_eq!(ops[0]["region"]["kind"], "face", "{narrowed}");
    assert_eq!(ops[0]["region"]["loops"].as_array().map(Vec::len), Some(0));
    // The face's own area is the ring, not the plate: the pocket's mouth is a void of the face, so
    // 60 x 40 less 20 x 20. That is exactly the default the region narrows.
    let face_area = ops[0]["region"]["area"].as_f64().unwrap();
    assert!((face_area - 2000.0).abs() < 1.0, "the face is the ring: {}", ops[0]["region"]);
    // The selection: loop 2, which is the pocket's mouth.
    assert_eq!(ops[1]["region"]["kind"], "loops", "{narrowed}");
    assert_eq!(ops[1]["region"]["loops"], json!([2]));
    let area = ops[1]["region"]["area"].as_f64().unwrap();
    assert!((area - 400.0).abs() < 1.0, "the region is the 20 x 20 mouth, not {area}");
    let b = ops[1]["region"]["bounds"].as_array().unwrap();
    assert!((b[2].as_f64().unwrap() - b[0].as_f64().unwrap() - 20.0).abs() < 1e-6, "{b:?}");
    // The plan differs from the whole-face one in the numbers as well as the picture: the selected
    // area is a fifth of the face, and the cutter that plans it never leaves it (the next test
    // walks the plan against the region).
    let cut = ops[1]["cut_mm"].as_f64().unwrap();
    assert!(cut > 0.0 && cut < ops[0]["cut_mm"].as_f64().unwrap(), "narrow={cut} whole={}", ops[0]["cut_mm"]);
    assert!(whole["job"]["operations"][0]["region"]["kind"].as_str() == Some("face"));
}

#[test]
fn the_cutter_stays_inside_the_region_the_operation_was_given() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let job = s.cam.as_ref().expect("a job");
    let op = job.operations.first().expect("an operation");
    // The region is the mouth's own loop, built from what the job reports, so this is the same area
    // the planner was handed and not a second reading of it.
    let points: Vec<cam_core::geom::P2> = job.loops.loop_at(1).expect("loop 2").iter().copied().collect();
    let area = cam_core::region::Region::new(vec![points]);
    let escape = cam_core::select::cutter_escape(op, &area, job.tool.diameter / 2.0, 5e-3);
    assert!(escape.is_none(), "{escape:?}");
    // And every cutting move is inside the pocket's own box, not only inside the stock.
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for seg in &op.segments {
        let to = seg.to();
        if to[2] < -1e-6 && seg.is_cut() {
            lo = lo.min(to[0]);
            hi = hi.max(to[0]);
        }
    }
    assert!(lo > -10.0 && hi < 10.0, "the 20 mm pocket sits on the stock's centre, not from {lo} to {hi}");
}

#[test]
fn a_region_that_cannot_be_cut_is_refused_by_name() {
    let (mut s, _) = pocketed_plate();
    // A loop that is not there, and the ordinal 0 that is a list index and not a loop number.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"loops": [7]}}));
    assert!(says.contains("has 2 loop(s), so there is no loop 7"), "{says}");
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"loops": [0]}}));
    assert!(says.contains("numbered from 1"), "{says}");
    // A region that names nothing, and one that names both forms at once.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {}}));
    assert!(says.contains("names nothing"), "{says}");
    // The view's word for the whole face is not a fourth form to mix in: `face` beside loops is
    // two answers to one question, and the refusal says which spelling means the whole of it.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"kind": "face", "loops": [2]}}));
    assert!(says.contains("which is the whole face"), "{says}");
    assert!(says.contains("loops"), "{says}");
    let says =
        error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"loops": [2], "polygon": [[0, 0], [5, 0], [5, 5]]}}));
    assert!(says.contains("names more than one"), "{says}");
    // A polygon that is a line, one that crosses itself, and one that is not on the face.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"polygon": [[-25, 5], [-20, 5], [-15, 5]]}}));
    assert!(says.contains("encloses no area"), "{says}");
    let says =
        error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"polygon": [[-25, 5], [-15, 15], [-15, 5], [-25, 15]]}}));
    assert!(says.contains("crosses itself"), "{says}");
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "region": {"polygon": [[30, 0], [40, 0], [40, 5], [30, 5]]}}));
    assert!(says.contains("does not lie on the face"), "{says}");
    // A region on a `face` operation, which skims the whole blank and has no wall to shape.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "face", "region": {"loops": [2]}}));
    assert!(says.contains("takes no `region`"), "{says}");
    // None of the refusals left an operation behind.
    assert!(job(&mut s)["job"]["operations"].as_array().is_some_and(Vec::is_empty));
}

#[test]
fn a_polygon_region_cuts_the_patch_it_encloses() {
    let (mut s, _) = pocketed_plate();
    // A 10 x 10 patch of the face's own material, beside the pocket (which sits on the stock's
    // centre, x -10 to 10): the region is an area of the caller's own, not one of the face's loops.
    let view =
        run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.5, "region": {"polygon": [[-25, 5], [-15, 5], [-15, 15], [-25, 15]]}}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["region"]["kind"], "polygon", "{view}");
    let area = op["region"]["area"].as_f64().unwrap();
    assert!((area - 100.0).abs() < 1e-6, "a 10 x 10 patch is 100 mm², not {area}");
    let b = op["region"]["bounds"].as_array().unwrap();
    assert!((b[2].as_f64().unwrap() + 15.0).abs() < 1e-9 && (b[0].as_f64().unwrap() + 25.0).abs() < 1e-9, "{b:?}");
    // The plan stays in the patch: the cutter is kept inside the region it was given, and the
    // whole-face run is bigger by the rest of the plate.
    let whole = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.5}));
    let whole_cut = whole["job"]["operations"][1]["cut_mm"].as_f64().unwrap();
    assert!(op["cut_mm"].as_f64().unwrap() < whole_cut / 5.0, "patch={} whole={whole_cut}", op["cut_mm"]);
}

#[test]
fn a_region_is_edited_and_cleared_on_an_operation_that_already_exists() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5}));
    assert_eq!(job(&mut s)["job"]["operations"][0]["region"]["kind"], "face");
    let set = run(&mut s, "cam.toolpath.set", json!({"id": "pocket-1", "region": {"loops": [2]}}));
    assert_eq!(set["job"]["operations"][0]["region"]["kind"], "loops");
    assert_eq!(set["job"]["operations"][0]["region"]["loops"], json!([2]));
    // The edit survives a read back: it is the setup that keeps it, not the session's plan.
    let back = job(&mut s);
    assert_eq!(back["job"]["operations"][0]["region"]["loops"], json!([2]));
    // And clearing it puts the operation back on the whole face.
    let cleared = run(&mut s, "cam.toolpath.set", json!({"id": "pocket-1", "clear_region": true}));
    assert_eq!(cleared["job"]["operations"][0]["region"]["kind"], "face");
    // Narrowed again, and put back by handing `set` the region `cam.job` prints for an operation
    // that narrows nothing — the same spelling `cam.toolpath.add` takes, so a view and an edit of
    // one operation speak the same words instead of agreeing by luck.
    run(&mut s, "cam.toolpath.set", json!({"id": "pocket-1", "region": {"loops": [2]}}));
    let whole = run(&mut s, "cam.toolpath.set", json!({"id": "pocket-1", "region": {"kind": "face", "loops": []}}));
    let op = &whole["job"]["operations"][0];
    assert_eq!(op["region"]["kind"], "face", "{whole}");
    assert_eq!(op["region"]["loops"], json!([]), "{whole}");
    assert!((op["region"]["area"].as_f64().unwrap_or(0.0) - 2000.0).abs() < 1.0, "the whole face is the ring: {whole}");
    assert_eq!(op["cut_mm"], cleared["job"]["operations"][0]["cut_mm"], "the face's own plan, not the narrowed one: {whole}");
    // A call that names no edit at all says what it takes.
    let says = error(&mut s, "cam.toolpath.set", json!({"id": "pocket-1"}));
    assert!(says.contains("nothing to set"), "{says}");
    let says = error(&mut s, "cam.toolpath.set", json!({"id": "pocket-1", "region": {"loops": [2]}, "clear_region": true}));
    assert!(says.contains("opposite things"), "{says}");
}

#[test]
fn a_reopened_design_plans_its_regions_again() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let before = job(&mut s)["job"]["operations"][0]["cut_mm"].as_f64().unwrap();
    // Drop the session's plan, as opening a design does, and read it back: the document's setup is
    // what plans it, region included.
    s.cam = None;
    let after = job(&mut s);
    assert_eq!(after["job"]["operations"][0]["region"]["loops"], json!([2]), "{after}");
    assert!((after["job"]["operations"][0]["cut_mm"].as_f64().unwrap() - before).abs() < 1e-9);
}

// ---------------------------------------------------------------- hole filters
/// A 60 x 40 x 6 plate with two holes of different sizes, and its top face: the case the drill card
/// left open, where one face carries two diameters and one bit cannot cut both.
fn plate_with_two_holes() -> (Session, u64) {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 6, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [20, 20, -1], "radius": 1.25, "height": 8.0, "body_name": "Small"}));
    run(&mut s, "solid.cylinder", json!({"base": [40, 20, -1], "radius": 1.7, "height": 8.0, "body_name": "Big"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Small", "Big"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    (s, top)
}

#[test]
fn a_mixed_diameter_face_is_drilled_by_two_operations_each_naming_its_holes() {
    let (mut s, top) = plate_with_two_holes();
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tools": [
            {"number": 1, "kind": "drill", "diameter": 2.5, "shank": 3.175, "rpm": 9000, "plunge": 120},
            {"number": 2, "kind": "drill", "diameter": 3.4, "shank": 3.175, "rpm": 9000, "plunge": 120},
        ]}),
    );
    // Today neither op can run: one bit for the whole face. Naming the diameter is the way out.
    let small = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "tool": 1, "depth": 6.0, "hole_diameter": 2.5}));
    assert_eq!(small["job"]["operations"][0]["holes"], "1 × Ø2.5 mm", "{small}");
    assert_eq!(small["job"]["operations"][0]["hole_diameter"], 2.5);
    let big = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "tool": 2, "depth": 6.0, "hole_diameter": 3.4}));
    let ops = big["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 2);
    assert_eq!(ops[1]["holes"], "1 × Ø3.4 mm", "{big}");
    assert_eq!(ops[1]["slot"], 2);
    // The same set, named by where instead of by how big: the region picks loop 2 — the larger
    // hole, because a face's loops are ordered outline first and then largest first — and the
    // operation that comes back drills exactly that hole.
    let loops = reported_loops(&big);
    assert_eq!(loops.len(), 3, "the outline and two holes: {big}");
    let big_loop = loops.iter().find(|l| (l.3 - std::f64::consts::PI * 1.7 * 1.7).abs() < 0.2).map(|l| l.0).expect("the Ø3.4 hole's loop");
    assert_eq!(big_loop, 2, "the larger hole is loop 2: {loops:?}");
    let by_loop = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "tool": 2, "depth": 6.0, "region": {"loops": [big_loop]}}));
    let op = &by_loop["job"]["operations"][2];
    assert_eq!(op["holes"], "1 × Ø3.4 mm", "{by_loop}");
    // A size the face does not carry is refused with the sizes it does.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "tool": 2, "depth": 6.0, "hole_diameter": 8.0}));
    assert!(says.contains("no hole of this operation is Ø8.000 mm"), "{says}");
    assert!(says.contains("Ø2.500") && says.contains("Ø3.400"), "{says}");
    // And the filter is a drill's, not a pocket's — said on a job whose tool can actually cut
    // sideways, so the refusal is about the filter and not about the bit.
    run(&mut s, "cam.job.create", json!({"tool_diameter": 3.175, "rpm": 9000, "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}));
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "hole_diameter": 2.5}));
    assert!(says.contains("only those two take it"), "{says}");
}

#[test]
fn a_hole_filter_that_matches_nothing_says_which_sizes_the_face_has() {
    let (mut s, top) = plate_with_two_holes();
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tools": [
            {"number": 1, "kind": "drill", "diameter": 2.5, "shank": 3.175, "rpm": 9000, "plunge": 120},
        ]}),
    );
    // A size this face does not carry: nothing to narrow to, and the refusal says which sizes there
    // are so the next call can name one.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "hole_diameter": 1.0}));
    assert!(says.contains("no hole of this operation is Ø1.000 mm"), "{says}");
    assert!(says.contains("Ø2.500") && says.contains("Ø3.400"), "{says}");
    // A size it does carry, under a bit that is not that size, is the tool's refusal — the hole and
    // the sizes that fit, not a silent skip.
    let says = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 6.0, "hole_diameter": 3.4}));
    assert!(says.contains("Ø3.4 hole"), "{says}");
    assert!(says.contains("has no tool"), "{says}");
}

// ---------------------------------------------------------------- the second pinned expectation

/// A checksum of the posted program, in the style of the engine's own (FNV-1a, 64 bit): the
/// simulator's checksum pins the field a region cuts, and this pins the words that would cut it.
fn program_checksum(text: &str) -> String {
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    for b in text.as_bytes() {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{h:016x}")
}

#[test]
fn the_sub_region_jobs_pinned_program_and_simulation_are_unmoved() {
    // The second pinned expectation beside the demo job's (which is a whole-face job and is
    // unmoved): this one is a pocket limited inside a larger face — the operation clears the
    // pocket's 20 x 20 mouth out of the blank, on the same top face the whole-face operation
    // faces. The region is what makes the two different.
    let (mut s, _) = pocketed_plate();
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    assert_eq!(view["job"]["operations"][0]["region"]["loops"], json!([2]));
    let path = exported(&mut s, "region-pin");
    let text = std::fs::read_to_string(&path).expect("the posted program");
    let state = run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.2}));
    let run_state = run(&mut s, "cam.sim.run", json!({}));
    let field = run(&mut s, "cam.sim.field", json!({}));
    eprintln!(
        "REGION PIN: program={} bytes={} lines={} moves={} cut={} min_z={} removed_pct={} reset={} sim={}",
        program_checksum(&text),
        text.len(),
        text.lines().count(),
        run_state["moves"],
        run_state["cut_moves"],
        run_state["min_z"],
        field["removed_pct"],
        state["checksum"],
        field["checksum"]
    );
    // Structural facts first, so the pins below guard a pocket and not a number nobody read.
    assert_eq!(view["job"]["totals"]["min_z"].as_f64().unwrap(), -3.5, "the floor is the pocket's");
    assert!(text.contains("G1 Z-3.5") || text.contains("G1 Z-3.50"), "the program cuts to the pocket floor");
    // Pinned on 2026-11-03 against this plate, a Ø3.175 cutter and a 0.2 mm field. The demo job
    // beside it is the whole-face job whose pins must not move; this is the one that proves a
    // region cuts a pocket and not the face.
    //
    // The two move *counts* below moved by four on 2026-11-06, with the arc linearisation: it drops
    // points that sit 0.0010 mm from the point before them, and those round to the same three
    // decimals, so the posted text — and the checksum and size asserted above — is byte-identical
    // while four planned segments stop existing. The field's own checksum and the stock removed did
    // not move, which is what makes the count a reporting number and not a cut.
    //
    // **The pin went red on 2026-11-21 and no re-record was needed: the defect was fixed instead.**
    // The level-clear reading now takes the ground standing above a row's floor out of its region
    // (`standing_above`), and a later card extended that reading to a pocket whose region is a loop
    // of the face. The mask it subtracts covers the mouth's own rim — a loop of a face stands a
    // wall above the floor by definition — and it is grown by one height-map cell, so this row was
    // withdrawn from every wall of the mouth by that cell and the program left a hairline web
    // standing round it. The motion, the simulated field and the removed share all moved with it;
    // the cut had changed, so this was not a pin to bless. `plan.rs` now clips the standing ground
    // to the loop's interior for a loop-named row (and keeps the loop whole where nothing stands
    // inside it), which restores the program below **byte for byte** — `WANT_PROGRAM`,
    // `WANT_BYTES`, `WANT_LINES`, the configured move and cut counts, and `WANT_SIM` /
    // `WANT_REMOVED` all hold again, which is the proof the movement was the wall and not a cut.
    // `a_loop_named_pocket_is_not_withdrawn_from_its_own_wall` beside this test guards the rule.
    const WANT_PROGRAM: &str = "8ce2b790cec51cf1";
    const WANT_BYTES: usize = 3905;
    const WANT_LINES: usize = 252;
    const WANT_MOVES: u64 = 241;
    const WANT_CUT: u64 = 231;
    const WANT_RESET: &str = "e1906ce3d61e9cb5";
    const WANT_SIM: &str = "b3fdb525d9abeab5";
    const WANT_REMOVED: f64 = 5.562031533933949;
    // The header carries what the check said and where the anchors are, and both are other cards'
    // work in flight; the pin is the program's **motion** — every non-comment line, in order.
    let motion: String = text.lines().filter(|l| !l.trim_start().starts_with('(')).collect::<Vec<_>>().join("\n");
    let got = program_checksum(&motion);
    assert_eq!(got, WANT_PROGRAM, "the posted program's checksum moved");
    assert_eq!(motion.len(), WANT_BYTES, "the posted program's size moved");
    assert_eq!(motion.lines().count(), WANT_LINES, "the posted program's line count moved");
    assert_eq!(run_state["moves"].as_u64(), Some(WANT_MOVES), "{run_state}");
    assert_eq!(run_state["cut_moves"].as_u64(), Some(WANT_CUT), "{run_state}");
    assert_eq!(state["checksum"].as_str(), Some(WANT_RESET), "{state}");
    assert_eq!(field["checksum"].as_str(), Some(WANT_SIM), "{field}");
    assert!((field["removed_pct"].as_f64().unwrap() - WANT_REMOVED).abs() < 1e-12, "{}", field["removed_pct"]);
    // What came off is the pocket's own footprint and nothing else: 20 x 20 out of the blank, and
    // the field's cut box says so.
    let cut = &field["cut"];
    let min = cut["min"].as_array().unwrap();
    let max = cut["max"].as_array().unwrap();
    for v in min.iter().chain(max) {
        assert!(v.as_f64().unwrap().abs() < 10.5, "the cut stays inside the 20 mm mouth: {cut}");
    }
}

/// **A loop-named pocket keeps its own wall.**
///
/// The level-clear reading takes the ground that stands above a row's floor out of its region, so
/// a ring bends round a shelf instead of being laid over it (`standing_above`). A loop of the face
/// stands a wall above the floor by definition — it is the mouth's own rim — and the mask that
/// reading subtracts covers that rim, so once a `region: {loops: […]}` pocket was given the
/// level-clear reading (t_537aa27c) every such pocket was withdrawn one height-map cell from its
/// own wall and left a 0.1 mm web standing all round the mouth. This pins the arithmetic: the
/// leftmost cut of the row is the mouth's wall plus the cutter's radius, not one cell inside it.
#[test]
fn a_loop_named_pocket_is_not_withdrawn_from_its_own_wall() {
    let (mut s, _) = pocketed_plate();
    let radius = 3.175 / 2.0;
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let bounds = view["job"]["operations"][0]["region"]["bounds"].as_array().expect("the region's bounds");
    let mouth = bounds[2].as_f64().unwrap() - bounds[0].as_f64().unwrap();
    let text = std::fs::read_to_string(exported(&mut s, "loop-wall")).expect("the posted program");
    // The leftmost and rightmost X the program **cuts** at (G1 only: a G0 is a rapid)
    let (mut left, mut right) = (f64::INFINITY, f64::NEG_INFINITY);
    for line in text.lines().filter(|l| l.starts_with("G1 ")) {
        if let Some(x) = line.split_whitespace().find_map(|w| w.strip_prefix('X')).and_then(|v| v.parse::<f64>().ok()) {
            left = left.min(x);
            right = right.max(x);
        }
    }
    // In the program's own frame (the stock's, not the part's): the widest ring a pocket of this
    // mouth can cut is the mouth less the cutter on each wall. Anything narrower is material the
    // row left standing along a wall it was asked to cut.
    let wall_to_wall = mouth - 2.0 * radius;
    assert!(
        ((right - left) - wall_to_wall).abs() < 5e-3,
        "the ring spans the {mouth:.3} mm mouth less the cutter at each wall ({wall_to_wall:.3} mm): the program cuts {:.3} to {:.3} = {:.3} mm — a cell of the wall left standing is the defect",
        left,
        right,
        right - left
    );
}

/// **A face-named circular pocket keeps its own circular wall (no 32-lobe rim scallops).**
///
/// The board bracket's center relief (`moat-pocket`, `face: 5`, Ø9.4 mm wall, Ø1.0 mm cutter) is a
/// flat pocket floor bounded by a cylindrical wall. Previously, the one-cell rim-stripping guard in
/// `plan_operation` only ran for `region: {loops: […]}` rows, so a face-named pocket subtracted
/// `standing_above`'s raster mask along its own wall. Because the heightfield's tessellated 32-gon
/// chords protrude inside the exact circle, `standing_above` flagged 32 boundary slivers, and
/// offsetting those pixel bites by the cutter radius turned the outer pass into a 32-lobe flower
/// (~0.10 mm peak-to-peak radial error). Stripping the one-cell wall band for face-named pockets
/// too restores a true circle at `R_wall - R_tool`.
#[test]
fn a_face_named_circular_pocket_is_not_scalloped_by_its_own_wall() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 20, "height": 2, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [15, 10, 1], "radius": 4.7, "height": 5.0, "body_name": "Moat"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Moat"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    let faces = top_faces(&s, 2);
    assert!(faces.len() >= 2, "expected top face and circular pocket floor: {faces:?}");
    let top = faces[0].0;
    let floor = faces[1].0;
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "stock": [40, 30, 2],
            "face_allowance": 0.0,
            "tool_diameter": 1.0,
            "shank": 3.175,
            "rpm": 10500,
            "feed": 400,
            "plunge": 120,
            "stepdown": 0.5,
            "stepover": 0.4,
            "material": "aluminum_6061"
        }),
    );
    run(&mut s, "cam.toolpath.add", json!({"id": "moat", "op": "pocket", "face": floor, "depth": 1.0}));
    let text = std::fs::read_to_string(exported(&mut s, "face-circle-wall")).expect("the posted program");
    let (mut x, mut y, mut z) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut pts: Vec<(f64, f64)> = Vec::new();
    for line in text.lines() {
        let t = line.trim();
        if t.starts_with("G0 ") || t.starts_with("G1 ") {
            let mut moved_xy = false;
            for w in t.split_whitespace() {
                if let Some(v) = w.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                    x = v;
                    moved_xy = true;
                } else if let Some(v) = w.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                    y = v;
                    moved_xy = true;
                } else if let Some(v) = w.strip_prefix('Z').and_then(|s| s.parse::<f64>().ok()) {
                    z = v;
                }
            }
            if t.starts_with("G1 ") && moved_xy && (z - (-1.0)).abs() < 1e-3 {
                pts.push((x, y));
            }
        }
    }
    assert!(pts.len() > 20, "expected floor cutting moves at z=-1.0, got {}", pts.len());
    // Stock is 40x30 with corner origin, part centered -> pocket center is at (20.0, 15.0).
    let (cx, cy) = (20.0_f64, 15.0_f64);
    let outer: Vec<f64> = pts
        .iter()
        .map(|(px, py)| (px - cx).hypot(py - cy))
        .filter(|&r| r > 4.05)
        .collect();
    assert!(outer.len() > 20, "expected outer ring points (>4.05 mm), got {}", outer.len());
    // Trim the lead-in / lead-out transition points at the ends of the outer loop.
    let core = &outer[3..outer.len().saturating_sub(3)];
    let r_min = core.iter().copied().fold(f64::INFINITY, f64::min);
    let r_max = core.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let p2p = r_max - r_min;
    let r_mean = core.iter().sum::<f64>() / core.len() as f64;
    let want_r = 4.7 - 0.5;
    assert!(
        (r_mean - want_r).abs() < 5e-3 && p2p < 1e-2,
        "face-named circular pocket outer ring must be a true circle at R={want_r:.3} mm: got mean={r_mean:.5} [{r_min:.5}..{r_max:.5}] p2p={p2p:.5}"
    );
}

// ---------------------------------------------------------------- cam.verify: the program checked
#[test]
fn a_through_contour_below_a_thin_part_is_not_a_gouge() {
    // The case found on the real E13g part: a plate standing on the blank's floor, released by a
    // contour that must pass below it. The tool's axis is beside the part's wall, 4 mm under its
    // surface — the shape that was reported as a gouge on every move of a correct through contour.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 30, "height": 4, "body_name": "Plate"}));
    let top = top_faces(&s, 1)[0].0;
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": top}, "stock": [40, 40, 30], "part_offset": [0, 0, 25]}));
    // The plate's own top is 1 mm under the blank's, its underside 5 mm under it: a contour to 9 mm
    // is 4 mm clear of the part and has to cut there to free it.
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 9.0, "side": "outside"}));
    let check = run(&mut s, "cam.verify", json!({}));
    assert!(findings_of_kind(&check, "gouge").is_empty(), "a through contour is not a gouge: {check}");
    assert!(check["checked"]["moves"].as_u64().unwrap() > 5, "{check}");
    assert_eq!(check["checked"]["gouge_moves"].as_u64(), Some(0), "{check}");
    // And the one thing the contour genuinely leaves: the 1 mm the blank carries over the plate's
    // top, which this job has no facing pass for. The check says so; it is not a gouge either.
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "{check}");
    let missed = findings_of_kind(&check, "missed_material");
    assert_eq!(missed.len(), 1, "the plate's whole top: {check}");
    assert!((number_of(&missed[0]["into_mm"]) - 1.0).abs() < 1e-6, "one millimetre of skin: {}", missed[0]);
    // The reply says what it did not judge, and the part's silhouette is one of them.
    let limits = check["limits"].as_array().expect("limits");
    assert!(limits.iter().any(|l| l.as_str().is_some_and(|s| s.contains("silhouette"))), "{limits:?}");
}

/// A 30 x 20 x 4 plate with a `flat`-mm-wide, 0.25 mm deep groove in its top, and a job on that
/// top whose only operation contours the outside: the groove is never reached by any pass.
fn grooved_plate(flat: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 30, "width": 20, "height": 4, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": flat, "width": 6, "height": 0.5, "corner": [10, 7, 3.75], "body_name": "Groove"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Groove"], "operation": "cut"}));
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("the plate's top face");
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "stock": [30, 20, 4], "part_offset": [0, 0, 0],
               "tool_diameter": 3.175, "material": "aluminum_6061"}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "side": "outside", "depth": 4.0}));
    s
}

/// **A design groove narrower than the check's cell is not a region nobody cut.**
///
/// The cap's Ø25.3 mm boss carries lettering 0.254 mm deep and 0.295 mm wide. The check's
/// missed-material test excuses a band around a design step only when the step is larger than the
/// cell it sits in (`(t - mine).abs() > step`), so at a 0.40 mm cell every cell inside a stroke
/// read as flat ground and the whole stroke was claimed as material standing 0.25 mm proud —
/// though no cutter smaller than the cell can be said to have missed it, and the same program on
/// the same stock read clean at 0.15 and 0.20 mm. `Target::floors_here` is the measure the
/// module's own sentence names: what may be claimed is material over a surface the design holds
/// flat across a whole cell. A groove wide enough for the cell is still claimed.
#[test]
fn a_design_groove_narrower_than_the_check_cell_is_not_claimed_as_uncut() {
    // 0.30 mm wide: below the 0.40 mm cell. Nothing may be claimed inside it at that cell...
    let mut narrow = grooved_plate(0.3);
    let coarse = run(&mut narrow, "cam.verify", json!({"cell_mm": 0.4, "limit": 60}));
    assert!(
        findings_of_kind(&coarse, "missed_material").is_empty(),
        "a 0.30 mm groove is below a 0.40 mm cell's resolution: {coarse}"
    );
    assert_eq!(coarse["verdict"], "OK", "and the verdict is not MISSED_MATERIAL: {coarse}");
    // ...while the finer cell the same design reads at is clean either way, so the verdict does
    // not depend on which way the grid fell.
    let fine = run(&mut narrow, "cam.verify", json!({"cell_mm": 0.15, "limit": 60}));
    assert_eq!(fine["verdict"], "OK", "the same program at 0.15 mm: {fine}");

    // 3.00 mm wide: seven cells across at 0.40 mm, flat at its middle, and still the region nobody
    // cut. The fix may not excuse a real place.
    let mut wide = grooved_plate(3.0);
    let check = run(&mut wide, "cam.verify", json!({"cell_mm": 0.4, "limit": 60}));
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "a 3 mm groove is a region nothing reached: {check}");
    let missed = findings_of_kind(&check, "missed_material");
    assert_eq!(missed.len(), 1, "one place, the groove: {check}");
    assert_eq!(missed[0]["severity"], "failure", "{check}");
    assert!((number_of(&missed[0]["into_mm"]) - 0.25).abs() < 1e-6, "0.25 mm of floor: {}", missed[0]);
    let x = number_of(&missed[0]["at"][0]);
    assert!((-5.5..-2.0).contains(&x), "inside the groove's x span, not beside it: {}", missed[0]);
}

/// The sub-region job, at `depth`: a pocket on the 20 x 20 mouth of `pocketed_plate`, whose own
/// floor is 3.5 mm below the top of the blank.
fn mouth_pocket(depth: f64) -> Session {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": depth, "region": {"loops": [2]}}));
    s
}

#[test]
fn a_correct_pocket_on_the_parts_own_floor_cuts_nothing_into_the_part() {
    let mut s = mouth_pocket(3.5);
    let check = run(&mut s, "cam.verify", json!({}));
    // The design's pocket floor is 3 mm below the plate's top, and the blank carries 0.5 mm over
    // it: a pocket to 3.5 is exactly the part's own floor, so nothing is cut into the part.
    assert!(findings_of_kind(&check, "gouge").is_empty(), "nothing was cut into the part: {check}");
    assert!(check["checked"]["gouge_moves"].as_u64() == Some(0), "{check}");
    assert!(check["checked"]["gouge_cells"].as_u64() == Some(0), "{check}");
    // What it does leave is real: this job has no facing pass, so the blank's own 0.5 mm is still
    // on the plate's top everywhere the pocket does not reach. The complement check names that
    // rather than calling the program clean — the part would come off the machine 0.5 mm thick.
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "the unfaced skin is material left standing: {check}");
    let missed = findings_of_kind(&check, "missed_material");
    assert_eq!(missed.len(), 1, "the top and the pocket's corner are one place: {check}");
    assert!(
        missed[0]["why"].as_str().is_some_and(|w| w.contains("0.50 mm") || w.contains("up to")),
        "the finding says how far it stands: {}",
        missed[0]["why"]
    );
    assert!(check["checked"]["moves"].as_u64().unwrap() > 100, "the whole plan was walked: {check}");
    assert!(check["checked"]["cells"].as_u64().unwrap() > 10_000, "over the blank's own field: {check}");
    assert!((0.15..0.151).contains(&number_of(&check["checked"]["cell_mm"])), "the simulator's own cell: {check}");
    assert!(check["checked"]["triangles"].as_u64().unwrap() > 10, "the part's own surface was read: {check}");
    assert!(check["checked"]["ms"].as_f64().unwrap() < 5_000.0, "in seconds, not minutes: {check}");
    // The limits are the check's own honesty, and they are always stated.
    let limits = check["limits"].as_array().expect("limits");
    assert!(limits.iter().any(|l| l.as_str().is_some_and(|s| s.contains("fixture"))), "{limits:?}");
    assert!(limits.iter().any(|l| l.as_str().is_some_and(|s| s.contains("flute length"))), "an unstated flute is said, not assumed: {limits:?}");
    assert!(check["unknown"].as_array().is_some_and(Vec::is_empty), "nothing was left unjudged: {check}");
}

#[test]
fn a_pocket_four_tenths_past_the_parts_own_floor_is_a_gouge_at_its_move() {
    let mut s = mouth_pocket(3.9);
    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "GOUGE", "{check}");
    assert!(!check["findings"].as_array().is_some_and(Vec::is_empty), "a gouge names its moves: {check}");
    let f = check["findings"][0].clone();
    assert_eq!(f["kind"], "gouge");
    assert_eq!(f["op"], "pocket-1");
    assert!(f["move"].as_u64().is_some(), "the move is named: {f}");
    assert!((number_of(&f["into_mm"]) - 0.4).abs() < 1e-3, "four tenths into the part's floor: {f}");
    let at = f["at"].as_array().expect("coordinates");
    assert_eq!(at.len(), 3);
    // The coordinates are inside the 20 x 20 mouth, at the depth it cut: the finding is
    // actionable, not "op 3 is bad".
    assert!(at[0].as_f64().unwrap().abs() <= 10.0 && at[1].as_f64().unwrap().abs() <= 10.0, "{at:?}");
    assert!((at[2].as_f64().unwrap() - -3.9).abs() < 1e-6, "at the depth the move cut: {at:?}");
    assert!(f["why"].as_str().is_some_and(|w| w.contains("below the part")), "{}", f["why"]);
    assert!(check["checked"]["gouge_moves"].as_u64().unwrap() > 1, "every move that cut past it is counted: {check}");
    assert!(check["checked"]["gouge_cells"].as_u64().unwrap() > 100, "{check}");
    // Fixing the depth fixes the gouge — and leaves the other finding the job always had: the
    // blank's 0.5 mm is still on the plate's top, because no pass faces it.
    run(&mut s, "cam.toolpath.remove", json!({"index": 0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let fixed = run(&mut s, "cam.verify", json!({}));
    assert!(findings_of_kind(&fixed, "gouge").is_empty(), "the gouge is gone: {fixed}");
    assert_eq!(fixed["verdict"], "MISSED_MATERIAL", "what is left is the skin, not a gouge: {fixed}");
}

#[test]
fn the_same_job_verifies_to_the_same_findings() {
    let mut s = mouth_pocket(3.9);
    let first = run(&mut s, "cam.verify", json!({}));
    let second = run(&mut s, "cam.verify", json!({}));
    assert_eq!(first["verdict"], second["verdict"]);
    assert_eq!(first["findings"], second["findings"], "the same job gives the same findings");
    assert_eq!(first["checked"]["moves"], second["checked"]["moves"]);
    assert_eq!(first["checked"]["gouge_cells"], second["checked"]["gouge_cells"]);
}

/// The gate in front of the post: a program four tenths past the part's own floor is not written
/// at all, and what comes back is the operator's fix — the operation, how deep, and which way —
/// not a verdict.
#[test]
fn a_program_four_tenths_too_deep_does_not_post_and_the_refusal_names_the_operation_and_the_depth() {
    let mut s = mouth_pocket(3.9);
    let path = scratch("verify-gate").join("too-deep.nc");
    let _ = std::fs::remove_file(&path);
    // No `verify` flag, no ceremony: posting runs the check because posting runs the check.
    let why = error(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert!(why.contains("cam.verify"), "{why}");
    assert!(why.contains("GOUGE"), "the verdict leads: {why}");
    assert!(why.contains("pocket-1"), "the operation is named: {why}");
    assert!(why.contains("0.40 mm into the part"), "the depth and which way: {why}");
    assert!(why.contains("move "), "and the move: {why}");
    assert!(!path.exists(), "nothing was written");

    // `verify: false` is not a way round the check: there is no off switch, only an override that
    // is recorded in the file.
    let why = error(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "verify": false}));
    assert!(why.contains("force"), "the refusal points at the override: {why}");
    assert!(!path.exists(), "still nothing was written");

    // Fixing the depth passes the same gate, with nothing to click through: the pocket is cut to
    // the design's floor, and the facing pass the program was missing takes the blank's 0.5 mm.
    run(&mut s, "cam.toolpath.remove", json!({"index": 0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let posted = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert!(posted["bytes"].as_u64().unwrap_or(0) > 1000, "the fixed program posts: {posted}");
    assert_eq!(posted["check"]["verdict"], "OK", "{posted}");
    assert_eq!(posted["check"]["forced"], false, "no override was asked for: {posted}");
    assert!(posted["check"]["failures"].as_array().is_some_and(Vec::is_empty), "{posted}");
}

/// Forcing past a failure writes the program, and the program says what it was written over: the
/// failure count and the finding are its own header comment, and the sheet that travels with it
/// says the same — never a silent override.
#[test]
fn forcing_past_a_gouge_posts_with_the_override_in_the_header_and_on_the_sheet() {
    let mut s = mouth_pocket(3.9);
    let dir = scratch("verify-forced");
    let path = dir.join("forced.nc");
    let _ = std::fs::remove_file(&path);
    let reply = run(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "force": true}));
    assert!(reply["bytes"].as_u64().unwrap_or(0) > 1000, "{reply}");
    assert_eq!(reply["check"]["forced"], true, "the reply says it was forced: {reply}");
    assert_eq!(reply["check"]["verdict"], "GOUGE", "{reply}");
    let failures: Vec<&str> = reply["check"]["failures"].as_array().expect("failures").iter().filter_map(Value::as_str).collect();
    assert!(!failures.is_empty(), "{reply}");
    assert!(
        failures[0].contains("pocket-1") && failures[0].contains("0.40 mm into the part"),
        "the reply names the operation and the depth: {failures:?}"
    );

    let text = std::fs::read_to_string(&path).expect("the forced program was written");
    // In the header, before the first move: the first thing anyone opening the file reads.
    let head: String = text.lines().take(8).collect::<Vec<_>>().join("\n");
    assert!(head.contains("POSTED OVER A FAILED CHECK"), "the file carries the override: {head}");
    assert!(head.contains("GOUGE"), "with the verdict: {head}");
    assert!(head.contains("pocket-1") && head.contains("0.40 mm into the part"), "and the finding, in full: {head}");

    // The sheet is what is carried to the machine with the file: it says the same, without being
    // asked to run a check of its own.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert_eq!(sheet["sheet"]["post_override"]["forced"], true, "{sheet}");
    assert_eq!(sheet["sheet"]["post_override"]["verdict"], "GOUGE", "{sheet}");
    let page: Vec<&str> = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect();
    let body = page.join("\n");
    assert!(body.contains("POSTED OVER A FAILED CHECK"), "the text page says it: {body}");
    assert!(body.contains("0.40 mm into the part"), "and names the depth and the way: {body}");
    // The printable page too.
    let html_path = dir.join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({"path": html_path.to_string_lossy()}));
    let html = std::fs::read_to_string(&html_path).expect("the page was written");
    assert!(html.contains("POSTED OVER A FAILED CHECK"), "the printed page says it: {html}");
    assert!(html.contains("pocket-1"), "{html}");

    // A program the check passes carries no override at all: the sheet describes the file that was
    // posted, and this one was not forced. A facing pass is part of passing: the blank carries
    // 0.5 mm over the plate that no pocket removes.
    run(&mut s, "cam.toolpath.remove", json!({"index": 0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert!(sheet["sheet"].get("post_override").is_none(), "a clean post leaves no override: {sheet}");
    let text = std::fs::read_to_string(&path).expect("the clean program");
    assert!(!text.contains("POSTED OVER A FAILED CHECK"), "and the file says nothing about one");
}

/// **What this now pins is the program today's planner posts for the E13g job** — face, boss and
/// bore on the real head-floor part — and the stock that program removes: the bytes after the
/// override banner, their sha, and the simulated field below. It is not a vow that the program
/// never moves. Five deliberate moves are recorded beneath, each traced to the commit that made
/// it, because this test's job is to make a mover say why, not to forbid motion. What the check
/// says about the job is pinned separately: it leaves the part's rim (and the opening the design
/// leaves through it) standing, so the post is **refused** unless the operator forces it.
///
/// The pin is this job's own, and **the thermoplastics did not move it**: the fixture's cutter
/// names `Softwood` itself (`o-flute-bits/spiral-o-3-175-17mm`, material `Softwood`), and
/// `tool_from_param` prefers a material the tool names over the blank's, so the preset lookup
/// answers with the same softwood preset before and after PVC, CPVC and ABS exist.
///
/// The `e1cfad40…` / `bbde1b4bf0542caa` pair the card quotes **is this job's** — it is what the
/// same 792 862 bytes hashed to while the gate was proven — and it moved before this card started,
/// in two other cards' snapshots: `3d5ca0b0` (the rotary/setup-body work) is the first commit whose
/// `cam_tests.rs` pins the file at `b1d36d95…` without the length changing, and `02b1aebc` (the
/// keep-out routing) moved the simulated field to `c8e66f37e582b086`. Neither is this card's, and
/// re-pinning either back is not this card's to do: what it can prove is that its own diff leaves
/// the program itself alone, and the hash below is measured on the program after the override
/// header, which is the only thing `missed_material` adds to the file.
///
/// **The direction change is the move between `b1d36d95…` and the pin below**, and it is recorded
/// in the body comment rather than left as an unexplained byte delta: the pocket's and the bore's
/// wall rings were being cut counter-clockwise on an M3 machine (conventional) and are now
/// clockwise (climb). The face raster is the only operation whose motion did not move.
#[test]
fn the_pinned_e13g_job_posts_the_same_program_when_forced_over_the_material_it_leaves() {
    use sha2::{Digest, Sha256};
    let mut s = Session::default();
    let dir = scratch("e13g-pinned");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let j = run(&mut s, "cam.job", json!({}));
    let ops: Vec<&str> = j["job"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ops, vec!["face-1", "pocket-boss", "bore-1"], "the pinned job is restored whole: {j}");
    // What each operation's passes are, decided against the M3 this job commands: a pocket ring and
    // a bore ring are climb clockwise; the facing raster cannot be all climb and says so. These are
    // the words the sheet prints and the API returns, from the same report the planner walked.
    let directions: Vec<(String, String, String)> = j["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .map(|o| {
            (
                o["id"].as_str().unwrap_or_default().to_string(),
                o["direction"].as_str().unwrap_or_default().to_string(),
                o["spindle"].as_str().unwrap_or_default().to_string(),
            )
        })
        .collect();
    assert_eq!(
        directions,
        vec![
            ("face-1".to_string(), "mixed (forced at pass 2)".to_string(), "M3".to_string()),
            ("pocket-boss".to_string(), "climb".to_string(), "M3".to_string()),
            ("bore-1".to_string(), "climb".to_string(), "M3".to_string()),
        ],
        "the pinned job says which passes are climb and which are not: {j}"
    );

    let path = dir.join("e13g.nc");
    // Forced: the check refuses this program as it stands, and that refusal is the point of the
    // gate. What this test pins is that forcing it changes the file's preamble and not its motion.
    let reply = run(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "force": true}));
    let bytes = std::fs::read(&path).expect("the program was written");
    let text = String::from_utf8_lossy(&bytes);

    assert_eq!(reply["check"]["forced"], true, "the post was forced over the check's failures: {reply}");
    assert_eq!(reply["check"]["verdict"], "MISSED_MATERIAL", "{reply}");
    let failures: Vec<&str> = reply["check"]["failures"].as_array().expect("failures").iter().filter_map(Value::as_str).collect();
    assert!(failures.iter().any(|f| f.contains("missed_material")), "the refusal names the material left standing: {failures:?}");
    // Every failure in the reply is in the header, and the header is the only thing before the
    // program's own banner.
    let banner = text.find("( solidcraft-cam").expect("the program's own banner");
    let head = &text[..banner];
    assert!(head.contains("POSTED OVER A FAILED CHECK"), "the override is never silent: {head}");
    assert!(head.contains("missed_material"), "and it names the finding: {head}");

    // The program itself: the bytes the check writes before its override header.
    //
    // **The pin has moved five times, deliberately, and the first move is the direction change.**
    // The program the planner posted before it knew climb was `b1d36d95…` / 792 862 bytes. Measured on
    // its own rings, every wall ring of `pocket-boss` (the largest, 9 646.25 mm²) and `bore-1`'s
    // Ø26.6 wall ring (1 434.88 mm²) ran counter-clockwise — conventional on an M3 machine, the bug
    // this change fixes. With climb as the default the same rings run clockwise (−9 646.25 and
    // −1 434.89 mm²); the bore's circle is re-fitted as arcs the other way round, which is the
    // 36-byte growth to 792 898. `face-1`'s raster did not move: a zig-zag is mixed whichever way
    // it runs, and it says so. The second move, to `37f592a2…` / 793 439, is 541 bytes of comments
    // only: a `( resume <op> <kind> :: tool <T>, … )` banner before every operation.
    //
    // The third move, to `674c9b0c…` / 793 206, is two changes that were measured apart by diffing
    // two posts of this job (the old one kept at `…-e13g-pinned/e13g.nc` from before the change):
    //
    //   * **+234 bytes of comments, this card's.** Six banners — the three operations and each
    //     operation's own resume banner — each grew by 39 bytes: the banner now names the rack's
    //     cutter and its reach, `tool T1, "Spiral O 3.175*17mm" · flat · Ø3.175 · 1 fl · flute 17 ·
    //     15000 rpm` in place of `tool T1, 3.175 mm flat, 1 flutes, 15000 rpm`. The tool change
    //     line's own `3.175 mm flat` is unchanged.
    //   * **−467 bytes of motion, the arc linearisation's, not this card's.** Eighteen chord points
    //     were dropped, and every one of them sat exactly 0.0010 mm from the chord point written
    //     before it (`G1 X91.144 Y44.739` / `G1 X91.145 Y44.738`, six such pairs on each of the
    //     three arcs), while the `( arc G2 linearised, N chords )` comments went 68→67 and 139→137
    //     without changing length. A micron is below what the arc's chord tolerance resolves, so no
    //     cut changed: what comes off is still 10.5663 % of the blank down to the part's own
    //     −9.00 mm (the field pin below carries that), and the field's own checksum moved only
    //     because it hashes at a tenth of a micron. 234 − 467 = −233, which is the body's whole
    //     move: the moves are the old ones minus eighteen micron steps.
    //
    // The fourth move, to `89d59747…` / 890 379, is **not** the holding-tab work this card named
    // as its suspect, and two measurements say so. The archive of this job's own posts brackets
    // it: the body posted on 2026-11-06 22:43 is the pinned `674c9b0c…`, and the one posted on
    // 2026-11-08 16:52 already hashes to `89d59747…` — the same sha this tree posts — a day
    // before `fac36052`/`beeb018d` existed, and every post since has been byte-identical. Nor
    // could those commits reach it: this job is `face-1`, `pocket-boss`, `bore-1` on one blank,
    // with no contour operation and so no tab span to measure.
    //
    // Walked down by building them, the commit that first moved it is `7071c1ce` (snapshot
    // 2026-11-07 22:45, *the openings a level's islands hide*): at its parent `6f4a77cb` this
    // test still passes with the pinned body, and at `7071c1ce` the body is already 890 352. A
    // pocket is now planned on the level's cleared region with the openings hidden inside an
    // island **filled** (`level_voids`, `level_region(face, surface, Some((body, job)))`), so
    // `pocket-boss` walks its ring round the bore's mouth with fitted arcs instead of stopping a
    // cutter radius short of it. Split by operation, that is the whole delta: `face-1` (220
    // moves) and `bore-1` (2 471) are byte-identical, `pocket-boss` goes 37 762 → 42 763 moves and
    // its `( arc G2 linearised, N chords )` comments 6 → 84, at the same 33 feed levels. Snapshots
    // between `7071c1ce` and 2026-11-08 14:46 add a last 27 bytes (890 352 → 890 379) to the same
    // motion — at `399fbcf2` the body is already the pin below.
    //
    // What the pin now holds is more motion over the same depths, not a deeper cut: the field
    // below floors at the part's own −9.00 mm and takes the share pinned with it, and the hole
    // columns the old ring left standing are now taken.
    //
    // The fifth move, to `f05f274f…` / 846 864, is the level planner's, and it is one section of
    // the file. Posted twice and diffed — the old program rebuilt from `3675922f` (snapshot
    // 2026-11-13 21:38, the last tree before the level clip landed), which posts the pin above
    // byte for byte — the prelude, `face-1` (2 718 B) and `bore-1` (47 892 B) are identical, and
    // `pocket-boss` alone moves, 838 822 → 795 307 B. Split by what the lines are: its move text
    // falls 836 018 → 791 159 B (−44 859) and its comments grow 2 804 → 4 148 B (+1 344), which
    // nets −43 515. Inside that section the cut is the same three clearing levels (−3.000, −6.000
    // and −6.500 mm) and the same 67 rapids; what changes is how each level's ground is divided
    // into rings and how those rings are fitted, so the walk is 18 254.8 → 18 121.2 mm of cutting
    // (0.7 % shorter) with the arcs carrying more of it — 84 → 126 `( arc G2 linearised, N chords )`
    // banners, 366 → 537 chords — and 2 307 fewer `G1` lines saying the same thing (42 696 →
    // 40 389 moves).
    //
    // Walked by building it, the commit that first moves the pin is `e72d7a63` (snapshot
    // 2026-11-14 01:15; its diff is where a level clear starts subtracting the ground above its
    // floor): a pocket cutting a level's own floor now has
    // the ground standing above that floor taken out of its region before anything is planned
    // from it (`standing_above`, `LEVEL_SAME_MM`, `crates/engine/src/cmd/cam/plan.rs`), so its
    // rings bend round a shelf or a boss instead of being laid over it. The proof is a switch and
    // not an inference: this build still carries the campaign's escape hatch, and
    // `SC_CAM_LEVEL_KEEP=off` — the clip disabled — posts the old body exactly, 890 379 bytes with
    // the old sha, and this test passes whole, field pin included. `bb812dff` (01:46) is the
    // snapshot that added that switch; nothing else between `3675922f` and here moves this job's
    // motion by a byte.
    //
    // No cut is lost, and one is deliberately not taken: the material the clip holds back is the
    // ground standing **above** the floor being cut — the shelf a level clear must leave — and the
    // program now stops a cell clear of it instead of laying its flank on the step. So the
    // simulated field moves with it, by the amount that reading implies and no more: the deepest
    // cut is still the part's own −9.00 mm, and the share of the blank removed falls from
    // 10.568 403 856 744 807 % to 10.566 356 608 830 45 % — 0.002 047 of a point, 13.6 mm³ of a
    // 665 600 mm³ blank. The field pin below carries the new numbers, and its checksum moves with
    // them for its own reason: it hashes every cell's depth at a tenth of a micron.
    //
    // **The sixth move, to `54e55784…` / 851 613, is the level apron's.** A level clear whose own
    // loop, once the ground standing above its floor is cut out, leaves the cutter nowhere to stand
    // — on this job that is the tapering rims and shelf edges of `pocket-boss`'s levels — is now
    // planned on the ground **beside** the level that stands at or below the same floor, grown by
    // the cutter's reach (`level_apron`, `crates/engine/src/cmd/cam/plan.rs`). Over that ground the
    // pass is cutting air; what it gains is the reach to take the level's own last half millimetre
    // off, which the row previously either left standing or could not plan at all. `face-1` and
    // `bore-1` are byte-identical, and the whole 4 749 bytes are that extra motion: the share of
    // the blank removed rises from 10.566 356 608 830 45 % to 10.566 579 576 425 083 %, 0.000 223
    // of a point — 1.5 mm³ of the 665 600 mm³ blank, which is 6.5 mm less material left standing on
    // the level edges the row could not reach. Nothing cuts deeper: `min_z` is still the part's own
    // −9.00 mm. On the card that found it (t_82557b21), the same reading took the real two-sided
    // job's side A from 257 failing `missed_material` places to 20, with `gouge_cells 0`.
    //
    // All six are recorded here rather than hidden behind a byte pin: the ring reversal is also
    // asserted by `an_outside_contour_and_an_inside_pocket_are_both_climb_and_walk_opposite_ways`,
    // so leaving the bug in cannot keep this test green.
    //
    // **The seventh move, to `e889e45c…` / 846 980, is the part's own box.** Until this card a job
    // took its part's size, and the blank's centre, from `Body::outline_bounds` — the *framing*
    // hull, which keeps every edge's control point. This lid's conic arcs put their middle control
    // points at their end tangents' meeting, so the hull read 152.62 × 151.41 mm about a part that
    // is 146.00 × 146.00, and off its centre by 3.31 mm on X and 0.70 mm on Y. `cam.job.create`
    // now measures the box from the body's triangles (`Body::measured_bounds`; `part_box` in
    // `cmd/cam/face.rs`), so this job reopens with `part_size` 146.00 × 146.00 × 24.60 and the
    // blank slid onto the part's own centre — the whole part-plane geometry moves by that one
    // offset in the blank, which is 22 cells on X and 4.7 on Y of this job's 0.1500 mm map.
    //
    // Posted from the tree before the change (`part_box` on the hull, 851 613 B / `54e55784…`,
    // exactly the pin above) and after it, split by section: `face-1` (2 609 B, 220 moves) is
    // byte-identical, because it rasters the whole blank; `bore-1` keeps all 2 474 moves and its 25
    // comments, −16 B of coordinate digits; and `pocket-boss` — a level clear whose rings and arc
    // fits are laid on the height map's cells counted from the blank's corner — re-divides into
    // 135 → 72 `( arc G2 linearised, N chords )` banners and 40 693 → 40 606 moves, 795 620 →
    // 793 019 B of motion. The same 33 flat levels are cut on the same set of heights, and the
    // field below still floors at the part's own −9.00 mm; what the field sees is a re-alignment,
    // not a cut: 10.566 579 576 425 083 % → 10.566 512 010 487 314 %, 0.000 067 6 of a point
    // (0.4 mm³ of the 665 600 mm³ blank) along the level edges, whose own area the map reads as
    // 16 738.7 → 16 739.4 mm² because its cells move with the blank too.
    let body = &bytes[banner..];
    let sha = Sha256::digest(body).iter().fold(String::new(), |mut out, b| {
        use std::fmt::Write as _;
        let _ = write!(out, "{b:02x}");
        out
    });
    assert_eq!(body.len(), 846_980, "the pinned program's length moved: {} bytes", body.len());
    assert!(sha.starts_with("e889e45c"), "the pinned program moved: sha256 {sha}");

    // The warnings are the job's own and did not move: the heavy stepdown and the bed's holes.
    let warnings: Vec<&str> = reply["check"]["warnings"].as_array().expect("warnings").iter().filter_map(Value::as_str).collect();
    assert!(warnings.len() >= 3, "the cut-load advisories are listed: {warnings:?}");
    assert!(warnings.iter().any(|w| w.contains("load · ")), "the cut load is named: {warnings:?}");
    assert!(warnings.iter().any(|w| w.contains("clamp · ") && w.contains("hole ")), "and a bed hole beside the blank is named: {warnings:?}");

    // The simulated field is pinned too: the same program cuts the same stock — its deepest cut is
    // still the part's own −9.00 mm, and 10.5664 % of the blank comes off. That share moved with
    // the fifth move above and not for any other reason: the cell the ring keeps clear of the
    // ground standing above a level's floor is 13.6 mm³ of a 665 600 mm³ blank, 0.002 047 of a
    // point, and it is the one change the whole program makes to the stock. The pin is the
    // **old** program under the same playback, re-taken when the body was re-pinned at
    // `7071c1ce` — the length assertion fired first, so this check had never run against it. It
    // also carries the boundary retract the post really writes — the playback lifts vertically to
    // the retract plane at an operation boundary (`1adce97d`, tightened to an inserted lift in
    // `cd0fd93a`) instead of flying the old diagonal through the part — and a field hashes every
    // cell's depth at 0.1 µm (`cam_field::CHECKSUM_MM`).
    run(&mut s, "cam.sim.reset", json!({}));
    let sim = run(&mut s, "cam.sim.run", json!({}));
    // The reply is printed in full on a move: what changed is worth reading, and the checksum alone
    // does not say whether the stock moved a micron or a millimetre.
    assert_eq!(sim["checksum"], "be0f05c53895635d", "the simulated stock moved: {sim}");
    // And the two numbers the prose above leans on, so "no cut changed" is checked rather than
    // narrated: the same floor, and the share of the blank off that the sixth move leaves.
    assert_eq!(sim["min_z"].as_f64(), Some(-9.0), "{sim}");
    assert!(
        (sim["removed_pct"].as_f64().unwrap_or(f64::NAN) - 10.566_512_010_487_314).abs() < 1e-9,
        "the stock removed moved: {sim}"
    );
}

/// **The E13g setup sheet's clock is the modelled one, and the sheet says it is a model.**
///
/// The clock this job used to quote was every move's length ÷ feed. On a raster face and a pocket
/// of rings that is an upper bound on speed rather than a time: the planner stops the tool at each
/// reversal and slows it into every corner, and none of that was charged. The clock is now the
/// planner model at the machine's own numbers (150 mm/s² acceleration, 0.01 mm junction deviation —
/// the Carvera firmware's defaults, which `carvera_c1.json` carries), the length ÷ feed number is
/// reported beside it rather than discarded, and both the reply and the printed sheet say which is
/// which.
///
/// The part is the E13g lid's, from the campaign's readable pin: `e13g-sequence.solidcraft` holds
/// the same three operations (`face-1`, `pocket-boss`, `bore-1`) on the same blank as
/// `e13g-setupA.solidcraft`, whose committed copy was re-saved by a newer build (file format 48)
/// than this tree reads.
#[test]
fn the_e13g_setup_sheet_clock_models_the_planners_corners() {
    let mut s = Session::default();
    let dir = scratch("e13g-estimate");
    let design = dir.join("e13g-sequence.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-sequence.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let job = run(&mut s, "cam.job", json!({}));
    let totals = job["job"]["totals"].clone();
    eprintln!("E13g totals: {totals}");
    let ids: Vec<&str> = job["job"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ids, vec!["face-1", "pocket-boss", "bore-1"], "the fixture's own job: {job}");

    let modelled = totals["seconds"].as_f64().expect("the modelled seconds");
    let naive = totals["at_feed_seconds"].as_f64().expect("the length ÷ feed seconds");
    // The clock moved, in the direction a corner costs: longer than length ÷ feed.
    assert!(modelled > naive, "the modelled clock {modelled} s is slower than length ÷ feed {naive} s");
    let corner = totals["corner_seconds"].as_f64().expect("what the corners cost");
    assert!((modelled - naive - corner).abs() < 1e-9, "the corner cost is the difference: {totals}");
    assert!(!totals["corner_clock"].as_str().unwrap_or_default().is_empty(), "a corner cost of a minute or more is quoted: {totals}");
    // Both clocks are reported, and the sentence beside them names the planner they were modelled
    // with and denies that the number is a measurement.
    let basis = totals["estimate_basis"].as_str().expect("the basis").to_string();
    eprintln!("E13g basis: {basis}");
    assert!(basis.contains("150 mm/s² acceleration"), "the acceleration is named: {basis}");
    assert!(basis.contains("0.01 mm junction deviation"), "the junction deviation is named: {basis}");
    assert!(basis.contains("not a measurement"), "the number does not claim to be measured: {basis}");
    assert!(basis.contains(totals["at_feed_clock"].as_str().unwrap_or_default()), "the naive clock is quoted: {basis}");

    // The sheet quotes the same numbers: the modelled clock in the footer, and the basis below it.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert_eq!(sheet["sheet"]["clock"], totals["clock"], "the sheet's clock is the job's: {sheet}");
    assert_eq!(sheet["sheet"]["estimate_basis"], totals["estimate_basis"], "{sheet}");
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text.contains(&format!("ESTIMATE {}", totals["clock"].as_str().unwrap_or_default())), "the sheet prints the modelled clock: {text}");
    assert!(text.contains("not a measurement"), "and says what it is: {text}");
    eprintln!("E13g sheet footer:\n{text}");
    // The printed page carries the same sentence. The HTML sheet is the copy that goes to the
    // machine, so a page whose footer said only `estimate 30m 01s` would be the one place the
    // number still claimed to be measured.
    let page = dir.join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({ "path": page.to_string_lossy() }));
    let html = std::fs::read_to_string(&page).expect("the sheet writes");
    assert!(html.contains("not a measurement"), "the printed page says what the number is: {html}");
    assert!(html.contains(&format!("estimate {}", totals["clock"].as_str().unwrap_or_default())), "the printed page quotes the modelled clock");
    let _ = std::fs::remove_dir_all(&dir);
}

/// **The E13g lid, as an operator gets it: the sheet clock for the job the app builds.**
///
/// The fixture above is the three-operation pin. This is the other shape of the same part: the
/// STEP the operator loads, a job on its face 26 with the four cutters the shop mounts, and the
/// plan the panel proposes when Plan is pressed. Its setup sheet is the page whose clock used to be
/// length ÷ feed alone; the assertions here are the sheet's own promise — the modelled clock, the
/// arithmetic reported beside it, and a sentence naming the planner rather than claiming a
/// measurement.
#[test]
fn the_e13g_lid_job_sheet_clock_is_modelled_from_the_planner() {
    let mut s = Session::default();
    let dir = scratch("e13g-lid-clock");
    let step = dir.join("e13g.step");
    std::fs::write(&step, include_bytes!("../../tests/cam/e13g-face26.step")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": step }));
    let insp = run(&mut s, "document.inspect", json!({}));
    let body = insp["bodies"][0]["name"].as_str().expect("the STEP imports a body").to_string();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
                {"number": 3, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                {"number": 4, "library": "drill-bits/3-175-12mm-drill"}
            ],
            "material": "Softwood",
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9]
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({}));
    assert!(plan["ops"].as_array().is_some_and(|o| !o.is_empty()), "the plan proposes work: {plan}");
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let totals = job["job"]["totals"].clone();
    eprintln!("E13g lid totals: {totals}");
    let modelled = totals["seconds"].as_f64().expect("modelled seconds");
    let naive = totals["at_feed_seconds"].as_f64().expect("length ÷ feed seconds");
    assert!(modelled > naive, "the corners cost something: {modelled} s against {naive} s");
    // The clock the sheet prints is that modelled number, and the sheet says what it is.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert_eq!(sheet["sheet"]["clock"], totals["clock"], "{sheet}");
    let basis = sheet["sheet"]["estimate_basis"].as_str().expect("the basis");
    assert!(basis.contains("150 mm/s² acceleration") && basis.contains("0.01 mm junction deviation"), "{basis}");
    assert!(basis.contains("not a measurement"), "{basis}");
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text.contains(&format!("ESTIMATE {}", totals["clock"].as_str().unwrap_or_default())), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// **The planner obeys the spindle it prices against, and says what it took away.**
///
/// `cam.verify` refuses a row that asks the motor for more than it has, so a plan that proposed
/// one would be a proposal whose first `cam.post` fails. This is the wiring end to end: a plate
/// with a 60 × 40 × 12 pocket, the half-inch cutter at its own 12.70 mm pass and 12.70 mm stepover,
/// the machine's 3 000 mm/min clamp — 363 W at the cutter against the 160 W a 200 W spindle has.
/// The plan holds every row to a 5.59 mm pass, prints the reduction and its arithmetic in the
/// row's advisory and in the plan's warnings, and the accepted job verifies with no power failure.
#[test]
fn a_plan_holds_its_rows_to_the_pass_the_spindle_can_drive() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 80, "height": 20, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 12, "corner": [20, 20, 8], "body_name": "Cavity"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Cavity"], "operation": "cut"}));
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Block", "index": top},
            "tools": [{"number": 1, "diameter": 12.7, "shank": 8.0, "flutes": 2, "flute_length": 26.0,
                       "rpm": 9200.0, "feed": 3000.0, "plunge": 930.0, "stepdown": 12.7, "stepover": 12.7}],
            "material": "Softwood"
        }),
    );

    let plan = run(&mut s, "cam.plan", json!({}));
    let rows = plan["ops"].as_array().expect("the plan's rows");
    assert!(!rows.is_empty(), "the plan proposes work: {plan}");
    let advisories: String = rows.iter().filter_map(|r| r["advisory"].as_str()).collect::<Vec<_>>().join("\n");
    assert!(
        advisories.contains("was cut back from a 12.70 mm stepdown to 5.59 mm"),
        "the row says what it took away: {advisories}"
    );
    // Every row the plan offers is inside the ceiling the model enforces — recomputed here from
    // the row's own numbers, not compared with a number typed from the run.
    let constant = crate::cmd::cam_verify::power_for("Softwood").expect("softwood has a constant");
    let ceiling = 200.0 * crate::cmd::cam_verify::POWER_SHAFT_SHARE;
    for row in rows {
        let kind = row["kind"].as_str().unwrap_or_default();
        let ap = row["stepdown"].as_f64().unwrap_or_default();
        let ae = crate::cmd::cam_verify::engagement_of(kind, 12.7, row["stepover"].as_f64().unwrap_or_default());
        let feed = row["feed"].as_f64().unwrap_or_default();
        let watts = crate::cmd::cam_verify::cut_power(ap, ae, feed, constant.kc);
        assert!(watts <= ceiling + 1e-6, "{} proposes {watts} W against a {ceiling} W ceiling", row["id"]);
    }

    // The disclosure is in the plan's own warnings as well as the row, and it carries the basis of
    // the limit and the conflict: the feed was already at the machine's clamp.
    let warnings = plan["warnings"].as_array().expect("warnings").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(warnings.contains("was cut back from"), "the plan says it cut a row back: {warnings}");
    assert!(warnings.contains("spindle.power_w"), "and names the rating it obeyed: {warnings}");
    assert!(warnings.contains("derived"), "and that pine's constant is derived, not measured: {warnings}");
    assert!(warnings.contains("clamp"), "and that the feed had no room left: {warnings}");

    // Accepted, the job verifies without a failure — the plan proposed nothing the post will
    // refuse — and the watts it does report are warnings, which is what the operator is owed.
    run(&mut s, "cam.plan.accept", json!({}));
    let verified = run(&mut s, "cam.verify", json!({}));
    let findings = verified["findings"].as_array().expect("findings");
    let power: Vec<&Value> = findings.iter().filter(|f| f["kind"] == "power").collect();
    assert!(!power.is_empty(), "the accepted plan's rows are priced: {verified}");
    assert!(power.iter().all(|f| f["severity"] == "warning"), "none of them fails the post: {power:?}");
    assert!(
        !findings.iter().any(|f| f["kind"] == "power" && f["severity"] == "failure"),
        "the plan never proposes a cut its own check refuses"
    );
    assert!(
        power[0]["why"].as_str().unwrap_or_default().contains("continuous"),
        "and the finding still says what kind of limit bound it: {:?}",
        power[0]["why"]
    );
}

/// **The pinned job's spindle is judged, not skipped.**
///
/// The other half of the byte pin above. A program can pass the spindle check by not modelling a
/// spindle at all (`Program.spindle: None`), and the reply then says the spindle was not judged.
/// This asserts that a real job *is* judged on the words its own post writes: `M5` and a dwell,
/// then `M3 S15000` and a dwell, before the first move that touches the work — and that the pinned
/// cut is clean of all three new kinds, which is why its bytes do not move.
#[test]
fn the_pinned_e13g_program_is_judged_on_the_spindle_its_post_writes() {
    let mut s = Session::default();
    let dir = scratch("e13g-spindle");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    run(&mut s, "cam.job", json!({}));

    let reply = run(&mut s, "cam.verify", json!({}));
    // The global verdict is every check's answer at once, and the sibling pin above owns it. What
    // this test owns is the spindle: the assertions below are the claim, and they hold whatever
    // another check has to say about the same job. Asserting `verdict == "OK"` here would make one
    // card's in-flight check look like the spindle's regression, which is the coupling the three
    // findings were split out to avoid in the first place.
    let limits: Vec<&str> = reply["limits"].as_array().expect("limits").iter().filter_map(Value::as_str).collect();
    assert!(!limits.iter().any(|l| l.contains("describes no spindle words")), "the check modelled the program's spindle, not skipped it: {limits:?}");
    assert!(limits.iter().any(|l| l.contains("M3") && l.contains("M4")), "and says what it read: {limits:?}");
    // And the number the feed is held to is this job's machine profile, not a constant in the
    // check: the reply says which clamp it read, and the C1's is Makera's own 3 000 mm/min.
    assert!(limits.iter().any(|l| l.contains("`3000` mm/min in X and Y")), "the feed ceiling was read from the job's machine profile: {limits:?}");
    let kinds: Vec<&str> = reply["findings"].as_array().expect("findings").iter().filter_map(|f| f["kind"].as_str()).collect();
    assert!(
        !kinds.iter().any(|k| ["spindle", "spindle_speed", "feed_ceiling"].contains(k)),
        "the pinned cut runs turning, at its own speed, inside the machine and the cutter: {kinds:?}"
    );
}

/// **The Ø6 pocket on the pinned E13g job is checked against the shank and the collet, and the
/// answer is a number rather than silence.**
///
/// This is the card's own case: a Ø6 cutter in a Ø26.6 bore, 11 mm down. The flutes clear, and so
/// does everything above them — which is exactly what a check that only ever says "clean" cannot
/// tell from a check that never looked. The reply carries one line per cutter, in millimetres,
/// naming the surface each number was measured from.
#[test]
fn the_pinned_e13g_pocket_is_told_what_its_shank_and_collet_cleared_by() {
    let mut s = Session::default();
    let dir = scratch("e13g-holder");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    // The fixture's rack is the Ø3.175 pair the whole pin was planned with — the design never held
    // a Ø6 — so the cutter this test is about is mounted the way an operator would mount it. The
    // pinned program is not what is under test here; the assembly report for a Ø6 in an 26.6 mm
    // bore is.
    run(&mut s, "cam.tools.set", json!({ "tools": [{ "number": 1, "library": "o-flute-bits/spiral-o-6-25mm-bright", "material": "Softwood" }] }));
    let job = run(&mut s, "cam.job", json!({}));
    let six = job["job"]["tools"]
        .as_array()
        .expect("tools")
        .iter()
        .find(|t| (t["diameter"].as_f64().unwrap_or(0.0) - 6.0).abs() < 1e-6)
        .unwrap_or_else(|| panic!("the Ø6 pocket cutter is in the rack: {job}"))["number"]
        .as_i64()
        .expect("a tool number");

    let reply = run(&mut s, "cam.verify", json!({}));
    // Nothing above the flutes is in the work: the bore is 10.3 mm clear of a Ø6 cutter either
    // side, so the shank and the collet hang in air the whole way down.
    assert!(
        reply["findings"].as_array().is_some_and(|f| f.iter().all(|f| f["kind"] != "collision")),
        "no part of the assembly enters the pocket's walls: {reply}"
    );
    let lines: Vec<&str> = reply["clearance"].as_array().expect("clearance").iter().filter_map(Value::as_str).collect();
    let line = lines
        .iter()
        .find(|l| l.contains(&format!("T{six} (Ø6.00 mm")))
        .unwrap_or_else(|| panic!("the Ø6 pocket's assembly is measured and named: {lines:?}"));
    // In millimetres, with the surface each number was measured from: a bare "clean" is not a
    // sentence an operator can check.
    assert!(line.contains("the shank above its flutes clears by "), "{line}");
    // The holder is the machine's measured nose, so it is named by the body that clears: the
    // collar and the cartridge boss behind it, each with its own number (see the holder card).
    assert!(line.contains("the Ø16.6 mm collet collar clears by "), "{line}");
    assert!(line.contains("the 41.6 × 41.8 mm cartridge boss clears by "), "{line}");
    assert!(line.contains(" mm (tip at x = ") && line.contains("material standing at z = "), "{line}");
}

/// **The job on the bench keeps its result: the r43a blank strip, 0 gouge / 0 obstacle / 0
/// below-table, with the machine's real nose in the check.**
///
/// `~/3d-design/r43a-blank/r43a_blank_strip_0p5.solidcraft` is a real 3-axis job: a Ø3.175 flat in
/// 17 mm of flute, 38 mm overall, parting a 42.651 × 20.499 × 9.525 blank 10.025 mm down with four
/// tabs. The card that modelled the spindle's holder instead of a Ø8 mm peg must not turn that
/// job red — a holder no pass comes near is still a holder that clears, and the clearance line now
/// says which body it was. The fixture is a copy of the document, taken before the change.
#[test]
fn the_r43a_blank_strip_job_still_verifies_clean_with_the_machines_real_nose() {
    let mut s = Session::default();
    let dir = scratch("r43a-strip");
    let design = dir.join("r43a-blank-strip.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/r43a-blank-strip.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    run(&mut s, "cam.job", json!({}));
    let reply = run(&mut s, "cam.verify", json!({}));
    eprintln!("R43A VERDICT: {} CLEARANCE: {:?}", reply["verdict"], reply["clearance"]);
    let kinds: Vec<&str> = reply["findings"].as_array().expect("findings").iter().filter_map(|f| f["kind"].as_str()).collect();
    for kind in ["gouge", "obstacle", "below_table"] {
        assert!(!kinds.iter().any(|k| *k == kind), "the job keeps its `{kind}` count of zero: {kinds:?}");
    }
    assert_eq!(reply["verdict"], "OK", "the real 3-axis job still posts: {reply}");
    // And the clearance line measures the rack's own 17 mm flute and 38 mm overall, by body.
    let lines: Vec<&str> = reply["clearance"].as_array().expect("clearance").iter().filter_map(Value::as_str).collect();
    let line = lines.iter().find(|l| l.contains("T1 (")).unwrap_or_else(|| panic!("the cutter is measured: {lines:?}"));
    assert!(line.contains("the shank above its flutes clears by "), "{line}");
    assert!(line.contains("the Ø16.6 mm collet collar clears by "), "{line}");
}

/// **What the pinned E13g job verifies with a real CPVC preset, reported rather than tuned for.**
///
/// The fixture is set up with softwood numbers: 3.00 mm a pass on a Ø3.175 O-flute, where the
/// softwood preset says 2.00 mm, and that is the `load` warning it has always carried. The part is
/// CPVC, so this asks the same document what it verifies when its cutter carries the CPVC preset —
/// and the answer is that the warning **clears**, because `cam.tools.set` replans the operations
/// at the preset's own 1.00 mm a pass. It is not silenced: an operation that still asks for
/// 3.00 mm is named against CPVC's 1.00 mm, which the second half of this test shows.
#[test]
fn the_pinned_e13g_job_retooled_to_cpvc_verifies_against_cpvc_numbers() {
    let mut s = Session::default();
    let dir = scratch("e13g-cpvc");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));

    // Before: the job's own numbers, against its own softwood preset. This is the warning the
    // card says the job carries, re-reported after the resins land — and it is unchanged, because
    // the fixture names softwood and neither PVC, CPVC nor ABS is a softwood.
    let before = run(&mut s, "cam.verify", json!({}));
    let loads: Vec<&str> =
        before["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "load").filter_map(|f| f["why"].as_str()).collect();
    assert!(loads.iter().any(|w| w.contains("says 2.00 mm")), "the softwood preset's 2.00 mm is what it cuts over: {loads:?}");
    // The verdict is every check's answer at once, and this job also leaves material standing
    // (the E13g measurement test owns that). What this test owns is the cut load: it is a
    // **warning**, listed with `severity: warning`, so it is not among the failures that stop a post.
    let load_severities: Vec<&str> =
        before["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "load").filter_map(|f| f["severity"].as_str()).collect();
    assert!(!load_severities.is_empty() && load_severities.iter().all(|s| *s == "warning"), "a warning never stops a post: {load_severities:?}");
    // The report a person reads after the resins land: what the pinned job says before and after.
    eprintln!("E13G before (cutter names Softwood): {loads:#?}");

    // Retool the same cutter to the resin the part is.
    // (A misspelt resin is a fallback and not an error — and the tool says which preset it got,
    // which is why a job can never quietly cut another material's numbers without saying so.)
    let typo = run(&mut s, "cam.tools.set", json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm", "material": "CPVX"}]}));
    assert_eq!(typo["job"]["tools"][0]["material"], "Hardwood", "a material the cutter does not carry falls back to its first");
    let retooled = run(&mut s, "cam.tools.set", json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm", "material": "CPVC"}]}));
    let tool = &retooled["job"]["tools"][0];
    assert_eq!(tool["material"], "CPVC", "{tool}");
    assert!(near(tool["rpm"].as_f64().unwrap(), 12_000.0, 1e-9), "{tool}");
    assert!(near(tool["feed"].as_f64().unwrap(), 1_030.0, 1e-9), "{tool}");
    assert!(near(tool["stepdown"].as_f64().unwrap(), 1.0, 1e-9), "{tool}");

    // After: the operations are the preset's own cut, so the load warning has nothing to say. The
    // depth did not change to silence it — the *preset* set the depth, and the next block shows
    // the warning is still there for an operation that asks for more.
    let after = run(&mut s, "cam.verify", json!({}));
    // As above: the global verdict belongs to every check at once, and the material this job
    // leaves standing does not move with the cutter. What has to clear is the load warning.
    let loads: Vec<&str> =
        after["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "load").filter_map(|f| f["why"].as_str()).collect();
    assert!(loads.is_empty(), "the CPVC preset's own numbers are what the job now cuts: {loads:?}");

    // **The CPVC-specific number.** A CPVC job that asks for a 3.00 mm pass is named against
    // CPVC's 1.00 mm, not softwood's 2.00 mm and not the generic plastic preset's 1.00 mm — the
    // words on the finding are the preset's, and the preset is CPVC's.
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "CPVC",
            "stock": [100.0, 60.0, 10.5],
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}],
        }),
    );
    // The operation asks for the depth the old job cut at — three times the CPVC preset's own.
    run(&mut s, "cam.toolpath.add", json!({"op": "face", "stepdown": 3.0}));
    let heavy = run(&mut s, "cam.verify", json!({}));
    let loads: Vec<&str> =
        heavy["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "load").filter_map(|f| f["why"].as_str()).collect();
    assert_eq!(loads.len(), 1, "a 3.00 mm pass over CPVC's 1.00 mm is one finding: {loads:?}");
    eprintln!("E13G retooled to CPVC, 3.00 mm pass asked for: {loads:#?}");
    assert!(loads[0].contains("3.00 mm"), "the pass it takes: {}", loads[0]);
    assert!(loads[0].contains("says 1.00 mm"), "and the CPVC preset's own number: {}", loads[0]);
    assert!(!loads[0].contains("says 2.00 mm"), "not softwood's: {}", loads[0]);
    assert_eq!(heavy["verdict"], "OK", "still a warning, never a refusal");
}
/// **The spindle's watts on the real job.** The pinned E13g document is a staged job of pine on the
/// C1's 200 W spindle: its Ø3.175 O-flute takes 3 mm × 1.59 mm at 1 200 mm/min — four watts a pass —
/// and the check has nothing to say about it. Give the same rack pocket the half-inch straight bit
/// it can hold, at that cutter's own 12.70 mm pass and the machine's 3 000 mm/min clamp, and the same
/// document is refused: 12.70 mm deep, 12.70 mm wide, 3 000 mm/min of softwood is 363 W at the
/// cutter against the 160 W the motor has there.
///
/// This is the check end to end on a real part and the real rack's edit path, and the two things it
/// must prove: the finding appears where a job is actually staged, and it goes through the post gate
/// the build already had — no second, private refusal.
#[test]
fn the_pinned_e13g_job_retooled_to_a_half_inch_cutter_is_stopped_for_power() {
    let mut s = Session::default();
    let dir = scratch("e13g-power");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));

    fn power_of_reply(reply: &Value) -> Vec<(String, String)> {
        reply["findings"]
            .as_array()
            .expect("findings")
            .iter()
            .filter(|f| f["kind"] == "power")
            .map(|f| {
                (
                    f["severity"].as_str().unwrap_or_default().to_string(),
                    f["why"].as_str().unwrap_or_default().to_string(),
                )
            })
            .collect()
    }

    // As the job stands: a 3.175 mm cutter taking four watts. Silence is the correct answer, and it
    // is asserted rather than assumed — a check that fired here would be noise on every real job.
    let calm = run(&mut s, "cam.verify", json!({}));
    let none = power_of_reply(&calm);
    assert!(none.is_empty(), "a 3.175 mm O-flute in pine is not the spindle's problem: {none:?}");

    // The half-inch straight bit in the same pocket. Its preset is what the operations inherit
    // (their own `cut` fields are null), so this is the pass the program would really take.
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{"number": 1, "diameter": 12.7, "shank": 8.0, "flutes": 2, "rpm": 9000.0,
                           "feed": 3000.0, "plunge": 300.0, "stepdown": 12.7, "stepover": 12.7}]}),
    );
    let hard = run(&mut s, "cam.verify", json!({}));
    let found = power_of_reply(&hard);
    assert!(!found.is_empty(), "the same job on a 12.7 mm cutter is the spindle's problem: {hard}");
    assert!(
        found.iter().all(|(severity, _)| severity == "failure"),
        "a full-depth slot is over the rating, not near it: {found:?}"
    );
    let why = &found[0].1;
    assert!(why.contains("W at the cutter"), "the watts are in the text: {why}");
    assert!(why.contains("45 N/mm²"), "and the pine constant the check used: {why}");
    assert!(why.contains("spindle.power_w"), "and the rating it read: {why}");
    assert!(why.contains("derived"), "and that the constant is derived, not measured: {why}");
    // The verdict is every check's answer at once — this job also leaves material standing, which is
    // another card's finding — so what is asserted here is that a power **failure** is among them.
    let kinds: Vec<&str> = hard["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["severity"] == "failure")
        .filter_map(|f| f["kind"].as_str())
        .collect();
    assert!(kinds.contains(&"power"), "a failure severity that stops the post: {kinds:?}");

    // **The existing gate, not a new one.** `cam.post` refuses without `force`, writes nothing, and
    // says how past it; with `force` the file carries the override and the finding.
    let path = dir.join("power.nc");
    let _ = std::fs::remove_file(&path);
    let refusal = error(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert!(refusal.contains("force"), "the refusal names the way past a failure: {refusal}");
    assert!(!path.exists(), "a refused post writes no file: {refusal}");
    let forced = run(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "force": true}));
    assert_eq!(forced["check"]["forced"], true, "{forced}");
    let text = std::fs::read_to_string(&path).expect("the forced program was written");
    assert!(text.contains("POSTED OVER A FAILED CHECK"), "the override is never silent");
    assert!(text.contains("spindle"), "and the header names the limit it was posted over");
}

// ---------------------------------------------------------------- where the blank sits on the bed
/// The blank has a place on the bed, in the plate's own frame — the frame the profile's tapped
/// holes are published in — and a job that names none is the plate's centre, which is where every
/// job before a placement put it.
#[test]
fn the_blank_has_a_place_on_the_bed_and_an_unplaced_job_is_the_plate_centre() {
    let mut s = boxed();
    let default = run(&mut s, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0] }))["job"].clone();
    assert_eq!(default["stock"]["blank_xy"], json!([180.0, 120.0]), "the Carvera's plate centre: {}", default["stock"]);
    assert_eq!(default["stock"]["past_edges"], json!([0.0, 0.0, 0.0, 0.0]), "a 160 x 100 blank on a 360 x 240 plate fits");

    let mut placed = boxed();
    let job = run(&mut placed, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "blank_xy": [96.0, 120.0] }))["job"].clone();
    assert_eq!(job["stock"]["blank_xy"], json!([96.0, 120.0]), "{}", job["stock"]);
    // 160 mm wide centred at 96 spans 16..176 on a 360 mm plate: on it, all four edges.
    assert_eq!(job["stock"]["past_edges"], json!([0.0, 0.0, 0.0, 0.0]), "{}", job["stock"]);
    // The placement is a fact about the physical setup, so it comes back from a plain read too.
    assert_eq!(run(&mut placed, "cam.job", json!({}))["job"]["stock"]["blank_xy"], json!([96.0, 120.0]));
}

/// A blank clamped past the plate is **accepted** — that is the setup a picture has to be able to
/// show, and refusing it at creation is what made the overhang warning unreachable — and reported
/// twice: per edge in the reply, and in words in the job's own warnings.
#[test]
fn a_blank_clamped_past_the_plate_is_measured_per_edge_and_said_in_the_warnings() {
    let mut s = boxed();
    let job = run(&mut s, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "blank_xy": [340.0, 120.0] }))["job"].clone();
    // 160 wide centred at 340 spans 260..420 on a 360 mm plate: 60 mm past +X, nothing else.
    assert_eq!(job["stock"]["past_edges"], json!([0.0, 0.0, 60.0, 0.0]), "{}", job["stock"]);
    let warnings = job["warnings"].as_array().expect("warnings").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(warnings.contains("hangs past the 360 × 240 mm bed"), "{warnings}");
    assert!(warnings.contains("60.0 mm past +X"), "the amount and the edge: {warnings}");

    // The other three edges are the same arithmetic, and each says its own side.
    let mut s = boxed();
    let front = run(&mut s, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "blank_xy": [180.0, 20.0] }))["job"].clone();
    assert_eq!(front["stock"]["past_edges"], json!([0.0, 30.0, 0.0, 0.0]), "100 deep centred at 20 spans -30..70: {}", front["stock"]);
    assert!(front["warnings"].to_string().contains("30.0 mm past −Y"), "{}", front["warnings"]);

    // Square on the plate but too big for it (the case the picture was unit-tested with, and which
    // `check_stock` still refuses by size before a placement is ever asked) reads as both edges.
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({ "stock": [380.0, 260.0, 12.0] }));
    assert!(why.contains("envelope.x"), "a blank the machine cannot take at all is still refused by size: {why}");
}

/// A blank placed off the plate altogether is not a placement on this machine: every point of it
/// is in the air and nothing can be clamped there. The refusal names the plate's own field.
#[test]
fn a_blank_clamped_off_the_plate_altogether_is_refused_by_the_plates_own_field() {
    let mut s = boxed();
    let why = error(&mut s, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "blank_xy": [600.0, 120.0] }));
    assert!(why.contains("bed.x"), "the field the placement broke: {why}");
    assert!(why.contains("0.00..360.00"), "and the plate's own numbers: {why}");
    let why = error(&mut s, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "blank_xy": [180.0, 300.0] }));
    assert!(why.contains("bed.y"), "{why}");
}

/// The placement is where the blank is clamped, not where it is cut: the same job at the plate's
/// centre and 60 mm off it posts byte-identical programs and cuts the same field. This is the
/// invariant the pinned program's sha256 protects, stated where a placement could break it.
#[test]
fn moving_the_blank_on_the_bed_moves_no_toolpath_no_program_and_no_simulation() {
    let build = |blank: Option<[f64; 2]>, name: &str| {
        let mut s = boxed();
        let mut p = json!({ "stock": [160.0, 100.0, 12.0], "tool_diameter": 3.175 });
        if let Some([x, y]) = blank {
            p["blank_xy"] = json!([x, y]);
        }
        run(&mut s, "cam.job.create", p);
        run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
        run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "depth": 0.5 }));
        run(&mut s, "cam.sim.reset", json!({ "cell_mm": 0.4 }));
        let sim = run(&mut s, "cam.sim.run", json!({}));
        let path = scratch("blank-place").join(format!("{name}.nc"));
        // The job faces and pockets 0.5 mm, and the part's own pocket is 2 mm deep: the check
        // refuses it for the 1.5 mm it leaves, and this test is about the blank's placement, so
        // both builds are forced identically.
        run(&mut s, "cam.gcode.export", json!({ "path": path.to_string_lossy(), "force": true }));
        let text = std::fs::read_to_string(&path).expect("the program was written");
        (text, sim["checksum"].as_str().unwrap_or_default().to_string())
    };
    let (centred, centred_sim) = build(None, "centred");
    // 340 puts 60 mm of the blank past the plate's +X edge: a legal setup, a posted program.
    let (off, off_sim) = build(Some([340.0, 120.0]), "off-the-edge");
    assert!(!centred.is_empty(), "the program has bytes");
    // The anchor offsets are the one thing in the header that **must** move with the blank: they are
    // the work zero's distance from the plate's L-brackets, so clamping the blank 60 mm further
    // along +X moves the zero — and the number the operator types — with it. Everything the machine
    // executes must not move, and neither must the rest of the header.
    let anchor_row = |text: &str, id: u8| -> String {
        text.lines().find(|l| l.starts_with(&format!("( anchor {id} "))).unwrap_or_else(|| panic!("no anchor {id} row in:\n{text}")).to_string()
    };
    assert_ne!(anchor_row(&centred, 1), anchor_row(&off, 1), "the blank moved on the plate, so the offset the operator types must move with it");
    // The override header quotes where the material stands in the blank's frame, so it moves with
    // the blank by design; the anchor rows are the clamp's own numbers and are removed here for the
    // same reason. What must not move is the program under them, word for word.
    let body = |text: &str| {
        text[text.find("( solidcraft-cam").expect("the program banner")..]
            .lines()
            .filter(|l| !l.starts_with("( anchor ") && !l.starts_with("( type the X/Y Offset"))
            .collect::<Vec<_>>()
            .join("\n")
    };
    let (centred, off) = (body(&centred), body(&off));
    assert_eq!(off.len(), centred.len(), "the placement changed the program's length");
    assert_eq!(off, centred, "the placement changed the program");
    assert_eq!(off_sim, centred_sim, "the placement changed the simulated field");
}

/// A reopened design replans the blank where it was clamped: the placement is saved with the setup
/// and resolved again against the machine, so the picture after `doc.open` is the picture before it.
#[test]
fn a_reopened_design_plans_the_blank_where_it_was_clamped() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "stock": [160.0, 100.0, 12.0], "blank_xy": [340.0, 120.0] }));
    let path = scratch("blank-place").join("placed.solidcraft");
    let _ = std::fs::remove_file(&path);
    run(&mut s, "file.save", json!({ "path": path }));
    let mut back = Session::default();
    run(&mut back, "doc.open", json!({ "path": path }));
    let reopened = job(&mut back);
    assert_eq!(reopened["job"]["stock"]["blank_xy"], json!([340.0, 120.0]), "{}", reopened["job"]["stock"]);
    assert_eq!(
        reopened["job"]["stock"]["past_edges"],
        json!([0.0, 0.0, 60.0, 0.0]),
        "and replanned against the plate, not trusted: {}",
        reopened["job"]["stock"]
    );
}

// ---------------------------------------------------------------- the air cut

/// The `Z` word of a G-code block, if it carries one.
fn z_of(line: &str) -> Option<f64> {
    line.split_whitespace().find_map(|w| w.strip_prefix('Z').and_then(|n| n.parse::<f64>().ok()))
}

/// The block with every `Z` word taken out: what an air cut must not touch.
fn without_z(line: &str) -> String {
    line.split_whitespace().filter(|w| !w.starts_with('Z')).collect::<Vec<_>>().join(" ")
}

/// The lowest `Z` a program commands, read out of the file itself rather than from the job: the
/// number an operator (or a controller) would get by scanning the G-code.
fn lowest_z(text: &str) -> f64 {
    text.lines().filter(|l| !l.trim_start().starts_with('(')).filter_map(z_of).fold(f64::INFINITY, f64::min)
}

/// An air cut is the cutting program with one number added to every `Z`, and it says so on its
/// first line. Every X/Y word, feed, tool change and line has to be the cutting program's own —
/// that is what makes the file prove *this* post rather than a second code path — and the file's
/// own lowest Z has to be clear of the stock top.
///
/// **The program is one the check refuses, and that pair is the proof.** This pocket is cut over
/// the whole face to the depth the design gives its mouth, so the pass runs half a millimetre past
/// the floor the design leaves under that mouth: `cam.verify` says GOUGE, and the cutting post of
/// this job is refused, naming `pocket-1` and the depth. Its air cut is those same moves at heights
/// where nothing cuts, so the gate judges **that file** — the one the operator runs before the real
/// one — and posts it with no `force`, no prompt and no override in its header. Bending this test
/// onto a shallower pocket so the cutting program passes proves only that a clean program posts; it
/// never exercises the gap between the program that was planned and the file that was written.
#[test]
fn an_air_cut_is_the_same_program_with_every_z_word_lifted() {
    const LIFT: f64 = 30.0;
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    // No `region`: the whole face, cut to the design's pocket depth. Over the pocket's mouth that
    // takes the floor the design leaves there, which is the gouge the gate exists to refuse.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5}));

    // **The cutting post of the same job is refused**, by name, and writes nothing: the air cut
    // below differs from this command by one field.
    let cut_path = scratch("air-cut-cutting").join("cut.nc");
    let _ = std::fs::remove_file(&cut_path);
    let why = error(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy()}));
    assert!(why.contains("GOUGE"), "the verdict leads: {why}");
    assert!(why.contains("pocket-2"), "the operation is named: {why}");
    assert!(why.contains("3.00 mm into the part"), "and how far past the face: {why}");
    assert!(!cut_path.exists(), "a refused cutting post writes no file");

    // Forced, the cutting program exists — the file the air cut has to be the lift of. Its header
    // carries the override, so the line-for-line comparison starts at the program's own banner.
    run(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy(), "force": true}));
    let cut = std::fs::read_to_string(&cut_path).expect("the forced cutting program");
    assert!(cut.contains("POSTED OVER A FAILED CHECK"), "the forced cutting file says what it was written over");

    // **The air cut posts unforced.** The same command plus the lift: the check judged the file it
    // is writing, so the gouge is not a finding about it and there is nothing to override.
    let air_path = scratch("air-cut-lifted").join("air.nc");
    let reply = run(&mut s, "cam.post", json!({"path": air_path.to_string_lossy(), "air_cut_mm": LIFT}));
    assert_eq!(reply["check"]["forced"], false, "the air cut needed no override: {reply}");
    assert!(reply["check"]["failures"].as_array().is_some_and(Vec::is_empty), "and there was nothing to override: {reply}");
    assert_eq!(reply["check"]["verdict"], "OK", "the lift answers the gouge, so this file passes: {reply}");
    // The reply says **which program was judged**: the lift, not the cutting program it came from.
    assert_eq!(reply["check"]["lift_mm"].as_f64(), Some(LIFT), "the check carries the height it judged at: {reply}");
    let air = std::fs::read_to_string(&air_path).expect("the air cut was written unforced");
    assert!(!air.contains("POSTED OVER A FAILED CHECK"), "an air cut over no finding says nothing about one: {air}");
    // The reply reports the shift, so a caller asserts it rather than trusting it.
    assert_eq!(reply["air_cut"]["enabled"], true, "{reply}");
    assert_eq!(reply["air_cut"]["lift_mm"].as_f64(), Some(LIFT), "{reply}");
    assert!(near(reply["air_cut"]["min_z_before"].as_f64().unwrap(), -3.5, 1e-9), "{reply}");
    assert!(near(reply["air_cut"]["min_z_after"].as_f64().unwrap(), -3.5 + LIFT, 1e-9), "{reply}");

    // The banner, first, in the operator's words: the post's own line, so the file and the
    // test cannot disagree about the wording.
    let banner = cam_post::air_cut_banner(LIFT);
    assert!(banner.contains("AIR CUT — nothing is cut, Z shifted +30 mm"), "{banner}");
    assert_eq!(air.lines().next(), Some(banner.as_str()), "the air cut says so on its first line");
    // Then the cutting program, line for line, except the number after every Z. Header comment
    // lines are dropped from **both**: the two files legitimately differ there (the banner, the
    // provenance block's role line and the dry-run note all name or explain the lift), and the
    // claim being tested is about the *program* — every block, feed, tool change and X/Y word.
    let body = |text: &str| -> Vec<String> {
        text.lines().filter(|l| !l.trim_start().starts_with('(')).map(str::to_string).collect()
    };
    let cut_lines = body(&cut);
    let air_lines = body(&air);
    assert_eq!(air_lines.len(), cut_lines.len(), "one line for every line of the program, under the banner");
    let mut zed = 0;
    for (i, (a, c)) in air_lines.iter().zip(&cut_lines).enumerate() {
        assert_eq!(without_z(a), without_z(c), "line {i}: an air cut changes a Z word and nothing else\ncut: {c}\nair: {a}");
        match (z_of(c), z_of(a)) {
            (Some(z0), Some(z1)) => {
                assert!((z1 - (z0 + LIFT)).abs() < 5e-4, "line {i}: Z{z0} + {LIFT} must be Z{z1}: {a}");
                zed += 1;
            }
            (None, None) => {}
            other => panic!("line {i}: the Z words are on different lines: {other:?}\ncut: {c}\nair: {a}"),
        }
    }
    assert!(zed > 4, "the program has Z words to lift: {zed}");
    // Same moves, same tool changes: nothing but Z moved.
    assert_eq!(
        cut_lines.iter().filter(|l| l.starts_with("M6")).count(),
        air_lines.iter().filter(|l| l.starts_with("M6")).count(),
        "the tool changes are unchanged"
    );
    assert_eq!(
        cut_lines.iter().filter(|l| l.starts_with('G')).count(),
        air_lines.iter().filter(|l| l.starts_with('G')).count(),
        "the motion blocks are unchanged"
    );
    // And the file's own lowest Z, read out of the file, is above the stock top (Z0) by the tool's
    // own cutting length — the margin the lift was held to.
    let low = lowest_z(&air);
    assert!(low >= 0.0, "an air cut must not reach the stock: the file's lowest Z is {low}");
    assert!(
        near(low, reply["air_cut"]["min_z_after"].as_f64().expect("min_z_after"), 1e-3),
        "the reply and the file agree: {low} vs {}",
        reply["air_cut"]["min_z_after"]
    );
    assert!(lowest_z(&cut) < 0.0, "the cutting program does reach the stock: {}", lowest_z(&cut));

    // **The sheet says which program was checked too**, in the same numbers. Asking it for a check
    // while the page describes the air cut judges the air cut — a sheet that put a verdict on the
    // cutting program under a banner saying nothing is cut would leave the reader to guess which
    // program `OK` was about.
    let sheet = run(&mut s, "cam.setup.sheet", json!({ "verify": true }));
    assert_eq!(sheet["sheet"]["check"]["lift_mm"].as_f64(), Some(LIFT), "the sheet's check carries the lift it judged at: {sheet}");
    assert_eq!(sheet["sheet"]["check"]["verdict"], "OK", "and the air cut is what it judged: {sheet}");
    let page: Vec<&str> = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect();
    assert!(page.join("\n").contains("judged as the air cut"), "the page says which program: {}", page.join("\n"));
    assert!(page.join("\n").contains("checked as the air cut"), "and so does the banner line: {}", page.join("\n"));
}

/// **The lift is not a blanket pass.** It answers the findings that are statements about `Z` — a
/// gouge, a rapid through material, a cut below the table — and it cannot answer the bench. A clamp
/// standing in the air where the lifted program flies is still a clamp, and an air cut that would
/// drive the tool through it is refused, with the clamp and the part of the tool named: that file
/// would crash the machine just as surely as the cutting one.
#[test]
fn an_air_cut_that_still_meets_a_clamp_is_refused_with_the_clamp_named() {
    const LIFT: f64 = 30.0;
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5}));
    // A stop block clamped over the blank's -X edge, 30 mm proud of the stock top: the cutting
    // program's flutes are already in it, and lifting the program to run it in air does not move
    // the block. Anything the lift could answer, the block is not one of them.
    run(
        &mut s,
        "cam.fixture.set",
        json!({ "fixtures": [{
            "name": "clamp",
            "kind": "box",
            "min": [-34.0, -10.0, -10.0],
            "max": [-26.0, 10.0, 30.0],
            "margin": 0.0
        }] }),
    );
    // The tool's whole stack, stated: 17 mm of flute on a 40 mm tool, so the finding names the part
    // of the tool that would meet the clamp rather than a vague "the tool".
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [{ "number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 9000, "flute_length": 17.0, "overall_length": 40.0 }] }),
    );
    let check = run(&mut s, "cam.verify", json!({}));
    // The clamp is real at the cutting heights too — it stands through them — so the cutting check
    // finds it as well; what this test is about is that lifting the program does not make it go
    // away. The findings are capped, so the count is what is asserted here.
    assert!(check["checked"]["fixture_moves"].as_u64().unwrap_or(0) > 0, "the clamp is in the cutting program's way: {check}");

    let path = scratch("air-cut-clamp").join("air.nc");
    let _ = std::fs::remove_file(&path);
    let why = error(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "air_cut_mm": LIFT}));
    // Which program the refusal is about, and the lift it was judged at.
    assert!(why.contains("the air cut (every Z word 30 mm higher)"), "the refusal says which file it refused: {why}");
    assert!(why.contains("FIXTURE"), "the verdict is the clamp's: {why}");
    // The clamp, by name, and the height it was met at — above the stock top, where only the
    // lifted program goes: the lift did not move the block, so the file would still crash.
    let at = why.split("vs. clamp at Z ").nth(1).and_then(|r| r.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).next());
    let z: f64 = at.and_then(|z| z.parse().ok()).unwrap_or_else(|| panic!("the finding names the height it met the clamp at: {why}"));
    assert!(z > 0.0, "the tool met the clamp at Z{z}, above the stock top — a height only the lift reaches: {why}");
    assert!(!path.exists(), "a refused air cut writes no file");
}

/// A lift that would still put the cutter into the stock is refused, and the refusal names the
/// numbers that failed: the deepest point, the lift, the stock top and the margin it has to clear.
#[test]
fn a_lift_that_still_cuts_is_refused_by_name() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let path = scratch("air-cut-refused").join("air.nc");
    // The deepest point is Z-3.5 and the cutter's flutes are the planner's 12 mm, so the lift has
    // to be at least 15.5 mm: six is a lift that still cuts.
    let why = error(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "air_cut_mm": 6.0}));
    assert!(why.contains("still reach the stock"), "{why}");
    assert!(why.contains("Z-3.500"), "the deepest point is named: {why}");
    assert!(why.contains("Z2.500"), "where a 6 mm lift puts it is named: {why}");
    assert!(why.contains("12.000"), "the margin it has to clear is named: {why}");
    assert!(why.contains("15.5"), "the lift that would clear it is named: {why}");
    assert!(!path.exists(), "a refused air cut writes no file");

    // A lift that is not a lift at all is refused too, before any of that.
    let why = error(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "air_cut_mm": 0.0}));
    assert!(why.contains("positive number"), "{why}");
    let why = error(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "air_cut": true, "air_cut_mm": 30.0}));
    assert!(why.contains("not both"), "{why}");
}

/// `air_cut: true` lifts by the job's own clearance height — the height the program already parks
/// at — and a program posted without asking for one says `enabled: false` so a caller can tell the
/// two apart without reading the file.
#[test]
fn the_boolean_air_cut_lifts_by_the_jobs_own_clearance() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let view = job(&mut s);
    let park = view["job"]["clearance"]["park_z"].as_f64().expect("the job's park height");
    let path = scratch("air-cut-default").join("air.nc");
    let reply = run(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "air_cut": true}));
    assert_eq!(reply["air_cut"]["lift_mm"].as_f64(), Some(park), "{reply}");
    assert!(near(reply["air_cut"]["min_z_after"].as_f64().unwrap(), -3.5 + park, 1e-9), "{reply}");

    // The cutting program also reports, and says it is not an air cut.
    let plain = run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    assert_eq!(plain["air_cut"]["enabled"], false, "{plain}");
    assert_eq!(plain["air_cut"]["lift_mm"].as_f64(), Some(0.0), "{plain}");
    assert_eq!(plain["air_cut"]["min_z_after"].as_f64(), plain["air_cut"]["min_z_before"].as_f64(), "{plain}");
}

/// **A dry run is the air-cut twin beside the program, not the program itself.** One request names
/// the cutting file's path; the file it writes is that path with `_dryrun` before the extension,
/// the cutting file is never opened, and the twin differs from it in nothing but its `Z` words and
/// its header. This is the whole point of the mode: an operator rehearses the program they mean to
/// cut without risking the file they posted.
#[test]
fn a_dry_run_writes_the_twin_beside_the_cutting_file_and_leaves_it_untouched() {
    const LIFT: f64 = 16.0;
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let dir = scratch("dry-run-twin");
    let cut_path = dir.join("part.nc");
    let _ = std::fs::remove_file(&cut_path);
    let twin_path = dir.join("part_dryrun.nc");
    let _ = std::fs::remove_file(&twin_path);

    // The cutting program, posted first: the file the twin has to leave alone.
    let cut = std::fs::read_to_string(
        run(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy()}))
            .get("path")
            .and_then(Value::as_str)
            .map(str::to_string)
            .map(std::path::PathBuf::from)
            .expect("the cutting program's path"),
    )
    .expect("the cutting program was written");
    let cut_bytes = std::fs::read(&cut_path).expect("the cutting file's bytes");

    // One dry-run request, naming the cutting file.
    let reply = run(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy(), "dry_run": true, "air_cut_mm": LIFT}));
    assert_eq!(reply["dry_run"], true, "{reply}");
    assert_eq!(reply["source"].as_str(), Some(cut_path.to_string_lossy().as_ref()), "the twin names its source: {reply}");
    assert_eq!(reply["path"].as_str(), Some(twin_path.to_string_lossy().as_ref()), "the twin goes beside the program: {reply}");
    assert_eq!(reply["air_cut"]["lift_mm"].as_f64(), Some(LIFT), "{reply}");
    assert!(twin_path.exists(), "the twin is a file");
    // **The cutting file is untouched** — byte for byte, not merely still present.
    assert_eq!(std::fs::read(&cut_path).expect("the cutting file is still there"), cut_bytes, "a dry run never writes the cutting file");

    // The twin says what it is, in its first two lines: the banner states the lift, the note names
    // the program it rehearses and says that program is unchanged.
    let dry = std::fs::read_to_string(&twin_path).expect("the dry run");
    let head: Vec<&str> = dry.lines().take(10).collect();
    assert!(head[0].starts_with("(AIR CUT"), "the lift is the first line of the file: {head:?}");
    assert!(
        head.iter().any(|l| l.contains("DRY RUN — the air-cut twin of")),
        "the header says it is the twin: {head:?}"
    );
    assert!(
        head.iter().any(|l| l.contains(&cut_path.to_string_lossy().to_string())),
        "and which program it twins: {head:?}"
    );

    // **Only Z words and header lines changed.** Every parenthesised header line is dropped from
    // both files; what is left must be the same blocks in the same order, differing only in Z.
    let body = |text: &str| -> Vec<String> { text.lines().filter(|l| !l.trim_start().starts_with('(')).map(str::to_string).collect() };
    let (cut_lines, dry_lines) = (body(&cut), body(&dry));
    assert_eq!(cut_lines.len(), dry_lines.len(), "the twin is the same program: one line for every line");
    let mut zed = 0;
    for (i, (c, a)) in cut_lines.iter().zip(&dry_lines).enumerate() {
        assert_eq!(without_z(c), without_z(a), "line {i}: a dry run changes a Z word and nothing else\ncut: {c}\ndry: {a}");
        match (z_of(c), z_of(a)) {
            (Some(z0), Some(z1)) => {
                assert!((z1 - (z0 + LIFT)).abs() < 5e-4, "line {i}: Z{z0} + {LIFT} must be Z{z1}: {a}");
                zed += 1;
            }
            (None, None) => {}
            other => panic!("line {i}: the Z words are on different lines: {other:?}"),
        }
    }
    assert!(zed > 4, "the program has Z words to lift: {zed}");
    // The reply's deepest point is the file's, and the file's lowest word is the cutting one plus
    // the lift — the acceptance arithmetic, read on both texts.
    let low = lowest_z(&dry);
    assert!(near(low, lowest_z(&cut) + LIFT, 5e-4), "the twin's lowest Z is the cutting file's plus {LIFT}: {low} vs {}", lowest_z(&cut));
    assert!(near(reply["air_cut"]["min_z_after"].as_f64().unwrap(), low, 1e-3), "the reply and the twin agree: {reply}");
}

/// A dry run with no lift named lifts by **the least that clears the stock**: the engine measures
/// the cutting program's own lowest word and adds exactly the flute length, so the operator's one
/// press produces a file that can be run rather than a refusal to read.
#[test]
fn a_dry_run_with_no_lift_lifts_by_the_least_that_clears() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let dir = scratch("dry-run-least");
    let cut_path = dir.join("part.nc");
    let _ = std::fs::remove_file(&cut_path);
    let reply = run(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy(), "dry_run": true}));
    // The planner's default flute is 12 mm and this pocket's floor is Z-3.5, so the least lift is
    // 15.5 mm; the twin's lowest point then stands at Z12, exactly the flute above the stock top.
    assert_eq!(reply["air_cut"]["lift_mm"].as_f64(), Some(15.5), "{reply}");
    assert!(near(reply["air_cut"]["min_z_after"].as_f64().unwrap(), 12.0, 1e-6), "{reply}");
    assert!(near(reply["air_cut"]["minimum_lift_mm"].as_f64().unwrap(), 15.5, 1e-6), "{reply}");
    assert!(dir.join("part_dryrun.nc").exists(), "the twin is written beside the program");
    assert!(!cut_path.exists(), "and the cutting program a dry run never asked for is not invented");
}

/// **A lift that leaves flute in the material is refused, with the number that would work.** It is
/// the same rule as the air cut's, applied to the dry run: a twin that still cuts is worse than no
/// twin, because the operator would believe they rehearsed the part.
#[test]
fn a_dry_run_lift_that_would_still_cut_is_refused_with_the_number_that_would_work() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let dir = scratch("dry-run-refused");
    let cut_path = dir.join("part.nc");
    let twin_path = dir.join("part_dryrun.nc");
    let _ = std::fs::remove_file(&cut_path);
    let _ = std::fs::remove_file(&twin_path);
    let why = error(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy(), "dry_run": true, "air_cut_mm": 6.0}));
    assert!(why.contains("still reach the stock"), "{why}");
    assert!(why.contains("Z-3.500"), "the file's own lowest word is named: {why}");
    assert!(why.contains("Z2.500"), "where the lift puts it is named: {why}");
    assert!(why.contains("15.5"), "and the lift that would clear it: {why}");
    assert!(!twin_path.exists(), "a refused dry run writes no twin");
    assert!(!cut_path.exists(), "and does not create the cutting file either");
}

/// The dry run's numbers are in the header and in the reply's view of the file, not in a second
/// English sentence the panel has to keep in step: `minimum_lift_mm` is what a too-small request is
/// corrected with, and a cutting program reports it too so the panel can offer it before a press.
#[test]
fn the_air_cut_view_reports_the_least_lift_and_the_files_own_range() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let dir = scratch("dry-run-view");
    let cut_path = dir.join("part.nc");
    let plain = run(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy()}));
    assert_eq!(plain["air_cut"]["enabled"], false, "{plain}");
    assert!(near(plain["air_cut"]["minimum_lift_mm"].as_f64().unwrap(), 15.5, 1e-6), "{plain}");
    let lifted = run(&mut s, "cam.post", json!({"path": cut_path.to_string_lossy(), "dry_run": true, "air_cut_mm": 20.0}));
    assert_eq!(lifted["air_cut"]["enabled"], true, "{lifted}");
    assert!(near(lifted["air_cut"]["min_z_before"].as_f64().unwrap(), -3.5, 1e-6), "{lifted}");
    assert!(near(lifted["air_cut"]["min_z_after"].as_f64().unwrap(), 16.5, 1e-6), "{lifted}");
    // The peak is lifted too: the file's highest word (the tool-change park, higher than the
    // plan's clearance plane) plus the same lift, which the view reads out of the text.
    let peak = lifted["air_cut"]["max_z_after"].as_f64().expect("the lifted peak");
    assert!(peak > lifted["air_cut"]["min_z_after"].as_f64().unwrap(), "{lifted}");
    assert!(near(peak - 20.0, std::fs::read_to_string(&cut_path).map(|t| {
        t.lines().filter_map(z_of).fold(f64::NEG_INFINITY, f64::max)
    }).unwrap(), 1e-6), "{lifted}");
}

/// The sheet and the SD card travel together: a program posted as an air cut goes to the top of the
/// setup sheet in the program's own words, and posting a cutting program takes it away again.
#[test]
fn the_setup_sheet_carries_the_air_cut_line_at_its_top() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let path = scratch("air-cut-sheet").join("air.nc");
    run(&mut s, "cam.post", json!({"path": path.to_string_lossy(), "air_cut_mm": 20.0}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let lines: Vec<&str> = sheet["text"].as_array().expect("text").iter().map(|l| l.as_str().unwrap_or("")).collect();
    assert_eq!(lines.first().copied(), Some("(AIR CUT — nothing is cut, Z shifted +20 mm)"), "at the very top: {lines:?}");
    assert!(lines.iter().any(|l| l.contains("SETUP SHEET")), "and the sheet is still the sheet");
    assert_eq!(sheet["sheet"]["air_cut"]["lift_mm"].as_f64(), Some(20.0), "{sheet}");
    // The page says it too, above everything the header prints.
    let page_path = scratch("air-cut-sheet").join("s.html");
    run(&mut s, "cam.setup.sheet", json!({"path": page_path.to_string_lossy()}));
    let html = std::fs::read_to_string(&page_path).expect("the page was written");
    assert!(html.contains("AIR CUT — nothing is cut, Z shifted +20 mm"), "{html}");
    assert!(
        html.find("AIR CUT").unwrap_or(usize::MAX) < html.find("<header>").unwrap_or(usize::MAX),
        "the air cut is at the top of the page, before the header: {html}"
    );

    // A cutting program takes the line away: the sheet describes the file that was last posted.
    run(&mut s, "cam.post", json!({"path": path.to_string_lossy()}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let lines: Vec<&str> = sheet["text"].as_array().expect("text").iter().map(|l| l.as_str().unwrap_or("")).collect();
    assert!(!lines.iter().any(|l| l.contains("AIR CUT")), "a program that cuts is not described as an air cut: {lines:?}");
    assert!(sheet["sheet"].get("air_cut").is_none(), "{sheet}");
}

// ---------------------------------------------------------------- cam.verify: the ways a program crashes

/// The pinned sub-region job is the check's own control: a real pocket on a real plate, cut to the
/// design's own floor. The table, the plate and the clamp holes are the ones the machine profile
/// publishes, so this is the end-to-end proof that the checks know the bench without crying wolf
/// on correct work — and the complement check still says the one true thing about this job: it
/// never faces the blank, so the 0.5 mm the stock carries over the plate's top is still there.
#[test]
fn the_pinned_job_keeps_the_pocket_off_the_part_and_names_the_skin_it_never_faced() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let check = run(&mut s, "cam.verify", json!({}));
    assert!(findings_of_kind(&check, "gouge").is_empty(), "the pocket bottoms out on the part: {check}");
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "the unfaced 0.5 mm is the one true finding: {check}");
    let missed = findings_of_kind(&check, "missed_material");
    assert_eq!(missed.len(), 1, "one place: the plate's whole top: {check}");
    assert_eq!(missed[0]["severity"], "failure", "material over the part is a refusal, not advice: {}", missed[0]);
    assert_eq!(check["warnings"].as_u64(), Some(0), "and nothing to warn about: {check}");
    assert_eq!(check["checked"]["below_table_moves"].as_u64(), Some(0), "{check}");
    // The bench it judged against is the machine profile's own, said out loud.
    let limits = check["limits"].to_string();
    assert!(limits.contains("the blank's own underside"), "the table is named: {limits}");
    assert!(limits.contains("360 × 240 mm bed"), "and the plate: {limits}");
    assert!(limits.contains("tapped holes"), "and what the clamp check is: {limits}");
}

/// The guard in front of the check: a safe Z below the blank's top is refused when the job is
/// created, because every rapid at that height travels through material that is still standing —
/// the crash `rapid_into_material` names, and whose unit test builds such a program by hand.
#[test]
fn a_safe_z_below_the_blank_is_refused_before_it_is_planned() {
    let (mut s, top) = plate_with_pocket();
    let why = error(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tool_diameter": 3.175, "rpm": 9000, "feed": 889, "plunge": 381,
               "stepdown": 1.016, "stepover": 1.27, "material": "aluminum_6061", "safe_z": -1.0}),
    );
    assert!(why.contains("safe_z"), "the field is named: {why}");
    assert!(why.contains("above the stock top"), "and why: {why}");
}

/// The planner is the first guard: a floor past the bottom of the stock is refused when it is
/// asked for, so a planned job cannot reach the table by accident. `below_table` is the backstop
/// for a program that got there another way, and its unit test builds one.
#[test]
fn a_floor_past_the_bottom_of_the_stock_is_refused_before_it_is_planned() {
    let (mut s, _) = pocketed_plate();
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 12.0, "side": "outside"}));
    assert!(why.contains("past the bottom of the stock"), "{why}");
    assert!(why.contains("12.000"), "the depth it refused is named: {why}");
}

/// A warning is not a failure: a job whose chip load is three times what aluminum takes is
/// reported, counted, and posted — and the check changes no byte of the program.
#[test]
fn a_chip_load_warning_is_reported_counted_and_never_blocks_a_post() {
    let (mut s, _) = plate_with_pocket();
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Plate", "index": top}, "tool_diameter": 3.175, "flutes": 2, "rpm": 1000, "feed": 2900, "plunge": 381,
               "stepdown": 1.016, "stepover": 1.27, "material": "aluminum_6061"}),
    );
    // A facing pass takes the blank's own 0.5 mm, so the program is complete and the only thing
    // left to report is advice.
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "OK", "a warning is not a failure: {check}");
    assert!(check["warnings"].as_u64().unwrap_or(0) >= 1, "{check}");
    let chip: Vec<&Value> = check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "chipload").collect();
    assert!(!chip.is_empty(), "{check}");
    assert!(chip.iter().all(|c| c["severity"] == "warning"), "advice, every one: {chip:?}");
    assert!(chip[0]["why"].as_str().is_some_and(|w| w.contains("aluminum")), "the band is named: {}", chip[0]["why"]);
    assert!(chip[0]["why"].as_str().is_some_and(|w| w.contains("2900")), "and the feed that is too heavy: {}", chip[0]["why"]);

    // Posting is not blocked, and the program is the one the job always posted: a chip-load
    // warning is advice, and advice does not reach the G-code.
    let with = scratch("chipload").join("warned.nc");
    let view = run(&mut s, "cam.gcode.export", json!({"path": with.to_string_lossy(), "verify": true}));
    assert!(view["bytes"].as_u64().unwrap_or(0) > 1000, "{view}");
    // The gate ran and had nothing to stop: the warning is in the reply, and nothing was overridden.
    assert_eq!(view["check"]["verdict"], "OK", "a warning is not a failure: {view}");
    assert_eq!(view["check"]["forced"], false, "{view}");
    assert!(view["check"]["failures"].as_array().is_some_and(Vec::is_empty), "{view}");
    assert!(view["check"]["warnings"].as_array().is_some_and(|w| !w.is_empty()), "the warning is in the reply: {view}");
    let warned = std::fs::read_to_string(&with).expect("the warned program");
    let plain_path = scratch("chipload").join("plain.nc");
    run(&mut s, "cam.gcode.export", json!({"path": plain_path.to_string_lossy()}));
    let plain = std::fs::read_to_string(&plain_path).expect("the plain program");
    assert_eq!(program_body(&warned), program_body(&plain), "the check changed the posted program");
}

/// The sheet an operator carries to the machine prints the check when asked: the failures that
/// stop a post and the warnings that do not are two lists under two words, because they are two
/// different decisions.
#[test]
fn the_setup_sheet_prints_the_checks_failures_and_warnings_as_two_lists() {
    let (mut s, _) = pocketed_plate();
    // A pocket planned 6 mm into a 3.5 mm pocket: the tool goes through the floor the design
    // leaves. It plans — the planner cuts what it is told — and the check is what catches it.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 6.0, "region": {"loops": [2]}}));
    let check = run(&mut s, "cam.verify", json!({}));
    assert_ne!(check["verdict"], "OK", "a floor cut through is not a clean program: {check}");

    let sheet = run(&mut s, "cam.setup.sheet", json!({"verify": true}));
    let check = &sheet["sheet"]["check"];
    assert_ne!(check["verdict"], "OK", "{sheet}");
    let failures = check["failures"].as_array().expect("failures");
    assert!(!failures.is_empty(), "{check}");
    let first = failures[0].as_str().expect("a line");
    assert!(first.contains(" · "), "the kind leads, then the operation and the move: {failures:?}");
    assert!(first.contains("move"), "and the move: {failures:?}");
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text.contains("PROGRAM CHECK"), "{text}");
    assert!(text.contains("FAIL "), "{text}");
    assert!(text.contains("failure(s) — each one stops a post"), "{text}");

    // The printable page says the same two words.
    let dir = scratch("sheet-check");
    let page = dir.join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({"path": page.to_string_lossy(), "verify": true}));
    let html = std::fs::read_to_string(&page).expect("the page was written");
    assert!(html.contains("<h2>Program check</h2>"), "{html}");
    assert!(html.contains("<b>FAIL</b>"), "{html}");

    // Not asked for, the page is what it always was: no check section at all.
    let plain = run(&mut s, "cam.setup.sheet", json!({}));
    assert!(plain["sheet"].get("check").is_none(), "{plain}");
    let text = plain["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(!text.contains("PROGRAM CHECK"), "{text}");
}

// ---------------------------------------------------------------------------------------------
// Mounting holes: the machine's plate, picked on the table, drilled where the bed says they are.
// ---------------------------------------------------------------------------------------------

/// A job over a 160 mm square blank clamped at the middle of the plate, with a Ø5 drill in T2.
///
/// This is the mounting-hole case: no CAM plan and no part feature, just the bed's own positions
/// and one depth. The blank is centred on the plate, so the plate-frame coordinates of a hole and
/// its stock-frame ones differ by the plate's centre — which is exactly what the tests below
/// assert, from the profile, not from a number typed into the test.
fn mounting_job() -> Session {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [160.0, 160.0, 12.0],
            "tools": [{"number": 2, "kind": "drill", "diameter": 5.0, "shank": 3.175, "rpm": 9000, "plunge": 120, "flute_length": 12.0}]
        }),
    );
    s
}

/// One word of a G-code line, e.g. `X25` on `G1 X25 Y35 Z-8`.
fn word(line: &str, letter: char) -> Option<f64> {
    line.split_whitespace().find_map(|w| w.strip_prefix(letter).and_then(|v| v.parse().ok()))
}

/// The plate's own record of one hole, out of the profile `machine.rs` parsed — the authority the
/// drill's coordinates must come from.
fn bed_hole(id: &str) -> crate::machine::BedHole {
    let profile = crate::machine::profile(crate::machine::DEFAULT_PROFILE).expect("the Carvera C1 profile");
    profile.bed.holes.into_iter().find(|h| h.id == id).unwrap_or_else(|| panic!("the profile publishes hole {id}"))
}

#[test]
fn three_plate_holes_on_a_160_blank_are_drilled_where_the_bed_says() {
    let mut s = mounting_job();
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0, "bed_holes": ["D4", "D5", "D6"], "tool": 2}));
    let op = &view["job"]["operations"][0];
    assert_eq!(op["op"], "drill", "{op}");
    // Three holes, by the ids the operator reads off the table.
    let bed = op["bed_holes"].as_array().expect("bed holes");
    assert_eq!(bed.len(), 3, "{op}");
    let blank = view["job"]["stock"]["blank_xy"].as_array().expect("blank");
    let (bx, by) = (blank[0].as_f64().unwrap(), blank[1].as_f64().unwrap());
    for (i, id) in ["D4", "D5", "D6"].iter().enumerate() {
        let hole = bed_hole(id);
        let at = bed[i]["at"].as_array().expect("at");
        assert_eq!(bed[i]["id"], *id, "{op}");
        // The plate's own numbers, in the job's frame: X and Y on the blank's centre. Checked to
        // 0.01 mm as the card asks — a bed change moves this assertion with it.
        assert!(
            (at[0].as_f64().unwrap() - (hole.x - bx)).abs() <= 0.01,
            "{id} X: bed says {}, the drill is at {} in the blank frame",
            hole.x - bx,
            at[0]
        );
        assert!(
            (at[1].as_f64().unwrap() - (hole.y - by)).abs() <= 0.01,
            "{id} Y: bed says {}, the drill is at {} in the blank frame",
            hole.y - by,
            at[1]
        );
        assert_eq!(bed[i]["depth"], 8.0, "the operation's depth is every hole's: {op}");
        assert_eq!(bed[i]["bore"], hole.d, "the hole's bore is the plate's: {op}");
    }

    // The planned motion: one drill per hole, no more than three pecks in any of them, and every
    // rapid above the stock's top.
    let path = run(&mut s, "cam.path", json!({}));
    let moves = path["moves"].as_array().expect("moves");
    let mut at_floor: Vec<(f64, f64)> = Vec::new();
    let mut pecks: Vec<((i64, i64), usize)> = Vec::new();
    for m in moves {
        let end = m["end"].as_array().expect("end");
        let (x, y, z) = (end[0].as_f64().unwrap(), end[1].as_f64().unwrap(), end[2].as_f64().unwrap());
        if m["kind"] == "rapid" {
            assert!(z >= -1e-9, "a rapid below the stock's top: {m}");
            continue;
        }
        let key = (x.round() as i64, y.round() as i64);
        match pecks.iter_mut().find(|(k, _)| *k == key) {
            Some((_, n)) => *n += 1,
            None => pecks.push((key, 1)),
        }
        if (z + 8.0).abs() < 1e-6 {
            at_floor.push((x, y));
        }
    }
    at_floor.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    at_floor.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-3 && (a.1 - b.1).abs() < 1e-3);
    assert_eq!(at_floor.len(), 3, "exactly three holes reach the floor: {at_floor:?}");
    assert_eq!(pecks.len(), 3, "three holes were drilled, not more: {pecks:?}");
    for ((x, y), n) in &pecks {
        assert!(*n <= 3, "the hole at ({x}, {y}) took {n} pecks, more than the card allows");
    }
    // Two 4 mm pecks per 8 mm hole on a 12 mm flute: the half-flute rule, not one plunge.
    assert!(pecks.iter().all(|(_, n)| *n == 2), "an 8 mm hole on a 12 mm flute is two pecks: {pecks:?}");

    // And the program: three holes at the bed's coordinates, no canned cycle, rapids clear.
    let dir = scratch("bed-drill");
    let file = dir.join("mount.nc");
    // A drilling job leaves the plate's top standing: the check says so, and this test is about
    // where the holes land, so it forces.
    run(&mut s, "cam.gcode.export", json!({"path": file.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(&file).expect("the program was written");
    for banned in ["G73", "G81", "G82", "G83"] {
        assert!(!text.contains(banned), "the controller ignores {banned}, so it must not be in the program:\n{text}");
    }
    let deep: Vec<(String, f64, f64)> = {
        // The post writes a plunge as `G1 Z-8` under the `G0 X.. Y..` that positioned the hole, so
        // X and Y are modal: the line that names the floor is matched with the last position above
        // it, which is exactly how the machine reads the file.
        let mut at = (f64::NAN, f64::NAN);
        let mut found: Vec<(String, f64, f64)> = Vec::new();
        for line in text.lines() {
            let line = line.trim_start();
            if let Some(x) = word(line, 'X') {
                at.0 = x;
            }
            if let Some(y) = word(line, 'Y') {
                at.1 = y;
            }
            if line.starts_with("G1") && line.contains("Z-8") {
                found.push((line.to_string(), at.0, at.1));
            }
        }
        found
    };
    assert_eq!(deep.len(), 3, "one final peck per hole in the program: {deep:?}");
    for (i, id) in ["D4", "D5", "D6"].iter().enumerate() {
        let hole = bed_hole(id);
        // The program's X0 Y0 is the blank's bottom-left corner at its top.
        let (px, py) = (hole.x - (bx - 80.0), hole.y - (by - 80.0));
        let (line, gx, gy) = &deep[i];
        assert!(
            (gx - px).abs() <= 0.01 && (gy - py).abs() <= 0.01,
            "{id} is posted at ({px:.2}, {py:.2}) and the program says {line} at ({gx}, {gy})"
        );
    }
    // Every rapid in the program ends at or above the stock's top.
    for line in text.lines().filter(|l| l.trim_start().starts_with("G0")) {
        if let Some(z) = word(line, 'Z') {
            assert!(z >= -1e-9, "a rapid into the stock: {line}");
        }
    }
}

#[test]
fn a_plate_hole_outside_the_blank_stops_the_post_and_names_the_hole() {
    let mut s = mounting_job();
    // P1 sits at the plate's near edge; the 160 mm blank centred on the plate does not reach it.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0, "bed_holes": ["D4", "P1"], "tool": 2}));
    assert_eq!(view["job"]["operations"][0]["bed_holes"].as_array().map(Vec::len), Some(2), "the toolpath shows the mistake: {view}");
    let why = error(&mut s, "cam.gcode.export", json!({"path": scratch("bed-off").join("off.nc").to_string_lossy()}));
    assert!(why.contains("P1"), "the refusal names the hole, in the bed's own id: {why}");
    assert!(why.contains("outside"), "and says what is wrong with it: {why}");
    assert!(why.contains("160.00"), "and the blank it is outside of: {why}");
}

#[test]
fn a_hole_with_its_own_depth_is_drilled_that_deep_and_the_rest_at_the_operations() {
    let mut s = mounting_job();
    // A fixture on a step: D4 six deep, the others eight.
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0, "bed_holes": ["D4", {"id": "D5", "depth": 6.0}], "tool": 2}));
    let path = run(&mut s, "cam.path", json!({}));
    let floors: Vec<(f64, f64, f64)> = path["moves"]
        .as_array()
        .expect("moves")
        .iter()
        .filter(|m| m["kind"] != "rapid")
        .map(|m| {
            let end = m["end"].as_array().expect("end");
            (end[0].as_f64().unwrap(), end[1].as_f64().unwrap(), end[2].as_f64().unwrap())
        })
        .filter(|(_, _, z)| (z + 8.0).abs() < 1e-6 || (z + 6.0).abs() < 1e-6)
        .collect();
    let d4 = bed_hole("D4");
    let d5 = bed_hole("D5");
    let blank = run(&mut s, "cam.job", json!({}))["job"]["stock"]["blank_xy"].as_array().cloned().expect("blank");
    let (bx, by) = (blank[0].as_f64().unwrap(), blank[1].as_f64().unwrap());
    let deep = floors.iter().find(|f| (f.0 - (d4.x - bx)).abs() < 1e-3).expect("D4 was drilled");
    let shallow = floors.iter().find(|f| (f.0 - (d5.x - bx)).abs() < 1e-3).expect("D5 was drilled");
    assert!((deep.2 + 8.0).abs() < 1e-6, "D4 keeps the operation's 8 mm: {floors:?} at Y {}", d4.y - by);
    assert!((shallow.2 + 6.0).abs() < 1e-6, "D5 has its own 6 mm: {floors:?}");
}

#[test]
fn a_hole_the_plate_does_not_have_is_refused_with_the_ids_it_does() {
    let mut s = mounting_job();
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0, "bed_holes": ["ZZ9"], "tool": 2}));
    assert!(why.contains("ZZ9"), "the id asked for: {why}");
    assert!(why.contains("D4"), "and the ids there are: {why}");
    // The same hole twice is one hole and a question, never two drills.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0, "bed_holes": ["D4", "d4"], "tool": 2}));
    assert!(why.contains("twice"), "{why}");
}

#[test]
fn the_setup_sheet_names_the_plate_holes_with_the_ids_on_the_table() {
    let mut s = mounting_job();
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "depth": 8.0, "bed_holes": ["D4", "D5", "D6"], "tool": 2}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text.contains("bed holes D4, D5, D6"), "the sheet prints the ids the operator reads off the table:\n{text}");
    let page = scratch("bed-sheet").join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({"path": page.to_string_lossy()}));
    let html = std::fs::read_to_string(&page).expect("the page was written");
    assert!(html.contains("D4, D5, D6"), "and so does the printable page:\n{html}");
}

// ------------------------------------------------- the peck cycle: material, and the clear between

/// A plate-hole job with one Ø3 drill and 12 mm of flute in a **stated** material — the same blank
/// and the same bit in every material, so the only difference between two rows is what the hole is
/// drilled into.
///
/// A material of `""` is a job that states none at all: the field the document keeps is empty, which
/// is what a design written before the field existed reads as, and what this planner must keep
/// behaving as it did before it read one.
fn pecked_job(material: &str) -> Session {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [160.0, 160.0, 12.0],
            "material": material,
            "tools": [{"number": 2, "kind": "drill", "diameter": 3.0, "shank": 3.175, "rpm": 9000, "plunge": 120, "flute_length": 12.0}]
        }),
    );
    s
}

/// Drill one 10 mm deep plate hole in a stated material and report the planned peck cycle: every
/// plunge as `(where it started from, where it reached)`, every rapid after the first plunge, and
/// the operation row's own words.
///
/// A plunge is a cutting move; a rapid after it is part of the way out and back. All of it is read
/// off `cam.path`, which is the program the simulator and the viewport are given.
fn planned_peck(material: &str) -> (Vec<(Option<f64>, f64)>, Vec<f64>, Vec<String>) {
    planned_peck_at(material, 10.0)
}

/// The same, for a hole of `depth` mm: the depth is the other half of the peck rule, because a
/// hole no deeper than one bite is not pecked at all.
fn planned_peck_at(material: &str, depth: f64) -> (Vec<(Option<f64>, f64)>, Vec<f64>, Vec<String>) {
    let mut s = pecked_job(material);
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "id": "holes", "depth": depth, "bed_holes": ["D4"], "tool": 2}));
    let notes = view["job"]["operations"][0]["notes"]
        .as_array()
        .map(|n| n.iter().filter_map(Value::as_str).map(str::to_string).collect())
        .unwrap_or_default();
    let path = run(&mut s, "cam.path", json!({}));
    let mut moves: Vec<(bool, f64)> = Vec::new();
    for m in path["moves"].as_array().expect("moves") {
        if m["op"] != "holes" {
            continue;
        }
        moves.push((m["kind"] == "rapid", m["end"][2].as_f64().expect("a Z")));
    }
    let (plunges, rapids) = peck_sequence(&moves);
    (plunges, rapids, notes)
}

/// The peck cycle of one drill, read from its moves in order.
///
/// `plunges` is every cutting move with the Z it started from — where the drill was before it fed
/// back down, which is the clearance it cleared to — and `rapids` is every rapid's end Z after the
/// first plunge.
fn peck_sequence(moves: &[(bool, f64)]) -> (Vec<(Option<f64>, f64)>, Vec<f64>) {
    let mut plunges: Vec<(Option<f64>, f64)> = Vec::new();
    let mut rapids: Vec<f64> = Vec::new();
    let mut previous: Option<f64> = None;
    for (rapid, z) in moves {
        if *rapid {
            if !plunges.is_empty() {
                rapids.push(*z);
            }
        } else {
            plunges.push((previous, *z));
        }
        previous = Some(*z);
    }
    (plunges, rapids)
}

/// The assertions the peck cycle has to keep, on **whichever artifact** the moves came from — the
/// planned program or the program read back off its own text.
///
/// 1. Every peck but the last is followed by a retract, and **every one of those pecks starts from
///    the same height** — a back-off of one peck (`PeckMode::ChipBreak`) is not a clear, and a
///    retract that merely rises above the last peck depth is still inside the hole.
/// 2. That height is **above the top of the hole** (`z = 0`), which is also above the chip pile: the
///    chips a peck makes are in the hole, and nothing the drill cut can stand higher than the
///    surface it came out of. It also has to reach the job's own clearance plane.
/// 3. The pecks are whole and equal, and the last one **is the floor**: no full-length air peck at
///    the end, and no `6 + 4` split of an 8 mm hole.
fn assert_peck_cycle(what: &str, moves: &[(bool, f64)], floor: f64, clearance: f64, pecks: usize) {
    let (plunges, rapids) = peck_sequence(moves);
    assert_eq!(plunges.len(), pecks, "{what}: the hole is {pecks} whole pecks: {plunges:?}");
    let last = *plunges.last().map(|(_, to)| to).expect("a plunge");
    assert!((last - floor).abs() < 1e-9, "{what}: the last peck reaches the floor exactly ({floor} mm), not {last}: {plunges:?}");
    // Whole, equal pecks: the hole is a floor divided by a bite, not a bite and a remainder.
    let bite = plunges[0].1;
    let mut want = 0.0;
    for (_, z) in &plunges {
        want += bite;
        assert!((z - want).abs() < 1e-6, "{what}: the pecks are whole and equal, not a bite and a remainder: {plunges:?}");
    }
    // Where each peck after the first starts: the height the drill cleared to before feeding back
    // down. One height, above the hole, and at least the job's own clearance plane.
    let height = plunges[1].0.expect("a plunge after the first follows a move, so where it started is known");
    assert!(
        height > 0.0,
        "{what}: every peck has to leave the hole — the drill comes back down from {height} mm, at or below the \
         top of the hole, so it only backed off one peck and the chip is still in there: {plunges:?}"
    );
    assert!(
        height + 1e-9 >= clearance,
        "{what}: the retract clears to the job's own clearance ({clearance} mm), and the drill came back down from \
         {height}: {plunges:?}"
    );
    for (from, _) in &plunges[1..] {
        let from = from.expect("a plunge after the first has a start");
        assert!(
            (from - height).abs() < 1e-9,
            "{what}: every peck returns to the same clearance ({height} mm), and one came back down from {from}: {plunges:?}"
        );
    }
    // Nothing on the way out of the hole dips below the top of it either.
    for z in &rapids {
        assert!(*z > 0.0, "{what}: a rapid at {z} mm is inside the hole or below it: {rapids:?}");
    }
}

#[test]
fn a_10_mm_hole_in_plastic_and_in_aluminium_are_pecked_differently_and_both_rows_name_their_rule() {
    /// The depths each peck reached, which is the number the card is about.
    fn depths(plunges: &[(Option<f64>, f64)]) -> Vec<f64> {
        plunges.iter().map(|(_, z)| *z).collect()
    }

    let (plastic_plunges, _, plastic_notes) = planned_peck("pvc_foam");
    let (aluminium_plunges, _, aluminium_notes) = planned_peck("aluminum_6061");

    // 10 mm deep, Ø3, 12 mm of flute:
    // * plastic: 3 × Ø = 9 mm of bite, held to half the flute (6 mm) → two whole 5 mm pecks;
    // * aluminium: 1 × Ø = 3 mm of bite → four whole 2.5 mm pecks.
    assert_eq!(depths(&plastic_plunges), vec![-5.0, -10.0], "plastic: {plastic_notes:?}");
    assert_eq!(depths(&aluminium_plunges), vec![-2.5, -5.0, -7.5, -10.0], "aluminium: {aluminium_notes:?}");
    assert_ne!(
        depths(&plastic_plunges)[0],
        depths(&aluminium_plunges)[0],
        "the peck depth is a function of the material as well as the tool: {plastic_plunges:?} vs {aluminium_plunges:?}"
    );

    // Both rows say which rule chose their number, and they are different rules.
    let plastic_row = plastic_notes.join("\n");
    let aluminium_row = aluminium_notes.join("\n");
    assert!(plastic_row.contains("the plastic rule"), "the plastic row names its rule: {plastic_row}");
    assert!(plastic_row.contains("peck 5.000 mm"), "and the peck it chose: {plastic_row}");
    assert!(plastic_row.contains("half-flute ceiling"), "and says the flute, not the material, set the bite: {plastic_row}");
    assert!(aluminium_row.contains("the aluminium rule"), "the aluminium row names its rule: {aluminium_row}");
    assert!(aluminium_row.contains("peck 2.500 mm"), "and the peck it chose: {aluminium_row}");
    assert_ne!(plastic_row, aluminium_row, "two materials, two sentences");
}

#[test]
fn a_job_that_states_no_material_keeps_the_flute_length_rule_and_says_so() {
    // The same hole with no material stated: half the 12 mm flute is 6 mm, so 10 mm is two 5 mm
    // pecks — the number this planner produced before it read a material at all.
    let (plunges, _, notes) = planned_peck("");
    let depths: Vec<f64> = plunges.iter().map(|(_, z)| *z).collect();
    assert_eq!(depths, vec![-5.0, -10.0], "{notes:?}");
    let row = notes.join("\n");
    assert!(row.contains("the flute-length rule"), "{row}");
    assert!(row.contains("the job stating no material"), "the row says why, rather than assuming a material: {row}");
    assert!(!row.contains("the plastic rule") && !row.contains("the aluminium rule"), "{row}");

    // A material this build has no peck rule for keeps the same rule and names the material.
    let (brass_plunges, _, brass_notes) = planned_peck("brass");
    let brass_depths: Vec<f64> = brass_plunges.iter().map(|(_, z)| *z).collect();
    assert_eq!(brass_depths, depths, "a material with no rule is not pecked differently");
    let row = brass_notes.join("\n");
    assert!(row.contains("the flute-length rule") && row.contains("`brass`"), "{row}");
}

/// A hole no deeper than one bite is **not pecked at all** — one plunge is genuinely enough, and a
/// retract would only cost time. The material decides that too: 5 mm in plastic is inside its 6 mm
/// bite (3 × Ø9, held to half the 12 mm flute) and goes in one plunge, while the same 5 mm in
/// aluminium is two 2.5 mm pecks because its bite is one diameter. The row says nothing about a
/// peck when there is none, rather than naming a rule it did not use.
#[test]
fn a_hole_no_deeper_than_one_bite_is_not_pecked_at_all() {
    let (plastic, _, plastic_notes) = planned_peck_at("pvc_foam", 5.0);
    let plastic_depths: Vec<f64> = plastic.iter().map(|(_, z)| *z).collect();
    assert_eq!(plastic_depths, vec![-5.0], "one plunge in plastic, not a peck: {plastic:?}");
    assert!(plastic_notes.is_empty(), "and no peck rule is claimed for a hole that was not pecked: {plastic_notes:?}");

    let (aluminium, _, aluminium_notes) = planned_peck_at("aluminum_6061", 5.0);
    let aluminium_depths: Vec<f64> = aluminium.iter().map(|(_, z)| *z).collect();
    assert_eq!(aluminium_depths, vec![-2.5, -5.0], "the same hole in aluminium pecks twice: {aluminium:?}");
    assert!(aluminium_notes.join("\n").contains("the aluminium rule"), "and its row says which rule chose the bite: {aluminium_notes:?}");
}

#[test]
fn every_peck_of_a_pecked_drill_returns_to_the_same_clearance_above_the_hole() {
    let mut s = pecked_job("pvc_foam");
    run(&mut s, "cam.toolpath.add", json!({"op": "drill", "id": "holes", "depth": 10.0, "bed_holes": ["D4"], "tool": 2}));
    // The clearance the job itself names: the retract has to reach it, so the number comes from the
    // job and not from the test.
    let safe_z = run(&mut s, "cam.job", json!({}))["job"]["clearance"]["safe_z"].as_f64().expect("the job states its clearance plane");

    // --- 1. the planned program ---
    let path = run(&mut s, "cam.path", json!({}));
    let planned: Vec<(bool, f64)> = path["moves"]
        .as_array()
        .expect("moves")
        .iter()
        .filter(|m| m["op"] == "holes")
        .map(|m| (m["kind"] == "rapid", m["end"][2].as_f64().expect("a Z")))
        .collect();
    assert_peck_cycle("the planned program", &planned, -10.0, safe_z, 2);

    // --- 2. the program read back off its own text ---
    // A separate artifact: the plan's moves are the engine's, the file's are the post's, and the
    // retract the machine performs is the one in the file.
    let dir = scratch("peck-retract");
    let file = dir.join("peck.nc");
    // A drilling job leaves the plate's top standing and the check says so; this test is about the
    // cycle, so it forces.
    run(&mut s, "cam.gcode.export", json!({"path": file.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(&file).expect("the program was written");
    let read = crate::cmd::cam_readback::read(&text);
    assert!(read.faults().is_empty(), "the file reads back clean: {:?}", read.faults());
    let posted: Vec<(bool, f64)> =
        read.moves.iter().filter(|m| m.slot == 2).map(|m| (matches!(m.kind, crate::cmd::cam_readback::Kind::Rapid), m.to[2])).collect();
    assert!(!posted.is_empty(), "the file has the drill's moves:\n{text}");
    assert_peck_cycle("the program read back", &posted, -10.0, safe_z, 2);
}

// ---------------------------------------------------------------- the no-go volumes
/// A clamp bolted down over one corner of the face. The facing pass is **routed round** it: the
/// region loses the corner, no cutting move goes there, and the report the post runs is clean
/// because nothing entered it. Take the keep-out away and the same job cuts through that corner
/// and its report is clean too — which is the point: a report that only ever says "clean" cannot
/// tell the two apart, so the declaration is the only thing standing between the tool and the
/// clamp.
#[test]
fn a_keepout_over_the_corner_of_the_face_is_routed_round_and_without_it_the_same_pass_cuts_through() {
    // 12 mm square of steel standing 6 mm proud of the blank's top, a millimetre clear all round,
    // over the front-left corner of the part: the stock is 105.175 x 65.175 centred on it.
    let clamp = json!({
        "name": "front clamp",
        "kind": "box",
        "min": [-48.0, -28.0, -12.0],
        "max": [-36.0, -16.0, 6.0],
        "margin": 1.0,
    });
    let mut held = boxed();
    let job = run(&mut held, "cam.job.create", json!({ "keepouts": [clamp.clone()] }))["job"].clone();
    assert_eq!(job["keepouts"][0]["name"], "front clamp", "the job reads back its keep-outs: {job}");
    assert_eq!(job["keepouts"][0]["kind"], "box");
    assert!(job["keepouts"][0]["words"].as_str().is_some_and(|w| w.contains("front clamp")), "{}", job["keepouts"][0]);
    run(&mut held, "cam.toolpath.add", json!({ "op": "face" }));

    let moves = run(&mut held, "cam.path", json!({}))["moves"].as_array().expect("moves").clone();
    assert!(moves.iter().any(|m| m["kind"] != "rapid"), "the face is still cut");
    // The corner the clamp stands over is the region's own front-left: nothing cuts inside the
    // clamp's own footprint, because the plan cut that footprint out of the region and holds the
    // tool off it by its declared margin. Judged on the **line** each cutting move travels, not
    // only on the points the path happens to record: a pass that enters the corner and leaves it
    // again between two recorded points still enters it.
    let on_the_clamp = |x: f64, y: f64| (-48.0..-36.0).contains(&x) && (-28.0..-16.0).contains(&y);
    let in_the_corner = cuts_through(&moves, "face-1", &on_the_clamp);
    assert_eq!(in_the_corner, 0, "the plan cut into the clamp: {in_the_corner} cutting moves enter it");

    // And the check the post runs names the price of the keep-out: nothing enters the clamp, and
    // the corner it stands over is not cut, because the plan held the tool off it. That leftover
    // is material the design wants gone, so it is a finding — and the operator gets to choose
    // between moving the clamp and forcing the post.
    let check = run(&mut held, "cam.verify", json!({}));
    assert!(check["checked"]["obstacle_moves"] == 0, "{check}");
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "the clamp's corner is left standing, and said so: {check}");
    let missed = findings_of_kind(&check, "missed_material");
    assert!(!missed.is_empty(), "{check}");
    assert!(
        missed.iter().any(|f| {
            let at = f["at"].as_array().expect("coordinates");
            let (x, y) = (number_of(&at[0]), number_of(&at[1]));
            on_the_clamp(x, y) || (x < -48.0 && y < -28.0)
        }),
        "the finding is at the corner the clamp stands over: {missed:?}"
    );
    assert!(check["findings"].as_array().is_some_and(|f| f.iter().all(|f| f["kind"] != "obstacle")), "and nothing entered the volume: {check}");
    // The limits say what the check was told to keep out of, so a clean report is not silent about
    // a clamp it never looked for.
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(limits.contains("front clamp"), "the check says which volumes it honoured: {limits}");

    // The same job with the keep-out removed cuts straight through that corner — the program is
    // genuinely different, and the clamp is the only difference between them.
    let mut bare = boxed();
    run(&mut bare, "cam.job.create", json!({}));
    run(&mut bare, "cam.toolpath.add", json!({ "op": "face" }));
    let free = run(&mut bare, "cam.path", json!({}))["moves"].as_array().expect("moves").clone();
    let through = cuts_through(&free, "face-1", &on_the_clamp);
    assert!(through > 0, "without a keep-out the pass cuts the corner: {through} cutting moves enter it");
    assert_eq!(run(&mut bare, "cam.verify", json!({}))["verdict"], "OK", "and that program is clean too");
    let bytes_of = |s: &mut Session, name: &str, force: bool| {
        let path = scratch(name).join(format!("{name}.nc"));
        let path = path.to_string_lossy().to_string();
        run(s, "cam.gcode.export", json!({ "path": path, "force": force }));
        std::fs::read(&path).expect("the program was written")
    };
    // The held job is forced: the corner under the clamp is genuinely uncut, and the post says so
    // in its header. The bare one has nothing to override.
    let kept = bytes_of(&mut held, "keepout-held", true);
    let open = bytes_of(&mut bare, "keepout-open", false);
    assert_ne!(kept.len(), open.len(), "routing round the clamp is a different program, not the same bytes");
}

/// A keep-out standing in the path of a **contour**: the wall pass has to go through it, so the
/// plan refuses the operation and names the volume. It is refused rather than cut around, because
/// a contour with a piece missing is a part with a piece missing — and never silently skipped.
#[test]
fn a_keepout_in_the_path_of_a_contour_refuses_that_operation_by_name_and_leaves_the_job_alone() {
    let mut s = boxed();
    // The part's own front-left corner is where the contour runs, and the clamp is bolted across
    // it: the wall pass would have to cut 2 mm inside the steel to finish the corner.
    run(
        &mut s,
        "cam.job.create",
        json!({ "keepouts": [{ "name": "front clamp", "kind": "box", "min": [-53.0, -33.0, -12.0], "max": [-46.0, -26.0, 6.0] }] }),
    );
    let why = error(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 10.0 }));
    assert!(why.contains("front clamp"), "the volume is named: {why}");
    assert!(why.contains("contour-1"), "and the operation that was refused: {why}");
    assert!(why.contains("refused"), "it says what it did instead of cutting round it: {why}");
    // A refused operation is not half-added: the job still has none, and it still posts.
    assert_eq!(s.cam.as_ref().map(|j| j.operations.len()), Some(0), "nothing was left behind");
    let view = run(&mut s, "cam.job", json!({}));
    assert_eq!(view["job"]["operations"].as_array().map(Vec::len), Some(0), "{view}");

    // The same contour with the clamp hung off the edge of the work — nothing to cut there — plans.
    let mut clear = boxed();
    run(
        &mut clear,
        "cam.job.create",
        json!({ "keepouts": [{ "name": "chuck", "kind": "cylinder", "centre": [0.0, 60.0], "diameter": 20.0, "z": [-12.0, 6.0] }] }),
    );
    let op = run(&mut clear, "cam.toolpath.add", json!({ "op": "contour", "depth": 9.0 }));
    assert_eq!(op["job"]["operations"][0]["op"], "contour", "{op}");
    // And the check finds no obstacle: the volume is beside the work, not in the wall pass.
    let check = run(&mut clear, "cam.verify", json!({}));
    assert_eq!(check["checked"]["obstacle_moves"], 0, "{check}");
    assert!(check["findings"].as_array().is_some_and(|f| f.iter().all(|f| f["kind"] != "obstacle")), "nothing entered the chuck: {check}");
}

/// The keep-outs are part of the job: `cam.keepout.set` declares the whole list at once, a read
/// back shows them with their extents in the operator's own words, and the setup sheet prints them
/// — because the operator has to put the real clamp somewhere near the one on the page.
#[test]
fn keepouts_are_set_in_one_list_read_back_and_printed_on_the_setup_sheet() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    let view = run(
        &mut s,
        "cam.keepout.set",
        json!({ "keepouts": [
            { "name": "front clamp", "kind": "box", "min": [-48.0, -28.0, -12.0], "max": [-36.0, -16.0, 6.0] },
            // The chuck stands off the back of the blank: a volume over material the face has to
            // cut is a refusal (the plan will not skip a cut), and this test is about the list
            // and the sheet, not about that refusal.
            { "name": "chuck", "kind": "cylinder", "centre": [30.0, 60.0], "diameter": 25.0, "z": [-12.0, 8.0], "margin": 2.0 },
        ] }),
    );
    let list = view["job"]["keepouts"].as_array().expect("keep-outs");
    assert_eq!(list.len(), 2, "{view}");
    assert_eq!(list[0]["name"], "front clamp");
    assert_eq!(list[0]["margin"], 1.0, "a declared margin of none is the standard one: {}", list[0]);
    assert_eq!(list[1]["kind"], "cylinder");
    assert_eq!(list[1]["diameter"], 25.0);
    assert_eq!(list[1]["margin"], 2.0, "and a stated one is kept: {}", list[1]);

    // The sheet: a block before the tool table, with the name, the shape and where it stands in
    // the blank's own frame — X and Y from its bottom-left corner, Z from its top face.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let text = sheet["text"].as_array().expect("the sheet's text lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text.contains("KEEP-OUTS"), "the page has a keep-out block: {text}");
    assert!(text.contains("front clamp") && text.contains("chuck"), "{text}");
    assert!(text.find("KEEP-OUTS") < text.find("TOOLS"), "before the tool table: {text}");
    let page = &sheet["sheet"]["keepouts"];
    assert_eq!(page.as_array().map(Vec::len), Some(2), "{page}");
    assert_eq!(page[1]["shape"], "Ø25.00 mm cylinder", "the shape as a machinist reads it: {page}");

    // Setting an empty list takes them all away again, and the job is the job it was before.
    let empty = run(&mut s, "cam.keepout.set", json!({ "keepouts": [] }));
    assert!(empty["job"]["keepouts"].as_array().is_some_and(Vec::is_empty), "{empty}");
    assert_eq!(run(&mut s, "cam.verify", json!({}))["verdict"], "OK");

    // A keep-out whose shape is a word this engine does not know is refused by that word, not
    // quietly read as a box somewhere nobody asked for one.
    let why =
        error(&mut s, "cam.keepout.set", json!({ "keepouts": [{ "name": "x", "kind": "wedge", "min": [0.0, 0.0, 0.0], "max": [1.0, 1.0, 1.0] }] }));
    assert!(why.contains("wedge"), "the word is refused by name: {why}");
    // So is a box that covers nothing, and one that is inside out.
    let why = error(&mut s, "cam.keepout.set", json!({ "keepouts": [{ "name": "x", "min": [0.0, 0.0, 0.0], "max": [0.0, 1.0, 1.0] }] }));
    assert!(why.contains("covers no volume"), "{why}");
    let why = error(&mut s, "cam.keepout.set", json!({ "keepouts": [{ "name": "x", "min": [5.0, 5.0, 5.0], "max": [0.0, 1.0, 1.0] }] }));
    assert!(why.contains("inside out"), "{why}");
}

/// A move **the plan did not make**: a segment added by hand through the clamp, at a height that
/// clears the blank so nothing is gouged and nothing is below the table. Only the volume the job
/// declared can see it — which is exactly the program the check exists for — and the post must
/// refuse to write it rather than hand the machine a file that takes the fixture off.
#[test]
fn a_hand_added_move_through_a_keep_out_fails_the_check_names_it_and_does_not_post() {
    use cam_core::model::Segment;
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({ "keepouts": [{ "name": "front clamp", "kind": "box", "min": [-48.0, -28.0, -12.0], "max": [-36.0, -16.0, 6.0], "margin": 1.0 }] }),
    );
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));

    // The face is planned round the clamp, so the operation it made is clean. This adds one more:
    // a pass straight across the clamp at Z = +4, above the blank and through the steel.
    let job = s.cam.as_mut().expect("a job");
    let mut hand = job.operations[0].clone();
    hand.id = "hand-move".to_string();
    hand.segments = vec![Segment::Rapid { to: [-30.0, -22.0, 4.0] }, Segment::Feed { to: [-50.0, -22.0, 4.0], feed: 900.0, air_reentry: false }];
    job.operations.push(hand);

    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "OBSTACLE", "an obstacle is a failure, so it is the verdict: {check}");
    let found: Vec<&Value> = check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "obstacle").collect();
    assert_eq!(found.len(), 1, "one move through one volume: {check}");
    assert_eq!(found[0]["severity"], "failure", "it stops the post like a gouge: {findings:?}", findings = found[0]);
    assert_eq!(found[0]["obstacle"], "front clamp", "the volume is named: {}", found[0]);
    assert_eq!(found[0]["op"], "hand-move", "and so is the operation: {}", found[0]);
    assert!(found[0]["into_mm"].as_f64().is_some_and(|d| d > 0.0), "and how far inside it went: {}", found[0]);

    // No file is written, and the refusal is the finding in words the operator can act on.
    let path = scratch("hand-keepout").join("hand.nc");
    let why = error(&mut s, "cam.gcode.export", json!({ "path": path.to_string_lossy() }));
    assert!(why.contains("front clamp"), "the refusal names the volume: {why}");
    assert!(why.contains("hand-move"), "and the move that entered it: {why}");
    assert!(why.contains("not posted"), "and says nothing was written: {why}");
    assert!(!path.exists(), "a refused post left a file behind");
}

/// **The vise, and the line.** The blank is clamped in a jaw declared as the solid it is — the L
/// the parallel sits against, its top 6 mm below the blank's because that is how it holds the work.
/// Nothing in the stock check can see it: no gouge, no shank collision, no table, and the job's own
/// facing pass flies over it. A move the plan did not make walks through it, and the post refuses
/// with the jaw, the part of the tool and **the line of the program** — the line the operator opens.
#[test]
fn a_hand_added_move_into_a_declared_vise_jaw_is_refused_with_the_jaw_the_part_and_the_line() {
    use cam_core::model::Segment;
    let mut s = boxed();
    // A jaw on the blank's −X side, the way a vise holds it: a 4 mm foot on the table and a wall
    // 6 mm below the blank's top, so the facing pass over the blank clears it and the operator's
    // hand-written move into it does not.
    run(
        &mut s,
        "cam.job.create",
        json!({ "fixtures": [{
            "name": "vise jaw",
            "kind": "prism",
            "profile": [[-65.0, -10.0], [-55.0, -10.0], [-55.0, -8.0], [-59.0, -8.0], [-59.0, -6.0], [-65.0, -6.0]],
            "axis": "y",
            "span": [-30.0, 30.0],
            "margin": 0.0
        }] }),
    );
    // The cutter's whole stack, stated: 17 mm of flute on a 40 mm tool, so the finding can name the
    // part of the tool that met the steel instead of a vague "the tool".
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [{ "number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "flute_length": 17.0, "overall_length": 40.0 }] }),
    );
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));

    // A pass straight into the jaw's foot at Z = −9: inside the blank's own height but off its
    // footprint, so nothing but the declared jaw can see it.
    let job = s.cam.as_mut().expect("a job");
    let mut hand = job.operations[0].clone();
    hand.id = "hand-move".to_string();
    hand.segments = vec![Segment::Rapid { to: [-61.0, 0.0, -9.0] }, Segment::Feed { to: [-61.0, 20.0, -9.0], feed: 900.0, air_reentry: false }];
    job.operations.push(hand);

    // The check sees steel where nothing else does, and says which block of the file does it.
    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "FIXTURE", "a tool in the vise stops the post: {check}");
    let found: Vec<&Value> = check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "fixture").collect();
    assert_eq!(found.len(), 2, "the rapid into the jaw and the cut along it are two moves: {check}");
    assert!(found.iter().all(|f| f["fixture"] == "vise jaw" && f["op"] == "hand-move"), "both name the jaw and the operation: {check}");
    let f = found[0];
    assert_eq!(f["severity"], "failure", "a fixture stops the post like a gouge: {f}");
    assert_eq!(f["fixture"], "vise jaw", "the jaw is named: {f}");
    assert_eq!(f["part"], "flute", "and the part of the tool that met it: {f}");
    assert_eq!(f["op"], "hand-move", "and the operation: {f}");
    let line = f["line"].as_u64().expect("the finding names the line of the program");
    assert!(line > 2, "a line of the file, not a placeholder: {f}");
    assert_eq!(check["checked"]["fixture_moves"], 2, "counted even though it is listed: {check}");
    assert!(f["why"].as_str().is_some_and(|w| w.contains("vise jaw")), "the words name it: {f}");

    // Refused: no file, and the refusal is the finding in the words the operator acts on.
    let path = scratch("hand-vise").join("hand.nc");
    let why = error(&mut s, "cam.gcode.export", json!({ "path": path.to_string_lossy() }));
    assert!(why.contains("vise jaw"), "the refusal names the jaw: {why}");
    assert!(why.contains("flute vs. vise jaw at Z"), "the sentence is `line N, part vs. fixture at Z`: {why}");
    assert!(why.contains(&format!("line {line}")), "and the line: {why}");
    assert!(why.contains("not posted"), "{why}");
    assert!(!path.exists(), "a refused post left a file behind");

    // Forced, the file is written — and the line the finding named is a line of **that** file: the
    // override header is in front of the program, and the numbers moved with it. Given the file and
    // the finding, this is the jump the operator makes.
    let reply = run(&mut s, "cam.gcode.export", json!({ "path": path.to_string_lossy(), "force": true }));
    let text = std::fs::read_to_string(&path).expect("the forced program");
    let failures: Vec<&str> = reply["check"]["failures"].as_array().expect("failures").iter().filter_map(Value::as_str).collect();
    let named = failures.iter().find(|w| w.contains("vise jaw")).copied().expect("the header names the jaw");
    let at: usize = named
        .strip_prefix("line ")
        .and_then(|r| r.split(',').next())
        .and_then(|n| n.trim().parse().ok())
        .unwrap_or_else(|| panic!("the header names the line: {failures:?}"));
    let block = text.lines().nth(at - 1).expect("the line exists in the file");
    // The file is written in part coordinates: the stock frame's origin is the blank's top centre,
    // so the move to [-61, 0, -9] in the check's own frame is `X-8.413 Y32.587 Z-9.000` here. What
    // has to hold is that the line the finding names is *that* move, read back through the offset.
    let stock = run(&mut s, "cam.job", json!({}))["job"]["stock"]["size"].clone();
    let half = [stock[0].as_f64().expect("stock x") / 2.0, stock[1].as_f64().expect("stock y") / 2.0];
    let word = |letter: char| {
        block
            .split_whitespace()
            .find_map(|w| w.strip_prefix(letter))
            .and_then(|v| v.parse::<f64>().ok())
            .unwrap_or_else(|| panic!("an {letter} word on the named line: {block:?}"))
    };
    assert!(block.trim_start().starts_with("G0"), "the move into the jaw is a rapid: {block:?}");
    assert!((word('Z') - -9.0).abs() < 1e-3, "line {at} is at the Z the finding names: {block:?}");
    assert!((word('X') - half[0] - -61.0).abs() < 1e-3, "line {at} is the move to x -61: {block:?} (x {}, half {})", word('X'), half[0]);
    assert!((word('Y') - half[1]).abs() < 1e-3, "line {at} is the move to y 0: {block:?}");

    // The sheet prints the jaw beside the keep-outs, measured the way the operator measures it.
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let text_page = sheet["text"].as_array().expect("the sheet's text lines").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text_page.contains("FIXTURES"), "the page has a fixture block: {text_page}");
    assert!(text_page.contains("vise jaw"), "{text_page}");
    assert_eq!(sheet["sheet"]["fixtures"][0]["shape"], "6-sided y prism", "{}", sheet["sheet"]["fixtures"][0]);
}

/// **The tool body alone is not the risk.** A jaw that stands 14 mm proud of the table — a real
/// vise jaw, taller than the blank it holds — and the job's own facing pass over the blank. The
/// Ø3.175 cutter clears the jaw's face by 0.74 mm and the shank clears it too; the 8 mm collet
/// nut, 11.5 mm up from the tip and 4 mm to its edge, is 1.7 mm inside the steel. A check that
/// swept only the tip passes this program, so the post must refuse it, say which part of the tool
/// hit the jaw, and stand the whole job down until the tool or the fixture changes.
#[test]
fn a_move_that_clears_the_vise_with_its_cutter_and_not_its_holder_is_refused() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({ "fixtures": [{ "name": "vise jaw", "kind": "box", "min": [-65.0, -30.0, -10.0], "max": [-56.5, 30.0, 14.0], "margin": 0.0 }] }),
    );
    // A Ø3.175 cutter with 6 mm of flute and only 12 mm to the collet: a short tool in a 10 mm
    // blank, which is exactly when the nut, not the cutter, is the part that hits the vise. The
    // jaw's face is at x = −56.5: the facing pass runs its axis to x = −54.175 with a 1.5875 mm
    // radius, so the flutes clear the steel by 0.74 mm while the 8 mm nut reaches to −58.175.
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [{ "number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "flute_length": 6.0, "overall_length": 12.0 }] }),
    );
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));

    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "FIXTURE", "the plan itself is refused: {check}");
    let found: Vec<&Value> = check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "fixture").collect();
    assert!(!found.is_empty(), "the nut is in the jaw: {check}");
    for f in &found {
        assert_eq!(f["part"], "collet & holder", "the holder is what hit it, not the cutter: {f}");
        assert_eq!(f["fixture"], "vise jaw", "{f}");
        assert_eq!(f["op"], "face-1", "the job's own pass, not a hand-written one: {f}");
        assert!(f["line"].as_u64().is_some_and(|n| n > 2), "and the line it is on: {f}");
    }

    let path = scratch("hand-vise-holder").join("hand.nc");
    let why = error(&mut s, "cam.gcode.export", json!({ "path": path.to_string_lossy() }));
    assert!(why.contains("collet & holder vs. vise jaw"), "the refusal names the part and the jaw: {why}");
    assert!(why.contains("line "), "and the line: {why}");
    assert!(!path.exists(), "a refused post wrote nothing");

    // The control: the same program with a tool long enough to stand the nut above the jaw is
    // clean and posts. The height of the nut, not the depth of the cut, is what decides.
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [{ "number": 1, "diameter": 3.175, "shank": 3.175, "rpm": 12000, "flute_length": 6.0, "overall_length": 30.0 }] }),
    );
    let clear = run(&mut s, "cam.verify", json!({}));
    assert!(
        clear["findings"].as_array().is_none_or(|f| f.iter().all(|f| f["kind"] != "fixture")),
        "a tool that stands its nut clear of the jaw passes: {clear}"
    );
    // Forced: this job faces the blank and nothing else, so the check refuses it for the part's
    // own pocket never being taken down — a different finding, and not this test's subject.
    run(&mut s, "cam.post", json!({ "path": path.to_string_lossy(), "force": true }));
    assert!(path.exists(), "the clean program was posted");
}

/// **A job that declares no fixtures is the job it always was.** The empty list is the state every
/// program this build ever wrote was in; E13g's pin is the same statement on the real part, and
/// this is the cheap one. Declaring a fixture the program never goes near changes nothing either:
/// the declaration is a check, not an edit of the path.
#[test]
fn a_job_that_declares_no_fixtures_posts_the_program_it_posted_before_byte_for_byte() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    let dir = scratch("no-fixtures");
    // Forced: the job faces the blank and nothing else, so the part's own pocket is never taken
    // down and the check says so. This test is about fixtures not changing bytes, so every post
    // carries the same override header.
    let post = |s: &mut Session, name: &str| {
        let path = dir.join(name);
        let path = path.to_string_lossy().to_string();
        run(s, "cam.post", json!({ "path": path, "force": true }));
        // Read as text and compared below without the identity block: `cam.fixture.set` moves the
        // document's revision, so the header that states it moves while the program must not.
        std::fs::read_to_string(&path).expect("the program was written")
    };
    let before = post(&mut s, "before.nc");

    // Declared empty: the field exists on the job and takes nothing away. The reply omits an
    // empty list (`skip_serializing_if`), so absent and empty are the same answer here — which is
    // the point: a job with no fixtures reads exactly as it did before the field existed.
    let reply = run(&mut s, "cam.fixture.set", json!({ "fixtures": [] }));
    assert!(reply["job"].get("fixtures").is_none_or(|v| v.as_array().is_some_and(Vec::is_empty)), "{reply}");
    let empty = post(&mut s, "empty.nc");
    assert_eq!(program_body(&before), program_body(&empty), "declaring no fixtures changed the program");

    // A fixture declared across the table is inert too: it is a solid the program never reaches, so
    // the check passes and the posted bytes do not move.
    let view = run(
        &mut s,
        "cam.fixture.set",
        json!({ "fixtures": [{ "name": "chuck", "kind": "cylinder", "centre": [0.0, 300.0], "diameter": 60.0, "z": [-10.0, 40.0], "margin": 2.0 }] }),
    );
    assert_eq!(view["job"]["fixtures"][0]["name"], "chuck", "the job carries the fixture: {view}");
    let far = post(&mut s, "far.nc");
    assert_eq!(program_body(&before), program_body(&far), "a fixture the program never reaches changed the program");
}

/// The card's own acceptance run, on the real part: the pinned E13g job with a clamp bolted over
/// a corner of its pocket — the +X/+Y rim of the disc it clears. The pocket is an area-clearing
/// operation, so the plan
/// takes the clamp's footprint (grown by everything the tool can reach with) out of the region it
/// clears and paths round it; the check the post runs is clean because nothing entered the volume.
///
/// Take the clamp away and the same job cuts that corner again — and its report is clean too. That
/// is the point of the test rather than a wrinkle in it: a report that only ever says "clean" cannot
/// tell the two programs apart, so the visible difference has to be in the path, which is what the
/// `cam.path` assertions measure and what the sim screenshot on the card shows.
#[test]
fn a_keep_out_over_a_corner_of_the_e13g_pocket_is_routed_round_and_taking_it_away_cuts_the_corner() {
    let mut s = Session::default();
    let dir = scratch("e13g-keepout");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));

    // The pocket as it was planned before any clamp: the whole face round the boss, 37 729 moves.
    let pocket_segments = |s: &mut Session| {
        let j = run(s, "cam.job", json!({}));
        j["job"]["operations"]
            .as_array()
            .expect("operations")
            .iter()
            .find(|o| o["id"] == "pocket-boss")
            .and_then(|o| o["segments"].as_u64())
            .expect("the pinned job has its pocket")
    };
    let before = pocket_segments(&mut s);
    assert!(before > 30_000, "the pocket is the whole face round the boss: {before} moves");

    // 16 x 16 mm of steel standing 6 mm proud of the blank's top, straddling the +X/+Y rim of the
    // pocket (the disc is 110.8 mm across, centred at +3.3, -0.7), held a millimetre clear all
    // round. The pocket's own rings run through this square: 966 cutting moves do, without a clamp.
    //
    // **What this corner is, for whoever moves `pocket-boss` next.** It is the disc's own outer
    // wall in the +X/+Y quadrant — the arc `pocket-boss` walks round the boss near the blank's
    // edge, not an island and not the bore's mouth — so "routed round" here means that arc stops
    // short of the steel by the clamp's declared millimetre, at any depth it is cut. `pocket-boss`
    // plans on the level's cleared region (the face with its hole mouths filled in, its islands
    // still out), so the keep-out has to be taken out of *that* region: clipping only the face's
    // region and then planning the level's left the clamp's footprint standing and ran this arc
    // 0.29 mm into the clamp's margin band, which the post's route refuses by name.
    let clamp = json!({
        "name": "rear clamp",
        "kind": "box",
        "min": [30.0, 26.0, -12.0],
        "max": [46.0, 42.0, 6.0],
        "margin": 1.0,
    });
    let view = run(&mut s, "cam.keepout.set", json!({ "keepouts": [clamp] }));
    assert_eq!(view["job"]["keepouts"][0]["name"], "rear clamp", "the job carries the clamp: {view}");
    let on_the_clamp = |x: f64, y: f64| (30.0..46.0).contains(&x) && (26.0..42.0).contains(&y);

    // The pocket is still cut, and the corner the clamp stands on is not: the plan took it out
    // of the region it clears.
    let held = pocket_segments(&mut s);
    assert!(held > 0, "the pocket is still planned round the clamp");
    assert!(held < before, "routing round the clamp takes moves out of the pocket: {held} vs {before}");
    let moves = run(&mut s, "cam.path", json!({}))["moves"].as_array().expect("moves").clone();
    let into = cuts_through(&moves, "pocket-boss", &on_the_clamp);
    assert_eq!(into, 0, "the plan cut into the clamp: {into} cutting moves enter it");

    // And the check agrees with the plan: not one move inside a volume it declared. The verdict
    // is `MISSED_MATERIAL` — this job leaves the part's rim standing, which the E13g measurement
    // test owns — and what is asserted here is the obstacle count: the clamp is not entered.
    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "the routed pocket does not verify: {check}");
    assert_eq!(check["checked"]["obstacle_moves"], 0, "{check}");
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(limits.contains("rear clamp"), "the check says which volume it honoured: {limits}");

    // The routed program posts (forced over the material every E13g post leaves — that finding is
    // not this test's), and it is a different program from the clamped job's own.
    let post = |s: &mut Session, name: &str| {
        let path = scratch(name).join(format!("{name}.nc"));
        let path = path.to_string_lossy().to_string();
        let reply = run(s, "cam.post", json!({ "path": path, "force": true }));
        assert_eq!(reply["check"]["verdict"], "MISSED_MATERIAL", "{reply}");
        std::fs::read(&path).expect("the program was written")
    };
    let routed = post(&mut s, "e13g-clamped");

    // The clamp comes off. The same job cuts that corner again — and no move of either program
    // enters a declared volume, which is exactly why the declaration, not the verdict, is what
    // stands between the tool and the steel.
    let back = run(&mut s, "cam.keepout.set", json!({ "keepouts": [] }));
    assert!(back["job"]["keepouts"].as_array().is_some_and(Vec::is_empty), "{back}");
    assert_eq!(pocket_segments(&mut s), before, "the pocket is the whole face again, move for move");
    let free_moves = run(&mut s, "cam.path", json!({}))["moves"].as_array().expect("moves").clone();
    let through = cuts_through(&free_moves, "pocket-boss", &on_the_clamp);
    assert!(through > 0, "without the clamp the pocket cuts the corner: {through} cutting moves enter it");
    assert_eq!(run(&mut s, "cam.verify", json!({}))["checked"]["obstacle_moves"], 0, "and no declared volume is entered");
    let free = post(&mut s, "e13g-free");
    assert_ne!(routed.len(), free.len(), "routing round the clamp is a different program, not the same bytes");
}

/// A job that never had a keep-out posts the program it posted before keep-outs existed, and a job
/// that **had one and lost it** posts those same bytes again: setting the clamp and taking it off is
/// not a way to change a program that has none. The pinned E13g hash is that claim held against the
/// real part, in `the_pinned_e13g_job_posts_byte_identically_with_its_load_warning_shown_and_nothing_to_click`.
#[test]
fn a_job_with_no_keep_outs_posts_the_bytes_it_posted_before_them() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    let post = |s: &mut Session, name: &str| {
        let path = scratch(name).join(format!("{name}.nc"));
        let path = path.to_string_lossy().to_string();
        // Forced: this job faces the blank and nothing else, so the part's own pocket is never
        // taken down and the check says so. The test is about keep-outs not changing bytes, so
        // every post here is forced and the override header is the same on all of them.
        run(s, "cam.post", json!({ "path": path, "force": true }));
        // As text, so the identity block — whose revision moves when the keep-out is set and
        // cleared — can be left out of the comparison.
        std::fs::read_to_string(&path).expect("the program was written")
    };
    let plain = post(&mut s, "ko-none");

    // A clamp across a corner of the blank: the program is genuinely different now.
    run(
        &mut s,
        "cam.keepout.set",
        json!({ "keepouts": [{ "name": "front clamp", "kind": "box", "min": [-48.0, -28.0, -12.0], "max": [-36.0, -16.0, 6.0], "margin": 1.0 }] }),
    );
    let held = post(&mut s, "ko-held");
    assert_ne!(program_body(&plain), program_body(&held), "a clamp on the table changes what the tool does");

    // Take it off: byte for byte the program the job posted before it was ever declared.
    run(&mut s, "cam.keepout.set", json!({ "keepouts": [] }));
    let again = post(&mut s, "ko-again");
    assert_eq!(program_body(&again), program_body(&plain), "removing the clamp did not give the old program back");
    assert!(s.cam.as_ref().expect("a job").setup.keepouts.is_empty(), "the job holds no keep-out at all");
}

// ---------------------------------------------------------------- refusals that change nothing

/// A job with one pocket on it: every command below has something to refuse, and a job to leave
/// exactly as it was when it does.
fn refusable() -> Session {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    s
}

/// The document's setup, serialised: what "byte-identical" is measured against.
fn setup_bytes(s: &Session) -> Vec<u8> {
    serde_json::to_vec(&s.doc.cam).expect("the setup serialises")
}

/// One request for every command that writes to the job, each of which must be refused. The same
/// table drives the id test and the atomicity property, so a command added here is checked twice.
fn refused_cam_requests() -> Vec<(&'static str, Value)> {
    let long = "n".repeat(10_000);
    vec![
        // The five the fuzz harness found: a duplicate id, an id that is not a label, a setup the
        // job does not have, and a rack that drops the cutter the operations run on.
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "pocket-1"})),
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "pocket\nG0 Z-999"})),
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": ""})),
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": long.clone()})),
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "setup": 9})),
        ("cam.tools.set", json!({"tools": [{"number": 2, "diameter": 3.175}]})),
        // ... and the rest of the surface, each refused before it writes.
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "index": 99})),
        ("cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "face": {"body": "no such body", "index": 3}})),
        ("cam.toolpath.add", json!({"op": "wobble", "depth": 3.0})),
        // A list of operations is refused whole: the first entry plans, the second is a duplicate,
        // and neither of them is in the job afterwards.
        (
            "cam.toolpath.add",
            json!({"ops": [
                {"op": "contour", "depth": 3.0, "id": "batch-rough"},
                {"op": "contour", "depth": 3.0, "id": "pocket-1"},
            ]}),
        ),
        (
            "cam.toolpath.add",
            json!({"ops": [
                {"op": "contour", "depth": 3.0, "id": "batch-wobble"},
                {"op": "wobble", "depth": 3.0},
            ], "setup": "b"}),
        ),
        ("cam.toolpath.add", json!({"ops": [{"ops": [{"op": "contour", "depth": 3.0}]}]})),
        ("cam.toolpath.remove", json!({"id": "nope"})),
        ("cam.toolpath.move", json!({"id": "nope", "to": 0})),
        // A JSON number far outside any coordinate, as an `i64`: the literal alone is an `i32`
        // and does not compile, which is a compile error rather than the junk value the test means.
        ("cam.toolpath.move", json!({"index": 1, "to": 1_000_000_000_000_i64})),
        ("cam.toolpath.move", json!({"index": 1, "to": 99})),
        ("cam.toolpath.set", json!({"id": "pocket-1"})),
        ("cam.toolpath.set", json!({"id": "nope", "tool": 1})),
        ("cam.tools.set", json!({"tools": []})),
        ("cam.tools.set", json!({"tools": [{"number": 7, "diameter": 3.175}]})),
        ("cam.keepout.set", json!({"keepouts": [{"name": "clamp", "kind": "box", "min": [0, 0, 0], "max": [-10, -10, -10]}]})),
        ("cam.job.origin", json!({"corner": "middle"})),
        ("cam.probe", json!({"corner": "nope"})),
        ("cam.sim.reset", json!({"cell_mm": 1e12})),
        ("cam.sim.reset", json!({"cell_mm": 0})),
        ("cam.gcode.export", json!({"path": ""})),
        ("cam.job.create", json!({"stock": [0, 0, 0]})),
    ]
}

#[test]
fn an_operation_id_is_validated_where_it_enters_the_job() {
    let mut s = refusable();
    let before = setup_bytes(&s);
    let long = "n".repeat(10_000);
    let cases: [(&str, &str); 8] = [
        ("pocket)\nG0 Z-999\n(boom", "U+000A"),
        ("a\r\nM3 S0\r\nb", "U+000D"),
        ("a\u{0}b\u{7}c", "U+0000"),
        // The first offender is the one named, so BEL gets an id where it is first.
        ("ab\u{7}c", "U+0007"),
        ("", "empty string"),
        (long.as_str(), "64 characters"),
        (" leading", "starts or ends with a space"),
        ("trailing ", "starts or ends with a space"),
    ];
    for (id, says) in cases {
        let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": id}));
        assert!(why.contains(says), "the refusal names {says:?}: {why}");
        assert!(why.contains("label"), "and says an id is a label: {why}");
    }
    // The newline is named by its byte position, so a caller can find it: `pocket)` is 7 bytes.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "pocket)\nG0"}));
    assert!(why.contains("byte 7"), "the offending byte is located: {why}");
    assert!(why.contains("G-code"), "and why a line break matters: {why}");
    // An id that is both too long and carries a line break is refused as the line break: the
    // length refusal quotes the head of the id, and quoting it raw would put the break into the
    // refusal itself — a log, not a program, but the same fault.
    let long_break = format!("a\nb{}", "n".repeat(9_997));
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": long_break}));
    assert!(why.contains("U+000A"), "the line break is what is named, not the length: {why:?}");
    assert!(!why.chars().any(char::is_control), "the refusal carries no control character of its own: {why:?}");
    assert_eq!(setup_bytes(&s), before, "no refused id joined the job");
    // A list of operations takes the same rule, and a list that fails at one entry adds none of
    // them: the refusal names the entry, because a list has more than one.
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"ops": [
            {"op": "contour", "depth": 3.0, "id": "before"},
            {"op": "contour", "depth": 3.0, "id": "a\nG0 Z-999"},
        ]}),
    );
    assert!(why.contains("ops[1]"), "the refusal names the entry that could not be planned: {why}");
    assert!(why.contains("U+000A"), "and the character it carries: {why}");
    assert_eq!(setup_bytes(&s), before, "none of the refused list joined the job");

    // A label it can carry: printable, 64 characters at most, and unicode is text too.
    let fifty = "n".repeat(64);
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": fifty}));
    assert_eq!(view["job"]["operations"][1]["id"], fifty.as_str());
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "ポケット-Ø3-🔪"}));
    // An operation with no id is still named by the job, as it always was.
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0}));
    assert!(view["job"]["operations"][3]["id"].as_str().is_some_and(|id| id.starts_with("contour-")), "{view}");
}

#[test]
fn a_duplicate_operation_id_is_refused_and_adds_nothing() {
    let mut s = refusable();
    let before = setup_bytes(&s);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "pocket-1"}));
    assert!(why.contains("already this job's pocket operation"), "it names the operation that holds it: {why}");
    assert!(why.contains("pocket-1"), "{why}");
    assert_eq!(setup_bytes(&s), before, "the operation was not added under a name it cannot have");
}

#[test]
fn a_generated_id_steps_over_a_name_typed_by_hand() {
    let mut s = refusable();
    // The job's counter does not move for an explicit id, so a hand-named `contour-2` takes the
    // very name the next unnamed `contour` would propose. It must step over it: refusing would
    // tell a caller who left `id` out to leave `id` out, and the job would stop naming operations
    // for itself the moment one was named by hand.
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "contour-2"}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0}));
    let ids: Vec<&str> = view["job"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ids, ["pocket-1", "contour-2", "contour-3"], "the unnamed contour took the next free number: {view}");
    // The same inside one request: the hand-named entry is in the list before the unnamed one is
    // planned, so the unnamed one has to clear it too.
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"ops": [
            {"op": "contour", "depth": 3.0, "id": "contour-4"},
            {"op": "contour", "depth": 3.0},
        ]}),
    );
    let ids: Vec<&str> = view["job"]["operations"].as_array().expect("operations").iter().filter_map(|o| o["id"].as_str()).collect();
    assert!(ids.contains(&"contour-4") && ids.contains(&"contour-5"), "the list's unnamed entry cleared the hand-named one: {view}");
    let unique: std::collections::BTreeSet<&str> = ids.iter().copied().collect();
    assert_eq!(unique.len(), ids.len(), "one id names one operation: {ids:?}");
}

#[test]
fn an_operation_in_a_setup_the_job_does_not_have_is_refused() {
    let mut s = refusable();
    let before = setup_bytes(&s);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "setup": 9}));
    assert!(why.contains("setup J (9)"), "{why}");
    assert!(why.contains("1 setup"), "and how many the job has: {why}");
    assert!(why.contains(r#"placements: [{}, {"flip": true}]"#), "and the call that gives it a second one: {why}");
    assert!(why.contains("in no program"), "and what the operation would be: {why}");
    assert_eq!(setup_bytes(&s), before, "an operation in a setup the job lacks was not planned");
    // The same inside a list: the refusal names the entry, and none of the list joins the job.
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"ops": [
            {"op": "contour", "depth": 3.0, "id": "side-a"},
            {"op": "contour", "depth": 3.0, "setup": 9},
        ]}),
    );
    assert!(why.contains("ops[1]"), "the entry that could not be planned: {why}");
    assert!(why.contains("setup J (9)"), "{why}");
    assert_eq!(setup_bytes(&s), before, "none of the refused list joined the job");
    // A job that has the setup takes the operation, and still refuses the one past its last: the
    // check is against the job's own setups, not a fixed 0..1.
    run(&mut s, "cam.job.create", json!({"placements": [{}, {"flip": true}]}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "setup": 1, "id": "side-b"}));
    assert_eq!(view["job"]["setups"].as_array().map(Vec::len), Some(2), "{view}");
    let side_b =
        view["job"]["operations"].as_array().and_then(|ops| ops.iter().find(|o| o["id"] == "side-b")).expect("the side-B operation is in the job");
    assert_eq!(side_b["setup"], "b", "and answers with the setup it runs in: {view}");
    let before = setup_bytes(&s);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "setup": 2}));
    assert!(why.contains("setup C (2)"), "{why}");
    assert!(why.contains("2 setups"), "and how many the job has: {why}");
    assert!(why.contains("`A` (0), `B` (1)"), "and the setups it does have: {why}");
    assert_eq!(setup_bytes(&s), before, "no setup past the end was planned");
    // A document on disk can carry the same mistake, and the load path judges it with the same
    // sentence: no job is planned from a setup that names one the job does not have.
    let mut setup = s.doc.cam.clone().expect("the document keeps the setup");
    setup.operations[0].setup = 9;
    s.doc_mut().cam = Some(setup);
    s.cam = None;
    let view = job(&mut s);
    let why = view["restore_error"].as_str().unwrap_or_default().to_string();
    assert!(why.contains("setup J (9)"), "the load path names the setup: {why}");
    assert!(why.contains("in no program"), "and why it cannot be kept: {why}");
}

#[test]
fn a_rack_that_moves_the_operations_onto_another_cutter_is_refused() {
    let mut s = refusable();
    let before = setup_bytes(&s);
    // The pocket names no slot: it runs on the job's first cutter, T1. A rack whose only pocket is
    // T2 would cut it with another tool and the program's first change would not say so.
    let why = error(&mut s, "cam.tools.set", json!({"tools": [{"number": 2, "diameter": 3.175}]}));
    assert!(why.contains("names no slot"), "{why}");
    assert!(why.contains("T1"), "it names the cutter the operation runs on: {why}");
    assert!(why.contains("T2"), "and the one that would take its place: {why}");
    assert_eq!(setup_bytes(&s), before, "the rack was not replaced");
    // The same rack with the first tool first is the edit the operator meant.
    let view = run(&mut s, "cam.tools.set", json!({"tools": [{"number": 1, "diameter": 3.175}, {"number": 2, "diameter": 6.0}]}));
    assert_eq!(view["job"]["tools"].as_array().map(Vec::len), Some(2));
    assert_eq!(view["job"]["operations"][0]["slot"], 1, "and the operation stayed on T1");
}

/// The card's own reproduction: three operations running on the first cutter, and a rack that puts
/// another tool first. Every one of them is named, not just the first the loop meets — an operator
/// reading the refusal has to know which toolpaths move, because the program they post is what
/// changes.
#[test]
fn every_operation_a_rack_would_retool_onto_another_cutter_is_named() {
    let mut s = refusable();
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0}));
    let ids: Vec<String> =
        job(&mut s)["job"]["operations"].as_array().expect("operations").iter().map(|o| o["id"].as_str().unwrap_or("").to_string()).collect();
    assert_eq!(ids, ["pocket-1", "contour-2", "pocket-3"], "the job this is about: {ids:?}");
    let before = setup_bytes(&s);
    let why = error(&mut s, "cam.tools.set", json!({"tools": [{"number": 2, "diameter": 3.175}]}));
    for id in &ids {
        assert!(why.contains(&format!("`{id}`")), "the refusal names `{id}`: {why}");
    }
    assert!(why.contains("name no slot"), "and why they are stranded: {why}");
    assert!(why.contains("T1") && why.contains("T2"), "both cutters: {why}");
    assert!(why.contains("move each of them yourself"), "and that it is more than one: {why}");
    assert!(why.contains("cam.toolpath.set"), "and the command that resolves it: {why}");
    assert_eq!(setup_bytes(&s), before, "a refused rack leaves the setup alone");
}

/// The other shape of the same defect: an operation that *names* a slot the new rack drops. The
/// planner refuses it too, but with "this job has no tool in slot T2", which does not say which
/// operation runs there — so the refusal is made here, where the operation's name is known.
#[test]
fn an_operation_naming_a_slot_the_new_rack_drops_is_refused_by_name() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"tools": [{"number": 1, "diameter": 3.175}, {"number": 2, "diameter": 6.0, "shank": 6.0}]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "wide", "tool": 2}));
    let before = setup_bytes(&s);
    let why = error(&mut s, "cam.tools.set", json!({"tools": [{"number": 1, "diameter": 3.175}]}));
    assert!(why.contains("`wide`"), "the refusal names the operation that runs there: {why}");
    assert!(why.contains("runs on T2"), "and the slot it names: {why}");
    assert!(why.contains("does not hold") && why.contains("it holds T1"), "and the rack it was given: {why}");
    assert!(why.contains("Keep T2 in the rack"), "and the edit that keeps it working: {why}");
    assert!(why.contains("cam.toolpath.set"), "and the one that retools it: {why}");
    assert_eq!(setup_bytes(&s), before, "a refused rack leaves the setup alone");
    // The same rack that keeps T2 is accepted, and the operation stays in it.
    let view = run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{"number": 1, "diameter": 3.175}, {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000.0}]}),
    );
    let wide = view["job"]["operations"].as_array().expect("operations").iter().find(|o| o["id"] == "wide").cloned().expect("wide");
    assert_eq!(wide["slot"], 2, "the operation kept its pocket: {wide}");
}

/// What the rack panel does all day: a pocket nothing runs on is dropped, and a pocket that is used
/// has its numbers edited. Neither retools an operation, so neither is refused.
#[test]
fn a_rack_edit_that_keeps_every_cutter_an_operation_runs_on_is_accepted() {
    let mut s = boxed();
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [
            {"number": 1, "diameter": 3.175},
            {"number": 2, "diameter": 6.0, "shank": 6.0},
            {"number": 3, "diameter": 4.0},
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "fine"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "wide", "tool": 2}));
    let slots = |v: &Value| -> Vec<(String, i64)> {
        v["job"]["operations"]
            .as_array()
            .expect("operations")
            .iter()
            .map(|o| (o["id"].as_str().unwrap_or("").to_string(), o["slot"].as_i64().unwrap_or(0)))
            .collect()
    };
    let before = slots(&job(&mut s));
    // T2 keeps its pocket and gets a slower spindle, and T3 keeps its pocket though no operation
    // names it: the cutters stay where the operations found them, so the program's tool changes are
    // the ones it already had.
    let view = run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175},
            {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000.0},
            {"number": 3, "diameter": 4.0},
        ]}),
    );
    assert_eq!(slots(&view), before, "the edit moved no operation: {before:?}");
    assert_eq!(view["job"]["tools"].as_array().map(Vec::len), Some(3));
    // And a pocket nothing runs on is simply gone: dropping T3 strands no operation.
    let view = run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175},
            {"number": 2, "diameter": 6.0, "shank": 6.0, "rpm": 9000.0},
        ]}),
    );
    assert_eq!(slots(&view), before, "dropping the unused T3 moved nothing: {view}");
    assert_eq!(view["job"]["tools"].as_array().map(Vec::len), Some(2));
    // Dropping the pocket an operation runs on is the case the whole check exists for: refused,
    // and the used pockets named so the operator can see which ones.
    let why = error(&mut s, "cam.tools.set", json!({"tools": [{"number": 1, "diameter": 3.175}]}));
    assert!(why.contains("`wide` runs on T2"), "the used pocket is named: {why}");
    assert_eq!(slots(&job(&mut s)), before, "and the rack was not replaced");
}

#[test]
fn a_simulation_cell_too_coarse_for_its_stock_is_refused_with_one_that_fits() {
    let mut s = refusable();
    let why = error(&mut s, "cam.sim.reset", json!({"cell_mm": 1e12}));
    assert!(why.contains("1000000000000"), "it names the cell: {why}");
    assert!(why.contains("field"), "and what it would make: {why}");
    assert!(why.contains("mm or finer"), "and a cell that fits: {why}");
    assert!(s.cam_sim.is_none(), "no field was built from a grid that cannot show a cut");
    // The finest cell that fits the cell cap is still refused from the other end, unchanged.
    let why = error(&mut s, "cam.sim.reset", json!({"cell_mm": 0.0001}));
    assert!(why.contains("mm or coarser"), "{why}");
    // And an ordinary coarse cell over this 100 x 60 stock is a field, as it always was.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 4.0}));
}

#[test]
fn a_verification_cell_too_coarse_for_its_stock_is_refused_with_one_that_fits() {
    let mut s = refusable();
    // The same field `cam.sim.reset` builds, over the same stock: the guard is one rule, so one
    // command cannot take a cell the other refuses.
    let why = error(&mut s, "cam.verify", json!({"cell_mm": 1e12}));
    assert!(why.contains("1000000000000"), "it names the cell: {why}");
    assert!(why.contains("field"), "and what it would make: {why}");
    assert!(why.contains("mm or finer"), "and a cell that fits: {why}");
    // The fine end is the same rule and is still refused from its own end.
    let why = error(&mut s, "cam.verify", json!({"cell_mm": 0.0001}));
    assert!(why.contains("mm or coarser"), "the finest cell that fits is named: {why}");
    // An ordinary coarse cell still checks the job. The field is whole cells across the stock, so
    // the cell it reports is the grid's own (4.073 mm over this 102 mm blank), not the 4.0 asked
    // for — the checker says which cell it judged at instead of passing one off as the other.
    let report = run(&mut s, "cam.verify", json!({"cell_mm": 4.0}));
    let cell = report["checked"]["cell_mm"].as_f64().expect("the cell it judged at");
    assert!((3.5..=4.5).contains(&cell), "a 4 mm cell still builds a field: {report}");
    assert!(report["verdict"].is_string(), "and it reaches a verdict: {report}");
}

/// The card's own reproduction, first half: `depth: 0` was refused and `depth: 5e-324` was not,
/// because a subnormal is finite and positive and the rule only asked for that. Both are answered
/// alike now — the floor is a cut in millimetres, and a thousandth of one is the smallest this
/// build plans.
#[test]
fn a_depth_too_small_to_be_a_cut_is_refused_exactly_as_zero_is() {
    let mut s = refusable();
    let bytes = setup_bytes(&s);
    let small = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.0}));
    assert!(small.contains("is not a cut"), "zero is not a cut: {small}");
    assert!(small.contains("at least 0.001 mm"), "and names the smallest depth it plans: {small}");
    for depth in [json!(5e-324), json!(-5e-324), json!(0.0004), json!(1e-300)] {
        let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": depth}));
        // The same rule, in the same words, says what the smallest cut is — whichever end of zero
        // the number came from, and however it prints (a subnormal prints 324 zeroes, not `5e-324`).
        assert!(why.contains("is not a cut"), "depth {depth} is refused as a depth, not a cut: {why}");
        assert!(why.contains("at least 0.001 mm"), "depth {depth} names the smallest depth it plans: {why}");
        assert!(why.starts_with("invalid parameters for `cam.toolpath.add`:"), "and it names the field: {why}");
        assert_eq!(setup_bytes(&s), bytes, "depth {depth} was refused, but the setup changed");
    }
    // A thousandth of a millimetre is a cut: the smallest floor this build plans, and the pocket
    // is planned rather than refused.
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.001}));
    let op = added["job"]["operations"].as_array().expect("operations").last().cloned().expect("the pocket");
    assert!((op["min_z"].as_f64().unwrap_or(0.0) + 0.001).abs() < 1e-9, "it cuts to its floor: {op}");
}

/// The card's second reproduction: a 1000 mm stepover on a 3.175 mm cutter was accepted, and the
/// planner quietly cut at 95 % of the cutter instead. It is refused by name now, with the pass it
/// would have taken; the cutter's own diameter — the widest stepover that still clears the ridge
/// between passes — is taken.
#[test]
fn a_stepover_wider_than_the_cutter_that_would_make_it_is_refused_by_name() {
    let mut s = refusable();
    let bytes = setup_bytes(&s);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "stepover": 1000.0}));
    assert!(why.contains("stepover 1000 is wider than the Ø3.175 mm cutter"), "it names both numbers: {why}");
    assert!(why.contains("3.016"), "and the pass the planner would really have cut: {why}");
    assert!(why.contains("at most the cutter's own diameter"), "and the rule: {why}");
    assert_eq!(setup_bytes(&s), bytes, "a refused add wrote the job");
    // The cutter's own diameter is accepted, and so is an ordinary fraction of it.
    for stepover in [json!(3.175), json!(1.27)] {
        run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "stepover": stepover}));
    }
    // And the number is refused where a rack types it, too: the first operation to inherit a
    // 1000 mm stepover from the setup would otherwise be the one refused, naming a field its
    // caller never wrote.
    let mut fresh = boxed();
    let why = error(&mut fresh, "cam.job.create", json!({"stepover": 1000.0}));
    assert!(why.contains("tools[0] (T1)") && why.contains("wider than the Ø3.175 mm cutter"), "the rack names the field: {why}");
    // The other end of the same range, where it is typed: a pass under a thousandth of a
    // millimetre is under the resolution of the machine that would cut it.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "stepover": 1e-300}));
    assert!(why.contains("under the 0.001 mm this build plans"), "a pass too fine is named: {why}");
}

/// The default stepover is not the caller's number. A job created with a Ø1 mm cutter names no
/// stepover, so it inherits the build's 2 mm default and the planner takes 95 % of the cutter, as
/// it always has — refusing the inherited default would make every small job, and every document
/// that saved one, impossible to create or reopen. Only a number the caller typed is judged.
#[test]
fn a_default_stepover_on_a_smaller_cutter_is_inherited_and_still_plans() {
    let mut s = boxed();
    // The shank is held in a 3.175 mm collet: this machine publishes no collet for a Ø1 mm shank,
    // and that refusal is another rule's, not this one's.
    let created = run(&mut s, "cam.job.create", json!({"tool_diameter": 1.0, "shank": 3.175}));
    let tool = &created["job"]["tool"];
    assert!((tool["diameter"].as_f64().expect("a diameter") - 1.0).abs() < 1e-9, "the cutter asked for: {tool}");
    assert!((tool["stepover"].as_f64().expect("a stepover") - 2.0).abs() < 1e-9, "the build's own default: {tool}");
    // The op plans: the inherited number is clamped to the cutter by the planner, not refused.
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 0.8}));
    assert_eq!(added["job"]["operations"].as_array().map(Vec::len), Some(1), "the pocket plans: {added}");
}

/// The card's third reproduction: a 999 mm stepdown in a 26 mm stock was accepted — one silent
/// pass over the whole cut. A pass cannot be deeper than the blank, so it is refused by name, and
/// a stepdown one pass deep in this stock is still taken.
#[test]
fn a_stepdown_deeper_than_the_stock_is_refused_by_name() {
    let mut s = refusable();
    let bytes = setup_bytes(&s);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "stepdown": 999.0}));
    assert!(why.contains("stepdown 999 is deeper than the"), "it names both numbers: {why}");
    assert!(why.contains("mm stock"), "and the blank it is deeper than: {why}");
    assert_eq!(setup_bytes(&s), bytes, "a refused add wrote the job");
    // The stock's own thickness is the deepest pass there is: accepted, and it is one pass.
    let stock_z = job(&mut s)["job"]["stock"]["size"][2].as_f64().expect("a stock");
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "stepdown": stock_z}));
    let op = added["job"]["operations"].as_array().expect("operations").last().cloned().expect("the pocket");
    assert!((op["min_z"].as_f64().unwrap_or(0.0) + 3.0).abs() < 1e-9, "one pass to the floor: {op}");
}

#[test]
fn a_refused_cam_request_leaves_the_job_byte_identical() {
    for (cmd, params) in refused_cam_requests() {
        let mut s = refusable();
        let bytes = setup_bytes(&s);
        let view = json!(job(&mut s));
        let why = error(&mut s, cmd, params.clone());
        assert!(!why.trim().is_empty(), "{cmd} refused with no message");
        assert_eq!(setup_bytes(&s), bytes, "{cmd} {params} was refused, but Document.cam changed: {}", String::from_utf8_lossy(&setup_bytes(&s)));
        // The plan the session shows is the document's, not the refused request's: `cam.job`
        // after the refusal is the same job as before it.
        assert_eq!(json!(job(&mut s)), view, "{cmd} {params} was refused, but the job changed");
    }
}

#[test]
fn a_list_of_operations_is_planned_together_and_added_in_order() {
    let mut s = refusable();
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"ops": [
            {"op": "contour", "depth": 3.0, "id": "rough"},
            {"op": "contour", "depth": 3.0, "id": "finish"},
            {"op": "contour", "depth": 3.0},
        ]}),
    );
    let operations = view["job"]["operations"].as_array().expect("operations");
    let ids: Vec<&str> = operations.iter().map(|o| o["id"].as_str().unwrap_or("")).collect();
    assert_eq!(ids.len(), 4, "one request added three operations beside the pocket: {ids:?}");
    assert_eq!(&ids[..3], ["pocket-1", "rough", "finish"], "{ids:?}");
    assert!(ids[3].starts_with("contour-"), "the unnamed one is named by the job: {ids:?}");
    // Planned, not merely recorded: each has a toolpath of its own.
    for op in operations {
        assert!(op["segments"].as_u64().unwrap_or(0) > 0, "an operation of the list was not planned: {op}");
    }
    // The same three requests one at a time build the same job: a list is a way to send them, not
    // a different planner.
    let mut one = refusable();
    run(&mut one, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "rough"}));
    run(&mut one, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0, "id": "finish"}));
    run(&mut one, "cam.toolpath.add", json!({"op": "contour", "depth": 3.0}));
    assert_eq!(job(&mut one), job(&mut s), "a list built a different job than the same requests one at a time");

    // A list of one is the same as that one request.
    let before = setup_bytes(&s);
    let view = run(&mut s, "cam.toolpath.add", json!({"ops": [{"op": "contour", "depth": 3.0, "id": "only"}]}));
    assert_ne!(setup_bytes(&s), before);
    assert_eq!(view["job"]["operations"].as_array().map(Vec::len), Some(5));
}

/// **What the pinned E13g job leaves standing, reported rather than tuned for.**
///
/// The job's own check was clean of failures before `missed_material` existed: face, boss and bore
/// on the real part, with a load advisory and the bed's clamp holes as warnings. The question this
/// test answers is what is *still on the blank* when that program ends — the half of the part's
/// comparison no check made — and the answer is written down here as a measurement, not as a pass.
///
/// The answer is: a lot. The part's outer rim stands some 16 mm below the blank's top and the job
/// never takes it down (face-1 shaves 0.5 mm, pocket-boss reaches 6.5 mm, bore-1 9 mm), so the
/// whole annulus is still there; the central opening the design leaves through the part is still
/// closed; and at the bore's own floor the tool stops 7.8 mm short of the design's wall. That is a
/// true finding about this job, and the tolerance is **not** raised to hide it — the numbers below
/// are the measurement, and if this job is ever planned to clear its rim they will move and this
/// test must be re-measured rather than relaxed.
#[test]
fn the_pinned_e13g_job_reports_the_material_it_leaves_standing() {
    let mut s = Session::default();
    let dir = scratch("e13g-uncut");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let check = run(&mut s, "cam.verify", json!({}));
    eprintln!("E13G CHECK: {}", serde_json::to_string_pretty(&check).expect("the report serialises"));

    // The measurement: the finished stock is short over a large part of the part, in several
    // separate places, not nowhere.
    let cells = check["checked"]["missed_material_cells"].as_u64().expect("a count");
    let places = check["checked"]["missed_material_places"].as_u64().expect("a count");
    assert!(cells > 300_000, "the pinned job leaves material over {cells} cells at 0.15 mm: {check}");
    assert!(places >= 3, "and in {places} places: {check}");
    assert_eq!(check["verdict"], "MISSED_MATERIAL", "material left standing is the verdict, not a note: {check}");

    // Every place names where and how deep, and the deepest is the whole blank: the design leaves
    // an opening through the part that this program never opens.
    let missed: Vec<&Value> = check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "missed_material").collect();
    assert!(!missed.is_empty(), "the places are listed, not only counted: {check}");
    for f in &missed {
        let into = f["into_mm"].as_f64().expect("a depth");
        assert!(into > 0.05, "a place names the material standing proud: {f}");
        let at = f["at"].as_array().expect("a location");
        assert!(at.len() == 3 && at.iter().all(|v| v.as_f64().is_some_and(f64::is_finite)), "and where: {f}");
        assert!(f["why"].as_str().is_some_and(|w| w.contains('%')), "and what share of its region: {f}");
    }
    let deepest = missed.iter().filter_map(|f| f["into_mm"].as_f64()).fold(0.0_f64, f64::max);
    // **24.60 mm, not 25.10: the facing pass is in the stock model.** This assertion was written
    // when `take_material` read a `face` row's `depth`, which the document does not state (it
    // carries `skim`), so the 0.50 mm `face-1` takes off the blank never reached the model and the
    // column over the through-opening measured the blank's full 25.10 mm. t_d5800456 taught the
    // model the skim, so the top there is now −0.50 mm and what still stands over the part's own
    // underside (z = −25.10 mm) is 24.60 mm. The number moved because the model got more honest,
    // not because this job cuts differently: the opening is closed either way, and it is closed by
    // the whole column the program never takes — hence a tolerance on the measurement, not on the
    // claim.
    assert!(
        (24.5..24.7).contains(&deepest),
        "the through-opening is left closed, {deepest} mm of stock over it after face-1's 0.50 mm skim: {check}"
    );

    // And it is on the sheet, beside the other failures: the operator reads the same finding.
    let sheet = run(&mut s, "cam.setup.sheet", json!({ "verify": true, "format": "text" }));
    assert_eq!(sheet["sheet"]["check"]["verdict"], "MISSED_MATERIAL", "{sheet}");
    let failures: Vec<&str> = sheet["sheet"]["check"]["failures"].as_array().expect("failures").iter().filter_map(Value::as_str).collect();
    assert!(failures.iter().any(|f| f.contains("missed_material")), "the sheet prints the material left standing: {failures:?}");
}

/// A program may not name a cutter the job's rack does not hold.
///
/// This is the check that makes a plan's `needs_loading` safe: a plan can propose a cutter the
/// machine does not hold yet, but `cam.gcode.export` runs `rack_matches` in front of every post, so
/// a stale software rack — an operation taken on a pocket that was never mounted, or a tool table
/// edited out from under the operations — cannot produce a program that assumes a tool that is not
/// in the machine.
#[test]
fn a_stale_rack_is_refused_before_a_program_is_written() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 10, "body_name": "P"}));
    s.selection = vec![crate::Sel::Body { name: "P".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "aluminum_6061", "tool_diameter": 6.0}));
    let job = s.cam.as_mut().expect("a job");
    if let Err(why) = super::rack_matches(job) {
        panic!("a job whose rack matches its operations posts: {why}");
    }

    // An operation taken on a pocket the rack does not hold: the case a proposal would create if
    // accepting it did not mount the cutter.
    let mut stale = job.clone();
    stale.setup.operations.push(solidcraft_doc::cam::CamOperation {
        id: "stale-1".to_string(),
        op: "pocket".to_string(),
        tool: Some(5),
        ..solidcraft_doc::cam::CamOperation::default()
    });
    let why = super::rack_matches(&stale).expect_err("T5 is not in the rack");
    assert!(why.contains("T5") && why.contains("stale-1"), "{why}");
    assert!(why.contains("cam.plan.accept"), "it names the command that mounts it: {why}");

    // A tool table edited out from under the planned rack: the job holds a T1 that is Ø6 in the
    // setup the program was planned on and Ø6 in the document's rack... until the pocket is
    // re-loaded with another cutter. That disagreement is what this check exists for.
    let mut edited = job.clone();
    edited.setup.tool.diameter = 3.175;
    let why = super::rack_matches(&edited).expect_err("the document's T1 is not the planned T1");
    assert!(why.contains("T1"), "{why}");
    assert!(why.contains("cam.tools.set"), "it names the command that sets the rack: {why}");
    // And a job with one tool — `tools` empty, which is every single-tool document — is its own
    // rack, not a stale one: that case is what made a freshly created job unpostable.
    let mut single = job.clone();
    single.setup.tools.clear();
    if let Err(why) = super::rack_matches(&single) {
        panic!("a single-tool job posts against its own rack: {why}");
    }
}

/// The line a posted file holds `needle` on, counting from 0. Panics with the file when it is not
/// there — a failed assertion about a program is unreadable without the program.
fn line_with(text: &str, needle: &str) -> usize {
    text.lines().position(|l| l.contains(needle)).unwrap_or_else(|| panic!("no {needle:?} in\n{text}"))
}

/// **Air assist brackets the operation that asked for it, and nothing inherits it.**
///
/// The card's acceptance run, on the real post: operation 1 is set to `air`, operation 2 asks for
/// nothing. `M7` must be written after op 1's spindle is running and before its first move, `M9` at
/// the end of op 1, and op 2 — which asked for nothing — must start with the air already off, with
/// no `M7` of its own. The end of the program is untouched: `M5` then the retract then `M2`, whose
/// firmware path is the one that also switches air off.
#[test]
fn an_air_operation_brackets_itself_and_the_next_operation_starts_dry() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": "rough", "coolant": "air" }));
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": "finish" }));
    let path = scratch("coolant-air").join("part.nc");
    run(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = text.lines().collect();
    let at = |word: &str| lines.iter().position(|l| l.trim() == word).unwrap_or_else(|| panic!("no `{word}` in\n{text}"));

    let rough = line_with(&text, "( resume rough ");
    let finish = line_with(&text, "( resume finish ");
    let m7 = at("M7");
    let m9 = at("M9");
    assert!(rough < m7 && m7 < finish, "M7 belongs to op 1 and comes before its move:\n{text}");
    assert!(rough < m9 && m9 < finish, "M9 closes op 1 before op 2 begins:\n{text}");
    assert_eq!(lines.iter().filter(|l| l.trim() == "M7").count(), 1, "one M7, not one per operation:\n{text}");
    assert_eq!(lines.iter().filter(|l| l.trim() == "M9").count(), 1, "one M9, at the end of op 1:\n{text}");

    // The program's own end is what it always was, and op 1's M9 comes before it.
    let m5 = lines.iter().rposition(|l| l.trim() == "M5").expect("M5");
    let m2 = lines.iter().rposition(|l| l.trim() == "M2").expect("M2");
    assert!(m9 < m5 && m5 < m2, "op 1's M9, then the program's M5, then M2:\n{text}");
    assert_eq!(lines.last().map(|l| l.trim()), Some("M2"), "the dialect's last word:\n{text}");

    let _ = std::fs::remove_file(&path);
}

/// **Each coolant writes the code the machine documents, and only around its own operation.**
///
/// The five settings are the four documented outputs plus `off`; this posts one face operation for
/// each and checks the pair is exactly `M7/M9`, `M801 S100/M802`, `M331/M332`, `M851 S100/M852`, in
/// that operation's own span and nowhere else. The trailing `dry` operation proves the last pair is
/// closed before it starts.
#[test]
fn every_coolant_writes_its_documented_code_pair_around_its_own_operation() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    let ops = [
        ("a-air", "air", "M7", "M9"),
        ("b-vac", "vacuum", "M801 S100", "M802"),
        ("c-auto", "auto_vacuum", "M331", "M332"),
        ("d-ext", "external", "M851 S100", "M852"),
    ];
    for (id, coolant, _, _) in ops {
        run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": id, "coolant": coolant }));
    }
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": "e-dry" }));
    let path = scratch("coolant-all").join("part.nc");
    run(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = text.lines().collect();

    let banners: Vec<usize> = lines.iter().enumerate().filter(|(_, l)| l.starts_with("( resume ")).map(|(i, _)| i).collect();
    assert_eq!(banners.len(), 5, "one banner per operation:\n{text}");
    for (k, (id, _, on, off)) in ops.iter().enumerate() {
        let start = banners[k];
        let end = banners[k + 1];
        let in_span = |word: &str| (start..end).find(|&i| lines[i].trim() == word);
        let on_at = in_span(on).unwrap_or_else(|| panic!("no `{on}` inside `{id}`:\n{text}"));
        let off_at = in_span(off).unwrap_or_else(|| panic!("no `{off}` inside `{id}`:\n{text}"));
        assert!(on_at < off_at, "`{id}` turns {on} on before {off}, inside its own span:\n{text}");
        assert_eq!((start..end).filter(|&i| lines[i].trim() == *on).count(), 1, "`{id}` writes `{on}` once:\n{text}");
    }
    // The dry operation writes none of the eight words after its banner.
    let dry = banners[4];
    for word in ["M7", "M9", "M801 S100", "M802", "M331", "M332", "M851 S100", "M852"] {
        assert!(lines[dry..].iter().all(|l| l.trim() != word), "the dry operation writes no `{word}`:\n{text}");
    }
    let _ = std::fs::remove_file(&path);
}

/// **A job with no coolant setting posts the program it posted before, byte for byte.**
///
/// The field's default is `off`, and `off` writes nothing: a job whose operations never mention
/// coolant, and the same job asking for `off` on every operation, are the same file. The posted
/// text contains none of the eight words, and the end is still `M5` … `M2`.
#[test]
fn a_job_with_no_coolant_setting_posts_the_program_it_posted_before_byte_for_byte() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({ "op": "face" }));
    let dir = scratch("coolant-none");
    let before = dir.join("before.nc");
    run(&mut s, "cam.post", json!({ "path": before.to_string_lossy() }));

    run(&mut s, "cam.toolpath.set", json!({ "id": "face-1", "coolant": "off" }));
    let off = dir.join("off.nc");
    run(&mut s, "cam.post", json!({ "path": off.to_string_lossy() }));
    let text = std::fs::read_to_string(&off).expect("the program was written");
    // The identity block is the one part that legitimately moves: `cam.toolpath.set` bumps the
    // document's revision, which the header states. Everything under it must not.
    assert_eq!(
        program_body(&std::fs::read_to_string(&before).expect("the program with no coolant field")),
        program_body(&text),
        "`off` changed the program"
    );
    for word in ["M7", "M9", "M801", "M802", "M331", "M332", "M851", "M852"] {
        assert!(!text.lines().any(|l| l.trim() == word), "a dry program writes no `{word}`:\n{text}");
    }
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.last().map(|l| l.trim()), Some("M2"), "{text}");
    let m5 = lines.iter().rposition(|l| l.trim() == "M5").expect("M5");
    assert!(m5 < lines.len() - 1, "M5 precedes the program end:\n{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// **The choice is per operation and can be changed after the fact.** `cam.toolpath.set` turns air
/// on and off again, the job view reports the word and its codes, and a word this machine does not
/// have is refused here rather than silently posting a dry program.
#[test]
fn coolant_is_set_and_cleared_per_operation_and_a_typo_is_refused() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": "rough" }));
    let view = job(&mut s)["job"].clone();
    assert_eq!(view["operations"][0]["coolant"], "off", "{view}");
    assert!(view["operations"][0]["coolant_codes"].is_null(), "{view}");

    let reply = run(&mut s, "cam.toolpath.set", json!({ "id": "rough", "coolant": "air" }));
    assert_eq!(reply["job"]["operations"][0]["coolant"], "air", "{reply}");
    assert!(
        reply["job"]["operations"][0]["coolant_codes"].as_str().is_some_and(|s| s.contains("M7") && s.contains("M9")),
        "the view names the codes the program writes: {reply}"
    );
    let dir = scratch("coolant-set");
    let air = dir.join("air.nc");
    run(&mut s, "cam.post", json!({ "path": air.to_string_lossy() }));
    let text = std::fs::read_to_string(&air).expect("the air program");
    assert!(text.lines().any(|l| l.trim() == "M7"), "{text}");
    assert!(text.lines().any(|l| l.trim() == "M9"), "{text}");

    // `off` clears it again, and the file goes back to the dry one.
    let reply = run(&mut s, "cam.toolpath.set", json!({ "id": "rough", "coolant": "off" }));
    assert_eq!(reply["job"]["operations"][0]["coolant"], "off", "{reply}");
    let dry = dir.join("dry.nc");
    run(&mut s, "cam.post", json!({ "path": dry.to_string_lossy() }));
    let text = std::fs::read_to_string(&dry).expect("the dry program");
    assert!(!text.lines().any(|l| l.trim() == "M7"), "{text}");

    // `M8` flood is the case this machine does not have, and the refusal says what it does have.
    let why = error(&mut s, "cam.toolpath.set", json!({ "id": "rough", "coolant": "flood" }));
    assert!(why.contains("not a coolant this machine has"), "{why}");
    for word in ["air", "vacuum", "auto_vacuum", "external", "off"] {
        assert!(why.contains(word), "the refusal lists `{word}`: {why}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// **The setup sheet is where the operator learns whether to have the compressor on.** Each
/// operation's choice is on the sheet in the operator's words and with the codes; the page's top
/// block names the operations that need air and the ones that run dry; and the HTML table carries
/// the same cell.
#[test]
fn the_setup_sheet_says_per_operation_whether_the_compressor_is_needed() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": "rough", "coolant": "air" }));
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "id": "finish" }));
    let dir = scratch("coolant-sheet");
    let html_path = dir.join("sheet.html");
    let reply = run(&mut s, "cam.setup.sheet", json!({ "path": html_path.to_string_lossy(), "format": "html" }));
    let ops = reply["sheet"]["operations"].as_array().expect("operations");
    assert_eq!(ops[0]["coolant"], "air", "{}", reply["sheet"]);
    assert!(ops[1]["coolant"].is_null(), "an operation that asked for nothing has no coolant: {}", ops[1]);
    let text = reply["text"].as_array().expect("the text page").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(text.contains("Coolant"), "the top block says it:\n{text}");
    assert!(text.contains("compressed air"), "in the operator's words:\n{text}");
    assert!(text.contains("M7 … M9"), "with the codes:\n{text}");
    assert!(text.contains("runs dry: #2 finish"), "and who does not need it:\n{text}");
    assert!(text.contains("COOLANT"), "the operations table has the column:\n{text}");
    let page = std::fs::read_to_string(&html_path).expect("the page was written");
    assert!(page.contains("<th>Coolant</th>"), "the page's table has the column");
    assert!(page.contains("compressed air") && page.contains("M7 … M9"), "and its cells");
    let _ = std::fs::remove_dir_all(&dir);
}

/// **Air on the last operation does not move the end of the program.** The operation's own `M9`
/// closes it before the program's `M5`, which still precedes the retract and `M2` exactly as
/// `carvera.rs` documents: `M2` is the firmware path that also switches air off.
#[test]
fn the_program_still_ends_m5_then_m2_when_the_last_operation_uses_air() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({ "op": "face", "coolant": "air" }));
    let path = scratch("coolant-last").join("part.nc");
    run(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let lines: Vec<&str> = text.lines().collect();
    let at = |word: &str| lines.iter().position(|l| l.trim() == word).unwrap_or_else(|| panic!("no `{word}` in\n{text}"));
    let (m7, m9) = (at("M7"), at("M9"));
    let m5 = lines.iter().rposition(|l| l.trim() == "M5").expect("M5");
    let m2 = lines.iter().rposition(|l| l.trim() == "M2").expect("M2");
    assert!(m7 < m9 && m9 < m5 && m5 < m2, "M7, M9, M5, M2 in that order:\n{text}");
    assert_eq!(lines.last().map(|l| l.trim()), Some("M2"), "{text}");
    let _ = std::fs::remove_dir_all(scratch("coolant-last"));
}

/// **A contour takes one depth for the whole loop, so a loop that crosses a step in the part is
/// held to the surface the part keeps under it.**
///
/// The pinned E13g face 26 is the case: its outline has a 6.00 mm slot cut into it whose floor
/// stands at z = -4.15 mm under a face at z = -0.50 mm (3.65 mm deep), and the contour's own
/// outside offset runs the cutter down that slot. One depth of 9.50 mm — right for the part's
/// outside, where there is no material under the pass at all — is then **5.35 mm through the slot
/// floor**, over ~75 mm of cut: 1071 gouged moves and 50 724 gouged cells, which is what
/// `cam.verify` reported and rightly. The check was not touched; this is the planner refusing, and
/// the numbers it refuses with are the check's own, to 0.01 mm.
#[test]
fn a_contour_whose_loop_crosses_a_floor_step_is_refused_with_the_depth_the_floor_allows() {
    let mut s = Session::default();
    let dir = scratch("e13g-slot-floor");
    let step = dir.join("e13g.step");
    std::fs::write(&step, include_bytes!("../../tests/cam/e13g-face26.step")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": step }));
    let insp = run(&mut s, "document.inspect", json!({}));
    let body = insp["bodies"][0]["name"].as_str().expect("the STEP imports a body").to_string();
    // The blank the card's job is planned on, with the job's own 3.175 mm cutter.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": body, "index": 26},
            "stock": [160.0, 160.0, 26.0],
            "part_offset": [0.0, 0.0, 0.9],
        }),
    );
    let jv = job(&mut s)["job"].clone();
    assert_eq!(jv["face_loops"], 13, "face 26 is the slotted face: {jv}");
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 9.5, "side": "outside"}));
    assert!(why.contains("5.35"), "the refusal names how far inside the part the pass runs: {why}");
    assert!(why.contains("z = -4.15"), "and the surface it breaks: {why}");
    assert!(why.contains("4.15 mm") && why.contains("3.65 mm below the face"), "and the depth that floor allows: {why}");
    assert!(why.contains("one depth for the whole loop"), "and why one depth cannot be right: {why}");
    // A refused operation is not a job that changed.
    assert_eq!(job(&mut s)["job"]["operations"].as_array().map(Vec::len), Some(0), "{}", job(&mut s));

    // The same loop at the depth the floor allows is a cut that is right everywhere on it: the
    // slot's walls come out to their own floor, and the outside is left for a second pass.
    let accepted = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 4.15, "side": "outside"}));
    let ops = accepted["job"]["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 1);
    assert_eq!(ops[0]["op"], "contour");
    assert!(near(ops[0]["min_z"].as_f64().unwrap(), -4.15, 1e-6), "the cut lands on the floor: {accepted}");
    assert!(ops[0]["cut_mm"].as_f64().unwrap() > 100.0, "and still goes round the loop: {accepted}");
    // And the depth the floor allows is one the check has nothing to say about: no gouge on any
    // move of it. (The face is otherwise uncut, so `missed_material` is still standing — that is
    // this one-operation job, not the path.)
    let check = run(&mut s, "cam.verify", json!({}));
    eprintln!(
        "E13G AT 4.15: verdict {} gouges {}",
        check["verdict"],
        check["findings"].as_array().map_or(0, |f| f.iter().filter(|f| f["kind"] == "gouge").count())
    );
    assert!(
        check["findings"].as_array().is_some_and(|f| f.iter().all(|f| f["kind"] != "gouge")),
        "the contour at the floor's own depth is not a gouge anywhere on its path: {}",
        serde_json::to_string_pretty(&check["findings"]).unwrap_or_default()
    );

    // One millimetre deeper is refused again, and by the same number: the refusal is the surface,
    // not a margin around the depth that happened to be asked for first.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 5.15, "side": "outside"}));
    assert!(why.contains("1.00 mm into the part") && why.contains("4.15 mm"), "{why}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The other half: **a loop under one surface has no step to cross, and plans exactly as it did.**
///
/// The contrast with the case above is the surface under the loop, not the depth: this contour
/// runs round a plain 100 x 60 x 10 box, so the part's surface under every millimetre of it is the
/// one top face at z = -0.50. One depth is right (or wrong) on the whole loop together; there is
/// no second surface for it to be wrong against, so the planner plans it as it always has — the
/// same segments, the same cutting distance, byte for byte — and leaves the judgement of a cut
/// that goes into the material to `cam.verify`, which is the command whose job that is. (What it
/// says about this one is pinned below: the planner did not quietly take the check's place.)
#[test]
fn a_contour_under_one_flat_surface_still_plans_as_it_always_did() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let view = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 10.0}));
    let op = &view["job"]["operations"][0];
    eprintln!("FLAT CONTOUR: {}", serde_json::to_string(op).expect("the op serialises"));
    assert_eq!(op["op"], "contour", "{view}");
    assert!(near(op["min_z"].as_f64().unwrap(), -10.0, 1e-9), "the depth it asked for: {op}");
    assert_eq!(op["tabs"], Value::Null, "no tabs unless they were asked for: {op}");
    // The plan itself, pinned: these are the numbers the planner built for this loop before this
    // card, and it is the same call to `contour::plan` — the new refusal either answers with a
    // sentence or leaves the plan alone, it never edits it.
    //
    // Re-measured when the level boundary stopped lifting (`PathBuilder::reenter` no longer lifts
    // and plunges when the cutter is already on the arrival point — a closed loop ends where it
    // started, so all nine boundaries of this ten-pass loop did). 72 segments → 54: two moves per
    // boundary, the lift and the plunge, both at one X/Y. `cut_mm` 3168.21 → 3078.21: exactly the
    // 90 mm those plunges were (6+7+…+14 mm from safe_z to each floor), all of it air. The loop,
    // its depth and its tabs are untouched.
    // Re-measured again when contour added a clean lead-out segment on exit (Block 3 / smooth wall
    // exit without dwell mark): 54 -> 55 segments, `cut_mm` 3078.21 -> 3106.85.
    assert_eq!(op["segments"], 55, "the whole loop, unchanged: {op}");
    assert!(near(op["cut_mm"].as_f64().unwrap(), 3106.85, 1e-2), "the cutting distance, unchanged: {op}");

    // And the check still has the last word on a cut that goes into the material: the planner
    // refused the *impossible* one-depth loop above, not the job of judging a groove.
    let check = run(&mut s, "cam.verify", json!({}));
    eprintln!("FLAT VERDICT: {}", check["verdict"]);
    assert_eq!(check["verdict"], "GOUGE", "the cut is in material and the check says so: {check}");
    assert!(check["findings"].as_array().is_some_and(|f| f.iter().any(|f| f["kind"] == "gouge")), "a gouge finding, not a new kind: {check}");
}

// ---------------------------------------------------------------------------------------------
// Hand-authored toolpaths: a trace, an entry the operator chose, leads, and literal blocks.
// ---------------------------------------------------------------------------------------------

/// The job these tests trace on: a 100 x 60 x 10 box with 2 mm of blank above it, so a cut 1.5 mm
/// deep is a groove in the stock and not a groove in the part.
fn traceable() -> Session {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 2.0}));
    mount_default_cutter(&mut s);
    s
}

/// A trace-only job always leaves material standing away from the line, which is what the check
/// rightly calls `MISSED_MATERIAL`: the operator who drew one path has not planned the rest of the
/// blank. Posting is therefore forced — the operator is the authority on their own machine — and
/// what these tests hold the file to is the **readback**, which is about the bytes and not about
/// the plan.
fn post_forced(s: &mut Session, name: &str) -> (String, Value) {
    let path = scratch(name).join("part.nc").to_string_lossy().to_string();
    let out = run(s, "cam.gcode.export", json!({"path": path, "force": true}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let _ = std::fs::remove_file(&path);
    (text, out)
}

/// The cutting moves of one operation, as `cam.path` gives them.
fn cuts_of<'a>(path: &'a Value, op: &str) -> Vec<&'a Value> {
    path["moves"].as_array().expect("moves").iter().filter(|m| m["op"] == op && m["kind"] != "rapid").collect()
}

/// **A trace follows the line it is given.** A slot centreline cut on the line, and an arc cut with
/// the cutter to the left of travel: the plan is the offset path, and the simulated groove is where
/// the curve is — the wall of it lands on the drawing.
#[test]
fn a_trace_cuts_the_line_it_is_given_on_the_line_and_at_the_offset() {
    let mut s = traceable();
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "slot", "entry": "plunge",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}]
        }),
    );
    let radius = 3.175 / 2.0;
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "arc", "side": "left", "entry": "plunge",
            "path": [{"kind": "arc", "centre": [0.0, 0.0], "radius": 15.0, "start_deg": 0.0, "sweep_deg": 90.0}]
        }),
    );

    // **The plan is the path the cutter runs.** On the line: every cutting move of the slot has its
    // centre at y = 0. Offset: every cutting move of the arc is one cutter radius inside the drawn
    // 15 mm arc, so its centre is at 15 - 1.5875 = 13.4125.
    let path = run(&mut s, "cam.path", json!({}));
    let slot = cuts_of(&path, "slot");
    assert!(!slot.is_empty(), "the slot planned no cut: {path}");
    for m in &slot {
        let y = m["end"][1].as_f64().expect("y");
        assert!(y.abs() < 1e-6, "a slot cut at y = {y} is not on the line: {m}");
    }
    let arc = cuts_of(&path, "arc");
    assert!(!arc.is_empty(), "the arc planned no cut: {path}");
    assert!(path["moves"].as_array().unwrap().iter().any(|m| m["op"] == "arc" && m["kind"] == "arc"), "the arc is not cut as an arc: {path}");
    for m in &arc {
        let e = &m["end"];
        let (x, y) = (e[0].as_f64().unwrap(), e[1].as_f64().unwrap());
        let r = (x * x + y * y).sqrt();
        assert!((r - (15.0 - radius)).abs() < 1e-3, "a cut at {r:.4} mm from the centre is not the offset path: {m}");
    }

    // **And the groove is where the curve is.** The cutter's own width is the groove: on the line
    // it runs from y = -1.5875 to +1.5875, and on the arc the wall it leaves is the drawn 15 mm arc
    // itself (the cut comes from inside it).
    //
    // The field is sampled to a fixed budget, so on the job's own 105 mm blank the reply steps every
    // 9th cell — 1.35 mm — however fine a stride is asked for. That is coarse against a 3.175 mm
    // groove. The field can be asked for a **window** instead: 40 x 40 mm round the arc at the job's
    // own resolution and thickness brings the sample step to 0.75 mm, which resolves every wall of
    // the groove to within one sample.
    //
    // Only the arc's own quadrant is judged: the slot runs along y = 0 out to x = ±20, so its
    // groove is inside the same annulus as the arc's and would be counted by a radius test alone.
    let z = job(&mut s)["job"]["stock"]["size"][2].as_f64().expect("stock z");
    run(&mut s, "cam.sim.reset", json!({"stock": [40.0, 40.0, z]}));
    run(&mut s, "cam.sim.run", json!({}));
    let field = run(&mut s, "cam.sim.field", json!({"stride": 2}));
    let samples = field["samples"].as_array().expect("samples");
    assert!(!samples.is_empty(), "nothing was cut: {field}");
    let cell = field["cell"][0].as_f64().expect("cell");
    let step = field["sample_stride"].as_u64().expect("sample_stride") as f64 * cell;
    assert!(step < radius / 2.0, "the field is sampled every {step:.2} mm, which cannot resolve a {:.3} mm groove: {field}", 2.0 * radius);
    let (mut on_line, mut off_line, mut at_wall, mut at_inner) = (0, 0, 0, 0);
    let mut past_wall = 0;
    for sm in samples {
        let at = sm["at"].as_array().expect("at");
        let (x, y) = (at[0].as_f64().unwrap(), at[1].as_f64().unwrap());
        let depth = sm["depth"].as_f64().unwrap();
        if depth <= 1e-9 {
            continue;
        }
        if y.abs() < 1.0 && (-19.0..=19.0).contains(&x) {
            on_line += 1;
        }
        if y.abs() > 3.0 && x.abs() < 30.0 && y < 6.0 && (x * x + y * y).sqrt() < 9.0 {
            off_line += 1;
        }
        // The arc's quadrant, clear of the slot's own half-width.
        if x <= 1.6 || y <= 1.6 {
            continue;
        }
        let r = (x * x + y * y).sqrt();
        if (r - 15.0).abs() <= step {
            at_wall += 1;
        }
        if (r - (15.0 - 2.0 * radius)).abs() <= step {
            at_inner += 1;
        }
        if r > 15.0 + step {
            past_wall += 1;
        }
    }
    assert!(
        on_line > 20 && off_line == 0 && at_wall > 10 && at_inner > 10 && past_wall == 0,
        "the groove is not where the curve is: {on_line} on the line, {off_line} beside it, \
         {at_wall} at the outer wall, {at_inner} at the inner wall, {past_wall} past it — \
         sampled every {step:.2} mm (stride {}) on a {:.3} mm cutter",
        field["sample_stride"],
        2.0 * radius
    );
}

/// **The entry is the operator's, not the planner's.** On a material that tolerates a plunge the
/// planner plunges; told to ramp, it ramps — and the file says so, with the readback still passing.
#[test]
fn a_forced_ramp_marches_down_the_line_and_the_posted_program_shows_it() {
    let mut s = boxed();
    // MDF is a material `allows_plunge` says yes to, so `auto` would plunge here: the ramp in this
    // test is the one the operator asked for and not the policy's.
    run(&mut s, "cam.job.create", json!({"face_allowance": 2.0, "material": "mdf"}));
    mount_default_cutter(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "ramped", "entry": "ramp", "ramp_angle": 3.0,
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}]
        }),
    );
    let path = run(&mut s, "cam.path", json!({}));
    let zs: Vec<f64> = cuts_of(&path, "ramped").iter().map(|m| m["end"][2].as_f64().unwrap()).collect();
    let between = zs.iter().filter(|z| **z < -1e-6 && **z > -1.5 + 1e-9).count();
    assert!(between >= 4, "no descent along the line: {zs:?}");

    let (text, out) = post_forced(&mut s, "ramp");
    // The file carries the descent: cutting Z words strictly between the surface and the floor.
    let mut descending = 0;
    for line in text.lines() {
        let Some(rest) = line.split('Z').nth(1) else { continue };
        let word: String = rest.chars().take_while(|c| c.is_ascii_digit() || *c == '-' || *c == '.').collect();
        if let Ok(z) = word.parse::<f64>() {
            if z < -1e-6 && z > -1.5 + 1e-9 {
                descending += 1;
            }
        }
    }
    assert!(descending >= 3, "the posted program does not ramp: {text}");
    assert_eq!(out["readback"]["round_trip"], true, "the ramped file does not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");
}

/// The block's own G word, as a file spells it: `G0`, `G00`, `G1`, `G2`, `G02`, `G3`, `G03`…
///
/// Matching on `contains("G2")` is wrong twice over: `G21` (millimetres) contains it, and the
/// linearising comment a chorded arc carries *names* the word it stands for (`(arc G3 linearised,
/// 15 chords)`). So a comment is no block at all, and the word has to be a token of its own.
fn g_word(line: &str) -> Option<&str> {
    let code = line.trim_start();
    if code.starts_with('(') || code.starts_with(';') {
        return None;
    }
    code.split_whitespace().find(|w| w.len() >= 2 && w.starts_with('G') && w[1..].chars().all(|c| c.is_ascii_digit()))
}

/// **A lead-in arc is in the G-code, and the readback round-trips it.**
///
/// Two posts, because the two things a lead can be written as are different claims: the Carvera's
/// proven dialect **chords** it (every machine-proofed Carvera file linearises), and a dialect that
/// interpolates writes `G2`/`G3` with `I`/`J`. The lead has to be an arc in both — a real arc block
/// where the machine can draw one, and a chord chain the readback measures against the planned
/// circle where it cannot.
#[test]
fn a_lead_in_arc_is_posted_and_survives_the_readback() {
    let mut s = traceable();
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "led", "entry": "plunge",
            "lead_in": {"kind": "arc", "size": 2.0},
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}]
        }),
    );
    let path = run(&mut s, "cam.path", json!({}));
    assert!(path["moves"].as_array().unwrap().iter().any(|m| m["op"] == "led" && m["kind"] == "arc"), "the lead is not an arc in the plan: {path}");

    // **The interpolating post draws it.** A `G2`/`G3` block carrying `I`/`J`, which is the arc the
    // operator asked for and not a chain of straight moves standing in for it.
    let file = scratch("lead-arcs").join("part.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": file, "post": "grbl", "force": true}));
    let text = std::fs::read_to_string(&file).expect("the program was written");
    let _ = std::fs::remove_file(&file);
    let arcs: Vec<&str> = text.lines().filter(|l| matches!(g_word(l), Some("G2" | "G02" | "G3" | "G03"))).collect();
    assert!(!arcs.is_empty(), "no arc block in the file: {text}");
    assert!(arcs.iter().any(|l| l.contains('I') && l.contains('J')), "the arc block carries no I/J centre: {arcs:?}");
    assert!(out["readback"]["arcs"].as_u64().unwrap() >= 1, "the readback found no arc: {out}");
    assert_eq!(out["readback"]["round_trip"], true, "the lead does not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");

    // **And the machine's own dialect carries the same lead**, as the chord chain it is proven
    // with: no arc block, and the readback still measures the chain against the planned circle.
    let (text, out) = post_forced(&mut s, "lead");
    assert!(
        !text.lines().any(|l| matches!(g_word(l), Some("G2" | "G02" | "G3" | "G03"))),
        "the Carvera dialect chords arcs, and this file interpolates one: {text}"
    );
    assert!(out["readback"]["planned_arcs"].as_u64().unwrap_or(0) >= 1, "the plan lost the lead arc: {out}");
    assert_eq!(out["readback"]["round_trip"], true, "the chorded lead does not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");
}

/// **The escape hatch is not a hole in the verification.** A block may comment, dwell and switch an
/// accessory; a line that would move the machine is refused where it is typed, with the line number
/// the caller can count to, and never joins the job.
#[test]
fn a_manual_block_that_would_move_the_machine_is_refused_with_its_line_number() {
    let mut s = traceable();
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "hasty",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}],
            "blocks": [{"when": "start", "lines": ["M491", "G83 X0 Y0 Z-5 R1 Q2"]}]
        }),
    );
    assert!(why.contains("lines[1]"), "the refusal does not name the line: {why}");
    assert!(why.contains("canned cycle"), "{why}");
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "hasty",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}],
            "blocks": [{"when": "start", "lines": ["M6 T2"]}]
        }),
    );
    assert!(why.contains("lines[0]"), "the refusal does not name the line: {why}");
    assert!(why.contains("tool change"), "{why}");
    // And the axis words are refused too: a block that moves is a move nothing checked.
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "hasty",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}],
            "blocks": [{"when": "start", "lines": ["G1 X10"]}]
        }),
    );
    assert!(why.contains("lines[0]") && why.contains("motion code"), "{why}");
    // The job is untouched by every refusal above: nothing was half-added.
    assert_eq!(job(&mut s)["job"]["operations"].as_array().map(Vec::len), Some(0), "a refused operation joined the job");
}

/// **And a block that the machine can take is written, in the operator's own words.**
#[test]
fn a_legal_manual_block_is_spliced_into_the_program() {
    let mut s = traceable();
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "probed", "entry": "plunge",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}],
            "blocks": [{"when": "start", "lines": ["(probe the setter by hand)", "M491", "G4 P1"]},
                       {"when": "end", "lines": ["M9"]}]
        }),
    );
    let (text, out) = post_forced(&mut s, "blocks");
    for line in ["(probe the setter by hand)", "M491", "G4 P1"] {
        assert!(text.lines().any(|l| l.trim() == line), "the block's `{line}` is not in the file: {text}");
    }
    assert_eq!(out["readback"]["round_trip"], true, "a legal block broke the readback: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");
    assert_eq!(out["readback"]["machine_blocks"].as_u64(), Some(0), "a block was counted as a machine-side move: {out}");
}

/// The path is a trace's alone, and its pieces have to meet: a `path` on a pocket, a trace with no
/// path, and a gap between two pieces are each refused by name.
#[test]
fn a_path_that_is_not_one_path_is_refused_by_name() {
    let mut s = traceable();
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 1.0, "path": [{"kind": "line", "from": [0, 0], "to": [1, 1]}]}));
    assert!(why.contains("only `trace` takes it"), "{why}");
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "trace", "depth": 1.0}));
    assert!(why.contains("`path` is empty"), "{why}");
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "trace", "depth": 1.0, "path": [
            {"kind": "line", "from": [0, 0], "to": [10, 0]},
            {"kind": "line", "from": [15, 0], "to": [20, 0]}
        ]}),
    );
    assert!(why.contains("have to meet"), "{why}");
    // A trace takes no region: it follows the line, not an area.
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "trace", "depth": 1.0, "region": {"loops": [1]}, "path": [{"kind": "line", "from": [0, 0], "to": [10, 0]}]}),
    );
    assert!(why.contains("drop `region`"), "{why}");
}

/// **Every one of them can be set after the fact, too.** The operation is added the way an operator
/// types it the first time — a line, on the line, plunged — and then `cam.toolpath.set` re-gives the
/// path, swaps the entry for a ramp, hangs a lead-in arc on it and splices a block. The plan and the
/// program are the ones those four changes describe, and the lead can be taken off again.
#[test]
fn a_trace_can_be_retuned_after_it_is_added() {
    let mut s = traceable();
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "drawn", "entry": "plunge",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}]
        }),
    );
    run(
        &mut s,
        "cam.toolpath.set",
        json!({
            "id": "drawn", "entry": "ramp", "ramp_angle": 3.0,
            "lead_in": {"kind": "arc", "size": 2.0},
            "blocks": [{"when": "start", "lines": ["(cut after the fact)"]}],
            "path": [{"kind": "line", "from": [-15.0, 5.0], "to": [15.0, 5.0]}]
        }),
    );
    let view = job(&mut s);
    let op = &view["job"]["operations"][0];
    assert_eq!(op["entry"], "ramp", "{view}");
    assert_eq!(op["blocks"], json!(["(cut after the fact)"]), "{view}");
    assert!(op["leads"].as_str().is_some_and(|l| l.contains("arc")), "the lead did not land: {view}");
    assert_eq!(op["path"]["pieces"], 1, "{view}");

    // The line moved with the path: every cutting move at depth is on y = 5 now. The moves above
    // it are the approach and the lead-in arc, which meet the line at its own start and are not on
    // the line yet.
    let path = run(&mut s, "cam.path", json!({}));
    let cuts = cuts_of(&path, "drawn");
    let cut: Vec<_> = cuts.iter().filter(|m| m["kind"] != "arc").collect();
    assert!(!cut.is_empty(), "the re-given line planned no cut: {path}");
    let mut at_depth = 0;
    for m in cut {
        let z = m["end"][2].as_f64().expect("z");
        if (z + 1.5).abs() > 1e-9 {
            continue;
        }
        at_depth += 1;
        let y = m["end"][1].as_f64().expect("y");
        assert!((y - 5.0).abs() < 1e-6, "the re-given line was not cut at y = 5: {m}");
    }
    assert!(at_depth >= 1, "nothing was cut at the re-given path's depth: {path}");

    // And the block is in the file, with the readback still clean.
    let (text, out) = post_forced(&mut s, "retuned");
    assert!(text.lines().any(|l| l.trim() == "(cut after the fact)"), "the block is not in the file: {text}");
    assert_eq!(out["readback"]["round_trip"], true, "the retuned file does not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");

    // A lead is a choice like any other: `clear_lead_in` takes it off and the operation enters on
    // the geometry again.
    run(&mut s, "cam.toolpath.set", json!({"id": "drawn", "clear_lead_in": true}));
    let view = job(&mut s);
    assert!(view["job"]["operations"][0]["leads"].is_null(), "the lead survived `clear_lead_in`: {view}");
    let path = run(&mut s, "cam.path", json!({}));
    assert!(
        !path["moves"].as_array().unwrap().iter().any(|m| m["op"] == "drawn" && m["kind"] == "arc"),
        "an arc is still cut after `clear_lead_in`: {path}"
    );
}

/// **The path can be a drawing, not a list of numbers.** A piece whose kind is `sketch` names the
/// sketch; its curves are read when the operation is added and kept as pieces, an arc staying an
/// arc. The cutter runs the drawing offset to the side that was asked for, and the program is that
/// offset path — the same program a hand-typed path of the same geometry posts.
#[test]
fn a_trace_follows_the_curves_of_a_sketch_it_is_given() {
    let mut s = boxed();
    // On the part's top face (z = 10): a line from (30, 15) to (50, 15) and a quarter arc centred
    // (50, 30) of radius 15 that starts where the line ends. In the stock frame (X and Y from the
    // blank's centre, the box being 100 x 60 centred on the origin) that is (-20, -15) -> (0, -15)
    // and then the arc round (0, 0).
    let sketch = run(&mut s, "sketch.create", json!({"name": "Slot", "plane": "XY", "offset": "10"}))["sketch"].as_u64().expect("a sketch id");
    run(&mut s, "sketch.line", json!({"points": [[30.0, 15.0], [50.0, 15.0]]}));
    run(&mut s, "sketch.arc.center_point", json!({"center": [50.0, 30.0], "start": [50.0, 15.0], "sweep": 90.0}));
    run(&mut s, "sketch.finish", json!({}));

    run(&mut s, "cam.job.create", json!({"face_allowance": 2.0}));
    mount_default_cutter(&mut s);
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 1.5, "id": "drawn", "entry": "plunge", "side": "left",
            "path": [{"kind": "sketch", "sketch": sketch}]
        }),
    );

    // **The document keeps the pieces, not the pointer**: one line and one arc, so a later edit to
    // the sketch cannot move a program that was already posted.
    let view = job(&mut s);
    let op = &view["job"]["operations"][0];
    assert_eq!(op["path"]["pieces"], 2, "the sketch did not become two pieces: {view}");

    let radius = 3.175 / 2.0;
    let path = run(&mut s, "cam.path", json!({}));
    let cuts = cuts_of(&path, "drawn");
    assert!(!cuts.is_empty(), "the sketch planned no cut: {path}");
    // The line, one cutter radius to the left of +X travel (stock y = -15 + r).
    let mut on_line = 0;
    for m in cuts.iter().filter(|m| m["kind"] != "arc") {
        let (x, y) = (m["end"][0].as_f64().unwrap(), m["end"][1].as_f64().unwrap());
        if (-20.0..=0.0).contains(&x) && (y - (-15.0 + radius)).abs() < 1e-6 {
            on_line += 1;
        }
    }
    assert!(on_line >= 1, "the line was not cut one radius to its left: {path}");
    // And the arc is still an arc, its centre one radius inside the drawn 15 mm one.
    let arcs: Vec<&Value> = cuts.iter().copied().filter(|m| m["kind"] == "arc").collect();
    assert!(!arcs.is_empty(), "the sketch's arc was not cut as an arc: {path}");
    for m in &arcs {
        let (x, y) = (m["end"][0].as_f64().unwrap(), m["end"][1].as_f64().unwrap());
        let r = (x * x + y * y).sqrt();
        assert!((r - (15.0 - radius)).abs() < 1e-3, "a cut {r:.4} mm from the arc's centre is not the offset path: {m}");
    }

    // Posted: the arc is a `G2`/`G3` block carrying its centre, and the file reads back as planned.
    let file = scratch("sketch-path").join("part.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": file, "post": "grbl", "force": true}));
    let text = std::fs::read_to_string(&file).expect("the program was written");
    let _ = std::fs::remove_file(&file);
    let arcs: Vec<&str> = text.lines().filter(|l| matches!(g_word(l), Some("G2" | "G02" | "G3" | "G03"))).collect();
    assert!(!arcs.is_empty(), "the sketch's arc is not an arc in the file: {text}");
    assert!(arcs.iter().any(|l| l.contains('I') && l.contains('J')), "the arc carries no centre: {arcs:?}");
    assert_eq!(out["readback"]["round_trip"], true, "the sketch's path does not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");
    assert!(out["readback"]["planned_arcs"].as_u64().unwrap_or(0) >= 1, "{out}");
}

/// **A sketch path names the curves it cuts, and a path that is not one path is refused by name.**
/// Naming a curve cuts that curve; naming every curve of a drawing whose pieces do not meet is a
/// refusal that quotes the gap, not a rapid through the part.
#[test]
fn a_sketch_path_names_its_curves_and_refuses_a_path_that_is_not_one() {
    let mut s = boxed();
    let sketch = run(&mut s, "sketch.create", json!({"name": "Two", "plane": "XY", "offset": "10"}))["sketch"].as_u64().expect("a sketch id");
    let first = run(&mut s, "sketch.line", json!({"points": [[30.0, 15.0], [40.0, 15.0]]}))["curves"][0].clone();
    run(&mut s, "sketch.line", json!({"points": [[60.0, 15.0], [70.0, 15.0]]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "cam.job.create", json!({"face_allowance": 2.0}));
    mount_default_cutter(&mut s);

    // A named curve is a path of its own, by id or by ordinal.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "trace", "depth": 1.0, "id": "one", "entry": "plunge",
               "path": [{"kind": "sketch", "sketch": sketch, "curves": [first]}]}),
    );
    assert_eq!(job(&mut s)["job"]["operations"][0]["path"]["pieces"], 1, "one curve is one piece");
    run(&mut s, "cam.toolpath.set", json!({"id": "one", "path": [{"kind": "sketch", "sketch": sketch, "curves": ["1"]}]}));
    assert_eq!(job(&mut s)["job"]["operations"][0]["path"]["pieces"], 1, "curve 1 is the first curve");

    // Every curve of the drawing is the whole drawing, and its two lines are 20 mm apart: refused.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "trace", "depth": 1.0, "id": "both", "path": [{"kind": "sketch", "sketch": sketch}]}));
    assert!(why.contains("do not form one path"), "the refusal does not say the path is broken: {why}");
    // A curve id the sketch does not have is named with the ids it does.
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "trace", "depth": 1.0, "id": "lost",
               "path": [{"kind": "sketch", "sketch": sketch, "curves": ["l99"]}]}),
    );
    assert!(why.contains("no curve with that id") && why.contains("`l1`"), "{why}");
    // A sketch the design does not have is the design's, said by id.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "trace", "depth": 1.0, "id": "nowhere", "path": [{"kind": "sketch", "sketch": 9999}]}));
    assert!(why.contains("no sketch with that feature id"), "{why}");
    // And a sketch piece carries no geometry of its own: the curves are the geometry.
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "trace", "depth": 1.0, "id": "mixed",
               "path": [{"kind": "sketch", "sketch": sketch, "from": [0, 0]}]}),
    );
    assert!(why.contains("carries geometry of its own"), "{why}");
}

/// **A lead belongs to a contour too.** The approach is the quarter arc the operator asked for,
/// around the profile's own start corner, and it is where the cutter comes down: the descent runs
/// along the lead instead of down the wall. The file carries that descent and still reads back.
#[test]
fn a_contour_takes_a_lead_in_and_a_lead_out() {
    let mut s = traceable();
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "depth": 1.5, "id": "prof", "entry": "plunge",
               "lead_in": {"kind": "arc", "size": 2.0}, "lead_out": {"kind": "line", "size": 1.0}}),
    );
    let path = run(&mut s, "cam.path", json!({}));
    let cuts = cuts_of(&path, "prof");
    // The lead is the only cutting below the surface and above the first level: a quarter circle of
    // radius 2, whose ends are a chord of 2*sqrt(2).
    let descent: Vec<&Value> = cuts
        .iter()
        .copied()
        .filter(|m| {
            let z = m["end"][2].as_f64().unwrap();
            z < -1e-6 && z > -1.0 + 1e-9
        })
        .collect();
    assert!(descent.len() >= 6, "the lead was not cut as a descent: {path}");
    // The descent runs from the surface (the start of its first move) to the first level (where the
    // profile is first cut), so those two points are the quarter arc's own ends.
    let first = descent.first().expect("a first descent move")["start"].as_array().expect("a point").clone();
    let last = cuts.iter().find(|m| near(m["end"][2].as_f64().unwrap_or(0.0), -1.0, 1e-9)).expect("the first level")["end"]
        .as_array()
        .expect("a point")
        .clone();
    let chord =
        ((first[0].as_f64().unwrap() - last[0].as_f64().unwrap()).powi(2) + (first[1].as_f64().unwrap() - last[1].as_f64().unwrap()).powi(2)).sqrt();
    assert!(
        (chord - 2.0 * std::f64::consts::SQRT_2).abs() < 0.02,
        "the descent is not a quarter arc of radius 2 (its chord is {chord:.3} mm): {path}"
    );
    // It comes down: the first move is at the surface and the last at the first level.
    assert!(first[2].as_f64().unwrap().abs() < 1e-9, "the lead does not start at the surface: {first:?}");
    assert!(near(last[2].as_f64().unwrap(), -1.0, 1e-9), "the lead does not reach the level: {last:?}");

    let (text, out) = post_forced(&mut s, "contour-lead");
    assert_eq!(out["readback"]["round_trip"], true, "the contour's leads do not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");
    // The file carries the descent: Z words strictly between the surface and the first level.
    let mut descending = 0;
    for line in text.lines() {
        let Some(rest) = line.split('Z').nth(1) else { continue };
        let word: String = rest.chars().take_while(|c| c.is_ascii_digit() || *c == '-' || *c == '.').collect();
        if let Ok(z) = word.parse::<f64>() {
            if z < -1e-6 && z > -1.0 + 1e-9 {
                descending += 1;
            }
        }
    }
    assert!(descending >= 6, "the posted program does not carry the lead's descent: {text}");
}

/// **The entry is the operator's on an area too.** MDF is a material the planner plunges into by
/// itself; told to helix, a pocket spirals down to its floor — the descent turns, the file carries
/// it, and it still reads back as the plan.
#[test]
fn a_forced_helix_entry_spirals_into_a_pocket_and_survives_the_readback() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 2.0, "material": "mdf"}));
    mount_default_cutter(&mut s);
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "well", "entry": "helix", "region": {"loops": [1]}}));
    let path = run(&mut s, "cam.path", json!({}));
    let between: Vec<&Value> = cuts_of(&path, "well")
        .into_iter()
        .filter(|m| {
            let z = m["end"][2].as_f64().unwrap();
            z < -1e-6 && z > -3.0 + 1e-9
        })
        .collect();
    assert!(between.len() >= 4, "no helical descent into the pocket: {path}");
    let xs: std::collections::BTreeSet<i64> = between.iter().map(|m| (m["end"][0].as_f64().unwrap() * 1000.0).round() as i64).collect();
    assert!(xs.len() > 1, "the descent never turns, so it is a plunge and not a helix: {path}");

    let (text, out) = post_forced(&mut s, "helix-entry");
    assert_eq!(out["readback"]["round_trip"], true, "the helical entry does not read back: {out}");
    assert_eq!(out["readback"]["faults"].as_array().map(Vec::len), Some(0), "{out}");
    // The file carries the descent: Z words strictly between the surface and the floor.
    let mut descending = 0;
    for line in text.lines() {
        let Some(rest) = line.split('Z').nth(1) else { continue };
        let word: String = rest.chars().take_while(|c| c.is_ascii_digit() || *c == '-' || *c == '.').collect();
        if let Ok(z) = word.parse::<f64>() {
            if z < -1e-6 && z > -3.0 + 1e-9 {
                descending += 1;
            }
        }
    }
    assert!(descending >= 4, "the posted program does not spiral: {text}");
}

/// **The pinned E13g fixtures are written at the format this tree reads, and must stay that way.**
///
/// Six pinned tests read `e13g-setupA.solidcraft`. It was re-saved once by a build carrying three
/// format steps this tree does not have, and all six went red inside `doc.open` — before a line of
/// CAM code ran — which reads exactly like a CAM regression. A fixture four cards share is a pin,
/// not a scratch file, and this is the one-line canary that says so: it fails naming the fixture
/// and the open error, instead of six failures that look like the planner's fault.
#[test]
fn the_pinned_e13g_fixtures_open_in_this_build() {
    let pins: [(&str, &[u8]); 2] = [
        ("e13g-setupA.solidcraft", include_bytes!("../../tests/cam/e13g-setupA.solidcraft")),
        ("e13g-sequence.solidcraft", include_bytes!("../../tests/cam/e13g-sequence.solidcraft")),
    ];
    for (name, bytes) in pins {
        let mut s = Session::default();
        let dir = scratch(&format!("e13g-pin-{name}"));
        let path = dir.join(name);
        std::fs::write(&path, bytes).expect("the fixture writes");
        if let Err(e) = s.execute("doc.open", &json!({ "path": path })) {
            panic!(
                "{name} no longer opens in this build: {e}. It is a pin the whole campaign reads: re-save it from \
                 a build of this branch, or restore the committed copy — do not raise this tree's format to match \
                 a file some other build wrote"
            );
        }
    }
}

// ---------------------------------------------------------------- the rack a job inherits
//
// `cam.tools.set` is how an operator says what is in the pockets: the flute count, the flute
// length and the overall length are the numbers the post's tool banner and `cam.verify`'s
// shank-and-holder clearance are read from. A job built again — a new blank, another stock, the
// same machine — used to drop all three, and the check then reported that the shank had never
// been measured rather than measuring it: the one gate meant to catch a long flute rubbing a wall,
// failing open.

/// The rack from the report: a 1/8 in flat, two flutes, 17 mm of flute, 38 mm overall.
fn reported_rack() -> Value {
    json!({"tools": [{
        "number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2,
        "flute_length": 17.0, "overall_length": 38.0, "rpm": 12000, "kind": "flat",
        "name": "1/8 in flat, 17 mm flute",
    }]})
}

#[test]
fn a_job_built_again_without_naming_a_cutter_keeps_the_rack_it_was_cut_with() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.tools.set", reported_rack());
    // The job is rebuilt: a new blank, its material named, nothing said about the rack. The rack
    // is the machine's setup, so it is still in the pockets.
    let view = run(&mut s, "cam.job.create", json!({"material": "plastic"}))["job"].clone();
    let tool = &view["tools"][0];
    assert_eq!(tool["flutes"], 2, "the flute count survived the rebuild: {tool}");
    assert_eq!(tool["flute_length"], 17.0, "and the flute length: {tool}");
    assert_eq!(tool["overall_length"], 38.0, "and the overall length: {tool}");
    assert_eq!(tool["name"], "1/8 in flat, 17 mm flute", "and the name: {tool}");
}

#[test]
fn the_program_built_again_names_the_rack_s_two_flutes() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.tools.set", reported_rack());
    run(&mut s, "cam.job.create", json!({"material": "plastic"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "side": "outside", "depth": 9.5, "tool": 1}));
    let text = std::fs::read_to_string(exported(&mut s, "rack-banner")).expect("a program was written");
    let banner = text.lines().find(|l| l.contains(":: tool T1,")).unwrap_or_else(|| panic!("the program has no tool banner:\n{text}"));
    eprintln!("TOOL BANNER: {banner}");
    assert!(banner.contains("2 fl"), "the banner names the rack's two flutes: {banner}");
    assert!(!banner.contains("1 fl"), "and not the default one: {banner}");
    assert!(banner.contains("flute 17"), "and the reach the rack states: {banner}");
}

/// The rack from the report's other half: the same Ø3.175 body as a 25 mm spiral O-flute.
fn o_flute_rack(name: &str) -> Value {
    json!({"tools": [{
        "number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1,
        "flute_length": 25.0, "overall_length": 38.0, "rpm": 12000, "kind": "flat",
        "name": name,
    }]})
}

/// The r43a blank strip — the job the report was written from — opened on its own fixture.
fn blank_strip(scratch_name: &str) -> Session {
    let mut s = Session::default();
    let dir = scratch(scratch_name);
    let design = dir.join("r43a-blank-strip.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/r43a-blank-strip.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    run(&mut s, "cam.job", json!({}));
    s
}

/// The same strip with a rack that never says what the cutter is — the shape field absent, which
/// is how a design written before a tool had a shape reads.
fn blank_strip_without_a_shape(scratch_name: &str) -> Session {
    let mut s = Session::default();
    let dir = scratch(scratch_name);
    let design = dir.join("r43a-blank-strip-no-kind.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/r43a-blank-strip-no-kind.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    run(&mut s, "cam.job", json!({}));
    s
}

/// **A shape word nobody wrote down is not printed.** `cam-core` plans every cutter it does not
/// know as a flat one, because that is what the passes are walked for — but `flat` is a claim
/// about the bit in the spindle, and a rack that never said it must not have it said for it. The
/// name, the diameter, the flute count and the reach are still the rack's own, so the operator
/// still has everything the document states; the one word nobody stated is the one left out.
#[test]
fn a_rack_that_never_says_what_the_cutter_is_posts_no_shape_word() {
    let mut s = blank_strip_without_a_shape("no-shape-banner");
    let text = std::fs::read_to_string(exported(&mut s, "no-shape-banner")).expect("a program was written");
    let banner = text.lines().find(|l| l.contains(":: tool T1,")).unwrap_or_else(|| panic!("the program has no tool banner:\n{text}"));
    eprintln!("TOOL BANNER: {banner}");
    assert!(!banner.contains("flat ·"), "no shape word was invented: {banner}");
    assert!(banner.contains("\"1/8 in flat, 17 mm flute\""), "the name is still the rack's (and it is a name, not a shape word): {banner}");
    assert!(banner.contains("Ø3.175"), "the body it cuts: {banner}");
    assert!(banner.contains("1 fl") && banner.contains("flute 17"), "and the reach it states: {banner}");
}

/// **The banner names the cutter, not only its diameter.** Report (`r43a_blank_strip_12in.nc`):
/// the rack's `1/8 in spiral O-flute, 25 mm` posted `( contour-2 contour :: tool T1, 3.175 mm
/// flat, 1 flutes, 12000 rpm )` — the same comment the 17 mm two-flute flat posts — so the two
/// cutters were the same header, and the one field an operator checks a program against at the
/// machine (which cutter, how much reach) was wrong or missing.
///
/// Re-posted here on the blank strip itself, retooled to the O-flute the report names.
#[test]
fn the_program_names_the_cutter_the_rack_names_and_its_reach() {
    let mut s = blank_strip("o-flute-banner");
    run(&mut s, "cam.tools.set", o_flute_rack("1/8 in spiral O-flute, 25 mm"));
    let text = std::fs::read_to_string(exported(&mut s, "o-flute-banner")).expect("a program was written");
    let banner = text.lines().find(|l| l.contains(":: tool T1,")).unwrap_or_else(|| panic!("the program has no tool banner:\n{text}"));
    eprintln!("TOOL BANNER: {banner}");
    assert!(banner.contains("\"1/8 in spiral O-flute, 25 mm\""), "the banner names the cutter the rack names: {banner}");
    assert!(banner.contains("flute 25"), "and the reach the rack states: {banner}");
    assert!(banner.contains("Ø3.175"), "and the body it cuts: {banner}");
    assert!(!banner.contains("flutes"), "one `fl` is enough: {banner}");
}

/// Every `M6 T<n>` a posted program carries is announced by a `( tool change -> T<n> … )` comment
/// that names the rack's own cutter, and no comment anywhere names a cutter by a diameter and a
/// shape word alone (`3.175 mm flat`) — the wording that let one program call an O-flute a flat
/// bit. The resume banners, which an operator `goto`s to restart mid-cut, must still quote it.
fn the_program_names_one_cutter(text: &str, rack: &str) {
    assert!(text.contains("M6 T"), "the program changes no tool:\n{text}");
    let lines: Vec<&str> = text.lines().collect();
    for line in lines.iter().filter(|l| l.trim_start().starts_with('(')) {
        for shape in ["flat", "ball", "bull", "drill"] {
            assert!(!line.contains(&format!(" mm {shape}")), "a comment still names the cutter by diameter and shape alone: {line}");
        }
    }
    let mut changes = 0;
    for (i, m6) in lines.iter().enumerate().filter(|(_, l)| l.starts_with("M6 T")) {
        changes += 1;
        let slot = m6["M6 T".len()..].split_whitespace().next().unwrap_or_default();
        let announce = lines[..i]
            .iter()
            .rev()
            .find(|l| l.starts_with("( tool change ->"))
            .unwrap_or_else(|| panic!("no tool-change comment before `{m6}`:\n{text}"));
        assert!(announce.starts_with(&format!("( tool change -> T{slot} ")), "the comment announces a different slot than `{m6}`: {announce}");
        assert!(announce.contains(&format!("\"{rack}\"")), "the comment beside `{m6}` does not name the rack: {announce}");
        assert!(announce.contains("Ø3.175") && announce.contains("1 fl"), "and does not carry the body and flutes the rack does: {announce}");
    }
    assert!(changes > 0, "{text}");
    for line in lines.iter().filter(|l| l.trim_start().starts_with("( resume ")) {
        assert!(line.contains(&format!("\"{rack}\"")), "the resume banner does not name the rack: {line}");
    }
}

/// **One program, one name for the cutter.** The header card (`t_dd866b17`) taught the banner to
/// quote the rack; the line beside the `M6` kept naming the cutter by a diameter and a shape, so
/// the reported `r43a_blank_strip_12in.nc` said
/// `( contour-2 contour :: tool T1, "1/8 in spiral O-flute, 25 mm" · flat · Ø3.175 · 1 fl … )` a
/// few lines above `( tool change -> T1 3.175 mm flat )`. That second line is the one an operator
/// reads standing at the changer, and it is the one that cannot tell an O-flute from a two-flute
/// flat: both are Ø3.175 and both cut flat.
///
/// Re-posted here on the blank strip the report came from, with the report's own cutter. The
/// air-cut program — the file an operator restarts from — is held to the same rule, because it is
/// the same post writing the same `M6`.
#[test]
fn every_tool_change_in_the_posted_blank_strip_names_the_rack() {
    const RACK: &str = "1/8 in spiral O-flute, 25 mm";
    let mut s = blank_strip("o-flute-change");
    run(&mut s, "cam.tools.set", o_flute_rack(RACK));
    let path = exported(&mut s, "o-flute-change");
    let text = std::fs::read_to_string(&path).expect("a program was written");
    let change =
        text.lines().find(|l| l.starts_with("( tool change ->")).unwrap_or_else(|| panic!("the program has no tool-change comment:\n{text}"));
    eprintln!("TOOL CHANGE: {change}");
    assert_eq!(change, "( tool change -> T1 \"1/8 in spiral O-flute, 25 mm\" · Ø3.175 · 1 fl )");
    the_program_names_one_cutter(&text, RACK);

    // Every post runs its own round trip, and this one is green: the `M6 T1` in the text still
    // parses back to the slot the plan loaded, so a renamed comment changed no word of the program.
    let air = scratch("o-flute-air").join("air.nc");
    // The clearance plane this job parks at is 25 mm and its cutter hangs 25 mm out of the
    // collet, so the lift has to put the deepest word (Z−10.025) above the flute: 36 mm does.
    let reply = run(&mut s, "cam.gcode.export", json!({"path": air.to_string_lossy(), "force": true, "air_cut_mm": 36.0}));
    assert_eq!(reply["readback"]["faults"].as_array().map(Vec::len), Some(0), "{reply}");
    let air_text = std::fs::read_to_string(&air).expect("the air-cut program");
    assert!(
        air_text.contains("( tool change -> T1 \"1/8 in spiral O-flute, 25 mm\" · Ø3.175 · 1 fl )"),
        "the restart program does not quote the rack:\n{air_text}"
    );
    the_program_names_one_cutter(&air_text, RACK);
}

/// **A name is not a cutting number.** Renaming the cutter re-posts the same program: every line
/// that moves the machine is byte-identical, and the banner is the only line that moved. That is
/// what makes the name safe to carry into the program at all — and what the report asked to see
/// proven by diffing two posts of one blank job.
#[test]
fn renaming_a_cutter_changes_the_banner_and_no_move() {
    let mut s = blank_strip("rename-banner");
    run(&mut s, "cam.tools.set", o_flute_rack("1/8 in spiral O-flute, 25 mm"));
    let before = std::fs::read_to_string(exported(&mut s, "rename-before")).expect("the first program");
    // The same cutter under a name a person would type: the numbers the planner cuts with, and the
    // plan it makes from them, do not change.
    run(&mut s, "cam.tools.set", o_flute_rack("O-flute for the red oak jig"));
    let after = std::fs::read_to_string(exported(&mut s, "rename-after")).expect("the second program");
    // Every line that is not a `( … )` comment is a move. Renaming must not touch one of them.
    let moves = |text: &str| -> Vec<String> { text.lines().filter(|l| !l.trim_start().starts_with('(')).map(str::to_string).collect() };
    assert_eq!(moves(&before), moves(&after), "a rename changed the moves:\n{before}\n---\n{after}");
    assert_ne!(before, after, "the rename never reached the program:\n{after}");
    let banner = |text: &str| text.lines().find(|l| l.contains(":: tool T1,")).unwrap_or_else(|| panic!("no tool banner:\n{text}")).to_string();
    assert!(banner(&before).contains("\"1/8 in spiral O-flute, 25 mm\""), "{}", banner(&before));
    assert!(banner(&after).contains("\"O-flute for the red oak jig\""), "{}", banner(&after));
}

#[test]
fn the_check_measures_the_rack_s_flute_and_overall_lengths_instead_of_giving_up() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.tools.set", reported_rack());
    run(&mut s, "cam.job.create", json!({"material": "plastic"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "contour", "side": "outside", "depth": 9.5, "tool": 1}));
    let v = run(&mut s, "cam.verify", json!({}));
    let line = v["clearance"][0].as_str().unwrap_or_else(|| panic!("no clearance line: {v}"));
    eprintln!("CLEARANCE: {line}");
    assert!(!line.contains("was not measured"), "every part of the stack was measured: {line}");
    // The numbers are the rack's own: 17 mm of flute and 38 mm overall, cut 9.50 mm deep below the
    // blank's top, so the shank keeps 7.50 mm and the holder's first body — the Ø16.6 mm collar,
    // which begins at the tool's end — 28.50 mm. The cartridge boss behind it stands its own
    // 22.64 mm higher, so it clears by 51.14 mm.
    assert!(line.contains("the shank above its flutes clears by 7.50 mm"), "{line}");
    assert!(line.contains("the Ø16.6 mm collet collar clears by 28.50 mm"), "{line}");
    assert!(line.contains("the 41.6 × 41.8 mm cartridge boss clears by 51.14 mm"), "{line}");
}

#[test]
fn a_named_material_decides_the_numbers_and_is_read_back_on_the_job() {
    let mut pvc = boxed();
    let pvc_job = run(&mut pvc, "cam.job.create", json!({"material": "pvc"}))["job"].clone();
    let mut alu = boxed();
    let alu_job = run(&mut alu, "cam.job.create", json!({"material": "aluminum_6061"}))["job"].clone();

    // The material is the job's own, not a word the post adds on its way out.
    assert_eq!(pvc_job["material"], "pvc", "{pvc_job}");
    assert_eq!(pvc_job["stock"]["material"], "pvc");
    assert_eq!(alu_job["material"], "aluminum_6061");

    // PVC cuts at the library's own PVC numbers for the nearest Ø3.175 flat — 1520 mm/min at
    // 15 000 rpm — and aluminium at the build's, which is what every program cut it at before a
    // material could name a preset: 800 mm/min at 12 000 rpm.
    let pvc_tool = &pvc_job["tool"];
    let alu_tool = &alu_job["tool"];
    eprintln!("PVC TOOL: {pvc_tool}\nALUMINIUM TOOL: {alu_tool}");
    assert!(near(pvc_tool["feed"].as_f64().unwrap(), 1520.0, 1e-6), "pvc feed: {pvc_tool}");
    assert!(near(pvc_tool["rpm"].as_f64().unwrap(), 15000.0, 1e-6), "pvc speed: {pvc_tool}");
    assert!(near(pvc_tool["plunge"].as_f64().unwrap(), 300.0, 1e-6), "pvc plunge: {pvc_tool}");
    assert!(near(alu_tool["feed"].as_f64().unwrap(), 800.0, 1e-9), "aluminium feed: {alu_tool}");
    assert!(near(alu_tool["rpm"].as_f64().unwrap(), 12000.0, 1e-3), "aluminium speed: {alu_tool}");
    assert_ne!(pvc_tool["feed"], alu_tool["feed"], "the material moved the feed: {pvc_tool} {alu_tool}");
    assert_ne!(pvc_tool["rpm"], alu_tool["rpm"], "and the speed");

    // `cam.job` — the command an operator reads the setup with — answers the blank's material too,
    // not `None`. The card's repro was a job that printed `plastic` in the header and answered
    // `material: None` when asked, which is how a word reached the program without reaching the
    // job it came from.
    let read_back = run(&mut pvc, "cam.job", json!({}))["job"].clone();
    assert_eq!(read_back["material"], "pvc", "cam.job reads the blank back: {read_back}");
    assert_eq!(read_back["stock"]["material"], "pvc", "{read_back}");

    // And the program under that header cuts at the same material's numbers, so the word and the
    // feed under it are one decision: the header saying `pvc` over aluminium's `F800` is the state
    // the card called worse than no header at all.
    for (s, name, material, feed) in [(&mut pvc, "material-pvc", "pvc", "F1520"), (&mut alu, "material-alu", "aluminum_6061", "F800")] {
        run(s, "cam.toolpath.add", json!({ "op": "face" }));
        let text = std::fs::read_to_string(exported(s, name)).expect("a program was written");
        // Found by its word, not by its line number: the identity block above it is six lines and
        // may grow; the stock line is the one that names the blank.
        let header = text.lines().find(|l| l.starts_with("( stock ")).unwrap_or_default();
        assert!(header.ends_with(&format!(", {material} )")), "the header names the blank: {header}");
        assert!(text.contains(feed), "the cut under it is {material}'s own ({feed}): {}", text.lines().take(8).collect::<Vec<_>>().join(" | "));
    }
}

#[test]
fn one_cutter_on_two_materials_cuts_at_each_material_s_own_feed() {
    // The same rack entry, the same geometry, the same cutter: aluminium first, then the blank
    // becomes PVC. The numbers a row runs at are the material's, so the row follows the blank —
    // a `pvc` header over aluminium feeds is worse than no header at all.
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(&mut s, "cam.tools.set", reported_rack());
    let alu = run(&mut s, "cam.job.create", json!({"material": "aluminum_6061"}))["job"].clone();
    let pvc = run(&mut s, "cam.job.create", json!({"material": "pvc"}))["job"].clone();
    assert_eq!(pvc["tools"][0]["flutes"], 2, "the cutter is still the two-flute one: {pvc}");
    assert!(near(alu["tool"]["feed"].as_f64().unwrap(), 800.0, 1e-9), "{alu}");
    // PVC's own row is 1 520 mm/min at 15 000 rpm; this rack entry runs at 12 000, and the row is
    // read at the speed the job spins so the chip the tooth takes is the one the library published
    // — 1 216 mm/min holds the same 0.051 mm a tooth on two flutes at the lower spindle.
    assert!(near(pvc["tool"]["feed"].as_f64().unwrap(), 1216.0, 1e-6), "PVC's own feed: {pvc}");
    assert_eq!(pvc["material"], "pvc", "and the job says which blank it is: {pvc}");
}

/// **Two posts of an unchanged job differ in one line: when it was exported.**
///
/// The banner carries the clock, and nothing else in it may drift: the version, the build, the
/// job's id and revision, the design's saved time and the file's role are facts about the job, and
/// a program whose header changed between two presses would be a file the operator cannot compare
/// with the one beside it. The test posts the same job twice, a second apart, and holds every line
/// but `exported` to the byte.
#[test]
fn two_posts_of_an_unchanged_job_differ_only_in_the_export_time() {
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
    let path = scratch("post-twice").join("twice.nc");
    let first = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    let one = std::fs::read_to_string(&path).expect("the first program");
    std::thread::sleep(std::time::Duration::from_millis(1100));
    let second = run(&mut s, "cam.gcode.export", json!({"path": path.to_string_lossy(), "force": true}));
    let two = std::fs::read_to_string(&path).expect("the second program");
    assert_eq!(first["lines"], second["lines"], "the same program, line for line");
    let a: Vec<&str> = one.lines().collect();
    let b: Vec<&str> = two.lines().collect();
    assert_eq!(a.len(), b.len(), "same line count");
    let differing: Vec<(&&str, &&str)> = a.iter().zip(&b).filter(|(x, y)| x != y).collect();
    assert_eq!(differing.len(), 1, "only the export time may differ:\n{differing:#?}");
    let (before, after) = differing[0];
    assert!(before.starts_with("( exported ") && after.starts_with("( exported "), "the one difference is the stamp: {before} / {after}");
    assert_ne!(before, after, "and it is a different moment");
    assert!(one.contains("( file role cut )"), "both are the cutting file:\n{one}");
}

// ---- EXPLORATORY: rough + finish on the same contour with tabs (t_3fc0d876) ----

/// **The reported part, opened by the test rather than by a workspace path.**
///
/// The five shapes below are a rough pass and its finish over the same outside contour, and what
/// this pins is that each one still *plans* — `cam.verify` answers, the post answers yes or no by
/// name — on the operator's own file rather than on a box built to resemble it. The document is the
/// one behind the report `r43a_blank_strip_12in.nc` (`crates/engine/tests/cam/r43a-blank-strip-12in.solidcraft`,
/// the same bytes as the UI fixture of that name): this used to `doc.open` a copy in
/// `/home/austin/.hermes/kanban/workspaces/t_3fc0d876/`, a kanban scratch workspace that was
/// cleaned up, so the test died in `doc.open` before a line of CAM ran and read as a CAM
/// regression rather than as a lost fixture.
#[test]
fn explore_rough_finish_live_doc() {
    let dir = scratch("explore-tabs");
    let design = dir.join("r43a-blank-strip-12in.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/r43a-blank-strip-12in.solidcraft")).expect("the fixture writes");
    for (label, rough, stepdown) in [
        ("same-twice-sd3", 0.0_f64, 3.0_f64),
        ("same-twice-sd1.5", 0.0, 1.5),
        ("pair-0.3-0-sd3", 0.3, 3.0),
        ("pair-0.554-0-sd3", 0.555, 3.0),
        ("pair-0.983-0-sd3", 0.981, 3.0),
    ] {
        let mut s = Session::default();
        run(&mut s, "doc.open", json!({ "path": design }));
        run(&mut s, "cam.job", json!({}));
        run(&mut s, "cam.toolpath.remove", json!({"index": 0}));
        for leave in [rough, 0.0] {
            run(&mut s, "cam.toolpath.add", json!({
                "op": "contour", "side": "outside", "depth": 10.025, "stepdown": stepdown,
                "stock_to_leave": leave,
                "tabs": {"count": 4, "width": 5.0, "height": 1.25}
            }));
        }
        let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.225}));
        let findings: Vec<String> = check["findings"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|f| format!("{}: {}", f["kind"], f["why"]))
            .collect();
        println!("== {label} sd={stepdown} verdict {} findings {}", check["verdict"], findings.len());
        for f in &findings {
            println!("   {f}");
        }
        let out = scratch("explore-tabs").join(format!("{label}-{stepdown}.nc"));
        match s.execute("cam.gcode.export", &json!({"path": out})) {
            Ok(_) => println!("   POST ok"),
            Err(e) => println!("   POST refused: {e}"),
        }
        let path = run(&mut s, "cam.path", json!({"chord": 0.2}));
        let mut per_op: std::collections::BTreeMap<String, std::collections::BTreeSet<i64>> = std::collections::BTreeMap::new();
        for m in path["moves"].as_array().into_iter().flatten() {
            if m["kind"] != "feed" {
                continue;
            }
            let Some(z) = m["end"][2].as_f64() else { continue };
            let op = m["op"].as_str().unwrap_or("?").to_string();
            per_op.entry(op).or_default().insert((z * 1e4).round() as i64);
        }
        for (op, zs) in per_op {
            let high: Vec<f64> = zs.iter().rev().take(3).map(|z| *z as f64 / 1e4).collect();
            println!("   {op}: highest feed Z {high:?}");
        }
    }
}

fn rough_finish_session(stepdown: f64, leave: f64, depth: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 42.651, "width": 20.499, "height": 9.525, "body_name": "Blank"}));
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
                "flute_length": 25.0, "overall_length": 38.0, "rpm": 12000.0,
                "plunge": 200.0, "feed": 1000.0, "stepdown": 3.0
            }]
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "side": "outside", "depth": depth, "stepdown": stepdown,
            "stock_to_leave": leave,
            "tabs": {"count": 4, "width": 5.0, "height": 1.25}
        }),
    );
    s
}

/// **The parting cut is last, whatever one block per cutter would say** (t_6e6d86b6).
///
/// The cap job this test stands in for was hand-edited: `cam.plan`/`cam.order` grouped the rows by
/// cutter, and the outline — planned on T1 with the pockets and the wall pass — came out ahead of
/// the T5 lettering. The part was severed before the lettering ran; only a slice-and-resplice (and
/// then a pinned hand order) put the release back at the end.
///
/// Here the job is built in that same shape: T1 pocket, T1 outside contour with holding tabs that
/// goes through the 10 mm blank, then a T5 trace. One block per cutter would run both T1 rows
/// before the trace; the sequencer must instead put the parting cut after it, cost one tool change
/// more, and say so. And the posted program must agree: the outline's banner is the last one.
#[test]
fn the_parting_cut_runs_last_even_when_one_block_per_cutter_would_hoist_it() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {"number": 1, "diameter": 3.175, "shank": 3.175, "kind": "flat", "rpm": 12000},
            {"number": 5, "diameter": 1.0, "shank": 3.175, "kind": "flat", "rpm": 12000}
        ]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "socket"}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "side": "outside", "depth": 10.0, "id": "outline",
            "tabs": {"count": 4, "width": 6.0, "height": 1.5}
        }),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 4.0, "id": "letters", "tool": 5, "entry": "plunge",
            "path": [{"kind": "line", "from": [-20.0, 0.0], "to": [20.0, 0.0]}]
        }),
    );
    assert_eq!(ids(&job(&mut s)), ["socket", "outline", "letters"], "the order the rows were built in");

    // The reading first: grouping by cutter would hoist the parting cut ahead of the lettering.
    let read = run(&mut s, "cam.order", json!({}));
    assert_eq!(read["order"]["moved"], true, "{read}");
    assert_eq!(
        read["order"]["after"].as_array().map(|a| a.iter().map(|v| v.as_str().unwrap_or("")).collect::<Vec<_>>()),
        Some(vec!["socket", "letters", "outline"]),
        "the sequencer's own proposal keeps the parting cut last: {read}"
    );
    assert_eq!(read["order"]["changes_before"], 1, "{read}");
    assert_eq!(read["order"]["changes_after"], 2, "the release costs one change back: {read}");
    assert_eq!(ids(&job(&mut s)), ["socket", "outline", "letters"], "a reading moves nothing");

    // Taken, the job and the program both run it last.
    let applied = run(&mut s, "cam.order", json!({"apply": true}));
    assert!(applied["order"]["words"].as_str().is_some_and(|w| w.contains("applied")), "the reply says it took the order: {applied}");
    assert_eq!(ids(&job(&mut s)), ["socket", "letters", "outline"], "{applied}");

    let dir = scratch("release-last");
    let out = dir.join("release-last.nc");
    run(&mut s, "cam.gcode.export", json!({"path": out.to_string_lossy(), "force": true}));
    let text = std::fs::read_to_string(&out).expect("the program was written");
    let ops: Vec<&str> = text
        .lines()
        .filter_map(|l| l.strip_prefix("( resume "))
        .filter_map(|l| l.split(' ').next())
        .collect();
    assert_eq!(ops.first(), Some(&"socket"), "the program starts at the first row: {ops:?}");
    assert_eq!(ops.last(), Some(&"outline"), "and parts the part last: {ops:?}");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn explore_rough_finish_pair() {
    for stepdown in [1.0_f64, 1.227, 1.5, 2.414, 2.922, 3.172] {
        let mut s = rough_finish_session(stepdown, 0.3, 10.025);
        run(
            &mut s,
            "cam.toolpath.add",
            json!({
                "op": "contour", "side": "outside", "depth": 10.025, "stepdown": stepdown,
                "stock_to_leave": 0.0,
                "tabs": {"count": 4, "width": 5.0, "height": 1.25}
            }),
        );
        let check = run(&mut s, "cam.verify", json!({}));
        println!("== stepdown {stepdown}: verdict {} failures {}", check["verdict"], check["failures"]);
        for f in check["findings"].as_array().into_iter().flatten() {
            if f["kind"] == "collision" {
                println!("  [{}] {}", f["kind"], f["why"]);
            }
        }
        let out = scratch("explore-tabs").join(format!("pair-{stepdown}.nc"));
        match s.execute("cam.gcode.export", &json!({"path": out})) {
            Ok(_) => println!("  POST ok"),
            Err(e) => println!("  POST refused: {e}"),
        }
    }
}

// ------------------------------------------- the `cut` object a job reports, handed back to a plan

/// **An operation's `cut`, read out of the job and handed back unchanged, adds that operation.**
///
/// The card: `cam.toolpath.add` refused a saved operation's own `cut` object, so editing an
/// operation the job already held — a depth, or a copy of its numbers onto a second pass — meant
/// retyping six numbers read off the job's view. That is exactly how a copy ends up a subtly
/// different cut that is still called the same operation.
///
/// A job reports an operation's `cut` as `{feed, plunge, rpm, stepdown, stepover,
/// stock_to_leave}`, resolved from the operation's own numbers, the job's and the cutter's;
/// `cam.toolpath.add` reads the same six back. The claims are held on the **program**, not on the
/// JSON:
///
/// 1. an operation added from its own `cut` posts the byte-identical program of the same
///    operation added from the same numbers spelled beside `op`,
/// 2. after the round trip the job reports the same six numbers back, and
/// 3. a copy added beside the original — same geometry, the cut handed over as it was read — runs
///    the same posted moves, operation for operation.
#[test]
fn an_operations_own_cut_object_adds_the_operation_it_describes() {
    let mut s = boxed();
    // Job numbers no operation below uses, so all six numbers travelling through `cut` are
    // visibly the operation's own rather than numbers a view defaulted to.
    run(
        &mut s,
        "cam.job.create",
        json!({ "feed": 943.0, "plunge": 284.0, "stepdown": 1.6897 }),
    );
    let post = |s: &mut Session, name: &str| -> Vec<String> {
        let dir = scratch(name);
        let path = dir.join(format!("{name}.nc"));
        let path = path.to_string_lossy().to_string();
        // Forced: this job never faces the blank's skin, and the test is about the operation's
        // numbers, not about the check. The override header is the same in every post here.
        run(s, "cam.post", json!({ "path": path, "force": true }));
        program_body(&std::fs::read_to_string(&path).expect("the program was written"))
    };

    // The first operation is described the way a copy of an earlier job's view would describe it:
    // the six numbers as the one object the job reports, and the geometry beside it.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "id": "relief", "depth": 6.2371, "side": "outside",
            "tabs": { "count": 4, "width": 5.1329, "height": 1.2187 },
            "cut": {
                "feed": 736.0, "plunge": 193.0, "rpm": 9935.0,
                "stepdown": 2.3183, "stepover": 0.9071, "stock_to_leave": 0.2927
            }
        }),
    );
    let as_stated = post(&mut s, "cut-as-stated");

    // What the job shows the operator, read as is.
    let view = run(&mut s, "cam.job", json!({}));
    let relief = view["job"]["operations"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"] == "relief")
        .cloned()
        .expect("the job holds `relief`");
    let read = relief["cut"].clone();
    for (word, number) in [
        ("feed", 736.0),
        ("plunge", 193.0),
        ("rpm", 9935.0),
        ("stepdown", 2.3183),
        ("stepover", 0.9071),
        ("stock_to_leave", 0.2927),
    ] {
        assert!(
            near(read[word].as_f64().expect(word), number, 1e-9),
            "the view reports `cut.{word}` as {:?}, not the operation's own {number}: {read}",
            read[word]
        );
    }

    // Hand the object back exactly as it came out, on the same operation, and the program is the
    // one the numbers posted — the whole body, the operation's own banner line included.
    run(&mut s, "cam.toolpath.remove", json!({ "id": "relief" }));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "id": "relief", "depth": 6.2371, "side": "outside",
            "tabs": { "count": 4, "width": 5.1329, "height": 1.2187 },
            "cut": read.clone()
        }),
    );
    let handed_back = post(&mut s, "cut-handed-back");
    assert_eq!(
        handed_back, as_stated,
        "an operation read out of the job and added back from its own `cut` is not the same program"
    );

    // A second pass described from the same object — the copy the card was filed about — runs the
    // same moves, with its own id and nothing else changed.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "id": "relief-copy", "depth": 6.2371, "side": "outside",
            "tabs": { "count": 4, "width": 5.1329, "height": 1.2187 },
            "cut": read
        }),
    );
    let after = run(&mut s, "cam.job", json!({}));
    assert_eq!(
        after["job"]["operations"].as_array().expect("ops").len(),
        2,
        "both passes are in the job: {after}"
    );
    let path = run(&mut s, "cam.path", json!({ "chord": 0.05 }));
    // The catalogue's own model of a move is a start, an end, a rate and a duration; the second
    // pass is entered from wherever the first finished, so only its first move's `start` — the
    // machine's position, not the operation's geometry — and the duration that follows from it
    // are the program's business rather than the operation's. Everything else is what this test
    // holds to be identical.
    fn operation_moves(path: &Value, op: &str) -> Vec<Value> {
        let mut moves: Vec<Value> = path["moves"]
            .as_array()
            .expect("moves")
            .iter()
            .filter(|m| m["op"] == op)
            .map(|m| {
                let mut move_only = m.clone();
                move_only["op"] = Value::Null;
                move_only.as_object_mut().expect("a move").remove("seconds");
                move_only
            })
            .collect();
        if let Some(first) = moves.first_mut() {
            first["start"] = Value::Null;
        }
        moves
    }
    let (original, copy) = (operation_moves(&path, "relief"), operation_moves(&path, "relief-copy"));
    assert!(!original.is_empty(), "`relief` posted no moves to compare");
    assert_eq!(
        original.len(),
        copy.len(),
        "the copy described from `relief`'s own `cut` runs {} moves, not {}",
        copy.len(),
        original.len()
    );
    for (i, (one, twin)) in original.iter().zip(&copy).enumerate() {
        assert_eq!(
            one, twin,
            "move {i} of the copy described from `relief`'s own `cut` is not `relief`'s own move"
        );
    }
}

/// **A `cut` object that cannot be used says what is wrong with it.**
///
/// The card's second half: an object the build genuinely cannot read — a word it does not know, a
/// string where a number belongs, one number given twice and disagreed about — is refused by the
/// thing that is wrong with it, named and with the words this build does read, rather than with a
/// generic "invalid parameters".
#[test]
fn a_cut_object_that_cannot_be_used_says_what_is_wrong_with_it() {
    // The object is read before there is a job to plan into, so an unreadable one is refused on an
    // empty session: nothing else about the request can be what the message is about.
    let mut dry = Session::default();

    let said = error(
        &mut dry,
        "cam.toolpath.add",
        json!({ "op": "contour", "depth": 3.0, "cut": { "feed": 620.0, "in_feed": 480.0 } }),
    );
    assert!(
        said.contains("`cut.in_feed`") && said.contains("does not know") && said.contains("`stock_to_leave`"),
        "an unknown word is named, with the six this build reads: {said}"
    );

    let said = error(
        &mut dry,
        "cam.toolpath.add",
        json!({ "op": "contour", "depth": 3.0, "cut": { "plunge": "slow" } }),
    );
    assert!(
        said.contains("`cut.plunge`") && said.contains("slow") && said.contains("mm/min"),
        "a value that is not a number says which number it should have been: {said}"
    );

    // Two spellings of one number that disagree: no answer to which the operation runs at.
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));
    let said = error(
        &mut s,
        "cam.toolpath.add",
        json!({ "op": "contour", "depth": 3.0, "feed": 621.0, "cut": { "feed": 487.0 } }),
    );
    assert!(
        said.contains("`feed` is 621") && said.contains("`cut.feed` is 487"),
        "one number with two spellings is refused by both its values: {said}"
    );

    // The same number in both places is one number, and an unset one in the object is the job's:
    // neither is a request to refuse.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "id": "agreed", "depth": 3.0791, "side": "outside",
            "feed": 638.4821, "cut": { "feed": 638.4821, "plunge": null, "stepover": 0.8842 }
        }),
    );
    let job = run(&mut s, "cam.job", json!({}));
    let agreed = job["job"]["operations"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"] == "agreed")
        .cloned()
        .expect("the agreeing request was added");
    assert!(
        near(agreed["cut"]["feed"].as_f64().expect("feed"), 638.4821, 1e-9)
            && near(agreed["cut"]["stepover"].as_f64().expect("stepover"), 0.8842, 1e-9),
        "one number spelled twice, and one left at the job's, is the operation the caller described: {agreed}"
    );
}

// ------------------------------- the view's own spellings, handed straight back to `add`

/// **An operation's own view spells the request that made it, so the request can be read back and
/// handed over unchanged.**
///
/// The card: the `cut` half round-tripped (`an_operations_own_cut_object_adds_the_operation_it_
/// describes`), but the rest of a saved operation spoke a different spelling from the add
/// parameters — `setup: "b"` where `add` wanted an index, `tool: "T1"` where it wanted a slot,
/// `min_z` where it wanted a positive `depth`, a resolved region where it wanted the defining one,
/// and a `side` that was nowhere at all. Copying an operation therefore still needed four
/// translations, each one a place the copy could come out subtly different and be called the same
/// operation.
///
/// The claims, held on the posted program:
///
/// 1. the two words the view prints (`b`, `T1`) are what `cam.toolpath.add` takes,
/// 2. the view states the floor it was **added** to cut to (`depth`, positive) beside `min_z`,
///    and the boundary side it was added with (`side`),
/// 3. a region defined by loops is handed back as the loops the view lists,
/// 4. an operation read out of the job and added back from its own view — every key as printed —
///    posts the byte-identical program, and a copy beside the original runs the same moves.
#[test]
fn an_operations_view_spells_the_parameters_that_add_it_again() {
    let mut s = boxed();
    // Two setups, because the setup is one of the spellings: a side-B operation is the case where
    // the view says `b` and the request has to make sense of a letter.
    run(&mut s, "cam.job.create", json!({
        "feed": 961.0821, "plunge": 212.9753, "stepdown": 1.8921,
        "placements": [{}, {"flip": true}]
    }));
    mount_default_cutter(&mut s);
    let post_b = |s: &mut Session, name: &str| -> Vec<String> {
        let dir = scratch(name);
        let path = dir.join(format!("{name}.nc"));
        let path = path.to_string_lossy().to_string();
        // Forced: this job never faces the blank's skin, and the subject is the operation's own
        // parameters, not the check. The override header is the same in every post here.
        run(s, "cam.post", json!({ "path": path, "setup": "b", "force": true }));
        program_body(&std::fs::read_to_string(&path).expect("the program was written"))
    };

    // The operation described in the view's words: the setup as `b`, the tool as `T1`.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "contour", "id": "relief", "setup": "b", "tool": "T1",
            "depth": 3.6713, "side": "outside", "region": { "loops": [1] },
            "tabs": { "count": 4, "width": 5.1381, "height": 1.0921 },
            "cut": { "feed": 614.0891, "plunge": 224.0611, "stepdown": 1.0687, "stepover": 0.5197, "stock_to_leave": 0.2237 }
        }),
    );
    let as_stated = post_b(&mut s, "params-as-stated");

    let view = job(&mut s);
    let relief = view["job"]["operations"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"] == "relief")
        .cloned()
        .expect("the job holds `relief`");
    assert_eq!(relief["setup"], "b", "the letter spelling was not the side it names: {relief}");
    assert_eq!(relief["slot"].as_i64(), Some(1), "the slot the `T1` named: {relief}");
    assert_eq!(relief["tool"], "T1", "and the word the view reports for it: {relief}");
    assert!(
        near(relief["depth"].as_f64().expect("the view reports `depth`"), 3.6713, 1e-9),
        "the view reports no `depth`, or not the floor the operation was added to cut: {relief}"
    );
    assert_eq!(relief["side"], "outside", "the view does not say which side of the boundary the cut is on: {relief}");
    assert_eq!(relief["region"]["kind"], "loops", "{relief}");
    assert_eq!(relief["region"]["loops"], json!([1]), "the region it was defined by: {relief}");
    // The face is the body's own index — the fourth spelling that used to need translating back
    // into `{body, index}`. The view prints the number, and the number is what `add` now reads.
    assert!(relief["face"].as_u64().is_some(), "the view does not say which face the operation is on: {relief}");
    // And the twin reading is still there, for the reader that wants where the motion goes.
    assert!(relief["min_z"].as_f64().is_some_and(|z| z < 0.0), "`min_z` is still the motion's own floor: {relief}");

    // **The round trip.** Every key is taken from the view as it was printed — including the nulls,
    // which are how the view says "no number of the operation's own here", and `region` **whole**,
    // echoes and all: the area and bounds the view measured are accepted and measured again, so no
    // key of the operation has to be retyped at all.
    let handed_back = json!({
        "op": relief["op"].clone(),
        "id": "relief",
        "setup": relief["setup"].clone(),
        "tool": relief["tool"].clone(),
        // Both spellings the view prints, `T1` and `1`: one slot, given twice.
        "slot": relief["slot"].clone(),
        "depth": relief["depth"].clone(),
        "side": relief["side"].clone(),
        // The face as the view prints it — the bare index, not `{body, index}` — and the region
        // whole, echoes and all.
        "face": relief["face"].clone(),
        "region": relief["region"].clone(),
        // The tabs as the view printed them, `top_z` included: that number is the plan's report of
        // where the tabs stand, and handing it back is not an error.
        "tabs": relief["tabs"].clone(),
        "cut": relief["cut"].clone(),
    });
    run(&mut s, "cam.toolpath.remove", json!({ "id": "relief" }));
    run(&mut s, "cam.toolpath.add", handed_back.clone());
    let back = post_b(&mut s, "params-handed-back");
    assert_eq!(
        back, as_stated,
        "an operation read out of the job and added back from its own view is not the same program"
    );

    // The copy the card was filed about — the same operation, its own id and nothing else changed:
    // the same moves, operation for operation, from the same view object.
    let mut copy = handed_back;
    copy["id"] = json!("relief-copy");
    run(&mut s, "cam.toolpath.add", copy);
    let path = run(&mut s, "cam.path", json!({ "chord": 0.05 }));
    let moves_of = |op: &str| -> Vec<Value> {
        let mut moves: Vec<Value> = path["moves"]
            .as_array()
            .expect("moves")
            .iter()
            .filter(|m| m["op"] == op)
            .map(|m| {
                let mut move_only = m.clone();
                move_only["op"] = Value::Null;
                move_only.as_object_mut().expect("a move").remove("seconds");
                move_only
            })
            .collect();
        // Entered from wherever the previous operation finished: that start is the machine's
        // position, not this operation's geometry.
        if let Some(first) = moves.first_mut() {
            first["start"] = Value::Null;
        }
        moves
    };
    let (original, twin) = (moves_of("relief"), moves_of("relief-copy"));
    assert!(!original.is_empty(), "`relief` posted no moves to compare");
    assert_eq!(twin.len(), original.len(), "the copy from `relief`'s own view runs {} moves, not {}", twin.len(), original.len());
    for (i, (one, other)) in original.iter().zip(&twin).enumerate() {
        assert_eq!(one, other, "move {i} of the copy made from `relief`'s own view is not `relief`'s own move");
    }
}

/// One operation of a `cam.job` reply, by id.
fn op_view(view: &Value, id: &str) -> Value {
    view["job"]["operations"]
        .as_array()
        .expect("the job reports its operations")
        .iter()
        .find(|o| o["id"] == id)
        .cloned()
        .unwrap_or_else(|| panic!("no operation `{id}` in {view}"))
}

/// One operation's view, turned back into the request that adds it: every key the view prints that
/// `cam.toolpath.add` reads, copied exactly as printed — no translation between the two.
fn add_request(source: &Value, id: &str) -> Value {
    let mut request = json!({ "id": id });
    for key in ["op", "setup", "tool", "slot", "face", "depth", "side", "region", "tabs", "cut", "direction", "entry", "coolant"] {
        let v = source[key].clone();
        if !v.is_null() {
            request[key] = v;
        }
    }
    request
}

/// **A whole-face operation is added back from its own view**, which is most of a real job.
///
/// `cam.job` spells "the whole face" as `{"kind": "face", "loops": []}` — there are no loops to
/// list, so the word is the whole of what the view says. That spelling was the one region
/// `cam.toolpath.add` refused ("`region` names nothing"), so a pocket that cut its whole face could
/// not be copied out of its own view while a pocket narrowed to a loop could: the translation the
/// view's echoed keys were supposed to have removed was still there for the common case. Held on
/// the cap job this card was filed from (`socket-rough`, a whole-face pocket on face 2).
#[test]
fn a_pocket_on_the_whole_face_is_added_back_from_its_own_view() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "socket-rough", "depth": 3.5}));

    let view = job(&mut s);
    let source = op_view(&view, "socket-rough");
    // The view's own words for the whole face: the word, and no loops to list.
    assert_eq!(source["region"]["kind"], "face", "{source}");
    assert_eq!(source["region"]["loops"], json!([]), "a whole-face region lists no loops: {source}");

    // The region object, echoes and all, is the request's own `region` now.
    let added = run(&mut s, "cam.toolpath.add", add_request(&source, "socket-rough-copy"));
    let copy = op_view(&added, "socket-rough-copy");
    for key in ["region", "depth", "face", "side", "cut"] {
        assert_eq!(copy[key], source[key], "`{key}` of the copy added from `socket-rough`'s own view: {copy}");
    }
    // And the same plan, not only the same nouns: an operation that narrows nothing cuts on.
    let (some, copied) = (source["cut_mm"].as_f64().expect("cut_mm"), copy["cut_mm"].as_f64().expect("cut_mm"));
    assert!(near(some, copied, 1e-6), "the copy cuts {copied} mm where the original cut {some} mm: {copy}");
    assert_eq!(copy["min_z"], source["min_z"], "and reaches the same floor: {copy}");
}

/// **The face number the view prints is the job's own face, not a second reading of it.**
///
/// `cam.job` prints `face` on every operation, so an operation copied out of its view always names
/// the face it was planned on — and when that is the face the job was made on, the name used to
/// select the face's *own* boundary instead of the job's region. The two are the same surface cut
/// plan against different areas: the job's region drops the mouths of the levels already cut into
/// the face, the boundary stops at the outermost loops. A pocket therefore cut differently when its
/// copy named the number than the original that never said it, which is what made the first
/// round-trip in this file fail before the planner read the two spellings as one answer.
#[test]
fn naming_the_jobs_own_face_plans_the_program_leaving_it_out_plans() {
    let (mut s, top) = pocketed_plate();
    let bare = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "bare", "depth": 3.5}));
    let nameless = op_view(&bare, "bare");
    // The same operation again, on an empty job: removing the first keeps the second's stock the
    // blank's, so the two are planned against the same material and only the spelling differs.
    run(&mut s, "cam.toolpath.remove", json!({"id": "bare"}));
    let named = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "named", "depth": 3.5, "face": top}));
    let spoken = op_view(&named, "named");

    assert_eq!(spoken["face"], nameless["face"], "the number names the face the job was made on: {spoken}");
    for key in ["region", "depth", "face", "side", "cut", "cut_mm", "min_z", "segments"] {
        assert_eq!(spoken[key], nameless[key], "`{key}` of the operation that named the job's own face: {spoken}\n and of the one that left it out: {nameless}");
    }
}

/// **A region defined by a sketch says which sketch, and is added back by it.**
///
/// The last of the four translations: an engraving of lettering is a [`sketch`] region, and its
/// view reported the loops that sketch resolved to and nothing that named the sketch — so the copy
/// had to be retyped from the design, which is exactly how a copy drifts from the original. The
/// view now states the feature id the request named, and the loops are labelled for what they are:
/// the resolved loops, not face ordinals to hand back.
#[test]
fn a_sketch_region_reports_the_sketch_that_defines_it() {
    let mut s = boxed();
    // A text sketch on the plane of the plate's top face (z = 10), which is the face the job cuts.
    let sketch = run(&mut s, "sketch.create", json!({ "name": "Label", "plane": "XY", "offset": "10" }))["sketch"]
        .as_u64()
        .expect("a sketch id");
    run(&mut s, "sketch.text", json!({ "text": "HI", "at": [44.0, 27.0], "height": 6.0 }));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "cam.job.create", json!({ "face_allowance": 0.0, "material": "acrylic" }));
    run(
        &mut s,
        "cam.tools.set",
        json!({ "tools": [{
            "number": 1, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
            "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
            "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 5.0
        }]}),
    );
    let post = |s: &mut Session, name: &str| -> Vec<String> {
        let dir = scratch(name);
        let path = dir.join(format!("{name}.nc"));
        let path = path.to_string_lossy().to_string();
        run(s, "cam.post", json!({ "path": path, "force": true }));
        program_body(&std::fs::read_to_string(&path).expect("the program was written"))
    };
    run(
        &mut s,
        "cam.toolpath.add",
        json!({ "op": "engrave", "id": "letters", "width": 0.61, "entry": "plunge", "region": { "sketch": sketch } }),
    );
    let as_stated = post(&mut s, "sketch-as-stated");

    let view = job(&mut s);
    let letters = view["job"]["operations"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["id"] == "letters")
        .cloned()
        .expect("the job holds `letters`");
    assert_eq!(letters["region"]["kind"], "sketch", "{letters}");
    assert_eq!(
        letters["region"]["sketch"].as_u64(),
        Some(sketch),
        "the view of a sketch region does not name the sketch that defines it: {letters}"
    );
    // An engraving's floor comes from its width, so the request named no `depth`: the view says so
    // by leaving the key out, and the hand-back below passes the null through untouched.
    assert!(letters["depth"].is_null(), "an engraving names no `depth` of its own: {letters}");

    // Handed back from the view: the sketch is what the region is, not the loops it resolved to.
    let handed_back = json!({
        "op": letters["op"].clone(),
        "id": "letters",
        "setup": letters["setup"].clone(),
        "tool": letters["tool"].clone(),
        "depth": letters["depth"].clone(),
        "side": letters["side"].clone(),
        "face": letters["face"].clone(),
        "width": 0.61,
        "entry": letters["entry"].clone(),
        // The whole region as the view printed it: the sketch that defines it, and the loops that
        // sketch resolved to beside it. Those loops are the view's report, not a second selection.
        "region": letters["region"].clone(),
        "cut": letters["cut"].clone(),
    });
    run(&mut s, "cam.toolpath.remove", json!({ "id": "letters" }));
    run(&mut s, "cam.toolpath.add", handed_back);
    let back = post(&mut s, "sketch-handed-back");
    assert_eq!(back, as_stated, "the engraving added back from its own view is not the same program");
}

/// **A setup or a tool spelled in a way this build cannot read says which words it does read.**
///
/// The widening above is only worth having if the refusal is still the point: a letter is read as
/// the index it means (`z` is setup 25, which a two-setup job refuses by count), and anything that
/// is neither a letter nor an index is refused by name rather than guessed at.
#[test]
fn a_setup_or_tool_spelled_wrong_is_refused_by_name() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "placements": [{}, { "flip": true }] }));

    // `z` is the 26th setup, and the job has two: the letter reached the same check the index does.
    let said = error(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 3.0, "setup": "z" }));
    assert!(said.contains("setup Z (25)") && said.contains("2 setups"), "a letter is the index it names, and the refusal counts in indexes: {said}");

    let said = error(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 3.0, "setup": "zebra" }));
    assert!(said.contains("zebra") && said.contains("`a` or `b`") && said.contains("index"), "a setup that is no spelling is named, with the ones that are: {said}");

    let said = error(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 3.0, "tool": "tungsten" }));
    assert!(
        said.contains("tungsten") && said.contains("`T10`") && said.contains("slot number (`10`)"),
        "a tool that is no slot is named, with the two words that are: {said}"
    );

    // The view states one slot twice — `tool: "T1"` and `slot: 1` — and both are read. Two that
    // disagree are two answers to one question: refused by both values, never guessed between.
    let said = error(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 3.0, "tool": "T2", "slot": 1 }));
    assert!(
        said.contains("`tool` is the slot 2") && said.contains("`slot` is 1"),
        "one slot spelled twice and disagreed about is refused by both values: {said}"
    );
}

/// **A face is the bare index `cam.job` prints, or the pair it has always taken — nothing else.**
///
/// The widening is in the reading, so the two refusals it must keep are the ones that mattered
/// before: a word that names no face says what a face is, and a pair naming another body is still
/// refused by the body's name — a bare index, which carries no body, is asked about this job's own.
#[test]
fn a_face_spelled_wrong_is_refused_by_name() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({}));

    let said = error(&mut s, "cam.toolpath.add", json!({ "op": "contour", "depth": 3.0, "face": "top" }));
    assert!(
        said.contains("\"top\"") && said.contains("index") && said.contains("body"),
        "a face that is no index and no pair is named, with both words that are: {said}"
    );

    let said = error(
        &mut s,
        "cam.toolpath.add",
        json!({ "op": "contour", "depth": 3.0, "face": { "body": "NotThePart", "index": 0 } }),
    );
    assert!(
        said.contains("NotThePart"),
        "a pair naming a body the job does not machine is refused by that name: {said}"
    );
}


// ---------------------------------------------------------------- PVC: the chip a resin needs

/// A PVC plate with a job on it and **no cutting numbers stated**: one Ø3.175 mm cutter at
/// 12 000 rpm, the blank Austin's cap was cut from.
///
/// The job's own fallback is the engine's 800/200 — aluminium's numbers, and the ones every
/// program posted before a material could name a preset cut at. A PVC operation that states
/// nothing must not land there any more.
fn pvc_plate() -> (Session, u64) {
    let (mut s, top) = plate_with_pocket();
    // **The cap's own cutter**: the rack's 25 mm O-flute, one flute, named from the library so its
    // PVC row — 1 520 mm/min at 15 000 rpm, plunge 300 — is the preset every silent number is read
    // from. A job whose tool is only "a 3.175 mm cutter" is not the job that strung: the library
    // entry is what makes the flute count a stated fact (and so what makes `cam.verify` judge the
    // chip load at all), and it is the row the rack's own setup sheet prints.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "material": "PVC",
            "tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-25mm", "material": "PVC", "rpm": 12000}],
        }),
    );
    (s, top)
}

/// The finding `cam.verify` raised of this kind for this operation, if any.
fn finding_of(check: &Value, kind: &str, op: &str) -> Option<Value> {
    check["findings"]
        .as_array()?
        .iter()
        .find(|f| f["kind"] == kind && f["op"] == op)
        .cloned()
}

/// **A PVC operation with no numbers lands on the material's own preset, not on the job's
/// constant.** The numbers are asserted, not the absence of a default: 0.032 mm of chip per mm of
/// Ø3.175 at the 12 000 rpm the job runs is 1 218 mm/min, and a plunge is the preset's own 300.
#[test]
fn a_pvc_operation_with_no_numbers_lands_on_the_materials_preset() {
    let (mut s, _) = pvc_plate();
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let cut = op_view(&added, "pocket-1")["cut"].clone();
    let feed = cut["feed"].as_f64().expect("a feed");
    // The Ø3.175 O-flute's own PVC row is 1 520 mm/min at 15 000 rpm — read at the 12 000 rpm this
    // job runs, that holds the same 0.1013 mm of chip per tooth and is 1 216 mm/min.
    assert!((feed - 1216.0).abs() < 1.0, "the preset's rate at the job's rpm, not the job's 800: {cut}");
    assert!((feed / 12000.0 - 0.1013).abs() < 1e-3, "and it holds the material's own chip: {cut}");
    assert_eq!(cut["plunge"].as_f64(), Some(300.0), "the preset's plunge, not the job's 200: {cut}");
    assert_eq!(cut["rpm"].as_f64(), Some(12000.0), "{cut}");
    assert!((cut["stepdown"].as_f64().unwrap_or(0.0) - 1.0).abs() < 1e-9, "{cut}");
    assert!((cut["stepover"].as_f64().unwrap_or(0.0) - 0.4536).abs() < 1e-3, "{cut}");

    // A number the operator states still wins: only silence follows the preset.
    let stated = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "dialled", "depth": 3.5, "feed": 500.0, "plunge": 120.0}),
    );
    let cut = op_view(&stated, "dialled")["cut"].clone();
    assert_eq!((cut["feed"].as_f64(), cut["plunge"].as_f64()), (Some(500.0), Some(120.0)), "a typed number wins: {cut}");
}

/// **Aluminium is untouched by the thermoplastic seeding**: the same numbers in, the same numbers
/// out, and none of the low-side advice a resin gets.
#[test]
fn an_aluminium_job_keeps_the_numbers_it_always_had() {
    let (mut s, top) = plate_with_pocket();
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": top}, "tool_diameter": 3.175, "rpm": 12000, "material": "aluminum_6061"}));
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let cut = op_view(&added, "pocket-1")["cut"].clone();
    assert_eq!(cut["feed"].as_f64(), Some(800.0), "aluminium keeps the build's own 800: {cut}");
    assert_eq!(cut["plunge"].as_f64(), Some(200.0), "and its 200: {cut}");
    assert_eq!(cut["stepdown"].as_f64(), Some(1.0), "{cut}");
    assert_eq!(cut["stepover"].as_f64(), Some(2.0), "{cut}");

    // A light cut is not a resin's problem and is not reported as one: no low-side finding exists
    // for a metal, on the feed or on the plunge.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "light", "depth": 3.5, "feed": 80.0, "plunge": 20.0}));
    let check = run(&mut s, "cam.verify", json!({}));
    for kind in ["chipload_under", "plunge_under"] {
        assert!(finding_of(&check, kind, "light").is_none(), "aluminium is not judged on the low side: {check}");
        assert!(finding_of(&check, kind, "pocket-1").is_none(), "nor is its own preset's feed: {check}");
    }
    // And nothing about a light metal cut becomes advice in the operator's words: no row of the
    // report talks about rubbing, heating or a chip ratio, because a metal has none here.
    let words = check["findings"].as_array().map(|f| serde_json::to_string(f).unwrap_or_default()).unwrap_or_default();
    assert!(!words.contains("rubs"), "the thermoplastic narrative is not applied to aluminium: {check}");
}

/// **The cap's own numbers, unmodified, draw the findings the operator needed.** The socket pass
/// runs 800 mm/min at 12 000 rpm — 0.0667 mm per tooth where PVC's presets cut 0.1015 — and the
/// lettering ran 300 at 15 000, which is 0.020. Both are under a fifth to two thirds of what the
/// resin needs, and each is named with the arithmetic and the feed that fixes it. Warnings: the
/// program still posts.
#[test]
fn the_caps_pvc_numbers_are_reported_as_under_fed_with_their_arithmetic() {
    let (mut s, _) = pvc_plate();
    // The blank's own 0.5 mm face pass first: without it the pocket leaves the margin standing and
    // the check refuses the program for material it was never asked to take, which is a different
    // question from the one this test asks.
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    // The socket rough: Ø3.175 single flute, 12 000 rpm, F800, plunge 200.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "socket-rough", "depth": 3.5, "region": {"loops": [2]},
               "feed": 800.0, "plunge": 200.0, "rpm": 12000.0}),
    );
    // The lettering: 15 000 rpm, F300, plunge 100 — the pass that rubbed and strung.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "letters", "depth": 0.6, "side": "outside",
               "feed": 300.0, "plunge": 100.0, "rpm": 15000.0}),
    );
    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "OK", "a warning is not a refusal: {check}");

    let rough = finding_of(&check, "chipload_under", "socket-rough").unwrap_or_else(|| panic!("the socket pass is under-fed: {check}"));
    assert_eq!(rough["severity"], "warning", "{rough}");
    let why = rough["why"].as_str().expect("words");
    assert!(why.contains("0.0667"), "the chip it takes: {why}");
    assert!(why.contains("0.1015"), "the chip the material's own presets take: {why}");
    assert!(why.contains("0.0304") || why.contains("0.0305"), "the hazard point, named: {why}");
    assert!(why.contains("strings"), "and the consequence in the operator's own words: {why}");
    assert!(why.contains("F1"), "the feed that fixes it: {why}");

    let letters = finding_of(&check, "chipload_under", "letters").expect("the lettering is under-fed");
    let why = letters["why"].as_str().expect("words");
    assert!(why.contains("0.0200"), "0.020 mm per tooth at 15 000 rpm on one flute: {why}");
    assert!(why.contains("15000"), "with the speed it runs at: {why}");
    assert_eq!(letters["severity"], "warning", "{letters}");

    // **The plunge is its own number.** 200 mm/min at 12 000 rpm is 0.0167 mm per tooth straight
    // down, held to a third of what the material takes side-on — and the finding says whether the
    // entry is a plunge or a ramp rather than guessing.
    let plunge = finding_of(&check, "plunge_under", "socket-rough").expect("the plunge rate is reported on its own");
    let why = plunge["why"].as_str().expect("words");
    assert!(why.contains("0.0167"), "the plunge's own chip: {why}");
    assert!(why.contains("third"), "the rule it is judged by: {why}");
    assert!(why.contains("plunge") || why.contains("ramp"), "which entry it is: {why}");
    assert_eq!(plunge["severity"], "warning", "{plunge}");

    // Posting is not stopped, and the warnings are carried in the reply.
    let out = scratch("pvc-under-fed").join("cap.nc");
    let post = run(&mut s, "cam.gcode.export", json!({"path": out.to_string_lossy(), "verify": true}));
    assert!(post["bytes"].as_u64().unwrap_or(0) > 1000, "{post}");
    assert_eq!(post["check"]["verdict"], "OK", "a warning never refuses the post: {post}");
    assert!(post["check"]["warnings"].as_array().is_some_and(|w| !w.is_empty()), "{post}");
}

/// **The sheet does not print an under-fed figure as if it were a sane one.** The lettering's
/// 15 000 rpm at F300 is 0.020 mm per tooth — two thirds under what PVC's presets cut — and the
/// tool block carries the same warning `cam.verify` raises, in the row's own words.
#[test]
fn the_setup_sheet_comments_on_a_preset_under_the_hazard_point() {
    let (mut s, _) = pvc_plate();
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "letters", "depth": 0.6, "side": "outside", "feed": 300.0, "plunge": 100.0, "rpm": 15000.0}),
    );
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let tools = sheet["sheet"]["tools"].as_array().expect("the tool rows");
    let words: Vec<&str> = tools.iter().filter_map(|t| t["program"]["words"].as_str()).collect();
    assert!(!words.is_empty(), "the row's figure differs from the preset, so the program's is printed: {sheet}");
    let all = words.join("\n");
    assert!(all.contains("0.0200"), "the chip the file commands: {all}");
    assert!(all.contains("rubs"), "and what it does to the material: {all}");
    assert!(all.contains("0.1015") || all.contains("0.030"), "with the arithmetic: {all}");
}

/// **A refresh lets go of the numbers nobody decided.** A document written before a number had a
/// provenance carries its operations' numbers with no record of who stated them — the snapshot that
/// kept this cap's 323 operations under-fed for years. `refresh_cut` re-derives them from the
/// cutter's material preset and says what moved, from → to.
#[test]
fn a_refresh_re_derives_the_numbers_a_document_froze() {
    let (mut s, _) = pvc_plate();
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "socket-rough", "depth": 3.5, "region": {"loops": [2]}}));
    // What the plan gives it with nobody having stated a number.
    let fresh = op_view(&added, "socket-rough")["cut"].clone();
    let (good_feed, good_plunge) = (fresh["feed"].as_f64().expect("a feed"), fresh["plunge"].as_f64().expect("a plunge"));
    // The shape such a document opens in: the numbers an older program ran at, stored on the
    // operation, and no statement of who typed them. The job's own copy carries a stale rate too,
    // which is what every silent operation in this setup inherits.
    {
        let mut setup = s.doc.cam.clone().expect("the document keeps the setup");
        let op = setup.operations.iter_mut().find(|o| o.id == "socket-rough").expect("the operation");
        op.cut = solidcraft_doc::cam::CamOverrides { feed: Some(good_feed * 0.4), plunge: Some(good_plunge * 0.5), rpm: Some(12000.0), ..Default::default() };
        op.cut_typed.clear();
        setup.cut = solidcraft_doc::cam::CamCut { feed: good_feed * 0.35, plunge: good_plunge * 0.45, ..setup.cut };
        setup.cut_typed.clear();
        s.doc_mut().cam = Some(setup);
        s.cam = None;
    }
    let reply = run(&mut s, "cam.toolpath.set", json!({"id": "socket-rough", "refresh_cut": true}));
    let refresh = &reply["cut_refresh"];
    assert_eq!(refresh["op"], "socket-rough", "{reply}");
    let moved = refresh["moved"].as_array().expect("the numbers that moved");
    assert!(!moved.is_empty(), "the frozen numbers moved: {reply}");
    let released: Vec<&str> = refresh["released"].as_array().expect("released").iter().filter_map(Value::as_str).collect();
    assert!(released.contains(&"feed") && released.contains(&"plunge"), "nothing was typed, so all of it let go: {reply}");
    // The operation now plans at its cutter's own numbers, which are the material's chip read at the
    // speed this job spins - not the rate the document froze.
    let tool = &reply["job"]["tools"][0];
    let cut = op_view(&reply, "socket-rough")["cut"].clone();
    assert_ne!(cut["feed"].as_f64(), Some(good_feed * 0.4), "the frozen feed is gone: {cut}");
    assert_eq!(cut["feed"].as_f64(), Some(good_feed), "the operation is back on its cutter's numbers: {cut}");
    assert_eq!(cut["feed"].as_f64(), tool["feed"].as_f64(), "which are the ones the rack reports: {cut} vs {tool}");
    assert_eq!(cut["plunge"].as_f64(), Some(good_plunge), "and so is its plunge: {cut}");
    assert_eq!(cut["plunge"].as_f64(), tool["plunge"].as_f64(), "{cut} vs {tool}");
}

/// **A number an operator typed is a decision, and a refresh keeps it.** Only the numbers nobody
/// stated are re-derived; an operation whose every stated number was typed is refused by name
/// rather than silently re-planned with the preset's figures.
#[test]
fn a_refresh_keeps_what_was_typed_and_refuses_when_everything_was() {
    let (mut s, _) = pvc_plate();
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "half-typed", "depth": 3.5, "region": {"loops": [2]}, "feed": 620.0}));
    let fresh = op_view(&added, "half-typed")["cut"].clone();
    let typed_feed = fresh["feed"].as_f64().expect("a feed");
    let good_plunge = fresh["plunge"].as_f64().expect("a plunge");
    // The document's shape: a feed somebody typed, and a plunge that is only a snapshot of an older
    // job's numbers.
    {
        let mut setup = s.doc.cam.clone().expect("the document keeps the setup");
        let op = setup.operations.iter_mut().find(|o| o.id == "half-typed").expect("the operation");
        op.cut = solidcraft_doc::cam::CamOverrides { feed: Some(typed_feed), plunge: Some(good_plunge * 0.4), ..op.cut.clone() };
        op.cut_typed = vec!["feed".to_string()];
        s.doc_mut().cam = Some(setup);
        s.cam = None;
    }
    let reply = run(&mut s, "cam.toolpath.set", json!({"id": "half-typed", "refresh_cut": true}));
    let kept: Vec<&str> = reply["cut_refresh"]["kept"].as_array().expect("what it kept").iter().filter_map(Value::as_str).collect();
    assert!(kept.contains(&"feed"), "the typed feed is reported as kept: {reply}");
    let moved = reply["cut_refresh"]["moved"].as_array().expect("the numbers that moved");
    assert!(moved.iter().any(|m| m["field"] == "plunge"), "and only the plunge moved: {reply}");
    let cut = op_view(&reply, "half-typed")["cut"].clone();
    assert_eq!(cut["feed"].as_f64(), Some(typed_feed), "the typed feed still runs: {cut}");
    assert_eq!(cut["plunge"].as_f64(), Some(good_plunge), "while the plunge follows the cutter: {cut}");

    // Everything stated was typed: nothing the command may re-derive, and the refusal says why.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "all-typed", "depth": 3.5, "feed": 630.0, "plunge": 49.0, "rpm": 4899.0}),
    );
    let said = error(&mut s, "cam.toolpath.set", json!({"id": "all-typed", "refresh_cut": true}));
    assert!(said.contains("typed number is a decision"), "{said}");
    assert!(said.contains("all-typed") || said.contains("feed"), "and names what it would not touch: {said}");
}

/// **A job that learns its blank is PVC stops planning at the old rate.** The operation said no
/// number of its own, so its numbers are the cutter's — and the cutter's are its material preset's
/// for the blank the job now has. A document created before its material was known must not keep
/// the 800/200 it was born with: those are aluminium's numbers, and on PVC they rub.
#[test]
fn a_job_that_learns_its_blank_is_pvc_stops_planning_at_the_old_rate() {
    let (mut s, top) = plate_with_pocket();
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": top}, "tool_diameter": 3.175, "rpm": 12000}));
    let before = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}));
    let cut = op_view(&before, "pocket-1")["cut"].clone();
    assert_eq!(cut["feed"].as_f64(), Some(800.0), "the build's own numbers while the blank is unknown: {cut}");
    assert_eq!(cut["plunge"].as_f64(), Some(200.0), "{cut}");
    // The operator says what the blank is. Nothing typed a number on the operation, so nothing
    // leaks: the silence is re-read as the material's own PVC row at the speed the job spins —
    // 1 520 mm/min at 15 000 rpm is 0.1013 mm per tooth, and read at 12 000 rpm that same chip is
    // 1 216 mm/min, not the job's old 800 (0.056 mm a tooth, which on PVC is heat in the wall).
    let after = run(&mut s, "cam.job.set", json!({"material": "pvc"}));
    let cut = op_view(&after, "pocket-1")["cut"].clone();
    let feed = cut["feed"].as_f64().expect("a feed");
    assert!(
        (feed - 1216.0).abs() < 1.0,
        "the preset's rate at the job's rpm (1 520 × 12 000 / 15 000 = 1 216), not the stale 800: {cut}"
    );
    assert_eq!(cut["plunge"].as_f64(), Some(300.0), "and the preset's plunge: {cut}");
    assert_eq!(cut["rpm"].as_f64(), Some(12000.0), "at the speed the job was set up to run: {cut}");
    // And the check can see it: the same operation is no longer a metal-shaped cut.
    let check = run(&mut s, "cam.verify", json!({}));
    assert!(finding_of(&check, "chipload_under", "pocket-1").is_none(), "the preset's own rate is not under-fed: {check}");
}

/// **A whole document is refreshed in one command.** The cap's 323 operations are not going to be
/// refreshed one id at a time: `refresh_cut` with nothing named re-derives every row from its own
/// cutter's preset, reporting what moved per operation, and leaves a hand-dialled row alone by
/// listing it under `untouched` rather than refusing the batch.
#[test]
fn a_whole_job_refresh_re_derives_every_frozen_operation() {
    let (mut s, _) = pvc_plate();
    for (id, depth) in [("rough", 3.5), ("finish", 3.5)] {
        run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": id, "depth": depth, "region": {"loops": [2]}}));
    }
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "id": "dialled", "depth": 3.5, "feed": 611.0}));
    let preset_plunge = op_view(&added, "dialled")["cut"]["plunge"].as_f64().expect("a plunge");
    // The document as it opens from an older build: every operation carries the numbers it was
    // added with, and no record of who stated them — except the one an operator dialled by hand,
    // whose numbers are all his.
    {
        let mut setup = s.doc.cam.clone().expect("the document keeps the setup");
        for op in setup.operations.iter_mut() {
            if op.id == "dialled" {
                op.cut.feed = Some(611.0);
                op.cut.plunge = Some(618.0);
                op.cut.stepdown = Some(0.504);
                op.cut_typed = vec!["feed".to_string(), "plunge".to_string(), "stepdown".to_string()];
            } else {
                op.cut.feed = Some(803.0);
                op.cut.plunge = Some(617.0);
                op.cut.stepdown = Some(0.503);
                op.cut_typed.clear();
            }
        }
        s.doc_mut().cam = Some(setup);
        s.cam = None;
    }
    let reply = run(&mut s, "cam.toolpath.set", json!({"refresh_cut": true}));
    let refresh = &reply["cut_refresh"];
    assert_eq!(refresh["whole"], true, "{reply}");
    assert_eq!(refresh["count"], 2, "the two frozen rows moved, the typed one did not: {reply}");
    let ops: Vec<&str> = refresh["ops"].as_array().expect("the per-operation notes").iter().filter_map(|o| o["op"].as_str()).collect();
    assert!(ops.contains(&"rough") && ops.contains(&"finish"), "{reply}");
    for note in refresh["ops"].as_array().expect("the notes") {
        assert!(note["moved"].as_array().is_some_and(|m| !m.is_empty()), "every refreshed row says what moved: {note}");
    }
    let untouched: Vec<&str> =
        refresh["untouched"].as_array().expect("the rows left alone").iter().filter_map(|o| o["op"].as_str()).collect();
    assert_eq!(untouched, vec!["dialled"], "the typed feed is the operator's: {reply}");
    // And the plan now runs at the preset: the material's own chip at the speed the job spins — not
    // the 803 the document froze — while the typed feed stands.
    let rough = op_view(&reply, "rough")["cut"].clone();
    assert!(rough["feed"].as_f64().is_some_and(|f| (f - 1216.0).abs() < 1.0), "the frozen feed is gone: {rough}");
    assert_eq!(rough["plunge"].as_f64(), Some(preset_plunge), "and the plunge is the cutter's: {rough}");
    let dialled = op_view(&reply, "dialled")["cut"].clone();
    assert_eq!(dialled["feed"].as_f64(), Some(611.0), "a typed number survives the batch: {dialled}");
    // Geometry was not touched: the three rows are still the three they were, in order.
    let ids: Vec<&str> = reply["job"]["operations"].as_array().expect("the rows").iter().filter_map(|o| o["id"].as_str()).collect();
    assert_eq!(ids, vec!["rough", "finish", "dialled"], "{reply}");
    // A refresh sets no geometry, so a request that names a region has an operation it means.
    let said = error(&mut s, "cam.toolpath.set", json!({"refresh_cut": true, "region": {"loops": [2]}}));
    assert!(said.contains("sets nothing else"), "{said}");
}

/// **The room a level clear is given: the band plus the ground beside it that this floor may cut.**
///
/// A level's own polygon is a height-field reading, and on a relief the same level is often a band a
/// millimetre wide with **lower** ground beside it — a rib, a shelf edge, the tapering rim of a
/// terrace. Planned on the polygon alone, the row's region is eroded by the cutter's radius before
/// any path exists, so a band narrower than the cutter is lost: on the pinned E13g job side A that
/// was 257 `missed_material` places, `plan-17-pocket` among them (28.14 mm² given, 0.75 mm² left to
/// move in). The cutter does not need the level under its axis: over ground at or below the floor it
/// is cutting air, and the only thing it must keep off is ground that stands above the floor.
///
/// This pins the reading itself, on a lamp shade of a part: a 1.2 mm band at z = -1 mm, lower ground
/// at z = -2 mm on both sides of it, and a step standing at z = -0.5 mm 1 mm to its right. The room
/// has to reach over both lower shoulders and stop dead at the step.
#[test]
fn a_level_clear_is_given_the_ground_beside_its_band_and_only_up_to_the_step() {
    // Triangles in the stock frame, z = 0 at the top of the blank: each quad is two triangles, as a
    // tessellated solid holds them.
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut quad = |x0: f64, x1: f64, z: f64| {
        tris.push([[x0, -6.0, z], [x1, -6.0, z], [x1, 6.0, z]]);
        tris.push([[x0, -6.0, z], [x1, 6.0, z], [x0, 6.0, z]]);
    };
    quad(-9.0, -0.6, -2.0); // lower ground, left
    quad(-0.6, 0.6, -1.0); // the band itself
    quad(0.6, 1.0, -2.0); // lower ground, right, one cell wide
    quad(1.0, 9.0, -0.5); // the step beside it: 0.5 mm above the band
    let (target, note) = crate::cmd::cam_verify::Target::build(&tris, [30.0, 30.0, 6.0], 0.2).expect("a map");
    assert!(note.is_none(), "the map builds cleanly: {note:?}");

    use cam_core::geom::P2;
    let band = cam_core::region::Region::new(vec![vec![
        P2::new(-0.6, -6.0),
        P2::new(0.6, -6.0),
        P2::new(0.6, 6.0),
        P2::new(-0.6, 6.0),
    ]]);
    let radius = 1.5875; // Ø3.175, the narrower of the two mills this job mounts
    let room = super::plan::level_apron([30.0, 30.0, 6.0], &band, &target, -1.0, radius).expect("a room");
    assert!(
        room.area().abs() > band.area().abs() * 2.0,
        "the room the row is planned on is wider than the band: {:.3} mm² against {:.3} mm²",
        room.area().abs(),
        band.area().abs()
    );
    assert!(room.contains(P2::new(-1.5, 0.0)), "it reaches over the lower ground on the left");
    assert!(room.contains(P2::new(0.8, 0.0)), "and over the lower shoulder on the right");
    assert!(
        !room.contains(P2::new(1.4, 0.0)),
        "and stops at the step: the ground standing above the floor is not the row's to cut"
    );
}

// ---------------------------------------------------------------------------------------------
// A level a millimetre wide: the ground beside it is the room, flat or not.
// ---------------------------------------------------------------------------------------------

/// **A level that is a bare rib, narrower than every mounted mill, is still planned.**
///
/// `level_room` returns `None` for a level with nothing standing above its floor — "the level is
/// flat, so its own loop is its room" — and `cam_plan::blank_levels` reads that `None` as "no room
/// for this cutter" and refuses **every** mill in the rack. On a flat ribbon a millimetre wide that
/// is exactly wrong: the E13g lid carries fins at −9.15 and −11.35 mm that are 1.0–1.4 mm bands with
/// lower ground on both sides, every mill is wider than the band, and the check charges the whole
/// band as material the program never planned to remove.
///
/// This is the part in miniature: an 80 × 80 × 12 plate, a 14 × 14 boss whose top is the machined
/// face, and a 1.20 mm × 30 mm rib standing 2 mm out of the plate. The rib's own level is 36 mm² of
/// band with the plate's top 2 mm below it on both sides — 1.7875 mm narrower than half the only
/// cutter mounted — so the level used to be refused outright and no row was written for it.
#[test]
fn a_flat_rib_narrower_than_every_mill_is_planned_on_the_ground_beside_it() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 14, "width": 14, "height": 4, "corner": [10, 10, 12], "body_name": "Boss"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Boss"], "operation": "join"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 1.2, "width": 30.0, "height": 2.0, "corner": [40.0, 25.0, 12], "body_name": "Rib"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Rib"], "operation": "join"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // One cutter, Ø3.175: the widest place in the rib's own level is 0.601 mm across, and the disc
    // needs 1.5875 mm.
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "softwood"}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    eprintln!("RIB PLAN ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
    eprintln!("RIB PLAN skipped: {}", serde_json::to_string(&plan["skipped"]).expect("the skips serialise"));

    let ops: Vec<&Value> = plan["ops"].as_array().expect("the rows").iter().collect();
    // The rib's own level: 1.20 mm × 30 mm = 36 mm², and it is credited the level's own area (the
    // air the row stands in is not the level — `level_credits`). One row, and it is a measured one —
    // the path exists, so this is not a priced promise.
    let rib_rows: Vec<&&Value> = ops
        .iter()
        .filter(|o| o["kind"] == "pocket")
        .filter(|o| o["area"].as_f64().is_some_and(|a| (a - 36.0).abs() < 1.0))
        .collect();
    assert_eq!(rib_rows.len(), 1, "one row for the rib's level, and it is the one that used to vanish: {ops:#?}");
    let row = rib_rows[0];
    assert_eq!(row["tool"].as_u64(), Some(1), "the only mill mounted: {row}");
    assert_eq!(row["estimated"].as_bool(), Some(false), "the row's path is built, not merely priced: {row}");
    let depth = row["depth"].as_f64().expect("the row says how deep it cuts");
    assert!(
        (0.9..4.0).contains(&depth),
        "the rib's level is read by the planner at the rib's own height, not the plate's: {depth:.3} mm"
    );
    // The level is not named as one nothing could be planned on: that is the skip the refusal wrote.
    let skipped = plan["skipped"].as_array().cloned().unwrap_or_default();
    let refused: Vec<&Value> = skipped.iter().filter(|e| e["feature"].as_str().is_some_and(|f| f.contains("half-width"))).collect();
    assert!(refused.is_empty(), "no skip says the rib's level leaves no room for a cutter: {skipped:#?}");

    // And the check agrees: the program covers the rib, so nothing the design wants cut is charged.
    run(&mut s, "cam.plan.accept", json!({}));
    let check = run(&mut s, "cam.verify", json!({}));
    eprintln!("RIB CHECK: {check:#}");
    let missed: Vec<&Value> = check["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "missed_material" && f["severity"] == "failure")
        .collect();
    assert!(missed.is_empty(), "the rib's level is swept by the row that stands beside it: {missed:#?}");
}

/// **A level with plenty of area and no room anywhere for the mill is planned on the plate beside
/// it.**
///
/// The rib above is a band one cutter wide; this is the shape the E13g lid's face 207 actually is —
/// 1225 mm² of level whose every place is narrower than the smallest mounted mill, so the *area*
/// says there is work and the *inscription* says no disc fits. `blank_levels` measures a level by its
/// widest place, and before the room was read over the ground beside it (`level_apron`, `level_room`)
/// such a level was refused outright — "nothing in the rack can clear it" — and its whole flat stood,
/// although the plate's top two millimetres below it gave a disc all the room it needed to sweep the
/// comb from the side.
///
/// The fixture is a 273 mm² comb: a 40 × 1.2 mm spine with ten 1.2 mm teeth reaching 20 mm out of
/// it, standing 2 mm proud of an 80 × 80 plate, with an 8 × 8 boss two millimetres above the comb so
/// the machined face is the boss and the comb is a level of its own. No 3.175 mm disc fits a 1.2 mm
/// tooth, nor the 2.8 mm gaps between them; the plate's own top does hold it.
#[test]
fn a_comb_level_with_no_room_for_the_mill_is_planned_on_the_plate_beside_it() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    run(&mut s, "solid.box", json!({"length": 40.0, "width": 1.2, "height": 2.0, "corner": [20.0, 39.4, 12.0], "body_name": "Spine"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Spine"], "operation": "join"}));
    for k in 0..10 {
        let x = 21.6 + f64::from(k) * 4.0;
        let name = format!("Tooth{k}");
        run(&mut s, "solid.box", json!({"length": 1.2, "width": 20.0, "height": 2.0, "corner": [x, 39.4, 12.0], "body_name": name}));
        run(&mut s, "solid.combine", json!({"target": "Plate", "tools": [name], "operation": "join"}));
    }
    run(&mut s, "solid.box", json!({"length": 8.0, "width": 8.0, "height": 4.0, "corner": [6.0, 6.0, 12.0], "body_name": "Boss"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Boss"], "operation": "join"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // The narrower mill only: Ø3.175, wider than the comb's every place (1.20 mm) and than the
    // 2.80 mm gaps its teeth leave.
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": [{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}], "material": "softwood"}),
    );
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    eprintln!("COMB PLAN ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
    eprintln!("COMB PLAN skipped: {}", serde_json::to_string(&plan["skipped"]).expect("the skips serialise"));

    let ops = plan["ops"].as_array().expect("the rows");
    // The comb's own level: 48 mm² of spine plus ten teeth of 24 mm² less the square they share.
    let level: Vec<&Value> = ops
        .iter()
        .filter(|o| o["kind"] == "pocket")
        .filter(|o| o["area"].as_f64().is_some_and(|a| (a - 273.6).abs() < 20.0))
        .collect();
    assert_eq!(level.len(), 1, "the comb's level has one row, on the plate beside it: {ops:#?}");
    assert_eq!(level[0]["tool"].as_u64(), Some(1), "and it runs the only mill mounted: {}", level[0]);
    // Not recorded as a level nothing fits: that is the skip the refusal used to write.
    let skipped = plan["skipped"].as_array().cloned().unwrap_or_default();
    let refused: Vec<&Value> = skipped
        .iter()
        .filter(|e| e["why"].as_str().is_some_and(|w| w.contains("leaves no room for the disc") || w.contains("nothing in the rack can clear it")))
        .collect();
    assert!(refused.is_empty(), "no skip says the comb's level fits no cutter: {skipped:#?}");

    // And the program lands on the part: the comb's whole flat is swept by the pass standing beside
    // it, so the check charges nothing on it.
    run(&mut s, "cam.plan.accept", json!({}));
    let check = run(&mut s, "cam.verify", json!({}));
    eprintln!("COMB CHECK: {check:#}");
    let missed: Vec<&Value> = check["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "missed_material" && f["severity"] == "failure")
        .collect();
    assert!(missed.is_empty(), "the comb's level is swept from the plate beside it: {missed:#?}");
}

/// **A level that holds the cutter is still lapped beside the fingers of its own ground.**
///
/// A level is planned by its *widest* place, so a band of the same level narrower than the disc is
/// never entered: the ring planner stops at the band's mouth and the material over the whole band
/// stands, although a pass *beside* it — over ground that already stands at or below the same floor,
/// where the disc is cutting air — sweeps its top off. This is the E13g lid's remaining charge in
/// miniature: one 8 mm level with a 1.2 mm finger of the same ground reaching out of it, and the
/// plate's own top 2 mm below on either side of the finger.
///
/// `level_fingers` is the reading: the level less the cutter's opening is the finger, less the corner
/// shadow every pocket has; the room is the level plus the apron beside the finger, and an ordinary
/// level earns nothing.
#[test]
fn a_level_with_a_finger_narrower_than_the_cutter_is_lapped_beside_it() {
    use cam_core::geom::P2;
    // One level at z = -1: an 8 × 8 square from x = -4 to 4 with a 1.2 mm finger out to x = 12, and
    // lower ground at z = -2 all round it. Built as one height map, as the planner reads it.
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut quad = |x0: f64, x1: f64, y0: f64, y1: f64, z: f64| {
        tris.push([[x0, y0, z], [x1, y0, z], [x1, y1, z]]);
        tris.push([[x0, y0, z], [x1, y1, z], [x0, y1, z]]);
    };
    quad(-16.0, 16.0, -16.0, 16.0, -2.0); // the lower ground, everywhere
    quad(-4.0, 4.0, -4.0, 4.0, -1.0); // the level
    quad(4.0, 12.0, -0.6, 0.6, -1.0); // its finger: 1.2 mm wide, 8 mm long
    let (target, note) = crate::cmd::cam_verify::Target::build(&tris, [40.0, 40.0, 6.0], 0.2).expect("a map");
    assert!(note.is_none(), "the map builds cleanly: {note:?}");

    // The level's own ground: the square and its finger, as one region — exactly what a face at z =
    // -1 hands the row.
    let level = cam_core::region::Region::new(vec![
        vec![P2::new(-4.0, -4.0), P2::new(4.0, -4.0), P2::new(4.0, -0.6), P2::new(12.0, -0.6), P2::new(12.0, 0.6), P2::new(4.0, 0.6), P2::new(4.0, 4.0), P2::new(-4.0, 4.0)],
    ]);
    let radius = 1.5875; // the Ø3.175 mill: wider than the finger, narrower than the square
    assert!(!level.inflate(-radius).is_empty(), "the level holds the disc in its own square");
    assert!(
        cam_core::region::Region::new(vec![vec![
            P2::new(4.0, -0.6),
            P2::new(12.0, -0.6),
            P2::new(12.0, 0.6),
            P2::new(4.0, 0.6)
        ]])
        .inflate(-radius)
        .is_empty(),
        "and the finger cannot: the wound this reading is for"
    );

    let (room, fingers) =
        super::plan::level_fingers([40.0, 40.0, 6.0], &level, &target, -1.0, radius).expect("the finger earns a lap");
    assert!(fingers > 1.0, "the finger it earned is the band itself, {fingers:.2} mm²");
    assert!(room.area().abs() > level.area().abs() * 1.3, "the room is the level plus the ground beside the finger: {:.2} mm² against {:.2} mm²", room.area().abs(), level.area().abs());
    assert!(room.contains(P2::new(8.0, 0.0)), "the finger's own top is still the row's to cut");
    assert!(room.contains(P2::new(8.0, 1.4)), "and the apron reaches over the lower ground beside it");
    assert!(room.contains(P2::new(8.0, -1.4)), "on both sides: the disc sweeps the band from either one");
    assert!(!room.contains(P2::new(8.0, 6.0)), "but not the whole plate: the room is the apron's reach, not the shop floor");

    // An ordinary level — a plain square that holds the disc — earns nothing at all.
    let plain = cam_core::region::Region::new(vec![vec![
        P2::new(-4.0, -4.0),
        P2::new(4.0, -4.0),
        P2::new(4.0, 4.0),
        P2::new(-4.0, 4.0),
    ]]);
    assert!(
        super::plan::level_fingers([40.0, 40.0, 6.0], &plain, &target, -1.0, radius).is_none(),
        "a level whose own loop holds the cutter is planned exactly as it always was"
    );
}

/// **The gate that keeps every ordinary level byte for byte.** A flat level wide enough to hold the
/// disc keeps the path it always had: its own loop, no apron. Only a level that cannot hold this
/// cutter is read over the ground beside it.
#[test]
fn a_flat_level_wide_enough_for_the_cutter_keeps_its_own_loop() {
    use cam_core::geom::P2;
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut quad = |x0: f64, x1: f64, z: f64| {
        tris.push([[x0, -6.0, z], [x1, -6.0, z], [x1, 6.0, z]]);
        tris.push([[x0, -6.0, z], [x1, 6.0, z], [x0, 6.0, z]]);
    };
    quad(-9.0, -4.0, -2.0); // lower ground, left
    quad(-4.0, 4.0, -1.0); // the level: 8 mm across, three inches of room
    quad(4.0, 9.0, -2.0); // lower ground, right
    let (target, note) = crate::cmd::cam_verify::Target::build(&tris, [30.0, 30.0, 6.0], 0.2).expect("a map");
    assert!(note.is_none(), "the map builds cleanly: {note:?}");
    let level = cam_core::region::Region::new(vec![vec![
        P2::new(-4.0, -6.0),
        P2::new(4.0, -6.0),
        P2::new(4.0, 6.0),
        P2::new(-4.0, 6.0),
    ]]);
    let radius = 1.5875;
    let room = super::plan::level_room([30.0, 30.0, 6.0], &level, &target, -1.0, radius).expect("a room");
    assert_eq!(room.kind, super::plan::LevelWhere::Own, "a level that holds the disc is not grown");
    assert!(
        (room.room.area().abs() - level.area().abs()).abs() < 1e-6,
        "its own loop, byte for byte: {:.3} mm² against {:.3} mm²",
        room.room.area().abs(),
        level.area().abs()
    );

    // The same level with nothing standing above it, a millimetre wide: no disc fits, so the room is
    // the ground beside it — and it is read even though the level is flat.
    let band = cam_core::region::Region::new(vec![vec![
        P2::new(-0.6, -6.0),
        P2::new(0.6, -6.0),
        P2::new(0.6, 6.0),
        P2::new(-0.6, 6.0),
    ]]);
    assert!(band.inflate(-radius).is_empty(), "the disc cannot stand in the band itself");
    let room = super::plan::level_room([30.0, 30.0, 6.0], &band, &target, -1.0, radius).expect("a room");
    assert_eq!(room.kind, super::plan::LevelWhere::Apron, "a flat band narrower than the disc is read over the ground beside it");
    assert!(room.room.contains(P2::new(-1.5, 0.0)), "over the lower ground on the left");
    assert!(room.room.contains(P2::new(1.5, 0.0)), "and on the right");
    let (half, area) = room.cutter_room(radius).expect("the disc has somewhere to stand");
    assert!(half >= radius, "as wide as the cutter, {half:.3} mm: {area:.2} mm²");
}

/// **A second pass over a level is worth its path when it takes at least half of what stood.**
///
/// The rule `level_finish_row` applies to the narrower mill it offers: the E13g lid's −14.55 mm
/// terraced rim read 7.649 mm² of leftover against 1.657 mm² of ideal corner, and the old absolute
/// test declined the pass that the check then charged 8.00 mm proud. Halving is the share that makes
/// the row material rather than a corner.
#[test]
fn a_second_level_pass_earns_its_path_when_it_halves_what_the_first_left() {
    let rule = crate::cmd::cam_plan::second_pass_earns_its_path;
    // The rim, measured: the Ø12.7 row left 943.534 mm² standing and the Ø3.175 finisher leaves
    // 471.767 mm² or less of it.
    assert!(rule(943.934, 467.940), "the E13g rim's second pass is taken");
    // Buying a corner: a pass that takes a tenth of a big pocket is not worth a path.
    assert!(!rule(944.394, 882.891), "a tenth off is not a finish");
    assert!(!rule(0.490, 0.469), "and less than half of a sliver is nothing at all");
    // An ordinary level with nothing left is not sent a second row either.
    assert!(!rule(0.003, 0.0025), "a sliver under LEVEL_SLIVER_MM2 never reached this rule");
}


/// **A whisker the wide row cannot enter is finished by a narrower mill — the halving rule is not a
/// veto on that.**
///
/// `level_finish_row` offers a second row when the narrower cutter either halves the standing
/// material ([`second_pass_earns_its_path`]) or brings it under that cutter's own corner shadow
/// ([`second_pass_clears_its_corner`]). The E13g lid's face 32 is the case the ratio cannot serve:
/// the Ø3.175 row leaves 0.642 mm² standing in a corner, the Ø2.0 takes it to 0.359 mm² — 0.56
/// of what stood, a hair over half — so the halving test declined a pass that clears the corner to
/// the 2.0 mm² its own radius must leave anyway. The plan then declared the level
/// `skipped` while the same rack with only the Ø2.0 mounted plans it, which is the defect this pins.
///
/// The absolute arm is bounded by the follower's own corner shadow, so it is not "a narrower cutter
/// may always have the whole level again": a pass that still leaves far more than 2r² standing is
/// declined however the ratio looks, and halving a big leftover still earns its path on its own.
#[test]
fn a_whisker_below_the_followers_corner_shadow_earns_a_second_row() {
    let earns = crate::cmd::cam_plan::second_pass_earns_its_path;
    let clears = crate::cmd::cam_plan::second_pass_clears_its_corner;
    // The card's reproducer, measured: Ø3.175 rough, Ø2.0 follower, a 66 mm² level 7.10 mm deep.
    let left = 0.642;
    let after = 0.359;
    let radius = 1.0;
    assert!(!earns(left, after), "{after} of {left} is over half, so the ratio alone declines it");
    assert!(clears(left, after, radius), "the follower leaves only its own corner: {after} mm² against {} mm²", 2.0 * radius * radius);

    // A tenth off a big pocket is not a finish, and no corner shadow licenses it.
    assert!(!clears(944.394, 882.891, radius), "a tenth off a big pocket is not rest");
    // Halving a big leftover is still a finish, through the same predicate.
    assert!(clears(943.934, 467.940, radius), "the E13g terraced rim's second pass is still taken");
}

// ---------------------------------------------------------------------------------------------
// A shelf inside a deeper clear: the deeper row cannot reach it, so it keeps its own row.
// ---------------------------------------------------------------------------------------------

/// **A shelf standing above a deeper clear is not covered by it, however completely its outline
/// is enclosed.**
///
/// `blank_levels` drops a level whose ground lies wholly inside a deeper level's region: the deeper
/// row "takes that material to below the shallow row's floor by construction". That is true only
/// over ground the deeper row may cut. Its rings are planned inside `standing_above`, so a cell
/// whose part surface stands **above** the deeper floor is a step of the part and is out of the
/// row's region before a move is made — while `level_region` refills the open voids inside a face,
/// so on the faces' *outlines* the deeper level's polygon does cover the shelf standing on it.
/// Reading the swallow off the outlines dropped six shelves of the E13g lid in favour of a row that
/// never touched them — `outside` rounded to zero for every one of the six — and side A verified with
/// failing `missed_material` millimetres proud on the machined face (t_b19ea877). `deeper_cut_region`
/// is the reading the swallow uses instead: the deeper face's ground less everything standing above
/// its floor.
///
/// The part in miniature, as a height field in the stock frame: a seventeen-millimetre square floor at
/// z = −2.00 with a two-millimetre square island standing at z = −1.00 in the middle of it, which is
/// the shape of the E13g levels (`outside` zero on the outlines, while the deeper row cut a couple of
/// thousand mm² at its own height with no gouge).
#[test]
fn a_shelf_standing_above_a_deeper_floor_is_not_swallowed_by_it() {
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut quad = |x0: f64, x1: f64, y0: f64, y1: f64, z: f64| {
        tris.push([[x0, y0, z], [x1, y0, z], [x1, y1, z]]);
        tris.push([[x0, y0, z], [x1, y1, z], [x0, y1, z]]);
    };
    // The deeper clear, as two plates either side of the island (so no triangle spans the step).
    quad(-9.0, -1.0, -9.0, 9.0, -2.0);
    quad(1.0, 9.0, -9.0, 9.0, -2.0);
    quad(-1.0, 1.0, -9.0, -1.0, -2.0);
    quad(-1.0, 1.0, 1.0, 9.0, -2.0);
    // The island standing on it.
    quad(-1.0, 1.0, -1.0, 1.0, -1.0);
    let stock = [30.0, 30.0, 6.0];
    let (target, note) = crate::cmd::cam_verify::Target::build(&tris, stock, 0.2).expect("a map");
    assert!(note.is_none(), "the map builds cleanly: {note:?}");

    use cam_core::geom::P2;
    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| {
        cam_core::region::Region::new(vec![vec![
            P2::new(x0, y0),
            P2::new(x1, y0),
            P2::new(x1, y1),
            P2::new(x0, y1),
        ]])
    };
    // The deeper level's outline, as `level_region` hands it to the swallow: it covers the island,
    // because the open void inside the face is refilled.
    let outline = rect(-9.0, -9.0, 9.0, 9.0);
    let island = rect(-1.0, -1.0, 1.0, 1.0);
    // What the row at the deeper floor may cut: the same ground, less the island standing above it.
    let cut = crate::cmd::cam_plan::deeper_cut_region(stock, &outline, &target, -2.0);
    assert!(
        !cut.contains(P2::new(0.0, 0.0)),
        "the ground the deeper row may cut leaves the shelf out: {:.2} mm² of {:.2} mm²",
        cut.area().abs(),
        outline.area().abs()
    );
    assert!(
        (outline.area().abs() - cut.area().abs() - island.area().abs()).abs() < 0.5,
        "and exactly the shelf is missing: {:.2} mm² out of {:.2} mm²",
        cut.area().abs(),
        outline.area().abs()
    );

    // The swallow, as the outline reading scored it, and as the sound reading scores it.
    let left_on_outline = island.difference(&outline).map_or(island.area().abs(), |d| d.area().abs());
    let left_on_cut = island.difference(&cut).map_or(island.area().abs(), |d| d.area().abs());
    assert!(left_on_outline < 0.01, "read on the outlines the shelf looks swallowed: {left_on_outline:.3} mm² outside");
    assert!(
        left_on_cut > island.area().abs() * 0.9,
        "read on the ground the row may cut, the whole shelf is outside it: {left_on_cut:.3} mm² of {:.3} mm²",
        island.area().abs()
    );

    // A victim that really is on the deeper floor is still swallowed: the reading must not disable
    // the economy it exists for.
    let on_floor = rect(3.0, 3.0, 4.0, 4.0);
    let left = on_floor.difference(&cut).map_or(on_floor.area().abs(), |d| d.area().abs());
    assert!(left < 0.02, "ground on the deeper floor is still its row's business: {left:.3} mm² outside");
}

// ---------------------------------------------------------------------------------------------
// A carried setup's depth: a thickness is not a depth below the blank's top.
// ---------------------------------------------------------------------------------------------

/// **The depth a carried row aims for is read from the surface the rows ahead leave, not from the
/// top of the blank.**
///
/// `StockModel::most_material_in` and `most_material_under` answer a **thickness** — how much
/// material stands under the highest surface in the region. On a carried setup that surface is
/// rarely the blank's top: setup A has already taken the region down, so adding the thickness to
/// zero commands a cut *above* the material. The E13g lid's Ø42.20 opening (`loop 2` of the
/// turned-over body, `b-plan-47-pocket`) stands from −22.55 mm with 9.00 mm under it, and the pass
/// was commanded 9.00 + 1.00 = 10.00 mm, 12.55 mm above that material, so it cut air and left 7.80
/// mm of the column standing — its own `advisory` said so: *"the part's floor is 30.35 mm down, but
/// only 9.00 mm of material stands under this face … so the pass stops at 10.00 mm"* (t_b4be9a31).
///
/// No height field is needed to hold the arithmetic: this is the rule the three carried readings
/// share, as arithmetic.
#[test]
fn a_carried_rows_depth_is_measured_from_the_surface_the_rows_ahead_leave() {
    let rule = crate::cmd::cam_plan::carried_bottom;
    // The E13g opening: 22.55 mm down, 9.00 mm of material under it — so the material ends 31.55 mm
    // below the blank's top, and the row reaches 1.00 mm past that (CLEANUP_MM).
    let bottom = rule(-22.55, 9.00);
    assert!((bottom - 31.55).abs() < 1e-9, "the material ends 31.55 mm down, not {}: the pass reaches {:.2} mm", bottom, bottom + 1.0);
    assert!(bottom > 22.55, "and the depth is below the surface it stands on: {bottom:.2} vs 22.55");
    // A region nothing has been cut over is unchanged: the surface is the blank's top, so the
    // old reading and the new one are the same number — which is why every ordinary job is
    // byte for byte where it was.
    assert!((rule(0.0, 9.00) - 9.00).abs() < 1e-9, "an unscathed region reads the same as it always did");
    assert!((rule(-6.55, 20.00) - 26.55).abs() < 1e-9, "a faced region adds the face to the thickness");
    // Nothing standing is no material at all, whatever the surface: the row reaches the surface plus
    // the cleanup and no further.
    assert!((rule(-12.0, 0.0) - 12.0).abs() < 1e-9, "{:.3}", rule(-12.0, 0.0));
    // And a reading that is already a depth below the blank (a surface at the top) cannot be made
    // deeper by a negative thickness from a stray NAN-free reading.
    assert!((rule(-3.0, -1.0) - 3.0).abs() < 1e-9, "a negative thickness contributes nothing: {:.3}", rule(-3.0, -1.0));
}

/// **A through-opening smaller than the cleared face is cut through from *both* sides, and both
/// checks are clean.**
///
/// This is the E13g lid's Ø42.20 opening in miniature: an 80 × 80 × 20 plate with a Ø50 recess 8 mm
/// deep in its top and a Ø10 bore through the plate under that recess. The recess is the cleared
/// face — one loop of the machined face, so setup A pockets it — and the bore's mouth is on the
/// recess's *floor*, a level, not on the machined face: the face's loop set does not carry it.
///
/// That is the shape of the defect this card fixes. Setup A's rows stop at the recess's floor, so
/// the column of blank standing in the bore ran from the top of the blank down to the underside of
/// the part — 936 mm² of it on the operator's lid — and `cam.verify` charged it to side A, whose
/// check starts at the blank and cannot know what side B cut (t_b4be9a31). Setup B, turned over,
/// has the bore's mouth on its own face and cuts the material A left, to the part's own underside.
///
/// So both setups now owe a row over the opening: A cuts its own side of the column down to the
/// part's underside (plus the breakthrough, and no further — the seat under the part is left
/// alone), B cuts what is left from the other side. Neither gouges the part.
///
/// The cutter is a Ø6.35 with only 12.00 mm of flute and the column row is 22.20 mm deep, so the
/// row can only be accepted because the cut sits *inside* the mouth: the collet and the shank have
/// the design's own void round them, which is the one thing that forgives a floor below the flutes
/// (`cam::plan::flute_depth_refusal`).
/// **The plate a mouth is cut through**, as a reusable fixture: a cleared recess whose floor
/// sits off the part's centre-line, one bore straight through it, and one flat cutter wide
/// enough to enter the bore and narrow enough for the recess. Shared by the two tests below so
/// the mouth that exercises the through pass is one mouth, measured once.
fn through_mouth_fixture(s: &mut Session, bore_radius: f64) {
    run(s, "solid.box", json!({"length": 80, "width": 80, "height": 20, "body_name": "Plate"}));
    // The cleared face: a Ø50 recess 8 deep in the plate's top (z = 20). Its floor is an annulus
    // only if something pierces it, so the opening below sits off the recess's centre.
    run(
        s,
        "solid.cylinder",
        json!({"base": [40, 40, 12], "radius": 25.0, "height": 20.0, "body_name": "Recess"}),
    );
    run(s, "solid.combine", json!({"target": "Plate", "tools": ["Recess"], "operation": "cut"}));
    // The opening: Ø10, straight through, at (55, 40) — inside the recess, but not under its centre.
    run(
        s,
        "solid.cylinder",
        json!({"base": [55, 40, -1], "radius": bore_radius, "height": 30.0, "body_name": "Bore"}),
    );
    run(s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // One flat cutter, Ø6.35: wide enough to enter the Ø10 opening, narrow enough for the recess.
    // A 28 mm blank for the 20 mm part, seated 6 mm up: 2.00 mm to face off the top and 6.00 mm of
    // seat under it. The seat is thicker than B's own facing pass, so the column A leaves in the
    // opening is still material when setup B is planned — B has real work there, which is the
    // two-setup arrangement this test is about.
    run(
        s,
        "cam.job.create",
        json!({
            "stock": [80, 80, 28],
            "part_offset": [0.0, 0.0, 6.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "placements": [{}, {"flip": true}],
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 12.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
}
/// **The same plate with a recess too deep for the only mounted mill.** Built from
/// [`through_mouth_fixture`]'s own geometry so the two cannot drift: only the recess's depth
/// changes, and it is three plate-heights, well past the one cutter's flutes.
fn deep_mouth_fixture(s: &mut Session) {
    run(s, "solid.box", json!({"length": 80, "width": 80, "height": 20, "body_name": "Plate"}));
    // The cleared face, eighteen mm down instead of the plate's own eight: a floor twenty mm below
    // the top of the blank, past the only mounted mill's twelve mm of flute. (Eighteen is nine
    // tenths of the plate, so the recess keeps two millimetres of plate under it and the bore still
    // opens into a floor rather than out of the part.)
    run(
        s,
        "solid.cylinder",
        json!({"base": [40, 40, 2], "radius": 25.0, "height": 38, "body_name": "Recess"}),
    );
    run(s, "solid.combine", json!({"target": "Plate", "tools": ["Recess"], "operation": "cut"}));
    // The opening: Ø10, straight through, at (55, 40) — inside the recess, but not under its centre.
    run(
        s,
        "solid.cylinder",
        json!({"base": [55, 40, -1], "radius": 5.0, "height": 30.0, "body_name": "Bore"}),
    );
    run(s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // One flat cutter, Ø6.35: wide enough to enter the Ø10 opening, narrow enough for the recess.
    // A 28 mm blank for the 20 mm part, seated 6 mm up: 2.00 mm to face off the top and 6.00 mm of
    // seat under it. The seat is thicker than B's own facing pass, so the column A leaves in the
    // opening is still material when setup B is planned — B has real work there, which is the
    // two-setup arrangement this test is about.
    run(
        s,
        "cam.job.create",
        json!({
            "stock": [80, 80, 28],
            "part_offset": [0.0, 0.0, 6.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "placements": [{}, {"flip": true}],
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 12.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
}

/// **A mouth the machined face carries is never planned as a pocket over its rim.**
///
/// The through list is filled by `blank_levels`, which walks every face *except* the one this setup
/// machines. A mouth drawn on that face therefore entered no list, and the plan cut it as an
/// ordinary pocket — one row on the widest mill plus a finishing pass on a smaller one, both priced
/// from the blank's top. On the E13g lid's carried side that row reached the part's own underside,
/// past the shop mill's flutes, so `cam.plan.accept` refused the plan outright; and with the
/// refusal waived the finishing pass rode the cutter round the mouth's rim, where the parted region
/// still carried material (t_ab3b255a).
///
/// A loop that `ThroughOpen::of` certifies — nothing of the part anywhere in its plan view — is
/// left to the through pass, which plans the mouth's own ring as a polygon marked `column`. Either
/// the side cuts that column or the row ahead emptied it and says so; what it must never do is
/// price a floorless pocket over the rim.
#[test]
fn a_mouth_on_the_machined_face_is_not_planned_as_a_pocket_over_its_rim() {
    let mut s = Session::default();
    // A mouth two cutter diameters wide: the widest mounted mill is Ø6.35, so an opening this
    // size is cleared as a *pocket*. A narrower one is drilled or bored instead, and those rows
    // read the flutes their own way.
    through_mouth_fixture(&mut s, 10.0);
    for setup in 0..2 {
        let plan = run(&mut s, "cam.plan", json!({"setup": setup, "auto_load": false}));
        eprintln!("MOUTH SETUP {setup} ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
        eprintln!("MOUTH SETUP {setup} skipped: {}", serde_json::to_string(&plan["skipped"]).expect("the skips serialise"));
        let ops = plan["ops"].as_array().expect("the rows");
        let floorless: Vec<&Value> = ops
            .iter()
            .filter(|o| o["reason"].as_str().is_some_and(|r| r.contains("with no floor of its own")))
            .collect();
        assert!(
            floorless.is_empty(),
            "setup {setup} plans no floorless pocket over a mouth a through row can take: {floorless:#?}"
        );
        // The mouth is accounted for: a column row of this setup's, or a skip naming the row that
        // emptied it. Silence would read as a hole nobody noticed.
        let opened = ops.iter().any(|o| o["reason"].as_str().is_some_and(|r| r.contains("hole right through the part")))
            || plan["skipped"].as_array().is_some_and(|sk| {
                sk.iter().any(|e| {
                    e["feature"].as_str().is_some_and(|f| f.contains("opening"))
                        && e["why"].as_str().is_some_and(|w| w.contains("already clear it"))
                })
            });
        assert!(opened, "setup {setup} accounts for the opening it owes: {plan:#?}");
    }
}

#[test]
fn a_through_opening_is_cut_through_from_both_sides_and_both_checks_are_clean() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 20, "body_name": "Plate"}));
    // The cleared face: a Ø50 recess 8 deep in the plate's top (z = 20). Its floor is an annulus
    // only if something pierces it, so the opening below sits off the recess's centre.
    run(
        &mut s,
        "solid.cylinder",
        json!({"base": [40, 40, 12], "radius": 25.0, "height": 20.0, "body_name": "Recess"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Recess"], "operation": "cut"}));
    // The opening: Ø10, straight through, at (55, 40) — inside the recess, but not under its centre.
    run(
        &mut s,
        "solid.cylinder",
        json!({"base": [55, 40, -1], "radius": 5.0, "height": 30.0, "body_name": "Bore"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // One flat cutter, Ø6.35: wide enough to enter the Ø10 opening, narrow enough for the recess.
    // A 28 mm blank for the 20 mm part, seated 6 mm up: 2.00 mm to face off the top and 6.00 mm of
    // seat under it. The seat is thicker than B's own facing pass, so the column A leaves in the
    // opening is still material when setup B is planned — B has real work there, which is the
    // two-setup arrangement this test is about.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [80, 80, 28],
            "part_offset": [0.0, 0.0, 6.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "placements": [{}, {"flip": true}],
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 12.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
    let mut plans = Vec::new();
    for setup in 0..2 {
        let plan = run(&mut s, "cam.plan", json!({"setup": setup, "auto_load": false}));
        eprintln!("SETUP {setup} ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
        eprintln!("SETUP {setup} skipped: {}", serde_json::to_string(&plan["skipped"]).expect("the skips serialise"));
        run(&mut s, "cam.plan.accept", json!({}));
        plans.push(plan);
    }

    // Setup A: the recess's mouth is one of its face's loops, and the row reaches the part's own
    // floor — 2.00 mm of facing over the blank plus the 8.00 mm the recess is deep.
    let recess: Vec<Value> = plans[0]["ops"]
        .as_array()
        .expect("the plan's rows")
        .iter()
        // **A row that names the mouth**, not one that merely reports its area: since t_67e2f95c a
        // level row is priced over the region accept will build (its through-mouths filled in, so
        // the Ø10 column's 78.5 mm² is in it), and its area is then the same π·625 as the Ø50
        // mouth's pocket. The mouth's own row is the one that names loop 2.
        .filter(|r| r["kind"] == "pocket" && r.get("region").is_some())
        .filter(|r| r["area"].as_f64().is_some_and(|a| (a - std::f64::consts::PI * 629.0).abs() < 25.0))
        .cloned()
        .collect();
    assert_eq!(recess.len(), 1, "setup a got one row for the Ø50 mouth: {recess:#?}");
    let depth = recess[0]["depth"].as_f64().expect("the row says how deep it is");
    assert!((9.9..=10.1).contains(&depth), "the recess is faced 2.00 mm plus its own 8.00 mm: {depth:.2} mm — {}", recess[0]);

    // **The bore's column, from this side.** Its mouth is on the recess's floor, which is not the
    // machined face, so no loop of A's face carries it and no pocket over it can be planned: the
    // only row that takes it is the through row, and it does — to the part's own underside, 22.00 mm
    // below the blank's top, plus the breakthrough.
    let column: Vec<Value> = plans[0]["ops"]
        .as_array()
        .expect("the plan's rows")
        .iter()
        .filter(|r| r["area"].as_f64().is_some_and(|a| (a - std::f64::consts::PI * 25.0).abs() < 1.0))
        .cloned()
        .collect();
    assert_eq!(column.len(), 1, "setup a plans exactly one row over the Ø10 column: {column:#?}");
    let col = &column[0];
    let col_depth = col["depth"].as_f64().expect("the row says how deep it is");
    assert!(col_depth >= 22.1, "the column is cleared past the part's own underside, 22.00 mm down: {col_depth:.2} mm — {col}");
    let col_note = format!("{}{}", col["reason"].as_str().unwrap_or_default(), col["advisory"].as_str().unwrap_or_default());
    assert!(
        col_note.contains("hole right through the part") && col_note.contains("underside at z = -"),
        "the row says what it is and names the part's own underside as its floor: {col_note}"
    );

    // **Setup B: the mouth is on its face, and there is nothing left to cut in it.** A cut the
    // column through from its side, so what still stands over the opening is the 6.00 mm seat B's
    // own facing pass takes off — and the plan says exactly that, naming the row, instead of sending
    // a second pass down a hole that is already open. Either answer is the same invariant: the
    // column is gone before B finishes, and B's rows leave nothing standing in it.
    let b_opening: Vec<Value> = plans[1]["ops"]
        .as_array()
        .expect("the plan's rows")
        .iter()
        .filter(|r| (r["kind"] == "bore" || r["kind"] == "pocket") && r["area"].as_f64().is_some_and(|a| (a - std::f64::consts::PI * 25.0).abs() < 1.0))
        .cloned()
        .collect();
    if b_opening.is_empty() {
        let why = plans[1]["skipped"]
            .as_array()
            .expect("the skips")
            .iter()
            .find(|s| s["feature"].as_str().unwrap_or_default().contains("opening"))
            .map(|s| s["why"].as_str().unwrap_or_default().to_string())
            .unwrap_or_default();
        assert!(
            why.contains("already clear it") && why.contains("b-plan-1-face"),
            "setup b either cuts the opening or names the row that leaves nothing for it: {why}"
        );
    } else {
        assert_eq!(b_opening.len(), 1, "side B got one row for the Ø10 opening: {b_opening:#?}");
        let row = &b_opening[0];
        let depth = row["depth"].as_f64().expect("the row says how deep it is");
        assert!(depth >= 3.0, "the row reaches through the material setup A left over the mouth: {depth:.2} mm — {row}");
        let note = format!("{}{}", row["advisory"].as_str().unwrap_or_default(), row["reason"].as_str().unwrap_or_default());
        assert!(
            note.contains("setup a") && note.contains("the surface at z = "),
            "the row says whose material it is cutting and where it stood: {note}"
        );
    }

    // Neither setup gouges the part, and neither is charged for a column standing in the bore: a
    // hole right through the part is cut from both sides, so the `missed_material` a two-setup
    // ledger cannot excuse — the 25.00 mm column class — has nothing left to report.
    let a = run(&mut s, "cam.verify", json!({"setup": "a"}));
    assert_eq!(a["checked"]["gouge_cells"].as_u64(), Some(0), "setup a gouges nothing: {a:#}");
    let a_fails: Vec<&Value> = a["findings"].as_array().expect("findings").iter().filter(|f| f["severity"] == "failure").collect();
    let standing_in_holes: Vec<&&Value> = a_fails
        .iter()
        .filter(|f| f["kind"] == "missed_material" && f["into_mm"].as_f64().unwrap_or(0.0) >= 20.0)
        .collect();
    assert!(
        standing_in_holes.is_empty(),
        "setup a leaves no column of blank standing in a hole through the part: {standing_in_holes:#?}"
    );
    assert!(
        a_fails.iter().all(|f| f["kind"] == "missed_material"),
        "setup a's own shortfall, if any, is material it was never given a row for: {a_fails:#?}"
    );
    let b = run(&mut s, "cam.verify", json!({"setup": "b"}));
    assert_eq!(b["checked"]["gouge_cells"].as_u64(), Some(0), "setup b gouges nothing: {b:#}");
    assert_eq!(b["verdict"], "OK", "setup b's check is clean: {b:#}");

    // **And the whole job is the two sides, not a frame confusion.** Checked as one program, side
    // B's cuts were read against side A's map and every one of them was a phantom gouge; now each
    // side is judged in its own frame and the failures are the sides' own. The opening is open —
    // no wafer stands between the sides' removals — so the two-sided check adds nothing.
    let whole = run(&mut s, "cam.verify", json!({}));
    assert_eq!(
        whole["checked"]["gouge_cells"].as_u64(),
        Some(0),
        "a two-sided check manufactures no gouge out of the other side's frame: {whole:#}"
    );
    assert!(
        !whole["findings"].as_array().is_some_and(|fs| fs.iter().any(|f| f["kind"] == "wafer")),
        "the sides' cuts meet in the opening, so no wafer stands between them: {whole:#}"
    );
    let whole_fails = whole["findings"].as_array().expect("findings").iter().filter(|f| f["severity"] == "failure").count();
    let side_fails = a["findings"].as_array().expect("findings").iter().filter(|f| f["severity"] == "failure").count()
        + b["findings"].as_array().expect("findings").iter().filter(|f| f["severity"] == "failure").count();
    assert_eq!(
        whole_fails, side_fails,
        "the whole job's failures are exactly the two sides' own — no more, no fewer: {whole:#}"
    );
}

/// **No row is offered on a cutter whose flutes stop above the row's floor.**
///
/// `cam.plan.accept` holds every row it takes to the depth below the top of the blank and refuses a
/// wall cut past the cutter's flutes (`cam::plan::flute_depth_refusal`), and `cam.plan` already held
/// a row *priced* from geometry to that same ruler — but the measured arm of the chooser measured no
/// depth at all, because `measure` builds the motion and never asks how far down the flutes are. On
/// the E13g lid's carried side that offered a full pocket at the part's own underside on the Ø12.7
/// shop mill, and `cam.plan.accept` threw the whole plan back, leaving the side unplannable
/// (t_ab3b255a). The rule is the acceptance path's rule, made once, before either arm: a wall cut
/// deeper than the cutter's flutes is refused where the row is chosen, so the loop falls through to
/// the next cutter — or past the end of the rack, where the skip says which depth it cannot reach.
///
/// The recess here is three plate-heights deep with one cutter in the rack, so there is nothing to
/// fall through to: the row has to disappear into `skipped`, naming the depth and the flute. A
/// planner that offered it would be proposing what its own acceptance refuses.
#[test]
fn no_row_is_offered_on_a_cutter_whose_flutes_stop_above_its_floor() {
    let mut s = Session::default();
    deep_mouth_fixture(&mut s);
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    eprintln!("FLUTE PLAN ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
    eprintln!("FLUTE PLAN skipped: {}", serde_json::to_string(&plan["skipped"]).expect("the skips serialise"));
    let ops = plan["ops"].as_array().expect("the rows");
    // The flute lengths are the job's own numbers — `cam.job` answers the rack as the document
    // holds it — not something the plan reply repeats.
    let view = run(&mut s, "cam.job", json!({}));
    let rack: Vec<Value> = view["job"]["tools"].as_array().cloned().unwrap_or_default();
    let flute_of = |tool: i64| -> Option<f64> {
        rack.iter().find(|t| t["number"].as_i64() == Some(tool)).and_then(|t| t["flute_length"].as_f64())
    };
    assert!(!rack.is_empty(), "the job states the rack it planned on: {view:#?}");
    // A wall cut is never proposed past its cutter's flutes. A column row is the one exception —
    // the mouth's own void stands round the cutter body, which is what the acceptance path forgives.
    for op in ops {
        if op["kind"] != "pocket" {
            continue;
        }
        if op["reason"].as_str().is_some_and(|r| r.contains("right through the part")) {
            continue;
        }
        let Some(tool) = op["tool"].as_i64() else { continue };
        let Some(flute) = flute_of(tool) else { continue };
        let Some(depth) = op["depth"].as_f64() else { continue };
        assert!(depth <= flute, "`{}` cuts to {depth:.2} mm on a cutter with {flute:.2} mm of flute: {op}", op["id"]);
    }
    // And with no cutter that reaches, the deep pocket is named rather than offered.
    let refused = plan["skipped"].as_array().cloned().unwrap_or_default();
    let named: Vec<&Value> = refused.iter().filter(|e| e["why"].as_str().is_some_and(|w| w.contains("mm flute"))).collect();
    assert!(!named.is_empty(), "the pocket past the only mill's flutes is named, not offered: {refused:#?}");
    let deepest = rack.iter().filter_map(|t| t["flute_length"].as_f64()).fold(f64::MIN, f64::max);
    let offered_deep: Vec<&Value> = ops
        .iter()
        .filter(|o| o["kind"] == "pocket")
        .filter(|o| !o["reason"].as_str().is_some_and(|r| r.contains("right through the part")))
        .filter(|o| o["depth"].as_f64().is_some_and(|d| d > deepest))
        .collect();
    assert!(offered_deep.is_empty(), "nothing is offered below the deepest flute in the rack: {offered_deep:#?}");
}

/// **A mouth whose column holds a wall is cut as a column from neither side.**
///
/// The pinned E13g lid carries a Ø32 spigot standing on a shelf with a Ø26.6 bore down its middle,
/// and the shelf's face is an **annulus**: its inner loop is the spigot's own footprint. Every probe
/// a mouth was certified with — the centre, then two rings at 0.35 r and 0.70 r of the loop's own
/// radius — lands inside the bore, so the 2.70 mm of spigot wall between the bore and the loop read
/// as "nothing here" and a column row was planned over the wall from *both* setups: 25 414 gouges
/// charged to the second setup's program, and the spigot's own ring cut away on the first
/// (t_2d55ef2f).
///
/// This is that shape reduced to one part. A Ø44 tube stands the full 24 mm with a Ø70 flange band
/// round its middle, and a Ø32 bore runs down the tube's axis — so the flange's top face is an
/// annulus whose **inner loop is the tube's own skirt**, and the bore is wide enough (0.873 of the
/// loop's radius, against 0.875 on the lid) that every probe lands in air inside it. The part is
/// symmetric, so **both setups meet the same two loops from opposite sides**.
///
/// What is pinned is the rule the plan now follows: a loop is a through-opening only when nothing of
/// the part projects inside it. The probes still take the first refusal — a pocket floor under the
/// centre is the common case — but they no longer certify a mouth on their own. (Before the rule,
/// the flange's own loop drew a `through` row here on each side: `cam.verify` gouged the skirt.)
#[test]
fn a_mouth_whose_column_holds_a_wall_is_cut_as_a_column_from_neither_side() {
    let mut s = Session::default();
    // A spool. Built from primitives that *overlap*, not from a cut whose middle is put back: a fuse
    // of two solids that only touch face to face is a coincidence of surfaces, and the kernel splits
    // it — which leaves a part that is not the one the test describes.
    run(&mut s, "solid.cylinder", json!({"base": [40, 40, 0], "radius": 22.0, "height": 24.0, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"base": [40, 40, 8], "radius": 35.0, "height": 8.0, "body_name": "Flange", "operation": "join", "targets": ["Plate"]}),
    );
    // The bore: Ø32 straight down the tube's axis, through the part.
    run(
        &mut s,
        "solid.cylinder",
        json!({"base": [40, 40, -1], "radius": 16.0, "height": 26.0, "body_name": "Bore", "operation": "cut", "targets": ["Plate"]}),
    );
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    // A 28 mm blank for the 24 mm part, seated 2 mm up: 2.00 mm to face off each side. One Ø6.35
    // flat mill — it fits the Ø32 bore and the 6.00 mm skirt alike.
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [80, 80, 28],
            "part_offset": [0.0, 0.0, 2.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "placements": [{}, {"flip": true}],
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 30.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
    // Ø44 over the tube's skirt: the loop that was mistaken for an opening — its 6.00 mm of skirt
    // would be cut away with it. Nothing else in this plan has that footprint, so a row of that size
    // means the loop was taken as a mouth again.
    let skirt = std::f64::consts::PI * 22.0 * 22.0;
    for setup in 0..2 {
        // This spool is not the operator's job: its release cut carries no holding tabs, so once
        // side A has cut round the part it hangs on the cut's own 0.2 mm skin, and
        // `cam.plan.accept` refuses a later row that cuts it (t_826d6498). The mouth geometry this
        // test is about does not depend on the hold, so the fixture declares the hold it really
        // has — the skin — rather than pretending the part is tabbed.
        let params = if setup == 1 {
            json!({"setup": setup, "auto_load": false, "hold": {"min_bridge_mm": 0.1}})
        } else {
            json!({"setup": setup, "auto_load": false})
        };
        let plan = run(&mut s, "cam.plan", params);
        eprintln!("SETUP {setup} ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
        let rows: Vec<Value> = plan["ops"].as_array().expect("the plan's rows").clone();
        assert!(rows.len() >= 2, "setup {setup} plans the part it sees: {rows:#?}");
        let over_the_skirt: Vec<&Value> = rows
            .iter()
            .filter(|r| r["area"].as_f64().is_some_and(|a| (a - skirt).abs() < 30.0))
            .collect();
        assert!(
            over_the_skirt.is_empty(),
            "setup {setup} cuts no column over the Ø44 loop: the tube's own skirt stands in it — {over_the_skirt:#?}"
        );
        let taken = run(&mut s, "cam.plan.accept", json!({}));
        assert!(taken["remaining"].as_array().is_some_and(Vec::is_empty), "setup {setup} is one accept takes: {taken}");
    }
    for side in ["a", "b"] {
        let check = run(&mut s, "cam.verify", json!({"setup": side}));
        assert_eq!(check["checked"]["gouge_cells"].as_u64(), Some(0), "setup {side} cuts nothing out of the part: {check:#}");
    }
}

// ---------------------------------------------------------------------------
// The hold: is the part still attached after every row?
// ---------------------------------------------------------------------------

/// **An E13g-shaped twin-sided fixture**, in the shop's own terms: an 80 × 80 × 20 plate with a Ø50
/// recess 8 mm deep in its top and a Ø10 opening through the middle of that recess, planned on both
/// sides of a flipped blank with one Ø6.35 mill. Its only dissimilarity from the operator's lid is
/// the absence of hand-cut tabs — which is the point: the plan has to leave it held on its own.
fn twin_sided_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 20, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"base": [40, 40, 12], "radius": 25.0, "height": 20.0, "body_name": "Recess"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Recess"], "operation": "cut"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"base": [55, 40, -1], "radius": 5.0, "height": 30.0, "body_name": "Bore"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [176, 176, 44],
            "part_offset": [48.0, 48.0, 23.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "placements": [{}, {"flip": true}],
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 30.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
    s
}

/// The hold view's rows, as `(operation, connected, bridge, held)`.
fn hold_rows(plan: &Value) -> Vec<(String, bool, f64, bool)> {
    plan["hold"]["rows"]
        .as_array()
        .unwrap_or_else(|| panic!("the plan carries a holding pass: {plan}"))
        .iter()
        .map(|r| {
            (
                r["operation"].as_str().unwrap_or_default().to_string(),
                r["connected"].as_bool().unwrap_or(false),
                r["bridge_mm"].as_f64().unwrap_or(-1.0),
                r["held"].as_bool().unwrap_or(false),
            )
        })
        .collect()
}

/// **The plan holds the part, on both sides, and says what held it after every row.**
///
/// This is the operator's report as an acceptance: a twin-sided part whose only difference from his
/// is that nobody cut tabs by hand. Every row is followed by a reading of what the part hangs by,
/// and the release cut's own tabs are credited where the program leaves them — not where the plan
/// wishes they were.
#[test]
fn a_twin_sided_plate_is_held_after_every_row_and_the_plan_says_so() {
    let mut s = twin_sided_plate();
    for setup in 0..2u8 {
        let plan = run(&mut s, "cam.plan", json!({"setup": setup, "auto_load": false}));
        eprintln!("SETUP {setup} hold: {}", serde_json::to_string(&plan["hold"]).expect("hold serialises"));
        let ids: Vec<String> = plan["ops"].as_array().expect("rows").iter().filter_map(|r| r["id"].as_str().map(str::to_string)).collect();
        let rows = hold_rows(&plan);
        assert_eq!(
            rows.iter().map(|r| r.0.clone()).collect::<Vec<_>>(),
            ids,
            "there is a reading after every row, in run order: {plan}"
        );
        assert!(plan["hold"]["rows"].as_array().is_some_and(|r| !r.is_empty()), "side {setup} has rows: {plan}");
        assert_eq!(
            plan["hold"]["status"], "held",
            "side {setup} leaves the part held with the plan's own tabs: {}",
            plan["hold"]["words"]
        );
        run(&mut s, "cam.plan.accept", json!({}));
    }
    // The two programs are the same plate cut twice, so both sides' sheets list their own tabs and
    // the check that judges the programs sees nothing released.
    for setup in ["a", "b"] {
        let v = run(&mut s, "cam.verify", json!({"setup": setup}));
        assert_eq!(v["checked"]["gouge_cells"].as_u64(), Some(0), "setup {setup} gouges nothing: {v:#}");
    }
}

/// **A level row accept builds is the row the plan measured** — same region, same placed area.
///
/// A level row names its `face` and no `region`, so the region the operator reads is the one the
/// plan derived; `cam.plan.accept` derives it again from the same face **and the block the plan
/// started on**. On this fixture the two disagreed by 78.54 mm² — exactly one Ø10 mouth: the level
/// floor's subtracted polygon is 1884.95 mm² while the cleared region (the mouth filled in, which
/// is the ground the pocket really sweeps) is 1963.48 mm², and the plan reported one number while
/// accept built the other. The accept path also used to start every setup on a fresh blank rather
/// than the carried block and the rows the setup already holds, which is the same seam: a side-B
/// row was measured on the block setup A left and built on solid blank where that material stood
/// (t_67e2f95c). Both sides are checked, because only the second is measured on a carried stock.
#[test]
fn a_level_rows_accept_builds_the_region_the_plan_measured_it_on() {
    let mut s = twin_sided_plate();
    // **Both sides**, because a carried setup's rows are measured against the block the flip leaves
    // and accept used to build them on a fresh blank.
    for setup in 0..2u8 {
        let plan = run(&mut s, "cam.plan", json!({"setup": setup, "auto_load": false}));
        eprintln!("TWIN setup {setup} levels: {}", serde_json::to_string(&plan["levels"]).expect("levels"));
        let levels: Vec<Value> = plan["ops"]
            .as_array()
            .expect("the plan holds rows")
            .iter()
            .filter(|o| o["kind"] == "pocket" && o.get("face").is_some_and(|f| f.is_u64()))
            .cloned()
            .collect();
        for row in &levels {
            eprintln!("TWIN setup {setup} level row: {}", serde_json::to_string(row).expect("row"));
            assert!(row.get("region").is_none(), "a level names no region: {row}");
        }
        run(&mut s, "cam.plan.accept", json!({}));
        let job = s.cam.as_ref().expect("the job is in the session");
        for row in &levels {
            let id = row["id"].as_str().expect("an id");
            let placed = &job.placement.get(id).unwrap_or_else(|| panic!("`{id}` is not in the job")).region.area;
            let claimed = row["area"].as_f64().expect("the proposal's area");
            assert!(
                (placed - claimed).abs() < 0.05,
                "accept built `{id}` (setup {setup}) over {placed:.3} mm² while the plan measured {claimed:.3} mm² — \
                 the program is not the row the operator read"
            );
        }
        eprintln!("TWIN setup {setup}: {} level row(s) checked", levels.len());
    }
}

/// **A hold this job cannot possibly have is reported, not quietly planned.**
///
/// The operator's own number: the lid was held by *under a millimetre* of wood for fifty minutes.
/// Here the job itself declares a floor no cutter can leave — a hold 60 mm thick on a blank 44 mm
/// tall — which is the "impossible configuration" the plan has to refuse to quietly proceed with:
/// every row after the first is cutting a part the plan cannot say is attached.
#[test]
fn a_declared_hold_this_job_cannot_meet_is_reported_by_the_plan() {
    let mut s = twin_sided_plate();
    let request = json!({
        "setup": 0,
        "auto_load": false,
        "hold": {"min_bridge_mm": 60.0},
        "outline": {"tabs": {"count": 4, "width": 0.4, "height": 1.5}}
    });
    let plan = run(&mut s, "cam.plan", request);
    eprintln!("IMPOSSIBLE hold: {}", serde_json::to_string(&plan["hold"]).expect("hold serialises"));
    assert_eq!(plan["hold"]["status"], "cannot hold", "the plan says the part is not held: {plan:#}");
    let rows = hold_rows(&plan);
    assert!(
        rows.iter().all(|(_, _, _, held)| !*held),
        "every row is under the declared floor, so every row is marked: {rows:#?}"
    );
    let first = plan["ops"].as_array().and_then(|o| o.first()).map(|o| o["id"].clone()).unwrap_or(Value::Null);
    assert_eq!(
        plan["hold"]["first_unheld"], first,
        "the first row already cannot meet it, and the plan names it: {plan:#}"
    );
    assert!(
        plan["warnings"].as_array().is_some_and(|w| w.iter().any(|w| w.as_str().unwrap_or_default().contains("lets the part go"))),
        "the warning is on the plan an operator reads: {plan:#}"
    );
    assert!(
        plan["hold"]["words"].as_str().unwrap_or_default().contains("60.00 mm"),
        "the words carry the floor it failed: {}",
        plan["hold"]["words"]
    );

    // And the declaration is the job's, not a constant: the same plan with no floor declared holds
    // the part, so the refusal above is the operator's number speaking and not a hard-wired one.
    let same = run(&mut s, "cam.plan", json!({"setup": 0, "auto_load": false}));
    assert_eq!(same["hold"]["status"], "held", "undeclared, the same rows hold: {same:#}");
}

/// **The setup sheet lists every tab it kept, with what removes it** — and the program posts them.
#[test]
fn the_setup_sheet_lists_every_tab_the_program_leaves_and_what_removes_it() {
    let mut s = twin_sided_plate();
    let plan = run(&mut s, "cam.plan", json!({"setup": 0, "auto_load": false, "outline": {"tabs": {"count": 3, "width": 8.0, "height": 2.0}}}));
    let held = plan["hold"]["status"].as_str().unwrap_or_default().to_string();
    eprintln!("SHEET CASE hold: {held} — {}", plan["hold"]["words"]);
    run(&mut s, "cam.plan.accept", json!({}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    eprintln!("SHEET TAB BLOCK:\n{text}");
    assert!(text.contains("HOLDING TABS"), "the page has its own tab block: {text}");
    for n in 1..=3 {
        assert!(text.contains(&format!("  {n}/3")), "tab {n} of 3 is listed: {text}");
    }
    assert!(text.contains("8.0 mm wide along the wall"), "the width is the job's: {text}");
    assert!(text.contains("2.00 mm thick"), "the thickness is the job's: {text}");
    assert!(text.contains("cut it free by hand"), "the page says what removes it: {text}");
    // The geometry is in the program as well as on the page: the post lifts across each tab, so the
    // posted file carries the tab's own Z.
    let dir = scratch("t37-tabs-post");
    let path = dir.join("job.nc");
    run(&mut s, "cam.gcode.export", json!({"setup": "a", "path": path.to_string_lossy(), "preview": false, "force": true}));
    let program = std::fs::read_to_string(&path).expect("the program posts");
    let tab_z = sheet["tabs"]
        .as_array()
        .or_else(|| sheet["sheet"]["tabs"].as_array())
        .and_then(|t| t.first())
        .and_then(|t| t["top_z"].as_f64())
        .expect("the sheet lists the tab's own top");
    assert!(
        program.contains(&format!("Z{:.3}", tab_z)) || program.contains(&format!("Z{:.2}", tab_z)),
        "the tab's ceiling (Z {tab_z:.3}) is in the posted program: {}",
        program.lines().filter(|l| l.contains("Z") && l.contains("-")).take(5).collect::<Vec<_>>().join(" | ")
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// **A row the plan measured as letting the part go is refused by `cam.plan.accept`, by name.**
///
/// The plan always said it — `hold.first_unheld` names the row and its warning says every row after
/// it cuts a part that is no longer attached to the blank — and then acceptance took all of them
/// and put them in the program the operator posts. That was the cover lid's side B (t_826d6498):
/// twelve rows accepted with a 0.00 mm bridge between the part and the blank. A warning an operator
/// can click past is not a safety check, so the accepting call is what refuses now — with the
/// numbers, before anything of the plan joins the job or the rack.
#[test]
fn a_row_that_lets_the_part_go_is_refused_at_acceptance_by_name() {
    let mut s = twin_sided_plate();
    // A floor this job cannot possibly hold: the blank is 44 mm tall and the recess leaves the part
    // standing on a rim of it, so no row leaves a 60 mm bridge.
    let plan = run(&mut s, "cam.plan", json!({"setup": 0, "auto_load": false, "hold": {"min_bridge_mm": 60.0}}));
    assert_eq!(plan["hold"]["status"], "cannot hold", "the plan reports it: {}", plan["hold"]["words"]);
    let releasing = plan["hold"]["first_unheld"].as_str().expect("the plan names the row").to_string();
    let bridge = plan["hold"]["rows"]
        .as_array()
        .expect("rows")
        .iter()
        .find(|r| r["operation"].as_str() == Some(&releasing))
        .and_then(|r| r["bridge_mm"].as_f64())
        .expect("the releasing row carries its bridge");
    let before = s.cam.as_ref().map_or(0, |job| job.operations.len());
    let why = error(&mut s, "cam.plan.accept", json!({}));
    eprintln!("ACCEPT REFUSAL: {why}");
    assert!(why.contains(&format!("`{releasing}`")), "the refusal names the row that lets the part go: {why}");
    assert!(why.contains("lets the part go"), "in the plan's own words: {why}");
    assert!(
        why.contains(&format!("{bridge:.2} mm")),
        "with the bridge the plan measured ({bridge:.2} mm): {why}"
    );
    assert!(why.contains("60.00 mm"), "and the floor it fell under: {why}");
    assert!(why.contains("Nothing was accepted"), "and that nothing was taken: {why}");
    // Nothing of the plan joined the job: a refusal that half-accepted would be worse than none.
    let after = s.cam.as_ref().map_or(0, |job| job.operations.len());
    assert_eq!(after, before, "no operation was added by the refused accept");
}

/// **The carry keeps the tabs the previous side left standing.**
///
/// The defect that made every side-B row of the cover lid look like a release (t_826d6498): the plan
/// credited side A's tabs (`take_target` bridges them), then the block handed to side B was cut by
/// `take_material`'s plain contour arm, which takes the whole kerf to its depth and cuts straight
/// across the tabs. Side B was therefore planned against a block whose part hung by the 0.20 mm skin
/// alone: its first row read a 0.20 mm bridge against a 1.20 mm rule, and the whole flip was refused
/// as cutting a part nothing held. The carry now advances the model with the release row's own
/// posted moves, so the tabs the program lifts across are the tabs the next setup inherits.
#[test]
fn the_carry_keeps_the_tabs_the_side_before_left_standing() {
    // A 40 x 40 part in an 80 x 80 x 16 blank: the release cut round it really does separate it, so
    // what is left holding it is exactly the skin and the tabs — the cover lid's shape in miniature,
    // and unlike `twin_sided_plate` there is no full-thickness rim for the reading to sneak round.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 12, "body_name": "Lid"}));
    s.selection = vec![crate::Sel::Body { name: "Lid".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [80.0, 80.0, 16.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 2.0, "stepover": 2.0,
            "placements": [{}, {"flip": true}],
            "tools": [{
                "number": 1, "diameter": 3.175, "shank": 3.175,
                "flute_length": 20.0, "overall_length": 60.0, "flutes": 1, "rpm": 12000.0
            }]
        }),
    );
    let plan = run(
        &mut s,
        "cam.plan",
        json!({"setup": 0, "auto_load": false, "outline": {"tabs": {"count": 4, "width": 6.0, "height": 1.5}, "skin_mm": 0.2}}),
    );
    eprintln!("PEDESTAL SIDE A: {}", plan["hold"]["words"]);
    assert_eq!(plan["hold"]["status"], "held", "side a holds on its own tabs: {}", plan["hold"]["words"]);
    let declared = crate::cmd::cam_hold::Limits::default();
    let contour_bridge = plan["hold"]["rows"]
        .as_array()
        .and_then(|r| r.iter().find(|r| r["operation"].as_str().is_some_and(|o| o.ends_with("contour"))))
        .and_then(|r| r["bridge_mm"].as_f64())
        .expect("the release row has a reading");
    assert!(
        contour_bridge + 1e-9 >= declared.min_bridge_mm,
        "the release cut leaves a hold the job's own rule accepts: {contrast:.2} mm",
        contrast = contour_bridge
    );
    run(&mut s, "cam.plan.accept", json!({}));
    let job = s.cam.clone().expect("the job holds side a");
    let carried = crate::cmd::cam::start_stock(&s, &job, 1, "test:carry").expect("the flip carries a stock");
    // The part is the 40 x 40 body in the middle of the blank.
    let footprint = |x: f64, y: f64| x.abs() < 20.0 && y.abs() < 20.0;
    let reading = crate::cmd::cam_hold::read(&carried, &footprint, 1.0, declared);
    eprintln!("CARRIED HOLD: {:.2} mm / {:.1} mm² — {}", reading.width_mm, reading.area_mm2, reading.words);
    assert!(
        reading.held(declared),
        "the block side B receives is held by the tabs side A left: {:.2} mm — {}",
        reading.width_mm,
        reading.words
    );
    assert!(
        reading.width_mm > 1.0,
        "not by the 0.20 mm skin alone, which is what the plain contour arm cut it down to: {:.2} mm",
        reading.width_mm
    );
    // **And the flip planned on that block holds through every row**, which is the whole card: with
    // the tabs erased, `cam.plan` reported every side-B row as a release and the accept gate now
    // refuses them; with them carried, side B plans and is accepted as the second program it is.
    let b = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    eprintln!("PEDESTAL SIDE B: {}", b["hold"]["words"]);
    assert!(
        b["hold"]["status"] == "held" || b["hold"]["status"] == "released at the end",
        "side b holds on the block side a left — a part still attached, or released by its own last row: {}",
        b["hold"]["words"]
    );
    let rows = b["hold"]["rows"].as_array().expect("rows");
    let end = rows.len().saturating_sub(1);
    for (k, row) in rows.iter().enumerate() {
        if k == end {
            continue;
        }
        assert_eq!(row["held"], true, "every side-b row before its own release leaves the part held: {row}");
        let bridge = row["bridge_mm"].as_f64().unwrap_or(0.0);
        assert!(
            bridge + 1e-9 >= declared.min_bridge_mm,
            "row `{}` bridges {bridge:.2} mm against the {:.2} mm rule",
            row["operation"].as_str().unwrap_or("?"),
            declared.min_bridge_mm
        );
    }
    run(&mut s, "cam.plan.accept", json!({}));
    let job = s.cam.clone().expect("side b is in the job");
    let setups: BTreeSet<u8> = job.setup.operations.iter().map(|o| o.setup).collect();
    assert!(setups.contains(&0) && setups.contains(&1), "both programs are in the job: {setups:?}");
}

/// **The setup sheet says which program lets the part go, and which one carries the tabs.**
///
/// Neither page said it alone: side A's page lists A's tabs, side B's page lists B's tools, and the
/// operator is left to infer that the block may only be turned over once A has run. The statement is
/// on both pages, in the reply's `release` and in the printed text and HTML alike.
#[test]
fn the_setup_sheet_says_which_program_releases_the_part_and_which_carries_the_tabs() {
    let mut s = twin_sided_plate();
    for setup in 0..2u8 {
        run(&mut s, "cam.plan", json!({"setup": setup, "auto_load": false, "outline": {"tabs": {"count": 4, "width": 6.0, "height": 1.5}}}));
        run(&mut s, "cam.plan.accept", json!({}));
    }
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let release = if sheet["sheet"]["release"].is_null() { sheet["release"].clone() } else { sheet["sheet"]["release"].clone() };
    eprintln!("RELEASE VERSION: {release}");
    assert_eq!(release["setup"], "b", "the last program's cut is the one that runs last: {release}");
    let words = release["words"].as_str().unwrap_or_default().to_string();
    assert!(words.contains("program B"), "it names the side that cuts last: {words}");
    assert!(words.contains("program A"), "and the side whose tabs hold the part until then: {words}");
    assert!(words.contains("turned over only when it is finished"), "and the order they run in: {words}");
    let sides = release["sides"].as_array().cloned().unwrap_or_default();
    assert!(sides.len() >= 2, "one line per side that cuts the profile: {release}");
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    eprintln!("RELEASE BLOCK:\n{text}");
    assert!(text.contains("RELEASE  (which program lets the part go"), "the text page has the block: {text}");
    assert!(text.contains("program B"), "with the release side named: {text}");
    // The printable page carries it too — the one the operator walks to the machine with.
    let dir = scratch("t826d6498-release-html");
    let path = dir.join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({"path": path.to_string_lossy()}));
    let html = std::fs::read_to_string(&path).expect("the page is written");
    assert!(html.contains("Release · which program lets the part go"), "the HTML has the heading: {}", html.len());
    assert!(html.contains("turned over only when it is finished"), "and the sentence: {html:.0}");
    let _ = std::fs::remove_dir_all(&dir);
}


/// **A pocket whose corner is tighter than the cutter is named, in millimetres and in the cutter.**
///
/// The operator's report that started this is spires standing in ground an operation said it had
/// cleared. A square-cornered pocket cut with a round cutter is the smallest fixture that can leave
/// one: the four corners are a full pocket depth of stock no pass with that radius can enter. The
/// plan had no accounting for it in height — only `level_finish_row`'s squares of millimetres — so
/// the row now measures its own coverage (`cam_coverage`) and says, in the plan and on the sheet,
/// how high the material stands, how wide the place is, and which cutter would take it.
#[test]
fn a_plan_names_the_corner_its_cutter_cannot_square_in_millimetres() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 80, "height": 20, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 6, "corner": [20, 20, 14], "body_name": "Cavity"}));
    run(&mut s, "solid.combine", json!({"target": "Block", "tools": ["Cavity"], "operation": "cut"}));
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Block", "index": top},
            "tools": [{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "flute_length": 25.0,
                       "rpm": 12000.0, "feed": 780.0, "plunge": 161.772, "stepdown": 2.914, "stepover": 2.072}],
            "material": "Softwood"
        }),
    );

    let plan = run(&mut s, "cam.plan", json!({}));
    // The promise is stated on the plan itself, in millimetres, once.
    assert_eq!(
        plan["residual_tolerance_mm"].as_f64(),
        Some(crate::cmd::cam_coverage::RESIDUAL_TOL_MM),
        "the plan states the residual height it promises: {plan}"
    );
    let rows = plan["ops"].as_array().expect("the plan's rows");
    let pocket = rows
        .iter()
        .find(|r| r["kind"] == "pocket" && r["coverage"].is_object())
        .unwrap_or_else(|| panic!("no measured pocket row in {plan}"));
    let cover = &pocket["coverage"];
    assert_eq!(cover["tolerance_mm"].as_f64(), Some(crate::cmd::cam_coverage::RESIDUAL_TOL_MM), "{cover}");
    assert!(cover["claimed_mm2"].as_f64().unwrap_or(0.0) > 100.0, "{cover}");
    // Judged at the plan map's own cell - the resolution the claim was drawn at - and re-read at the
    // audit's finer cell, both in the record: a corner is named by where no disc can go, not by how
    // coarse or fine the ruler is, and the finer reading is still published beside the map's.
    assert!(cover["cell_mm"].as_f64().unwrap_or(0.0) > 0.0, "the reading is at the plan map's cell: {cover}");
    assert!(
        cover["fine_cell_mm"].as_f64().unwrap_or(1.0) <= cover["cell_mm"].as_f64().unwrap_or(0.0),
        "the finer read is the finer of the two: {cover}"
    );
    assert!(cover["fine_cell_mm"].as_f64().unwrap_or(0.0) > 0.0, "and it is in the record: {cover}");
    let places = cover["places"].as_array().expect("the places");
    assert!(!places.is_empty(), "a square pocket leaves its corners to a round cutter: {cover}");
    let fillet = places
        .iter()
        .find(|p| p["cause"] == "fillet")
        .unwrap_or_else(|| panic!("no fillet place: {cover}"));
    // The three numbers the card asks for: how high it stands, how wide it is, and the tool.
    assert!(fillet["stand_mm"].as_f64().unwrap_or(0.0) >= 5.9, "the corner stands the pocket's depth: {fillet}");
    assert!(fillet["width_mm"].as_f64().unwrap_or(0.0) > 0.0, "the place is measured across: {fillet}");
    let fix = fillet["fix"].as_str().unwrap_or_default();
    assert!(fix.contains("Ø3.17"), "the plan names the cutter that cannot square it: {fix}");
    assert!(fix.contains("mm"), "{fix}");
    // And the row's own sentence carries the height, not only an area.
    let advisory = pocket["advisory"].as_str().unwrap_or_default();
    assert!(advisory.contains("mm"), "the row says how high: {advisory}");
    assert!(advisory.contains("corner"), "and names the place: {advisory}");

    // The page says the same thing: the promise, in millimetres, and no weaker than the plan's.
    run(&mut s, "cam.plan.accept", json!({}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let text = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    assert!(
        text.contains(&format!("no ridge taller than {:.2} mm", crate::cmd::cam_coverage::RESIDUAL_TOL_MM)),
        "the sheet states the residual height it promises:\n{text}"
    );
}

/// **A stepover the plan filled in is fitted to the cutter, not inherited from the rack row.**
///
/// `Settings`' own default step is 2.00 mm — right for a Ø6 mill and a full-width slot on a Ø2 one.
/// A job that states no stepover used to carry that default straight onto a small cutter, which is
/// the "stepover wider than the cutter" the operator was cutting round; the planner now takes the
/// fitted step for the tip and clamps to it, so the row that is posted and the row that is priced
/// agree with the cutter in the spindle.
#[test]
fn a_stepover_the_plan_fills_in_is_fitted_to_the_cutter_and_not_inherited() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 12, "body_name": "Block"}));
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("a top face");
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Block", "index": top},
            "tools": [{"number": 1, "diameter": 2.0, "shank": 3.175, "flutes": 1, "flute_length": 20.0,
                       "rpm": 14000.0, "feed": 650.0, "plunge": 160.0, "stepdown": 2.0}],
            "material": "Softwood"
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({}));
    let rows = plan["ops"].as_array().expect("rows");
    let cut = rows.first().unwrap_or_else(|| panic!("no rows: {plan}"));
    let step = cut["stepover"].as_f64().expect("the row states its step");
    // A flat cutter sweeps its own band; the fitted step is the diameter less a margin, and it is
    // strictly under the 2.00 mm the rack row asked for on a Ø2 cutter.
    assert!(step <= 2.0 * 0.951 + 1e-9, "the step is fitted to the Ø2 cutter, not inherited: {step}");
    assert!(step > 1.5, "and it is the widest step that still overlaps: {step}");
    assert_eq!(cut["tool"].as_u64(), Some(1), "the row runs the cutter it was fitted to: {cut}");
}

/// **The refusal's number is the check's own number.** `cam.gcode.export` used to quote
/// `findings.len() + more − warnings` as its count — a count of the list plus its overflow, minus
/// every warning found — and named a number `cam.verify`'s own report contradicted. This pins the
/// two to one source: the check's failure total, so a program with failures nobody has accepted
/// refuses with exactly that many, and the same reply says the same number.
#[test]
fn a_post_refuses_with_the_checks_own_failure_count() {
    let mut s = Session::default();
    let dir = scratch("refusal-count-e13g");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let check = run(&mut s, "cam.verify", json!({ "limit": 975 }));
    let failures = check["failures"].as_u64().expect("the reply counts its failures");
    let listed: u64 = check["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["severity"] == "failure")
        .count()
        .try_into()
        .expect("a count");
    let more = check["more"].as_u64().expect("the reply counts what it did not list");
    // The failure total sits between the failures it printed and everything it found: the list is a
    // prefix of the findings, and `more` bounds what is behind it.
    assert!(failures >= listed, "the check cannot have found fewer failures than it printed: {check}");
    assert!(failures <= listed.saturating_add(more), "nor more failures than findings it found: {check}");
    assert!(failures > u64::MIN, "the fixture has unaccepted failures to refuse on: {check}");

    let path = dir.join("refused.nc");
    let refused = error(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    assert!(!path.exists(), "nothing was written");
    // `the program was not posted: `cam.verify` says MISSED_MATERIAL — N failing finding{s} nobody …
    let said: u64 = refused
        .lines()
        .find(|l| l.contains("failing finding"))
        .and_then(|l| l.split(" — ").nth(1))
        .and_then(|tail| tail.split_whitespace().next())
        .and_then(|n| n.parse().ok())
        .unwrap_or_else(|| panic!("the refusal counts its findings: {refused}"));
    assert_eq!(
        said, failures,
        "the refusal says {said} where the check found {failures} failures: {refused}"
    );
}

// ------------------------------------------------ acknowledged leftovers: what stops a post
/// **A leftover the operator has accepted is not a failure that stops a post — and one
/// acceptance never accepts its neighbour.**
///
/// The card's complaint: a job whose leftovers are known and deliberate had to be forced on every
/// post, and a gate that has to be defeated every time teaches people to click past it. The fix is
/// the distinction between acknowledged and unacknowledged material, not present and absent. This
/// test is that distinction on a real job: accept one place and the next one still blocks, in its
/// own words; accept them all and the program posts with no force flag, carrying the acceptances
/// and their reasons in its header and on the sheet.
#[test]
fn a_job_whose_leftovers_are_all_accepted_posts_without_force_and_carries_the_reasons() {
    let mut s = Session::default();
    let dir = scratch("accept-e13g");
    let design = dir.join("e13g-setupA.solidcraft");
    std::fs::write(&design, include_bytes!("../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
    run(&mut s, "doc.open", json!({ "path": design }));
    let check = run(&mut s, "cam.verify", json!({ "limit": 200 }));
    let leftovers: Vec<Value> = check["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| {
            f["severity"] == "failure" && (f["kind"] == "missed_material" || f["kind"] == "unfinished_allowance")
        })
        .cloned()
        .collect();
    assert!(leftovers.len() >= 3, "the fixture has leftover places to accept: {check}");
    let place = |f: &Value| -> [f64; 2] {
        let at = f["at"].as_array().expect("a place");
        [at[0].as_f64().unwrap(), at[1].as_f64().unwrap()]
    };

    // Before anything is accepted the post refuses, and says that nobody has accepted what it
    // found — the sentence that names the way through (`cam.verify.accept`) as well as `force`.
    let path = dir.join("accepted.nc");
    let _ = std::fs::remove_file(&path);
    let refused = error(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    assert!(refused.contains("nobody has accepted"), "the refusal is about acceptance: {refused}");
    assert!(refused.contains("cam.verify.accept"), "and it names the way to record one: {refused}");
    assert!(!path.exists(), "nothing was written");

    // A reason that says nothing is the checkbox this mechanism replaces, so it is refused.
    let first = &leftovers[0];
    let at = place(first);
    let thin = error(&mut s, "cam.verify.accept", json!({ "at": at, "reason": "ok" }));
    assert!(thin.contains("own words") && thin.contains("checkbox"), "a bare `ok` is refused: {thin}");

    // Accept one place, in the operator's words.
    // **No semicolons in the reason**: the post writes an acceptance as a program comment, and its
    // emitter turns `;` into `,` so a comment cannot restart a comment on a controller that treats
    // the semicolon as one. The record keeps what was typed — the reply proves that below — and the
    // file carries it with that one substitution.
    let reason_one = "the longest cutter that fits this hole has 3.00 mm of flute, so the rest comes from the second setup";
    let accepted = run(&mut s, "cam.verify.accept", json!({ "at": at, "reason": reason_one }));
    assert_eq!(
        accepted["accepted"][0]["reason"].as_str(),
        Some(reason_one),
        "the record keeps the reason exactly as typed: {accepted}"
    );
    assert_eq!(accepted["accepted"].as_array().map(Vec::len), Some(1), "one place, one record: {accepted}");
    assert_eq!(accepted["acceptances"].as_array().map(Vec::len), Some(1), "{accepted}");
    let still = accepted["blocking_count"].as_u64().expect("a count");
    assert!(still >= 1, "the other places are still nobody's: {accepted}");

    // **One acceptance does not blanket-accept the others.** The next post refuses, and the place
    // it refuses on is a *different* one — the accepted finding is not what stands in the way.
    let refused = error(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    let accepted_op = first["op"].as_str().unwrap();
    assert!(refused.contains("nobody has accepted"), "{refused}");
    let second = leftovers
        .iter()
        .find(|f| f["op"].as_str() != Some(accepted_op) || place(f) != at)
        .expect("a second, distinct leftover");
    assert!(
        refused.contains(second["op"].as_str().unwrap()),
        "the refusal names the place that is still unaccepted ({}): {refused}",
        second["op"]
    );

    // Accept every other place in one request, each with its own reason. The first place keeps the
    // reason it was accepted with: one place is one decision, and a second sentence for it would
    // overwrite the first.
    let more: Vec<Value> = leftovers
        .iter()
        .filter(|f| !(f["op"] == first["op"] && place(f) == at))
        .map(|f| {
            json!({
                "at": place(f),
                "kind": f["kind"],
                "op": f["op"],
                "reason": "left deliberately: the rack cannot reach it and the design intends it",
            })
        })
        .collect();
    let all = run(&mut s, "cam.verify.accept", json!({ "accept": more }));
    assert!(
        all["blocking"].as_array().is_some_and(Vec::is_empty),
        "with every place accepted nothing blocks: {all}"
    );
    assert_eq!(all["blocking_count"], 0, "{all}");

    // **The post needs no force flag.** It carries the accepted list instead of an override.
    let posted = run(&mut s, "cam.post", json!({ "path": path.to_string_lossy() }));
    assert!(posted["bytes"].as_u64().unwrap_or(0) > 1000, "{posted}");
    assert_eq!(posted["check"]["forced"], false, "nothing was overridden: {posted}");
    assert_eq!(posted["check"]["verdict"], "MISSED_MATERIAL", "the verdict is still the truth: {posted}");
    assert!(
        posted["check"]["accepted"].as_array().is_some_and(|a| a.len() >= 3),
        "the reply carries the accepted places: {posted}"
    );
    assert!(
        posted["check"]["failures"].as_array().is_some_and(Vec::is_empty),
        "and no failure it refused over: {posted}"
    );
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let head: String = text.lines().take(40).collect::<Vec<_>>().join("\n");
    assert!(head.contains("ACCEPTED LEFTOVER MATERIAL"), "the file carries the acceptance list: {head}");
    assert!(text.contains(reason_one), "and the operator's own reason: {}", text.lines().take(90).collect::<Vec<_>>().join("\n"));
    assert!(!text.contains("POSTED OVER A FAILED CHECK"), "an accepted post is not an override: {head}");

    // The page carried to the machine says the same, in text and in print.
    let sheet = run(&mut s, "cam.setup.sheet", json!({ "format": "text" }));
    let page: Vec<&str> = sheet["text"].as_array().expect("text").iter().filter_map(Value::as_str).collect();
    let page = page.join("\n");
    assert!(page.contains("ACCEPTED LEFTOVER MATERIAL"), "the sheet carries the list: {page}");
    assert!(page.contains(reason_one), "and the reason: {page}");
    assert!(!page.contains("POSTED OVER A FAILED CHECK"), "and knows it was not forced: {page}");
    let html_path = dir.join("sheet.html");
    run(&mut s, "cam.setup.sheet", json!({ "path": html_path.to_string_lossy() }));
    let html = std::fs::read_to_string(&html_path).expect("the page was written");
    assert!(html.contains("ACCEPTED LEFTOVER MATERIAL"), "{html}");
    assert!(html.contains(reason_one), "{html}");

    // **The decision is durable.** The design is saved, reopened in a fresh session, planned again
    // and checked again: the program still posts with no force flag and the page still carries the
    // reason — the acceptance lives in the job, not in this session.
    let saved = dir.join("accepted.solidcraft");
    let _ = std::fs::remove_file(&saved);
    run(&mut s, "file.save", json!({ "path": saved }));
    let mut back = Session::default();
    run(&mut back, "doc.open", json!({ "path": saved }));
    let again = run(&mut back, "cam.verify", json!({ "limit": 220 }));
    assert_eq!(again["verdict"], "MISSED_MATERIAL", "the check re-found the places: {again}");
    let reopened_path = dir.join("accepted-again.nc");
    let posted = run(&mut back, "cam.post", json!({ "path": reopened_path.to_string_lossy() }));
    assert_eq!(posted["check"]["forced"], false, "a reopened job posts on its own record: {posted}");
    assert_eq!(
        posted["check"]["accepted"].as_array().map(Vec::len),
        Some(leftovers.len()),
        "every acceptance came back with the design, none of them fell to session state: {posted}"
    );
    let text = std::fs::read_to_string(&reopened_path).expect("the reopened program was written");
    assert!(text.contains("ACCEPTED LEFTOVER MATERIAL"), "and the file still carries the list");
    // And the record itself is in the reopened job, not just in the exporter's behaviour: the panel
    // reads `cam.job`, so the decisions are visible before anything is posted.
    let view = job(&mut back);
    let carried = view["job"]["setups"][0]["accepted"].as_array().map(Vec::len);
    assert_eq!(carried, Some(leftovers.len()), "the reopened job carries the records: {carried:?}");
    assert!(
        view["job"]["setups"][0]["accepted"]
            .as_array()
            .is_some_and(|a| a.iter().any(|r| r["reason"] == reason_one)),
        "with the operator's reason"
    );

    // Withdrawing takes the decision back: the finding blocks again.
    let withdrawn = run(&mut back, "cam.verify.accept", json!({ "at": at, "withdraw": true }));
    assert_eq!(withdrawn["withdrawn"], true, "{withdrawn}");
    assert!(
        withdrawn["blocking_count"].as_u64().unwrap_or(0) >= 1,
        "a withdrawn acceptance stops excusing anything: {withdrawn}"
    );
}

/// **The operator's own job, as the two setup sheets recorded it.**
///
/// Both sheets open with the machine-written `POSTED OVER A FAILED CHECK` preamble; the findings
/// under it are the regression input. They carry two different kinds of leftover, and the
/// acceptance rule has to tell them apart: `plan-17-pocket`'s 3.89 mm is a hand-off to a second
/// setup (the longest cutter that fits has 3.00 mm of flute — no re-plan can discharge it), while
/// `hand-b-recess`'s 6.30 mm and `b-plan-47-pocket`'s 0.25 mm wall are omissions. Accepting the
/// hand-offs must leave the omissions blocking, and accepting everything must leave nothing.
#[test]
fn the_operators_setup_sheets_decide_which_leftovers_are_accepted_and_which_still_block() {
    use super::accept::split_failures;
    use crate::schema::cam::CamFinding;
    use solidcraft_doc::cam::{CamAccepted, is_leftover_kind};
    let a = include_str!("../../tests/cam/main-lid-v3-side-A-setup.txt");
    let b = include_str!("../../tests/cam/main-lid-v3-side-B-setup.txt");

    // Read the findings out of a sheet's own preamble — the same `line N, kind · op · move ·
    // depth · at (x, y, z) · why` lines the force wrote there.
    fn findings_of(sheet: &str) -> Vec<CamFinding> {
        let mut out = Vec::new();
        for line in sheet.lines() {
            let line = line.trim();
            let Some((head, tail)) = line.split_once(" · ") else { continue };
            let Some((_, kind)) = head.split_once(", ") else { continue };
            if !line.starts_with("line ") || !is_leftover_kind(kind.trim()) {
                continue;
            }
            let parts: Vec<&str> = tail.split(" · ").collect();
            if parts.len() < 5 {
                continue;
            }
            let Some(into) = parts[2].split_whitespace().next().and_then(|n| n.parse::<f64>().ok()) else { continue };
            let Some(place) = parts[3].strip_prefix("at (").and_then(|p| p.strip_suffix(')')) else { continue };
            let coords: Vec<f64> = place.split(", ").filter_map(|c| c.parse::<f64>().ok()).collect();
            if coords.len() != 3 {
                continue;
            }
            out.push(CamFinding {
                kind: kind.trim().to_string(),
                severity: "failure".to_string(),
                op: parts[0].to_string(),
                r#move: 0,
                at: [coords[0], coords[1], coords[2]],
                into_mm: into,
                obstacle: None,
                fixture: None,
                part: None,
                line: None,
                why: parts.get(4).map(|w| (*w).to_string()).unwrap_or_default(),
                fix: String::new(),
            });
        }
        out
    }

    let side_a = findings_of(a);
    let side_b = findings_of(b);
    assert!(side_a.len() >= 10, "the side-A sheet lists its leftovers: {}", side_a.len());
    assert!(side_b.len() >= 10, "the side-B sheet lists its leftovers: {}", side_b.len());

    // The two kinds the operator distinguished are both there.
    assert!(side_a.iter().filter(|f| f.kind == "missed_material").count() >= 10, "{:?}", side_a.len());
    assert!(
        side_b.iter().any(|f| f.kind == "unfinished_allowance"),
        "side B's 0.25 mm wall allowance is one of the findings"
    );

    // Nothing accepted: every place blocks.
    let (blocking, accepted) = split_failures(&side_a, &[], 0);
    assert_eq!(accepted.len(), 0);
    assert_eq!(blocking.len(), side_a.len(), "an acceptance list with nothing in it excuses nothing");

    // Accept only the places the finding itself calls a **hand-off to a second setup** — the ones
    // naming the rack's longest flute that fits. That is the decision an operator can make and no
    // re-plan can discharge.
    let handoffs: Vec<&CamFinding> = side_a
        .iter()
        .filter(|f| f.why.contains("of flute") && f.why.contains("second setup"))
        .collect();
    assert!(handoffs.len() >= 2, "the fixture has the flute hand-offs the card names: {}", handoffs.len());
    let records: Vec<CamAccepted> = handoffs
        .iter()
        .map(|f| CamAccepted {
            setup: 0,
            kind: f.kind.clone(),
            op: f.op.clone(),
            at: f.at,
            into_mm: f.into_mm,
            reason: "the longest cutter that fits this hole has 3.00 mm of flute; the rest comes from the second setup".to_string(),
        })
        .collect();
    let (blocking, accepted) = split_failures(&side_a, &records, 0);
    assert_eq!(accepted.len(), handoffs.len(), "every hand-off is excused");
    assert!(!blocking.is_empty(), "and the omissions beside them are not: {blocking:?}");
    assert!(
        blocking.iter().any(|f| f.op == "plan-17-pocket"),
        "a second place in the same operation is not blanket-accepted: {blocking:?}"
    );

    // **A place matching by kind and operation alone would blanket the rest.** The record is
    // about one place: two places ten millimetres apart are two decisions.
    let one = handoffs[0];
    let single = vec![CamAccepted {
        setup: 0,
        kind: one.kind.clone(),
        op: one.op.clone(),
        at: one.at,
        into_mm: one.into_mm,
        reason: String::new(),
    }];
    let (blocking, accepted) = split_failures(&side_a, &single, 0);
    assert_eq!(accepted.len(), 1, "one record accepts one place");
    assert_eq!(blocking.len(), side_a.len() - 1, "and leaves every other place blocking");

    // **The depth is part of the identity.** A record made for the same place at 3.89 mm does not
    // excuse 6.30 mm standing there — the leftover changed, so the decision is stale.
    let shifted = CamFinding { into_mm: one.into_mm + 2.41, ..one.clone() };
    let (blocking, accepted) = split_failures(std::slice::from_ref(&shifted), &single, 0);
    assert!(accepted.is_empty() && blocking.len() == 1, "a taller leftover at the same place is not the same finding");

    // The sides are separate records: side A's acceptances do not excuse side B's places, and
    // side B's own omissions still block when its hand-offs are accepted.
    let all_a: Vec<CamAccepted> = side_a
        .iter()
        .map(|f| CamAccepted {
            setup: 0,
            kind: f.kind.clone(),
            op: f.op.clone(),
            at: f.at,
            into_mm: f.into_mm,
            reason: "accepted for side A".to_string(),
        })
        .collect();
    let (_, accepted_b) = split_failures(&side_b, &all_a, 1);
    assert!(accepted_b.is_empty(), "one side's record says nothing about the other's program");
    let b_handoffs: Vec<CamAccepted> = side_b
        .iter()
        .filter(|f| f.why.contains("of flute") || f.why.contains("fillet a Ø"))
        .map(|f| CamAccepted {
            setup: 1,
            kind: f.kind.clone(),
            op: f.op.clone(),
            at: f.at,
            into_mm: f.into_mm,
            reason: "a cutter this rack does not hold would be needed, or the corner is relieved by design".to_string(),
        })
        .collect();
    let (blocking, accepted) = split_failures(&side_b, &b_handoffs, 1);
    assert!(!accepted.is_empty(), "side B's own hand-offs are excused by its own records");
    assert!(
        blocking.iter().any(|f| f.op == "hand-b-recess" && (f.into_mm - 6.30).abs() < 0.005),
        "the 6.30 mm standing in the recess still blocks: {blocking:?}"
    );
    assert!(
        blocking.iter().any(|f| f.op == "b-plan-47-pocket" && f.kind == "unfinished_allowance"),
        "and so does the 0.25 mm wall allowance with no finish pass: {blocking:?}"
    );

    // Accept them too, and nothing is left — the sheet's own list, fully considered.
    let everything: Vec<CamAccepted> = side_b
        .iter()
        .map(|f| CamAccepted {
            setup: 1,
            kind: f.kind.clone(),
            op: f.op.clone(),
            at: f.at,
            into_mm: f.into_mm,
            reason: "accepted on side B".to_string(),
        })
        .collect();
    let (blocking, _) = split_failures(&side_b, &everything, 1);
    assert!(blocking.is_empty(), "every place the sheet names is either fixed or accepted: {blocking:?}");

    // And the kinds that are faults can never be accepted, whatever a record says.
    assert!(!is_leftover_kind("gouge") && !is_leftover_kind("collision") && !is_leftover_kind("through"));
}

// ---------------------------------------------------------------------------------------------
// Responsiveness of the planner itself (t_fa6c5724): one reading of the part, and an honest stop.
// ---------------------------------------------------------------------------------------------

/// **The part is read once for a whole plan, however many rows it proposes.**
///
/// Reading it is a tessellation of the part at half the map's cell plus a raster over the whole
/// blank, and `part_under` used to be asked for it **per row**: on the operator's two-sided job
/// every one of the 62 proposed rows tessellated the same part again, and that repetition was the
/// whole of a ten-minute plan. The cache is keyed by the design state, the body, the setup and the
/// cell (see [`crate::cmd::cam::PartTargets`]), so a plan that reads the part correctly reads it
/// once and then answers every row from it — and a design that changed is a different key and is
/// read again, which is what keeps the nine-second saving from being nine seconds of stale
/// geometry.
///
/// This test states the count rather than a wall clock: a timing here would measure the machine,
/// not the planner.
#[test]
fn the_part_is_read_once_for_a_plan_however_many_rows_it_proposes() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    // Two blind pockets, so the plan has a facing pass, two pocket rows and the outline: four rows
    // that all measure the same part.
    run(&mut s, "solid.cylinder", json!({"base": [25.0, 40.0, 4.0], "radius": 8.0, "height": 12.0, "body_name": "One"}));
    run(&mut s, "solid.cylinder", json!({"base": [55.0, 40.0, 4.0], "radius": 6.0, "height": 12.0, "body_name": "Two"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["One", "Two"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [80, 80, 14],
            "part_offset": [0.0, 0.0, 2.0],
            "material": "softwood",
            "feed": 1500.0,
            "plunge": 500.0,
            "stepdown": 2.0,
            "stepover": 2.0
        }),
    );
    let plan = run(&mut s, "cam.plan", json!({}));
    let rows = plan["ops"].as_array().map(Vec::len).unwrap_or(0);
    assert!(rows >= 3, "the plan proposes several rows, so the reading is shared: {plan}");
    let cache = s.cam_parts.lock().expect("the part cache");
    assert_eq!(
        cache.built, 1,
        "the part is read once for {} rows; it was read {} times",
        rows, cache.built
    );
    assert!(
        cache.reused >= rows as u64 - 1,
        "and every row past the first was answered from it: {} reuses for {} rows",
        cache.reused,
        rows
    );
}

/// **A plan the operator stopped applies nothing.**
///
/// The panel's Stop sets [`crate::cmd::cam::PlanProgress::stop`]; the planner reads it between
/// stages and between rows, so a stopped plan answers with an error saying so and leaves no
/// half-built proposal on the session — the job on screen keeps every operation it had, and the
/// design is exactly as it was.
#[test]
fn a_plan_stopped_while_it_computes_applies_nothing_and_says_so() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 12, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [40.0, 40.0, 4.0], "radius": 10.0, "height": 12.0, "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [80, 80, 14],
            "part_offset": [0.0, 0.0, 2.0],
            "material": "softwood",
            "feed": 1500.0,
            "plunge": 500.0,
            "stepdown": 2.0,
            "stepover": 2.0
        }),
    );
    let before = run(&mut s, "cam.job", json!({}));
    let progress = std::sync::Arc::new(crate::cmd::cam::PlanProgress::default());
    progress.stop();
    s.cam_progress = Some(progress);
    let why = error(&mut s, "cam.plan", json!({}));
    s.cam_progress = None;
    assert!(why.contains("stopped"), "the refusal says the plan was stopped: {why}");
    assert!(s.cam_plan.is_none(), "nothing of the stopped plan is left on the session");
    let after = run(&mut s, "cam.job", json!({}));
    assert_eq!(
        before["job"]["operations"], after["job"]["operations"],
        "the job the window shows is exactly the one it had"
    );
}

/// **Re-tooling one operation keeps the rows before it and re-plans the rest.**
///
/// The operator's second defect: "changing one operation's bit took over 10 minutes because it
/// re-planned everything". An operation is planned against the material the operations **before**
/// it left standing, so a row before the edit is measuring the same material it measured the first
/// time and its motion is already right; only the edited row and the rows after it can move. This
/// test states exactly that: the rows before the edited one are identical, segment for segment,
/// and the edited one carries the new cutter.
#[test]
fn re_tooling_one_operation_keeps_the_rows_before_it() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 90, "width": 70, "height": 12, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [22.0, 35.0, 6.0], "radius": 7.0, "height": 12.0, "body_name": "Near"}));
    run(&mut s, "solid.cylinder", json!({"base": [66.0, 35.0, 6.0], "radius": 7.0, "height": 12.0, "body_name": "Far"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Near", "Far"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock": [90, 70, 14],
            "part_offset": [0.0, 0.0, 2.0],
            "tools": [
                {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                {"number": 2, "library": "o-flute-bits/spiral-o-2-12mm"}
            ],
            "material": "softwood",
            "feed": 1500.0,
            "plunge": 500.0,
            "stepdown": 2.0,
            "stepover": 1.5
        }),
    );
    // Two operations in the run order, so an edit of the second has a row before it that must be
    // kept: the second is a different cutter's pocket, which is the shape of the operator's edit.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 3.0, "id": "near"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 5.0, "id": "far"}));
    let job = run(&mut s, "cam.job", json!({}));
    let ids: Vec<String> = job["job"]["operations"]
        .as_array()
        .expect("the job holds operations")
        .iter()
        .filter_map(|op| op["id"].as_str().map(str::to_string))
        .collect();
    assert!(ids.len() >= 2, "the job has operations to re-tool: {ids:?}");
    let edited = ids.len() - 1;
    let before = s.cam.as_ref().expect("the job is planned").operations.clone();

    // The last operation onto the smaller cutter: one slot changed, nothing else.
    run(&mut s, "cam.toolpath.set", json!({ "id": ids[edited], "tool": 2 }));
    let after = s.cam.as_ref().expect("the job is planned again").operations.clone();
    assert_eq!(after.len(), before.len(), "the program keeps its rows");
    for (at, (was, now)) in before.iter().take(edited).zip(&after).enumerate() {
        assert_eq!(was.id, now.id, "row {at} is the operation it was");
        assert_eq!(
            was.segments, now.segments,
            "row {at} (`{}`) met the same material it met the first time, so its motion is kept \
             rather than re-planned — the whole of the second defect is that this used to be \
             re-planned",
            was.id
        );
        assert_eq!(was.tool, now.tool, "and it is still on its own cutter");
    }
    assert_ne!(
        before[edited].tool, after[edited].tool,
        "the operation that was re-tooled is on the cutter it was given ({} → {})",
        before[edited].tool, after[edited].tool
    );
    assert!(
        after[edited].segments != before[edited].segments,
        "and its own motion was planned again on it"
    );
}

// ------------------------------- one identifier space: faces and setups, accepted everywhere

/// **A face index read off the topology surface is the face CAM plans on, unmodified.**
///
/// The topology tool is `model.faces`; the report was that its numbers and the CAM commands'
/// numbers were two spaces, so indices had to be fished out of refusals. The claim here is the
/// whole chain, on one body: whatever `model.faces` prints for an upward or downward face is
/// `cam.job.create`'s request (as a bare index), is what `cam.job` reports back, and is the face a
/// `cam.toolpath.add` on either setup resolves — so `b` accepts exactly the face that pointed down
/// in the model, at the same number, with the same area as the topology tool measured.
#[test]
fn a_face_index_off_the_topology_surface_is_the_face_every_cam_command_takes() {
    let mut s = boxed();
    let faces = run(&mut s, "model.faces", json!({"body": "Body1"}))["faces"]
        .as_array()
        .expect("model.faces lists the body's faces")
        .clone();
    let mut up: Option<(u64, f64)> = None;
    let mut down: Option<(u64, f64)> = None;
    for f in &faces {
        let normal = f["plane_normal"].as_array().expect("a normal");
        let nz = normal[2].as_f64().expect("a z");
        let record = (f["index"].as_u64().expect("an index"), f["area"].as_f64().expect("an area"));
        if nz >= 0.999 {
            if up.is_none_or(|(i, _)| record.0 > i) {
                up = Some(record);
            }
        } else if nz <= -0.999 && down.is_none() {
            down = Some(record);
        }
    }
    let (top, top_area) = up.expect("a box has an upward face");
    let (bottom, bottom_area) = down.expect("a box has a downward face");

    // The bare index, with no body named: the one body's face, the one the topology tool printed.
    let made = run(&mut s, "cam.job.create", json!({ "face": top, "placements": [{}, {"flip": true}] }));
    assert_eq!(made["job"]["face"].as_u64(), Some(top), "cam.job does not report the face the topology tool named: {made}");
    let area = made["job"]["region"]["area"].as_f64().expect("an area");
    assert!(near(area, top_area, 1e-6), "face {top} planned {area} mm², and model.faces measured {top_area}: the numbers are two spaces");

    // Side B: the face that pointed DOWN in the model is the one that faces up after the flip, and
    // it is named by the same index the topology tool printed.
    run(&mut s, "cam.toolpath.add", json!({
        "op": "pocket", "id": "b-bottom", "setup": "b", "face": bottom, "depth": 2.0
    }));
    let view = job(&mut s);
    let op = view["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["id"] == "b-bottom")
        .cloned()
        .expect("the side-B operation plans on the face the topology tool named");
    assert_eq!(op["face"].as_u64(), Some(bottom), "the operation was planned on another face: {op}");
    assert_eq!(op["setup"], "b");
    let op_area = op["region"]["area"].as_f64().expect("the operation's region area");
    assert!(near(op_area, bottom_area, 1e-6), "the side-B pocket clears {op_area} mm² where the topology tool measured {bottom_area}");

    // Side A takes the same number from the same space for the upward face.
    run(&mut s, "cam.toolpath.add", json!({
        "op": "pocket", "id": "a-top", "setup": "a", "face": top, "depth": 2.0
    }));
    let view = job(&mut s);
    let op = view["job"]["operations"].as_array().expect("operations").iter().find(|o| o["id"] == "a-top").cloned().expect("the side-A operation");
    assert_eq!(op["face"].as_u64(), Some(top));
    assert!(near(op["region"]["area"].as_f64().expect("area"), top_area, 1e-6));

    // ...and the wrong setup refuses **by the number the topology tool printed**, listing the faces
    // this build can machine in that same space — so the next caller never has to fish or guess.
    let said = error(&mut s, "cam.toolpath.add", json!({
        "op": "pocket", "setup": "a", "face": bottom, "depth": 2.0
    }));
    assert!(said.contains(&format!("face {bottom}")), "the refusal does not name the face it was given: {said}");
    let indices: Vec<u64> = faces.iter().filter_map(|f| f["index"].as_u64()).collect();
    for word in said.split("face ").skip(1) {
        let listed: u64 = word.chars().take_while(char::is_ascii_digit).collect::<String>().parse().unwrap_or(u64::MAX);
        if listed != u64::MAX && word.contains("z = ") {
            assert!(indices.contains(&listed), "a refusal lists face {listed}, which model.faces never printed");
        }
    }
}

/// **One setup vocabulary, in every command that takes one.** `cam.sim.check` used to insist on
/// `0`/`1` and `cam.verify` on `a`/`b`; both accept both now — along with the `side_a` spelling and
/// a capital letter — and every spelling resolves to the same program. The canonical form is the
/// letter: it is what `cam.job` reports, what the sheet heads and what a refusal prints, with the
/// index in parentheses so a caller who thinks in numbers is not lost either.
#[test]
fn both_setups_spellings_work_in_both_commands() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "placements": [{}, {"flip": true}] }));
    mount_default_cutter(&mut s);
    let count = job(&mut s)["job"]["setups"].as_array().map(Vec::len).unwrap_or(0);
    assert_eq!(count, 2, "the fixture is two setups");

    run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "id": "a-pocket", "setup": "a", "depth": 2.0 }));
    run(&mut s, "cam.toolpath.add", json!({ "op": "pocket", "id": "b-pocket", "setup": 1, "depth": 2.0 }));

    // Every spelling of side B is the same program, said by the movement engine's own fingerprint.
    let mut checksums: Vec<String> = Vec::new();
    for spelling in [json!("b"), json!("B"), json!("side_b"), json!(1), json!(" 1 ")] {
        run(&mut s, "cam.sim.reset", json!({ "setup": spelling, "cell_mm": 0.5 }));
        let run_out = run(&mut s, "cam.sim.run", json!({}));
        checksums.push(run_out["checksum"].as_str().expect("a checksum").to_string());
    }
    assert!(checksums.windows(2).all(|w| w[0] == w[1]), "the five spellings of side B are not one setup: {checksums:?}");

    // `cam.sim.check`: the command that used to take only an index, given the letter.
    let by_letter = run(&mut s, "cam.sim.check", json!({ "setup": "b", "cell_mm": 1.0 }));
    let by_index = run(&mut s, "cam.sim.check", json!({ "setup": 1, "cell_mm": 1.0 }));
    assert_eq!(by_letter["verdict"], by_index["verdict"], "cam.sim.check judges two different parts for `b` and `1`");
    assert_eq!(by_letter["places_found"], by_index["places_found"]);
    assert_eq!(by_letter["checksum"], by_index["checksum"]);

    // `cam.verify`: the command that used to take only a letter, given the index.
    let by_letter = run(&mut s, "cam.verify", json!({ "setup": "b", "cell_mm": 1.0 }));
    let by_index = run(&mut s, "cam.verify", json!({ "setup": 1, "cell_mm": 1.0 }));
    for key in ["verdict", "more", "warnings"] {
        assert_eq!(by_letter[key], by_index[key], "cam.verify disagrees about `b` and `1` on `{key}`");
    }
    for key in ["moves", "rapid_moves", "gouge_cells", "gouge_moves", "missed_material_places", "cells", "triangles"] {
        assert_eq!(by_letter["checked"][key], by_index["checked"][key], "cam.verify checked two different programs for `b` and `1` on `{key}`");
    }

    // The posted program and the sheet are the same artefact whichever word named the side.
    let dir = scratch("setup-spellings");
    let letter_path = dir.join("letter.nc").to_string_lossy().to_string();
    let index_path = dir.join("index.nc").to_string_lossy().to_string();
    run(&mut s, "cam.gcode.export", json!({ "path": letter_path, "setup": "b", "force": true }));
    run(&mut s, "cam.gcode.export", json!({ "path": index_path, "setup": 1, "force": true }));
    let letter = program_body(&std::fs::read_to_string(&letter_path).expect("the letter post wrote"));
    let index = program_body(&std::fs::read_to_string(&index_path).expect("the index post wrote"));
    assert_eq!(letter, index, "`setup: \"b\"` and `setup: 1` posted two different programs");

    let letter = run(&mut s, "cam.setup.sheet", json!({ "setup": "b" }));
    let index = run(&mut s, "cam.setup.sheet", json!({ "setup": "side_b" }));
    assert_eq!(letter["text"], index["text"], "the sheet printed two pages for one side");

    // Refusals speak the canonical vocabulary: the letter with the index in parentheses, and the
    // setups this job really has.
    let said = error(&mut s, "cam.verify", json!({ "setup": "zebra" }));
    assert!(said.contains("zebra") && said.contains("`a` or `b`") && said.contains("index"), "a word that is no setup is named with the words that are: {said}");
    let said = error(&mut s, "cam.sim.check", json!({ "setup": "c" }));
    assert!(said.contains("setup C (2) does not exist") && said.contains("`A` (0)") && said.contains("`B` (1)"), "a setup past the end is named canonically, and the ones that exist are listed: {said}");
    let said = error(&mut s, "cam.verify", json!({ "setup": 2 }));
    assert!(said.contains("setup C (2) does not exist"), "an index past the end is named canonically too: {said}");
}

/// **A batch carries the fields its operations share, once.**
///
/// The report: the batch form rejected sibling fields, so every shared setting had to be repeated
/// inside every entry — and a fifty-operation edit became fifty calls for tuning one number. Now
/// the request's own fields are the defaults each entry inherits, the entry's own value wins, and
/// the list is still planned whole before any of it joins the job.
#[test]
fn a_batch_states_the_shared_settings_once_and_an_entry_wins_its_own() {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({ "placements": [{}, {"flip": true}] }));
    mount_default_cutter(&mut s);
    let feed = 742.031;
    run(&mut s, "cam.toolpath.add", json!({
        "setup": 1,
        "depth": 2.073,
        "tool": "T1",
        "cut": { "feed": feed, "stepdown": 0.517 },
        "ops": [
            { "op": "pocket", "id": "shared" },
            { "op": "contour", "id": "own", "side": "outside", "depth": 3.041, "cut": { "feed": 815.027 } }
        ]
    }));
    let view = job(&mut s);
    let ops = view["job"]["operations"].as_array().expect("operations");
    let shared = ops.iter().find(|o| o["id"] == "shared").cloned().expect("the first entry landed");
    let own = ops.iter().find(|o| o["id"] == "own").cloned().expect("the second entry landed");
    for (entry, name) in [(&shared, "shared"), (&own, "own")] {
        assert_eq!(entry["setup"], "b", "`{name}` did not inherit the request's setup: {entry}");
        assert_eq!(entry["slot"].as_i64(), Some(1), "`{name}` did not inherit the request's tool: {entry}");
    }
    assert!(near(shared["cut"]["stepdown"].as_f64().expect("stepdown"), 0.517, 1e-9), "the shared `cut` did not land on the entry that states no cut of its own: {shared}");
    assert!(near(shared["depth"].as_f64().expect("depth"), 2.073, 1e-9), "the shared depth was not the entry's: {shared}");
    assert!(near(own["depth"].as_f64().expect("depth"), 3.041, 1e-9), "an entry's own depth did not win: {own}");
    assert!(near(shared["cut"]["feed"].as_f64().expect("feed"), feed, 1e-9), "the shared feed was not inherited: {shared}");
    assert!(near(own["cut"]["feed"].as_f64().expect("feed"), 815.027, 1e-9), "an entry's own feed did not win: {own}");
    assert_eq!(own["side"], "outside", "the entry's own field did not survive the merge: {own}");

    // A list inside a list is one operation too many: refused by index, before anything is planned.
    let said = error(&mut s, "cam.toolpath.add", json!({
        "ops": [ { "op": "pocket", "depth": 2.0, "ops": [{ "op": "contour", "depth": 2.0 }] } ]
    }));
    assert!(said.contains("ops[0]") && said.contains("not a batch"), "a nested batch is named where it is given: {said}");

    // And a batch that cannot plan still leaves the job as it stood.
    let before = job(&mut s)["job"]["operations"].as_array().map(Vec::len).unwrap_or(0);
    let _ = error(&mut s, "cam.toolpath.add", json!({
        "depth": 2.0,
        "ops": [ { "op": "pocket", "id": "would-land" }, { "op": "no-such-operation", "id": "cannot" } ]
    }));
    let after = job(&mut s)["job"]["operations"].as_array().map(Vec::len).unwrap_or(0);
    assert_eq!(before, after, "a refused batch changed the job");
}

/// **A face the reader cannot interpret is a named refusal, not an absent operation.**
///
/// The operator's report: *faces it can't read are dropped without a warning — a face that "cannot
/// take any operation" leaves a patch standing proud, and the operator finds it with a caliper.* The
/// planner enumerates a level from the body's own face list and then asks the reader for its
/// boundary; when the reader refuses, the level loop's `continue` used to say nothing anywhere — no
/// row, no warning, no line on the setup sheet. `unreadable_face_refusal` is what that branch says
/// instead, and this pins the four things a refusal owes: the face as every other command numbers
/// it, the reader's reason word for word, the area left standing, and the height it stands at.
///
/// The reason here is the reader's own sentence — `cam::face`'s wording for an edge it cannot
/// certify as an exact curve in the face's plane. The mechanism is what is under test: reproducing
/// the refusal against real geometry needs an imported body whose boundary curves this kernel
/// cannot certify, which is the E13g lid's own defect and not something a test can conjure from
/// primitives.
#[test]
fn a_face_the_reader_cannot_interpret_becomes_a_named_refusal() {
    // One copy of each number: every expected value below is derived from these, so the test cannot
    // disagree with itself about a digit.
    let face = 733_usize;
    let z = -4.2999_f64;
    let area = 703.773_f64;
    let reason = format!(
        "edge 3614 of face {face} of `Lid` is not an exact curve in that face's plane (2.7531 mm off it, past the 1.5994 mm this body is read to), so its boundary cannot be read"
    );
    let (skip, level, warning) = crate::cmd::cam_plan::unreadable_face_refusal(face, z, area, &reason);

    // 1. The refusal is **machine-readable**: which kind, which face, how much area, how high.
    assert_eq!(skip.kind, "face", "a face the reader cannot read is its own kind of refusal");
    assert_eq!(skip.face, Some(face as u64), "the face as `cam.toolpath.add` and `model.faces` number it");
    assert_eq!(skip.area_mm2, Some(area), "the area it leaves standing");
    assert_eq!(skip.depth_mm, Some(-z), "the height it stands at, mm below the top of the blank");

    // 2. The reader's reason is quoted, not paraphrased: an operator greps for the body's complaint.
    assert!(skip.why.contains(&reason), "the why carries the reader's sentence verbatim: {}", skip.why);
    assert!(!skip.why.contains("name one of those"), "and not the advice `operation_face` adds for a caller who can pick another face: {}", skip.why);
    assert!(skip.feature.contains(&format!("face {face}")), "the feature names the face: {}", skip.feature);
    assert!(skip.feature.contains("mm²"), "and the area it is about: {}", skip.feature);

    // 3. The level ledger says the level was enumerated and declined, in the same words: an operator
    //    asking "were all the levels accounted for?" gets an answer for this one rather than a gap.
    assert_eq!(level.face, face);
    assert_eq!(level.state, "declined");
    assert_eq!(level.z, z);
    assert_eq!(level.area_mm2, area);
    assert_eq!(level.operation, None, "nothing cuts it");
    assert_eq!(level.why.as_deref(), Some(skip.why.as_str()), "one sentence, not two");

    // 4. And the reply warns in the same vocabulary, so a reader who only skims `warnings` still sees
    //    the face, its area and the reader's reason.
    assert!(warning.contains(&format!("face {face}")), "{warning}");
    assert!(warning.contains(&reason), "{warning}");
}

// --- The release cut's hold and its finishing pass (t_0bb094f6) ------------------------------

/// One operation of `cam.job`'s view, by id.
fn job_op<'a>(view: &'a Value, id: &str) -> &'a Value {
    view["job"]["operations"]
        .as_array()
        .expect("the job's operations")
        .iter()
        .find(|o| o["id"] == id)
        .unwrap_or_else(|| panic!("no operation `{id}`: {view}"))
}

/// **What a `cam.path` holds at one height**, in mm of travel, one figure per plateau — how much
/// wall each holding tab bridges. Modal heights are already resolved by the planner into explicit
/// `end` points, so a move counts when its end sits on `z` and the move before it ended there too.
fn plateaus_at(path: &Value, op_id: &str, z: f64) -> Vec<f64> {
    let xyz = |m: &Value| -> Option<[f64; 3]> {
        let p = m["end"].as_array()?;
        Some([p[0].as_f64()?, p[1].as_f64()?, p[2].as_f64()?])
    };
    let mut runs: Vec<f64> = Vec::new();
    let mut open: Option<f64> = None;
    let mut prev: Option<[f64; 3]> = None;
    for m in path["moves"].as_array().expect("moves") {
        let Some(end) = xyz(m) else { continue };
        let here = m["op"] == op_id && m["kind"] == "feed" && near(end[2], z, 1e-6);
        match (here, prev) {
            (true, Some(p)) if near(p[2], z, 1e-6) => {
                let step = ((end[0] - p[0]).powi(2) + (end[1] - p[1]).powi(2)).sqrt();
                *open.get_or_insert(0.0) += step;
            }
            _ => {
                if let Some(mm) = open.take() {
                    runs.push(mm);
                }
            }
        }
        prev = Some(end);
    }
    if let Some(mm) = open {
        runs.push(mm);
    }
    runs.into_iter().filter(|mm| *mm > 1e-6).collect()
}

/// A plate with a Ø20 boss standing on it, with a job on the **boss's own face**: loop 1 is the
/// boss, so the machined face's outer loop lies *inside* the part and a release cut has to follow
/// the part's silhouette. This is the shape the card was reported on, in miniature.
fn boss_job() -> Session {
    let mut s = plated();
    let top = top_faces(&s, 1).first().map(|(index, _)| *index).expect("the boss's top face");
    run(&mut s, "cam.job.create", json!({"face": {"body": "Plate", "index": top}, "tool_diameter": 3.175, "material": "aluminum_6061"}));
    s
}

/// **A holding tab is a number an operator sets, on a pass the planner made.**
///
/// The card: `cam.toolpath.set` had no `tabs`, so a release cut could only ever be posted with the
/// tabs the plan chose — four of them, at the plan's own 6 mm and 1.5 mm — and "3 tabs of 4 mm"
/// was not expressible at all. Here the planner's own release row is taken into the job and
/// re-tabbed, and the program that follows carries exactly what was asked for: three plateaus, each
/// at the floor plus the height asked for, each a bridge over wall.
#[test]
fn a_planner_made_contour_takes_the_tabs_it_is_given() {
    let mut s = boss_job();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let release = plan["ops"]
        .as_array()
        .expect("rows")
        .iter()
        .find(|o| o["kind"] == "contour")
        .cloned()
        .expect("the plan proposes a release cut");
    run(&mut s, "cam.plan.accept", json!({}));
    let id = release["id"].as_str().expect("an id").to_string();
    let view = run(&mut s, "cam.job", json!({}));
    let op = job_op(&view, &id);
    let depth = op["depth"].as_f64().expect("a depth");
    assert!(op["tabs"]["count"].as_u64().unwrap_or(0) > 0, "the plan proposes tabs on its release cut: {op}");

    // Three 4 mm tabs, half a millimetre above the floor it cuts.
    let view = run(&mut s, "cam.toolpath.set", json!({"id": id, "tabs": {"count": 3, "width": 4.0, "height": 0.5}}));
    let op = job_op(&view, &id);
    assert_eq!(op["tabs"]["count"], 3, "the count is the request's: {op}");
    assert!(near(op["tabs"]["width"].as_f64().expect("a width"), 4.0, 1e-9), "{op}");
    assert!(near(op["tabs"]["height"].as_f64().expect("a height"), 0.5, 1e-9), "{op}");
    // `top_z` is the plan's own reading of where they stand: the floor plus the height.
    assert!(near(op["tabs"]["top_z"].as_f64().expect("a top"), -depth + 0.5, 1e-6), "{op}");

    // And the program really carries three bridges there, each holding wall rather than air. The
    // row laps the ring more than once at the tab top (one lap for depth, one to finish the wall),
    // and every lap walks the same three tabs.
    let path = run(&mut s, "cam.path", json!({"chord": 0.1}));
    let plateaus = plateaus_at(&path, &id, -depth + 0.5);
    assert!(!plateaus.is_empty() && plateaus.len() % 3 == 0, "three tabs, lap after lap: {plateaus:?}");
    for chunk in plateaus.chunks(3) {
        assert_eq!(chunk, &plateaus[..3], "every lap carries the same three tabs: {plateaus:?}");
    }
    assert!(plateaus.iter().all(|mm| *mm > 1.0), "every plateau bridges wall: {plateaus:?}");

    // Clearing them is a cut that frees the part itself.
    let view = run(&mut s, "cam.toolpath.set", json!({"id": id, "clear_tabs": true}));
    assert!(job_op(&view, &id)["tabs"].is_null(), "no tabs left: {}", job_op(&view, &id));
}

/// **Tabs are a profile's, and the refusal says so before the setup is measured.**
#[test]
fn tabs_are_refused_by_name_where_no_profile_is_cut() {
    let mut s = boss_job();
    run(&mut s, "cam.plan", json!({"auto_load": false}));
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let pocket = job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "pocket")
        .map(|o| o["id"].as_str().expect("an id").to_string())
        .expect("the plan proposes a level clear");
    let why = error(&mut s, "cam.toolpath.set", json!({"id": pocket, "tabs": {"count": 3, "width": 4.0, "height": 0.5}}));
    assert!(why.contains("only a `contour` takes them"), "and it names the pass that does: {why}");

    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "depth": 6.0, "tabs": {"count": 0, "width": 4.0, "height": 0.5}}),
    );
    assert!(why.contains("at least 1"), "a count of tabs is a count: {why}");
    // Setting them and clearing them on one row is one answer asked twice.
    let release = job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["op"] == "contour")
        .map(|o| o["id"].as_str().expect("an id").to_string())
        .expect("the plan proposes a release cut");
    let why = error(
        &mut s,
        "cam.toolpath.set",
        json!({"id": release, "tabs": {"count": 3, "width": 4.0, "height": 0.5}, "clear_tabs": true}),
    );
    assert!(why.contains("opposite things"), "a tab and its clearing are one answer: {why}");
}

/// **The part's own release ring can be asked for by name.**
///
/// The card: `cam.toolpath.add {op: "contour"}` with no region follows the job face's loop 1, and
/// on this part that is the Ø20 boss — a contour round a 63 mm circle that is *inside* the part.
/// The ring the planner itself walks is traced from cells, so no loop ordinal names it; `{"kind":
/// "silhouette"}` does, and the row it plans is the plate's own outline, an order of magnitude
/// larger, cut from the outside.
#[test]
fn a_contour_can_follow_the_part_s_silhouette_by_name() {
    let mut s = boss_job();
    // No region: the job face's loop 1, the boss itself.
    let plain = run(&mut s, "cam.toolpath.add", json!({"op": "contour", "depth": 12.0, "id": "boss"}));
    let boss = job_op(&plain, "boss")["region"].clone();
    let boss_area = boss["area"].as_f64().expect("an area");
    assert!(near(boss_area, std::f64::consts::PI * 10.0 * 10.0, 2.0), "loop 1 is the Ø20 boss: {boss}");

    // By name: the part's silhouette, the plate the boss stands on.
    let named = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "region": {"kind": "silhouette"}, "depth": 12.0, "id": "release"}),
    );
    let region = job_op(&named, "release")["region"].clone();
    assert_eq!(region["kind"], "silhouette", "{region}");
    let area = region["area"].as_f64().expect("an area");
    assert!(area > 5.0 * boss_area, "the silhouette is the plate, not the boss: {area} against {boss_area}");
    // The plate is 100 x 60 and the boss hangs 10 mm off one corner of it, so the ring reaches past
    // both: a boss-only contour fits inside a 20 x 20 box.
    let bounds: Vec<f64> = region["bounds"].as_array().expect("bounds").iter().map(|v| v.as_f64().expect("a number")).collect();
    assert!(bounds[2] - bounds[0] > 90.0, "the ring spans the plate on X: {bounds:?}");
    assert!(bounds[3] - bounds[1] > 50.0, "and on Y: {bounds:?}");

    // The motion follows it: the cut runs outside the boss, never through it.
    let path = run(&mut s, "cam.path", json!({"chord": 0.2}));
    let radius = 3.175 / 2.0;
    let mut nearest = f64::INFINITY;
    for m in path["moves"].as_array().expect("moves") {
        if m["op"] != "release" || m["kind"] != "feed" {
            continue;
        }
        let e = m["end"].as_array().expect("an end");
        let (x, y) = (e[0].as_f64().unwrap(), e[1].as_f64().unwrap());
        nearest = nearest.min((x * x + y * y).sqrt());
    }
    assert!(
        nearest > 10.0 + radius - 0.2,
        "the release cut stands off the boss by its own radius: nearest approach {nearest:.3} mm"
    );

    // Only a contour cuts a profile, and only from the outside.
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 12.0, "region": {"kind": "silhouette"}}));
    assert!(why.contains("only a `contour` cuts round it"), "{why}");
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "depth": 12.0, "side": "inside", "region": {"kind": "silhouette"}}),
    );
    assert!(why.contains("through the part"), "a ring cut from inside it is a cut through it: {why}");
}

/// **A region `cam.job` prints is handed back whole.**
///
/// The card's second half: the planner's release ring is not one of the model's loops, and the view
/// printed the region with an `area` and `bounds` that named it without defining it — so the row
/// could be read but never copied, and hand-building the polygon it once printed was refused (the
/// ring stands *off* the machined face, so a polygon spelled out reaches past that face's material
/// and is turned down). The view now prints the ring as `kind: "silhouette"` — its definition, not a
/// copy of several hundred corners — and that object, report fields and all, is read back verbatim.
#[test]
fn a_printed_region_is_added_back_whole() {
    let mut s = boss_job();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let release = plan["ops"]
        .as_array()
        .expect("rows")
        .iter()
        .find(|o| o["kind"] == "contour")
        .cloned()
        .expect("a release cut");
    run(&mut s, "cam.plan.accept", json!({}));
    let id = release["id"].as_str().expect("an id").to_string();
    let job = run(&mut s, "cam.job", json!({}));
    let printed = job_op(&job, &id)["region"].clone();
    assert_eq!(printed["kind"], "silhouette", "the release row's region is the part's own ring: {printed}");
    assert!(
        printed.get("points").and_then(Value::as_array).is_none_or(Vec::is_empty),
        "the word is the definition, not a copy: {printed}"
    );
    assert!(printed["area"].as_f64().expect("an area") > 1.0, "and the report still measures the ring: {printed}");

    // Added back whole: the region object exactly as printed, report fields included, with the
    // depth the row cut at. Nothing is retyped and nothing is refused.
    let depth = job_op(&job, &id)["depth"].as_f64().expect("a depth");
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "release-copy", "depth": depth, "region": printed}),
    );
    let copy = job_op(&view, "release-copy")["region"].clone();
    assert_eq!(copy["kind"], "silhouette", "the same ring, by the same name: {copy}");
    let bounds = |r: &Value| -> Vec<f64> { r["bounds"].as_array().expect("bounds").iter().map(|v| v.as_f64().expect("a number")).collect() };
    assert!(near(copy["area"].as_f64().expect("an area"), printed["area"].as_f64().expect("an area"), 1e-6), "{copy}");
    assert_eq!(bounds(&copy), bounds(&printed), "one ring, one extent");
}

/// **An allowance is refused on a row that shapes no standing wall — in terms of what that row
/// really does.**
///
/// The card: `cam.plan.set {id, allowance}` answered both rows of a release cut with "`plan-4-
/// contour` is a `contour` pass and cuts no wall, so it has no allowance to leave: `stock_to_leave`
/// is for pocket, adaptive and contour". The refusal is right — a level clear takes a whole level to
/// its floor, and the release row walks the profile in one ramp — and now it says so, and names the
/// command that does leave an allowance on that ring.
#[test]
fn an_allowance_refusal_names_what_the_row_really_does() {
    let mut s = boss_job();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let rows = plan["ops"].as_array().expect("rows");
    let level = rows.iter().find(|o| o["kind"] == "pocket").expect("a level clear").clone();
    let release = rows.iter().find(|o| o["kind"] == "contour").expect("a release cut").clone();

    let why = error(&mut s, "cam.plan.set", json!({"id": level["id"].as_str().expect("an id"), "allowance": 0.3}));
    assert!(why.contains("clears a level"), "the level clear says what it does: {why}");
    assert!(!why.contains("is a `pocket` pass and cuts no wall"), "and not the old self-contradiction: {why}");

    let why = error(&mut s, "cam.plan.set", json!({"id": release["id"].as_str().expect("an id"), "allowance": 0.3}));
    assert!(why.contains("releases the part"), "the release cut says what it does: {why}");
    assert!(why.contains("silhouette"), "and names the contour that does leave an allowance: {why}");
    assert!(!why.contains("is a `contour` pass and cuts no wall"), "nor that one: {why}");
}

/// **The card's acceptance, in three commands.**
///
/// A plate whose perimeter is a release cut used to be postable only as the planner made it: one
/// continuous ramp down the whole profile with the plan's own four tabs. Three commands now make
/// the program the operator asked for:
///
/// 1. `cam.toolpath.set` gives the planner's own release row three 4 x 0.5 mm tabs;
/// 2. `cam.toolpath.add` puts a roughing contour on the part's own silhouette leaving 0.3 mm;
/// 3. and one more takes that 0.3 mm off, on the same ring.
#[test]
fn three_commands_make_a_rough_and_a_finishing_pass_over_the_release_ring() {
    let mut s = boss_job();
    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let release_id = plan["ops"]
        .as_array()
        .expect("rows")
        .iter()
        .find(|o| o["kind"] == "contour")
        .map(|o| o["id"].as_str().expect("an id").to_string())
        .expect("a release cut");
    run(&mut s, "cam.plan.accept", json!({}));
    let job = run(&mut s, "cam.job", json!({}));
    let depth = job_op(&job, &release_id)["depth"].as_f64().expect("a depth");
    // What the planner's own program already draws a complaint about, so what follows is held to
    // adding nothing rather than to fixing the plan's level clear (this plate's boss face is small
    // enough that the level row's stepover leaves a ridge — reported here, unchanged by the tabs).
    let faults = |s: &mut Session| -> Vec<String> {
        let check = run(s, "cam.verify", json!({}));
        check["findings"]
            .as_array()
            .expect("findings")
            .iter()
            .filter(|f| f["severity"] == "failure")
            .map(|f| format!("{}|{}|{}", f["kind"], f["op"], f["at"]))
            .collect()
    };
    let before = faults(&mut s);
    // The allowance is what is left standing, in millimetres, and the tabs are the ones the
    // operator wants on every row that cuts the ring.
    let leave = 0.3;
    let tabs = json!({"count": 3, "width": 4.0, "height": 0.5});

    let _ = run(&mut s, "cam.toolpath.set", json!({"id": release_id, "tabs": tabs}));
    let _ = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "release-rough", "region": {"kind": "silhouette"}, "depth": depth,
               "cut": {"stock_to_leave": leave}, "tabs": tabs}),
    );
    let view = run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "contour", "id": "release-finish", "region": {"kind": "silhouette"}, "depth": depth,
               "cut": {"stock_to_leave": 0.0}, "tabs": tabs}),
    );

    // Three contour rows on one ring, each with the three tabs asked for.
    let contours: Vec<&Value> = view["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .filter(|o| o["op"] == "contour")
        .collect();
    assert_eq!(contours.len(), 3, "the planner's release and the two added: {contours:#?}");
    for op in &contours {
        assert_eq!(op["tabs"]["count"], 3, "every row that cuts the ring leaves three tabs: {op}");
    }
    let rough = job_op(&view, "release-rough");
    let finish = job_op(&view, "release-finish");
    assert!(near(rough["cut"]["stock_to_leave"].as_f64().expect("an allowance"), leave, 1e-9), "{rough}");
    assert!(near(finish["cut"]["stock_to_leave"].as_f64().expect("an allowance"), 0.0, 1e-9), "{finish}");
    // The same ring: the same cut area and the same extent, to the micron.
    let (ra, fa) = (rough["region"].as_object().expect("a region"), finish["region"].as_object().expect("a region"));
    assert!(near(ra["area"].as_f64().expect("an area"), fa["area"].as_f64().expect("an area"), 1e-6), "{ra:?} {fa:?}");
    assert_eq!(ra["bounds"], fa["bounds"], "one ring, one extent");

    // And the rough really rides outside the finish by the allowance it leaves: measured on the
    // program, not on the plan's own promise.
    let path = run(&mut s, "cam.path", json!({"chord": 0.2}));
    let reach = |op: &str| -> f64 {
        let mut far = 0.0_f64;
        for m in path["moves"].as_array().expect("moves") {
            if m["op"] != op {
                continue;
            }
            let e = m["end"].as_array().expect("an end");
            far = far.max((e[0].as_f64().unwrap().powi(2) + e[1].as_f64().unwrap().powi(2)).sqrt());
        }
        far
    };
    let (r, f) = (reach("release-rough"), reach("release-finish"));
    assert!(r > f, "the rough stands further out than the finish: {r:.4} against {f:.4}");
    // Read off the furthest point of each ring, so a mitred corner carries the offset a little
    // wider than the allowance itself; the band is the allowance plus a corner's worth of it.
    assert!(
        (leave - 0.02..leave + 0.25).contains(&(r - f)),
        "by the allowance it leaves ({leave} mm, plus the corner's share): {r:.4} against {f:.4}"
    );

    // And the whole program is one the check will post: the three commands add no finding, least of
    // all on the ring, to what the planner's own program already drew.
    let after = faults(&mut s);
    let added: Vec<&String> = after.iter().filter(|f| !before.contains(f)).collect();
    assert!(added.is_empty(), "the release rows add nothing to post against: {added:#?}");
    let ring_faults: Vec<&String> = after.iter().filter(|f| !f.contains("plan-2-pocket") && !f.contains("plan-1-pocket")).collect();
    assert!(ring_faults.is_empty(), "no finding stands against a row that cuts the ring: {ring_faults:#?}");
}


/// **A mouth whose own bottom is not one plane is not a pocket** — and the plan says so with the
/// design's own face number (t_e860e321).
///
/// The operator's cover lid carries six Ø6.6 mm loops on the face being machined, each opening into
/// a 45° countersink. The plan priced every one of them as "a closed pocket of 34 mm², the part puts
/// its floor 1.03 mm below the top of the blank" — 0.53 mm below the machined face — and laid a
/// rougher and a finisher over each; `cam.verify` charged 1258 gouges, every one of them on those
/// six finishing rows ("the part is at z = -0.51 mm and the tool is at z = -1.03 mm"), and
/// `cam.gcode.export` refused the program, so nothing could post. No depth would have saved it: at
/// every constant z inside a funnel the cutter's disc crosses the wall above it.
///
/// The shape here is the harder half of that fault. A 45° wall *descends* all the way in — steeply
/// enough that a walk from the rim reads it as a wall — so the countersink is the shape the engine
/// already caught. A **shallow** curved bottom (a drilled point's skirt, a moulded dimple, a pressed
/// dish) descends under twenty degrees everywhere: nothing about a walk from the rim calls it a wall,
/// and `floor_in` answers wherever its facets reach. What separates it from a floor is that its ground
/// is not one height over half its area.
///
/// Two things are held together here, because either alone would pass for the wrong reason:
///
/// 1. the dish is **refused**, as a `face` skip naming the design's own non-planar face — the number
///    `model.faces` prints, so the operator can check the refusal against his own part; and
/// 2. the flat pocket beside it is **still planned**, so the reading cannot buy its green by
///    refusing every loop a part has.
#[test]
fn a_mouth_over_a_curved_bottom_is_refused_by_its_face_index() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 10, "body_name": "Plate"}));
    // A peanut-shaped dimple, so the mouth is not a circle and cannot be taken for a drilled hole:
    // two shallow caps, each falling 0.5 mm over a 3.46 mm radius (a 12.25 mm sphere), their union
    // cut into the face. Every wall of it is under 20°, so the countersink walk has nothing to
    // follow — this is the shape only the mouth's own ground can call.
    run(&mut s, "solid.sphere", json!({"radius": 12.25, "center": [28.2, 20.0, 21.75], "operation": "cut"}));
    run(&mut s, "solid.sphere", json!({"radius": 12.25, "center": [31.8, 20.0, 21.75], "operation": "cut"}));
    // ... and, beside it, a flat 5 × 5 pocket two millimetres deep: the shape a flat pass is for.
    run(&mut s, "solid.box", json!({"length": 5.0, "width": 5.0, "height": 2.0, "corner": [10.0, 17.5, 8.0], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"material": "softwood"}));

    // The design's own reading of the dimple: the caps are faces of their own, with no plane normal,
    // and both stand inside the machined face's own boundary.
    let faces = run(&mut s, "model.faces", json!({"body": "Plate"}));
    let curved: Vec<&Value> = faces["faces"]
        .as_array()
        .expect("the faces")
        .iter()
        .filter(|f| f["plane_normal"].is_null())
        .filter(|f| f["area"].as_f64().is_some_and(|a| a > 10.0 && a < 200.0))
        .filter(|f| f["centroid"][2].as_f64().is_some_and(|z| z < 10.0 && z > 8.0))
        .collect();
    assert_eq!(curved.len(), 2, "each cap of the dimple is a non-planar face: {faces:#}");

    let plan = run(&mut s, "cam.plan", json!({"auto_load": false}));
    eprintln!("DISHED PLAN ops: {}", serde_json::to_string(&plan["ops"]).expect("the rows serialise"));
    eprintln!("DISHED PLAN skipped: {}", serde_json::to_string(&plan["skipped"]).expect("the skips serialise"));

    let skipped = plan["skipped"].as_array().cloned().unwrap_or_default();
    let refused: Vec<&Value> = skipped
        .iter()
        .filter(|e| e["why"].as_str().is_some_and(|w| w.contains("the loop's own bottom is not one plane")))
        .collect();
    assert_eq!(refused.len(), 1, "the dimple is named and left alone: {skipped:#?}");
    assert_eq!(refused[0]["kind"], "face", "the refusal is about one face: {}", refused[0]);
    // The number it names is a face of this body with no plane normal — the responsive reading of the
    // card, and one the operator can check against `model.faces`.
    let named = refused[0]["face"].as_u64().expect("a face number");
    assert!(
        curved.iter().any(|f| f["index"].as_u64() == Some(named)),
        "the refusal names a non-planar face of the body ({named}): {curved:#?}"
    );
    assert!(
        refused[0]["why"].as_str().is_some_and(|w| w.contains(&format!("face {named}"))),
        "the words carry the same number: {}",
        refused[0]["why"]
    );

    // The flat pocket beside it is still a pocket, at its own depth: the refusal is about one kind of
    // bottom, not about pockets. Its row reads 2.50 mm because the plan faces the blank first and
    // measures every depth from the blank's top (2.00 mm of pocket + the 0.50 mm skim).
    let ops = plan["ops"].as_array().expect("the rows");
    let pockets: Vec<&Value> = ops.iter().filter(|o| o["kind"] == "pocket").collect();
    assert_eq!(pockets.len(), 1, "only the flat pocket is planned: {ops:#?}");
    let depth = pockets[0]["depth"].as_f64().expect("a depth");
    assert!((depth - 2.5).abs() < 0.06, "the flat pocket keeps its own 2 mm floor under the 0.5 mm skim: {depth}");
}

// ---------------------------------------------------------------------------------------------
// A stored level clear states no depth: its floor is the one its own plan resolved.
// ---------------------------------------------------------------------------------------------

#[test]
fn a_stored_level_clear_takes_its_floor_from_the_plan_that_resolved_it() {
    use crate::cmd::cam::plan::stored_row_floor;
    // A level clear — `cam.plan` writes `depth: null` for a pocket on a level of another face —
    // takes the floor its own plan resolved. Reading the document alone returned 0 here, so the
    // row took no material off the stock model the next row was measured against.
    assert_eq!(stored_row_floor(None, "pocket", 23.3), 23.3);
    assert_eq!(stored_row_floor(None, "adaptive", 14.0), 14.0);
    // A rest pass has always read its floor the same way; that arm is unchanged.
    assert_eq!(stored_row_floor(None, "rest", 8.8), 8.8);
    // A depth the document states is the document's, exactly as it always was.
    assert_eq!(stored_row_floor(Some(9.9), "pocket", 99.9), 9.9);
    // A stated depth that cannot mean anything falls back for the three kinds that derive one.
    assert_eq!(stored_row_floor(Some(0.0), "pocket", 12.5), 12.5);
    // And a kind with no derived floor never invents one.
    assert_eq!(stored_row_floor(None, "contour", 24.7), 0.0);
    assert_eq!(stored_row_floor(None, "drill", 6.3), 0.0);
}

/// **The level raster and the loop walk it replaced answer the same question, cell for cell.**
///
/// `blank_levels`, `standing_above`, `level_apron` and the already-open-ground reading all ask
/// whether a cell lies on a level. They used to ask `Region::contains` once per cell — every vertex
/// of every ring walked for every cell, which on the operator's lid was minutes per level — and now
/// ask a row-wise scanline fill (`cam::plan::region_cell_mask`) built from the same loops. Swapping
/// one reading for the other is only sound if they agree, so a ring with a few thousand vertices is
/// read both ways on every cell centre of its field and the first disagreement is named.
///
/// The radii are irrational multiples of one another so no vertex can land exactly on a cell centre:
/// on a boundary point the two rulings may legitimately differ (the loop walk reports a boundary as
/// outside), and that is not the property being pinned.
#[test]
fn the_level_raster_reads_the_same_cells_as_the_loop_walk() {
    use crate::cmd::cam_field::Field;
    use cam_core::geom::P2;
    use cam_core::region::Region;

    let n = 1200;
    let mut ring = Vec::with_capacity(n);
    for k in 0..n {
        let theta = std::f64::consts::TAU * k as f64 / n as f64;
        let r = 34.0 + 3.0 * (theta * 17.0).sin() + 1.3 * (theta * 41.0 + 0.3).cos();
        ring.push(P2::new(r * theta.cos(), r * theta.sin()));
    }
    let region = Region::new(vec![ring]);

    let field = Field::at_cell([90.0, 90.0, 12.0], 1.5);
    let (nx, ny) = (field.nx, field.ny);
    let [cw, ch] = field.cell_size();
    let mask = crate::cmd::cam::region_cell_mask(&region, &field, 0, nx, 0, ny);

    let mut disagreements = Vec::new();
    for j in 0..ny {
        let y = -field.height / 2.0 + (j as f64 + 0.5) * ch;
        for i in 0..nx {
            let x = -field.width / 2.0 + (i as f64 + 0.5) * cw;
            let walked = region.contains(P2::new(x, y));
            if walked != mask[j * nx + i] {
                disagreements.push((i, j, walked));
            }
        }
    }
    assert!(
        disagreements.is_empty(),
        "the scanline reads {} cell(s) differently from the loop walk, first at (i, j, walked) = {:?}",
        disagreements.len(),
        disagreements.iter().take(5).collect::<Vec<_>>()
    );

    // Both answers are substantial, so agreement is not the trivial "everything is outside".
    let inside = mask.iter().filter(|m| **m).count();
    assert!(
        inside * 5 > nx * ny && inside * 5 < nx * ny * 4,
        "the ring covers {inside} of {} cells, which does not look like a level",
        nx * ny
    );
}

/// **A level carrying many rings and a small rack is planned inside a stated budget.**
///
/// The card this pins was a plan that never finished: `blank_levels` read every cell of a level's
/// bounding box against the loop set of the level's region (`Region::contains`, every vertex of
/// every ring per cell), once for the ground above the floor and again for the apron at every
/// mounted cutter, so a relief's minute-per-level became a hang. The part here is that shape in
/// miniature — a raised slab machined on top and a post standing on the shelf below it at every
/// grid point, each post a hole in the shelf's face — with a two-mill rack so the candidate sweep
/// runs.
///
/// The budget is wall time for one `cam.plan`, and it is deliberately loose: the reading this
/// replaces took minutes on this part alone, while a machine under load can stretch a second into
/// ten. `SC_CAM_LEVEL_BRUTE=1` runs the plan on the old per-cell walk and `SC_CAM_INS_BRUTE=1` on
/// the old whole-region scoring, which is how the budget was set and how a plan that moved can be
/// attributed to either reading.
#[test]
fn a_level_with_many_rings_is_planned_inside_its_budget() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 200, "width": 140, "height": 20, "body_name": "Plate"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 120, "width": 80, "height": 6, "corner": [30, 30, 20], "body_name": "Slab"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Slab"], "operation": "join"}));
    let mut posts = 0;
    for y in [10, 25, 115, 130] {
        for x in (10..190).step_by(20) {
            let name = format!("Post{posts}");
            run(&mut s, "solid.cylinder", json!({"base": [x, y, 20], "radius": 2.0, "height": 4.0, "body_name": name}));
            run(&mut s, "solid.combine", json!({"target": "Plate", "tools": [name], "operation": "join"}));
            posts += 1;
        }
    }
    // The posts are what put rings on the shelf; a fixture that quietly placed none would still
    // plan, so the count is part of the fixture.
    assert!(posts >= 8, "the fixture placed {posts} posts, so the shelf's face carries no rings");
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 2.0, "stepover": 2.0,
            "tools": [
                {"number": 1, "diameter": 6.35, "shank": 6.35, "flute_length": 30.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0},
                {"number": 2, "diameter": 3.175, "shank": 3.175, "flute_length": 25.0, "overall_length": 50.0, "flutes": 1, "rpm": 15000.0}
            ]
        }),
    );

    let started = std::time::Instant::now();
    let plan = run(&mut s, "cam.plan", json!({"setup": 0}));
    let took = started.elapsed();

    // The shelf below the slab is a level of its own, with a hole ring per post: what planning one
    // must not cost is the whole body's vertex count times the whole blank's cell count.
    let levels = plan["levels"].as_array().cloned().unwrap_or_default();
    assert!(!levels.is_empty(), "the plan enumerates no level on a part with a shelf: {plan}");
    let rows = plan["ops"].as_array().cloned().unwrap_or_default();
    assert!(!rows.is_empty(), "the level machinery planned nothing: {plan}");

    // Every row is a row: an id, a mounted tool, a depth. Two rows cannot share an id.
    let mut ids = BTreeSet::new();
    for row in &rows {
        let id = row["id"].as_str().unwrap_or_default().to_string();
        assert!(!id.is_empty(), "a row without an id: {row}");
        assert!(ids.insert(id.clone()), "the plan has two rows called `{id}`: {plan}");
        let tool = row["tool"].as_u64().unwrap_or(0);
        assert!(tool == 1 || tool == 2, "a row names a cutter the rack does not hold: {row}");
    }

    // The budget: five seconds of planning per enumerated level, at least two minutes — loose
    // enough that three other CAM tests running beside this one cannot fail it, tight enough that
    // the per-cell walk it replaces (minutes on this part alone) cannot pass it.
    let budget = std::time::Duration::from_secs((levels.len().max(24) as u64) * 5);
    assert!(
        took < budget,
        "planning {} row(s) over {} level(s) took {took:?}, past the {budget:?} this part is held to — the level \
         raster is back to a per-cell loop walk (see `cam::plan::region_cell_mask` and `standing_above`)",
        rows.len(),
        levels.len()
    );
    // `SC_CAM_LEVEL_BRUTE=1` is the old per-cell reading. The budget above is what a plan is held
    // to with the shipped reading; the switch exists so the old reading's cost can still be measured
    // on the same part without reverting the tree.
}


/// **Carvera C1 bed anchor coordinates match measured hardware and dowel hole offsets.**
#[test]
fn carvera_c1_anchors_match_hardware_dowel_coordinates() {
    let raw: Value = serde_json::from_str(include_str!("../../machines/carvera_c1.json")).expect("valid carvera_c1.json");
    let pts = raw["bed"]["anchors"]["points"].as_array().expect("anchor points");
    assert_eq!(pts.len(), 2);
    let a1 = (pts[0]["x"].as_f64().unwrap(), pts[0]["y"].as_f64().unwrap());
    let a2 = (pts[1]["x"].as_f64().unwrap(), pts[1]["y"].as_f64().unwrap());
    assert!(near(a1.0, 15.0, 1e-6) && near(a1.1, 15.0, 1e-6), "Anchor 1 = {a1:?}");
    assert!(near(a2.0, 105.0, 1e-6) && near(a2.1, 60.0, 1e-6), "Anchor 2 = {a2:?}");

    let holes = raw["bed"]["holes"].as_array().expect("bed holes");
    let find_hole = |id: &str| {
        let h = holes.iter().find(|h| h["id"].as_str() == Some(id)).unwrap_or_else(|| panic!("hole {id} missing"));
        (h["x"].as_f64().unwrap() - a1.0, h["y"].as_f64().unwrap() - a1.1)
    };
    let c2 = find_hole("C2");
    let q3 = find_hole("Q3");
    let c9 = find_hole("C9");
    assert!(near(c2.0, 25.0, 1e-6) && near(c2.1, 37.5, 1e-6), "C2 from Anchor 1 = {c2:?}");
    assert!(near(q3.0, 171.0, 1e-6) && near(q3.1, 37.5, 1e-6), "Q3 from Anchor 1 = {q3:?}");
    assert!(near(c9.0, 308.5, 1e-6) && near(c9.1, 37.5, 1e-6), "C9 from Anchor 1 = {c9:?}");
}

/// **Pocket-within-pocket open overhang extends past the step into the deeper pocket, never into
/// raised walls or open air outside the part.**
#[test]
fn level_open_overhang_extends_across_pocket_step_only_into_deeper_part() {
    use cam_core::geom::P2;
    let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
    let mut quad = |x0: f64, x1: f64, y0: f64, y1: f64, z: f64| {
        tris.push([[x0, y0, z], [x1, y0, z], [x1, y1, z]]);
        tris.push([[x0, y0, z], [x1, y1, z], [x0, y1, z]]);
    };
    // Raised wall on the left (x in -12..-6, z = 0.0), shallower terrace (x in -6..0, z = -2.0),
    // deeper pocket floor on the right (x in 0..10, z = -6.0), open air outside x > 10 / |y| > 8.
    quad(-12.0, -6.0, -8.0, 8.0, 0.0);
    quad(-6.0, 0.0, -8.0, 8.0, -2.0);
    quad(0.0, 10.0, -8.0, 8.0, -6.0);
    let (target, note) = crate::cmd::cam_verify::Target::build(&tris, [30.0, 30.0, 10.0], 0.25).expect("map");
    assert!(note.is_none(), "{note:?}");
    let terrace = cam_core::region::Region::new(vec![vec![
        P2::new(-6.0, -8.0),
        P2::new(0.0, -8.0),
        P2::new(0.0, 8.0),
        P2::new(-6.0, 8.0),
    ]]);
    let reach = 1.5875;
    let over = super::plan::level_open_overhang([30.0, 30.0, 10.0], &terrace, &target, -2.0, reach)
        .expect("pocket-within-pocket terrace gets open overhang into deeper pocket");
    assert!(over.contains(P2::new(1.2, 0.0)), "overhang extends past x = 0 step into deeper pocket");
    assert!(!over.contains(P2::new(-6.5, 0.0)), "overhang never enters raised wall on the left");
    assert!(!over.contains(P2::new(0.5, 9.0)), "overhang never enters open air outside the part silhouette");
}

/// **A circular `trace` groove on an already-cleared flange around a taller central hub measures
/// engaged flute depth along the groove path, not from the raw blank top or the hub inside its bbox.**
#[test]
fn trace_groove_on_cleared_flange_around_tall_hub_passes_short_flute_check() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100.0, "width": 100.0, "height": 24.0, "corner": [-50.0, -50.0, 0.0], "body_name": "Part"}));
    let top = top_faces(&s, 1)[0].0;
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Part", "index": top},
            "stock": [110, 110, 25],
            "material": "cpvc",
            "tools": [
                {"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "flute_length": 25.0, "overall_length": 50.0, "rpm": 15000.0},
                {"number": 3, "diameter": 1.0, "shank": 3.175, "flutes": 2, "flute_length": 10.0, "overall_length": 38.0, "rpm": 15000.0}
            ]
        }),
    );

    let circle = |r: f64| {
        json!([
            {"kind": "arc", "centre": [0.0, 0.0], "radius": r, "start_deg": 0.0, "sweep_deg": 180.0},
            {"kind": "arc", "centre": [0.0, 0.0], "radius": r, "start_deg": 180.0, "sweep_deg": 180.0}
        ])
    };
    let oring_path = circle(40.0);

    // 1. On the uncleared blank (stock at Z = 0), T3 (10 mm flute) MUST refuse a 17.86 mm groove.
    let err = s
        .execute(
            "cam.toolpath.add",
            &json!({"id": "oring-too-deep", "op": "trace", "tool": 3, "depth": 17.86, "path": oring_path}),
        )
        .unwrap_err()
        .to_string();
    assert!(err.contains("flute"), "uncleared blank must refuse on flute length: {err}");

    // 2. Clear an annular flange band (R = 36..44 mm) down to Z = -16.5 with T1 (Ø3.175, 25 mm flute),
    //    leaving a tall central hub at Z = 0 inside R < 36 (right inside the O-ring path's bounding box!).
    for (idx, r) in [37.5, 39.0, 40.0, 41.0, 42.5].iter().enumerate() {
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"id": format!("clear-flange-{idx}"), "op": "trace", "tool": 1, "depth": 16.5, "path": circle(*r)}),
        );
    }

    // 3. Now the 17.86 mm O-ring groove is only 1.36 mm into the -16.5 mm flange, so T3 (10 mm flute)
    //    MUST succeed even though the central hub inside its bounding box still stands at Z = 0!
    let ok = run(
        &mut s,
        "cam.toolpath.add",
        json!({"id": "oring-on-flange", "op": "trace", "tool": 3, "depth": 17.86, "path": oring_path}),
    );
    let op = op_view(&ok, "oring-on-flange");
    assert!(near(op["min_z"].as_f64().unwrap(), -17.86, 1e-3), "cuts to -17.86: {op}");
}

#[test]
fn non_final_setup_silhouette_contour_leaves_bridge_above_back_flange() {
    // Reproduces Main Lid Setup A -> Setup B hold bridge failure: a 2-setup part with an outer
    // flange at Setup A's top (z_A = 0..-8 mm) and a narrower body going down to z_A = -20 mm.
    // Setup A's silhouette contour must stop >= 2.0 mm above the flange underside (-8 mm -> <= 6 mm)
    // so that when flipped to Setup B and the outer flange is pocketed down to z_B = -12 mm, a
    // solid >= 2.0 mm perimeter web still holds the part for `cam.plan.accept` on Setup B.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60.0, "width": 60.0, "height": 8.0, "corner": [-30.0, -30.0, 12.0], "body_name": "Flange"}));
    run(&mut s, "solid.box", json!({"length": 36.0, "width": 36.0, "height": 12.0, "corner": [-18.0, -18.0, 0.0], "body_name": "Body"}));
    run(&mut s, "solid.combine", json!({"target": "Flange", "tools": ["Body"], "operation": "join"}));
    // Add a narrow top boss so Setup A's machined face is smaller than Flange (triggering silhouette contour).
    run(&mut s, "solid.box", json!({"length": 20.0, "width": 20.0, "height": 2.0, "corner": [-10.0, -10.0, 20.0], "body_name": "Hub"}));
    run(&mut s, "solid.combine", json!({"target": "Flange", "tools": ["Hub"], "operation": "join"}));

    s.selection = vec![crate::Sel::Body { name: "Flange".to_string() }];
    let tools = json!([
        {"number": 1, "library": "o-flute-bits/spiral-o-3-175-25mm"}
    ]);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": tools,
            "material": "cpvc",
            "stock": [80.0, 80.0, 23.0],
            "part_offset": [0.0, 0.0, 0.5],
            "placements": [{}, {"flip": true}]
        }),
    );

    let a = run(&mut s, "cam.plan", json!({"setup": 0, "alternatives": false, "auto_load": false}));
    let a_contour = a["ops"]
        .as_array()
        .expect("ops")
        .iter()
        .find(|o| o["kind"] == "contour")
        .expect("Setup A proposes silhouette contour");
    let a_depth = a_contour["depth"].as_f64().expect("contour depth");
    assert!(
        a_depth <= 8.6,
        "non-final Setup A silhouette contour must stop above flange underside (~10.5 - 2.0 = 8.5 mm), got {a_depth}"
    );
    let taken_a = run(&mut s, "cam.plan.accept", json!({}));
    assert_eq!(taken_a["remaining"], json!([]), "Setup A accepts cleanly: {taken_a}");

    let _b = run(&mut s, "cam.plan", json!({"setup": 1, "alternatives": false, "auto_load": false}));
    let taken_b = run(&mut s, "cam.plan.accept", json!({}));
    assert_eq!(
        taken_b["remaining"],
        json!([]),
        "Setup B accepts cleanly without part-release hold failure: {taken_b}"
    );
}

/// A 44 mm wide mouth with a 4 x 4 post, a 16 x 14 second step and
/// a 5 x 6 well. The centre of each deeper step is under open floor.
fn three_terraces(height: i32) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":64,"width":50,"height":10,"body_name":"Plate"}));
    for (name, x, y, z, w, h) in [("Shelf", 10.0, 25 - height / 2, 8, 44, height), ("Middle", 24.0, 18, 6, 16, 14), ("Well", 29.5, 22, 4, 5, 6)] {
        run(&mut s, "solid.box", json!({"corner":[x,y,z],"length":w,"width":h,"height":12-z,"body_name":name}));
        run(&mut s, "solid.combine", json!({"target":"Plate","tools":[name],"operation":"cut"}));
    }
    run(&mut s, "solid.box", json!({"corner":[17,23,8],"length":4,"width":4,"height":2,"body_name":"Post"}));
    run(&mut s, "solid.combine", json!({"target":"Plate","tools":["Post"],"operation":"join"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "stock":[76,62,10],"part_offset":[0,0,0],"material":"softwood",
            "feed":1200,"plunge":350,"stepdown":1.0,"stepover":1.2,
            "tools":[
                {"number":1,"diameter":6,"shank":6,"flute_length":16,"overall_length":40,"flutes":2,"rpm":12000},
                {"number":2,"diameter":3,"shank":3,"flute_length":16,"overall_length":40,"flutes":2,"rpm":12000}
            ]
        }),
    );
    s
}

#[test]
fn stepped_pocket_three_terraces_replay_the_same_connected_floors() {
    use cam_core::geom::P2;
    let mut s = three_terraces(28);
    let reply = run(&mut s, "cam.plan", json!({"auto_load":false,"outline":{"tabs":{"count":4,"width":4.0,"height":1.0}}}));
    let plan = s.cam_plan.clone().unwrap();
    let levels: Vec<_> = plan.ops.iter().filter(|r| !r.spec.member_faces.is_empty() && r.spec.op == "pocket").collect();
    assert_eq!(levels.len(), 3, "{reply}");
    let mut stock = super::StockModel::blank([76.0, 62.0, 10.0]);
    for (i, row) in levels.iter().enumerate() {
        let depth = [2.0, 4.0, 6.0][i];
        let area = [44.0 * 28.0 - 4.0 * 4.0, 16.0 * 14.0, 5.0 * 6.0][i];
        assert!(!row.estimated, "expected a measured cut at {depth}");
        assert_eq!(row.spec.member_faces.len(), 3 - i);
        assert!(row.spec.member_faces.contains(&row.spec.face.unwrap()));
        assert_eq!(row.spec.tool, Some([1, 1, 2][i]));
        assert!(row.spec.after.is_none());
        assert!((row.spec.depth.unwrap() - depth).abs() < 1e-7);
        assert!((row.area - area).abs() < 1e-6, "{}", row.area);
        let crate::cmd::cam_plan::Target::Level { planned, .. } = &row.target else { panic!("expected a level") };
        assert!((planned.area() - area).abs() < 1e-6);
        assert!(planned.contains(P2::ORIGIN));
        assert!(!planned.contains(P2::new(-13.0, 0.0)));
        assert_eq!(row.surface, stock.highest_surface_in(planned));
        assert!((row.surface + depth - 2.0).abs() < 1e-6, "depth {depth}, start {}", row.surface);
        assert!(crate::cmd::cam_plan::take_swept(&mut stock, &row.motion, row.tool_diameter, crate::cmd::cam_field::Tip::Flat, Some(planned)));
        assert!((stock.depth_at(0.0, 0.0) - depth).abs() < 1e-6);
        assert_eq!(stock.depth_at(-13.0, 0.0), 0.0);
        if i < 2 {
            // Both sides of the former inner boundary are swept in the same pass.
            let edge = [8.0, 2.5][i];
            for x in [edge - 0.4, edge, edge + 0.4] {
                assert!((stock.depth_at(x, 0.0) - depth).abs() < 1e-6);
            }
        }
    }
    for level in &levels[..2] {
        let rest = plan.ops.iter().find(|r| r.spec.op == "rest" && r.spec.member_faces == level.spec.member_faces).expect("corner rest pass");
        let crate::cmd::cam_plan::Target::Level { planned, .. } = &rest.target else { panic!("expected a level") };
        assert!((planned.area() - level.area).abs() < 1e-6);
        assert_eq!(rest.spec.depth, level.spec.depth);
        assert_eq!(rest.spec.tool, Some(2));
    }
    let outline = plan.ops.iter().find(|r| r.spec.tabs.is_some()).expect("tabbed release");
    assert_eq!(outline.spec.tabs.as_ref().unwrap().count, 4);
    assert_eq!(reply["hold"]["status"], "held");
    run(&mut s, "cam.plan.accept", json!({}));
    let job = s.cam.as_ref().unwrap();
    let saved = serde_json::to_string(&job.setup).unwrap();
    let setup = serde_json::from_str(&saved).unwrap();
    let rebuilt = super::job::plan_setup_over(&s, &setup, None, 0, Some(job.machine.clone()), "cam.job").unwrap();
    for candidate in [job, &rebuilt] {
        for row in plan.ops.iter().filter(|r| !r.spec.member_faces.is_empty()) {
            let spec = candidate.setup.operations.iter().find(|o| o.id == row.spec.id).unwrap();
            assert_eq!(spec.member_faces, row.spec.member_faces);
            let place = &candidate.placement[&spec.id];
            assert!((place.region.area - row.area).abs() < 1e-6);
            let op = candidate.operations.iter().find(|o| o.id == spec.id).unwrap();
            assert!((op.min_z() + spec.depth.unwrap()).abs() < 1e-6);
            assert_eq!(op.segments.len(), row.motion.len(), "{}", spec.id);
            for (actual, expected) in op.segments.iter().zip(&row.motion) {
                assert_eq!(format!("{actual:?}"), format!("{expected:?}"), "{}", spec.id);
            }
        }
        assert_eq!(candidate.setup.operations.iter().find_map(|o| o.tabs.as_ref()).unwrap().count, 4);
    }
    let mut stale = levels[2].spec.clone();
    stale.member_faces = levels[0].spec.member_faces.clone();
    assert!(!crate::cmd::cam_plan::specs_geometry_equal(&stale, &levels[2].spec));
    assert!(super::plan::plan_proposed_on_face(&s, job, &stale, Some(&stock), "cam.job").is_err());
    stale.member_faces = vec![u64::MAX];
    assert!(super::plan::plan_proposed_on_face(&s, job, &stale, Some(&stock), "cam.job").is_err());
}

#[test]
fn stepped_pocket_requires_shared_edges_and_preserves_order_even_without_motion() {
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    let square = |x, y| Region::rect(Bounds { min: P2::new(x, y), max: P2::new(x + 4.0, y + 4.0) });
    let a = square(0.0, 0.0);
    assert!(super::plan::adjoining_floors(&a, &square(4.0, 1.0)));
    assert!(!super::plan::adjoining_floors(&a, &square(4.0, 4.0)));
    assert!(!super::plan::adjoining_floors(&a, &square(4.0001, 0.0)));
    let rows: Vec<_> = [1, 2, 1]
        .into_iter()
        .enumerate()
        .map(|(i, tool)| super::sequence::Row {
            id: i.to_string(),
            tool,
            after: None,
            member_faces: (i as u64..3).collect(),
            release: false,
            deburr: false,
        })
        .collect();
    let pass = super::sequence::sequence(&rows, [20.0, 20.0, 10.0], |_, _| {});
    assert!(!pass.moved);
}

#[test]
fn stepped_pocket_coplanar_shelves_join_across_a_distinct_twenty_micron_step_only() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 36, "height": 10, "body_name": "Plate"}));
    // The middle slot divides one floor into two equal-height shelves. The
    // separate 8 mm pocket at the same depth is across a 2 mm solid wall.
    for (name, x, width, z) in [("Mouth", 5, 36, 8.0), ("Slot", 17, 12, 7.98), ("Separate", 43, 8, 8.0)] {
        run(&mut s, "solid.box", json!({"corner": [x, 10, z], "length": width, "width": 16, "height": 5, "body_name": name}));
        run(&mut s, "solid.combine", json!({"target": "Plate", "tools": [name], "operation": "cut"}));
    }
    s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
    run(&mut s, "cam.job.create", json!({"face_allowance": 0, "tool_diameter": 3, "stepdown": 1, "stepover": 1.2, "material": "softwood"}));
    let reply = run(&mut s, "cam.plan", json!({"auto_load": false}));
    let plan = s.cam_plan.as_ref().unwrap();
    let rows: Vec<_> = plan.ops.iter().filter(|r| !r.spec.member_faces.is_empty() && r.spec.op == "pocket").collect();
    assert_eq!(rows.len(), 2, "{reply}");
    for (row, (members, depth, area)) in rows.into_iter().zip([(3, 2.0, 36.0 * 16.0), (1, 2.02, 12.0 * 16.0)]) {
        assert_eq!(row.spec.member_faces.len(), members);
        assert!((row.spec.depth.unwrap() - depth).abs() < 1e-7);
        assert!((row.area - area).abs() < 1e-6);
    }
}

#[test]
fn stepped_pocket_priced_mouth_credits_only_reachable_stock_and_finishes() {
    // The first floor has a 16 mm inscribed radius, over the 15 mm measurement budget.
    let mut s = three_terraces(32);
    run(&mut s, "cam.plan", json!({"auto_load": false}));
    let plan = s.cam_plan.as_ref().unwrap();
    let rows: Vec<_> = plan.ops.iter().filter(|r| !r.spec.member_faces.is_empty() && r.spec.op == "pocket").collect();
    assert_eq!(rows.len(), 3);
    assert!(rows[0].estimated && rows[0].motion.is_empty());
    assert!(!rows[1].estimated && !rows[1].motion.is_empty());
    // A 6 mm mill sweeps the centre of the mouth. Its centre must
    // stay at least 3 mm from each wall and so cannot reach a point
    // 0.1 mm from both walls (2.9 * sqrt(2) > 3).
    use cam_core::geom::P2;
    let crate::cmd::cam_plan::Target::Level { estimate: Some(open), .. } = &rows[0].target else { panic!("missing reachable opening") };
    assert!(open.contains(P2::ORIGIN));
    assert!(!open.contains(P2::new(21.9, 15.9)));
    assert!(!open.contains(P2::new(-13.0, 0.0)));
    assert!((rows[1].surface + 2.0).abs() < 1e-6);
    let rest =
        plan.ops.iter().find(|r| r.spec.op == "rest" && r.spec.member_faces == rows[0].spec.member_faces).expect("priced level owes a corner pass");
    assert_eq!(rest.spec.reference_tool, rows[0].spec.tool);
    assert_eq!(rest.spec.tool, Some(2));
    assert!(!rest.motion.is_empty());
    let id = rest.spec.id.clone();
    run(&mut s, "cam.plan.accept", json!({}));
    let job = s.cam.as_ref().unwrap();
    let built = job.operations.iter().find(|o| o.id == id).expect("real corner residual");
    assert!((built.min_z() + 2.0).abs() < 1e-6);
}

#[test]
fn stepped_pocket_partial_stock_repeats_the_unswept_stepdowns() {
    use cam_core::geom::P2;
    let mut s = three_terraces(28);
    run(&mut s, "cam.plan", json!({"auto_load":false}));
    let plan = s.cam_plan.as_ref().unwrap();
    let levels: Vec<_> = plan.ops.iter().filter(|r| !r.spec.member_faces.is_empty() && r.spec.op == "pocket").collect();
    assert_eq!(levels.len(), 3);
    // Leave one half of the middle terrace at the blank top. This forces
    // the path to take the first two stepdowns again on the unswept side.
    let mut partial = super::StockModel::blank([76.0, 62.0, 10.0]);
    partial.cut_region(&cam_core::region::Region::rect(cam_core::geom::Bounds { min: P2::new(-10.0, -10.0), max: P2::new(0.0, 10.0) }), 2.0);
    let job = s.cam.as_ref().unwrap();
    let mut cut = levels[1].spec.clone();
    cut.cut.stepdown = Some(1.0);
    let (retry, place) = super::plan::plan_proposed_on_face(&s, job, &cut, Some(&partial), "cam.plan").unwrap();
    assert_eq!(partial.highest_surface_in(&place.planned), 0.0);
    assert_eq!(retry.settings.stepdown, 1.0);
    for depth in [1.0, 2.0, 3.0, 4.0] {
        assert!(
            retry.segments.windows(2).any(|pair| pair[1].is_cut() && pair.iter().all(|seg| (seg.to()[2] + depth).abs() < 1e-6)),
            "missing cut at depth {depth}, first moves {:?}", retry.segments.iter().take(10).collect::<Vec<_>>()
        );
    }
    let mut unproven = partial.clone();
    super::take_material(&mut unproven, job, &levels[1].spec, &place, None, &[]);
    assert_eq!(unproven.depth_at(4.0, 0.0), 0.0);
}

#[test]
fn stepped_pocket_mismatched_arc_chords_need_a_real_step_wall() {
    use super::plan::{StepLinks, union_floors};
    use cam_core::geom::P2;
    use cam_core::region::Region;
    // A circular step and a separate pocket across 0.01 mm of retained
    // metal. Both gaps are below the chord-matching allowance.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":60,"width":40,"height":10,"body_name":"Plate"}));
    for (name, x, r, z) in [("Shelf", 20.0, 12.0, 8.0), ("Well", 20.0, 6.0, 6.0), ("Beyond", 37.01, 5.0, 7.0)] {
        run(&mut s, "solid.cylinder", json!({"base":[x,20,z],"radius":r,"height":6,"body_name":name}));
        run(&mut s, "solid.combine", json!({"target":"Plate","tools":[name],"operation":"cut"}));
    }
    s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
    run(&mut s, "cam.job.create", json!({"stock":[60,40,10],"tool_diameter":3.0,"material":"softwood"}));
    let job = s.cam.as_ref().unwrap();
    let body = super::plan::body_for_setup(&s, job, 0, "cam.plan").unwrap();
    let links = StepLinks::new(&body, &job.frame);
    let faces = super::machinable_faces(&body, &job.frame);
    let at = |depth: f64| {
        let &(index, _) = faces.iter().find(|(_, z)| (*z + depth).abs() < 1e-6).unwrap();
        super::operation_face(&body, index, &job.frame).unwrap()
    };
    let (shelf, well, beyond) = (at(2.0), at(4.0), at(3.0));
    let mut rings = well.region.loops().to_vec();
    // Split each chord again with a 5 micron inset midpoint. Endpoints
    // (including the actual seam vertices) still belong to the B-rep.
    for ring in &mut rings {
        *ring = ring
            .iter()
            .zip(ring.iter().cycle().skip(1))
            .flat_map(|(&a, &b)| {
                let p = P2::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
                let d = p.dist(P2::new(-10.0, 0.0));
                [a, P2::new(p.x - 0.005 * (p.x + 10.0) / d, p.y - 0.005 * p.y / d)]
            })
            .collect();
    }
    let adjusted = Region::new(rings);
    assert!(!super::plan::adjoining_floors(&shelf.region, &adjusted));
    let union = union_floors(vec![(shelf.index, shelf.region.clone()), (well.index, adjusted)], &links).unwrap();
    assert_eq!(union.loops().len(), 1);
    assert!((union.area() - shelf.outer.area()).abs() < 1e-5);
    assert!(union.contains(P2::new(-10.0, 0.0)));
    assert!(!union.contains(P2::new(2.005, 0.0)));
    assert!(union_floors(vec![(shelf.index, shelf.region), (beyond.index, beyond.region)], &links).is_err());
}

#[test]
fn stepped_pocket_rest_identity_and_reference_order() {
    use crate::cmd::cam_plan::{op_key, specs_geometry_equal};
    let mut s = three_terraces(28);
    run(&mut s, "cam.plan", json!({"auto_load":false}));
    let rest = s.cam_plan.as_ref().unwrap().ops.iter().find(|r| r.spec.op == "rest" && !r.spec.member_faces.is_empty()).unwrap().spec.clone();
    let mut next = rest.clone();
    next.tool = Some(3);
    assert_ne!(op_key(&rest), op_key(&next));
    assert!(!specs_geometry_equal(&rest, &next));
    next.tool = rest.tool;
    next.reference_tool = Some(4);
    assert_ne!(op_key(&rest), op_key(&next));
    assert!(!specs_geometry_equal(&rest, &next));
    let check = crate::cmd::cam_rest::check_level_reference;
    assert!(check(s.cam.as_ref().unwrap(), &rest).is_err());
    // During a proposal edit the preceding reference is still a plan row.
    run(&mut s, "cam.plan.set", json!({"id": rest.id, "tool":rest.tool}));
    run(&mut s, "cam.plan.accept", json!({}));
    let mut job = s.cam.as_ref().unwrap().clone();
    job.setup.operations.reverse();
    assert!(check(&job, &rest).is_ok());
    let i = job.operations.iter().position(|r| r.id == rest.id).unwrap();
    job.operations.swap(i, 0);
    assert!(check(&job, &rest).is_err());
}

#[test]
fn stepped_pocket_pencil_respects_live_surface_and_partial_last_step() {
    use crate::cmd::cam_rest::{Stroke, stroke_segments};
    use cam_core::geom::P2;
    let settings = cam_core::Settings { stepdown: 0.75, ..Default::default() };
    let strokes = [Stroke { pts: vec![P2::ORIGIN, P2::new(2.0, 0.0)], length_mm: 2.0, place: 0 }];
    let segments = stroke_segments(&settings, -1.0, 3.0, &strokes).unwrap();
    let planes: Vec<_> = segments.windows(2).filter(|w| w[1].is_cut() && w[0].to()[0] != w[1].to()[0]).map(|w| w[1].to()[2]).collect();
    assert_eq!(planes, vec![-1.75, -2.5, -3.0]);
}

#[test]
fn stepped_pocket_explicit_region_edit_drops_inferred_members() {
    let mut s = three_terraces(28);
    run(&mut s, "cam.plan", json!({"auto_load":false}));
    run(&mut s, "cam.plan.accept", json!({}));
    let job = s.cam.as_ref().unwrap();
    let well = job.setup.operations.iter().find(|o| o.op == "pocket" && o.member_faces.len() == 1).unwrap();
    let id = well.id.clone();
    run(&mut s, "cam.toolpath.set", json!({"id":id,"region":{"kind":"face","loops":[]}}));
    let changed = s.cam.as_ref().unwrap().setup.operations.iter().find(|o| o.id == id).unwrap();
    assert!(changed.member_faces.is_empty());
}

#[test]
fn stepped_pocket_attachment_reuse_matches_replay_through_release() {
    use crate::cmd::cam_stock::StockModel;
    use cam_core::geom::{Bounds, P2};
    use cam_core::region::Region;
    let square = |r: f64| Region::rect(Bounds { min: P2::new(-r, -r), max: P2::new(r, r) });
    let part = square(3.0);
    let mut stock = StockModel::blank([18.0, 18.0, 8.0]);
    let mut prefix = vec![stock.clone()];
    stock.cut_disc(P2::ORIGIN, 1.4, 2.0);
    prefix.push(stock.clone());
    let trench = square(5.0).difference(&part).unwrap();
    stock.cut_region(&trench, 6.0);
    prefix.push(stock.clone());
    stock.cut_region(&trench, 8.0);
    prefix.push(stock);
    let fresh: Vec<_> = prefix.iter().map(|s| super::job::stock_part_attachment(s, &part, false, false, false)).collect();
    assert_eq!(fresh.first(), Some(&super::job::Attachment::Held));
    assert_eq!(fresh.last(), Some(&super::job::Attachment::Detached));
    assert_eq!(super::job::flat_prefix_readings(&prefix, &part), fresh);
}

#[test]
fn stepped_pocket_repeated_arcs_share_only_identical_flat_sweeps() {
    use crate::cmd::cam_field::{ArcGeom, Field, SweptCut};
    let mut field = Field::default();
    let mut cut = SweptCut::flat_const([1.0, 0.0], [0.0, 1.0], 0.4, 0.0, 1.0);
    let arc = ArcGeom { center: [0.0, 0.0], radius: 1.0, a0: 0.0, sweep: std::f64::consts::FRAC_PI_2, r_tol: 0.0 };
    cut.arc = Some(arc);
    cut.chord_err = 1.0 - 0.5_f64.sqrt();
    field.push_swept_cut(cut);
    field.rebuild_swept_index();
    cut.d_hi_a = 2.0;
    cut.d_hi_b = 2.0;
    field.push_swept_cut(cut);
    assert_eq!(field.subcell_capsules, vec![cut]);
    cut.arc = Some(ArcGeom { sweep: -3.0 * arc.sweep, ..arc });
    field.push_swept_cut(cut);
    cut.clip_idx = Some(0);
    field.push_swept_cut(cut);
    assert_eq!(field.subcell_capsules.len(), 3);
}

#[test]
fn wall_options_round_trip_and_unproven_finish_falls_back_to_flat() {
    let mut s = outside_and_inside("M3", None);
    run(
        &mut s,
        "cam.toolpath.set",
        json!({"id":"outline","smart_seam":true,"overlap":0.4}),
    );
    let flat = operation(s.cam.as_ref().expect("job"), "outline").segments.clone();
    run(&mut s, "cam.toolpath.set", json!({"id":"outline","finish_leads":true}));
    assert_eq!(
        operation(s.cam.as_ref().expect("job"), "outline").segments,
        flat,
        "no roughing proof"
    );
    // Reproduce a planner-assigned power limit, then pin exactly the same
    // number by hand. The latter must disable scheduling and ring scaling.
    let spec = s.doc_mut().cam.as_mut().expect("setup").operations.iter_mut().find(|s| s.id == "opening").expect("opening");
    spec.cut.feed = Some(700.0);
    spec.power_feed = spec.cut.feed;
    run(&mut s, "cam.toolpath.set", json!({"id":"opening","corner_feed":true}));
    let job = s.cam.as_ref().expect("job");
    let opening = operation(job, "opening");
    let spec = job.setup.operations.iter().find(|s| s.id == "opening").expect("opening");
    assert!(spec.corner_feed);
    let rates = |op: &cam_core::model::Operation| {
        op.segments.iter().filter_map(|seg| match seg {
            cam_core::model::Segment::Feed { feed, .. } => Some(*feed),
            cam_core::model::Segment::Arc { feed, .. } => Some(feed.unwrap_or(op.settings.feed)),
            _ => None,
        }).filter(|&f| f != op.settings.plunge).collect::<Vec<_>>()
    };
    assert_eq!(opening.settings.feed, 700.0);
    assert!(!opening.settings.pin_feed);
    assert!(rates(opening).iter().all(|&f| f <= 700.0));
    assert!(rates(opening).iter().any(|&f| f < 0.65 * opening.settings.feed));
    let (_, out) = post_forced(&mut s, "corner-schedule");
    assert_eq!(out["readback"]["round_trip"], true);
    run(&mut s, "cam.toolpath.set", json!({"id":"opening","cut":{"feed":700.0}}));
    let pinned = operation(s.cam.as_ref().expect("job"), "opening");
    assert!(pinned.settings.pin_feed);
    assert!(rates(pinned).iter().all(|&f| f == 700.0));
}

#[test]
fn automatic_finish_leads_require_clear_stock_and_bench() {
    use crate::cmd::{cam_keepout, cam_stock::StockModel, cam_verify::Target};
    use cam_core::geom::{Bounds, P2};
    use cam_core::ops::{ContourRequest, Side};
    use cam_core::region::Region;
    let s = traceable();
    let mut job = s.cam.expect("job");
    let mut tool = job.tool_for(None).expect("tool").clone();
    tool.flute_length = None;
    tool.overall_length = Some(tool.tool.flute_length + 10.0);
    let area = |a: f64| Region::rect(Bounds::new(P2::new(-a, -a), P2::new(a, a)));
    let square = area(15.0);
    let mut req = ContourRequest::new("wall", &tool.tool, tool.settings, &square, Side::Outside, -0.3);
    req.smart_seam = true;
    req.radial_engagement = Some(0.1);
    let size = [80., 80., 10.];
    let mut stock = StockModel::blank(size);
    let tris = [
        [[-15., -15., 0.], [15., -15., 0.], [15., 15., 0.]],
        [[-15., -15., 0.], [15., 15., 0.], [-15., 15., 0.]],
    ];
    let (part, _) = Target::build(&tris, size, 0.1).expect("map");
    let candidate =
        |job: &super::CamJob, stock: &StockModel| super::plan::checked_finish_leads(job, &tool, &req, Some(stock), Some(&part));
    assert!(candidate(&job, &stock).is_none());
    stock.cut_region(&area(35.0).difference(&square).expect("waste"), 1.0);
    let clear = candidate(&job, &stock).expect("flat with room in cleared waste");
    let [x, y, _] = clear.segments[0].to();
    job.fixtures.push(cam_keepout::KeepOut {
        name: "vise".into(),
        shape: cam_keepout::Shape::Box {
            min: [x - 5., y - 5., -1.],
            max: [x + 5., y + 5., 4.],
        },
        role: cam_keepout::Role::Fixture,
        plate_hole: String::new(),
        margin: 0.,
    });
    assert!(candidate(&job, &stock).is_none());
}

#[test]
fn finish_lead_envelope_uses_resolved_flute() {
    use crate::cmd::cam_keepout::{KeepOut, Part, Role, Shape};
    let job = traceable().cam.expect("job");
    let mut tool = job.tool_for(None).expect("tool").clone();
    tool.flute_length = None;
    tool.overall_length = Some(tool.tool.flute_length + 10.0);
    let env = super::plan::envelope_of(&tool, &job.machine);
    let jaw = KeepOut {
        name: "low jaw".into(),
        shape: Shape::Box { min: [-0.1, -0.1, -0.2], max: [0.1, 0.1, 0.1] },
        role: Role::Fixture, plate_hole: String::new(), margin: 0.0,
    };
    assert_eq!(jaw.hit([0., 0., 0.], &env).unwrap().part, Part::Flute);
}

#[test]
fn polygon_roughing_provenance_requires_the_same_region() {
    let (mut s, top) = plate_with_hole(8.0);
    run(&mut s, "cam.job.create", json!({
        "face": {"body":"Plate","index":top}, "material":"aluminum_6061", "tool_diameter":3.175
    }));
    for (id, x, stock) in [("rough", -16., 0.2), ("other", 6., 0.), ("finish", -16., 0.)] {
        run(&mut s, "cam.toolpath.add", json!({
            "op":"contour", "side":"inside", "depth":1.0, "id":id, "stock_to_leave":stock,
            "region":{"polygon":[[x,-10.],[x+10.,-10.],[x+10.,10.],[x,10.]]}
        }));
    }
    let job = s.cam.as_ref().unwrap();
    assert!(operation(job, "other").settings.feed < operation(job, "finish").settings.feed);
}

#[test]
fn wave5_wall_reach_is_measured_at_the_perimeter() {
    let job = traceable().cam.expect("job");
    let mut t = job.tool_for(None).unwrap().clone();
    t.tool.diameter = 3.175;
    t.shank = 3.175;
    t.tool.flute_length = 12.;
    let check = |tool: &super::JobTool, op: &str, top| super::plan::flute_depth_refusal("housing", op, tool, 29.8, top);
    assert!(check(&t, "pocket", -0.5).unwrap().contains("29.30"));
    assert!(check(&t, "pocket", -18.).is_none());
    assert!(check(&t, "drill", -0.5).is_none());
    t.shank = 2.175;
    assert!(check(&t, "pocket", -0.5).is_none());
}

#[test]
fn wave11_adaptive_proposal_verifies_and_reads_back() {
    for strategy in ["auto", "adaptive", "raster", "offset"] {
        let (mut s, _) = pocketed_plate();
        let plan = run(&mut s, "cam.plan", json!({"strategy":strategy,"auto_load":false}));
        if strategy == "adaptive" {
            assert!(plan["ops"].as_array().unwrap().iter().any(|o| o["kind"] == "adaptive"), "{plan}");
        }
        run(&mut s, "cam.plan.accept", json!({}));
        let job = s.cam.as_ref().unwrap();
        let face = &job.operations[0];
        let pocket = &job.operations[1];
        assert_eq!(face.settings.retract_z, job.settings.safe_z);
        assert_eq!(face.segments.last().unwrap().to()[2], job.settings.safe_z);
        assert_eq!(pocket.segments.first().unwrap().to()[2], job.settings.safe_z);
        assert_eq!(job.operations.last().unwrap().settings.retract_z, job.settings.retract_z);
        let check = run(&mut s, "cam.verify", json!({}));
        assert_eq!(check["failures"], 0, "{strategy} {}", check["findings"]);
        let path = scratch("wave11").join(format!("{strategy}.nc"));
        let result = run(&mut s, "cam.gcode.export", json!({"path":path}));
        assert_eq!(result["readback"]["round_trip"], true, "{result}");
        assert_eq!(result["readback"]["same_findings"], true);
    }
}

#[test]
fn wave11_adaptive_settings_and_single_start() {
    let (mut s, top) = plate_with_pocket();
    run(
        &mut s,
        "cam.job.create",
        json!({"face":{"body":"Plate","index":top},"tool_diameter":3.175,
        "stock":[60,40,8],"face_allowance":0.0,"rpm":9000,"feed":889,"plunge":381,"material":"aluminum_6061"}),
    );
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op":"adaptive","region":{"loops":[2]},"depth":3.,
        "stepdown":0.45,"stepover":0.65,"rpm":8200.}),
    );
    let op = &s.cam.as_ref().unwrap().operations[0];
    assert_eq!((op.settings.stepover, op.settings.stepdown), (0.65, 0.45));
    let path = scratch("wave11-custom").join("custom.nc");
    let out = run(&mut s, "cam.gcode.export", json!({"path":path}));
    let text = std::fs::read_to_string(path).unwrap();
    assert_eq!(out["readback"]["round_trip"], true, "{out}");
    assert_eq!(text.lines().filter(|l| l.starts_with("M3 ")).collect::<Vec<_>>(), vec!["M3 S8200"]);
    assert!(text.contains("M3 S8200\nG4 S3"));
}

#[test]
fn wave11_stepped_adaptive_is_a_rest_predecessor() {
    use solidcraft_doc::cam::CamOperation;
    let rough = CamOperation {
        id: "r".into(),
        op: "adaptive".into(),
        tool: Some(2),
        setup: 1,
        member_faces: vec![4, 8],
        face: Some(4),
        depth: Some(3.),
        ..Default::default()
    };
    let mut rest = CamOperation { id: "s".into(), op: "rest".into(), tool: Some(3), reference_tool: Some(2), ..rough.clone() };
    assert!(crate::cmd::cam_rest::is_level_reference(&rest, &rough));
    rest.setup = 0;
    assert!(!crate::cmd::cam_rest::is_level_reference(&rest, &rough));
}

#[test]
fn wave11_strokes_chain_only_in_a_clear_corridor() {
    use crate::cmd::cam_rest::{Stroke, chain_strokes};
    use crate::cmd::cam_stock::StockModel;
    use cam_core::geom::P2;
    let settings = cam_core::Settings::default();
    let strokes = [0., 2., 4.].map(|x| Stroke { pts: vec![P2::new(x, 0.), P2::new(x + 1., 0.)], length_mm: 1., place: 0 });
    let mut stock = StockModel::blank([30., 30., 8.]);
    stock.cut_disc(P2::ORIGIN, 10., 2.);
    let lifts = |proof| {
        chain_strokes(&settings, 0., 1., &strokes, proof, None).unwrap().iter().filter(|s| !s.is_cut() && s.to()[2] >= settings.safe_z).count()
    };
    let room = cam_core::region::Region::rect(cam_core::geom::Bounds::new(P2::new(-10., -10.), P2::new(10., 10.)));
    assert!(lifts(Some((&stock, 1., &room))) < lifts(None));
    let repeated = chain_strokes(&settings, 0., 3., &strokes[..1], Some((&stock, 1., &room)), None).unwrap();
    assert_eq!(repeated.iter().filter(|s| !s.is_cut() && s.to()[2] >= settings.safe_z).count(), 2);
    let levels: Vec<_> = repeated.iter().filter(|s| s.is_cut() && s.to()[0] == 1.).map(|s| s.to()[2]).collect();
    assert_eq!(levels, [-1., -2., -3.]);
}

#[test]
fn wave11_wall_finish_skips_the_roughers_cleared_interior() {
    let (mut s, top) = plate_with_pocket();
    run(&mut s, "cam.job.create", json!({
        "face":{"body":"Plate","index":top}, "material":"aluminum_6061", "tools":[
            {"number":1,"kind":"flat","diameter":3.175,"flutes":2,"flute_length":12,"overall_length":38,"shank":3.175,
             "rpm":10000,"feed":800,"plunge":250,"stepdown":1.0,"stepover":0.5},
            {"number":2,"kind":"flat","diameter":2,"flutes":2,"flute_length":10,"overall_length":38,"shank":3.175,
             "rpm":10000,"feed":600,"plunge":200,"stepdown":0.8,"stepover":0.4}
        ]
    }));
    let plan = run(&mut s, "cam.plan", json!({"auto_load":false,"strategy":"adaptive"}));
    let rows = plan["ops"].as_array().unwrap();
    let row = rows.iter().find(|r| r["stage"] == "finish" && r["kind"] == "pocket").unwrap();
    run(&mut s, "cam.plan.accept", json!({}));
    let ops = &s.cam.as_ref().unwrap().operations;
    let i = ops.iter().position(|o| o.id == row["id"].as_str().unwrap()).unwrap();
    assert_ne!(ops[i - 1].tool, ops[i].tool);
    assert_eq!(ops[i - 1].settings.retract_z, s.cam.as_ref().unwrap().settings.retract_z);
    let wall = &ops[i].segments;
    assert!(wall.iter().any(|s| s.is_cut()));
    assert!(wall.iter().filter(|s| s.is_cut()).all(|s| {
        let [x, y, _] = s.to();
        x.abs().max(y.abs()) >= 7.
    }));
    let path = scratch("wave11-wall").join("finish.nc");
    let out = run(&mut s, "cam.gcode.export", json!({"path":path}));
    assert_eq!(out["readback"]["round_trip"], true);
    assert_eq!(out["readback"]["same_findings"], true);
}

#[test]
fn wave11_auto_selects_a_faster_deep_adaptive_cut() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":60,"width":40,"height":10,"body_name":"Plate"}));
    run(&mut s, "solid.box", json!({"length":26,"width":20,"height":9,"corner":[17,10,3],"body_name":"Pocket"}));
    run(&mut s, "solid.combine", json!({"target":"Plate","tools":["Pocket"],"operation":"cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"tool_diameter":3.175,"material":"aluminum_6061","face_allowance":0,"stock":[60,40,10]}));
    let offset = run(&mut s, "cam.plan", json!({"strategy":"offset","auto_load":false}));
    let auto = run(&mut s, "cam.plan", json!({"strategy":"auto","auto_load":false}));
    let first = &auto["ops"][0];
    assert_eq!(first["kind"], "adaptive");
    assert_eq!(first["coverage"]["keeps_claim"], true);
    assert!(first["est_seconds"].as_f64().unwrap() < offset["ops"][0]["est_seconds"].as_f64().unwrap());
    run(&mut s, "cam.plan.accept", json!({}));
    assert_eq!(run(&mut s, "cam.verify", json!({}))["failures"], 0);
    let path = scratch("wave11-auto").join("adaptive.nc");
    let out = run(&mut s, "cam.gcode.export", json!({"path":path}));
    assert_eq!(out["readback"]["round_trip"], true);
    assert_eq!(out["readback"]["same_findings"], true);
    assert_eq!(out["readback"]["faults"], json!([]));
}

#[test]
fn wave11_island_discovery_uses_the_requested_entry() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":60,"width":40,"height":8,"body_name":"Plate"}));
    for (name, length, width, x, y) in [("Pocket", 40, 26, 10, 7), ("A", 5, 6, 19, 17), ("B", 5, 6, 36, 17)] {
        run(&mut s, "solid.box", json!({"length":length,"width":width,"height":5,"corner":[x,y,6],"body_name":name}));
    }
    run(&mut s, "solid.combine", json!({"target":"Pocket","tools":["A","B"],"operation":"cut"}));
    run(&mut s, "solid.combine", json!({"target":"Plate","tools":["Pocket"],"operation":"cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({"tool_diameter":3.175,"material":"aluminum_6061","face_allowance":0,"stock":[60,40,8]}));
    let plan = run(&mut s, "cam.plan", json!({"strategy":"adaptive","auto_load":false}));
    assert_eq!(plan["ops"][0]["kind"], "adaptive");
    run(&mut s, "cam.plan.accept", json!({}));
    assert_eq!(run(&mut s, "cam.verify", json!({}))["failures"], 0);
    let path = scratch("wave11-islands").join("islands.nc");
    let out = run(&mut s, "cam.gcode.export", json!({"path":path}));
    assert_eq!(out["readback"]["round_trip"], true);
    assert_eq!(out["readback"]["same_findings"], true);
}

#[test]
fn wave11_adaptive_inherits_job_and_rack_cut_limits() {
    for rack in [false, true] {
        let (mut s, top) = plate_with_pocket();
        let mut create = json!({
            "face":{"body":"Plate","index":top},"stock":[60,40,8],"face_allowance":0.,
            "tool_diameter":3.175,"material":"aluminum_6061","stepdown":0.75,"stepover":0.65
        });
        if rack {
            create["tools"] = json!([{"number":1,"kind":"flat","diameter":3.175,"flutes":2,
                "flute_length":12,"overall_length":38,"shank":3.175,"stepdown":0.5,"stepover":0.45}]);
            create.as_object_mut().unwrap().remove("tool_diameter");
        }
        run(&mut s, "cam.job.create", create);
        let result = run(&mut s, "cam.toolpath.add", json!({"op":"adaptive","region":{"loops":[2]},"depth":3.}));
        let cut = &result["job"]["operations"][0]["cut"];
        let (down, over) = if rack { (0.5, 0.45) } else { (0.75, 0.65) };
        assert_eq!(cut["stepdown"], down);
        assert_eq!(cut["stepover"], over);
        assert_eq!(run(&mut s, "cam.verify", json!({}))["failures"], 0);
    }
}

#[test]
fn wave11_proposed_adaptive_respects_a_pinned_rack_stepdown() {
    // At 7 mm this qualifies for a power-derived adaptive depth above
    // the ordinary stepdown. The operator's rack limit must still win.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":60,"width":40,"height":10,"body_name":"Plate"}));
    run(&mut s, "solid.box", json!({"length":20,"width":20,"height":9,"corner":[20,10,3],"body_name":"Pocket"}));
    run(&mut s, "solid.combine", json!({"target":"Plate","tools":["Pocket"],"operation":"cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    run(&mut s, "cam.job.create", json!({
        "stock":[60,40,10],"face_allowance":0.,
        "material":"aluminum_6061","tools":[{"number":1,"kind":"flat","diameter":3.175,"flutes":2,
        "flute_length":12,"overall_length":38,"shank":3.175,"stepdown":0.5,"stepover":1.5}]
    }));
    let proposal = run(&mut s, "cam.plan", json!({"strategy":"adaptive","auto_load":false}));
    let first = &proposal["ops"][0];
    assert_eq!(first["kind"], "adaptive");
    assert!(first["stepdown"].as_f64().unwrap() <= 0.5);
    run(&mut s, "cam.plan.accept", json!({}));
    assert!(s.cam.as_ref().unwrap().operations[0].settings.stepdown <= 0.5);
}

#[test]
fn wave11_wall_finish_cuts_a_standing_forty_micron_floor() {
    use crate::cmd::cam_stock::StockModel;
    use cam_core::geom::P2;
    let (mut s, top) = plate_with_pocket();
    run(&mut s, "cam.job.create", json!({
        "face":{"body":"Plate","index":top},"stock":[60,40,8],"face_allowance":0.,
        "material":"aluminum_6061","tool_diameter":3.175
    }));
    run(&mut s, "cam.toolpath.add", json!({"op":"pocket","id":"rough","region":{"loops":[2]},"depth":3.,"stock_to_leave":0.2}));
    let job = s.cam.as_ref().unwrap();
    let mut finish = job.setup.operations[0].clone();
    finish.id = "wall".into();
    finish.after = Some("rough".into());
    finish.cut.stock_to_leave = None;
    let interior = |depth| {
        let mut stock = StockModel::blank(job.stock.size);
        stock.cut_disc(P2::ORIGIN, 16., depth);
        let (op, _) = super::plan::plan_proposed(job, &finish, Some(&stock), None, "cam.plan").unwrap();
        op.segments.iter().any(|s| {
            let [x, y, z] = s.to();
            s.is_cut() && x.abs().max(y.abs()) < 7. && z <= -2.999
        })
    };
    assert!(interior(2.96));
    assert!(!interior(3.));
}

#[test]
fn wave11_removing_last_link_restores_full_retract() {
    let (mut s, _) = pocketed_plate();
    run(&mut s, "cam.plan", json!({"strategy":"offset","auto_load":false}));
    run(&mut s, "cam.plan.accept", json!({}));
    while s.cam.as_ref().unwrap().operations.len() > 2 {
        let last = s.cam.as_ref().unwrap().operations.len() - 1;
        run(&mut s, "cam.toolpath.remove", json!({"index":last}));
    }
    let job = s.cam.as_ref().unwrap();
    assert_eq!(job.operations[0].settings.retract_z, job.settings.safe_z);
    run(&mut s, "cam.toolpath.remove", json!({"index":1}));
    let job = s.cam.as_ref().unwrap();
    assert_eq!(job.operations.len(), 1);
    let last = &job.operations[0];
    assert_eq!(last.settings.retract_z, job.settings.retract_z);
    assert_eq!(last.segments.last().unwrap().to()[2], job.settings.retract_z);
}
