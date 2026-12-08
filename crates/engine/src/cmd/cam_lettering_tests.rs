//! Lettering: a V-bit is a **cone**, and `engrave` and `vcarve` are the two ways it cuts.
//!
//! The numbers here are all one formula. A cone whose point is `d` mm below the surface is
//! `tip_radius + d·tan(α/2)` mm wide there, so a **commanded groove width** `w` is the depth
//! `(w/2 − tip_radius) / tan(α/2)`, and a **region half-width** `R` is the depth
//! `(R − tip_radius) / tan(α/2)`. The bit below is a 30° engraving bit with a 0.2 mm flat at its
//! point, so `tan(15°) = 0.26795` and `cot = 3.7321`.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-cam-{}-{name}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    dir
}

/// A 100 × 60 × 10 box, selected whole: the job then comes from its top face.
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

/// A trace-only or lettering-only job always leaves material standing away from the cut, which is
/// what the check rightly calls `MISSED_MATERIAL`: the operator who asked for one groove has not
/// planned the rest of the blank. Posting is therefore forced — the operator is the authority on
/// their own machine — and what these tests hold the file to is what it writes.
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

/// A 100 × 60 × 10 plastic plate with the blank's top exactly on the part's top, run with a 30°
/// engraving bit: Ø3.175 mm at the waist, a Ø0.2 mm flat at the point, 15 mm of flute.
fn lettered() -> Session {
    let mut s = boxed();
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "acrylic"}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{
            "number": 1, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
            "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
            "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 5.0, "stepover": 0.1
        }]}),
    );
    s
}

/// The simulated blank at the end of the program, as the simulator leaves it: the same field
/// `cam.sim.field` reads and the viewport's mesh is built from, rebuilt here from the moves the
/// simulation timed — so a test can read a whole cross-section cell by cell.
fn simulated(s: &Session) -> crate::cmd::cam_field::Field {
    let sim = s.cam_sim.as_ref().expect("a simulation was reset");
    let mut grid = crate::cmd::cam_field::Field::at_cell(sim.stock, sim.cell_mm);
    crate::cmd::cam_field::advance(&sim.moves, &mut grid, 0.0, sim.seconds);
    grid
}

/// The simulated depth at a point of the stock frame, mm: the cell that holds the point.
fn depth_at(f: &crate::cmd::cam_field::Field, x: f64, y: f64) -> f64 {
    let [cw, ch] = f.cell_size();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let i = ((x + f.width / 2.0) / cw).floor().clamp(0.0, (f.nx - 1) as f64) as usize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let j = ((y + f.height / 2.0) / ch).floor().clamp(0.0, (f.ny - 1) as f64) as usize;
    f.depth[j * f.nx + i]
}

/// Every `Z` word a posted program writes on a **cutting** move (`G1`), in order.
fn cut_z_words(text: &str) -> Vec<f64> {
    let mut out = Vec::new();
    for line in text.lines() {
        let mut words = line.split_whitespace();
        if words.next() != Some("G1") {
            continue;
        }
        for w in words {
            if let Some(v) = w.strip_prefix('Z').and_then(|v| v.parse::<f64>().ok()) {
                out.push(v);
            }
        }
    }
    out
}

/// A closed boundary to follow at a stated groove width, and no depth: at a given tip angle the
/// width **is** the depth.
fn engrave_rectangle(s: &mut Session, id: &str, width: f64) {
    run(
        s,
        "cam.toolpath.add",
        json!({
            "op": "engrave", "id": id, "width": width, "entry": "plunge",
            "region": {"polygon": [[-5.0, -3.0], [5.0, -3.0], [5.0, 3.0], [-5.0, 3.0]]}
        }),
    );
}

/// A T-shaped channel: 3 mm wide on the left, 1 mm wide on the right, so one operation cuts a
/// region whose own width changes 3:1 and the depth has to change with it.
const T_CHANNEL: [[f64; 2]; 8] = [[-6.0, -1.5], [0.0, -1.5], [0.0, -0.5], [6.0, -0.5], [6.0, 0.5], [0.0, 0.5], [0.0, 1.5], [-6.0, 1.5]];

fn t_polygon(arm: f64) -> Vec<Vec<f64>> {
    let half = arm / 2.0;
    [[-6.0, -1.5], [0.0, -1.5], [0.0, -half], [6.0, -half], [6.0, half], [0.0, half], [0.0, 1.5], [-6.0, 1.5]]
        .iter()
        .map(|p| vec![p[0], p[1]])
        .collect()
}

fn add_vcarve(s: &mut Session, id: &str, polygon: Vec<Vec<f64>>) {
    run(s, "cam.toolpath.add", json!({"op": "vcarve", "id": id, "entry": "plunge", "region": {"polygon": polygon}}));
}

fn notes_of(view: &Value) -> String {
    view["job"]["operations"][0]["notes"].as_array().expect("notes").iter().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n")
}

/// **The commanded width is the groove the simulation shows, and its walls slope.**
///
/// A 0.6 mm groove from a 30° bit with a 0.2 mm flat is `(0.3 − 0.1) / 0.26795 = 0.7464` mm deep.
/// The cross-section across one of the rectangle's edges has to show both numbers, and a profile
/// that steps down as it goes inwards — a cone's flank — rather than a trench with vertical sides,
/// which is what the same request planned as a flat cutter produced.
#[test]
fn an_engraving_cuts_the_width_it_was_given_with_sloped_walls() {
    let mut s = lettered();
    engrave_rectangle(&mut s, "groove", 0.6);
    let notes = notes_of(&job(&mut s));
    assert!(notes.contains("0.600 mm wide groove"), "the plan does not say what it cuts: {notes}");
    assert!(notes.contains("0.746 mm deep"), "the derived depth is not the formula's: {notes}");

    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.05, "stock": [24.0, 16.0, 4.0]}));
    run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);

    // Across the rectangle's top edge at x = 0, far from either side: the groove is where the depth
    // leaves zero, and its width is what was commanded — to within a cell of 0.05 mm.
    let (mut lo, mut hi, mut deepest) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
    for k in 0..400 {
        #[allow(clippy::cast_precision_loss)]
        let y = 2.4 + k as f64 * 0.0025;
        let d = depth_at(&f, 0.0, y);
        if d > 0.005 {
            lo = lo.min(y);
            hi = hi.max(y);
        }
        deepest = deepest.max(d);
    }
    let width = hi - lo;
    eprintln!(
        "engrave measured: groove {width:.3} mm wide (commanded 0.6), deepest {deepest:.3} mm (derived 0.746), straddles the line at {lo:.3}..{hi:.3}"
    );
    assert!((width - 0.6).abs() <= 0.05, "the groove is {width:.3} mm wide, and 0.6 mm was commanded");
    assert!((deepest - 0.7464).abs() <= 0.05, "the groove is {deepest:.3} mm deep, and 0.746 was derived");
    // The drawn edge is inside the groove, not beside it.
    assert!(lo < 3.0 && hi > 3.0, "the groove does not straddle the line at y = 3: {lo:.3}..{hi:.3}");

    // **Sloped, not vertical.** Halfway from the groove's centre to its edge the cone is still
    // cutting, at a fraction of the depth: a cylinder of the same waist takes a flat floor to a
    // vertical wall, so this is the number that tells the two apart.
    let centre = (lo + hi) / 2.0;
    let halfway = depth_at(&f, 0.0, centre + 0.15);
    assert!(halfway > 0.10 && halfway < 0.55, "the wall is not sloped: 0.15 mm out from the centre the depth is {halfway:.3} mm of {deepest:.3}");
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
    let mut levels: Vec<i64> = (0..=24).map(|k| (depth_at(&f, 0.0, lo + k as f64 * (width / 24.0)) * 1000.0).round() as i64).collect();
    levels.dedup();
    assert!(levels.len() >= 4, "the groove has {} depth level(s) across it, so the wall is a step: {levels:?}", levels.len());
}

/// **A V-carve's depth is derived from the region's width, so a region wider in one place is deeper
/// there.**
///
/// The 3 mm arm asks for `(1.5 − 0.1) × 3.7321 = 5.223` mm and the 1 mm arm for
/// `(0.5 − 0.1) × 3.7321 = 1.493` mm. Both are measured off the simulated blank and both are
/// predicted by `depth = (R − tip_radius) / tan(α/2)`, `R` the largest circle that fits there.
#[test]
fn a_vcarve_cuts_deeper_where_the_region_is_wider() {
    let mut s = lettered();
    add_vcarve(&mut s, "carve", T_CHANNEL.iter().map(|p| vec![p[0], p[1]]).collect());
    let notes = notes_of(&job(&mut s));
    assert!(notes.contains("depth varies"), "the plan does not say its depth varies: {notes}");
    assert!(notes.contains("5.22"), "the widest pass is not the formula's depth: {notes}");
    // The shallowest pass the plan makes: one stepover in from the boundary, so the depth is
    // `step / tan(α/2)` = 0.1 × 3.7321 = 0.373 mm — the whole reason the bottom of a V-carve is a
    // ridge rather than a floor.
    assert!(notes.contains("0.373 mm at its narrowest pass"), "the plan does not state its shallowest pass: {notes}");

    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.02, "stock": [20.0, 12.0, 7.0]}));
    run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);

    // The middle of each arm, along the line the region's medial axis runs.
    let (mut wide, mut narrow) = (0.0_f64, 0.0_f64);
    for k in 0..80 {
        #[allow(clippy::cast_precision_loss)]
        let x = -5.0 + k as f64 * 0.05;
        wide = wide.max(depth_at(&f, x, 0.0));
        narrow = narrow.max(depth_at(&f, -x, 0.0));
    }
    let tan = 15.0_f64.to_radians().tan();
    let predicted_wide = (1.5 - 0.1) / tan;
    let predicted_narrow = (0.5 - 0.1) / tan;
    assert!((predicted_wide - 5.2249).abs() < 1e-3, "{predicted_wide}");
    assert!((predicted_narrow - 1.4928).abs() < 1e-3, "{predicted_narrow}");
    // Within a cell: a cell beside the axis is one flank-step shallow of it, and the deepest pass
    // stands a thousandth of a millimetre inside the medial axis so the offset is not empty.
    let tol = 0.02 / tan;
    assert!((wide - predicted_wide).abs() <= tol, "the 3 mm arm is {wide:.3} mm deep in the simulation, and {predicted_wide:.3} was predicted");
    assert!(
        (narrow - predicted_narrow).abs() <= tol,
        "the 1 mm arm is {narrow:.3} mm deep in the simulation, and {predicted_narrow:.3} was predicted"
    );
    assert!(wide > narrow * 2.0, "the carve is not deeper in the wider arm: {wide:.3} vs {narrow:.3}");
    eprintln!(
        "vcarve measured: 3 mm arm {wide:.3} mm (predicted {predicted_wide:.3}), 1 mm arm {narrow:.3} mm (predicted {predicted_narrow:.3}), plan says {notes}"
    );

    // **And the shallow end of the same carve.** A V-carve's surface is the cone's own flank, so at
    // any point `depth = R · cot`, `R` the distance to the wall and `cot = 1/tan(α/2)` — the card's
    // `depth = R / tan(α/2)` with the tip flat's radius only capping the deepest point under it.
    // Three points up the wide arm's wall, measured on the same mesh: 0.65, 2.52 and 4.39 mm
    // predicted at 0.175, 0.675 and 1.175 mm in from the wall. A flat cutter would show one depth
    // for all three; a uniform trench would show none of them.
    let mut ramp = Vec::new();
    for d in [0.175_f64, 0.675, 1.175] {
        let measured = depth_at(&f, -3.0, 1.5 - d);
        let predicted = d / tan;
        assert!(
            (measured - predicted).abs() <= 0.20,
            "{d:.3} mm in from the wide arm's wall the simulation is {measured:.3} mm deep, and R · cot = {predicted:.3}"
        );
        ramp.push(measured);
    }
    assert!(*ramp.first().unwrap_or(&0.0) < wide / 4.0, "the flank is not shallower than the axis: {ramp:?} vs {wide:.3}");
    eprintln!("vcarve flank measured 0.175/0.675/1.175 mm in from the wall: {ramp:?} mm (predicted 0.65 / 2.52 / 4.39)");
}

/// A V-carve of a region with a part narrower than the bit's own flat: the carve is made, and the
/// part it cannot reach is **named** — the width, the bit, and what to change — rather than
/// silently skipped or cut through.
#[test]
fn a_region_narrower_than_the_bit_is_reported_by_width_and_bit() {
    let mut s = lettered();
    add_vcarve(&mut s, "narrow", t_polygon(0.15));
    let notes = notes_of(&job(&mut s));
    assert!(notes.contains("0.15 mm across"), "the finding does not name the width: {notes}");
    assert!(notes.contains("Ø0.200 mm flat"), "the finding does not name the bit: {notes}");
    eprintln!("narrow-region finding: {notes}");
}

/// **A text sketch becomes a groove, and the groove the mesh shows is the width that was
/// commanded — with sloping walls, not a trench the bit's waist wide.**
///
/// The region is the letters' own closed outlines, read from the sketch as it stands: the plan's
/// cutting moves are the glyph boundary, and the mesh is measured *across* one of them — the
/// deepest point on the move, the flank a little way out, and nothing at all a cell beyond the
/// commanded half-width.
#[test]
fn an_engraving_follows_a_text_sketch() {
    let mut s = boxed();
    // `solid.box` stands its corner at the origin, so the 100 × 60 plate's centre is (50, 30): the
    // label is drawn about that centre, which is where the stock's own centre lands. The text is on
    // a plane parallel to the plate's own top face (z = 10), which is the face the job machines: a
    // text on another height would be a drawing of nothing this job can cut.
    let sketch = run(&mut s, "sketch.create", json!({"name": "Label", "plane": "XY", "offset": "10"}))["sketch"].as_u64().expect("a sketch id");
    run(&mut s, "sketch.text", json!({"text": "HI", "at": [44.0, 27.0], "height": 6.0}));
    run(&mut s, "sketch.finish", json!({}));

    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "acrylic"}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{
            "number": 1, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
            "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
            "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 5.0
        }]}),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "engrave", "id": "letters", "width": 0.6, "entry": "plunge", "region": {"sketch": sketch}}));
    let view = job(&mut s);
    let placed = &view["job"]["operations"][0];
    assert_eq!(placed["region"]["kind"], "sketch", "the operation does not cut the sketch: {placed}");
    let notes = notes_of(&view);
    assert!(notes.contains("0.600 mm wide groove"), "the text was not engraved at the stated width: {notes}");

    // Every cutting move is at one Z: an engraving is a constant-depth groove.
    let path = run(&mut s, "cam.path", json!({}));
    let cuts = cuts_of(&path, "letters");
    assert!(!cuts.is_empty(), "the text planned no cut at all");
    let mut zs: Vec<i64> = cuts.iter().filter_map(|m| m["end"][2].as_f64()).filter(|z| *z < -1e-6).map(|z| (z * 1000.0).round() as i64).collect();
    zs.sort_unstable();
    zs.dedup();
    assert_eq!(zs, vec![-746], "an engraving is one depth, and these are the cutting Zs: {zs:?}");

    // **The mesh across the letterform.** The longest cut in "HI" is a straight stem edge; take
    // its midpoint and step off the normal. The cone's own flank is what the depths show: full
    // depth on the axis, a fraction of it 0.15 mm out, and nothing past the commanded 0.3 mm
    // half-width plus a cell.
    run(&mut s, "cam.sim.reset", json!({"cell_mm": 0.05, "stock": [24.0, 16.0, 4.0]}));
    run(&mut s, "cam.sim.run", json!({}));
    let f = simulated(&s);
    let xy = |m: &Value| [m["start"][0].as_f64().unwrap_or(0.0), m["start"][1].as_f64().unwrap_or(0.0)];
    let end = |m: &Value| [m["end"][0].as_f64().unwrap_or(0.0), m["end"][1].as_f64().unwrap_or(0.0)];
    let longest = cuts
        .iter()
        .filter(|m| m["kind"] != "rapid")
        .max_by(|a, b| {
            let la = (end(a)[0] - xy(a)[0]).hypot(end(a)[1] - xy(a)[1]);
            let lb = (end(b)[0] - xy(b)[0]).hypot(end(b)[1] - xy(b)[1]);
            la.partial_cmp(&lb).unwrap_or(std::cmp::Ordering::Equal)
        })
        .expect("a cut");
    let (a, b) = (xy(longest), end(longest));
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = dx.hypot(dy).max(1e-9);
    let (mx, my) = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0);
    let (nx, ny) = (-dy / len, dx / len);
    let on_axis = depth_at(&f, mx, my);
    let flank = depth_at(&f, mx + 0.15 * nx, my + 0.15 * ny);
    let outside = depth_at(&f, mx + 0.36 * nx, my + 0.36 * ny);
    assert!((on_axis - 0.7464).abs() <= 0.05, "the groove is {on_axis:.3} mm deep on the line, and 0.746 was derived");
    eprintln!(
        "text engrave measured: on the glyph edge {on_axis:.3} mm deep, 0.15 mm off it {flank:.3} mm, 0.36 mm off it {outside:.3} mm — the walls slope and the groove is 0.6 mm wide"
    );
    assert!(flank > 0.30 && flank < 0.70, "0.15 mm off the line the groove is {flank:.3} mm deep: the wall is vertical, not sloped");
    assert!(outside < 0.05, "0.36 mm off the line — a cell beyond the 0.3 mm half-width — the mesh is still cut {outside:.3} mm deep");
}

/// **Posted programs: constant Z on the engrave, real Z variation on the carve.** The file is what
/// the machine reads, so the check is on the file's own `Z` words on `G1` lines.
#[test]
fn the_posted_engrave_holds_one_z_and_the_posted_carve_varies() {
    let mut s = lettered();
    engrave_rectangle(&mut s, "groove", 0.6);
    let (engraved, out) = post_forced(&mut s, "engrave-z");
    assert_eq!(out["readback"]["round_trip"], true, "the engraving does not read back: {out}");
    let mut zs = cut_z_words(&engraved);
    zs.sort_by(f64::total_cmp);
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    assert_eq!(zs.len(), 1, "an engraving is one Z on every cutting move, and the file has {zs:?}");
    assert!((zs[0] + 0.7464).abs() < 0.01, "the engraving's Z is {} and 0.746 was derived", zs[0]);
    eprintln!("posted engrave Z words: {zs:?}");

    // The same plate with the carve instead: the depths are the region's own, so the file carries
    // several of them.
    let mut s = lettered();
    add_vcarve(&mut s, "carve", T_CHANNEL.iter().map(|p| vec![p[0], p[1]]).collect());
    let (carved, out) = post_forced(&mut s, "carve-z");
    assert_eq!(out["readback"]["round_trip"], true, "the carve does not read back: {out}");
    let mut zs = cut_z_words(&carved);
    zs.sort_by(f64::total_cmp);
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    assert!(zs.len() >= 3, "a V-carve's depth varies with the region and the file has {} Z(s): {zs:?}", zs.len());
    let deepest = zs.first().copied().expect("a Z");
    let shallowest = zs.last().copied().expect("a Z");
    assert!(deepest < -5.0, "the carve does not reach the widest arm's depth: {deepest}");
    assert!(shallowest > -1.6 && shallowest < -0.3, "the carve has no shallow pass: {shallowest}");
    eprintln!("posted carve Z words ({} distinct): {zs:?}", zs.len());
}
// --- the post gate on a lettering job --------------------------------------------------------

/// The card's fixture: a plate with `HI` drawn on its top face as a sketch, and a 30° engraving bit
/// with a Ø0.2 mm flat at its point. The sketch stays the source of truth — nothing here turns the
/// letters into solid geometry.
fn lettered_sketch() -> (Session, u64) {
    let mut s = boxed();
    let sketch = run(&mut s, "sketch.create", json!({"name": "Label", "plane": "XY", "offset": "10"}))["sketch"].as_u64().expect("a sketch id");
    run(&mut s, "sketch.text", json!({"text": "HI", "at": [44.0, 27.0], "height": 6.0}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "cam.job.create", json!({"face_allowance": 0.0, "material": "acrylic"}));
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [{
            "number": 1, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
            "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
            "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 5.0, "stepover": 0.1
        }]}),
    );
    (s, sketch)
}

/// A refusal, as the engine's own words.
fn refused(s: &mut Session, id: &str, p: Value) -> String {
    match s.execute(id, &p) {
        Ok(v) => panic!("{id} {p} was accepted: {v}"),
        Err(e) => e.to_string(),
    }
}

/// The gouge moves a check counted, and its verdict: the two numbers the post gate is built from.
fn gate(check: &Value) -> (String, u64) {
    (check["verdict"].as_str().unwrap_or("?").to_string(), check["checked"]["gouge_moves"].as_u64().unwrap_or(u64::MAX))
}

/// **A lettering job posts with no override, and the check calls no gouge.**
///
/// The design carries no groove — the letters are sketch curves — so every engraved move used to be
/// material taken out of the plate: 194 gouges and a post only through `force: true`. The groove is
/// the drawing, and the check is told its own floor by the operation that cuts it.
#[test]
fn an_engraved_sketch_verifies_clean_and_posts_without_force() {
    let (mut s, sketch) = lettered_sketch();
    run(&mut s, "cam.toolpath.add", json!({"op": "engrave", "id": "letters", "width": 0.6, "entry": "plunge", "region": {"sketch": sketch}}));
    let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.1}));
    eprintln!("engrave verdict {} / {:?}", check["verdict"], check["checked"]);
    assert_eq!(gate(&check), ("OK".to_string(), 0), "a groove the plan states is not a gouge: {check}");
    // The limits say which cut was excused and to what depth, so a clean verdict is not a silent one.
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(limits.contains("`letters` is an engraving"), "the declaration is named: {limits}");
    assert!(limits.contains("0.746"), "and says the depth it excused: {limits}");

    let path = scratch("lettering-post").join("hi.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": path}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let _ = std::fs::remove_file(&path);
    assert!(out["bytes"].as_u64().unwrap_or(0) > 0, "{out}");
    assert!(!text.contains("POSTED OVER A FAILED CHECK"), "the file carries no override: {text}");
    assert!(text.lines().any(|l| l.starts_with("G1") && l.contains("Z-0.746")), "the groove the plan states: {text}");
}

/// **A V-carve on the same sketch posts as well**, its depth varying with the letters' own width:
/// the check is told the surface the carve leaves cell by cell, so the cone meeting the letters'
/// walls is the drawing and only a cut below it is a gouge.
#[test]
fn a_vcarve_on_a_text_sketch_verifies_clean_and_posts_without_force() {
    let (mut s, sketch) = lettered_sketch();
    run(&mut s, "cam.toolpath.add", json!({"op": "vcarve", "id": "carve", "entry": "plunge", "region": {"sketch": sketch}}));
    let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.1}));
    eprintln!("vcarve verdict {} / {:?}", check["verdict"], check["checked"]);
    assert_eq!(gate(&check), ("OK".to_string(), 0), "a carve that fills its own region is not a gouge: {check}");
    let limits = check["limits"].as_array().expect("limits").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(limits.contains("`carve` is a V-carve"), "the declaration is named: {limits}");

    let path = scratch("lettering-carve").join("hi-carve.nc").to_string_lossy().to_string();
    let out = run(&mut s, "cam.gcode.export", json!({"path": path}));
    let text = std::fs::read_to_string(&path).expect("the program was written");
    let _ = std::fs::remove_file(&path);
    assert!(out["bytes"].as_u64().unwrap_or(0) > 0, "{out}");
    assert!(!text.contains("POSTED OVER A FAILED CHECK"), "the file carries no override: {text}");
    assert!(cut_z_words(&text).iter().any(|z| *z < -1.0), "the carve reaches the letters' widest depth: {text}");
}

/// **Both at once, the way the card's fixture is built**, and a pocket through the same letters is
/// still a gouge: the declaration excuses the operation that made it and nothing else.
#[test]
fn a_lettering_job_posts_and_a_pocket_through_the_letters_is_still_a_gouge() {
    let (mut s, sketch) = lettered_sketch();
    run(&mut s, "cam.toolpath.add", json!({"op": "engrave", "id": "letters", "width": 0.6, "entry": "plunge", "region": {"sketch": sketch}}));
    run(&mut s, "cam.toolpath.add", json!({"op": "vcarve", "id": "carve", "entry": "plunge", "region": {"sketch": sketch}}));
    let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.1}));
    assert_eq!(gate(&check), ("OK".to_string(), 0), "the engrave and the carve are both the drawing: {check}");

    // A pocket 2 mm into the plate, over a square that straddles the letters, with a cutter that
    // fits in it. The design carries no pocket, so it is a gouge of the part however clean the
    // engraving and the carve beside it are — a declaration is not a licence for the next row.
    run(
        &mut s,
        "cam.tools.set",
        json!({"tools": [
            {
                "number": 1, "kind": "engraving", "diameter": 3.175, "shank": 3.175,
                "tip_angle": 30.0, "tip_diameter": 0.2, "flute_length": 15.0, "overall_length": 40.0,
                "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 5.0, "stepover": 0.1
            },
            {
                "number": 2, "kind": "flat", "diameter": 1.0, "shank": 3.175,
                "flute_length": 15.0, "overall_length": 40.0,
                "rpm": 12000.0, "feed": 400.0, "plunge": 150.0, "stepdown": 1.0, "stepover": 0.4
            }
        ]}),
    );
    let square = vec![vec![-4.0, -2.0], vec![2.0, -2.0], vec![2.0, 2.0], vec![-4.0, 2.0]];
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "id": "through", "tool": 2, "depth": 2.0, "entry": "plunge", "region": {"polygon": square}}),
    );
    let refused_check = run(&mut s, "cam.verify", json!({"cell_mm": 0.1}));
    let (verdict, gouges) = gate(&refused_check);
    assert_eq!(verdict, "GOUGE", "a pocket the design does not carry is a gouge: {refused_check}");
    assert!(gouges > 0, "and it names moves: {refused_check}");
    let findings = refused_check["findings"].as_array().expect("findings");
    assert!(
        findings.iter().any(|f| f["kind"] == "gouge" && f["op"] == "through"),
        "the finding names the pocket and not the lettering: {refused_check}"
    );
    // The post gate refuses it, which is the whole point of the fix: the override is for the
    // operator's own decision, not the only way to post letters.
    let path = scratch("lettering-pocket").join("bad.nc").to_string_lossy().to_string();
    let why = refused(&mut s, "cam.gcode.export", json!({"path": path}));
    assert!(why.contains("GOUGE") || why.contains("gouge"), "the gate refuses in its own words: {why}");
}

/// **Past the bit's reach the gate still refuses, naming the numbers.** A region narrower than the
/// flat at the bit's point has no carve in it at all, and a carve deeper than the blank it is cut
/// from is not a carve either: both are refusals with the millimetres in them, before any program
/// exists — the declaration excuses the groove a plan really cuts, never a cut no plan can make.
#[test]
fn a_carve_past_the_bits_reach_is_still_refused_with_its_numbers() {
    let (mut s, _) = lettered_sketch();
    // 0.15 mm across, end to end, against a Ø0.200 mm flat: the tip cannot enter it at all.
    let narrow = vec![vec![-3.0, -0.075], vec![3.0, -0.075], vec![3.0, 0.075], vec![-3.0, 0.075]];
    let why = refused(&mut s, "cam.toolpath.add", json!({"op": "vcarve", "id": "narrow", "entry": "plunge", "region": {"polygon": narrow}}));
    eprintln!("narrow carve refusal: {why}");
    assert!(why.contains("0.15 mm across"), "the width is named: {why}");
    assert!(why.contains("Ø0.200 mm"), "and the bit's own flat: {why}");

    // A 20 mm-wide region whose carve is capped deeper than the 10 mm plate: the plan refuses the
    // floor with both numbers rather than writing a program that cuts into the table.
    let wide = vec![vec![-10.0, -10.0], vec![10.0, -10.0], vec![10.0, 10.0], vec![-10.0, 10.0]];
    let why = refused(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "vcarve", "id": "deep", "flat_depth": 12.0, "entry": "plunge", "region": {"polygon": wide}}),
    );
    eprintln!("deep carve refusal: {why}");
    assert!(why.contains("12.000"), "the depth asked for is named: {why}");
    assert!(why.contains("10.000"), "and the blank it would run past: {why}");
    assert!(why.contains("`deep`"), "and the operation: {why}");
}

/// **A carve deeper than the cone's own flank is still told to the operator.** Past the depth its
/// cone reaches, the bit is a cylinder: the bottom of the carve is a flat as wide as the bit, not
/// the point the drawing asks for. The plan says so in its own note, the check does not call that
/// flat a gouge, and the number it reports is the cap that made it.
#[test]
fn a_carve_past_the_cones_flank_says_what_it_could_not_cut() {
    let mut s = lettered();
    // The cone reaches its Ø3.175 mm waist 5.553 mm down; a 6 mm cap is past it, and inside the
    // 10 mm plate and the 15 mm flute, so the carve is made and the note is what says what it is.
    let wide = vec![vec![-10.0, -10.0], vec![10.0, -10.0], vec![10.0, 10.0], vec![-10.0, 10.0]];
    run(&mut s, "cam.toolpath.add", json!({"op": "vcarve", "id": "flat", "flat_depth": 6.0, "entry": "plunge", "region": {"polygon": wide}}));
    let notes = notes_of(&job(&mut s));
    eprintln!("flank-capped carve notes: {notes}");
    assert!(notes.contains("flat_depth 6.000 mm caps it"), "the cap is named: {notes}");
    assert!(notes.contains("3.175 mm wide flat"), "and the flat it leaves instead of the point: {notes}");
    let check = run(&mut s, "cam.verify", json!({"cell_mm": 0.1}));
    assert_eq!(gate(&check), ("OK".to_string(), 0), "a flat the plan states is still the drawing: {check}");
}
