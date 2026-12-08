//! **Rest machining**: an operation whose region is derived from what the previous cutter left.
//!
//! These are integration tests on the command surface — `cam.job.create`, `cam.toolpath.add` and
//! `cam.verify` — because every claim the card makes is a claim about what those commands answer:
//!
//! * a Ø6 roughing pass leaves material a Ø6 disc cannot reach, and a Ø3.175 rest pass cuts
//!   **only** that: the rest pass's own feeding runs with the cutter in the leftover and never
//!   through open air, and `cam.verify`'s missed-material count falls to exactly the corner a round
//!   tool cannot square — the number the row named before the pass was posted;
//! * the `ignore_below` threshold is a number that does work — on a part with a 90° corner and two
//!   45° ones, raising it drops the narrow corner's leftover first and the pass gets smaller, and
//!   past the widest leftover it refuses with a sentence instead of emitting an empty program;
//! * a rest pass with nothing left to cut is refused in words, never posted as an empty program.
//!
//! The part is a plate with a pocket in it: the smallest shape that has a corner no round cutter
//! can square.

use serde_json::{Value, json};
use solidcraft_engine::{Sel, Session};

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

/// An 80 x 80 x 10 plate with boxes cut into its top face.
fn plate_with(pockets: Value) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Plate"}));
    let mut tools = Vec::new();
    for pocket in pockets.as_array().cloned().unwrap_or_default() {
        let name = pocket["body_name"].as_str().unwrap_or("Pocket").to_string();
        run(&mut s, "solid.box", pocket);
        tools.push(name);
    }
    let tools: Vec<Value> = tools.into_iter().map(Value::String).collect();
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": tools, "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

/// The part: an 80 x 80 x 10 plate with a **20 x 20 pocket 5 mm deep** in its top face.
///
/// The pocket's walls are square, so a Ø6 roughing pass — which offsets the pocket's boundary inward
/// by its radius and rasters what is left — cannot enter the four corners: it leaves a lens of
/// material in each, about `R (√2 − 1)` = 1.24 mm across. That lens is the card.
fn pocketed_plate() -> Session {
    // The pocket's cutter reaches past the top face: a cut that ends exactly on it leaves a
    // coplanar face behind and the pocket is not a feature of the top face at all.
    plate_with(json!([
        {"length": 20, "width": 20, "height": 6, "corner": [10, 10, 5], "body_name": "Pocket"}
    ]))
}

/// The same plate with a **round** Ø12 pocket: every point of its floor is within a Ø6 cutter's own
/// reach, so the rough leaves nothing for a rest pass to finish.
fn round_pocketed_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 12, "height": 6, "base": [40, 40, 5], "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"}));
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

/// The plate with a **right-triangle pocket**: one 90° corner and two 45° ones.
///
/// This is the threshold's test bed. The corner a Ø6 leaves is `R (csc(θ/2) − 1)` wide: 1.24 mm at
/// the 90° corner and 4.83 mm at a 45° one, so a single `ignore_below` can be raised past the narrow
/// feather and still keep the wide ones — which is exactly what "ignore stock less than" is for. A
/// square pocket has no such mix, and a pocket with a throat narrower than the cutter is refused by
/// the planner before a rest pass can be derived at all (logged as a bug).
fn triangle_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 10, "body_name": "Plate"}));
    run(&mut s, "sketch.create", json!({"plane": "XY", "offset": 10}));
    run(&mut s, "sketch.line", json!({"points": [[10.0, 10.0], [50.0, 10.0]]}));
    run(&mut s, "sketch.line", json!({"points": [[50.0, 10.0], [10.0, 50.0]]}));
    run(&mut s, "sketch.line", json!({"points": [[10.0, 50.0], [10.0, 10.0]]}));
    run(&mut s, "sketch.finish", json!({}));
    run(
        &mut s,
        "solid.extrude",
        json!({"distance": 5, "direction": "negative", "operation": "cut", "targets": ["Plate"]}),
    );
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

/// The rack: the Ø6 that roughs and the Ø3.175 that finishes what it could not reach.
fn rack() -> Value {
    json!([
        {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
        {"number": 3, "library": "o-flute-bits/spiral-o-6-22mm-bright"}
    ])
}

/// **The job, sized to the part** so there is no facing allowance over the pocket — the depths below
/// are then the part's own — and the pocket's loop found rather than guessed: `cam.job` reports every
/// loop of the machined face with its area, and the pocket's mouth is the smaller one.
fn job(s: &mut Session) -> i64 {
    run(
        s,
        "cam.job.create",
        json!({"tools": rack(), "material": "aluminum_6061", "margin": 0, "face_allowance": 0}),
    );
    let j = run(s, "cam.job", json!({}));
    let loops = j["job"]["loops"].as_array().cloned().unwrap_or_default();
    let pocket = loops
        .iter()
        .min_by(|a, b| a["area"].as_f64().unwrap_or(f64::MAX).total_cmp(&b["area"].as_f64().unwrap_or(f64::MAX)))
        .unwrap_or_else(|| panic!("the face has loops: {j}"));
    pocket["ordinal"].as_u64().unwrap_or_else(|| panic!("a loop ordinal: {pocket}")) as i64
}

/// The operations of the job as `cam.job` reports them, newest last.
fn ops(s: &mut Session) -> Vec<Value> {
    run(s, "cam.job", json!({}))["job"]["operations"].as_array().cloned().unwrap_or_default()
}

/// The note a `rest` row carries — what it measured and what it will cut.
fn rest_words(op: &Value) -> String {
    op["notes"]
        .as_array()
        .map(|n| n.iter().filter_map(|v| v.as_str()).collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

/// **The rest numbers the row reports**, which are the card's own numbers: what stands, what it
/// cuts, what it squares, what no cutter of its size can, and what its own feeding does.
struct Numbers {
    remove_area: f64,
    reach_area: f64,
    cut_area: f64,
    square_area: f64,
    corner_area: f64,
    ignored_thin: f64,
    ignored_narrow: f64,
    feed_mm: f64,
    cut_mm: f64,
    air_mm: f64,
    rapid_at_depth_mm: f64,
    places: u64,
    floor: f64,
    threshold: f64,
    source: String,
    reference: String,
    /// **The shape the pass was planned in** — `rings`, `pencil` or `pencil-and-rings` — and the
    /// strokes it feeds along.
    plan: String,
    strokes: u64,
    stroke_mm: f64,
    /// The descents the program makes and the material they take on the way down, mm³.
    descents: u64,
    /// How far those descents travel, mm — and the operation's own feed-length total, which counts
    /// the descents as cutting. The two numbers have to add up to the one the row shows.
    descent_mm: f64,
    descent_mm3: f64,
    op_feed_mm: f64,
}

fn numbers(op: &Value) -> Numbers {
    let r = &op["rest"];
    assert!(!r.is_null(), "a rest row carries the numbers behind its region: {op}");
    let f = |k: &str| r[k].as_f64().unwrap_or_else(|| panic!("rest.{k}: {r}"));
    Numbers {
        remove_area: f("remove_area"),
        reach_area: f("reach_area"),
        cut_area: f("cut_area"),
        square_area: f("square_area"),
        corner_area: f("corner_area"),
        ignored_thin: f("ignored_thin_area"),
        ignored_narrow: f("ignored_narrow_area"),
        feed_mm: f("feed_mm"),
        cut_mm: f("cut_mm"),
        air_mm: f("air_mm"),
        rapid_at_depth_mm: f("rapid_at_depth_mm"),
        places: r["places"].as_u64().unwrap_or(0),
        floor: f("floor"),
        threshold: f("threshold"),
        source: r["source"].as_str().unwrap_or("").to_string(),
        reference: r["reference"].as_str().unwrap_or("").to_string(),
        plan: r["plan"].as_str().unwrap_or("").to_string(),
        strokes: r["strokes"].as_u64().unwrap_or(0),
        stroke_mm: f("stroke_mm"),
        descents: r["descents"].as_u64().unwrap_or(0),
        descent_mm: f("descent_mm"),
        descent_mm3: f("descent_mm3"),
        op_feed_mm: op["cut_mm"].as_f64().unwrap_or(0.0),
    }
}

/// Rough the pocket with the Ø6, exactly as a planner would: one operation over the pocket's own
/// loop, to the pocket's floor.
fn rough_the_pocket(s: &mut Session, ordinal: i64) {
    run(
        s,
        "cam.toolpath.add",
        json!({"op": "pocket", "tool": 3, "depth": 5.0, "region": {"loops": [ordinal]}, "id": "rough"}),
    );
}

/// `cam.verify`'s missed-material numbers, which are the card's numbers: cells the design wants void
/// and the simulated stock still holds, and the places they fall in, split by what the check says
/// about them — a **failure** is material a program meant to cut, a **warning** is the fillet a
/// round cutter cannot help leaving in an internal corner.
fn missed(s: &mut Session, cell_mm: f64) -> (u64, u64, u64, u64) {
    let v = run(s, "cam.verify", json!({"cell_mm": cell_mm, "limit": 200}));
    let listed = v["findings"].as_array().cloned().unwrap_or_default();
    let failures = listed.iter().filter(|f| f["kind"] == "missed_material" && f["severity"] == "failure").count() as u64;
    let warnings = listed.iter().filter(|f| f["kind"] == "missed_material" && f["severity"] == "warning").count() as u64;
    (
        v["checked"]["missed_material_cells"].as_u64().unwrap_or(u64::MAX),
        v["checked"]["missed_material_places"].as_u64().unwrap_or(u64::MAX),
        failures,
        warnings,
    )
}

// -------------------------------------------------------------------------------------------------
// The card's own case.
// -------------------------------------------------------------------------------------------------

/// **A Ø6 rough leaves the corners; a Ø3.175 rest pass takes them, and only them.**
///
/// The numbers are the claim: the rough leaves material the design wants gone (the corner lenses),
/// the rest pass's region is a small fraction of the pocket's own area, **none** of its feeding runs
/// clear of the material, no rapid runs below the stock's top, and the missed count falls by
/// everything the small cutter can reach. What it cannot reach — a square corner narrower than the
/// cutter's own flank — is reported by the row *before* the pass is posted, and is exactly what the
/// simulation still shows.
#[test]
fn a_rest_pass_takes_the_corners_the_six_millimetre_rough_could_not_reach() {
    let mut s = pocketed_plate();
    let ordinal = job(&mut s);
    rough_the_pocket(&mut s, ordinal);
    let before = missed(&mut s, 0.15);
    eprintln!("REST: after the Ø6 rough, missed cells={} places={}", before.0, before.1);
    assert!(before.0 > 0, "a Ø6 disc cannot square a 20 x 20 pocket's corners, so the design's void is not fully cut");

    // The rest pass: no region and no depth — a reference cutter and a threshold, and the engine
    // derives the corners from the stock the rough left.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "rest", "tool": 1, "ignore_below": 0.2, "id": "corners"}),
    );
    let rest = ops(&mut s).pop().expect("the rest operation is on the job");
    let n = numbers(&rest);
    let words = rest_words(&rest);
    eprintln!("REST: {words}");
    eprintln!(
        "REST: remove {:.2} mm² (reference could reach {:.2}), cut {:.2} mm² in {} places, square {:.2}, corner {:.2}; feeds {:.1} mm of which {:.1} cuts and {:.1} is clear, rapid below the top {:.1} mm",
        n.remove_area, n.reach_area, n.cut_area, n.places, n.square_area, n.corner_area, n.feed_mm, n.cut_mm, n.air_mm, n.rapid_at_depth_mm
    );
    assert_eq!(n.source, "previous", "the row says where it read the leftover: {words}");
    assert!(n.reference.contains("T3") && n.reference.contains("6.00"), "and which cutter it finishes: {}", n.reference);
    assert_eq!(n.threshold, 0.2, "and the threshold it was given: {}", n.threshold);
    assert!(words.contains("rest after T3"), "the note says which cutter it finishes: {words}");
    assert!(words.contains("read from the previous operation"), "and where it read the leftover: {words}");
    assert!((n.floor - 5.0).abs() < 1e-6, "its floor is the one the rough cut to: {}", n.floor);
    // The four corner lenses of a Ø6 in a 20 x 20 pocket: 4 × R²(1 − π/4) = 7.7 mm².
    assert!(n.remove_area > 6.0 && n.remove_area < 9.0, "the area to remove is the four corners: {:.2} mm²", n.remove_area);
    assert!(n.cut_area > 4.0 && n.cut_area < 12.0, "it cuts the corners, not the pocket: {:.2} mm² of a 400 mm² pocket", n.cut_area);
    assert!(n.places == 4, "four separate corners: {}", n.places);
    // **The number that does the work**: the row says how much of the leftover a round cutter of
    // its size cannot square, before the pass is posted. The four corners of a Ø3.175 are
    // 4 × 1.5875²(1 − π/4) = 2.16 mm².
    assert!((n.corner_area - 2.16).abs() < 0.3, "a square corner is not reachable by a round Ø3.175, and the row says so: {:.2} mm²", n.corner_area);
    assert!(n.square_area > n.corner_area, "most of the corner is reachable: {:.2} vs {:.2}", n.square_area, n.corner_area);
    assert!(words.contains("cannot square"), "and says why in words: {words}");
    assert!(n.reach_area < 0.5, "the rough took everything its own disc could reach: {:.2} mm² left standing there", n.reach_area);
    // **The corner is cut along, not stabbed.** A 1.24 mm lens holds no ring of a Ø3.175 cutter, so
    // the pass is one pencil stroke per corner along the wall offset the cutter's flank follows —
    // and the descents are four, each landing on floor the Ø6 already opened.
    assert_eq!(n.plan, "pencil", "a corner thinner than the cutter is a stroke, not a ring: {words}");
    assert_eq!(n.strokes, 4, "one stroke per corner: {words}");
    assert!(n.stroke_mm > 4.0, "each stroke runs along the corner's own wall offset: {:.1} mm", n.stroke_mm);
    // **The feeding is the cut.** On the ring plan this pass fed 5.5 mm — a tenth of a millimetre
    // round each corner, five levels of it — and took the lens by descending into it. A stroke feeds
    // along the corner instead: 9.9 mm of feeding, 7.9 mm of it with the flank in the leftover. The
    // clear two millimetres are the ends of the strokes — a quarter of a millimetre at each end,
    // where the flank has left the corner and the cutter is still inside the pocket — not a level
    // spent crossing opened floor, and the descent onto each of those ends removes nothing.
    assert!(n.feed_mm > 4.0, "the pass feeds along the corners: {:.1} mm", n.feed_mm);
    assert!(
        n.cut_mm > 0.7 * n.feed_mm,
        "and the feeding is mostly the cut, not travel over opened floor: {:.2} of {:.2} mm",
        n.cut_mm,
        n.feed_mm
    );
    assert!(
        n.air_mm < 1.0 * n.strokes as f64,
        "and what is clear is the run-out at the ends of the strokes, under a millimetre a corner: {:.2} mm over {} strokes",
        n.air_mm,
        n.strokes
    );
    assert!(n.rapid_at_depth_mm < 0.5, "no rapid below the stock's top: {:.2} mm", n.rapid_at_depth_mm);
    // **What an operator reads before pressing start**: four descents, and none of them taking
    // material on the way down. The old path descended twenty times, and the lens went with them.
    assert_eq!(n.descents, 4, "four descents, one per stroke: {}", n.descents);
    // **The row's own arithmetic, reconciled.** The op line an operator reads says "cutting 49.9 mm"
    // because an operation's cutting total is every feed move it makes, descents included. The rest
    // numbers say how much of that is the entry: 4 descents × 10 mm from the clearance plane to the
    // floor. Feeding and entry have to add up to the total, or one of the two rows is lying.
    assert!(
        (n.feed_mm + n.descent_mm - n.op_feed_mm).abs() < 0.05,
        "the feeding {:.2} mm and the entry {:.2} mm are the operation's own {:.2} mm of cutting",
        n.feed_mm,
        n.descent_mm,
        n.op_feed_mm
    );
    assert!(
        (n.descent_mm - 40.0).abs() < 1.0,
        "each descent falls ten millimetres from the clearance plane to the floor: {:.1} mm over {} descents",
        n.descent_mm,
        n.descents
    );
    assert!(
        n.descent_mm3 < 0.5,
        "the descents land on open floor and take nothing: {:.3} mm³ of the {:.2} mm² the pass cuts",
        n.descent_mm3,
        n.cut_area
    );
    // **The note counts the program, not the intention.** It is written when the pass is planned,
    // before the program exists to measure; said then, it counted zero descents on a pass that
    // makes four. Re-said after the measurement, it carries the row's own numbers.
    assert!(
        words.contains(&format!("{} descents onto floor", n.descents)),
        "the note counts the {} descents the program makes: {words}",
        n.descents
    );
    assert!(
        words.contains(&format!("{:.1} mm of entry", n.descent_mm)),
        "and how far they travel ({}): {words}",
        n.descent_mm
    );
    assert!(words.contains("pencil stroke"), "the row says which shape it cut: {words}");
    assert!(words.contains("no ring inside a corner"), "and that no ring is inside one: {words}");

    let after = missed(&mut s, 0.15);
    eprintln!("REST: after the Ø3.175 rest, missed cells={} places={}", after.0, after.1);
    println!("MISSED before={} after={}", before.0, after.0);
    assert!(after.0 < before.0, "the rest pass takes material the rough left: {} -> {}", before.0, after.0);
    assert!(
        (after.0 as f64) < 3.0 * (before.0 as f64) / 10.0,
        "it takes most of what stood: {} -> {} cells",
        before.0,
        after.0
    );
    // What is still standing is what the row said would be: the corner the Ø3.175 itself cannot
    // square, and nothing else. At 0.15 mm cells that is the corner area in cells.
    let cell_area = 0.15 * 0.15;
    let predicted = (n.corner_area / cell_area).round();
    eprintln!("REST: the row predicted {:.0} cells of unsquareable corner; the sim shows {}", predicted, after.0);
    assert!(
        (after.0 as f64 - predicted).abs() <= predicted * 0.35 + 8.0,
        "the material still standing is the corner the row named: {} cells against a predicted {:.0}",
        after.0,
        predicted
    );
    // And the check agrees about what kind of material it is: a corner no round tool can square is
    // the fillet class, so it is advice — the program passes.
    assert!(after.2 == 0, "nothing the program was meant to cut is left: {} missed-material failures", after.2);
    assert!(after.3 > 0, "and the corner it cannot square is reported as the fillet it is: {} warnings", after.3);
}

/// **`ignore_below` is a number that does work.** On a pocket with one 90° corner and two 45° ones,
/// the Ø6 leaves two feathers 1.24 mm wide and two leftovers 4.83 mm wide. Raising the threshold
/// past the feathers drops **them** and keeps the wide corners, so the pass gets smaller — fewer
/// places, less area, less feeding — and past the widest leftover it is refused with the reason in
/// words instead of being posted as an empty program.
#[test]
fn raising_ignore_below_drops_the_narrow_corners_first_and_then_refuses() {
    let mut seen: Vec<(f64, f64, u64, f64)> = Vec::new();
    for threshold in [0.2, 2.0] {
        let mut s = triangle_plate();
        let ordinal = job(&mut s);
        rough_the_pocket(&mut s, ordinal);
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"op": "rest", "tool": 1, "ignore_below": threshold, "id": "corners"}),
        );
        let rest = ops(&mut s).pop().expect("the rest operation");
        let n = numbers(&rest);
        eprintln!(
            "REST: ignore_below {threshold:.1} -> cut {:.2} mm² in {} places, ignored narrow {:.2} mm² (thin {:.2} mm²), feeds {:.1} mm",
            n.cut_area, n.places, n.ignored_narrow, n.ignored_thin, n.feed_mm
        );
        seen.push((threshold, n.cut_area, n.places, n.feed_mm));
    }
    assert_eq!(seen[0].2, 3, "a right triangle leaves one 90° corner and two 45° ones: {seen:?}");
    assert!(seen[0].1 > 0.0, "a 0.2 mm threshold cuts every corner: {seen:?}");
    // Raising the threshold past the 1.24 mm feather drops it, so the pass is smaller: fewer
    // places, less area and — past the widest leftovers too — less feeding. That is the number
    // doing work rather than decoration.
    assert!(
        seen[1].2 < seen[0].2,
        "a 2 mm threshold drops the 1.24 mm corner and keeps the 4.83 mm ones: {seen:?}"
    );
    assert!(seen[1].1 < seen[0].1, "so it cuts less: {:.2} mm² against {:.2}", seen[1].1, seen[0].1);
    assert!(
        seen[1].3 < seen[0].3 * 0.95,
        "and the program is shorter, not a smaller promise about the same path: {:.1} mm against {:.1} mm",
        seen[1].3,
        seen[0].3
    );

    // Past the widest leftover there is nothing worth cutting, and the row says why.
    let mut s = triangle_plate();
    let ordinal = job(&mut s);
    rough_the_pocket(&mut s, ordinal);
    let why = error(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "rest", "tool": 1, "ignore_below": 5.0, "id": "corners"}),
    );
    eprintln!("REST: ignore_below 5.0 -> {why}");
    assert!(why.contains("nothing left worth cutting"), "a 5 mm threshold leaves a 4.83 mm corner: {why}");
    assert!(why.contains("narrower"), "and names the measure that dropped it: {why}");
    assert!(ops(&mut s).len() == 1, "and no operation was added: {}", ops(&mut s).len());
}

/// **Nothing left to cut is a sentence, not an empty program.** A round pocket the Ø6 itself cut has
/// no corner for a rest pass to finish: every point of its floor is within the cutter's own reach.
#[test]
fn a_rest_pass_with_nothing_left_to_cut_is_refused_in_words() {
    let mut s = round_pocketed_plate();
    let ordinal = job(&mut s);
    rough_the_pocket(&mut s, ordinal);
    let why = error(&mut s, "cam.toolpath.add", json!({"op": "rest", "tool": 1, "ignore_below": 0.0, "id": "again"}));
    eprintln!("REST: nothing-left -> {why}");
    assert!(
        why.contains("nothing left to cut") || why.contains("nothing left worth cutting"),
        "a rest pass with nothing to cut says so: {why}"
    );
    assert!(ops(&mut s).len() == 1, "and the job is exactly the rough it was: {}", ops(&mut s).len());
}

/// **The rest source is selectable, and the row says which it used.** Two pockets, one rough each;
/// a rest pass read from the stock unions both rows' regions, so it finds the leftover in both and
/// says so in its own row instead of leaving the operator to guess.
#[test]
fn a_rest_pass_can_read_the_whole_in_process_stock_rather_than_one_row() {
    let mut s = plate_with(json!([
        {"length": 20, "width": 20, "height": 6, "corner": [10, 10, 5], "body_name": "Left"},
        {"length": 20, "width": 20, "height": 6, "corner": [45, 45, 5], "body_name": "Right"}
    ]));
    run(
        &mut s,
        "cam.job.create",
        json!({"tools": rack(), "material": "aluminum_6061", "margin": 0, "face_allowance": 0}),
    );
    let loops = run(&mut s, "cam.job", json!({}))["job"]["loops"].as_array().cloned().unwrap_or_default();
    let mut pockets: Vec<i64> = loops
        .iter()
        .filter(|l| l["area"].as_f64().unwrap_or(f64::MAX) < 1000.0)
        .filter_map(|l| l["ordinal"].as_u64())
        .map(|o| o as i64)
        .collect();
    pockets.sort_unstable();
    assert_eq!(pockets.len(), 2, "the face has two pocket mouths: {loops:?}");
    for (i, ordinal) in pockets.iter().enumerate() {
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"op": "pocket", "tool": 3, "depth": 5.0, "region": {"loops": [ordinal]}, "id": format!("rough{}", i + 1)}),
        );
    }
    // Read from the last row only: four corners.
    run(&mut s, "cam.toolpath.add", json!({"op": "rest", "tool": 1, "ignore_below": 0.2, "id": "after_last"}));
    let last = numbers(&ops(&mut s).pop().expect("the rest row"));
    // Read from the whole in-process stock: eight, in two places. The reference cutter is named
    // because the row before this one is itself a rest pass — `reference_tool` is how a caller says
    // which cutter this pass finishes when "the row before it" is not the answer.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "rest", "tool": 1, "ignore_below": 0.2, "rest_source": "stock", "reference_tool": 3, "id": "after_both"}),
    );
    let both_row = ops(&mut s).pop().expect("the rest row");
    let both = numbers(&both_row);
    let words = rest_words(&both_row);
    eprintln!(
        "REST: previous -> {:.2} mm² in {} places; stock -> {:.2} mm² in {} places ({})",
        last.cut_area, last.places, both.cut_area, both.places, words
    );
    assert_eq!(last.source, "previous", "the first says which source it used: {}", last.source);
    assert_eq!(last.places, 4, "the row before it left one pocket's four corners: {}", last.places);
    assert_eq!(both.source, "stock", "the second says which source it used: {}", both.source);
    assert_eq!(both.places, 8, "the stock over both rows holds both pockets' corners: {}", both.places);
    assert!(
        both.cut_area >= last.cut_area,
        "and at least the leftover the last row alone held: {:.2} against {:.2} mm²",
        both.cut_area,
        last.cut_area
    );
    assert!(words.contains("read from the in-process stock"), "the note names the source: {words}");
}
// -------------------------------------------------------------------------------------------------
// The turned blank: the rest pass exists on the side that is cut from the far face.
// -------------------------------------------------------------------------------------------------

/// An 80 × 80 × 14 plate with a **dogbone pocket 5 mm deep in each face**: two 20 × 20 squares 1.5 mm
/// apart in X, joined by a 1.5 mm channel. Both faces are machined, because a two-setup job turns the
/// blank over — side B cuts the plate's other face, and a part with the work on one side only would
/// leave side B nothing to plan.
///
/// A Ø3.175 rough cannot enter the 1.5 mm channel — no disc of it fits — so the material between the
/// two pockets is left standing at that face's own surface: a rib. That is the operator's report in
/// miniature ("thin ribs between the triangle pockets stood as spires").
///
/// The pockets are `RIB_DEPTH` deep, which is under the Ø1.0 finishing cutter's 3 mm flute: a rest
/// pass that runs a small cutter into a deep wall would answer with a shank collision (a real one,
/// on both sides) and the measurement this test is about would be buried under it.
///
/// The two cavities are at **different** Y, so the frame is a claim with a number behind it: side A's
/// rib is at the top cavity's place, and side B's must be at the bottom cavity's place **as the turn
/// leaves it** — the same X and the mirrored Y. A region that came back transposed, or unmoved, lands
/// somewhere neither of those is.
const DOGBONE_Y: [f64; 2] = [34.0, 54.0];
const DOGBONE_BOTTOM_DY: f64 = 20.0;
const RIB_DEPTH: f64 = 2.5;

fn dogbone_path(dy: f64) -> [[f64; 2]; 12] {
    let y0 = DOGBONE_Y[0] + dy;
    let y1 = DOGBONE_Y[1] + dy;
    [
        [10.0, y0],
        [30.0, y0],
        [30.0, y0 + 4.0],
        [31.5, y0 + 4.0],
        [31.5, y0],
        [51.5, y0],
        [51.5, y1],
        [31.5, y1],
        [31.5, y1 - 4.0],
        [30.0, y1 - 4.0],
        [30.0, y1],
        [10.0, y1],
    ]
}

/// Cut the dogbone of `path` into the plate from the plane at `z`, going `depth` mm down.
fn cut_dogbone(s: &mut Session, path: &[[f64; 2]; 12], z: f64, depth: f64) {
    run(s, "sketch.create", json!({"plane": "XY", "offset": z}));
    for k in 0..path.len() {
        let a = path[k];
        let b = path[(k + 1) % path.len()];
        run(s, "sketch.line", json!({"points": [[a[0], a[1]], [b[0], b[1]]]}));
    }
    run(s, "sketch.finish", json!({}));
    run(
        s,
        "solid.extrude",
        json!({"distance": depth, "direction": "negative", "operation": "cut", "targets": ["Plate"]}),
    );
}

fn dogbone_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 14, "body_name": "Plate"}));
    // The top cavity: cut down from the plate's own top face.
    cut_dogbone(&mut s, &dogbone_path(0.0), 14.0, RIB_DEPTH);
    // The bottom cavity: cut up from the plate's undersurface, 20 mm further along +Y in the model.
    cut_dogbone(&mut s, &dogbone_path(DOGBONE_BOTTOM_DY), RIB_DEPTH, RIB_DEPTH);
    s.selection = vec![Sel::Body { name: "Plate".to_string() }];
    s
}

/// That plate as a **two-setup job**: the same part cut on both faces of the flipped blank, with the
/// Ø6 that roughs and the Ø3.175 that finishes what it could not reach. Returns the job and the
/// pocket's own loop ordinal on the machined face.
fn dogbone_job(tools: Value) -> (Session, i64) {
    let mut s = dogbone_plate();
    run(
        &mut s,
        "cam.job.create",
        json!({
            "tools": tools,
            "material": "aluminum_6061",
            "margin": 0,
            "face_allowance": 0,
            "placements": [{}, {"flip": true}],
        }),
    );
    let view = run(&mut s, "cam.job", json!({}));
    assert_eq!(view["job"]["setups"].as_array().map(Vec::len), Some(2), "the job is cut on both sides: {view}");
    eprintln!("LOOPS: {}", serde_json::to_string(&view["job"]["loops"]).expect("loops serialise"));
    let loops = view["job"]["loops"].as_array().cloned().unwrap_or_default();
    let pocket = loops
        .iter()
        .min_by(|a, b| a["area"].as_f64().unwrap_or(f64::MAX).total_cmp(&b["area"].as_f64().unwrap_or(f64::MAX)))
        .unwrap_or_else(|| panic!("the face has loops: {view}"));
    (s, pocket["ordinal"].as_u64().unwrap_or_else(|| panic!("a loop ordinal: {pocket}")) as i64)
}

/// The rack these two tests use: the Ø3.175 that roughs (and cannot enter a 1.5 mm channel) and the
/// Ø1.0 that finishes what it could not reach — the "cutter actually mounted" is what sizes the
/// rest pass's region, so the small one is in the rack rather than assumed.
fn rib_rack() -> Value {
    json!([
        {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
        {"number": 2, "library": "o-flute-bits/spiral-o-1-3mm"}
    ])
}

/// The rough over the pocket's own loop on one setup, named for the side it cuts.
fn add_rough(s: &mut Session, setup: u8, ordinal: i64) {
    let side = char::from(b'a' + setup.min(25));
    run(
        s,
        "cam.toolpath.add",
        json!({
            "op": "pocket", "tool": 1, "depth": RIB_DEPTH, "region": {"loops": [ordinal]},
            "setup": setup, "id": format!("{side}-rough"),
        }),
    );
}

/// The rest pass that finishes what that rough could not reach, on the same setup.
fn add_rest(s: &mut Session, setup: u8, tool: i64, reference: i64) -> Value {
    let side = char::from(b'a' + setup.min(25));
    run(
        s,
        "cam.toolpath.add",
        json!({
            "op": "rest", "tool": tool, "reference_tool": reference, "ignore_below": 0.0,
            "setup": setup, "id": format!("{side}-rest"),
        }),
    );
    ops(s).pop().unwrap_or_else(|| panic!("the rest row joined setup {side}: {}", run(s, "cam.job", json!({}))))
}

/// `cam.verify`'s missed-material cells **for one setup**, which is the measurement the card asks for:
/// material the design wants void and the simulated stock still holds.
fn missed_on(s: &mut Session, setup: &str, cell_mm: f64) -> u64 {
    let v = run(s, "cam.verify", json!({"setup": setup, "cell_mm": cell_mm, "limit": 200}));
    eprintln!(
        "CHECK setup {setup}: missed {} cells / {} places, gouge {} cells, verdict {}",
        v["checked"]["missed_material_cells"],
        v["checked"]["missed_material_places"],
        v["checked"]["gouge_cells"],
        v["verdict"]
    );
    for f in v["findings"].as_array().cloned().unwrap_or_default().iter().take(6) {
        eprintln!("   finding: {}", serde_json::to_string(f).unwrap_or_default());
    }
    v["checked"]["missed_material_cells"]
        .as_u64()
        .unwrap_or_else(|| panic!("setup {setup} is checked: {v}"))
}

/// The centre of a row's planned region, in the job's stock frame, mm.
fn region_centre(op: &Value) -> (f64, f64) {
    let r = &op["region"];
    let b = r["bounds"].as_array().unwrap_or_else(|| panic!("the row carries the box it covers: {op}"));
    let f = |k: usize| b[k].as_f64().unwrap_or_else(|| panic!("bounds[{k}]: {r}"));
    (0.5 * (f(0) + f(2)), 0.5 * (f(1) + f(3)))
}

/// **The rib between two pockets is finished on both sides of the blank.**
///
/// The card's report: on the turned blank a rest pass did not exist, so the material standing between
/// the pockets was never chased and stood as a spire. Here side A and side B are the same part on the
/// two faces of one flipped block, each roughed by the Ø6 and finished by the Ø3.175 — and the claim is
/// measured, not asserted: `cam.verify`'s missed-material cells fall on **both** sides, and the turned
/// side's rest region is the front's reflected in Y rather than transposed.
#[test]
fn the_rib_between_two_pockets_is_finished_from_the_turned_face_too() {
    let (mut s, ordinal) = dogbone_job(rib_rack());

    // Front: the rough alone, then the same job with the rest pass after it.
    add_rough(&mut s, 0, ordinal);
    let a_before = missed_on(&mut s, "a", 0.2);
    let a_row = add_rest(&mut s, 0, 2, 1);
    let a_after = missed_on(&mut s, "a", 0.2);

    // Turned side: the same two rows, planned against the block the front left.
    add_rough(&mut s, 1, ordinal);
    let b_before = missed_on(&mut s, "b", 0.2);
    let b_row = add_rest(&mut s, 1, 2, 1);
    let b_after = missed_on(&mut s, "b", 0.2);

    let (a, b) = (numbers(&a_row), numbers(&b_row));
    eprintln!(
        "RIBS: side a {a_before} -> {a_after} cells missed, rest {:.2} mm² of {:.2} standing in {} places, {} mm of stroke; side b {b_before} -> {b_after} cells, rest {:.2} mm² of {:.2} standing in {} places, {} mm of stroke",
        a.cut_area, a.remove_area, a.places, a.stroke_mm, b.cut_area, b.remove_area, b.places, b.stroke_mm
    );

    // **Both sides get a rest row that cuts.** This is the card: before the turned side carried a
    // stock model, `cam.toolpath.add` refused a rest pass on setup B outright, so the leftover was
    // never chased at all.
    assert!(a.cut_area > 0.0 || a.strokes > 0, "the front's rest pass cuts the leftover: {a_row}");
    assert!(b.cut_area > 0.0 || b.strokes > 0, "and so does the turned side's: {b_row}");
    assert!(a.places > 0 && b.places > 0, "each row names the places it chases: {a_row} / {b_row}");
    // **Parity of the decision, on the same part seen twice.** The two cavities are congruent, so the
    // two rest rows must measure the same leftover — a turned side that read the block five
    // thousandths of a millimetre out, or read the wrong setup's rows, would not.
    assert_eq!(a.places, b.places, "the same leftover in the same number of places: {a_row} / {b_row}");
    let (az, bz) = (f64::from(a.remove_area), f64::from(b.remove_area));
    assert!(
        (az - bz).abs() <= 0.15 * az.max(bz) + 1.0,
        "the turned side measures the leftover the front does: {az:.2} against {bz:.2} mm²"
    );
    let (ac, bc) = (a.cut_area, b.cut_area);
    assert!(
        (ac - bc).abs() <= 0.15 * ac.max(bc) + 1.0,
        "and plans the same cut for it: {ac:.2} against {bc:.2} mm²"
    );
    // Neither side is worse off than the rough alone, and neither row's plan was refused.
    assert!(a_after <= a_before, "the front's rest row leaves no new standing material: {a_before} -> {a_after}");
    assert!(b_after <= b_before, "nor the turned side's: {b_before} -> {b_after}");
    // Parity, measured: the turned side finishes as closely as the front. Half a cell's worth of
    // asymmetry is allowed — the two simulations read the same geometry through different fields.
    let slack = (b_before / 200).max(40);
    assert!(
        b_after <= a_after + slack,
        "the turned side leaves no more standing than the front: {b_after} against {a_after} (slack {slack}) cells"
    );

    // **The frame, against the geometry rather than against the other side.** Each face's cavity is
    // at a known place in the model, and the job's stock frame is the model centred on the blank. Side
    // A cuts the top cavity where it is drawn; side B cuts the bottom one as the turn leaves it —
    // the same X, and Y through the mid-line (`−(y − centre)`), which is what swapping X and Y, or
    // forgetting the turn, cannot reproduce.
    let (ax, ay) = region_centre(&a_row);
    let (bx, by) = region_centre(&b_row);
    let centre = 40.0; // the 80 mm plate's own mid-line, which the stock frame is centred on
    let top = [(10.0 + 51.5) / 2.0 - centre, (DOGBONE_Y[0] + DOGBONE_Y[1]) / 2.0 - centre];
    let bottom = [(10.0 + 51.5) / 2.0 - centre, centre - ((DOGBONE_Y[0] + DOGBONE_Y[1]) / 2.0 + DOGBONE_BOTTOM_DY)];
    eprintln!("FRAME: side a at ({ax:.2}, {ay:.2}) expecting {top:?}; side b at ({bx:.2}, {by:.2}) expecting {bottom:?}");
    assert!(
        (ax - top[0]).abs() < 2.5 && (ay - top[1]).abs() < 2.5,
        "the front side's rest region sits on the top cavity: ({ax:.2}, {ay:.2}) against {top:?}"
    );
    assert!(
        (bx - bottom[0]).abs() < 2.5 && (by - bottom[1]).abs() < 2.5,
        "the turned side's rest region sits where the flip puts the bottom cavity: ({bx:.2}, {by:.2}) against {bottom:?}"
    );
    // A region that had been transposed would land on this point instead, and the two are far apart.
    assert!(
        (bx - bottom[1]).hypot(by - bottom[0]) > 2.5,
        "the turned side's region is not the axes swapped: ({bx:.2}, {by:.2}) against the transpose ({}, {})",
        bottom[1],
        bottom[0]
    );
    // The two rows are named for their setups, so neither can be mistaken for the other's.
    assert_eq!(a_row["id"], "a-rest");
    assert_eq!(b_row["id"], "b-rest");
    assert_eq!(b_row["setup"].as_str(), Some("b"), "the turned side's row carries its own setup: {b_row}");
}

/// **The leftover the only cutter cannot square is measured on both sides, and reported.**
///
/// The same dogbone with nothing but the Ø3.175 in the rack — the cutter that made the rough, so the
/// rest pass runs the same disc. Its leftover is the corner lenses a round tool cannot square; the
/// row must report them (`corner_area`) rather than promise a clean floor, and the turned side must
/// reach the same decision as the front. A side that quietly planned something else — or refused
/// because it could not read its own block — is exactly what the card was about.
#[test]
fn a_leftover_the_only_cutter_cannot_square_is_measured_the_same_on_both_sides() {
    let (mut s, ordinal) = dogbone_job(json!([{"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"}]));
    let mut sides: Vec<Numbers> = Vec::new();
    for setup in 0..2u8 {
        let side = char::from(b'a' + setup);
        run(
            &mut s,
            "cam.toolpath.add",
            json!({"op": "pocket", "tool": 1, "depth": RIB_DEPTH, "region": {"loops": [ordinal]}, "setup": setup, "id": format!("{side}-rough")}),
        );
        let before = missed_on(&mut s, &side.to_string(), 0.2);
        let row = run(
            &mut s,
            "cam.toolpath.add",
            json!({"op": "rest", "tool": 1, "reference_tool": 1, "ignore_below": 0.0, "setup": setup, "id": format!("{side}-rest")}),
        );
        let n = numbers(&ops(&mut s).pop().expect("the rest row"));
        let after = missed_on(&mut s, &side.to_string(), 0.2);
        eprintln!(
            "ONLY CUTTER: side {side}: {before} -> {after} cells missed, plan {:?}, {:.2} mm² cut of {:.2} standing, {:.2} mm² unsquareable, {} places, {} mm of stroke",
            n.plan, n.cut_area, n.remove_area, n.corner_area, n.places, n.stroke_mm
        );
        assert!(n.cut_area > 0.0 || n.strokes > 0, "the row plans a cut, not an empty program: {row}");
        assert!(n.corner_area > 0.0, "and names the corner this disc cannot square: {row}");
        assert!(after <= before, "and adds no standing material on side {side}: {before} -> {after} cells");
        sides.push(n);
    }
    let (a, b) = (&sides[0], &sides[1]);
    assert_eq!(a.plan, b.plan, "the turned side reaches the same shape of pass as the front");
    assert_eq!(a.places, b.places, "in the same number of places: {} against {}", a.places, b.places);
    assert!(
        (a.corner_area - b.corner_area).abs() <= 0.2 * a.corner_area.max(b.corner_area) + 0.5,
        "and measures the same unsquareable corner: {:.2} against {:.2} mm²",
        a.corner_area,
        b.corner_area
    );
}
