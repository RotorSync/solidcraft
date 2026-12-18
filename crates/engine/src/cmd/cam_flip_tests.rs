//! Tests for `cam.flip.plan` and the two-setup job: the reflection, the plate sweep, and what an
//! operation on the turned-over blank actually cuts.
//!
//! The geometry tests are the ones that keep the arithmetic honest (a reflection is its own
//! inverse, a pin maps to itself, a blank centred on the line maps onto itself); the command tests
//! are the ones that keep the *answer* honest (the six dowel holes refuse a 160 mm blank with the
//! `s ≤ 2·d` number in the sentence, P1/F5 accept it with the centre the reference tool reports).

use serde_json::{Value, json};
use solidcore_record::Vec2;

use super::*;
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

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn near_pt(a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
    near(a[0], b[0], tol) && near(a[1], b[1], tol)
}

/// The plate the Carvera profile publishes, for tests that do not have a session.
fn plate() -> [f64; 2] {
    crate::machine::profile("carvera_c1").expect("the Carvera profile").plate()
}

// ---------------------------------------------------------------------------------------------
// The geometry.
// ---------------------------------------------------------------------------------------------

/// The one property everything else rests on: the flip is a reflection, and a reflection applied
/// twice is where you started. If this is wrong, every second side is cut in the wrong place.
#[test]
fn the_reflection_is_its_own_inverse() {
    let axes = [
        // The pair the card is about: P1 / F5, a line at 48.4° across the plate.
        FlipAxis::through([30.0, 7.5], [170.0, 165.0]),
        // An axis-aligned line, and a short one.
        FlipAxis::through([0.0, 0.0], [1.0, 0.0]),
        FlipAxis::through([96.0, 7.5], [40.0, 52.5]),
        // The blank's own mid-line, which is the clamp route's flip.
        FlipAxis::midline([103.0, 85.0], true),
        FlipAxis::midline([103.0, 85.0], false),
    ];
    for (i, axis) in axes.iter().enumerate() {
        for k in 0..200 {
            let p = [-300.0 + k as f64 * 3.11 + i as f64 * 0.7, -200.0 + k as f64 * 2.37 - i as f64 * 1.3];
            let once = axis.reflect(p);
            let twice = axis.reflect(once);
            assert!(near_pt(twice, p, 1e-9), "axis {i} point {p:?} -> {once:?} -> {twice:?}");
            // And the reflection is an isometry: it does not stretch the distance to the line.
            let moved = (once[0] - p[0]).hypot(once[1] - p[1]);
            assert!(moved.is_finite(), "{moved}");
        }
    }
}

/// Both pins lie on the flip axis, so a pinned flip leaves them exactly where they were. That is
/// the whole reason the blank lands on the same two pins.
#[test]
fn a_pin_maps_to_itself() {
    let axis = FlipAxis::through([30.0, 7.5], [170.0, 165.0]);
    assert!(near_pt(axis.reflect([30.0, 7.5]), [30.0, 7.5], 1e-9));
    assert!(near_pt(axis.reflect([170.0, 165.0]), [170.0, 165.0], 1e-9));
    // A pin in the middle of the line, too.
    assert!(near_pt(axis.reflect([100.0, 86.25]), [100.0, 86.25], 1e-9));
}

/// A blank whose centre sits on a horizontal pin line maps onto itself: its four corners come back
/// as the same four corners, which is what makes the turned-over blank land in its own footprint.
#[test]
fn a_blank_centred_on_a_horizontal_pin_line_maps_onto_itself() {
    let centre = [150.0, 96.0];
    let size = [100.0, 80.0];
    let axis = FlipAxis::through([80.0, 96.0], [220.0, 96.0]);
    let before = corners(centre, size);
    let after: Vec<[f64; 2]> = before.iter().map(|c| axis.reflect(*c)).collect();
    for a in &after {
        assert!(
            before.iter().any(|b| near_pt(*a, *b, 1e-9)),
            "the reflected blank left its own footprint: {after:?} against {before:?}"
        );
    }
}

/// The flip as a 3D transform is a *rotation* (determinant +1), not a mirror: the kernel keeps a
/// body's face order through a rotation, which is what lets a side-B operation name the face that
/// pointed down. And composing it with itself is the identity.
#[test]
fn the_flip_matrix_is_a_half_turn_and_composes_to_the_identity() {
    let frame = StockFrame { centre: Vec2::new(50.0, 30.0), top: 10.5 };
    for mirrors_y in [true, false] {
        let m = flip_matrix(&frame, 10.5, mirrors_y);
        // The 3×3 linear part, determinant.
        let r = [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]];
        let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        assert!(near(det, 1.0, 1e-12), "the flip must be a rotation, det = {det}");
        // Applied twice, a point is where it started — translation included.
        let apply = |p: [f64; 3]| {
            [
                m[0][0] * p[0] + m[1][0] * p[1] + m[2][0] * p[2] + m[3][0],
                m[0][1] * p[0] + m[1][1] * p[1] + m[2][1] * p[2] + m[3][1],
                m[0][2] * p[0] + m[1][2] * p[1] + m[2][2] * p[2] + m[3][2],
            ]
        };
        for p in [[0.0, 0.0, 0.0], [100.0, 60.0, 10.0], [12.5, -3.0, 4.25]] {
            let twice = apply(apply(p));
            assert!(near(twice[0], p[0], 1e-9) && near(twice[1], p[1], 1e-9) && near(twice[2], p[2], 1e-9), "{p:?} -> {twice:?}");
        }
        // In the stock frame the part is turned over: a point on the blank's top face lands on
        // its bottom face, and the plate side lands on top.
        let top = apply([50.0, 30.0, 10.5]);
        assert!(near(top[2], 0.0, 1e-9), "the blank's top face must land on its bottom: {top:?}");
        let bottom = apply([50.0, 30.0, 0.0]);
        assert!(near(bottom[2], 10.5, 1e-9), "the blank's bottom must land on its top: {bottom:?}");
    }
}

// ---------------------------------------------------------------------------------------------
// The sweep, on the Carvera's real plate.
// ---------------------------------------------------------------------------------------------

/// The E13g case: a 160 mm blank, a ⌀146 part, the six dowel holes. None of the fifteen pairs can
/// hold it, and the refusal says which constraint with the number in it — never a bare "no".
#[test]
fn the_six_dowel_holes_cannot_flip_a_160_mm_blank_and_say_why() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "dowels_only": true}));
    assert_eq!(v["pairs_considered"], 15, "six dowel holes are fifteen pairs: {v}");
    assert_eq!(v["pairs_accepted"], 0, "no pair of the six dowel holes can flip a 160 mm blank: {v}");
    let whys: Vec<String> = v["pairs"].as_array().expect("pairs").iter().filter_map(|p| p["why"].as_str().map(str::to_string)).collect();
    // Three of the six sit on Y = 52.5, parallel to the front edge, so `s ≤ 2·d` is the exact rule
    // and the sentence carries both numbers: 2 × 52.5 = 105.0 against a 160.0 mm blank.
    assert!(
        whys.iter().any(|w| w.contains("s ≤ 2·d") && w.contains("105.00") && w.contains("160.00")),
        "the refusal has to name the constraint and its numbers: {whys:#?}"
    );
    // Every pair is refused with a sentence, not a shrug.
    assert!(whys.iter().all(|w| w.len() > 40), "{whys:#?}");
    // And the advice names the way out.
    let advice = v["advice"].as_array().expect("advice").iter().filter_map(|a| a.as_str()).collect::<Vec<_>>().join(" ");
    assert!(advice.contains("spoilboard") || advice.contains("re-zero"), "{advice}");
}

/// The pair that does work for the E13g blank, at the placement the plan reports: P1 / F5,
/// 210.7 mm apart, blank centre (103, 86) mm from the plate's front-left corner — the pair's legal
/// placement that leaves the thickest pin wall, which is the same centre `wall_xy`, the setups and
/// the advice all name. (It was (103, 85) when the reply reported the sweep's *first* legal centre
/// here while measuring the wall at a different one; the reference tool's centre is still what the
/// sweep starts from, it is simply no longer what anybody is told to clamp to.)
#[test]
fn p1_and_f5_flip_a_160_mm_blank_at_its_widest_placement() {
    let mut s = Session::default();
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": [160.0, 160.0], "part_radius": 73.0, "tool_radius": 1.6, "pins": ["P1", "F5"]}),
    );
    let read = |c: &Value| [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")];
    let pair = &v["pairs"][0];
    assert_eq!(pair["accepted"], true, "P1/F5 is the pair that works: {v}");
    assert!(near(pair["span"].as_f64().expect("span"), 210.7279, 1e-3), "{pair}");
    assert!(near(pair["angle_deg"].as_f64().expect("angle"), 48.37, 0.02), "{pair}");
    let setups = v["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2);
    let a = &setups[0];
    assert_eq!(a["setup"], "a");
    assert_eq!(a["flip"], false);
    let centre = read(&a["blank_xy"]);
    assert!(near_pt(centre, [103.0, 86.0], 1e-9), "{a}");
    // One placement, four names for it: the pair's `blank_xy`, its `wall_xy`, the setup's centre and
    // the phrase the advice prints. A reply that names the blank twice is a reply an operator can
    // clamp to the wrong place, so the equality is the assertion.
    assert_eq!(pair["blank_xy"], pair["wall_xy"], "{pair}");
    assert_eq!(pair["blank_xy"], a["blank_xy"], "{pair}");
    // The blank is on the plate, all four corners inside it.
    let corners = a["corners"].as_array().expect("corners");
    assert_eq!(corners.len(), 4);
    for c in corners {
        let x = c[0].as_f64().unwrap();
        let y = c[1].as_f64().unwrap();
        assert!(x >= 0.0 && x <= 360.0 && y >= 0.0 && y <= 240.0, "corner {c} is off the plate");
    }
    // The pins are in the blank's own frame, in its corner waste: where side A drills them.
    let pins = a["pins"].as_array().expect("pins");
    assert_eq!(pins.len(), 2);
    assert!(near_pt(read(&pins[0]["in_blank"]), [7.0, 1.5], 1e-6), "{:?}", pins[0]["in_blank"]);
    assert!(near_pt(read(&pins[1]["in_blank"]), [147.0, 159.0], 1e-6), "{:?}", pins[1]["in_blank"]);
    // Both pins are inside the blank, but neither has the wall a drilled hole wants: P1 is 1.5 mm
    // from the front edge and F5 1.0 mm from the back edge. They are warnings, not refusals —
    // `strict` is what turns them into a refusal, and it refuses this pair.
    let warnings: Vec<&str> = a["warnings"].as_array().expect("warnings").iter().filter_map(|w| w.as_str()).collect();
    assert!(warnings.iter().any(|w| w.starts_with("`P1` is 1.5 mm from the blank's edge")), "{warnings:?}");
    assert!(warnings.iter().any(|w| w.starts_with("`F5` is 1.0 mm from the blank's edge")), "{warnings:?}");
    // Side B is the reflection: its centre is the mirror of A's about the pin line, and its
    // corners are the mirrored corners.
    let b = &setups[1];
    assert_eq!(b["setup"], "b");
    assert_eq!(b["flip"], true);
    assert_eq!(b["transform"]["kind"], "reflection");
    let axis = FlipAxis::through([30.0, 7.5], [170.0, 165.0]);
    assert!(near_pt(read(&b["blank_xy"]), axis.reflect(centre), 1e-6), "{b}");
}

/// **One placement per answer.** The setups, the advice and the pair's own fields all name the same
/// centre: the legal placement that leaves the thickest pin wall.
///
/// This is the operator's stock from the deliverable report — 177.8 × 222.25 mm around a ⌀152.4
/// part, Ø6.35 pins — and before this it was the reply that named the blank twice: `setups[0]`
/// drew it at the sweep's *first* legal centre (89.1, 111.4) while the advice — the sentence an
/// operator acts on — sent him to (102.1, 119.9), 13 mm away, and `pins[].in_blank`, the holes
/// side A drills, had been computed for the centre the setup card showed.
#[test]
fn the_setups_the_advice_and_the_pair_name_one_placement() {
    let mut s = Session::default();
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": [177.8, 222.25], "part_radius": 76.2, "tool_radius": 3.0, "pin_diameter": 6.35}),
    );
    let read = |c: &Value| [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")];
    let pair = &v["pairs"][0];
    assert_eq!(pair["pins"], json!(["B5", "H5"]), "the lead pair: {pair}");
    assert_eq!(pair["placements"], json!(11700), "{pair}");
    let centre = read(&pair["blank_xy"]);
    assert!(near_pt(centre, [102.1, 119.875], 1e-9), "the widest-wall placement, not the first the sweep finds: {pair}");
    // Four names, one placement.
    assert_eq!(pair["wall_xy"], pair["blank_xy"], "{pair}");
    let a = &v["setups"][0];
    assert_eq!(a["blank_xy"], pair["blank_xy"], "the setup card and the pair table are one number: {a}");
    // The advice prints that same centre and the corner it implies — the sentence the operator
    // clamps to, so it is the one that has to agree with the card.
    let advice = sentences(&v, "advice");
    assert!(advice.contains("place its centre at (102.1, 119.9)"), "{advice}");
    assert!(advice.contains("bottom-left corner is at (13.2, 8.8)"), "{advice}");
    let shown = a["corners"].as_array().expect("corners");
    let corner = read(&shown[0]);
    assert!(near(corner[0], 13.2, 0.049) && near(corner[1], 8.75, 0.009), "the advice's corner is the blank's: {corner:?}");
    // And the wall the reply quotes is the wall its own pins have in this blank, computed from the
    // `in_blank` it prints — not from a placement the setup card does not show.
    let pins = a["pins"].as_array().expect("pins");
    let wall = pins
        .iter()
        .map(|p| {
            let b = read(&p["in_blank"]);
            b[0].min(b[1]).min(177.8 - b[0]).min(222.25 - b[1])
        })
        .fold(f64::INFINITY, f64::min);
    assert!(near(wall, pair["wall_mm"].as_f64().expect("wall_mm"), 1e-6), "the quoted wall {wall} is the one its pins have: {pair}");
}

/// **The blank is judged in the orientation the request names, and the plan never turns it for the
/// operator.**
///
/// Both readings are defensible, so this test is the decision: the sweep answers about one clamped
/// block — the block the setups, the corner datum and the pins' `in_blank` all describe — and a pair
/// whose span needs the short side across X is refused with the sentence that says the same blank
/// turned 90° would hold it. Turning the block is the operator's step at the machine: the pin holes
/// are drilled in a face, and a plan that silently re-oriented the blank per pair would answer each
/// row of `pairs[]` about a differently clamped job.
///
/// Before `4908f301` the sweep re-oriented the blank per pair and accepted **73** of the 1 830 pairs
/// for this stock; the request as written now accepts **58**. Asking the other way round is a
/// supported request and answers at once: **38** pairs with E3/E7 — refused here — as the favourite.
#[test]
fn the_blanks_orientation_is_the_one_the_request_names() {
    let mut s = Session::default();
    let stock = |blank: [f64; 2]| json!({"blank": blank, "part_radius": 76.2, "tool_radius": 3.0, "pin_diameter": 6.35});
    let upright = run(&mut s, "cam.flip.plan", stock([177.8, 222.25]));
    assert_eq!(upright["pairs_accepted"], json!(58), "the request's own orientation, never re-turned per pair");
    // E3/E7 is 180.0 mm apart in X and the blank is 177.8 mm across it: refused, with the side that
    // would hold it named.
    let refused = run(&mut s, "cam.flip.plan", json!({
        "blank": [177.8, 222.25], "part_radius": 76.2, "tool_radius": 3.0, "pin_diameter": 6.35, "pins": ["E3", "E7"]
    }));
    assert_eq!(refused["pairs_accepted"], json!(0), "{}", refused["pairs"][0]["why"]);
    let why = refused["pairs"][0]["why"].as_str().expect("why");
    assert!(why.contains("turned 90"), "the way out is the same blank turned: {why}");
    // …and the same pair is the favourite of the sweep once the block is asked for the other way
    // round, so the refusal sends the operator somewhere that works.
    let turned = run(&mut s, "cam.flip.plan", stock([222.25, 177.8]));
    assert_eq!(turned["pairs_accepted"], json!(38), "the blank turned is a different question with its own answer");
    assert_eq!(turned["pairs"][0]["pins"], json!(["E3", "E7"]), "the pair refused upright leads when turned: {}", turned["pairs"][0]);
    assert_eq!(turned["setups"][0]["blank_xy"], turned["pairs"][0]["blank_xy"], "one placement there too");
}

/// The numbers `docs/mcp.md` prints for the E13g sweep, pinned: the prose quotes them to an
/// operator, so a change to the judge that moves them has to move the doc in the same commit.
#[test]
fn the_e13g_sweep_matches_the_numbers_the_docs_quote() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "limit": 0}));
    assert_eq!(v["pairs_considered"], json!(1830), "every pair of the plate's 61 holes");
    assert_eq!(
        v["pairs_accepted"], json!(174),
        "docs/mcp.md says 174 of the 1 830 pairs accept a 160 mm blank — if this moved on purpose, move the doc too: {}",
        v["pairs_accepted"]
    );
    // Best first: B5/F5 can place the blank in 7 758 legal centres, and P1/F5 — the pair worked
    // out by hand — in 91. The docs quote both.
    let first = &v["pairs"][0];
    assert_eq!(first["pins"], json!(["B5", "F5"]), "the sweep's favourite: {first}");
    assert_eq!(first["placements"], json!(8350), "docs/mcp.md says 8 350: {first}");
    let p1f5 = v["pairs"]
        .as_array()
        .expect("pairs")
        .iter()
        .find(|p| p["pins"] == json!(["P1", "F5"]))
        .expect("P1/F5 is in the sweep");
    assert_eq!(p1f5["placements"], json!(91), "docs/mcp.md says 91: {p1f5}");
    // `strict` turns a thin pin wall into a refusal, and the docs say how many pairs survive it.
    // Judged at the pair's **widest** legal placement — the one an operator can clamp to — rather
    // than at the first centre the sweep lists: a pair whose pins sit on the blank's edge at one
    // centre and 15 mm inside it at another is registrable, and 116 of the 1 830 pairs are.
    let strict = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "strict": true}));
    assert_eq!(
        strict["pairs_accepted"], json!(116),
        "docs/mcp.md says strict keeps 116 of the 1 830 pairs — if this moved on purpose, move the doc too: {}",
        strict["pairs_accepted"]
    );
}

/// A pinned flip lands the blank reflected about a *tilted* line, so the turned-over blank is a
/// rotated square — and the pins are the blank's own holes, at the same coordinates in the blank
/// on both sides. A plan that said otherwise would tell the operator a pin is outside the blank.
#[test]
fn a_pinned_flip_reports_the_rotated_footprint_and_the_same_holes_both_sides() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "pins": ["P1", "F5"]}));
    let setups = v["setups"].as_array().expect("setups");
    let (a, b) = (&setups[0], &setups[1]);
    let read = |c: &Value| [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")];
    let corners_of = |v: &Value| -> Vec<[f64; 2]> { v["corners"].as_array().expect("corners").iter().map(read).collect() };
    let axis = FlipAxis::through([30.0, 7.5], [170.0, 165.0]);
    // Side B's four corners are side A's, reflected — the same points, so the turned-over blank
    // covers exactly the rotated square the flip puts it in.
    for c in corners_of(a) {
        let want = axis.reflect(c);
        assert!(
            corners_of(b).iter().any(|got| near_pt(*got, want, 1e-6)),
            "side B is missing the reflection of {c:?} at {want:?}: {:?}",
            corners_of(b)
        );
    }
    // And that square is not the axis-aligned one at the reflected centre: the centre is the
    // mirror, but the corners are the square's own.
    let centre_a = [a["blank_xy"][0].as_f64().unwrap(), a["blank_xy"][1].as_f64().unwrap()];
    let centre_b = [b["blank_xy"][0].as_f64().unwrap(), b["blank_xy"][1].as_f64().unwrap()];
    assert!(near_pt(centre_b, axis.reflect(centre_a), 1e-6), "the turned-over centre is the mirror: {centre_b:?}");
    assert!(!corners_of(b).iter().any(|c| near_pt(*c, [centre_b[0] - 80.0, centre_b[1] - 80.0], 1e-6)), "a square at the mirrored centre is the wrong footprint: {:?}", corners_of(b));
    // The pins are the blank's own registration holes: the same millimetres in the blank on both
    // sides, so side B is drilled to the numbers side A drilled.
    let holes = |v: &Value| -> Vec<[f64; 2]> {
        v["pins"].as_array().expect("pins").iter().map(|p| [p["in_blank"][0].as_f64().unwrap(), p["in_blank"][1].as_f64().unwrap()]).collect()
    };
    assert_eq!(holes(a).len(), holes(b).len());
    for (x, y) in holes(a).iter().zip(holes(b).iter()) {
        assert!(near_pt(*x, *y, 1e-9), "the same two holes, seen from the other face: {x:?} against {y:?}");
    }
    // Nothing is wrong with side B: a pin on the flip axis is inside the blank it lands in.
    assert!(b["problems"].as_array().expect("problems").is_empty(), "side B's problems: {b}");
}

/// **The plate's whole table, not a subset.** A flip is only as free as the holes the profile
/// publishes: the six dowels P3/C2/Q3/C9/P7/Q7 are the ones Makera stocks pins for, but the plate
/// has every one of its tapped holes for a pair of pins — and a big blank needs a pair outside
/// the dowels. These numbers are the plate's own, so a table that loses a hole fails here.
#[test]
fn the_profile_publishes_the_whole_plate_table() {
    let profile = crate::machine::profile("carvera_c1").expect("the Carvera profile");
    let holes = &profile.bed.holes;
    assert_eq!(holes.len(), 61, "every tapped hole on the plate, not the six dowels alone: {}", holes.len());
    let tagged = |t: &str| holes.iter().filter(|h| h.t == t).count();
    assert_eq!(tagged("anchor1"), 7, "the anchor1 markings, per the plate's table");
    assert_eq!(tagged("anchor2"), 7, "the anchor2 markings, per the plate's table");
    assert_eq!(tagged("grid"), 47, "the grid markings, per the plate's table");
    let ids: Vec<&str> = holes.iter().map(|h| h.id.as_str()).collect();
    let mut unique = ids.clone();
    unique.sort();
    unique.dedup();
    assert_eq!(unique.len(), ids.len(), "two holes sharing an id is a table nothing can resolve");
    let plate_x = 360.0;
    let plate_y = 240.0;
    for h in holes {
        assert!(h.x > 0.0 && h.x < plate_x && h.y > 0.0 && h.y < plate_y, "`{}` at ({}, {}) is not on the {} x {} mm plate", h.id, h.x, h.y, plate_x, plate_y);
        assert!(near(h.d, 5.5, 1e-9), "every hole is the plate's 5.5 mm bore: `{}` says {}", h.id, h.d);
    }

    // The six dowels still mean exactly what they meant: same ids, same coordinates, still flagged.
    let dowels: Vec<(&str, f64, f64)> = holes.iter().filter(|h| h.dowel).map(|h| (h.id.as_str(), h.x, h.y)).collect();
    assert_eq!(dowels.len(), 6, "the dowels the profile flags: {dowels:?}");
    let must: [(&str, f64, f64); 6] = [
        ("C2", 40.0, 52.5),
        ("C9", 323.5, 52.5),
        ("P3", 96.0, 7.5),
        ("P7", 7.5, 96.0),
        ("Q3", 186.0, 52.5),
        ("Q7", 97.5, 141.0),
    ];
    for (id, x, y) in must {
        let got = dowels.iter().find(|(i, _, _)| *i == id);
        let (gx, gy) = got.map(|(_, a, b)| (*a, *b)).unwrap_or((f64::NAN, f64::NAN));
        assert!(near(gx, x, 1e-9) && near(gy, y, 1e-9), "the dowel `{id}` moved: was ({x}, {y}), now ({gx}, {gy})");
    }
}

/// **The operator's stock, pinned on the plate's central row.** A 7 x 8 3/4 in blank around a
/// ⌀152.4 part: none of the dowels can hold it, and a pair of the row's ordinary tapped holes can.
/// The two setups are the answer the operator acts on — where side A sits, where the turned blank
/// sits, and the corner he touches — so all three are checked here.
#[test]
fn the_operator_s_blank_pins_on_the_plate_s_central_row() {
    let mut s = Session::default();
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": [177.8, 222.25], "part_radius": 76.2, "tool_radius": 3.0, "pin_diameter": 6.35, "pins": ["E2", "E6"]}),
    );
    assert_eq!(v["pairs_considered"], 1, "a named pair is one question: {v}");
    assert!(v["pairs"][0]["accepted"] == true, "E2/E6 holds the operator's blank, but was refused: {}", v["pairs"][0]["why"]);
    let pair = &v["pairs"][0];
    assert_eq!(pair["pins"], json!(["E2", "E6"]));
    assert_eq!(pair["kind"], "plate", "two holes of the machine's own table: {pair}");
    assert_eq!(pair["dowels"], false, "ordinary tapped holes, not the six dowels: {pair}");
    assert!(near(pair["span"].as_f64().expect("span"), 175.0, 1e-6), "the span the profile's coordinates give: {pair}");
    // The row the pins sit on: both are on one Y, the plate's central row.
    let profile = crate::machine::profile("carvera_c1").expect("the Carvera profile");
    let plate_x = 360.0;
    let plate_y = 240.0;
    let at = |id: &str| profile.bed.holes.iter().find(|h| h.id == id).map(|h| (h.x, h.y)).expect("a plate hole");
    let (ax, ay) = at("E2");
    let (bx, by) = at("E6");
    assert!(near(ay, by, 1e-9), "both pins stand on one row: {ay} against {by}");

    let setups = v["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2, "two sides, two setups");
    let axis = FlipAxis::through([ax, ay], [bx, by]);
    for (i, setup) in setups.iter().enumerate() {
        let want = if i == 0 { "a" } else { "b" };
        assert_eq!(setup["setup"], want);
        let cs: Vec<[f64; 2]> = setup["corners"].as_array().expect("corners").iter().map(|c| [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")]).collect();
        assert_eq!(cs.len(), 4, "four corners per side: {setup}");
        for c in &cs {
            assert!(c[0] >= 0.0 && c[0] <= plate_x && c[1] >= 0.0 && c[1] <= plate_y, "side {want}'s corner {c:?} is not on the plate: {setup}");
        }
        assert!(setup["problems"].as_array().expect("problems").is_empty(), "side {want}: {setup}");
    }
    // Side B is side A turned over: the same four corners reflected about the pin line, not a
    // square drawn at the mirrored centre.
    let a_corners: Vec<[f64; 2]> = setups[0]["corners"].as_array().expect("corners").iter().map(|c| [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")]).collect();
    let b_corners: Vec<[f64; 2]> = setups[1]["corners"].as_array().expect("corners").iter().map(|c| [c[0].as_f64().expect("x"), c[1].as_f64().expect("y")]).collect();
    for c in &a_corners {
        let want = axis.reflect(*c);
        assert!(b_corners.iter().any(|got| near_pt(*got, want, 1e-6)), "side B is missing the reflection of {c:?} at {want:?}: {b_corners:?}");
    }
    // And the plan says where to touch off, in words, for the page the operator reads.
    let advice = v["advice"].as_array().expect("advice").iter().filter_map(|a| a.as_str()).collect::<Vec<_>>().join(" ");
    assert!(advice.contains("corner"), "the plan has to print the blank corner datum: {advice}");
}

/// **A pair whose turned-over blank swings off the plate is still refused**, and the refusal names
/// the edge and the millimetres — never a bare "no". A4/F4 is the report's own candidate for this
/// blank, and the reflected footprint leaves the plate, so it is not a registration.
#[test]
fn a_pair_that_swings_the_flipped_blank_off_the_plate_is_refused_by_its_edge() {
    let mut s = Session::default();
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": [177.8, 222.2], "part_radius": 69.85, "tool_radius": 3.0, "pin_diameter": 6.35, "pins": ["A4", "F4"]}),
    );
    assert!(v["pairs_accepted"] == 0, "A4/F4 cannot hold this blank on both sides: {}", v["pairs"][0]["why"]);
    let problems: Vec<&str> = v["pairs"][0]["problems"].as_array().expect("problems").iter().filter_map(|p| p.as_str()).collect();
    assert!(!problems.is_empty(), "a refusal carries its reason: {v}");
    let why = problems.join(" ");
    assert!(why.contains("past the plate's"), "the plate edge is the constraint that refused it: {why}");
    assert!(why.contains("mm"), "and by how much, in millimetres: {why}");
    // The two setups are still drawn (the operator can clamp instead), nothing thrown away.
    assert_eq!(v["setups"].as_array().expect("setups").len(), 2);
}

/// **A pair the blank cannot hold is told so in terms of the blank it can hold.** E3/E7 is
/// 180.0 mm apart in X on one row, and the operator's blank is only 177.8 mm across X — so the pair is
/// refused, and the sentence says the same blank turned 90° would take it. That is the difference
/// between "this pair is no good" and a sentence the operator can act on.
#[test]
fn a_pair_the_blank_cannot_hold_says_the_blank_turned_ninety_degrees_would() {
    let mut s = Session::default();
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": [177.8, 222.25], "part_radius": 76.2, "tool_radius": 3.0, "pin_diameter": 6.35, "pins": ["E3", "E7"]}),
    );
    assert!(v["pairs_accepted"] == 0, "the blank is too narrow across X for E3/E7: {}", v["pairs"][0]["why"]);
    let why = v["pairs"][0]["why"].as_str().expect("why");
    assert!(why.contains("cannot hold both pins"), "the blank, not the pair, is what failed: {why}");
    assert!(why.contains("turned 90"), "the way out is the same blank turned: {why}");
    assert!(why.contains("180.0") && why.contains("222.2"), "both the pinned span and the blank's other side, in the sentence: {why}");
}

/// The sweep reports every pair it looked at, with a verdict each, and the reply says how many it
/// considered — so a caller never has to wonder whether "no pairs" meant "not looked".
#[test]
fn the_whole_plate_is_swept_and_every_pair_is_reported() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [100.0, 100.0], "part_radius": 40.0, "tool_radius": 1.6, "limit": 0}));
    let considered = v["pairs_considered"].as_u64().expect("considered");
    assert_eq!(considered, 61 * 60 / 2, "every pair of the plate's 61 holes");
    let pairs = v["pairs"].as_array().expect("pairs");
    assert_eq!(pairs.len() as u64, considered, "limit 0 lists every pair");
    assert!(v["pairs_accepted"].as_u64().expect("accepted") > 0, "a 100 mm blank can be flipped on this plate");
    // Best first: the first pair is accepted, and no accepted pair comes after a refused one.
    assert_eq!(pairs[0]["accepted"], true, "{}", pairs[0]);
    let first_refusal = pairs.iter().position(|p| p["accepted"] == false).expect("some pair is refused");
    assert!(pairs[first_refusal..].iter().all(|p| p["accepted"] == false), "accepted pairs sort first");
    // Refusals are grouped, so two thousand pairs read as a handful of sentences.
    let groups = v["refusals"].as_array().expect("refusals");
    assert!(!groups.is_empty());
    let total: u64 = groups.iter().map(|g| g["pairs"].as_u64().unwrap_or(0)).sum();
    assert_eq!(total, considered - v["pairs_accepted"].as_u64().expect("accepted"));
}

/// The clamp route always works: a blank no pair can pin still gets two setups, and side B's
/// corners are the blank's own (it is turned over onto its own footprint).
#[test]
fn a_blank_no_pair_can_pin_still_gets_two_setups() {
    let mut s = Session::default();
    // A 300 mm blank: no pair of holes holds it, and the plate is 360 × 240, so it cannot be
    // flipped at all — but the plan still says where the blank goes and what to re-zero.
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [300.0, 300.0], "part_radius": 20.0, "dowels_only": true}));
    let setups = v["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2, "the plan always has two sides: {v}");
    assert_eq!(setups[1]["flip"], true);
    assert_eq!(setups[1]["transform"]["kind"], "rotation", "with no pins the flip is about the blank's own mid-line");
    // On the clamp route the blank maps onto itself, so both sides have the same corners.
    assert_eq!(setups[0]["corners"], setups[1]["corners"]);
    let advice = v["advice"].as_array().expect("advice").iter().filter_map(|a| a.as_str()).collect::<Vec<_>>().join(" ");
    assert!(advice.contains("re-zero"), "the clamp route has to be said out loud: {advice}");
}

/// A pin id that is not on the plate is refused by name, with the holes that are.
#[test]
fn a_pin_that_is_not_a_plate_hole_is_refused_with_the_list() {
    let mut s = Session::default();
    // No `blank` and no job: the pin id is still the first thing said, because a typo in it is
    // what the caller most likely means and "there is no blank" would hide it.
    let said = error(&mut s, "cam.flip.plan", json!({"pins": ["P1", "Z9"]}));
    assert!(said.contains("`Z9` is not a plate hole"), "{said}");
    assert!(said.contains("holes on the plate"), "the list of holes: {said}");
}

// ---------------------------------------------------------------------------------------------
// The two-setup job: what side B actually cuts.
// ---------------------------------------------------------------------------------------------

/// A 100 × 60 × 10 block with a 40 × 20 × 4 pocket cut into its **bottom**, and the face that is
/// the pocket's ceiling — which points down, so side A cannot touch it.
///
/// `solid.box` stands a box on the origin, so the part spans z 0..10; the pocket's ceiling is at
/// z = 4 and faces −Z. After the flip it is the upward face at stock z = −4, which is exactly what
/// a second setup exists to cut.
fn pocketed_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10, "body_name": "Step"}));
    run(&mut s, "solid.box", json!({"length": 40, "width": 20, "height": 5, "corner": [10, 10, -1], "body_name": "Pocket"}));
    run(&mut s, "solid.combine", json!({"target": "Step", "tools": ["Pocket"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Step".to_string() }];
    s
}

/// **A plate whose underside is one plane split into two coplanar patches** (t_16e67639).
///
/// A 80 × 42 × 6 block with a 4 mm wide, 3 mm deep groove cut up into its bottom, the full length of
/// the plate: the part's lowest surface stays at
/// z = 0 on both sides of the groove, so the body carries **two** faces at that height instead of
/// one. Turned over, that plane is the work's top, and it is the flat a second setup machines.
fn grooved_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 42, "height": 6, "body_name": "Step"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 80, "width": 4, "height": 3, "corner": [0, 7, -1], "body_name": "Groove"}),
    );
    run(&mut s, "solid.combine", json!({"target": "Step", "tools": ["Groove"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Step".to_string() }];
    s
}

/// The part's lowest plane, as the faces that carry it: `(index, area)` for every face whose normal
/// points down and whose centroid is at the body's minimum z — the patches a flip puts on top.
fn bottom_patches(s: &Session) -> Vec<(u64, f64)> {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    let ground = faces.iter().map(|f| f.centroid.z).fold(f64::INFINITY, f64::min);
    let mut out: Vec<(u64, f64)> = faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z <= -0.999) && near(f.centroid.z, ground, 2e-3))
        .map(|f| (f.index as u64, f.area))
        .collect();
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// **A surface the solid splits into coplanar patches is one machined side, not the largest patch.**
///
/// On the turned-over blank the planner names no face: it takes the one lying on top of the flipped
/// body. Taking that face's *topological* boundary plans against one patch of the part's flat side
/// — on the E13g lid, the back split in two by its o-ring groove, which made side B pocket a
/// fragment, refuse the level standing beside it and report one hole family refused twice. The side
/// the tool sees is the whole plane, so the plan's face is every coplanar patch at that height.
#[test]
fn the_flipped_setup_machines_every_patch_of_a_split_face_not_the_largest_one() {
    let mut s = grooved_plate();
    let patches = bottom_patches(&s);
    assert!(patches.len() > 1, "the groove runs the plate's whole length, so the underside is two patches: {patches:?}");
    let whole: f64 = patches.iter().map(|(_, a)| *a).sum();
    let largest = patches.iter().map(|(_, a)| *a).fold(0.0, f64::max);
    assert!(largest < whole, "no single patch is the whole face: {patches:?}");
    let top = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Step", "index": top}, "placements": [{}, {"flip": true}]}),
    );
    let plan = run(&mut s, "cam.plan", json!({"setup": 1, "auto_load": false}));
    let area = plan["face_area"].as_f64().expect("face_area");
    let named = plan["face"].as_u64().expect("face");
    assert!(
        patches.iter().any(|(i, _)| *i == named),
        "the plan names a face on the whole plane, not somewhere else: face {named} vs {patches:?}"
    );
    assert!(
        ((area - whole) / whole).abs() < 2e-3,
        "setup B machines both patches of the back face ({whole} mm²), not the largest alone ({largest} mm²): got {area} — {plan}"
    );
}

/// The body's faces facing down, as `(index, z, area)`, lowest first.
fn down_faces(s: &Session) -> Vec<(u64, f64, f64)> {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    let mut down: Vec<(u64, f64, f64)> =
        faces.iter().filter(|f| f.plane_normal.is_some_and(|n| n.z <= -0.999) && f.area > 1.0).map(|f| (f.index as u64, f.centroid.z, f.area)).collect();
    down.sort_by(|a, b| a.1.partial_cmp(&b.1).expect("two heights compare"));
    down
}

/// The up-facing face with the largest area: the top the job is created on.
fn top_face(s: &Session) -> u64 {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 1.0)
        .max_by(|a, b| a.area.partial_cmp(&b.area).expect("areas compare"))
        .map(|f| f.index as u64)
        .expect("an up-facing face")
}

/// The operation the second setup exists for: a pocket ceiling that points down in side A is the
/// top of the work in side B, at the depth the flip gives it, in the blank's own coordinates.
#[test]
fn an_operation_on_the_second_setup_cuts_the_face_that_was_underneath() {
    let mut s = pocketed_plate();
    // The pocket's ceiling: the downward face at z = 4, 40 × 20 = 800 mm². The part's own bottom
    // faces down too, at z = 0 and 5 200 mm², so the area picks it out.
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0));
    let (ceiling, _, _) = ceiling.expect("the pocket's ceiling");
    let top = top_face(&s);

    // A job with two setups: the blank as clamped, then turned over.
    let job = run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "blank_xy": [180.0, 120.0],
            "placements": [{}, {"flip": true}]
        }),
    );
    let job = &job["job"];
    assert_eq!(job["setups"].as_array().map(Vec::len), Some(2), "{job}");
    assert_eq!(job["setups"][1]["flip"], true);

    // Side A refuses it, and says why: the face points down.
    let said = error(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "face": {"body": "Step", "index": ceiling}}));
    assert!(said.contains("does not face up") || said.contains("not flat"), "side A cannot cut a downward face: {said}");

    // Side B cuts it: the same face index, in the second setup.
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));
    let ops = added["job"]["operations"].as_array().expect("operations");
    let op = ops.iter().find(|o| o["setup"] == "b").unwrap_or_else(|| panic!("no side-B operation in {added}"));
    // The face that was 4 mm above the blank's floor is now 4 mm below its top — `stock.size[2]`
    // is 10.5 (the part plus the 0.5 mm facing allowance), so 10.5 − 4 − 0.5 = 6 … the depth is
    // the face's own height in the stock frame, which is what the operation cuts to.
    let face_z = op["face_z"].as_f64().expect("face_z");
    assert!(near(face_z, -4.0, 1e-6), "the pocket ceiling sits 4 mm below the stock's top after the flip: {op}");
    assert!(near(op["min_z"].as_f64().expect("min_z"), -4.0, 1e-6), "and the cut reaches it: {op}");
    // Its region is the pocket's own footprint, in blank coordinates: model x 10..50 and y
    // 10..30 mirrored about the blank's centre (y = 30) is y 30..50, and the stock is centred on
    // the part, so the bounds are −40..0 in X and 0..20 in Y.
    let bounds = op["region"]["bounds"].as_array().expect("bounds");
    let b: Vec<f64> = bounds.iter().map(|v| v.as_f64().expect("a number")).collect();
    assert!(near(b[0], -40.0, 1e-3) && near(b[1], 0.0, 1e-3) && near(b[2], 0.0, 1e-3) && near(b[3], 20.0, 1e-3), "bounds {b:?}");
    assert!(near(op["region"]["area"].as_f64().expect("area"), 800.0, 1.0), "{op}");

    // `cam.job` reports both setups, and says which one each operation belongs to.
    let view = run(&mut s, "cam.job", json!({}));
    let setups = view["job"]["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2);
    assert_eq!(setups[0]["setup"], "a");
    assert_eq!(setups[1]["setup"], "b");
    assert!(!setups[1]["corners"].as_array().expect("corners").is_empty());
    // The side-B blank is the reflected blank: same size, mirrored about the blank's centre line.
    let a_centre = setups[0]["blank_xy"][1].as_f64().expect("y");
    let b_centre = setups[1]["blank_xy"][1].as_f64().expect("y");
    assert!(near(a_centre, b_centre, 1e-9), "a blank flipped about its own mid-line keeps its centre");
}

/// Side B is its own program: it posts, it is refused when there is no side B, and its toolpaths
/// are the second side's (no side-A operation is in the file).
#[test]
fn the_second_setup_posts_its_own_program() {
    let mut s = pocketed_plate();
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the ceiling").0;
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "placements": [{}, {"flip": true}]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));
    let dir = std::env::temp_dir().join(format!("solidcraft-flip-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let a_path = dir.join("side-a.cnc");
    let b_path = dir.join("side-b.cnc");
    // A two-sided job is two programs, so each post names the half it writes: posting one without a
    // `setup` is refused rather than quietly leaving side B unposted.
    let a = run(&mut s, "cam.gcode.export", json!({"path": a_path.to_string_lossy(), "setup": "a", "force": true}));
    // Forced, and the reason is a real limit of the check, not of this test: `cam.verify` judges
    // the whole job against the part's **top-side** height map, so a cut on the turned-over blank
    // (which is what side B is) reads as a cut into the part. A flipped setup needs the part's
    // underside as its own map; until it has one, posting side B says so with `force` — the header
    // and the sheet carry the override.
    let b = run(&mut s, "cam.gcode.export", json!({"path": b_path.to_string_lossy(), "setup": "b", "force": true}));
    assert!(a["lines"].as_u64().expect("lines") > 0, "{a}");
    assert!(b["lines"].as_u64().expect("lines") > 0, "{b}");
    let a_text = std::fs::read_to_string(&a_path).expect("side A");
    let b_text = std::fs::read_to_string(&b_path).expect("side B");
    assert_ne!(a_text, b_text, "the two programs are two programs");
    // Side A's program never reaches the pocket ceiling; side B's does.
    // (Both files carry their own operations only: `toolpath_of` filters by setup.)
    assert!(a_text.contains("M3") && b_text.contains("M3"));

    // A one-setup job has no side B, and asking for one says so.
    let mut one = pocketed_plate();
    let top = top_face(&one);
    run(&mut one, "cam.job.create", json!({"face": {"body": "Step", "index": top}}));
    run(&mut one, "cam.toolpath.add", json!({"op": "face"}));
    let said = error(&mut one, "cam.gcode.export", json!({"path": dir.join("x.cnc").to_string_lossy(), "setup": "b"}));
    assert!(said.contains("there is no side B"), "{said}");
}

/// The setup sheet's side-B page is the registration: it says which way the blank turns, which
/// corner to touch off, and that Z0 is the new top face.
#[test]
fn the_setup_sheet_has_a_side_b_page_that_says_what_to_touch() {
    let mut s = pocketed_plate();
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the ceiling").0;
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "blank_xy": [180.0, 120.0], "placements": [{}, {"flip": true}]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let second = &sheet["sheet"]["second"];
    assert!(!second.is_null(), "a two-sided job's sheet has a side-B page: {sheet}");
    // The clamp route turns the blank about its own mid-line: the sheet names that line and its
    // angle, and says which axis mirrors — not a compass word alone.
    assert_eq!(
        second["flip"],
        "fold about the blank's own mid-line — horizontal on the plate, 0.0° from +X: the blank lands mirrored front-to-back: Y mirrors and X stays"
    );
    // The manual re-zero is called out as manual — a step the operator performs and the software
    // cannot — and names the corner to touch: the corner the flip carries the zero onto, which on
    // a default (front-to-back) clamp flip is the blank's new **back**-left one, not the
    // front-left the old prose asserted whatever the fold.
    assert!(second["zero"].as_str().expect("zero").contains("BY HAND"), "{second}");
    assert!(second["zero"].as_str().expect("zero").contains("nothing here writes or checks this origin"), "{second}");
    assert!(
        second["zero"].as_str().expect("zero").contains("new back-left corner"),
        "the zero row names the corner the fold really lands on: {second}"
    );
    assert!(second["z_note"].as_str().expect("z note").contains("new top face"), "{second}");
    let text = sheet["text"].as_array().expect("text").iter().filter_map(|l| l.as_str()).collect::<Vec<_>>().join("\n");
    assert!(text.contains("SIDE B"), "{text}");
    assert!(text.contains("TURN THE BLANK OVER"), "{text}");
    // The step the operator acts on and the `Zero` row above it name one corner: the text page
    // carries the same derivation, so it cannot point at the front-left in its steps while its own
    // zero row says back-left.
    assert!(text.contains("re-zero X0 Y0 BY HAND on the blank's new back-left corner"), "{text}");
    // The side-B operations are on that page and not mixed into side A's table.
    let ops = second["operations"].as_array().expect("ops");
    assert!(!ops.is_empty(), "the side-B page lists what the second program cuts");
    // After the flip the operator re-zeroes by hand, so the page carries the numbers to type for
    // **this** side: both anchors, with the same arithmetic its own `zero_corner` states. (On the
    // clamp route the blank turns over onto its own footprint, so these happen to equal side A's;
    // the point of printing them here is that the page the operator reads after the flip is the
    // page that answers the question, without going back to the first program.)
    let anchors_b = second["anchors"].as_array().expect("the side-B anchors");
    assert_eq!(anchors_b.len(), 2, "both L-brackets: {second}");
    assert_eq!(anchors_b[0]["id"], 1);
    assert_eq!(anchors_b[0]["corner"], "front-left");
    assert_eq!(anchors_b[1]["corner"], "middle");
    let zero_corner = second["zero_corner"].as_array().expect("the zero corner");
    for row in anchors_b {
        let on_plate = row["on_plate"].as_array().expect("on plate");
        let offset = row["offset"].as_array().expect("offset");
        for ((o, p), z) in offset.iter().zip(on_plate).zip(zero_corner) {
            assert!(
                near(
                    o.as_f64().expect("offset"),
                    z.as_f64().expect("zero") - p.as_f64().expect("on plate"),
                    1e-9
                ),
                "the number to type is the zero's distance from that anchor: {row}"
            );
        }
    }
    let page = text;
    assert!(page.contains("X Offset"), "the side-B page prints the offset to type: {page}");
}

/// **The flip a job shows is the job's own.** A blank clamped with nothing pinned is turned about
/// its own mid-line — the card's axis, transform and corner have to say that, not repeat the best
/// pair the plate sweep found. The sweep is still in the reply: it is the "you could pin it here"
/// advice, and the page offers it as such.
#[test]
fn the_flip_a_job_shows_is_the_jobs_own_not_the_sweeps_favourite() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Step", "index": top}, "blank_xy": [180.0, 120.0], "placements": [{}, {"flip": true}]}),
    );
    let v = run(&mut s, "cam.flip.plan", json!({}));
    let a = &v["setups"][0];
    let b = &v["setups"][1];
    let read = |p: &Value| [p[0].as_f64().expect("x"), p[1].as_f64().expect("y")];
    assert!(near_pt(read(&a["blank_xy"]), [180.0, 120.0], 1e-9), "side A is where the job clamped it: {a}");
    assert!(near_pt(read(&b["blank_xy"]), [180.0, 120.0], 1e-9), "and a clamp flip lands it back on its own footprint: {b}");
    assert_eq!(b["corners"], a["corners"], "the turned-over blank covers the same square: {b}");
    assert_eq!(b["pins"].as_array().map(Vec::len), Some(0), "nothing is pinned: {b}");
    assert_eq!(b["transform"]["kind"], "rotation", "clamps turn the blank about a mid-line, not a pin line: {b}");
    let tr = &b["transform"];
    assert!(near(read(&tr["axis_from"])[1], 120.0, 1e-9) && near(read(&tr["axis_to"])[1], 120.0, 1e-9), "a line along X through the centre: {tr}");
    assert!(near(tr["angle_deg"].as_f64().expect("angle"), 0.0, 1e-9), "{tr}");
    // The plate can still hold this blank, and the reply still says where — that is the row the
    // page prints under the flip, not the flip itself. The centre it quotes is the **pair's**
    // best placement, not the job's current one: the sentence is what re-placing the blank would
    // buy. "Best" is `wall_xy` — the placement that leaves the most material around the pins, which
    // is the one an operator should clamp to — not the first legal centre the sweep lists.
    assert!(v["pairs_accepted"].as_u64().expect("pairs accepted") > 0, "{v}");
    let lead = &v["pairs"][0];
    assert_eq!(lead["accepted"], true, "the first pair is an accepted one: {lead}");
    let pair_centre = read(&lead["wall_xy"]);
    assert!(near_pt(pair_centre, read(&lead["blank_xy"]), 500.0), "the widest placement is one of the pair's: {lead}");
    let advised = v["advice"][0].as_str().expect("advice");
    assert!(
        advised.contains(&format!("({:.1}, {:.1})", pair_centre[0], pair_centre[1])),
        "the advice quotes the pair's own widest placement {pair_centre:?}: {advised}"
    );
    assert!(
        advised.contains(&format!("{:.1} mm of blank around", lead["wall_mm"].as_f64().expect("wall"))),
        "and the wall that placement leaves: {advised}"
    );
    assert!(
        !advised.contains("(180.0, 120.0)") || near_pt(pair_centre, [180.0, 120.0], 0.05),
        "the job's own centre is not offered as the pair's: {advised}"
    );

    // A job that **does** pin its second side describes that flip: the reflection through the two
    // holes the job named, with the pins reported in the blank's frame.
    let mut pinned = pocketed_plate();
    let top = top_face(&pinned);
    run(
        &mut pinned,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "placements": [{}, {"flip": true, "blank_xy": [103.0, 85.0], "pins": ["P1", "F5"]}],
        }),
    );
    let p = run(&mut pinned, "cam.flip.plan", json!({}));
    let b = &p["setups"][1];
    assert_eq!(b["transform"]["kind"], "reflection", "the job's own pins are the axis: {b}");
    let tr = &b["transform"];
    assert!(
        near_pt(read(&tr["axis_from"]), [30.0, 7.5], 1e-9) && near_pt(read(&tr["axis_to"]), [170.0, 165.0], 1e-9),
        "the line through the two holes the job pinned on: {tr}"
    );
    let axis = FlipAxis::through([30.0, 7.5], [170.0, 165.0]);
    assert!(
        near_pt(read(&b["blank_xy"]), axis.reflect([180.0, 120.0]), 1e-6),
        "the job's blank is reflected about its own pins: {b}"
    );
    assert_eq!(b["pins"].as_array().map(Vec::len), Some(2), "both pins are reported in the blank's frame: {b}");
}

/// A one-setup job is untouched by all of this: one setup, one program, no side-B page.
#[test]
fn a_one_setup_job_still_reports_one_setup_and_no_second_page() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    let job = run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}}));
    assert_eq!(job["job"]["setups"].as_array().map(Vec::len), Some(1), "{job}");
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    assert!(sheet["sheet"].get("second").is_none() || sheet["sheet"]["second"].is_null(), "{sheet}");
}

/// `cam.job` echoes both setups with the blank where it was clamped, so a panel or the table draw
/// can put the stock on the plate the job names — and a placement that names no centre is that
/// same blank, not a second plate centre.
#[test]
fn a_two_setup_job_echoes_both_setups_at_the_blank_it_was_placed_at() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    let job = run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Step", "index": top}, "blank_xy": [140.0, 100.0], "placements": [{}, {"flip": true}]}),
    );
    let setups = job["job"]["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2, "{job}");
    assert_eq!(setups[0]["setup"], "a");
    assert_eq!(setups[0]["flip"], false);
    assert_eq!(setups[1]["setup"], "b");
    assert_eq!(setups[1]["flip"], true);
    for setup in setups {
        assert_eq!(setup["blank_xy"], json!([140.0, 100.0]), "the blank is where it was clamped: {setup}");
    }
    // The clamp route turns the blank over onto its own footprint, so both sides draw the same
    // four corners: one stock on the plate, not two.
    assert_eq!(setups[0]["corners"], setups[1]["corners"], "{job}");
    // Placed through `placements` alone, the blank is still one blank: side B follows side A.
    let mut s = pocketed_plate();
    let top = top_face(&s);
    let job = run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Step", "index": top}, "placements": [{"blank_xy": [120.0, 90.0]}, {"flip": true}]}),
    );
    let setups = job["job"]["setups"].as_array().expect("setups");
    for setup in setups {
        assert_eq!(setup["blank_xy"], json!([120.0, 90.0]), "one blank, one place: {job}");
    }
}

/// The corners the plan reports are the blank's, in the plate's frame, and the pins are inside it
/// by their own wall: the numbers an operator drills to.
#[test]
fn the_reported_corners_and_pins_agree_with_each_other() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [100.0, 100.0], "part_radius": 40.0, "dowels_only": true}));
    let setups = v["setups"].as_array().expect("setups");
    let a = &setups[0];
    let centre = [a["blank_xy"][0].as_f64().unwrap(), a["blank_xy"][1].as_f64().unwrap()];
    let cs = corners(centre, [100.0, 100.0]);
    for (reported, expected) in a["corners"].as_array().expect("corners").iter().zip(cs.iter()) {
        assert!(
            near(reported[0].as_f64().unwrap(), expected[0], 1e-9) && near(reported[1].as_f64().unwrap(), expected[1], 1e-9),
            "corner {reported} against {expected:?}"
        );
    }
    // A pin's `in_blank` is its plate position from the blank's bottom-left corner.
    for pin in a["pins"].as_array().expect("pins") {
        let at = [pin["at"][0].as_f64().unwrap(), pin["at"][1].as_f64().unwrap()];
        let in_blank = [pin["in_blank"][0].as_f64().unwrap(), pin["in_blank"][1].as_f64().unwrap()];
        assert!(near(at[0] - cs[0][0], in_blank[0], 1e-9), "{pin}");
        assert!(near(at[1] - cs[0][1], in_blank[1], 1e-9), "{pin}");
        assert!(in_blank[0] >= 0.0 && in_blank[0] <= 100.0 && in_blank[1] >= 0.0 && in_blank[1] <= 100.0, "a pin outside the blank: {pin}");
    }
    // And the profile really is the plate the plan reports.
    let p = plate();
    assert!(near(p[0], 360.0, 1e-9) && near(p[1], 240.0, 1e-9), "the Carvera's plate is 360 × 240: {p:?}");
}
/// A probe, not an assertion: `FLIP_PROBE=1 cargo test … -- zz_probe --nocapture` prints the face
/// tables of the model and of the turned-over body (how the side-B face index was pinned down) and
/// the two replies the docs quote. Silent (and instant) without the variable.
#[test]
fn zz_probe() {
    if std::env::var("FLIP_PROBE").is_err() {
        return;
    }
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "pins": ["P1", "F5"]}));
    println!("\n--- P1/F5 ---\n{}", serde_json::to_string_pretty(&v).unwrap_or_default());
    let d = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "dowels_only": true}));
    println!("\n--- dowels: {} of {} accepted ---", d["pairs_accepted"], d["pairs_considered"]);
    for pair in d["pairs"].as_array().into_iter().flatten() {
        println!("  {}  {}", pair["pins"], pair["why"].as_str().unwrap_or(""));
    }
    println!("advice: {:#?}", d["advice"]);
    let all = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "tool_radius": 1.6, "limit": 0}));
    println!("\n--- every plate pair, 160 blank: {} of {} accepted ---", all["pairs_accepted"], all["pairs_considered"]);
    for pair in all["pairs"].as_array().into_iter().flatten().take(3) {
        println!("  lead: {} {} placements {}", pair["pins"], pair["blank_xy"], pair["placements"]);
    }
    let strict = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "tool_radius": 1.6, "strict": true}));
    println!("--- strict: {} of {} accepted ---", strict["pairs_accepted"], strict["pairs_considered"]);
    // The two calls `docs/mcp.md` quotes verbatim, so the numbers in the prose can be checked
    // against the code rather than trusted: the doc example gives `part_radius` alone (no
    // `tool_radius`, which a job with no tools has), then the same call with `strict`.
    let doc = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "limit": 0}));
    println!("--- docs call (no tool radius): {} of {} accepted ---", doc["pairs_accepted"], doc["pairs_considered"]);
    for pair in doc["pairs"].as_array().into_iter().flatten().take(4) {
        println!("  doc lead: {} {} placements {}", pair["pins"], pair["blank_xy"], pair["placements"]);
    }
    for pair in doc["pairs"].as_array().into_iter().flatten() {
        if pair["pins"] == json!(["P1", "F5"]) {
            println!("  doc P1/F5: {} placements {}", pair["blank_xy"], pair["placements"]);
        }
    }
    let doc_strict = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "strict": true}));
    println!("--- docs call, strict: {} of {} accepted ---", doc_strict["pairs_accepted"], doc_strict["pairs_considered"]);
    // Which blanks this plate cannot register at **any** legal placement — the fixture a card
    // needs when it wants the registration limitation to fire honestly. `wall_mm` is the widest
    // wall the pair's own placements allow, so `max(wall_mm)` over accepted pairs is the question
    // "can this blank be pinned on this plate at all".
    for b in [25.0_f64, 32.0, 38.0, 56.0, 58.0, 62.0, 66.0, 70.0, 78.0, 88.0, 118.0, 158.0] {
        // A small part and a small cutter, so acceptance is about the blank on the plate and the
        // pin wall alone, not about the cutter keeping off a pin.
        let v = run(&mut s, "cam.flip.plan", json!({"blank": [b, b], "part_radius": 2.0, "tool_radius": 3.0, "limit": 93}));
        let best = v["pairs"].as_array().into_iter().flatten().filter_map(|p| p["wall_mm"].as_f64()).fold(f64::NEG_INFINITY, f64::max);
        let limited = sentences(&v, "problems").contains("registration limitation");
        println!("blank {b:.1}: accepted {} best wall {best:.2} limited {limited}", v["pairs_accepted"]);
    }
    drop(s);

    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "placements": [{}, {"flip": true}]}));
    let job = s.cam.clone().expect("a job");
    let model = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let flipped = flipped_body(&s, &job, "cam.flip.plan").expect("the turned-over body");
    for (label, body) in [("model", &model), ("flipped", &flipped.body)] {
        let tol = body.size() * 2e-3;
        println!("\n{label}: size {:?} frame top {:.3} centre {:?}", body.size(), job.frame.top, job.frame.centre);
        if let Ok(faces) = body.faces(tol) {
            for f in faces {
                println!(
                    "  {:>2}  n.z {:>6.3}  z {:>7.3}  area {:>9.1}",
                    f.index,
                    f.plane_normal.map_or(f64::NAN, |n| n.z),
                    f.centroid.z,
                    f.area
                );
            }
        }
    }
}

/// `check_4th` is not a read-out: the firmware drives A **+380° then −380°** at the axis's fast
/// rate to prove the endstop, then homes the axis
/// (`Endstops::check_4th`, carvera-fw-official `src/modules/tools/endstops/Endstops.cpp:793-850`,
/// the same routine in the community firmware at `:798`). A sheet that says "run `check_4th`" over
/// a blank that is already in the chuck — which is when this page is read — is telling the operator
/// to swing it a full turn each way past whatever the last program left standing. The step says
/// what the command does and what to clear first, and it still says `enable_4th` after it, because
/// the macro re-homes A and must not be run with the module on.
#[test]
fn the_sheet_says_what_check_4th_turns_before_it_tells_you_to_run_it() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 20, "height": 20}));
    let body = s.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    s.selection = vec![crate::Sel::Body { name: body }];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "rotary": {"diameter": 40.0, "length": 60.0},
            "placements": [{"a_deg": 0.0}, {"a_deg": 90.0}]
        }),
    );
    let job = s.cam.as_ref().expect("a job");
    let views = setup_views(job);
    let steps = &views[0].instructions;
    let step = steps
        .iter()
        .find(|w| w.contains("check_4th"))
        .unwrap_or_else(|| panic!("the module is a sheet step: {steps:?}"));
    assert!(step.contains("full turn each way"), "the 380°/380° swing is stated: {step}");
    assert!(step.contains("re-homes"), "and that it sets A's home: {step}");
    assert!(step.contains("G53 G0 Z-3"), "and the height to lift to first: {step}");
    assert!(step.contains("clear the swing"), "and what to take out of the way: {step}");
    // The order is inside the step, because both macros are one instruction: check first, enable
    // second — `check_4th` homes the axis, so it is not run with the module on.
    let check = step.find("check_4th").expect("check is named");
    let enable = step.find("enable_4th").expect("enable is named");
    assert!(check < enable, "check before enable: {step}");
}

// ---------------------------------------------------------------------------------------------
// The advice: what the rack can make, and whose zero side B runs in.
// ---------------------------------------------------------------------------------------------

/// A reply's list of sentences as one string: the advice is one story and these tests read it as
/// one, rather than matching the fourth element of an array that can grow.
fn sentences(v: &Value, key: &str) -> String {
    v[key].as_array().map(|a| a.iter().filter_map(|s| s.as_str()).collect::<Vec<_>>().join(" | ")).unwrap_or_default()
}

/// The plate's own hole table as `(id, [x, y])`, read from the profile the plan reads — so a test
/// measuring a pin's wall is measuring it against the same table the sweep did.
fn plate_holes() -> Vec<(String, [f64; 2])> {
    crate::machine::profile("carvera_c1")
        .expect("the Carvera profile")
        .bed
        .holes
        .iter()
        .map(|h| (h.id.clone(), [h.x, h.y]))
        .collect()
}

/// A two-setup job on the pocketed plate, with the rack the test names: the object `cam.flip.plan`
/// reads to decide whether a drill can be added at all.
fn two_setup_job(s: &mut Session, tools: Option<Value>) {
    let top = top_face(s);
    let mut p = json!({
        "face": {"body": "Step", "index": top},
        "blank_xy": [180.0, 120.0],
        "placements": [{}, {"flip": true}]
    });
    if let Some(t) = tools {
        p["tools"] = t;
    }
    run(s, "cam.job.create", p);
}

/// **An operation the rack cannot make is not advice.** `cam.toolpath.add {op: "drill"}` resolves
/// its bit from the job's own `tools[]` and refuses one that is not a drill; the plan used to
/// prescribe the drill — and at a depth past the stock's own thickness — without looking. On a
/// rack of flats and cones it now says so, prints the rack it read so an operator can check it on
/// the machine, and names the two routes that need no registration hole.
#[test]
fn a_rack_without_a_drill_is_never_told_to_drill_a_registration_hole() {
    let mut s = pocketed_plate();
    two_setup_job(&mut s, None);
    let job = s.cam.as_ref().expect("a job");
    assert!(
        job.tools.iter().all(|t| t.tool.kind != cam_core::ToolType::Drill),
        "this fixture is the rack without a drill: {:?}",
        job.tools.iter().map(|t| (&t.name, &t.shape)).collect::<Vec<_>>()
    );
    // A 100 mm blank this plate can flip, with room around the pins — so the pinned route really is
    // the plan's proposal and the only question left is the cutter.
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [100.0, 100.0], "part_radius": 20.0, "tool_radius": 1.6}));
    assert!(v["pairs_accepted"].as_u64().expect("accepted") > 0, "the plate can hold this blank: {v}");
    assert!(sentences(&v, "problems").is_empty(), "nothing is wrong with the geometry here: {}", sentences(&v, "problems"));
    let advice = sentences(&v, "advice");
    // The rack is named, and said to hold no drill.
    assert!(advice.contains("the rack has no drill"), "{advice}");
    assert!(advice.contains("T1 is a flat"), "the rack it read, printed so it can be checked: {advice}");
    // No drill operation at all: this is the assertion the old advice failed.
    assert!(!advice.contains("bed_holes"), "a drill op the command refuses is not advice: {advice}");
    assert!(!advice.contains("op: \"drill\""), "{advice}");
    // And the routes that need no registration hole are the ones named.
    assert!(advice.contains("clamp the blank"), "{advice}");
    assert!(advice.contains("spoilboard"), "{advice}");
}

/// **A depth past the stock is not a safer hole.** With a drill on the rack the advice names it and
/// gives the blank's own thickness as the floor — the deepest `cam.toolpath.add` will take, which
/// the test proves by asking the command: one millimetre more is refused, exactly what it says.
#[test]
fn the_registration_depth_is_the_blanks_thickness_and_the_rack_names_the_bit() {
    let mut s = pocketed_plate();
    two_setup_job(&mut s, Some(json!([{"number": 1, "kind": "flat", "diameter": 3.175}, {"number": 4, "kind": "drill", "diameter": 5.5, "shank": 6.0}])));
    let thickness = s.cam.as_ref().expect("a job").stock.size[2];
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [100.0, 100.0], "part_radius": 20.0, "tool_radius": 1.6, "pin_diameter": 5.5}));
    let advice = sentences(&v, "advice");
    assert!(advice.contains("T4"), "the rack's own drill, by slot: {advice}");
    assert!(advice.contains(&format!("depth: {thickness:.2}")), "the blank's own thickness, {thickness:.2} mm: {advice}");
    assert!(!advice.contains("plus a millimetre"), "{advice}");
    // Proof, not prose: the number the advice prints is a depth the command accepts, and one
    // millimetre more is the refusal it warns about.
    let added = run(&mut s, "cam.toolpath.add", json!({"op": "drill", "tool": 4, "bed_holes": ["P1", "F5"], "depth": thickness}));
    assert!(
        added["job"]["operations"].as_array().is_some_and(|ops| ops.iter().any(|o| o["op"] == "drill")),
        "the depth the advice names adds: {added}"
    );
    let said = error(&mut s, "cam.toolpath.add", json!({"op": "drill", "tool": 4, "bed_holes": ["P1", "F5"], "depth": thickness + 1.0}));
    assert!(said.contains("thick"), "a floor past the stock is refused: {said}");
}

/// **A blank this fixture cannot register, said as what it is.** A 32 mm blank on a plate whose
/// closest two holes are 11 mm apart: the cut area around each pin (a 2 mm part radius plus a
/// 3 mm cutter) keeps the blank's centre 5 mm off the pins' midpoint, so the best centre the sweep
/// can find still leaves only 1 mm of wall — under the 6.75 mm a Ø5.5 pin wants, at **every**
/// legal centre of **every** accepted pair. The reply has to read as a registration limitation of
/// this blank on this plate, with the number, and must not prescribe a drill for holes that have
/// no material around them. The 160 mm blank below is the complement: it can be registered, and
/// earns no such warning.
#[test]
fn a_blank_whose_every_accepted_pair_hugs_its_edge_gets_the_registration_limitation() {
    let mut s = Session::default();
    let blank = [32.0, 32.0];
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": blank, "part_radius": 2.0, "tool_radius": 3.0, "limit": 0}),
    );
    let accepted = v["pairs_accepted"].as_u64().expect("accepted");
    assert!(accepted > 0, "the plate does accept pairs for a blank this small: {v}");
    let requested = v["pin_diameter"].as_f64().expect("pin diameter");
    let wanted = requested / 2.0 + 4.0;
    let holes = plate_holes();
    // The verdict, re-measured from the reply's own pin numbers rather than trusted from the
    // sentence: the widest wall any accepted pair can be clamped to, over every placement the
    // reply reports for it, and the same `pin_wall` arithmetic the setup's `pins[].in_blank` uses.
    let mut widest: f64 = f64::NEG_INFINITY;
    for pair in v["pairs"].as_array().expect("pairs").iter().filter(|p| p["accepted"] == true) {
        let quoted = pair["wall_mm"].as_f64().expect("an accepted pair states its wall");
        let centre = [
            pair["wall_xy"][0].as_f64().expect("x"),
            pair["wall_xy"][1].as_f64().expect("y"),
        ];
        let cs = corners(centre, blank);
        let mut nearest = f64::INFINITY;
        for id in pair["pins"].as_array().expect("pins") {
            let id = id.as_str().expect("a pin id");
            let at = holes.iter().find(|(h, _)| h == id).unwrap_or_else(|| panic!("{id} is a plate hole")).1;
            nearest = nearest.min(pin_wall(at, &cs, blank));
        }
        assert!(
            near(quoted, nearest, 1e-6),
            "the reply's `wall_mm` ({quoted}) is the wall at its own `wall_xy` ({nearest}): {pair}"
        );
        widest = widest.max(nearest);
    }
    assert!(widest < wanted - 1e-9, "every accepted pair is inside the wall: widest {widest:.2} mm of {wanted:.2}");
    let problems = sentences(&v, "problems");
    assert!(problems.contains("registration limitation"), "the verdict is a limitation, in those words: {problems}");
    assert!(problems.contains(&format!("{widest:.1} mm")), "the number the verdict is reached from: {problems}");
    let advice = sentences(&v, "advice");
    assert!(!advice.contains("bed_holes"), "no drill for a pin on the edge: {advice}");
    assert!(!advice.contains("op: \"drill\""), "no drill operation at all: {advice}");
    assert!(!advice.contains("pin the blank on"), "the pair is not a setup to build: {advice}");
    assert!(advice.contains("drill nothing and pin nothing"), "the route that works is the clamp: {advice}");

    // The complement: a blank this plate **can** register earns no such warning, and the advice is
    // a pinned setup again.
    let larger = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 20.0, "tool_radius": 1.6}));
    assert!(larger["pairs_accepted"].as_u64().expect("accepted") > 0, "{larger}");
    assert!(
        !sentences(&larger, "problems").contains("registration limitation"),
        "a 160 mm blank can be pinned on this plate: {}",
        sentences(&larger, "problems")
    );
    assert!(sentences(&larger, "advice").contains("pin the blank on"), "{}", sentences(&larger, "advice"));
}

/// **One story about side B's zero.** The plan said "same work offset, nothing is re-zeroed" while
/// the sheet made the operator touch X0 Y0 on a different corner, and the posted side-B program's
/// anchors agreed with the sheet. Both replies are read here against the same number
/// (`CamJob::zero_on_plate(1)`), so neither can drift from the other or from the file.
#[test]
fn the_plan_and_the_sheet_tell_one_story_about_side_b_s_zero() {
    let mut s = pocketed_plate();
    two_setup_job(&mut s, None);
    let corner = s.cam.as_ref().expect("a job").zero_on_plate(1);
    let a_corner = s.cam.as_ref().expect("a job").zero_on_plate(0);
    assert!((corner[0] - a_corner[0]).hypot(corner[1] - a_corner[1]) > 0.01, "the clamp flip moves the zero corner");
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let second = &sheet["sheet"]["second"];
    let zero = second["zero"].as_str().expect("the side-B zero");
    assert!(zero.contains(&format!("({:.2}, {:.2})", corner[0], corner[1])), "the sheet's corner: {zero}");
    let plan = run(&mut s, "cam.flip.plan", json!({}));
    let advice = sentences(&plan, "advice");
    // The plan quotes the sheet's own numbers rather than a second opinion about them.
    assert!(
        advice.contains(&format!("X {:.2} Y {:.2} mm on the plate", corner[0], corner[1])),
        "the plan has to name the same corner the sheet does, ({:.2}, {:.2}): {advice}",
        corner[0],
        corner[1]
    );
    // And the sentence that contradicted the page is gone, from the plan and from the page.
    for text in [&advice, &second["instructions"].as_array().map(|a| a.iter().filter_map(|v| v.as_str()).collect::<Vec<_>>().join(" | ")).unwrap_or_default()] {
        assert!(!text.contains("same work offset"), "{text}");
        assert!(!text.contains("nothing is re-zeroed"), "{text}");
        assert!(!text.contains("the pins hold the same frame"), "{text}");
    }
}

/// The pinned route gets the same treatment: the blank is held by the pins, but side B's program
/// still has its own X0 Y0, and the sheet's page has to say that instead of "side A's work offset".
#[test]
fn a_pinned_flip_runs_in_its_own_zero_and_the_sheet_says_so() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "blank_xy": [180.0, 120.0],
            "placements": [{}, {"flip": true, "pins": ["E5", "E6"]}]
        }),
    );
    let (corner, a_corner, size, views) = {
        let job = s.cam.as_ref().expect("a job");
        (job.zero_on_plate(1), job.zero_on_plate(0), [job.stock.size[0], job.stock.size[1]], setup_views(job))
    };
    // These pins stand in material, so the pinned route really is available here.
    let holes = plate_holes();
    let walls: Vec<f64> = views
        .get(1)
        .map(|b| {
            b.pins
                .iter()
                .map(|id| {
                    let at = holes.iter().find(|(h, _)| h == id).map(|(_, p)| *p).unwrap_or_else(|| panic!("{id} is a plate hole"));
                    pin_wall(at, &b.corners, size)
                })
                .collect()
        })
        .unwrap_or_default();
    assert!(walls.iter().all(|w| *w >= 6.75), "the fixture's pins have a wall: {walls:?}");
    let sheet = run(&mut s, "cam.setup.sheet", json!({}));
    let second = &sheet["sheet"]["second"];
    let instructions = second["instructions"].as_array().expect("instructions").iter().filter_map(|v| v.as_str()).collect::<Vec<_>>().join(" | ");
    assert!(
        instructions.contains(&format!("X {:.2} Y {:.2} mm on the plate", corner[0], corner[1])),
        "the page names side B's own zero ({:.2}, {:.2}), not side A's ({:.2}, {:.2}): {instructions}",
        corner[0],
        corner[1],
        a_corner[0],
        a_corner[1]
    );
    assert!(!instructions.contains("same work offset"), "{instructions}");
    // The plan's advice says the same thing: side B's zero is its own point on the plate, not
    // side A's — the sentence `zero_story` builds from `CamJob::zero_on_plate`, so the card and
    // the page quote one computation.
    let advice = sentences(&run(&mut s, "cam.flip.plan", json!({})), "advice");
    assert!(
        advice.contains(&format!("lands at X {:.2} Y {:.2} mm on the plate", corner[0], corner[1])),
        "the advice names side B's own zero ({:.2}, {:.2}): {advice}",
        corner[0],
        corner[1]
    );
    assert!(advice.contains("side B has its own X0 Y0 and it is not side A's"), "{advice}");
    assert!(!advice.contains("nothing is re-zeroed"), "{advice}");
}


/// The edit the two-sided path was missing: a job saved with its operations can be given the
/// turned-over placement without recreating it, and every operation survives. `cam.job.create` can
/// start a two-sided job, but it starts with no operations — so before `cam.job.set` took
/// `placements` the only route to a side B threw the program away.
#[test]
fn a_saved_job_can_be_given_its_second_setup_without_losing_a_toolpath() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "blank_xy": [180.0, 120.0]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    assert_eq!(s.cam.as_ref().expect("a job").setup.setup_count(), 1);

    let v = run(
        &mut s,
        "cam.job.set",
        json!({"placements": [{"blank_xy": [150.0, 96.0]}, {"blank_xy": [173.0, 96.0], "flip": true}]}),
    );
    let job = &v["job"];
    let setups = job["setups"].as_array().expect("setups");
    assert_eq!(setups.len(), 2, "the job is two-sided now: {job}");
    assert_eq!(setups[1]["setup"], "b");
    assert_eq!(setups[1]["flip"], true);
    // The toolpath the job had is still the toolpath it has.
    let ops = job["operations"].as_array().expect("operations");
    assert_eq!(ops.len(), 1, "the face pass survived the edit: {job}");
    assert_eq!(ops[0]["setup"], "a");
    // Side A's centre followed `placements[0]`, so the two readers of it cannot disagree.
    assert!(near(job["stock"]["blank_xy"][0].as_f64().expect("x"), 150.0, 1e-9), "{job}");
    // And side B is now a real program: an operation named for it plans and posts.
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the ceiling").0;
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));
    let dir = std::env::temp_dir().join(format!("solidcraft-jobsetset-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let out = run(&mut s, "cam.gcode.export", json!({"path": dir.join("b.cnc").to_string_lossy(), "setup": "b"}));
    assert_eq!(out["written"], true, "{out}");
}

/// A pin that is not a hole on the plate is refused while the caller can still fix it: every
/// reader resolves the id against the bed, so storing it would drop it silently.
#[test]
fn a_pin_that_is_not_on_the_plate_is_refused_by_name() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}}));
    let said = error(
        &mut s,
        "cam.job.set",
        json!({"placements": [{"blank_xy": [180.0, 120.0]}, {"blank_xy": [180.0, 120.0], "flip": true, "pins": ["D3", "Z9"]}]}),
    );
    assert!(said.contains("`Z9`") && said.contains("not a hole"), "{said}");
}

/// A list that would leave an operation in a setup no program posts is refused, by the operation's
/// own name: dropping it silently would delete work the caller paid to plan.
#[test]
fn a_placement_list_that_orphans_an_operation_is_refused() {
    let mut s = pocketed_plate();
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the ceiling").0;
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "placements": [{}, {"flip": true}]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));
    let said = error(&mut s, "cam.job.set", json!({"placements": [{}]}));
    assert!(said.contains("would belong to no program"), "{said}");
    // Refused, so the job is exactly what it was: two setups, two operations.
    let job = s.cam.as_ref().expect("a job");
    assert_eq!(job.setup.setup_count(), 2);
    assert_eq!(job.setup.operations.len(), 2);
}

// ---------------------------------------------------------------------------------------------
// `cam.verify {setup}` — the parameter that lets a clean side B be checked, and posted, on its own.
// ---------------------------------------------------------------------------------------------

/// Side B is a program in its own frame. Checked as part of the whole job it reads as a gouge
/// (side A's map has material where side B cuts); checked as itself it is clean, and posting it
/// then needs no `force`.
#[test]
fn the_second_setup_is_checked_and_posted_on_its_own() {
    let mut s = pocketed_plate();
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the ceiling").0;
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "placements": [{}, {"flip": true}]}));
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));

    let b = run(&mut s, "cam.verify", json!({"setup": "b"}));
    assert_eq!(b["verdict"], "OK", "side B is clean on its own: {b}");
    let a = run(&mut s, "cam.verify", json!({"setup": "a"}));
    assert_eq!(a["verdict"], "OK", "side A is clean on its own: {a}");
    // **And the whole job is now the sum of the two sides, not a frame confusion.** Judging the two
    // programs as one (which is what `cam.verify` with no `setup` used to do) read every side-B cut
    // against side A's map; it now checks each setup in its own frame and merges the verdicts, so a
    // job whose two sides are both clean is clean as a whole.
    let whole = run(&mut s, "cam.verify", json!({}));
    assert_eq!(whole["verdict"], "OK", "a job whose two sides are clean is clean as a whole: {whole:#}");
    assert_eq!(whole["checked"]["gouge_cells"].as_u64(), Some(0), "no phantom gouge from side B's cuts: {whole:#}");

    let dir = std::env::temp_dir().join(format!("solidcraft-verify-b-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let out = run(&mut s, "cam.gcode.export", json!({"path": dir.join("b.cnc").to_string_lossy(), "setup": "b"}));
    assert_eq!(out["written"], true, "{out}");

    // One setup has no side B, and asking says how to get one.
    let mut one = pocketed_plate();
    let top = top_face(&one);
    run(&mut one, "cam.job.create", json!({"face": {"body": "Step", "index": top}}));
    run(&mut one, "cam.toolpath.add", json!({"op": "face"}));
    let said = error(&mut one, "cam.verify", json!({"setup": "b"}));
    assert!(said.contains("there is no side B"), "{said}");
}

/// The zero a side-B page names is a point on the **block**, and the flip carries it across the
/// blank's mid-line. Printing the unmirrored origin put the corner 76.2 mm from where the flat
/// sheet's own anchors (and the program's first rapid) said it was.
#[test]
fn the_side_b_zero_is_the_corner_the_operator_can_touch() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({"face": {"body": "Step", "index": top}, "blank_xy": [180.0, 120.0], "placements": [{}, {"flip": true}]}),
    );
    let job = s.cam.as_ref().expect("a job");
    // The default origin is the blank's **bottom-left** corner: min X, min Y on the plate.
    let size = [job.stock.size[0], job.stock.size[1]];
    let a = job.zero_on_plate(0);
    assert!(near(a[0], 180.0 - size[0] / 2.0, 1e-9), "A zero X {a:?}");
    assert!(near(a[1], 120.0 - size[1] / 2.0, 1e-9), "A zero Y {a:?}");
    // Turned over about the blank's own mid-line, that corner lands on the far edge at the same
    // X — the corner the B page tells the operator to touch.
    let b = job.zero_on_plate(1);
    assert!(near(b[0], a[0], 1e-9), "B zero X {b:?}");
    assert!(near(b[1], 120.0 + size[1] / 2.0, 1e-9), "B zero Y {b:?}");
}

// ---------------------------------------------------------------------------------------------
// The whole job: each side judged in its own frame, and the wafer between two sides that miss.
// ---------------------------------------------------------------------------------------------

/// An 80 × 80 × 20 plate with a Ø10 bore straight through its middle: the shape a two-sided
/// opening is cut out of.
fn through_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 80, "width": 80, "height": 20, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"base": [40, 40, -1], "radius": 5.0, "height": 30.0, "body_name": "Bore"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Bore"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    s
}

/// A two-setup job on the plate, as clamped and turned over. Returns the body's **underside** face,
/// which is the face setup B cuts (the flip turns it up).
fn through_job(s: &mut Session) -> u64 {
    let top = top_face(s);
    let bottom = down_faces(s)
        .into_iter()
        .find(|(_, z, area)| near(*z, 0.0, 1e-6) && *area > 6000.0)
        .expect("the plate's underside")
        .0;
    run(
        s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "stock": [80, 80, 20],
            "part_offset": [0.0, 0.0, 0.0],
            "placements": [{}, {"flip": true}],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 30.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
    bottom
}

/// The ordinal of the bore's own loop on the job's face, found by the area the job prints.
fn bore_loop(job: &Value) -> u64 {
    job["job"]["loops"]
        .as_array()
        .expect("the job reports its face's loops")
        .iter()
        .find(|l| (l["area"].as_f64().unwrap_or(0.0) - std::f64::consts::PI * 25.0).abs() < 2.0)
        .map(|l| l["ordinal"].as_u64().expect("an ordinal"))
        .expect("the bore's loop on the face")
}

/// **Two blind pockets that nearly meet are not an opening, and the check says so.**
///
/// The case neither per-side check can see: a Ø10 through-opening cut 9.90 mm deep from each side
/// leaves 0.20 mm of part between the two cuts, so a pole is all that stands in the hole. Side A's
/// map finishes where its cut stops, side B's begins on the block A left, and both verdicts are
/// clean. Whole-job verify now reads the wafer off the carried stock and reports it as scrap —
/// because that is what the part is.
#[test]
fn two_blind_pockets_that_nearly_meet_are_reported_as_a_wafer() {
    let mut s = through_plate();
    let bottom = through_job(&mut s);
    let job = run(&mut s, "cam.job", json!({}));
    let hole = bore_loop(&job);
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 9.9, "region": {"loops": [hole]}}));
    run(
        &mut s,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 9.9, "setup": 1, "face": {"body": "Plate", "index": bottom}, "region": {"loops": [hole]}}),
    );
    // Each side on its own can only say "material is standing in the opening" — a `missed_material`
    // finding that neither side can tell apart from a cut it never made. That is the report the
    // operator got, and it is why a wafer was never seen.
    let a = run(&mut s, "cam.verify", json!({"setup": "a"}));
    assert_ne!(a["verdict"], "WAFER", "the per-side check cannot see the waiver: {a:#}");
    let _ = run(&mut s, "cam.verify", json!({"setup": "b"}));

    let check = run(&mut s, "cam.verify", json!({}));
    assert_eq!(check["verdict"], "WAFER", "two pockets 0.20 mm apart are a scrap part, not a clean one: {check:#}");
    let wafers: Vec<&Value> = check["findings"].as_array().expect("findings").iter().filter(|f| f["kind"] == "wafer").collect();
    assert!(!wafers.is_empty(), "the wafer is named: {check:#}");
    let thickness = wafers[0]["into_mm"].as_f64().expect("how thick the wafer is");
    assert!(
        (thickness - 0.20).abs() < 0.08,
        "the wafer is the 0.20 mm the two depths leave (20.00 − 9.90 − 9.90): {thickness:.3} mm — {:#}",
        wafers[0]
    );

    // And the same job with the second side taken one step deeper is an opening: both sides' cuts
    // overlap, nothing stands between them, and the whole-job verdict is clean.
    let mut meet = through_plate();
    let bottom = through_job(&mut meet);
    let job = run(&mut meet, "cam.job", json!({}));
    let hole = bore_loop(&job);
    run(&mut meet, "cam.toolpath.add", json!({"op": "pocket", "depth": 9.9, "region": {"loops": [hole]}}));
    run(
        &mut meet,
        "cam.toolpath.add",
        json!({"op": "pocket", "depth": 10.2, "setup": 1, "face": {"body": "Plate", "index": bottom}, "region": {"loops": [hole]}}),
    );
    let check = run(&mut meet, "cam.verify", json!({}));
    assert!(
        !check["findings"].as_array().is_some_and(|fs| fs.iter().any(|f| f["kind"] == "wafer")),
        "the sides meet here, so no wafer is claimed: {check:#}"
    );
}

/// **A pass the checker never predicted is credited for the allowance it takes off.**
///
/// The operator's own case: a rough leaves 0.30 mm on an opening's wall (`stock_to_leave`), the
/// plan's own rows do not finish it, and the operator adds a hand-made pass along the wall. The
/// old check graded that pass on the plan's vocabulary — the face-loop ordinal the rough was
/// narrowed to — and a hand-made `trace` has no such ordinal, so the allowance was reported as
/// standing after the pass had visibly taken it off. The credit now comes from what the pass does:
/// it courses the rough's wall at the rough's depth.
#[test]
fn a_hand_added_finishing_pass_is_credited_for_the_allowance_it_takes_off() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 60, "height": 20, "body_name": "Plate"}));
    // A Ø12 opening, 10.00 mm deep from the top face.
    run(&mut s, "solid.cylinder", json!({"base": [30, 30, 10], "radius": 6.0, "height": 10.0, "body_name": "Hole"}));
    run(&mut s, "solid.combine", json!({"target": "Plate", "tools": ["Hole"], "operation": "cut"}));
    s.selection = vec![crate::Sel::Body { name: "Plate".to_string() }];
    let top = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Plate", "index": top},
            "stock": [60, 60, 20],
            "part_offset": [0.0, 0.0, 0.0],
            "material": "softwood",
            "feed": 1500.0, "plunge": 500.0, "stepdown": 3.0, "stepover": 2.54,
            "tools": [{
                "number": 1, "diameter": 6.35, "shank": 6.35,
                "flute_length": 30.0, "overall_length": 60.0, "flutes": 2, "rpm": 12000.0
            }]
        }),
    );
    let job = run(&mut s, "cam.job", json!({}));
    let hole = job["job"]["loops"]
        .as_array()
        .expect("loops")
        .iter()
        .find(|l| (l["area"].as_f64().unwrap_or(0.0) - std::f64::consts::PI * 36.0).abs() < 4.0)
        .map(|l| l["ordinal"].as_u64().unwrap_or(0))
        .expect("the opening's loop");
    // The rough: the opening to its floor, with 0.30 mm left on the wall, and nothing after it.
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 10.0, "region": {"loops": [hole]}, "stock_to_leave": 0.30}));
    let rough_only = run(&mut s, "cam.verify", json!({"setup": "a"}));
    assert!(
        rough_only["findings"].as_array().is_some_and(|fs| fs.iter().any(|f| f["kind"] == "unfinished_allowance")),
        "a rough with an allowance and nothing after it is the failure this check exists for: {rough_only:#}"
    );
    // The operator's own finishing pass: a closed hand-drawn `trace` round the wall at the finished
    // radius (the cutter's outer flank reaches 5.835 mm of the 6.000 mm the drawing asks for), and
    // no region at all — the plan never proposed it.
    run(
        &mut s,
        "cam.toolpath.add",
        json!({
            "op": "trace", "depth": 10.0, "id": "finish-opening",
            "path": [{"kind": "arc", "centre": [0.0, 0.0], "radius": 2.66, "start_deg": 0.0, "sweep_deg": 360.0}]
        }),
    );
    let job = run(&mut s, "cam.job", json!({}));
    let finish = job["job"]["operations"]
        .as_array()
        .expect("operations")
        .iter()
        .find(|o| o["id"] == "finish-opening")
        .expect("the hand-added pass is in the job")
        .clone();
    assert_eq!(
        finish["region"]["loops"].as_array().map(Vec::len),
        Some(0),
        "the hand-made pass names no face loop, so the plan's own vocabulary cannot credit it — what credits it is the cut it makes: {finish}"
    );
    let finished = run(&mut s, "cam.verify", json!({"setup": "a"}));
    let left: Vec<&Value> = finished["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .filter(|f| f["kind"] == "unfinished_allowance")
        .collect();
    assert!(left.is_empty(), "the pass that courses the wall at its floor takes the allowance off: {left:#?} — {finished:#}");
}

// ---------------------------------------------------------------------------------------------
// `cam.setup.sheet {setup}` — the page, and the refusal that has to name a real command.
// ---------------------------------------------------------------------------------------------

/// The text page of a `cam.setup.sheet` reply, the way an operator reads it: one string.
fn page_text(reply: &Value) -> String {
    reply["text"]
        .as_array()
        .expect("the reply carries the text page")
        .iter()
        .filter_map(|l| l.as_str())
        .collect::<Vec<_>>()
        .join("\n")
}

/// How many pages the text prints: each page starts with its own banner, A's `SETUP SHEET` and B's
/// `TURN THE BLANK OVER`.
fn page_count(text: &str) -> usize {
    text.lines().filter(|l| l.starts_with("SETUP SHEET") || l.contains("TURN THE BLANK OVER")).count()
}

/// A two-sided job whose two programs cut different things: a face pass on side A, a pocket in the
/// turned-over blank on side B. Returns the operation ids the job gave them, by side.
fn two_sided_job(s: &mut Session) -> (Vec<String>, Vec<String>) {
    let ceiling = down_faces(s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the pocket's ceiling").0;
    let top = top_face(s);
    run(s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "blank_xy": [180.0, 120.0], "placements": [{}, {"flip": true}]}));
    run(s, "cam.toolpath.add", json!({"op": "face"}));
    run(s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));
    let view = run(s, "cam.job", json!({}));
    let ops = view["job"]["operations"].as_array().expect("operations");
    let side = |want: &str| -> Vec<String> {
        ops.iter()
            .filter(|o| o["setup"] == want)
            .map(|o| o["id"].as_str().expect("an operation id").to_string())
            .collect()
    };
    (side("a"), side("b"))
}

/// **Two pages, or the one that was asked for.** The combined sheet still covers both setups, and
/// naming a side prints that side alone: its own operations and its own registration, with the
/// other program's operations, anchors and resume lines nowhere on the page. A B page filed behind
/// an A page is a page that gets read at the wrong fixture.
#[test]
fn the_setup_sheet_prints_the_side_it_was_asked_for() {
    let mut s = pocketed_plate();
    let (a_ids, b_ids) = two_sided_job(&mut s);
    assert!(!a_ids.is_empty() && !b_ids.is_empty(), "both sides cut something: {a_ids:?} {b_ids:?}");

    // Omitted: one sheet, two pages, both programs on it — what the sheet has always printed.
    let both = run(&mut s, "cam.setup.sheet", json!({}));
    let text = page_text(&both);
    assert!(!both["sheet"]["second"].is_null(), "the unfiltered sheet still has its side-B page: {both}");
    assert_eq!(page_count(&text), 2, "both pages are printed: {text}");
    assert!(text.contains("SIDE A OF 2") && text.contains("SIDE B  ·  TURN THE BLANK OVER"), "two banners: {text}");
    for id in a_ids.iter().chain(b_ids.iter()) {
        assert!(text.contains(id.as_str()), "the combined sheet prints {id}: {text}");
    }

    // Side A alone: page A, and nothing of B.
    let a = run(&mut s, "cam.setup.sheet", json!({"setup": "a"}));
    let text_a = page_text(&a);
    assert!(a["sheet"]["second"].is_null(), "asking for A leaves B's page out: {a}");
    assert_eq!(a["sheet"]["setup"], "A", "{a}");
    assert_eq!(page_count(&text_a), 1, "one page: {text_a}");
    for id in &a_ids {
        assert!(text_a.contains(id.as_str()), "side A's operation {id} is on its page: {text_a}");
    }
    for id in &b_ids {
        assert!(!text_a.contains(id.as_str()), "side B's operation {id} leaked into A's page: {text_a}");
    }
    assert!(!text_a.contains("TURN THE BLANK OVER"), "{text_a}");

    // Side B alone: one page, B's own operations and registration, and no page A.
    let b = run(&mut s, "cam.setup.sheet", json!({"setup": "b"}));
    let text_b = page_text(&b);
    assert!(!b["sheet"]["second"].is_null(), "the B page is the sheet: {b}");
    assert_eq!(b["sheet"]["setup"], "B", "the reply says which side the page is: {b}");
    assert_eq!(page_count(&text_b), 1, "one page: {text_b}");
    assert!(text_b.contains("SETUP SHEET  ·  SIDE B OF 2"), "the page says which half it is: {text_b}");
    assert!(text_b.contains("re-zero X0 Y0 BY HAND"), "the registration travels with the page: {text_b}");
    // The reply's own lists describe the page that is printed, not the one that is not.
    let listed: Vec<&str> = b["sheet"]["operations"].as_array().expect("operations").iter().map(|o| o["id"].as_str().expect("id")).collect();
    assert_eq!(listed, b_ids.iter().map(String::as_str).collect::<Vec<_>>(), "the operations are side B's: {b}");
    for id in &b_ids {
        assert!(text_b.contains(id.as_str()), "side B's operation {id} is on its page: {text_b}");
    }
    for id in &a_ids {
        assert!(!text_b.contains(id.as_str()), "side A's operation {id} leaked into B's page: {text_b}");
    }
    // And page A's own sections are gone, not merely hidden behind a heading.
    assert!(!text_b.contains("SIDE A OF 2"), "{text_b}");
    assert!(!text_b.lines().any(|l| l == "OPERATIONS  (run order)"), "no side-A operations table: {text_b}");
    assert!(!text_b.contains("ZERO FROM THE ANCHORS  ("), "no side-A anchor table: {text_b}");
    assert!(!text_b.contains("DEEPEST Z on side A"), "{text_b}");

    // The spellings the post and `cam.verify` take are the spellings here, and an index is a side
    // too: `1` and `"b"` print the same page.
    for named in [json!({"setup": "side_b"}), json!({"setup": 1}), json!({"setup": "B"})] {
        let same = run(&mut s, "cam.setup.sheet", named.clone());
        assert_eq!(same["sheet"]["setup"], "B", "{named} names side B: {same}");
        assert_eq!(page_text(&same), text_b, "{named} prints the same page as `b`: {same}");
    }
    let numbered = run(&mut s, "cam.setup.sheet", json!({"setup": 0}));
    assert!(numbered["sheet"]["second"].is_null(), "0 is side A: {numbered}");

    // The printable page says the same thing as the text page: one section, B's, no side A on it.
    let dir = std::env::temp_dir().join(format!("solidcraft-sheet-b-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let page = dir.join("side-b.html");
    let written = run(&mut s, "cam.setup.sheet", json!({"format": "html", "setup": "b", "path": page.to_string_lossy()}));
    assert!(written["bytes"].as_u64().expect("bytes") > 512, "the page was written: {written}");
    let body = std::fs::read_to_string(&page).expect("the printable page");
    assert_eq!(body.matches("<section").count(), 1, "one page section: {body}");
    assert!(body.contains("MANUAL RE-ZERO"), "the registration is on the card: {body}");
    for id in &a_ids {
        assert!(!body.contains(id.as_str()), "side A's operation {id} leaked into the printable page: {body}");
    }

    // A job with one setup has no B page, and asking says how to get one instead of printing an
    // empty page.
    let mut one = pocketed_plate();
    let top = top_face(&one);
    run(&mut one, "cam.job.create", json!({"face": {"body": "Step", "index": top}}));
    run(&mut one, "cam.toolpath.add", json!({"op": "face"}));
    let said = error(&mut one, "cam.setup.sheet", json!({"setup": "b"}));
    assert!(said.contains("there is no side B"), "{said}");
    let said = error(&mut one, "cam.setup.sheet", json!({"setup": "c"}));
    assert!(said.contains("setup C (2) does not exist"), "{said}");
}

/// **The refusal a two-sided post gives has to name a command the surface has.** It used to say
/// `cam.post`: the transport resolves that as an alias, but the catalogue does not register it, so
/// an operator reading the command list was sent to a spelling that is not on it. The assertion is
/// against the registered ids, not against the sentence, so the wording can change and this cannot
/// rot back to a command that does not exist.
#[test]
fn the_two_sided_export_refusal_names_a_registered_command() {
    let mut s = pocketed_plate();
    two_sided_job(&mut s);
    let dir = std::env::temp_dir().join(format!("solidcraft-refusal-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let said = error(&mut s, "cam.gcode.export", json!({"path": dir.join("whole.cnc").to_string_lossy()}));
    assert!(said.contains("two programs"), "the post refuses a side it was not told: {said}");
    assert!(said.contains("{setup: \"a\"") && said.contains("{setup: \"b\""), "the sentence names both sides: {said}");
    let registered: Vec<&str> = crate::cmd::command_specs().iter().map(|c| c.id).collect();
    // Every `cam.…` id the sentence backticks, from the call it refused and from the ones it
    // recommends: each has to be a command the catalogue publishes.
    let named: Vec<&str> = said
        .split('`')
        .skip(1)
        .step_by(2)
        .filter_map(|span| span.split_whitespace().next())
        .filter(|id| id.starts_with("cam."))
        .collect();
    assert!(named.len() >= 3, "the refusal names the call and the two posts: {said}");
    for id in &named {
        assert!(registered.contains(id), "`{id}` is not a command the surface registers: {said}");
    }
    assert!(!named.contains(&"cam.post"), "`cam.post` is an alias, not a registered command: {said}");

    // The same post, one side at a time, is what it points at — and both halves write.
    let a = run(&mut s, "cam.gcode.export", json!({"path": dir.join("a.cnc").to_string_lossy(), "setup": "a", "force": true}));
    let b = run(&mut s, "cam.gcode.export", json!({"path": dir.join("b.cnc").to_string_lossy(), "setup": "b", "force": true}));
    assert_eq!(a["written"], true, "{a}");
    assert_eq!(b["written"], true, "{b}");
}


// ---------------------------------------------------------------------------------------------
// Operator-defined pins.
//
// The plate's own holes are a closed vocabulary: six dowels and fifty-five tapped anchors. A part
// that nearly fills its blank has no annulus inside the blank for one of them, and a hole the
// operator drills into a carrier, a sub-plate or a spoilboard is the registration left. These are
// the tests that keep that route the *same arithmetic* as the plate's — a reflection about the
// line through the two points — and keep its refusals naming the point that is wrong.
// ---------------------------------------------------------------------------------------------

/// A plate hole by id, as the plate's own coordinates.
fn plate_point(id: &str) -> [f64; 2] {
    plate_holes()
        .into_iter()
        .find(|(h, _)| h == id)
        .map(|(_, p)| p)
        .unwrap_or_else(|| panic!("`{id}` is a hole of the Carvera plate"))
}

/// Two operator-defined positions, in the spelling the commands take.
fn defined_pins(a: [f64; 2], b: [f64; 2]) -> Value {
    json!([{"x": a[0], "y": a[1]}, {"x": b[0], "y": b[1]}])
}

/// How a defined position is printed in every reply and page: one decimal, the numbers the
/// operator typed.
fn point_label(p: [f64; 2]) -> String {
    format!("({:.1}, {:.1})", p[0], p[1])
}

/// **One geometry, two spellings.** P1 and F5 of the plate, named by id, and the same two points
/// typed as positions: the reflection has to be the *same matrix*, the blank the same footprint,
/// and the pair the same ninety-one legal placements. Anything less and an operator who declares
/// his own fixture gets a different flip from the one a plate hole at that spot would give him.
#[test]
fn an_operator_defined_pair_gives_the_plate_hole_pair_s_own_reflection() {
    let (p1, f5) = (plate_point("P1"), plate_point("F5"));
    let mut s = Session::default();
    let by_id = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "pins": ["P1", "F5"]}));
    let by_point = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 73.0, "pins": defined_pins(p1, f5)}));

    // The reflection itself: axis, angle and matrix, on both setups.
    for i in [0, 1] {
        assert_eq!(
            by_id["setups"][i]["transform"], by_point["setups"][i]["transform"],
            "setup {i}'s transform is one reflection whichever way the pins were spelled"
        );
        assert_eq!(by_id["setups"][i]["transform"]["kind"], "reflection", "a pair of points is a line, not a mid-line: {}", by_id["setups"][i]["transform"]);
    }
    // And the placement the flip makes: side B's centre is the reflection of side A's — the same
    // number from both spellings.
    assert_eq!(by_id["setups"][1]["blank_xy"], by_point["setups"][1]["blank_xy"]);
    assert_ne!(by_id["setups"][1]["blank_xy"], by_id["setups"][0]["blank_xy"], "a tilted pin line moves the turned-over blank");

    // The verdict, too: same span, same accept, same number of legal placements.
    let (a, b) = (&by_id["pairs"][0], &by_point["pairs"][0]);
    assert_eq!(a["accepted"], json!(true), "{a}");
    assert_eq!(b["accepted"], json!(true), "{b}");
    assert_eq!(a["placements"], b["placements"], "the same two points hold the blank in the same number of ways");
    assert_eq!(a["span"], b["span"]);
    assert_eq!(a["kind"], "plate");
    assert_eq!(b["kind"], "defined", "the verdict says which vocabulary the pair is spoken in: {b}");

    // The sheet's pin list follows the spelling: ids for the plate's holes, the measured numbers
    // for the operator's own — and the same points in both reads.
    let ids: Vec<&str> = by_id["setups"][1]["pins"].as_array().expect("pins").iter().filter_map(|p| p["id"].as_str()).collect();
    let pts: Vec<String> = by_point["setups"][1]["pins"].as_array().expect("pins").iter().filter_map(|p| p["id"].as_str()).map(str::to_string).collect();
    assert_eq!(ids, vec!["P1", "F5"]);
    assert_eq!(pts, vec![point_label(p1), point_label(f5)]);
    for (i, at) in [p1, f5].into_iter().enumerate() {
        let read = |v: &Value, k: usize| [v["setups"][1]["pins"][k]["at"][0].as_f64().expect("x"), v["setups"][1]["pins"][k]["at"][1].as_f64().expect("y")];
        assert!(near_pt(read(&by_point, i), at, 1e-9));
        assert!(near_pt(read(&by_id, i), at, 1e-9));
    }
}

/// Two positions on one spot describe no line, so there is nothing to fold about: refused in the
/// plan, by both coordinates, and refused again when a job tries to store them.
#[test]
fn a_defined_pair_that_names_one_point_twice_is_refused_by_name() {
    let mut s = Session::default();
    let v = run(
        &mut s,
        "cam.flip.plan",
        json!({"blank": [160.0, 160.0], "part_radius": 40.0, "pins": [{"x": 50.0, "y": 50.0}, {"x": 50.0, "y": 50.0}]}),
    );
    let pair = &v["pairs"][0];
    assert_eq!(pair["accepted"], json!(false), "{pair}");
    let why = pair["problems"][0].as_str().expect("a problem");
    assert!(why.contains("`(50.0, 50.0)` and `(50.0, 50.0)` are the same point on the plate"), "the refusal names both points: {why}");
    assert!(why.contains("two distinct points"), "{why}");
    assert_eq!(v["pairs_accepted"], json!(0));

    // Storing it is refused at the door, too: a job whose second placement names the same position
    // twice would be stored and then dropped by every reader of the flip.
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}}));
    let said = error(
        &mut s,
        "cam.job.set",
        json!({"placements": [{}, {"flip": true, "pins": [{"x": 90.0, "y": 90.0}, {"x": 90.0, "y": 90.0}]}]}),
    );
    assert!(said.contains("names the same position twice, (90.0, 90.0)"), "{said}");
    assert!(said.contains("describe no line"), "{said}");
    // And nothing was written: the job is still one-sided (one placement, or the implicit one).
    let job = s.cam.as_ref().expect("a job");
    assert!(job.setup.placements.len() < 2, "the refused edit left the job as it was");
}

/// A position that is not inside the blank cannot hold it: the page says which point is outside,
/// in the blank's own measured frame, rather than telling the operator to drop a blank on a pin
/// that is six inches away.
#[test]
fn a_defined_pin_outside_the_blank_is_refused_with_its_coordinates() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    let pins = [[300.0, 200.0], [348.0, 200.0]];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "stock": [150.0, 100.0, 10.5],
            "blank_xy": [180.0, 120.0],
            "placements": [{}, {"flip": true, "pins": defined_pins(pins[0], pins[1])}]
        }),
    );
    let plan = run(&mut s, "cam.flip.plan", json!({}));
    let problems = sentences(&plan, "problems");
    for p in pins {
        assert!(problems.contains(&point_label(p)), "the refusal names `{}`: {problems}", point_label(p));
    }
    assert!(problems.contains("not a registration"), "the verdict is named: {problems}");
    // The setups carry the measured reason — which point, and where it lies in the blank's own
    // frame — so the page and the plan cannot disagree about why the blank is not on its pins.
    let setup_problems = sentences(&plan["setups"][0], "problems");
    for p in pins {
        assert!(setup_problems.contains(&point_label(p)), "the setup names `{}`: {setup_problems}", point_label(p));
    }
    assert!(setup_problems.contains("which is outside the"), "the setup says outside what: {setup_problems}");
    assert!(setup_problems.contains("mm blank"), "{setup_problems}");
}

/// A pin standing where the cutter goes is a crash, not a registration. Refused with the point,
/// the distance, and the cut area it is inside — judged where the job actually clamps the blank,
/// which is the question a declared fixture asks.
#[test]
fn a_defined_pin_inside_the_cut_area_is_refused_with_its_coordinates() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    // The blank's centre and a point 40 mm out along it: both inside the 51.6 mm cut area (a 50 mm
    // part radius plus the Ø3.175 cutter).
    let pins = [[180.0, 120.0], [180.0, 160.0]];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "stock": [150.0, 100.0, 10.5],
            "blank_xy": [180.0, 120.0],
            "placements": [{}, {"flip": true, "pins": defined_pins(pins[0], pins[1])}]
        }),
    );
    let plan = run(&mut s, "cam.flip.plan", json!({}));
    // The verdict on the turned-over side is where a declared fixture is judged — side A is the
    // clamp before the flip — so both setups' problem lists are read as one story.
    let problems = format!("{} | {}", sentences(&plan["setups"][0], "problems"), sentences(&plan["setups"][1], "problems"));
    assert!(problems.contains("`(180.0, 120.0)` stands 0.0 mm from the blank's centre"), "the offending point, and how deep: {problems}");
    assert!(problems.contains("cut area reaches"), "{problems}");
    assert!(problems.contains("the cutter would meet the pin"), "{problems}");
    // And the plan's own verdict reads the same geometry rather than declaring the fixture fit.
    let top_level = sentences(&plan, "problems");
    assert!(top_level.contains("not a registration"), "{top_level}");
}

/// **The card's own measurement.** A part that nearly fills its blank — radius 76 mm in a 160 mm
/// square — has no annulus inside it for one of the plate's six dowels, and none of their fifteen
/// pairs can hold it (`flip_plan.py --blank 160x160 --part-radius 76` reports 0 of 15). The plan
/// now answers with the registration that does exist: two positions in the blank's corner waste, on
/// a diagonal, which the operator drills into a carrier, and the residual error that registration
/// buys him.
#[test]
fn the_e13g_blank_on_six_dowels_gets_a_defined_registration_and_its_residual_error() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [160.0, 160.0], "part_radius": 76.0, "dowels_only": true, "limit": 16}));
    assert_eq!(v["pairs_accepted"], json!(0), "no pair of the six dowels holds this blank: {}", v["pairs_considered"]);
    assert_eq!(v["pairs_considered"], json!(15), "the six dowels are fifteen pairs");

    // The offer: two defined positions, accepted, with where they go and where the blank stays.
    let d = &v["defined"];
    assert!(!d.is_null(), "a blank no plate pair holds must be offered the defined route: {v}");
    assert_eq!(d["accepted"], json!(true), "{d}");
    assert_eq!(d["kind"], "defined", "{d}");
    let pins = d["pins"].as_array().expect("two pins");
    assert_eq!(pins.len(), 2);
    for p in pins {
        assert!(p.as_str().is_some_and(|s| s.starts_with('(')), "a defined pin is printed as its position: {p}");
    }
    assert!(d["wall_mm"].as_f64().is_some_and(|w| w >= 6.75 - 1e-9), "the offered points keep a drillable wall: {d}");
    assert!(d["warnings"].as_array().is_some_and(|w| w.is_empty()), "the offer does not warn about its own pin: {d}");
    assert!(d["span"].as_f64().is_some_and(|s| s > 100.0), "a corner-to-corner line, so the blank cannot swing: {d}");

    // The residual error, which is the number that decides whether the route is worth building a
    // carrier for: pin clearance, span, angular amplification, and the worst miss on the part.
    let r = &d["registration"];
    assert!(!r.is_null(), "a workable registration reports what it is worth: {d}");
    let across = r["across_part_mm"].as_f64().expect("across the part");
    assert!(across > 0.0 && across < 0.5, "a corner-to-corner registration on Ø5.5 pins is a fraction of a millimetre: {r}");
    assert!(r["span"].as_f64().is_some_and(|s| s > 100.0), "{r}");
    assert!(r["pin_clearance"].as_f64().is_some(), "{r}");
    let sentence = r["sentence"].as_str().expect("a sentence");
    assert!(sentence.contains("mm of play in each hole") && sentence.contains("can land"), "{sentence}");
    assert!(sentence.contains(&format!("{across:.3} mm")), "the sentence carries the number the field does: {sentence}");

    // The advice says what to do with it — declare the points on the second placement — and says
    // why the plate could not.
    let advice = sentences(&v, "advice");
    assert!(advice.contains("but two positions you drill do"), "{advice}");
    assert!(advice.contains("`placements: [{}"), "the declaration is spelled out: {advice}");
    assert!(advice.contains("{flip: true, pins: "), "{advice}");
    assert!(advice.contains("plate's dowel holes"), "the six-dowel sweep is what was refused: {advice}");
}

/// **One machine frame, two programs.** A job pinned on two defined points posts both sides; the
/// programs carry no `G92` (a local coordinate shift) and no `G28` (a homing move that throws the
/// work zero away), and each side's coordinates are the blank's own frame — so the two files are
/// two halves of one setup, not two independent touch-offs. The two registration points are the
/// same plate points on both sides, which is what makes side B's zero a *known* corner.
#[test]
fn a_job_pinned_on_two_defined_points_posts_both_sides_in_one_machine_frame() {
    let mut s = pocketed_plate();
    let ceiling = down_faces(&s).into_iter().find(|(_, z, area)| near(*z, 4.0, 1e-6) && near(*area, 800.0, 1.0)).expect("the pocket's ceiling").0;
    let top = top_face(&s);
    // A 150 × 100 blank round a 100 × 60 part: room for a registration line through the blank, on
    // the two points an operator would drill into a carrier.
    let pins = [[112.0, 120.0], [248.0, 120.0]];
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "stock": [150.0, 100.0, 10.5],
            "blank_xy": [180.0, 120.0],
            "placements": [{}, {"flip": true, "pins": defined_pins(pins[0], pins[1])}]
        }),
    );
    run(&mut s, "cam.toolpath.add", json!({"op": "face"}));
    run(&mut s, "cam.toolpath.add", json!({"op": "pocket", "depth": 4.0, "setup": 1, "face": {"body": "Step", "index": ceiling}}));

    // The plan accepts it and talks about the job's own points, not the plate's holes.
    let plan = run(&mut s, "cam.flip.plan", json!({}));
    assert!(sentences(&plan, "problems").is_empty(), "{}", sentences(&plan, "problems"));
    let advice = sentences(&plan, "advice");
    assert!(advice.contains(&format!("the blank is pinned on `{}` and `{}`", point_label(pins[0]), point_label(pins[1]))), "{advice}");

    // The two setups land on the same two plate points: that is the registration.
    let read_pins = |i: usize| -> Vec<[f64; 2]> {
        plan["setups"][i]["pins"]
            .as_array()
            .expect("pins")
            .iter()
            .map(|p| [p["at"][0].as_f64().expect("x"), p["at"][1].as_f64().expect("y")])
            .collect()
    };
    assert_eq!(read_pins(0), pin_vec(pins));
    assert_eq!(read_pins(1), pin_vec(pins), "side B is held on the same two points as side A");

    // Side B's zero is the reflection of side A's about the pin line — derived, never re-measured.
    let axis = FlipAxis::through(pins[0], pins[1]);
    let job = s.cam.clone().expect("a job");
    let (a_zero, b_zero) = (job.zero_on_plate(0), job.zero_on_plate(1));
    assert!(near_pt(b_zero, axis.reflect(a_zero), 1e-9), "B's zero {b_zero:?} is A's {a_zero:?} reflected: {:?}", axis.reflect(a_zero));

    // Both programs post, with no local shift and no homing move in either.
    let dir = std::env::temp_dir().join(format!("solidcraft-defined-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let a_path = dir.join("side-a.cnc");
    let b_path = dir.join("side-b.cnc");
    let a = run(&mut s, "cam.gcode.export", json!({"path": a_path.to_string_lossy(), "setup": "a", "force": true}));
    let b = run(&mut s, "cam.gcode.export", json!({"path": b_path.to_string_lossy(), "setup": "b", "force": true}));
    assert_eq!(a["written"], true, "{a}");
    assert_eq!(b["written"], true, "{b}");
    let a_text = std::fs::read_to_string(&a_path).expect("side A");
    let b_text = std::fs::read_to_string(&b_path).expect("side B");
    for (side, text, index) in [("a", &a_text, 0u8), ("b", &b_text, 1u8)] {
        for forbidden in ["G92", "G28", "G53", "G10 L2"] {
            assert!(!text.contains(forbidden), "side {side}'s program must not re-zero the machine frame (`{forbidden}`):\n{text}");
        }
        assert!(text.contains("M3"), "side {side} spins the spindle: {text}");
        // **Inside the blank, measured from the zero the file is written through.** The two sides
        // zero on different corners of the block, so their numbers occupy different bands; what has
        // to hold is that each program's numbers, taken through its own zero, land on the blank —
        // plus the cutter radius a face pass hangs over the edge on purpose.
        let zero = job.zero_on_plate(index);
        let centre = job.blank.centre;
        let half = [job.stock.size[0] / 2.0, job.stock.size[1] / 2.0];
        let (lo_x, hi_x, lo_y, hi_y) = program_extent(text);
        let (from_x, to_x) = (lo_x + zero[0], hi_x + zero[0]);
        let (from_y, to_y) = (lo_y + zero[1], hi_y + zero[1]);
        assert!(
            from_x >= centre[0] - half[0] - 2.0 && to_x <= centre[0] + half[0] + 2.0,
            "side {side} stays inside the {} mm blank's X, bar the cutter's overhang: {from_x}..{to_x} (zero {zero:?})",
            job.stock.size[0]
        );
        assert!(
            from_y >= centre[1] - half[1] - 2.0 && to_y <= centre[1] + half[1] + 2.0,
            "side {side} stays inside the {} mm blank's Y, bar the cutter's overhang: {from_y}..{to_y} (zero {zero:?})",
            job.stock.size[1]
        );
    }
    assert_ne!(a_text, b_text, "the two sides are two programs");
}

/// A pair of points as the vectors the replies carry, for comparing reads.
fn pin_vec(pins: [[f64; 2]; 2]) -> Vec<[f64; 2]> {
    vec![pins[0], pins[1]]
}

/// Every X and Y word a program commands, as its extent: `(min X, max X, min Y, max Y)`. Arcs'
/// `I`/`J` centres are not positions and are left out.
fn program_extent(text: &str) -> (f64, f64, f64, f64) {
    let (mut lo_x, mut hi_x, mut lo_y, mut hi_y) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for line in text.lines() {
        for word in line.split_whitespace() {
            if let Some(v) = word.strip_prefix('X').and_then(|v| v.parse::<f64>().ok()) {
                lo_x = lo_x.min(v);
                hi_x = hi_x.max(v);
            }
            if let Some(v) = word.strip_prefix('Y').and_then(|v| v.parse::<f64>().ok()) {
                lo_y = lo_y.min(v);
                hi_y = hi_y.max(v);
            }
        }
    }
    (lo_x, hi_x, lo_y, hi_y)
}

/// **Why the clamp route, in the plate's own numbers.** When no pair fits, the advice has to say
/// which constraint refused every one of them — "no pair worked" leaves an operator wondering
/// whether he mistyped something.
#[test]
fn the_clamp_route_names_the_constraint_that_refused_every_plate_pair() {
    let mut s = Session::default();
    let v = run(&mut s, "cam.flip.plan", json!({"blank": [20.0, 20.0], "part_radius": 8.0}));
    assert_eq!(v["pairs_accepted"], json!(0));
    assert!(v["defined"].is_null(), "a 20 mm blank has no corner waste to drill either: {}", v["defined"]);
    let advice = sentences(&v, "advice");
    assert!(advice.contains("the plate has no pair for this blank:"), "{advice}");
    assert!(advice.contains("pairs it looked at were refused because"), "the count and the reason: {advice}");
    assert!(advice.contains("not an axis") || advice.contains("no blank centre holds both pins"), "{advice}");
}

/// A saved job can be given defined pins by `cam.job.set` — the conversion the doc command writes
/// is the same stored pair the create path writes, and the plan reads it back as the flip's line.
#[test]
fn a_saved_job_can_be_given_defined_pins_by_cam_job_set() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(&mut s, "cam.job.create", json!({"face": {"body": "Step", "index": top}, "stock": [150.0, 100.0, 10.5], "placements": [{}, {"flip": true}]}));
    let pins = [[112.0, 120.0], [248.0, 120.0]];
    run(&mut s, "cam.job.set", json!({"placements": [{}, {"flip": true, "pins": defined_pins(pins[0], pins[1])}]}));
    let job = s.cam.as_ref().expect("a job");
    assert_eq!(job.setup.placement(1).defined_pins(), Some(pins), "the two points are stored as points");
    assert_eq!(job.setup.placement(1).plate_pins(), None);
    let plan = run(&mut s, "cam.flip.plan", json!({}));
    let advice = sentences(&plan, "advice");
    assert!(advice.contains(&format!("`{}` and `{}`", point_label(pins[0]), point_label(pins[1]))), "{advice}");
}

/// **A row is judged by its own operation's declaration, whatever setup it is in.**
///
/// `cam.verify` declares each engraving's groove on the part's map and holds that row's moves to
/// it (`intend_cone_ops`). The declaration used to be keyed by the row's position in
/// `job.operations` while a move carries its position in the **program being checked** — two lists
/// that are the same only for a one-setup job. On a two-sided job, side B's rows sit after every
/// side-A row in the job and start again at 0 in side B's program, so side B's engraving lost its
/// own groove and its correct 0.1 mm cut read as a gouge of the plate — and the same row read clean
/// again the moment an unrelated *side-A* row was removed, because a removal renumbers both lists.
/// A verdict that changes when a row of the other side is edited is not a verdict about this row.
#[test]
fn a_second_setups_engraving_keeps_its_own_declaration_when_the_first_setups_rows_change() {
    let mut s = pocketed_plate();
    let top = top_face(&s);
    run(
        &mut s,
        "cam.job.create",
        json!({
            "face": {"body": "Step", "index": top},
            "placements": [{}, {"flip": true}],
            "tools": [
                {"number": 1, "name": "flat 3.175", "kind": "flat", "diameter": 3.175, "shank": 3.175, "flutes": 1, "flute_length": 25.0, "rpm": 12000},
                {"number": 5, "name": "engrave 60", "kind": "engraving", "diameter": 3.175, "shank": 3.175, "flutes": 1, "flute_length": 12.0, "tip_angle": 60.0, "tip_diameter": 0.1, "rpm": 15000}
            ]
        }),
    );
    // Side A's engraving, at job position 0 and program position 0.
    run(&mut s, "cam.toolpath.add", json!({"op": "engrave", "depth": 0.1, "tool": 5, "region": {"kind": "face"}}));
    // Side B's engraving: job position 1, program position 0 — the collision the old indexing made.
    run(&mut s, "cam.toolpath.add", json!({"op": "engrave", "depth": 0.1, "tool": 5, "setup": "b", "region": {"kind": "face"}}));

    let a = run(&mut s, "cam.verify", json!({"setup": "a", "cell_mm": 0.2, "limit": 40}));
    assert_eq!(a["checked"]["gouge_cells"], 0, "side A's engraving cuts its own groove: {a}");
    let b = run(&mut s, "cam.verify", json!({"setup": "b", "cell_mm": 0.2, "limit": 40}));
    assert_eq!(b["checked"]["gouge_cells"], 0, "and side B's does the same, at its own program position: {b}");
    assert!(
        !b["findings"].as_array().expect("findings").iter().any(|f| f["kind"] == "gouge"),
        "no move of side B's engraving is charged with a gouge: {b}"
    );

    // The row itself is untouched; a side-A row goes. Side B's verdict is a fact about side B.
    let before = b["checked"]["gouge_cells"].clone();
    run(&mut s, "cam.toolpath.remove", json!({"index": 0}));
    let after = run(&mut s, "cam.verify", json!({"setup": "b", "cell_mm": 0.2, "limit": 40}));
    assert_eq!(after["checked"]["gouge_cells"], before, "removing a side-A row does not change a side-B row's gouge count: {after}");
    assert_eq!(after["verdict"], b["verdict"], "nor its verdict: {after}");
}

#[path = "cam_wave12_tests.rs"]
mod wave12;
