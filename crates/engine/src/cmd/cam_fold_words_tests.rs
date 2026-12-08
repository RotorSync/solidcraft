//! **The fold a page prints is the line the blank really turns about** — not `flip_axis`.
//!
//! The delivered side-B sheet said `Flip  front-to-back, about an axis along X` directly above the
//! two pins its own `Holding` row named, and those pins stood one above the other at x = 80: a
//! *vertical* fold line, which mirrors X. The words came from `SetupPlacement::mirrors_y()` (the
//! clamp route's default, `flip_axis: "x"`), so an operator who followed them folded the blank the
//! other way and landed the part a pin spacing out — where the part-off relief cuts somewhere
//! else, on a finished part.
//!
//! These pin both readings: the sentence the plan and the sheet print, *and* the centre the
//! sentence describes, so a change that fixes one and not the other fails here.

use serde_json::{Value, json};

use super::*;
use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn pocketed_plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 60, "height": 10, "body_name": "Step"}));
    s.selection = vec![crate::Sel::Body { name: "Step".to_string() }];
    s
}

fn top_face(s: &Session) -> u64 {
    let body = s.model.state().bodies.first().map(|b| b.body.clone()).expect("a body");
    let faces = body.faces(body.size() * 2e-3).expect("faces");
    faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 1.0)
        .max_by(|a, b| a.area.total_cmp(&b.area))
        .map(|f| f.index as u64)
        .expect("a top face")
}

/// One pair: the two plate holes, the blank centre it holds, and what the words have to say.
struct Case {
    pins: [&'static str; 2],
    blank_xy: [f64; 2],
    /// The angle the fold line makes with +X, as the page prints it.
    line: &'static str,
    /// Which of the blank's axes the fold mirrors.
    mirror: &'static str,
    /// Whether the fold keeps the centre's Y (vertical line) or its X (horizontal line).
    vertical: bool,
}

const CASES: [Case; 2] = [
    // `D3` (80, 75) and `E3` (80, 120) share an X: the fold line is vertical, at 90°.
    Case {
        pins: ["D3", "E3"],
        blank_xy: [70.0, 97.5],
        line: "vertical on the plate, 90.0° from +X",
        mirror: "the blank lands mirrored left-to-right: X mirrors and Y stays",
        vertical: true,
    },
    // `D3` (80, 75) and `D4` (125, 75) share a Y: the fold line is horizontal, at 0°.
    Case {
        pins: ["D3", "D4"],
        blank_xy: [100.0, 90.0],
        line: "horizontal on the plate, 0.0° from +X",
        mirror: "the blank lands mirrored front-to-back: Y mirrors and X stays",
        vertical: false,
    },
];

fn read(p: &Value) -> [f64; 2] {
    [p[0].as_f64().expect("x"), p[1].as_f64().expect("y")]
}

#[test]
fn a_vertical_pin_line_folds_left_to_right_and_a_horizontal_one_front_to_back() {
    for case in CASES {
        let mut s = pocketed_plate();
        let top = top_face(&s);
        // The placement names **no** `flip_axis`, so it defaults to `x` — the value a page that
        // reads `mirrors_y()` alone prints, and the one that must *not* decide the fold.
        let mut second = json!({"flip": true, "pins": case.pins});
        second["blank_xy"] = json!(case.blank_xy);
        run(
            &mut s,
            "cam.job.create",
            json!({"face": {"body": "Step", "index": top}, "blank_xy": case.blank_xy, "placements": [{}, second]}),
        );

        let name = format!("{}`/`{}", case.pins[0], case.pins[1]);
        let through = format!("the line through `{}` and `{}`", case.pins[0], case.pins[1]);

        // --- the plan: the sentence, and the transform it describes ---------------------------
        let plan = run(&mut s, "cam.flip.plan", json!({}));
        let a = read(&plan["setups"][0]["blank_xy"]);
        let b = read(&plan["setups"][1]["blank_xy"]);
        // The matrix the card is really about: a vertical line keeps the centre's Y and moves its
        // X; a horizontal one keeps X and moves Y.
        if case.vertical {
            assert!(near(a[1], b[1], 1e-6), "{name}: a vertical fold keeps the centre's Y: {a:?} -> {b:?}");
            assert!(!near(a[0], b[0], 1e-6), "{name}: ... and moves its X: {a:?} -> {b:?}");
        } else {
            assert!(near(a[0], b[0], 1e-6), "{name}: a horizontal fold keeps the centre's X: {a:?} -> {b:?}");
            assert!(!near(a[1], b[1], 1e-6), "{name}: ... and moves its Y: {a:?} -> {b:?}");
        }
        let step = plan["setups"][1]["instructions"][0].as_str().expect("the first step");
        assert!(step.contains(&through), "{name}: the first step names the line: {step}");
        assert!(step.contains(case.line), "{name}: and its angle: {step}");
        assert!(!step.contains("front-to-back (about an axis along"), "{name}: the field's default must not survive: {step}");
        let advice = plan["advice"]
            .as_array()
            .expect("advice")
            .iter()
            .filter_map(|a| a.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        assert!(advice.contains(&through), "{name}: the advice names the line: {advice}");
        assert!(advice.contains(case.line), "{name}: and its angle: {advice}");
        assert!(advice.contains(case.mirror), "{name}: and which axis mirrors: {advice}");

        // --- the sheet: the same sentence on the page that goes to the machine ---------------
        let sheet = run(&mut s, "cam.setup.sheet", json!({}));
        let side = &sheet["sheet"]["second"];
        assert!(!side.is_null(), "{name}: a two-setup job has a side-B page: {sheet}");
        let flip = side["flip"].as_str().expect("the flip row");
        assert!(flip.contains(&through), "{name}: the page names the pins: {flip}");
        assert!(flip.contains(case.line), "{name}: and the angle: {flip}");
        assert!(flip.contains(case.mirror), "{name}: and which axis mirrors: {flip}");
        assert!(!flip.contains("about an axis along"), "{name}: no compass default survives: {flip}");
        // The stock B starts from is turned over by the same line, in the same words.
        let stock = side["stock"].as_str().expect("the carried stock");
        assert!(stock.contains(&through), "{name}: the carried stock turns over about the line: {stock}");
        // And the page itself carries it — wrapped, so compare on the flattened text.
        let page = sheet["text"]
            .as_array()
            .expect("text")
            .iter()
            .filter_map(|l| l.as_str())
            .collect::<Vec<_>>()
            .join("\n")
            .split_whitespace()
            .collect::<Vec<_>>()
            .join(" ");
        assert!(page.contains(&through), "{name}: the printed page names the line: {page}");
        assert!(page.contains(case.line), "{name}: ... and its angle: {page}");

        // --- the zero corner, read from the same fold -----------------------------------------
        // The page tells the operator which corner to touch off. It has to be a corner of the
        // blank **as the flip leaves it**, and the corner it was has to be the one the reflection
        // maps there — not the `back-left` the compass words used to assert whatever the fold.
        let corners = side["corners"].as_array().expect("the side-B corners");
        let zero = read(&side["zero_corner"]);
        let on_it = corners
            .iter()
            .any(|c| near(read(c)[0], zero[0], 1e-6) && near(read(c)[1], zero[1], 1e-6));
        assert!(on_it, "{name}: the zero sits on a corner of the blank as it now lies: {zero:?} in {corners:?}");
        // The name is read from the footprint's own bounding box here too, independently of the
        // engine: a reflection leaves the corners in reversed array order, so the name is where
        // the point lies, not its index.
        let named = |p: [f64; 2]| {
            let xs: Vec<f64> = corners.iter().map(|c| read(c)[0]).collect();
            let ys: Vec<f64> = corners.iter().map(|c| read(c)[1]).collect();
            let (lo_x, hi_x) = (xs.iter().cloned().fold(f64::INFINITY, f64::min), xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
            let (lo_y, hi_y) = (ys.iter().cloned().fold(f64::INFINITY, f64::min), ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
            let band = |v: f64, lo: f64, hi: f64| if (v - lo).abs() <= 1e-6 { "front" } else if (v - hi).abs() <= 1e-6 { "back" } else { "?" };
            let column = |v: f64, lo: f64, hi: f64| if (v - lo).abs() <= 1e-6 { "left" } else if (v - hi).abs() <= 1e-6 { "right" } else { "?" };
            let band = if (p[1] - hi_y).abs() <= 1e-6 { "back" } else { band(p[1], lo_y, hi_y) };
            format!("{band}-{}", column(p[0], lo_x, hi_x))
        };
        let zero_words = side["zero"].as_str().expect("the zero row");
        let now = named(zero);
        assert!(zero_words.contains(&format!("now the {now} one")), "{name}: the page names that corner: {zero_words}");
        // Before the flip it was another corner: the fold cannot bring a corner onto itself.
        assert!(zero_words.contains("before the flip"), "{name}: the page says which corner it was: {zero_words}");
        let was = zero_words.split("was at the ").nth(1).and_then(|s| s.split(" before").next());
        assert!(was.is_some_and(|w| w != now), "{name}: and it is a different corner: {zero_words}");
    }
}
