//! `cam.flip.plan`: can this blank be turned over on this machine's plate, and where does each
//! side cut?
//!
//! The engine could cut one side of a blank. A second side is a second *setup*: the blank is
//! lifted, turned over, and put back — and the program for what was underneath it has to know
//! where the part now is. There are two routes, and this module computes both:
//!
//! * **Pinned.** Two pins stand in two holes of the plate; the blank was drilled for the same two
//!   in side A; the flip turns the blank about the line through them. A reflection about that
//!   line fixes every point on it, so both pins map to themselves and the turned-over blank is
//!   held by the same two pins in the same two holes: the blank lands where the reflection says,
//!   to the pins' own accuracy. What the pins do **not** do is carry the work offset across — side
//!   B's program has its own X0 Y0, on the blank's corner as the flip leaves it, which is a
//!   different place on the plate — so the controller's zero is touched again before side B runs.
//!   `zero_story` is the one sentence about that, and it reads `CamJob::zero_on_plate` like the
//!   setup sheet's `Zero` line and the posted program's anchors do.
//!
//!   There is a further limit the sweep can find and the arithmetic cannot fix: a pair is only a
//!   *registration* if both pins land in material. A pair whose pins sit on the blank's edge is a
//!   placement the plate accepts (the blank and its mirror still fit) and a hole nobody can drill,
//!   so `plan` reports it as a registration limitation instead of advising a drill — see
//!   `pin_wall`.
//!
//! * **Clamped, re-zeroed by hand.** No hardware: side A is cut, the blank is turned over, and
//!   the operator re-zeros X0 Y0 on the blank's own bottom-left corner and Z on the new top face.
//!   The program's X0 Y0 *is* the blank's corner, so the second program is already in the right
//!   frame; what it needs is the geometry as it stands after the flip.
//!
//! The first route is arithmetic that can fail, and the second cannot. So the planner answers both
//! and never refuses the job: [`plan`] reports every candidate pair with the reason it was
//! accepted or refused, and a part that no pair can hold — the E13g part, ⌀146 on a 160 mm blank,
//! which no pair of the plate's dowel holes can flip — still plans, on the clamp route.
//!
//! ## The transform
//!
//! For a point `p` and pins `a`, `b`:
//!
//! ```text
//! p' = a + 2·((p − a)·û)·û − (p − a)          û = (b − a) / |b − a|
//! ```
//!
//! Z is not part of it. The blank is inverted, so the face that was the top is the face on the
//! plate; since the blank is the same thickness and lies on the same plate, its new top face is
//! at the same machine Z the old one was, and a program whose Z0 is the top face needs no
//! re-touch for the flip itself.
//!
//! ## The constraint nobody expects
//!
//! The turned-over blank has to sit wholly on the plate too. Where the plate edge is parallel to
//! the pin line, that is `s ≤ 2·d` for a blank of side `s` and a line `d` from the edge — a pin
//! hole 52.5 mm from the front edge can hold a 105 mm blank and no bigger one. Where the line is
//! tilted the reflected footprint is a *rotated* square, which needs more room still, so the
//! sweep checks the four corners of both footprints rather than trusting the rule.

use cam_post::model::Rotary as PostRotary;
use serde_json::Value;

use crate::cmd::cam::StockFrame;
use crate::cmd::cam::TryState;
use crate::cmd::CommandSpec;
use crate::machine::{BedHole, BlankPlacement, MachineProfile};
use crate::params::bad;
use crate::schema::cam::{
    CamAcceptedView, CamFlipPairView, CamFlipPinView, CamFlipPinsParam, CamFlipPlanParams, CamFlipPlanResult, CamFlipRegistrationView,
    CamFlipReasonView, CamFlipSetupView, CamFlipTransformView, CamSetupView,
};
use crate::schema::{output_schema_for, TypedContract};
use crate::{EngineError, Result, Session};

/// The plate holes' bore when the profile does not publish one, mm. A Carvera's tapped plate
/// holes are ⌀5.5.
const DEFAULT_PIN_MM: f64 = 5.5;
/// How much material a pin needs around it in the blank before the hole is a hole rather than a
/// notch in the edge, mm — `pin_d/2` is added to this. This is the pin wall Austin's correction
/// named: a ⌀5.5 hole centred on the blank's edge is not a hole.
const PIN_WALL_MM: f64 = 4.0;
/// The shortest pair of pins that still holds a blank straight, mm. Two pins 20 mm apart let a
/// blank rotate about them, and a blank that rotates is a second side cut in the wrong place.
const DEFAULT_MIN_SPAN_MM: f64 = 40.0;
/// How far the sweep moves between candidate blank centres, mm. The same step
/// `~/solidcraft-tools/flip_plan.py` uses, so the two report the same placement.
const SWEEP_STEP_MM: f64 = 0.5;
/// A pin line this close to parallel with a plate edge is treated as parallel, degrees: inside
/// that, `s ≤ 2·d` is the exact constraint and the refusal can say the number.
const PARALLEL_DEG: f64 = 5.0;
/// The radial play each pin's hole gives the blank when the caller states none, mm: a drilled and
/// reamed dowel fit. A registration's residual error is priced from it.
const DEFAULT_PIN_CLEARANCE_MM: f64 = 0.05;

const FLIP_CONTRACT: TypedContract<CamFlipPlanParams> = TypedContract::new();

pub const COMMANDS: &[CommandSpec] = &[CommandSpec::new("cam.flip.plan", "Plan the Flip", crate::checked!("cam.flip.plan", plan))
    .at("MANUFACTURE", "SETUP")
    .icon("pattern_flip")
    .noundo()
    .contract(&FLIP_CONTRACT)
    .output(output_schema_for::<CamFlipPlanResult>)
    .params(
        "pins?: [\"P1\", \"F5\"] the two plate holes to pin the blank on (omitted: sweep every pair and report \
         each one's verdict); blank?: [x, y] mm (default: the job's stock); part_radius?: mm (default: half the \
         part's larger side); tool_radius?: mm (default: the widest job tool's); pin_diameter?: mm (default: the \
          plate's bore); dowels_only?: consider only the plate's `dowel` holes; strict?: treat the pin wall as \
         a refusal instead of a warning; limit?: how many candidate pairs to list (default 200, 0 = all); \
         flip_axis?: x (default) | y; margin?: mm the blank must stay on the plate; min_span?: mm → plans the \
         two setups: where each blank sits on the plate, its four corners, where each pin falls in the blank's \
         own coordinates (the registration hole side A drills), the transform between the sides, the deepest Z \
         each side reaches, and every candidate pair with the arithmetic reason it was accepted or refused. \
         Never refuses the job: a part no pin pair can hold still plans on the clamp-and-re-zero route. \
         When a job exists the two setups are **the job's own** — its blank's place and the pins it declares, \
         or clamps and the blank's mid-line — and the swept pairs say where the plate could hold the same \
         blank if it were re-placed instead",
    )];

fn parse<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value) -> Result<T> {
    serde_json::from_value(p.clone()).map_err(|e| bad(cmd, format!("{e}")))
}

fn to_value<T: serde::Serialize>(v: T) -> Result<Value> {
    serde_json::to_value(v).map_err(|e| EngineError::Other(format!("the reply does not serialize: {e}")))
}

// ---------------------------------------------------------------------------------------------
// The geometry: a flip is a reflection about a line, and a line is two points.
// ---------------------------------------------------------------------------------------------

/// The line a flip turns the blank about, on the plate, mm.
///
/// For the pinned route it is the line through the two pins. For the clamp route it is the
/// blank's own mid-line, which turns the blank over onto its own footprint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlipAxis {
    pub a: [f64; 2],
    pub b: [f64; 2],
}

impl FlipAxis {
    /// The line through two plate points.
    pub fn through(a: [f64; 2], b: [f64; 2]) -> Self {
        FlipAxis { a, b }
    }

    /// The blank's own mid-line on the plate: along X (so Y mirrors) or along Y (so X mirrors).
    pub fn midline(centre: [f64; 2], mirrors_y: bool) -> Self {
        if mirrors_y {
            FlipAxis { a: [centre[0] - 1.0, centre[1]], b: [centre[0] + 1.0, centre[1]] }
        } else {
            FlipAxis { a: [centre[0], centre[1] - 1.0], b: [centre[0], centre[1] + 1.0] }
        }
    }

    /// The line's length, mm. Zero for a pair of coincident points, which is not an axis.
    pub fn span(self) -> f64 {
        (self.b[0] - self.a[0]).hypot(self.b[1] - self.a[1])
    }

    /// The line's angle, degrees anticlockwise from +X.
    pub fn angle_deg(self) -> f64 {
        (self.b[1] - self.a[1]).atan2(self.b[0] - self.a[0]).to_degrees()
    }

    /// The unit vector along the line, or `None` when the two points are the same.
    pub fn unit(self) -> Option<[f64; 2]> {
        let n = self.span();
        if !n.is_finite() || n <= 1e-9 {
            return None;
        }
        Some([(self.b[0] - self.a[0]) / n, (self.b[1] - self.a[1]) / n])
    }

    /// The point on the line after a flip: itself, to the last bit that matters.
    pub fn reflect(self, p: [f64; 2]) -> [f64; 2] {
        let Some(u) = self.unit() else { return p };
        let v = [p[0] - self.a[0], p[1] - self.a[1]];
        let along = v[0] * u[0] + v[1] * u[1];
        [self.a[0] + 2.0 * along * u[0] - v[0], self.a[1] + 2.0 * along * u[1] - v[1]]
    }

    /// The flip as a 2D affine matrix, row-major: `x' = m[0][0]·x + m[0][1]·y + m[0][2]`.
    pub fn matrix(self) -> [[f64; 3]; 3] {
        let Some(u) = self.unit() else { return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] };
        // Keep the component along the line, negate the one across it: R = 2uuᵀ − I.
        let (r00, r01) = (2.0 * u[0] * u[0] - 1.0, 2.0 * u[0] * u[1]);
        let (r10, r11) = (r01, 2.0 * u[1] * u[1] - 1.0);
        let t = [
            self.a[0] - r00 * self.a[0] - r01 * self.a[1],
            self.a[1] - r10 * self.a[0] - r11 * self.a[1],
        ];
        [[r00, r01, t[0]], [r10, r11, t[1]], [0.0, 0.0, 1.0]]
    }
}

/// The four corners of a blank, mm on the plate, from its bottom-left corner anticlockwise as
/// seen from above.
pub fn corners(centre: [f64; 2], size: [f64; 2]) -> [[f64; 2]; 4] {
    let (hx, hy) = (size[0] / 2.0, size[1] / 2.0);
    [
        [centre[0] - hx, centre[1] - hy],
        [centre[0] + hx, centre[1] - hy],
        [centre[0] + hx, centre[1] + hy],
        [centre[0] - hx, centre[1] + hy],
    ]
}

/// A plate point in the blank's own frame: millimetres along the blank's two edges from its
/// bottom-left corner.
///
/// The blank's *edges* rather than the plate's axes, because a flip about a tilted pin line lands
/// the blank rotated: the hole side A drilled is at the same place in the blank however the blank
/// is lying on the plate, and reading its position off the plate's axes would call that hole
/// "outside the blank".
pub fn in_blank_frame(p: [f64; 2], cs: &[[f64; 2]; 4], size: [f64; 2]) -> [f64; 2] {
    let edge = |i: usize, len: f64| [(cs[i][0] - cs[0][0]) / len, (cs[i][1] - cs[0][1]) / len];
    let (ex, ey) = (edge(1, size[0].max(1e-12)), edge(3, size[1].max(1e-12)));
    let v = [p[0] - cs[0][0], p[1] - cs[0][1]];
    [v[0] * ex[0] + v[1] * ex[1], v[0] * ey[0] + v[1] * ey[1]]
}

/// How far a footprint is past the plate, as `(which edge, mm)` for the worst corner, or `None`
/// when it is wholly on (with `margin` mm to spare).
fn off_plate(points: &[[f64; 2]], plate: [f64; 2], margin: f64) -> Option<(String, f64)> {
    let mut worst: Option<(String, f64)> = None;
    let mut keep = |edge: &str, amount: f64| {
        if amount > 0.0 && worst.as_ref().is_none_or(|(_, w)| amount > *w) {
            worst = Some((edge.to_string(), amount));
        }
    };
    for p in points {
        keep("-X edge", margin - p[0]);
        keep("+X edge", p[0] - (plate[0] - margin));
        keep("-Y edge (the front)", margin - p[1]);
        keep("+Y edge (the back)", p[1] - (plate[1] - margin));
    }
    worst
}

/// Whether a point is inside a rectangle with `margin` mm to spare.
fn in_rect(p: [f64; 2], lo: [f64; 2], hi: [f64; 2], margin: f64) -> bool {
    p[0] >= lo[0] + margin && p[0] <= hi[0] - margin && p[1] >= lo[1] + margin && p[1] <= hi[1] - margin
}

/// The plate's four edges, as `(name, from, to, along-axis)` in mm.
fn plate_edges(plate: [f64; 2]) -> [(&'static str, [f64; 2], [f64; 2], [f64; 2]); 4] {
    [
        ("front", [0.0, 0.0], [plate[0], 0.0], [1.0, 0.0]),
        ("back", [0.0, plate[1]], [plate[0], plate[1]], [1.0, 0.0]),
        ("left", [0.0, 0.0], [0.0, plate[1]], [0.0, 1.0]),
        ("right", [plate[0], 0.0], [plate[0], plate[1]], [0.0, 1.0]),
    ]
}

/// The nearer plate edge to a pin line, how far it is, and whether the line runs parallel to it.
///
/// This is the `d` of `s ≤ 2·d`: the perpendicular distance from the **line** through the pins to
/// the plate edge, which is the distance a blank's centre has to keep on both sides of the flip.
/// The condition is exact when the line is parallel to the edge; when it is not, the flipped blank
/// is a *rotated* square and needs more room than `2·d` gives, which is why the sweep checks the
/// corners and this number is only quoted with its rule when the line really is parallel.
fn nearest_edge(axis: FlipAxis, plate: [f64; 2]) -> (String, f64, bool) {
    let Some(u) = axis.unit() else { return ("front".to_string(), 0.0, false) };
    // The perpendicular distance from a point to the infinite line through `axis`.
    let perp = |p: [f64; 2]| ((p[0] - axis.a[0]) * u[1] - (p[1] - axis.a[1]) * u[0]).abs();
    let mut best: Option<(String, f64, bool)> = None;
    for (name, p0, p1, along) in plate_edges(plate) {
        let d = perp(p0).min(perp(p1));
        let parallel = (u[0] * along[0] + u[1] * along[1]).abs().acos().to_degrees() <= PARALLEL_DEG;
        if best.as_ref().is_none_or(|(_, bd, _)| d < *bd) {
            best = Some((name.to_string(), d, parallel));
        }
    }
    best.unwrap_or_else(|| ("front".to_string(), 0.0, false))
}

// ---------------------------------------------------------------------------------------------
// The model-side flip: the same turn, applied to a body, so setup B can be planned against it.
// ---------------------------------------------------------------------------------------------

/// The flip as a 3D transform in the model's own coordinates, for a job whose stock frame is
/// `frame` and whose blank is `thickness` mm thick.
///
/// In the stock frame the flip is a 180° turn about the blank's mid-line at mid-thickness —
/// `(x, y, z) → (x, −y, −t − z)` about an X axis, or `(−x, y, −t − z)` about a Y one. Written in
/// model coordinates that is the same turn about the line through the frame's centre:
///
/// ```text
/// (x, y, z) → (x, 2·cy − y, 2·top − t − z)        about an X axis
/// (x, y, z) → (2·cx − x, y, 2·top − t − z)        about a Y axis
/// ```
///
/// It is a proper rotation — its linear part has determinant +1 — so the kernel keeps the body's
/// face order, and face `n` of the flipped body is face `n` of the model, facing the other way.
/// That is what lets an operation name the face that used to point down.
pub fn flip_matrix(frame: &StockFrame, thickness: f64, mirrors_y: bool) -> [[f64; 4]; 4] {
    let (cx, cy) = (frame.centre.x, frame.centre.y);
    // The stock's bottom in model Z: the top is `frame.top`, the stock is `thickness` deep.
    let twist = 2.0 * frame.top - thickness;
    if mirrors_y {
        // x → x, y → 2cy − y, z → 2·top − t − z
        [[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0], [0.0, 2.0 * cy, twist, 1.0]]
    } else {
        // x → 2cx − x, y → y, z → 2·top − t − z
        [[-1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0], [2.0 * cx, 0.0, twist, 1.0]]
    }
}

/// **Which way the flip turns the stock's own grid**, as `(mirrors_x, mirrors_y)`.
///
/// Read off [`flip_matrix`] — the matrix `flipped_body` turns the **part** with — by mapping the
/// stock's own axes through it, so the carried stock and the picture cannot disagree about which
/// way the blank came back: there is one flip in this build, and this is a reading of it, not a
/// second copy.
///
/// The stock frame is centred on the stock with Z = 0 at its top, so a flip about the blank's
/// mid-line lands as `x → −x` or `y → −y` there. The depth is not part of this: a cell A cut `d`
/// deep is `t − d` from the turned top, which is the flip's `z → −t − z` read as a thickness.
pub fn stock_axes(frame: &StockFrame, thickness: f64, mirrors_y: bool) -> (bool, bool) {
    let m = flip_matrix(frame, thickness, mirrors_y);
    // A stock-frame point, through the model matrix and back: the frame's origin is the stock's
    // centre on the stock's top face.
    let mapped = |x: f64, y: f64| {
        let (px, py, pz) = (frame.centre.x + x, frame.centre.y + y, frame.top);
        let x2 = m[0][0] * px + m[1][0] * py + m[2][0] * pz + m[3][0];
        let y2 = m[0][1] * px + m[1][1] * py + m[2][1] * pz + m[3][1];
        (x2 - frame.centre.x, y2 - frame.centre.y)
    };
    let (x0, y0) = mapped(0.0, 0.0);
    let (x1, _) = mapped(1.0, 0.0);
    let (_, y2) = mapped(0.0, 1.0);
    // A reflection about an axis through the stock's centre maps the origin to itself and turns
    // exactly one unit axis round; anything else is not a flip of this blank and reports no
    // mirror, which the caller reads as "this is not a flip".
    let mirrors_x = (x1 - x0) < -0.5;
    let mirrors_y = (y2 - y0) < -0.5;
    (mirrors_x, mirrors_y)
}

/// The plate-frame line a setup turns about: through its pins when it has them, else the blank's
/// own mid-line.
fn setup_axis(blank: &BlankPlacement, pins: Option<[[f64; 2]; 2]>, mirrors_y: bool) -> FlipAxis {
    match pins {
        Some([a, b]) => FlipAxis::through(a, b),
        None => FlipAxis::midline(blank.centre, mirrors_y),
    }
}

/// One pin, resolved against the machine: what it is called and where it stands on the plate.
///
/// The flip does not care whose hole a pin is in. Two plate holes and two positions the operator
/// drills into a carrier are the same arithmetic — a reflection about the line through them — so
/// they are the same type here, and every verdict, every sheet sentence and every transform is
/// reached from this one resolution ([`declared_sites`]).
#[derive(Clone, Debug)]
pub(crate) struct Site {
    /// The label the pages and replies print: a plate hole's id (`Q3`), or the position itself
    /// (`(98.0, 252.0)`) for a pin the operator defined.
    pub label: String,
    /// Where it stands in the plate's own frame, mm from its front-left corner.
    pub at: [f64; 2],
    /// The plate hole it is, when it is one — `None` for a position the operator defined, which
    /// has no bore on the plate to look up.
    pub hole: Option<BedHole>,
}

/// A position in the plate's frame as every page and reply prints it: `(98.0, 252.0)`.
///
/// One decimal everywhere, because this string is also what a **suggestion** is read from: a plan
/// that proposes a point prints it, and the operator who types that number back has to get the
/// same flip. The plan snaps the points it proposes to the same tenth of a millimetre before it
/// uses them, so the number in the sentence is the number in the arithmetic.
pub(crate) fn point_words(p: [f64; 2]) -> String {
    format!("({:.1}, {:.1})", p[0], p[1])
}

/// A pin's label as prose: a plate hole in backticks (`` `P1` ``), a position the operator
/// measured as its own numbers (`(98.0, 238.0)`) — the backticks are for an identifier, and a
/// coordinate already looks like a coordinate.
pub(crate) fn pin_words(label: &str) -> String {
    if label.starts_with('(') {
        label.to_string()
    } else {
        format!("`{label}`")
    }
}

/// Two pins' labels joined as one clause: `` `P1` and `F5` ``, or `(98.0, 238.0) and (…, …)`.
pub(crate) fn pins_words(labels: &[String]) -> String {
    labels.iter().map(|l| pin_words(l)).collect::<Vec<_>>().join(" and ")
}

impl Site {
    /// A hole of the machine's plate.
    fn of_hole(h: &BedHole) -> Self {
        Site { label: h.id.clone(), at: [h.x, h.y], hole: Some(h.clone()) }
    }

    /// A position the operator defined — or the plan proposed on his behalf.
    fn of_point(at: [f64; 2]) -> Self {
        Site { label: point_words(at), at, hole: None }
    }

    /// Whether this is one of the plate's own dowel holes (false for an operator's position: the
    /// plate does not know its bore, so it is not a dowel hole whatever the fixture is).
    fn dowel(&self) -> bool {
        self.hole.as_ref().is_some_and(|h| h.dowel)
    }
}

/// **The two pins a placement declares, resolved against the machine** — the one reader of
/// `SetupPlacement::pins`, so that a plate hole named by id and a position the operator measured
/// become the same two points for the flip, the sheet and the plan.
///
/// `None` means the placement names nothing, or names a hole this plate does not have: `cam.job`
/// refuses such a name when it is told one, so a design that arrived some other way reads as the
/// clamp route rather than inventing a position for a hole that is not there.
pub(crate) fn declared_sites(machine: &MachineProfile, placement: &solidcraft_doc::cam::SetupPlacement) -> Option<[Site; 2]> {
    match placement.pins.as_ref()? {
        solidcraft_doc::cam::SetupPins::Defined(points) => {
            let at = [points[0].xy(), points[1].xy()];
            at.iter()
                .all(|p| p[0].is_finite() && p[1].is_finite())
                .then(|| [Site::of_point(at[0]), Site::of_point(at[1])])
        }
        solidcraft_doc::cam::SetupPins::Plate(ids) => {
            let find = |id: &str| machine.bed.holes.iter().find(|h| h.id.eq_ignore_ascii_case(id.trim()));
            match (find(&ids[0]), find(&ids[1])) {
                (Some(a), Some(b)) => Some([Site::of_hole(a), Site::of_hole(b)]),
                _ => None,
            }
        }
    }
}

/// A plate hole of this machine by the id the pages print, as the [`Site`] the judge works in.
fn site_of_label(label: &str, holes: &[BedHole]) -> Option<Site> {
    holes.iter().find(|h| h.id.eq_ignore_ascii_case(label.trim())).map(Site::of_hole)
}

/// The line one setup's blank is folded about, on the plate — the *line*, in words and numbers.
///
/// A flip **is** a reflection about a line, and that line is not `flip_axis`. A blank dropped back
/// onto two named pins turns about the line through them — every point of that line stays where it
/// was, which is why both holes ride home — and `flip_axis` only says which way a blank held by
/// clamps alone turns. Printing the field over a named pair is how the delivered side-B page came
/// to say "front-to-back, about an axis along X" directly above its own two pins, which stood one
/// above the other: an operator who followed the words folded the blank about the other line and
/// landed the part a pin spacing out, where the part-off relief cuts somewhere else entirely.
///
/// This is the one derivation of that line, and [`Fold::sheet_words`] is what
/// [`setup_view`] (the `cam.flip.plan` setup cards), [`setup_views`] (which `cam.job` and
/// `cam.setup.sheet` both read) and the sheet's own `Flip` row print — so two pages cannot
/// describe one flip two ways.
#[derive(Clone, Debug)]
pub(crate) struct Fold {
    /// The line on the plate, in the plate's own frame.
    pub axis: FlipAxis,
    /// The plate holes the line runs through, when the blank is pinned to them. Empty on the
    /// clamp route, which turns the blank about its own mid-line.
    pub pins: Vec<String>,
    /// Whether the fold exchanges the blank's front and back (a line along X). Classified from the
    /// line by `SetupPlacement::fold_mirrors_y_of`, never from `flip_axis`.
    pub mirrors_y: bool,
}

impl Fold {
    /// The fold a setup makes, from its centre, the plate positions of its pins (`None` on the
    /// clamp route, where the blank's own mid-line is the line) and the fallback `flip_axis` read.
    /// `pin_ids` are the plate hole names, in the same order as `pins`.
    pub(crate) fn of(centre: [f64; 2], pins: Option<[[f64; 2]; 2]>, pin_ids: &[String], clamp_mirrors_y: bool) -> Self {
        let axis = setup_axis(&BlankPlacement { centre, past: [0.0; 4] }, pins, clamp_mirrors_y);
        Fold {
            axis,
            pins: if pins.is_some() { pin_ids.to_vec() } else { Vec::new() },
            mirrors_y: solidcraft_doc::cam::SetupPlacement::fold_mirrors_y_of(pins, clamp_mirrors_y),
        }
    }

    /// The line's angle, degrees anticlockwise from the plate's +X, folded into `[0, 180)`: `0`
    /// runs along X (horizontal on the plate), `90` along Y (vertical on it).
    pub(crate) fn angle_deg(&self) -> f64 {
        let a = self.axis.angle_deg().rem_euclid(180.0);
        if a >= 180.0 - 1e-9 {
            0.0
        } else {
            a
        }
    }

    /// `the line through `D3` and `E3``, or `the blank's own mid-line` when nothing is pinned.
    pub(crate) fn through_words(&self) -> String {
        match self.pins.as_slice() {
            [a, b] => format!("the line through `{a}` and `{b}`"),
            _ => "the blank's own mid-line".to_string(),
        }
    }

    /// The line's angle in words and degrees: `vertical on the plate, 90.0° from +X`.
    pub(crate) fn line_words(&self) -> String {
        let a = self.angle_deg();
        if (a - 90.0).abs() < 1e-6 {
            format!("vertical on the plate, {a:.1}° from +X")
        } else if a < 1e-6 {
            format!("horizontal on the plate, {a:.1}° from +X")
        } else {
            format!("{a:.1}° from +X on the plate")
        }
    }

    /// Which way the blank lands: `left-to-right: X mirrors and Y stays`, `front-to-back: Y mirrors
    /// and X stays`, or — for a line that is square to neither edge — that it also turns.
    pub(crate) fn mirror_words(&self) -> String {
        let a = self.angle_deg();
        if (a - 90.0).abs() < 1e-6 || a < 1e-6 {
            // Axis-exact: the classification (`mirrors_y`) is the one word that decides it, and the
            // angle above says which axis it is.
            if self.mirrors_y {
                "the blank lands mirrored front-to-back: Y mirrors and X stays".to_string()
            } else {
                "the blank lands mirrored left-to-right: X mirrors and Y stays".to_string()
            }
        } else {
            format!(
                "the blank lands mirrored across that line, which also swings it {:.1}° round on the plate",
                2.0 * a
            )
        }
    }

    /// The sheet's `Flip` row and the plan card's own sentence: the line, its angle, and which way
    /// the blank lands — all three from the line, so the words cannot outrun the transform.
    pub(crate) fn sheet_words(&self) -> String {
        format!("fold about {} — {}: {}", self.through_words(), self.line_words(), self.mirror_words())
    }

    /// The first step of the page: the act, about the same line.
    pub(crate) fn step_words(&self) -> String {
        format!(
            "lift the blank off, fold it over about {} — {} — and set it back on the plate",
            self.through_words(),
            self.line_words()
        )
    }

    /// The flip clause of a carried-stock sentence (`… turned over {this}: the face …`).
    pub(crate) fn over_words(&self) -> String {
        format!("about {} — {}", self.through_words(), self.line_words())
    }
}

/// The fold of setup `index` of a job, with its pins resolved off the machine's plate: what
/// `cam.job`'s setups, `cam.flip.plan`'s advice and the setup sheet's side-B page all print.
/// `None` when the setup does not exist or does not flip.
pub(crate) fn fold_words_of(job: &crate::cmd::cam::CamJob, index: usize) -> Option<Fold> {
    if index >= job.setup.setup_count() {
        return None;
    }
    let placement = job.setup.placement(index);
    if !placement.flip {
        return None;
    }
    // The blank's centre as **side A** clamped it: a blank turned about its own mid-line lands on
    // its own footprint, so the line is the same for both sides.
    let clamped = job.setup.placement(0).blank_xy.unwrap_or(job.blank.centre);
    let centre = if placement.flip && placement.pins.is_some() { clamped } else { placement.blank_xy.unwrap_or(clamped) };
    // Both spellings resolve here: an id off the plate's table, or two positions the operator
    // measured. A placement that names a hole this plate lacks reads as the clamp route, which is
    // what `cam.job` refuses to store in the first place.
    let sites = declared_sites(&job.machine, &placement);
    let ids: Vec<String> = sites.as_ref().map_or_else(Vec::new, |s| s.iter().map(|p| p.label.clone()).collect());
    let points = sites.as_ref().map(|s| [s[0].at, s[1].at]);
    Some(Fold::of(centre, points, &ids, placement.mirrors_y()))
}

/// The four corners, named as the setup sheet names them, in the order the (left, front) test
/// below indexes them. The words are the document's own ([`CamCorner::words`]) so a page, a file
/// and a command parameter spell one corner one way.
pub(crate) const CORNER_WORDS: [&str; 4] = [
    solidcraft_doc::cam::CamCorner::FrontLeft.words(),
    solidcraft_doc::cam::CamCorner::FrontRight.words(),
    solidcraft_doc::cam::CamCorner::BackRight.words(),
    solidcraft_doc::cam::CamCorner::BackLeft.words(),
];

/// The name of the corner of the square `cs` that `p` sits on, as the page names corners —
/// `front-left`, `front-right`, `back-right`, `back-left` — or `None` when `p` is not one of its
/// corners, or the square does not lie square to the plate's axes.
///
/// Named from the footprint's own bounding box, not from the array's order. A pinned flip's
/// corners are the clamped pattern's carried through a reflection, which reverses their order on
/// the plate; reading the name off the index (`CORNER_WORDS[i]`) then called the corner at
/// x 80 in a footprint spanning 80–156 `front-right`, and printed "the corner that was at the
/// front-right before the flip, now the front-right one" — a sentence that tells an operator
/// nothing. The position is the fact; the index is bookkeeping.
fn corner_name(p: [f64; 2], cs: &[[f64; 2]; 4]) -> Option<&'static str> {
    const TOL: f64 = 1e-6;
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for c in cs {
        for k in 0..2 {
            lo[k] = lo[k].min(c[k]);
            hi[k] = hi[k].max(c[k]);
        }
    }
    let side = |v: f64, lo: f64, hi: f64| {
        if (v - lo).abs() <= TOL {
            Some(true)
        } else if (v - hi).abs() <= TOL {
            Some(false)
        } else {
            None
        }
    };
    let left = side(p[0], lo[0], hi[0])?;
    let front = side(p[1], lo[1], hi[1])?;
    // Two distinct X extents and two distinct Y extents are a square to the plate's axes; a
    // rotated footprint's corners sit between them, so a point that is on a corner there cannot
    // be classified and the caller falls back to coordinates.
    if (hi[0] - lo[0]).abs() <= TOL || (hi[1] - lo[1]).abs() <= TOL {
        return None;
    }
    let aligned = cs.iter().all(|c| (c[0] - lo[0]).abs() <= TOL || (c[0] - hi[0]).abs() <= TOL);
    if !aligned {
        return None;
    }
    let idx = match (left, front) {
        (true, true) => 0,
        (false, true) => 1,
        (false, false) => 2,
        (true, false) => 3,
    };
    Some(CORNER_WORDS[idx])
}

/// The words that say where to touch X0 Y0 on the blank as the flip leaves it: the corner's name
/// on both sides of the fold and the plate coordinates — or coordinates alone when the footprint is
/// rotated, where a compass name would be a guess. `zero` is the plate point
/// (`CamJob::zero_on_plate`); `fold`, `a_corners` and `b_corners` are the line and the two
/// footprints, so the name and the number cannot come from different readings.
pub(crate) fn zero_corner_phrase(
    fold: Option<&Fold>,
    a_corners: &[[f64; 2]; 4],
    b_corners: &[[f64; 2]; 4],
    zero: [f64; 2],
) -> String {
    match fold.and_then(|f| corner_moved_to(f, a_corners, b_corners, zero)) {
        Some((was, now)) => format!(
            "on the blank's new {now} corner, ({:.2}, {:.2}) mm from the plate's front-left corner — the corner that was at the {was} before the flip, now the {now} one",
            zero[0], zero[1]
        ),
        None => format!(
            "at ({:.2}, {:.2}) mm from the plate's front-left corner, on the blank as the flip leaves it",
            zero[0], zero[1]
        ),
    }
}

/// Which corner of side A's blank the fold carries to a point on the plate, and what that corner is
/// called on the blank **as it now lies**: `(was, is)`, named by [`CORNER_WORDS`].
///
/// The page needs both halves to tell an operator which corner to touch off: "the corner that was
/// at the front-right is the front-left one now" is checkable against the blank in his hand, where
/// "(80.00, 43.80) mm" alone is a number he has to find. Nothing here guesses — the reflection the
/// setup is planned with is what is read, and `None` when `at` is not a corner of both squares (a
/// fold about a line that is not square to the blank's edges lands a rotated square, where the
/// sentence is not one anybody should act on).
pub(crate) fn corner_moved_to(
    fold: &Fold,
    a_corners: &[[f64; 2]; 4],
    b_corners: &[[f64; 2]; 4],
    at: [f64; 2],
) -> Option<(&'static str, &'static str)> {
    // The corner the flip *brings* here: a reflection is its own inverse, so the side-A corner
    // that lands on `at` is `at` reflected back across the same line.
    let came_from = fold.axis.reflect(at);
    let was = corner_name(came_from, a_corners)?;
    let now = corner_name(at, b_corners)?;
    Some((was, now))
}


/// The part as side B sees it: the same body, turned over in the job's own frame.
///
/// Side B is not a different model — it is the same blank turned over, and after the operator
/// re-zeros on it the part is where the flip puts it. So the face that pointed down in side A
/// points up here, and an operation can name it: face `n` of this body is face `n` of the model,
/// because the flip is a rotation (determinant +1) and the kernel keeps face order through a
/// rotation.
pub(crate) fn flipped_body(s: &Session, job: &crate::cmd::cam::CamJob, cmd: &'static str) -> Result<solidcraft_doc::ModelBody> {
    let state = s.try_state()?;
    let body = state
        .bodies
        .iter()
        .find(|b| b.name == job.body)
        .ok_or_else(|| bad(cmd, format!("there is no body named `{}` any more: the second setup cannot be planned against it", job.body)))?;
    let placement = job.setup.placement(1);
    let m = flip_matrix(&job.frame, job.stock.size[2], placement.mirrors_y());
    let turned = solidcraft_kernel::transform_matrix(&body.body, m).map_err(|e| {
        bad(
            cmd,
            format!(
                "the part could not be turned over for side B: {e}. A body the kernel cannot rotate cannot be cut on its other side"
            ),
        )
    })?;
    Ok(solidcraft_doc::ModelBody::new(body.name.clone(), turned, body.feature))
}

/// What the sweep needs to know to judge a pair.
#[derive(Clone, Copy, Debug)]
struct Judge {
    blank: [f64; 2],
    plate: [f64; 2],
    /// The distance a pin has to keep from the blank's centre: the part's cut radius plus a tool
    /// radius, so the cutter never meets a pin.
    clearance: f64,
    /// The part's own cut radius, mm — half of `clearance`'s sum, kept apart so a refusal can say
    /// which half of it the pin fell inside.
    part_radius: f64,
    /// The cutter's radius, mm.
    tool_radius: f64,
    /// The pin wall: `pin_d/2 + PIN_WALL_MM`.
    wall: f64,
    /// How much of the blank must stay on the plate.
    margin: f64,
    /// The shortest span that is still an axis.
    min_span: f64,
    /// Whether the wall refuses rather than warns.
    strict: bool,
    /// The radial play each pin's hole gives the blank, mm — what the registration's residual
    /// error is priced from.
    pin_clearance: f64,
}

/// One pair's verdict.
struct Verdict {
    accepted: bool,
    /// Where the blank goes for this pair: the legal placement that leaves the **most** wall, and
    /// the one centre every number in the reply is read at. `None` when the pair is refused.
    blank_xy: Option<[f64; 2]>,
    flipped_xy: Option<[f64; 2]>,
    placements: u64,
    /// The thickest pin wall any of this pair's legal placements can give, and where — the same
    /// centre as `blank_xy`, measured rather than re-derived, so a caller that trusts only one of
    /// the two fields still lands the blank where the setups draw it.
    wall: Option<f64>,
    wall_xy: Option<[f64; 2]>,
    why: String,
    problems: Vec<String>,
    warnings: Vec<String>,
}

/// Every legal blank centre for a pin pair, in the reference sweep's order: lowest Y, then
/// lowest X, 0.5 mm apart. The **first** one is only the sweep's own starting point and the
/// reference a pair's placement count is compared against (`~/solidcraft-tools/flip_plan.py` reads
/// it the same way) — the placement the plan reports is the widest-wall one, see `judge_sites`.
/// What one pair's sweep found: how many centres are legal, the reference placement (the first in
/// the sweep's order), its reflection, the least-bad centre for a refusal to quote, and — the number
/// an operator actually needs — the thickest pin wall any legal placement can give and where.
struct Sweep {
    count: u64,
    first: Option<[f64; 2]>,
    flipped: Option<[f64; 2]>,
    closest: Option<(String, f64, [f64; 2])>,
    widest: Option<(f64, [f64; 2])>,
}

/// **The blank plus its mirror about the pair's line**: their bounding extents, measured from the
/// blank's own centre, and nothing else.
///
/// Those numbers do not depend on where the blank is put — a translation moves the footprint, it
/// does not resize it — so a pair whose folded footprint is larger than the plate has no legal
/// centre at all. The sweep can say that once, exactly, instead of proving it cell by cell across
/// a grid that for a blank nearly filling the plate is a hundred thousand centres wide.
fn folded_extent(pair: FlipAxis, blank: [f64; 2]) -> ([f64; 2], [f64; 2], [f64; 2]) {
    // The same direction, taken through the origin, so the offsets are relative to the blank's
    // centre rather than to one particular pin.
    let about_origin = FlipAxis::through([0.0, 0.0], [pair.b[0] - pair.a[0], pair.b[1] - pair.a[1]]);
    let half = [blank[0] / 2.0, blank[1] / 2.0];
    let corners = [[-half[0], -half[1]], [half[0], -half[1]], [half[0], half[1]], [-half[0], half[1]]];
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for corner in corners {
        for p in [corner, about_origin.reflect(corner)] {
            lo[0] = lo[0].min(p[0]);
            lo[1] = lo[1].min(p[1]);
            hi[0] = hi[0].max(p[0]);
            hi[1] = hi[1].max(p[1]);
        }
    }
    ([hi[0] - lo[0], hi[1] - lo[1]], lo, hi)
}

fn sweep(pair: FlipAxis, judge: &Judge) -> Sweep {
    let [sx, sy] = judge.blank;
    // The blank has to contain both pins, which forces its centre into this box.
    let lo_x = pair.a[0].max(pair.b[0]) - sx / 2.0;
    let hi_x = pair.a[0].min(pair.b[0]) + sx / 2.0;
    let lo_y = pair.a[1].max(pair.b[1]) - sy / 2.0;
    let hi_y = pair.a[1].min(pair.b[1]) + sy / 2.0;
    if lo_x > hi_x + 1e-9 || lo_y > hi_y + 1e-9 {
        return Sweep { count: 0, first: None, flipped: None, closest: None, widest: None };
    }
    // A folded footprint wider or taller than the plate has no centre that will hold it, and the
    // grid below would scan its whole box to reach count = 0 anyway. Exact, so no legal placement
    // is ever pruned: this is the same `off_plate` test, solved for the translation instead of
    // asked of every candidate.
    let (need, lo, hi) = folded_extent(pair, judge.blank);
    let room = [judge.plate[0] - judge.margin * 2.0, judge.plate[1] - judge.margin * 2.0];
    if need[0] > room[0] + 1e-9 || need[1] > room[1] + 1e-9 {
        // Where it would go best: midway between the two bounds the plate puts on its centre, so
        // the refusal can quote the least it spills rather than "somewhere off the plate".
        let fit = |lo: f64, hi: f64, plate: f64| -> f64 {
            let near = judge.margin - lo;
            let far = plate - judge.margin - hi;
            (near + far) / 2.0
        };
        let centre = [fit(lo[0], hi[0], judge.plate[0]), fit(lo[1], hi[1], judge.plate[1])];
        let here = corners(centre, judge.blank);
        let mut both = here.to_vec();
        both.extend(here.iter().map(|p| pair.reflect(*p)));
        let closest = off_plate(&both, judge.plate, judge.margin);
        return Sweep { count: 0, first: None, flipped: None, closest: closest.map(|(edge, amount)| (edge, amount, centre)), widest: None };
    }
    let steps = |lo: f64, hi: f64| -> Vec<f64> {
        let n = ((hi - lo) / SWEEP_STEP_MM + 1e-9).floor().max(0.0) as usize;
        (0..=n).map(|i| (lo + i as f64 * SWEEP_STEP_MM).min(hi)).collect()
    };
    let (
        mut count,
        mut first,
        mut closest,
        mut widest,
    ): (
        u64,
        Option<[f64; 2]>,
        Option<(String, f64, [f64; 2])>,
        Option<(f64, [f64; 2])>,
    ) = (0, None, None, None);
    for cy in steps(lo_y, hi_y) {
        for cx in steps(lo_x, hi_x) {
            let centre = [cx, cy];
            // The blank contains both pins by construction of the box; keep the check anyway,
            // because the box is built from the pins and a rounding would hide a real failure.
            let boxed = in_rect(pair.a, [cx - sx / 2.0, cy - sy / 2.0], [cx + sx / 2.0, cy + sy / 2.0], -1e-9)
                && in_rect(pair.b, [cx - sx / 2.0, cy - sy / 2.0], [cx + sx / 2.0, cy + sy / 2.0], -1e-9);
            if !boxed {
                continue;
            }
            // A pin inside the part's cut area plus a tool radius is a cutter hitting a pin.
            let clear = (pair.a[0] - cx).hypot(pair.a[1] - cy) > judge.clearance && (pair.b[0] - cx).hypot(pair.b[1] - cy) > judge.clearance;
            // Both footprints, before and after the flip, have to be on the plate.
            let here = corners(centre, judge.blank);
            let mirrored: Vec<[f64; 2]> = here.iter().map(|p| pair.reflect(*p)).collect();
            let mut both = here.to_vec();
            both.extend(mirrored);
            let off = off_plate(&both, judge.plate, judge.margin);
            match off {
                None if clear => {
                    count += 1;
                    if first.is_none() {
                        first = Some(centre);
                    }
                    // The wall is a property of the *centre*, not of the pair: the same two holes
                    // can leave a pin on the blank's edge at one placement and 15 mm of meat at
                    // another. Keeping only the first legal centre's walls is what made a
                    // registrable pair read as "not a registration".
                    let wall = pin_wall(pair.a, &here, judge.blank).min(pin_wall(pair.b, &here, judge.blank));
                    if widest.as_ref().is_none_or(|(best, _)| wall > *best + 1e-12) {
                        widest = Some((wall, centre));
                    }
                }
                other => {
                    // Remember the least bad centre, so a refusal can quote it rather than say
                    // "no" without a number in it.
                    let (edge, amount) = other.unwrap_or_else(|| (String::new(), 0.0));
                    let score = if clear { amount } else { amount + 1_000.0 + (judge.clearance - (pair.a[0] - cx).hypot(pair.a[1] - cy)).max(0.0) };
                    if closest.as_ref().is_none_or(|(_, best, _)| score < *best) {
                        closest = Some((edge, score, centre));
                    }
                }
            }
        }
    }
    Sweep { count, first, flipped: first.map(|c| pair.reflect(c)), closest, widest }
}
/// One pair's verdict.
impl Verdict {
    /// A refusal that registers nothing: one sentence, its list of problems, and no placement.
    fn refused(why: String, problems: Vec<String>, warnings: Vec<String>) -> Self {
        Verdict { accepted: false, blank_xy: None, flipped_xy: None, placements: 0, wall: None, wall_xy: None, why, problems, warnings }
    }
}

/// Whether a pin pair holds the blank **at this centre** — the four checks the sweep makes, asked
/// of one placement instead of two thousand, in the order a refusal should report them.
///
/// This is the judgement an operator-defined pair gets: a position he measures is not a thing the
/// sweep can re-place, so the question is only whether the blank he already clamped is held at the
/// two points he gave. `Err` is the sentence naming the point that broke it.
fn at_centre(axis: FlipAxis, centre: [f64; 2], j: &Judge) -> std::result::Result<f64, String> {
    let here = corners(centre, j.blank);
    for p in [axis.a, axis.b] {
        let [bx, by] = in_blank_frame(p, &here, j.blank);
        let over = (-bx).max(bx - j.blank[0]).max(-by).max(by - j.blank[1]);
        if over > 1e-6 {
            return Err(format!(
                "`{}` is {over:.1} mm outside the {:.1} × {:.1} mm blank whose centre is ({:.1}, {:.1}): the flip line runs through the blank, so both pins stand in it",
                point_words(p),
                j.blank[0],
                j.blank[1],
                centre[0],
                centre[1]
            ));
        }
        let reach = (p[0] - centre[0]).hypot(p[1] - centre[1]);
        if reach <= j.clearance + 1e-9 {
            return Err(format!(
                "`{}` stands {reach:.1} mm from the blank's centre, and the part's cut area reaches {:.1} mm out (a {:.1} mm part radius plus a Ø{:.2} cutter): the cutter would meet the pin",
                point_words(p),
                j.clearance,
                j.part_radius,
                2.0 * j.tool_radius
            ));
        }
    }
    let mirrored: Vec<[f64; 2]> = here.iter().map(|p| axis.reflect(*p)).collect();
    let mut both = here.to_vec();
    both.extend(mirrored);
    if let Some((edge, amount)) = off_plate(&both, j.plate, j.margin) {
        return Err(format!(
            "the blank at ({:.1}, {:.1}) and its turned-over footprint hang {amount:.1} mm past the plate's {edge}: a blank cannot be cut where the plate is not",
            centre[0], centre[1]
        ));
    }
    Ok(pin_wall(axis.a, &here, j.blank).min(pin_wall(axis.b, &here, j.blank)))
}

/// The refuse-if-too-thin warning both routes print, from the wall the pair leaves.
fn wall_sentences(wall: f64, at: [f64; 2], j: &Judge, a: &Site, b: &Site) -> Vec<String> {
    let mut out = Vec::new();
    if wall >= j.wall - 1e-9 {
        return out;
    }
    let cs = corners(at, j.blank);
    for pin in [a, b] {
        let w = pin_wall(pin.at, &cs, j.blank);
        if w < j.wall - 1e-9 {
            out.push(format!(
                "`{}` sits {w:.1} mm from the blank's edge even at the widest placement this pair allows — centre ({:.1}, {:.1}) — and a ⌀{:.1} pin wants {:.2} mm of wall (half the pin plus {PIN_WALL_MM:.0} mm): drill it as a tight hole or turn the blank",
                pin.label,
                at[0],
                at[1],
                j.wall * 2.0 - 2.0 * PIN_WALL_MM,
                j.wall
            ));
        }
    }
    out
}

/// **One declared pair judged at the blank's actual centre** — the placement a job clamped it at,
/// rather than the first one a sweep would like.
///
/// A plate hole is a fixed point the sweep can move the blank around; a position the operator
/// measured is not. So a defined pair is asked the question its owner would ask: does the blank I
/// have, where I have it, sit on these two points — and if not, which point is wrong.
fn judge_at(sites: &[Site; 2], centre: [f64; 2], j: &Judge) -> Verdict {
    let (a, b) = (&sites[0], &sites[1]);
    for s in [a, b] {
        if !(s.at[0].is_finite() && s.at[1].is_finite()) {
            let why = format!("`{}` is not a position on the plate: both of its numbers have to be finite millimetres", s.label);
            return Verdict::refused(why.clone(), vec![why], Vec::new());
        }
        if s.at[0] < -1e-9 || s.at[1] < -1e-9 || s.at[0] > j.plate[0] + 1e-9 || s.at[1] > j.plate[1] + 1e-9 {
            let why = format!(
                "`{}` is not on the {:.1} × {:.1} mm plate: a pin has to stand on it, and the flip runs through the pin",
                s.label, j.plate[0], j.plate[1]
            );
            return Verdict::refused(why.clone(), vec![why], Vec::new());
        }
    }
    let axis = FlipAxis::through(a.at, b.at);
    let span = axis.span();
    if span <= 1e-9 {
        let why = format!("`{}` and `{}` are the same point on the plate: a flip needs two distinct points", a.label, b.label);
        return Verdict::refused(why.clone(), vec![why], Vec::new());
    }
    if span < j.min_span - 1e-9 {
        let why = format!(
            "`{}` and `{}` are {span:.1} mm apart, and a pair closer than {:.1} mm is not an axis a {:.1} mm blank can be held straight on: it would swing about the pins",
            a.label,
            b.label,
            j.min_span,
            j.blank[0].max(j.blank[1])
        );
        return Verdict::refused(why.clone(), vec![why.clone()], Vec::new());
    }
    match at_centre(axis, centre, j) {
        Err(why) => Verdict::refused(why.clone(), vec![why], Vec::new()),
        Ok(wall) => {
            let thin = wall_sentences(wall, centre, j, a, b);
            let strict_refusal = j.strict && !thin.is_empty();
            let why = if strict_refusal {
                format!("refused by `strict`: the pin wall is thinner than ⌀{:.1} + {PIN_WALL_MM:.0} mm", j.wall * 2.0 - 2.0 * PIN_WALL_MM)
            } else {
                let mut line = format!(
                    "accepted: the blank stays where it was clamped, centre ({:.1}, {:.1}) — it is the pins that are chosen to suit it — and the pins keep {wall:.1} mm of blank around them",
                    centre[0], centre[1]
                );
                if !thin.is_empty() {
                    line.push_str("; thin pin wall reported");
                }
                line
            };
            Verdict {
                accepted: !strict_refusal,
                blank_xy: (!strict_refusal).then_some(centre),
                flipped_xy: (!strict_refusal).then(|| axis.reflect(centre)),
                placements: 1,
                wall: (!strict_refusal).then_some(wall),
                wall_xy: (!strict_refusal).then_some(centre),
                problems: if strict_refusal { thin.clone() } else { Vec::new() },
                warnings: thin,
                why,
            }
        }
    }
}

/// **What a registration is worth**, priced from the pair and the fit: the pin span, the play in
/// each hole, the angle that lets the blank swing, and the worst distance a point on the part can
/// land from where side A cut it.
///
/// The model is the one the schema's [`CamFlipRegistrationView`] states: a pin in a hole with
/// `c` mm of radial play lets the blank slide `c`, and two holes `s` apart turn that slide into a
/// rotation of about `2c/s` radians; a point `reach` mm from the pins' midpoint therefore moves up
/// to `c + reach·2c/s`. Reach is measured from the pins' midpoint to the blank's centre plus the
/// part's own cut radius, so the number is about the part and not about the blank's waste.
fn registration_of(axis: FlipAxis, centre: [f64; 2], j: &Judge) -> CamFlipRegistrationView {
    let span = axis.span().max(1e-9);
    let mid = [(axis.a[0] + axis.b[0]) / 2.0, (axis.a[1] + axis.b[1]) / 2.0];
    let reach = (centre[0] - mid[0]).hypot(centre[1] - mid[1]) + j.part_radius;
    let play = j.pin_clearance.max(0.0);
    let radians = 2.0 * play / span;
    let angular_deg = radians.to_degrees();
    let across_part_mm = play + reach * radians;
    let sentence = format!(
        "the two pins stand {span:.1} mm apart with {play:.2} mm of play in each hole, so the blank can swing {angular_deg:.3}° about them and a point {reach:.1} mm out on the part can land {across_part_mm:.3} mm from where side A cut it",
    );
    CamFlipRegistrationView { span, pin_clearance: play, angular_deg, reach, across_part_mm, sentence }
}

/// Judge one pin pair, with the arithmetic reason for the verdict.
fn judge_sites(a: &Site, b: &Site, j: &Judge) -> Verdict {
    let pair = FlipAxis::through(a.at, b.at);
    let span = pair.span();
    let angle = pair.angle_deg();
    let mut problems: Vec<String> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();

    // A number that is not one poisons every comparison below into a silent "no", which reads as a
    // blank that does not fit rather than as a typo. Said first, naming the point.
    for s in [a, b] {
        if !(s.at[0].is_finite() && s.at[1].is_finite()) {
            let why = format!("`{}` is not a position on the plate: both of its numbers have to be finite millimetres", s.label);
            return Verdict::refused(why.clone(), vec![why], warnings);
        }
        if s.at[0] < -1e-9 || s.at[1] < -1e-9 || s.at[0] > j.plate[0] + 1e-9 || s.at[1] > j.plate[1] + 1e-9 {
            let why = format!(
                "`{}` is not on the {:.1} × {:.1} mm plate: a pin has to stand on it, and the flip runs through the pin",
                s.label, j.plate[0], j.plate[1]
            );
            return Verdict::refused(why.clone(), vec![why], warnings);
        }
    }
    if span <= 1e-9 {
        let why = format!("`{}` and `{}` are the same point on the plate: a flip needs two distinct points", a.label, b.label);
        return Verdict::refused(why.clone(), vec![why], warnings);
    }
    if span < j.min_span - 1e-9 {
        let why = format!(
            "`{}` and `{}` are {span:.1} mm apart, and a pair closer than {:.1} mm is not an axis a {:.1} mm blank can be held straight on: it would swing about the pins",
            a.label,
            b.label,
            j.min_span,
            j.blank[0].max(j.blank[1])
        );
        return Verdict::refused(why.clone(), vec![why], warnings);
    }
    // Both pins have to be able to be inside the blank at all: their separation across each axis
    // is what the blank has to span.
    let (dx, dy) = ((b.at[0] - a.at[0]).abs(), (b.at[1] - a.at[1]).abs());
    if dx > j.blank[0] + 1e-9 || dy > j.blank[1] + 1e-9 {
        let mut why = format!(
            "`{}` and `{}` are {dx:.1} mm apart in X and {dy:.1} mm in Y, and the blank is {:.1} × {:.1} mm: it cannot hold both pins, so the pair cannot be the flip axis",
            a.label, b.label, j.blank[0], j.blank[1]
        );
        // The same two holes are often a good axis for the blank *turned*, which is the operator's
        // choice: a blank clamped with its long side across X and the same blank clamped with it
        // along Y are one block of wood. Say so where it is true, rather than letting the refusal
        // read as "this pair is no good" when the only wrong thing was which way round the blank
        // was asked about.
        if dx <= j.blank[1] && dy <= j.blank[0] && j.blank[0] != j.blank[1] {
            // Which side of the turned blank holds which span — and, when the pins sit on one row
            // (`dy = 0`, the commonest case), only the side that actually binds. Naming a 0.0 mm
            // span as if it were a constraint reads as arithmetic that happens to work out.
            let spans = if dy > 1e-9 {
                format!(
                    "the {:.1} mm side across X holds {dx:.1} mm of it and the {:.1} mm side across Y holds {dy:.1}",
                    j.blank[1], j.blank[0]
                )
            } else {
                format!("the {:.1} mm side across X holds all {dx:.1} mm of it", j.blank[1])
            };
            why.push_str(&format!(
                " — with the blank turned 90°, though, it would: {spans}, so clamp the blank the other way round and ask again"
            ));
        }
        return Verdict::refused(why.clone(), vec![why], warnings);
    }

    let Sweep { count, first, flipped, closest, widest } = sweep(pair, j);
    if count == 0 {
        let (edge, dist, parallel) = nearest_edge(pair, j.plate);
        // The least bad centre the sweep found, so the sentence carries a number.
        let at = closest.as_ref().map(|(_, _, c)| *c);
        let worst = closest.as_ref().map(|(e, score, c)| {
            let here = corners(*c, j.blank);
            let mirrored: Vec<[f64; 2]> = here.iter().map(|p| pair.reflect(*p)).collect();
            let mut both = here.to_vec();
            both.extend(mirrored);
            let off = off_plate(&both, j.plate, j.margin).unwrap_or_else(|| (e.clone(), *score));
            off
        });
        let mut why = match (at, worst) {
            (Some(c), Some((where_, amount))) => format!(
                "no blank centre holds both pins and keeps the blank and its mirror on the plate: the least bad is ({:.1}, {:.1}), where it is {amount:.1} mm past the plate's {where_}",
                c[0], c[1]
            ),
            _ => "no blank centre holds both pins and keeps the blank and its mirror on the plate".to_string(),
        };
        // `s ≤ 2·d` is the exact rule where the plate edge is parallel to the pin line; quote it
        // with its numbers when it applies, because that is the number an operator can act on.
        if parallel {
            let s = j.blank[0].max(j.blank[1]);
            why.push_str(&format!(
                " — the pin line runs parallel to the plate's {edge} edge, {dist:.2} mm from it, so a blank that stays on the plate on both sides of it needs s ≤ 2·d = {:.2} mm, and this blank is {s:.2} mm",
                2.0 * dist
            ));
        } else {
            why.push_str(&format!(
                " — the line is {angle:.1}° to X, so the turned-over blank is a square rotated {:.1}° and needs the plate to hold that footprint, not just the blank's own",
                2.0 * angle
            ));
        }
        problems.push(why.clone());
        return Verdict::refused(why.clone(), problems, warnings);
    }

    // A legal placement exists. The pin wall is the caution the sweep does not refuse on its own.
    //
    // **One placement per answer.**
    //
    // The centre this pair reports is the legal one that leaves the **most** wall — the placement an
    // operator can clamp to — and every number the reply carries about where the blank goes is read
    // at it: the setups' `blank_xy`, the pins' `in_blank` (the holes side A drills), the advice's
    // corner, `wall_mm`, and the registration priced from it.
    //
    // Measuring the wall at the widest centre while drawing the setups at the sweep's *first* legal
    // centre named the blank in two places in one reply: on a 177.8 × 222.25 mm blank the setup card
    // stood at (89.1, 111.4) and the advice — the sentence an operator acts on — sent him to
    // (102.1, 119.9), thirteen millimetres away, where no `in_blank` had been computed. `placements`
    // is still counted by the same sweep, so the first legal centre survives only as the reference a
    // pair is compared by, never as a placement anybody is told to use.
    //
    // Judging the *first* legal centre reported a pair as "the pins sit 0.0 mm from the blank's
    // edge" when the same pair could be shifted and be a perfectly ordinary registration — the wall
    // is a property of the placement, not of the pair.
    let (room, centre, flipped) = match widest {
        Some((wall, at)) => (wall, at, Some(pair.reflect(at))),
        // Not reachable for an accepted pair — every legal centre sets `widest` — but the refusal
        // paths below still quote a centre, so keep the reference one and the wall it leaves.
        None => {
            let at = first.unwrap_or([0.0, 0.0]);
            let cs = corners(at, j.blank);
            (
                pin_wall(a.at, &cs, j.blank).min(pin_wall(b.at, &cs, j.blank)),
                at,
                flipped,
            )
        }
    };
    let mut thin: Vec<String> = Vec::new();
    if room < j.wall - 1e-9 {
        let cs = corners(centre, j.blank);
        for pin in [a, b] {
            let wall = pin_wall(pin.at, &cs, j.blank);
            if wall < j.wall - 1e-9 {
                thin.push(format!(
                    "`{}` sits {wall:.1} mm from the blank's edge even at the widest placement this pair allows — centre ({:.1}, {:.1}) — and a ⌀{:.1} pin wants {:.2} mm of wall (half the pin plus {PIN_WALL_MM:.0} mm): drill it as a tight hole or turn the blank",
                    pin.label,
                    centre[0],
                    centre[1],
                    j.wall * 2.0 - 2.0 * PIN_WALL_MM,
                    j.wall
                ));
            }
        }
    }
    let strict_refusal = j.strict && !thin.is_empty();
    warnings.extend(thin.iter().cloned());
    if strict_refusal {
        problems.extend(thin.clone());
    }
    let accepted = !strict_refusal;
    let why = if accepted {
        let mut line = format!(
            "accepted: blank centre ({:.1}, {:.1}) on the plate, {count} legal placement(s), the blank and its mirror both on the plate",
            centre[0], centre[1]
        );
        line.push_str(&format!(
            "; it is the pair's widest-wall placement, {room:.1} mm between the nearer pin and the blank's edge"
        ));
        if !thin.is_empty() {
            line.push_str("; thin pin wall reported");
        }
        line
    } else {
        format!("refused by `strict`: the pin wall is thinner than ⌀{:.1} + {PIN_WALL_MM:.0} mm", j.wall * 2.0 - 2.0 * PIN_WALL_MM)
    };
    Verdict {
        accepted,
        blank_xy: accepted.then_some(centre),
        flipped_xy: if accepted { flipped } else { None },
        placements: count,
        wall: accepted.then_some(room),
        // The same placement `blank_xy` names: one centre, under both names, so a caller asking
        // "where is the widest wall" and one asking "where does the blank go" cannot be told two
        // different things.
        wall_xy: accepted.then_some(centre),
        why,
        problems,
        warnings,
    }
}

/// **The registration the operator can define himself**, when no pair of the plate's holes holds
/// the blank: two positions in its corner waste, on a diagonal, on the plate.
///
/// A line through two opposite corners of a rectangle is only a symmetry axis when the rectangle is
/// a square; a rectangle's reflected footprint is a rotated one, so the pair is judged at the centre
/// the blank is actually clamped at (`at_centre`) rather than assumed good. The points are snapped
/// to a tenth of a millimetre **before** they are judged, so the number the advice prints is the
/// number the arithmetic used — an operator who types it back gets the same flip.
fn defined_candidate(centre: [f64; 2], j: &Judge, mirrors_y: bool) -> Option<([Site; 2], Verdict)> {
    let (hx, hy) = (j.blank[0] / 2.0 - j.wall, j.blank[1] / 2.0 - j.wall);
    // The hole needs its wall on both axes, and the corner it goes in needs to clear the cutter.
    if hx <= 0.0 || hy <= 0.0 || hx.hypot(hy) <= j.clearance + 1e-9 {
        return None;
    }
    // Snapped **towards** the blank's centre, never away from it: rounding a coordinate to the
    // tenth of a millimetre the advice prints can only *add* wall that way, so the points the plan
    // offers are never thinner than the wall it asked for. (Rounding the other way shaved 0.05 mm
    // off and made the offer warn about its own pin.)
    let snap_to = |v: f64, c: f64| {
        let d = v - c;
        c + (d.abs() * 10.0).floor() / 10.0 * d.signum()
    };
    // Try axis-parallel chords, starting at the midline and moving
    // towards either edge. at_centre checks both footprints and cutter clearance.
    let mut candidates = Vec::new();
    for scale in [0., 0.5, -0.5, 0.75, -0.75, 1., -1.] {
        let site = |sign: f64| {
            let (x, y) = if mirrors_y { (sign * hx, scale * hy) } else { (scale * hx, sign * hy) };
            [snap_to(centre[0] + x, centre[0]), snap_to(centre[1] + y, centre[1])]
        };
        candidates.push([site(-1.), site(1.)]);
    }
    let mut best: Option<([Site; 2], Verdict, f64)> = None;
    for [pa, pb] in &candidates {
        if !pin_axis_matches(*pa, *pb, mirrors_y) {
            continue;
        }
        let sites = [Site::of_point(*pa), Site::of_point(*pb)];
        let axis = FlipAxis::through(*pa, *pb);
        let span = axis.span();
        if span < j.min_span - 1e-9 {
            continue;
        }
        let Ok(wall) = at_centre(axis, centre, j) else { continue };
        let thin = wall_sentences(wall, centre, j, &sites[0], &sites[1]);
        if j.strict && !thin.is_empty() {
            continue;
        }
        // The sweep's own count is what says whether this is a one-off or a pair that would
        // work at other centres too; it is reported, so the advice can say so.
        let placements = sweep(axis, j).count;
        let why = format!(
            "accepted: the blank stays at ({:.1}, {:.1}) mm and the line through `{}` and `{}` agrees with the machining axis of the {:.1} × {:.1} mm blank — {placements} blank centre(s) hold this pair",
            centre[0], centre[1], sites[0].label, sites[1].label, j.blank[0], j.blank[1]
        );
        let v = Verdict {
            accepted: true,
            blank_xy: Some(centre),
            flipped_xy: Some(axis.reflect(centre)),
            placements,
            wall: Some(wall),
            wall_xy: Some(centre),
            why,
            problems: Vec::new(),
            warnings: thin,
        };
        if best.as_ref().is_none_or(|(_, _, s)| span > *s) {
            best = Some(([sites[0].clone(), sites[1].clone()], v, span));
        }
    }
    best.map(|(s, v, _)| (s, v))
}

// ---------------------------------------------------------------------------------------------
// The command.
// ---------------------------------------------------------------------------------------------

/// How much blank stands between a plate point and the blank's edge, mm: the wall a pin at that
/// point would have.
///
/// Read in the blank's **own** frame from the placement's own four corners, exactly as
/// [`in_blank_frame`] does and as the setups' `pins[].in_blank` reports it, so the wall this
/// verdict is reached from and the wall the sheet prints are one number. A point outside the blank
/// clamps to the edge and reads 0, which is what "the pin is on the edge" means.
fn pin_wall(at: [f64; 2], cs: &[[f64; 2]; 4], blank: [f64; 2]) -> f64 {
    let [bx, by] = in_blank_frame(at, cs, blank);
    let (bx, by) = (bx.clamp(0.0, blank[0]), by.clamp(0.0, blank[1]));
    bx.min(by).min(blank[0] - bx).min(blank[1] - by)
}

/// The job's rack in one clause: `T1 is a flat (Spiral O 3.175*25mm), T2 is a drill (Ø5.50)`.
///
/// The cutter words are the *setup's*, never the planner's, for the same reason the program's
/// banner quotes them: an operator reading "the rack has no drill" has to be able to look at the
/// rack and check it.
fn rack_words(job: &crate::cmd::cam::CamJob) -> String {
    if job.tools.is_empty() {
        return "the job holds no tools at all".to_string();
    }
    let rows: Vec<String> = job
        .tools
        .iter()
        .map(|t| {
            let name = t.rack_name.as_deref().map(|n| format!(" ({n})")).unwrap_or_default();
            format!("T{} is a {} Ø{:.2}{name}", t.number, t.shape, t.tool.diameter)
        })
        .collect();
    rows.join(", ")
}

/// **A drill for the registration holes, when the rack really holds one** — or `None`.
///
/// `cam.toolpath.add {op: "drill"}` resolves its bit from the job's own `tools[]` and refuses a
/// `drill` unless one of them *is* one ("`drill` needs a drill, and T1 is a flat"). Advice that
/// prescribes the operation without looking at the rack is advice for a program that cannot be
/// added, so the rack decides whether this returns a sentence at all.
///
/// The depth is the blank's whole thickness and nothing more. A registration hole is a through
/// hole in the blank, and `MachineProfile::check_depth` refuses a floor past `stock.size[2]` —
/// "the cut would run past the bottom of the stock" — so `thickness plus a millimetre` is a number
/// the command rejects, not a safer hole.
fn drill_words(job: Option<&crate::cmd::cam::CamJob>, pin_d: f64, a: &str, b: &str) -> Option<String> {
    let job = job?;
    let (slot, worst) = job
        .tools
        .iter()
        .filter(|t| t.tool.kind == cam_core::ToolType::Drill)
        .map(|t| (t, (t.tool.diameter - pin_d).abs()))
        .min_by(|x, y| x.1.total_cmp(&y.1))?;
    let thickness = job.stock.size[2];
    let size = if worst <= 0.05 {
        String::new()
    } else {
        format!(
            ". The bit is Ø{:.2} and the pin is Ø{pin_d:.2}: the hole comes out the bit's size, so either drill the pin's own diameter or fit a Ø{:.2} pin",
            slot.tool.diameter, slot.tool.diameter
        )
    };
    Some(format!(
        "drill the two registration holes in side A with T{n} ({name}, Ø{d:.2}): `cam.toolpath.add {{op: \"drill\", bed_holes: [\"{a}\", \"{b}\"], depth: {thickness:.2}}}` puts them where the pins stand, because the drill reads the plate's own coordinates; {thickness:.2} mm is the blank's whole thickness and the deepest floor the command accepts — ask for a millimetre more and the depth check refuses it. The setup's `pins[].in_blank` are the same two points in the blank's corner frame, for checking it on the sheet{size}",
        n = slot.number,
        name = slot.rack_name.as_deref().unwrap_or(slot.name.as_str()),
        d = slot.tool.diameter
    ))
}

/// What an operator does when the rack holds **no** drill, or when there is no job to read one
/// from: the routes that need no registration hole at all.
fn no_drill_words(job: Option<&crate::cmd::cam::CamJob>, pin_d: f64) -> String {
    match job {
        None => format!(
            "there is no job yet, so there is no rack or thickness to read a drill from: create it with `cam.job.create` before counting on registration holes (Ø{pin_d:.1}), or clamp the blank and turn it over, re-zeroing X0 Y0 and Z0 by hand"
        ),
        Some(job) => format!(
            "the rack has no drill — {} — so a registration hole is not an operation this job can add: `cam.toolpath.add` resolves the bit from the job's own `tools[]` and refuses a `drill` it has no cutter for. Either clamp the blank and turn it over, re-zeroing X0 Y0 and Z0 by hand (`cam.setup.sheet` prints that corner), or drill the two Ø{pin_d:.1} holes in a spoilboard on the bench, screw that to the plate, and register the blank off the spoilboard's own holes",
            rack_words(job)
        ),
    }
}

/// **A registration the plate does not publish.** Two positions the operator measured are not
/// holes `cam.toolpath.add {op: "drill", bed_holes: …}` can reach — that list names ids of the
/// machine's plate — so the advice says whose job the holes are, with the numbers he needs.
fn fixture_drill_words(pin_d: f64, a: &Site, b: &Site) -> String {
    format!(
        "the two holes are yours to drill, off the machine: `{}` and `{}` are positions, not holes of the plate, so `cam.toolpath.add {{op: \"drill\", bed_holes: …}}` cannot reach them — drill two Ø{pin_d:.1} holes at those two points in a carrier, a sub-plate or a spoilboard, screw that to the plate, and stack-drill the blank through the same two before side A goes down (both holes are in the blank's own corner waste)",
        a.label, b.label
    )
}

/// **The plate point a setup's work zero sits on.**
///
/// The program's X0 Y0 is a point on the blank — the job's origin corner — and the flip carries it
/// across: side B's placement is the blank turned over, so the origin's own X/Y mirrors with it.
/// This is the one derivation of that point. `CamJob::zero_on_plate` hands it the placement's
/// centre, and everything that prints a zero (`cam.setup.sheet`'s `Zero` line and anchor offsets,
/// the posted program's header, `cam.flip.plan`'s advice and the side-B page's steps) reads that
/// number, so none of them can move without the others.
///
/// `centre` is the blank's centre on the plate for the setup being asked about — `setup_views`'
/// `blank_xy` — because the same sum is needed both by callers that have it and by the one that is
/// computing it.
pub(crate) fn zero_corner(job: &crate::cmd::cam::CamJob, index: usize, centre: [f64; 2]) -> [f64; 2] {
    // One derivation for the page, the anchors, the advice and the posted program:
    // `CamJob::setup_zero` resolves the side's corner (its own pick, else the job's origin carried
    // through this setup's fold) and the point in the stock frame. Reflecting the offset here as
    // well — which this function used to do — is what made a side-B sheet name a corner its own
    // program did not use.
    let zero = job.setup_zero(u8::try_from(index).unwrap_or(u8::MAX));
    [centre[0] + zero.zero[0], centre[1] + zero.zero[1]]
}

/// The zero sentence for two plate points the caller already has.
///
/// Split out of [`zero_story`] because `setup_views` is the one computing the centres, and asking
/// `CamJob::zero_on_plate` from inside it would walk back into `setup_views`: the numbers are passed
/// in instead, from the same [`zero_corner`].
fn zero_words_at(label: &str, a: [f64; 2], b: [f64; 2], pinned: bool) -> String {
    if (b[0] - a[0]).hypot(b[1] - a[1]) <= 0.01 {
        return format!(
            "side B's X0 Y0 is where side A's is — X {:.2} Y {:.2} mm on the plate, because the flip maps that corner onto itself — so this side needs no re-zero",
            b[0], b[1]
        );
    }
    // Whose grip holds the blank is a different question from where the program's zero is, so the
    // sentence says which of the two is doing the work here.
    let holder = if pinned {
        "; the pins hold the blank where the reflection puts it, they do not carry the work offset across"
    } else {
        ""
    };
    format!(
        "side B has its own X0 Y0 and it is not side A's: the program's zero — {label} — lands at X {:.2} Y {:.2} mm on the plate, where side A's sat at X {:.2} Y {:.2}, so touch X0 Y0 there (and Z0 on the new top face) before side B runs{holder}",
        b[0], b[1], a[0], a[1]
    )
}

/// **Side B's zero, in the words the operator acts on** — read from the job's own numbers.
///
/// A flip carries the blank's zero corner to the other side of the axis, so the second program's
/// X0 Y0 is generally a *different* plate point from the first one's, and the controller's zero
/// entry has to be set again. `CamJob::zero_on_plate` is the one computation of both points: the
/// setup sheet's `Zero` line, the anchor offsets it prints, and the header of the posted side-B
/// program all quote it, so a plan that quotes it too cannot contradict the page the operator
/// carries to the machine — which is exactly what "nothing is re-zeroed, same work offset" did.
fn zero_story(job: Option<&crate::cmd::cam::CamJob>, pinned: bool) -> String {
    let Some(job) = job else {
        return "there is no job yet, so there are no anchors to quote: touch X0 Y0 on the blank's corner as the flip leaves it and Z0 on the new top face — `cam.setup.sheet` prints that corner once the job exists".to_string();
    };
    zero_words_at(&job.origin.label, job.zero_on_plate(0), job.zero_on_plate(1), pinned)
}

/// **The route that needs no registration holes**, as one sentence an operator can act on.
///
/// With a job the zero comes from the job's own numbers (`zero_story`); with no job there are no
/// numbers to quote yet, so the sentence says what to touch and when the sheet will name it —
/// rather than quoting a placeholder corner and then telling the operator to read a page that does
/// not exist.
fn clamp_route_words(job: Option<&crate::cmd::cam::CamJob>) -> String {
    match job {
        Some(_) => format!(
            "so drill nothing and pin nothing: cut side A, turn the blank over and re-zero it by hand, then run side B's program — {} — `cam.setup.sheet` prints that page",
            zero_story(job, false)
        ),
        None => "so drill nothing and pin nothing: cut side A, turn the blank over and re-zero X0 Y0 on the corner as the flip leaves it and Z0 on the new top face, then run side B's program — `cam.setup.sheet` prints that page once the job exists".to_string(),
    }
}

/// The numbers a plan runs on, resolved once from the parameters and the job.
struct Inputs {
    blank: [f64; 2],
    plate: [f64; 2],
    clearance: f64,
    /// The two halves of `clearance`, kept apart so a refusal can say which one a pin fell inside.
    part_radius: f64,
    tool_radius: f64,
    pin_diameter: f64,
    margin: f64,
    min_span: f64,
    strict: bool,
    limit: usize,
    mirrors_y: bool,
    /// The radial play each pin's hole gives the blank, mm — what a registration is priced from.
    pin_clearance: f64,
    holes: Vec<BedHole>,
    profile: Option<MachineProfile>,
}

impl Inputs {
    fn judge(&self) -> Judge {
        Judge {
            blank: self.blank,
            plate: self.plate,
            clearance: self.clearance,
            part_radius: self.part_radius,
            tool_radius: self.tool_radius,
            wall: self.pin_diameter / 2.0 + PIN_WALL_MM,
            margin: self.margin,
            min_span: self.min_span,
            strict: self.strict,
            pin_clearance: self.pin_clearance,
        }
    }
}

fn plan(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.flip.plan";
    let q: CamFlipPlanParams = parse(CMD, p)?;
    // The job, when there is one: it is where every default comes from, and where the deepest Z
    // of each side is read. No job is not a refusal — a caller with a blank size and a part radius
    // can ask the plate a question before any job exists.
    crate::cmd::cam::ensure_cam(s)?;
    let job = s.cam.as_ref();
    let profile = match job {
        Some(j) => Some(j.machine.clone()),
        None => crate::cmd::machine::active(s).ok(),
    };

    let part_radius = q.part_radius.unwrap_or_else(|| job.map_or(0.0, |j| j.part_size[0].max(j.part_size[1]) / 2.0));
    if !part_radius.is_finite() || part_radius < 0.0 {
        return Err(bad(CMD, "`part_radius` is a radius in millimetres, so it cannot be negative"));
    }
    let tool_radius = q.tool_radius.unwrap_or_else(|| job.map_or(0.0, |j| j.tools.iter().map(|t| t.tool.radius()).fold(0.0_f64, f64::max)));
    let holes: Vec<BedHole> = profile.as_ref().map(|p| p.bed.holes.clone()).unwrap_or_default();
    // The pair the caller named is resolved before anything that could fail for a duller reason: a
    // typo in a pin id, or a coordinate that is not a number, is the first thing worth saying, and
    // a caller who names pins without a blank still gets the list of holes rather than a complaint
    // about the blank.
    let named: Option<[Site; 2]> = match &q.pins {
        Some(CamFlipPinsParam::Plate(ids)) => {
            let find = |id: &str| holes.iter().find(|h| h.id.eq_ignore_ascii_case(id.trim()));
            let a = find(&ids[0]).ok_or_else(|| bad(CMD, format!("`{}` is not a plate hole: {}", ids[0], hole_list(&holes))))?;
            let b = find(&ids[1]).ok_or_else(|| bad(CMD, format!("`{}` is not a plate hole: {}", ids[1], hole_list(&holes))))?;
            Some([Site::of_hole(a), Site::of_hole(b)])
        }
        Some(CamFlipPinsParam::Defined(points)) => {
            let at = [[points[0].x, points[0].y], [points[1].x, points[1].y]];
            // A coordinate that is not a number is not a verdict to weigh, it is a typo: refused
            // here, naming the point, while the caller can still re-measure it.
            let mut wrong: Vec<String> = Vec::new();
            for p in at {
                if !(p[0].is_finite() && p[1].is_finite()) {
                    wrong.push(format!("`{}` is not a point on the plate: both of its numbers have to be finite millimetres", point_words(p)));
                }
            }
            if !wrong.is_empty() {
                return Err(bad(CMD, wrong.join("; ")));
            }
            Some([Site::of_point(at[0]), Site::of_point(at[1])])
        }
        None => None,
    };
    let blank = match (q.blank, job) {
        (Some(b), _) => b,
        (None, Some(j)) => [j.stock.size[0], j.stock.size[1]],
        (None, None) if named.is_some() => {
            return Err(bad(
                CMD,
                "the blank's size is still needed: give `blank: [x, y]` in millimetres, or create a job with `cam.job.create` \
                 and ask again",
            ));
        }
        (None, None) => {
            return Err(bad(
                CMD,
                "there is no CAM job to take the blank from: create one with `cam.job.create`, or give `blank: [x, y]` in millimetres",
            ));
        }
    };
    if blank.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(bad(CMD, "`blank` is the blank's X and Y in millimetres, so both have to be positive numbers"));
    }
    let thickness = job.map_or(0.0, |j| j.stock.size[2]);
    let plate = profile.as_ref().map_or([360.0, 240.0], |p| p.plate());
    let pin_diameter = q.pin_diameter.unwrap_or_else(|| holes.first().map_or(DEFAULT_PIN_MM, |h| if h.d > 0.0 { h.d } else { DEFAULT_PIN_MM }));
    if !(pin_diameter.is_finite() && pin_diameter > 0.0) {
        return Err(bad(CMD, "`pin_diameter` is the pin's diameter in millimetres, so it has to be a positive number"));
    }
    // The axis the blank is turned about: the caller's, or — with a job and no override — the axis
    // the job's own second placement names. A page that drew the query default over a job cut
    // "left-to-right" would tell the operator to turn the blank the other way.
    let mirrors_y = match q.flip_axis.as_deref().map(str::trim).map(str::to_ascii_lowercase).as_deref() {
        Some(axis) => !matches!(axis, "y" | "y_axis"),
        None => job.is_none_or(|j| {
            let axis = j.setup.placement(1).flip_axis.to_ascii_lowercase();
            !matches!(axis.as_str(), "y" | "y_axis")
        }),
    };
    let inputs = Inputs {
        blank,
        plate,
        clearance: part_radius + tool_radius,
        part_radius,
        tool_radius,
        pin_diameter,
        margin: q.margin.unwrap_or(0.0).max(0.0),
        min_span: q.min_span.unwrap_or(DEFAULT_MIN_SPAN_MM).max(0.0),
        strict: q.strict,
        limit: usize::try_from(q.limit.unwrap_or(200)).unwrap_or(usize::MAX),
        mirrors_y,
        pin_clearance: q.pin_clearance.unwrap_or(DEFAULT_PIN_CLEARANCE_MM),
        holes,
        // Cloned: the profile is moved into the inputs, and its id is still needed below to say
        // which plate had no holes when it had none.
        profile: profile.clone(),
    };
    if !(inputs.pin_clearance.is_finite() && inputs.pin_clearance >= 0.0) {
        return Err(bad(CMD, "`pin_clearance` is the radial play in a pin's hole in millimetres, so it cannot be negative"));
    }

    let mut problems: Vec<String> = Vec::new();
    if inputs.holes.is_empty() {
        let which = profile.as_ref().map_or_else(|| "none".to_string(), |p| p.id.clone());
        problems.push(format!(
            "the machine profile `{which}` publishes no plate holes (`bed.holes`), so there is no pair of pins to plan against — a plan can still place the blank, but nothing can pin it"
        ));
    }

    // Where the blank is before anyone asks about a pair. A pair of plate holes can move the blank
    // to a better centre and the sweep is asked to; a pair the operator **defines** cannot, so the
    // place the blank is clamped at is settled first and a defined pair is judged there.
    let blank_placement = job.map(|j| j.blank).or_else(|| {
        inputs.profile.as_ref().and_then(|p| p.place_stock(blank, [plate[0] / 2.0, plate[1] / 2.0]).ok())
    });
    let clamp_centre = job
        .map(|j| j.setup.placement(0).blank_xy.unwrap_or(j.blank.centre))
        .or_else(|| blank_placement.map(|b| b.centre));

    // --- the pairs -----------------------------------------------------------
    let mut pairs: Vec<CamFlipPairView> = Vec::new();
    let mut considered: u64 = 0;
    let mut refused: Vec<(String, u64)> = Vec::new();
    let mut chosen: Option<(String, String, [f64; 2])> = None;
    // The pair the setups are drawn on, in the same resolved form the judge uses: a plate hole's
    // id and a position are the same two points here, which is the whole point of `Site`.
    let mut chosen_sites: Option<[Site; 2]> = None;
    // Asked for by name, before `named` is consumed below: the advice has to say whether a pair
    // was named or the whole plate was swept.
    let asked_for_pins = named.is_some();

    if let Some(sites) = &named {
        // **Both spellings are the same question when a caller names a pair.** A plate hole and a
        // position the operator measured are two points on the plate, so the sweep is the right
        // judge for either: it answers where the blank *could* be held on them, which is the
        // question a plan is asked before anything is clamped. Judging a measured pair at the
        // blank's default centre instead made `["P1", "F5"]` and `[{x: 30, y: 7.5}, …]` two
        // different answers to one geometry — the pair was refused for being outside a blank that
        // the plate-hole spelling had just moved the blank to suit. The clamped-centre reading
        // (`judge_at`) belongs to a *job* that has already placed the blank, and that is the
        // `declared_sites` path below, not this one.
        let v = judge_sites(&sites[0], &sites[1], &inputs.judge());
        considered = 1;
        if let Some(c) = v.blank_xy {
            chosen = Some((sites[0].label.clone(), sites[1].label.clone(), c));
            chosen_sites = Some([sites[0].clone(), sites[1].clone()]);
        }
        pairs.push(pair_view(&sites[0], &sites[1], &v, &inputs.judge()));
    } else {
        let pool: Vec<BedHole> = if q.dowels_only { inputs.holes.iter().filter(|h| h.dowel).cloned().collect() } else { inputs.holes.clone() };
        if q.dowels_only && pool.is_empty() {
            problems.push("`dowels_only` asked for the plate's dowel holes, and this profile flags none: nothing to sweep".to_string());
        }
        for (i, a) in pool.iter().enumerate() {
            for b in pool.iter().skip(i + 1) {
                considered += 1;
                let (sa, sb) = (Site::of_hole(a), Site::of_hole(b));
                let v = judge_sites(&sa, &sb, &inputs.judge());
                if !v.accepted {
                    // One line per reason, counted: 1 800 refusals are not 1 800 sentences.
                    let key = refusal_key(&v);
                    match refused.iter_mut().find(|(k, _)| *k == key) {
                        Some((_, n)) => *n += 1,
                        None => refused.push((key, 1)),
                    }
                }
                pairs.push(pair_view(&sa, &sb, &v, &inputs.judge()));
            }
        }
    }
    // Best first: an accepted pair before a refused one, then the pair the sweep could place in
    // the most ways, then the longest span (the stiffest axis).
    pairs.sort_by(|x, y| {
        y.accepted
            .cmp(&x.accepted)
            .then_with(|| {
                let compatible = |p: &CamFlipPairView| {
                    let angle = p.angle_deg.rem_euclid(180.);
                    let horizontal = angle.min(180. - angle) < 1e-6;
                    let vertical = (angle - 90.).abs() < 1e-6;
                    if job.is_none() && q.flip_axis.is_none() {
                        horizontal || vertical
                    } else if inputs.mirrors_y {
                        horizontal
                    } else {
                        vertical
                    }
                };
                compatible(y).cmp(&compatible(x))
            })
            .then(y.placements.cmp(&x.placements))
            .then(y.span.total_cmp(&x.span))
            .then(x.pins[0].cmp(&y.pins[0]))
    });
    let accepted = pairs.iter().filter(|p| p.accepted).count() as u64;
    // The pair the plan leads with is the best accepted one — most legal placements, then the
    // longest span — so the answer does not depend on the order the profile lists its holes in.
    if q.pins.is_none() {
        chosen = pairs
            .iter()
            .find(|p| {
                // The pair table still answers the physical plate sweep. Only
                // recommend a pair the stock transform can actually represent.
                let Some(a) = site_of_label(&p.pins[0], &inputs.holes) else { return false };
                let Some(b) = site_of_label(&p.pins[1], &inputs.holes) else { return false };
                p.accepted
                    && (pin_axis_matches(a.at, b.at, inputs.mirrors_y)
                        || (job.is_none() && q.flip_axis.is_none() && pin_axis_matches(a.at, b.at, !inputs.mirrors_y)))
            })
            .and_then(|p| p.blank_xy.map(|c| (p.pins[0].clone(), p.pins[1].clone(), c)));
        chosen_sites = chosen.as_ref().and_then(|(a, b, _)| Some([site_of_label(a, &inputs.holes)?, site_of_label(b, &inputs.holes)?]));
    }
    let listed = if inputs.limit == 0 { pairs.len() } else { pairs.len().min(inputs.limit) };

    // --- a registration the operator can define -------------------------------
    //
    // **Only when the plate has no pair.** A job that can be pinned on the plate's own holes is
    // pinned there: two holes in the plate are drilled and reamed, they are in the machine's own
    // table, and the operator does not have to make a fixture. When no pair works — which is every
    // 160 mm blank on this plate once the part is big enough to fill it — the plate is not the
    // limit any more: two positions in the blank's corner waste are, and the operator drills those
    // into a carrier, a sub-plate or a spoilboard and declares them.
    let defined_pair: Option<([Site; 2], Verdict)> = if q.pins.is_none() && accepted == 0 {
        clamp_centre.and_then(|centre| {
            defined_candidate(centre, &inputs.judge(), inputs.mirrors_y)
                .or_else(|| if job.is_none() && q.flip_axis.is_none() { defined_candidate(centre, &inputs.judge(), !inputs.mirrors_y) } else { None })
        })
    } else {
        None
    };
    if let (Some((sites, v)), None) = (&defined_pair, &chosen_sites) {
        if let Some(c) = v.blank_xy {
            chosen = Some((sites[0].label.clone(), sites[1].label.clone(), c));
            chosen_sites = Some([sites[0].clone(), sites[1].clone()]);
        }
    }

    // --- the two setups ------------------------------------------------------
    // **The job's own flip, when there is a job.** This reply is what the setup page draws as
    // *this* job's second setup, so its centre and its pins are the job's: a blank clamped with
    // nothing pinned is turned about its own mid-line, not about the best pair the sweep found.
    // `pairs` and `advice` still answer the other question — where the plate could hold the same
    // blank, if it were re-placed there.
    let (centre_a, pin_sites) = match job {
        Some(j) => (j.setup.placement(0).blank_xy.unwrap_or(j.blank.centre), declared_sites(&j.machine, &j.setup.placement(1))),
        None => match (&chosen, chosen_sites) {
            (Some((_, _, c)), Some(sites)) => (*c, Some(sites)),
            (Some((_, _, c)), None) => (*c, None),
            (None, _) => (
                blank_placement.map_or([plate[0] / 2.0, plate[1] / 2.0], |b| b.centre),
                None,
            ),
        },
    };
    let pin_points = pin_sites.as_ref().map(|s| [s[0].at, s[1].at]);
    let pin_ids: Vec<String> = pin_sites.as_ref().map_or_else(Vec::new, |s| vec![s[0].label.clone(), s[1].label.clone()]);
    let mut setups = Vec::with_capacity(2);
    let corners_a = corners(centre_a, inputs.blank);
    setups.push(setup_view("a", false, centre_a, corners_a, &inputs, pin_points, &pin_ids, job, 0));
    let axis = setup_axis(&BlankPlacement { centre: centre_a, past: [0.0; 4] }, pin_points, mirrors_y);
    let centre_b = axis.reflect(centre_a);
    // A pinned flip lands the blank *reflected*, and about a tilted pin line that is a rotated
    // square: its corners are side A's corners reflected. A square at the reflected centre would
    // put the blank somewhere it does not go. With no pins the flip is about the blank's own
    // mid-line, which maps the square onto itself, so its corners are its own.
    let corners_b = if pin_points.is_some() { corners_a.map(|c| axis.reflect(c)) } else { corners(centre_b, inputs.blank) };
    setups.push(setup_view("b", true, centre_b, corners_b, &inputs, pin_points, &pin_ids, job, 1));

    // --- what to do about it -------------------------------------------------
    let mut advice: Vec<String> = Vec::new();
    // **The pair the advice is about is the pair that will be used.** When the job declares pins
    // for its second setup, those are the holes the sheet sends the operator to, so the advice is
    // about them — measured at the job's own clamped placement, with the same `pin_wall` /
    // `in_blank` arithmetic the setups print. Only a job that declares none is offered the sweep's
    // best pair instead. (Measuring the sweep's *first* legal centre reported a registrable pair as
    // edge-bound, and speaking about the sweep's favourite at all made a pinned job read a
    // different pair, a different centre and a different zero from the page beside it.)
    let wall_wanted = inputs.pin_diameter / 2.0 + PIN_WALL_MM;
    // Both spellings of a declared pin resolve here, so a job pinned on two measured positions is
    // described by the same sentences as one pinned on two holes.
    let job_sites = job.and_then(|j| declared_sites(&j.machine, &j.setup.placement(1)));
    let job_pair: Option<(String, String)> = job_sites.as_ref().map(|s| (s[0].label.clone(), s[1].label.clone()));
    // The job's own pins at the job's own placement: the number its `pins[].in_blank` and the
    // setup's warnings print, so the plan cannot disagree with the page it is read beside.
    let job_wall = pin_points
        .map(|pts| pin_wall(pts[0], &corners_a, inputs.blank).min(pin_wall(pts[1], &corners_a, inputs.blank)));
    // The sweep's ceiling: the widest wall any accepted pair can be clamped to, over **all** of
    // that pair's legal placements (`wall_mm`), not only the first centre the sweep lists.
    let sweep_best = pairs.iter().filter(|p| p.accepted).filter_map(|p| p.wall_mm).reduce(f64::max);
    let sweep_limited = sweep_best.is_none_or(|w| w < wall_wanted - 1e-9);
    let chosen_view = chosen
        .as_ref()
        .and_then(|(a, b, _)| pairs.iter().find(|p| p.accepted && p.pins[0] == *a && p.pins[1] == *b));
    let job_registrable = matches!((&job_pair, job_wall), (Some(_), Some(w)) if w >= wall_wanted - 1e-9);

    // **Two positions the operator defined are judged at the blank's own centre — by the plan, not
    // only by the page beside it.** A hole of the plate is a point the sweep can move the blank
    // around; a hole he drilled into his own carrier is not. So the only question such a pair asks
    // is whether the blank *he clamped here* stands on it, and if not, which point is wrong —
    // `judge_at` is that question, and its refusal belongs in the reply's own `problems` so the
    // plan cannot call a set-up registered while the card under it says the cutter would meet the
    // pin. Only the point form: the plate-hole route keeps the verdicts the sweep has always given
    // it, and this vocabulary is additive.
    let declared_refusal = job_sites
        .as_ref()
        .filter(|s| s[0].hole.is_none() || s[1].hole.is_none())
        .map(|s| judge_at(s, centre_a, &inputs.judge()))
        .filter(|v| !v.accepted);
    if let Some(v) = &declared_refusal {
        let labels: Vec<String> =
            job_sites.as_ref().map_or_else(Vec::new, |s| vec![s[0].label.clone(), s[1].label.clone()]);
        problems.push(format!(
            "the two positions this job declares, {}, are not a registration for its {:.1} × {:.1} mm blank clamped at ({:.1}, {:.1})",
            pins_words(&labels),
            inputs.blank[0],
            inputs.blank[1],
            centre_a[0],
            centre_a[1]
        ));
        problems.extend(v.problems.iter().cloned());
    }

    // **The registration verdict for the site that will actually be used**, and the one `problems`
    // entry that says it — phrased as a limitation of this blank on this fixture, never as a plan:
    // a pin on or across the blank's edge is arithmetic, and no operation makes a wall.
    //
    // Only while there is no defined registration to offer: once there is, the blank *can* be
    // registered on this fixture, and a "registration limitation" beside advice that supplies one
    // would be two answers to one question.
    let mut short: Option<(f64, String)> = None;
    if defined_pair.is_none() && declared_refusal.is_none() {
        match (&job_pair, job_wall) {
            (Some((a, b)), Some(w)) if w < wall_wanted - 1e-9 => {
                short = Some((w, format!("the pins this job declares, `{a}` and `{b}`, are not a registration")));
            }
            (Some(_), _) => {}
            (None, _) => {
                if let Some(w) = sweep_best.filter(|w| *w < wall_wanted - 1e-9) {
                    let clause = if asked_for_pins {
                        "the pair you named is not a registration".to_string()
                    } else if accepted == 1 {
                        "the only pair this plate accepts is not a registration".to_string()
                    } else {
                        format!("none of the {accepted} pairs this plate accepts is a registration")
                    };
                    short = Some((w, clause));
                }
            }
        }
    }
    if let Some((w, clause)) = &short {
        problems.push(format!(
            "{clause} for this {:.1} × {:.1} mm blank: at the widest placement it allows, the nearer of its two pins keeps {w:.1} mm of \
             blank around it, and a Ø{:.1} pin wants {wall_wanted:.2} mm (half the pin plus {PIN_WALL_MM:.0} mm of meat around it). A pin on or \
             across the blank's edge has no material to drill — this is a registration limitation of this blank on this fixture, not a pinned \
             setup to build",
            inputs.blank[0], inputs.blank[1], inputs.pin_diameter
        ));
    }

    if let (true, Some((a, b))) = (job_registrable, job_pair.as_ref()) {
        // The job's own pair, at the job's own placement: the route its sheet already prints.
        let w = job_wall.unwrap_or(0.0);
        advice.push(format!(
            "the blank is pinned on `{a}` and `{b}` — the pair this job declares — with side A's centre where the job clamped it, at ({:.1}, {:.1}) mm \
             from the plate's front-left corner: neither pin is nearer than {w:.1} mm to the blank's edge, and a Ø{:.1} pin wants {wall_wanted:.2} mm",
            centre_a[0], centre_a[1], inputs.pin_diameter
        ));
        // The holes, from what the rack can actually make of them; the clamp route when it cannot
        // make them at all. A position the operator defined is never a `bed_holes` id, so the
        // sentence for it is about drilling the fixture, not about a command that cannot reach it.
        let defined_pins = job_sites.as_ref().is_some_and(|s| s[0].hole.is_none() || s[1].hole.is_none());
        advice.push(if defined_pins {
            match job_sites.as_ref() {
                Some([sa, sb]) => fixture_drill_words(inputs.pin_diameter, sa, sb),
                None => no_drill_words(job, inputs.pin_diameter),
            }
        } else {
            match drill_words(job, inputs.pin_diameter, a, b) {
                Some(words) => words,
                None => no_drill_words(job, inputs.pin_diameter),
            }
        });
        // One sentence for the flip's registration, from the job's own zeros: the numbers the
        // sheet's `Zero` line and the posted side-B anchors print.
        advice.push(format!(
            "turn the blank over and drop its own holes onto the same two pins: {}",
            zero_story(job, true)
        ));
    } else if let Some((sites, v)) = &defined_pair {
        // **The plate has no pair, and two positions the operator drills do.** Say where they go,
        // in the plate's frame, and what the registration is worth: this is the route the card
        // exists for — a part that fills its blank has no annulus inside it for a plate dowel.
        let (sa, sb) = (&sites[0], &sites[1]);
        let wall = v.wall.unwrap_or(0.0);
        let registrations = v
            .blank_xy
            .map(|c| registration_of(FlipAxis::through(sa.at, sb.at), c, &inputs.judge()));
        advice.push(format!(
            "no pair of the plate's holes holds this {:.1} × {:.1} mm blank, but two positions you drill do: `{}` and `{}`, {:.1} mm in from two edges of the blank whose centre is ({:.1}, {:.1}) — {:.1} mm apart, each keeping {wall:.1} mm of blank around it and clear of the {:.1} mm cut area — both placements fit on the plate",
            blank[0],
            blank[1],
            sa.label,
            sb.label,
            wall,
            centre_a[0],
            centre_a[1],
            FlipAxis::through(sa.at, sb.at).span(),
            inputs.clearance
        ));
        if let Some(r) = registrations {
            advice.push(r.sentence);
        }
        let axis = if pin_axis_matches(sa.at, sb.at, true) { "x" } else { "y" };
        advice.push(format!(
            "declare it and the flip is registered: `placements: [{{}}, {{flip: true, pins: [{{\"x\": {:.1}, \"y\": {:.1}}}, {{\"x\": {:.1}, \"y\": {:.1}}}], flip_axis: \"{axis}\"}}]` — {}",
            sa.at[0],
            sa.at[1],
            sb.at[0],
            sb.at[1],
            fixture_drill_words(inputs.pin_diameter, sa, sb)
        ));
        advice.push(format!("turn the blank over and drop its own holes onto the same two pins: {}", zero_story(job, true)));
    } else if let (true, Some(view)) = (job_pair.is_none() && !sweep_limited, chosen_view.as_ref()) {
        // No pins in the job, and the plate has a pair worth clamping to: the pair's **own**
        // widest placement, which is the centre an operator should use, not the first one the
        // sweep happens to list.
        let (a, b) = (view.pins[0].as_str(), view.pins[1].as_str());
        let at_pair = view.wall_xy.or(view.blank_xy).unwrap_or([0.0, 0.0]);
        let w = view.wall_mm.unwrap_or(0.0);
        advice.push(format!(
            "pin the blank on `{a}` and `{b}` for side A: place its centre at ({:.1}, {:.1}) mm from the plate's front-left corner — the placement that \
             leaves {w:.1} mm of blank around the nearer pin — so its bottom-left corner is at ({:.1}, {:.1}) mm",
            at_pair[0],
            at_pair[1],
            at_pair[0] - blank[0] / 2.0,
            at_pair[1] - blank[1] / 2.0
        ));
        advice.push(match drill_words(job, inputs.pin_diameter, a, b) {
            Some(words) => words,
            None => no_drill_words(job, inputs.pin_diameter),
        });
        advice.push(format!(
            "turn the blank over and drop its own holes onto the same two pins: {}",
            zero_story(job, true)
        ));
    } else if let Some((w, clause)) = &short {
        // The site is arithmetic, not a fixture. Say that first, with the number, so the reply
        // cannot be read as a setup order — `pin the blank on …` and a drill are deliberately
        // absent from this branch.
        advice.push(format!(
            "{clause}: at the widest placement it allows the nearer pin keeps {w:.1} mm of blank around it, where a Ø{:.1} pin wants {wall_wanted:.2} mm. \
             There is no hole to drill there and no wall to hold the pin, so this is a registration limitation of this {:.1} × {:.1} mm blank on this \
             fixture, not a pinned setup to build",
            inputs.pin_diameter, inputs.blank[0], inputs.blank[1]
        ));
        advice.push(clamp_route_words(job));
        // What would have to change for the pinned route to exist at all. A bit cannot make a
        // wall, so this names hardware, never an operation the rack would refuse.
        let ids = job_pair
            .clone()
            .or_else(|| chosen.as_ref().map(|(a, b, _)| (a.clone(), b.clone())));
        advice.push(match (ids, job) {
            (Some((a, b)), Some(j)) if drill_words(job, inputs.pin_diameter, &a, &b).is_some() => format!(
                "this rack does hold a drill ({}), but no bit makes a hole where the pin is on the edge: the pinned route needs a blank with the pins in \
                 material, or a spoilboard drilled on the bench with the pin holes where this work needs them and screwed to the plate",
                rack_words(j)
            ),
            _ => no_drill_words(job, inputs.pin_diameter),
        });
    } else {
        // Whose holes were looked at, said exactly: a `dowels_only` sweep has not proved anything
        // about the plate's other holes, and a sentence that overstates it is a sentence an
        // operator acts on wrongly.
        let dowels = inputs.holes.iter().filter(|h| h.dowel).count();
        let pool = if q.dowels_only {
            format!("no pair of the plate's dowel holes ({dowels} on the table)")
        } else {
            "no pair of the plate's tapped holes".to_string()
        };
        advice.push(format!("{pool} can hold this {:.1} × {:.1} mm blank on both sides — {}", blank[0], blank[1], clamp_route_words(job)));
        // **Why the clamp route, in the plate's own numbers.** "No pair worked" leaves an operator
        // wondering whether he misconfigured something; naming the constraint that refused the
        // most pairs is what tells him it is the blank, not his settings.
        if let Some((why, n)) = refused.iter().max_by_key(|(_, n)| *n) {
            advice.push(format!(
                "the plate has no pair for this blank: {n} of the {considered} pairs it looked at were refused because {why}"
            ));
        }
        if asked_for_pins {
            advice.push("the pair that was named cannot flip this blank: its `problems` say which constraint and by how much".to_string());
        }
    }
    if accepted == 0 && q.dowels_only {
        // The rows read off the profile rather than typed into the sentence: the plate is the
        // machine's fact, and a sentence that quotes last year's coordinates is worse than one
        // that quotes none.
        let mut rows: Vec<f64> = inputs.holes.iter().filter(|h| h.dowel).map(|h| h.y).collect();
        rows.sort_by(f64::total_cmp);
        rows.dedup();
        let rows = rows.iter().map(|y| format!("{y:.1}")).collect::<Vec<_>>().join(", ");
        let dowels = inputs.holes.iter().filter(|h| h.dowel).count();
        advice.push(format!(
            "none of the plate's dowel holes works for a {:.1} mm blank: the {dowels} of them sit on Y = {rows} mm, and a blank big enough to hold two of them hangs past the plate's edge when it is turned over. The other way out is a spoilboard screwed to the bed with pin holes drilled where the work needs them",
            blank[0].max(blank[1])
        ));
    }
    // The job's own flip, in the same sentence the sheet prints: one derivation (`fold_words_of`)
    // behind the plan's advice and the page, so the two cannot disagree about which way to fold.
    if let Some(fold) = job.and_then(|j| fold_words_of(j, 1)) {
        advice.push(format!("side B's blank: {}", fold.sheet_words()));
    }

    let result = CamFlipPlanResult {
        plate,
        blank,
        thickness,
        part_radius,
        tool_radius,
        clearance: inputs.clearance,
        pin_diameter,
        setups,
        pairs: pairs.into_iter().take(listed).collect(),
        pairs_considered: considered,
        pairs_accepted: accepted,
        refusals: refused.into_iter().map(|(why, pairs)| CamFlipReasonView { why, pairs }).collect(),
        // A registration the operator can drill himself, only when the plate has no pair of its own.
        defined: defined_pair.as_ref().map(|(sites, v)| pair_view(&sites[0], &sites[1], v, &inputs.judge())),
        advice,
        problems,
    };
    to_value(result)
}

/// A refusal's sentence, cut back to the part that groups: the reason without the per-pair
/// numbers, so 1 800 refusals fold into a handful of lines.
fn refusal_key(v: &Verdict) -> String {
    let why = &v.why;
    if let Some((head, _)) = why.split_once(": the least bad is") {
        return format!("{head}");
    }
    if let Some((head, _)) = why.split_once(" — ") {
        return head.to_string();
    }
    why.clone()
}

fn pair_view(a: &Site, b: &Site, v: &Verdict, j: &Judge) -> CamFlipPairView {
    let axis = FlipAxis::through(a.at, b.at);
    let (dx, dy) = (b.at[0] - a.at[0], b.at[1] - a.at[1]);
    CamFlipPairView {
        pins: [a.label.clone(), b.label.clone()],
        // Which vocabulary the pair is spoken in: two holes of the plate's own table, or two
        // positions the operator drills. Both are two points on the plate from here on.
        kind: if a.hole.is_some() && b.hole.is_some() { "plate" } else { "defined" }.to_string(),
        span: dx.hypot(dy),
        angle_deg: dy.atan2(dx).to_degrees(),
        dowels: a.dowel() && b.dowel(),
        accepted: v.accepted,
        blank_xy: v.blank_xy,
        flipped_xy: v.flipped_xy,
        placements: v.placements,
        wall_mm: v.wall,
        wall_xy: v.wall_xy,
        why: v.why.clone(),
        problems: v.problems.clone(),
        warnings: v.warnings.clone(),
        // Price a registration only where one exists: a refused pair registers nothing, and the
        // error it would give is not a number an operator can act on.
        registration: v.blank_xy.map(|centre| registration_of(axis, centre, j)),
    }
}

/// One setup, as the plan and the job both report it.
fn setup_view(
    name: &str,
    flip: bool,
    centre: [f64; 2],
    footprint: [[f64; 2]; 4],
    inputs: &Inputs,
    pins: Option<[[f64; 2]; 2]>,
    pin_ids: &[String],
    job: Option<&crate::cmd::cam::CamJob>,
    index: usize,
) -> CamFlipSetupView {
    let axis = setup_axis(&BlankPlacement { centre, past: [0.0; 4] }, pins, inputs.mirrors_y);
    let corners = footprint;
    let mut problems: Vec<String> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();
    // The footprint of this side has to be on the plate. For side A that is the blank; for side B
    // it is the turned-over blank, which is what the corners are.
    if let Some((edge, amount)) = off_plate(&corners, inputs.plate, inputs.margin) {
        problems.push(format!(
            "the blank's centre at ({:.1}, {:.1}) puts it {amount:.1} mm past the plate's {edge}: a blank cannot be cut where the plate is not",
            centre[0], centre[1]
        ));
    }
    let mut views = Vec::new();
    for (i, at) in pins.iter().flatten().enumerate() {
        views.push(CamFlipPinView {
            id: pin_ids.get(i).cloned().unwrap_or_default(),
            at: *at,
            in_blank: in_blank_frame(*at, &corners, inputs.blank),
        });
    }
    // A pin that is not inside the blank is not a pin, and one that is too near its edge is a
    // wall too thin to drill.
    //
    // `all_pins_have_wall` is the registration verdict for this setup: every pin standing in
    // material, read with the same `pin_wall` the plan's own verdict uses. When it is false the
    // side-B page cannot tell the operator to drop the blank onto pins that sit in the waste.
    let mut all_pins_have_wall = !views.is_empty();
    let mut nearest_wall = f64::INFINITY;
    for pin in &views {
        // A pin that is on the blank's edge is *on* it: the projected coordinate of a hole drilled
        // on the edge arrives as 160.00000000000006, and a strict test would call the one pair the
        // plan exists to report "outside the blank". A micron is far below anything a machine does.
        const EDGE_TOL: f64 = 1e-6;
        let [bx, by] = pin.in_blank;
        if bx < -EDGE_TOL || by < -EDGE_TOL || bx > inputs.blank[0] + EDGE_TOL || by > inputs.blank[1] + EDGE_TOL {
            problems.push(format!(
                "`{}` is at ({bx:.1}, {by:.1}) mm in the blank's own frame, which is outside the {:.1} × {:.1} mm blank",
                pin.id, inputs.blank[0], inputs.blank[1]
            ));
            all_pins_have_wall = false;
        } else {
            let wall = pin_wall(pin.at, &corners, inputs.blank);
            nearest_wall = nearest_wall.min(wall);
            if wall < inputs.pin_diameter / 2.0 + PIN_WALL_MM {
                all_pins_have_wall = false;
                warnings.push(format!(
                    "`{}` is {wall:.1} mm from the blank's edge: a ⌀{:.1} pin wants {:.1} mm of wall",
                    pin.id,
                    inputs.pin_diameter,
                    inputs.pin_diameter / 2.0 + PIN_WALL_MM
                ));
            }
        }
    }
    // **A declared pair is also asked the questions a plate pair is asked.** The loop above covers
    // the blank: each pin in material, with a wall to drill. A measured pair owes the same two
    // answers the sweep gives a pair of holes — clear of the cut area, and the blank plus its
    // turned-over footprint on the plate — and `at_centre` is that judgement, because the operator
    // has already said where the blank is clamped. Only when both pins are in the blank: a pin in
    // the waste has already been refused once above, and saying it twice is noise.
    if !views.is_empty() && all_pins_have_wall && pin_ids.iter().any(|l| l.starts_with('(')) {
        if let Some([a, b]) = pins {
            // The pair is read through the same `Site` the plan's verdict uses, so a position the
            // operator typed is judged by the same arithmetic as a hole of the plate.
            let judge = inputs.judge();
            if let Err(why) = at_centre(FlipAxis::through(a, b), centre, &judge) {
                problems.push(why);
            }
        }
    }
    if inputs.blank[0] > inputs.plate[0] && inputs.blank[1] > inputs.plate[1] {
        problems.push(format!(
            "the blank is {:.1} × {:.1} mm and the plate is {:.1} × {:.1} mm: it is bigger than the plate in both axes",
            inputs.blank[0], inputs.blank[1], inputs.plate[0], inputs.plate[1]
        ));
    }
    // The lowest Z the job reaches in this setup, and its operations, so the sheet and the panel
    // can print what each side cuts.
    let (operations, deepest) = job.map_or((Vec::new(), None), |j| {
        let ids: Vec<String> = j
            .operations
            .iter()
            .filter(|o| j.setup_of(&o.id) as usize == index)
            .map(|o| o.id.clone())
            .collect();
        let deepest = j
            .operations
            .iter()
            .filter(|o| j.setup_of(&o.id) as usize == index)
            .map(|o| o.min_z())
            .fold(None::<f64>, |acc, z| Some(acc.map_or(z, |a| a.min(z))));
        (ids, deepest)
    });
    let transform = CamFlipTransformView {
        kind: if pins.is_some() { "reflection" } else { "rotation" }.to_string(),
        axis_from: axis.a,
        axis_to: axis.b,
        angle_deg: axis.angle_deg(),
        matrix: axis.matrix(),
        z: if flip {
            "the blank is inverted: its top face is now the face that was on the plate, at the same machine Z as the first side's top face — Z0 does not move for the flip itself".to_string()
        } else {
            "the blank as it was clamped: its top face is Z0".to_string()
        },
    };
    let mut instructions: Vec<String> = Vec::new();
    if !flip {
        instructions.push(format!(
            "clamp the blank with its centre at ({:.1}, {:.1}) mm from the plate's front-left corner",
            centre[0], centre[1]
        ));
        if !views.is_empty() {
            let holes = views.iter().map(|p| format!("({:.1}, {:.1})", p.in_blank[0], p.in_blank[1])).collect::<Vec<_>>().join(" and ");
            if !all_pins_have_wall {
                // Registration is not available on this blank, so the page says what is: not a
                // drill order for a hole the pins do not have material for. A pin outside the
                // blank has no wall to quote — `∞` is not a number an operator can check.
                instructions.push(if nearest_wall.is_finite() {
                    format!(
                        "the pins land {nearest_wall:.1} mm from the blank's edge, and a ⌀{:.1} pin wants {:.1} mm of wall: there is no registration hole to drill here, so set the blank up on the clamp route instead",
                        inputs.pin_diameter,
                        inputs.pin_diameter / 2.0 + PIN_WALL_MM
                    )
                } else {
                    "neither pin stands in this blank at all, so there is no registration hole to drill: set the blank up on the clamp route instead".to_string()
                });
            } else if pin_ids.iter().all(|l| !l.starts_with('('))
                && drill_words(job, inputs.pin_diameter, &pin_ids.first().cloned().unwrap_or_default(), &pin_ids.get(1).cloned().unwrap_or_default()).is_some()
            {
                instructions.push(format!(
                    "drill the two registration holes (Ø{:.1}) at {holes} in the blank's own frame, in the corner waste",
                    inputs.pin_diameter
                ));
            } else if pin_ids.iter().any(|l| l.starts_with('(')) {
                // Positions the operator defined: no `bed_holes` op can reach them, so the holes
                // are drilled against the fixture, not against the plate's table.
                instructions.push(format!(
                    "drill the two registration holes (Ø{:.1}) at {holes} in the blank's own frame — they are positions you defined, not holes of the plate, so drill the carrier, sub-plate or spoilboard on the bench at the same two points and stack-drill the blank through it before it goes down",
                    inputs.pin_diameter
                ));
            } else {
                let rack = job.map_or_else(|| "there is no job to read a rack from".to_string(), rack_words);
                instructions.push(format!(
                    "the registration holes (Ø{:.1}) at {holes} in the blank's own frame have to be drilled off the machine: the rack holds no drill ({rack}), so `cam.toolpath.add` cannot make them — drill them on the bench before the blank goes down, or set the blank up on the clamp route",
                    inputs.pin_diameter
                ));
            }
        }
    } else {
        // The **line**, not `flip_axis`: a pair of pins one above the other folds the blank
        // left-to-right whatever the placement's default axis says.
        let fold = Fold::of(centre, pins, pin_ids, inputs.mirrors_y);
        instructions.push(fold.step_words());
        if views.is_empty() || !all_pins_have_wall {
            // No pins, or pins that are not a registration (a pin on the blank's edge is a pin in
            // the waste): the registration is the operator's, and it says so in the same words the
            // clamp route uses.
            if !views.is_empty() {
                instructions.push(if nearest_wall.is_finite() {
                    format!(
                        "the pins in {} are not a registration — the nearer of them is {nearest_wall:.1} mm from the blank's edge and a Ø{:.1} pin wants {:.1} mm of wall — so do not drop the blank on them",
                        pins_words(pin_ids),
                        inputs.pin_diameter,
                        inputs.pin_diameter / 2.0 + PIN_WALL_MM
                    )
                } else {
                    format!(
                        "the pins in {} are not a registration — neither of them stands in this blank at all — so do not drop the blank on them",
                        pins_words(pin_ids)
                    )
                });
            }
            // One sentence, one corner. Where the job has a zero, the step names the corner that
            // zero lands on — the same `zero_corner_phrase` derivation, from the same two
            // footprints, that the sheet's `Zero` line and the plan's advice use — so a page cannot
            // say "touch the new front-left" while its own `Zero` row says back-left. With no job
            // there is no zero to name yet.
            let phrase = match job {
                Some(j) => {
                    let zero = zero_corner(j, index, centre);
                    let a_corners = if pins.is_some() { footprint.map(|c| fold.axis.reflect(c)) } else { footprint };
                    zero_corner_phrase(Some(&fold), &a_corners, &corners, zero)
                }
                None => "on the blank's corner as the flip leaves it".to_string(),
            };
            instructions.push(format!(
                "re-zero X0 Y0 BY HAND {phrase} — the program's zero is the blank's corner, not the plate's; the side-B page's `Zero` line names that corner and its coordinates on the plate — and touch Z0 on the new top face: nothing writes or checks that origin"
            ));
        } else {
            instructions.push(format!(
                "drop the blank's own two holes onto the pins in {}: it lands mirrored about {} — the pins stay in their holes and the blank's edges swap sides",
                pins_words(pin_ids),
                fold.through_words()
            ));
            // The blank is held by the pins; the work offset is not. The zero the operator acts on
            // is one sentence, read from the job's own `zero_on_plate`, so a page's instructions
            // and its own `Zero` line cannot tell two stories — which is what "run side B's
            // program in side A's work offset" did.
            instructions.push(zero_story(job, true));
        }
    }
    CamFlipSetupView {
        setup: name.to_string(),
        flip,
        blank_xy: centre,
        corners,
        pins: views,
        // What the registration is worth, on either side of a pinned flip: the pins do not move, so
        // both sides are registered to the same two holes and the same arithmetic prices them.
        registration: pins.map(|_| registration_of(axis, centre, &inputs.judge())),
        transform,
        deepest_z: deepest,
        operations,
        problems,
        warnings,
        instructions,
    }
}

fn hole_list(holes: &[BedHole]) -> String {
    let mut ids: Vec<String> = holes.iter().map(|h| format!("`{}`", h.id)).collect();
    ids.sort();
    if ids.len() > 24 {
        ids.truncate(24);
        ids.push(format!("… ({} holes on the plate)", holes.len()));
    }
    format!("the plate has {}", ids.join(", "))
}

/// The setups `cam.job` reports: where each blank sits, its corners, its pins and what is wrong
/// with it — the same arithmetic `cam.flip.plan` uses, so the two cannot disagree.
pub(crate) fn setup_views(job: &crate::cmd::cam::CamJob) -> Vec<CamSetupView> {
    let setup = &job.setup;
    let plate = job.machine.plate();
    let size = [job.stock.size[0], job.stock.size[1]];
    // The pin the plate's own table publishes, resolved the same way `cam.flip.plan` resolves its
    // default — one pin diameter per answer, whichever command asked.
    let pin_diameter = job.machine.bed.holes.first().map_or(DEFAULT_PIN_MM, |h| if h.d > 0.0 { h.d } else { DEFAULT_PIN_MM });
    let mut out = Vec::with_capacity(setup.setup_count());
    // Where the blank is clamped: the stock's `blank_xy`, or — for a job that placed the blank
    // only through `placements` — the first setup's centre. A placement that names no centre is
    // that blank, not a second, independent plate centre: two sources of truth for one blank is
    // how the sheet and the picture come to disagree.
    let clamped = setup.placement(0).blank_xy.unwrap_or(job.blank.centre);
    // Side A's footprint: the clamped pattern, before any reflection. The page names corners on
    // both sides of the fold, and both names are read from the footprints, not guessed.
    let a_corners = corners(clamped, size);
    for index in 0..setup.setup_count() {
        let placement = setup.placement(index);
        let centre = if placement.flip && placement.pins.is_some() { clamped } else { placement.blank_xy.unwrap_or(clamped) };
        // **Both spellings resolve here.** An id off the plate's table and a position the operator
        // measured become the same two points, so everything below — the corners, the wall, the
        // sentences, the zero — reads one kind of thing. A placement that names a hole this plate
        // does not have resolves to nothing and says so below, rather than pretending to be clamps.
        let sites = declared_sites(&job.machine, &placement);
        let pins: Vec<[f64; 2]> = sites.as_ref().map_or_else(Vec::new, |s| vec![s[0].at, s[1].at]);
        let labels: Vec<String> = sites.as_ref().map_or_else(Vec::new, |s| vec![s[0].label.clone(), s[1].label.clone()]);
        let axis = setup_axis(&BlankPlacement { centre, past: [0.0; 4] }, if pins.len() == 2 { Some([pins[0], pins[1]]) } else { None }, placement.mirrors_y());
        let at = if placement.flip { axis.reflect(centre) } else { centre };
        // A pinned flip lands the blank reflected — a rotated square about a tilted pin line — so
        // the corners are the clamped pattern's corners turned over, not a square at the new centre.
        let corners = if placement.flip && pins.len() == 2 { corners(centre, size).map(|c| axis.reflect(c)) } else { corners(at, size) };
        let mut problems: Vec<String> = Vec::new();
        let mut warnings: Vec<String> = Vec::new();
        if let Some((edge, amount)) = off_plate(&corners, plate, 0.0) {
            // A blank that hangs past the plate is a setup the picture shows in the warning
            // colour; the engine already says so in `stock.past_edges`.
            warnings.push(format!("the blank hangs {amount:.1} mm past the plate's {edge}"));
        }
        if pins.len() != 2 {
            // A placement that names pins and resolves to fewer than two: say which spelling is
            // wrong, and name the hole or the point that is.
            match placement.pins.as_ref() {
                Some(solidcraft_doc::cam::SetupPins::Plate(ids)) => problems.push(format!(
                    "`{}` and `{}` are not two plate holes: `cam.flip.plan` lists the ones this machine has",
                    ids[0], ids[1]
                )),
                Some(solidcraft_doc::cam::SetupPins::Defined(points)) => {
                    for p in points {
                        let xy = p.xy();
                        if !(xy[0].is_finite() && xy[1].is_finite()) {
                            problems.push(format!(
                                "`{}` is not a position on the plate: both of its numbers have to be finite millimetres",
                                point_words(xy)
                            ));
                        }
                    }
                }
                None => {}
            }
        } else if placement.defined_pins().is_some() {
            // **A measured position, checked where the blank is.** The operator's two points are
            // not a pair the sweep may re-place the blank around, so the questions are the ones
            // `at_centre` asks at this side's own centre: inside the blank, clear of the cut area,
            // and with the blank and its mirror on the plate.
            let part_radius = job.part_size[0].max(job.part_size[1]) / 2.0;
            let tool_radius = job.tools.iter().map(|t| t.tool.radius()).fold(0.0_f64, f64::max);
            let judge = Judge {
                blank: size,
                plate,
                clearance: part_radius + tool_radius,
                part_radius,
                tool_radius,
                wall: pin_diameter / 2.0 + PIN_WALL_MM,
                margin: 0.0,
                min_span: DEFAULT_MIN_SPAN_MM,
                strict: false,
                pin_clearance: DEFAULT_PIN_CLEARANCE_MM,
            };
            let axis_of_pins = FlipAxis::through(pins[0], pins[1]);
            match at_centre(axis_of_pins, centre, &judge) {
                Err(why) => problems.push(why),
                Ok(wall) if wall < judge.wall - 1e-9 => warnings.push(format!(
                    "the nearer pin keeps {wall:.1} mm of blank around it and a ⌀{pin_diameter:.1} pin wants {:.1} mm of wall",
                    judge.wall
                )),
                Ok(_) => {}
            }
        }
        out.push(CamSetupView {
            setup: if job.is_rotary() {
                char::from(b'a' + u8::try_from(index).unwrap_or(0).min(25)).to_string()
            } else if index == 0 {
                "a".to_string()
            } else {
                "b".to_string()
            },
            a_deg: setup.index_of(index),
            flip: placement.flip,
            blank_xy: at,
            corners,
            // **This side's own zero**, computed from the same resolution the posted file is
            // written through — not from the job's origin, which is exactly the drift that put
            // side B's sheet a blank-length away from side B's program.
            zero: zero_corner(job, index, at),
            zero_corner: job.setup_zero(u8::try_from(index).unwrap_or(u8::MAX)).corner.map_or_else(String::new, |c| c.token().to_string()),
            zero_note: job.setup_zero_sentence(u8::try_from(index).unwrap_or(u8::MAX)),
            pins: labels.clone(),
            // The same two points as numbers, in the same order as `pins`: what a reader that has
            // to feed them back to `cam.flip.plan` needs, without caring which spelling they were.
            pin_points: pins.clone(),
            // **The decisions this setup's program carries.** Read from the job's own record, so a
            // reopened design shows what the operator accepted without a check being run first —
            // the same records the exporter honours and the sheet prints.
            accepted: job
                .setup
                .accepted
                .iter()
                .filter(|a| usize::from(a.setup) == index)
                .map(|a| CamAcceptedView {
                    kind: a.kind.clone(),
                    op: a.op.clone(),
                    at: a.at,
                    into_mm: a.into_mm,
                    reason: a.reason.clone(),
                    line: a.words(),
                })
                .collect(),
            problems,
            warnings: warnings.clone(),
            instructions: {
                let mut out = Vec::new();
                if job.is_rotary() {
                    let a = setup.index_of(index);
                    // The machine's park height: the profile's, defaulted to the C1 firmware's own
                    // `coordinate.z_clearance` for a profile written before the field existed. The
                    // sheet and the program must name the same height — this is that number, not a
                    // second copy of it.
                    let park_z = job
                        .machine
                        .rotary
                        .as_ref()
                        .map_or_else(|| PostRotary::default().park_z, |m| m.park_z);
                    let check_cmd = job
                        .machine
                        .rotary
                        .as_ref()
                        .map(|m| m.check.as_str())
                        .filter(|s| !s.trim().is_empty())
                        .unwrap_or("check_4th");
                    let enable_cmd = job
                        .machine
                        .rotary
                        .as_ref()
                        .map(|m| m.enable.as_str())
                        .filter(|s| !s.trim().is_empty())
                        .unwrap_or("enable_4th");
                    let disable_cmd = job
                        .machine
                        .rotary
                        .as_ref()
                        .map(|m| m.disable.as_str())
                        .filter(|s| !s.trim().is_empty())
                        .unwrap_or("disable_4th");
                    if index == 0 {
                        out.push(format!(
                            "mount the blank in the 4th axis: its centre on the rotary centreline, its chuck end at X0, and {:.2} mm of it reaching toward the tailstock",
                            job.stock.size[0]
                        ));
                        out.push(format!("run `{check_cmd}` at the console, then `{enable_cmd}` — the program does not switch the module on for you; `{check_cmd}` drives A up to a full turn each way to prove its endstop and re-homes the axis, so raise Z to the park height first (`G53 G0 Z{park_z:.0}`, the firmware's own `coordinate.z_clearance`, a few mm below the top of travel) and clear the swing before you run it"));
                        out.push(format!("zero X on the chuck face and Y and Z on the centreline (the probe's `rotary` routine finds it); the program's A{:.0} is this mounting", a));
                        // The chuck is steel at the blank's mouth and nothing in the job models it:
                        // a facing pass runs to the cutter's own radius past X0. The check can only
                        // refuse a move into a volume the operator declared, so the sheet says whose
                        // job that is — on the page that travels to the machine.
                        out.push("the chuck is not part of the model: its jaws sit at X0 and a facing pass runs past them by the cutter's radius — add them as a keep-out (`cam.keepout.set`, name it `chuck`) before this program runs, or check the jaw height clears the cutter".to_string());
                        // The frame question, on the page that travels to the machine: a clamp is
                        // bolted to the table and the index turns the blank, so a keep-out's
                        // numbers are taken once, with the axis at A0, and mean the same thing at
                        // every index. They are read as given at each one — worth saying, because
                        // the plan is written in a frame the blank is turned inside, which reads
                        // like the volume should turn with it. It should not: the moves are in the
                        // same frame as the numbers.
                        out.push("a clamp is bolted to the table and the index turns the blank: give keep-outs and fixtures once, in the blank's frame with the axis at A0 (the numbers under FIXTURES below), and every index is checked against them as given — the numbers do not move with the blank. An off-axis jaw is the case that goes wrong on a sheet that turned them".to_string());
                        // The whole job's index sequence is on the first page: an operator reads one
                        // page at the machine, and a sheet that spread four indexes over four pages
                        // is four chances to turn to the wrong one.
                        for later in 1..setup.setup_count() {
                            let at = setup.index_of(later);
                            out.push(format!(
                                "then index to A{at:.0} for setup {}: the program lifts Z to the park height, parks Y and turns A for you",
                                char::from(b'a' + u8::try_from(later).unwrap_or(0).min(25))
                            ));
                        }
                        out.push(format!("after the last index, `{disable_cmd}` before taking the blank out"));
                    } else {
                        out.push(format!("index the 4th axis to A{a:.0}: the program lifts Z to the park height, parks Y and turns A for you"));
                        if index + 1 == setup.setup_count() {
                            out.push(format!("after the last index, `{disable_cmd}` before taking the blank out"));
                        }
                    }
                } else if placement.flip {
                    // The fold, from the line: the pins' when the placement names them, the
                    // blank's own mid-line when it does not — never `flip_axis` over a pinned pair.
                    let fold = Fold::of(centre, if pins.len() == 2 { Some([pins[0], pins[1]]) } else { None }, &labels, placement.mirrors_y());
                    out.push(fold.step_words());
                    if let [a, b] = labels.as_slice() {
                        // A registration is only a registration if both pins stand in material:
                        // the same wall the plan's verdict is read from, on this side's own
                        // footprint. A page that said "drop the blank on the pins" over pins sitting
                        // in the waste would be an instruction nobody can follow.
                        let wall_wanted = pin_diameter / 2.0 + PIN_WALL_MM;
                        let wall = pins.iter().map(|p| pin_wall(*p, &corners, size)).fold(f64::INFINITY, f64::min);
                        if wall >= wall_wanted - 1e-9 {
                            out.push(format!(
                                "drop the blank's own two holes onto the pins in {} and {}: it lands mirrored about {} — the pins stay in their holes and the blank's edges swap sides",
                                pin_words(a),
                                pin_words(b),
                                fold.through_words()
                            ));
                            // The same sentence the plan's advice uses, from the same numbers the
                            // sheet's own `Zero` line prints.
                            // Words from the numbers the page's own `Zero` line prints — computed
                            // here from the one derivation (`zero_corner`), never by asking
                            // `zero_on_plate`, which would walk back into this function.
                            let a_zero = zero_corner(job, 0, clamped);
                            let b_zero = zero_corner(job, index, at);
                            out.push(zero_words_at(&job.origin.label, a_zero, b_zero, true));
                        } else {
                            out.push(format!(
                                "{}/{} are not a registration on this blank — the nearer pin is {wall:.1} mm from its edge and a Ø{pin_diameter:.1} pin wants {wall_wanted:.2} mm — so do not drop the blank on them",
                                pin_words(a),
                                pin_words(b)
                            ));
                            out.push(format!(
                                "re-zero X0 Y0 BY HAND {} — the program's zero is the blank's corner, not the plate's — and touch Z0 on the new top face: nothing writes or checks that origin",
                                zero_corner_phrase(Some(&fold), &a_corners, &corners, zero_corner(job, index, at))
                            ));
                        }
                    } else {
                        out.push(format!(
                            "re-zero X0 Y0 BY HAND {} — the program's zero is the blank's corner, not the plate's — and touch Z0 on the new top face: nothing writes or checks that origin",
                            zero_corner_phrase(Some(&fold), &a_corners, &corners, zero_corner(job, index, at))
                        ));
                    }
                } else {
                    out.push(format!(
                        "clamp the blank with its centre at ({:.1}, {:.1}) mm from the plate's front-left corner",
                        at[0], at[1]
                    ));
                }
                out
            },
        });
    }
    out
}

#[cfg(test)]
#[path = "cam_flip_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests;

#[cfg(test)]
#[path = "cam_fold_words_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod fold_words_tests;

pub(crate) fn pin_axis_matches(a: [f64; 2], b: [f64; 2], mirrors_y: bool) -> bool {
    let along = usize::from(!mirrors_y);
    (a[along] - b[along]).abs() > 1e-6 && (a[1 - along] - b[1 - along]).abs() < 1e-6
}
#[test]
fn wave12_pin_axis_matches_machining_mirror() {
    assert!(pin_axis_matches([0., 0.], [2., 0.], true));
    assert!(!pin_axis_matches([0., 0.], [2., 0.], false));
    assert!(!pin_axis_matches([0., 0.], [2., 1.], true));
}
