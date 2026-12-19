//! Climb or conventional: which way a pass travels against the cutter's rotation.
//!
//! In 2.5D milling the direction a closed pass is walked is not cosmetic. With the spindle
//! turning `M3` — clockwise seen from the spindle, looking down at the work — a pass whose
//! material sits on the **right** of the travel cuts each tooth from thick chip to thin: climb
//! milling. Walk the same loop the other way and the material is on the left, the tooth starts
//! on a polished surface and rubs its way in: conventional.
//!
//! That is why the two halves of a part want opposite windings. An **outside** profile keeps
//! its material *inside* the loop, so climbing it means walking the loop clockwise;
//! a **pocket** ring keeps its material *outside* the loop, so climbing it means walking the
//! same loop counter-clockwise. A planner that just emits "the loop, in the order Clipper made it"
//! therefore picks climb for one feature and conventional for the other, whether or not anyone
//! chose it.
//!
//! The rule this module implements, in one line:
//!
//! > **climb = the material is on the right of the travel when the spindle turns `M3`;
//! > with `M4` it is on the left.**
//!
//! Everything else — which loops to reverse, what to report, and when the geometry makes the
//! requested mode impossible — follows from that plus the loop's own nesting depth
//! ([`crate::region::Region::depths`]), which says whether the material being finished is
//! inside or outside the loop.

use serde::{Deserialize, Serialize};

use crate::geom::{polygon_signed_area, P2};

/// Which way the spindle turns, as the program commands it.
///
/// `M3` is clockwise seen from the spindle looking down at the work — the direction of every
/// right-hand cutter in a vertical mill. `M4` is the other way, which is what a left-hand
/// cutter (or a machine whose spindle is wired backwards) runs at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum SpindleRotation {
    /// `M3`, clockwise seen from the spindle. The default, and what every program this
    /// planner posted before a rotation existed runs at.
    #[default]
    Clockwise,
    /// `M4`, counter-clockwise seen from the spindle.
    CounterClockwise,
}

impl SpindleRotation {
    /// The `M` word the post writes.
    pub fn m_code(self) -> &'static str {
        match self {
            SpindleRotation::Clockwise => "M3",
            SpindleRotation::CounterClockwise => "M4",
        }
    }

    /// Read an `M3`/`M4` word, or the words an operator would use.
    pub fn from_word(text: &str) -> Option<Self> {
        match text.trim().to_ascii_lowercase().as_str() {
            "m3" | "3" | "cw" | "clockwise" => Some(SpindleRotation::Clockwise),
            "m4" | "4" | "ccw" | "counterclockwise" | "counter-clockwise" => {
                Some(SpindleRotation::CounterClockwise)
            }
            _ => None,
        }
    }
}

/// What the operator asked each pass to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum CutMode {
    /// The tooth enters on a full chip and leaves on nothing. The default for finishing,
    /// because it is the direction that leaves the better wall.
    #[default]
    Climb,
    /// The tooth starts on the finished surface and rubs in. Still the right answer on a
    /// machine with backlash, on some hard materials, and wherever the operator says so.
    Conventional,
}

impl CutMode {
    pub fn as_str(self) -> &'static str {
        match self {
            CutMode::Climb => "climb",
            CutMode::Conventional => "conventional",
        }
    }

    pub fn from_word(text: &str) -> Option<Self> {
        match text.trim().to_ascii_lowercase().as_str() {
            "climb" | "down" => Some(CutMode::Climb),
            "conventional" | "up" => Some(CutMode::Conventional),
            _ => None,
        }
    }

    /// The other one. Used where the geometry forces the opposite of what was asked.
    pub fn flip(self) -> CutMode {
        match self {
            CutMode::Climb => CutMode::Conventional,
            CutMode::Conventional => CutMode::Climb,
        }
    }
}

/// Which side of the travel the material being finished lies on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialSide {
    Left,
    Right,
}

/// What one pass actually is, as opposed to what was asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CutSense {
    Climb,
    Conventional,
    /// Part of the pass is climb and part is not: geometry, not a choice.
    Mixed,
}

impl CutSense {
    pub fn as_str(self) -> &'static str {
        match self {
            CutSense::Climb => "climb",
            CutSense::Conventional => "conventional",
            CutSense::Mixed => "mixed",
        }
    }
}

/// The pair the planner carries: how the spindle turns, and what was asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DirectionPolicy {
    pub rotation: SpindleRotation,
    pub mode: CutMode,
}

impl Default for DirectionPolicy {
    /// `M3`, climb: the direction and the default the hand-written program had when it was
    /// right, and the one that leaves the better wall on a finishing pass.
    fn default() -> Self {
        DirectionPolicy {
            rotation: SpindleRotation::Clockwise,
            mode: CutMode::Climb,
        }
    }
}

impl DirectionPolicy {
    pub fn new(rotation: SpindleRotation, mode: CutMode) -> Self {
        DirectionPolicy { rotation, mode }
    }

    /// Which side of the travel the material has to be on for the requested cut.
    pub fn material_side(&self) -> MaterialSide {
        match (self.rotation, self.mode) {
            // Seen from above (+Z), an M3 (CW) cutter sweeps front -> right -> back: when the
            // workpiece sits on the RIGHT of travel, each tooth enters the uncut stock at the
            // front at full chip thickness and exits thin along the finished wall on the right
            // (climb / down milling; standard G41 + M3 = climb). That makes outside bosses CW
            // and inside pockets/bores CCW for M3 climb.
            (SpindleRotation::Clockwise, CutMode::Climb) => MaterialSide::Right,
            (SpindleRotation::Clockwise, CutMode::Conventional) => MaterialSide::Left,
            (SpindleRotation::CounterClockwise, CutMode::Climb) => MaterialSide::Left,
            (SpindleRotation::CounterClockwise, CutMode::Conventional) => MaterialSide::Right,
        }
    }

    /// How a pass walked in this direction would be cut, given where its material is.
    pub fn sense_of(&self, material_inside: bool, counter_clockwise: bool) -> CutSense {
        // Walking counter-clockwise keeps a loop's interior on the left; clockwise keeps it on
        // the right. With `material_inside` that says which side the material is on.
        let interior_side = if counter_clockwise { MaterialSide::Left } else { MaterialSide::Right };
        let material = if material_inside {
            interior_side
        } else {
            match interior_side {
                MaterialSide::Left => MaterialSide::Right,
                MaterialSide::Right => MaterialSide::Left,
            }
        };
        if material == self.material_side() {
            match self.mode {
                CutMode::Climb => CutSense::Climb,
                CutMode::Conventional => CutSense::Conventional,
            }
        } else {
            match self.mode {
                CutMode::Climb => CutSense::Conventional,
                CutMode::Conventional => CutSense::Climb,
            }
        }
    }

    /// Whether a loop that encircles material (`material_inside`) must be walked
    /// counter-clockwise to cut in the requested mode.
    pub fn walk_counter_clockwise(&self, material_inside: bool) -> bool {
        let wants_material_left = self.material_side() == MaterialSide::Left;
        // CCW puts the interior on the left, so material is on the left exactly when the
        // interior holds it.
        material_inside == wants_material_left
    }

    /// Walk `points` the way the policy wants them walked: reversed when the loop as given
        /// runs the other way round.
        ///
        /// The loop starts from the same point either way. Reversing a closed ring is a direction,
        /// not a change of where the pass begins — keeping the start pins the entry (and every tab,
        /// whose position is measured along the loop from its start) to the same place, so the only
        /// thing that moves in the posted program is which way round the cutter goes.
        pub fn orient(&self, points: &[P2], material_inside: bool) -> Vec<P2> {
            if points.len() < 3 {
                return points.to_vec();
            }
            let ccw = polygon_signed_area(points) > 0.0;
            if ccw == self.walk_counter_clockwise(material_inside) {
                return points.to_vec();
            }
            let mut out = points.to_vec();
            out.reverse();
            if let Some(j) = out.iter().position(|p| *p == points[0]) {
                out.rotate_left(j);
            }
            out
        }
}

/// A span of a pass where the geometry overrules the requested direction.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ForcedPass {
    /// Which pass of the operation, counting from 1 in the order the cutter runs them.
    pub pass: u32,
    /// Start of the forced span along the pass, mm of travel from where it begins.
    pub from_mm: f64,
    /// End of the forced span, mm.
    pub to_mm: f64,
    /// Why, in the operator's words — the numbers that force it, not a policy statement.
    pub why: String,
}

/// What one operation's passes turned out to be, and why where it was not what was asked.
///
/// Carried on the [`crate::model::Operation`] so the setup sheet, the viewport and anything
/// reading `toolpath.json` see the same answer the cutter does.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DirectionReport {
    /// The `M` word the program commands, `M3` or `M4`.
    pub spindle: SpindleRotation,
    /// What the operator (or the default) asked the passes to do.
    pub requested: CutMode,
    /// What they are: `climb`, `conventional`, or `mixed` where geometry overrules.
    pub sense: CutSense,
    /// Passes classified.
    pub passes: u32,
    pub climb_passes: u32,
    pub conventional_passes: u32,
    pub mixed_passes: u32,
    /// Cutting length of each kind, mm.
    pub climb_mm: f64,
    pub conventional_mm: f64,
    pub mixed_mm: f64,
    /// The spans where the geometry forced something other than what was asked, each with
    /// the number that forces it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub forced: Vec<ForcedPass>,
    /// Runtime provenance only. Cut ordinals ignore rapid rerouting.
    #[serde(skip)]
    pub non_wall_cuts: Vec<usize>,
}

impl DirectionReport {
    pub fn new(policy: &DirectionPolicy) -> Self {
        DirectionReport {
            spindle: policy.rotation,
            requested: policy.mode,
            sense: match policy.mode {
                CutMode::Climb => CutSense::Climb,
                CutMode::Conventional => CutSense::Conventional,
            },
            passes: 0,
            climb_passes: 0,
            conventional_passes: 0,
            mixed_passes: 0,
            climb_mm: 0.0,
            conventional_mm: 0.0,
            mixed_mm: 0.0,
            forced: Vec::new(),
            non_wall_cuts: Vec::new(),
        }
    }

    /// Fold another report into this one.
    ///
    /// A pass split into levels or rows is still one operation on the sheet, so the counts add and
    /// the sense is settled again over the total: three climb levels and one level the geometry
    /// forced is one `mixed` operation, exactly as four passes in one list would be. Used by the
    /// planners that compose a single operation out of several ([`crate::ops::rough3d`]).
    pub fn absorb(&mut self, other: &DirectionReport) {
        self.passes += other.passes;
        self.climb_passes += other.climb_passes;
        self.conventional_passes += other.conventional_passes;
        self.mixed_passes += other.mixed_passes;
        self.climb_mm += other.climb_mm;
        self.conventional_mm += other.conventional_mm;
        self.mixed_mm += other.mixed_mm;
        self.forced.extend(other.forced.iter().cloned());
        self.settle();
    }

    /// Record one pass and its cutting length.
    pub fn pass(&mut self, sense: CutSense, mm: f64) {
        self.passes += 1;
        match sense {
            CutSense::Climb => {
                self.climb_passes += 1;
                self.climb_mm += mm;
            }
            CutSense::Conventional => {
                self.conventional_passes += 1;
                self.conventional_mm += mm;
            }
            CutSense::Mixed => {
                self.mixed_passes += 1;
                self.mixed_mm += mm;
            }
        }
        self.settle();
    }

    /// Record a span the geometry forced.
    ///
    /// A forced span is what makes an operation `mixed`: the pass it belongs to still reports
    /// what it was asked to be, but the operation as a whole cannot be called `climb` when a
    /// stretch of it is not. Recording it settles the report here rather than relying on the
    /// caller to also pass [`CutSense::Mixed`], which is the mistake that would let a sheet say
    /// `climb` over a wall that was cut conventionally for part of its length.
    pub fn force(&mut self, pass: u32, from_mm: f64, to_mm: f64, why: impl Into<String>) {
        self.forced.push(ForcedPass {
            pass,
            from_mm,
            to_mm,
            why: why.into(),
        });
        self.settle();
    }

    fn settle(&mut self) {
        let some_climb = self.climb_passes > 0 || self.climb_mm > 1e-9;
        let some_conv = self.conventional_passes > 0 || self.conventional_mm > 1e-9;
        let forced = !self.forced.is_empty();
        // A mixed pass is mixed whoever else is in the report: an operation of nothing but
        // `mixed` passes is not `conventional`, which is the trap the first cut of this rule
        // fell into (facing is all mixed, and it was being reported as conventional).
        self.sense = if self.mixed_passes > 0 || forced || (some_climb && some_conv) {
            CutSense::Mixed
        } else if some_conv {
            CutSense::Conventional
        } else {
            CutSense::Climb
        };
    }

    /// `climb`, `conventional`, or `mixed (forced at <where>)`.
    pub fn label(&self) -> String {
        match self.sense {
            CutSense::Climb => "climb".to_string(),
            CutSense::Conventional => "conventional".to_string(),
            CutSense::Mixed => match self.forced.first() {
                Some(f) => format!("mixed (forced at {})", forced_place(f)),
                None => "mixed".to_string(),
            },
        }
    }

    /// The same thing with the spindle named, for a sheet line: `climb · M3`.
    pub fn line(&self) -> String {
        format!("{} · {}", self.label(), self.spindle.m_code())
    }

    /// Every forced span, one sentence each, for the notes under an operation.
    pub fn forced_notes(&self) -> Vec<String> {
        self.forced
            .iter()
            .map(|f| {
                if span_is_a_point(f) {
                    // Facing's zig-zag is forced on a whole pass, not at an offset along it, so
                    // there is no span to print: naming a 0.0–0.0 mm stretch would be noise.
                    format!("pass {}: {}", f.pass, f.why)
                } else {
                    format!("pass {} ({}): {}", f.pass, span_text(f.from_mm, f.to_mm), f.why)
                }
            })
            .collect()
    }
}

fn forced_place(f: &ForcedPass) -> String {
    if span_is_a_point(f) {
        format!("pass {}", f.pass)
    } else {
        format!("pass {}, {} mm", f.pass, span_text(f.from_mm, f.to_mm))
    }
}

/// A forced pass recorded without a span: the whole pass is forced, not a stretch of it.
fn span_is_a_point(f: &ForcedPass) -> bool {
    (f.to_mm - f.from_mm).abs() <= 1e-9
}

fn span_text(from: f64, to: f64) -> String {
    format!("{from:.1}–{to:.1}")
}

/// The length of a closed loop, mm.
pub fn loop_length(points: &[P2]) -> f64 {
    let n = points.len();
    if n < 2 {
        return 0.0;
    }
    let mut acc = 0.0;
    for i in 0..n {
        acc += points[i].dist(points[(i + 1) % n]);
    }
    acc
}

/// Where along a pass its material sits on both sides within the cutter's radius.
///
/// A pass that has material within one tool radius on **both** sides cuts two walls at once,
/// and only one of them can be climb: the other is conventional whichever way the pass runs.
/// That is the one way a single closed pass is genuinely `mixed`, and it is a property of the
/// slot's width against the cutter, not of the planner — which is why it is reported by the
/// span it happens on, with the numbers.
///
/// `is_material` answers "is this point solid?" in the operation's own frame. Sampling is
/// coarse on purpose (one probe every 4 mm of travel, up to 256 per loop): this decides a
/// sentence on a setup sheet, not the path.
pub fn both_sides_span(
    points: &[P2],
    is_material: &dyn Fn(P2) -> bool,
    reach: f64,
) -> Option<(f64, f64)> {
    if points.len() < 3 || reach <= 0.0 {
        return None;
    }
    let n = points.len();
    let step = 0.2_f64.min(reach / 4.0).max(0.05);
    let mut first: Option<f64> = None;
    let mut last: Option<f64> = None;
    let mut s = 0.0_f64;
    let mut probes = 0usize;
    for i in 0..n {
        let a = points.get(i).copied()?;
        let b = points.get((i + 1) % n).copied()?;
        let len = a.dist(b);
        if len > 1e-9 {
            let t = (b - a).unit();
            let normal = t.perp();
            let stride = 4.0;
            let mut at = 0.0;
            while at < len {
                let p = a.lerp(b, at / len);
                if probes < 256 && strip_is_material(p, normal, is_material, reach, step) {
                    first.get_or_insert(s + at);
                    last = Some(s + at);
                }
                probes += 1;
                at += stride;
            }
        }
        s += len;
    }
    match (first, last) {
        (Some(f), Some(l)) => Some((f, l)),
        _ => None,
    }
}

/// Whether there is material within `reach` on both sides of a point, along ±`normal`.
fn strip_is_material(
    p: P2,
    normal: P2,
    is_material: &dyn Fn(P2) -> bool,
    reach: f64,
    step: f64,
) -> bool {
    let side = |sign: f64| {
        let mut d = step;
        while d <= reach + 1e-9 {
            if is_material(p + normal * (sign * d)) {
                return true;
            }
            d += step;
        }
        false
    };
    side(1.0) && side(-1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Bounds;

    fn square(side: f64) -> Vec<P2> {
        Bounds::new(P2::new(-side / 2.0, -side / 2.0), P2::new(side / 2.0, side / 2.0)).rect_points()
    }

    #[test]
    fn m3_climbing_a_part_keeps_its_material_on_the_right() {
        // Outside profile: material is inside the loop. With M3 (CW spindle from +Z), climb
        // milling puts material on the RIGHT of travel (tooth enters thick at front, exits thin
        // at finished wall on right), so an outside profile runs clockwise (CW).
        let policy = DirectionPolicy::default();
        assert_eq!(policy.material_side(), MaterialSide::Right);
        assert!(!policy.walk_counter_clockwise(true), "outside climb on M3 runs CW");
        let loop_pts = square(40.0);
        let oriented = policy.orient(&loop_pts, true);
        assert!(polygon_signed_area(&oriented) < 0.0, "outside climb runs CW");
        assert_eq!(policy.sense_of(true, false), CutSense::Climb);
        assert_eq!(policy.sense_of(true, true), CutSense::Conventional);
    }

    #[test]
    fn m3_climbing_a_pocket_runs_counter_clockwise() {
        // Pocket ring: material is outside the loop. Walking CCW puts the outside material on
        // the RIGHT of travel, which is climb milling under M3.
        let policy = DirectionPolicy::default();
        assert!(policy.walk_counter_clockwise(false), "pocket climb on M3 runs CCW");
        let ring = square(30.0);
        let oriented = policy.orient(&ring, false);
        assert!(polygon_signed_area(&oriented) > 0.0, "pocket climb runs CCW");
        assert_eq!(policy.sense_of(false, true), CutSense::Climb);
        assert_eq!(policy.sense_of(false, false), CutSense::Conventional);
    }

    #[test]
    fn m4_turns_both_of_them_round() {
        let policy = DirectionPolicy::new(SpindleRotation::CounterClockwise, CutMode::Climb);
        assert_eq!(policy.material_side(), MaterialSide::Left);
        assert!(policy.walk_counter_clockwise(true), "outside climb on M4 runs CCW");
        assert!(!policy.walk_counter_clockwise(false), "pocket climb on M4 runs CW");
        assert_eq!(SpindleRotation::CounterClockwise.m_code(), "M4");
    }

    #[test]
    fn asking_for_conventional_flips_the_same_rule() {
        let policy = DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Conventional);
        assert_eq!(policy.material_side(), MaterialSide::Left);
        assert!(policy.walk_counter_clockwise(true), "outside conventional on M3 runs CCW");
        assert!(!policy.walk_counter_clockwise(false), "pocket conventional on M3 runs CW");
        assert_eq!(policy.sense_of(false, false), CutSense::Conventional);
    }

    #[test]
    fn a_report_says_mixed_only_when_it_is_and_names_where() {
        let mut r = DirectionReport::new(&DirectionPolicy::default());
        r.pass(CutSense::Climb, 100.0);
        r.pass(CutSense::Climb, 100.0);
        assert_eq_label(&r, "climb");
        // A forced span alone is enough: the operation cannot be called climb when part of it is
        // not, even though every pass was classified climb at the time it was recorded.
        r.force(3, 0.0, 12.5, "a 6.20 mm slot with a 6.00 mm cutter cuts both walls");
        assert_eq!(r.sense, CutSense::Mixed, "a forced span makes the operation mixed");
        assert!(r.label().starts_with("mixed (forced at pass 3, 0.0–12.5 mm)"), "{}", r.label());
        r.pass(CutSense::Mixed, 12.5);
        assert_eq!(r.sense, CutSense::Mixed);
        assert!(r.label().starts_with("mixed (forced at pass 3, 0.0–12.5 mm)"), "{}", r.label());
        assert!(r.forced_notes()[0].contains("6.20 mm slot"), "{:?}", r.forced_notes());

        // A whole pass the geometry forces (facing's zig-zag) has no span to print: the label
        // names the pass, and the note is the reason in its own words.
        let mut f = DirectionReport::new(&DirectionPolicy::default());
        f.pass(CutSense::Mixed, 80.0);
        // An operation of nothing but `mixed` passes is `mixed`, not `conventional`: this is the
        // report the facing raster makes, and getting it wrong is how a sheet came to say
        // `conventional` over a pass that was half of each.
        assert_eq!(f.sense, CutSense::Mixed, "{:?}", f);
        assert_eq!(f.label(), "mixed", "{}", f.label());
        f.force(2, 0.0, 0.0, "facing is a zig-zag raster");
        assert_eq!(f.label(), "mixed (forced at pass 2)", "{}", f.label());
        assert_eq!(f.forced_notes(), vec!["pass 2: facing is a zig-zag raster".to_string()]);

        let mut c = DirectionReport::new(&DirectionPolicy::new(SpindleRotation::Clockwise, CutMode::Conventional));
        c.pass(CutSense::Conventional, 40.0);
        assert_eq!(c.line(), "conventional · M3");
    }

    fn assert_eq_label(r: &DirectionReport, want: &str) {
        assert_eq!(r.label(), want);
    }

    #[test]
    fn a_pass_with_material_on_both_sides_is_found_by_its_span() {
        // A 4 mm-wide strip of air between two blocks of material, walked along its middle:
        // every point has material within 3 mm on both sides.
        let is_material = |p: P2| p.y.abs() > 2.0;
        let path: Vec<P2> = (0..=20).map(|i| P2::new(-20.0 + 2.0 * f64::from(i), 0.0)).collect();
        let span = both_sides_span(&path, &is_material, 3.0).expect("both sides");
        assert!(span.0 < 1.0, "{span:?}");
        assert!(span.1 > 38.0, "{span:?}");

        // In open air — material 40 mm away — there is nothing within reach of either side.
        assert!(both_sides_span(&path, &|_p: P2| false, 3.0).is_none());
    }
}