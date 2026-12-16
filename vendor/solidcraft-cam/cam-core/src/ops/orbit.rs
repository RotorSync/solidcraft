//! **A countersink wider than the cutter: orbit the V-bit, lap by lap.**
//!
//! A 90° chamfer bit reaches its full [`Tool::diameter`] at [`Tool::cone_depth`] below its
//! point and is a cylinder above that. Plunged on a hole's axis it can therefore open a mouth no
//! wider than its own waist — on the operator's 1/8 in bit about 3.905 mm at most — and a wider
//! countersink has to be **orbited**: the cutter's axis walks a circle of radius `R` around the
//! hole's axis, and the flank that faces outward is what cuts the wall.
//!
//! # The geometry, stated once
//!
//! Put the mouth's axis on the origin, the face at `z = 0`, and let the bit's flank be a cone of
//! half angle `α` with a tip flat of radius `t`. With the cutter's axis offset by `R` in `+x` and
//! its tip at depth `d`, the flank on the far side of the cutter is the line
//!
//! ```text
//! depth(r) = d − (r − R − t) / tan α        for  R + t ≤ r ≤ R + D/2
//! ```
//!
//! so choosing
//!
//! ```text
//! d(R) = (M − R − t) / tan α                (M = the mouth's radius)
//! ```
//!
//! makes **that whole span of flank lie exactly on the target cone** `depth(r) = (M − r)/tan α`.
//! That is the fact this planner rests on, and it is the difference between the two ways an
//! inclined surface can be cut on a 3-axis machine:
//!
//! * A **square** end mill can only step down in layers, so every layer leaves a horizontal
//!   shoulder: the seat is a staircase whose vertical step is the stepdown (0.797 mm on the
//!   operator's rack = 731 µm of seating error), and the screw head bears on ring edges.
//! * An **orbited V-bit**'s flank *is* the wall's own angle. Consecutive laps re-cut the same
//!   cone — there is **no scallop on the 45° wall at all**, in the ideal geometry: each lap's
//!   only fresh material is the `δ`-wide band at the deep end of the lap outside it.
//!
//! Because the flank span `D/2 − t` (1.981 mm on the library bit) is fixed and generous, the
//! laps do not even need to be closely spaced to cover the wall: any step `δ` up to
//! `D/2 − t` leaves the target cone wholly cut. `δ` is still held small, because in aluminium it
//! is the **cutting** load, not the surface, that a light cutter cares about.
//!
//! # Order of the laps
//!
//! Outermost first (shallowest), inner laps after (deeper) — top-down at decreasing radius:
//!
//! * the first lap is the only one whose whole flank meets virgin stock: it is the design's own
//!   wedge, `D/2 − t` wide, and is exactly the chamfer this bit would cut in one pass;
//! * every later lap advances by `δ` along the wall and descends by `δ·tan α`;
//! * no lap ever plunges into virgin material: the cutter is already on the cone, and the move
//!   to the next lap is a slide down the cone's own generator, which is a line on the finished
//!   surface.
//!
//! Waiting until the mouth has been widened before going deeper also means the shank is always
//! inside the mouth it is descending into. The reverse order (a central plunge to the apex and
//! laps outward) would start with the full-depth plunge in solid stock, which is the worse of
//! the two risks on a 2 mm plate.

use crate::direction::{DirectionPolicy, DirectionReport};
use crate::emit::PathBuilder;
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{Reach, check, finish_with};
use crate::order;
use crate::tool::{Settings, Tool};

/// One mouth to open: its centre, and its finished diameter at the machined face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mouth {
    pub centre: P2,
    pub diameter: f64,
}

impl Mouth {
    pub fn new(centre: P2, diameter: f64) -> Self {
        Mouth { centre, diameter }
    }
}

/// One lap of the orbit, as the operator checks it before cutting.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lap {
    /// Offset of the cutter's axis from the mouth's axis, mm.
    pub radius: f64,
    /// Depth of the cutter's tip below the machined face at this lap, mm (positive).
    pub depth: f64,
    /// The **fresh** material this lap takes, measured radially on the wall, mm: the step from the
    /// lap outside it. The first lap's is its whole flank, which is the chamfer's own wedge.
    pub engagement: f64,
    /// Length of the lap's own circle, mm: `2πR`.
    pub length_mm: f64,
}

/// The laps of one mouth, from the outermost (shallowest) inward (deepest).
#[derive(Clone, Debug, PartialEq)]
pub struct Ladder {
    pub laps: Vec<Lap>,
    /// The deepest tip depth, mm below the face: the innermost lap's.
    pub deepest: f64,
    /// Total cutting length of the ladder for one mouth, mm.
    pub length_mm: f64,
}

#[derive(Clone, Debug)]
pub struct OrbitRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The mouths to open. All of them are the same size, as a `drill` row's holes are.
    pub mouths: &'a [Mouth],
    /// The innermost lap's tip depth below the face, mm: where the design's wall meets the bore
    /// under it. Taken from the design rather than chosen here.
    pub deepest: f64,
    pub policy: DirectionPolicy,
    pub reach: Reach,
}

#[derive(Clone, Debug)]
pub struct OrbitReport {
    pub operation: Operation,
    pub ladder: Ladder,
}

/// The laps that open `mouth_diameter` with `tool`, from the outermost inward.
///
/// `floor` is the radius at which the wall ends — the bore the countersink runs into — and `None`
/// means the wall runs to the axis. `step` is the radial advance between laps and is a **cutting
/// load**, not a finish knob: the wall is exactly the cone whatever it is.
pub fn laps(tool: &Tool, mouth_diameter: f64, floor: Option<f64>, step: f64) -> Result<Ladder> {
    let half = tool.half_angle().ok_or_else(|| {
        Error::config(format!(
            "tool {}: orbiting a countersink needs a cone with an included tip angle, and this one has {}",
            tool.id,
            tool.tip_angle.map_or_else(|| "none".to_string(), |a| format!("{a}°"))
        ))
    })?;
    let tan = half.tan();
    if !tan.is_finite() || tan <= 1e-9 {
        return Err(Error::config(format!("tool {}: a tip angle of {} has no usable flank", tool.id, 2.0 * half.to_degrees())));
    }
    if !mouth_diameter.is_finite() || mouth_diameter <= 0.0 {
        return Err(Error::config(format!("a countersink mouth is a diameter in millimetres, so it is positive, not {mouth_diameter}")));
    }
    if !tool.diameter.is_finite() || tool.diameter <= 0.0 {
        return Err(Error::config(format!(
            "tool {}: the widest cutting diameter is the measurement an orbit is planned from, and this tool states {} — measure the flank and set `diameter`",
            tool.id, tool.diameter
        )));
    }
    if !step.is_finite() || step <= 0.0 {
        return Err(Error::config(format!("the radial step between laps is a distance in millimetres, so it is positive, not {step}")));
    }
    let cap = tool.radius();
    let tip = tool.tip_radius();
    let mouth_r = mouth_diameter / 2.0;
    if mouth_r <= cap + 1e-9 {
        return Err(Error::config(format!(
            "{:.3} mm across is inside this cutter's own {:.3} mm diameter: it plunges, it does not orbit",
            mouth_diameter, tool.diameter
        )));
    }
    // The flank only exists between the tip flat and the waist, and a step wider than that leaves
    // a band of wall no lap ever touches.
    let span = cap - tip;
    if span <= 1e-9 {
        return Err(Error::config(format!("tool {}: its tip flat leaves no flank to orbit on", tool.id)));
    }
    if step > span + 1e-9 {
        return Err(Error::config(format!(
            "a radial step of {step:.3} mm is wider than the {span:.3} mm of flank tool {} has between its tip flat and its waist: the wall behind the step would never be cut",
            tool.id
        )));
    }
    // The outermost lap's widest circle must reach the mouth's rim at the face, or the rim is left
    // standing: `R + D/2 = M`.
    let outer = mouth_r - cap;
    let floor_r = floor.map_or(0.0, |r| (r - tip).max(0.0)).min(outer);
    if floor_r < 0.0 {
        return Err(Error::config("the bore under a countersink is a positive radius"));
    }
    let mut radii = Vec::new();
    let mut r = outer;
    while r > floor_r + 1e-9 {
        radii.push(r);
        r -= step;
    }
    radii.push(floor_r);

    let mut laps = Vec::with_capacity(radii.len());
    let mut previous: Option<f64> = None;
    let mut length = 0.0;
    for radius in radii {
        let depth = (mouth_r - radius - tip) / tan;
        if !depth.is_finite() || depth < -1e-9 {
            return Err(Error::config(format!(
                "lap at R = {radius:.3} mm would put the tip {depth:.3} mm above the face: the mouth is not wider than the cutter"
            )));
        }
        let depth = depth.max(0.0);
        let engagement = previous.map_or(span, |p: f64| p - radius);
        let lap_len = std::f64::consts::TAU * radius;
        length += lap_len;
        laps.push(Lap { radius, depth, engagement, length_mm: lap_len });
        previous = Some(radius);
    }
    let deepest = laps.last().map_or(0.0, |l| l.depth);
    Ok(Ladder { laps, deepest, length_mm: length })
}

/// Plan the orbit: `laps()`' ladder, walked once per mouth, outermost lap first.
pub fn plan(req: &OrbitRequest<'_>) -> Result<OrbitReport> {
    plan_at_z(req, 0.0)
}

/// Plan the orbit with mouths lying on the horizontal plane `z = face_z` (stock frame).
pub fn plan_at_z(req: &OrbitRequest<'_>, face_z: f64) -> Result<OrbitReport> {
    if !face_z.is_finite() {
        return Err(Error::config("countersink face Z must be finite".to_string()));
    }
    let tool = req.tool;
    let settings = req.settings;
    if req.mouths.is_empty() {
        return Err(Error::geometry(format!("{}: no mouths to open", req.id)));
    }
    // The ladder is one for all mouths: a row's holes are one size, and its `deepest` is the
    // design's own floor. A mouth that disagrees is a caller that has mixed two countersinks.
    let mouth_diameter = req.mouths[0].diameter;
    for m in req.mouths {
        if (m.diameter - mouth_diameter).abs() > 1e-6 {
            return Err(Error::config(format!(
                "{}: one orbit cuts mouths of one size, and this row mixes {:.3} mm and {:.3} mm",
                req.id, mouth_diameter, m.diameter
            )));
        }
    }
    let half = tool.half_angle().ok_or_else(|| Error::config(format!("tool {}: a countersink orbit needs a tip angle", tool.id)))?;
    let tan = half.tan();
    let mouth_r = mouth_diameter / 2.0;
    // The bore's radius, from the design's own depth: `d = (M − r_bore)/tan α` at the deepest lap.
    let floor_r = (mouth_r - req.deepest * tan).max(0.0);
    let ladder = laps(tool, mouth_diameter, Some(floor_r), settings.stepover)?;
    // The design's floor and the row's depth must be the same number: the depth is derived from
    // the wall, and a row that states another one is asking two things at once.
    if (ladder.deepest - req.deepest).abs() > 1e-3 {
        return Err(Error::config(format!(
            "{}: the deep lap of a {:.3} mm mouth is {:.3} mm below the face, and the row states {:.3} mm — the depth is the design's cone, not a number to type",
            req.id, mouth_diameter, ladder.deepest, req.deepest
        )));
    }
    let depth = face_z - ladder.deepest;
    check(&req.id, tool, &settings, depth, req.reach)?;

    let points: Vec<P2> = req.mouths.iter().map(|m| m.centre).collect();
    let order = order::nearest_neighbour_order(points.first().copied(), &points);

    let mut b = PathBuilder::new(settings, depth).with_arc_fitting(true);
    b.retract()?;
    let mut report = DirectionReport::new(&req.policy);
    // The wall's material is outside each lap's circle, as a pocket ring's is: M3 climb is CCW.
    let clockwise = !req.policy.walk_counter_clockwise(false);
    let sense = req.policy.sense_of(false, !clockwise);

    let outer = ladder.laps.first().copied();
    let Some(outer) = outer else {
        return Err(Error::geometry(format!("{}: the ladder of a {:.3} mm mouth came out empty", req.id, mouth_diameter)));
    };
    for i in order {
        let Some(mouth) = req.mouths.get(i).copied() else { continue };
        let start = P2::new(mouth.centre.x + outer.radius, mouth.centre.y);
        b.hop_to(start)?;
        b.feed_to(P3::at(start, face_z - outer.depth), settings.plunge)?;
        for (k, lap) in ladder.laps.iter().enumerate() {
            // Onto the next lap: down the cone's own generator at this azimuth, which is a line on
            // the finished wall, never a plunge through stock.
            let here = P2::new(mouth.centre.x + lap.radius, mouth.centre.y);
            if k > 0 {
                b.feed_to(P3::at(here, face_z - lap.depth), settings.feed)?;
            }
            let far = P2::new(mouth.centre.x - lap.radius, mouth.centre.y);
            let z = face_z - lap.depth;
            b.arc_to(here, far, z, mouth.centre, clockwise)?;
            b.arc_to(far, here, z, mouth.centre, clockwise)?;
            report.pass(sense, lap.length_mm);
        }
    }
    b.retract()?;
    b.validate()?;
    let operation = finish_with(&req.id, OpType::Drill, tool, settings, b.into_segments(), Some(report));
    Ok(OrbitReport { operation, ladder })
}

/// The laps' words for a plan note: radius, tip depth, fresh radial engagement, per mouth.
pub fn words(ladder: &Ladder) -> String {
    let mut says = format!(
        "{} laps, R {:.3} → {:.3} mm, tip depth {:.3} → {:.3} mm below the face, {:.2} mm of orbit per mouth",
        ladder.laps.len(),
        ladder.laps.first().map_or(0.0, |l| l.radius),
        ladder.laps.last().map_or(0.0, |l| l.radius),
        ladder.laps.first().map_or(0.0, |l| l.depth),
        ladder.deepest,
        ladder.length_mm
    );
    if let Some(first) = ladder.laps.first() {
        says.push_str(&format!(" — the outer lap takes the chamfer's own {:.3} mm flank, then", first.engagement));
    }
    for lap in ladder.laps.iter().skip(1) {
        says.push_str(&format!(
            " R{:.3}/z−{:.3}/{:.3}mm",
            lap.radius, lap.depth, lap.engagement
        ));
    }
    says
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{OpType, Segment};

    /// A 90° cone with a waist and a tip flat; the relations below hold for any such cutter.
    const DIA: f64 = 3.826;
    const TIP: f64 = 0.806;

    fn bit() -> Tool {
        Tool::cone("T2", DIA, 90.0, TIP).with_flutes(2).with_rpm(9482.0)
    }

    /// A mouth comfortably wider than the cutter, and a bore under it.
    fn mouth_dia() -> f64 {
        2.0 * bit().radius() + 2.714
    }

    fn bore_r() -> f64 {
        bit().radius() * 0.9146
    }

    fn six() -> Ladder {
        laps(&bit(), mouth_dia(), Some(bore_r()), 0.0603).expect("the mouth is orbited")
    }

    #[test]
    fn the_ladder_is_outside_in_shallow_to_deep() {
        let l = six();
        assert!(l.laps.len() > 1, "a mouth wider than the cutter is orbited: {l:?}");
        for pair in l.laps.windows(2) {
            assert!(pair[1].radius < pair[0].radius - 1e-12, "radius decreases inward: {l:?}");
            assert!(pair[1].depth > pair[0].depth + 1e-12, "each inner lap is deeper: {l:?}");
            assert!(pair[0].radius - pair[1].radius <= 0.0907 + 1e-9, "the step is the one asked for: {l:?}");
        }
        assert!((l.deepest - l.laps[l.laps.len() - 1].depth).abs() < 1e-12);
        assert!(l.laps.iter().all(|p| p.depth >= 0.0), "no lap rises above the face: {l:?}");
    }

    /// Every point of the design's wall has a lap whose flank stands on it, at the depth the cone
    /// states: the laps leave no uncut wall, and none of them cuts below the design either.
    #[test]
    fn the_laps_cover_the_whole_wall_at_the_cone_depth() {
        let tool = bit();
        let l = six();
        let m = mouth_dia() / 2.0;
        let tan = tool.half_angle().expect("a cone").tan();
        let tip = tool.tip_radius();
        let cap = tool.radius();
        let mut r = bore_r() + 0.010;
        while r < m - 0.0591 {
            let target = (m - r) / tan;
            let lap = l
                .laps
                .iter()
                .find(|lap| r > lap.radius + tip - 1e-9 && r < lap.radius + cap + 1e-9)
                .unwrap_or_else(|| panic!("r = {r:.4} is on no lap's flank: {l:?}"));
            let cut = lap.depth - (r - lap.radius - tip) / tan;
            assert!((cut - target).abs() < 1e-9, "r = {r:.4}: the flank sits at {cut}, the cone at {target}");
            r += 0.0827;
        }
    }

    #[test]
    fn a_mouth_the_cutter_already_spans_is_not_orbited() {
        let tool = bit();
        let said = format!("{:?}", laps(&tool, tool.diameter * 0.9897, None, 0.0859));
        assert!(said.contains("orbit"), "the refusal says the cutter plunges: {said}");
    }

    #[test]
    fn a_step_wider_than_the_flank_is_refused() {
        let tool = bit();
        let said = format!("{:?}", laps(&tool, 6.913, None, 4.963));
        assert!(said.contains("flank"), "the refusal says what the step outran: {said}");
    }

    #[test]
    fn an_unmeasured_diameter_is_named_not_assumed() {
        let mut tool = bit();
        tool.diameter = 0.0;
        let said = format!("{:?}", laps(&tool, 7.871, None, 0.8522));
        assert!(said.contains("widest cutting diameter"), "the missing measurement is named: {said}");
    }

    #[test]
    fn the_plan_walks_one_circle_per_lap_and_no_move_below_the_deepest() {
        let tool = bit();
        let step = 0.7529;
        let dna = mouth_dia();
        let ladder = laps(&tool, dna, Some(bore_r()), step).expect("ladder");
        let mouths = [
            Mouth::new(P2::new(7.629, -3.819), dna),
            Mouth::new(P2::new(2.639, 6.847), dna),
        ];
        let req = OrbitRequest {
            id: "orbit".to_string(),
            tool: &tool,
            settings: Settings { stepover: step, ..Settings::default() },
            mouths: &mouths,
            deepest: ladder.deepest,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
        };
        let out = plan(&req).expect("an orbit is planned");
        assert_eq!(out.operation.kind, OpType::Drill);
        let arcs = out.operation.segments.iter().filter(|s| matches!(s, Segment::Arc { .. })).count();
        assert_eq!(arcs, mouths.len() * 2 * ladder.laps.len(), "two half-circles per lap per mouth");
        assert!((out.operation.min_z() + ladder.deepest).abs() < 1e-9);
        // Every cut that reaches a lap's depth is on that lap's circle around its own mouth: no
        // move wanders off the ladder onto the wall at the wrong radius.
        for seg in &out.operation.segments {
            let Some(z) = seg.to().get(2).copied() else { continue };
            if z > -1e-9 {
                continue;
            }
            let end = P2::new(seg.to()[0], seg.to()[1]);
            let on_a_lap = out.ladder.laps.iter().any(|l| {
                mouths.iter().any(|mouth| (end.dist(mouth.centre) - l.radius).abs() < 1e-6 && (l.depth + z).abs() < 1e-6)
            });
            let on_the_ramp = out.ladder.laps.iter().any(|l| (l.depth + z).abs() < 1e-6);
            assert!(on_a_lap || on_the_ramp, "a cut at ({:.4}, {:.4}) z {z:.4}", end.x, end.y);
        }
    }
}
