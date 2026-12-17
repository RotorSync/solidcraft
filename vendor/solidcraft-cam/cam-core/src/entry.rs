//! How the cutter gets into the material.
//!
//! A vertical plunge into aluminium is how you break a 3 mm end mill: the flanks have no
//! chip clearance and the tool rubs instead of cutting. Every pocket and face therefore
//! enters with a helix or a ramp, and a straight plunge only happens when the caller has
//! explicitly asked for it (or the material is soft enough that it does not matter).
//!
//! Feasibility is checked against geometry, not assumed: a helical entry has to fit a
//! circle inside the region with the cutter's own radius subtracted, and a ramp needs a
//! straight run long enough for the entry angle.

use serde::{Deserialize, Serialize};

use crate::emit::PathBuilder;
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::region::Region;

/// Default ramp angle, degrees. 2° is conservative for aluminium; 3-5° is common in
/// aluminium. The shallower the angle the longer the ramp, so it is bounded by geometry.
pub const DEFAULT_RAMP_ANGLE_DEG: f64 = 2.0;

/// Chord length used to approximate the helical spiral with G1 moves, mm.
const HELIX_CHORD_MM: f64 = 0.8;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum EntryMode {
    /// Pick helix, then ramp, then plunge if the material allows it.
    #[default]
    Auto,
    Helix,
    Ramp,
    /// Straight down at the plunge feed. Only when explicitly configured.
    Plunge,
}

impl EntryMode {
    pub fn as_str(self) -> &'static str {
        match self {
            EntryMode::Auto => "auto",
            EntryMode::Helix => "helix",
            EntryMode::Ramp => "ramp",
            EntryMode::Plunge => "plunge",
        }
    }
}

/// The entry that was chosen, and the numbers needed to cut it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EntryPlan {
    pub mode: EntryMode,
    pub point: P2,
    pub helix_radius: f64,
    pub helix_pitch: f64,
    /// Length of the ramp in XY, mm.
    pub ramp_length: f64,
    pub ramp_direction: P2,
    /// Distance from `point` to the nearest boundary of the region being entered.
    pub clearance: f64,
}

impl EntryPlan {
    /// The XY where the cutter sits when the entry begins. A helix starts on the spiral's
    /// left edge, everything else at the entry point itself.
    pub fn arrival(&self) -> P2 {
        match self.mode {
            EntryMode::Helix => self.point + P2::new(self.helix_radius, 0.0),
            _ => self.point,
        }
    }
}

pub struct EntryRequest<'a> {
    /// The area to be removed.
    pub region: &'a Region,
    /// Where the cutter's centre may go: `region` eroded by the tool radius plus stock.
    pub allowed: &'a Region,
    pub tool_radius: f64,
    pub stepdown: f64,
    pub ramp_angle_deg: f64,
    pub mode: EntryMode,
    /// Whether a straight plunge is acceptable for this material.
    pub allow_plunge: bool,
    /// The first ring the pocket will cut, used to aim a ramp at the material that is
    /// actually going to be removed next.
    pub towards: Option<P2>,
}

/// Seed a connected cutter-centre component, including its islands.
/// A requested plunge never overrides the adaptive material policy.
pub(crate) fn adaptive_seed(
    allowed: &Region,
    radius: f64,
    stepdown: f64,
    mode: EntryMode,
    angle: f64,
    allow_plunge: bool,
) -> Result<EntryPlan> {
    if !allow_plunge && mode == EntryMode::Plunge {
        return Err(Error::config(
            "adaptive plunge is not allowed in this material",
        ));
    }
    let (point, room) = allowed
        .max_inscribed_point()
        .ok_or_else(|| Error::geometry("no entry room"))?;
    // Supply the true wall clearance to the entry solver. The solver
    // checks each candidate circle and ramp against the original component.
    let half = room + radius;
    let delta = P2::new(half, half);
    let gauge = Region::rect(crate::geom::Bounds::new(point - delta, point + delta));
    let ep = plan(&EntryRequest {
        region: &gauge,
        allowed,
        tool_radius: radius,
        stepdown,
        ramp_angle_deg: angle,
        mode,
        allow_plunge,
        towards: None,
    })?;
    if !allowed.contains(ep.point)
        || (ep.mode == EntryMode::Ramp
            && !allowed.segment_inside(
                ep.point,
                ep.point + ep.ramp_direction * ep.ramp_length,
                0.01,
            ))
    {
        return Err(Error::geometry("entry crosses an island"));
    }
    Ok(ep)
}

/// Decide how to enter. Returns an error rather than silently plunging when nothing fits.
pub fn plan(req: &EntryRequest<'_>) -> Result<EntryPlan> {
    if !req.stepdown.is_finite() || req.stepdown < 0.001 {
        return Err(Error::config(format!(
            "entry stepdown must be finite and at least 0.001 mm, got {}",
            req.stepdown
        )));
    }
    let (point, clearance) = req.region.max_inscribed_point().ok_or_else(|| {
        Error::geometry("cant find an entry point: the region is empty".to_string())
    })?;

    let try_helix = matches!(
        req.mode,
        EntryMode::Auto | EntryMode::Helix
    );
    let try_ramp = matches!(req.mode, EntryMode::Auto | EntryMode::Ramp);

    if req.mode == EntryMode::Plunge {
        return Ok(EntryPlan {
            mode: EntryMode::Plunge,
            point,
            helix_radius: 0.0,
            helix_pitch: req.stepdown,
            ramp_length: 0.0,
            ramp_direction: P2::new(1.0, 0.0),
            clearance,
        });
    }

    if try_helix {
        // A comfortable circle first: the helix every program has always taken where the region
        // had room for one. Still bound the pitch by a safe helical ramp angle (`max(ramp_angle, 5°)`)
        // so a deep adaptive axial pass (e.g. 6 mm) winds down in multiple turns rather than
        // corkscrewing down at 35°+ in a single turn.
        if let Some(radius) = helix_radius_that_fits(req.allowed, point, clearance, req.tool_radius, req.tool_radius * COMFORTABLE_HELIX_TOOL_FRACTION) {
            let max_angle = req.ramp_angle_deg.max(5.0);
            let pitch = helix_pitch_for(radius, req.tool_radius, req.stepdown, max_angle);
            return Ok(EntryPlan {
                mode: EntryMode::Helix,
                point,
                helix_radius: radius,
                helix_pitch: pitch,
                ramp_length: 0.0,
                ramp_direction: P2::new(1.0, 0.0),
                clearance,
            });
        }
    }

    if try_ramp {
        // The angle is a preference, not a mandate. A 4 mm stepdown at 2 degrees needs a
        // 114 mm run, which no pocket that deep is wide enough to give; refusing to enter
        // at all would be worse than entering steeper. Steepen until the ramp fits the run
        // the pocket actually has -- a 30 degree ramp still slides the flute into the cut
        // instead of dropping straight down, which is the whole point of not plunging.
        let base = req.ramp_angle_deg.clamp(0.5, 45.0);
        for angle_deg in ramp_angles(base) {
            let angle = angle_deg.to_radians();
            let length = req.stepdown / angle.tan();
            if let Some(direction) = ramp_direction_that_fits(req.allowed, point, length, req.towards)
            {
                return Ok(EntryPlan {
                    mode: EntryMode::Ramp,
                    point,
                    helix_radius: 0.0,
                    helix_pitch: req.stepdown,
                    ramp_length: length,
                    ramp_direction: direction,
                    clearance,
                });
            }
        }
        if req.mode == EntryMode::Ramp {
            return Err(Error::geometry(format!(
                "a {:.2} mm stepdown does not fit as a ramp inside this pocket: even at 45 \
                 degrees it needs {:.2} mm of run, and the free run here is shorter",
                req.stepdown,
                req.stepdown / 45f64.to_radians().tan()
            )));
        }
    }

    // **Last resort before a plunge: a tight helix.** A hole a hair wider than the cutter gives
    // no run for a ramp and no room for a comfortable circle — a 2.5 mm hole for a 2 mm cutter
    // leaves 0.25 mm — and that is precisely the case a straight plunge is worst in: the cutter's
    // whole end is buried, the chips have nowhere to go, and the flutes rub. A circle of a tenth
    // of a millimetre, wound down at the caller's ramp angle (so its pitch is a few hundredths of
    // a millimetre a turn) is a real helical interpolation and a far better cut. It is offered
    // only here, after the comfortable entry and the ramp have both been refused, so no program
    // that had a proper entry changes.
    if try_helix {
        if let Some(radius) = helix_radius_that_fits(req.allowed, point, clearance, req.tool_radius, MIN_HELIX_RADIUS_MM) {
            let pitch = helix_pitch_for(radius, req.tool_radius, req.stepdown, req.ramp_angle_deg);
            return Ok(EntryPlan {
                mode: EntryMode::Helix,
                point,
                helix_radius: radius,
                helix_pitch: pitch,
                ramp_length: 0.0,
                ramp_direction: P2::new(1.0, 0.0),
                clearance,
            });
        }
        if req.mode == EntryMode::Helix {
            return Err(Error::geometry(format!(
                "a helical entry does not fit: the widest free circle at ({:.2}, {:.2}) is \
                 {:.2} mm of clearance for a {:.2} mm radius cutter, which leaves no circle \
                 of at least {:.2} mm radius to wind down around",
                point.x, point.y, clearance, req.tool_radius, MIN_HELIX_RADIUS_MM
            )));
        }
    }

    if req.allow_plunge {
        return Ok(EntryPlan {
            mode: EntryMode::Plunge,
            point,
            helix_radius: 0.0,
            helix_pitch: req.stepdown,
            ramp_length: 0.0,
            ramp_direction: P2::new(1.0, 0.0),
            clearance,
        });
    }

    Err(Error::geometry(format!(
        "no viable entry at ({:.2}, {:.2}): a helix needs {:.2} mm of clearance and a ramp \
         needs {:.2} mm of run, and a straight plunge is not allowed in this material",
        point.x,
        point.y,
        req.tool_radius,
        req.stepdown / req.ramp_angle_deg.max(0.5).to_radians().tan()
    )))
}

/// Ramp angles to try, in order: the requested one first, then steeper ones until one
/// leaves a run short enough to fit a real pocket.
fn ramp_angles(base: f64) -> Vec<f64> {
    let mut angles = vec![base];
    for steeper in [5.0, 10.0, 15.0, 22.5, 30.0, 45.0] {
        if steeper > base + 1e-9 {
            angles.push(steeper);
        }
    }
    angles
}

/// The circle radius below which a helix must **not** be driven at the stepdown's pitch,
/// as a fraction of the cutter radius.
///
/// A helix's descent angle is `atan(pitch / (tau * r))`, so at a fixed pitch a smaller circle
/// is a steeper one: at four tenths of the cutter radius the stepdown still descends gently,
/// and anything tighter winds the cutter down like a corkscrew — the rubbing cut the helix
/// exists to avoid. Below this radius the entry is still a helix, but its pitch is derived
/// from the caller's ramp angle instead of the stepdown ([`helix_pitch_for`]), which is what
/// lets a hole a hair wider than the cutter be entered on a spiral rather than stabbed.
const COMFORTABLE_HELIX_TOOL_FRACTION: f64 = 0.4;

/// Smallest helical circle that is worth cutting at all, mm.
///
/// A cutter that leaves less room than this for its own centre is rubbing the wall whatever
/// the entry, and a helix of a twentieth of a millimetre is a wobble, not a descent.
const MIN_HELIX_RADIUS_MM: f64 = 0.05;

/// Whisker of clearance kept between the helix's circle and the region's wall, mm.
const HELIX_WALL_MARGIN_MM: f64 = 0.02;

/// Smallest axial bite a turn may take, as a fraction of the cutter diameter, mm/mm.
///
/// The pitch derived from a ramp angle shrinks with the circle, and a helical entry that takes
/// a hundredth of a millimetre a turn is a program of thousands of moves around one hole. Two
/// percent of the diameter is the floor: a 2 mm cutter takes at least 0.04 mm a revolution,
/// which is still a fifth of what a plunge would bury it by.
const MIN_BITE_PER_DIAMETER: f64 = 0.02;

/// Largest helix radius whose circle stays inside `allowed` and is at least `floor` mm, if any.
fn helix_radius_that_fits(
    allowed: &Region,
    centre: P2,
    clearance: f64,
    tool_radius: f64,
    floor: f64,
) -> Option<f64> {
    // The cutter's own radius has to remain inside the region everywhere on the circle,
    // so the circle radius is bounded by clearance - tool_radius.
    let bound = (clearance - tool_radius - HELIX_WALL_MARGIN_MM).min(tool_radius * 0.75);
    let mut r = bound;
    for _ in 0..12 {
        if !r.is_finite() || r < floor || r < MIN_HELIX_RADIUS_MM {
            return None;
        }
        if circle_inside(allowed, centre, r) {
            return Some(r);
        }
        r /= 1.5;
    }
    None
}

/// How far a helix of `radius` may drop each revolution, mm.
///
/// A comfortable circle descends the stepdown it always did — every program planned before this
/// rule existed is unchanged. A circle tighter than that would turn the stepdown into a
/// corkscrew, so its pitch is the one the ramp angle implies (`tau · r · tan(angle)`), floored
/// so a tiny circle does not become a thousand-move spiral and capped by the stepdown it may
/// never exceed.
fn helix_pitch_for(radius: f64, tool_radius: f64, stepdown: f64, ramp_angle_deg: f64) -> f64 {
    let angle = ramp_angle_deg.clamp(0.5, 45.0).to_radians();
    let from_angle = std::f64::consts::TAU * radius * angle.tan();
    let floor = (2.0 * tool_radius * MIN_BITE_PER_DIAMETER).max(1e-3);
    from_angle.max(floor).min(stepdown)
}

/// The descent angle a helix of `radius` and `pitch` really runs at, degrees.
pub fn helix_angle_deg(radius: f64, pitch: f64) -> f64 {
    if radius <= 0.0 {
        return 90.0;
    }
    (pitch / (std::f64::consts::TAU * radius)).atan().to_degrees()
}

/// The wall a helix needs **on each side** of the cutter, mm: the smallest circle worth winding
/// down plus the margin kept between that circle and the wall.
///
/// One number for the whole build: the entry planner, the planner's catalogue of what a hole can
/// be bored with, and the sentence a refusal prints all read it, so they cannot drift apart.
pub const MIN_HELIX_ROOM_MM: f64 = MIN_HELIX_RADIUS_MM + HELIX_WALL_MARGIN_MM;

/// Whether a round hole of `hole` mm gives a `cutter` mm mill room to enter on a helix.
///
/// The same arithmetic [`plan`] uses — `(hole − cutter) / 2` of wall, less the margin a helix
/// keeps, has to be at least [`MIN_HELIX_RADIUS_MM`] — exported so a **plan's prose** and its
/// **path** cannot disagree about a hole. The planner's `can_bore` used to carry its own copy of
/// the old four-tenths-of-the-radius rule, which is how a plan came to say "too tight to helix"
/// about a 2.5 mm hole a 2 mm mill spirals down perfectly well.
pub fn helix_fits(hole: f64, cutter: f64) -> bool {
    let wall = (hole - cutter) / 2.0;
    wall >= MIN_HELIX_ROOM_MM - 1e-9
}

/// The widest cutter that can enter a `hole` mm hole on a helix, mm.
pub fn widest_boring(hole: f64) -> f64 {
    (hole - 2.0 * MIN_HELIX_ROOM_MM).max(0.0)
}

/// Sample a circle against a region.
pub fn circle_inside(region: &Region, centre: P2, radius: f64) -> bool {
    let n = ((std::f64::consts::TAU * radius) / 0.5).ceil().max(16.0);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = n as usize;
    for i in 0..n {
        #[allow(clippy::cast_precision_loss)]
        let a = std::f64::consts::TAU * (i as f64) / (n as f64);
        if !region.contains(centre + P2::polar(radius, a)) {
            return false;
        }
    }
    region.contains(centre)
}

/// Direction with the longest straight run inside `allowed`, if one is at least `length`.
fn ramp_direction_that_fits(
    allowed: &Region,
    from: P2,
    length: f64,
    towards: Option<P2>,
) -> Option<P2> {
    let preferred = towards.map(|t| (t - from).unit()).filter(|d| d.norm() > 0.0);
    let mut candidates: Vec<P2> = Vec::new();
    if let Some(d) = preferred {
        candidates.push(d);
        candidates.push(P2::new(d.y, -d.x));
        candidates.push(P2::new(-d.y, d.x));
        candidates.push(-d);
    }
    for i in 0..16 {
        #[allow(clippy::cast_precision_loss)]
        let a = std::f64::consts::TAU * (f64::from(i) / 16.0);
        candidates.push(P2::polar(1.0, a));
    }
    for dir in candidates {
        let run = free_run(allowed, from, dir, length * 2.0 + 1.0);
        if run >= length {
            return Some(dir);
        }
    }
    None
}

/// How far the segment from `p` along `dir` stays inside `region`, up to `max`.
pub fn free_run(region: &Region, p: P2, dir: P2, max: f64) -> f64 {
    let step = 0.1_f64;
    let mut d = 0.0;
    while d < max {
        d += step;
        if !region.contains(p + dir * d) {
            return (d - step).max(0.0);
        }
    }
    max
}

/// Effective `(actual_pitch_mm_per_rev, descending_turns)` shared by both [`helix`] motion
/// emission and [`EntryRecord::of`] so actual axial drop per revolution never exceeds small
/// stepdowns and always matches reported telemetry.
pub(crate) fn effective_helix_turns(helix_pitch: f64, drop: f64) -> (f64, f64) {
    let req_pitch = helix_pitch.max(0.001);
    if drop <= 1e-9 {
        return (req_pitch, 0.0);
    }
    let turns = (drop / req_pitch).ceil().max(1.0);
    (drop / turns, turns)
}

/// Cut a helical entry from `z_start` down to `z_depth`, then clean the floor with one
/// flat turn.
///
/// The helix is emitted as `G1` chords rather than arcs: a helix is a *spiral*, and the
/// contract's `arc` segment is a planar move. Claiming otherwise would hand the
/// post-processor a curve it cannot interpolate.
pub fn helix(
    b: &mut PathBuilder,
    plan: &EntryPlan,
    z_start: f64,
    z_depth: f64,
) -> Result<()> {
    let plunge = b.settings().plunge;
    let drop = z_start - z_depth;
    let r = plan.helix_radius;
    if r <= 0.0 {
        return Err(Error::invariant("helix entry with zero radius".to_string()));
    }
    // Arrive at the entry point at the starting height.
    b.feed_to(P3::at(plan.point + P2::new(r, 0.0), z_start), plunge)?;
    if drop <= 1e-9 {
        return Ok(());
    }
    let (_actual_pitch, turns) = effective_helix_turns(plan.helix_pitch, drop);
    if turns > 5000.0 {
        return Err(Error::geometry(format!(
            "helix entry requires {turns:.0} turns for a {drop:.3} mm drop at pitch {:.4} mm — \
             increase stepdown or ramp angle",
            plan.helix_pitch
        )));
    }
    let per_turn = ((std::f64::consts::TAU * r) / HELIX_CHORD_MM).ceil().max(8.0);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let per_turn = per_turn as usize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let total = ((turns * per_turn as f64).ceil() as usize).max(per_turn);
    for i in 1..=total {
        #[allow(clippy::cast_precision_loss)]
        let t = i as f64 / total as f64;
        let angle = std::f64::consts::TAU * (i as f64 / per_turn as f64);
        let z = z_start - drop * t;
        b.feed_to(P3::at(plan.point + P2::polar(r, angle), z), plunge)?;
    }
    // One flat turn at depth: the helix ends on a slope, the floor does not.
    for i in 0..=per_turn {
        #[allow(clippy::cast_precision_loss)]
        let angle = std::f64::consts::TAU * (i as f64 / per_turn as f64);
        b.feed_to(P3::at(plan.point + P2::polar(r, angle), z_depth), plunge)?;
    }
    Ok(())
}

/// Cut a linear ramp from `z_start` at the plan point down to `z_depth` along the chosen
/// direction, leaving the cutter ready to continue at `z_depth`.
pub fn ramp(b: &mut PathBuilder, plan: &EntryPlan, z_start: f64, z_depth: f64) -> Result<()> {
    let plunge = b.settings().plunge;
    let drop = z_start - z_depth;
    if plan.ramp_length <= 0.0 {
        return Err(Error::invariant("ramp entry with zero length".to_string()));
    }
    if drop <= 1e-9 {
        return Ok(());
    }
    b.feed_to(P3::at(plan.point, z_start), plunge)?;
    let steps = ((plan.ramp_length / 1.0).ceil() as usize).max(4);
    for i in 1..=steps {
        #[allow(clippy::cast_precision_loss)]
        let t = i as f64 / steps as f64;
        let p = plan.point + plan.ramp_direction * (plan.ramp_length * t);
        b.feed_to(P3::at(p, z_start - drop * t), plunge)?;
    }
    Ok(())
}

/// One descent as it was planned: the mode, the numbers the cutter takes, and **in words why
/// the other modes were not used**.
///
/// This is the answer to "why did this hole plunge?". A plan that only reports the mode it used
/// hides the decision: the operator cannot tell a cutter that must plunge from a planner that
/// never tried anything else. The sentence is composed where the numbers are — here — and travels
/// with the operation ([`crate::model::Operation::entries`]) into the plan and the setup sheet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EntryRecord {
    /// How the cutter got down.
    pub mode: EntryMode,
    /// Where it went down, in the operation's frame.
    pub at: [f64; 2],
    /// The depth it descended, mm (positive).
    pub drop_mm: f64,
    /// The circle the cutter's centre wound round, mm. Zero unless it helixed.
    pub helix_radius: f64,
    /// How far it dropped each revolution, mm. Zero unless it helixed.
    pub helix_pitch: f64,
    /// The descent angle it really ran at, degrees: `atan(pitch / (tau r))` on a helix,
    /// `atan(drop / run)` on a ramp, 90 on a plunge.
    pub angle_deg: f64,
    /// Revolutions spent getting down, rounded up. Zero unless it helixed.
    pub turns: u64,
    /// What the entry is, in one sentence, with the reason for it or against the others.
    pub why: String,
}

/// Longest straight run from `p` inside `allowed`, sampled over sixteen directions, mm.
fn longest_run(allowed: &Region, p: P2, want: f64) -> f64 {
    let mut best: f64 = 0.0;
    for i in 0..16 {
        #[allow(clippy::cast_precision_loss)]
        let a = std::f64::consts::TAU * (i as f64 / 16.0);
        let dir = P2::polar(1.0, a);
        best = best.max(free_run(allowed, p, dir, want * 2.0 + 1.0));
    }
    best
}

impl EntryRecord {
    /// Read the decision back into a record the plan can print, `drop_mm` being the depth the
    /// descent actually has to cover.
    ///
    /// `floor_limit` is the caller's own sentence for a limit that is the **cutter's** rather
    /// than the geometry's — a flute length it cannot reach past, or a number nobody stated. It
    /// is prefixed to the reason, so the plan names the tool limit that forced the entry.
    pub fn of(req: &EntryRequest<'_>, plan: &EntryPlan, drop_mm: f64, floor_limit: Option<&str>) -> EntryRecord {
        let drop = drop_mm.abs();
        let lead = match floor_limit.map(str::trim).filter(|s| !s.is_empty()) {
            Some(why) => format!("{why}; "),
            None => String::new(),
        };
        let mut record = EntryRecord {
            mode: plan.mode,
            at: [plan.point.x, plan.point.y],
            drop_mm: drop,
            helix_radius: 0.0,
            helix_pitch: 0.0,
            angle_deg: 90.0,
            turns: 0,
            why: String::new(),
        };
        match plan.mode {
            EntryMode::Helix => {
                let r = plan.helix_radius;
                let (pitch, turns) = effective_helix_turns(plan.helix_pitch, drop);
                let angle = helix_angle_deg(r, pitch);
                record.helix_radius = r;
                record.helix_pitch = pitch;
                record.angle_deg = angle;
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                {
                    record.turns = turns as u64;
                }
                record.helix_turns(angle, turns, req.tool_radius);
            }
            EntryMode::Ramp => {
                let len = plan.ramp_length.max(0.001);
                record.angle_deg = (drop / len).atan().to_degrees();
                record.why = format!(
                    "ramped {drop:.2} mm down {len:.2} mm of run at {:.0}°",
                    record.angle_deg
                );
            }
            EntryMode::Plunge | EntryMode::Auto => {
                record.why = format!("plunged {drop:.2} mm straight down at the plunge feed{}{}", if drop > 0.0 { ": " } else { "" }, plunge_grounds(req, plan));
            }
        }
        if !lead.is_empty() {
            record.why = format!("{lead}{}", record.why);
        }
        record
    }

    /// The helix half of the sentence, kept apart so the reason a small circle is wound gently
    /// can be said in the same breath as the numbers.
    fn helix_turns(&mut self, angle: f64, turns: f64, tool_radius: f64) {
        let tight = self.helix_radius < tool_radius * COMFORTABLE_HELIX_TOOL_FRACTION;
        self.why = format!(
            "helixed {:.2} mm down a {:.2} mm radius circle, {:.3} mm a turn ({angle:.1}°), {} turns{}",
            self.drop_mm,
            self.helix_radius,
            self.helix_pitch,
            turns.max(1.0),
            if tight { " — a tight spiral, because the region leaves no run for a ramp and no room for a wider circle" } else { "" }
        );
    }
}

/// Why a straight plunge is what the cutter got: the material's permission and every other mode
/// that did not fit, each with the number that ruled it out.
fn plunge_grounds(req: &EntryRequest<'_>, plan: &EntryPlan) -> String {
    let room = (plan.clearance - req.tool_radius).max(0.0);
    let mut grounds: Vec<String> = Vec::new();
    match req.mode {
        EntryMode::Plunge => grounds.push("the operation asks for `entry: \"plunge\"`".to_string()),
        _ => {
            grounds.push(format!(
                "a helix has nowhere to go — {:.2} mm between the wall and the cutter's edge leaves {:.2} mm for its \
                 centre, and a helix needs at least {:.2} mm",
                plan.clearance, room, MIN_HELIX_RADIUS_MM
            ));
            let base = req.ramp_angle_deg.clamp(0.5, 45.0);
            let wanted = req.stepdown / base.to_radians().tan();
            let shortest = req.stepdown / 45f64.to_radians().tan();
            grounds.push(format!(
                "a ramp needs {wanted:.2} mm of run at {base:.1}° ({shortest:.2} mm even at 45°) and the longest straight \
                 run here is {:.2} mm",
                longest_run(req.allowed, plan.point, wanted.max(shortest))
            ));
        }
    }
    if req.allow_plunge {
        grounds.push("this material permits a straight plunge".to_string());
    }
    grounds.join("; ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::tool::Settings;

    fn square_region(size: f64) -> Region {
        Region::rect(Bounds::new(
            P2::new(-size / 2.0, -size / 2.0),
            P2::new(size / 2.0, size / 2.0),
        ))
    }

    /// A round hole of `hole` mm bored with a `tool` mm cutter.
    fn hole(hole: f64, tool: f64) -> EntryPlan {
        let region = crate::ops::drill::hole_region(P2::ORIGIN, hole, 1e-4);
        let allowed = region.inflate(-(tool / 2.0));
        let req = EntryRequest {
            region: &region,
            allowed: &allowed,
            tool_radius: tool / 2.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Auto,
            allow_plunge: true,
            towards: Some(P2::ORIGIN),
        };
        plan(&req).expect("an entry is decided")
    }

    /// `region` has to outlive the request in [`hole`], so the entry is read out of the plan
    /// rather than the plan being returned alone.
    #[test]
    fn a_hole_a_hair_wider_than_the_cutter_helixes_rather_than_plunging() {
        let got = hole(2.5, 2.0);
        assert_eq!(got.mode, EntryMode::Helix, "{got:?}");
        assert!(got.helix_radius > 0.1 && got.helix_radius < 0.25, "{got:?}");
        assert!(got.helix_pitch < 1.0, "the stepdown pitch would wind it down like a corkscrew: {got:?}");
        assert!(
            helix_angle_deg(got.helix_radius, got.helix_pitch) <= DEFAULT_RAMP_ANGLE_DEG + 1e-6,
            "the pitch has to descend at the ramp angle: {got:?}"
        );
    }

    #[test]
    fn a_big_pocket_still_descends_a_stepdown_a_turn() {
        let region = square_region(40.0);
        let allowed = region.inflate(-3.0);
        let got = plan(&EntryRequest {
            region: &region,
            allowed: &allowed,
            tool_radius: 3.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Auto,
            allow_plunge: false,
            towards: None,
        })
        .expect("helix");
        assert_eq!(got.mode, EntryMode::Helix);
        assert!((got.helix_pitch - 1.0).abs() < 1e-9, "an unchanged program: {got:?}");
    }

    #[test]
    fn a_cutter_that_fills_the_hole_plunges_because_no_helix_fits() {
        // A 2.01 mm hole for a 2 mm cutter: room for 0.005 mm of centre travel, well under
        // MIN_HELIX_RADIUS_MM, and no run for a ramp either.
        let got = hole(2.01, 2.0);
        assert_eq!(got.mode, EntryMode::Plunge, "{got:?}");
    }

    #[test]
    fn a_40mm_pocket_takes_a_helix_with_a_6mm_cutter() {
        let region = square_region(40.0);
        let allowed = region.inflate(-3.0);
        let plan = plan(&EntryRequest {
            region: &region,
            allowed: &allowed,
            tool_radius: 3.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Auto,
            allow_plunge: false,
            towards: None,
        })
        .expect("helix fits");
        assert_eq!(plan.mode, EntryMode::Helix);
        assert!(plan.helix_radius > 0.05);
        assert!(plan.helix_radius <= 2.25 + 1e-9);
        assert!(plan.clearance >= 19.0);
    }

    #[test]
    fn a_narrow_slot_falls_back_to_a_ramp() {
        // 8 mm wide and 80 mm long: a 6 mm cutter leaves 1 mm either side of its centre
        // line, far too tight to wind a helix down (it would need 1.2 mm), but there is a
        // 74 mm run in the middle for the 28.6 mm ramp a 1 mm stepdown needs at 2 degrees.
        let slot = Region::rect(Bounds::new(P2::new(-4.0, -40.0), P2::new(4.0, 40.0)));
        let allowed = slot.inflate(-3.0);
        let plan = plan(&EntryRequest {
            region: &slot,
            allowed: &allowed,
            tool_radius: 3.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Auto,
            allow_plunge: false,
            towards: Some(P2::new(0.0, 30.0)),
        })
        .expect("ramp fits");
        assert_eq!(plan.mode, EntryMode::Ramp);
        assert!(plan.ramp_length > 20.0, "{}", plan.ramp_length);
    }

    #[test]
    fn a_pocket_too_small_for_any_entry_is_an_error_in_aluminium() {
        let tiny = square_region(5.0);
        let allowed = tiny.inflate(-3.0);
        let out = plan(&EntryRequest {
            region: &tiny,
            allowed: &allowed,
            tool_radius: 3.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Auto,
            allow_plunge: false,
            towards: None,
        });
        assert!(matches!(out, Err(Error::Geometry(_))), "{out:?}");
    }

    #[test]
    fn a_deep_stepdown_steepens_the_ramp_rather_than_refusing_to_enter() {
        // 24 x 10 mm pocket, 3.175 mm cutter, 4 mm stepdown: at 2 degrees the ramp wants
        // 114 mm of run and the pocket's long axis is 24 mm, so the entry used to fail
        // outright. It must steepen until it fits, and stay a ramp -- not a plunge.
        let pocket = Region::rect(Bounds::new(P2::new(-12.0, -5.0), P2::new(12.0, 5.0)));
        let allowed = pocket.inflate(-1.5875);
        let plan = plan(&EntryRequest {
            region: &pocket,
            allowed: &allowed,
            tool_radius: 1.5875,
            stepdown: 4.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Ramp,
            allow_plunge: true,
            towards: None,
        })
        .expect("a ramp that steepens still fits");
        assert_eq!(plan.mode, EntryMode::Ramp);
        assert!(
            plan.ramp_length < 24.0,
            "ramp {} mm must fit the pocket's own length",
            plan.ramp_length
        );
        assert!(plan.ramp_length > 4.0, "steeper than 45 degrees is not a ramp");
    }

    #[test]
    fn a_soft_material_may_plunge() {
        let tiny = square_region(5.0);
        let allowed = tiny.inflate(-3.0);
        let plan = plan(&EntryRequest {
            region: &tiny,
            allowed: &allowed,
            tool_radius: 3.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Auto,
            allow_plunge: true,
            towards: None,
        })
        .expect("plunge permitted");
        assert_eq!(plan.mode, EntryMode::Plunge);
    }

    #[test]
    fn helix_descends_to_depth_and_stays_inside() {
        let region = square_region(40.0);
        let allowed = region.inflate(-3.0);
        let plan = plan(&EntryRequest {
            region: &region,
            allowed: &allowed,
            tool_radius: 3.0,
            stepdown: 1.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            mode: EntryMode::Helix,
            allow_plunge: false,
            towards: None,
        })
        .expect("helix");
        let mut b = PathBuilder::new(Settings::default(), -3.0);
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("retract");
        helix(&mut b, &plan, 0.0, -3.0).expect("helix");
        b.validate().expect("valid");
        // Every helical move is a feed move inside the allowed region.
        for seg in b.segments() {
            if let crate::model::Segment::Feed { to, .. } = seg {
                let p = P2::new(to[0], to[1]);
                assert!(allowed.contains(p), "helix left the pocket at {p:?}");
            }
        }
        assert!((b.position().map(|p| p.z).unwrap_or(0.0) + 3.0).abs() < 1e-9);
    }

    #[test]
    fn helix_pitch_below_005_matches_emitted_revolutions() {
        let region = crate::ops::drill::hole_region(P2::ORIGIN, 10.0, 1e-4);
        let allowed = region.inflate(-1.5);
        let req = EntryRequest {
            region: &region,
            allowed: &allowed,
            tool_radius: 1.5,
            stepdown: 0.020,
            ramp_angle_deg: 10.0,
            mode: EntryMode::Helix,
            allow_plunge: false,
            towards: None,
        };
        let ep = plan(&req).expect("helix fits");
        assert!(ep.helix_pitch <= 0.020 + 1e-9, "pitch={}", ep.helix_pitch);
        let rec = EntryRecord::of(&req, &ep, 1.0, None);
        assert_eq!(rec.turns, 50, "1.0 mm / 0.020 mm = 50 turns, got {}", rec.turns);
        assert!((rec.helix_pitch - 0.020).abs() <= 1e-6, "rec pitch={}", rec.helix_pitch);

        let mut settings = crate::Settings::default();
        settings.stepdown = 0.020;
        let mut b = PathBuilder::new(settings, -1.0);
        b.retract().unwrap();
        b.hop_to(ep.point + P2::new(ep.helix_radius, 0.0)).unwrap();
        helix(&mut b, &ep, 0.0, -1.0).unwrap();
        let segs = b.into_segments();
        let mut prev_ang: Option<f64> = None;
        let mut prev_z = 0.0_f64;
        let mut cum_ang = 0.0_f64;
        for seg in &segs {
            if let crate::model::Segment::Feed { to, .. } = seg {
                if to[2] < prev_z - 1e-9 {
                    let ang = (to[1] - ep.point.y).atan2(to[0] - ep.point.x);
                    if let Some(pa) = prev_ang {
                        let mut da = ang - pa;
                        while da <= -std::f64::consts::PI { da += std::f64::consts::TAU; }
                        while da > std::f64::consts::PI { da -= std::f64::consts::TAU; }
                        let dz = prev_z - to[2];
                        if da.abs() > 1e-6 {
                            let implied_pitch = dz * (std::f64::consts::TAU / da.abs());
                            assert!(
                                implied_pitch <= 0.0201,
                                "actual helix pitch {implied_pitch:.4} exceeds 0.020 mm stepdown!"
                            );
                        }
                        cum_ang += da.abs();
                    }
                    prev_ang = Some(ang);
                    prev_z = to[2];
                } else if (to[2] - 0.0).abs() < 1e-9 {
                    prev_ang = Some((to[1] - ep.point.y).atan2(to[0] - ep.point.x));
                    prev_z = to[2];
                }
            }
        }
        let actual_turns = cum_ang / std::f64::consts::TAU;
        assert!(
            (actual_turns - rec.turns as f64).abs() <= 0.5,
            "emitted turns ({actual_turns:.2}) must match EntryRecord ({})",
            rec.turns
        );
    }
}
