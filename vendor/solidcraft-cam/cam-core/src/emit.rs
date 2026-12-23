//! Segment emission and the invariants a generated toolpath must satisfy.
//!
//! Every planner in [`crate::ops`] builds its path through a [`PathBuilder`]. The builder
//! refuses to emit a rapid that could drag the cutter through material and checks the
//! finished path against the operation depth, so the invariants are a property of the
//! emitter rather than something each operation has to remember.
//!
//! The enforced rules are:
//!
//! 1. a `rapid` either stays at or above `safe_z`, or is a pure upward retract from
//!    below it (XY unchanged, Z increasing) — e.g. lifting out of a drilled hole;
//! 2. nothing cuts below the operation depth;
//! 3. the path begins with a rapid at or above `safe_z`, so the machine is never asked to
//!    cut without first being positioned;
//! 4. every cutting move carries a positive feed rate.

use crate::error::{Error, Result};
use crate::geom::{fit_arcs, P2, P3, Piece};
use crate::model::{ArcSpec, Segment};
use crate::tool::Settings;

/// Tolerance for depth and height comparisons, mm (a micron).
pub const Z_EPS: f64 = 1e-6;

/// Tolerance for "the cutter is already at this point" in XY, mm (a micron).
///
/// Two positions closer than this are the same point to any machine: the planner's own
/// closed loops come back to the point they started within rounding, not exactly.
pub const XY_EPS: f64 = 1e-6;

/// The shortest move the program can state, mm: the post writes every coordinate to three
/// decimals, so one micron is the resolution of the file.
///
/// A move that changes **no** axis by more than this writes words that say where the tool already
/// is, and the emitter writes no block for it at all. The planner therefore does not keep one: it
/// is merged into the move that follows, so the plan and the text agree by construction. A plan
/// that carried a 1 nm move the file could not write put the read-back check one block out of step
/// with the plan and refused a correct tabbed contour (t_2437b5b6); the emitter's own threshold is
/// `post::emit::AXIS_EPS`, a thousandth of this one, and the two frames the two halves work in
/// (stock and work) round a step this small differently — which is why the floor is the file's
/// resolution and not the emitter's tolerance.
pub const MOVE_RESOLUTION_MM: f64 = 1e-3;

/// True when `from` → `to` changes no axis by more than [`MOVE_RESOLUTION_MM`]: a move the file
/// cannot state, which the builder merges into the next one rather than emitting.
fn moves_nothing(from: P3, to: P3) -> bool {
    (from.x - to.x).abs() <= MOVE_RESOLUTION_MM
        && (from.y - to.y).abs() <= MOVE_RESOLUTION_MM
        && (from.z - to.z).abs() <= MOVE_RESOLUTION_MM
}

pub struct PathBuilder {
    settings: Settings,
    /// Operation depth, negative.
    depth: f64,
    pos: Option<P3>,
    segs: Vec<Segment>,
    fit_arcs: bool,
    arc_tol: f64,
    last_feed: Option<f64>,
    /// Optional per-pass cutting feed override (for engagement-based feed scaling inside a single
    /// operation, e.g. slotting inner ring vs partial-width outer rings of a pocket).
    feed_override: Option<f64>,
    /// True when `retract()` was called before any XY position was established: deferred until
    /// the first target XY is known so the op opens directly over its first feature at `retract_z`
    /// instead of detouring through stock origin `(0, 0)`.
    pending_retract: bool,
    non_wall: Vec<usize>,
}

impl PathBuilder {
    pub fn new(settings: Settings, depth: f64) -> Self {
        PathBuilder {
            settings,
            depth,
            pos: None,
            segs: Vec::new(),
            fit_arcs: true,
            arc_tol: 5e-4,
            last_feed: None,
            feed_override: None,
            pending_retract: false,
            non_wall: Vec::new(),
        }
    }

    /// Override the cutting feed rate for subsequent `feed`, `feed_polyline`, and arc moves.
    /// Pass `None` (or a rate equal to `settings.feed`) to restore the operation default.
    pub fn set_feed(&mut self, rate: Option<f64>) {
        self.feed_override = rate.filter(|r| r.is_finite() && *r > 0.0 && (*r - self.settings.feed).abs() > 1e-6);
    }

    /// Active cutting feed rate (per-pass override when set, else `settings.feed`).
    pub fn active_feed(&self) -> f64 {
        self.feed_override.unwrap_or(self.settings.feed)
    }

    /// Turn `G2`/`G3` output on or off (on by default).
    pub fn with_arc_fitting(mut self, on: bool) -> Self {
        self.fit_arcs = on;
        self
    }

    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    pub fn depth(&self) -> f64 {
        self.depth
    }

    pub fn position(&self) -> Option<P3> {
        self.pos
    }

    pub fn xy(&self) -> Option<P2> {
        self.pos.map(P3::xy)
    }

    pub(crate) fn mark_non_wall_from(&mut self, start: usize) {
        self.non_wall.extend(start..self.segs.len());
    }

    pub(crate) fn non_wall_cuts(&self) -> Vec<usize> {
        if self.non_wall.is_empty() { return Vec::new(); }
        self.segs.iter().enumerate().filter(|(_, seg)| seg.is_cut()).enumerate()
            .filter_map(|(cut, (idx, _))| self.non_wall.binary_search(&idx).ok().map(|_| cut))
            .collect()
    }

    pub fn segments(&self) -> &[Segment] {
        &self.segs
    }

    pub fn into_segments(self) -> Vec<Segment> {
        self.segs
    }

    pub fn is_empty(&self) -> bool {
        self.segs.is_empty()
    }

    /// Current Z, or `safe_z` when nothing has been emitted yet.
    pub fn z_or_safe(&self) -> f64 {
        self.pos.map_or(self.settings.safe_z, |p| p.z)
    }

    fn push_rapid(&mut self, to: P3) {
        if let Some(prev) = self.pos {
            if prev == to || moves_nothing(prev, to) {
                return;
            }
        }
        self.segs.push(Segment::Rapid { to: to.to_array() });
        self.pos = Some(to);
    }

    /// A rapid that is allowed: at or above `safe_z`, or a straight lift.
    pub fn rapid_to(&mut self, to: P3) -> Result<()> {
        let allowed = to.z >= self.settings.safe_z - Z_EPS
            || match self.pos {
                Some(p) => p.xy().dist(to.xy()) <= 1e-9 && to.z > p.z,
                None => false,
            };
        if !allowed {
            return Err(Error::invariant(format!(
                "rapid to z={} on a plane below safe_z={}: the planner must lift first",
                to.z, self.settings.safe_z
            )));
        }
        if self.pos.is_none() && self.pending_retract {
            self.pending_retract = false;
            let rz = self.settings.retract_z;
            if to.z < rz - Z_EPS {
                self.push_rapid(P3::new(to.x, to.y, rz));
            }
        }
        self.push_rapid(to);
        Ok(())
    }

    /// Lift to `safe_z` if the tool is below it. Leaves Z at `safe_z`.
    pub fn lift_to_safe(&mut self) -> Result<()> {
        if let Some(p) = self.pos {
            if p.z < self.settings.safe_z - Z_EPS {
                self.rapid_to(p.with_z(self.settings.safe_z))?;
            }
        }
        Ok(())
    }

    /// Rapid to the full retract plane.
    pub fn retract(&mut self) -> Result<()> {
        let z = self.settings.retract_z;
        match self.pos {
            Some(p) if p.z < z - Z_EPS => self.rapid_to(p.with_z(z)),
            Some(_) => Ok(()),
            None => {
                self.pending_retract = true;
                Ok(())
            }
        }
    }

    /// Clearance move: lift to `safe_z`, traverse to `to`, stay at `safe_z`.
    pub fn hop_to(&mut self, to: P2) -> Result<()> {
        self.lift_to_safe()?;
        let z = self.settings.safe_z;
        self.rapid_to(P3::at(to, z))
    }

    /// Return to a point at `z_prev` to start the next depth level.
    ///
    /// Lifts to `safe_z`, traverses, then descends straight down to `z_prev` through open air
    /// marked with `air_reentry = true` so the post-processor may run it at cutting feed instead
    /// of slow plunge feed. **The caller MUST guarantee the vertical column at `xy` is already
    /// cleared down to `z_prev`: this is the "reuse the hole the last level made" move, never a
    /// plunge into uncut stock.** Feeding rather than rapid-ing down keeps every rapid in the file
    /// at or above `safe_z`.
    ///
    /// When the cutter is already standing on `xy` there is nothing to traverse and
    /// nothing to clear: the level that just ended cut that column from `safe_z` down to
    /// `z_prev`. A closed loop ends on the point it started from, so this is the ordinary
    /// case at a level boundary, and a lift there would be a rise and a plunge at the
    /// same X/Y — air, on every pass. Only the descent is emitted.
    pub fn reenter(&mut self, xy: P2, z_prev: f64) -> Result<()> {
        let safe = self.settings.safe_z;
        // Already on the arrival point: no traverse to make, so no lift to make for it, and the
        // descent is a pure Z on the point the cutter is standing on (not the caller's, a rounding
        // apart) so the move that is already down there is not written out again. Above the
        // clearance plane there is still a real move — down to `safe_z` at rapid rate — and that
        // one is written, exactly as the traverse case writes it.
        let here = self.xy().filter(|at| at.dist(xy) <= XY_EPS);
        match here {
            Some(at) => {
                if self.pos.is_some_and(|p| p.z > safe + Z_EPS) {
                    self.rapid_to(P3::at(at, safe))?;
                }
            }
            None => {
                self.lift_to_safe()?;
                self.rapid_to(P3::at(xy, safe))?;
            }
        }
        if z_prev < safe - Z_EPS {
            self.air_reenter_to(P3::at(here.unwrap_or(xy), z_prev))?;
        }
        Ok(())
    }

    /// Descend through a **proven cleared air column** to `to` at cutting feed, marking
    /// `air_reentry = true` so the post-processor does not clamp this pure `-Z` move to
    /// `settings.plunge`. Never call this when `to` enters uncut stock!
    pub fn air_reenter_to(&mut self, to: P3) -> Result<()> {
        let air_rate = self.settings.feed.max(self.settings.plunge);
        self.feed_to_marked(to, air_rate, true)
    }

    /// A linear feed move at `rate`. Z may not go below the operation depth.
    pub fn feed_to(&mut self, to: P3, rate: f64) -> Result<()> {
        self.feed_to_marked(to, rate, false)
    }

    fn feed_to_marked(&mut self, to: P3, rate: f64, air_reentry: bool) -> Result<()> {
        if !rate.is_finite() || rate <= 0.0 {
            return Err(Error::invariant(format!("feed rate {rate} is not positive")));
        }
        if to.z < self.depth - Z_EPS {
            return Err(Error::invariant(format!(
                "cut to z={} is below the operation depth {}",
                to.z, self.depth
            )));
        }
        if self.pos.is_none() && self.pending_retract {
            self.pending_retract = false;
            self.push_rapid(P3::new(to.x, to.y, self.settings.retract_z));
        }
        // A move the program cannot state is not a move: it is merged into the one that follows,
        // so the plan never carries a block the post is unable to write (see
        // [`MOVE_RESOLUTION_MM`]). `pos` stays where the cutter is, and the next feed starts from
        // there — a micron away from where this move would have put it.
        if self.pos.is_some_and(|p| p == to || moves_nothing(p, to)) {
            return Ok(());
        }
        self.segs.push(Segment::Feed {
            to: to.to_array(),
            feed: rate,
            air_reentry,
        });
        self.pos = Some(to);
        self.last_feed = Some(rate);
        Ok(())
    }

    /// A cutting feed move at the active feed rate (override if set, else `settings.feed`).
    pub fn feed(&mut self, to: P3) -> Result<()> {
        let rate = self.active_feed();
        self.feed_to(to, rate)
    }

    /// A plunge: pure Z at the plunge rate. Only for moves the caller has established are
    /// in air or in already-cleared material (drilling, a cleared column between levels).
    pub fn plunge_to(&mut self, z: f64) -> Result<()> {
        let rate = self.settings.plunge;
        let xy = self.xy().unwrap_or(P2::ORIGIN);
        self.feed_to(P3::at(xy, z), rate)
    }

    /// Feed along a polyline at constant Z, fitting arcs where the geometry is circular.
    pub fn feed_polyline(&mut self, pts: &[P2], z: f64) -> Result<()> {
        if pts.is_empty() {
            return Ok(());
        }
        let start = pts.first().copied().unwrap_or(P2::ORIGIN);
        if let Some(pos) = self.pos {
            if pos.xy().dist(start) > 1e-9 {
                self.feed(P3::at(start, z))?;
            } else if pos.z > z + Z_EPS {
                // Pure downward Z step at the same XY: never plunge into stock at cutting feed!
                self.plunge_to(z)?;
            } else if (pos.z - z).abs() > Z_EPS {
                self.feed(P3::at(start, z))?;
            }
        }
        if !self.fit_arcs {
            for p in pts.iter().skip(1) {
                self.feed(P3::at(*p, z))?;
            }
            return Ok(());
        }
        let pieces = fit_arcs(pts, self.arc_tol);
        let mut cur = start;
        for piece in pieces {
            match piece {
                Piece::Line { to } => {
                    self.feed(P3::at(to, z))?;
                    cur = to;
                }
                Piece::Arc { to, centre, clockwise } => {
                    self.arc_to(cur, to, z, centre, clockwise)?;
                    cur = to;
                }
            }
        }
        Ok(())
    }

    /// An arc in the XY plane at constant Z.
    pub fn arc_to(&mut self, from: P2, to: P2, z: f64, centre: P2, clockwise: bool) -> Result<()> {
        self.helical_arc_to(from, to, z, centre, clockwise)
    }

    /// An arc in the XY plane whose endpoint Z may differ from the current Z (helical interpolation
    /// for thread milling and helical entries).
    pub fn helical_arc_to(
        &mut self,
        from: P2,
        to: P2,
        z_end: f64,
        centre: P2,
        clockwise: bool,
    ) -> Result<()> {
        if z_end < self.depth - Z_EPS {
            return Err(Error::invariant(format!(
                "arc at z={z_end} is below the operation depth {}",
                self.depth
            )));
        }
        let r0 = from.dist(centre);
        let r1 = to.dist(centre);
        if r0 < 1e-9 || r1 < 1e-9 || (r0 - r1).abs() > 1e-3 {
            // Not a usable arc: cut it as a line rather than command an impossible one.
            return self.feed(P3::at(to, z_end));
        }
        let rate = self.active_feed();
        self.segs.push(Segment::Arc {
            to: P3::at(to, z_end).to_array(),
            arc: ArcSpec::new(centre.to_array(), clockwise),
            feed: self.feed_override,
        });
        self.pos = Some(P3::at(to, z_end));
        self.last_feed = Some(rate);
        Ok(())
    }

    /// Check rules 1-4 over the whole path.
    pub fn validate(&self) -> Result<()> {
        let safe = self.settings.safe_z;
        let mut prev: Option<P3> = None;
        for (i, seg) in self.segs.iter().enumerate() {
            let to = P3::from_array(seg.to());
            if let Some(p) = prev {
                match seg {
                    Segment::Rapid { .. } => {
                        let pure_lift =
                            p.xy().dist(to.xy()) <= 1e-9 && to.z > p.z && p.z < safe;
                        if to.z < safe - Z_EPS && !pure_lift {
                            return Err(Error::invariant(format!(
                                "segment {i}: rapid to z={} below safe_z={safe}",
                                to.z
                            )));
                        }
                    }
                    Segment::Feed { feed, .. } => {
                        if *feed <= 0.0 {
                            return Err(Error::invariant(format!(
                                "segment {i}: feed rate {feed} is not positive"
                            )));
                        }
                        if to.z < self.depth - Z_EPS {
                            return Err(Error::invariant(format!(
                                "segment {i}: cut to z={} below depth {}",
                                to.z, self.depth
                            )));
                        }
                    }
                    Segment::Arc { .. } => {
                        if to.z < self.depth - Z_EPS {
                            return Err(Error::invariant(format!(
                                "segment {i}: arc to z={} below depth {}",
                                to.z, self.depth
                            )));
                        }
                    }
                }
            }
            prev = Some(to);
        }
        match self.segs.first() {
            None => Ok(()),
            Some(Segment::Rapid { to }) if to[2] >= safe - Z_EPS => Ok(()),
            Some(_) => Err(Error::invariant(
                "path does not begin with a rapid at or above safe_z".to_string(),
            )),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn builder() -> PathBuilder {
        PathBuilder::new(Settings::default(), -2.0)
    }

    #[test]
    fn rapid_below_safe_is_refused() {
        let mut b = builder();
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("retract plane");
        assert!(b.rapid_to(P3::new(5.0, 0.0, -1.0)).is_err());
    }

    #[test]
    fn cutting_below_depth_is_refused() {
        let mut b = builder();
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("ok");
        b.feed_to(P3::new(0.0, 0.0, -1.0), 100.0).expect("ok");
        assert!(b.feed_to(P3::new(1.0, 0.0, -2.5), 100.0).is_err());
    }

    #[test]
    fn upward_retract_from_depth_is_allowed() {
        let mut b = builder();
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("ok");
        b.feed_to(P3::new(0.0, 0.0, -2.0), 100.0).expect("ok");
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("pure lift");
        b.validate().expect("valid");
    }

    /// A move the program cannot state is not a move: one that changes no axis by more than the
    /// file's resolution is merged into the one that follows, so the plan never carries a block the
    /// post has no words for. A plan that kept one put the read-back check a block out of step with
    /// the plan and refused a correct tabbed contour (t_2437b5b6).
    #[test]
    fn a_move_the_program_cannot_state_is_merged_into_the_one_that_follows() {
        let mut b = builder();
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("ok");
        b.feed_to(P3::new(0.0, 0.0, -1.0), 100.0).expect("plunge");
        // The tab bridge's own shape: a cut to a point, a 1 nm step off it, then the ramp that
        // carries on from there — three calls, two moves.
        b.feed_to(P3::new(10.0, 0.0, -1.0), 100.0).expect("the cut");
        b.feed_to(P3::new(10.0 + 1e-9, 0.0, -1.0), 100.0).expect("a nanometre");
        b.feed_to(P3::new(12.0, 0.0, -0.5), 100.0).expect("the ramp");
        let cuts: Vec<[f64; 3]> = b
            .segments()
            .iter()
            .filter(|s| matches!(s, Segment::Feed { .. }))
            .map(|s| s.to())
            .collect();
        assert_eq!(cuts.len(), 3, "the plunge, the cut and the ramp — not the nanometre: {cuts:?}");
        assert!((cuts[1][0] - 10.0).abs() < 1e-12, "the nanometre is not a move of its own: {cuts:?}");
        // The same for a rapid: a hop to where the tool already stands writes no block either.
        b.rapid_to(P3::new(12.0, 0.0, 10.0)).expect("a real lift");
        let before = b.segments().len();
        b.rapid_to(P3::new(12.0 + 5e-10, 0.0, 10.0)).expect("half a nanometre");
        assert_eq!(b.segments().len(), before, "a hop the file cannot state is no move: {:?}", b.segments());
    }

    #[test]
    fn path_must_start_above_safe_z() {
        let mut b = builder();
        b.feed_to(P3::new(0.0, 0.0, 0.0), 100.0).expect("ok");
        assert!(b.validate().is_err());
    }

    #[test]
    fn polyline_is_emitted_and_arcs_are_fitted() {
        let mut b = builder();
        b.rapid_to(P3::new(5.0, 0.0, 5.0)).expect("ok");
        let circle: Vec<P2> = (0..=64)
            .map(|i| {
                let a = std::f64::consts::TAU * f64::from(i) / 64.0;
                P2::polar(5.0, a)
            })
            .collect();
        b.feed_polyline(&circle, -1.0).expect("cut");
        b.validate().expect("valid");
        let arcs = b
            .segments()
            .iter()
            .filter(|s| matches!(s, Segment::Arc { .. }))
            .count();
        assert!(arcs >= 1, "expected arc segments, got {:?}", b.segments());
    }

    fn rapids(b: &PathBuilder) -> usize {
        b.segments()
            .iter()
            .filter(|s| matches!(s, Segment::Rapid { .. }))
            .count()
    }

    /// A lap that ends where it began, then the level below it: the boundary must not lift.
    #[test]
    fn reentering_the_point_the_cutter_stands_on_emits_nothing() {
        let mut b = builder();
        b.rapid_to(P3::new(5.0, 5.0, 5.0)).expect("approach");
        b.feed_to(P3::new(5.0, 5.0, 0.0), 200.0).expect("to the stock top");
        b.feed(P3::new(15.0, 5.0, -1.0)).expect("half a lap");
        b.feed(P3::new(5.0, 5.0, -1.0)).expect("back to the start");
        let before = b.segments().len();
        b.reenter(P2::new(5.0, 5.0), -1.0).expect("next level");
        assert_eq!(
            b.segments().len(),
            before,
            "the level boundary emitted moves: {:?}",
            b.segments()
        );
        assert_eq!(b.position().map(|p| p.z), Some(-1.0));
        // And the next level cuts from there, without a second descent.
        b.feed(P3::new(15.0, 5.0, -2.0)).expect("next level cut");
        b.validate().expect("valid");
    }

    /// The arrival point really is somewhere else: that traverse still lifts, and comes down
    /// at `z_prev`.
    #[test]
    fn reentering_another_point_still_lifts() {
        let mut b = builder();
        b.rapid_to(P3::new(5.0, 5.0, 5.0)).expect("approach");
        b.feed(P3::new(5.0, 5.0, -1.0)).expect("cut");
        let before = rapids(&b);
        b.reenter(P2::new(35.0, 5.0), -1.0).expect("traverse");
        assert_eq!(
            rapids(&b),
            before + 2,
            "a traverse lifts to safe_z and then moves at clearance"
        );
        assert_eq!(b.xy(), Some(P2::new(35.0, 5.0)));
        assert_eq!(b.position().map(|p| p.z), Some(-1.0));
        b.validate().expect("valid");
    }

    /// A closed loop comes back to its start within rounding, not exactly: a nanometre of
    /// drift is still the same point to the machine, and must not buy a lift.
    #[test]
    fn a_nanometre_of_rounding_is_the_same_point() {
        let mut b = builder();
        b.rapid_to(P3::new(5.0, 5.0, 5.0)).expect("approach");
        b.feed(P3::new(5.0, 5.0, -1.0)).expect("cut");
        let before = b.segments().len();
        b.reenter(P2::new(5.0 + 1e-9, 5.0 - 1e-9), -1.0).expect("next level");
        assert_eq!(b.segments().len(), before, "{:?}", b.segments());
    }

    /// The cutter stands on the arrival point but above the clearance plane, as it does at the very
    /// first entry (it is at the retract plane). Coming down to `safe_z` is a real move and stays,
    /// at rapid rate; only a lift out of the cut is what this change removes.
    #[test]
    fn reentering_from_above_safe_still_comes_down_to_it() {
        let mut b = builder();
        b.rapid_to(P3::new(0.0, 0.0, 10.0)).expect("retract plane");
        let before = b.segments().len();
        b.reenter(P2::new(0.0, 0.0), 0.0).expect("first entry");
        // Two moves: down to `safe_z` at rapid rate, then the plunge to the level. The first is the
        // one a cutter above the clearance plane must still make; only a lift *out* of the cut is
        // what this change removes, and the cutter here is above it already.
        let segs = b.segments();
        assert_eq!(segs.len(), before + 2, "{segs:?}");
        match &segs[before..] {
            [Segment::Rapid { to: safe }, Segment::Feed { to: level, .. }] => {
                assert_eq!(safe[2], 5.0, "down to safe_z at rapid rate: {segs:?}");
                assert_eq!(level[2], 0.0, "then the plunge to the level: {segs:?}");
            }
            other => panic!("expected a rapid to safe_z and a feed to the level, got {other:?}"),
        }
        assert_eq!(b.xy(), Some(P2::new(0.0, 0.0)));
    }

    #[test]
    fn opening_retract_does_not_detour_through_origin() {
        let mut b = builder();
        b.retract().expect("opening retract");
        b.hop_to(P2::new(15.0, -20.0)).expect("hop to first feature");
        b.feed(P3::new(15.0, -20.0, -1.0)).expect("cut");
        b.retract().expect("closing retract");
        b.validate().expect("valid");
        let segs = b.segments();
        match &segs[0] {
            Segment::Rapid { to } => {
                assert_eq!(*to, [15.0, -20.0, 10.0], "must open directly over the feature at retract_z, not (0, 0)");
            }
            other => panic!("expected opening rapid, got {other:?}"),
        }
        assert!(
            !segs.iter().any(|s| s.to()[0].abs() < 1e-6 && s.to()[1].abs() < 1e-6),
            "must never detour through stock origin (0, 0): {segs:?}"
        );
    }
}

/// Test-only readout of a finished path's clearance moves.
///
/// Every planner goes through [`PathBuilder::reenter`] at a level boundary, and a boundary that
/// lifts the cutter only to put it straight back down on the same X/Y is air: it cuts nothing and
/// costs the program a rise at rapid rate and a descent at the plunge rate. The ops' tests assert
/// on these counts rather than on move numbers, so the check survives any change to how a plan is
/// shaped.
#[cfg(test)]
pub(crate) mod test_support {
    use crate::geom::P3;
    use crate::model::Segment;

    const EPS: f64 = 1e-6;

    /// The clearance moves in one emitted path.
    #[derive(Debug, Default)]
    pub struct Clearance {
        /// Rapids that end above the stock top (`z > 0`).
        pub up: usize,
        /// Rapids that take the cutter from below `safe_z` to at or above it without moving in
        /// XY: the cutter was in the material and is now clear of it.
        pub lift: usize,
        /// Indices of the `lift`s that the very next move undoes at the same X/Y — up, and
        /// straight back down. Empty is the correct answer for every op.
        pub air: Vec<usize>,
    }

    /// Measure `segments` against `safe_z`.
    pub fn clearance(segments: &[Segment], safe_z: f64) -> Clearance {
        let mut out = Clearance::default();
        let mut prev = P3::new(0.0, 0.0, 0.0);
        // A lift out of the cut is always preceded by a cutting move. The path's first moves are
        // positioning — retract, then across to the start — and the cutter is not in the material
        // for any of them, however vertical they look from the builder's implicit origin.
        let mut was_cut = false;
        for (i, seg) in segments.iter().enumerate() {
            let to = P3::from_array(seg.to());
            if matches!(seg, Segment::Rapid { .. }) && to.z > EPS {
                out.up += 1;
                let vertical = prev.dist_xy(to) <= EPS;
                if was_cut
                    && vertical
                    && prev.z < safe_z - EPS
                    && to.z >= safe_z - EPS
                {
                    out.lift += 1;
                    if let Some(next) = segments.get(i + 1) {
                        let down = P3::from_array(next.to());
                        if down.z < to.z - EPS && down.dist_xy(to) <= EPS {
                            out.air.push(i);
                        }
                    }
                }
            }
            was_cut = seg.is_cut();
            prev = to;
        }
        out
    }
}
/// Forced clearance at an already swept point. Do not coalesce the same-XY
/// lift as an ordinary link, or accelerate the descent through loose chips.
pub(crate) fn shed_chips(out: &mut Vec<crate::model::Segment>, [x, y, z]: [f64; 3], safe: f64, plunge: f64) {
    use crate::model::Segment;
    out.push(Segment::Rapid { to: [x, y, safe] });
    out.push(Segment::Feed { to: [x, y, z], feed: plunge, air_reentry: true });
}
