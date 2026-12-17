//! Circle milling (boring): a round hole cut by a cutter smaller than the hole.
//!
//! Drilling needs a tool the size of the hole — which is why a job either owns a drill
//! for every hole size or pockets the odd one out. A bore does not: the cutter helixes
//! down the middle of the hole to clear the core, then steps out to the wall in
//! `stepover` rings at every depth. Any hole larger than the cutter comes out round,
//! with one tool, and the wall is where the drawing says it is.
//!
//! The finish pass is the other half of it. `radial_stock` leaves the wall oversize on
//! the rough rings and a second set of rings, cut at the finished radius, takes it off.
//! In foam and plastic that is mostly a surface question; in metal it is the whole
//! reason the operation exists.
//!
//! Rings are cut from the floor upwards. The first pass down the middle is whatever entry the
//! [`crate::entry`] planner found for the hole: a helix where the cutter has room to wind down,
//! a ramp where it has a straight run, and a straight plunge where it has neither and the
//! material allows one — a hole only slightly larger than the cutter, which is bored to size by
//! the single step-out ring that follows.

use crate::emit::PathBuilder;
use crate::direction::{CutSense, DirectionPolicy, DirectionReport};
use crate::entry::{self, EntryMode, EntryRequest, DEFAULT_RAMP_ANGLE_DEG};
use crate::error::{Error, Result};
use crate::geom::P2;
use crate::model::{OpType, Operation};
use crate::ops::{Reach, allows_plunge, check, finish_with, z_levels_from};
use crate::order::nearest_neighbour_order;
use crate::tool::{Settings, Tool};

/// One hole to bore: its centre and its finished diameter, in the stock frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hole {
    pub centre: P2,
    pub diameter: f64,
}

impl Hole {
    pub fn new(centre: P2, diameter: f64) -> Self {
        Hole { centre, diameter }
    }
}

#[derive(Clone, Debug)]
pub struct BoreRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The holes to bore. Each must be larger than the cutter.
    pub holes: &'a [Hole],
    /// Hole floor, negative.
    pub depth: f64,
    /// Material left on the wall by the rough rings, mm. Zero when there is no finish
    /// pass: the rough rings then cut to size themselves.
    pub radial_stock: f64,
    /// Cut the finished wall after the rough rings.
    pub finish: bool,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    /// The **cutter's** own limit, when the caller knows one: a flute that cannot reach the
    /// entry's depth, or a number nobody stated. It is carried into every
    /// [`crate::entry::EntryRecord`] so the plan prints the tool limit that forced a plunge,
    /// rather than blaming the geometry for a gap in the tool's description.
    pub entry_limit: Option<String>,
    /// Material name, used only for the plunge policy.
    pub material: String,
    /// How the spindle turns and which way each ring is asked to cut. Defaults to `M3` and
    /// climb, which walks every ring counter-clockwise: the material of a bore lies outside its
    /// rings (on the right of CCW travel).
    pub policy: DirectionPolicy,
    /// What the stock already is where this operation cuts: the surface it starts at and the
    /// room its shank has beside the wall. [`Reach::default`] is the pristine blank.
    pub reach: Reach,
    /// End of the previous operation in this setup, when known.
    pub incoming: Option<P2>,
    pub fast_return: bool,
}

impl<'a> BoreRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        holes: &'a [Hole],
        depth: f64,
    ) -> Self {
        BoreRequest {
            id: id.into(),
            tool,
            settings,
            holes,
            depth,
            radial_stock: 0.0,
            finish: true,
            entry: EntryMode::default(),
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            entry_limit: None,
            material: String::new(),
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
            incoming: None,
            fast_return: true,
        }
    }
}

/// Coincident holes with matching diameter are deduplicated; conflicting concentric diameters
/// at the same centre are rejected explicitly rather than silently dropping one.
fn dedupe(id: &str, holes: &[Hole], tol: f64) -> Result<Vec<Hole>> {
    let mut out: Vec<Hole> = Vec::with_capacity(holes.len());
    for h in holes {
        if let Some(existing) = out.iter().find(|o| o.centre.dist(h.centre) <= tol) {
            if (existing.diameter - h.diameter).abs() > 0.05 {
                return Err(Error::geometry(format!(
                    "{id}: conflicting concentric bore diameters ⌀{:.3} and ⌀{:.3} at ({:.3}, {:.3}) — \
                     split them into separate operations",
                    existing.diameter, h.diameter, h.centre.x, h.centre.y
                )));
            }
            continue;
        }
        out.push(*h);
    }
    Ok(out)
}

pub fn plan(req: &BoreRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    let settings = req.settings;
    check(&req.id, tool, &settings, req.depth, req.reach)?;
    if req.holes.is_empty() {
        return Err(Error::geometry(format!("{}: no holes to bore", req.id)));
    }
    if !req.radial_stock.is_finite() || req.radial_stock < 0.0 {
        return Err(Error::config(format!(
            "{}: radial stock must be zero or positive, got {}",
            req.id, req.radial_stock
        )));
    }

    let tool_r = tool.diameter / 2.0;
    for h in req.holes {
        if !h.centre.x.is_finite() || !h.centre.y.is_finite() {
            return Err(Error::config(format!(
                "{}: hole centre must be finite, got ({}, {})",
                req.id, h.centre.x, h.centre.y
            )));
        }
        if !h.diameter.is_finite() || h.diameter <= 0.0 {
            return Err(Error::config(format!(
                "{}: hole diameter must be positive, got {}",
                req.id, h.diameter
            )));
        }
    }
    let holes = dedupe(&req.id, req.holes, 1e-3)?;
    for h in &holes {
        // A cutter that does not fit in the hole cannot enter it. Saying so is better
        // than emitting a path that rubs the wall away before the first ring.
        if h.diameter <= tool.diameter + 1e-9 {
            return Err(Error::config(format!(
                "{}: hole ⌀{} at ({:.3}, {:.3}) is not bigger than the ⌀{} cutter; drill it instead of boring it",
                req.id, h.diameter, h.centre.x, h.centre.y, tool.diameter
            )));
        }
    }

    let surface_open = req.reach.surface.is_finite() && req.reach.surface <= req.depth + 1e-6;
    let already_open = surface_open && req.entry != EntryMode::Helix;
    let start_z = if already_open {
        req.depth
    } else if surface_open {
        // Explicit helix requested into a column already opened (e.g. opposing rotary breakthrough):
        // start the helix ~2.5 stepdowns above target depth so the cutter spirals cleanly through any
        // flip mismatch or plastic membrane instead of plunging straight down.
        (req.depth + req.settings.stepdown * 2.5).min(0.0)
    } else if req.reach.surface.is_finite() && req.reach.surface < -1e-6 {
        req.reach.surface
    } else {
        0.0
    };
    let levels = if already_open {
        vec![req.depth]
    } else {
        z_levels_from(start_z, req.depth, settings.stepdown)?
    };
    let order = order_permutation(&holes, req.incoming);

    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(true);
    b.retract()?;

    let mut report = DirectionReport::new(&req.policy);
    // One entry record per hole: this is what the plan quotes when the operator asks why a hole
    // plunged instead of spiralling in.
    let mut entries: Vec<crate::entry::EntryRecord> = Vec::new();
    // A bore's material lies outside its rings, like a pocket's: M3 climb is counter-clockwise.
    let clockwise = !req.policy.walk_counter_clockwise(false);
    let sense = req.policy.sense_of(false, !clockwise);

    for i in order {
        let Some(hole) = holes.get(i).copied() else {
            continue;
        };
        bore_one(&mut b, req, hole, start_z, already_open, &levels, tool_r, clockwise, &sense, &mut report, &mut entries)?;
    }

    b.retract()?;
    b.validate()?;
    let mut op = finish_with(&req.id, OpType::Bore, tool, settings, b.into_segments(), Some(report));
    op.entries = entries;
    Ok(op)
}

/// Nearest-neighbour from the first hole, so the cutter does not tour the plate.
fn order_permutation(holes: &[Hole], incoming: Option<P2>) -> Vec<usize> {
    let points: Vec<P2> = holes.iter().map(|h| h.centre).collect();
    nearest_neighbour_order(incoming.or_else(|| points.first().copied()), &points)
}

#[allow(clippy::too_many_arguments)]
fn bore_one(
    b: &mut PathBuilder,
    req: &BoreRequest<'_>,
    hole: Hole,
    start_z: f64,
    already_open: bool,
    levels: &[f64],
    tool_r: f64,
    clockwise: bool,
    sense: &CutSense,
    report: &mut DirectionReport,
    entries: &mut Vec<crate::entry::EntryRecord>,
) -> Result<()> {
    let hole_r = hole.diameter / 2.0;
    // Where the cutter's centre goes for the finished wall, and the wall the rough
    // rings are allowed to reach.
    let wall_r = hole_r - tool_r;
    if req.radial_stock > 1e-6 && wall_r - req.radial_stock <= 1e-6 {
        return Err(Error::config(format!(
            "{}: radial allowance {:.3} mm leaves no room for ⌀{:.3} cutter inside ⌀{:.3} bore at ({:.3}, {:.3})",
            req.id, req.radial_stock, req.tool.diameter, hole.diameter, hole.centre.x, hole.centre.y
        )));
    }
    let rough_r = (wall_r - req.radial_stock).max(0.0);

    let region = crate::ops::drill::hole_region(hole.centre, hole.diameter, 1e-4);
    if region.is_empty() {
        return Err(Error::geometry(format!(
            "{}: hole at ({:.3}, {:.3}) has no area to bore",
            req.id, hole.centre.x, hole.centre.y
        )));
    }
    let allowed = region.inflate(-(tool_r + req.radial_stock));

    let tool_d = req.tool.diameter.max(1e-6);
    let nom_feed = req.settings.feed;

    if already_open {
        // The hole column is already cleared down to `req.depth`: bypass entry fitting (no
        // spurious entry-fit error or phantom helix turns) and step cleanly at plunge feed.
        entries.push(crate::entry::EntryRecord {
            mode: EntryMode::Plunge,
            at: [hole.centre.x, hole.centre.y],
            drop_mm: 0.0,
            helix_radius: 0.0,
            helix_pitch: 0.0,
            angle_deg: 90.0,
            turns: 0,
            why: "hole already open to target depth: descended in open air at plunge feed".to_string(),
        });
        b.hop_to(hole.centre)?;
        b.feed_to(crate::geom::P3::at(hole.centre, req.depth), req.settings.plunge)?;
        if rough_r >= 1e-6 {
            let raw_feed = super::engagement_feed_for(&req.settings, 0.35, &req.material);
            let ring_feed = if !req.settings.pin_feed && rough_r < tool_r {
                raw_feed.min(nom_feed)
            } else {
                raw_feed
            };
            b.set_feed(Some(ring_feed));
            cut_ring(b, hole.centre, rough_r, req.depth, clockwise)?;
            report.pass(*sense, std::f64::consts::TAU * rough_r.abs());
        }
    } else {
        let entry_stepdown = req.settings.stepdown.min((start_z - req.depth).max(1e-3));
        let entry_request = EntryRequest {
            region: &region,
            allowed: &allowed,
            tool_radius: tool_r,
            stepdown: entry_stepdown,
            ramp_angle_deg: req.ramp_angle_deg,
            mode: req.entry,
            allow_plunge: allows_plunge(&req.material),
            towards: Some(hole.centre),
        };
        let entry_plan = entry::plan(&entry_request)?;
        // Recorded before the moves are cut, so the record and the path are the same decision:
        // a Helix spans the full bore drop `start_z - req.depth`, whereas Ramp/Plunge descend one
        // `entry_stepdown` level at a time so their reported ramp angle matches the executed slope.
        let record_drop = if entry_plan.mode == EntryMode::Ramp {
            entry_stepdown
        } else {
            (start_z - req.depth).max(0.0)
        };
        entries.push(crate::entry::EntryRecord::of(&entry_request, &entry_plan, record_drop, req.entry_limit.as_deref()));

        let start_r = entry_plan.helix_radius.max(0.0);
        let radii = ring_radii(&req.id, start_r, rough_r, req.settings.stepover)?;
        let expand_radii: Vec<f64> = radii.iter().copied().filter(|&r| r > start_r + 1e-6).collect();
        let safe_pilot_xy = if req.fast_return { entry_plan.arrival() }
            else if entry_plan.point.dist(hole.centre) <= tool_r { hole.centre } else { entry_plan.point };

        if entry_plan.mode == EntryMode::Helix {
            // Helical pilot clears the full central cylinder from `start_z` down to `req.depth`
            // at the exact planned ramp angle; then expand outer rings TOP-DOWN inside that pilot.
            if start_z < -1e-6 {
                b.hop_to(entry_plan.arrival())?;
                b.feed_to(crate::geom::P3::at(entry_plan.arrival(), start_z), req.settings.plunge)?;
            } else {
                b.hop_to(hole.centre)?;
            }
            entry::helix(b, &entry_plan, start_z, req.depth)?;

            if expand_radii.is_empty() {
                if rough_r >= 1e-6 {
                    let raw_feed = super::engagement_feed_for(&req.settings, 0.35, &req.material);
                    let ring_feed = if !req.settings.pin_feed && rough_r < tool_r {
                        raw_feed.min(nom_feed)
                    } else {
                        raw_feed
                    };
                    b.set_feed(Some(ring_feed));
                    cut_ring(b, hole.centre, rough_r, req.depth, clockwise)?;
                    report.pass(*sense, std::f64::consts::TAU * rough_r.abs());
                }
            } else {
                let top_z = levels[0];
                if (top_z - req.depth).abs() > 1e-6 {
                    b.set_feed(None);
                    b.feed(crate::geom::P3::at(safe_pilot_xy, req.depth))?;
                    b.feed(crate::geom::P3::at(safe_pilot_xy, top_z))?;
                }
                for (li, z) in levels.iter().copied().enumerate() {
                    if li > 0 {
                        b.set_feed(None);
                        let prev_z = levels[li - 1];
                        b.feed(crate::geom::P3::at(safe_pilot_xy, prev_z))?;
                        // The pilot's flat bottom turn swept this exact XY to full depth.
                        let to = crate::geom::P3::at(safe_pilot_xy, z);
                        if req.fast_return {
                            b.air_reenter_to(to)?;
                        } else {
                            b.feed_to(to, req.settings.plunge)?;
                        }
                    }
                    let mut prev_r = start_r;
                    let is_bottom = (z - req.depth).abs() <= 1e-6;
                    if is_bottom && start_r >= 1e-6 {
                        let raw_feed = super::engagement_feed_for(&req.settings, 0.35, &req.material);
                        let ring_feed = if !req.settings.pin_feed && start_r < tool_r {
                            raw_feed.min(nom_feed)
                        } else {
                            raw_feed
                        };
                        b.set_feed(Some(ring_feed));
                        cut_ring(b, hole.centre, start_r, z, clockwise)?;
                        report.pass(*sense, std::f64::consts::TAU * start_r.abs());
                    }
                    for &r in &expand_radii {
                        let dr = if prev_r <= 1e-4 {
                            (2.0 * r).min(tool_d)
                        } else {
                            (r - prev_r).max(0.0).min(tool_d)
                        };
                        let ae_ratio = if dr <= 1e-4 { 0.35 } else { (dr / tool_d).clamp(0.05, 1.0) };
                        let raw_feed = super::engagement_feed_for(&req.settings, ae_ratio, &req.material);
                        let ring_feed = if !req.settings.pin_feed && r < tool_r {
                            raw_feed.min(nom_feed)
                        } else {
                            raw_feed
                        };
                        b.set_feed(Some(ring_feed));
                        cut_ring(b, hole.centre, r, z, clockwise)?;
                        report.pass(*sense, std::f64::consts::TAU * r.abs());
                        prev_r = r;
                    }
                }
            }
        } else {
            // Ramp or Plunge entry: descend strictly ONE stepdown level at a time (`prev_z -> z`)
            // so ramps always honour the planned `ramp_angle_deg` and never leave an uncut wedge
            // beneath a multi-level ramp before expanding rings at `z`.
            b.hop_to(entry_plan.arrival())?;
            if start_z < -1e-6 {
                b.feed_to(crate::geom::P3::at(entry_plan.arrival(), start_z), req.settings.plunge)?;
            }
            let mut prev_z = start_z;
            for z in levels.iter().copied() {
                b.set_feed(None);
                match entry_plan.mode {
                    EntryMode::Ramp => {
                        b.feed(crate::geom::P3::at(entry_plan.arrival(), prev_z))?;
                        entry::ramp(b, &entry_plan, prev_z, z)?;
                    }
                    EntryMode::Plunge | EntryMode::Auto | EntryMode::Helix => {
                        b.feed(crate::geom::P3::at(entry_plan.point, prev_z))?;
                        b.feed_to(crate::geom::P3::at(entry_plan.point, z), req.settings.plunge)?;
                    }
                }
                let mut prev_r = 0.0_f64;
                for &r in &radii {
                    let dr = if prev_r <= 1e-4 {
                        (2.0 * r).min(tool_d)
                    } else {
                        (r - prev_r).max(0.0).min(tool_d)
                    };
                    let ae_ratio = if dr <= 1e-4 { 0.35 } else { (dr / tool_d).clamp(0.05, 1.0) };
                    let raw_feed = super::engagement_feed_for(&req.settings, ae_ratio, &req.material);
                    let ring_feed = if !req.settings.pin_feed && r < tool_r {
                        raw_feed.min(nom_feed)
                    } else {
                        raw_feed
                    };
                    b.set_feed(Some(ring_feed));
                    cut_ring(b, hole.centre, r, z, clockwise)?;
                    report.pass(*sense, std::f64::consts::TAU * r.abs());
                    prev_r = r;
                }
                prev_z = z;
            }
        }
    }

    if req.finish && req.radial_stock > 0.0 && wall_r > 0.0 {
        // Light radial finishing allowance, top-down: return to cleared bore centre before lifting
        // or stepping between Z levels so the cutter never drags vertically across the finish wall.
        b.set_feed(None);
        let cur_z = b.position().map_or(req.depth, |p| p.z);
        let top_z = levels[0];
        if (top_z - cur_z).abs() > 1e-6 {
            b.feed(crate::geom::P3::at(hole.centre, cur_z))?;
            b.feed(crate::geom::P3::at(hole.centre, top_z))?;
        }
        for (li, z) in levels.iter().copied().enumerate() {
            if li > 0 {
                b.feed(crate::geom::P3::at(hole.centre, levels[li - 1]))?;
                let to = crate::geom::P3::at(hole.centre, z);
                if req.fast_return && req.tool.is_flat() {
                    b.air_reenter_to(to)?;
                } else {
                    b.feed_to(to, req.settings.plunge)?;
                }
            }
            cut_ring(b, hole.centre, wall_r, z, clockwise)?;
            report.pass(*sense, std::f64::consts::TAU * wall_r);
        }
    }
    b.set_feed(None);

    b.retract()?;
    Ok(())
}

/// Radii to step through, from the core the entry cleared out to the wall.
fn ring_radii(id: &str, start: f64, wall: f64, stepover: f64) -> Result<Vec<f64>> {
    if wall <= start + 1e-9 {
        return Ok(vec![wall.max(0.0)]);
    }
    let step = stepover.max(1e-3);
    let mut out = Vec::new();
    let mut r = start.max(0.0);
    let mut guard = 0;
    while r < wall - 1e-9 {
        out.push(r);
        r += step;
        guard += 1;
        if guard > 100_000 {
            return Err(Error::geometry(format!(
                "{id}: bore expansion from r={start:.3} to r={wall:.3} at stepover {step:.4} mm exceeds 100,000 radial passes"
            )));
        }
    }
    out.push(wall);
    Ok(out)
}

/// One full circle at `radius`, cut at constant `z`.
///
/// The points are dense and handed to [`PathBuilder::feed_polyline`], which fits the
/// contract's arcs back out of them: the post gets `G2`/`G3`, not a hundred chords.
fn cut_ring(b: &mut PathBuilder, centre: P2, radius: f64, z: f64, clockwise: bool) -> Result<()> {
    let r = radius.abs();
    if r < 1e-6 {
        // A zero-radius ring is the cutter spinning in place: nothing to cut.
        return Ok(());
    }
    // Adaptive chord density holding <= 0.002 mm sagitta error (16..=72 segments): avoids
    // emitting 72 tiny 8-micron chords around a 0.10 mm bore orbit while keeping large circles smooth.
    const SAGITTA_MM: f64 = 0.002;
    let segments: usize = if r <= SAGITTA_MM * 2.0 {
        16
    } else {
        let half_angle = (1.0 - (SAGITTA_MM / r).min(0.5)).acos();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = (std::f64::consts::TAU / (2.0 * half_angle)).ceil() as usize;
        n.clamp(16, 72)
    };
    let mut pts = Vec::with_capacity(segments + 1);
    for i in 0..=segments {
        #[allow(clippy::cast_precision_loss)]
        let turn = i as f64 / segments as f64;
        let a = std::f64::consts::TAU * if clockwise { -turn } else { turn };
        pts.push(centre + P2::polar(r, a));
    }
    let feed = b.settings().feed;
    b.feed_polyline(&pts, z)?;
    // feed_polyline cuts at the operation's feed; restate it for the next call's arclength.
    let _ = feed;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Segment;
    use crate::tool::{Tool, ToolType};

    fn mill() -> Tool {
        let mut t = Tool::new("T1", ToolType::Flat, 3.175);
        t.flute_length = 12.0;
        t
    }

    fn holes(diameter: f64) -> Vec<Hole> {
        vec![
            Hole::new(P2::new(0.0, 0.0), diameter),
            Hole::new(P2::new(30.0, 0.0), diameter),
        ]
    }

    fn cut_points(op: &Operation) -> Vec<[f64; 3]> {
        op.segments
            .iter()
            .filter(|s| s.is_cut())
            .map(Segment::to)
            .collect()
    }

    fn max_radius(op: &Operation, centre: P2, upto_z: f64) -> f64 {
        cut_points(op)
            .iter()
            .filter(|p| (p[2] - upto_z).abs() < 1e-6)
            .map(|p| P2::new(p[0], p[1]).dist(centre))
            .fold(0.0_f64, f64::max)
    }

    #[test]
    fn wave11_bore_reenters_the_exact_pilot_column() {
        let tool = mill();
        let holes = holes(12.);
        let mut req = BoreRequest::new("bore", &tool, Settings::default(), &holes, -3.);
        req.incoming = Some(holes[1].centre);
        let op = plan(&req).unwrap();
        assert!(op.segments[0].to()[0] > 20.);
        assert!(op.segments.windows(2).any(|w|matches!(w[1],Segment::Feed{air_reentry:true,feed,..}
            if feed>req.settings.plunge && w[0].to()[..2]==w[1].to()[..2] && w[1].to()[2]<w[0].to()[2])));
    }

    #[test]
    fn a_hole_bigger_than_the_cutter_is_bored_round() {
        let tool = mill();
        let h = holes(20.0);
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -8.0);
        let op = plan(&req).expect("plan");
        assert_eq!(op.kind, OpType::Bore);
        assert!((op.min_z() + 8.0).abs() < 1e-9, "reached the floor");
        // Both holes were bored.
        let near_first = cut_points(&op)
            .iter()
            .filter(|p| P2::new(p[0], p[1]).dist(P2::new(0.0, 0.0)) < 15.0)
            .count();
        let near_second = cut_points(&op)
            .iter()
            .filter(|p| P2::new(p[0], p[1]).dist(P2::new(30.0, 0.0)) < 15.0)
            .count();
        assert!(near_first > 0 && near_second > 0, "both holes cut");
    }

    #[test]
    fn every_cut_stays_inside_the_finished_wall() {
        let tool = mill();
        let h = vec![Hole::new(P2::ORIGIN, 20.0)];
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -8.0);
        let op = plan(&req).expect("plan");
        // The cutter centre may never be further out than hole radius minus tool radius.
        let limit = 10.0 - 1.5875 + 1e-6;
        for p in cut_points(&op) {
            let r = P2::new(p[0], p[1]).dist(P2::ORIGIN);
            assert!(r <= limit, "cut at radius {r} beyond the wall {limit}");
        }
    }

    #[test]
    fn a_hole_only_a_hair_larger_than_the_cutter_is_bored_to_size() {
        // The case that used to be refused: 0.225 mm of hole over the cutter leaves no room for
        // a helix (the entry wants 0.4·r) and none for a ramp, so the entry is a straight plunge
        // and the bore's one step-out ring has to take the last 0.1125 mm to the wall.
        let tool = mill();
        let h = vec![Hole::new(P2::ORIGIN, 3.4)];
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -6.0);
        let op = plan(&req).expect("a snug hole is bored, not refused");
        assert!((op.min_z() + 6.0).abs() < 1e-9, "reached the floor");
        // The step-out ring's radius is the annulus: cutter centre 0.1125 from the hole's axis, so
        // the cutter's edge lands on Ø3.4 rather than leaving 0.1125 mm of wall standing.
        let ring = max_radius(&op, P2::ORIGIN, -6.0);
        assert!((ring - 0.1125).abs() < 1e-3, "the ring takes the wall to size: {ring}");
        for p in cut_points(&op) {
            let r = P2::new(p[0], p[1]).dist(P2::ORIGIN);
            assert!(r <= 0.1125 + 1e-6, "cut at radius {r} beyond the annulus");
        }
    }

    #[test]
    fn a_hole_the_size_of_the_cutter_is_refused() {
        let tool = mill();
        let h = vec![Hole::new(P2::ORIGIN, 3.175)];
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -5.0);
        match plan(&req) {
            Err(Error::Config(m)) => assert!(m.contains("drill it"), "{m}"),
            other => panic!("expected a config error, got {other:?}"),
        }
    }

    #[test]
    fn radial_stock_leaves_the_wall_oversize() {
        let tool = mill();
        let h = vec![Hole::new(P2::ORIGIN, 20.0)];
        let mut req = BoreRequest::new("b1", &tool, Settings::default(), &h, -8.0);
        req.radial_stock = 0.5;
        req.finish = false;
        let op = plan(&req).expect("plan");
        // The widest ring the rough pass cuts sits `radial_stock` inside the wall.
        let widest = cut_points(&op)
            .iter()
            .map(|p| P2::new(p[0], p[1]).dist(P2::ORIGIN))
            .fold(0.0_f64, f64::max);
        let expected = 10.0 - 1.5875 - 0.5;
        assert!(
            (widest - expected).abs() < 0.02,
            "rough wall at {widest}, expected about {expected}"
        );
    }

    #[test]
    fn the_finish_pass_cuts_the_wall_the_rough_pass_left() {
        let tool = mill();
        let h = vec![Hole::new(P2::ORIGIN, 20.0)];
        let mut req = BoreRequest::new("b1", &tool, Settings::default(), &h, -8.0);
        req.radial_stock = 0.5;
        let op = plan(&req).expect("plan");
        let wall = 10.0 - 1.5875;
        let widest = cut_points(&op)
            .iter()
            .map(|p| P2::new(p[0], p[1]).dist(P2::ORIGIN))
            .fold(0.0_f64, f64::max);
        assert!(
            (widest - wall).abs() < 0.02,
            "finish wall at {widest}, expected {wall}"
        );
        assert!(max_radius(&op, P2::ORIGIN, -8.0) > wall - 0.02);
    }

    #[test]
    fn without_a_finish_pass_the_wall_is_not_recut() {
        let tool = mill();
        let h = vec![Hole::new(P2::ORIGIN, 20.0)];
        let mut req = BoreRequest::new("b1", &tool, Settings::default(), &h, -8.0);
        req.radial_stock = 0.5;
        req.finish = false;
        let op = plan(&req).expect("plan");
        let widest = cut_points(&op)
            .iter()
            .map(|p| P2::new(p[0], p[1]).dist(P2::ORIGIN))
            .fold(0.0_f64, f64::max);
        assert!(
            widest <= 10.0 - 1.5875 - 0.5 + 1e-3,
            "cut past the oversize wall at {widest}"
        );
    }

    #[test]
    fn every_rapid_is_at_or_above_the_safe_plane() {
        let tool = mill();
        let h = holes(16.0);
        let settings = Settings::default();
        let req = BoreRequest::new("b1", &tool, settings, &h, -6.0);
        let op = plan(&req).expect("plan");
        for seg in &op.segments {
            if let Segment::Rapid { to } = seg {
                assert!(to[2] >= settings.safe_z - 1e-9, "rapid at z={}", to[2]);
            }
        }
    }

    #[test]
    fn holes_are_visited_by_nearest_neighbour_not_by_file_order() {
        let tool = mill();
        // Deliberately out of order: the far hole is listed before its neighbours.
        let cents = [
            P2::new(0.0, 0.0),
            P2::new(50.0, 50.0),
            P2::new(6.0, 0.0),
            P2::new(0.0, 6.0),
        ];
        let h: Vec<Hole> = cents.iter().map(|c| Hole::new(*c, 12.0)).collect();
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -5.0);
        let op = plan(&req).expect("plan");
        // Which hole each cut point belongs to, in the order the file visits them.
        let mut seen: Vec<usize> = Vec::new();
        for p in cut_points(&op) {
            let q = P2::new(p[0], p[1]);
            let mut best = 0usize;
            let mut best_d = f64::MAX;
            for (i, c) in cents.iter().enumerate() {
                let d = q.dist(*c);
                if d < best_d {
                    best_d = d;
                    best = i;
                }
            }
            if seen.last() != Some(&best) {
                seen.push(best);
            }
        }
        assert_eq!(seen.first().copied(), Some(0), "starts at the first hole");
        // The next hole is a neighbour, not the far corner.
        let second = seen.get(1).copied().unwrap_or(1);
        assert!(second == 2 || second == 3, "went to the far hole: {seen:?}");
    }

    #[test]
    fn duplicate_holes_are_bored_once() {
        let tool = mill();
        let h = vec![
            Hole::new(P2::new(1.0, 1.0), 12.0),
            Hole::new(P2::new(1.0 + 1e-9, 1.0), 12.0),
        ];
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -5.0);
        let op = plan(&req).expect("plan");
        let max_r = cut_points(&op)
            .iter()
            .map(|p| P2::new(p[0], p[1]).dist(P2::new(1.0, 1.0)))
            .fold(0.0_f64, f64::max);
        // One hole's worth of rings, never a second pass at a distant centre.
        assert!(max_r < 12.0, "{max_r}");
    }

    #[test]
    fn no_holes_is_an_error() {
        let tool = mill();
        let h: Vec<Hole> = Vec::new();
        let req = BoreRequest::new("b1", &tool, Settings::default(), &h, -5.0);
        assert!(matches!(plan(&req), Err(Error::Geometry(_))));
    }

    #[test]
    fn ring_radii_step_out_and_finish_on_the_wall() {
        let r = ring_radii("test", 2.0, 6.0, 2.0).unwrap();
        assert_eq!(r.first().copied(), Some(2.0));
        assert_eq!(r.last().copied(), Some(6.0));
        assert!((r.len() as f64 - 3.0).abs() < 1e-9, "{r:?}");
        // A wall inside the core is one ring at the wall, never a negative radius.
        assert_eq!(ring_radii("test", 5.0, 2.0, 1.0).unwrap(), vec![2.0]);
    }

    #[test]
    fn small_bore_does_not_boost_above_nominal_and_pinned_feed_is_exact() {
        // Round 3 [Finding 3]: Ø2.20 mm bore with Ø2.00 mm mill has orbit radius 0.10 mm < tool_r 1.0 mm.
        // Chip-thinning boost MUST be capped at nominal (540 mm/min), never accelerated to 729 mm/min!
        let mut t2 = Tool::new("T2", ToolType::Flat, 2.0);
        t2.flute_length = 10.0;
        let small_settings = Settings {
            feed: 540.0,
            plunge: 260.0,
            stepdown: 0.6,
            stepover: 0.6,
            ..Settings::default()
        };
        let small_holes = vec![Hole::new(P2::ORIGIN, 2.20)];
        let mut req = BoreRequest::new("small-bore", &t2, small_settings, &small_holes, -2.0);
        req.material = "aluminum_6061".to_string();
        let op = plan(&req).expect("small bore plans");
        let max_feed = op
            .segments
            .iter()
            .filter_map(|s| match s {
                Segment::Feed { feed, .. } => Some(*feed),
                Segment::Arc { feed, .. } => Some(feed.unwrap_or(op.settings.feed)),
                Segment::Rapid { .. } => None,
            })
            .fold(0.0_f64, f64::max);
        assert!(
            max_feed <= 540.0 + 1e-6,
            "small bore (r_orbit=0.10 < tool_r=1.0) must never boost above nominal 540, got {max_feed}"
        );

        // Round 3 [Finding 2]: large bore with `pin_feed: true` MUST run every cutting move at exact 333.0.
        let t1 = mill();
        let pinned = Settings {
            feed: 333.0,
            plunge: 111.0,
            stepdown: 1.0,
            stepover: 0.6,
            pin_feed: true,
            ..Settings::default()
        };
        let big_holes = vec![Hole::new(P2::ORIGIN, 12.0)];
        let mut preq = BoreRequest::new("pinned-bore", &t1, pinned, &big_holes, -2.0);
        preq.material = "aluminum_6061".to_string();
        let pop = plan(&preq).expect("pinned bore plans");
        for seg in &pop.segments {
            match seg {
                Segment::Feed { feed, .. } => assert!(
                    (*feed - 333.0).abs() < 1e-6 || (*feed - 111.0).abs() < 1e-6,
                    "pinned bore feed mutated to {feed}"
                ),
                Segment::Arc { feed, .. } => {
                    let f = feed.unwrap_or(pop.settings.feed);
                    assert!(
                        (f - 333.0).abs() < 1e-6 || (f - 111.0).abs() < 1e-6,
                        "pinned bore arc feed mutated to {f}"
                    );
                }
                Segment::Rapid { .. } => {}
            }
        }
    }

    #[test]
    fn bore_starts_from_reach_surface_instead_of_cutting_air() {
        let tool = Tool::new("T3", ToolType::Flat, 1.0);
        let mut settings = Settings::default();
        settings.stepdown = 0.5;
        settings.stepover = 0.45;
        let holes = [Hole { centre: P2::ORIGIN, diameter: 2.2 }];

        let full = plan(&BoreRequest::new("b-full", &tool, settings.clone(), &holes, -10.0)).expect("full bore");
        let mut from_shelf = BoreRequest::new("b-shelf", &tool, settings, &holes, -10.0);
        from_shelf.reach.surface = -6.0;
        let shelf = plan(&from_shelf).expect("shelf bore");

        assert!(
            shelf.feed_length() < full.feed_length() * 0.55,
            "starting bore at reach.surface = -6.0 must skip upper 6 mm of air: shelf {:.1} vs full {:.1}",
            shelf.feed_length(),
            full.feed_length()
        );
        assert!((shelf.min_z() - (-10.0)).abs() < 1e-6, "still reaches floor -10.0: {}", shelf.min_z());
    }

    #[test]
    fn bore_roughing_is_top_down_and_records_actual_drop() {
        let tool = mill();
        let mut settings = Settings::default();
        settings.stepdown = 2.0;
        settings.stepover = 1.5;
        let hs = vec![Hole::new(P2::new(0.0, 0.0), 12.0)];
        let mut req = BoreRequest::new("b-topdown", &tool, settings, &hs, -10.0);
        req.reach.surface = -2.0;
        req.material = "aluminum".to_string();
        let op = plan(&req).expect("bore plans");

        // Entry record drop must match actual drop (start_z - depth = 8.0 mm), not raw depth 10.0 mm.
        assert_eq!(op.entries.len(), 1);
        assert!(
            (op.entries[0].drop_mm - 8.0).abs() < 1e-6,
            "expected actual drop 8.0 mm, got {}",
            op.entries[0].drop_mm
        );

        // Collect Z heights of outer roughing moves (radius > 3.5 mm from hole centre): they must
        // visit Z levels monotonically top-down (non-increasing Z), never bottom-up!
        let mut outer_zs: Vec<f64> = Vec::new();
        for seg in &op.segments {
            let to = match seg {
                Segment::Feed { to, .. } | Segment::Arc { to, .. } => *to,
                Segment::Rapid { .. } => continue,
            };
            let r = to[0].hypot(to[1]);
            if r > 3.5 {
                if outer_zs.last().is_none_or(|&prev| (prev - to[2]).abs() > 1e-4) {
                    outer_zs.push(to[2]);
                }
            }
        }
        assert!(outer_zs.len() >= 3, "expected multiple Z expansion levels, got {outer_zs:?}");
        for w in outer_zs.windows(2) {
            assert!(
                w[1] <= w[0] + 1e-6,
                "bore roughing must step TOP-DOWN, not bottom-up: visited {outer_zs:?}"
            );
        }
    }

    #[test]
    fn bore_ramp_entry_descends_one_stepdown_at_a_time_within_ramp_angle() {
        let tool = mill();
        let mut settings = Settings::default();
        settings.stepdown = 1.0;
        settings.stepover = 1.5;
        let hs = vec![Hole::new(P2::new(0.0, 0.0), 16.0)];
        let mut req = BoreRequest::new("b-ramp", &tool, settings, &hs, -6.0);
        req.entry = EntryMode::Ramp;
        req.ramp_angle_deg = 10.0;
        req.material = "aluminum".to_string();
        let op = plan(&req).expect("ramp bore plans");
        let mut prev = [0.0_f64; 3];
        let mut has_prev = false;
        let mut saw_ramp = false;
        for seg in &op.segments {
            match *seg {
                Segment::Rapid { to } => {
                    prev = to;
                    has_prev = true;
                }
                Segment::Feed { to, .. } | Segment::Arc { to, .. } => {
                    if has_prev {
                        let dxy = (to[0] - prev[0]).hypot(to[1] - prev[1]);
                        let dz = prev[2] - to[2];
                        if dxy > 1e-3 && dz > 1e-3 {
                            saw_ramp = true;
                            let deg = (dz / dxy).atan().to_degrees();
                            assert!(
                                deg <= req.ramp_angle_deg + 1.5,
                                "ramp bore move exceeded requested {}° angle: got {deg:.1}° (dxy={dxy:.3}, dz={dz:.3})",
                                req.ramp_angle_deg
                            );
                        }
                    }
                    prev = to;
                    has_prev = true;
                }
            }
        }
        assert!(saw_ramp, "expected angled ramp descent moves in ramp bore");
        assert_eq!(op.entries.len(), 1);
        assert!(
            op.entries[0].angle_deg <= req.ramp_angle_deg + 1.5,
            "EntryRecord angle must match per-level ramp ({}°), got {:.1}°",
            req.ramp_angle_deg,
            op.entries[0].angle_deg
        );
    }
}
