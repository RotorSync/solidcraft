//! A cut along a path the caller drew: a line, an arc, a sketch curve.
//!
//! Every other operation in this crate is *area*-shaped — it is given a boundary and works out
//! where the cutter has to go to clear what is inside it. A trace is the other way round: the
//! caller states the path, and the cutter follows it. That is what makes "I'll do the path myself"
//! possible at all: a slot's centreline, an arc drawn in a sketch, the edge of a body, a scribed
//! line round a template — none of those is the boundary of an area, and a contour cannot cut one.
//!
//! ## What the caller's path means
//!
//! The path is the **geometry**, in the order it is to be cut, in the stock frame. Where the
//! cutter's centre runs relative to it is [`TraceSide`]:
//!
//! * [`TraceSide::On`] — down the line itself (a centreline slot; the groove ends up one cutter
//!   wide and straddles the drawing).
//! * [`TraceSide::Left`] / [`TraceSide::Right`] — offset by the cutter's radius plus any stock
//!   left standing, on the left or the right **of the direction of travel**. This is the same
//!   handedness a `G41`/`G42` would have, done here in geometry so the post never sees a
//!   compensation code.
//!
//! The offset is exact: a line moves sideways by the radius, an arc's radius grows or shrinks by
//! it about the same centre, so a traced arc stays an arc and is posted as `G2`/`G3`.
//!
//! ## Entry and leads
//!
//! The cutter has to get to the start of the path and down to depth before it cuts. [`EntryMode`]
//! says how: a straight [`EntryMode::Plunge`], or a [`EntryMode::Ramp`] that descends along the
//! path over `stepdown / tan(angle)` of it. [`EntryMode::Auto`] ramps in a material that will not
//! take a plunge (aluminium, steel, brass — see [`crate::ops::allows_plunge`]) and plunges in one
//! that will.
//!
//! A [`Lead`] puts the descent *off* the finished line: an arc (or a straight) tangent to the path
//! at its start, cut at depth, so the wall is entered along a curve instead of being plunged into.
//! The lead-in's geometry is exact and is emitted as an arc where it is one, so the file shows the
//! arc the operator asked for.

use std::f64::consts::FRAC_PI_2;

use crate::emit::PathBuilder;
use crate::entry::{EntryMode, DEFAULT_RAMP_ANGLE_DEG};
use crate::error::{Error, Result};
use crate::geom::{Arc, P2, P3, Prim};
use crate::model::{OpType, Operation};
use crate::ops::{allows_plunge, check, finish, z_levels_from, Reach};
use crate::tool::{Settings, Tool};

/// Where the cutter's centre runs relative to the path it was given.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum TraceSide {
    /// Down the line itself.
    #[default]
    On,
    /// Offset to the left of the direction of travel.
    Left,
    /// Offset to the right of the direction of travel.
    Right,
}

impl TraceSide {
    pub fn as_str(self) -> &'static str {
        match self {
            TraceSide::On => "on",
            TraceSide::Left => "left",
            TraceSide::Right => "right",
        }
    }

    /// The signed offset, in the direction of the left normal of travel: 0, +d, -d.
    fn offset(self, d: f64) -> f64 {
        match self {
            TraceSide::On => 0.0,
            TraceSide::Left => d,
            TraceSide::Right => -d,
        }
    }

    pub fn parse(word: &str) -> Option<Self> {
        match word.trim().to_ascii_lowercase().as_str() {
            "on" | "centre" | "center" | "line" => Some(TraceSide::On),
            "left" => Some(TraceSide::Left),
            "right" => Some(TraceSide::Right),
            _ => None,
        }
    }
}

/// A lead-in or lead-out: how the cutter gets on and off the line it is cutting.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lead {
    pub kind: LeadKind,
    /// Radius of an arc lead, or length of a line lead, mm.
    pub size: f64,
    /// Which side of travel the lead curves away to; `None` is the side away from the material
    /// where the geometry knows one, and the left of travel where it does not.
    pub side: Option<LeadSide>,
}

/// Linear or circular lead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeadKind {
    Arc,
    Line,
}

/// Which side of travel a lead leaves to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeadSide {
    Left,
    Right,
}

impl Lead {
    pub fn arc(size: f64) -> Self {
        Lead { kind: LeadKind::Arc, size, side: None }
    }

    pub fn line(size: f64) -> Self {
        Lead { kind: LeadKind::Line, size, side: None }
    }

    fn validate(&self, id: &str, what: &str) -> Result<()> {
        if !self.size.is_finite() || self.size <= 0.0 {
            return Err(Error::config(format!(
                "{id}: {what}.size is the {} in mm, so it must be positive, got {}",
                match self.kind {
                    LeadKind::Arc => "arc radius",
                    LeadKind::Line => "line length",
                },
                self.size
            )));
        }
        Ok(())
    }
}

/// One trace operation's request.
#[derive(Clone, Debug)]
pub struct TraceRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The path to cut, in the order it is to be cut: lines and arcs in the stock frame.
    pub path: &'a [Prim],
    pub side: TraceSide,
    /// Material left standing on the wall beside the path, mm: the offset grows by it.
    pub radial_stock: f64,
    /// Cut floor, negative.
    pub depth: f64,
    pub entry: EntryMode,
    pub lead_in: Option<Lead>,
    pub lead_out: Option<Lead>,
    /// How far past the end of the path to keep cutting, to blend the seam of a closed trace.
    pub overlap: f64,
    pub ramp_angle_deg: f64,
    pub material: String,
    pub arcs: bool,
    /// What the stock already is where this cut starts: the surface it begins on and the room its
    /// shank has beside the wall.
    pub reach: Reach,
    /// Optional radial engagement (`ae`, mm). When `None`, `TraceSide::On` is treated as full-width
    /// slotting (`ae / D = 1.0`, derated in metals) and `Left`/`Right` keeps nominal feed.
    pub radial_engagement: Option<f64>,
}

impl<'a> TraceRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        path: &'a [Prim],
        depth: f64,
    ) -> Self {
        TraceRequest {
            id: id.into(),
            tool,
            settings,
            path,
            side: TraceSide::On,
            radial_stock: 0.0,
            depth,
            entry: EntryMode::Auto,
            lead_in: None,
            lead_out: None,
            overlap: 0.0,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            material: "aluminum_6061".to_string(),
            arcs: true,
            reach: Reach::default(),
            radial_engagement: None,
        }
    }
}

/// Plan a trace: the caller's path, offset by the cutter, at every depth, entered the way it was
/// asked to be.
pub fn plan(req: &TraceRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    let ae_ratio = match req.radial_engagement {
        Some(ae) if ae.is_finite() && ae > 0.0 => (ae / tool.diameter.max(1e-6)).clamp(0.0, 1.0),
        _ => match req.side {
            TraceSide::On => 1.0,
            TraceSide::Left | TraceSide::Right => 0.5,
        },
    };
    let effective_feed = if ae_ratio >= 0.90 {
        super::engagement_feed_for(&req.settings, ae_ratio, &req.material)
    } else {
        req.settings.feed
    };
    let settings = Settings {
        feed: effective_feed,
        ..req.settings
    };
    check(&req.id, tool, &settings, req.depth, req.reach)?;
    if req.radial_stock < 0.0 || !req.radial_stock.is_finite() {
        return Err(Error::config(format!(
            "{}: radial_stock must be zero or positive, got {}",
            req.id, req.radial_stock
        )));
    }
    if req.path.is_empty() {
        return Err(Error::geometry(format!(
            "{}: there is no path to cut — a trace follows the line it is given",
            req.id
        )));
    }
    if !req.ramp_angle_deg.is_finite() || req.ramp_angle_deg <= 0.0 || req.ramp_angle_deg >= 90.0 {
        return Err(Error::config(format!(
            "{}: ramp_angle_deg must be between 0 and 90°, got {}",
            req.id, req.ramp_angle_deg
        )));
    }
    if let Some(lead) = &req.lead_in {
        lead.validate(&req.id, "lead_in")?;
    }
    if let Some(lead) = &req.lead_out {
        lead.validate(&req.id, "lead_out")?;
    }
    if !req.overlap.is_finite() || req.overlap < 0.0 {
        return Err(Error::config(format!(
            "{}: overlap is how far past the seam a closed trace keeps cutting, in mm, so it is zero or positive, got {}",
            req.id, req.overlap
        )));
    }
    if req.overlap > 0.0 && req.lead_out.is_some() {
        return Err(Error::config(format!(
            "{}: an overlap blends the seam of a closed trace by carrying on from where the path ends, and a lead-out has already taken the cutter off the line: give one or the other",
            req.id
        )));
    }
    if matches!(req.entry, EntryMode::Helix) {
        return Err(Error::config(format!(
            "{}: a trace cuts a line, and a helical entry needs an area to spiral down in: give `ramp` \
             (descend along the line) or `plunge`",
            req.id
        )));
    }
    let path = offset_path(req)?;
    if path.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the path is degenerate — every piece of it is shorter than a micron",
            req.id
        )));
    }
    if req.overlap > 0.0 {
        // The overlap is what blends a seam: it carries on past the end of the path into its own
        // beginning. That is only a cut if the end *is* the beginning — on an open path the move
        // back to the start would be a rapid through material the plan does not describe.
        let start = path.first().map(Prim::start).unwrap_or(P2::ORIGIN);
        let end = path.last().map(Prim::end).unwrap_or(P2::ORIGIN);
        let gap = start.dist(end);
        if gap > 1e-3 {
            return Err(Error::geometry(format!(
                "{}: overlap {:.3} mm blends the seam of a closed trace, and this path ends {gap:.3} mm from where it starts",
                req.id, req.overlap
            )));
        }
    }
    let start_z = if req.reach.surface.is_finite() && req.reach.surface < -1e-6 {
        if req.reach.surface > req.depth + 1e-6 {
            req.reach.surface
        } else {
            // Surface is already at or below target depth: take a single clean finish pass at
            // `req.depth` instead of falling back to Z=0 and cutting empty air.
            (req.depth + settings.stepdown).min(0.0)
        }
    } else {
        0.0
    };
    let levels = z_levels_from(start_z, req.depth, settings.stepdown)?;
    let ramp_entry = match req.entry {
        EntryMode::Plunge => false,
        EntryMode::Ramp => true,
        // Auto: the same policy every other operation runs — a material that will not take a
        // straight plunge is ramped into, and one that will is not made to cost the extra path.
        EntryMode::Auto => !allows_plunge(&req.material),
        EntryMode::Helix => unreachable!("refused above"),
    };
    let total: f64 = path.iter().map(Prim::length).sum();
    // A ramp that cannot fit in the path is clipped to it: a whole shallow pass down the line is
    // still a ramp, and a refused cut would be a worse answer than a long entry.
    let ramp_len = if ramp_entry {
        (settings.stepdown / req.ramp_angle_deg.to_radians().tan()).clamp(0.01, total.max(0.01))
    } else {
        0.0
    };

    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(req.arcs);
    b.retract()?;
    let centre = centre_path(req, &path)?;
    let start = centre.first().map(Prim::start).unwrap_or(P2::ORIGIN);
    let end = centre.last().map(Prim::end).unwrap_or(P2::ORIGIN);
    let is_closed = start.dist(end) <= 1e-3;
    let total_centre: f64 = centre.iter().map(Prim::length).sum();

    if ramp_entry && !is_closed {
        // Open-path reciprocating (zig-zag) ramp: never lift back to an uncut start and plunge
        // into solid material, never exceed `ramp_angle_deg`, never exceed `stepdown` cut
        // thickness, and finish with a flat cleanup pass at the final floor so no ramp wedge
        // remains.
        let centre_rev: Vec<Prim> = centre.iter().rev().map(Prim::reverse).collect();
        let tan_a = req.ramp_angle_deg.to_radians().tan().max(1e-6);
        let max_dz_half = (total_centre * tan_a).max(1e-3);
        if start_z < -1e-6 {
            b.reenter(start, start_z)?;
        } else {
            b.hop_to(start)?;
            b.feed_to(P3::at(start, 0.0), settings.plunge)?;
        }
        let mut cur_z = start_z;
        let mut at_end = false;
        for &z in &levels {
            let dz = (cur_z - z).max(0.0);
            if dz <= 1e-9 {
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let n_pairs = ((dz / (2.0 * max_dz_half)).ceil() as usize).max(1);
            let n_half = n_pairs * 2;
            #[allow(clippy::cast_precision_loss)]
            let n_half_f = n_half as f64;
            for h in 0..n_half {
                #[allow(clippy::cast_precision_loss)]
                let z0 = cur_z - dz * (h as f64) / n_half_f;
                #[allow(clippy::cast_precision_loss)]
                let z1 = cur_z - dz * ((h + 1) as f64) / n_half_f;
                let this_ramp = ((z0 - z1) / tan_a).clamp(0.01, total_centre.max(0.01));
                let dir_path = if at_end { &centre_rev } else { &centre };
                descend_along(&mut b, dir_path, z0, z1, this_ramp)?;
                at_end = !at_end;
            }
            cur_z = z;
        }
        // Final flat cleanup pass across the slot at full depth removes the last half-ramp wedge.
        let final_path = if at_end { &centre_rev } else { &centre };
        cut_exact_whole(&mut b, final_path, 0.0, cur_z)?;
    } else {
        let mut prev: Option<f64> = None;
        for (idx, z) in levels.iter().enumerate() {
            let is_final = idx + 1 == levels.len();
            match prev {
                // The first level: fly to the start of the path and come down to the stock top,
                // where the material the cut is measured from begins.
                None => {
                    if start_z < -1e-6 {
                        b.reenter(start, start_z)?;
                    } else {
                        b.hop_to(start)?;
                        b.feed_to(P3::at(start, 0.0), settings.plunge)?;
                    }
                }
                // A later level: the column at the start of the path is already cut down to the
                // previous floor, so the cutter can go back down it.
                Some(p) => b.reenter(start, p)?,
            }
            if ramp_entry {
                descend_along(&mut b, &centre, prev.unwrap_or(start_z), *z, ramp_len)?;
            } else {
                b.plunge_to(*z)?;
                cut_exact_whole(&mut b, &centre, 0.0, *z)?;
            }
            // On the final pass of a closed ramped trace, walk flat across the ramp zone so no
            // ramp wedge remains; otherwise honour the requested seam overlap.
            let clean_len = if is_final && ramp_entry && is_closed {
                req.overlap.max(ramp_len)
            } else {
                req.overlap
            };
            if clean_len > 0.0 {
                let target = if is_final && ramp_entry && is_closed {
                    &centre
                } else {
                    &path
                };
                cut_span(&mut b, target, 0.0, clean_len, *z)?;
            }
            prev = Some(*z);
        }
    }
    b.retract()?;
    b.validate()?;
    Ok(finish(&req.id, OpType::Trace, tool, settings, b.into_segments()))
}

/// The caller's path as the cutter's centre runs it: every piece offset by the cutter's radius plus
/// the stock left standing, on the side asked for. The pieces are held to meeting each other,
/// because a trace is one path and a gap in it would be a rapid through the part.
/// Intersect two infinite lines `(a0 -> a1)` and `(b0 -> b1)`; returns `(t_a, t_b, point)` or `None` if parallel.
fn line_line_intersect(a0: P2, a1: P2, b0: P2, b1: P2) -> Option<(f64, f64, P2)> {
    let da = a1 - a0;
    let db = b1 - b0;
    let det = da.x * db.y - da.y * db.x;
    if det.abs() <= 1e-12 {
        return None;
    }
    let rhs = b0 - a0;
    let ta = (rhs.x * db.y - rhs.y * db.x) / det;
    let tb = (rhs.x * da.y - rhs.y * da.x) / det;
    Some((ta, tb, P2::new(a0.x + ta * da.x, a0.y + ta * da.y)))
}

fn offset_path(req: &TraceRequest<'_>) -> Result<Vec<Prim>> {
    let d = req.tool.radius() + req.radial_stock;
    let mut norm: Vec<Prim> = Vec::with_capacity(req.path.len());
    let mut raw: Vec<Prim> = Vec::with_capacity(req.path.len());
    for (i, prim) in req.path.iter().enumerate() {
        if prim.is_degenerate() {
            return Err(Error::geometry(format!(
                "{}: piece {} of the path is shorter than a micron, so there is nothing to cut there",
                req.id,
                i + 1
            )));
        }
        let mut p_norm = *prim;
        if let Some(prev) = norm.last() {
            let gap = prev.end().dist(p_norm.start());
            if gap > 1e-3 {
                return Err(Error::geometry(format!(
                    "{}: piece {} starts {gap:.3} mm from where piece {i} ended — a trace is one path, \
                     so its pieces have to meet. Reorder them, or cut them as two operations",
                    req.id,
                    i + 1
                )));
            }
            // Snap sub-micron endpoint jitter onto `prev.end()` so corner centres agree identically.
            if gap > 1e-9 {
                if let Prim::Line { b, .. } = p_norm {
                    p_norm = Prim::Line { a: prev.end(), b };
                    if p_norm.is_degenerate() {
                        return Err(Error::geometry(format!(
                            "{}: piece {} collapses to zero length after endpoint normalization",
                            req.id,
                            i + 1
                        )));
                    }
                }
            }
        }
        norm.push(p_norm);
        raw.push(offset_prim(&p_norm, req.side, d)?);
    }
    if req.side == TraceSide::On || raw.len() < 2 {
        return Ok(raw);
    }
    let input_closed = req
        .path
        .first()
        .zip(req.path.last())
        .is_some_and(|(f, l)| f.start().dist(l.end()) <= 1e-3);

    // Join one offset corner `(prev, next)` using the original primitives' turn sense at `corner`:
    // - Inside turns NEVER synthesize a fake circular arc: line-line intersections must lie inside
    //   both segments, and short/collapsed or unsupported inside corners are refused explicitly.
    // - Outside turns emit a true circular connector around `corner` of radius `d` in the exterior
    //   turn direction.
    let join_corner = |prev: &mut Prim,
                       next: &mut Prim,
                       orig_prev: &Prim,
                       orig_next: &Prim,
                       corner: P2|
     -> Result<Option<Prim>> {
        if prev.end().dist(next.start()) <= 1e-4 {
            return Ok(None);
        }
        let t1 = orig_prev.tangent_at(1.0).unit();
        let t2 = orig_next.tangent_at(0.0).unit();
        let cross = t1.x * t2.y - t1.y * t2.x;
        let dot = t1.x * t2.x + t1.y * t2.y;
        let is_inside = match req.side {
            TraceSide::Left => cross > 1e-6,
            TraceSide::Right => cross < -1e-6,
            TraceSide::On => false,
        };
        let is_outside = match req.side {
            TraceSide::Left => cross < -1e-6 || (cross.abs() <= 1e-6 && dot < 0.0),
            TraceSide::Right => cross > 1e-6 || (cross.abs() <= 1e-6 && dot < 0.0),
            TraceSide::On => false,
        };
        if is_inside {
            if let (Prim::Line { a: a0, b: a1 }, Prim::Line { a: b0, b: b1 }) = (*prev, *next) {
                if let Some((ta, tb, ix)) = line_line_intersect(a0, a1, b0, b1) {
                    if ta > 1e-6 && ta <= 1.0 + 1e-9 && tb >= -1e-9 && tb < 1.0 - 1e-6 {
                        *prev = Prim::Line { a: a0, b: ix };
                        *next = Prim::Line { a: ix, b: b1 };
                        return Ok(None);
                    }
                }
                return Err(Error::geometry(format!(
                    "{}: inside corner at ({:.3}, {:.3}) is too tight for offset {:.3} mm — adjacent segment collapses",
                    req.id, corner.x, corner.y, d
                )));
            }
            return Err(Error::geometry(format!(
                "{}: inside arc/line corner at ({:.3}, {:.3}) cannot be safely trimmed for offset {:.3} mm",
                req.id, corner.x, corner.y, d
            )));
        }
        if is_outside && d > 1e-4 {
            let prev_end = prev.end();
            let next_start = next.start();
            let r1 = prev_end.dist(corner);
            let r2 = next_start.dist(corner);
            if (r1 - d).abs() <= 1e-2 && (r2 - d).abs() <= 1e-2 {
                let a1 = (prev_end.y - corner.y).atan2(prev_end.x - corner.x);
                let a2 = (next_start.y - corner.y).atan2(next_start.x - corner.x);
                // Normalize signed difference to (-PI, PI] first, then verify its sign agrees with
                // the exterior turn (preventing tiny endpoint jitter from wrapping into a 359.9° arc!).
                let mut sweep = a2 - a1;
                while sweep <= -std::f64::consts::PI {
                    sweep += std::f64::consts::TAU;
                }
                while sweep > std::f64::consts::PI {
                    sweep -= std::f64::consts::TAU;
                }
                if (sweep.abs() - std::f64::consts::PI).abs() <= 1e-4 {
                    sweep = match req.side {
                        TraceSide::Left => -std::f64::consts::PI,
                        TraceSide::Right => std::f64::consts::PI,
                        TraceSide::On => 0.0,
                    };
                }
                let wrong_sign = match req.side {
                    TraceSide::Left => sweep > 1e-5,
                    TraceSide::Right => sweep < -1e-5,
                    TraceSide::On => false,
                };
                if wrong_sign {
                    return Ok(Some(Prim::line(prev_end, next_start)));
                }
                if sweep.abs() > 1e-5 {
                    return Ok(Some(Prim::Arc(Arc::new(corner, d, a1, sweep))));
                }
            }
        }
        Ok(Some(Prim::line(prev.end(), next.start())))
    };

    let mut out: Vec<Prim> = Vec::with_capacity(raw.len() * 2);
    out.push(raw[0]);
    for i in 1..raw.len() {
        let corner = norm[i].start();
        let mut next = raw[i];
        let conn = {
            let prev = out.last_mut().expect("non-empty out");
            join_corner(prev, &mut next, &norm[i - 1], &norm[i], corner)?
        };
        if out.last().is_some_and(Prim::is_degenerate) {
            return Err(Error::geometry(format!(
                "{}: offset {:.3} mm collapses segment before ({:.3}, {:.3})",
                req.id, d, corner.x, corner.y
            )));
        }
        if let Some(c) = conn {
            if !c.is_degenerate() {
                out.push(c);
            }
        }
        if next.is_degenerate() {
            return Err(Error::geometry(format!(
                "{}: offset {:.3} mm collapses segment after ({:.3}, {:.3})",
                req.id, d, corner.x, corner.y
            )));
        }
        out.push(next);
    }
    if input_closed && out.len() >= 2 {
        let corner = norm[0].start();
        let last_orig = norm.last().expect("non-empty path");
        let first_orig = &norm[0];
        let mut last = out.pop().expect("non-empty out");
        let mut first = out.remove(0);
        let conn = join_corner(&mut last, &mut first, last_orig, first_orig, corner)?;
        if first.is_degenerate() || last.is_degenerate() {
            return Err(Error::geometry(format!(
                "{}: closing corner at ({:.3}, {:.3}) collapses under offset {:.3} mm",
                req.id, corner.x, corner.y, d
            )));
        }
        out.insert(0, first);
        out.push(last);
        if let Some(c) = conn {
            if !c.is_degenerate() {
                out.push(c);
            }
        }
    }
    Ok(out)
}

/// The cutter's path with the leads stitched on either end: what the operation actually cuts.
///
/// The lead's join is the *offset* path's own end and its tangent is the offset piece's, so a lead
/// on an arc leaves along the arc's tangent rather than the drawing's.
fn centre_path(req: &TraceRequest<'_>, path: &[Prim]) -> Result<Vec<Prim>> {
    let default_side = match req.side {
        TraceSide::Right => LeadSide::Right,
        TraceSide::Left | TraceSide::On => LeadSide::Left,
    };
    let mut out: Vec<Prim> = Vec::with_capacity(path.len() + 2);
    if let Some(lead) = req.lead_in {
        let first = path.first().copied().ok_or_else(|| Error::geometry("empty path"))?;
        let side = lead.side.unwrap_or(default_side);
        out.extend(lead_in(fit(first.start(), first.tangent_at(0.0)), lead, side));
    }
    out.extend_from_slice(path);
    if let Some(lead) = req.lead_out {
        let last = path.last().copied().ok_or_else(|| Error::geometry("empty path"))?;
        let side = lead.side.unwrap_or(default_side);
        out.extend(lead_out(fit(last.end(), last.tangent_at(1.0)), lead, side));
    }
    Ok(out)
}

/// A point and the direction the cut travels through it.
#[derive(Clone, Copy, Debug)]
struct Fit {
    at: P2,
    tangent: P2,
}

fn fit(at: P2, tangent: P2) -> Fit {
    Fit { at, tangent: tangent.unit() }
}

/// Offset one piece by `d` to the left of travel (negative is right).
fn offset_prim(prim: &Prim, side: TraceSide, d: f64) -> Result<Prim> {
    let off = side.offset(d);
    if off == 0.0 {
        return Ok(*prim);
    }
    Ok(match *prim {
        Prim::Line { a, b } => {
            let n = (b - a).unit().perp().unit() * off;
            Prim::Line { a: a + n, b: b + n }
        }
        Prim::Arc(arc) => {
            // Travelling counter-clockwise, the left of travel points at the centre, so the
            // offset radius shrinks; clockwise it grows. The end points move radially by the
            // same amount, so the offset arc is concentric and still ends on the same bisectors.
            let ccw = arc.sweep >= 0.0;
            let left = if ccw { -off } else { off };
            let r = arc.r + left;
            if r <= 1e-6 {
                return Err(Error::geometry(format!(
                    "the path has an arc of radius {:.3} mm and the cutter's radius plus the stock left \
                     standing is {:.3} mm: offsetting it to the {} leaves nothing to cut",
                    arc.r,
                    d,
                    side.as_str()
                )));
            }
            Prim::Arc(Arc::new(arc.c, r, arc.a0, arc.sweep))
        }
    })
}

/// The pieces of a lead-in that arrive at `at` travelling `tangent`: an arc (or line) tangent to
/// the path, on the `side` of travel the caller chose. Public because a contour's lead is the same
/// geometry as a trace's, and two lead constructions in one crate is one too many.
pub fn lead_in_pieces(at: P2, tangent: P2, lead: Lead, side: LeadSide) -> Vec<Prim> {
    lead_in(fit(at, tangent), lead, side)
}

/// The pieces of a lead-out that leave `at` travelling `tangent`. See [`lead_in_pieces`].
pub fn lead_out_pieces(at: P2, tangent: P2, lead: Lead, side: LeadSide) -> Vec<Prim> {
    lead_out(fit(at, tangent), lead, side)
}

/// Cut a list of pieces exactly — an arc stays an arc — at one Z.
pub fn cut_pieces_exact(b: &mut PathBuilder, pieces: &[Prim], z: f64) -> Result<()> {
    cut_exact_whole(b, pieces, 0.0, z)
}

/// The lead-in pieces: the approach that ends at `join.at`, travelling `join.tangent`.
///
/// A quarter circle whose **end** is the join and whose tangent there is the path's own: the
/// cutter arrives on the line it is about to cut, along a curve, instead of being plunged into the
/// wall. Its centre sits one radius off the path on `side` of travel, so the arc is
/// `centre = at + n·r`, and the start is a quarter turn back round that centre.
fn lead_in(join: Fit, lead: Lead, side: LeadSide) -> Vec<Prim> {
    let n = match side {
        LeadSide::Left => join.tangent.perp(),
        LeadSide::Right => -join.tangent.perp(),
    };
    match lead.kind {
        LeadKind::Line => vec![Prim::line(join.at - join.tangent * lead.size, join.at)],
        LeadKind::Arc => {
            let r = lead.size;
            let c = join.at + n * r;
            // The angle of the join as seen from the centre, and the quarter turn that ends there.
            // A left lead runs counter-clockwise into the join, a right one clockwise, so each
            // leaves the join travelling the path's own tangent (checked in the tests by walking
            // the arc, not by eye).
            let a_end = (join.at - c).angle();
            let (a0, sweep) = match side {
                LeadSide::Left => (a_end - FRAC_PI_2, FRAC_PI_2),
                LeadSide::Right => (a_end + FRAC_PI_2, -FRAC_PI_2),
            };
            vec![Prim::Arc(Arc::new(c, r, a0, sweep))]
        }
    }
}

/// The lead-out pieces: they start at `join.at` travelling `join.tangent` and curve away.
fn lead_out(join: Fit, lead: Lead, side: LeadSide) -> Vec<Prim> {
    let n = match side {
        LeadSide::Left => join.tangent.perp(),
        LeadSide::Right => -join.tangent.perp(),
    };
    match lead.kind {
        LeadKind::Line => vec![Prim::line(join.at, join.at + join.tangent * lead.size)],
        LeadKind::Arc => {
            let r = lead.size;
            let c = join.at + n * r;
            let a0 = (join.at - c).angle();
            let sweep = match side {
                LeadSide::Left => FRAC_PI_2,
                LeadSide::Right => -FRAC_PI_2,
            };
            vec![Prim::Arc(Arc::new(c, r, a0, sweep))]
        }
    }
}

/// Cut the path exactly — an arc stays an arc — from `skip` mm in, to its end.
fn cut_exact_whole(b: &mut PathBuilder, path: &[Prim], skip: f64, z: f64) -> Result<()> {
    cut_span(b, path, skip, f64::INFINITY, z)
}

/// Cut `take` mm of the path from `skip` mm in, exactly — an arc stays an arc, a line a line.
fn cut_span(b: &mut PathBuilder, path: &[Prim], skip: f64, take: f64, z: f64) -> Result<()> {
    if take <= 0.0 {
        return Ok(());
    }
    let end = skip + take;
    let mut at = 0.0;
    for prim in path {
        let len = prim.length();
        if at >= end - 1e-12 {
            break;
        }
        let from = (skip - at).max(0.0);
        if from >= len - 1e-12 {
            at += len;
            continue;
        }
        let t0 = (from / len).clamp(0.0, 1.0);
        let t1 = ((end - at) / len.min(f64::MAX)).clamp(0.0, 1.0);
        emit_span(b, prim, t0, t1, z)?;
        at += len;
    }
    Ok(())
}

/// Emit one piece from `t0` to `t1` at a constant Z.
fn emit_span(b: &mut PathBuilder, prim: &Prim, t0: f64, t1: f64, z: f64) -> Result<()> {
    if t1 <= t0 + 1e-12 {
        return Ok(());
    }
    let part = if t0 > 0.0 || t1 < 1.0 { prim.sub(t0, t1) } else { *prim };
    match part {
        Prim::Line { b: to, .. } => b.feed(P3::at(to, z)),
        Prim::Arc(arc) => {
            let from = arc.start();
            let to = arc.end();
            b.arc_to(from, to, z, arc.c, arc.sweep < 0.0)
        }
    }
}

/// Descend from `z_from` to `z_to` over the first `ramp_len` mm of the path, then cut the rest at
/// `z_to`.
fn descend_along(b: &mut PathBuilder, path: &[Prim], z_from: f64, z_to: f64, ramp_len: f64) -> Result<()> {
    let mut at = 0.0;
    for prim in path {
        let len = prim.length();
        if len <= 1e-12 {
            continue;
        }
        if at >= ramp_len - 1e-12 {
            emit_span(b, prim, 0.0, 1.0, z_to)?;
            at += len;
            continue;
        }
        let t_end = ((ramp_len - at) / len).clamp(0.0, 1.0);
        // The ramp: the piece is sampled so Z can ride down it smoothly, and the points are the
        // offset path's own — the same geometry, one Z per point.
        let steps = ramp_steps(len * t_end);
        for k in 0..=steps {
            #[allow(clippy::cast_precision_loss)]
            let f = k as f64 / steps as f64;
            let t = t_end * f;
            let s = prim.point_at(t);
            let d = at + len * t;
            let g = if ramp_len <= 1e-12 { 1.0 } else { (d / ramp_len).clamp(0.0, 1.0) };
            b.feed(P3::at(s, z_from + (z_to - z_from) * g))?;
        }
        at += len;
        if t_end < 1.0 {
            emit_span(b, prim, t_end, 1.0, z_to)?;
        }
    }
    Ok(())
}

/// How many chords a ramped stretch of `len` mm is written in: enough that the cut follows the
/// geometry, never fewer than a handful so a short ramp still descends smoothly.
fn ramp_steps(len: f64) -> usize {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = (len / 0.5).ceil().max(4.0) as usize;
    n.min(4000)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Segment;
    use crate::tool::Tool;

    fn flat() -> Tool {
        Tool::default_flat()
    }

    fn settings() -> Settings {
        Settings { feed: 800.0, plunge: 200.0, stepdown: 1.0, safe_z: 5.0, retract_z: 10.0, ..Settings::default() }
    }

    fn line(a: (f64, f64), b: (f64, f64)) -> Prim {
        Prim::line(P2::new(a.0, a.1), P2::new(b.0, b.1))
    }

    /// Plan a trace of `path`, letting the caller say what else it wants. The tool is local to the
    /// helper because a request borrows it.
    fn planned(path: &[Prim], depth: f64, say: impl FnOnce(&mut TraceRequest<'_>)) -> Operation {
        let tool = flat();
        let mut req = TraceRequest::new("t1", &tool, settings(), path, depth);
        say(&mut req);
        plan(&req).expect("plans")
    }

    fn cut_points(op: &Operation) -> Vec<[f64; 3]> {
        op.segments
            .iter()
            .filter(|s| matches!(s, Segment::Feed { .. }))
            .map(|s| s.to())
            .collect()
    }

    #[test]
    fn a_traced_line_is_cut_at_the_depth_in_one_pass_and_at_the_offset() {
        let path = [line((0.0, 0.0), (20.0, 0.0))];
        let op = planned(&path, -2.0, |r| {
            r.entry = EntryMode::Plunge;
            r.side = TraceSide::Left;
        });
        assert_eq!(op.kind, OpType::Trace);
        // A Ø6 cutter offset to the left of a line running +X: the centre runs at y = +3.
        let cuts = cut_points(&op);
        assert!(cuts.iter().all(|p| (p[1] - 3.0).abs() < 1e-9), "{cuts:?}");
        assert!((op.min_z() + 2.0).abs() < 1e-9);
    }

    #[test]
    fn on_the_line_means_the_centre_runs_on_the_line() {
        let path = [line((0.0, 0.0), (20.0, 0.0))];
        let op = planned(&path, -1.0, |r| r.entry = EntryMode::Plunge);
        let cuts = cut_points(&op);
        assert!(cuts.iter().all(|p| p[1].abs() < 1e-9), "{cuts:?}");
    }

    #[test]
    fn an_offset_trace_of_an_arc_stays_an_arc_of_the_offset_radius() {
        // A quarter circle of radius 10 about the origin, travelled counter-clockwise from
        // (10, 0) to (0, 10). The cutter to the right of travel is *outside* it: radius 13.
        let arc = Prim::Arc(Arc::new(P2::ORIGIN, 10.0, 0.0, FRAC_PI_2));
        let path = [arc];
        let op = planned(&path, -1.0, |r| {
            r.entry = EntryMode::Plunge;
            r.side = TraceSide::Right;
        });
        let arcs: Vec<&Segment> = op.segments.iter().filter(|s| matches!(s, Segment::Arc { .. })).collect();
        assert_eq!(arcs.len(), 1, "{:?}", op.segments);
        for p in cut_points(&op) {
            let d = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((d - 13.0).abs() < 1e-6, "a point at {d:.4} mm from the centre: {p:?}");
        }
    }

    #[test]
    fn a_ramped_entry_descends_along_the_path() {
        let path = [line((0.0, 0.0), (40.0, 0.0))];
        let op = planned(&path, -2.0, |r| {
            r.entry = EntryMode::Ramp;
            r.material = "mdf".to_string();
        });
        let zs: Vec<f64> = cut_points(&op).iter().map(|p| p[2]).collect();
        // Some cut is between the surface and the floor: that is the ramp.
        assert!(zs.iter().any(|z| *z < -1e-6 && *z > -2.0 + 1e-9), "no ramp in {zs:?}");
    }

    #[test]
    #[allow(clippy::float_cmp)]
    fn a_lead_in_arc_arrives_tangent_to_the_path() {
        let path = [line((0.0, 0.0), (20.0, 0.0))];
        let op = planned(&path, -1.0, |r| {
            r.entry = EntryMode::Plunge;
            r.lead_in = Some(Lead::arc(1.5));
        });
        let arcs: Vec<&Segment> = op.segments.iter().filter(|s| matches!(s, Segment::Arc { .. })).collect();
        assert_eq!(arcs.len(), 1, "{:?}", op.segments);
        // The lead ends exactly where the line begins, at depth, so the cut is continuous.
        let at = op.segments.iter().position(|s| matches!(s, Segment::Arc { .. })).expect("an arc");
        let Segment::Arc { to, arc, .. } = &op.segments[at] else { unreachable!() };
        assert!(to[0].abs() < 1e-9 && to[1].abs() < 1e-9, "the lead does not end at the line's start: {to:?}");
        assert!((to[2] + 1.0).abs() < 1e-9, "the lead does not end at the depth: {to:?}");
        // Its radius is the lead's size, and it arrives tangent: the radius at the join is square
        // to the path's own +X, so the centre sits one radius off the line's start.
        let r = ((to[0] - arc.center[0]).powi(2) + (to[1] - arc.center[1]).powi(2)).sqrt();
        assert!((r - 1.5).abs() < 1e-9, "the lead's radius is {r}: {arc:?}");
        assert!((to[0] - arc.center[0]).abs() < 1e-9, "the lead does not arrive square to the line: {arc:?}");
        assert!(arc.center[1].abs() > 1.0, "the lead is off the line: {arc:?}");
        // And the very next move is the line's own cut, leaving the join along +X.
        let next = op.segments.get(at + 1).expect("nothing is cut after the lead");
        assert!(matches!(next, Segment::Feed { .. }), "the lead is not followed by a cut: {next:?}");
        let n = next.to();
        assert!(n[0] > 1.0 && n[1].abs() < 1e-9, "the cut does not leave along +X: {n:?}");
    }

    #[test]
    fn an_overlap_on_an_open_path_is_refused() {
        let path = [line((0.0, 0.0), (20.0, 0.0))];
        let tool = flat();
        let mut req = TraceRequest::new("t1", &tool, settings(), &path, -1.0);
        req.overlap = 0.5;
        let why = plan(&req).expect_err("refused").to_string();
        assert!(why.contains("closed trace"), "{why}");
    }

    #[test]
    fn an_overlap_on_a_closed_path_cuts_past_the_seam() {
        let square = [
            line((0.0, 0.0), (10.0, 0.0)),
            line((10.0, 0.0), (10.0, 10.0)),
            line((10.0, 10.0), (0.0, 10.0)),
            line((0.0, 10.0), (0.0, 0.0)),
        ];
        let plain = planned(&square, -1.0, |r| r.entry = EntryMode::Plunge);
        let overlapped = planned(&square, -1.0, |r| {
            r.entry = EntryMode::Plunge;
            r.overlap = 2.0;
        });
        let cut_len = |op: &Operation| -> f64 {
            let pts = cut_points(op);
            pts.windows(2).map(|w| P2::new(w[0][0], w[0][1]).dist(P2::new(w[1][0], w[1][1]))).sum()
        };
        assert!(cut_len(&overlapped) > cut_len(&plain) + 1.5, "{} vs {}", cut_len(&overlapped), cut_len(&plain));
    }

    #[test]
    fn a_helical_entry_is_refused_by_name() {
        let path = [line((0.0, 0.0), (20.0, 0.0))];
        let tool = flat();
        let mut req = TraceRequest::new("t1", &tool, settings(), &path, -1.0);
        req.entry = EntryMode::Helix;
        let why = plan(&req).expect_err("refused").to_string();
        assert!(why.contains("helical entry"), "{why}");
    }

    #[test]
    fn a_gap_in_the_path_is_refused() {
        let path = [line((0.0, 0.0), (20.0, 0.0)), line((25.0, 0.0), (40.0, 0.0))];
        let tool = flat();
        let req = TraceRequest::new("t1", &tool, settings(), &path, -1.0);
        let why = plan(&req).expect_err("refused").to_string();
        assert!(why.contains("have to meet"), "{why}");
    }

    /// A closed trace start is under the cutter at every boundary, so the boundary must not lift.
    /// Four levels and nine levels must spend the same clearance moves.
    #[test]
    fn a_closed_trace_is_not_lifted_between_levels() {
        let path = vec![
            line((0.0, 0.0), (20.0, 0.0)),
            line((20.0, 0.0), (20.0, 20.0)),
            line((20.0, 20.0), (0.0, 20.0)),
            line((0.0, 20.0), (0.0, 0.0)),
        ];
        let mut above = Vec::new();
        for levels in [1.0_f64, 4.0, 9.0] {
            let op = planned(&path, -1.0 * levels, |_| {});
            let c = crate::emit::test_support::clearance(&op.segments, settings().safe_z);
            assert!(
                c.air.is_empty(),
                "{levels} levels: the path lifts at {:?} and comes straight back down there",
                c.air
            );
            above.push(c.up);
        }
        assert_eq!(
            above,
            vec![3, 3, 3],
            "the clearance moves scale with the pass count: {above:?}"
        );
    }

    #[test]
    fn trace_surface_already_at_depth_skips_air_passes() {
        let tool = Tool::new("T1", crate::tool::ToolType::Flat, 3.175);
        let mut settings = Settings::default();
        settings.stepdown = 0.5;
        let path = vec![Prim::Line {
            a: P2::new(0.0, 0.0),
            b: P2::new(20.0, 0.0),
        }];
        let mut req = TraceRequest::new("t-air", &tool, settings, &path, -10.0);
        req.reach.surface = -10.0;
        let op = plan(&req).expect("trace plans");
        // Compare against an uncut trace (surface = 0.0): skipping the 19 air layers above -9.5 mm
        // must cut feed length by > 80% and keep every horizontal cut at Z <= -9.5 mm.
        let mut full_req = TraceRequest::new("t-full", &tool, settings, &path, -10.0);
        full_req.reach.surface = 0.0;
        let full = plan(&full_req).expect("full trace plans");
        assert!(
            op.feed_length() < full.feed_length() * 0.25,
            "surface already at -10 mm must skip air passes: op={:.1} mm vs full={:.1} mm",
            op.feed_length(),
            full.feed_length()
        );
        for seg in &op.segments {
            if let crate::model::Segment::Feed { to, .. } = seg {
                assert!(
                    to[2] <= -9.5 + 1e-6,
                    "no air cutting above -9.5 mm expected, saw z={:.3}",
                    to[2]
                );
            }
        }
    }

    #[test]
    fn trace_offset_corner_has_continuous_join_without_diagonal_shortcut() {
        // (0,0) -> (10,0) -> (10,10) offset left by 1.0 mm (tool diameter 2.0):
        // inside corner must trim cleanly to (9, 1) rather than jumping diagonally (10,1) -> (9,10)!
        let tool = Tool::new("T1", crate::tool::ToolType::Flat, 2.0);
        let settings = Settings::default();
        let path = vec![
            Prim::line(P2::new(0.0, 0.0), P2::new(10.0, 0.0)),
            Prim::line(P2::new(10.0, 0.0), P2::new(10.0, 10.0)),
        ];
        let mut req = TraceRequest::new("t-corner", &tool, settings, &path, -1.0);
        req.side = TraceSide::Left;
        req.entry = crate::entry::EntryMode::Plunge;
        let op = plan(&req).expect("offset trace plans");
        let pts: Vec<[f64; 2]> = op
            .segments
            .iter()
            .filter_map(|s| match s {
                crate::model::Segment::Feed { to, .. } if (to[2] - (-1.0)).abs() < 1e-4 => Some([to[0], to[1]]),
                _ => None,
            })
            .collect();
        assert!(
            pts.iter().any(|p| (p[0] - 9.0).abs() < 1e-3 && (p[1] - 1.0).abs() < 1e-3),
            "inside offset corner must meet at exact intersection (9, 1): {pts:?}"
        );
        assert!(
            !pts.iter().any(|p| (p[0] - 10.0).abs() < 1e-3 && (p[1] - 1.0).abs() < 1e-3),
            "must not overshoot to (10, 1) and jump diagonally: {pts:?}"
        );
    }

    #[test]
    fn closed_offset_square_joins_final_seam() {
        let tool = Tool::new("T1", crate::tool::ToolType::Flat, 2.0);
        let path = [
            Prim::line(P2::new(0.0, 0.0), P2::new(10.0, 0.0)),
            Prim::line(P2::new(10.0, 0.0), P2::new(10.0, 10.0)),
            Prim::line(P2::new(10.0, 10.0), P2::new(0.0, 10.0)),
            Prim::line(P2::new(0.0, 10.0), P2::new(0.0, 0.0)),
        ];
        let mut req = TraceRequest::new("sq-closed", &tool, Settings::default(), &path, -1.0);
        req.side = TraceSide::Left;
        req.overlap = 0.5;
        let off = offset_path(&req).expect("closed square offset succeeds");
        assert_eq!(off.len(), 4);
        let start = off.first().unwrap().start();
        let end = off.last().unwrap().end();
        assert!(start.dist(end) <= 1e-6, "closing seam must be closed: start={start:?}, end={end:?}");
        assert!(start.dist(P2::new(1.0, 1.0)) <= 1e-6, "expected (1,1), got {start:?}");
        plan(&req).expect("closed offset trace with overlap plans cleanly");
    }

    #[test]
    fn short_inside_offset_corner_refused() {
        let tool = Tool::new("T1", crate::tool::ToolType::Flat, 2.0);
        let path = [
            Prim::line(P2::new(0.0, 0.0), P2::new(0.5, 0.0)),
            Prim::line(P2::new(0.5, 0.0), P2::new(0.5, 10.0)),
        ];
        let mut req = TraceRequest::new("short-in", &tool, Settings::default(), &path, -1.0);
        req.side = TraceSide::Left;
        let err = plan(&req).expect_err("0.5 mm leg with 1.0 mm inside offset must be refused");
        assert!(err.to_string().contains("too tight"), "{err}");
    }

    #[test]
    fn near_tangent_jitter_outside_join_never_wraps_full_circle() {
        let tool = Tool::new("T1", crate::tool::ToolType::Flat, 2.0);
        let path = [
            Prim::line(P2::new(-10.0, 0.0), P2::new(0.0, 0.0)),
            Prim::line(P2::new(-0.0009, 0.0), P2::new(9.9991, -0.002)),
        ];
        let mut req = TraceRequest::new("jitter-join", &tool, Settings::default(), &path, -1.0);
        req.side = TraceSide::Left;
        let off = offset_path(&req).expect("near-tangent jitter offset succeeds");
        for prim in &off {
            if let Prim::Arc(a) = prim {
                assert!(a.sweep.abs() < 0.1, "near-tangent arc must not wrap full circle, got sweep={}", a.sweep);
            }
        }
    }
}
