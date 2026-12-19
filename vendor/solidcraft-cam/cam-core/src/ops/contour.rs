//! Profile cuts with optional holding tabs.
//!
//! The tool centre runs on the boundary offset by the cutter radius, so the finished wall
//! lands exactly on the drawing. Nothing is left to `G41`: the offset is this module's job
//! and the emitter only ever sees cutter-centre coordinates.
//!
//! Holding tabs are bridges of uncut material left across the profile so the part cannot
//! move when the cut completes. At every depth below the tab's top the cutter lifts to the
//! tab top across the tab span, in the same XY place at every level, so the tab is a
//! vertical wall and not a staircase. The lift is bounded by the tab height, never by
//! `safe_z` — the point of a tab is that the cutter stays in the cut.
//!
//! The bridges are placed on the **part's own boundary**, not on the pass's path: a roughing
//! pass and the finishing pass that follows it run different parallel offsets of the same wall,
//! and both have to bridge the same place. See [`tab_spans_on`].

use crate::emit::PathBuilder;
use crate::direction::{both_sides_span, DirectionPolicy, DirectionReport};
use crate::entry::{EntryMode, DEFAULT_RAMP_ANGLE_DEG};
use crate::ops::deburr::{dist_to_tab_keepout, TabKeepout};
use crate::ops::trace::{lead_in_pieces, lead_out_pieces, Lead, LeadSide};
use crate::error::{Error, Result};
use crate::geom::{Prim, P2, P3, Walk, CHORD_TOL};
use crate::model::{OpType, Operation};
use crate::ops::{Reach, check, finish_with, z_levels_from};
use crate::region::Region;
use crate::tool::{Settings, Tool};

/// Which side of the boundary is material.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// The boundary encloses the part; the cutter runs outside it.
    Outside,
    /// The boundary is a hole; the cutter runs inside it.
    Inside,
}

impl Side {
    pub fn as_str(self) -> &'static str {
        match self {
            Side::Outside => "outside",
            Side::Inside => "inside",
        }
    }

    fn sign(self) -> f64 {
        match self {
            Side::Outside => 1.0,
            Side::Inside => -1.0,
        }
    }
}

/// Hard upper bound on holding tabs per contour loop to prevent OOM allocations from absurd configs.
pub const MAX_TABS: usize = 1024;

/// Material bridges left across a profile.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tabs {
    /// How many tabs, evenly spaced around the loop.
    pub count: usize,
    /// Tab width along the path, mm.
    pub width: f64,
    /// Tab height above the cut floor, mm. Must be less than the cut depth.
    pub height: f64,
    /// Path distance of the first tab, in degrees around the loop.
    pub start_deg: f64,
}

impl Tabs {
    pub fn new(count: usize, width: f64, height: f64) -> Self {
        Tabs {
            count,
            width,
            height,
            start_deg: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ContourRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The boundary loop(s) to profile. For [`Side::Outside`] the inside of this region is
    /// the part; for [`Side::Inside`] the inside of this region is the hole.
    pub boundary: &'a Region,
    pub side: Side,
    /// Cut floor, negative.
    pub depth: f64,
    /// Material left on the wall, mm.
    pub radial_stock: f64,
    pub tabs: Option<Tabs>,
    /// How far past the start point to keep cutting, to blend the entry/exit seam.
    pub overlap: f64,
    /// How the cutter gets down at the start of the loop: `auto` and `ramp` descend along the
    /// profile over the ramp length (what a contour has always done), `plunge` drops straight in at
    /// the start point, and `helix` is refused — a profile has no area to spiral down in.
    pub entry: EntryMode,
    /// The arc or line the cutter enters the profile along. It is cut **at depth**, descending from
    /// the previous floor to this one across its own length, so the wall is entered along a curve
    /// instead of being ramped into at the seam.
    pub lead_in: Option<Lead>,
    /// The same, leaving the cut where it ends.
    pub lead_out: Option<Lead>,
    pub ramp_angle_deg: f64,
    pub material: String,
    pub arcs: bool,
    /// Opt in to corner scheduling with this minimum cutting feed (mm/min).
    pub corner_min_feed: Option<f64>,
    /// Restore analytic outside joins and pre-clear tight inside turns.
    pub corner_relief: bool,
    /// Select a flat, keeping the original loop origin for tab projection.
    pub smart_seam: bool,
    /// Reject a candidate lead when a guarded flat cannot be found.
    pub require_flat: bool,
    /// How the spindle turns and which way each pass is asked to cut. Defaults to `M3` and
    /// climb, which is what an outside profile has always emitted and what a pocket did not.
    pub policy: DirectionPolicy,
    /// What the stock already is where this operation cuts: the surface it starts at and the
    /// room its shank has beside the wall. [`Reach::default`] is the pristine blank.
    pub reach: Reach,
    /// Optional radial width of cut (`ae`, mm) when finishing a pre-roughed wall (e.g. removing
    /// a `0.15 mm` roughing allowance). `None` assumes a full-width contour slot (`ae = tool.diameter`)
    /// and applies full-width slotting feed derating in metals; a light partial-width finishing
    /// allowance (`ae / D < 0.90`) keeps nominal feed instead of derating to 70%.
    pub radial_engagement: Option<f64>,
}

impl<'a> ContourRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        boundary: &'a Region,
        side: Side,
        depth: f64,
    ) -> Self {
        ContourRequest {
            id: id.into(),
            tool,
            settings,
            boundary,
            side,
            depth,
            radial_stock: 0.0,
            tabs: None,
            overlap: 0.0,
            entry: EntryMode::Auto,
            lead_in: None,
            lead_out: None,
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            material: "aluminum_6061".to_string(),
            arcs: true,
            corner_min_feed: None,
            corner_relief: false,
            smart_seam: false,
            require_flat: false,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
            radial_engagement: None,
        }
    }
}

pub fn plan(req: &ContourRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    // A contour through solid stock cuts a full-width kerf (`ae / D = 1.0`): scale feed for
    // full-width slotting engagement in non-plungeable metals so chip load stays safe.
    // A light finishing contour taking a known pre-roughed allowance (`ae / D < 0.90`) keeps its
    // nominal finishing feed rather than being wrongly derated to 70%.
    let ae_ratio = match req.radial_engagement {
        Some(ae) if ae.is_finite() && ae > 0.0 => (ae / tool.diameter.max(1e-6)).clamp(0.0, 1.0),
        _ => 1.0,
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
    if req.radial_stock < 0.0 {
        return Err(Error::config(format!(
            "{}: radial_stock must not be negative",
            req.id
        )));
    }
    if matches!(req.entry, EntryMode::Helix) {
        return Err(Error::config(format!(
            "{}: a contour cuts a profile, and a helical entry needs an area to spiral down in: give `ramp` \
             (descend along the profile) or `plunge`",
            req.id
        )));
    }
    if req.boundary.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the contour boundary is empty",
            req.id
        )));
    }
    if let Some(tabs) = req.tabs {
        validate_tabs(&req.id, tabs, req.depth, req.boundary.total_length())?;
    }

    let tool_r = tool.radius();
    let path_region = req
        .boundary
        .inflate(req.side.sign() * (tool_r + req.radial_stock));
    if path_region.is_empty() {
        return Err(Error::geometry(format!(
            "{}: a {} mm cutter leaves nothing to cut on the {} of this boundary",
            req.id,
            tool.diameter,
            req.side.as_str()
        )));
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
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(req.arcs);
    b.retract()?;

    let loops = path_region.loops().to_vec();
    let starts: Vec<P2> = loops
        .iter()
        .map(|l| l.first().copied().unwrap_or(P2::ORIGIN))
        .collect();
    let order = crate::order::nearest_neighbour_order(None, &starts);

    // What each pass is, against the cutter's rotation. An outside profile keeps its material
    // *inside* the loop and inside one keeps it outside, so the two are walked the opposite way
    // round: that reversal is the difference between climbing both features and climbing one of
    // them by luck.
    let mut report = DirectionReport::new(&req.policy);
    let mut pass_no: u32 = 0;

    // Protect every loop, including nearby bridges on a different loop.
    let protected = lead_guards(req, &path_region)?;
    for li in order {
        let Some(loop_pts) = loops.get(li) else {
            continue;
        };
        if loop_pts.len() < 3 {
            continue;
        }
        // A loop of the path region at even nesting depth has the boundary's own area inside
        // it; at odd depth (a hole in that area) it has it outside. `Side::Outside` profiles a
        // part, so that area is the material; `Side::Inside` profiles a void, so the material
        // is on the other side of the same winding.
        let depth = path_region.depths().get(li).copied().unwrap_or(0);
        let area_inside = depth % 2 == 0;
        let material_inside = match req.side {
            Side::Outside => area_inside,
            Side::Inside => !area_inside,
        };
        let loop_pts = req.policy.orient(loop_pts, material_inside);
        let ccw = crate::geom::polygon_signed_area(&loop_pts) > 0.0;
        let sense = req.policy.sense_of(material_inside, ccw);
        // Waste side (away from finished part material): when travelling CCW the inside of the
        // loop is to the left; if material is on the left (`material_inside == ccw`), the waste
        // side is to the right, otherwise to the left.
        let default_lead_side = if material_inside == ccw {
            LeadSide::Right
        } else {
            LeadSide::Left
        };
        pass_no += 1;

        let walk = Walk::new(loop_pts.clone(), true);
        let total = walk.total_length();
        if total <= 1e-6 {
            continue;
        }
        #[allow(clippy::cast_precision_loss)]
        let passes = levels.len() as f64;
        report.pass(sense, total * passes);

        // One pass that has material within the cutter's radius on both sides cuts two walls at
        // once, and the second one is conventional whichever way the pass runs. Naming the span
        // and the cutter is the honest answer; silently reporting "climb" would not be.
        let material = |p: P2| match req.side {
            Side::Outside => req.boundary.contains(p),
            Side::Inside => !req.boundary.contains(p),
        };
        if let Some((from, to)) = both_sides_span(&loop_pts, &material, tool_r) {
            report.force(
                pass_no,
                from,
                to,
                format!(
                    "material sits within one {:.2} mm cutter radius on both sides of this pass, so it cuts two \
                     walls and only the one on the {side} of travel can be {}",
                    tool_r,
                    req.policy.mode.as_str(),
                    side = match req.policy.material_side() {
                        crate::direction::MaterialSide::Left => "left",
                        crate::direction::MaterialSide::Right => "right",
                    }
                ),
            );
        }

        let spans = tab_spans_on(req.tabs, boundary_loop_for(req.boundary, &loop_pts), &loop_pts, total);
        let schedule = super::corner::Schedule::new(
            &loop_pts,
            material_inside == ccw,
            tool_r,
            settings.feed,
            req.corner_min_feed.filter(|_| !settings.pin_feed),
        );
        let joins = (req.corner_relief && req.arcs).then(|| Joins::new(req, &protected, material_inside == ccw));
        let legacy = start_distance(&spans, total);
        let overlap = req.overlap.clamp(0.0, total * 0.5);
        let ramped = !matches!(req.entry, EntryMode::Plunge) && req.lead_in.is_none();
        let leads_clear = |s: f64| {
            if protected.is_empty() {
                return true;
            }
            let clear = |d: f64, lead: Lead, entering: bool| {
                let Some((p, t)) = walk.point_at(d) else { return false };
                let side = lead.side.unwrap_or(default_lead_side);
                let pieces = if entering { lead_in_pieces(p, t, lead, side) } else { lead_out_pieces(p, t, lead, side) };
                pieces.iter().all(|piece| lead_clear(piece, &protected, tool_r))
            };
            let cleanup = if ramped { entry_length(settings.stepdown, total, &spans, s, req.ramp_angle_deg) } else { 0.0 };
            req.lead_in.is_none_or(|lead| clear(s, lead, true))
                && req.lead_out.is_none_or(|lead| {
                    (levels.len() == 1 || clear(s + overlap, lead, false))
                        && clear(s + cleanup.max(overlap), lead, false)
                })
        };
        let flat = if req.smart_seam && req.side == Side::Outside && material_inside {
            let ramp = if ramped {
                entry_length(settings.stepdown, total, &[], 0.0, req.ramp_angle_deg)
            } else {
                0.0
            };
            flat_start(&walk, &spans, tool_r, overlap, ramp, leads_clear)
        } else {
            None
        };
        if req.require_flat && flat.is_none() {
            return Err(Error::geometry("no accessible flat for tangential leads"));
        }
        let s0 = flat.unwrap_or(legacy);
        if !leads_clear(s0) {
            return Err(Error::config("a contour lead would cut a holding tab or its ramp"));
        }
        if overlap > 0.0 && !clear_interval(s0, overlap, &spans, total) {
            return Err(Error::config("contour overlap crosses a holding tab or its ramp"));
        }
        // A plunge and a lead both descend somewhere other than along the profile, so the loop
        // itself starts at depth: the entry ramp is what is left when neither was asked for.
        let plunge = matches!(req.entry, EntryMode::Plunge);
        let entry_len = if plunge || req.lead_in.is_some() {
            0.0
        } else {
            entry_length(settings.stepdown, total, &spans, s0, req.ramp_angle_deg)
        };
        // Only the approach is fixed across levels.
        let Some((loop_start, loop_dir)) = walk.point_at(s0) else {
            continue;
        };
        let approach: Vec<Prim> = req
            .lead_in
            .map(|lead| {
                let side = lead.side.unwrap_or(default_lead_side);
                lead_in_pieces(loop_start, loop_dir, lead, side)
            })
            .unwrap_or_default();
        let arrive = approach.first().map(Prim::start).unwrap_or(loop_start);

        let mut cut_to = start_z;
        for (level_idx, z) in levels.iter().enumerate() {
            let is_final = level_idx + 1 == levels.len();
            b.reenter(arrive, cut_to)?;
            if !approach.is_empty() {
                // **The lead is where the cutter comes down.** It is cut at depth, descending from
                // the floor of the pass before to this one across its own length, so the wall is
                // met along the curve rather than plunged into at the seam.
                let first = b.segments().len();
                emit_descent(&mut b, &approach, cut_to, *z)?;
                b.mark_non_wall_from(first);
            } else if entry_len <= 0.0 {
                // Explicit `EntryMode::Plunge` without a lead-in: descend from `cut_to` into uncut
                // stock at the plunge feed rate (never at cutting feed).
                b.plunge_to(*z)?;
            }
            // On the final pass, a ramped entry leaves an uncut wedge over `[s0, s0 + entry_len]`
            // unless the cutter continues flat at `*z` across the ramp zone after closing the loop.
            // A ramp never peels. With relief, clear that wedge flat at
            // EVERY level, so the last lap only deepens an existing peel by
            // one stepdown. Ordinary profiles still defer cleanup to the end.
            let level_overlap = if (is_final || joins.is_some()) && entry_len > 0.0 {
                overlap.max(entry_len)
            } else {
                overlap
            };
            let knots = knots_for(
                s0,
                total,
                level_overlap,
                if entry_len <= 0.0 { *z } else { cut_to },
                *z,
                entry_len,
                &spans,
                tab_top(req.tabs, req.depth),
                joins.is_some(),
            );
            if schedule.active() {
                for w in knots.windows(2) {
                    let [(a, za), (d, zd)] = w else { continue };
                    if d - a <= 1e-9 {
                        continue;
                    }
                    for (lo, hi, feed) in schedule.spans(*a, *d, settings.feed) {
                        let z_at = |s| za + (zd - za) * ((s - a) / (d - a));
                        b.set_feed(Some(feed));
                        emit_profile(&mut b, &walk, &[(lo, z_at(lo)), (hi, z_at(hi))], joins.as_ref())?;
                    }
                }
                b.set_feed(None);
            } else {
                emit_profile(&mut b, &walk, &knots, joins.as_ref())?;
            }
            if let Some(lead) = req.lead_out {
                // Leave from the actual endpoint, including the final ramp cleanup.
                let (exit, tangent) = walk
                    .point_at((s0 + level_overlap).rem_euclid(total))
                    .ok_or_else(|| Error::geometry("missing contour exit tangent"))?;
                let retreat = lead_out_pieces(exit, tangent, lead, lead.side.unwrap_or(default_lead_side));
                let first = b.segments().len();
                emit_descent(&mut b, &retreat, *z, *z)?;
                b.mark_non_wall_from(first);
            }
            cut_to = *z;
        }
    }

    b.retract()?;
    b.validate()?;
    report.non_wall_cuts = b.non_wall_cuts();
    Ok(finish_with(
        &req.id,
        OpType::Contour,
        tool,
        settings,
        b.into_segments(),
        Some(report),
    ))
}

fn validate_tabs(id: &str, tabs: Tabs, depth: f64, total_length: f64) -> Result<()> {
    if tabs.count == 0 {
        return Err(Error::config(format!("{id}: tabs.count must be at least 1")));
    }
    if tabs.count > MAX_TABS {
        return Err(Error::config(format!(
            "{id}: tabs.count ({}) exceeds maximum supported tab count ({MAX_TABS})",
            tabs.count
        )));
    }
    if !tabs.width.is_finite() || tabs.width <= 0.0 {
        return Err(Error::config(format!(
            "{id}: tabs.width must be positive, got {}",
            tabs.width
        )));
    }
    if !tabs.height.is_finite() || tabs.height <= 0.0 {
        return Err(Error::config(format!(
            "{id}: tabs.height must be positive, got {}",
            tabs.height
        )));
    }
    if tabs.height >= -depth {
        return Err(Error::config(format!(
            "{id}: tabs.height {} is not less than the cut depth {}; the tab would never \
             hold anything",
            tabs.height, depth
        )));
    }
    #[allow(clippy::cast_precision_loss)]
    let needed = tabs.width * (tabs.count as f64) * 1.5;
    if total_length > 0.0 && needed > total_length {
        return Err(Error::config(format!(
            "{id}: {} tabs of {} mm do not fit around a {:.2} mm profile",
            tabs.count, tabs.width, total_length
        )));
    }
    Ok(())
}

/// Z of the top of the tabs. `depth` is negative, so this is above the floor.
fn tab_top(tabs: Option<Tabs>, depth: f64) -> f64 {
    match tabs {
        Some(t) => (depth + t.height).min(0.0),
        None => depth,
    }
}

/// Half-open `[start, end)` spans, in arc length around the loop, one per tab.
fn tab_spans(tabs: Option<Tabs>, total: f64) -> Vec<(f64, f64)> {
    let Some(t) = tabs else {
        return Vec::new();
    };
    if total <= 0.0 || t.count == 0 || t.count > MAX_TABS {
        return Vec::new();
    }
    let half = t.width / 2.0;
    let first = (t.start_deg / 360.0) * total;
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(t.count);
    for i in 0..t.count {
        #[allow(clippy::cast_precision_loss)]
        let centre = (first + (i as f64) * total / (t.count as f64)).rem_euclid(total);
        out.push((centre - half, centre + half));
    }
    out.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// Where a profile's tabs fall, in arc length round the **part's own boundary** — the stretches
/// of wall a release cut leaves standing.
///
/// This is the same arithmetic [`tab_spans`] does for a pass that has only its own path, applied
/// to the boundary itself: the centres are `start_deg` and then one every `total / count` mm round
/// the wall, each `width` wide. Passes of every radius bridge the same stretch of wall
/// ([`tab_spans_by_foot`] puts each pass vertex on this same ruler), so a reader that holds the
/// boundary — a stock model crediting the material a release cut leaves, a plan asking whether the
/// part is still held — measures the tabs exactly where the program will leave them.
pub fn boundary_tab_spans(tabs: Tabs, boundary: &[P2]) -> Vec<(f64, f64)> {
    let total = loop_length(boundary);
    if total <= 1e-9 || tabs.count == 0 || boundary.len() < 3 {
        return Vec::new();
    }
    tab_spans(Some(tabs), total)
}

/// Exact physical holding-tab bridges left by a tabbed contour pass on `boundary`.
///
/// Computed directly from [`boundary_tab_spans`] and the contour's geometry (never by scanning
/// emitted Z-levels, which breaks if an upper Z-level equals `top_z`, and never double-padded by
/// the prior cutter radius along the rim). Each returned [`crate::ops::deburr::TabKeepout`]
/// describes the actual physical metal bridge along the part boundary `[c - W/2, c + W/2]`
/// spanning `tool_diameter + radial_stock` across the cut kerf.
pub fn tab_keepouts_for(
    boundary: &Region,
    side: Side,
    tool_diameter: f64,
    radial_stock: f64,
    depth: f64,
    tabs: Tabs,
) -> Vec<crate::ops::deburr::TabKeepout> {
    if tabs.count == 0
        || tabs.count > MAX_TABS
        || !tabs.width.is_finite()
        || tabs.width <= 0.0
        || !tabs.height.is_finite()
        || tabs.height <= 0.0
        || !depth.is_finite()
    {
        return Vec::new();
    }
    let top_z = tab_top(Some(tabs), depth);
    let kerf_width = (tool_diameter.max(0.0) + radial_stock.max(0.0)).max(0.0);
    let mut out = Vec::new();
    for bloop in boundary.loops() {
        if bloop.len() < 3 {
            continue;
        }
        let spans = boundary_tab_spans(tabs, bloop);
        if spans.is_empty() {
            continue;
        }
        let walk = Walk::new(bloop.clone(), true);
        let total = walk.total_length();
        if total <= 1e-6 {
            continue;
        }
        for (a, b) in spans {
            let start = a.rem_euclid(total);
            let span_len = (b - a).min(total);
            if span_len <= 1e-6 {
                continue;
            }
            let Some(pts) = walk.sub(start, start + span_len) else {
                continue;
            };
            for w in pts.windows(2) {
                let p0 = w[0];
                let p1 = w[1];
                let seg = p1 - p0;
                let len = seg.norm();
                if len <= 1e-4 {
                    continue;
                }
                let n1 = P2::new(-seg.y / len, seg.x / len);
                let n2 = P2::new(seg.y / len, -seg.x / len);
                let mid = p0.lerp(p1, 0.5);
                let probe = P2::new(mid.x + n1.x * 0.02, mid.y + n1.y * 0.02);
                let n1_in_kerf = match side {
                    Side::Outside => !boundary.contains(probe),
                    Side::Inside => boundary.contains(probe),
                };
                let kerf_normal = if n1_in_kerf { n1 } else { n2 };
                out.push(crate::ops::deburr::TabKeepout::bridge(
                    p0,
                    p1,
                    kerf_normal,
                    kerf_width,
                    top_z,
                ));
            }
        }
    }
    out
}

/// The tab spans of **this pass**, carried from the part's own boundary.
///
/// A tab is a property of the finished part, so every operation that crosses that wall has to
/// bridge the same place. Measuring the tabs as a fraction of each pass's own path does not do
/// that: a pass leaving `radial_stock` runs a parallel offset of the wall, its perimeter is
/// longer by the offset's own addition, and the same fraction is therefore a different point
/// along the wall. The finish's bridges then land millimetres from the rough's — and step down
/// the shoulder/ramp the rough left, which the preflight rightly calls "a holding tab cut below
/// its top" even though both passes declared identical tabs.
///
/// The correspondence used here is the geometric one: **each point of the pass is matched to
/// the boundary point it was offset from**, and a stretch of the pass bridges exactly when its
/// boundary foot lies inside a tab. Matching by arc length (a tab's centre and ends measured
/// round the boundary, then dropped onto the path) is close but not exact — the parallel
/// curves have different lengths, so the error accumulates round the lap and is worst at a tab
/// that covers a corner, where the two passes' corner arcs are different radii. Walking the
/// pass once and reading its foot on the boundary puts every pass on the part's own ruler, so
/// any two passes bridge the same wall.
///
/// Falls back to the loop's own fraction when there is no boundary to read, or when the
/// correspondence is not usable (a boundary that doubles back on itself) — the plan is then
/// still valid, never refused.
fn tab_spans_on(tabs: Option<Tabs>, boundary: Option<&[P2]>, path: &[P2], total: f64) -> Vec<(f64, f64)> {
    let Some(t) = tabs else {
        return Vec::new();
    };
    let (Some(boundary), true) = (boundary, total > 0.0 && t.count > 0) else {
        return tab_spans(tabs, total);
    };
    let blen = loop_length(boundary);
    if blen <= 1e-9 {
        return tab_spans(tabs, total);
    }
    match tab_spans_by_foot(t, boundary, blen, path, total) {
        Some(spans) if !spans.is_empty() => spans,
        _ => tab_spans(tabs, total),
    }
}

/// One sample of the pass-to-boundary correspondence: how far round the pass, and the arc
/// length of the boundary point the pass is standing off from at that place.
struct Foot {
    /// Distance travelled round the pass, mm from its first vertex.
    s: f64,
    /// Boundary arc length under the pass, unrolled so it walks one way round the boundary.
    f: f64,
}

/// The pass's arc-length intervals whose boundary foot falls inside a tab.
///
/// `None` when the pass cannot be matched to the boundary at all; the caller then keeps the
/// fraction-of-the-path fallback.
fn tab_spans_by_foot(t: Tabs, boundary: &[P2], blen: f64, path: &[P2], total: f64) -> Option<Vec<(f64, f64)>> {
    let n = path.len();
    if n < 3 || total <= 1e-9 {
        return None;
    }
    // Walk the closed pass **three times**: the lap itself plus one either side, so a tab that
    // straddles the seam the pass starts on is found from real samples rather than from an
    // extrapolation that would put a corner arc in the wrong place.
    let mut feet: Vec<Foot> = Vec::with_capacity(3 * n);
    let mut s = -total;
    let mut prev: Option<f64> = None;
    for turn in 0..3 {
        for i in 0..n {
            if let Some(j) = i.checked_sub(1) {
                s += path[j].dist(path[i]);
            } else if turn > 0 {
                s += path[n - 1].dist(path[0]);
            }
            let raw = project_onto_loop(boundary, path[i])?;
            let Some(pr) = prev else {
                prev = Some(raw);
                feet.push(Foot { s, f: raw });
                continue;
            };
            let f = pr + wrap_delta(raw - pr, blen);
            prev = Some(f);
            feet.push(Foot { s, f });
        }
    }
    if feet.len() < 4 {
        return None;
    }
    // The correspondence over **this** lap: read at the seam (s = 0) and at the end of the lap,
    // interpolated between the samples either side.
    let mut f_end = None;
    let mut prev: Option<&Foot> = None;
    for foot in &feet {
        if let Some(p) = prev {
            if f_end.is_none() && (p.s - total) * (foot.s - total) <= 0.0 && (foot.s - p.s).abs() > 1e-12 {
                let t = (total - p.s) / (foot.s - p.s);
                f_end = Some(p.f + (foot.f - p.f) * t);
            }
        }
        prev = Some(foot);
    }
    let lap = f_end?;
    let first_f = feet
        .iter()
        .enumerate()
        .find(|(_, foot)| foot.s >= 0.0)
        .map(|(k, foot)| match k.checked_sub(1).and_then(|j| feet.get(j)) {
            Some(p) if (foot.s - p.s).abs() > 1e-12 => {
                let t = (0.0 - p.s) / (foot.s - p.s);
                p.f + (foot.f - p.f) * t
            }
            _ => foot.f,
        })?;

    // Which way round the boundary the pass runs. A pass walked against the boundary's own
    // vertex order reports a decreasing foot; mirror it so "inside a tab" stays a simple
    // interval test.
    let drift = lap - first_f;
    if drift.abs() < blen * 0.5 {
        // Less than half a lap of correspondence over a full lap of path: this is not the
        // boundary loop the pass was offset from.
        return None;
    }
    let mirrored = drift < 0.0;

    if t.count == 0 || t.count > MAX_TABS {
        return None;
    }
    let half = t.width / 2.0;
    let first_deg = (t.start_deg / 360.0) * blen;
    let mid = (first_f + lap) / 2.0;

    let mut out: Vec<(f64, f64)> = Vec::with_capacity(t.count);
    for i in 0..t.count {
        #[allow(clippy::cast_precision_loss)]
        let centre_bl = first_deg + (i as f64) * blen / (t.count as f64);
        // Take the copy of this tab that lies on the lap the pass walks.
        let ring = ((mid - centre_bl) / blen).round();
        let centre = centre_bl + ring * blen;
        // The foot interval this tab covers, in the direction the foot is walked.
        let (from, to) = if mirrored {
            (-(centre + half), -(centre - half))
        } else {
            (centre - half, centre + half)
        };
        out.extend(split_across(&feet, mirrored, from, to));
    }
    out.retain(|(a, b)| b - a > 1e-6);
    if out.is_empty() {
        return None;
    }
    // Bring each span forward into the pass's own lap: a tab that straddles the seam the pass
    // starts on then runs past the end of the lap instead of starting before its beginning.
    let mut norm: Vec<(f64, f64)> = out
        .into_iter()
        .map(|(a, b)| {
            let start = a.rem_euclid(total);
            (start, start + (b - a))
        })
        .collect();
    norm.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    Some(norm)
}

/// The foot arc length of one sample, in the direction the pass walks it.
fn foot_at(foot: &Foot, mirrored: bool) -> f64 {
    if mirrored {
        -foot.f
    } else {
        foot.f
    }
}

/// Where the pass crosses a foot interval `[from, to]`, in pass arc length. A tab that wraps
/// the pass's own seam is answered as two intervals, one at each end of the lap.
fn split_across(feet: &[Foot], mirrored: bool, from: f64, to: f64) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(2);
    if let (Some(a), Some(b)) = (
        pass_at_foot(feet, mirrored, from),
        pass_at_foot(feet, mirrored, to),
    ) {
        if b >= a {
            out.push((a, b));
        } else {
            out.push((a, feet.last().map_or(a, |f| f.s)));
            out.push((0.0, b));
        }
    }
    out
}

/// The pass arc length at which its foot reaches `value`, by linear interpolation between the
/// samples. `None` when the lap never reaches it.
fn pass_at_foot(feet: &[Foot], mirrored: bool, value: f64) -> Option<f64> {
    let mut prev: Option<&Foot> = None;
    for foot in feet {
        if let Some(p) = prev {
            let (fa, fb) = (foot_at(p, mirrored), foot_at(foot, mirrored));
            if (fb - fa).abs() > 1e-12 && (value - fa) * (value - fb) <= 0.0 {
                let t = (value - fa) / (fb - fa);
                return Some(p.s + (foot.s - p.s) * t);
            }
        }
        prev = Some(foot);
    }
    None
}

/// The shortest signed way round a loop of length `blen` from `d`: `d` folded into
/// `(-blen/2, blen/2]`.
fn wrap_delta(d: f64, blen: f64) -> f64 {
    if blen <= 0.0 {
        return d;
    }
    let mut d = d.rem_euclid(blen);
    if d > blen / 2.0 {
        d -= blen;
    }
    d
}

/// The boundary loop a pass's path loop was offset from: the one whose centre lies nearest.
fn boundary_loop_for<'a>(boundary: &'a Region, path: &[P2]) -> Option<&'a [P2]> {
    let c = centre_of(path)?;
    boundary
        .loops()
        .iter()
        .filter(|l| l.len() >= 3)
        .min_by(|a, b| {
            let da = centre_of(a).map_or(f64::INFINITY, |q| c.dist(q));
            let db = centre_of(b).map_or(f64::INFINITY, |q| c.dist(q));
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(Vec::as_slice)
}

fn centre_of(points: &[P2]) -> Option<P2> {
    if points.is_empty() {
        return None;
    }
    let (mut sx, mut sy) = (0.0, 0.0);
    for p in points {
        sx += p.x;
        sy += p.y;
    }
    #[allow(clippy::cast_precision_loss)]
    let n = points.len() as f64;
    Some(P2::new(sx / n, sy / n))
}

/// Length of a closed polyline.
fn loop_length(points: &[P2]) -> f64 {
    let mut total = 0.0;
    for i in 0..points.len() {
        total += points[i].dist(points[(i + 1) % points.len()]);
    }
    total
}

/// Arc length along a closed polyline of the point nearest `p`.
fn project_onto_loop(path: &[P2], p: P2) -> Option<f64> {
    if path.len() < 2 {
        return None;
    }
    let mut best: Option<(f64, f64)> = None;
    let mut at = 0.0;
    for i in 0..path.len() {
        let a = path[i];
        let b = path[(i + 1) % path.len()];
        let ab = b - a;
        let len2 = ab.dot(ab);
        let len = len2.sqrt();
        let t = if len2 <= f64::EPSILON {
            0.0
        } else {
            ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
        };
        let d = p.dist(a + ab * t);
        if best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, at + len * t));
        }
        at += len;
    }
    best.map(|(_, s)| s)
}

/// Physical bridges plus the cutter-width strip swept by each tab transition.
fn lead_guards(req: &ContourRequest<'_>, paths: &Region) -> Result<Vec<TabKeepout>> {
    let Some(tabs) = req.tabs.filter(|_| req.corner_relief || req.lead_in.is_some() || req.lead_out.is_some()) else {
        return Ok(Vec::new());
    };
    let mut out = tab_keepouts_for(req.boundary, req.side, req.tool.diameter, req.radial_stock, req.depth, tabs);
    for (i, pts) in paths.loops().iter().enumerate() {
        let inside = (paths.depths().get(i).copied().unwrap_or(0) % 2 == 0) == (req.side == Side::Outside);
        let walk = Walk::new(req.policy.orient(pts, inside), true);
        let total = walk.total_length();
        let spans = tab_spans_on(Some(tabs), boundary_loop_for(req.boundary, walk.points()), walk.points(), total);
        let ramp = tab_margin(&spans);
        for (a, b) in spans {
            let lo = (a - ramp).rem_euclid(total);
            let strip = walk.sub(lo, lo + (b - a + 2.0 * ramp).min(total))
                .ok_or_else(|| Error::geometry("cannot resolve tab ramp clearance"))?;
            for w in strip.windows(2) {
                if let [p, q] = w {
                    out.push(TabKeepout::capsule(*p, *q, req.tool.radius(), tab_top(Some(tabs), req.depth)));
                }
            }
        }
    }
    Ok(out)
}

/// A half-step margin covers the continuous primitive between samples, and
/// the chord tolerance covers the polyline emitted for an arc.
fn lead_clear(piece: &Prim, guards: &[TabKeepout], r: f64) -> bool {
    let len = piece.length();
    if !len.is_finite() || len > 25_000.0 {
        return false;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = (len / 0.25).ceil().max(1.0) as u32;
    let pad = r + 0.005 + len / (2.0 * f64::from(n));
    (0..=n).all(|k| {
        let p = piece.point_at(f64::from(k) / f64::from(n));
        guards.iter().all(|g| dist_to_tab_keepout(p, g) > pad + g.radius)
    })
}

fn tab_margin(spans: &[(f64, f64)]) -> f64 {
    spans.first().map_or(0.0, |(a, b)| ((b - a) / 2.0).max(0.5))
}

fn clear_interval(s: f64, len: f64, spans: &[(f64, f64)], total: f64) -> bool {
    let margin = tab_margin(spans);
    spans.iter().all(|&(a, b)| {
        let next = (a - margin - s).rem_euclid(total);
        next > len + 1e-6 && next + (b - a) + 2.0 * margin < total - 1e-6
    })
}

/// Merge collinear fragments, including a run split by the original seam. Subtract
/// the projected bridge and its two ramps, then rank usable flats by free length.
fn flat_start(walk: &Walk, spans: &[(f64, f64)], r: f64, overlap: f64, ramp: f64, clear: impl Fn(f64) -> bool) -> Option<f64> {
    let pts = walk.points();
    let total = walk.total_length();
    let mut corners = Vec::new();
    let mut prev = *pts.last()?;
    let mut s = 0.0;
    for (&p, &next) in pts.iter().zip(pts.iter().cycle().skip(1)) {
        let a = (p - prev).unit();
        let b = (next - p).unit();
        if a.cross(b).abs() > 1e-6 || a.dot(b) <= 0.0 {
            corners.push(s);
        }
        s += p.dist(next);
        prev = p;
    }
    corners.push(*corners.first()? + total);
    let mut best: Option<(f64, P2, f64)> = None;
    let margin = tab_margin(spans);
    for pair in corners.windows(2) {
        let &[a, b] = pair else { continue };
        if b - a < 2.0 * r {
            continue;
        }
        let mut free = vec![(a, b)];
        for &(lo, hi) in spans {
            let start = a + (lo - margin - a).rem_euclid(total);
            for x in [start - total, start] {
                let y = x + hi - lo + 2.0 * margin;
                free = free
                    .into_iter()
                    .flat_map(|(u, v)| [(u, v.min(x)), (u.max(y), v)])
                    .filter(|(u, v)| v - u >= 2.0 * r)
                    .collect();
            }
        }
        for (lo, hi) in free {
            let guard = 0.25 * r;
            if hi - lo < 2.0 * r || hi - lo < overlap + 2.0 * guard {
                continue;
            }
            let mid = ((lo + hi) * 0.5).min(hi - overlap - guard).rem_euclid(total);
            if !clear_interval(mid, ramp.max(overlap), spans, total) {
                continue;
            }
            let Some(s) = [mid, (lo + 0.25 * (hi - lo)).rem_euclid(total), (lo + 0.75 * (hi - lo)).rem_euclid(total)]
                .into_iter()
                .find(|&d| clear_interval(d, ramp.max(overlap), spans, total) && clear(d)) else { continue };
            let (p, _) = walk.point_at(s)?;
            let score = hi - lo;
            if best.is_none_or(|(old, q, _)| score > old + 1e-7 || ((score - old).abs() < 1e-7 && (p.x, p.y) < (q.x, q.y))) {
                best = Some((score, p, s));
            }
        }
    }
    best.map(|v| v.2)
}

/// Where to start the pass: the middle of the widest gap between tabs, so the lead-in
/// ramp never runs into a tab.
fn start_distance(spans: &[(f64, f64)], total: f64) -> f64 {
    if spans.is_empty() {
        return 0.0;
    }
    let mut best = (0.0_f64, 0.0_f64); // (gap, midpoint)
    for i in 0..spans.len() {
        let (_, end_i) = spans.get(i).copied().unwrap_or((0.0, 0.0));
        let (start_next, _) = spans
            .get((i + 1) % spans.len())
            .copied()
            .unwrap_or((0.0, 0.0));
        let gap = if i + 1 == spans.len() {
            start_next + total - end_i
        } else {
            start_next - end_i
        };
        if gap > best.0 {
            best = (gap, end_i + gap / 2.0);
        }
    }
    best.1.rem_euclid(total)
}

/// Length of the lead-in ramp: a stepdown at the ramp angle, clipped so it cannot run
/// into the next tab and so a tiny loop still gets a usable ramp.
fn entry_length(stepdown: f64, total: f64, spans: &[(f64, f64)], s0: f64, ramp_angle_deg: f64) -> f64 {
    let angle = if ramp_angle_deg.is_finite() && ramp_angle_deg > 0.0 && ramp_angle_deg < 90.0 {
        ramp_angle_deg.to_radians()
    } else {
        DEFAULT_RAMP_ANGLE_DEG.to_radians()
    };
    let wanted = stepdown / angle.tan();
    let gap = if spans.is_empty() {
        total
    } else {
        let tab_ramp = tab_margin(spans);
        spans
            .iter()
            .map(|(a, _)| ((a - s0).rem_euclid(total) - tab_ramp).max(0.01))
            .fold(total, f64::min)
    };
    wanted.min(total * 0.25).min((gap * 0.9).max(0.01)).max(0.01)
}

/// Cut pieces exactly, with Z interpolated linearly from `z_from` to `z_to` across their length.
///
/// A lead is where the cutter comes down: the descent is spread over the lead's own arc (or line)
/// instead of being a plunge at the point where it meets the wall. Called with `z_from == z_to` it
/// is a plain cut at depth, which is what a lead-out is.
fn emit_descent(b: &mut PathBuilder, pieces: &[Prim], z_from: f64, z_to: f64) -> Result<()> {
    let total: f64 = pieces.iter().map(Prim::length).sum();
    let mut at = 0.0;
    for p in pieces {
        let len = p.length();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let steps = match p {
            Prim::Arc(arc) => arc.segments_for(0.005).max(2),
            _ => 2,
        };
        if steps > 100_000 || !len.is_finite() {
            return Err(Error::geometry("lead exceeds sampling budget"));
        }
        for k in 0..=steps {
            #[allow(clippy::cast_precision_loss)]
            let f = k as f64 / steps as f64;
            let s = p.point_at(f);
            let g = if total <= 1e-12 { 1.0 } else { ((at + len * f) / total).clamp(0.0, 1.0) };
            b.feed(P3::at(s, z_from + (z_to - z_from) * g))?;
        }
        at += len;
    }
    Ok(())
}

/// Piecewise-linear z as a function of path distance, including entry ramp and tab lifts.
fn knots_for(
    s0: f64,
    total: f64,
    overlap: f64,
    z_from: f64,
    z_to: f64,
    entry_len: f64,
    spans: &[(f64, f64)],
    tab_z: f64,
    relief: bool,
) -> Vec<(f64, f64)> {
    let end = s0 + total + overlap;
    let mut knots: Vec<(f64, f64)> = vec![(s0, z_from), (s0 + entry_len, z_to)];
    // Walk::sub visits each vertex once. Split at closure when an
    // explicit overlap would otherwise ask for more than one lap.
    if overlap > entry_len + 1e-9 {
        knots.push((s0 + total, z_to));
    }
    // A peel depends on the length of its incident edges. Keep the
    // same XY breaks above the tabs so lower levels cannot add a peel.
    if relief || z_to < tab_z - 1e-9 {
        let tab_z = tab_z.max(z_to);
        let ramp = tab_margin(spans);
        for (a, b) in spans {
            // Unroll the span so it lies after the start of this pass.
            let mut start = *a;
            while start < s0 {
                start += total;
            }
            let stop = start + (b - a);
            let up = (start - ramp).max(s0 + entry_len + 1e-6);
            if up >= end - 1e-6 || start >= end - 1e-6 {
                continue;
            }
            knots.push((up, z_to));
            knots.push((start.max(up), tab_z));
            knots.push((stop.min(end), tab_z));
            knots.push(((stop + ramp).min(end), z_to));
        }
    }
    knots.push((end, z_to));
    // Monotonic distances, and drop duplicates that would emit zero-length moves.
    knots.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(knots.len());
    for k in knots {
        if let Some(last) = out.last_mut() {
            if (last.0 - k.0).abs() < 1e-9 {
                last.1 = k.1;
                continue;
            }
        }
        out.push(k);
    }
    out
}

pub(super) fn emit_knots(b: &mut PathBuilder, walk: &Walk, knots: &[(f64, f64)]) -> Result<()> {
    emit_profile(b, walk, knots, None)
}

fn emit_profile(b: &mut PathBuilder, walk: &Walk, knots: &[(f64, f64)], joins: Option<&Joins<'_>>) -> Result<()> {
    for w in knots.windows(2) {
        let (Some(&(d0, z0)), Some(&(d1, z1))) = (w.first(), w.get(1)) else {
            continue;
        };
        let span = d1 - d0;
        if span <= 1e-9 {
            continue;
        }
        let Some(pts) = walk.sub(d0, d1) else {
            continue;
        };
        if let Some(j) = joins {
            j.emit(b, &pts, span, z0, z1)?;
            continue;
        }
        let mut acc = 0.0_f64;
        let mut prev: Option<P2> = None;
        for p in &pts {
            if let Some(q) = prev {
                acc += q.dist(*p);
            }
            let t = (acc / span).clamp(0.0, 1.0);
            b.feed(P3::at(*p, z0 + (z1 - z0) * t))?;
            prev = Some(*p);
        }
    }
    Ok(())
}

/// The knots still own the seam, feed changes, Z and tab projection. Never
/// replace a partial join crossing one of those boundaries.
struct Joins<'a> {
    boundary: &'a Region,
    guards: &'a [TabKeepout],
    inside: bool,
    side: f64,
    tool: f64,
    offset: f64,
    rolls: Vec<(P2, P2, P2)>,
}

impl<'a> Joins<'a> {
    fn new(req: &ContourRequest<'a>, guards: &'a [TabKeepout], left: bool) -> Self {
        let side = if left { 1.0 } else { -1.0 };
        let tool = req.tool.radius();
        let offset = tool + req.radial_stock;
        let mut rolls = Vec::new();
        for ring in req.boundary.loops() {
            for (i, &c) in ring.iter().enumerate() {
                let u = (c - ring[(i + ring.len() - 1) % ring.len()]).unit();
                let v = (ring[(i + 1) % ring.len()] - c).unit();
                if u.dot(v) > 0.98 || u.dot(v) < -0.999 {
                    continue;
                }
                // Either winding of the source is possible. Only a complete
                // matching round join on the oriented offset can be replaced.
                let a = c - u.perp() * (offset * u.cross(v).signum());
                let b = c - v.perp() * (offset * u.cross(v).signum());
                rolls.push(if u.cross(v) * side > 0.0 { (a, b, c) } else { (b, a, c) });
            }
        }
        rolls.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
        Self { boundary: req.boundary, guards, inside: req.side == Side::Inside, side, tool, offset, rolls }
    }

    fn clear(&self, c: P2, radius: f64) -> bool {
        self.guards.iter().all(|g| dist_to_tab_keepout(c, g) > self.tool + radius + g.radius + 0.002)
    }

    fn roll(&self, pts: &[P2]) -> Option<(usize, P2, P2, P2)> {
        let p = *pts.first()?;
        let lo = self.rolls.partition_point(|a| a.0.x < p.x - 0.002);
        for &(a, b, c) in &self.rolls[lo..] {
            if a.x > p.x + 0.002 {
                break;
            }
            if a.dist(p) > 0.002 {
                continue;
            }
            let mut prev = a;
            for (i, &q) in pts.iter().enumerate().skip(1) {
                if (c.dist(q) - self.offset).abs() > 0.002 || (prev - c).cross(q - c) * self.side <= 0.0 {
                    break;
                }
                prev = q;
                if q.dist(b) > 0.002 {
                    continue;
                }
                // For a minor sweep every radial vector is a positive
                // combination of the endpoint radii. An edge behind both
                // tangent planes through c cannot meet the swept disk. All
                // other edges must lie outside the entire swept circle.
                let safe = self.boundary.loops().iter().all(|ring| {
                    ring.iter().zip(ring.iter().cycle().skip(1)).all(|(&x, &y)| {
                        [x, y].iter().all(|&t| (t - c).dot(a - c) <= 1e-10 && (t - c).dot(b - c) <= 1e-10)
                            || crate::geom::point_segment_distance(c, x, y) >= 2.0 * self.offset
                    })
                });
                if safe && self.clear(c, self.offset) {
                    return Some((i, a, b, c));
                }
                break;
            }
        }
        None
    }

    fn emit(&self, path: &mut PathBuilder, pts: &[P2], span: f64, z0: f64, z1: f64) -> Result<()> {
        let mut distance = 0.0;
        let z = |d: f64| z0 + (z1 - z0) * (d / span).clamp(0.0, 1.0);
        let mut i = 0;
        let mut next_peel = 0.0;
        while i < pts.len() {
            let p = pts[i];
            if i > 0 {
                distance += pts[i - 1].dist(p);
            }
            if let Some((n, a, b, c)) = self.roll(&pts[i..]).filter(|&(n, a, b, _)| {
                (i > 0 || p.dist(a) < 1e-8) && (i + n + 1 < pts.len() || pts[i + n].dist(b) < 1e-8)
            })
            {
                path.feed(P3::at(a, z(distance)))?;
                for w in pts[i..=i + n].windows(2) {
                    distance += w[0].dist(w[1]);
                }
                path.helical_arc_to(a, b, z(distance), c, self.side < 0.0)?;
                i += n + 1;
                continue;
            }
            // A sloping tab shoulder or entry is never a peel. The entire
            // orbit, including its cutter envelope, must fit on the waste side.
            let peel = (z0 == z1 && i > 0 && i + 1 < pts.len() && distance >= next_peel)
                .then(|| super::corner::peel(&pts[i - 1..], self.side, self.tool))
                .flatten();
            if let Some((a, b, c)) = peel.filter(|&(a, _, c)| {
                self.inside == self.boundary.contains(c)
                    && self.boundary.clearance(c) + 1e-8 >= self.offset + c.dist(a)
                    && self.clear(c, c.dist(a))
            })
            {
                let cw = self.side > 0.0;
                path.feed(P3::at(a, z0))?;
                let first = path.segments().len();
                path.arc_to(a, b, z0, c, cw)?;
                // Keep the return close to the kerf on a larger fillet.
                // Both turnarounds and their common tangent lie in the
                // checked disk. No reversal, dwell or chord across the part.
                let radius = (0.4 * self.tool).min(c.dist(a));
                let ca = a + (c - a).unit() * radius;
                let cb = b + (c - b).unit() * radius;
                let back = ((c - a) + (c - b)).unit() * radius;
                path.arc_to(b, cb + back, z0, cb, cw)?;
                if ca.dist(cb) > 1e-8 {
                    path.feed(P3::at(ca + back, z0))?;
                }
                path.arc_to(ca + back, a, z0, ca, cw)?;
                path.mark_non_wall_from(first);
                next_peel = distance + self.tool.max(a.dist(b));
            }
            path.feed(P3::at(p, z(distance)))?;
            i += 1;
        }
        Ok(())
    }
}

/// Discretisation tolerance used when a boundary has to become a polygon.
pub const BOUNDARY_CHORD_TOL: f64 = CHORD_TOL;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::model::Segment;
    use crate::tool::{Tool, ToolType};

    fn square(side: f64) -> Region {
        Region::rect(Bounds::new(
            P2::new(-side / 2.0, -side / 2.0),
            P2::new(side / 2.0, side / 2.0),
        ))
    }

    fn six_mm_flat() -> Tool {
        Tool::new("T1", ToolType::Flat, 6.0)
    }

    #[test]
    fn an_outside_profile_runs_one_tool_radius_clear_of_the_part() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let settings = Settings::default();
        let req = ContourRequest::new("c1", &tool, settings, &part, Side::Outside, -3.0);
        let op = plan(&req).expect("plan");
        assert_eq!(op.kind, OpType::Contour);
        let mut max_x: f64 = 0.0;
        for seg in &op.segments {
            if !seg.is_cut() {
                continue;
            }
            let p = P2::new(seg.to()[0], seg.to()[1]);
            // The cutter centre stays at least a radius away from the finished wall.
            assert!(
                part.clearance(p) >= 3.0 - crate::region::OFFSET_SIMPLIFY_MM - 1e-9,
                "tool centre {p:?} is inside the part's cutter radius zone"
            );
            max_x = max_x.max(p.x.abs());
        }
        // Flat sides end up at 20 + 3 = 23; the corners are rounded by the radius.
        assert!(
            (max_x - 23.0).abs() < crate::region::OFFSET_SIMPLIFY_MM,
            "max |x| = {max_x}"
        );
    }

    #[test]
    fn an_inside_profile_of_a_hole_runs_inside_it() {
        let hole = square(20.0);
        let tool = six_mm_flat();
        let req = ContourRequest::new("c1", &tool, Settings::default(), &hole, Side::Inside, -3.0);
        let op = plan(&req).expect("plan");
        let mut max_x = 0.0_f64;
        for seg in &op.segments {
            if seg.is_cut() {
                max_x = max_x.max(seg.to()[0].abs());
            }
        }
        // 10 - 3 = 7.
        assert!(
            (max_x - 7.0).abs() < crate::region::OFFSET_SIMPLIFY_MM,
            "max |x| = {max_x}"
        );
    }

    #[test]
    fn radial_stock_moves_the_path_off_the_wall() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("c1", &tool, Settings::default(), &part, Side::Outside, -3.0);
        req.radial_stock = 0.5;
        let op = plan(&req).expect("plan");
        let max_x = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[0].abs())
            .fold(0.0_f64, f64::max);
        assert!(
            (max_x - 23.5).abs() < crate::region::OFFSET_SIMPLIFY_MM,
            "max |x| = {max_x}"
        );
    }

    fn tab_runs(op: &Operation, z: f64) -> Vec<f64> {
        // Total XY length of each contiguous run of cuts at `z`.
        let mut runs: Vec<f64> = Vec::new();
        let mut current = 0.0_f64;
        let mut prev: Option<P2> = None;
        for seg in &op.segments {
            if !seg.is_cut() || (seg.to()[2] - z).abs() > 1e-6 {
                if current > 1e-9 {
                    runs.push(current);
                }
                current = 0.0;
                prev = None;
                continue;
            }
            let p = P2::new(seg.to()[0], seg.to()[1]);
            if let Some(q) = prev {
                current += q.dist(p);
            }
            prev = Some(p);
        }
        if current > 1e-9 {
            runs.push(current);
        }
        runs
    }

    /// Total XY length of every cut at `z`.
    fn path_length(op: &Operation, z: f64) -> f64 {
        let mut total = 0.0;
        let mut prev: Option<P2> = None;
        for seg in &op.segments {
            let at_z = seg.is_cut() && (seg.to()[2] - z).abs() < 1e-6;
            let p = P2::new(seg.to()[0], seg.to()[1]);
            if at_z {
                if let Some(q) = prev {
                    total += q.dist(p);
                }
                prev = Some(p);
            } else {
                prev = None;
            }
        }
        total
    }

    /// The point `at` millimetres along a closed polyline, as the pass walks it.
    fn point_at(points: &[P2], at: f64) -> P2 {
        let total = loop_length(points);
        let mut left = at.rem_euclid(total);
        for i in 0..points.len() {
            let (a, b) = (points[i], points[(i + 1) % points.len()]);
            let len = a.dist(b);
            if len <= 1e-12 {
                continue;
            }
            if left <= len {
                return a + (b - a) * (left / len);
            }
            left -= len;
        }
        points[0]
    }

    /// **Two passes over one wall bridge the same stretch of the part.**
    ///
    /// A rough leaving 0.3103 mm on the wall runs a parallel offset whose perimeter is longer by
    /// the allowance, so a bridge placed by arc length round each pass lands millimetres from the
    /// other one's. Read as feet on the part's own boundary, the two passes must name the same
    /// places — that is what lets the preflight accept a rough and its finish over one set of tabs.
    #[test]
    fn a_rough_and_its_finish_bridge_the_same_stretch_of_wall() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let boundary: Vec<P2> = part.loops()[0].clone();
        let blen = loop_length(&boundary);
        let mut tabs = Tabs::new(4, 6.0, 1.0);
        tabs.start_deg = 30.0; // clear of the corners, where the two passes' arcs differ anyway

        let spans_of = |leave: f64| {
            let path: Vec<P2> = part.inflate(tool.radius() + leave).loops()[0].clone();
            let total = loop_length(&path);
            let spans = tab_spans_on(Some(tabs), Some(&boundary), &path, total);
            let feet: Vec<(f64, f64)> = spans
                .iter()
                .filter_map(|&(a, b)| {
                    Some((
                        project_onto_loop(&boundary, point_at(&path, a))?,
                        project_onto_loop(&boundary, point_at(&path, b))?,
                    ))
                })
                .collect();
            (spans, feet)
        };
        let (rough, rough_feet) = spans_of(0.3103);
        let (finish, finish_feet) = spans_of(0.0);
        assert_eq!(rough.len(), 4, "the rough's bridges: {rough:?}");
        assert_eq!(finish.len(), 4, "the finish's bridges: {finish:?}");
        assert_eq!(rough_feet.len(), 4);
        assert_eq!(finish_feet.len(), 4);
        for (i, ((a0, b0), (a1, b1))) in rough_feet.iter().zip(finish_feet.iter()).enumerate() {
            for (x, y) in [(*a0, *a1), (*b0, *b1)] {
                let off = wrap_delta(x - y, blen).abs();
                assert!(off < 0.05, "tab {i}: the two passes' bridge ends stand {off:.3} mm apart on the wall");
            }
        }
    }

    #[test]
    fn tabs_leave_bridges_at_every_level_below_the_tab_top() {
        // 40 x 40 part, 6 mm cutter, floor at -3, four 6 mm x 1 mm tabs. With a 1 mm
        // stepdown the levels are -1, -2 and -3 and the tab top is -2, so the passes at -1
        // and -2 cut the whole profile and only the floor pass lifts over the bridges.
        //
        // The tabs start 45° along the boundary so none of them covers a corner: a tab over a
        // corner bridges the corner's own arc as well (see the test below), and this one is about
        // a tab on a straight wall.
        let part = square(40.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("c1", &tool, Settings::default(), &part, Side::Outside, -3.0);
        let mut tabs = Tabs::new(4, 6.0, 1.0);
        tabs.start_deg = 45.0;
        req.tabs = Some(tabs);
        let op = plan(&req).expect("plan");

        // Exactly four bridges, each one tab wide, sitting at the tab top.
        let bridges: Vec<f64> = tab_runs(&op, -2.0)
            .into_iter()
            .filter(|r| (5.0..7.0).contains(r))
            .collect();
        assert_eq!(bridges.len(), 4, "bridges at the tab top: {bridges:?}");

        // The tab-top pass is the pass above it plus four 6 mm bridges, and the floor pass
        // is the pass above it minus each tab and the half-tab run-up and run-down.
        let above = path_length(&op, -1.0);
        let at_top = path_length(&op, -2.0);
        assert!(above > 100.0, "the -1 pass cut only {above} mm");
        assert!(
            (at_top - above - 24.0).abs() < 1.0,
            "tab-top pass {at_top} mm vs {above} + 24"
        );
        // The floor pass cleans up its entry ramp wedge after closing the loop, so it cuts the
        // full perimeter (`4 * 40 + 2*pi*3 = 178.85 mm`) minus the four 6 mm tabs and their
        // 3 mm run-up/run-down ramps (unlike intermediate pass -1, which leaves its ramp for -2).
        let ramp = 3.0;
        let floor = path_length(&op, -3.0);
        let full_perim = 4.0 * 40.0 + std::f64::consts::TAU * tool.radius();
        let expected_floor = full_perim - 4.0 * (6.0 + 2.0 * ramp);
        assert!(
            (floor - expected_floor).abs() < 2.0,
            "floor cut {floor} mm, expected {expected_floor}"
        );

        // The floor is reached and never passed.
        assert!((op.min_z() + 3.0).abs() < 1e-9, "min z {}", op.min_z());
    }

    /// **A tab centred on a corner is a width of the wall, not a length of the path.**
    ///
    /// The pass walks round the corner on a quarter arc of its own radius while the wall's own
    /// arc length under it does not advance at all, so a bridge measured as arc length round the
    /// path would spare almost nothing of the wall: a 6 mm bridge centred on a corner would leave
    /// a 0.65 mm nib. Measured on the part's own boundary, the tab keeps its stated 6 mm of wall
    /// and the cutter stays at the tab top round the corner, so the bridge is that 6 mm **plus**
    /// the corner's arc.
    #[test]
    fn a_tab_over_a_corner_keeps_its_width_of_wall_and_rides_the_corner_arc() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("c1", &tool, Settings::default(), &part, Side::Outside, -3.0);
        req.tabs = Some(Tabs::new(4, 6.0, 1.0)); // four tabs, the first centred on a corner
        let op = plan(&req).expect("plan");

        let arc = std::f64::consts::FRAC_PI_2 * tool.radius();
        let expected = 6.0 + arc;
        let bridges: Vec<f64> = tab_runs(&op, -2.0)
            .into_iter()
            .filter(|r| (5.0..=(6.0 + arc + 0.4)).contains(r))
            .collect();
        assert_eq!(bridges.len(), 4, "bridges at the tab top: {bridges:?}");
        for b in &bridges {
            assert!(
                (b - expected).abs() < 0.4,
                "bridge {b} mm: a 6 mm tab over a corner is 6 + {arc:.2} mm of path, not {expected:.2}"
            );
        }
    }

    #[test]
    fn no_tab_means_a_clean_floor() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let req = ContourRequest::new("c1", &tool, Settings::default(), &part, Side::Outside, -2.0);
        let op = plan(&req).expect("plan");
        assert!((op.min_z() + 2.0).abs() < 1e-9);
    }

    #[test]
    fn rapids_are_never_below_safe_z() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let settings = Settings::default();
        let mut req = ContourRequest::new("c1", &tool, settings, &part, Side::Outside, -3.0);
        req.tabs = Some(Tabs::new(3, 5.0, 1.0));
        let op = plan(&req).expect("plan");
        for (i, seg) in op.segments.iter().enumerate() {
            if let Segment::Rapid { to } = seg {
                assert!(to[2] >= settings.safe_z - 1e-9, "segment {i}: z={}", to[2]);
            }
        }
    }

    #[test]
    fn a_tab_taller_than_the_cut_is_refused() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("c1", &tool, Settings::default(), &part, Side::Outside, -1.0);
        req.tabs = Some(Tabs::new(4, 6.0, 1.0));
        assert!(matches!(plan(&req), Err(Error::Config(_))));

        req.tabs = Some(Tabs::new(40, 6.0, 0.5));
        assert!(matches!(plan(&req), Err(Error::Config(_))));
    }

    #[test]
    fn the_path_starts_away_from_a_tab() {
        let spans = vec![(0.0, 20.0), (60.0, 70.0)];
        let s0 = start_distance(&spans, 100.0);
        // Widest gap is 20 -> 60, so the pass starts in its middle.
        assert!((s0 - 40.0).abs() < 1e-9, "start {s0}");
        assert!(start_distance(&[], 100.0).abs() < 1e-9);
    }

    #[test]
    fn cutter_bigger_than_the_hole_is_an_error() {
        // 5 mm across, so a 6 mm cutter has nowhere to go inside it.
        let hole = square(5.0);
        let tool = six_mm_flat();
        let req = ContourRequest::new("c1", &tool, Settings::default(), &hole, Side::Inside, -3.0);
        assert!(matches!(plan(&req), Err(Error::Geometry(_))));
    }

    /// A closed loop comes back to the point it started from, so the next level begins under the
    /// cutter: the boundary must not lift. Counted on the emitted path at four depths the card's
    /// repro asks for (3, 6, 12 and 24 mm at a 3 mm stepdown — one, two, four and eight passes),
    /// and a program that lifted once per level would show up as a count that grows with the pass
    /// count instead of the constant three below.
    #[test]
    fn a_closed_loop_is_not_lifted_between_levels() {
        let part = square(40.0);
        let mut tool = six_mm_flat();
        // Eight passes of 3 mm is 24 mm deep, so the cutter needs the flute for it.
        tool.flute_length = 40.0;
        let mut settings = Settings::default();
        settings.stepdown = 3.0; // so a "level" here is a pass, as it is on the machine
        let mut above = Vec::new();
        let mut lifts = Vec::new();
        for levels in [1_u32, 2, 4, 8] {
            let depth = -3.0 * f64::from(levels);
            let req = ContourRequest::new("c1", &tool, settings, &part, Side::Outside, depth);
            let op = plan(&req).expect("plan");
            let c = crate::emit::test_support::clearance(&op.segments, settings.safe_z);
            assert!(
                c.air.is_empty(),
                "{levels} passes: the path lifts at {:?} and comes straight back down there",
                c.air
            );
            // One lift out of the cut, on any number of passes: the retract at the end of the last
            // lap. Every boundary between the laps is a descent from the floor above into the floor
            // below at one X/Y, and nothing else.
            assert_eq!(
                c.lift, 1,
                "{levels} passes: exactly the closing retract lifts out of the cut, got {:?}",
                c.lift
            );
            lifts.push(c.lift);
            above.push(c.up);
        }
        // Up to the retract plane, across to the start, and the final retract. Nothing else is above
        // the stock top, however many passes it takes.
        assert_eq!(
            above,
            vec![3, 3, 3, 3],
            "the clearance moves scale with the pass count: {above:?}"
        );
        assert_eq!(lifts, vec![1, 1, 1, 1], "one lift, not one per pass: {lifts:?}");
    }

    /// The same loop entered along a lead: the lead starts away from where the lap ends, so each
    /// boundary is a real traverse and must still lift.
    #[test]
    fn a_lead_in_turns_the_level_boundary_into_a_traverse_that_still_lifts() {
        let part = square(40.0);
        let tool = six_mm_flat();
        let mut settings = Settings::default();
        settings.stepdown = 3.0;                 // 12 mm deep is four passes, not twelve
        let mut plain = ContourRequest::new("c1", &tool, settings, &part, Side::Outside, -12.0);
        plain.lead_in = Some(Lead {
            kind: crate::ops::trace::LeadKind::Line,
            size: 3.0,
            side: None,
        });
        let op = plan(&plain).expect("plan");
        let c = crate::emit::test_support::clearance(&op.segments, settings.safe_z);
        // Four levels, so three boundaries between them, and the retract at the end.
        assert_eq!(c.lift, 4, "the lead's own start is not where the lap ends");
        assert!(c.air.is_empty(), "lifts at {:?} undo themselves", c.air);
    }

    #[test]
    fn contour_starts_from_reach_surface_instead_of_cutting_air() {
        let mut tool = crate::tool::Tool::new("T1", crate::tool::ToolType::Flat, 3.175); tool.flute_length = 20.0;
        let square = Region::rect(crate::geom::Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0)));
        let mut settings = Settings::default();
        settings.stepdown = 1.0;
        let full = plan(&ContourRequest::new("c-full", &tool, settings, &square, Side::Outside, -10.0)).expect("full");
        let mut faced_req = ContourRequest::new("c-faced", &tool, settings, &square, Side::Outside, -10.0);
        faced_req.reach.surface = -5.0;
        let faced = plan(&faced_req).expect("faced");
        assert!((faced.min_z() + 10.0).abs() < 1e-6, "still reaches floor -10");
        let full_feeds = full.segments.iter().filter(|s| !matches!(s, Segment::Rapid { .. })).count();
        let faced_feeds = faced.segments.iter().filter(|s| !matches!(s, Segment::Rapid { .. })).count();
        assert!(
            faced_feeds < full_feeds * 2 / 3,
            "starting at surface=-5 should skip the top 5 air passes: faced={faced_feeds}, full={full_feeds}"
        );
    }

    #[test]
    fn wave13_ramp_cleanup_never_adds_a_full_depth_peel() {
        let tool = six_mm_flat();
        let part = Region::rect(Bounds::new(P2::new(-50., -10.), P2::new(50., 10.)));
        let settings = Settings { stepdown: 1., ..Settings::default() };
        let mut req = ContourRequest::new("ramp", &tool, settings, &part, Side::Inside, -3.);
        req.entry = EntryMode::Ramp;
        req.ramp_angle_deg = 1.;
        req.corner_relief = true;
        for scheduled in [false, true] {
            req.corner_min_feed = scheduled.then_some(0.);
            let op = plan(&req).unwrap();
            // This inside rectangle has only concave joins. Each peel must
            // retrace the same XY arcs on all three passes, including cleanup.
            let at = |z: f64| op.segments.iter().filter_map(|s| match s {
                Segment::Arc { arc, to, .. } if to[2] == z => Some((arc.center, arc.clockwise, to[0], to[1])),
                _ => None,
            }).collect::<Vec<_>>();
            let upper = at(-1.);
            assert!(!upper.is_empty());
            assert_eq!(upper, at(-2.));
            assert_eq!(upper, at(-3.));
        }
    }

    #[test]
    fn wave14_peel_and_leads_are_not_wall_cuts() {
        let tool = six_mm_flat();
        let part = square(80.);
        let mut req = ContourRequest::new("inside", &tool, Settings::default(), &part, Side::Inside, -0.5);
        req.corner_relief = true;
        req.smart_seam = true;
        req.lead_in = Some(Lead::arc(2.));
        req.lead_out = Some(Lead::arc(2.));
        let op = plan(&req).unwrap();
        let cuts: Vec<_> = op.segments.iter().filter(|s| s.is_cut()).collect();
        let excluded = &op.direction.as_ref().unwrap().non_wall_cuts;
        // Air re-entry can precede the first lead segment.
        let first = cuts.iter().position(|s| s.to()[2] < 0.).unwrap();
        assert!(excluded.contains(&first) && excluded.contains(&(cuts.len() - 1)), "{excluded:?}");
        let mut arcs = 0;
        for (i, seg) in cuts.iter().enumerate() {
            if matches!(seg, Segment::Arc { .. }) {
                assert!(excluded.contains(&i));
                arcs += 1;
            }
        }
        assert!(arcs >= 3 && excluded.len() < cuts.len());
    }

    #[test]
    fn wave13_sampled_inside_fillet_gets_one_contained_peel() {
        let tool = six_mm_flat();
        let part = square(80.0);
        let mut req = ContourRequest::new("inside", &tool, Settings::default(), &part, Side::Inside, -0.5);
        req.corner_relief = true;
        let mut pts = vec![P2::new(20.0, 37.0)];
        pts.extend((0..=32).map(|i| P2::new(34.0, 34.0) + P2::polar(3.0, f64::from(32 - i) * std::f64::consts::PI / 64.0)));
        pts.push(P2::new(37.0, 20.0));
        let mut b = PathBuilder::new(req.settings, req.depth);
        b.reenter(pts[0], 0.0).unwrap();
        b.plunge_to(req.depth).unwrap();
        Joins::new(&req, &[], true).emit(&mut b, &pts, 40.0, req.depth, req.depth).unwrap();
        let segs = b.into_segments();
        let arcs: Vec<_> = segs.iter().filter_map(|s| match s {
            Segment::Arc { arc, to, .. } => {
                let c = P2::new(arc.center[0], arc.center[1]);
                let r = c.dist(P2::new(to[0], to[1]));
                assert!(part.contains(c) && part.clearance(c) >= 3.0 + r - 1e-8);
                Some(r)
            }
            _ => None,
        }).collect();
        assert_eq!(arcs.len(), 3);
        assert!(arcs[0] > 3.0 && arcs[1] <= 1.201);
    }

    #[test]
    fn wave13_sharp_outside_corner_rolls_around_tangentially() {
        let tool = six_mm_flat();
        let part = square(80.0);
        let mut req = ContourRequest::new("square", &tool, Settings::default(), &part, Side::Outside, -0.5);
        req.corner_relief = true;
        req.smart_seam = true;
        req.entry = EntryMode::Plunge;
        for stock in [0.0, 0.15] {
            req.radial_stock = stock;
            let op = plan(&req).unwrap();
            let mut rolls = 0;
            let xy = |s: &Segment| P2::new(s.to()[0], s.to()[1]);
            for w in op.segments.windows(4) {
                if let Segment::Arc { arc, .. } = &w[2] {
                    let c = P2::new(arc.center[0], arc.center[1]);
                    let a = xy(&w[1]) - c;
                    let b = xy(&w[2]) - c;
                    assert!((a.norm() - 3.0 - stock).abs() < 1e-8 && (a.norm() - b.norm()).abs() < 1e-8);
                    assert!(a.dot(b).abs() < 1e-8);
                    let dir = if arc.clockwise { -1.0 } else { 1.0 };
                    assert!((xy(&w[1]) - xy(&w[0])).unit().dot(a.perp().unit()) * dir > 0.999999);
                    assert!((xy(&w[3]) - xy(&w[2])).unit().dot(b.perp().unit()) * dir > 0.999999);
                    let mid = c + (a + b).unit() * a.norm();
                    assert!(part.clearance(mid) >= 3.0 + stock - 1e-8);
                    rolls += 1;
                }
            }
            assert_eq!(rolls, 4);
        }
    }

    #[test]
    fn wave13_concave_corner_relief_peels_wedge_without_gouge_or_tab_hit() {
        let tool = six_mm_flat();
        let mut pts = vec![P2::new(-50.0, -5.0), P2::new(0.0, -5.0), P2::new(0.0, -15.0)];
        pts.extend((-32..=32).map(|i| P2::new(20.0, 0.0) + P2::polar(15.0, f64::from(i) * std::f64::consts::PI / 64.0)));
        pts.extend([P2::new(0.0, 15.0), P2::new(0.0, 5.0), P2::new(-50.0, 5.0)]);
        let part = Region::new(vec![pts]);
        let mut req = ContourRequest::new("neck", &tool, Settings::default(), &part, Side::Outside, -1.0);
        req.material = "cpvc".into();
        req.corner_relief = true;
        req.smart_seam = true;
        req.corner_min_feed = Some(0.4 * req.settings.feed);
        req.tabs = Some(Tabs::new(2, 5.0, 0.5));
        for stock in [0.0, 0.15] {
            req.radial_stock = stock;
            let guards = lead_guards(&req, &part.inflate(3.0 + stock)).unwrap();
            let op = plan(&req).unwrap();
            let mut peels = 0;
            for seg in &op.segments {
                if let Segment::Arc { arc, to, feed } = seg {
                    let c = P2::new(arc.center[0], arc.center[1]);
                    let r = c.dist(P2::new(to[0], to[1]));
                    if r < 2.0 {
                        assert!(!part.contains(c) && part.clearance(c) >= 3.0 + stock + r - 1e-8);
                        assert!(guards.iter().all(|g| dist_to_tab_keepout(c, g) > g.radius + 3.0 + r));
                        assert!(feed.unwrap() < req.settings.feed);
                        assert!(c.x < -3.0 && c.y.abs() > 8.0);
                        peels += 1;
                    }
                }
            }
            assert!(peels >= 6, "expected two three-arc peels, got {peels}");
        }
    }

    #[test]
    fn plug_neck_slows_and_flat_seam_spares_the_round_nose() {
        use crate::direction::{CutMode, SpindleRotation};
        let tool = six_mm_flat();
        let mut pts = vec![P2::new(-50.0, -5.0), P2::new(0.0, -5.0), P2::new(0.0, -15.0)];
        pts.extend((-32..=32).map(|i| P2::new(20.0, 0.0) + P2::polar(15.0, f64::from(i) * std::f64::consts::PI / 64.0)));
        pts.extend([P2::new(0.0, 15.0), P2::new(0.0, 5.0), P2::new(-50.0, 5.0)]);
        let part = Region::new(vec![pts]);
        let mut req = ContourRequest::new("plug", &tool, Settings::default(), &part, Side::Outside, -1.0);
        req.material = "cpvc".into();
        req.smart_seam = true;
        req.corner_min_feed = Some(0.4 * req.settings.feed);
        for rotation in [SpindleRotation::Clockwise, SpindleRotation::CounterClockwise] {
            for mode in [CutMode::Climb, CutMode::Conventional] {
                req.policy = DirectionPolicy::new(rotation, mode);
                let op = plan(&req).expect("plug");
                assert!(op.segments[0].to()[0] < -12.0);
                let mut neck = [false; 2];
                for seg in op.segments {
                    if let Segment::Feed { feed, to: [x, y, _], .. } = seg {
                        if feed < req.settings.feed {
                            assert!(
                                feed >= 0.4 * req.settings.feed && (x + 3.0).abs() < 3.01 && (y.abs() - 8.0).abs() < 3.01,
                                "{x} {y} {feed}"
                            );
                            neck[usize::from(y > 0.0)] = true;
                        }
                    }
                }
                assert_eq!(neck, [true, true]);
            }
        }
        req.settings.pin_feed = true;
        let pinned = plan(&req).expect("pinned");
        req.corner_min_feed = None;
        assert_eq!(pinned.segments, plan(&req).expect("baseline").segments);
    }

    #[test]
    fn tabbed_flat_seam_keeps_rough_and_finish_bridges() {
        let part = square(80.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("tabs", &tool, Settings::default(), &part, Side::Outside, -2.0);
        req.entry = EntryMode::Plunge;
        req.tabs = Some(Tabs::new(4, 6.0, 0.5));
        req.smart_seam = true;
        req.require_flat = true;
        req.overlap = 0.5;
        let feet = |op: Operation| {
            let mut a: Vec<_> = op
                .segments
                .iter()
                .filter(|s| (s.to()[2] + 1.5).abs() < 1e-8)
                .map(|s| project_onto_loop(&part.loops()[0], P2::new(s.to()[0], s.to()[1])).expect("foot"))
                .collect();
            a.sort_by(f64::total_cmp);
            a
        };
        let finish = feet(plan(&req).expect("finish"));
        req.radial_stock = 0.2;
        let rough = feet(plan(&req).expect("rough"));
        assert!(!finish.is_empty() && rough.len() == finish.len());
        assert!(rough.iter().zip(finish).all(|(a, b)| (a - b).abs() < 0.05));
    }

    #[test]
    fn lead_out_starts_at_the_overlapped_exit() {
        let part = square(80.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("exit", &tool, Settings::default(), &part, Side::Outside, -1.0);
        req.entry = EntryMode::Plunge;
        req.smart_seam = true;
        req.overlap = 2.0;
        let xy = |s: &Segment| P2::new(s.to()[0], s.to()[1]);
        let plain = plan(&req).expect("plain");
        req.lead_out = Some(crate::ops::Lead::arc(2.0));
        let led = plan(&req).expect("led");
        let i = plain.segments.iter().rposition(Segment::is_cut).expect("cut");
        let exit = xy(&plain.segments[i]);
        assert_eq!(xy(&led.segments[i]), exit);
        let first = xy(&led.segments[i + 1]) - exit;
        assert!(first.norm() < 0.3 && first.unit().dot((exit - xy(&plain.segments[i - 1])).unit()) > 0.99);
    }


    #[test]
    fn explicit_leads_respect_bridges_and_smart_seams_move() {
        let part = square(80.0);
        let tool = six_mm_flat();
        let mut req = ContourRequest::new("guard", &tool, Settings::default(), &part, Side::Outside, -2.0);
        req.entry = EntryMode::Plunge;
        req.tabs = Some(Tabs::new(4, 6.0, 0.5));
        req.overlap = 1.0;
        req.lead_out = Some(Lead::line(40.0));
        assert!(plan(&req).is_err());
        req.smart_seam = true;
        req.require_flat = true;
        let shifted = plan(&req).expect("shorter side of flat clears a single lead");
        req.lead_in = Some(Lead::line(40.0));
        assert!(plan(&req).is_err());
        req.lead_in = None;
        req.lead_out = Some(Lead::arc(2.0));
        let centred = plan(&req).expect("small arc clears");
        assert_ne!(shifted.segments[0].to(), centred.segments[0].to());
        let bridge = TabKeepout::bridge(P2::new(8., -1.), P2::new(8., 1.), P2::new(1., 0.), 2., -1.);
        assert!(!lead_clear(&Prim::line(P2::ORIGIN, P2::new(20., 0.)), &[bridge], 1.0));
    }
}
