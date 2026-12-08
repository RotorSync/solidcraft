//! Adaptive clearing: one continuous, constant-engagement pass per depth level.
//!
//! A concentric pocket ([`crate::ops::pocket`]) takes a `stepover`-wide bite out of the
//! wall and then walks the cutter to the middle in rings of the same width. That is fast
//! in foam and tolerable in aluminium at a shallow depth, but the width of the bite is the
//! whole problem: the cutter takes a full stepover on the wall ring and is effectively
//! slotting whenever the pocket is narrower than two stepovers.
//!
//! Adaptive clearing fixes the other half of the sum instead. It takes a *small* radial
//! engagement (a fraction of the cutter diameter, on every pass) and, because the chip
//! load is therefore roughly constant and never a full-width slot, a *deep* axial pass.
//! The path is longer per level; there are far fewer levels. On a 12 mm through-pocket
//! with a 3.175 mm cutter that is the difference between twelve 1 mm levels and two
//! 6.35 mm ones: a shorter cycle, not a longer one, and a much quieter cut.
//!
//! The shape of the path follows from that:
//!
//! - **Start in the core, work outwards.** The rings are the same offsets the pocket
//!   planner uses, but they are cut from the innermost one out, so the cutter is always
//!   stepping into material from open space rather than diving into a wall.
//! - **Enter by helix or ramp, once per level.** The entry is [`crate::entry`]'s, aimed at
//!   the innermost ring, and every later level re-enters down the column the first level
//!   already cleared.
//! - **Chain the rings into one pass.** Each ring starts at the point nearest where the
//!   previous one finished, and the link between them is fed at depth when it is short
//!   (at most two engagements, so it is a step-over, not a slot) and inside the pocket.
//!   Anything longer lifts to `safe_z` instead of cutting across.
//!
//! Limitations, stated plainly. The cycle time this saves is measured at the *same* feed
//! as the pocket it replaces, and that is generous: a pass that is three times deeper and
//! half as wide removes about three times the material per revolution, so the feed per
//! tooth that suits the concentric pass will not always suit this one. Treat the reported
//! saving as the ceiling the toolpath allows, and let the feeds and speeds decide how much
//! of it survives. This is also a constant-engagement *spiral of offsets*, not a
//! trochoidal generator — it does not add the loop-shaped moves that keep engagement
//! constant through a concave corner or a full-width channel. A region whose rings break
//! into several disjoint loops is entered at each new loop with a plunge inside the pocket
//! rather than a fresh ramp. Both are the next thing to add, not something this planner
//! pretends to do.

use crate::emit::PathBuilder;
use crate::direction::{both_sides_span, loop_length, DirectionPolicy, DirectionReport};
use crate::entry::{self, EntryMode, EntryRequest, DEFAULT_RAMP_ANGLE_DEG};
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::pocket::{ramp_into_closed_loop, ring_offsets};
use crate::ops::{Reach, allows_plunge, check, finish_with, z_levels};
use crate::order::nearest_neighbour_order;
use crate::region::Region;
use crate::tool::{Settings, Tool};

/// Default radial engagement as a fraction of the cutter diameter.
///
/// Thirty per cent of the diameter is the conservative end of what adaptive clearing runs
/// at (production shops go to ten per cent with much deeper passes). It is small enough
/// that no pass is a slot, and large enough that the path per level does not grow absurd.
pub const ENGAGEMENT_FRACTION: f64 = 0.3;

/// Default axial depth as a multiple of the cutter diameter.
///
/// The point of a constant, small radial engagement is that the cutter can take a much
/// deeper axial pass: 2xD is a common conservative adaptive starting point, and is always
/// capped by the flute length, which is what actually bounds it here.
pub const AXIAL_DEPTH_FACTOR: f64 = 2.0;

/// The engagement this cutter is cleared at by default, mm.
pub fn default_engagement(tool: &Tool) -> f64 {
    (tool.diameter * ENGAGEMENT_FRACTION).max(0.05)
}

/// Axial depth for an adaptive pass, mm.
///
/// The deeper of the policy (`AXIAL_DEPTH_FACTOR` diameters) and the depth the caller
/// already asked for, capped by what the flutes can clear and by the depth of the pocket
/// itself. Honouring a *deeper* requested stepdown matters: an operator who has measured
/// 6 mm per pass in foam should not be talked down to 3 mm by a constant.
pub fn adaptive_axial_depth(tool: &Tool, depth: f64, requested: f64) -> f64 {
    let policy = (tool.diameter * AXIAL_DEPTH_FACTOR).min(tool.flute_length);
    let cap = (-depth).max(0.05);
    requested.max(policy).min(cap).max(0.05)
}

#[derive(Clone, Debug)]
pub struct AdaptiveRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The area to remove. Holes in it are left alone.
    pub region: &'a Region,
    /// Floor of the pocket, negative.
    pub depth: f64,
    /// Material left on the wall for a later finishing pass, mm.
    pub radial_stock: f64,
    /// Largest radial engagement between two passes, mm. Must be positive and smaller
    /// than the cutter diameter, or the pass is the slot this operation exists to avoid.
    pub engagement: f64,
    /// Axial depth per pass, mm. `None` uses [`adaptive_axial_depth`].
    pub axial_depth: Option<f64>,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    /// Material name, used only for the plunge policy.
    pub material: String,
    /// Whether to fit arcs into the ring output.
    pub arcs: bool,
    /// How the spindle turns and which way each ring is asked to cut. Defaults to `M3` and
    /// climb, which walks every ring the opposite way from the Part's outside.
    pub policy: DirectionPolicy,
    /// What the stock already is where this operation cuts: the surface it starts at and the
    /// room its shank has beside the wall. [`Reach::default`] is the pristine blank.
    pub reach: Reach,
}

impl<'a> AdaptiveRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        region: &'a Region,
        depth: f64,
    ) -> Self {
        AdaptiveRequest {
            id: id.into(),
            tool,
            settings,
            region,
            depth,
            radial_stock: 0.0,
            engagement: default_engagement(tool),
            axial_depth: None,
            entry: EntryMode::default(),
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            material: "aluminum_6061".to_string(),
            arcs: true,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
        }
    }
}

pub fn plan(req: &AdaptiveRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    let engagement = req.engagement;
    if !engagement.is_finite() || engagement <= 0.0 {
        return Err(Error::config(format!(
            "{}: engagement must be positive, got {engagement}",
            req.id
        )));
    }
    if engagement >= tool.diameter - 1e-9 {
        return Err(Error::config(format!(
            "{}: an engagement of {engagement} mm on a {} mm cutter is a full-width slot, \
             which is exactly what adaptive clearing exists to avoid",
            req.id, tool.diameter
        )));
    }
    if !req.radial_stock.is_finite() || req.radial_stock < 0.0 {
        return Err(Error::config(format!(
            "{}: radial_stock must not be negative",
            req.id
        )));
    }
    if req.region.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the clearing region is empty",
            req.id
        )));
    }

    // The axial depth is the half of the strategy that buys the cycle time: a small radial
    // bite and a deep pass, bounded by the flute rather than by the stepdown.
    let axial = match req.axial_depth {
        Some(a) => {
            if !a.is_finite() || a <= 0.0 {
                return Err(Error::config(format!(
                    "{}: axial_depth must be positive, got {a}",
                    req.id
                )));
            }
            a
        }
        None => adaptive_axial_depth(tool, req.depth, req.settings.stepdown),
    };
    // Report the settings actually used, so the cycle time and the post see the real pass.
    // Light radial engagement gets radial chip-thinning feed compensation in metals.
    let settings = Settings {
        stepdown: axial,
        feed: super::engagement_feed_for(&req.settings, engagement / tool.diameter, &req.material),
        ..req.settings
    };
    check(&req.id, tool, &settings, req.depth, req.reach)?;

    let tool_r = tool.radius();
    // Where the cutter centre may travel: the pocket eroded by the cutter radius (plus
    // stock, if the wall is being left for a finishing pass).
    let allowed = req.region.inflate(-(tool_r + req.radial_stock));
    // The same envelope, a micron looser, for deciding whether a link may be fed at
    // depth. The wall ring's own corners sit exactly *on* `allowed`, and the region's
    // containment test counts the boundary as outside: without this every pass into the
    // wall ring would lift to safe_z and plunge back down for a one-step-over link.
    let link_envelope = req.region.inflate(-(tool_r + req.radial_stock - 1e-3));
    if allowed.is_empty() {
        return Err(Error::geometry(format!(
            "{}: a {} mm cutter does not fit in this pocket",
            req.id, tool.diameter
        )));
    }

    // The same offsets a pocket cuts, at the adaptive engagement instead of the stepover,
    // then reversed so the innermost ring is cut first and the wall last.
    let offsets = ring_offsets(req.region, tool_r, req.radial_stock, engagement);
    let mut rings: Vec<Region> = offsets
        .iter()
        .map(|d| req.region.inflate(-d))
        .filter(|r| !r.is_empty())
        .collect();
    rings.reverse();
    if rings.is_empty() {
        return Err(Error::geometry(format!(
            "{}: no clearing rings were generated",
            req.id
        )));
    }

    let levels = z_levels(req.depth, axial)?;
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(req.arcs);
    b.retract()?;

    let initial_cut_to = if req.reach.surface < -1e-6 {
        req.reach.surface.clamp(req.depth, 0.0)
    } else {
        0.0
    };
    let first_start = rings
        .first()
        .and_then(|ring| ring.loops().first())
        .and_then(|l| l.first().copied());
    let entry_plan = entry::plan(&EntryRequest {
        region: req.region,
        allowed: &allowed,
        tool_radius: tool_r,
        stepdown: axial.min((initial_cut_to - req.depth).max(1e-3)),
        ramp_angle_deg: req.ramp_angle_deg,
        mode: req.entry,
        allow_plunge: allows_plunge(&req.material),
        towards: first_start,
    })?;

    // For compact single-boundary helical-entry pockets (no islands and high solidity, e.g.
    // rectangular/circular/polygonal pockets), geodesic wavefronts expand smoothly as closed rings
    // with near-zero retracts while capping corner engagement. For islands or deep concave
    // horseshoes (e.g. 3D roughing around a dome or nose cone where a single seed shatters into
    // hundreds of open arcs hopping across the part), two-pass concentric offset rings stay down
    // continuously around the feature.
    let solidity = allowed.bounds().map_or(0.0, |bb| {
        let box_area = bb.width() * bb.height();
        if box_area > 1e-6 { allowed.area().abs() / box_area } else { 0.0 }
    });
    let wavefronts: Option<Vec<WavefrontStep>> =
        if entry_plan.mode == EntryMode::Helix && allowed.loops().len() == 1 && solidity >= 0.72 {
            build_wavefronts(&allowed, entry_plan.point, entry_plan.helix_radius, engagement, &req.policy)
        } else {
            None
        };

    // The column the entry clears: a link that starts and ends inside it crosses air, not
    // steel, so it may be fed at depth however long it is.
    let cleared_radius = entry_plan.helix_radius + tool_r;
    let allow_plunge = matches!(req.entry, EntryMode::Plunge) || allows_plunge(&req.material);
    let mut cut_to = initial_cut_to;
    let mut report = DirectionReport::new(&req.policy);
    for z in &levels {
        b.reenter(entry_plan.arrival(), cut_to)?;
        match entry_plan.mode {
            EntryMode::Helix => entry::helix(&mut b, &entry_plan, cut_to, *z)?,
            EntryMode::Ramp => entry::ramp(&mut b, &entry_plan, cut_to, *z)?,
            EntryMode::Plunge | EntryMode::Auto => {
                b.feed_to(P3::at(entry_plan.point, *z), settings.plunge)?;
            }
        }
        if let Some(steps) = &wavefronts {
            cut_wavefronts(
                &mut b,
                steps,
                &allowed,
                &link_envelope,
                engagement,
                cut_to,
                *z,
                allow_plunge,
                req.ramp_angle_deg,
                &req.policy,
                &mut report,
                req.region,
                tool_r,
            )?;
        } else {
            cut_level(
                &mut b,
                &link_envelope,
                &rings,
                engagement,
                entry_plan.point,
                cleared_radius,
                cut_to,
                *z,
                allow_plunge,
                req.ramp_angle_deg,
                &req.policy,
                &mut report,
                req.region,
                tool_r,
            )?;
        }
        cut_to = *z;
    }

    b.retract()?;
    b.validate()?;
    Ok(finish_with(
        &req.id,
        OpType::Adaptive,
        tool,
        settings,
        b.into_segments(),
        Some(report),
    ))
}

/// Cut every ring of one depth level, innermost first, chained into a single pass.
///
/// `envelope` is where a link may be fed at depth; `engagement` bounds how long it may
/// be: two engagements wide is a step-over from one ring to the next, and anything wider
/// lifts the tool instead of dragging it through the material.
#[allow(clippy::too_many_arguments)]
fn cut_level(
    b: &mut PathBuilder,
    envelope: &Region,
    rings: &[Region],
    engagement: f64,
    cleared: P2,
    cleared_radius: f64,
    cut_to: f64,
    z: f64,
    allow_plunge: bool,
    ramp_angle_deg: f64,
    policy: &DirectionPolicy,
    report: &mut DirectionReport,
    region: &Region,
    tool_r: f64,
) -> Result<()> {
    // Two-pass ring-family scheduling: cut all outer-expanding (`depth % 2 == 0`) loops across
    // `rings` first (stepping outward by `engagement` continuously with zero cross-island hops),
    // then cut all island-shrinking (`depth % 2 == 1`) loops across `rings` (stepping inward toward
    // the island continuously). Both families expand away from `rings[0]` independently, eliminating
    // ring-by-ring ping-ponging and redundant `ramp_into_closed_loop` entries on sharp corners.
    let link_limit = engagement * 4.2;
    for want_island in [false, true] {
        let mut prev_cleared: Option<&Region> = None;
        for ring in rings {
            let loops = ring.loops();
            let matching: Vec<usize> = (0..loops.len())
                .filter(|&i| (ring.depths().get(i).copied().unwrap_or(0) % 2 == 1) == want_island)
                .collect();
            if matching.is_empty() {
                prev_cleared = Some(ring);
                continue;
            }
            let starts: Vec<P2> = matching
                .iter()
                .map(|&i| {
                    let l = loops.get(i).map_or(&[][..], Vec::as_slice);
                    match b.xy() {
                        Some(at) => l
                            .iter()
                            .copied()
                            .min_by(|p, q| p.dist(at).total_cmp(&q.dist(at)))
                            .unwrap_or(P2::ORIGIN),
                        None => l.first().copied().unwrap_or(P2::ORIGIN),
                    }
                })
                .collect();
            for ord in nearest_neighbour_order(b.xy(), &starts) {
                let Some(&i) = matching.get(ord) else {
                    continue;
                };
                let Some(pts) = loops.get(i) else {
                    continue;
                };
                let from = b.xy();
                let depth = ring.depths().get(i).copied().unwrap_or(0);
                let material_inside = depth % 2 == 1;
                let oriented_raw = policy.orient(pts, material_inside);
                let oriented = if oriented_raw.len() > 16 {
                    let s = simplify_2d(&oriented_raw, 0.008);
                    if s.len() >= 3 { s } else { oriented_raw }
                } else {
                    oriented_raw
                };
                let sense = policy.sense_of(
                    material_inside,
                    crate::geom::polygon_signed_area(&oriented) > 0.0,
                );
                let loop_pts = rotate_to_nearest(&oriented, from);
                report.pass(sense, loop_length(&loop_pts));
                if let Some((from_mm, to_mm)) =
                    both_sides_span(&loop_pts, &|p| !region.contains(p), tool_r)
                {
                    report.force(
                        report.passes,
                        from_mm,
                        to_mm,
                        format!(
                            "material lies within one {tool_r:.2} mm cutter radius on both sides of this ring, \
                             so both walls are cut at once and only one can be climb"
                        ),
                    );
                }
                let Some(&start) = loop_pts.first() else {
                    continue;
                };
                let mut closed = loop_pts;
                closed.push(start);

                let mut hopped = false;
                match from {
                    Some(at) if at.dist(start) <= 1e-6 => {}
                    Some(at) => {
                        let short = at.dist(start) <= link_limit + 1e-9;
                        let inside_the_core = at.dist(cleared) <= cleared_radius
                            && start.dist(cleared) <= cleared_radius;
                        if (short || inside_the_core) && envelope.segment_inside(at, start, 0.1) {
                            b.feed(P3::at(start, z))?;
                        } else {
                            hopped = true;
                        }
                    }
                    None => hopped = true,
                }
                if hopped {
                    // When switching to the island family (or another loop adjacent to an
                    // already-cleared inner ring), drop into the nearest already-cleared point on
                    // `prev_cleared` at cutting feed and step radially into `start` — zero ramp!
                    let drop_cleared = prev_cleared.and_then(|pr| {
                        let mut best: Option<(P2, f64)> = None;
                        for lp in pr.loops() {
                            for &v in lp {
                                let d = v.dist(start);
                                if d <= link_limit
                                    && best.is_none_or(|(_, bd)| d < bd)
                                    && envelope.segment_inside(v, start, 0.1)
                                {
                                    best = Some((v, d));
                                }
                            }
                        }
                        best.map(|(p, _)| p)
                    });
                    if let Some(air_pt) = drop_cleared {
                        b.hop_to(air_pt)?;
                        b.air_reenter_to(P3::at(air_pt, z))?;
                        b.feed(P3::at(start, z))?;
                    } else if !allow_plunge && cut_to > z + 1e-6 {
                        b.reenter(start, cut_to)?;
                        ramp_into_closed_loop(b, &closed, cut_to, z, ramp_angle_deg)?;
                        continue;
                    } else {
                        b.hop_to(start)?;
                        b.plunge_to(z)?;
                    }
                }
                b.feed_polyline(&closed, z)?;
            }
            prev_cleared = Some(ring);
        }
    }
    Ok(())
}

/// One step of geodesic wavefront expansion: the previously cleared region `cleared_prev` and
/// the newly active closed loops or open cutting arcs on `∂W_k \ W_{k-1}`.
struct WavefrontStep {
    cleared_prev: Region,
    cuts: Vec<WavefrontCut>,
}

struct WavefrontCut {
    pts: Vec<P2>,
    closed: bool,
    material_inside: bool,
}

/// Douglas-Peucker 2D polyline simplification preserving endpoints within `tol` mm.
fn simplify_2d(pts: &[P2], tol: f64) -> Vec<P2> {
    let n = pts.len();
    if n <= 2 || tol <= 0.0 {
        return pts.to_vec();
    }
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;
    let mut stack = vec![(0usize, n - 1)];
    while let Some((i0, i1)) = stack.pop() {
        if i1 <= i0 + 1 {
            continue;
        }
        let Some(&a) = pts.get(i0) else { continue };
        let Some(&b) = pts.get(i1) else { continue };
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let len2 = dx * dx + dy * dy;
        let mut best_d = -1.0_f64;
        let mut best_idx = i0;
        for idx in (i0 + 1)..i1 {
            let Some(&p) = pts.get(idx) else { continue };
            let d = if len2 <= 1e-18 {
                a.dist(p)
            } else {
                let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0);
                P2::new(a.x + t * dx, a.y + t * dy).dist(p)
            };
            if d > best_d {
                best_d = d;
                best_idx = idx;
            }
        }
        if best_d > tol && best_idx > i0 && best_idx < i1 {
            keep[best_idx] = true;
            stack.push((i0, best_idx));
            stack.push((best_idx, i1));
        }
    }
    pts.iter()
        .enumerate()
        .filter_map(|(i, &p)| keep.get(i).copied().unwrap_or(false).then_some(p))
        .collect()
}

/// Try to find a short path from `at` to `goal` staying strictly on the boundary of `cleared`
/// (already-cleared space at the current Z) so we avoid a full Z-retract over an island.
fn link_along_cleared(cleared: &Region, at: P2, goal: P2, max_walk: f64) -> Option<Vec<P2>> {
    let snap_tol = 0.25;
    let mut best_path: Option<(f64, Vec<P2>)> = None;
    for lp in cleared.loops() {
        let n = lp.len();
        if n < 3 {
            continue;
        }
        let mut ia = None;
        let mut da = snap_tol;
        let mut ib = None;
        let mut db = snap_tol;
        for (i, &v) in lp.iter().enumerate() {
            let d0 = v.dist(at);
            if d0 < da {
                da = d0;
                ia = Some(i);
            }
            let d1 = v.dist(goal);
            if d1 < db {
                db = d1;
                ib = Some(i);
            }
        }
        let (Some(i0), Some(i1)) = (ia, ib) else {
            continue;
        };
        if i0 == i1 {
            return Some(vec![goal]);
        }
        // Try both forward and backward boundary walks and pick the shorter one under `max_walk`.
        for forward in [true, false] {
            let mut path = Vec::new();
            let mut cur = i0;
            let mut dist = 0.0_f64;
            let mut prev_p = at;
            while cur != i1 {
                cur = if forward { (cur + 1) % n } else { (cur + n - 1) % n };
                let Some(&v) = lp.get(cur) else { break };
                dist += prev_p.dist(v);
                if dist > max_walk {
                    break;
                }
                path.push(v);
                prev_p = v;
            }
            if cur == i1 {
                dist += prev_p.dist(goal);
                if dist <= max_walk && best_path.as_ref().is_none_or(|(bd, _)| dist < *bd) {
                    path.push(goal);
                    best_path = Some((dist, simplify_2d(&path, 0.02)));
                }
            }
        }
    }
    best_path.map(|(_, p)| p)
}

/// Build geodesic constant-engagement wavefronts expanding from the helical entry column across
/// `allowed`. Returns `None` if the entry column does not intersect `allowed` cleanly, letting
/// the caller fall back to concentric offset rings.
fn build_wavefronts(
    allowed: &Region,
    center: P2,
    helix_radius: f64,
    engagement: f64,
    policy: &DirectionPolicy,
) -> Option<Vec<WavefrontStep>> {
    let seed = circle_region(center, helix_radius.max(0.05), 48)
        .intersection(allowed)
        .ok()?;
    if seed.is_empty() {
        return None;
    }
    let allowed_area = allowed.area().abs();
    let mut prev = seed;
    let mut steps: Vec<WavefrontStep> = Vec::new();

    for _ in 0..512 {
        let next = prev.inflate(engagement).intersection(allowed).ok()?;
        let prev_area = prev.area().abs();
        let next_area = next.area().abs();
        if next_area <= prev_area + 1e-4 {
            break;
        }
        // Vertices within `0.22 * engagement` of `prev` are already cleared (or Clipper polygon
        // rounding jitter along already-finished `allowed` boundaries); only genuine fresh-material
        // fronts advancing past `prev_guard` become active cuts. The final perimeter lap around
        // `allowed` finishes all exact wall geometry cleanly.
        let guard_dist = (engagement * 0.22).clamp(0.08, 0.25);
        let prev_guard = prev.inflate(guard_dist);
        let mut cuts: Vec<WavefrontCut> = Vec::new();
        for (li, raw_pts) in next.loops().iter().enumerate() {
            if raw_pts.len() < 3 {
                continue;
            }
            let depth = next.depths().get(li).copied().unwrap_or(0);
            let material_inside = depth % 2 == 1;
            let oriented = policy.orient(raw_pts, material_inside);
            let n = oriented.len();
            let mut active: Vec<bool> = oriented.iter().map(|&p| !prev_guard.contains(p)).collect();
            // Bridge single-vertex inactive dips between two active vertices on the same loop so
            // grazing a corner does not split one smooth arc into two retracts.
            if active.iter().any(|&a| a) && active.iter().any(|&a| !a) {
                let snap = active.clone();
                for i in 0..n {
                    if !snap[i] && snap[(i + n - 1) % n] && snap[(i + 1) % n] {
                        if let (Some(&p), Some(&q)) = (oriented.get((i + n - 1) % n), oriented.get((i + 1) % n)) {
                            if p.dist(q) <= engagement * 1.5 {
                                active[i] = true;
                            }
                        }
                    }
                }
            }
            if active.iter().all(|&a| a) {
                let simp = simplify_2d(&oriented, 0.008);
                if simp.len() >= 3 {
                    cuts.push(WavefrontCut {
                        pts: simp,
                        closed: true,
                        material_inside,
                    });
                }
            } else if active.iter().any(|&a| a) {
                // Extract maximal contiguous runs of active vertices (with 1 inactive anchor on
                // each end so the open arc starts and finishes cleanly in cleared space).
                let first_inactive = active.iter().position(|&a| !a).unwrap_or(0);
                let mut k = 0usize;
                while k < n {
                    let idx = (first_inactive + k) % n;
                    if !active.get(idx).copied().unwrap_or(false) {
                        k += 1;
                        continue;
                    }
                    let mut run: Vec<P2> = Vec::new();
                    let prev_idx = (idx + n - 1) % n;
                    if let Some(&anchor) = oriented.get(prev_idx) {
                        run.push(anchor);
                    }
                    while k < n {
                        let j = (first_inactive + k) % n;
                        if !active.get(j).copied().unwrap_or(false) {
                            if let Some(&end_anchor) = oriented.get(j) {
                                run.push(end_anchor);
                            }
                            break;
                        }
                        if let Some(&p) = oriented.get(j) {
                            run.push(p);
                        }
                        k += 1;
                    }
                    let run_len: f64 = run
                        .windows(2)
                        .filter_map(|w| match w {
                            [p, q] => Some(p.dist(*q)),
                            _ => None,
                        })
                        .sum();
                    // Ignore sub-0.12 mm Clipper boolean sliver specks that would otherwise cause
                    // needless full Z-retracts; the final perimeter lap finishes exact walls.
                    if run.len() >= 2 && run_len >= 0.12 {
                        let simp = simplify_2d(&run, 0.008);
                        if simp.len() >= 2 {
                            cuts.push(WavefrontCut {
                                pts: simp,
                                closed: false,
                                material_inside,
                            });
                        }
                    }
                }
            }
        }
        if !cuts.is_empty() {
            steps.push(WavefrontStep {
                cleared_prev: prev.clone(),
                cuts,
            });
        }
        prev = next;
        if allowed_area - next_area < 0.01 {
            break;
        }
    }
    if steps.is_empty() {
        return None;
    }
    Some(steps)
}

/// Advance along a closed polyline `pts` by `dist` mm from its first point, returning the rotated
/// polyline starting at that advanced point. Used to make a shallow tangential spiral transition
/// between concentric wavefronts instead of a 90° perpendicular stab into solid material.
fn advance_along_closed(pts: &[P2], dist: f64) -> Vec<P2> {
    let n = pts.len();
    if n < 3 || dist <= 1e-6 {
        return pts.to_vec();
    }
    let mut rem = dist;
    for i in 0..n {
        let Some(&a) = pts.get(i) else {
            break;
        };
        let Some(&b) = pts.get((i + 1) % n) else {
            break;
        };
        let seg = a.dist(b);
        if seg <= 1e-9 {
            continue;
        }
        if rem <= seg {
            let t = (rem / seg).clamp(0.0, 1.0);
            let q = a.lerp(b, t);
            let next = (i + 1) % n;
            let mut out = Vec::with_capacity(n + 1);
            out.push(q);
            if let Some(tail) = pts.get(next..) {
                out.extend_from_slice(tail);
            }
            if let Some(head) = pts.get(..next) {
                out.extend_from_slice(head);
            }
            return out;
        }
        rem -= seg;
    }
    pts.to_vec()
}

/// Axis-aligned 2D bounding box of a polyline, for fast spatial dependency & clearance checks.
#[derive(Clone, Copy)]
struct BBox2 {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

impl BBox2 {
    fn of_pts(pts: &[P2]) -> Self {
        let mut b = BBox2 {
            min_x: f64::INFINITY,
            min_y: f64::INFINITY,
            max_x: f64::NEG_INFINITY,
            max_y: f64::NEG_INFINITY,
        };
        for &p in pts {
            b.min_x = b.min_x.min(p.x);
            b.min_y = b.min_y.min(p.y);
            b.max_x = b.max_x.max(p.x);
            b.max_y = b.max_y.max(p.y);
        }
        b
    }

    fn overlaps_expanded(&self, other: &BBox2, pad: f64) -> bool {
        self.min_x - pad <= other.max_x
            && self.max_x + pad >= other.min_x
            && self.min_y - pad <= other.max_y
            && self.max_y + pad >= other.min_y
    }

    fn seg_within(&self, a: P2, b: P2, pad: f64) -> bool {
        let sx0 = a.x.min(b.x);
        let sx1 = a.x.max(b.x);
        let sy0 = a.y.min(b.y);
        let sy1 = a.y.max(b.y);
        sx0 <= self.max_x + pad
            && sx1 >= self.min_x - pad
            && sy0 <= self.max_y + pad
            && sy1 >= self.min_y - pad
    }
}

/// Minimum point-to-polyline distance from `p` to any vertex of `pts`.
fn min_dist_to_pts(p: P2, pts: &[P2]) -> f64 {
    pts.iter().fold(f64::INFINITY, |acc, &q| acc.min(p.dist(q)))
}

/// True if two polylines have any vertex pair within `thresh` mm.
fn polylines_within(a: &[P2], b: &[P2], thresh: f64) -> bool {
    for &p in a {
        for &q in b {
            if p.dist(q) <= thresh {
                return true;
            }
        }
    }
    false
}

/// True if segment `a -> b` stays at least `pad` mm clear of all vertices in `pts`.
fn segment_clear_of_pts(a: P2, b: P2, pts: &[P2], pad: f64) -> bool {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len2 = dx * dx + dy * dy;
    for &p in pts {
        let d = if len2 <= 1e-18 {
            a.dist(p)
        } else {
            let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0);
            P2::new(a.x + t * dx, a.y + t * dy).dist(p)
        };
        if d < pad {
            return false;
        }
    }
    true
}

/// Execute geodesic wavefront clearing for one depth level using a branch-first dependency-DAG
/// scheduler: finishes all consecutive wavefronts along one corridor/lobe around an island before
/// hopping across to another lobe, eliminating hundreds of cross-island retracts while strictly
/// preserving predecessor ordering (engagement <= `engagement` everywhere).
#[allow(clippy::too_many_arguments)]
fn cut_wavefronts(
    b: &mut PathBuilder,
    steps: &[WavefrontStep],
    allowed: &Region,
    envelope: &Region,
    engagement: f64,
    cut_to: f64,
    z: f64,
    allow_plunge: bool,
    ramp_angle_deg: f64,
    policy: &DirectionPolicy,
    report: &mut DirectionReport,
    region: &Region,
    tool_r: f64,
) -> Result<()> {
    // Flatten wavefront cuts into DAG nodes `(step_idx, cut_idx)` with spatial bounding boxes.
    struct Node {
        step_idx: usize,
        cut_idx: usize,
        bbox: BBox2,
        start: P2,
    }
    let mut nodes: Vec<Node> = Vec::new();
    let mut step_ranges: Vec<(usize, usize)> = Vec::with_capacity(steps.len());
    for (si, step) in steps.iter().enumerate() {
        let start_id = nodes.len();
        for (ci, cut) in step.cuts.iter().enumerate() {
            let start = cut.pts.first().copied().unwrap_or(P2::ORIGIN);
            nodes.push(Node {
                step_idx: si,
                cut_idx: ci,
                bbox: BBox2::of_pts(&cut.pts),
                start,
            });
        }
        step_ranges.push((start_id, nodes.len()));
    }

    let n_nodes = nodes.len();
    let mut deps_left = vec![0usize; n_nodes];
    let mut dependents: Vec<Vec<usize>> = vec![Vec::new(); n_nodes];
    let dep_pad = engagement * 2.2;

    for si in 1..steps.len() {
        let Some(&(p0, p1)) = step_ranges.get(si - 1) else { continue };
        let Some(&(c0, c1)) = step_ranges.get(si) else { continue };
        for cid in c0..c1 {
            let Some(cn) = nodes.get(cid) else { continue };
            let Some(c_cut) = steps.get(cn.step_idx).and_then(|s| s.cuts.get(cn.cut_idx)) else {
                continue;
            };
            let mut linked_any = false;
            for pid in p0..p1 {
                let Some(pn) = nodes.get(pid) else { continue };
                let Some(p_cut) = steps.get(pn.step_idx).and_then(|s| s.cuts.get(pn.cut_idx)) else {
                    continue;
                };
                let must_wait = c_cut.closed
                    || p_cut.closed
                    || (cn.bbox.overlaps_expanded(&pn.bbox, dep_pad)
                        && polylines_within(&c_cut.pts, &p_cut.pts, dep_pad));
                if must_wait {
                    deps_left[cid] += 1;
                    dependents[pid].push(cid);
                    linked_any = true;
                }
            }
            // Safety fallback: if a cut had no direct predecessor in `si - 1` (e.g. emerged past
            // a corner), wait on the nearest predecessor in `si - 1`.
            if !linked_any && p0 < p1 {
                let mut best_p = p0;
                let mut best_d = f64::INFINITY;
                for pid in p0..p1 {
                    if let Some(pn) = nodes.get(pid) {
                        let d = pn.start.dist(cn.start);
                        if d < best_d {
                            best_d = d;
                            best_p = pid;
                        }
                    }
                }
                deps_left[cid] += 1;
                dependents[best_p].push(cid);
            }
        }
    }

    let mut done = vec![false; n_nodes];
    let mut ready: Vec<usize> = (0..n_nodes).filter(|&i| deps_left[i] == 0).collect();

    // Helper: check if direct move `at -> goal` crosses no unexecuted earlier/same-step cut.
    let link_avoids_uncut = |at: P2, goal: P2, target_step: usize, done_flags: &[bool]| -> bool {
        let check_pad = engagement * 1.15;
        for (nid, node) in nodes.iter().enumerate() {
            if done_flags.get(nid).copied().unwrap_or(true) || node.step_idx > target_step {
                continue;
            }
            if !node.bbox.seg_within(at, goal, check_pad) {
                continue;
            }
            if let Some(cut) = steps.get(node.step_idx).and_then(|s| s.cuts.get(node.cut_idx)) {
                if !segment_clear_of_pts(at, goal, &cut.pts, check_pad) {
                    return false;
                }
            }
        }
        true
    };

    while !ready.is_empty() {
        let cur_xy = b.xy();
        // Pick the ready cut that stays down (cheapest direct link) or is nearest in XY!
        let best_pos = if let Some(at) = cur_xy {
            let mut best_i = 0usize;
            let mut best_score = f64::INFINITY;
            for (ri, &nid) in ready.iter().enumerate() {
                let Some(node) = nodes.get(nid) else { continue };
                let Some(step) = steps.get(node.step_idx) else { continue };
                let Some(cut) = step.cuts.get(node.cut_idx) else { continue };
                let d = if cut.closed {
                    min_dist_to_pts(at, &cut.pts)
                } else {
                    at.dist(node.start)
                };
                // Strongly prefer continuing the current branch without a Z-retract over hopping
                // to a far lobe.
                let direct_ok = cut.closed
                    || (step.cleared_prev.inflate(0.05).segment_inside(at, node.start, 0.2)
                        && link_avoids_uncut(at, node.start, node.step_idx, &done));
                let score = if direct_ok {
                    d
                } else {
                    d + 2.0 * (b.settings().safe_z - z).max(0.0) + 15.0
                };
                if score < best_score {
                    best_score = score;
                    best_i = ri;
                }
            }
            best_i
        } else {
            0
        };

        let nid = ready.swap_remove(best_pos);
        let Some(node) = nodes.get(nid) else { continue };
        let Some(step) = steps.get(node.step_idx) else { continue };
        let Some(cut) = step.cuts.get(node.cut_idx) else { continue };

        let from = b.xy();
        if cut.closed {
            let near = rotate_to_nearest(&cut.pts, from);
            let perim = loop_length(&near);
            let tan_lead = (engagement * 4.5).min(perim * 0.25);
            let loop_pts = if from.is_some() && perim > engagement * 4.0 {
                let cand = advance_along_closed(&near, tan_lead);
                let ok = from.zip(cand.first()).is_some_and(|(at, &st)| {
                    envelope.segment_inside(at, st, 0.1)
                });
                if ok { cand } else { near }
            } else {
                near
            };
            let sense = policy.sense_of(
                cut.material_inside,
                crate::geom::polygon_signed_area(&loop_pts) > 0.0,
            );
            report.pass(sense, loop_length(&loop_pts));
            if let Some(&start) = loop_pts.first() {
                let mut closed = loop_pts;
                closed.push(start);
                let mut ramped = false;
                if let Some(at) = from {
                    if at.dist(start) > 1e-6 {
                        if envelope.segment_inside(at, start, 0.1) {
                            b.feed(P3::at(start, z))?;
                        } else if !allow_plunge && cut_to > z + 1e-6 {
                            b.reenter(start, cut_to)?;
                            ramp_into_closed_loop(b, &closed, cut_to, z, ramp_angle_deg)?;
                            ramped = true;
                        } else {
                            b.hop_to(start)?;
                            b.plunge_to(z)?;
                        }
                    }
                }
                if !ramped {
                    b.feed_polyline(&closed, z)?;
                }
            }
        } else if let Some(&start) = cut.pts.first() {
            let len: f64 = cut
                .pts
                .windows(2)
                .filter_map(|w| match w {
                    [p, q] => Some(p.dist(*q)),
                    _ => None,
                })
                .sum();
            let open_sense = match policy.mode {
                crate::direction::CutMode::Climb => crate::direction::CutSense::Climb,
                crate::direction::CutMode::Conventional => crate::direction::CutSense::Conventional,
            };
            report.pass(open_sense, len);
            if let Some(at) = from {
                if at.dist(start) > 1e-6 {
                    let cleared_link = step.cleared_prev.inflate(0.05);
                    let z_hop_equiv = (2.0 * (b.settings().safe_z - z).max(0.0)).max(12.0);
                    if cleared_link.segment_inside(at, start, 0.2)
                        && link_avoids_uncut(at, start, node.step_idx, &done)
                    {
                        b.feed(P3::at(start, z))?;
                    } else if let Some(walk) =
                        link_along_cleared(&step.cleared_prev, at, start, z_hop_equiv * 1.4)
                    {
                        let safe_walk = walk
                            .windows(2)
                            .all(|w| link_avoids_uncut(w[0], w[1], node.step_idx, &done))
                            && walk.first().is_none_or(|&w0| {
                                link_avoids_uncut(at, w0, node.step_idx, &done)
                            });
                        if safe_walk {
                            for wp in walk {
                                b.feed(P3::at(wp, z))?;
                            }
                        } else if step.cleared_prev.inflate(0.05).contains(start) {
                            b.hop_to(start)?;
                            b.air_reenter_to(P3::at(start, z))?;
                        } else {
                            b.reenter(start, cut_to)?;
                            b.plunge_to(z)?;
                        }
                    } else if step.cleared_prev.inflate(0.05).contains(start) {
                        b.hop_to(start)?;
                        b.air_reenter_to(P3::at(start, z))?;
                    } else {
                        b.reenter(start, cut_to)?;
                        b.plunge_to(z)?;
                    }
                }
            }
            b.feed_polyline(&cut.pts, z)?;
        }

        done[nid] = true;
        for &dep_id in &dependents[nid] {
            if let Some(cnt) = deps_left.get_mut(dep_id) {
                *cnt = cnt.saturating_sub(1);
                if *cnt == 0 {
                    ready.push(dep_id);
                }
            }
        }
    }

    // One clean wall-finishing lap around `allowed` removes any chord scallops left by the arcs
    // and guarantees any disconnected component is also cleared.
    let loops = allowed.loops();
    let starts: Vec<P2> = loops
        .iter()
        .map(|l| l.first().copied().unwrap_or(P2::ORIGIN))
        .collect();
    for i in nearest_neighbour_order(b.xy(), &starts) {
        let Some(pts) = loops.get(i) else {
            continue;
        };
        let depth = allowed.depths().get(i).copied().unwrap_or(0);
        let material_inside = depth % 2 == 1;
        let oriented = policy.orient(pts, material_inside);
        let loop_pts = rotate_to_nearest(&oriented, b.xy());
        let sense = policy.sense_of(
            material_inside,
            crate::geom::polygon_signed_area(&loop_pts) > 0.0,
        );
        report.pass(sense, loop_length(&loop_pts));
        if let Some((from_mm, to_mm)) = both_sides_span(&loop_pts, &|p| !region.contains(p), tool_r) {
            report.force(
                report.passes,
                from_mm,
                to_mm,
                format!(
                    "material lies within one {tool_r:.2} mm cutter radius on both sides of this ring, \
                     so both walls are cut at once and only one can be climb"
                ),
            );
        }
        let Some(&start) = loop_pts.first() else {
            continue;
        };
        let mut closed = loop_pts;
        closed.push(start);
        match b.xy() {
            Some(at) if at.dist(start) <= 1e-6 => {}
            Some(at) if envelope.segment_inside(at, start, 0.1) => {
                b.feed(P3::at(start, z))?;
            }
            _ => {
                if !allow_plunge && cut_to > z + 1e-6 {
                    b.reenter(start, cut_to)?;
                    ramp_into_closed_loop(b, &closed, cut_to, z, ramp_angle_deg)?;
                    continue;
                }
                b.hop_to(start)?;
                b.plunge_to(z)?;
            }
        }
        b.feed_polyline(&closed, z)?;
    }
    Ok(())
}

/// Regular polygon approximating a circle of radius `r` centred at `c`.
fn circle_region(c: P2, r: f64, sides: usize) -> Region {
    let n = sides.max(12);
    #[allow(clippy::cast_precision_loss)]
    let nf = n as f64;
    let pts: Vec<P2> = (0..n)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)]
            let a = std::f64::consts::TAU * (i as f64) / nf;
            P2::new(c.x + r * a.cos(), c.y + r * a.sin())
        })
        .collect();
    Region::new(vec![pts])
}

/// The same closed loop, started at whichever point on its boundary (vertex or edge projection) is
/// nearest `towards`.
///
/// Projecting onto edges matters for rectangular or elongated pockets: the innermost ring's
/// corners sit far from the entry helix in the centre, while its long edges pass right beside the
/// entry column. Starting on the projected point keeps the transition a short radial step rather
/// than a needless retract and plunge.
fn rotate_to_nearest(pts: &[P2], towards: Option<P2>) -> Vec<P2> {
    let Some(target) = towards else {
        return pts.to_vec();
    };
    let n = pts.len();
    if n < 2 {
        return pts.to_vec();
    }
    let mut best_edge = 0usize;
    let mut best_t = 0.0_f64;
    let mut best_pt = pts.first().copied().unwrap_or(P2::ORIGIN);
    let mut best_d = f64::MAX;
    for i in 0..n {
        let Some(&a) = pts.get(i) else {
            continue;
        };
        let Some(&b) = pts.get((i + 1) % n) else {
            continue;
        };
        let ab = b - a;
        let len2 = ab.dot(ab);
        let t = if len2 <= 1e-12 {
            0.0
        } else {
            ((target - a).dot(ab) / len2).clamp(0.0, 1.0)
        };
        let q = a + ab * t;
        let d = q.dist(target);
        if d < best_d {
            best_d = d;
            best_edge = i;
            best_t = t;
            best_pt = q;
        }
    }
    if best_t <= 1e-6 {
        let mut out = Vec::with_capacity(n);
        if let Some(tail) = pts.get(best_edge..) {
            out.extend_from_slice(tail);
        }
        if let Some(head) = pts.get(..best_edge) {
            out.extend_from_slice(head);
        }
        return out;
    }
    let next = (best_edge + 1) % n;
    if best_t >= 1.0 - 1e-6 {
        let mut out = Vec::with_capacity(n);
        if let Some(tail) = pts.get(next..) {
            out.extend_from_slice(tail);
        }
        if let Some(head) = pts.get(..next) {
            out.extend_from_slice(head);
        }
        return out;
    }
    let mut out = Vec::with_capacity(n + 1);
    out.push(best_pt);
    if let Some(tail) = pts.get(next..) {
        out.extend_from_slice(tail);
    }
    if let Some(head) = pts.get(..next) {
        out.extend_from_slice(head);
    }
    out
}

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

    /// A request that plunges instead of winding in, so each level's path is only rings.
    fn plunging<'a>(
        tool: &'a Tool,
        region: &'a Region,
        depth: f64,
        engagement: f64,
    ) -> AdaptiveRequest<'a> {
        let mut req = AdaptiveRequest::new("a1", tool, Settings::default(), region, depth);
        req.engagement = engagement;
        req.entry = EntryMode::Plunge;
        req
    }

    /// Half-widths of the square rings, in the order they are first cut.
    ///
    /// Every ring is a square centred on the origin, so its four corners lie on
    /// `|x| == |y|`; collecting those corner coordinates gives the ring radii directly.
    fn ring_half_widths(op: &Operation, z: f64) -> Vec<f64> {
        let mut out: Vec<f64> = Vec::new();
        for seg in &op.segments {
            let to = seg.to();
            if !seg.is_cut() || (to[2] - z).abs() > 1e-6 {
                continue;
            }
            let (x, y) = (to[0].abs(), to[1].abs());
            if (x - y).abs() > 1e-6 || x < 1e-6 {
                continue;
            }
            let rounded = (x * 1e6).round() / 1e6;
            if !out.iter().any(|v| (v - rounded).abs() < 1e-6) {
                out.push(rounded);
            }
        }
        out
    }

    /// The distinct depths cut at, shallowest first.
    fn cut_levels(op: &Operation) -> Vec<f64> {
        let mut zs: Vec<f64> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[2])
            .filter(|z| *z < -1e-6)
            .collect();
        for z in &mut zs {
            *z = (*z * 1e6).round() / 1e6;
        }
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        zs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        zs
    }

    #[test]
    fn a_square_pocket_is_cleared_as_an_adaptive_operation() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let req = plunging(&tool, &region, -3.0, 1.5);
        let op = plan(&req).expect("plan");
        assert_eq!(op.kind, OpType::Adaptive);
        assert_eq!(op.kind.as_str(), "adaptive");
        assert_eq!(op.tool, "T1");
        assert!((op.min_z() + 3.0).abs() < 1e-9, "min z {}", op.min_z());
        assert!(!op.segments.is_empty());
    }

    #[test]
    fn rings_step_out_by_no_more_than_the_engagement() {
        // 40 mm square, 6 mm cutter, 1.5 mm engagement: rings at half-width 2, 3.5, ...
        // 17, and every gap between neighbours is one engagement.
        let region = square(40.0);
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -3.0, 1.5)).expect("plan");
        let widths = ring_half_widths(&op, -3.0);
        assert!(widths.len() >= 10, "expected a fine spiral, got {widths:?}");
        for pair in widths.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            assert!(
                b - a <= 1.5 + 1e-6,
                "rings {a} and {b} are further apart than the engagement"
            );
            assert!(b > a, "rings must be cut from the core outwards: {widths:?}");
        }
        assert!((widths.first().copied().unwrap_or(0.0) - 2.0).abs() < 1e-6, "{widths:?}");
        assert!((widths.last().copied().unwrap_or(0.0) - 17.0).abs() < 1e-6, "{widths:?}");
    }

    #[test]
    fn the_clearing_starts_in_the_core_and_finishes_on_the_wall() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -3.0, 1.5)).expect("plan");
        let first_cut: Vec<[f64; 3]> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(Segment::to)
            .take(3)
            .collect();
        for p in &first_cut {
            assert!(
                p[0].abs() < 3.0 && p[1].abs() < 3.0,
                "opened away from the core at {p:?}"
            );
        }
    }

    #[test]
    fn no_cut_enters_the_wall_or_falls_below_the_floor() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -3.0, 1.5)).expect("plan");
        for seg in &op.segments {
            let to = seg.to();
            assert!(to[2] >= -3.0 - 1e-6, "below the floor: {to:?}");
            if seg.is_cut() {
                assert!(to[0].abs() <= 17.0 + 1e-6, "into the wall: {to:?}");
                assert!(to[1].abs() <= 17.0 + 1e-6, "into the wall: {to:?}");
            }
        }
    }

    #[test]
    fn radial_stock_holds_the_wall_back() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let mut req = plunging(&tool, &region, -1.0, 1.5);
        req.radial_stock = 0.5;
        let op = plan(&req).expect("plan");
        let widest = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[0].abs())
            .fold(0.0_f64, f64::max);
        assert!((widest - 16.5).abs() < 1e-6, "wall ring at {widest}");
    }

    #[test]
    fn rapids_stay_at_or_above_safe_z() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let settings = Settings::default();
        let op = plan(&AdaptiveRequest::new("a1", &tool, settings, &region, -3.0)).expect("plan");
        for (i, seg) in op.segments.iter().enumerate() {
            if let Segment::Rapid { to } = seg {
                assert!(
                    to[2] >= settings.safe_z - 1e-9,
                    "segment {i} rapid at z={}",
                    to[2]
                );
            }
        }
        assert_eq!(op.segments[0].to()[2], settings.retract_z);
    }

    #[test]
    fn a_deep_axial_pass_needs_far_fewer_levels_than_the_stepdown_would() {
        let region = square(40.0);
        let tool = six_mm_flat();
        // The adaptive policy: min(2 x 6 mm, 12 mm flute) = 12 mm, capped by the 3 mm
        // pocket, so the whole floor is reached in one pass.
        let op = plan(&plunging(&tool, &region, -3.0, 1.5)).expect("plan");
        assert_eq!(cut_levels(&op).len(), 1, "{:?}", cut_levels(&op));
        // The same pocket at the caller's 1 mm stepdown still takes three.
        let mut req = plunging(&tool, &region, -3.0, 1.5);
        req.axial_depth = Some(1.0);
        let op = plan(&req).expect("plan");
        assert_eq!(cut_levels(&op).len(), 3, "{:?}", cut_levels(&op));
    }

    #[test]
    fn the_default_entry_is_a_helix_not_a_plunge() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let mut req = AdaptiveRequest::new("a1", &tool, Settings::default(), &region, -2.0);
        req.axial_depth = Some(2.0);
        let op = plan(&req).expect("plan");
        let mid: Vec<f64> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[2])
            .filter(|z| *z < -1e-6 && *z > -2.0 + 1e-6)
            .collect();
        assert!(mid.len() > 8, "expected a descending helix, got {mid:?}");
    }

    #[test]
    fn a_cutter_too_big_for_the_pocket_is_an_error() {
        let region = square(5.0);
        let tool = six_mm_flat();
        let out = plan(&plunging(&tool, &region, -3.0, 1.5));
        assert!(matches!(out, Err(Error::Geometry(_))), "{out:?}");
    }

    #[test]
    fn an_engagement_that_would_slot_is_refused() {
        let region = square(40.0);
        let tool = six_mm_flat();
        // A full cutter diameter per pass is the slot this operation exists to avoid.
        match plan(&plunging(&tool, &region, -3.0, 6.0)) {
            Err(Error::Config(m)) => assert!(m.contains("slot"), "{m}"),
            other => panic!("expected a config error, got {other:?}"),
        }
        assert!(matches!(
            plan(&plunging(&tool, &region, -3.0, 0.0)),
            Err(Error::Config(_))
        ));
    }

    #[test]
    fn a_pocket_with_an_island_clears_around_the_island() {
        let outer = Bounds::new(P2::new(-30.0, -30.0), P2::new(30.0, 30.0));
        let island = Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0));
        let region = Region::rect(outer)
            .difference(&Region::rect(island))
            .expect("difference");
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -1.0, 1.5)).expect("plan");
        for seg in &op.segments {
            let to = seg.to();
            if !seg.is_cut() {
                continue;
            }
            assert!(to[2] >= -1.0 - 1e-6);
            let inside_island = to[0].abs() < 10.0 - 1e-6 && to[1].abs() < 10.0 - 1e-6;
            assert!(!inside_island, "cut inside the island at {to:?}");
            assert!(to[0].abs() <= 27.0 + 1e-6 && to[1].abs() <= 27.0 + 1e-6);
        }
        assert!(op.segments.len() > 8);
    }

    #[test]
    fn a_depth_deeper_than_the_flute_is_refused() {
        let region = square(40.0);
        let mut tool = six_mm_flat();
        tool.flute_length = 12.0;
        let out = plan(&plunging(&tool, &region, -20.0, 1.5));
        assert!(matches!(out, Err(Error::Config(_))), "{out:?}");
    }

    #[test]
    fn defaults_follow_the_cutter_and_never_exceed_the_flute() {
        assert!((default_engagement(&six_mm_flat()) - 1.8).abs() < 1e-9);
        assert!((default_engagement(&Tool::new("T1", ToolType::Flat, 3.175)) - 0.9525).abs() < 1e-9);
        // Policy: two diameters, capped by the flute, capped by the pocket depth.
        assert!((adaptive_axial_depth(&six_mm_flat(), -12.0, 1.0) - 12.0).abs() < 1e-9);
        assert!((adaptive_axial_depth(&six_mm_flat(), -3.0, 1.0) - 3.0).abs() < 1e-9);
        let mut short_flute = six_mm_flat();
        short_flute.flute_length = 4.0;
        assert!((adaptive_axial_depth(&short_flute, -12.0, 1.0) - 4.0).abs() < 1e-9);
        // A deeper request is honoured, a shallower one is raised to the policy.
        assert!((adaptive_axial_depth(&short_flute, -12.0, 6.0) - 6.0).abs() < 1e-9);
    }

    /// Adaptive clearing restarts each level at the column it entered by, which is a traverse; a
    /// boundary that lifts and comes straight back down on the same X/Y is air. Two, four and eight
    /// levels, all of them cut.
    #[test]
    fn a_level_boundary_is_a_traverse_not_a_lift_and_a_plunge() {
        let region = square(40.0);
        let mut tool = six_mm_flat();
        // Eight passes of 3 mm is 24 mm deep, so the cutter needs the flute for it.
        tool.flute_length = 40.0;
        let settings = Settings::default();
        for levels in [2_usize, 4, 8] {
            let depth = -3.0 * levels as f64;
            let mut req = plunging(&tool, &region, depth, 1.5);
            // Adaptive takes as deep an axial cut as it can; ask for the 3 mm the loop counts on
            // so the levels are the ones this test is about.
            req.axial_depth = Some(3.0);
            let op = plan(&req).expect("plan");
            let c = crate::emit::test_support::clearance(&op.segments, settings.safe_z);
            assert!(
                c.air.is_empty(),
                "{levels} levels: the path lifts at {:?} and comes straight back down there",
                c.air
            );
            for level in 1..=levels {
                let z = -3.0 * level as f64;
                assert!(
                    !ring_half_widths(&op, z).is_empty(),
                    "{levels} levels: nothing is cut at {z}"
                );
            }
            assert!((op.min_z() - depth).abs() < 1e-9, "floor {}", op.min_z());
        }
    }
}