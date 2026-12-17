//! Adaptive clearing. A front grows from each connected component's entry,
//! clipped to the cutter-centre region at every advance. Narrow straight
//! channels use overlapping trochoidal turns. The final wall pass also
//! sweeps islands and any inactive fragments at the edge of a front.

use crate::direction::{both_sides_span, loop_length, DirectionPolicy, DirectionReport};
use crate::emit::PathBuilder;
use crate::entry::{self, EntryMode, DEFAULT_RAMP_ANGLE_DEG};
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::pocket::{ramp_into_closed_loop, ring_offsets};
use crate::ops::{allows_plunge, check, finish_with, z_levels_from, Reach};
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
/// Zero selects the default. A positive limit always wins over the policy.
pub fn adaptive_axial_depth(tool: &Tool, depth: f64, requested: f64) -> f64 {
    let step = if requested == 0.0 {
        tool.diameter * AXIAL_DEPTH_FACTOR
    } else {
        requested
    };
    step.min(tool.flute_length).min(-depth)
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
    /// Exterior blank edges certified by the caller.
    pub open_edges: Vec<(P2, P2)>,
    /// Keep any power or thermal feed ceiling through chip thinning.
    pub cap_feed: bool,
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
            open_edges: Vec::new(),
            cap_feed: false,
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
    plan_region(req, false)
}

/// Height-map slices have a changing centre region. Keep their contour
/// families together around the relief instead of growing a planar front.
pub(super) fn plan_slice(req: &AdaptiveRequest<'_>) -> Result<Operation> {
    plan_region(req, true)
}

fn plan_region(req: &AdaptiveRequest<'_>, slice: bool) -> Result<Operation> {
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

    // Validate requested limits independently of the remaining stock.
    if req.axial_depth.is_some_and(|a| !a.is_finite() || a <= 0.) {
        return Err(Error::config("adaptive axial_depth must be positive"));
    }
    let surface = req.reach.surface.min(0.);
    if surface <= req.depth {
        // Replanning over an already cleared floor needs no entry or
        // spindle motion. Keep positive settings for the operation record.
        let settings = Settings {
            stepdown: req.axial_depth.unwrap_or(req.settings.stepdown),
            stepover: engagement,
            ..req.settings
        };
        check(&req.id, tool, &settings, req.depth, req.reach)?;
        return Ok(finish_with(&req.id, OpType::Adaptive, tool, settings, Vec::new(), None));
    }
    let axial = adaptive_axial_depth(tool, req.depth - surface, req.axial_depth.unwrap_or(0.));
    let scaled =
        super::engagement_feed_for(&req.settings, engagement / tool.diameter, &req.material);
    let settings = Settings {
        stepdown: axial,
        stepover: engagement,
        feed: if req.cap_feed {
            scaled.min(req.settings.feed)
        } else {
            scaled
        },
        ..req.settings
    };
    check(&req.id, tool, &settings, req.depth, req.reach)?;
    let levels = z_levels_from(surface, req.depth, axial)?;
    let r = tool.radius();
    let inset = r + req.radial_stock;
    let (extended, outside) = super::pocket::open_boundary(req.region, &req.open_edges, inset);
    let work = extended.as_ref().unwrap_or(req.region);
    let allowed = work.try_inflate(-inset)?;
    if allowed.is_empty() {
        return Err(Error::geometry(format!(
            "{}: cutter does not fit the pocket",
            req.id
        )));
    }
    let mut report = DirectionReport::new(&req.policy);
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(slice && req.arcs);
    b.retract()?;
    // Leave two sampling cells of radial room for curvature and the
    // conservative disc raster. This keeps straight passes at the requested
    // feed while the measured load still governs corners and connecting cuts.
    let pitch = (engagement - 2. * sweep_cell(r, engagement)).min(r * 0.8);
    let mut seeds = Vec::new();
    for (i, lp) in allowed.loops().iter().enumerate() {
        if allowed.is_hole(i) {
            continue;
        }
        let mut loops = vec![lp.clone()];
        let shell = Region::new(loops.clone());
        for (j, hole) in allowed.loops().iter().enumerate() {
            if allowed.depths().get(j).copied() == allowed.depths().get(i).map(|d| d + 1)
                && hole.first().is_some_and(|p| shell.contains(*p))
            {
                loops.push(hole.clone());
            }
        }
        let component = Region::new(loops);
        let open = outside.filter(|(_, lead)| component.contains(*lead));
        let ep = if let Some((_, lead)) = open {
            entry::EntryPlan {
                mode: EntryMode::Plunge,
                point: lead,
                helix_radius: 0.,
                helix_pitch: 0.,
                ramp_length: 0.,
                ramp_direction: P2::ORIGIN,
                clearance: 0.,
            }
        } else {
            entry::adaptive_seed(
                &component,
                r,
                axial,
                req.entry,
                req.ramp_angle_deg,
                allows_plunge(&req.material),
            )?
        };
        let channel = if !slice && open.is_none() && ep.mode == EntryMode::Helix {
            trochoids(&component, ep.point, r, pitch, &req.policy)?
        } else {
            None
        };
        let steps = if let Some(cuts) = channel {
            Some(vec![WavefrontStep { cuts }])
        } else if slice
            || (req.entry == EntryMode::Plunge && open.is_none() && component.loops().len() == 1)
        {
            // Retain concentric offsets for an explicitly plunging soft-stock cut.
            None
        } else {
            let centre = ep.point;
            // Keep intermediate Boolean intersections clear of the wall by
            // several grid units. The last lap follows the exact inset.
            let interior = component.try_inflate(-0.01)?;
            Some(
                build_wavefronts(&interior, centre, ep.helix_radius, pitch, &req.policy)
                    .ok_or_else(|| {
                        Error::geometry("adaptive front failed to cover reachable stock")
                    })?,
            )
        };
        seeds.push((component, ep, open, steps));
    }
    let mut cut_to = surface;
    let mut segments = Vec::new();
    for z in levels {
        let level_start = b.segments().len();
        for (component, ep, open, steps) in &seeds {
            let envelope = component.try_inflate(0.001)?;
            if let Some((air, lead)) = open {
                b.reenter(*air, z)?;
                b.feed(P3::at(*lead, z))?;
            } else {
                b.reenter(ep.arrival(), cut_to)?;
                match ep.mode {
                    EntryMode::Helix => entry::helix(&mut b, ep, cut_to, z)?,
                    EntryMode::Ramp => {
                        entry::ramp(&mut b, ep, cut_to, z)?;
                        // Sweep the arrival column to this level before
                        // crediting it for the next level's air return.
                        b.feed(P3::at(ep.point, z))?;
                    }
                    EntryMode::Plunge if allows_plunge(&req.material) => b.plunge_to(z)?,
                    _ => return Err(Error::config("no safe adaptive entry")),
                }
            }
            if let Some(steps) = steps {
                cut_wavefronts(
                    &mut b,
                    steps,
                    component,
                    &envelope,
                    pitch,
                    cut_to,
                    z,
                    req.ramp_angle_deg,
                    &req.policy,
                    &mut report,
                )?;
            } else {
                let pocket = if seeds.len() == 1 {
                    work.clone()
                } else {
                    component.try_inflate(inset)?
                };
                let rings: Vec<_> = ring_offsets(&pocket, r, req.radial_stock, engagement)
                    .into_iter()
                    .rev()
                    .map(|d| pocket.inflate(-d))
                    .filter(|a| !a.is_empty())
                    .collect();
                cut_level(
                    &mut b,
                    &envelope,
                    &rings,
                    engagement,
                    ep.point,
                    r + ep.helix_radius,
                    cut_to,
                    z,
                    allows_plunge(&req.material),
                    req.ramp_angle_deg,
                    &req.policy,
                    &mut report,
                    work,
                    r,
                )?;
            }
        }
        let level = b.segments().get(level_start..).unwrap_or_default();
        let mut level = level.to_vec();
        if !slice {
            limit_load(&mut level, z, r, engagement, settings, &allowed)?;
        }
        segments.extend(level);
        cut_to = z;
    }
    let n = b.segments().len();
    b.retract()?;
    b.validate()?;
    segments.extend_from_slice(b.segments().get(n..).unwrap_or_default());
    Ok(finish_with(
        &req.id,
        OpType::Adaptive,
        tool,
        settings,
        segments,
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
    let mut visited = Vec::new();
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
                    if s.len() >= 3 {
                        s
                    } else {
                        oriented_raw
                    }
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
                                    && visited.contains(&v)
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
                        visited.extend_from_slice(&closed);
                        continue;
                    } else {
                        b.hop_to(start)?;
                        b.plunge_to(z)?;
                    }
                }
                b.feed_polyline(&closed, z)?;
                visited.extend_from_slice(&closed);
            }
            prev_cleared = Some(ring);
        }
    }
    Ok(())
}

struct WavefrontStep {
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

fn build_wavefronts(
    allowed: &Region,
    center: P2,
    helix_radius: f64,
    engagement: f64,
    policy: &DirectionPolicy,
) -> Option<Vec<WavefrontStep>> {
    let seed = circle_region(center, helix_radius.max(0.05), 48)
        .intersection_unsimplified(allowed)
        .ok()?;
    if seed.is_empty() {
        return None;
    }
    let allowed_area = allowed.area().abs();
    let mut prev = seed;
    let mut steps: Vec<WavefrontStep> = Vec::new();

    for _ in 0..2048 {
        let next = prev
            .inflate(engagement)
            .intersection_unsimplified(allowed)
            .ok()?;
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
                        if let (Some(&p), Some(&q)) =
                            (oriented.get((i + n - 1) % n), oriented.get((i + 1) % n))
                        {
                            if p.dist(q) <= engagement * 1.5 {
                                active[i] = true;
                            }
                        }
                    }
                }
            }
            if active.iter().all(|&a| a) {
                let simp = oriented;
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
                        let simp = run;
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
            steps.push(WavefrontStep { cuts });
        }
        prev = next;
        if allowed_area - next_area < 0.01 {
            break;
        }
    }
    if allowed.difference(&prev).ok()?.area().abs() > 0.01 {
        return None;
    }
    Some(steps)
}

/// For a straight narrow channel, advance a fraction of the orbital
/// diameter per revolution. Walk both ways from the pilot, keeping the
/// entire orbit within the inset. The wall pass squares off the ends.
fn trochoids(
    area: &Region,
    seed: P2,
    r: f64,
    pitch: f64,
    policy: &DirectionPolicy,
) -> Result<Option<Vec<WavefrontCut>>> {
    let [outline] = area.loops() else {
        return Ok(None);
    };
    let Some(edge) = outline
        .iter()
        .zip(outline.iter().cycle().skip(1))
        .map(|(a, b)| *b - *a)
        .max_by(|a, b| a.norm().total_cmp(&b.norm()))
    else {
        return Ok(None);
    };
    let axis = edge.unit();
    let normal = P2::new(-axis.y, axis.x);
    let range = |dir: P2| {
        outline
            .iter()
            .map(|p| p.dot(dir))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            })
    };
    let (a, b) = range(axis);
    let (c, d) = range(normal);
    let (w, h) = (b - a, d - c);
    // Only a rectangular centre region proves every orbit can fit.
    if (w * h - area.area().abs()).abs() > 1e-6 * w * h || h > 2. * r || w < 2. * h {
        return Ok(None);
    }
    let centre = axis * ((a + b) * 0.5) + normal * ((c + d) * 0.5);
    let radius = 0.49 * w.min(h);
    let advance = pitch.min(radius * 0.65);
    if advance < 0.001 || w.max(h) / advance > 10_000. {
        return Err(Error::geometry(
            "insufficient room for bounded channel turns",
        ));
    }
    let half = w * 0.5 - radius - 0.002;
    let direction = if policy.walk_counter_clockwise(false) {
        1.
    } else {
        -1.
    };
    let mut cuts = Vec::new();
    for sign in [1., -1.] {
        let start = (seed - centre).dot(axis).clamp(-half, half);
        let run = sign * half - start;
        let turns = (run.abs() / advance).ceil().max(1.);
        let count = (turns as usize) * 32;
        let mut pts = Vec::with_capacity(count + 1);
        for i in 0..=count {
            let t = i as f64 / count as f64;
            let angle = axis.y.atan2(axis.x) + direction * std::f64::consts::TAU * t * turns;
            let p = centre + axis * (start + run * t) + P2::polar(radius, angle);
            if !area.contains(p) {
                return Ok(None);
            }
            pts.push(p);
        }
        cuts.push(WavefrontCut {
            pts,
            closed: false,
            material_inside: false,
        });
    }
    Ok(Some(cuts))
}

/// Only a point actually visited at this depth is an air column.
/// A disconnected active arc returns to an earlier cut, never to the
/// nominal interior of a front which may contain an unswept sliver.
#[allow(clippy::too_many_arguments)]
fn cut_wavefronts(
    b: &mut PathBuilder,
    steps: &[WavefrontStep],
    allowed: &Region,
    envelope: &Region,
    pitch: f64,
    cut_to: f64,
    z: f64,
    angle: f64,
    policy: &DirectionPolicy,
    report: &mut DirectionReport,
) -> Result<()> {
    let mut visited = Vec::new();
    if let Some(p) = b.xy() {
        visited.push(p);
    }
    let wall = WavefrontStep {
        cuts: allowed
            .loops()
            .iter()
            .enumerate()
            .map(|(i, lp)| {
                let material_inside = allowed.is_hole(i);
                WavefrontCut {
                    pts: policy.orient(lp, material_inside),
                    closed: true,
                    material_inside,
                }
            })
            .collect(),
    };
    for (index, step) in steps.iter().chain(std::iter::once(&wall)).enumerate() {
        let starts: Vec<_> = step
            .cuts
            .iter()
            .map(|c| c.pts.first().copied().unwrap_or(P2::ORIGIN))
            .collect();
        for i in nearest_neighbour_order(b.xy(), &starts) {
            let Some(cut) = step.cuts.get(i) else {
                continue;
            };
            let mut pts = if cut.closed {
                let near = rotate_to_nearest(&cut.pts, b.xy());
                // Enter tangentially from the cleared side of a growing front.
                let lead = (pitch * 4.5).min(loop_length(&near) * 0.25);
                let advanced = advance_along_closed(&near, lead);
                if index < steps.len()
                    && b.xy()
                        .zip(advanced.first())
                        .is_some_and(|(p, q)| envelope.segment_inside(p, *q, 0.01))
                {
                    advanced
                } else {
                    near
                }
            } else {
                cut.pts.clone()
            };
            let Some(&start) = pts.first() else { continue };
            if cut.closed {
                pts.push(start);
            }
            if index < steps.len() {
                // A short chord may shortcut the protected side of an
                // island. Only simplify if the original inset proves every
                // chord. The terminal wall retains its exact vertices.
                let inside = |points: &[P2]| {
                    points
                        .windows(2)
                        .all(|p| allowed.segment_inside(p[0], p[1], 0.01))
                };
                let chords = simplify_2d(&pts, (0.01 * pitch).min(0.008));
                if chords.len() >= 4 && inside(&chords) {
                    pts = chords;
                } else if !inside(&pts) {
                    return Err(Error::geometry(
                        "adaptive wave crosses a protected boundary",
                    ));
                }
            }
            let length = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
            let sense = if cut.closed {
                policy.sense_of(
                    cut.material_inside,
                    crate::geom::polygon_signed_area(&pts) > 0.,
                )
            } else {
                policy.sense_of(false, policy.walk_counter_clockwise(false))
            };
            report.pass(sense, length);
            let direct = b.xy().is_some_and(|p| {
                p.dist(start) <= pitch * 5. && envelope.segment_inside(p, start, 0.01)
            });
            if !direct {
                let anchor = visited
                    .iter()
                    .copied()
                    .filter(|p| p.dist(start) <= pitch * 2.0)
                    .filter(|p| envelope.segment_inside(*p, start, 0.01))
                    .min_by(|p, q| p.dist(start).total_cmp(&q.dist(start)));
                if let Some(at) = anchor {
                    b.reenter(at, z)?;
                } else if b
                    .xy()
                    .is_some_and(|p| envelope.segment_inside(p, start, 0.01))
                {
                    // A long link through the front is still a cutting feed.
                    // The swept-stock controller prices it like any other cut.
                } else {
                    if !cut.closed {
                        let back: Vec<_> = pts.iter().copied().rev().skip(1).collect();
                        pts.extend(back);
                    }
                    b.reenter(start, cut_to)?;
                    ramp_into_closed_loop(b, &pts, cut_to, z, angle)?;
                    visited.extend(pts);
                    continue;
                }
            }
            b.feed(P3::at(start, z))?;
            b.feed_polyline(&pts, z)?;
            visited.extend(pts);
        }
    }
    Ok(())
}

fn sweep_cell(r: f64, ae: f64) -> f64 {
    (r / 16.).min(ae / 8.)
}

/// Sample the leading half of the cutter against a conservative inner
/// approximation of the discs already swept at this Z. Count occupied
/// angular bins (including separated contact patches) and convert the
/// angle to equivalent radial width. Limit width x feed through corners
/// and links. Entry feeds and operator-pinned rates remain independent.
fn limit_load(
    segments: &mut [crate::model::Segment],
    z: f64,
    r: f64,
    ae: f64,
    settings: Settings,
    allowed: &Region,
) -> Result<()> {
    use crate::model::Segment;
    let cell = sweep_cell(r, ae);
    if cell < 1e-5 || r / cell > 96. {
        return Err(Error::config("adaptive sampling pitch too small"));
    }
    let mut lo = P2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = P2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for seg in segments.iter() {
        let [x, y, _] = seg.to();
        lo = P2::new(lo.x.min(x), lo.y.min(y));
        hi = P2::new(hi.x.max(x), hi.y.max(y));
    }
    let pad = P2::new(r + cell, r + cell);
    lo = lo - pad;
    hi = hi + pad;
    let nx = ((hi.x - lo.x) / cell).ceil() as usize;
    let ny = ((hi.y - lo.y) / cell).ceil() as usize;
    if nx == 0 || ny == 0 || nx.saturating_mul(ny) > 32_000_000 {
        return Err(Error::geometry("adaptive sweep exceeds the cell budget"));
    }
    let mut cleared = vec![false; nx * ny];
    let key = |p: P2| {
        (
            ((p.x - lo.x) / cell) as usize,
            ((p.y - lo.y) / cell) as usize,
        )
    };
    let mut prev = None;
    let mut budget = 2_000_000usize;
    for seg in segments {
        let [x, y, h] = seg.to();
        let end = P2::new(x, y);
        let from = prev.replace((end, h));
        let Segment::Feed { feed, .. } = seg else {
            continue;
        };
        if (h - z).abs() > 1e-6 {
            continue;
        }
        let start = from
            .filter(|(_, v): &(P2, f64)| (*v - h).abs() < 1e-6)
            .map_or(end, |v| v.0);
        let d = end - start;
        let n = (d.norm() / cell).ceil().max(1.) as usize;
        budget = budget
            .checked_sub(n)
            .ok_or_else(|| Error::geometry("adaptive sweep limit"))?;
        let mut peak = ae;
        let theta = d.y.atan2(d.x);
        for i in 1..=n {
            let p = start.lerp(end, i as f64 / n as f64);
            if d.norm() > 1e-6 {
                let bin = std::f64::consts::PI / 24.;
                let mut count = 0;
                for k in 0..24 {
                    let probe = p + P2::polar(r, theta + (k as f64 - 11.5) * bin);
                    let (x, y) = key(probe);
                    if x >= nx || y >= ny || !cleared[y * nx + x] {
                        count += 1;
                    }
                }
                peak = peak.max(r * (1. - (bin * count as f64).cos()));
            }
            // Fill only full cells inside this swept disc, row by row.
            let (ix, iy) = key(p);
            let reach = (r / cell).ceil() as usize;
            let inner = r - cell * std::f64::consts::FRAC_1_SQRT_2;
            for j in iy.saturating_sub(reach)..=iy.saturating_add(reach).min(ny - 1) {
                let dy = lo.y + (j as f64 + 0.5) * cell - p.y;
                if dy.abs() >= inner {
                    continue;
                }
                let dx = (inner * inner - dy * dy).sqrt();
                let left = (((p.x - dx - lo.x) / cell - 0.5).ceil() as usize)
                    .max(ix.saturating_sub(reach));
                let right = (((p.x + dx - lo.x) / cell - 0.5).floor() as usize).min(nx - 1);
                if left <= right {
                    cleared[j * nx + left..=j * nx + right].fill(true);
                }
            }
        }
        if !settings.pin_feed && d.norm() > 1e-6 {
            *feed = feed.min(settings.feed * ae / peak);
        }
    }
    // A clipped front may cover the region mathematically yet omit an
    // active arc. Check the emitted sweep too. The final wall lap covers
    // the fringe outside the centre region. Refuse a missed interior cell.
    for (i, _) in cleared.iter().enumerate().filter(|(_, cut)| !**cut) {
        let p = lo + P2::new((i % nx) as f64 + 0.5, (i / nx) as f64 + 0.5) * cell;
        if allowed.contains(p) {
            return Err(Error::geometry(
                "adaptive sweep leaves material in the reachable interior",
            ));
        }
    }
    Ok(())
}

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
        req.material = "foam".into();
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
    fn wave11_swept_load_prices_a_slot_and_recognizes_the_return() {
        let s = Settings::default();
        let row = |x| Segment::Feed {
            to: [x, 0., -1.],
            feed: s.feed,
            air_reentry: false,
        };
        let mut path = [row(-5.), row(5.), row(-2.)];
        let allowed = Region::rect(Bounds::new(P2::new(-5., -0.5), P2::new(5., 0.5)));
        limit_load(&mut path, -1., 2., 1., s, &allowed).unwrap();
        let Segment::Feed { feed: slot, .. } = path[1] else {
            panic!()
        };
        let Segment::Feed { feed: air, .. } = path[2] else {
            panic!()
        };
        assert!(slot * 4. <= s.feed + 1e-6);
        assert!(air > slot);
    }

    #[test]
    fn wave11_already_cleared_adaptive_floor_has_no_entry() {
        let tool = six_mm_flat();
        let area = square(22.);
        let mut req = AdaptiveRequest::new("done", &tool, Settings::default(), &area, -3.);
        for surface in [-3., -4.] {
            req.reach.surface = surface;
            let op = plan(&req).unwrap();
            assert!(op.segments.is_empty());
            op.settings.validate().unwrap();
        }
        req.axial_depth = Some(0.);
        assert!(plan(&req).is_err());
    }

    #[test]
    fn wave11_disconnected_metal_front_refuses_oversteep_ramp() {
        let area = square(10.).difference(&square(4.)).unwrap();
        let mut b = PathBuilder::new(Settings::default(), -1.);
        b.reenter(P2::new(-3., 0.), -1.).unwrap();
        // The island blocks a straight link. A 0.2 mm stroke, doubled
        // back on itself, drops only 0.279 mm in twenty laps at 2 degrees.
        let steps = [WavefrontStep { cuts: vec![WavefrontCut {
            pts: vec![P2::new(3., 0.), P2::new(3., 0.2)],
            closed: false,
            material_inside: false,
        }] }];
        let policy = DirectionPolicy::default();
        let mut report = DirectionReport::new(&policy);
        let err = cut_wavefronts(&mut b, &steps, &area, &area, 0.5, 0., -1., 2., &policy, &mut report).unwrap_err();
        assert!(err.to_string().contains("20 laps"), "{err}");
    }

    #[test]
    fn wave11_recessed_axial_and_radial_limits() {
        let tool = six_mm_flat();
        let area = square(22.);
        let mut req = plunging(&tool, &area, -5., 0.75);
        req.reach.surface = -4.;
        req.axial_depth = Some(0.4);
        let op = plan(&req).unwrap();
        assert_eq!(op.settings.stepover, 0.75);
        assert_eq!(op.settings.stepdown, 0.4);
        let levels = cut_levels(&op);
        assert_eq!(levels, vec![-5., -4.8, -4.4, -4.]);
    }

    #[test]
    fn wave11_concave_islands_and_disconnected_components() {
        let tool = six_mm_flat();
        let rect = |a, b, c, d| Region::rect(Bounds::new(P2::new(a, b), P2::new(c, d)));
        let area = rect(-30., -20., 30., 20.)
            .difference(&rect(-17., -4., -10., 4.))
            .unwrap()
            .difference(&rect(7., -4., 14., 4.))
            .unwrap()
            .difference(&rect(-3., 10., 3., 21.))
            .unwrap()
            .union(&rect(36., -12., 50., 12.))
            .unwrap();
        let mut req = AdaptiveRequest::new("islands", &tool, Settings::default(), &area, -1.);
        let op = plan(&req).unwrap();
        assert!(op
            .segments
            .iter()
            .any(|s| s.is_cut() && s.to()[0] > 36. && s.to()[2] == -1.));
        for pair in op.segments.windows(2) {
            let [x, y, z] = pair[1].to();
            if !pair[1].is_cut() || z >= 0. {
                continue;
            }
            let p = P2::new(x, y);
            assert!(area.contains(p) && area.clearance(p) > 2.97, "{p:?}");
            let [a, b, h] = pair[0].to();
            if z < h && (a - x).hypot(b - y) < 1e-7 {
                assert!(matches!(
                    pair[1],
                    Segment::Feed {
                        air_reentry: true,
                        ..
                    }
                ));
            }
        }
        req.entry = EntryMode::Plunge;
        assert!(plan(&req).is_err());
    }

    #[test]
    fn wave11_trochoidal_channel_has_overlapping_turns() {
        let tool = six_mm_flat();
        let channel = Region::rect(Bounds::new(P2::new(-20., -4.), P2::new(20., 4.)));
        let mut req = AdaptiveRequest::new("slot", &tool, Settings::default(), &channel, -1.);
        req.engagement = 0.6;
        let op = plan(&req).unwrap();
        let turns: Vec<_> = op
            .segments
            .windows(2)
            .filter(|w| w[0].to()[1] < 0. && w[1].to()[1] >= 0. && w[0].to()[2] == -1.)
            .map(|w| w[1].to()[0])
            .collect();
        assert!(turns.len() > 40);
        assert!(
            turns
                .windows(2)
                .filter(|p| (p[0] - p[1]).abs() < 0.7)
                .count()
                > 38
        );
        assert!(op.segments.iter().all(|s| s.to()[1].abs() <= 1.001));
    }

    #[test]
    fn wave11_adaptive_outside_in() {
        let tool = six_mm_flat();
        let area = square(24.);
        let mut req = AdaptiveRequest::new("shelf", &tool, Settings::default(), &area, -1.);
        req.open_edges
            .push((P2::new(-12., -12.), P2::new(12., -12.)));
        let op = plan(&req).unwrap();
        assert!(op.segments.iter().find(|s| s.to()[2] < 0.).unwrap().to()[1] < -15.);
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
            assert!(
                b > a,
                "rings must be cut from the core outwards: {widths:?}"
            );
        }
        assert!(
            (widths.first().copied().unwrap_or(0.0) - 2.0).abs() < 1e-6,
            "{widths:?}"
        );
        assert!(
            (widths.last().copied().unwrap_or(0.0) - 17.0).abs() < 1e-6,
            "{widths:?}"
        );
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
        assert!(
            (default_engagement(&Tool::new("T1", ToolType::Flat, 3.175)) - 0.9525).abs() < 1e-9
        );
        // Policy: two diameters, capped by the flute, capped by the pocket depth.
        assert!((adaptive_axial_depth(&six_mm_flat(), -12.0, 0.0) - 12.0).abs() < 1e-9);
        assert!((adaptive_axial_depth(&six_mm_flat(), -3.0, 0.0) - 3.0).abs() < 1e-9);
        let mut short_flute = six_mm_flat();
        short_flute.flute_length = 4.0;
        assert!((adaptive_axial_depth(&short_flute, -12.0, 0.0) - 4.0).abs() < 1e-9);
        assert_eq!(adaptive_axial_depth(&short_flute, -12., 0.4), 0.4);
        assert!((adaptive_axial_depth(&short_flute, -12.0, 6.0) - 4.0).abs() < 1e-9);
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
