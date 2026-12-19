//! Pocket clearing: concentric offset rings from the boundary inwards.
//!
//! The pocket area is offset by `tool_radius + radial_stock` and then by one stepover at a
//! time. Each offset ring is a closed pass; the ring at offset `d` removes the material
//! whose distance to the wall is at most `d + tool_radius`, so the rings stop as soon as
//! that reaches the deepest point of the region. Nothing is left in the middle and nothing
//! is cut past the wall — never with `G41`, only by geometry.
//!
//! Ordered **inside-out** (default) the cutter starts in the middle and works outwards,
//! which keeps the tool in open material and lets the chips fly. Ordered **outside-in** it
//! starts against the wall, which is what you want when the wall finish matters more than
//! tool engagement. Both are the same set of rings in a different order.

use crate::emit::PathBuilder;
use crate::direction::{both_sides_span, loop_length, DirectionPolicy, DirectionReport};
use crate::entry::{self, EntryMode, EntryPlan, EntryRequest};
use crate::error::{Error, Result};
use crate::geom::{Bounds, P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{Reach, allows_plunge, check, finish_with, offset_limit, z_levels_from};
use crate::order::nearest_neighbour_order;
use crate::region::Region;
use crate::tool::{Settings, Tool};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum RingOrder {
    /// Innermost ring first, working outwards to the wall.
    #[default]
    InsideOut,
    /// Wall first, working inwards.
    OutsideIn,
}

impl RingOrder {
    pub fn as_str(self) -> &'static str {
        match self {
            RingOrder::InsideOut => "inside_out",
            RingOrder::OutsideIn => "outside_in",
        }
    }
}

#[derive(Clone, Debug)]
pub struct PocketRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The area to remove. Holes in it are left alone.
    pub region: &'a Region,
    /// Floor of the pocket, negative.
    pub depth: f64,
    /// Material left on the wall for a later finishing pass, mm.
    pub radial_stock: f64,
    pub order: RingOrder,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    /// Material name, used only for the plunge policy.
    pub material: String,
    /// Whether to fit arcs into the ring output.
    pub arcs: bool,
    /// Opt in to corner scheduling with this minimum cutting feed (mm/min).
    pub corner_min_feed: Option<f64>,
    /// Do not boost light stepover passes above a power-limited base.
    pub cap_ring_feed: bool,
    /// How the spindle turns and which way each ring is asked to cut. Defaults to `M3` and
    /// climb, which reverses every ring: the material of a pocket lies *outside* its rings, so
    /// climbing them is the opposite winding from climbing the part's outside.
    pub policy: DirectionPolicy,
    /// What the stock already is where this operation cuts: the surface it starts at and the
    /// room its shank has beside the wall. [`Reach::default`] is the pristine blank.
    pub reach: Reach,
    /// **Where the cutter descends, when the caller knows better than the widest point of the
    /// region.**
    ///
    /// A pocket into untouched material wants its entry at the region's widest point — that is the
    /// most room to helix or ramp in. A **rest** pass is the opposite case: its region is the
    /// leftover, which is by construction where material still stands, so the widest point is over
    /// the very material the pass cannot descend into. What it does have is floor an earlier cutter
    /// already opened beside the leftover, and this is where the caller says so.
    ///
    /// The point is still checked as any entry is: a mode that cannot fit there is refused by
    /// name rather than quietly moved, so a point the caller got wrong is a refusal and not a
    /// plunge into stock.
    pub entry_at: Option<P2>,
    /// Open boundary segments where the pocket exits into open air (e.g. a shelf on the stock
    /// perimeter). The planner extends clearing strictly outward across these edges so no thin
    /// corner ears remain, and descends in open air outside the open edge before feeding in.
    pub open_edges: Vec<(P2, P2)>,
    /// Optional per-Z-level restricted clearing regions (pairs of `(z_mm, work_region)` where
    /// `work_region ⊆ region`). When a shallower earlier operation has already removed a large
    /// fraction of the stock at `z_mm`, passing the uncut sub-region grown by `2 * tool_r + cell`
    /// and intersected with `region` avoids cutting air over already-cleared shelves while keeping
    /// the exact same safety boundary and stepdown invariant. An empty `Region` skips the Z level.
    pub level_regions: Vec<(f64, Region)>,
    /// Proof of the predecessor's actual sweep at the requested floor.
    pub cleared_floor: Option<Region>,
    pub raster: bool,
}

impl<'a> PocketRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        region: &'a Region,
        depth: f64,
    ) -> Self {
        PocketRequest {
            id: id.into(),
            tool,
            settings,
            region,
            depth,
            radial_stock: 0.0,
            order: RingOrder::default(),
            entry: EntryMode::default(),
            ramp_angle_deg: entry::DEFAULT_RAMP_ANGLE_DEG,
            material: "aluminum_6061".to_string(),
            arcs: true,
            corner_min_feed: None,
            cap_ring_feed: false,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
            entry_at: None,
            open_edges: Vec::new(),
            level_regions: Vec::new(),
            cleared_floor: None,
            raster: false,
        }
    }
}

/// Offsets from the wall to each ring's cutter-centre path.
///
/// Ring `i` sits at `tool_radius + stock + i * stepover`, and the list stops at the ring
/// that leaves no uncut material: a ring at `d` clears up to `d + tool_radius` from the
/// wall, so the last ring is the first one where that exceeds the deepest point.
pub fn ring_offsets(region: &Region, tool_radius: f64, stock: f64, stepover: f64) -> Vec<f64> {
    let first = (tool_radius + stock.max(0.0)).max(1e-3);
    let step = stepover.max(1e-3);
    // Both stopping predicates are monotone in limit. Walk the very same
    // additions as the output loop (division/ceil differs at roundoff ties).
    let limit = offset_limit(region, |lo, hi| {
        let mut d = first;
        for _ in 0..20_000 {
            if last_ring(d, tool_radius, step, lo) {
                return last_ring(d, tool_radius, step, hi);
            }
            d += step;
        }
        true // both sequences hit the 20,001 ring cap
    });
    rings_to_limit(first, tool_radius, step, limit)
}

fn last_ring(d: f64, tool_radius: f64, step: f64, limit: f64) -> bool {
    d + tool_radius >= limit || d > limit + step
}

fn rings_to_limit(mut d: f64, tool_radius: f64, step: f64, limit: f64) -> Vec<f64> {
    let mut out = Vec::new();
    // A ring at `d` still meets material while `d + tool_radius` is inside the region, i.e. while
    // it is under the region's largest inscribed radius — which is exactly what `limit` is. Asking
    // Clipper `region.inflate(-(d + tool_radius)).is_empty()` once per ring instead re-offset the
    // whole region for every step: on the e13g lid that is ~60 full offsets per pocket over a
    // region of hundreds of loops, seconds each, and it is what made a re-plan run for half an
    // hour (t_439a6f36). Same rings, one offset.
    loop {
        if out.len() > 20_000 {
            break;
        }
        out.push(d);
        // This ring already reaches the deepest point of the region.
        if last_ring(d, tool_radius, step, limit) {
            break;
        }
        d += step;
    }
    out
}

/// Inflate `region` by `-d` for every offset in `offsets`, preserving order and dropping empty
/// rings. Uses `std::thread::scope` when there are enough offsets to amortize thread dispatch,
/// giving bitwise-identical rings at multi-core speed on large pockets.
fn inflate_offsets(region: &Region, offsets: &[f64]) -> Vec<Region> {
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get).min(8);
    if workers <= 1 || offsets.len() < 8 {
        return offsets.iter().map(|d| region.inflate(-d)).filter(|r| !r.is_empty()).collect();
    }
    let chunk_size = offsets.len().div_ceil(workers);
    let mut results: Vec<Vec<Region>> = vec![Vec::new(); offsets.chunks(chunk_size).len()];
    std::thread::scope(|scope| {
        for (slot, chunk) in results.iter_mut().zip(offsets.chunks(chunk_size)) {
            scope.spawn(move || {
                *slot = chunk.iter().map(|d| region.inflate(-d)).filter(|r| !r.is_empty()).collect();
            });
        }
    });
    results.into_iter().flatten().collect()
}

/// What a set of ring passes sweeps of the region they were planned in: the band within one
/// cutter radius of each ring's boundary, unioned over the rings. `None` when the boolean
/// arithmetic cannot answer.
fn swept_bands(rings: &[Region], tool_r: f64) -> Option<Region> {
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get).min(8);
    let bands: Vec<Region> = if workers <= 1 || rings.len() < 8 {
        let mut out = Vec::with_capacity(rings.len());
        for ring in rings {
            let grown = ring.inflate(tool_r);
            let core = ring.inflate(-tool_r);
            out.push(grown.difference(&core).ok()?);
        }
        out
    } else {
        let chunk_size = rings.len().div_ceil(workers);
        let mut results: Vec<Option<Vec<Region>>> = vec![None; rings.chunks(chunk_size).len()];
        std::thread::scope(|scope| {
            for (slot, chunk) in results.iter_mut().zip(rings.chunks(chunk_size)) {
                scope.spawn(move || {
                    let mut local = Vec::with_capacity(chunk.len());
                    for ring in chunk {
                        let grown = ring.inflate(tool_r);
                        let core = ring.inflate(-tool_r);
                        let Ok(band) = grown.difference(&core) else {
                            *slot = None;
                            return;
                        };
                        local.push(band);
                    }
                    *slot = Some(local);
                });
            }
        });
        let mut all = Vec::with_capacity(rings.len());
        for part in results {
            all.extend(part?);
        }
        all
    };
    if bands.is_empty() {
        return Some(Region::empty());
    }
    // Pairwise tree reduction avoids O(N²) polygon growth on 50+ ring pockets.
    let mut level = bands;
    while level.len() > 1 {
        let mut next = Vec::with_capacity(level.len().div_ceil(2));
        let mut it = level.into_iter();
        while let Some(a) = it.next() {
            if let Some(b) = it.next() {
                next.push(a.union(&b).ok()?);
            } else {
                next.push(a);
            }
        }
        level = next;
    }
    level.into_iter().next()
}

/// Rings and centre passes that take what a region's own concentric rings swept past.
///
/// `remaining` is the part of the pocket the **first** pass's rings did not sweep — the caller
/// computes it with [`swept_bands`] over the rings it already planted, because a cleanup pass over
/// the whole region again is a second copy of the same program: on a plain 20 x 20 mouth that is
/// 311 mm² of duplicated path for the 310 mm² the rings already cut, and nothing the cutter did
/// not already do (t_b4be9a31's pinned region program doubled this way).
///
/// Each stage offsets the remaining region exactly as [`plan`] offsets the whole one, and the
/// region handed to the next stage is what that stage's rings do not sweep: the band within one
/// cutter radius of each ring's boundary, on both sides. Written as boolean geometry rather than a
/// raster so the pass maths is the planner's own; a leftover under [`CLEANUP_FLOOR_MM2`] is below
/// what an operator can see.
///
/// **A leftover the rings cannot tile is answered with a pass at its own centre**, not with another
/// ring: where the region necks down the offset curves collapse, and the one legal place a disc can
/// stand is the deepest point of what is left (`Region::max_inscribed_point`, checked against the
/// ground the cutter may occupy). A disc of this radius at that point sweeps the whole remnant of a
/// lobe narrower than the cutter's diameter — the spire the operator found — so the plan cuts there
/// instead of leaving it standing. When even that centre is not allowed, the material is a corner or
/// a passage this cutter cannot enter; it is left alone and `cam_coverage` names it with its width,
/// its depth and the tool that would.
fn cleanup_rings(remaining: &Region, allowed: &Region, tool_r: f64, stock: f64, stepover: f64) -> Vec<Region> {
    let mut out: Vec<Region> = Vec::new();
    let mut cur = remaining.clone();
    for _ in 0..CLEANUP_STAGES {
        if cur.area().abs() < CLEANUP_FLOOR_MM2 {
            break;
        }
        let began = cur.area().abs();
        let offsets = ring_offsets(&cur, tool_r, stock, stepover);
        let rings = inflate_offsets(&cur, &offsets);
        // **A remnant thinner than the cutter has no ring to plan — but it still has a middle.**
        // `ring_offsets` answers a list whenever the *first* offset is a positive number, and every
        // one of those rings is then empty for a strip narrower than the cutter's diameter. Breaking
        // here (as this did) is what left the middle of a narrow lobe standing: the strip is exactly
        // the ground the centre pass exists for, so fall through to the stroke instead.
        let mut rest = cur.clone();
        if !rings.is_empty() {
            // No sweep arithmetic, no claim about what is left: leave the stage as it stands rather
            // than planning a cleanup the geometry could not justify.
            let Some(swept) = swept_bands(&rings, tool_r) else { break };
            let Ok(spared) = cur.difference(&swept) else { break };
            rest = spared;
            out.extend(rings);
        }
        // The centre passes, chasing what this stage's rings could not reach.
        for _ in 0..CLEANUP_CENTRES {
            if rest.area().abs() < CLEANUP_FLOOR_MM2 {
                break;
            }
            let Some((q, clear)) = rest.max_inscribed_point() else { break };
            // No legal place for the cutter's centre over this remnant: a corner or a passage, and
            // the row names it as the cutter's own limit instead of grazing the wall for it.
            if !allowed.contains(q) {
                break;
            }
            // Keep all four corners of the centre square strictly inside `allowed`:
            // corner distance is `half * sqrt(2) <= 0.71 * clear_allowed < clear_allowed`.
            let clear_allowed = allowed.clearance(q);
            let half = CENTRE_LOOP_MM.min(clear_allowed * 0.5);
            if half < 1e-3 {
                break;
            }
            // The pass itself: a loop a fraction of the cutter wide at the deepest point, so the
            // disc really sweeps the remnant (the post writes it as the small circle it is).
            let dot = Region::rect(Bounds::new(
                P2::new(q.x - half, q.y - half),
                P2::new(q.x + half, q.y + half),
            ));
            // One disc at `q` covers every remnant point within the cutter's radius of it; a lobe
            // narrower than the diameter is one disc, a wider patch needs the stage's next ring.
            let cover = dot.inflate(tool_r);
            let Ok(next) = rest.difference(&cover) else { break };
            out.push(dot);
            rest = next;
            // **A stroke marches; a patch hands back to the rings.** Where the remnant is a strip
            // thinner than the cutter — the middle of a lobe, the band a collapsed offset skipped —
            // the deepest point moves along it, so the next centre is the next place down the line,
            // and the link between the two cuts at depth (they are one stroke, not two dwells).
            // Where the remnant is wider than the cutter the deepest point stays put and marching
            // from it would file a row of dots across ground whole rings take better: stop here and
            // let the next stage's offsets have it.
            if clear >= tool_r {
                // The corner is wider than the cutter: cutting the disc's own loop would leave a
                // ring round it, which the next stage's offsets take. Hand the rest back instead of
                // spinning on a centre that cannot cover it.
                break;
            }
        }
        // **Progress or stop.** Neither a ring stage nor a stroke leaves the next stage the same
        // ground it was handed; if it did, another stage would repeat it forever.
        if rest.area().abs() >= began - CLEANUP_FLOOR_MM2 * 0.5 {
            break;
        }
        cur = rest;
    }
    out
}

/// Stages of cleanup a pocket may add after its own rings.
const CLEANUP_STAGES: usize = 4;

/// Centre passes a single stage may place after its rings.
///
/// A stroke steps the cutter's own diameter at a time, so a long remnant takes several: a 20 mm
/// strip under a Ø1 cutter is ten passes. The cap bounds the work on a pathological region rather
/// than the ordinary one — the next stage's rings take whatever is left after it.
const CLEANUP_CENTRES: usize = 24;

/// Half the side of the loop a centre pass walks, mm: a witness of a loop, so the disc sweeps the
/// remnant instead of plunging and dwelling.
const CENTRE_LOOP_MM: f64 = 0.05;

/// Leftover smaller than this is not a column worth a pass, mm².
const CLEANUP_FLOOR_MM2: f64 = 0.02;

pub(super) fn open_boundary(
    region: &Region,
    edges: &[(P2, P2)],
    tool_r: f64,
) -> (Option<Region>, Option<(P2, P2)>) {
    // If open boundary segments are specified (open-sided pocket / shelf), extend the clearing
    // region strictly along each open edge's outward normal by `tool_r + 0.50 mm` so the cutter
    // clears cleanly past the open edge without leaving corner ears or touching closed side walls,
    // and compute an open-air descent point outside the open edge.
    let (extended_region, open_air_entry): (Option<Region>, Option<(P2, P2)>) = if edges.is_empty()
    {
        (None, None)
    } else {
        let mut ext_reg = region.clone();
        let mut air_pt: Option<(P2, P2)> = None;
        let ext_dist = tool_r + 0.50;
        for &(a, b) in edges {
            let dx = b.x - a.x;
            let dy = b.y - a.y;
            let len = dx.hypot(dy);
            if len <= 1e-6 {
                continue;
            }
            let n1 = P2::new(-dy / len, dx / len);
            let n2 = P2::new(dy / len, -dx / len);
            let mid = P2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
            let probe = P2::new(mid.x + n1.x * 0.05, mid.y + n1.y * 0.05);
            let outward = if !region.contains(probe) { n1 } else { n2 };
            // Extend strictly along `outward` (zero sideways overhang past closed side walls),
            // and pull slightly inward (`0.05 mm`) on the seam so Clipper unions cleanly.
            let a_in = P2::new(a.x - outward.x * 0.05, a.y - outward.y * 0.05);
            let b_in = P2::new(b.x - outward.x * 0.05, b.y - outward.y * 0.05);
            let a_out = P2::new(a.x + outward.x * ext_dist, a.y + outward.y * ext_dist);
            let b_out = P2::new(b.x + outward.x * ext_dist, b.y + outward.y * ext_dist);
            let pad = Region::new(vec![vec![a_in, b_in, b_out, a_out]]);
            if let Ok(merged) = ext_reg.union(&pad) {
                ext_reg = merged;
            }
            if air_pt.is_none() {
                let descend = P2::new(
                    mid.x + outward.x * (tool_r + 0.35),
                    mid.y + outward.y * (tool_r + 0.35),
                );
                let lead_in = P2::new(mid.x + outward.x * 0.35, mid.y + outward.y * 0.35);
                air_pt = Some((descend, lead_in));
            }
        }
        (Some(ext_reg), air_pt)
    };
    let air = open_air_entry.filter(|(_, p)| {
        extended_region
            .as_ref()
            .is_some_and(|r| r.cutter_offset(-tool_r).contains(*p))
    });
    (extended_region, air)
}

pub fn plan(req: &PocketRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    let settings = req.settings;
    check(&req.id, tool, &settings, req.depth, req.reach)?;
    if req.radial_stock < 0.0 {
        return Err(Error::config(format!(
            "{}: radial_stock must not be negative",
            req.id
        )));
    }
    if req.region.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the pocket region is empty",
            req.id
        )));
    }

    let tool_r = tool.radius();
    let stepover = settings.effective_stepover(tool);

    let (extended_region, open_air_entry) =
        open_boundary(req.region, &req.open_edges, tool_r + req.radial_stock);
    let work_region = extended_region.as_ref().unwrap_or(req.region);

    // Where the cutter centre may travel: the pocket eroded by the cutter radius (plus
    // stock, if the wall is being left for a finishing pass).
    let delta = -(tool_r + req.radial_stock);
    let allowed = work_region.cutter_offset(delta);
    if allowed.is_empty() {
        return Err(Error::geometry(format!(
            "{}: a {} mm cutter does not fit in this pocket",
            req.id, tool.diameter
        )));
    }

    let offsets = if req.raster || req.cleared_floor.is_some() {
        vec![tool_r + req.radial_stock]
    } else {
        ring_offsets(work_region, tool_r, req.radial_stock, stepover)
    };
    if offsets.is_empty() {
        return Err(Error::geometry(format!(
            "{}: no cutting rings were generated",
            req.id
        )));
    }

    // The first ring normally is exactly the already checked cutter offset.
    let main_rings = if let Some((_, rest)) = offsets.split_first().filter(|(first, _)| (-**first).to_bits() == delta.to_bits()) {
        let mut rings = vec![allowed.clone()];
        rings.extend(inflate_offsets(work_region, rest));
        rings
    } else {
        inflate_offsets(work_region, &offsets)
    };
    // **What the rings themselves miss, cut by a second pass inside it.**
    //
    // A run of concentric offsets covers a region only while the offsets keep the same shape. Where
    // the region necks down — a lobe a few millimetres wide, an ear off a bigger pocket — the offset
    // whose ring would have crossed the middle can already have collapsed, and the levels either
    // side of it sweep their own bands and leave a column between them. That column stands at the
    // level's whole depth: it is the spire the operator takes off the machine. A narrower step does
    // not cure it, because the ring that vanished vanishes at every step.
    //
    // So the rings' own sweep is computed from the region (the boundary of `ring_i` advanced by the
    // cutter's radius, on both sides), and **only what those rings did not sweep** is planned
    // again — with the same cutter and the same step. Repeating that until the leftover is smaller
    // than the map at the floor, or no disc of this cutter can stand in it, guarantees the *path*,
    // not just its spacing. Whatever survives is material the cutter's own geometry cannot enter,
    // and `cam_coverage` names it with its width, its depth and the tool that would.
    //
    // The first stage starts from the leftover and not from the region: planting the ring set and
    // then planning the same ring set again over the same ground posts the whole pocket twice, for
    // 400 - 397.9 = 2.2 mm² of actual leftover on a plain 20 x 20 square mouth (measured), which is
    // the squared-off corner a flat cutter cannot reach anyway.
    //
    // Keep `cleanup` separate from `main_rings` so `RingOrder::InsideOut` only reverses the main
    // concentric rings and NEVER runs residual cusp dots ahead of the main rings into solid stock.
    let first = swept_bands(&main_rings, tool_r);
    let leftover = first.as_ref().and_then(|swept| work_region.difference(swept).ok()).unwrap_or_else(Region::empty);
    let cleanup = if req.raster {
        Vec::new()
    } else {
        // Keep unswept corners where the smaller cutter can reach them.
        let remaining = match &req.cleared_floor {
            Some(open) => leftover.difference(open)?,
            None => leftover,
        };
        cleanup_rings(&remaining, &allowed, tool_r, req.radial_stock, stepover)
    };
    if main_rings.is_empty() && cleanup.is_empty() {
        return Err(Error::geometry(format!(
            "{}: every cutting ring turned out empty",
            req.id
        )));
    }

    // For open-sided pockets, cutting outside-in after descending in open air lets the cutter
    // walk directly in from the open stock edge without plunging or helically entering solid metal.
    let mut main_order: Vec<usize> = (0..main_rings.len()).collect();
    if req.order == RingOrder::InsideOut && open_air_entry.is_none() {
        main_order.reverse();
    }

    // **The point the caller asked to enter at**, as a region one cutter wide: `entry::plan` reads
    // the point it descends at from the region's own widest point, so a caller that knows the
    // floor beside the leftover is the only open ground hands that point in as a small region and
    // gets it back unchanged. Everything after — the fit, the clearance, the refusal — is the same
    // machinery, so a point the cutter cannot use is still refused rather than moved.
    let entry_region = req.entry_at.map(|p| {
        let r = tool_r.max(0.05);
        Region::rect(Bounds::new(P2::new(p.x - r, p.y - r), P2::new(p.x + r, p.y + r)))
    });

    // Start stepping from the actual highest remaining stock surface over this region (`req.reach.surface`),
    // rather than cutting air from Z = 0.0 down to an already-cleared shelf or face skim.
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
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(req.arcs && !req.raster);
    b.retract()?;

    let mut plan: Option<EntryPlan> = None;
    let mut loop_ramp_entry = req.cleared_floor.is_some() && req.entry == EntryMode::Auto;
    let mut cut_to = start_z;
    let mut report = DirectionReport::new(&req.policy);

    let hop = HopEntry::new(req.entry, &req.material);
    let feed_slot = super::engagement_feed_for(&settings, 1.0, &req.material);
    let feed_step = super::engagement_feed_for(
        &settings,
        (stepover / tool.diameter.max(1e-6)).clamp(0.05, 1.0),
        &req.material,
    );
    let feed_step = if req.cap_ring_feed { feed_step.min(settings.feed) } else { feed_step };
    // Cap stay-down link distance between post-ring cleanup passes so adjacent cusp strokes along
    // a narrow strip stay smooth at depth, while long jumps across a cleared bowl retract instead
    // of dragging the cutter across the floor.
    let max_cleanup_stay_down = (3.0 * tool.diameter).max(3.0 * stepover);

    // Only a repeated, identical set of rings proves the previous floor.
    // Erode the actual swept bands, not just the nominal pocket outline.
    // A radiused cutter can leave scallops above the 0.5 mm link height.
    // A bull nose with no specified radius also reports zero corner radius.
    let flat_floor = tool.is_flat() && tool.corner_radius.unwrap_or(0.0) == 0.0;
    let skim = if flat_floor && levels.len() > 1 && req.level_regions.is_empty() && open_air_entry.is_none() {
        // Include fitting and posting roundoff. Offset failure means retract.
        first.as_ref().and_then(|swept| swept.try_inflate(-tool_r - 0.005).ok())
    } else {
        None
    };
    for z in &levels {
        // Optional per-Z-level stock-aware region override: skip completely cleared Z levels or
        // clear only the remaining uncut sub-region so deeper pockets do not cut air over
        // already-cleared shallower shelves.
        if let Some((_, lreg)) = req.level_regions.iter().find(|(lz, _)| (*lz - *z).abs() < 1e-4) {
            if lreg.is_empty() {
                cut_to = *z;
                continue;
            }
            let l_allowed = lreg.inflate(-(tool_r + req.radial_stock));
            if !l_allowed.is_empty() {
                let l_offsets = ring_offsets(lreg, tool_r, req.radial_stock, stepover);
                let l_main_rings = inflate_offsets(lreg, &l_offsets);
                let l_first = swept_bands(&l_main_rings, tool_r);
                let l_leftover = l_first
                    .as_ref()
                    .and_then(|swept| lreg.difference(swept).ok())
                    .unwrap_or_else(Region::empty);
                let l_cleanup = cleanup_rings(&l_leftover, &l_allowed, tool_r, req.radial_stock, stepover);
                if !l_main_rings.is_empty() || !l_cleanup.is_empty() {
                    let mut l_main_order: Vec<usize> = (0..l_main_rings.len()).collect();
                    if req.order == RingOrder::InsideOut {
                        l_main_order.reverse();
                    }
                    let l_first_ring = l_main_order
                        .first()
                        .and_then(|i| l_main_rings.get(*i))
                        .or_else(|| l_cleanup.first());
                    let l_first_start = l_first_ring
                        .and_then(|ring| ring.loops().first())
                        .and_then(|l| l.first().copied());
                    if let Ok(ep) = entry::plan(&EntryRequest {
                        region: lreg,
                        allowed: &l_allowed,
                        tool_radius: tool_r,
                        stepdown: settings.stepdown.min((cut_to - *z).max(1e-3)),
                        ramp_angle_deg: req.ramp_angle_deg,
                        mode: req.entry,
                        allow_plunge: hop.allow_plunge,
                        towards: l_first_start,
                    }) {
                        let links_first = l_first_ring.is_some_and(|ring| {
                            ring.loops().iter().any(|lp| {
                                lp.iter().any(|&v| {
                                    link_inside(&l_allowed, ep.point, v)
                                })
                            })
                        });
                        if links_first || !matches!(ep.mode, EntryMode::Plunge | EntryMode::Auto) {
                            b.reenter(ep.arrival(), cut_to)?;
                            match ep.mode {
                                EntryMode::Helix => entry::helix(&mut b, &ep, cut_to, *z)?,
                                EntryMode::Ramp => entry::ramp(&mut b, &ep, cut_to, *z)?,
                                EntryMode::Plunge | EntryMode::Auto => {
                                    b.feed_to(P3::at(ep.point, *z), settings.plunge)?;
                                }
                            }
                        }
                    }
                    for (pos, &ri) in l_main_order.iter().enumerate() {
                        if let Some(ring) = l_main_rings.get(ri) {
                            let ring_is_opening = pos == 0;
                            cut_loops(
                                &mut b,
                                &l_allowed,
                                ring,
                                cut_to,
                                *z,
                                hop,
                                req.ramp_angle_deg,
                                &req.policy,
                                req.corner_min_feed,
                                &mut report,
                                lreg,
                                tool_r,
                                ring_is_opening,
                                feed_slot,
                                feed_step,
                                f64::INFINITY,
                            )?;
                        }
                    }
                    cut_cleanup_rings(
                        &mut b,
                        &l_allowed,
                        &l_cleanup,
                        cut_to,
                        *z,
                        hop,
                        req.ramp_angle_deg,
                        &req.policy,
                        req.corner_min_feed,
                        &mut report,
                        lreg,
                        tool_r,
                        l_main_rings.is_empty(),
                        feed_slot,
                        feed_step,
                        max_cleanup_stay_down,
                    )?;
                    b.set_feed(None);
                    cut_to = *z;
                    continue;
                }
            }
        }

        let first_ring = main_order
            .first()
            .and_then(|i| main_rings.get(*i))
            .or_else(|| cleanup.first());

        if let Some((air_pt, lead_in)) = open_air_entry {
            b.reenter(air_pt, cut_to)?;
            b.feed_to(P3::at(air_pt, *z), settings.plunge)?;
            if allowed.contains(lead_in) {
                b.feed(P3::at(lead_in, *z))?;
            }
        } else if !loop_ramp_entry {
            if plan.is_none() {
                // Aim a ramp at the first ring that will actually be cut.
                let first_ring_start = first_ring
                    .and_then(|ring| ring.loops().first())
                    .and_then(|l| l.first().copied());
                match entry::plan(&EntryRequest {
                    region: entry_region.as_ref().unwrap_or(work_region),
                    allowed: &allowed,
                    tool_radius: tool_r,
                    stepdown: settings.stepdown.min(start_z - req.depth),
                    ramp_angle_deg: req.ramp_angle_deg,
                    mode: req.entry,
                    allow_plunge: hop.allow_plunge,
                    towards: first_ring_start,
                }) {
                    Ok(ep) => plan = Some(ep),
                    // Narrow/crescent regions (e.g. rest-machining corner remnants) may be too tight
                    // for a helix or straight ramp even though valid clearing loops exist: fall back
                    // to ramping directly along each closed ring loop instead of refusing entry.
                    Err(_) if matches!(req.entry, EntryMode::Auto | EntryMode::Ramp) && first_ring.is_some() => {
                        loop_ramp_entry = true;
                    }
                    Err(e) => return Err(e),
                }
            }
            if let Some(entry_plan) = plan {
                // On multi-lobe rest pockets where `entry_at` sits over open floor that cannot
                // link directly inside `allowed` to any loop of the first ring, plunging there
                // only stabs empty air before `cut_loop` retracts and hops away — skip that
                // wasted dummy plunge and let `cut_loop` reenter directly over each lobe.
                let skip_dummy_entry = req.entry_at.is_some()
                    && matches!(entry_plan.mode, EntryMode::Plunge | EntryMode::Auto)
                    && !first_ring.is_some_and(|ring| {
                        ring.loops().iter().any(|lp| {
                            lp.iter().any(|&v| {
                                link_inside(&allowed, entry_plan.point, v)
                            })
                        })
                    });
                if !skip_dummy_entry {
                    // Return to the column the previous level cleared, then enter.
                    let arrival = entry_plan.arrival();
                    if let Some(p) = b.position().filter(|p| {
                        (p.z - cut_to).abs() <= 1e-6
                        && p.xy().dist(arrival) > 1e-6
                        && skim.as_ref().is_some_and(|cleared| skim_inside(&allowed, cleared, p.xy(), arrival))
                    }) {
                        let height = (cut_to + 0.5).min(settings.safe_z);
                        b.feed(P3::at(p.xy(), height))?;
                        b.feed(P3::at(arrival, height))?;
                        b.air_reenter_to(P3::at(arrival, cut_to))?;
                    } else {
                        b.reenter(arrival, cut_to)?;
                    }
                    match entry_plan.mode {
                        EntryMode::Helix => entry::helix(&mut b, &entry_plan, cut_to, *z)?,
                        EntryMode::Ramp => entry::ramp(&mut b, &entry_plan, cut_to, *z)?,
                        EntryMode::Plunge | EntryMode::Auto => {
                            b.feed_to(P3::at(entry_plan.point, *z), settings.plunge)?;
                        }
                    }
                }
            }
        }

        for (pos, &ri) in main_order.iter().enumerate() {
            if let Some(ring) = main_rings.get(ri) {
                // An exterior entry proves only the approach is clear. The
                // first ring can still slot at full width along closed walls.
                let ring_is_opening = pos == 0;
                cut_loops(
                    &mut b,
                    &allowed,
                    ring,
                    cut_to,
                    *z,
                    hop,
                    req.ramp_angle_deg,
                    &req.policy,
                    req.corner_min_feed,
                    &mut report,
                    work_region,
                    tool_r,
                    ring_is_opening,
                    feed_slot,
                    feed_step,
                    f64::INFINITY,
                )?;
            }
        }
        if req.raster {
            b.set_feed(Some(feed_step.min(settings.feed)));
            raster_interior(&mut b, &allowed, *z, stepover.min(tool_r))?;
        }
        cut_cleanup_rings(
            &mut b,
            &allowed,
            &cleanup,
            cut_to,
            *z,
            hop,
            req.ramp_angle_deg,
            &req.policy,
            req.corner_min_feed,
            &mut report,
            work_region,
            tool_r,
            main_rings.is_empty(),
            feed_slot,
            feed_step,
            max_cleanup_stay_down,
        )?;
        b.set_feed(None);
        cut_to = *z;
    }

    b.retract()?;
    b.validate()?;
    Ok(finish_with(
        &req.id,
        OpType::Pocket,
        tool,
        settings,
        b.into_segments(),
        Some(report),
    ))
}

/// Cut every loop of one ring, nearest first, linking at depth where that is safe.
///
/// Each loop is walked the way the policy wants it — the material of a pocket lies outside its
/// rings, and of an island inside one, so the two kinds of loop are walked the opposite way round
/// and both come out climb.
/// Cut post-ring cleanup passes (narrow-lobe sub-rings and cusp centre dots) in nearest-neighbour
/// order from the cutter's current position, always after the main concentric rings have cleared
/// the pocket at this Z level.
#[allow(clippy::too_many_arguments)]
fn cut_cleanup_rings(
    b: &mut PathBuilder,
    allowed: &Region,
    cleanup: &[Region],
    cut_to: f64,
    z: f64,
    hop: HopEntry,
    ramp_angle_deg: f64,
    policy: &DirectionPolicy,
    minimum: Option<f64>,
    report: &mut DirectionReport,
    region: &Region,
    tool_r: f64,
    first_is_opening: bool,
    feed_slot: f64,
    feed_step: f64,
    max_stay_down: f64,
) -> Result<()> {
    let mut used = vec![false; cleanup.len()];
    for step in 0..cleanup.len() {
        let next_idx = if let Some(at) = b.xy() {
            let mut best: Option<(usize, f64)> = None;
            for (i, ring) in cleanup.iter().enumerate() {
                if used[i] {
                    continue;
                }
                let d = ring
                    .loops()
                    .iter()
                    .flat_map(|lp| lp.iter())
                    .map(|&v| at.dist(v))
                    .fold(f64::INFINITY, f64::min);
                if best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((i, d));
                }
            }
            best.map(|(i, _)| i)
        } else {
            used.iter().position(|&u| !u)
        };
        let Some(idx) = next_idx else {
            break;
        };
        used[idx] = true;
        let Some(ring) = cleanup.get(idx) else {
            continue;
        };
        cut_loops(
            b,
            allowed,
            ring,
            cut_to,
            z,
            hop,
            ramp_angle_deg,
            policy,
            minimum,
            report,
            region,
            tool_r,
            first_is_opening && step == 0,
            feed_slot,
            feed_step,
            max_stay_down,
        )?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn cut_loops(
    b: &mut PathBuilder,
    allowed: &Region,
    ring: &Region,
    cut_to: f64,
    z: f64,
    hop: HopEntry,
    ramp_angle_deg: f64,
    policy: &DirectionPolicy,
    minimum: Option<f64>,
    report: &mut DirectionReport,
    region: &Region,
    tool_r: f64,
    ring_is_opening: bool,
    feed_slot: f64,
    feed_step: f64,
    max_stay_down: f64,
) -> Result<()> {
    let loops = ring.loops();
    let starts: Vec<P2> = loops
        .iter()
        .map(|l| l.first().copied().unwrap_or(P2::ORIGIN))
        .collect();
    for i in nearest_neighbour_order(b.xy(), &starts) {
        let Some(loop_pts) = loops.get(i) else {
            continue;
        };
        // The ring is the area being removed, so a loop at even depth has removable material
        // inside it and the workpiece outside; a loop at odd depth encircles an island that is
        // being kept, so the workpiece is inside it.
        let depth = ring.depths().get(i).copied().unwrap_or(0);
        let material_inside = depth % 2 == 1;
        let loop_pts = policy.orient(loop_pts, material_inside);
        let counter_clockwise = crate::geom::polygon_signed_area(&loop_pts) > 0.0;
        let sense = policy.sense_of(material_inside, counter_clockwise);
        let mm = loop_length(&loop_pts);
        report.pass(sense, mm);
        let slotting = if let Some((from, to)) = both_sides_span(&loop_pts, &|p| !region.contains(p), tool_r) {
            report.force(
                report.passes,
                from,
                to,
                format!(
                    "the pocket is only wide enough for material within one {:.2} mm cutter radius on \
                     either side of this ring, so it cuts two walls and only one of them can be climb",
                    tool_r
                ),
            );
            true
        } else {
            ring_is_opening
        };
        b.set_feed(Some(if slotting { feed_slot } else { feed_step }));
        cut_loop(
            b,
            allowed,
            &loop_pts,
            cut_to,
            z,
            hop,
            ramp_angle_deg,
            max_stay_down,
            minimum
                .filter(|_| !b.settings().pin_feed)
                .map(|m| (material_inside == counter_clockwise, tool_r, m)),
        )?;
        b.set_feed(None);
    }
    Ok(())
}

fn skim_inside(allowed: &Region, cleared: &Region, a: P2, b: P2) -> bool {
    allowed.segment_inside(a, b, 0.1) && cleared.segment_inside(a, b, 0.1)
}

#[derive(Clone, Copy)]
struct HopEntry {
    pinned_plunge: bool,
    allow_plunge: bool,
}

impl HopEntry {
    fn new(entry: EntryMode, material: &str) -> Self {
        Self { pinned_plunge: entry == EntryMode::Plunge, allow_plunge: allows_plunge(material) }
    }
}

fn fits_loop_ramp(points: &[P2], drop: f64, angle: f64) -> bool {
    let perimeter: f64 = points.iter().zip(points.iter().skip(1)).map(|(a, b)| a.dist(*b)).sum();
    // ramp_with_schedule caps the descent at twenty laps.
    drop > 1e-6 && perimeter * 20.0 * angle.clamp(0.5, 45.0).to_radians().tan() >= drop
}

/// True when the interior of the link segment `a → b` stays inside `allowed`.
///
/// Both endpoints are already legal cutter positions (the current tool position and a vertex of a
/// ring derived from `allowed`), so trimming a micron off each end prevents boundary ray-casting
/// noise on `rings[0]` from forcing an unnecessary retract.
fn link_inside(allowed: &Region, a: P2, b: P2) -> bool {
    let d = a.dist(b);
    if d <= 2e-3 {
        return allowed.contains(a.lerp(b, 0.5));
    }
    let eps = (1e-3 / d).min(0.25);
    allowed.segment_inside(a.lerp(b, eps), a.lerp(b, 1.0 - eps), 0.1)
}

/// Descend smoothly around a closed polyline `closed` (where `closed.first() == closed.last()`)
/// from `z_from` to `z_to` at `ramp_angle_deg`, then finish one flat pass so no ramp wedge
/// remains. Used when hopping to a disconnected lobe in a material that cannot be plunged.
pub(crate) fn ramp_into_closed_loop(
    b: &mut PathBuilder,
    closed: &[P2],
    z_from: f64,
    z_to: f64,
    ramp_angle_deg: f64,
) -> Result<()> {
    // Both adaptive re-entry paths share the pocket's twenty-lap limit.
    // Do not let the scheduler shorten a required ramp or replace it with a plunge.
    if ramp_angle_deg < 0.5 || !fits_loop_ramp(closed, z_from - z_to, ramp_angle_deg) {
        return Err(Error::geometry(format!(
            "adaptive hop cannot ramp {:.3} mm at {ramp_angle_deg} degrees in 20 laps. Reduce the stepdown",
            z_from - z_to
        )));
    }
    ramp_with_schedule(b, closed, z_from, z_to, ramp_angle_deg, None)
}

/// Cut the sloping laps and then exactly the distance left above the floor.
/// Fit arcs separately in each constant-feed, constant-Z span.
fn scheduled_lap(
    b: &mut PathBuilder,
    closed: &[P2],
    schedule: &super::corner::Schedule,
    z_from: f64,
    z_to: f64,
    ramp: f64,
) -> Result<()> {
    let walk = crate::geom::Walk::new(closed.to_vec(), true);
    let total = walk.total_length();
    let base = b.active_feed();
    let mut start = 0.0;
    for _ in 0..20 {
        if start >= ramp - 1e-8 {
            break;
        }
        let end = (start + total).min(ramp);
        for (lo, hi, f) in schedule.spans(start, end, base) {
            b.set_feed(Some(f));
            let height = |s| z_from + (z_to - z_from) * (s / ramp);
            super::contour::emit_knots(b, &walk, &[(lo, height(lo)), (hi, height(hi))])?;
        }
        start = end;
    }
    for (lo, hi, f) in schedule.spans(ramp, ramp + total, base) {
        b.set_feed(Some(f));
        if let Some(pts) = walk.sub(lo, hi) {
            b.feed_polyline(&pts, z_to)?;
        }
    }
    b.set_feed(Some(base));
    Ok(())
}

fn ramp_with_schedule(
    b: &mut PathBuilder,
    closed: &[P2],
    z_from: f64,
    z_to: f64,
    ramp_angle_deg: f64,
    schedule: Option<&super::corner::Schedule>,
) -> Result<()> {
    let Some(&start) = closed.first() else {
        return Ok(());
    };
    let dz = (z_from - z_to).max(0.0);
    let perim: f64 = closed
        .windows(2)
        .filter_map(|w| match w {
            [a, c] => Some(a.dist(*c)),
            _ => None,
        })
        .sum();
    if dz <= 1e-6 || perim <= 1e-6 {
        b.feed_to(P3::at(start, z_to), b.settings().plunge)?;
        return b.feed_polyline(closed, z_to);
    }
    let angle = ramp_angle_deg.clamp(0.5, 45.0).to_radians();
    let wanted_len = (dz / angle.tan()).max(0.05);
    let laps = (wanted_len / perim).ceil().clamp(1.0, 20.0);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n_laps = laps as usize;
    let total_ramp_dist = if n_laps == 1 { wanted_len.min(perim) } else { perim * laps };
    if let Some(schedule) = schedule {
        return scheduled_lap(b, closed, schedule, z_from, z_to, total_ramp_dist);
    }
    let mut travelled = 0.0_f64;

    for _ in 0..n_laps {
        for w in closed.windows(2) {
            let [a, c] = w else {
                continue;
            };
            let a = *a;
            let c = *c;
            let seg_len = a.dist(c);
            if seg_len <= 1e-9 {
                continue;
            }
            if travelled >= total_ramp_dist - 1e-9 {
                b.feed(P3::at(c, z_to))?;
                travelled += seg_len;
                continue;
            }
            let remaining = total_ramp_dist - travelled;
            if remaining < seg_len - 1e-9 {
                let frac = (remaining / seg_len).clamp(0.0, 1.0);
                let mid = a.lerp(c, frac);
                b.feed(P3::at(mid, z_to))?;
                b.feed(P3::at(c, z_to))?;
            } else {
                let next_t = ((travelled + seg_len) / total_ramp_dist).clamp(0.0, 1.0);
                let z_next = z_from + (z_to - z_from) * next_t;
                b.feed(P3::at(c, z_next))?;
            }
            travelled += seg_len;
        }
    }
    // Flatten the ramp zone at full depth `z_to`.
    if n_laps == 1 && total_ramp_dist < perim - 1e-6 {
        let mut clean = 0.0_f64;
        for w in closed.windows(2) {
            let [a, c] = w else {
                continue;
            };
            let a = *a;
            let c = *c;
            let seg_len = a.dist(c);
            if seg_len <= 1e-9 {
                continue;
            }
            if clean + seg_len >= total_ramp_dist {
                let frac = ((total_ramp_dist - clean) / seg_len).clamp(0.0, 1.0);
                b.feed(P3::at(a.lerp(c, frac), z_to))?;
                break;
            }
            b.feed(P3::at(c, z_to))?;
            clean += seg_len;
        }
    } else {
        b.feed_polyline(closed, z_to)?;
    }
    Ok(())
}

/// One closed pass at constant `z`.
///
/// Rotates the closed loop to start at the nearest vertex directly reachable from the cutter's
/// current position inside `allowed`, avoiding unnecessary retracts across islands when stepping
/// between concentric rings. A link move that stays inside `allowed` is fed at depth (it is
/// already-cleared material); anything else lifts to `safe_z`. Never a rapid at depth.
#[allow(clippy::too_many_arguments)]
fn cut_loop(
    b: &mut PathBuilder,
    allowed: &Region,
    pts: &[P2],
    cut_to: f64,
    z: f64,
    hop: HopEntry,
    ramp_angle_deg: f64,
    max_stay_down: f64,
    corner: Option<(bool, f64, f64)>,
) -> Result<()> {
    if pts.len() < 3 {
        return Ok(());
    }
    let start_idx = if let Some(at) = b.xy() {
        let mut best_direct: Option<(usize, f64)> = None;
        let mut best_any: (usize, f64) = (0, f64::INFINITY);
        for (i, &v) in pts.iter().enumerate() {
            let d = at.dist(v);
            if d < best_any.1 {
                best_any = (i, d);
            }
            if best_direct.is_none_or(|(_, bd)| d < bd)
                && d <= max_stay_down
                && link_inside(allowed, at, v)
            {
                best_direct = Some((i, d));
            }
        }
        best_direct.map_or(best_any.0, |(i, _)| i)
    } else {
        0
    };
    let Some(&start) = pts.get(start_idx) else {
        return Ok(());
    };
    let mut closed: Vec<P2> = Vec::with_capacity(pts.len() + 1);
    if let Some(tail) = pts.get(start_idx..) {
        closed.extend_from_slice(tail);
    }
    if let Some(head) = pts.get(..start_idx) {
        closed.extend_from_slice(head);
    }
    closed.push(start);

    // A return to the same XY on a deeper wall lap still needs a ramp.
    let mut hopped = false;
    match b.xy() {
        _ if b.position().is_some_and(|p| p.z > z + 1e-6) => hopped = true,
        Some(at) if at.dist(start) <= 1e-6 => {}
        Some(at) => {
            if at.dist(start) <= max_stay_down && link_inside(allowed, at, start) {
                b.feed(P3::at(start, z))?;
            } else {
                hopped = true;
            }
        }
        None => hopped = true,
    }
    let base = b.active_feed();
    let schedule = corner
        .map(|(left, r, min)| super::corner::Schedule::new(&closed, left, r, base, Some(min)))
        .filter(super::corner::Schedule::active);
    if hopped {
        // A short change of seam on successive laps can stay on the
        // previous plane. Feed through the inset and start the next ramp
        // there, even when the new start is the same point.
        if let Some(at) = b.position().filter(|p| (p.z - cut_to).abs() <= 1e-6) {
            if at.xy().dist(start) <= max_stay_down.min(0.25)
                && link_inside(allowed, at.xy(), start)
            {
                b.feed(P3::at(start, cut_to))?;
            }
        }
        b.reenter(start, cut_to)?;
        if !hop.pinned_plunge && cut_to > z + 1e-6 {
            if fits_loop_ramp(&closed, cut_to - z, ramp_angle_deg) {
                return ramp_with_schedule(b, &closed, cut_to, z, ramp_angle_deg, schedule.as_ref());
            }
            if !hop.allow_plunge {
                return Err(Error::geometry(format!(
                    "pocket hop at ({:.3}, {:.3}) cannot ramp {:.3} mm in 20 laps and the material forbids automatic plunging. Reduce the stepdown",
                    start.x, start.y, cut_to - z
                )));
            }
        }
        b.plunge_to(z)?;
    }
    if let Some(schedule) = schedule {
        return scheduled_lap(b, &closed, &schedule, z, z, 0.0);
    }
    b.feed_polyline(&closed, z)?;
    Ok(())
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

    /// A request that plunges instead of ramping, so the emitted path is only the rings
    /// and each ring can be identified by its closed loop.
    fn plunging<'a>(tool: &'a Tool, region: &'a Region, depth: f64) -> PocketRequest<'a> {
        let mut req = PocketRequest::new("p1", tool, Settings::default(), region, depth);
        req.entry = EntryMode::Plunge;
        req
    }

    /// Half-widths of the square rings cut at `z`.
    ///
    /// Every ring is a square centred on the origin, so its four corners lie on
    /// `|x| == |y|`; collecting those corner coordinates gives the ring radii directly,
    /// without having to guess where one ring stops and the next starts. The entry point at
    /// the origin is excluded because it is not a ring.
    fn loop_half_widths(op: &Operation, z: f64) -> Vec<f64> {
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
        out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        out
    }

    #[test]
    fn wave11_open_edge_first_ring_uses_slot_feed_on_closed_walls() {
        let tool = six_mm_flat();
        let area = square(30.);
        let mut req = PocketRequest::new("edge", &tool, Settings::default(), &area, -1.);
        req.open_edges.push((P2::new(-15., -15.), P2::new(15., -15.)));
        req.arcs = false;
        let op = plan(&req).unwrap();
        assert!(op.segments.iter().find(|s| s.to()[2] < 0.).unwrap().to()[1] < -18.);
        // The far side of the first ring is 15 - 3 = 12 mm from centre.
        let far: Vec<_> = op.segments.windows(2).filter(|w| {
            w[0].to()[1] == 12. && w[1].to()[1] == 12. && w[0].to()[0] != w[1].to()[0]
        }).collect();
        assert!(!far.is_empty());
        assert!(far.iter().all(|w| matches!(w[1], Segment::Feed { feed, .. } if feed == 560.)));
        assert!(op.segments.iter().any(|s| matches!(s, Segment::Feed { feed, to, .. }
            if *feed > 560. && to[2] == -1. && to[1].abs() < 11. && to[0].abs() < 11.)));
    }

    #[test]
    fn wave11_wall_only_avoids_the_open_floor() {
        let tool = six_mm_flat();
        let area = square(48.);
        let mut req = PocketRequest::new("finish", &tool, Settings::default(), &area, -1.);
        let full = plan(&req).unwrap();
        req.cleared_floor = Some(square(47.));
        let wall = plan(&req).unwrap();
        assert!(wall.segments.len() * 2 < full.segments.len());
        assert!(wall
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .all(|s| s.to()[0].abs().max(s.to()[1].abs()) > 20.));
    }

    #[test]
    fn a_plain_square_pocket_is_posted_once_per_level() {
        // **The cleanup pass starts from what the rings left, not from the mouth again.** Measured
        // on a 20 mm square mouth cut by a Ø3.175 at a 1.27 mm step: the seven rings' own swept bands
        // cover 397.89 mm² of the 400 mm² mouth, leaving 2.18 mm² in the four squared corners a flat
        // cutter cannot enter. Planting those rings and then planning them *again* over the whole
        // region posted the pocket twice: on the pinned region program that was +156 motion lines and
        // +2 013 bytes per mouth, and on the pinned E13g job +798 573 bytes, all of it re-cutting
        // ground the first pass had already swept (t_b4be9a31).
        let tool = Tool::new("T1", ToolType::Flat, 3.175);
        let r = tool.radius();
        let region = square(20.0);
        let stepover = 1.27;
        let offsets = ring_offsets(&region, r, 0.0, stepover);
        let planted: Vec<Region> = offsets.iter().map(|d| region.inflate(-*d)).filter(|q| !q.is_empty()).collect();
        let swept = swept_bands(&planted, r).expect("the rings' own sweep");
        let leftover = region.difference(&swept).expect("what the rings left");
        // The mouth is swept bar the corner fillets a flat cutter cannot square.
        assert!(swept.area() > 0.985 * region.area(), "the rings swept {:.2} of {:.2} mm²", swept.area(), region.area());
        let cleanup = cleanup_rings(&leftover, &region.inflate(-r), r, 0.0, stepover);
        assert!(
            cleanup.is_empty(),
            "a mouth the rings already swept takes no second pass, and this one planned {} more rings",
            cleanup.len()
        );
        // And the plan of that mouth posts one traverse: the ring set it plants is the ring set it
        // walks, which the swept-area arithmetic above already holds, and the engine's pinned
        // region and E13g programs now post their pinned bytes again (t_b4be9a31).
        let op = plan(&plunging(&tool, &region, -2.0)).expect("plan");
        assert!(op.segments.iter().any(|s| s.is_cut()), "the plan cuts the mouth");
    }

    #[test]
    fn a_lobed_pocket_is_swept_clean_by_the_plan_it_makes() {
        // A 30 mm pocket with a 3.4 mm slot and a 6.4 mm bulb off its right edge, cut by the
        // Ø3.175 mill the pinned lid's rows use. The rings have to enter the slot (wider than the
        // cutter, narrower than two diameters) and turn in the bulb; what this pins is that **every
        // point of the region is within one cutter radius of a pass the plan emits** — the card's
        // promise, measured on the program rather than argued from the step.
        let tool = Tool::new("T1", ToolType::Flat, 3.175);
        let r = tool.radius();
        // A 24 mm round body (no convex corners, which no flat cutter squares — that limit is the
        // audit's `fillet`, not this test) with a 3.4 mm slot and a 6.4 mm bulb off its right edge.
        let body = Region::new(vec![(0..256)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let a = std::f64::consts::TAU * (i as f64) / 256.0;
                P2::new(12.0 * a.cos(), 12.0 * a.sin())
            })
            .collect()]);
        let slot = Region::rect(Bounds::new(P2::new(10.0, -2.0), P2::new(22.0, 2.0)));
        let bulb = Region::new(vec![(0..128)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let a = std::f64::consts::TAU * (i as f64) / 128.0;
                P2::new(25.2 + 3.5 * a.cos(), 3.5 * a.sin())
            })
            .collect()]);
        let region = body.union(&slot).expect("a union").union(&bulb).expect("a union");
        let op = plan(&plunging(&tool, &region, -2.0)).expect("plan");

        let mut plies: Vec<(P2, P2)> = Vec::new();
        let mut prev: Option<P2> = None;
        for s in &op.segments {
            let to = s.to();
            let here = P2::new(to[0], to[1]);
            if let (true, Some(from)) = (matches!(s, Segment::Feed { .. } | Segment::Arc { .. }), prev) {
                plies.push((from, here));
            }
            prev = Some(here);
        }
        assert!(!plies.is_empty(), "the plan emits cutting moves");
        let seg_distance = |p: P2, a: P2, b: P2| {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len2 = dx * dx + dy * dy;
            if len2 <= 1e-18 {
                return p.dist(a);
            }
            let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0);
            p.dist(P2::new(a.x + t * dx, a.y + t * dy))
        };
        let mut worst = 0.0_f64;
        let mut at = P2::ORIGIN;
        let b = region.bounds().expect("bounds");
        let mut y = b.min.y + 0.1;
        while y < b.max.y {
            let mut x = b.min.x + 0.1;
            while x < b.max.x {
                let p = P2::new(x, y);
                if region.contains(p) {
                    let near = plies.iter().map(|(a, c)| seg_distance(p, *a, *c)).fold(f64::INFINITY, f64::min);
                    if near > worst {
                        worst = near;
                        at = p;
                    }
                }
                x += 0.2;
            }
            y += 0.2;
        }
        // **The bound is the cutter's own corner shadow, not zero.** A flat cutter cannot square an
        // external corner: the worst a *perfect* path leaves is `r(√2 − 1)` past its edge at the
        // vertex. Anything deeper than that is the planner skipping ground it could have cut.
        let shadow = r * std::f64::consts::SQRT_2;
        assert!(
            worst <= shadow + 0.05,
            "a point at ({:.2}, {:.2}) mm stands {:.3} mm from the nearest pass, past the {:.3} mm even a square corner asks of this cutter — the plan skipped it",
            at.x,
            at.y,
            worst,
            shadow
        );
    }

    /// **A remnant thinner than the cutter is stroked, not handed back.**
    ///
    /// The staged cleanup plans whole rings over a leftover only while one of those rings is
    /// non-empty. For a strip narrower than the cutter's diameter every ring in the stage's offset
    /// list is empty, and that used to end the cleanup outright — the strip is exactly the ground a
    /// centre pass is for, so the stage has to fall through to the stroke. Measured as geometry: the
    /// deepest points along the strip come back as passes, spaced no further apart than the cutter
    /// can sweep, rather than as nothing at all.
    #[test]
    fn a_strip_thinner_than_the_cutter_is_stroked_by_the_cleanup() {
        let tool = Tool::new("T5", ToolType::Flat, 1.0);
        let r = tool.radius();
        let strip = Region::rect(Bounds::new(P2::new(-10.0, -0.4), P2::new(10.0, 0.4)));
        let allowed = square(30.0).inflate(-r);
        let passes = cleanup_rings(&strip, &allowed, r, 0.0, 0.5);
        assert!(!passes.is_empty(), "the strip's own middle has a pass");
        // The passes march along it: their centres span the strip's length in steps the cutter's
        // radius covers, so no unwalked stretch longer than a diameter is left between two.
        let mut centres: Vec<f64> = passes
            .iter()
            .filter_map(|p| p.bounds())
            .map(|b| f64::midpoint(b.min.x, b.max.x))
            .collect();
        centres.sort_by(f64::total_cmp);
        assert!(centres.len() >= 4, "one pass per diameter of a 20 mm strip, got {}", centres.len());
        let span = centres.last().copied().unwrap_or(0.0) - centres.first().copied().unwrap_or(0.0);
        assert!(span > 15.0, "the stroke runs the strip's length, not one dwell: {span:.1} mm");
        for w in centres.windows(2) {
            let gap = w[1] - w[0];
            assert!(gap <= 2.0 * r + 0.1, "the stroke steps {gap:.2} mm — further than its disc sweeps");
        }
    }

    #[test]
    fn wave16_ring_offsets_match_full_bisection() {
        let circle = |r: f64| {
            (0..256)
                .map(|i| {
                    let a = f64::from(i) * std::f64::consts::TAU / 256.0;
                    P2::new(r * a.cos(), r * a.sin())
                })
                .collect::<Vec<_>>()
        };
        let annulus = Region::new(vec![circle(10.0), circle(9.995)]);
        let islands = Region::new(vec![
            circle(18.0),
            circle(6.0),
            circle(2.0).into_iter().map(|p| P2::new(p.x + 10.0, p.y)).collect(),
        ]);
        for region in [annulus, islands, square(40.0)] {
            let limit = crate::ops::offset_at_which_empty(&region);
            for (r, stock, step) in [(0.001_f64, 0.0_f64, 0.003), (0.1, 0.05, 0.1), (3.0, 0.0, 2.0)] {
                assert_eq!(
                    ring_offsets(&region, r, stock, step),
                    rings_to_limit(r + stock, r, step, limit)
                );
            }
        }
    }

    #[test]
    fn ring_offsets_for_a_40mm_pocket_and_a_6mm_cutter() {
        // Half-width 20, tool radius 3, stepover 2. The first ring sits one radius off the
        // wall (d = 3) and the last is the first one whose cutter reaches the deepest
        // point of the pocket, 17 + 3 = 20: eight rings, 3 mm apart, 17 wide at the last.
        let offsets = ring_offsets(&square(40.0), 3.0, 0.0, 2.0);
        assert_eq!(offsets, vec![3.0, 5.0, 7.0, 9.0, 11.0, 13.0, 15.0, 17.0]);
    }

    #[test]
    fn ring_offsets_respect_stock_and_a_wider_stepover() {
        let offsets = ring_offsets(&square(40.0), 3.0, 0.5, 5.0);
        assert_eq!(offsets, vec![3.5, 8.5, 13.5, 18.5]);
    }

    #[test]
    fn a_40mm_pocket_cuts_eight_rings_at_the_expected_radii() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let req = plunging(&tool, &region, -3.0);
        let op = plan(&req).expect("plan");
        assert_eq!(op.kind, OpType::Pocket);
        assert_eq!(op.tool, "T1");
        // The centre lines run at 20 - d for d = 3, 5, ... 17.
        let widths = loop_half_widths(&op, -1.0);
        assert_eq!(widths, vec![3.0, 5.0, 7.0, 9.0, 11.0, 13.0, 15.0, 17.0]);
    }

    #[test]
    fn no_cut_enters_the_wall_or_falls_below_the_floor() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -3.0)).expect("plan");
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
    fn rapids_stay_at_or_above_safe_z() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let settings = Settings::default();
        let op = plan(&PocketRequest::new("p1", &tool, settings, &region, -3.0)).expect("plan");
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
    fn inside_out_starts_in_the_middle_and_outside_in_starts_at_the_wall() {
        let region = square(40.0);
        let tool = six_mm_flat();

        let inside_out = plan(&plunging(&tool, &region, -1.0)).expect("plan");
        let first_ring = inside_out
            .segments
            .iter()
            .find(|s| s.is_cut() && (s.to()[2] + 1.0).abs() < 1e-6)
            .map(|s| s.to()[0])
            .unwrap_or(99.0);
        assert!(first_ring.abs() < 1.5, "started out at x={first_ring}");

        let mut req = plunging(&tool, &region, -1.0);
        req.order = RingOrder::OutsideIn;
        let outside_in = plan(&req).expect("plan");
        let widest = outside_in
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[0].abs())
            .fold(0.0_f64, f64::max);
        assert!((widest - 17.0).abs() < 1e-6, "wall ring at {widest}");
        let widths = loop_half_widths(&outside_in, -1.0);
        assert_eq!(widths.first().copied(), Some(3.0), "{widths:?}");
    }

    #[test]
    fn the_default_entry_is_a_helix_not_a_plunge() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let op = plan(&PocketRequest::new("p1", &tool, Settings::default(), &region, -1.0))
            .expect("plan");
        // A helical entry descends in steps: many segments strictly between 0 and -1.
        let mid: Vec<f64> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[2])
            .filter(|z| *z < -1e-6 && *z > -1.0 + 1e-6)
            .collect();
        assert!(mid.len() > 8, "expected a descending helix, got {mid:?}");
    }

    #[test]
    fn a_cutter_too_big_for_the_pocket_is_an_error() {
        let region = square(5.0);
        let tool = six_mm_flat();
        let out = plan(&plunging(&tool, &region, -3.0));
        assert!(matches!(out, Err(Error::Geometry(_))), "{out:?}");
    }

    #[test]
    fn a_pocket_with_an_island_clears_around_the_island() {
        let outer = Bounds::new(P2::new(-30.0, -30.0), P2::new(30.0, 30.0));
        let island = Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0));
        let region = Region::rect(outer)
            .difference(&Region::rect(island))
            .expect("difference");
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -1.0)).expect("plan");
        for seg in &op.segments {
            let to = seg.to();
            if !seg.is_cut() {
                continue;
            }
            assert!(to[2] >= -1.0 - 1e-6);
            let inside_island = to[0].abs() < 10.0 - 1e-6 && to[1].abs() < 10.0 - 1e-6;
            assert!(!inside_island, "cut inside the island at {to:?}");
            // ...and the cutter stays outside the wall too.
            assert!(to[0].abs() <= 27.0 + 1e-6 && to[1].abs() <= 27.0 + 1e-6);
        }
        assert!(op.segments.len() > 8);
    }

    #[test]
    fn depth_is_reached_by_the_last_level() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let op = plan(&plunging(&tool, &region, -2.5)).expect("plan");
        assert!((op.min_z() + 2.5).abs() < 1e-9, "min z {}", op.min_z());
    }

    #[test]
    fn a_depth_deeper_than_the_flute_is_refused() {
        let region = square(40.0);
        let mut tool = six_mm_flat();
        tool.flute_length = 12.0;
        let out = plan(&plunging(&tool, &region, -20.0));
        assert!(matches!(out, Err(Error::Config(_))), "{out:?}");
    }

    /// Every level starts where the last one stopped cutting, and a boundary that lifts there only
    /// to come straight back down is air. Checked at two, four and eight levels, and every level is
    /// still cut — the rings are there at each depth.
    #[test]
    fn a_level_boundary_is_a_traverse_not_a_lift_and_a_plunge() {
        let region = square(40.0);
        let mut tool = six_mm_flat();
        // Eight levels of 3 mm is 24 mm deep — 24 passes at the default 1 mm stepdown — so the
        // cutter needs the flute for it.
        tool.flute_length = 40.0;
        let settings = Settings::default();
        for levels in [2_usize, 4, 8] {
            let depth = -3.0 * levels as f64;
            let op = plan(&plunging(&tool, &region, depth)).expect("plan");
            let c = crate::emit::test_support::clearance(&op.segments, settings.safe_z);
            assert!(
                c.air.is_empty(),
                "{levels} levels: the path lifts at {:?} and comes straight back down there",
                c.air
            );
            for level in 1..=levels {
                let z = -3.0 * level as f64;
                assert!(
                    !loop_half_widths(&op, z).is_empty(),
                    "{levels} levels: nothing is cut at {z}"
                );
            }
            assert!((op.min_z() - depth).abs() < 1e-9, "floor {} ", op.min_z());
        }
    }

    #[test]
    fn a_pocket_below_an_already_cleared_surface_skips_air_levels() {
        let region = square(40.0);
        let tool = six_mm_flat();
        let mut req = plunging(&tool, &region, -8.0);
        req.reach.surface = -5.0;
        let op = plan(&req).expect("plan");
        // No cutting rings in the cleared air above z = -5.0.
        for air_z in [-1.0, -2.0, -3.0, -4.0, -5.0] {
            assert!(
                loop_half_widths(&op, air_z).is_empty(),
                "must not cut air at z={air_z}"
            );
        }
        // Real cutting rings at -6.0, -7.0, -8.0.
        for cut_z in [-6.0, -7.0, -8.0] {
            assert!(
                !loop_half_widths(&op, cut_z).is_empty(),
                "must cut material at z={cut_z}"
            );
        }
        assert!((op.min_z() + 8.0).abs() < 1e-9);
    }

    #[test]
    fn annular_moat_links_rings_without_lifting() {
        let circle = |r: f64| -> Vec<P2> {
            (0..64)
                .map(|i| {
                    let a = std::f64::consts::TAU * (i as f64) / 64.0;
                    P2::new(r * a.cos(), r * a.sin())
                })
                .collect()
        };
        let outer = Region::new(vec![circle(5.0)]);
        let island = Region::new(vec![circle(2.5)]);
        let moat = outer.difference(&island).expect("annular moat");
        let tool = Tool::new("T3", ToolType::Flat, 1.0);
        let mut settings = Settings::default();
        settings.stepover = 0.5;
        settings.stepdown = 1.0;
        let mut req = PocketRequest::new("moat", &tool, settings, &moat, -1.0);
        req.entry = EntryMode::Helix;
        let op = plan(&req).expect("plan annular moat");
        // Single Z-level annular moat with multiple concentric rings: only the initial positioning
        // rapids and final retract should be rapids — zero intermediate lifts between rings.
        let lifts = op
            .segments
            .windows(2)
            .filter(|w| {
                matches!(w[1], Segment::Rapid { .. })
                    && w[0].to()[2] < 0.0
                    && w[1].to()[2] >= settings.safe_z - 1e-6
            })
            .count();
        assert_eq!(
            lifts, 1,
            "single-level annular moat should lift only once (final retract), not {lifts} times"
        );
    }
    #[test]
    fn level_regions_skips_already_cleared_upper_z_levels() {
        let reg = square(40.0);
        let tool = six_mm_flat();
        let mut settings = Settings::default();
        settings.stepdown = 1.0;
        let full_req = PocketRequest::new("full", &tool, settings.clone(), &reg, -4.0);
        let full_op = plan(&full_req).expect("full pocket plans");

        let mut clipped_req = PocketRequest::new("clipped", &tool, settings, &reg, -4.0);
        // z = -1.0 is completely cleared (empty region -> skipped); z = -2.0 only has a 14x14 corner left.
        clipped_req.level_regions.push((-1.0, Region::empty()));
        clipped_req.level_regions.push((
            -2.0,
            Region::rect(Bounds::new(P2::new(-20.0, -20.0), P2::new(-6.0, -6.0))),
        ));
        let clipped_op = plan(&clipped_req).expect("clipped pocket plans");

        assert!(
            clipped_op.feed_length() < full_op.feed_length() * 0.72,
            "per-Z level clipping eliminates upper-level air cutting: clipped {:.1} vs full {:.1}",
            clipped_op.feed_length(),
            full_op.feed_length()
        );
        // Bottom Z level still reaches -4.0 cleanly.
        assert!(
            (clipped_op.min_z() - (-4.0)).abs() < 1e-6,
            "reaches pocket floor -4.0: {}",
            clipped_op.min_z()
        );
    }

    #[test]
    fn wave5_skim_requires_a_clear_swept_corridor() {
        let outer = square(30.);
        let hole = square(4.);
        let island = outer.difference(&hole).unwrap();
        let (a, b) = (P2::new(-8., 0.), P2::new(8., 0.));
        assert!(skim_inside(&outer, &outer, a, b));
        assert!(!skim_inside(&island, &outer, a, b));
        assert!(!skim_inside(&outer, &island, a, b));
        let tool = Tool::new("T", ToolType::Flat, 2.);
        let mut req = PocketRequest::new("skim", &tool, Settings::default(), &outer, -3.);
        // End on an interior ring, away from the boundary of the swept bands.
        req.order = RingOrder::OutsideIn;
        req.entry_at = Some(P2::new(-7., 0.));
        req.settings.stepover = 0.5;
        req.settings.stepdown = 1.;
        let op = plan(&req).unwrap();
        assert!(op.segments.windows(2).any(|w| {
            let (p, q) = (w[0].to(), w[1].to());
            (p[2] + 0.5).abs() < 1e-6 && p[2] == q[2] && (p[0] - q[0]).hypot(p[1] - q[1]) > 1.
        }));
    }

    #[test]
    fn wave5_ball_nose_retracts_between_pocket_levels() {
        let outer = square(30.);
        for kind in [ToolType::Ball, ToolType::Bull] {
            let tool = Tool::new("T", kind, 2.);
            let mut req = PocketRequest::new("radiused", &tool, Settings::default(), &outer, -2.);
            // Same certified XY corridor as the flat-tool skim test.
            req.order = RingOrder::OutsideIn;
            req.entry_at = Some(P2::new(-7., 0.));
            req.settings.stepover = 0.5;
            req.settings.stepdown = 1.;
            let op = plan(&req).unwrap();
            let moves = op.segments.iter().skip_while(|s| s.to()[2] > -1. + 1e-6).take_while(|s| s.to()[2] >= -1. - 1e-6);
            assert!(moves.clone().any(|s| matches!(s, Segment::Rapid { .. }) && s.to()[2] >= req.settings.safe_z));
            assert!(!moves.into_iter().any(|s| (s.to()[2] + 0.5).abs() < 1e-6));
        }
    }

    #[test]
    fn wave5_tiny_aluminum_hop_refuses_automatic_plunge() {
        let pts = [P2::ORIGIN, P2::new(0.1, 0.), P2::new(0.1, 0.1), P2::new(0., 0.1)];
        for material in ["aluminum_6061", "steel", "cpvc"] {
            let mut b = PathBuilder::new(Settings::default(), -2.);
            b.retract().unwrap();
            let hop = HopEntry::new(EntryMode::Auto, material);
            let result = cut_loop(&mut b, &square(30.), &pts, -1., -2., hop, 3., 100., None);
            if material == "cpvc" {
                result.unwrap();
                assert_eq!(b.position().unwrap().z, -2.);
            } else {
                assert!(result.unwrap_err().to_string().contains("cannot ramp"));
                assert!(b.into_segments().iter().all(|s| s.to()[2] >= -1.));
            }
        }
    }

    #[test]
    fn wave5_hop_ramps_when_it_fits() {
        let pts = [P2::new(0., 0.), P2::new(8., 0.), P2::new(8., 8.), P2::new(0., 8.)];
        assert!(!fits_loop_ramp(&[P2::ORIGIN, P2::new(0.01, 0.)], 1., 2.));
        for pinned in [false, true] {
            let mut b = PathBuilder::new(Settings::default(), -2.);
            b.retract().unwrap();
            let mode = if pinned { EntryMode::Plunge } else { EntryMode::Auto };
            cut_loop(&mut b, &square(30.), &pts, -1., -2., HopEntry::new(mode, "cpvc"), 3., 100., None).unwrap();
            let path = b.into_segments();
            let first = path.iter().find(|s| s.to()[2] < -1.00001).unwrap().to();
            assert_eq!(first[2] == -2., pinned);
        }
    }

    #[test]
    fn hopped_plunge_reenters_cleared_column_before_plunging() {
        // Two disconnected 10x10 pockets in CPVC (plunge allowed) stepped across 3 Z levels.
        let lobe_a = vec![
            P2::new(-20.0, -5.0),
            P2::new(-10.0, -5.0),
            P2::new(-10.0, 5.0),
            P2::new(-20.0, 5.0),
        ];
        let lobe_b = vec![
            P2::new(10.0, -5.0),
            P2::new(20.0, -5.0),
            P2::new(20.0, 5.0),
            P2::new(10.0, 5.0),
        ];
        let reg = Region::new(vec![lobe_a, lobe_b]);
        let tool = Tool::new("T2", ToolType::Flat, 2.0);
        let mut settings = Settings::default();
        settings.stepdown = 1.0;
        settings.safe_z = 10.0;
        settings.feed = 600.0;
        settings.plunge = 200.0;
        let mut req = PocketRequest::new("two-lobes", &tool, settings, &reg, -3.0);
        req.material = "cpvc".to_string();
        req.entry = EntryMode::Plunge;
        let op = plan(&req).expect("two-lobe pocket plans");

        // Every slow plunge at plunge rate (air_reentry == false) must plunge at most stepdown (1.0 mm),
        // never 11-13 mm from safe_z = +10.0.
        let mut prev = [0.0_f64; 3];
        let mut has_prev = false;
        let mut air_reentries = 0usize;
        for seg in &op.segments {
            let to = seg.to();
            if has_prev {
                if let Segment::Feed { feed, air_reentry, .. } = *seg {
                    if air_reentry {
                        air_reentries += 1;
                    } else if (to[0] - prev[0]).hypot(to[1] - prev[1]) < 1e-6 && to[2] < prev[2] - 1e-6 {
                        let drop = prev[2] - to[2];
                        assert!(
                            drop <= 1.05,
                            "slow plunge drop {drop:.2} mm (from {:.2} to {:.2}) exceeded stepdown at feed {feed}",
                            prev[2],
                            to[2]
                        );
                    }
                }
            }
            prev = to;
            has_prev = true;
        }
        assert!(air_reentries >= 3, "expected air_reentry descents down to cut_to, saw {air_reentries}");
    }


    #[test]
    fn inside_out_runs_main_rings_before_cleanup_and_caps_stay_down() {
        // Large circular pocket with an off-center island at 80% stepover (like Cover Lid main
        // cavity): `cleanup_rings` emits 0.10 mm cusp-cleanup dots around the pinched crescent tips.
        // Previously `order.reverse()` flipped those dots AHEAD of the main rings, forcing a retract
        // out of the helix and 30-50 mm full-slot G1 slashes straight across uncut stock.
        let circle = |cx: f64, cy: f64, r: f64| -> Vec<P2> {
            (0..96)
                .map(|i| {
                    #[allow(clippy::cast_precision_loss)]
                    let a = std::f64::consts::TAU * (i as f64) / 96.0;
                    P2::new(cx + r * a.cos(), cy + r * a.sin())
                })
                .collect()
        };
        // Circular outer wall + circular off-center island so every legitimate ring chord is short
        // (< 3.5 mm) and any long horizontal G1 move is guaranteed to be a stay-down link.
        let outer = Region::new(vec![circle(0.0, 0.0, 48.0)]);
        let island = Region::new(vec![circle(-4.0, -20.0, 15.0)]);
        let region = outer.difference(&island).expect("pocket with off-center island");

        let tool = Tool::new("T1", ToolType::Flat, 3.175);
        let mut settings = Settings::default();
        settings.stepover = 2.54; // 80% of Ø3.175 -> guarantees corner cusps & cleanup dots
        settings.stepdown = 1.0;
        let mut req = PocketRequest::new("cavity", &tool, settings.clone(), &region, -1.0);
        req.order = RingOrder::InsideOut;
        req.entry = EntryMode::Helix;
        req.material = "cpvc".to_string();

        // Confirm this geometry actually triggers cleanup dots so the test is non-vacuous.
        let r = tool.radius();
        let allowed = region.inflate(-r);
        let main_rings = inflate_offsets(&region, &ring_offsets(&region, r, 0.0, settings.stepover));
        let swept = swept_bands(&main_rings, r).expect("swept bands");
        let leftover = region.difference(&swept).expect("leftover");
        let cleanup = cleanup_rings(&leftover, &allowed, r, 0.0, settings.stepover);
        assert!(
            !cleanup.is_empty(),
            "expected coarse 80% stepover on island pocket to produce cleanup passes"
        );

        let op = plan(&req).expect("plan cavity");
        let max_stay_down = (3.0 * tool.diameter).max(3.0 * settings.stepover);

        // 1. After the helix reaches z = -1.0, the cutter must NOT retract before cutting the main
        //    rings, and the first flat cut must not be a 0.10 mm cleanup dot.
        let mut reached_floor = false;
        let mut flat_cuts_before_first_retract = 0usize;
        let mut first_flat_cut_len = 0.0_f64;
        let mut seen_retract_after_floor = false;
        let mut prev = [0.0_f64; 3];
        let mut has_prev = false;
        let mut max_cleanup_link = 0.0_f64;
        let mut first_dot_idx: Option<usize> = None;
        let mut total_flat_segs = 0usize;
        let mut consec_dot_sides = 0usize;

        for seg in &op.segments {
            let to = seg.to();
            if has_prev {
                if !reached_floor && seg.is_cut() && (to[2] - (-1.0)).abs() < 1e-4 {
                    reached_floor = true;
                } else if reached_floor {
                    if matches!(seg, Segment::Rapid { .. }) && to[2] > 0.0 {
                        seen_retract_after_floor = true;
                        consec_dot_sides = 0;
                    } else if matches!(seg, Segment::Feed { .. })
                        && (to[2] - (-1.0)).abs() < 1e-4
                        && (prev[2] - (-1.0)).abs() < 1e-4
                    {
                        let d = (to[0] - prev[0]).hypot(to[1] - prev[1]);
                        if !seen_retract_after_floor {
                            flat_cuts_before_first_retract += 1;
                            if flat_cuts_before_first_retract == 1 {
                                first_flat_cut_len = d;
                            }
                        }
                        let dx = (to[0] - prev[0]).abs();
                        let dy = (to[1] - prev[1]).abs();
                        let is_dot_side = ((dx - 2.0 * CENTRE_LOOP_MM).abs() < 1e-3 && dy < 1e-3)
                            || ((dy - 2.0 * CENTRE_LOOP_MM).abs() < 1e-3 && dx < 1e-3);
                        if is_dot_side {
                            consec_dot_sides += 1;
                            if consec_dot_sides == 4 && first_dot_idx.is_none() {
                                first_dot_idx = Some(total_flat_segs);
                            }
                        } else {
                            consec_dot_sides = 0;
                            if first_dot_idx.is_some() {
                                max_cleanup_link = max_cleanup_link.max(d);
                            }
                        }
                        total_flat_segs += 1;
                    } else {
                        consec_dot_sides = 0;
                    }
                }
            }
            prev = to;
            has_prev = true;
        }

        assert!(
            first_dot_idx.is_some_and(|idx| idx > (total_flat_segs * 4) / 5),
            "cleanup dots must run AFTER main rings, not ahead of them (first_dot_idx={first_dot_idx:?} of {total_flat_segs})"
        );
        assert!(
            flat_cuts_before_first_retract > 100,
            "helix must connect directly into the main concentric rings without retracting (only {flat_cuts_before_first_retract} moves before retract)"
        );
        assert!(
            first_flat_cut_len <= max_stay_down + 1e-3,
            "helix-to-first-ring link was {first_flat_cut_len:.2} mm > {max_stay_down:.2} mm"
        );
        assert!(
            max_cleanup_link <= max_stay_down + 1e-3,
            "unexpected long stay-down link during cleanup of {max_cleanup_link:.2} mm (cap {max_stay_down:.2} mm)"
        );
    }

    #[test]
    fn pocket_corners_slow_but_the_island_does_not() {
        let region = square(60.0).difference(&square(20.0)).expect("island");
        let tool = six_mm_flat();
        let mut req = plunging(&tool, &region, -1.0);
        req.material = "cpvc".into();
        req.corner_min_feed = Some(0.0);
        let op = plan(&req).expect("pocket");
        let mut slow = 0;
        for seg in &op.segments {
            let f = match seg {
                Segment::Feed { feed, .. } => *feed,
                Segment::Arc { feed, .. } => feed.unwrap_or(op.settings.feed),
                _ => continue,
            };
            let [x, y, z] = seg.to();
            if z < -0.9 && f < req.settings.feed && f != req.settings.plunge {
                assert!(x.abs().max(y.abs()) > 13.01, "convex island at {x} {y}");
                slow += 1;
            }
        }
        assert!(slow > 0);
    }

}

/// Even-odd scan conversion of the eroded region. Each interval begins
/// and ends on a wall just traced at this depth. An island or a neck can
/// split a row, so only join when the entire link fits inside the inset.
fn raster_interior(b: &mut PathBuilder, area: &Region, z: f64, pitch: f64) -> Result<()> {
    let Some(bb) = area.bounds() else {
        return Ok(());
    };
    let n = (bb.height() / pitch).ceil() as usize;
    if n > 100_000 {
        return Err(Error::config("too many raster rows"));
    }
    let mut reverse = false;
    for row in 1..n {
        let y = bb.min.y + bb.height() * row as f64 / n as f64;
        let mut xs = Vec::new();
        for lp in area.loops() {
            for (&a, &q) in lp.iter().zip(lp.iter().cycle().skip(1)) {
                if (a.y > y) != (q.y > y) {
                    xs.push(a.x + (q.x - a.x) * (y - a.y) / (q.y - a.y));
                }
            }
        }
        xs.sort_by(f64::total_cmp);
        if xs.len() % 2 != 0 {
            return Err(Error::geometry("unpaired raster boundary"));
        }
        if reverse {
            xs.reverse();
        }
        for pair in xs.chunks_exact(2) {
            let (a, c) = (P2::new(pair[0], y), P2::new(pair[1], y));
            if a.dist(c) < 1e-6 {
                continue;
            }
            if b.xy().is_some_and(|at| link_inside(area, at, a)) {
                b.feed(P3::at(a, z))?;
            } else {
                b.reenter(a, z)?;
            }
            b.feed(P3::at(c, z))?;
        }
        reverse = !reverse;
    }
    Ok(())
}
