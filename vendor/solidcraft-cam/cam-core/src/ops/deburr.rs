//! **Deburring: a chamfer mill or a ball nose following the rim a cut left, at the depth the
//! commanded edge break needs.**
//!
//! This is the operation Austin asked for — "hit them with a ball mill or something" — and it is
//! deliberately the same machine as an [`crate::ops::engrave`]: the cutter follows a closed line at
//! one depth, entering along the line, with the post, the simulation and the check every other
//! operation already has. What makes it a chamfer rather than a groove are two things, and both are
//! geometry rather than a new name:
//!
//! ## 1. The depth is derived from the break, never commanded
//!
//! An operator asks for a *width* of edge break — 0.2 mm, 0.5 mm — because that is the number he can
//! measure on the part and the number the drawing states. The Z that produces it follows from the
//! cutter, and only from the cutter:
//!
//! * a **cone** (V-bit, chamfer mill, engraving bit) of included angle θ, cutting a groove `w` wide:
//!   `depth = (w/2 − tip_radius) / tan(θ/2)`;
//! * a **ball nose** of radius `r`: `depth = r − sqrt(r² − (w/2)²)`, the chord's sagitta.
//!
//! Both are [`crate::tool::Tool::edge_break_depth`]. Getting this wrong is how a deburr pass either
//! barely scratches the arris or cuts a visible step, so the relation lives in one place, next to
//! the tool, where the planner, the simulation and the check all read it.
//!
//! ## 2. The cutter's **tip rides the rim**, not an offset from it
//!
//! The groove the cutter leaves is `w` wide, centred on the rim, so half of it is on each side of
//! the edge: `w/2` of the top face is broken back, and the wall loses the same depth. That is what
//! makes the corner disappear instead of leaving a groove beside it — a pass offset *into* the
//! material would cut a slot next to the arris and leave the arris standing, which is the failure
//! `cam.verify`'s deburr check reports by name.
//!
//! A flat cutter is refused: a cylinder of the same waist cuts a square-bottomed slot whatever depth
//! it is sent to, and no depth makes a bevel out of it. The refusal names what to mount.

use crate::emit::PathBuilder;
use crate::entry::EntryMode;
use crate::error::{Error, Result};
use crate::geom::{polygon_signed_area, P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{allows_plunge, check, finish, offset_at_which_empty, z_levels_from, Reach};
use crate::region::Region;
use crate::tool::{Settings, Tool};

/// Below this a length is not a length, mm.
const EPS_MM: f64 = 1e-6;

/// A holding tab bridge left by an earlier contour pass that a deeper deburr pass must hop over
/// rather than milling through the tab's top.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TabKeepout {
    pub from: P2,
    pub to: P2,
    /// Extra radial clearance around the tab segment/bridge, mm (0.0 for exact physical bridges
    /// with `kerf_width > 0`; prior cutter radius + margin for legacy centerline segments).
    pub radius: f64,
    /// Top Z of the holding tab (e.g. `-0.30` for a 1.5 mm tab on a 1.8 mm contour), mm.
    pub top_z: f64,
    /// Unit normal pointing from the part rim (`from -> to`) outward across the cut kerf.
    /// When `kerf_width > 0`, the physical tab bridge is the oriented strip
    /// `[0, |to - from|] × [0, kerf_width]` in the `(tangent, kerf_normal)` frame.
    pub kerf_normal: P2,
    /// Width of the cut kerf bridged by the tab perpendicular to the rim (`tool_diameter + radial_stock`), mm.
    /// `0.0` falls back to capsule distance around `[from, to]` with radius `self.radius`.
    pub kerf_width: f64,
}

impl TabKeepout {
    /// Legacy capsule keepout around a segment `[from, to]`.
    pub fn capsule(from: P2, to: P2, radius: f64, top_z: f64) -> Self {
        TabKeepout { from, to, radius, top_z, kerf_normal: P2::ORIGIN, kerf_width: 0.0 }
    }

    /// Exact physical holding-tab bridge sitting on part boundary segment `from -> to` and
    /// spanning `kerf_width` across the cut slot along `kerf_normal`.
    pub fn bridge(from: P2, to: P2, kerf_normal: P2, kerf_width: f64, top_z: f64) -> Self {
        TabKeepout { from, to, radius: 0.0, top_z, kerf_normal, kerf_width: kerf_width.max(0.0) }
    }
}

/// One deburring pass's request: the rims to break, and the break asked for.
#[derive(Clone, Debug)]
pub struct DeburrRequest<'a> {
    pub id: String,
    /// The cutter: a cone or a ball. A flat is refused by [`plan`] with the shape to mount.
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The rims to break — each the closed loop a cut left standing, in the program's frame. The
    /// cutter's tip runs **on** each one, so the bevel straddles the edge.
    pub rims: &'a [Vec<P2>],
    /// Optional explicit material-side classification per rim (`true` = hole/pocket with air inside
    /// and solid outside; `false` = outer perimeter with solid inside and air outside).
    /// When `None`, each rim's side is read ONCE from its input winding (`signed_area < 0` => hole)
    /// before any `Region` normalisation.
    pub rim_is_hole: Option<&'a [bool]>,
    /// Optional per-rim upper surface Z (mm in stock frame, e.g. `0.0` for top face or `-3.0` for
    /// a recessed step). When `None`, every rim uses `req.reach.surface`.
    pub rim_surfaces: Option<&'a [f64]>,
    /// The edge break asked for, mm — the width of material the pass takes off **across the
    /// corner**, which is the groove the cutter's own shape gives at the depth that follows.
    pub width: f64,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    pub material: String,
    pub arcs: bool,
    /// What the stock already is where this operation cuts: the surface it starts at, which is the
    /// upper face of every rim it was handed.
    pub reach: Reach,
    /// End of the previous operation in this setup, when known.
    pub incoming: Option<P2>,
    /// Optional radial offset of a cone tool's centerline into the air side of each rim, mm.
    /// `None` auto-selects flank engagement for flat-tipped cones (`tip_diameter > 0`) and `0.0`
    /// for sharp zero-tip V-bits and ball noses. Automatically clamped per rim for small bores so
    /// the cutter never contacts the opposite bore wall.
    pub tip_offset: Option<f64>,
    /// Optional radius of the cutter that previously machined these walls, mm. When set, concave
    /// corners are morphologically rounded to match the actual as-cut corner fillet so the deburr
    /// path follows the cut wall rather than grooving into uncut corner stock.
    pub prior_cutter_radius: Option<f64>,
    /// Optional holding-tab bridges left by earlier contour passes on the same setup. When the
    /// deburr tip descends below a tab's `top_z`, the rim is split around the tab clearance zone
    /// and the cutter hops cleanly over the tab at `safe_z` instead of slicing into it.
    pub tab_keepouts: Vec<TabKeepout>,
}

impl<'a> DeburrRequest<'a> {
    pub fn new(id: impl Into<String>, tool: &'a Tool, settings: Settings, rims: &'a [Vec<P2>], width: f64) -> Self {
        DeburrRequest {
            id: id.into(),
            tool,
            settings,
            rims,
            rim_is_hole: None,
            rim_surfaces: None,
            width,
            entry: EntryMode::Auto,
            ramp_angle_deg: crate::entry::DEFAULT_RAMP_ANGLE_DEG,
            material: "plastic".to_string(),
            arcs: true,
            reach: Reach::default(),
            incoming: None,
            tip_offset: None,
            prior_cutter_radius: None,
            tab_keepouts: Vec::new(),
        }
    }
}

/// What a deburring pass planned to.
#[derive(Clone, Debug)]
pub struct DeburrReport {
    pub operation: Operation,
    /// The depth the tip is driven to below the rim's upper face, mm (positive).
    pub depth: f64,
    /// The edge break the depth makes, mm: the width of material taken off across the corner.
    pub width: f64,
    /// How much of the **top face** is broken back at each rim, mm: `width/2` for every shape,
    /// because the groove is centred on the edge.
    pub top_leg: f64,
    /// How far down the **wall** the bevel reaches, mm — the depth again for a cone, and the
    /// sagitta for a ball.
    pub wall_leg: f64,
    pub rims: usize,
    /// How much rim the pass walks in all, mm: the length of every loop it follows, so an operator
    /// can read the pass against the edge set it breaks rather than against the operation count.
    pub length: f64,
    pub findings: Vec<String>,
    /// R12-P1-07: Indices into `req.rims` that emitted zero cutting motion (e.g., collapsed
    /// during offsetting or completely excluded by holding-tab keepouts).
    pub skipped_rim_indices: Vec<usize>,
    /// R14-P1-03: Indices into `req.rims` where at least one prepared child loop emitted zero
    /// cutting motion (e.g., one lobe of a split dumbbell rim was completely occluded by tabs).
    pub incomplete_rim_indices: Vec<usize>,
}

fn orient_rim(mut pts: Vec<P2>, is_hole: bool) -> Vec<P2> {
    let area = polygon_signed_area(&pts);
    let want_ccw = !is_hole;
    if (area > 0.0) != want_ccw {
        pts.reverse();
    }
    pts
}

/// Compute the as-cut rim loop(s) after a prior cylindrical cutter of `prior_cutter_radius`
/// left uncut concave corner fillets.
///
/// `is_hole` is passed explicitly (`true` = hole/pocket with air inside, `false` = outer perimeter
/// with material inside) so `Region::new`'s CCW normalisation can never flip a hole into an outer
/// perimeter. Returns **all** resulting loops if erosion splits a narrow neck, each re-oriented to
/// CW (`is_hole == true`) or CCW (`is_hole == false`).
/// Same as [`filleted_rims_for`], additionally returning `collapsed_fallback == true` when a
/// positive `prior_cutter_radius` caused morphological filleting to collapse to empty and fall back
/// to the unfilleted CAD polygon (so callers never inherit fillet-shadow validation onto sharp
/// unverified corners).
pub fn filleted_rims_checked(rim: &[P2], is_hole: bool, prior_cutter_radius: Option<f64>) -> (Vec<Vec<P2>>, bool) {
    let mut pts: Vec<P2> = rim
        .iter()
        .copied()
        .filter(|p| p.x.is_finite() && p.y.is_finite())
        .collect();
    if pts.len() < 3 {
        return (Vec::new(), false);
    }
    if pts.first().is_some_and(|a| a.dist(pts.last().copied().unwrap_or(*a)) <= 1e-6) {
        pts.pop();
    }
    if pts.len() < 3 {
        return (Vec::new(), false);
    }
    let Some(r_prev) = prior_cutter_radius.filter(|r| r.is_finite() && *r > 1e-4) else {
        return (vec![orient_rim(pts, is_hole)], false);
    };
    // Smooth curves (such as a drilled circular hole whose radius equals the drill radius!) have
    // NO sharp concave corners (`turning angle > 25 deg`, `dot < 0.90`), so eroding them by
    // `r_prev` would erroneously collapse a valid circular hole to empty!
    let oriented = orient_rim(pts, is_hole);
    let ccw = polygon_signed_area(&oriented) > 0.0;
    let m = oriented.len();
    let has_sharp_concave = (0..m).any(|i| {
        let p_prev = oriented[(i + m - 1) % m];
        let p_cur = oriented[i];
        let p_next = oriented[(i + 1) % m];
        let v1x = p_cur.x - p_prev.x;
        let v1y = p_cur.y - p_prev.y;
        let v2x = p_next.x - p_cur.x;
        let v2y = p_next.y - p_cur.y;
        let l1 = v1x.hypot(v1y);
        let l2 = v2x.hypot(v2y);
        if l1 <= 1e-6 || l2 <= 1e-6 {
            return false;
        }
        let dot = (v1x * v2x + v1y * v2y) / (l1 * l2);
        if dot >= 0.90 {
            return false;
        }
        let cross = (v1x * v2y - v1y * v2x) / (l1 * l2);
        let same_as_winding = if ccw { cross > 0.0 } else { cross < 0.0 };
        if is_hole { same_as_winding } else { !same_as_winding }
    });
    if !has_sharp_concave {
        return (vec![oriented], false);
    }
    let reg = Region::new(vec![oriented.clone()]);
    let pts = oriented;
    let filleted = if is_hole {
        reg.erode(r_prev).inflate(r_prev)
    } else {
        reg.inflate(r_prev).erode(r_prev)
    };
    let loops: Vec<Vec<P2>> = filleted
        .loops()
        .iter()
        .filter(|l| l.len() >= 3)
        .cloned()
        .map(|l| orient_rim(l, is_hole))
        .collect();
    if loops.is_empty() {
        (vec![orient_rim(pts, is_hole)], true)
    } else {
        (loops, false)
    }
}

pub fn filleted_rims_for(rim: &[P2], is_hole: bool, prior_cutter_radius: Option<f64>) -> Vec<Vec<P2>> {
    filleted_rims_checked(rim, is_hole, prior_cutter_radius).0
}

/// Backwards-compatible single-loop wrapper around [`filleted_rims_for`]; reads winding ONCE
/// before any `Region` normalisation so CW hole winding is preserved on output.
pub fn filleted_rim_for(rim: &[P2], prior_cutter_radius: Option<f64>) -> Option<Vec<P2>> {
    let is_hole = polygon_signed_area(rim) < 0.0;
    filleted_rims_for(rim, is_hole, prior_cutter_radius).into_iter().next()
}

/// Compute the flank-offset cutter centerline path(s), tip plunge depth, and air drop for one
/// closed rim with explicit `is_hole` material-side flag (`true` = air inside, offset inward;
/// `false` = air outside, offset outward). Preserves all sub-loops if erosion splits a narrow neck.
pub fn offset_rims_for(
    tool: &Tool,
    width: f64,
    tip_offset: Option<f64>,
    prior_cutter_radius: Option<f64>,
    rim: &[P2],
    is_hole: bool,
) -> Vec<(Vec<P2>, f64, f64)> {
    let top_leg_req = width / 2.0;
    let base_offset = match tip_offset {
        Some(v) if v.is_finite() && v >= 0.0 => if tool.is_cone() { v } else { 0.0 },
        Some(_) => return Vec::new(),
        None => tool.default_chamfer_tip_offset(top_leg_req),
    };
    let Some(base_depth) = tool.edge_break_depth_at_offset(width, base_offset) else {
        return Vec::new();
    };
    let filleted_loops = filleted_rims_for(rim, is_hole, prior_cutter_radius);
    let mut out = Vec::with_capacity(filleted_loops.len());
    for pts in filleted_loops {
        let reg = Region::new(vec![pts.clone()]);
        let mut eff_off = base_offset;
        let mut path_loops: Vec<Vec<P2>> = vec![pts];
        if eff_off > 1e-6 && tool.is_cone() {
            if is_hole {
                let r_inscribed = offset_at_which_empty(&reg);
                let max_opposite = (r_inscribed - top_leg_req * 0.5 - 0.05).max(0.0);
                let max_orbit = (r_inscribed * 0.5).max(0.0);
                let max_safe = max_opposite.min(max_orbit);
                eff_off = eff_off.min(max_safe);
                if eff_off > 1e-4 {
                    let shrunk = reg.erode(eff_off);
                    let valid: Vec<Vec<P2>> = shrunk
                        .loops()
                        .iter()
                        .filter(|l| l.len() >= 3)
                        .cloned()
                        .map(|l| orient_rim(l, true))
                        .collect();
                    if !valid.is_empty() {
                        path_loops = valid;
                    } else {
                        eff_off = 0.0;
                    }
                } else {
                    eff_off = 0.0;
                }
            } else {
                let grown = reg.inflate(eff_off);
                let valid: Vec<Vec<P2>> = grown
                    .loops()
                    .iter()
                    .filter(|l| l.len() >= 3)
                    .cloned()
                    .map(|l| orient_rim(l, false))
                    .collect();
                if !valid.is_empty() {
                    path_loops = valid;
                } else {
                    eff_off = 0.0;
                }
            }
        }
        let rim_depth = tool
            .edge_break_depth_at_offset(width, eff_off)
            .unwrap_or(base_depth);
        let air_drop = if tool.is_cone() && eff_off > tool.tip_radius() + 0.03 {
            tool.half_angle()
                .map(|h| ((eff_off - tool.tip_radius()) / h.tan() - 0.02).max(0.0))
                .unwrap_or(0.0)
                .min((rim_depth - 0.01).max(0.0))
        } else {
            0.0
        };
        for lp in path_loops {
            out.push((lp, rim_depth, air_drop));
        }
    }
    out
}

/// Backwards-compatible single-loop wrapper around [`offset_rims_for`]; reads winding ONCE before
/// any `Region` normalisation.
pub fn offset_rim_for(
    tool: &Tool,
    width: f64,
    tip_offset: Option<f64>,
    prior_cutter_radius: Option<f64>,
    rim: &[P2],
) -> Option<(Vec<P2>, f64, f64)> {
    let is_hole = polygon_signed_area(rim) < 0.0;
    offset_rims_for(tool, width, tip_offset, prior_cutter_radius, rim, is_hole)
        .into_iter()
        .next()
}

/// Plan a deburring pass: every rim handed in, flank-offset into open air for flat-tipped cones.
pub fn plan(req: &DeburrRequest<'_>) -> Result<DeburrReport> {
    plan_with_spans(req, &[])
}

/// Pre-cleared, open cutter-centre paths for one closed source rim.
#[derive(Clone, Debug)]
pub struct OpenSpans {
    pub depth: f64,
    pub air_drop: f64,
    pub paths: Vec<Vec<P2>>,
}

pub fn plan_with_spans(req: &DeburrRequest<'_>, trimmed: &[(usize, OpenSpans)]) -> Result<DeburrReport> {
    let tool = req.tool;
    let settings = req.settings;
    // **The shape has to be one that makes a bevel.** A flat has no flank: it cuts a slot of its own
    // width at any depth, so a "0.5 mm break" on a flat is a 0.5 mm step with the arris still
    // standing on both sides of it.
    if matches!(tool.kind, crate::tool::ToolType::Flat | crate::tool::ToolType::Bull | crate::tool::ToolType::Drill) {
        return Err(Error::config(format!(
            "{}: {} is a {} — a flat-ended cutter leaves a square-bottomed slot and no bevel, whatever \
             depth it is sent to. Deburring needs a flank that slopes back to its point: mount a V-bit or \
             a chamfer mill (`kind: \"chamfer\"`, with a tip angle), or a ball nose (`kind: \"ball\"`)",
            req.id,
            tool.id,
            tool.kind.as_str()
        )));
    }
    if !req.width.is_finite() || req.width <= 0.0 {
        return Err(Error::config(format!(
            "{}: the edge break is a width in millimetres — how much material comes off across the corner — \
             so it is positive, got {}",
            req.id, req.width
        )));
    }
    let top_leg_req = req.width / 2.0;
    let base_offset = match req.tip_offset {
        Some(v) => {
            if !v.is_finite() || v < 0.0 {
                return Err(Error::config(format!(
                    "{}: tip_offset must be finite and non-negative, got {v}",
                    req.id
                )));
            }
            if tool.is_cone() { v } else { 0.0 }
        }
        None => tool.default_chamfer_tip_offset(top_leg_req),
    };
    let Some(base_depth) = tool.edge_break_depth_at_offset(req.width, base_offset) else {
        return Err(Error::config(format!(
            "{}: {} cannot cut a {:.3} mm edge break: {}",
            req.id, tool.id, req.width, break_limit(tool)
        )));
    };
    let mut findings: Vec<String> = Vec::new();
    // A break past where the flank reaches the cutter's waist is a groove whose walls have stopped
    // sloping: the arris starts to be left standing, and saying the bevel is any deeper would be a
    // lie about the walls.
    if let (Some(waist), true) = (tool.cone_depth(), tool.is_cone()) {
        if base_depth > waist + EPS_MM {
            findings.push(format!(
                "a {:.3} mm break on tool {} needs {base_depth:.3} mm of depth, and its cone reaches its Ø{:.3} mm \
                 waist {waist:.3} mm below the point: past that the flank is a cylinder and the bevel is \
                 {:.3} mm deep however much deeper the pass goes",
                req.width, tool.id, tool.diameter, waist
            ));
        }
    }
    for (idx, ring) in req.rims.iter().enumerate() {
        if ring.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
            return Err(Error::geometry(format!(
                "{}: rim {} contains a non-finite coordinate",
                req.id,
                idx + 1
            )));
        }
    }
    let raw_rims: Vec<(usize, Vec<P2>)> = req
        .rims
        .iter()
        .enumerate()
        .filter(|(_, r)| {
            let n = r.len();
            n >= 3 && r.iter().zip(r.iter().cycle().skip(1)).take(n).map(|(a, b)| a.dist(*b)).sum::<f64>() > EPS_MM
        })
        .map(|(i, r)| (i, r.clone()))
        .collect();
    if raw_rims.is_empty() {
        return Err(Error::geometry(format!(
            "{}: there is no rim to break — every line handed in is shorter than a micron, so there is \
             nothing for the cutter to follow",
            req.id
        )));
    }
    if let Some(surfaces) = req.rim_surfaces {
        if surfaces.len() != req.rims.len() {
            return Err(Error::config(format!(
                "{}: rim_surfaces length ({}) does not match rims length ({})",
                req.id,
                surfaces.len(),
                req.rims.len()
            )));
        }
        if let Some((i, &z)) = surfaces.iter().enumerate().find(|(_, z)| !z.is_finite()) {
            return Err(Error::config(format!(
                "{}: rim_surfaces[{i}] is not finite ({z})",
                req.id
            )));
        }
    }
    // The default surface the pass starts on when no per-rim surface is given.
    let default_surface = if req.reach.surface.is_finite() { req.reach.surface } else { 0.0 };
    // Prepare per-rim paths with explicit hole/outer classification and per-rim elevation so
    // `Region::new` CCW normalisation never flips a hole's air-side offset outward into solid
    // metal, and multi-level deburrs cut each rim at its own upper face Z.
    let mut prepared: Vec<(usize, Vec<P2>, f64, f64, f64)> = Vec::with_capacity(raw_rims.len());
    let mut expected_loops = vec![0usize; req.rims.len()];
    for (orig_idx, ring) in &raw_rims {
        let is_hole = req
            .rim_is_hole
            .and_then(|flags| flags.get(*orig_idx).copied())
            .unwrap_or_else(|| polygon_signed_area(ring) < 0.0);
        let rim_surface = req
            .rim_surfaces
            .and_then(|s| s.get(*orig_idx).copied())
            .filter(|z| z.is_finite())
            .unwrap_or(default_surface);
        if let Some((_, spans)) = trimmed.iter().find(|(i, _)| i == orig_idx) {
            if !spans.depth.is_finite() || spans.depth <= 0.0 || !(0.0..spans.depth).contains(&spans.air_drop)
                || spans.paths.is_empty() || spans.paths.iter().any(|path| {
                    path.len() < 2 || path.iter().any(|p| !p.x.is_finite() || !p.y.is_finite())
                })
            {
                return Err(Error::geometry(format!("{}: invalid open deburr span", req.id)));
            }
            expected_loops[*orig_idx] = 1;
            prepared.push((*orig_idx, ring.clone(), spans.depth, spans.air_drop, rim_surface));
            continue;
        }
        for (lp, rim_depth, air_drop) in offset_rims_for(
            tool,
            req.width,
            req.tip_offset,
            req.prior_cutter_radius,
            ring,
            is_hole,
        ) {
            if let Some(slot) = expected_loops.get_mut(*orig_idx) {
                *slot += 1;
            }
            prepared.push((*orig_idx, lp, rim_depth, air_drop, rim_surface));
        }
    }
    if prepared.is_empty() {
        return Err(Error::geometry(format!(
            "{}: no rim given is long enough to follow",
            req.id
        )));
    }
    let max_depth = prepared.iter().map(|(_, _, d, _, _)| *d).fold(0.0_f64, f64::max);
    let depth = max_depth;
    let floor = prepared
        .iter()
        .map(|(_, _, d, _, surf)| *surf - *d)
        .fold(f64::INFINITY, f64::min);
    check(&req.id, tool, &settings, floor, Reach { clearance: 0.0, ..req.reach })?;
    let ramp = match req.entry {
        EntryMode::Plunge => false,
        EntryMode::Ramp => true,
        EntryMode::Auto => !allows_plunge(&req.material),
        EntryMode::Helix => {
            return Err(Error::config(format!(
                "{}: a deburr follows a rim and there is no area to spiral down in — give `ramp` \
                 (descend along the rim) or `plunge`",
                req.id
            )))
        }
    };
    let mut total_length = 0.0;
    let mut b = PathBuilder::new(settings, floor);
    b.retract()?;
    let mut cut = 0usize;
    let mut emitted_loops = vec![0usize; req.rims.len()];
    // Nearest-neighbour between rims, grouped highest elevation first so multi-level deburrs
    // cleanly finish upper faces before descending to lower shelves.
    let mut order: Vec<usize> = (0..prepared.len()).collect();
    let mut at = req.incoming.unwrap_or(P2::ORIGIN);
    let mut walked: Vec<usize> = Vec::with_capacity(prepared.len());
    while !order.is_empty() {
        let (k, _) = order
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b_idx)| {
                // Bucket into discrete 0.05 mm bands so ordering is strictly transitive.
                let ba = prepared.get(**a).map_or(i64::MIN, |(_, _, _, _, s)| (*s / 0.05).round() as i64);
                let bb = prepared.get(**b_idx).map_or(i64::MIN, |(_, _, _, _, s)| (*s / 0.05).round() as i64);
                if ba != bb {
                    return bb.cmp(&ba);
                }
                let da = prepared.get(**a).and_then(|(_, p, _, _, _)| p.first()).map_or(f64::INFINITY, |p| p.dist(at));
                let db = prepared.get(**b_idx).and_then(|(_, p, _, _, _)| p.first()).map_or(f64::INFINITY, |p| p.dist(at));
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .unwrap_or((0, &0));
        let index = order.remove(k);
        walked.push(index);
        let Some((src_idx, ring, rim_depth, air_drop, rim_surface)) = prepared.get(index) else {
            continue;
        };
        let rim_floor = *rim_surface - *rim_depth;
        let start_z = *rim_surface - *air_drop;
        let open = trimmed.iter().find(|(i, _)| i == src_idx);
        // Prepared rims have material on the left. On a left turn, refitting
        // an arc lets downstream chords shortcut into the bevel (up to 0.05 mm
        // in simulation). Keep the 0.005 mm simplified path on those rims.
        // Clockwise holes can still use arcs: their chords fall into air.
        let n = ring.len();
        let fit = req.arcs && trimmed.is_empty() && (0..n).all(|i| {
            let a = ring[i];
            let b = ring[(i + 1) % n];
            let c = ring[(i + 2) % n];
            (b - a).perp().dot(c - b) <= 0.0
        });
        b = b.with_arc_fitting(fit);
        let mut pts = ring.clone();
        let split = if let Some((_, spans)) = open {
            Some(spans.paths.clone())
        } else {
            if let Some(&first) = pts.first() {
                if pts.last().is_some_and(|p| first.dist(*p) > 1e-3) {
                    pts.push(first);
                }
            }
            pts = simplify_closed_rim(&pts, 0.005);
            split_rim_around_tabs(&pts, rim_floor, tool, &req.tab_keepouts)
        };
        if let Some(arcs) = split {
            if arcs.is_empty() {
                continue;
            }
            let levels = z_levels_from(start_z, rim_floor, settings.stepdown)?;
            for arc in &arcs {
                emit_open_span(&mut b, req, arc, &levels, start_z, *air_drop, ramp, open.is_some())?;
                total_length += polyline_length(arc);
                if let Some(&end) = arc.last() {
                    at = end;
                }
            }
            emitted_loops[*src_idx] += 1;
            cut += 1;
            continue;
        }
        total_length += loop_length(ring);
        let Some(&start) = pts.first() else {
            continue;
        };
        at = start;
        b.hop_to(start)?;
        let levels = z_levels_from(start_z, rim_floor, settings.stepdown)?;
        let mut prev = start_z;
        if ramp && *air_drop > 1e-4 {
            b.plunge_to(start_z)?;
        }
        for z in &levels {
            if ramp {
                // Descend along the rim itself for `len` mm, then finish the remaining arc of the
                // loop at full depth `*z` and clean up only the ramp zone — never walking the full
                // perimeter twice.
                let perim = loop_length(&pts).max(0.01);
                let len = (-(z - prev) / req.ramp_angle_deg.to_radians().tan()).clamp(0.01, perim);
                let (rest, overlap) = descend_along(&mut b, &pts, prev, *z, len)?;
                if rest.len() >= 2 {
                    b.feed_polyline(&rest, *z)?;
                }
                if overlap.len() >= 2 {
                    b.feed_polyline(&overlap, *z)?;
                }
                // If another Z-level follows, rotate `pts` to start where the cutter now stands
                // (the end of `overlap`) so the next ramp continues seamlessly without a jump.
                if let Some(&end_pt) = overlap.last() {
                    if pts.first().is_some_and(|&p0| end_pt.dist(p0) > 1e-6) && rest.len() >= 2 {
                        let mut next_pts = Vec::with_capacity(rest.len() + overlap.len());
                        next_pts.extend_from_slice(&rest);
                        if let Some(tail) = overlap.get(1..) {
                            next_pts.extend_from_slice(tail);
                        }
                        pts = next_pts;
                    }
                }
            } else {
                if prev > *z + 1e-9 {
                    b.lift_to_safe()?;
                    b.hop_to(start)?;
                }
                b.plunge_to(*z)?;
                b.feed_polyline(&pts, *z)?;
            }
            prev = *z;
        }
        if let Some(slot) = emitted_loops.get_mut(*src_idx) {
            *slot += 1;
        }
        cut += 1;
    }
    b.retract()?;
    b.validate()?;
    if cut == 0 {
        return Err(Error::geometry(format!("{}: no rim given is long enough to follow", req.id)));
    }
    let skipped_rim_indices: Vec<usize> = emitted_loops
        .iter()
        .enumerate()
        .filter_map(|(i, &hit)| (hit == 0).then_some(i))
        .collect();
    let incomplete_rim_indices: Vec<usize> = expected_loops
        .iter()
        .zip(emitted_loops.iter())
        .enumerate()
        .filter_map(|(i, (&exp, &got))| (exp == 0 || got < exp).then_some(i))
        .collect();
    let (top_leg, wall_leg) = tool
        .edge_break_legs_at_offset(req.width, base_offset)
        .unwrap_or((req.width / 2.0, depth));
    Ok(DeburrReport {
        operation: finish(&req.id, OpType::Deburr, tool, settings, b.into_segments()),
        depth,
        width: req.width,
        top_leg,
        wall_leg,
        rims: cut,
        length: total_length,
        findings,
        skipped_rim_indices,
        incomplete_rim_indices,
    })
}

#[allow(clippy::too_many_arguments)]
fn emit_open_span(
    b: &mut PathBuilder,
    req: &DeburrRequest<'_>,
    arc: &[P2],
    levels: &[f64],
    start_z: f64,
    air_drop: f64,
    ramp: bool,
    trimmed: bool,
) -> Result<()> {
    let Some(&arc_start) = arc.first() else { return Ok(()) };
    let mut prev = start_z;
    for (li, z) in levels.iter().enumerate() {
        if ramp {
            // Reverse-ramp entry: hop to `mid` (`len` mm along `arc`), descend along
            // `mid -> arc[0]` to reach full depth `*z` at `arc[0]`, then walk `arc`
            // ONCE at `*z` (cleaning the ramp wedge and cutting the rest with zero
            // repeated air laps).
            let arc_len = polyline_length(&arc).max(0.01);
            let needed = (prev - z) / req.ramp_angle_deg.to_radians().tan();
            if trimmed && (!needed.is_finite() || needed > arc_len || needed <= 0.0) {
                return Err(Error::geometry(format!("{}: open span too short for ramp", req.id)));
            }
            let len = if trimmed { needed } else { needed.clamp(0.01, (arc_len * 0.45).max(0.01)) };
            let mut ramp_rev = prefix_polyline(arc, len);
            ramp_rev.reverse();
            let entry_pt = ramp_rev.first().copied().unwrap_or(arc_start);
            b.hop_to(entry_pt)?;
            if li == 0 && air_drop > 1e-4 {
                b.plunge_to(start_z)?;
            }
            let _ = descend_along(b, &ramp_rev, prev, *z, polyline_length(&ramp_rev).max(0.01))?;
            b.feed_polyline(arc, *z)?;
        } else {
            b.hop_to(arc_start)?;
            b.plunge_to(*z)?;
            b.feed_polyline(arc, *z)?;
        }
        prev = *z;
    }
    Ok(())
}

/// The closed length of a rim, mm.
fn loop_length(pts: &[P2]) -> f64 {
    let n = pts.len();
    if n < 2 {
        return 0.0;
    }
    (0..n).map(|i| pts[i].dist(pts[(i + 1) % n])).sum()
}

/// Why a cutter cannot cut the break that was asked for, in words that name what to mount.
fn break_limit(tool: &Tool) -> String {
    match tool.kind {
        crate::tool::ToolType::Cone => {
            let tip = tool.tip_diameter;
            if tip > 0.0 {
                format!(
                    "a cone's groove is at least its Ø{tip:.3} mm tip flat wide the moment it touches, and the \
                     break asked for is narrower than that"
                )
            } else {
                "the cone has no usable tip angle, so the depth a break needs cannot be derived".to_string()
            }
        }
        crate::tool::ToolType::Ball => format!(
            "a ball nose can break an edge at most its own radius {:0.3} mm deep, which is a {:.3} mm groove",
            tool.radius(),
            tool.diameter
        ),
        other => format!("a {} has no flank that slopes back to its point", other.as_str()),
    }
}

/// Cut the first `len` millimetres of `pts` while descending from `from_z` to `to_z`.
///
/// Returns `(rest, overlap)` where `rest` is the remainder of the closed loop from the ramp's end
/// back to `pts[0]`, and `overlap` is the ramp zone from `pts[0]` to the ramp's end that must be
/// re-cut at full depth `to_z`.
fn descend_along(
    b: &mut PathBuilder,
    pts: &[P2],
    from_z: f64,
    to_z: f64,
    len: f64,
) -> Result<(Vec<P2>, Vec<P2>)> {
    b.feed_to(P3::at(pts[0], from_z), b.settings().feed)?;
    let mut walked = 0.0_f64;
    let mut overlap = vec![pts[0]];
    for (idx, w) in pts.windows(2).enumerate() {
        let (a, c) = (w[0], w[1]);
        let seg = a.dist(c);
        if seg <= EPS_MM {
            continue;
        }
        let need = (len - walked).min(seg);
        let t = need / seg;
        let z = from_z + (to_z - from_z) * (walked + need) / len;
        if t < 1.0 - 1e-9 {
            let mid = a.lerp(c, t);
            b.feed(P3::at(mid, z))?;
            overlap.push(mid);
            let mut rest = Vec::with_capacity(pts.len() - idx);
            rest.push(mid);
            rest.extend_from_slice(&pts[idx + 1..]);
            return Ok((rest, overlap));
        }
        b.feed(P3::at(c, z))?;
        overlap.push(c);
        walked += need;
        if walked >= len - 1e-9 {
            let mut rest = Vec::with_capacity(pts.len() - idx);
            rest.extend_from_slice(&pts[idx + 1..]);
            return Ok((rest, overlap));
        }
    }
    // The ramp spanned the entire perimeter: `rest` is empty and the whole loop is the overlap.
    Ok((Vec::new(), pts.to_vec()))
}

/// Ramer–Douglas–Peucker simplification of a closed polyline (`pts[0] ≈ pts[last]`) to chord
/// tolerance `tol` mm, splitting at the vertex farthest from `pts[0]` so circular loops never
/// collapse.
fn simplify_closed_rim(pts: &[P2], tol: f64) -> Vec<P2> {
    if pts.len() <= 4 || tol <= 0.0 {
        return pts.to_vec();
    }
    let start = pts[0];
    let (far, _) = pts
        .iter()
        .enumerate()
        .skip(1)
        .take(pts.len().saturating_sub(2))
        .max_by(|(_, a), (_, b)| {
            a.dist(start)
                .partial_cmp(&b.dist(start))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap_or((1, &pts[1]));
    let mut first = rdp_open(&pts[..=far], tol);
    let second = rdp_open(&pts[far..], tol);
    if second.len() > 1 {
        first.extend_from_slice(&second[1..]);
    }
    if first.len() >= 4 {
        first
    } else {
        pts.to_vec()
    }
}

fn rdp_open(pts: &[P2], tol: f64) -> Vec<P2> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let a = pts[0];
    let b = pts[pts.len() - 1];
    let mut max_d = 0.0_f64;
    let mut max_i = 0usize;
    for (i, &p) in pts.iter().enumerate().take(pts.len() - 1).skip(1) {
        let d = point_to_segment_dist(p, a, b);
        if d > max_d {
            max_d = d;
            max_i = i;
        }
    }
    if max_d > tol {
        let mut left = rdp_open(&pts[..=max_i], tol);
        let right = rdp_open(&pts[max_i..], tol);
        left.pop();
        left.extend(right);
        left
    } else {
        vec![a, b]
    }
}

/// Distance from point `p` to one [`TabKeepout`] bridge or capsule segment, mm.
pub fn dist_to_tab_keepout(p: P2, tab: &TabKeepout) -> f64 {
    if tab.kerf_width > 1e-6 && tab.kerf_normal.norm() > 1e-6 {
        let seg = tab.to - tab.from;
        let len = seg.norm();
        if len > 1e-9 {
            let u = P2::new(seg.x / len, seg.y / len);
            let n_len = tab.kerf_normal.norm();
            let n = P2::new(tab.kerf_normal.x / n_len, tab.kerf_normal.y / n_len);
            let rel = p - tab.from;
            let along = rel.dot(u);
            let across = rel.dot(n);
            let dx = if along < 0.0 {
                -along
            } else if along > len {
                along - len
            } else {
                0.0
            };
            let dy = if across < 0.0 {
                -across
            } else if across > tab.kerf_width {
                across - tab.kerf_width
            } else {
                0.0
            };
            return dx.hypot(dy);
        }
    }
    point_to_segment_dist(p, tab.from, tab.to)
}

/// Whether a rim point `p` at tip depth `z_cut` would clip any holding tab in `tabs`.
pub fn point_blocked_by_tab(
    p: P2,
    z_cut: f64,
    tool: &Tool,
    tabs: &[TabKeepout],
    extra_margin: f64,
) -> bool {
    for tab in tabs {
        if !(tab.top_z.is_finite() && tab.radius.is_finite()) || z_cut >= tab.top_z - 1e-4 {
            continue;
        }
        let h = (tab.top_z - z_cut).max(0.0);
        let tool_r = tool.half_width_at(h).unwrap_or_else(|| tool.radius());
        let clear = tab.radius + tool_r + extra_margin;
        if dist_to_tab_keepout(p, tab) <= clear {
            return true;
        }
    }
    false
}

/// Split a closed rim polyline around any holding tabs whose `top_z` stands above `z_cut`.
/// Returns `None` when no active tab intersects the rim (so the standard closed-loop path runs).
fn split_rim_around_tabs(
    pts: &[P2],
    z_cut: f64,
    tool: &Tool,
    tabs: &[TabKeepout],
) -> Option<Vec<Vec<P2>>> {
    if tabs.is_empty() || !tabs.iter().any(|t| t.top_z.is_finite() && z_cut < t.top_z - 1e-4) {
        return None;
    }
    if pts.len() < 3 {
        return None;
    }
    // Densify closed loop into <= 0.25 mm samples so tab clearance crossings are accurate.
    let mut dense: Vec<P2> = Vec::new();
    let count = if pts.first().is_some_and(|a| a.dist(pts.last().copied().unwrap_or(*a)) <= 1e-6) {
        pts.len() - 1
    } else {
        pts.len()
    };
    if count < 2 {
        return None;
    }
    for i in 0..count {
        let a = pts[i];
        let b = pts[(i + 1) % count];
        let d = a.dist(b);
        if d <= 1e-9 {
            continue;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let steps = (d / 0.25).ceil().max(1.0) as usize;
        for s in 0..steps {
            dense.push(a.lerp(b, s as f64 / steps as f64));
        }
    }
    if dense.len() < 3 {
        return None;
    }
    let blocked: Vec<bool> = dense
        .iter()
        .map(|&p| point_blocked_by_tab(p, z_cut, tool, tabs, 0.15))
        .collect();
    let first_blocked = blocked.iter().position(|&b| b)?;
    let n = dense.len();
    let mut arcs: Vec<Vec<P2>> = Vec::new();
    let mut cur: Vec<P2> = Vec::new();
    for step in 0..n {
        let idx = (first_blocked + step) % n;
        if blocked[idx] {
            if cur.len() >= 2 {
                let simp = rdp_open(&cur, 0.005);
                if simp.len() >= 2 && polyline_length(&simp) >= 0.20 {
                    arcs.push(simp);
                }
            }
            cur.clear();
        } else {
            cur.push(dense[idx]);
        }
    }
    if cur.len() >= 2 {
        let simp = rdp_open(&cur, 0.005);
        if simp.len() >= 2 && polyline_length(&simp) >= 0.20 {
            arcs.push(simp);
        }
    }
    Some(arcs)
}

fn prefix_polyline(pts: &[P2], len: f64) -> Vec<P2> {
    if pts.is_empty() {
        return Vec::new();
    }
    let mut out = vec![pts[0]];
    let mut walked = 0.0_f64;
    for w in pts.windows(2) {
        let (a, c) = (w[0], w[1]);
        let seg = a.dist(c);
        if seg <= EPS_MM {
            continue;
        }
        if walked + seg >= len - 1e-9 {
            let t = ((len - walked) / seg).clamp(0.0, 1.0);
            out.push(a.lerp(c, t));
            return out;
        }
        out.push(c);
        walked += seg;
    }
    out
}

fn polyline_length(pts: &[P2]) -> f64 {
    pts.windows(2).map(|w| w[0].dist(w[1])).sum()
}

fn point_to_segment_dist(p: P2, a: P2, b: P2) -> f64 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-18 {
        return p.dist(a);
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0);
    p.dist(P2::new(a.x + dx * t, a.y + dy * t))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::region::Region;

    fn vbit() -> Tool {
        // The sharp 90° V-bit the relation is written for. A real chamfer mill has a small flat at
        // its point, which the same relation subtracts (`depth = (w/2 − tip_radius) / tan(θ/2)`);
        // `tool.rs` holds that case.
        Tool::cone("T2", 6.0, 90.0, 0.0)
    }

    fn ball() -> Tool {
        let mut t = Tool::new("T3", crate::tool::ToolType::Ball, 3.175);
        t.rpm = 12_000.0;
        t
    }

    fn settings() -> Settings {
        Settings { stepover: 0.5, stepdown: 2.0, feed: 600.0, plunge: 200.0, ..Settings::default() }
    }

    /// A square rim of `side` mm at the origin, as the closed polyline a cut leaves.
    fn square(side: f64) -> Region {
        Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(side, side)))
    }

    fn rims(rxs: &[Region]) -> Vec<Vec<P2>> {
        rxs.iter().map(|r| r.loops()[0].to_vec()).collect()
    }

    /// **The relation the card states, on a 90° bit**: a 0.5 mm break is `0.5 / (2·tan45°)` = 0.25 mm
    /// deep, and the pass is planned at exactly that Z.
    #[test]
    fn a_half_millimetre_break_on_a_ninety_degree_bit_is_a_quarter_millimetre_deep() {
        let t = vbit();
        let sq = square(10.0);
        let r = rims(&[sq]);
        let mut req = DeburrRequest::new("d", &t, settings(), &r, 0.5);
        req.entry = EntryMode::Ramp;
        let report = plan(&req).expect("a deburr pass");
        assert!((report.depth - 0.25).abs() < 1e-9, "0.5 mm break at 90°: {} mm", report.depth);
        assert!((report.width - 0.5).abs() < 1e-9);
        // The top face loses `width/2`; the wall loses the depth.
        assert!((report.top_leg - 0.25).abs() < 1e-9, "{}", report.top_leg);
        assert!((report.wall_leg - 0.25).abs() < 1e-9, "{}", report.wall_leg);
        let lowest = report.operation.min_z();
        assert!((lowest + 0.25).abs() < 1e-9, "the program reaches -0.25, not {lowest}");
        assert!(report.operation.segments.iter().all(|s| s.to()[2] >= -0.25 - 1e-9), "and never deeper");
        assert_eq!(report.operation.kind, OpType::Deburr, "the post must name it for what it is");
    }

    /// The tip rides the rim: the planned X/Y is the rim's own line, with no offset into the
    /// material. An offset would cut a slot beside the arris and leave the arris standing.
    #[test]
    fn the_tip_runs_on_the_rim_and_not_beside_it() {
        let t = vbit();
        let sq = square(10.0);
        let r = rims(&[sq.clone()]);
        let mut req = DeburrRequest::new("d", &t, settings(), &r, 0.5);
        req.entry = EntryMode::Plunge;
        let report = plan(&req).expect("a deburr pass");
        let rim: Vec<P2> = sq.loops()[0].to_vec();
        for p in [P2::new(0.0, 0.0), P2::new(10.0, 0.0), P2::new(10.0, 10.0), P2::new(0.0, 10.0)] {
            let nearest = rim.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min);
            assert!(nearest <= 1e-9, "the rim passes through {p:?}");
        }
        // Every cutting move is within a hair of the rim's box — the path is the rim's box.
        let mut on_line = 0usize;
        for s in &report.operation.segments {
            let to = s.to();
            let nearest = rim.iter().map(|q| q.dist(P2::new(to[0], to[1]))).fold(f64::INFINITY, f64::min);
            if to[2] < -1e-9 && nearest < 1e-6 {
                on_line += 1;
            }
        }
        assert!(on_line >= 4, "the cutting moves run along the rim's own edges: {on_line}");
    }

    /// A ball nose's depth is the chord's sagitta, not the cone's relation: `r − sqrt(r² − (w/2)²)`.
    #[test]
    fn a_ball_nose_breaks_the_edge_at_its_own_sagitta() {
        let t = ball();
        let sq = square(10.0);
        let r = rims(&[sq]);
        let report = plan(&DeburrRequest::new("d", &t, settings(), &r, 0.5)).expect("a ball deburr");
        let rad = t.radius();
        let want = rad - (rad * rad - 0.25 * 0.25).sqrt();
        assert!((report.depth - want).abs() < 1e-9, "a ball's 0.5 mm break is {want} mm deep, not {}", report.depth);
        assert!(report.depth < 0.25, "and it is shallower than a 90° V-bit's for the same width");
    }

    /// A flat cutter is refused by name, with the shape to mount — a flat "deburr" is a slot.
    #[test]
    fn a_flat_cutter_is_refused_and_told_what_to_mount() {
        let t = Tool::default_flat();
        let sq = square(10.0);
        let r = rims(&[sq]);
        let e = plan(&DeburrRequest::new("d", &t, settings(), &r, 0.5)).expect_err("a flat cannot chamfer");
        let words = e.to_string();
        assert!(words.contains("square-bottomed slot"), "{words}");
        assert!(words.contains("V-bit") && words.contains("ball nose"), "it names what to mount: {words}");
    }

    #[test]
    fn a_break_wider_than_the_ball_is_refused() {
        let t = ball();
        let sq = square(10.0);
        let r = rims(&[sq]);
        let e = plan(&DeburrRequest::new("d", &t, settings(), &r, 9.0)).expect_err("wider than the ball");
        assert!(e.to_string().contains("edge break"), "{e}");
    }

    /// Every rim gets cut, and the pass between two of them is a rapid: a deburr on forty hole rims
    /// is forty bevels and thirty-nine hops.
    #[test]
    fn every_rim_handed_in_is_broken() {
        let t = vbit();
        let a = square(10.0);
        let second = Region::rect(Bounds::new(P2::new(20.0, 0.0), P2::new(26.0, 6.0)));
        let r = rims(&[a, second]);
        let report = plan(&DeburrRequest::new("d", &t, settings(), &r, 0.5)).expect("two rims");
        assert_eq!(report.rims, 2);
    }

    /// The rims are cut nearest-first, so a job does not fly across the part and back.
    #[test]
    fn the_rims_are_cut_in_the_order_nearest_the_last_one() {
        let t = vbit();
        let near = Region::rect(Bounds::new(P2::new(0.0, 0.0), P2::new(4.0, 4.0)));
        let far = Region::rect(Bounds::new(P2::new(50.0, 0.0), P2::new(54.0, 4.0)));
        let mid = Region::rect(Bounds::new(P2::new(10.0, 0.0), P2::new(14.0, 4.0)));
        let r = rims(&[far, near, mid]);
        let report = plan(&DeburrRequest::new("d", &t, settings(), &r, 0.5)).expect("three rims");
        assert_eq!(report.rims, 3);
        // Where each rim's cut begins, in the order the path visits them: the cutter starts at the
        // near square's first vertex and walks outward rather than flying to the far one first.
        let mut starts: Vec<f64> = Vec::new();
        let mut on_a_rim = false;
        for s in &report.operation.segments {
            let to = s.to();
            let cutting = to[2] < -1e-9;
            if cutting && !on_a_rim {
                starts.push(to[0]);
            }
            on_a_rim = cutting;
        }
        assert!(starts.len() >= 3, "three rims, three starts: {starts:?}");
        assert!(starts[0] <= starts[1] + 1e-6 && starts[1] <= starts[2] + 1e-6, "nearest first, outwards: {starts:?}");
    }

    #[test]
    fn ramp_deburr_does_not_double_walk_the_whole_rim() {
        let t = vbit();
        let sq = square(10.0); // 40 mm perimeter
        let r = rims(&[sq]);
        let mut req = DeburrRequest::new("d", &t, settings(), &r, 0.5); // 0.25 mm deep, 5° ramp ≈ 2.86 mm
        req.entry = EntryMode::Ramp;
        req.ramp_angle_deg = 5.0;
        let report = plan(&req).expect("ramp deburr");
        let mut cut_xy = 0.0_f64;
        let mut prev: Option<[f64; 3]> = None;
        for seg in &report.operation.segments {
            let to = seg.to();
            if let Some(p) = prev {
                if !matches!(seg, crate::model::Segment::Rapid { .. }) {
                    cut_xy += (to[0] - p[0]).hypot(to[1] - p[1]);
                }
            }
            prev = Some(to);
        }
        // Perimeter (40 mm) + ramp overlap (~2.86 mm) ≈ 42.86 mm — never ~80 mm.
        assert!(
            cut_xy < 46.0,
            "ramp deburr should only overlap the ramp zone, not walk the 40 mm perimeter twice: {cut_xy:.2} mm"
        );
        assert!(cut_xy >= 40.0, "must still cover the full 40 mm perimeter: {cut_xy:.2} mm");
    }

    #[test]
    fn dense_rim_is_simplified_without_losing_accuracy() {
        let t = vbit();
        let n = 1000usize;
        let radius = 10.0_f64;
        let circle: Vec<P2> = (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / (n as f64);
                P2::new(radius * a.cos(), radius * a.sin())
            })
            .collect();
        let r = vec![circle];
        let mut req = DeburrRequest::new("d", &t, settings(), &r, 0.5);
        req.entry = EntryMode::Ramp;
        req.arcs = false;
        let report = plan(&req).expect("dense circle deburr");
        let feed_count = report
            .operation
            .segments
            .iter()
            .filter(|s| matches!(s, crate::model::Segment::Feed { .. }))
            .count();
        assert!(
            feed_count < 200,
            "1000-point circle should simplify well below 200 feed segments, got {feed_count}"
        );
        for seg in &report.operation.segments {
            if matches!(seg, crate::model::Segment::Feed { .. }) {
                let to = seg.to();
                let r_err = (to[0].hypot(to[1]) - radius).abs();
                assert!(r_err <= 0.01, "simplified vertex drifted {r_err:.4} mm from circle");
            }
        }
    }

    #[test]
    fn deburr_hops_over_holding_tabs_instead_of_cutting_them() {
        let t = Tool::cone("T6", 3.175, 90.0, 0.10);
        let sq = square(20.0);
        let r = rims(&[sq]);
        let mut req = DeburrRequest::new("d", &t, settings(), &r, 0.20);
        req.entry = EntryMode::Ramp;
        req.arcs = false;
        // One holding tab centered on the bottom edge at (10, -1.5875) spanning x = 7..13, top_z = -0.30.
        req.tab_keepouts.push(TabKeepout::capsule(
            P2::new(7.0, -1.5875),
            P2::new(13.0, -1.5875),
            1.5875 + 0.15,
            -0.30,
        ));
        let report = plan(&req).expect("tab-hopping deburr");
        assert!(report.depth > 0.50, "flank-offset depth must remain deep: {}", report.depth);
        // Zero cutting moves may enter the tab zone below tab.top_z!
        for seg in &report.operation.segments {
            if seg.is_cut() {
                let to = seg.to();
                if to[2] < -0.30 - 1e-4 {
                    let p = P2::new(to[0], to[1]);
                    let d = point_to_segment_dist(p, P2::new(7.0, -1.5875), P2::new(13.0, -1.5875));
                    assert!(
                        d > 1.5875 + 0.15,
                        "cutting move at {to:?} entered holding tab (d={d:.3}) below top_z=-0.30!"
                    );
                }
            }
        }
        // Finding 6: open-arc ramped deburr must NOT walk the ramp zone 3 times (no pure air lap).
        // Total perimeter is ~80 mm; one 6 mm tab skips ~10 mm, leaving ~70 mm of arc.
        // Single-pass reverse ramp adds only ~ramp_len (~10 mm), never 2*ramp_len.
        let feed_len = report.operation.feed_length();
        assert!(
            feed_len < 92.0,
            "open-arc ramped deburr feed_length {feed_len:.2} mm has repeated air laps!"
        );
    }

    #[test]
    fn hole_deburr_with_prior_cutter_radius_offsets_inward_never_outward() {
        // Finding 1 regression: CW hole rim + prior_cutter_radius MUST NOT lose CW winding through
        // `Region::new` and offset outward into solid metal!
        let t6 = Tool::cone("T6", 3.175, 90.0, 0.20);
        for (r_bore, r_prior) in [(1.10_f64, 0.80_f64), (0.80, 0.80), (5.0, 1.5875)] {
            let n = 64usize;
            let mut cw_hole: Vec<P2> = (0..n)
                .map(|i| {
                    let a = -std::f64::consts::TAU * (i as f64) / (n as f64);
                    P2::new(r_bore * a.cos(), r_bore * a.sin())
                })
                .collect();
            assert!(polygon_signed_area(&cw_hole) < 0.0, "hole input must be CW");
            let filleted = filleted_rim_for(&cw_hole, Some(r_prior)).expect("filleted hole");
            assert!(
                polygon_signed_area(&filleted) < 0.0,
                "filleted_rim_for lost CW hole winding for R={r_bore}, r_prior={r_prior}!"
            );
            let rims = vec![cw_hole.clone()];
            let is_hole = [true];
            let mut req = DeburrRequest::new("hole-deburr", &t6, settings(), &rims, 0.25);
            req.rim_is_hole = Some(&is_hole);
            req.prior_cutter_radius = Some(r_prior);
            req.arcs = false;
            let rep = plan(&req).expect("hole deburr plans");
            let max_r = rep
                .operation
                .segments
                .iter()
                .filter(|s| s.is_cut() && s.to()[2] < -0.05)
                .map(|s| {
                    let p = s.to();
                    p[0].hypot(p[1])
                })
                .fold(0.0_f64, f64::max);
            assert!(
                max_r < r_bore - 0.10,
                "hole R={r_bore} with prior_r={r_prior} deburred at r={max_r:.4} (must be < {:.4}, INSIDE bore!)",
                r_bore - 0.10
            );
            // Also verify explicit `rim_is_hole = Some(&[true])` overrides even an accidentally CCW input!
            cw_hole.reverse();
            let rims_ccw = vec![cw_hole];
            let mut req2 = DeburrRequest::new("hole-deburr-explicit", &t6, settings(), &rims_ccw, 0.25);
            req2.rim_is_hole = Some(&is_hole);
            req2.prior_cutter_radius = Some(r_prior);
            req2.arcs = false;
            let rep2 = plan(&req2).expect("explicit hole deburr plans");
            let max_r2 = rep2
                .operation
                .segments
                .iter()
                .filter(|s| s.is_cut() && s.to()[2] < -0.05)
                .map(|s| {
                    let p = s.to();
                    p[0].hypot(p[1])
                })
                .fold(0.0_f64, f64::max);
            assert!(
                max_r2 < r_bore - 0.10,
                "explicit is_hole=true on CCW input R={r_bore} deburred at r={max_r2:.4}!"
            );
        }
    }

    #[test]
    fn dumbbell_hole_split_by_erosion_keeps_both_lobes() {
        // Two 10x10 square lobes connected by a 0.6 mm neck: eroding by 0.5 mm splits into 2 loops;
        // both lobes must be preserved by `offset_rims_for`!
        let dumbbell_cw = vec![
            P2::new(-12.0, -5.0),
            P2::new(-12.0, 5.0),
            P2::new(-2.0, 5.0),
            P2::new(-2.0, 0.3),
            P2::new(2.0, 0.3),
            P2::new(2.0, 5.0),
            P2::new(12.0, 5.0),
            P2::new(12.0, -5.0),
            P2::new(2.0, -5.0),
            P2::new(2.0, -0.3),
            P2::new(-2.0, -0.3),
            P2::new(-2.0, -5.0),
        ];
        assert!(polygon_signed_area(&dumbbell_cw) < 0.0);
        let t6 = Tool::cone("T6", 3.175, 90.0, 0.20);
        let offsets = offset_rims_for(&t6, 0.25, Some(0.50), None, &dumbbell_cw, true);
        assert_eq!(
            offsets.len(),
            2,
            "erosion split of a dumbbell hole must keep BOTH lobes, got {}",
            offsets.len()
        );
    }

    #[test]
    fn deburr_rejects_non_finite_coordinates() {
        let tool = Tool::cone("T2", 6.0, 90.0, 0.0);
        let settings = Settings::default();
        let bad_rims = vec![vec![
            P2::new(0.0, 0.0),
            P2::new(f64::NAN, 0.0),
            P2::new(5.0, 5.0),
            P2::new(0.0, 5.0),
        ]];
        let req = DeburrRequest::new("db-nan", &tool, settings, &bad_rims, 0.4);
        let err = plan(&req).expect_err("NaN vertex must be rejected");
        assert!(err.to_string().contains("non-finite"), "{err}");
    }

    #[test]
    fn deburr_multi_level_rim_surfaces_cuts_each_at_own_z() {
        let tool = Tool::cone("T2", 6.0, 90.0, 0.0);
        let settings = Settings::default();
        let rims = vec![
            vec![P2::new(-10.0, -10.0), P2::new(-10.0, 10.0), P2::new(10.0, 10.0), P2::new(10.0, -10.0)],
            vec![P2::new(-4.0, -4.0), P2::new(-4.0, 4.0), P2::new(4.0, 4.0), P2::new(4.0, -4.0)],
        ];
        let surfaces = [0.0_f64, -3.0_f64];
        let mut req = DeburrRequest::new("db-multi", &tool, settings, &rims, 0.4);
        req.rim_surfaces = Some(&surfaces);
        req.entry = crate::entry::EntryMode::Plunge;
        let report = plan(&req).expect("multi-level deburr plans");
        // 0.4 mm width on 90° sharp cone => 0.20 mm depth => rims cut at -0.20 and -3.20.
        let mut saw_upper = false;
        let mut saw_lower = false;
        for seg in &report.operation.segments {
            if let crate::model::Segment::Feed { to, .. } = seg {
                if (to[2] - (-0.2)).abs() < 1e-3 && to[0].abs() > 8.0 {
                    saw_upper = true;
                }
                if (to[2] - (-3.2)).abs() < 1e-3 && to[0].abs() < 5.0 {
                    saw_lower = true;
                }
            }
        }
        assert!(saw_upper, "upper rim must cut at z = -0.20");
        assert!(saw_lower, "lower rim must cut at z = -3.20");
    }
}