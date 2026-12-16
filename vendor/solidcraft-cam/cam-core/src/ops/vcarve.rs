//! V-carving: a cone that follows the region's own shape down, its depth derived from the width.
//!
//! ## The geometry
//!
//! A V-bit is not a cylinder, so a V-carve is not a pocket with a different cutter. The tool's
//! width is a function of how deep its point is, and the depth that makes the groove look right is
//! the one where the cone's **upper edge meets the region's boundary** — no higher (a uniform
//! trench) and no lower (the cone cuts past the line that was drawn):
//!
//! ```text
//!     half_width(z) = tip_radius + z · tan(α/2)          the cone's outline
//!     z(R)          = (R − tip_radius) / tan(α/2)        the depth that reaches R
//! ```
//!
//! `R` at any point is the radius of the largest circle that fits in the region there — the
//! distance from that point to the nearest boundary, which is what [`Region::clearance`] measures
//! and what the medial axis is the ridge of. So the *path* of a V-carve is a family of offsets
//! and the *depth* falls out of the offset:
//!
//! * the boundary of the region eroded by `d` is the set of points exactly `d` from the boundary;
//! * cutting that boundary at `z(d)` puts the cone's edge exactly on the region's own outline;
//! * as `d` grows the eroded region shrinks, and where the region is narrow it collapses to a
//!   line — the medial axis — which is cut at the deepest `z` the width allows.
//!
//! That is why the bottom of a V-carved letter is a ridge rather than a flat: the deepest cut is
//! at the medial axis and the shallowest at the boundary, and the profile between them is the
//! cone's own.
//!
//! ## What it refuses, and what it reports
//!
//! A region narrower than the flat at the bit's point cannot be entered at all, and a V-carve that
//! quietly left it uncut would be a program that looks finished and is not. It is measured here —
//! the area of the region the tip's own circle cannot reach — and reported as a **finding** naming
//! the width and the bit. A region that is *entirely* too narrow is refused outright, because
//! there is then no carve to make.
//!
//! The depth is capped by the caller's flat depth when one is given, and a carve the cap actually
//! shortened says so too: a cap that silently flattened the bottom of every letter would be the
//! same lie in the other direction.

use crate::emit::PathBuilder;
use crate::entry::EntryMode;
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{allows_plunge, check, finish, offset_at_which_empty, Reach};
use crate::region::Region;
use crate::tool::{Settings, Tool};

/// Below this a length is not a length, mm.
const EPS_MM: f64 = 1e-6;

/// The closest two radial passes are put, mm: a finer step than this is a program nobody can
/// run for a wall nobody can see.
const MIN_STEP_MM: f64 = 1e-3;

/// One V-carve operation's request.
#[derive(Clone, Debug)]
pub struct VCarveRequest<'a> {
    pub id: String,
    /// The cone. A V-carve with anything else is refused: the depth of a flat cutter is not a
    /// function of the region it is in.
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The region the carve widens to: the letter's own closed loops, in the stock frame.
    pub region: &'a Region,
    /// The deepest this operation may cut below the surface it starts on, mm (positive). `None`
    /// is "as deep as the region's own width asks for", and then the flute length is the only
    /// limit — which is the honest one, because the width is what decides.
    pub flat_depth: Option<f64>,
    /// Radial distance between one pass and the next, mm. `None` is the operation's stepover,
    /// which is the operator's own number and the one the setup sheet prints.
    pub step: Option<f64>,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    pub material: String,
    pub arcs: bool,
    /// What the stock already is where this cut starts.
    pub reach: Reach,
}

impl<'a> VCarveRequest<'a> {
    pub fn new(id: impl Into<String>, tool: &'a Tool, settings: Settings, region: &'a Region) -> Self {
        VCarveRequest {
            id: id.into(),
            tool,
            settings,
            region,
            flat_depth: None,
            step: None,
            entry: EntryMode::Auto,
            ramp_angle_deg: crate::entry::DEFAULT_RAMP_ANGLE_DEG,
            material: "plastic".to_string(),
            arcs: true,
            reach: Reach::default(),
        }
    }
}

/// What a V-carve planned to, and what it has to say about it.
#[derive(Clone, Debug)]
pub struct VCarveReport {
    pub operation: Operation,
    /// The depth the region's own widest part asks for, mm below the surface (positive).
    pub deepest: f64,
    /// The radius of the largest circle that fits in the region, mm — the `R` in the formula that
    /// derives both numbers above, so a caller can check the arithmetic instead of trusting it.
    pub widest: f64,
    /// The deepest cut this program actually makes, mm (positive): `deepest` unless the flat
    /// depth capped it.
    pub cut_depth: f64,
    /// The depth of the first (shallowest) pass, mm (positive).
    pub shallowest: f64,
    /// How many radial passes the carve is.
    pub passes: usize,
    /// What the caller has to know: a region too narrow for the tip, a cap that flattened the
    /// bottom. Empty is a carve that is exactly what the geometry asked for.
    pub findings: Vec<String>,
}

/// Plan a V-carve: one closed pass per radial level, each at the depth its own width derives.
pub fn plan(req: &VCarveRequest<'_>) -> Result<VCarveReport> {
    let tool = req.tool;
    let settings = req.settings;
    if !tool.is_cone() {
        return Err(Error::config(format!(
            "{}: a V-carve derives its depth from the width of the region it is in, which only a \
             cone's depth does — {} is a {}, and a {} holds one depth wherever it is. Use \
             `engrave` for a constant-depth groove, or a cone tool (a V-bit, a chamfer mill, an \
             engraving bit)",
            req.id,
            tool.id,
            tool.kind.as_str(),
            tool.kind.as_str()
        )));
    }
    let Some(half) = tool.half_angle() else {
        return Err(Error::config(format!(
            "{}: tool {} is a cone with no usable included tip angle ({}), so the depth that reaches \
             a given width cannot be derived",
            req.id,
            tool.id,
            tool.tip_angle.map_or_else(|| "none".to_string(), |a| format!("{a}°"))
        )));
    };
    let tan = half.tan();
    let cot = 1.0 / tan;
    let tip_r = tool.tip_radius();
    if req.region.is_empty() || req.region.area().abs() <= EPS_MM * EPS_MM {
        return Err(Error::geometry(format!(
            "{}: there is no region to carve — a V-carve widens into the area between the loops it \
             is given, and these enclose nothing",
            req.id
        )));
    }
    if let Some(d) = req.flat_depth {
        if !d.is_finite() || d <= 0.0 {
            return Err(Error::config(format!(
                "{}: flat_depth is how deep the carve may go below the surface, in millimetres, so it \
                 is positive — got {d}",
                req.id
            )));
        }
    }
    if !req.ramp_angle_deg.is_finite() || req.ramp_angle_deg <= 0.0 || req.ramp_angle_deg >= 90.0 {
        return Err(Error::config(format!(
            "{}: ramp_angle_deg must be between 0 and 90°, got {}",
            req.id, req.ramp_angle_deg
        )));
    }
    if !tool.diameter.is_finite() || tool.diameter < MIN_STEP_MM {
        return Err(Error::config(format!(
            "{}: tool {} diameter {} mm must be finite and at least {MIN_STEP_MM} mm",
            req.id, tool.id, tool.diameter
        )));
    }
    let step = req
        .step
        .unwrap_or_else(|| settings.effective_stepover(tool))
        .clamp(MIN_STEP_MM, tool.diameter);
    let mut findings: Vec<String> = Vec::new();

    // **What the flat at the point cannot reach.** Eroding by the tip's own radius is the set of
    // places the tip can stand; growing that back by the same radius is everywhere the tip can
    // cut. What is left is the material no pass can touch at any depth, and measuring its widest
    // inscribed radius gives the width to report.
    if tip_r > EPS_MM {
        let reachable = req.region.erode(tip_r).inflate(tip_r + 1e-4);
        let left = req.region.difference(&reachable).unwrap_or_else(|_| Region::empty());
        let unreachable = left.area().abs();
        let whole = req.region.area().abs();
        // **A corner hair is not a channel.** Opening a region by the tip's radius always loses
        // the very tip of a convex corner — the disc that would have to stand there lies outside
        // the region — and the pass that wraps that corner still cuts it, because the offset curve
        // at level `L` runs on an arc of radius `L` about the corner and the cone's edge is `L`
        // wide there. What is left after the opening is therefore measured, but only a scrap as
        // large as the flat at the bit's own point is a feature the bit genuinely cannot enter;
        // anything smaller is that corner hair, and calling it uncut material would be a finding
        // about arithmetic rather than about the part.
        let smallest_feature = std::f64::consts::PI * tip_r * tip_r;
        if whole > 0.0 && unreachable > smallest_feature {
            // The width to report is the widest circle that fits in **the largest uncut feature**,
            // not in the union of everything left over: the opening leaves a hair at each convex
            // corner as well, and one measurement over the lot would answer for whichever scrap
            // happened to be widest rather than for the channel the operator has to decide about.
            let biggest = left
                .loops()
                .iter()
                .filter(|l| crate::geom::polygon_signed_area(l) > 0.0)
                .max_by(|a, b| {
                    crate::geom::polygon_signed_area(a)
                        .partial_cmp(&crate::geom::polygon_signed_area(b))
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .cloned()
                .unwrap_or_default();
            let feature = if biggest.len() >= 3 { Region::new(vec![biggest]) } else { left.clone() };
            // The offset search, not a sampled widest point: the remnant is a scrap of whatever
            // shape the opening left it in — an arm with a body's edge still on it — and sampling
            // its widest inscribed point answers for where the sample happened to land. Eroding it
            // until it is gone answers for the widest circle that **fits anywhere in it**, which is
            // the width the finding is about. It lands one micron short (an erosion by exactly the
            // inradius is a line, and a line is empty), which is why the number is stated to two
            // decimals.
            let narrow = 2.0 * offset_at_which_empty(&feature);
            let bit = describe_cone(tool);
            if unreachable >= whole * 0.999 {
                return Err(Error::geometry(format!(
                    "{}: the region is {narrow:.2} mm across at its widest and {bit}: a V-carve cannot \
                     enter it at all, and cutting it anyway would take the walls away. Narrower the \
                     tip (a smaller `tip_diameter`) or widen the feature",
                    req.id
                )));
            }
            findings.push(format!(
                "the region is {narrow:.2} mm across at its narrowest and {bit}: {:.2} mm² of it \
                 ({:.1} % of the area) is narrower than the flat at the bit's point, so no pass reaches \
                 it and it is left uncut. A tip under {narrow:.2} mm cuts it, and so does widening the \
                 feature",
                unreachable,
                100.0 * unreachable / whole
            ));
        }
    }

    // The widest half-width the region offers: the radius of the largest circle that fits in it.
    let widest = offset_at_which_empty(req.region);
    let wanted = (widest - tip_r).max(0.0) * cot;
    if wanted <= EPS_MM {
        return Err(Error::geometry(format!(
            "{}: the region is {:.3} mm across at its widest, which at {} is {} of cut — {} is the flat \
             at the bit's point and nothing is left for the cone to add",
            req.id,
            2.0 * widest,
            describe_cone(tool),
            if wanted <= EPS_MM { "no depth".to_string() } else { format!("{wanted:.3} mm") },
            format!("{:.3} mm", 2.0 * tip_r)
        )));
    }
    // The caller's flat depth caps the derived one. The cone is cut no deeper than it, so the
    // bottom of a wide letter is a flat of the width the cone is at that depth — and that is said
    // rather than left for the operator to find on the part.
    let cap = req.flat_depth.unwrap_or(f64::INFINITY).min(tool.flute_length);
    let cut_depth = wanted.min(cap);
    if wanted > cap + EPS_MM {
        let capped_by_depth = req.flat_depth.is_some_and(|d| d <= tool.flute_length);
        findings.push(if capped_by_depth {
            format!(
                "the region is {:.3} mm across at its widest, which at {} asks for a {wanted:.3} mm deep \
                 cut; flat_depth {cap:.3} mm caps it, so the bottom is a {:.3} mm wide flat instead of \
                 the point of the bit",
                2.0 * widest,
                describe_cone(tool),
                2.0 * tool.half_width_at(cap).unwrap_or(tip_r)
            )
        } else {
            format!(
                "the region is {:.3} mm across at its widest, which at {} asks for a {wanted:.3} mm deep \
                 cut; tool {} has {:.1} mm of flute, so the carve stops there and the bottom is a \
                 {:.3} mm wide flat instead of the point of the bit",
                2.0 * widest,
                describe_cone(tool),
                tool.id,
                tool.flute_length,
                2.0 * tool.half_width_at(cap).unwrap_or(tip_r)
            )
        });
    }
    // The flutes, checked against the depth the program really cuts. A V-carve's shank sits in the
    // groove it is cutting, so the wall is as far away as the groove is wide — never more than the
    // cutter's own waist, which is the clearance `cut_radius` reports at the floor.
    let floor = -cut_depth;
    if cut_depth > tool.flute_length + EPS_MM {
        return Err(Error::config(format!(
            "{}: the carve reaches {cut_depth:.2} mm below the surface, deeper than tool {}'s {:.2} mm \
             flute length: give the operation a `flat_depth` the bit can reach, or mount a longer cutter",
            req.id, tool.id, tool.flute_length
        )));
    }
    let clearance = tool.radius().max(tool.half_width_at(cut_depth).unwrap_or(tip_r)) - tool.radius();
    check(&req.id, tool, &settings, floor, Reach { clearance: clearance.max(0.0), ..req.reach })?;

    // **The passes.** Each is the region eroded to the half-width that pass reaches, cut at the
    // depth that half-width derives. Shallow first, so every later pass starts on material the
    // one before it already broke.
    //
    // The innermost pass is the medial axis, and eroding by *exactly* the region's inradius leaves
    // a line with no area at all — so the last level stands a hundredth of a millimetre inside it,
    // which is the smallest step the micron offset grid keeps. **That pass cuts at the depth the
    // region asked for**, not at the depth the hair derives: the hair is the grid's, and a carve
    // that stopped a hundredth of a millimetre short while its own note stated the full depth
    // would be a program that disagrees with itself. The overshoot at the surface is the hair —
    // 0.01 mm of the cone's flank past a line the bit's flank is within 0.01 mm of anyway.
    const AXIS_INSET_MM: f64 = 0.01;
    let axis_level = tip_r + cut_depth * tan;
    let mut deepest_level = (axis_level - AXIS_INSET_MM).max(tip_r + EPS_MM);
    let mut guard = 0;
    while req.region.erode(deepest_level).is_empty() && deepest_level > tip_r + 2.0 * MIN_STEP_MM && guard < 1000 {
        deepest_level = (deepest_level - AXIS_INSET_MM).max(tip_r + EPS_MM);
        guard += 1;
    }
    let mut levels: Vec<f64> = Vec::new();
    let mut d = tip_r + step;
    while d < deepest_level - EPS_MM && levels.len() < 100_000 {
        levels.push(d);
        d += step;
    }
    levels.push(deepest_level);
    // When `flat_depth` (or flute length) caps the carve shallower than the region's full inradius,
    // clear the flat bottom interior at constant `z = -cut_depth` all the way to the medial spine
    // so no uncut island remains in the center of a wide flat-bottomed channel.
    if wanted > cap + EPS_MM && widest > deepest_level + AXIS_INSET_MM {
        let flat_target = (widest - AXIS_INSET_MM).max(deepest_level);
        // Bound bottom cusp height <= 0.03 mm even for a sharp zero-tip V-bit:
        // cusp = (flat_step / 2 - tip_r) / tan <= 0.03  =>  flat_step <= 2 * (tip_r + 0.03 * tan).
        let flat_step = (2.0 * (tip_r + 0.03 * tan)).min(step).max(0.04_f64.min(step));
        let mut fd = deepest_level + flat_step;
        while fd < flat_target - EPS_MM && levels.len() < 100_000 {
            levels.push(fd);
            fd += flat_step;
        }
        levels.push(flat_target);
    }

    // How the cutter gets down: the same material policy every other operation runs. A V-bit in
    // plastic plunges; in aluminium it ramps.
    let ramp = match req.entry {
        EntryMode::Plunge => false,
        EntryMode::Ramp => true,
        EntryMode::Auto => !allows_plunge(&req.material),
        EntryMode::Helix => {
            return Err(Error::config(format!(
                "{}: a V-carve follows the region's own offsets, and there is no clear area to spiral \
                 down in — give `ramp` (descend along the pass) or `plunge`",
                req.id
            )))
        }
    };

    let mut b = PathBuilder::new(settings, floor).with_arc_fitting(req.arcs);
    b.retract()?;
    let mut passes = 0usize;
    let mut shallowest = f64::INFINITY;
    let mut deepest_cut = 0.0_f64;
    for (level_index, level) in levels.iter().enumerate() {
        // The depth this half-width derives. It is a function of the offset, not of the pass
        // index: that is the whole point of the operation. The last pass is the medial axis and
        // cuts at the depth the region asked for — see `AXIS_INSET_MM`.
        let last = level_index + 1 == levels.len();
        let depth = if last { cut_depth } else { ((level - tip_r) * cot).min(cut_depth).max(0.0) };
        if depth <= EPS_MM {
            continue;
        }
        // **A hundredth of a millimetre inside every level.** Eroding by exactly the level leaves a
        // line where the region is exactly that wide, and a line has no area: an arm 1 mm across
        // would have its deepest pass — the one its own width asks for — silently skipped, while the
        // same level still cut the wider body beside it, and the arm would come out a whole stepover
        // shallow of the depth its width derives. Standing just inside keeps that arm's pass. The
        // overshoot is 0.01 mm of the cone's flank past a line the flank is within 0.01 mm of
        // anyway, which is the same trade the last pass already makes at the region's widest point.
        let eroded = req.region.erode((*level - AXIS_INSET_MM).max(tip_r + EPS_MM));
        if eroded.is_empty() {
            continue;
        }
        let z = -depth;
        let mut order = eroded.loop_order_from(b.xy());
        if order.is_empty() {
            order = (0..eroded.loops().len()).collect();
        }
        for index in order {
            let Some(ring) = eroded.loops().get(index) else { continue };
            let mut pts: Vec<P2> = ring.iter().copied().filter(|p| p.x.is_finite() && p.y.is_finite()).collect();
            if pts.len() < 2 {
                continue;
            }
            // A loop that the erosion has collapsed to a line is the medial axis: cut it as the
            // line it is, from one end to the other, rather than going out and back.
            let open = pts.len() < 3 || pts.first().is_some_and(|a| a.dist(pts.last().copied().unwrap_or(*a)) > EPS_MM);
            if open {
                if pts.len() == 2 && pts[0].dist(pts[1]) <= EPS_MM {
                    continue;
                }
            } else {
                pts.push(pts[0]);
            }
            let start = pts[0];
            b.hop_to(start)?;
            if ramp {
                ramp_in(&mut b, &pts, z, req.ramp_angle_deg.max(0.5))?;
            } else {
                b.plunge_to(z)?;
                b.feed_polyline(&pts, z)?;
            }
            passes += 1;
            shallowest = shallowest.min(depth);
            deepest_cut = deepest_cut.max(depth);
        }
    }
    b.retract()?;
    b.validate()?;
    if passes == 0 {
        return Err(Error::geometry(format!(
            "{}: every offset of this region is empty before the cone reaches depth, so the carve \
             plans no move — the region is smaller than the step between passes ({step:.3} mm)",
            req.id
        )));
    }
    // **The depth the program really reaches**, not the depth it asked for: the deepest pass's own
    // derived depth, which is the region's inradius less the thousandth of a millimetre that keeps
    // the last offset non-empty. `passes > 0` is guaranteed above, so both numbers exist.
    Ok(VCarveReport {
        operation: finish(&req.id, OpType::VCarve, tool, settings, b.into_segments()),
        deepest: wanted,
        widest,
        cut_depth: deepest_cut,
        shallowest: if shallowest.is_finite() { shallowest } else { deepest_cut },
        passes,
        findings,
    })
}

/// Descend along the first stretch of a pass at `z`, so the wall is entered along the line rather
/// than plunged into at its start.
fn ramp_in(b: &mut PathBuilder, pts: &[P2], z: f64, angle_deg: f64) -> Result<()> {
    let rate = b.settings().plunge.max(b.settings().feed);
    let total: f64 = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
    let ramp_len = (-z / angle_deg.to_radians().tan()).clamp(0.01, total.max(0.01));
    let mut walked = 0.0_f64;
    b.feed_to(P3::at(pts[0], 0.0), rate)?;
    for w in pts.windows(2) {
        if walked >= ramp_len {
            b.feed(P3::at(w[1], z))?;
            continue;
        }
        let (a, c) = (w[0], w[1]);
        let seg = a.dist(c);
        if seg <= EPS_MM {
            continue;
        }
        let need = (ramp_len - walked).min(seg);
        let t = need / seg;
        let mid = a.lerp(c, t);
        let zt = z * (walked + need) / ramp_len;
        b.feed(P3::at(mid, zt.max(z)))?;
        if t < 1.0 {
            b.feed(P3::at(c, z))?;
        }
        walked += need;
    }
    Ok(())
}

/// A cone in the words a finding uses: `T1 (Ø3.175 mm at a 30° point, 0.300 mm flat)`.
fn describe_cone(tool: &Tool) -> String {
    let angle = tool.tip_angle.map_or_else(|| "no angle".to_string(), |a| format!("{a:.0}°"));
    let flat = if tool.tip_diameter > EPS_MM {
        format!(", Ø{:.3} mm flat at the point", tool.tip_diameter)
    } else {
        ", a sharp point".to_string()
    };
    format!("{} (Ø{:.3} mm at a {angle} point{flat})", tool.id, tool.diameter)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::model::Segment;

    /// A 30° V-bit with a 0.3 mm flat, out of the Makera library: `D = 3.175`, and its cone ends
    /// 5.37 mm below the point where it has reached the waist.
    fn vbit() -> Tool {
        Tool::cone("T1", 3.175, 30.0, 0.3)
    }

    fn rect(w: f64, h: f64) -> Region {
        Region::rect(Bounds::new(P2::new(-w / 2.0, -h / 2.0), P2::new(w / 2.0, h / 2.0)))
    }

    fn settings() -> Settings {
        Settings { stepover: 0.2, stepdown: 5.0, feed: 600.0, plunge: 200.0, ..Settings::default() }
    }

    #[test]
    fn the_cone_outline_is_the_one_the_formula_gives() {
        let t = vbit();
        // tan(15°) = 0.26795; at 1 mm down the half-width is 0.15 + 0.26795 = 0.41795.
        let at_one = t.half_width_at(1.0).expect("a cone");
        assert!((at_one - (0.15 + 15.0_f64.to_radians().tan())).abs() < 1e-12, "{at_one}");
        // …and the depth that reaches it is that number back again.
        let back = t.depth_for_half_width(at_one).expect("derivable");
        assert!((back - 1.0).abs() < 1e-12, "{back}");
        // The waist is where the cone stops growing: (3.175/2 − 0.15) / tan(15°).
        let waist = t.cone_depth().expect("a cone");
        assert!((waist - (3.175 / 2.0 - 0.15) / 15.0_f64.to_radians().tan()).abs() < 1e-12, "{waist}");
        assert!((t.half_width_at(waist).unwrap() - 3.175 / 2.0).abs() < 1e-12);
        assert!((t.half_width_at(waist + 5.0).unwrap() - 3.175 / 2.0).abs() < 1e-12, "past the waist it is a cylinder");
        // A groove narrower than the flat at the point cannot be cut by it.
        assert!(t.depth_for_half_width(0.1).is_none(), "0.1 mm is inside the 0.15 mm tip radius");
    }

    /// The card's formula, on a region of known width: the deepest point is `R / tan(α/2)` with `R`
    /// the largest circle that fits, and the shallowest is the first pass's own depth.
    #[test]
    fn the_depth_of_a_carve_is_the_region_width_over_tan_half_angle() {
        let t = vbit();
        let region = rect(30.0, 4.0);
        let req = VCarveRequest::new("v", &t, settings(), &region);
        let report = plan(&req).expect("a carve");
        let r = 2.0 - 0.15; // half the narrow side, less the flat at the point
        let predicted = r / 15.0_f64.to_radians().tan();
        assert!((report.deepest - predicted).abs() < 0.02, "deepest {} vs {predicted}", report.deepest);
        // The first pass is one step in from the tip, so its depth is step / tan(α/2).
        let first = 0.2 / 15.0_f64.to_radians().tan();
        assert!((report.shallowest - first).abs() < 1e-9, "shallowest {} vs {first}", report.shallowest);
        assert!(report.passes > 3, "a 4 mm wide channel takes several passes: {}", report.passes);
        // Every pass is at its own depth: the program really varies Z.
        let mut depths: Vec<f64> = report
            .operation
            .segments
            .iter()
            .filter_map(|s| match s {
                Segment::Feed { to, .. } => Some(to[2]),
                _ => None,
            })
            .filter(|z| *z < -1e-9)
            .collect();
        depths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        depths.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        assert!(depths.len() > 3, "the carve cuts at {} distinct depths", depths.len());
        assert!((depths.first().copied().unwrap() + report.cut_depth).abs() < 1e-9, "the first is the deepest: {depths:?}");
    }

    /// The shallowest and deepest points are the ones the geometry predicts, measured from the
    /// plan: this is the arithmetic the simulation is checked against.
    #[test]
    fn a_wide_region_cuts_deeper_than_a_narrow_one_by_the_same_formula() {
        let t = vbit();
        let mut last = 0.0;
        for width in [2.0_f64, 3.0, 4.0, 6.0] {
            let region = rect(30.0, width);
            let report = plan(&VCarveRequest::new("v", &t, settings(), &region)).expect("a carve");
            let predicted = (width / 2.0 - 0.15) / 15.0_f64.to_radians().tan();
            assert!((report.deepest - predicted).abs() < 0.02, "width {width}: {} vs {predicted}", report.deepest);
            assert!(report.deepest > last, "wider is deeper: {width}");
            last = report.deepest;
        }
    }

    #[test]
    fn a_region_narrower_than_the_tip_is_a_finding_naming_the_width_and_the_bit() {
        let t = vbit();
        // A 0.25 mm slot: narrower than the 0.3 mm flat at the point, so the tip cannot enter.
        let region = rect(20.0, 0.25);
        let why = plan(&VCarveRequest::new("v", &t, settings(), &region)).expect_err("too narrow").to_string();
        assert!(why.contains("0.25 mm across"), "names the width: {why}");
        assert!(why.contains("Ø0.300 mm flat at the point"), "names the bit: {why}");
        assert!(why.contains("30°"), "and its angle: {why}");
    }

    /// A region that is wide enough in one place and too narrow in another is carved where the bit
    /// reaches and the rest is reported, not silently skipped.
    #[test]
    fn a_narrow_channel_beside_a_wide_body_is_reported_and_the_rest_is_cut() {
        let t = vbit();
        // A 20 × 6 body with an arm 0.2 mm wide and 2 mm long — one region, two widths, and the
        // arm is narrower than the 0.3 mm flat at the bit's point.
        let arm = [
            [-10.0, -3.0],
            [10.0, -3.0],
            [10.0, -0.1],
            [12.0, -0.1],
            [12.0, 0.1],
            [10.0, 0.1],
            [10.0, 3.0],
            [-10.0, 3.0],
        ];
        let region = Region::resolved(vec![arm.iter().map(|p| P2::new(p[0], p[1])).collect()]).expect("one region");
        let report = plan(&VCarveRequest::new("v", &t, settings(), &region)).expect("a carve");
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert!(report.findings[0].contains("0.20 mm across at its narrowest"), "{}", report.findings[0]);
        assert!(report.findings[0].contains("Ø0.300 mm flat at the point"), "{}", report.findings[0]);
        assert!(report.passes > 3, "the wide part is still carved: {}", report.passes);
    }

    #[test]
    fn a_flat_cutter_is_refused_by_name() {
        let t = Tool::new("T1", crate::tool::ToolType::Flat, 3.175);
        let why = plan(&VCarveRequest::new("v", &t, settings(), &rect(10.0, 4.0))).unwrap_err().to_string();
        assert!(why.contains("only a cone's depth does"), "{why}");
        assert!(why.contains("`engrave`"), "and points at the operation that does suit it: {why}");
    }

    #[test]
    fn a_flat_depth_caps_the_carve_and_says_the_bottom_is_a_flat() {
        let t = vbit();
        let region = rect(30.0, 4.0);
        let mut req = VCarveRequest::new("v", &t, settings(), &region);
        req.flat_depth = Some(1.0);
        let report = plan(&req).expect("a capped carve");
        assert!((report.cut_depth - 1.0).abs() < 1e-9, "{}", report.cut_depth);
        assert!(report.deepest > 1.5, "the region asked for more: {}", report.deepest);
        assert_eq!(report.findings.len(), 1, "{:?}", report.findings);
        assert!(report.findings[0].contains("caps it"), "{}", report.findings[0]);
        assert!(report.findings[0].contains("flat instead of"), "{}", report.findings_first());
    }

    #[test]
    fn vcarve_tiny_stepover_does_not_panic() {
        let tool = Tool::cone("T3", 3.175, 60.0, 0.0);
        let mut settings = Settings::default();
        settings.stepover = 0.02;
        let reg = crate::region::Region::rect(crate::geom::Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)));
        let mut req = VCarveRequest::new("vc-tiny", &tool, settings, &reg);
        req.flat_depth = Some(0.5);
        let res = plan(&req);
        assert!(res.is_ok(), "tiny stepover (< 0.04) must not panic: {res:?}");
    }
}

#[cfg(test)]
impl VCarveReport {
    fn findings_first(&self) -> String {
        self.findings.first().cloned().unwrap_or_default()
    }
}
