//! Engraving: a cone following a region's own boundary at **one** depth.
//!
//! This is the cheap half of lettering, and it is cheap because nothing about the path is new: the
//! cutter walks the loops it was given, once, at a constant Z. What makes it an engraving rather
//! than a profile is the shape of the cutter and where its centre runs:
//!
//! * a V-bit cuts a groove whose **half-width at the surface** is `tip_radius + depth · tan(α/2)`,
//!   so the width and the depth are one number with two spellings;
//! * the cutter's **centre** is offset *inwards* by the flat at its point, so the groove's outer
//!   edge lands exactly on the line that was drawn instead of straddling it.
//!
//! A caller states either number. [`EngraveRequest::width`] is the one that matters for lettering —
//! "a 0.6 mm groove" is what the drawing says — and the depth is derived from it by
//! [`crate::tool::Tool::depth_for_width`]; a caller with a depth in hand gets the width it makes.
//!
//! Everything else is the contour planner's: the same depth levels, the same entry policy, the same
//! post, the same verification. A constant-Z engraving is a contour with a cone, and it is planned
//! by the same arithmetic.

use crate::emit::PathBuilder;
use crate::entry::EntryMode;
use crate::error::{Error, Result};
use crate::geom::{P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{allows_plunge, check, finish, z_levels, Reach};
use crate::region::Region;
use crate::tool::{Settings, Tool};

/// Below this a length is not a length, mm.
const EPS_MM: f64 = 1e-6;

/// One engraving pass's request.
#[derive(Clone, Debug)]
pub struct EngraveRequest<'a> {
    pub id: String,
    /// The cone. A groove whose walls slope is a cone's groove; a flat cutter of the same waist
    /// would cut a trench of the waist width whatever depth it was sent to.
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The loops to engrave: the boundary of the letter, the edge of a panel, the chain a sketch
    /// drew. Each loop is cut once, in place, on the line.
    pub region: &'a Region,
    /// The groove width asked for, mm, measured at the surface. `Some` derives the depth from it.
    pub width: Option<f64>,
    /// The depth to cut at, mm below the starting surface (positive). `Some` when no width was
    /// asked for, and read as the depth whose width then follows.
    pub depth: Option<f64>,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    pub material: String,
    pub arcs: bool,
    pub reach: Reach,
}

impl<'a> EngraveRequest<'a> {
    pub fn new(id: impl Into<String>, tool: &'a Tool, settings: Settings, region: &'a Region) -> Self {
        EngraveRequest {
            id: id.into(),
            tool,
            settings,
            region,
            width: None,
            depth: None,
            entry: EntryMode::Auto,
            ramp_angle_deg: crate::entry::DEFAULT_RAMP_ANGLE_DEG,
            material: "plastic".to_string(),
            arcs: true,
            reach: Reach::default(),
        }
    }
}

/// What an engraving planned to.
#[derive(Clone, Debug)]
pub struct EngraveReport {
    pub operation: Operation,
    /// The depth the groove is cut to, mm below the surface (positive).
    pub depth: f64,
    /// The groove width at the surface that depth makes, mm.
    pub width: f64,
    pub loops: usize,
    pub findings: Vec<String>,
}

/// Plan an engraving: every loop of the region, offset in by the flat at the point, at one depth.
pub fn plan(req: &EngraveRequest<'_>) -> Result<EngraveReport> {
    plan_at_z(req, 0.0)
}

/// Groove dimensions are local to the selected surface. Machine coordinates
/// (including the first ramp and the bottom used for reach checks) are absolute.
pub fn plan_at_z(req: &EngraveRequest<'_>, surface_z: f64) -> Result<EngraveReport> {
    if !surface_z.is_finite() {
        return Err(Error::config("engraving surface must be finite"));
    }
    let bottom = |depth: f64| surface_z - depth;
    let tool = req.tool;
    let settings = req.settings;
    if !tool.is_cone() {
        return Err(Error::config(format!(
            "{}: an engraving is a cone following a line, and {} is a {} — a {} cuts a slot of its own \
             width at any depth, which is a `trace` or a `contour` and not a groove whose walls slope. \
             Mount a V-bit (a `cone` with a tip angle)",
            req.id,
            tool.id,
            tool.kind.as_str(),
            tool.kind.as_str()
        )));
    }
    if tool.half_angle().is_none() {
        return Err(Error::config(format!(
            "{}: tool {} is a cone with no usable included tip angle ({}), so the depth a groove width \
             asks for cannot be derived",
            req.id,
            tool.id,
            tool.tip_angle.map_or_else(|| "none".to_string(), |a| format!("{a}°"))
        )));
    }
    if req.region.is_empty() {
        return Err(Error::geometry(format!(
            "{}: there is no line to engrave — give the loops of the letter, the panel or the chain, \
             and the cutter follows them",
            req.id
        )));
    }
    let mut findings: Vec<String> = Vec::new();
    let tip_r = tool.tip_radius();
    // **Width or depth, whichever the caller stated.** A width is what a drawing of lettering
    // says; a depth is what an operator at the machine says. One derives the other, and a request
    // that states both is refused rather than silently preferring one.
    let depth = match (req.width, req.depth) {
        (Some(_), Some(_)) => {
            return Err(Error::config(format!(
                "{}: a groove's width and its depth are one number at a given tip angle, so give `width` \
                 (and the depth follows) or `depth` (and the width follows), not both",
                req.id
            )))
        }
        (Some(w), None) => {
            if !w.is_finite() || w <= 0.0 {
                return Err(Error::config(format!(
                    "{}: width is the groove's width at the surface in millimetres, so it is positive — got {w}",
                    req.id
                )));
            }
            if w / 2.0 + EPS_MM < tip_r {
                return Err(Error::config(format!(
                    "{}: a {w:.3} mm groove is narrower than the Ø{:.3} mm flat at {}'s point, so no depth \
                     makes it — the flat cuts that wide as soon as it touches. Ask for at least {:.3} mm, \
                     or mount a bit with a smaller tip",
                    req.id,
                    tool.tip_diameter,
                    tool.id,
                    2.0 * tip_r
                )));
            }
            tool.depth_for_width(w).ok_or_else(|| {
                Error::config(format!("{}: {w:.3} mm is not a groove tool {} can cut", req.id, tool.id))
            })?
        }
        (None, Some(d)) => {
            if !d.is_finite() || d <= 0.0 {
                return Err(Error::config(format!(
                    "{}: depth is how far below the surface the groove goes, in millimetres, so it is \
                     positive — got {d}",
                    req.id
                )));
            }
            d
        }
        (None, None) => {
            return Err(Error::config(format!(
                "{}: an engraving needs the groove it is cutting — give `width` (the groove's width at \
                 the surface, and the depth follows) or `depth`",
                req.id
            )))
        }
    };
    let width = 2.0 * tool.half_width_at(depth).unwrap_or(tip_r);
    // A depth past where the cone reaches its waist is a groove that has stopped widening: the
    // cutter is a cylinder down there, and saying the width is any wider would be a lie about the
    // walls.
    if let Some(waist) = tool.cone_depth() {
        if depth > waist + EPS_MM {
            findings.push(format!(
                "the groove is {depth:.3} mm deep and tool {}'s cone reaches its Ø{:.3} mm waist {waist:.3} mm \
                 below the point: past that the walls are vertical, not sloped, and the groove is {width:.3} mm \
                 wide however much deeper it goes",
                tool.id, tool.diameter
            ));
        }
    }
    let total_length: f64 = req.region.loops().iter().map(|l| {
        l.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>()
            + l.first().zip(l.last()).map_or(0.0, |(a, b)| a.dist(*b))
    }).sum();
    if total_length <= EPS_MM {
        return Err(Error::geometry(format!(
            "{}: the loops given enclose no length — every edge is shorter than a micron, so there is \
             nothing to follow",
            req.id
        )));
    }
    check(&req.id, tool, &settings, bottom(depth), Reach { clearance: 0.0, ..req.reach })?;
    // Depth and width are local to the design face. The first ramp
    // starts on whatever material still stands above that face.
    let start_z = req.reach.surface.max(surface_z);
    let levels: Vec<_> = z_levels(bottom(depth) - start_z, settings.stepdown)?.into_iter().map(|z| z + start_z).collect();
    let ramp = match req.entry {
        EntryMode::Plunge => false,
        EntryMode::Ramp => true,
        EntryMode::Auto => !allows_plunge(&req.material),
        EntryMode::Helix => {
            return Err(Error::config(format!(
                "{}: an engraving follows a line and there is no area to spiral down in — give `ramp` \
                 (descend along the line) or `plunge`",
                req.id
            )))
        }
    };
    // The centre runs `tip_radius` **inside** the line, so the groove's outer edge is the line: the
    // cone's flank meets the drawn boundary instead of cutting past it.
    let inset = req.region.inflate(-tip_r);
    if inset.is_empty() {
        if tip_r > EPS_MM {
            return Err(Error::geometry(format!(
                "{}: every loop given is narrower than the Ø{:.3} mm flat at {}'s point, so there is no \
                 line left for the cutter's centre to follow",
                req.id, tool.tip_diameter, tool.id
            )));
        }
    }
    let loops: Vec<Vec<P2>> = if inset.is_empty() {
        req.region.loops().to_vec()
    } else {
        inset.loops().to_vec()
    };
    let mut b = PathBuilder::new(settings, bottom(depth)).with_arc_fitting(req.arcs);
    b.retract()?;
    let mut cut = 0usize;
    let mut order: Vec<usize> = req.region.loop_order_from(None);
    if order.len() != loops.len() {
        order = (0..loops.len()).collect();
    }
    for index in order {
        let Some(ring) = loops.get(index) else { continue };
        let mut pts: Vec<P2> = ring.iter().copied().filter(|p| p.x.is_finite() && p.y.is_finite()).collect();
        if pts.len() < 2 {
            continue;
        }
        let closed = pts.first().is_some_and(|a| a.dist(pts.last().copied().unwrap_or(*a)) <= 1e-3);
        if !closed {
            pts.push(pts[0]);
        }
        let start = pts[0];
        let this_len: f64 = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
        b.hop_to(start)?;
        let mut prev = start_z;
        for z in &levels {
            if ramp && this_len > 1e-4 {
                // Descend along this loop from `prev` to `*z`, capping ramp length to THIS loop's
                // perimeter so small glyph loops always reach `*z` smoothly instead of stalling
                // above `*z` and plunging vertically into solid stock.
                let len = (-(z - prev) / req.ramp_angle_deg.to_radians().tan()).min(this_len).max(0.01_f64.min(this_len));
                descend_along(&mut b, &pts, prev, *z, len)?;
            } else {
                if prev > *z + 1e-9 {
                    b.lift_to_safe()?;
                    b.hop_to(start)?;
                }
                b.plunge_to(*z)?;
            }
            b.feed_polyline(&pts, *z)?;
            prev = *z;
        }
        cut += 1;
    }
    b.retract()?;
    b.validate()?;
    if cut == 0 {
        return Err(Error::geometry(format!("{}: no loop of this region is long enough to follow", req.id)));
    }
    Ok(EngraveReport {
        operation: finish(&req.id, OpType::Engrave, tool, settings, b.into_segments()),
        depth,
        width,
        loops: cut,
        findings,
    })
}

/// Cut the first `len` millimetres of `pts` while descending from `from_z` to `to_z`.
fn descend_along(b: &mut PathBuilder, pts: &[P2], from_z: f64, to_z: f64, len: f64) -> Result<()> {
    b.plunge_to(from_z)?;
    let mut walked = 0.0_f64;
    for w in pts.windows(2) {
        let (a, c) = (w[0], w[1]);
        let seg = a.dist(c);
        if seg <= EPS_MM {
            continue;
        }
        if walked >= len {
            b.feed(P3::at(c, to_z))?;
            continue;
        }
        let need = (len - walked).min(seg);
        let t = need / seg;
        let next_walked = walked + need;
        let z = if next_walked >= len - 1e-9 {
            to_z
        } else {
            from_z + (to_z - from_z) * next_walked / len
        };
        if t < 1.0 - 1e-9 {
            b.feed(P3::at(a.lerp(c, t), z))?;
            b.feed(P3::at(c, to_z))?;
        } else {
            b.feed(P3::at(c, z))?;
        }
        walked = next_walked;
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::model::Segment;

    fn vbit() -> Tool {
        Tool::cone("T1", 3.175, 30.0, 0.3)
    }

    fn square(side: f64) -> Region {
        Region::rect(Bounds::new(P2::new(-side / 2.0, -side / 2.0), P2::new(side / 2.0, side / 2.0)))
    }

    fn settings() -> Settings {
        Settings { stepover: 0.5, stepdown: 5.0, feed: 600.0, plunge: 200.0, ..Settings::default() }
    }

    /// A request over a square of `side` mm, with the loop bound to a named local: a request
    /// borrows its region, so a bare `&square(10.0)` would be a temporary dropped at the end of
    /// the statement that built it.
    fn over<'a>(t: &'a Tool, region: &'a Region) -> EngraveRequest<'a> {
        EngraveRequest::new("e", t, settings(), region)
    }

    /// The stated width is the one the mesh has to show: `depth = (width/2 − tip_radius) / tan(α/2)`.
    #[test]
    fn a_stated_width_derives_the_depth_the_cone_needs() {
        let t = vbit();
        let region = square(10.0);
        let mut req = over(&t, &region);
        req.width = Some(0.6);
        let report = plan(&req).expect("an engraving");
        let predicted = (0.6 / 2.0 - 0.15) / 15.0_f64.to_radians().tan();
        assert!((report.depth - predicted).abs() < 1e-9, "{} vs {predicted}", report.depth);
        assert!((report.width - 0.6).abs() < 1e-9, "the width it was asked for: {}", report.width);
        // One depth, so every cutting move is at the same Z: no variation at all.
        let mut zs: Vec<f64> = report
            .operation
            .segments
            .iter()
            .filter_map(|s| match s {
                Segment::Feed { to, .. } => Some(to[2]),
                _ => None,
            })
            .filter(|z| *z < -1e-9)
            .collect();
        zs.dedup();
        assert_eq!(zs.len(), 1, "an engraving is one depth: {zs:?}");
        assert!((zs[0] + predicted).abs() < 1e-9, "{}", zs[0]);
    }

    #[test]
    fn wave12_engrave_ramps_from_standing_stock() {
        let tool = vbit();
        let region = square(10.);
        let mut req = over(&tool, &region);
        req.depth = Some(0.1);
        req.settings.stepdown = 0.1;
        req.entry = EntryMode::Ramp;
        req.reach.surface = -0.1;
        let op = plan_at_z(&req, -0.4).expect("ramped groove").operation;
        let mut ramps = Vec::new();
        for pair in op.segments.windows(2) {
            let a = pair[0].to();
            let b = pair[1].to();
            if b[2] < a[2] - 1e-8 && b[2] < -0.10000001 {
                assert!((b[0] - a[0]).hypot(b[1] - a[1]) > 1e-8);
                assert!(a[2] - b[2] <= 0.10000001);
                ramps.push(a[2]);
            }
        }
        assert!(ramps.len() >= 4 && (ramps[0] + 0.1).abs() < 1e-8);
        assert!((op.min_z() + 0.5).abs() < 1e-8);
    }

    #[test]
    fn wave12_engrave_respects_recessed_surface_z() {
        let tool = vbit();
        let region = square(10.0);
        let mut request = over(&tool, &region);
        request.depth = Some(0.1);
        let report = plan_at_z(&request, -0.4).expect("recessed groove");
        assert!((report.operation.min_z() + 0.5).abs() < 1e-9);
        assert!((report.depth - 0.1).abs() < 1e-9);
    }

    #[test]
    fn a_depth_gives_the_width_it_makes() {
        let t = vbit();
        let region = square(10.0);
        let mut req = over(&t, &region);
        req.depth = Some(1.0);
        let report = plan(&req).expect("an engraving");
        let expected = 2.0 * (0.15 + 1.0 * 15.0_f64.to_radians().tan());
        assert!((report.width - expected).abs() < 1e-9, "{} vs {expected}", report.width);
    }

    #[test]
    fn a_width_narrower_than_the_tip_is_refused_by_the_two_numbers() {
        let t = vbit();
        let region = square(10.0);
        let mut req = over(&t, &region);
        req.width = Some(0.2);
        let why = plan(&req).unwrap_err().to_string();
        assert!(why.contains("0.200 mm groove"), "{why}");
        assert!(why.contains("Ø0.300 mm flat"), "names the bit's tip: {why}");
        assert!(why.contains("at least 0.300 mm"), "and what would work: {why}");
    }

    #[test]
    fn a_flat_cutter_is_refused_by_name() {
        let t = Tool::new("T1", crate::tool::ToolType::Flat, 3.175);
        let region = square(10.0);
        let mut req = over(&t, &region);
        req.width = Some(0.6);
        let why = plan(&req).unwrap_err().to_string();
        assert!(why.contains("a cone following a line"), "{why}");
        assert!(why.contains("`trace` or a `contour`"), "and names what does suit it: {why}");
    }

    #[test]
    fn width_and_depth_together_are_refused() {
        let t = vbit();
        let region = square(10.0);
        let mut req = over(&t, &region);
        req.width = Some(0.6);
        req.depth = Some(0.4);
        let why = plan(&req).unwrap_err().to_string();
        assert!(why.contains("not both"), "{why}");
    }

    /// The centre runs inside the line by the flat at the point, so the groove's outer edge is the
    /// line that was drawn.
    #[test]
    fn the_cutter_centre_is_inset_by_the_flat_at_the_point() {
        let t = vbit();
        let region = square(10.0);
        let mut req = over(&t, &region);
        req.width = Some(0.6);
        let report = plan(&req).expect("an engraving");
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for s in &report.operation.segments {
            if let Segment::Feed { to, .. } = s {
                lo = lo.min(to[0]);
                hi = hi.max(to[0]);
            }
        }
        // The square is 10 mm across, so its right edge is at +5: the centre stops 0.15 mm short.
        assert!((hi - (5.0 - 0.15)).abs() < 1e-6, "the centre is inset by the tip radius: {hi}");
        assert!((lo - (-5.0 + 0.15)).abs() < 1e-6, "{lo}");
    }

    #[test]
    fn engrave_tiny_loop_does_not_panic() {
        let tool = Tool::cone("T3", 3.175, 60.0, 0.0);
        let settings = Settings::default();
        let tiny = vec![vec![
            P2::new(0.0, 0.0),
            P2::new(0.002, 0.0),
            P2::new(0.002, 0.002),
            P2::new(0.0, 0.002),
        ]];
        let reg = crate::region::Region::new(tiny);
        let mut req = EngraveRequest::new("eg-tiny", &tool, settings, &reg);
        req.width = Some(0.1);
        req.entry = crate::entry::EntryMode::Ramp;
        let res = plan(&req);
        match res {
            Ok(op) => assert!(!op.operation.segments.is_empty(), "if tiny loop plans it must emit valid motion"),
            Err(e) => assert!(!e.to_string().is_empty(), "error must explain why tiny loop was refused"),
        }
    }
}