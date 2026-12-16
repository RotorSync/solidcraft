//! Facing: a zig-zag raster over the stock.
//!
//! Facing is the one operation where the cutter is *meant* to leave the part; it runs past
//! the stock edge so the skim covers the whole top face instead of leaving a fillet where
//! the tool turned around. Passes are zig-zagged so the tool never lifts between passes —
//! only one stepover of travel separates them, and that little cut is what a face pass is.

use crate::emit::PathBuilder;
use crate::direction::{CutSense, DirectionPolicy, DirectionReport};
use crate::entry::DEFAULT_RAMP_ANGLE_DEG;
use crate::error::{Error, Result};
use crate::geom::{Bounds, P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{Reach, check, finish_with, z_levels_from};
use crate::region::Region;
use crate::tool::{Settings, Tool};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum FaceAxis {
    /// Passes run along X and step along Y.
    #[default]
    X,
    /// Passes run along Y and step along X.
    Y,
}

impl FaceAxis {
    pub fn as_str(self) -> &'static str {
        match self {
            FaceAxis::X => "x",
            FaceAxis::Y => "y",
        }
    }
}

#[derive(Clone, Debug)]
pub struct FaceRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The stock outline in the stock frame (X and Y centred on the stock).
    pub stock: Bounds,
    /// How much to take off, negative.
    pub depth: f64,
    /// The surface this pass starts on, mm in the stock frame — the top of the material that is
    /// **really there**. `0.0` is the stock's own top, which is every flat job and every round
    /// blank; a 4th-axis bar stands below the frame its index is planned in, and facing it has no
    /// business stepping down through the air above the bar first.
    pub from: f64,
    /// How far the *tool centre* may travel past the stock edge, mm.
    pub overhang: f64,
    /// Where the *tool centre* may travel, when the job has no-go volumes on the top face.
    ///
    /// `None` faces the whole inflated stock rectangle, which is every job that declares no
    /// keep-out — the same passes, to the byte. `Some(region)` splits each raster pass into the
    /// spans that lie inside the region and lifts over the rest: a clamp bolted across a corner
    /// leaves the face uncut under itself rather than driving the holder through it.
    pub region: Option<Region>,
    pub axis: FaceAxis,
    pub ramp_angle_deg: f64,
    pub arcs: bool,
    /// How the spindle turns and which way the passes are asked to cut. Facing cannot honour
    /// it — see [`plan`] — but the operation still reports it, for the spindle the program
    /// actually commands.
    pub policy: DirectionPolicy,
    /// What the stock already is where this operation cuts: the surface it starts at and the
    /// room its shank has beside the wall. [`Reach::default`] is the pristine blank.
    pub reach: Reach,
}

impl<'a> FaceRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        stock: Bounds,
        depth: f64,
    ) -> Self {
        FaceRequest {
            id: id.into(),
            tool,
            settings,
            stock,
            depth,
            from: 0.0,
            overhang: tool.radius(),
            region: None,
            axis: FaceAxis::default(),
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            arcs: false,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
        }
    }
}

pub fn plan(req: &FaceRequest<'_>) -> Result<Operation> {
    let tool = req.tool;
    let settings = req.settings;
    check(&req.id, tool, &settings, req.depth, req.reach)?;
    if !req.overhang.is_finite() || req.overhang < 0.0 {
        return Err(Error::config(format!(
            "{}: overhang must be a non-negative number, got {}",
            req.id, req.overhang
        )));
    }
    if req.stock.width() <= 0.0 || req.stock.height() <= 0.0 {
        return Err(Error::config(format!(
            "{}: the stock has no area to face",
            req.id
        )));
    }

    // The tool centre sweeps this rectangle; the cutter itself reaches a radius further.
    let area = req.stock.inflate(req.overhang);
    let stepover = settings.effective_stepover(tool);
    let lines = raster_lines(&area, req.axis, stepover);
    if lines.is_empty() {
        return Err(Error::geometry(format!(
            "{}: no facing passes were generated",
            req.id
        )));
    }

    let levels = z_levels_from(req.from, req.depth, settings.stepdown)?;
    let angle = req.ramp_angle_deg.clamp(0.5, 45.0).to_radians();
    let run = area.width().max(area.height());
    let ramp = (settings.stepdown / angle.tan()).min(run * 0.5).max(0.01);

    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(req.arcs);
    b.retract()?;

    // Where the pass above left the material: the stock's top for a flat job, the blank's own
    // face for a 4th-axis bar, and the floor of the last level after that.
    let mut cut_to = req.from;
    // The length of a pass, along the facing axis, in the tool-centre plane.
    let len = match req.axis {
        FaceAxis::X => area.width(),
        FaceAxis::Y => area.height(),
    };
    for z in &levels {
        let mut first_pass = true;
        for (start, dir) in &lines {
            // With no region the whole pass is one span, which is the raster every job without a
            // keep-out has always had. With one, the pass is cut only where the tool centre may
            // stand: the rest of it is the no-go volume.
            let spans = match &req.region {
                Some(region) => spans_in(region, *start, *dir, len),
                None => vec![(0.0, len)],
            };
            for (t0, t1) in spans {
                if t1 - t0 <= 1e-9 {
                    continue;
                }
                let pa = *start + *dir * t0;
                let pb = *start + *dir * t1;
                if first_pass {
                    // Arrive at the first pass, then ramp down along it. On a keep-out clipped
                    // first layer `pa` may sit over raw stock rather than outside the overhang, so
                    // air-reenter to 0.5 mm above `cut_to` and kiss the top at plunge feed.
                    if (cut_to - req.from).abs() <= 1e-6 && req.region.is_some() {
                        let approach = (cut_to + 0.5).min(settings.safe_z);
                        b.reenter(pa, approach)?;
                        if cut_to < approach - 1e-9 {
                            b.feed_to(P3::at(pa, cut_to), settings.plunge)?;
                        }
                    } else {
                        b.reenter(pa, cut_to)?;
                    }
                    let drop = cut_to - *z;
                    let run = ramp.min(t1 - t0);
                    if drop > 1e-9 {
                        for i in 1..=8 {
                            #[allow(clippy::cast_precision_loss)]
                            let t = f64::from(i) / 8.0;
                            b.feed(P3::at(pa + *dir * (run * t), cut_to - drop * t))?;
                        }
                    }
                    // Always return to `pa` at final layer depth `*z` whenever a ramp occurred so
                    // the ramped entry wedge is cleaned completely even on a clipped short span.
                    if drop > 1e-9 {
                        b.feed(P3::at(pa, *z))?;
                    }
                    first_pass = false;
                } else {
                    // A pass resumed on the far side of a gap, or the next pass over. Keep the
                    // tool down (the stepover cut that joins a zig-zag) only while the straight
                    // link stays inside the area that may be cut; across a no-go volume it lifts
                    // to clearance, crosses and comes back down.
                    let link_cut = match &req.region {
                        None => true,
                        Some(region) => b.xy().is_some_and(|p| region.segment_inside(p, pa, 0.5)),
                    };
                    if !link_cut {
                        // Crossing a keepout/island gap: on the raw-stock first layer, stop 0.5 mm
                        // above `cut_to` during air re-entry and kiss `cut_to` at plunge feed too.
                        if (cut_to - req.from).abs() <= 1e-6 && req.region.is_some() {
                            let approach = (cut_to + 0.5).min(settings.safe_z);
                            b.reenter(pa, approach)?;
                            if cut_to < approach - 1e-9 {
                                b.feed_to(P3::at(pa, cut_to), settings.plunge)?;
                            }
                        } else {
                            b.reenter(pa, cut_to)?;
                        }
                        b.plunge_to(*z)?;
                    } else {
                        b.feed(P3::at(pa, *z))?;
                    }
                }
                let end = pb;
                b.feed(P3::at(end, *z))?;
            }
        }
        cut_to = *z;
    }

    b.retract()?;
    b.validate()?;
    // **Facing is the one operation that cannot be all climb.** Its passes are a zig-zag: the
    // tool turns round at the end of each one instead of lifting, so every second pass runs the
    // opposite way and is conventional. Reporting that here — by name, with the reason — is the
    // difference between a sheet an operator can trust and one that says "climb" and is wrong
    // half the time. Lifting between passes would make them all climb and double the facing time;
    // that is a change to prove, not one to slip in.
    let mut report = DirectionReport::new(&req.policy);
    #[allow(clippy::cast_precision_loss)]
    let raster_passes = u32::try_from(lines.len()).unwrap_or(u32::MAX).max(1);
    let mut cut_mm = 0.0;
    let mut prev: Option<[f64; 3]> = None;
    for seg in b.segments() {
        if let Some(p) = prev {
            if seg.is_cut() {
                let to = seg.to();
                cut_mm += ((p[0] - to[0]).powi(2) + (p[1] - to[1]).powi(2)).sqrt();
            }
        }
        prev = Some(seg.to());
    }
    #[allow(clippy::cast_precision_loss)]
    let per_pass = cut_mm / f64::from(raster_passes);
    for _ in 0..raster_passes {
        report.pass(CutSense::Mixed, per_pass);
    }
    report.force(
        2,
        0.0,
        0.0,
        "facing is a zig-zag raster: the cut turns round at each end instead of lifting, so every \
         second pass runs the other way round and is conventional",
    );
    Ok(finish_with(
        &req.id,
        OpType::Face,
        tool,
        settings,
        b.into_segments(),
        Some(report),
    ))
}

/// One `(start, direction)` per pass. `direction` is a unit vector; the pass runs from
/// `start` to `start + direction * length`, alternating ends for a zig-zag.
fn raster_lines(area: &Bounds, axis: FaceAxis, stepover: f64) -> Vec<(P2, P2)> {
    let step = stepover.max(0.05);
    let mut out = Vec::new();
    let span = match axis {
        FaceAxis::X => area.height(),
        FaceAxis::Y => area.width(),
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = ((span / step).ceil() as usize).max(1);
    for i in 0..=n {
        #[allow(clippy::cast_precision_loss)]
        let off = (f64::from(i as u32) * step).min(span);
        let flip = i % 2 == 1;
        out.push(match axis {
            FaceAxis::X => {
                let y = area.min.y + off;
                if flip {
                    (P2::new(area.max.x, y), P2::new(-1.0, 0.0))
                } else {
                    (P2::new(area.min.x, y), P2::new(1.0, 0.0))
                }
            }
            FaceAxis::Y => {
                let x = area.min.x + off;
                if flip {
                    (P2::new(x, area.max.y), P2::new(0.0, -1.0))
                } else {
                    (P2::new(x, area.min.y), P2::new(0.0, 1.0))
                }
            }
        });
    }
    out
}

/// The parts of one raster pass that lie inside `region`, as distances from `start` along `dir`.
///
/// A facing pass is a straight line; a keep-out is a closed loop. The line crosses the region's
/// boundary where it crosses a loop edge, so those crossings split the pass into candidate spans,
/// and a span is kept when its midpoint is inside. Points exactly on the boundary count as outside
/// (the region's own rule), which is what keeps a pass from grazing the tool off a clamp's face.
fn spans_in(region: &Region, start: P2, dir: P2, len: f64) -> Vec<(f64, f64)> {
    let mut cuts: Vec<f64> = vec![0.0, len];
    for loop_ in region.loops() {
        let n = loop_.len();
        for i in 0..n {
            let a = loop_[i];
            let b = loop_[(i + 1) % n];
            if let Some(t) = crossing(start, dir, a, b) {
                if t > 1e-9 && t < len - 1e-9 {
                    cuts.push(t);
                }
            }
        }
    }
    cuts.sort_by(|a, b| a.total_cmp(b));
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let mut out = Vec::with_capacity(cuts.len());
    for pair in cuts.windows(2) {
        let (t0, t1) = (pair[0], pair[1]);
        if t1 - t0 <= 1e-9 {
            continue;
        }
        #[allow(clippy::cast_precision_loss)]
        let mid = (t0 + t1) / 2.0;
        if region.contains(start + dir * mid) {
            out.push((t0, t1));
        }
    }
    out
}

/// Where the ray `start + t·dir` crosses the segment `a`-`b`, as `t`, when it crosses at all.
fn crossing(start: P2, dir: P2, a: P2, b: P2) -> Option<f64> {
    let d = P2::new(b.x - a.x, b.y - a.y);
    let denom = d.x * dir.y - d.y * dir.x;
    if denom.abs() < 1e-12 {
        return None;
    }
    let w = P2::new(a.x - start.x, a.y - start.y);
    let t = (d.x * w.y - d.y * w.x) / denom;
    let s = (dir.x * w.y - dir.y * w.x) / denom;
    // Only a crossing of the segment itself splits the pass, not the line it lies on.
    (-1e-9..=1.0 + 1e-9).contains(&s).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Segment;
    use crate::tool::{Tool, ToolType};

    fn six_mm_flat() -> Tool {
        Tool::new("T1", ToolType::Flat, 6.0)
    }

    fn stock_100x60() -> Bounds {
        Bounds::new(P2::new(-50.0, -30.0), P2::new(50.0, 30.0))
    }

    #[test]
    fn facing_covers_the_whole_stock_with_a_stepover_pitch() {
        let tool = six_mm_flat();
        let settings = Settings::default();
        let req = FaceRequest::new("f1", &tool, settings, stock_100x60(), -0.5);
        let op = plan(&req).expect("plan");
        assert_eq!(op.kind, OpType::Face);

        // Overhang defaults to one tool radius: the centre may travel to +/-53 in X and
        // +/-33 in Y, in 2 mm steps, so 34 passes.
        let mut ys: Vec<f64> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| (s.to()[1] * 1e6).round() / 1e6)
            .collect();
        ys.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        ys.dedup();
        assert_eq!(ys.len(), 34, "pass count {ys:?}");
        assert!((ys.first().copied().unwrap_or(0.0) + 33.0).abs() < 1e-9);
        assert!((ys.last().copied().unwrap_or(0.0) - 33.0).abs() < 1e-9);

        let max_x = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[0].abs())
            .fold(0.0_f64, f64::max);
        assert!((max_x - 53.0).abs() < 1e-9, "max |x| = {max_x}");
    }

    #[test]
    fn passes_zig_zag() {
        let tool = six_mm_flat();
        let req = FaceRequest::new("f1", &tool, Settings::default(), stock_100x60(), -0.5);
        let op = plan(&req).expect("plan");
        let first_pass: Vec<[f64; 3]> = op
            .segments
            .iter()
            .filter(|s| s.is_cut() && (s.to()[1] + 33.0).abs() < 1e-9)
            .map(Segment::to)
            .collect();
        assert!(first_pass.first().is_some_and(|p| p[0] < 0.0), "starts at +x");
        assert!(first_pass.last().is_some_and(|p| p[0] > 0.0), "ends at -x");
        // Pass 2 runs the other way.
        let second: Vec<[f64; 3]> = op
            .segments
            .iter()
            .filter(|s| s.is_cut() && (s.to()[1] + 31.0).abs() < 1e-9)
            .map(Segment::to)
            .collect();
        assert!(second.first().is_some_and(|p| p[0] > 0.0));
        assert!(second.last().is_some_and(|p| p[0] < 0.0));
    }

    #[test]
    fn the_y_axis_faces_the_other_way() {
        let tool = six_mm_flat();
        let mut req = FaceRequest::new("f1", &tool, Settings::default(), stock_100x60(), -0.5);
        req.axis = FaceAxis::Y;
        let op = plan(&req).expect("plan");
        let mut xs: Vec<f64> = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| (s.to()[0] * 1e6).round() / 1e6)
            .collect();
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        xs.dedup();
        // 106 mm wide over a 2 mm stepover: 54 passes.
        assert_eq!(xs.len(), 54, "pass count {}", xs.len());
        let max_y = op
            .segments
            .iter()
            .filter(|s| s.is_cut())
            .map(|s| s.to()[1].abs())
            .fold(0.0_f64, f64::max);
        assert!((max_y - 33.0).abs() < 1e-9, "max |y| = {max_y}");
    }

    #[test]
    fn depth_and_clearance_are_respected() {
        let tool = six_mm_flat();
        let settings = Settings::default();
        let req = FaceRequest::new("f1", &tool, settings, stock_100x60(), -0.5);
        let op = plan(&req).expect("plan");
        assert!((op.min_z() + 0.5).abs() < 1e-9);
        let first = op.segments.first().map(Segment::to).unwrap_or_default();
        assert!((first[2] - settings.retract_z).abs() < 1e-9);
        for (i, seg) in op.segments.iter().enumerate() {
            if let Segment::Rapid { to } = seg {
                assert!(
                    to[2] >= settings.safe_z - 1e-9,
                    "segment {i} is a rapid at z={}",
                    to[2]
                );
            }
        }
    }

    #[test]
    fn a_region_cuts_the_passes_that_cross_it_and_keeps_the_rest_joined() {
        use crate::region::Region;
        let tool = six_mm_flat();
        let settings = Settings::default();
        let plain = plan(&FaceRequest::new("f1", &tool, settings, stock_100x60(), -0.5)).expect("plain");

        // A clamp across the front-left corner of the tool-centre rectangle: x -53..-30, y -33..-15.
        let blocked = Region::rect(Bounds::new(P2::new(-53.0, -33.0), P2::new(-30.0, -15.0)));
        let area = stock_100x60().inflate(3.0);
        let allowed = Region::rect(area).difference(&blocked).expect("a rectangle with a corner gone");
        let mut req = FaceRequest::new("f1", &tool, settings, stock_100x60(), -0.5);
        req.region = Some(allowed);
        let around = plan(&req).expect("plan round the corner");

        // No cutting move ends inside the corner that was taken out of the region.
        let inside = |p: &[f64; 3]| (-53.0..-30.0).contains(&p[0]) && (-33.0..-15.0).contains(&p[1]);
        let intruders: Vec<[f64; 3]> = around.segments.iter().filter(|s| s.is_cut()).map(Segment::to).filter(inside).collect();
        assert!(intruders.is_empty(), "the pass cut into the volume that was taken out: {intruders:?}");

        // The passes that do not meet it are still the zig-zag: the cutting length is the plain
        // pass less the corner, not a series of separate plunges.
        let cut_len = |op: &Operation| -> f64 {
            let mut from = [0.0, 0.0, 0.0];
            let mut sum = 0.0;
            for s in &op.segments {
                if s.is_cut() {
                    sum += ((s.to()[0] - from[0]).powi(2) + (s.to()[1] - from[1]).powi(2)).sqrt();
                }
                from = s.to();
            }
            sum
        };
        let (plain_len, around_len) = (cut_len(&plain), cut_len(&around));
        assert!(around_len < plain_len, "the corner was not left out");
        assert!(
            around_len > plain_len * 0.8,
            "routing round one corner took {:.0} mm of {plain_len:.0} mm of passes",
            plain_len - around_len
        );

        // And the tool does lift over the gap rather than feeding through it: the routed program
        // has rapids the plain one does not.
        let rapids = |op: &Operation| op.segments.iter().filter(|s| matches!(s, Segment::Rapid { .. })).count();
        assert!(rapids(&around) > rapids(&plain), "no lift over the volume: {} vs {}", rapids(&around), rapids(&plain));
        assert!((around.min_z() + 0.5).abs() < 1e-9, "still at the depth asked for: {}", around.min_z());
    }

    #[test]
    fn a_negative_overhang_is_refused() {
        let tool = six_mm_flat();
        let mut req = FaceRequest::new("f1", &tool, Settings::default(), stock_100x60(), -0.5);
        req.overhang = -1.0;
        assert!(matches!(plan(&req), Err(Error::Config(_))));
    }

    /// A level starts at the far side of the stock from where the one above finished, so that
    /// boundary is a real traverse and must still lift — it must just never lift and come straight
    /// back down on the same X/Y. Two and four levels, each cut.
    #[test]
    fn a_face_level_boundary_is_a_traverse_not_an_air_lift() {
        let tool = six_mm_flat();
        let settings = Settings::default();
        for levels in [2_usize, 4] {
            let depth = -1.0 * levels as f64;
            let op = plan(&FaceRequest::new("f1", &tool, settings, stock_100x60(), depth))
                .expect("plan");
            let c = crate::emit::test_support::clearance(&op.segments, settings.safe_z);
            assert!(
                c.air.is_empty(),
                "{levels} levels: the path lifts at {:?} and comes straight back down there",
                c.air
            );
            // Every level is faced: the deepest cut is each level's own floor.
            let cut_zs: Vec<f64> = op
                .segments
                .iter()
                .filter(|s| s.is_cut())
                .map(|s| s.to()[2])
                .collect();
            for level in 1..=levels {
                let z = -1.0 * level as f64;
                assert!(
                    cut_zs.iter().any(|v| (v - z).abs() < 1e-9),
                    "{levels} levels: nothing is faced at {z}"
                );
            }
            assert!((op.min_z() - depth).abs() < 1e-9, "floor {}", op.min_z());
        }
    }
}