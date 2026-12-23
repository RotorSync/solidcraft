//! The operations: face, pocket, contour, drill, bore, adaptive clearing, level-set roughing and
//! the three finishing passes that follow the part's own surface.
//!
//! Each planner is a pure function from a request to a contract [`Operation`]. They share
//! three policies:
//!
//! - **Cutter compensation is done here.** Every path is a cutter-centre path; no
//!   operation ever emits a `G41`/`G42` and no offset is left to the post.
//! - **Ordering is nearest-neighbour.** Where a planner has a free choice of which loop
//!   or hole to cut next, it takes the nearest one, so the file is not a tour of the
//!   part at `safe_z`.
//! - **Depth and clearance are enforced by [`crate::emit::PathBuilder`]**, so a planner
//!   cannot accidentally write a rapid through the stock or a cut below the floor.

pub mod adaptive;
pub mod bore;
pub mod contour;
mod corner;
pub use corner::{pocket_exposure, transition_zones};
pub mod deburr;
pub mod drill;
pub mod engrave;
pub mod face;
pub mod finish;
pub mod orbit;
pub mod pocket;
pub mod rough3d;
pub mod thread_mill;
pub mod thermal;
pub mod trace;
pub mod undercut;
pub mod vcarve;

use crate::error::{Error, Result};
use crate::model::{OpType, Operation, Segment};
use crate::tool::{Settings, Tool};

pub use adaptive::AdaptiveRequest;
pub use contour::{ContourRequest, Side, Tabs};
pub use drill::{DrillRequest, PeckMode};
pub use face::{FaceAxis, FaceRequest};
pub use pocket::{PocketRequest, RingOrder};
pub use rough3d::{Rough3DReport, Rough3DRequest};
pub use trace::{Lead, LeadKind, LeadSide, TraceRequest, TraceSide};

/// Depths to cut at, from the first pass to the floor. Always ends exactly at `depth`.
///
/// `depth` is negative (below the stock top) and `stepdown` positive.
pub fn z_levels(depth: f64, stepdown: f64) -> Result<Vec<f64>> {
    z_levels_from(0.0, depth, stepdown)
}

/// Depths to cut at when the material a pass starts on is **not** the stock's own top.
///
/// `from` is that surface, mm in the stock frame, and it is never above zero: a 4th-axis bar is
/// shorter than the frame the bar is turned in, and a face pass on it starts at the bar's face, not
/// fifteen millimetres of air above it. `from == 0.0` is the stock's top, which is what every flat
/// job and every round blank passes here — the levels, and so the program, are exactly what
/// [`z_levels`] gives.
pub fn z_levels_from(from: f64, depth: f64, stepdown: f64) -> Result<Vec<f64>> {
    if !depth.is_finite() || depth > 0.0 {
        return Err(Error::config(format!(
            "operation depth must be zero or negative (below the stock top), got {depth}"
        )));
    }
    if !from.is_finite() || from > 1e-9 {
        return Err(Error::config(format!(
            "the surface a pass starts on must be at or below the stock top, got {from}"
        )));
    }
    if !stepdown.is_finite() || stepdown <= 0.0 {
        return Err(Error::config(format!(
            "stepdown must be positive, got {stepdown}"
        )));
    }
    let mut out = Vec::new();
    let mut z = from - stepdown;
    let mut guard = 0;
    while z > depth + 1e-9 {
        out.push(z);
        z -= stepdown;
        guard += 1;
        if guard > 100_000 {
            return Err(Error::config(format!(
                "stepdown {stepdown} would need more than 100000 passes to reach {depth}"
            )));
        }
    }
    out.push(depth);
    Ok(out)
}

/// Materials that tolerate a straight plunge. Aluminium is emphatically not one of them;
/// PVC foam, MDF and most plastics are.
pub fn allows_plunge(material: &str) -> bool {
    let m = material.to_ascii_lowercase();
    if m.contains("alumin") || m.contains("6061") || m.contains("7075") || m.contains("steel") {
        return false;
    }
    if m.contains("brass") || m.contains("copper") || m.contains("titanium") {
        return false;
    }
    true
}

/// Adjust a nominal side-milling feed rate for radial engagement (`ae / D`) in metals.
///
/// Full-width slotting (`ae / D >= 0.90`, 180° wrap) carries peak chip thickness and chip-evacuation
/// drag with no radial chip thinning, so non-plungeable metals are derated to 70% of nominal feed.
/// Light partial-width cuts (`ae / D < 0.40`, e.g. adaptive clearing) experience radial chip
/// thinning (`h_max / fz = 2 * sqrt(r * (1 - r))`) and receive bounded chip-thinning compensation
/// (capped at 1.35×). Moderate partial-width cuts (`0.40..0.90`) and soft/plungeable materials keep
/// their nominal feed unchanged.
pub fn engagement_feed(nominal_feed: f64, ae_ratio: f64, material: &str) -> f64 {
    if !nominal_feed.is_finite()
        || nominal_feed <= 0.0
        || !ae_ratio.is_finite()
        || ae_ratio <= 0.0
        || thermal::resin(material).is_some() || allows_plunge(material)
    {
        return nominal_feed;
    }
    let scale = if ae_ratio >= 0.90 {
        0.70
    } else if ae_ratio < 0.40 {
        let r = ae_ratio.clamp(0.05, 0.40);
        let sin_half = (r * (1.0 - r)).sqrt();
        (1.0 / (2.0 * sin_half)).clamp(1.0, 1.35)
    } else {
        1.0
    };
    ((nominal_feed * scale) * 10.0).round() / 10.0
}

/// Engagement-scaled feed for `settings`: returns `settings.feed` verbatim whenever the operator
/// pinned the feed (`settings.pin_feed == true`), otherwise applies [`engagement_feed`].
pub fn engagement_feed_for(settings: &Settings, ae_ratio: f64, material: &str) -> f64 {
    if settings.pin_feed {
        settings.feed
    } else {
        engagement_feed(settings.feed, ae_ratio, material)
    }
}

/// What the stock already is where an operation cuts.
///
/// An operation is planned against the material **as it stands when the operation runs**, not
/// against the pristine blank: a face that a previous roughing pass took down to z = −8.80 is the
/// surface the hole in it opens on, and a bore through that hole is 17.20 mm deep, not 26.00. The
/// two numbers a cut needs from the material are here, because they are the two the flute check
/// reads:
///
/// * `surface` — the Z the cut starts at, in the stock frame (0 is the blank's top, negative is
///   below it). The depth that matters to a cutter is `surface − depth`, not `−depth`.
/// * `clearance` — the radial room between the cutter's unfluted shank and the wall it goes down
///   beside, mm: `(gorge diameter − shank diameter) / 2`. A slot or a hole the cutter's own size
///   is 0, and then the shank bears on the wall as soon as it passes the flutes. A wide cavity is
///   tens of millimetres, and the shank hangs in open air there whatever the depth.
/// * `bottom` — the Z of the **underside of the material** at that spot, when the part has one.
///   A through hole is commanded past the part's underside to break out, and the blank below it
///   may be another 17 mm of air: the flutes cut from the surface to this underside, and the rest
///   of the travel is air a shank cannot rub on. `NEG_INFINITY` is a cut with nothing under it,
///   and then the commanded depth is the whole cut.
///
/// [`Default`] is the pristine blank with no clearance — `depth` measured from the stock top and
/// every cut past the flute refused — which is what every caller that has not modelled the stock
/// gets, so nothing becomes cuttable by accident.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reach {
    /// Z of the material surface the cut starts from, mm in the stock frame.
    pub surface: f64,
    /// Radial clearance between the tool's shank and the wall of the gorge it cuts down, mm.
    pub clearance: f64,
    /// Z of the underside of the material the cut passes through, mm in the stock frame;
    /// `NEG_INFINITY` when nothing under it is known, and then the commanded depth is the cut.
    pub bottom: f64,
}

impl Default for Reach {
    fn default() -> Self {
        Reach { surface: 0.0, clearance: 0.0, bottom: f64::NEG_INFINITY }
    }
}

impl Reach {
    /// The blank's top, with the given radial clearance: a cut whose depth is measured from the
    /// stock top, whose wall is `clearance` mm from the shank, and with nothing under it known.
    pub fn at_stock_top(clearance: f64) -> Self {
        Reach { surface: 0.0, clearance, bottom: f64::NEG_INFINITY }
    }

    /// The same reach, ending at the underside of the material at `bottom`.
    pub fn through_to(mut self, bottom: f64) -> Self {
        self.bottom = bottom;
        self
    }

    /// How far below the surface this cut reaches **in material**, mm, never negative: what the
    /// flutes must cover. A commanded depth past the material's own underside is air below it,
    /// which is the breakout a through hole is cut for, not flute length.
    pub fn cut_below(&self, depth: f64) -> f64 {
        (self.surface - depth.max(self.bottom)).max(0.0)
    }

    /// Whether an unfluted shank can bear on the wall at this clearance: below this the shank is
    /// close enough to the gorge that a cut past the flutes rubs it, and above it the shank hangs
    /// in open air.
    pub fn shank_bears(&self) -> bool {
        self.clearance + 1e-9 < SHANK_CLEARANCE_MM
    }
}

/// The least radial clearance, mm, at which an unfluted shank does **not** bear on the wall of the
/// gorge it is cutting down.
///
/// A cutter and its shank are the same diameter, so a hole the cutter's own size has zero
/// clearance: every millimetre past the flutes is shank against wall, and that is a refusal
/// whatever the material. Half a millimetre of radial room is the point this build stops calling
/// it a rub — a Ø6 mill in a Ø26.6 cavity has 10.3 mm and nothing to rub against, while a Ø3.175
/// mill in a Ø3.4 hole has 0.11 mm and no room at all. The number is stated in the refusal, so an
/// operator can argue with it.
pub const SHANK_CLEARANCE_MM: f64 = 0.5;

/// Shared argument checking: the numbers every operation needs to be sane.
pub(crate) fn check(id: &str, tool: &Tool, settings: &Settings, depth: f64, reach: Reach) -> Result<()> {
    if id.trim().is_empty() {
        return Err(Error::config("operation id must not be empty".to_string()));
    }
    tool.validate()?;
    if tool.is_side_cutter() || matches!(tool.kind, crate::tool::ToolType::ThreadMill) {
        return Err(Error::config(format!(
            "{id}: {} tool {} cannot be used in standard vertical-entry milling/drilling operations \
             (would plunge into solid); use ops::undercut or ops::thread_mill instead",
            tool.kind.as_str(),
            tool.id
        )));
    }
    settings.validate()?;
    z_levels(depth, settings.stepdown)?;
    // **The flutes, measured from the surface the cut starts on.** `depth` is a Z in the stock
    // frame; the cut the flutes have to cover is the material between the surface the operation
    // works from and that floor. Measuring it from the blank's top refused a 17.20 mm bore in a
    // cavity a previous pass had already taken down to −8.80 as if it were 26.00 mm deep.
    //
    // And a cut past the flutes is only the shank rubbing where there is a wall for it to rub:
    // `reach.clearance` is the radial room beside it. A wide cavity has room to spare and this is
    // not a refusal there; a slot, or a hole the cutter's own size, does not.
    let cut = reach.cut_below(depth);
    if cut > tool.flute_length + 1e-9 && reach.shank_bears() {
        return Err(Error::config(format!(
            "{id}: the cut reaches {cut:.2} mm below the surface at z = {:.2} mm, deeper than tool {}'s {} mm flute length, and the wall stands {:.2} mm from its shank (under the {SHANK_CLEARANCE_MM:.1} mm this build needs): the shank would rub",
            reach.surface, tool.id, tool.flute_length, reach.clearance
        )));
    }
    Ok(())
}

pub(crate) fn finish(
    id: &str,
    kind: OpType,
    tool: &Tool,
    settings: Settings,
    segs: Vec<Segment>,
) -> Operation {
    finish_with(id, kind, tool, settings, segs, None)
}

/// [`finish`], carrying what the operation says about climb and conventional.
pub(crate) fn finish_with(
    id: &str,
    kind: OpType,
    tool: &Tool,
    settings: Settings,
    segs: Vec<Segment>,
    direction: Option<crate::direction::DirectionReport>,
) -> Operation {
    Operation {
        id: id.to_string(),
        kind,
        tool: tool.id.clone(),
        settings,
        segments: segs,
        direction,
        entries: Vec::new(),
    }
}

/// Smallest offset at which eroding the region leaves nothing.
///
/// This is the largest inscribed radius of the region, found by bisection. Pockets use it
/// to know when the tool has stopped removing material, instead of looping until the
/// region happens to go empty at a `stepover` multiple.
pub fn offset_at_which_empty(region: &crate::region::Region) -> f64 {
    offset_limit(region, |_, _| false)
}

// Only a consumer that cannot distinguish any two limits in the remaining
// interval may stop the search. The generic measurement always runs 16 steps.
fn offset_limit(region: &crate::region::Region, settled: impl Fn(f64, f64) -> bool) -> f64 {
    let Some(bounds) = region.bounds() else {
        return 0.0;
    };
    let (width, height) = (bounds.width(), bounds.height());
    let diag = (width * width + height * height).sqrt();
    if diag <= 0.0 || region.is_empty() {
        return 0.0;
    }
    let trace = std::env::var_os("SC_CAM_TRACE_OFFSET").is_some();
    if trace {
        let loops = region.loops().len();
        let points: usize = region.loops().iter().map(Vec::len).sum();
        let finite = region.loops().iter().flatten().all(|p| p.x.is_finite() && p.y.is_finite());
        let mut areas: Vec<f64> =
            region.loops().iter().map(|l| crate::geom::polygon_signed_area(l).abs()).collect();
        areas.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let speck = |n: usize| areas.iter().rev().take(n).fold(f64::INFINITY, |acc, a| acc.min(*a));
        eprintln!(
            "offset_at_which_empty: diag={diag:.3} box={width:.3}x{height:.3} loops={loops} points={points} finite={finite} smallest_of_largest8={:.6} total_area={:.3}",
            speck(8),
            areas.iter().sum::<f64>()
        );
        if !finite {
            // A non-finite point converts to a saturated integer on the Milli grid and Clipper's
            // sweepline then spins on it. Refusing loudly beats hanging for half an hour.
            eprintln!("offset_at_which_empty: NON-FINITE point in region — returning 0");
            return 0.0;
        }
    }
    // A disc of radius `r` that lies inside the region has its own 2r x 2r bounding box inside
    // the region's, so 2r <= min(width, height): `min / 2` is a hard upper bound on the largest
    // inscribed radius (a rectangle attains it exactly). Starting there and doubling only if it
    // somehow fails is both a proof and up to six inflates cheaper than starting at the diagonal
    // and doubling to eight diagonals, which are the most expensive offsets Clipper can be asked
    // for.
    let mut hi = (width.min(height) / 2.0).max(f64::MIN_POSITIVE);
    let cap = diag * 8.0;
    let mut doublings = 0;
    loop {
        let started = std::time::Instant::now();
        let empty = region.inflate(-hi).is_empty();
        if trace {
            eprintln!(
                "offset_at_which_empty: inflate(-{hi:.4}) -> empty={empty} took {} ms",
                started.elapsed().as_millis()
            );
        }
        if empty || hi >= cap {
            break;
        }
        hi *= 2.0;
        doublings += 1;
        if doublings > 6 {
            break;
        }
    }
    let mut lo = 0.0;
    let searched = if trace { Some(std::time::Instant::now()) } else { None };
    let mut steps = 0;
    for _ in 0..16 {
        if settled(lo, hi) {
            break;
        }
        steps += 1;
        let mid = f64::midpoint(lo, hi);
        if region.inflate(-mid).is_empty() {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    if let Some(started) = searched {
        eprintln!(
            "offset_at_which_empty: bisection {steps} inflates took {} ms -> limit={:.4}",
            started.elapsed().as_millis(),
            f64::midpoint(lo, hi)
        );
    }
    f64::midpoint(lo, hi)
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn z_levels_end_exactly_at_the_floor() {
        let l = z_levels(-2.5, 1.0).expect("ok");
        assert_eq!(l, vec![-1.0, -2.0, -2.5]);
        let l = z_levels(-3.0, 1.0).expect("ok");
        assert_eq!(l, vec![-1.0, -2.0, -3.0]);
        let l = z_levels(-0.4, 1.0).expect("ok");
        assert_eq!(l, vec![-0.4]);
        assert!(z_levels(1.0, 1.0).is_err());
        assert!(z_levels(-1.0, 0.0).is_err());
    }

    /// A pass that starts on a surface below the stock's top — a 4th-axis bar's own face — steps
    /// down from *there*: the levels are the material it really takes, not the air above it.
    #[test]
    fn levels_from_a_surface_below_the_top_start_there() {
        // Five millimetres of air above a face at -5, three of material to take: one pass at -8.
        let l = z_levels_from(-5.0, -8.0, 2.0).expect("ok");
        assert_eq!(l, vec![-7.0, -8.0]);
        // A surface at the top is the same list as before: not one number moved.
        assert_eq!(z_levels_from(0.0, -2.5, 1.0).expect("ok"), z_levels(-2.5, 1.0).expect("ok"));
        // A surface above the stock's top is not a thing: the frame's Z = 0 is the highest the
        // blank reaches, so anything above it is a caller that has mixed up two frames.
        assert!(z_levels_from(0.5, -3.0, 1.0).is_err());
    }

    #[test]
    fn aluminium_never_plunges_by_default() {
        assert!(!allows_plunge("aluminum_6061"));
        assert!(!allows_plunge("ALUMINIUM"));
        assert!(!allows_plunge("steel_1018"));
        assert!(allows_plunge("pvc_foam"));
        assert!(allows_plunge("mdf"));
        assert!(allows_plunge("hdpe"));
    }

    #[test]
    fn a_square_goes_empty_at_its_half_width() {
        let r = crate::region::Region::rect(crate::geom::Bounds::new(
            crate::geom::P2::new(-20.0, -20.0),
            crate::geom::P2::new(20.0, 20.0),
        ));
        let d = offset_at_which_empty(&r);
        assert!((d - 20.0).abs() < 0.01, "{d}");
    }

    #[test]
    fn pinned_feed_is_never_scaled_by_any_op() {
        use crate::geom::{Bounds, P2};
        use crate::model::Segment;
        use crate::region::Region;
        use crate::tool::{Tool, ToolType};

        let mut tool = Tool::new("T1", ToolType::Flat, 6.0);
        tool.flute_length = 18.0;
        let pinned = Settings {
            feed: 300.0,
            plunge: 90.0,
            stepdown: 1.0,
            stepover: 1.0,
            pin_feed: true,
            ..Settings::default()
        };
        let reg = Region::rect(Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0)));

        let mut creq = contour::ContourRequest::new("c", &tool, pinned, &reg, contour::Side::Outside, -2.0);
        creq.material = "aluminum_6061".to_string();
        let op_c = contour::plan(&creq).expect("contour");

        let mut preq = pocket::PocketRequest::new("p", &tool, pinned, &reg, -2.0);
        preq.material = "aluminum_6061".to_string();
        let op_p = pocket::plan(&preq).expect("pocket");

        let mut areq = adaptive::AdaptiveRequest::new("a", &tool, pinned, &reg, -2.0);
        areq.engagement = 1.2;
        areq.material = "aluminum_6061".to_string();
        let op_a = adaptive::plan(&areq).expect("adaptive");

        let holes = [bore::Hole::new(P2::ORIGIN, 14.0)];
        let mut breq = bore::BoreRequest::new("b", &tool, pinned, &holes, -2.0);
        breq.material = "aluminum_6061".to_string();
        let op_b = bore::plan(&breq).expect("bore");

        let prims = [crate::geom::Prim::line(P2::new(-10.0, 0.0), P2::new(10.0, 0.0))];
        let mut treq = trace::TraceRequest::new("t", &tool, pinned, &prims, -2.0);
        treq.side = trace::TraceSide::On;
        treq.material = "aluminum_6061".to_string();
        let op_t = trace::plan(&treq).expect("trace");

        for op in [&op_c, &op_p, &op_a, &op_b, &op_t] {
            assert!(
                (op.settings.feed - 300.0).abs() < 1e-6,
                "{}: op.settings.feed mutated from pinned 300.0 to {}",
                op.id,
                op.settings.feed
            );
            for seg in &op.segments {
                match seg {
                    Segment::Feed { feed, .. } => assert!(
                        (*feed - 300.0).abs() < 1e-6 || (*feed - 90.0).abs() < 1e-6,
                        "{}: Segment::Feed mutated from pinned 300/90 to {feed}",
                        op.id
                    ),
                    Segment::Arc { feed, .. } => {
                        let f = feed.unwrap_or(op.settings.feed);
                        assert!(
                            (f - 300.0).abs() < 1e-6 || (f - 90.0).abs() < 1e-6,
                            "{}: Segment::Arc feed mutated from pinned 300/90 to {f}",
                            op.id
                        );
                    }
                    Segment::Rapid { .. } => {}
                }
            }
        }
    }
}