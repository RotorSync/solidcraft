//! **The three finishing strategies that follow the part's surface** — constant-Z, parallel and
//! pencil, in one planner.
//!
//! The rest of [`crate::ops`] is planar: every other planner is handed a [`crate::region::Region`],
//! an area in XY at one Z, and cuts it at that Z. These three are handed a [`HeightMap`] — the part
//! as it really is, one top per cell — and each answers a different question of it:
//!
//! * **Constant-Z (waterline)** — *what does the part's cross-section look like at this height?*
//!   The map is sectioned at every Z level and each section is offset by the cutter's radius, so
//!   the pass walks the wall at that level. Top-down, level by level, that is what finishes a wall
//!   too steep for a raster to reach: a vertical or near-vertical wall has no shallow region for a
//!   parallel pass to ride, and a raster would either skip it or cut it in steps.
//!
//! * **Parallel (raster)** — *how high is the part along this line?* Straight passes at a fixed
//!   stepover, the cutter's tip riding [`HeightMap::tip_z`] along each one. This is the pass for
//!   the shallow ground: where the surface is nearly horizontal a constant-Z contour leaves wide
//!   steps between levels (the step height is the stepdown times the slope), and a raster spaced
//!   at the stepover leaves a cusp instead, which is a hundredth of that.
//!
//! * **Pencil** — *where can this cutter not reach the surface at all?* `tip_z − top` is exactly
//!   that: the height the cutter's point must stand above the surface for its own flanks to clear
//!   the material around it. Where that is more than a rounding error and the surface is concave,
//!   the passes before this one left material standing in a corner, and no stepover will take it
//!   out — the cutter cannot get its corner into the corner. The pencil pass walks the band the
//!   cutter could not reach, at the height its corner *can* reach. It is the pass that makes the
//!   corner radius of the tool the thing that decides where it goes, which is why
//!   [`crate::tool::Tool::corner`] exists.
//!
//! # What all three state about themselves
//!
//! Every plan returns a [`FinishReport`] beside the operation: the cell the surface was read at,
//! the levels or rows it ran, the length it cuts, and **what it cannot reach**. That last number
//! is the honest one. A finishing path planned on a height field is exact only to the cell, and a
//! cutter has a shape: the report says the cell and the cusp, and the operation's notes print them
//! so a caller reads the tolerance instead of inferring one.
//!
//! The report is deliberately not a promise of "finished". `cam.verify`'s missed-material numbers
//! are what say whether the three passes together took the material off; the report says what the
//! planner knew when it planned them.

use crate::direction::{CutSense, DirectionPolicy, DirectionReport};
use crate::emit::PathBuilder;
use crate::error::{Error, Result};
use crate::geom::{polygon_signed_area, P2, P3};
use crate::model::{OpType, Operation};
use crate::ops::{check, finish_with, z_levels_from, Reach};
use crate::region::Region;
use crate::surface::{HeightMap, Profile};
use crate::tool::{Settings, Tool};

/// The least material, mm, that makes a corner worth a pencil pass.
///
/// Below this the cutter reaches the surface as closely as the map can tell, and a pass along it
/// would be cutting air. It is ten microns — finer than the cell of any map this build plans on
/// (0.05 mm at the finest) and finer than the machine holds — so the test never fires on rounding.
pub const PENCIL_MIN_MM: f64 = 0.01;

/// The steepest ground a **parallel** pass is planned on, as `|gradient|` (the tangent of the
/// angle from horizontal): √3, sixty degrees.
///
/// Past this a raster is the wrong pass — the rows run up and down the face, the cutter's tip
/// rides a wall its flanks are cutting, and the stepover measures a distance across the surface
/// that no longer means anything. The steep ground is the waterline's, and the parallel report
/// says how much of the part it left for it rather than pretending to have cut it.
pub const PARALLEL_MAX_SLOPE: f64 = 1.732_050_807_568_877_2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParallelMode {
    OneWayClimb,
    CompensatedBidirectional,
}

/// An uphill flank to the left is conventional for M3. A flat or a
/// purely longitudinal slope supplies no evidence of a cutting side.
fn climb_at(req: &FinishRequest<'_>, p: P3, left: P2) -> Option<bool> {
    let cross = match req.map.gradient_at(p.x, p.y) {
        Some((dx, dy)) if dx.is_finite() && dy.is_finite() => dx * left.x + dy * left.y,
        _ => {
            // At the outermost row the central stencil can fall outside
            // the map. Use a one-sided slope where the other sample exists.
            let h = req.map.cell_mm();
            let top = |d: f64| req.map.top_at(p.x + left.x * d, p.y + left.y * d);
            let z = top(0.)?;
            match (top(h), top(-h)) {
                (Some(a), Some(b)) => (a - b) / (2. * h),
                (Some(a), None) => (a - z) / h,
                (None, Some(b)) => (z - b) / h,
                _ => return None,
            }
        }
    };
    if !cross.is_finite() || cross.abs() < 1e-5 {
        return None;
    }
    Some((cross < 0.) == (req.policy.rotation == crate::direction::SpindleRotation::Clockwise))
}

/// What one finishing operation plans from: the surface, the cutter, and the numbers the job
/// states.
#[derive(Clone, Debug)]
pub struct FinishRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The part's own surface, in the stock frame.
    pub map: &'a HeightMap,
    /// The floor of the finish, mm in the stock frame (negative, and `0.0` is the stock's top).
    pub depth: f64,
    /// The Z the finish starts from: the material's own top, mm in the stock frame. Never above
    /// zero — the stock's top is the highest the blank reaches.
    pub from: f64,
    /// Material left standing on the wall, mm. The waterline offsets by it and the raster lifts by
    /// it, so a finish planned with an allowance is a semi-finish that a later pass takes off.
    pub stock_to_leave: f64,
    /// The raster's direction, degrees counter-clockwise from +X. Ignored by the other two.
    pub angle_deg: f64,
    /// **The least material a pencil pass will chase**, mm: a corner whose reach — `tip_z − top`,
    /// the height the cutter's point must stand above the surface for its flanks to clear the
    /// material around it — is shallower than this is left alone. `None` chases every cell the
    /// band arithmetic finds concave, which is what every pencil pass did before an operator could
    /// state a threshold; `Some(0.05)` is the pass that will not walk a corner worth less than
    /// fifty microns, because on a real part the shallow ones are thousands of lines that remove
    /// nothing.
    ///
    /// This is the operation's own tolerance, and it is stated rather than assumed for the same
    /// reason the map's cell is: an operator deciding whether a corner is worth a pass needs the
    /// number the decision was made at, not the fact that one was made.
    pub pencil_min_mm: Option<f64>,
    /// Full unmasked stock for proving entry and checking the unfluted stack.
    pub live_stock: Option<&'a HeightMap>,
    // Use the same unmodified assembly envelope as the engine replay
    // even as waterline levels clear stock for the next axial cut.
    initial_stock: Option<&'a HeightMap>,
    pub assembly: &'a [(f64, f64)],
    pub residual_tolerance: f64,
    /// Optional mask. NaN or infinite cells break a parallel run.
    pub parallel_stock: Option<&'a HeightMap>,
    pub parallel_mode: Option<ParallelMode>,
    pub parallel_min_feed: Option<f64>,
    /// A mandatory entry ramp for materials that cannot plunge.
    pub parallel_ramp_deg: Option<f64>,
    pub policy: DirectionPolicy,
    pub reach: Reach,
}

impl<'a> FinishRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        map: &'a HeightMap,
        depth: f64,
    ) -> Self {
        FinishRequest {
            id: id.into(),
            tool,
            settings,
            map,
            depth,
            from: 0.0,
            stock_to_leave: 0.0,
            angle_deg: 0.0,
            pencil_min_mm: None,
            live_stock: None,
            initial_stock: None,
            assembly: &[],
            residual_tolerance: 0.05,
            parallel_stock: None,
            parallel_mode: None,
            parallel_min_feed: None,
            parallel_ramp_deg: None,
            policy: DirectionPolicy::default(),
            reach: Reach::default(),
        }
    }

    fn contact(&self, p: P2, profile: &Profile) -> Option<f64> {
        if self.map.has_facets() || self.live_stock.is_some() {
            self.map.ball_contact(p, profile)
        } else {
            self.map.tip_z(p.x, p.y, profile)
        }
    }

    fn accessible(&self, p: P2, z: f64) -> bool {
        self.live_stock.is_none_or(|live| {
            // Limit axial immersion of the nose to one diameter, even
            // for a long-neck tool. At the flank a steep wall may stand
            // above the tip, but never above the cutting length.
            let initial = self.initial_stock.unwrap_or(live);
            let radius = self.tool.radius();
            live.ceiling(p, radius * 0.5) - z <= self.tool.diameter + 1e-9
                && live.ceiling(p, radius) - z <= self.tool.flute_length + 1e-9
                && self.assembly.iter().all(|&(r, lift)| z + lift > 0. || initial.ceiling(p, r + initial.cell_mm()) < z + lift - 0.01)
        })
    }

    fn check_surface(&self) -> Result<()> {
        let mut reach = self.reach;
        if let Some(stock) = self.live_stock {
            if stock.size() != self.map.size()
                || stock.bounds() != self.map.bounds()
                || !self.residual_tolerance.is_finite()
                || self.residual_tolerance < 0.
            {
                return Err(Error::config("rest finish needs matching stock and target grids and a nonnegative tolerance"));
            }
            HeightMap::check_sections(self.assembly, self.tool.flute_length, -self.depth)?;
            // Local checks use the assembled shank radius plus its full
            // required clearance. Without a shank keep the global flute cap.
            if self.assembly.iter().any(|&(r, l)| r > 0. && l <= self.tool.flute_length) {
                reach.clearance = super::SHANK_CLEARANCE_MM;
            }
        }
        check(&self.id, self.tool, &self.settings, self.depth, reach)
    }

    /// The cutter's shape for all finishing strategies.
    pub fn profile(&self) -> Profile {
        Profile::of_tool(self.tool)
    }
}

/// What a finishing pass is, in the numbers a caller can check it by.
///
/// Not a report of success: a report of **what was planned and what it cannot reach**, so the
/// operation's notes carry the tolerance instead of leaving it to be inferred.
#[derive(Clone, Debug, PartialEq)]
pub struct FinishReport {
    /// The cell the part's surface was read at, mm. Every statement here is limited by it.
    pub cell_mm: f64,
    /// The Z levels the pass was planned at (waterline: the levels it tried).
    pub levels: usize,
    /// How many of them found material to cut.
    pub levels_cut: usize,
    /// The closed rings the pass walks (waterline).
    pub rings: usize,
    /// The rows or lines the pass cuts (parallel, pencil).
    pub passes: usize,
    /// Cutting length, mm.
    pub length_mm: f64,
    /// The length of the **joins between one row and the next**, mm (parallel). A raster steps
    /// across the stepover on the part's own surface instead of retracting to the clearance plane,
    /// so this is cutting length the rows themselves do not count — the extra cut a pass pays for
    /// never lifting out of the material it is cutting.
    pub link_mm: f64,
    /// How many of the joins between a row (or a stretch of one) and the next were made along the
    /// surface (parallel).
    pub links: usize,
    /// How many joins could not follow the surface — the step would leave the part, or reach below
    /// the finish's floor or above its start — and retract to the clearance plane and plunge
    /// instead (parallel).
    pub retracts: usize,
    /// The highest Z the pass cuts at.
    pub from_z: f64,
    /// The lowest Z the pass cuts at.
    pub to_z: f64,
    /// **The material the cutter cannot reach**, mm: the worst `tip_z − top` inside the area this
    /// pass was planned over, among the corners it walks — a pencil pass's threshold leaves the
    /// shallower ones out, so this is the deepest corner it is chasing, not the deepest that
    /// exists. Zero on a ball nose over a surface it can follow; the corner depth on
    /// a sharp internal corner.
    pub leftover_mm: f64,
    /// The cusp height the stepover leaves, mm: `corner − √(corner² − stepover²/4)` on a rounded
    /// cutter, and the whole depth of the step on a square-cornered one. Waterline and pencil
    /// report `0.0` — their spacing is a level or a corner band, not a stepover.
    pub scallop_mm: f64,
    /// Ground the pass did not cut because it is steeper than [`PARALLEL_MAX_SLOPE`], mm².
    pub steep_left_mm2: f64,
    /// How deep a corner had to be to be walked by a pencil pass, mm: the operation's own
    /// threshold, echoed so the sentence the notes print names the number the decision was made at.
    /// [`PENCIL_MIN_MM`] on the other two passes, which do not read it.
    pub min_leftover_mm: f64,
}

impl FinishReport {
    fn new(cell_mm: f64) -> Self {
        FinishReport {
            cell_mm,
            levels: 0,
            levels_cut: 0,
            rings: 0,
            passes: 0,
            length_mm: 0.0,
            link_mm: 0.0,
            links: 0,
            retracts: 0,
            from_z: 0.0,
            to_z: 0.0,
            leftover_mm: 0.0,
            scallop_mm: 0.0,
            steep_left_mm2: 0.0,
            min_leftover_mm: PENCIL_MIN_MM,
        }
    }

    /// The tolerance sentence a finishing operation's notes print: the cell the surface was read
    /// at, what that leaves, and the cusp the spacing leaves.
    pub fn words(&self, cutter: &Profile) -> String {
        let mut said = format!(
            "planned on the part's own surface read at a {:.3} mm cell, so no pass here can follow it more closely than that",
            self.cell_mm
        );
        if self.scallop_mm > 0.0 {
            said.push_str(&format!(
                "; the stepover leaves a {:.4} mm cusp, which is material the check counts and only a finer stepover takes off",
                self.scallop_mm
            ));
        }
        // **How the rows are joined, because it is cut the rows do not count.** An operator reading
        // "N rows, L mm of cut" is owed the metres the pass spends stepping between them — and,
        // where a join could not follow the surface, the retracts that are left in the program.
        if self.links > 0 {
            said.push_str(&format!(
                "; {} join(s) between rows step across the stepover on the surface ({:.1} mm of cut), so the cutter takes the cusp it would otherwise lift through instead of rapid-ing up out of the cut",
                self.links, self.link_mm
            ));
        }
        if self.retracts > 0 {
            said.push_str(&format!(
                "; {} join(s) retract to the clearance plane instead, where the step would leave the part, or reach below this pass's floor or above its start",
                self.retracts
            ));
        }
        if self.steep_left_mm2 > 0.0 {
            said.push_str(&format!(
                "; {:.1} mm² stands steeper than 60°, which is the waterline's ground and is not cut here; \
                 where a wall meets the plate at a near-vertical tangent the map cannot place the surface inside \
                 a cell, so the pass rides that cell's high side and leaves its lip rather than cutting it",
                self.steep_left_mm2
            ));
        }
        if self.leftover_mm > self.min_leftover_mm {
            said.push_str(&format!(
                " and {:.3} mm of material stands where {} cannot reach it — a corner tighter than its own corner, which is what a pencil pass is for",
                self.leftover_mm,
                cutter.words()
            ));
        }
        if self.min_leftover_mm > PENCIL_MIN_MM {
            said.push_str(&format!(
                ", and corners shallower than the {:.3} mm threshold are left alone",
                self.min_leftover_mm
            ));
        }
        said
    }
}

// ---------------------------------------------------------------- constant Z

/// **Constant-Z finishing**: the part's section at each Z level, offset by the cutter's radius and
/// stock allowance, walked at that level from the top down.
///
/// The section is the map's own level set ([`HeightMap::section`]), so what the pass follows is the
/// part as the check reads it — one reading of one surface, not a second opinion about it. Each
/// ring is offset outward by `radius + stock` ([`Region::inflate`], the same Clipper offset every
/// pocket ring in this crate is built from), which is exactly where the tool's centre has to be for
/// its flutes to touch the wall.
///
/// **What it cannot do, and says so.** A level whose section surrounds no material is a level the
/// part does not reach, and it is skipped and counted (`levels − levels_cut`). A wall that leans
/// *outwards* going down has material below a level that the level above did not clear; the pass at
/// that level cuts it, which is the stepdown, and a stepdown wider than the lean leaves a step. The
/// report states the cell, which is the real limit.
pub fn plan_waterline(req: &FinishRequest<'_>) -> Result<(Operation, FinishReport)> {
    let tool = req.tool;
    let settings = req.settings;
    req.check_surface()?;
    if !req.stock_to_leave.is_finite() || req.stock_to_leave < 0.0 {
        return Err(Error::config(format!(
            "{}: stock_to_leave is material left on the wall in mm, so it cannot be negative (got {})",
            req.id, req.stock_to_leave
        )));
    }
    if req.map.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the part's surface is empty, so there is no wall to follow at any height",
            req.id
        )));
    }
    let profile = req.profile();
    let offset = profile.radius + req.stock_to_leave;
    let levels = z_levels_from(req.from, req.depth, settings.stepdown)?;
    let mut report = FinishReport::new(req.map.cell_mm());
    report.levels = levels.len();
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(req.parallel_ramp_deg.is_none());
    let mut direction = DirectionReport::new(&req.policy);
    let mut here: Option<P2> = None;
    let mut first_z: Option<f64> = None;
    let mut last_z = req.from;

    // Precompute the tool's clearance field ONCE across the height map (independent of Z level)
    // instead of recomputing `tip_z` for every cell on every depth slice.
    let tip_field =
        (profile.reach_above_tip() > 0.).then(|| req.map.sampled_like(|p| req.contact(p, &profile).unwrap_or(f64::NEG_INFINITY)));

    // A lower contour can use only stock actually removed at earlier
    // levels. Never infer clearance from a planned but skipped level.
    let mut remaining = req.live_stock.cloned();
    let mut applied = 0;
    for z in levels {
        if let Some(stock) = remaining.as_mut() {
            for pair in b.segments()[applied..].windows(2) {
                let [x, y, h] = pair[0].to();
                let [u, v, k] = pair[1].to();
                if h != k || h >= 0. || !matches!(pair[1], crate::model::Segment::Feed { .. }) {
                    continue;
                }
                let (a, end) = (P2::new(x, y), P2::new(u, v));
                let n = (a.dist(end) / stock.cell_mm()).ceil().max(1.) as usize;
                for i in 0..=n {
                    stock.clear_disc(a.lerp(end, i as f64 / n as f64), h, &profile);
                }
            }
            applied = b.segments().len().saturating_sub(1);
        }
        let req = &FinishRequest { initial_stock: req.live_stock, live_stock: remaining.as_ref(), ..req.clone() };
        let mut open_runs: Vec<Vec<P2>> = Vec::new();
        let (section, offset) = if let Some(raw_tip) = &tip_field {
            let target = z - req.stock_to_leave;
            let cell = req.map.cell_mm();
            let bnds = raw_tip.bounds();
            let margin = cell * 0.55;
            let on_level = |p: P2| -> bool {
                if p.x <= bnds.min.x + margin
                    || p.x >= bnds.max.x - margin
                    || p.y <= bnds.min.y + margin
                    || p.y >= bnds.max.y - margin
                {
                    return false;
                }
                // Tool center must stay over the part's defined heightmap domain (not out in a
                // `NEG_INFINITY` void beside an open-ended wall like `fillet_map`).
                if req.map.top_at(p.x, p.y).is_none() {
                    return false;
                }
                let fx = (p.x - bnds.min.x) / raw_tip.pitch().x - 0.5;
                let fy = (p.y - bnds.min.y) / raw_tip.pitch().y - 0.5;
                #[allow(clippy::cast_possible_truncation)]
                let (i0, j0) = (fx.floor() as isize, fy.floor() as isize);
                // Require the immediate 3x3 cell neighborhood to be finite so the abrupt ball-rim
                // drop-off beside `NEG_INFINITY` air boundaries is never mistaken for a wall level.
                for dj in 0..=1 {
                    for di in 0..=1 {
                        if !raw_tip.cell_top(i0 + di, j0 + dj).is_finite() {
                            return false;
                        }
                    }
                }
                // Guard against air-edge rim drop-offs on open-ended maps (e.g. `fillet_map` where
                // `raw_tip` stays finite 1 radius outside the map's finite part domain).
                let tip_here = raw_tip.top_at(p.x, p.y).unwrap_or(f64::NEG_INFINITY);
                if (tip_here - target).abs() > 0.25 {
                    return false;
                }
                // Check whether any immediate neighbor cell of `raw_tip` is `NEG_INFINITY` (one
                // cell from air): if so, verify exact `tip_z` does not gouge into the part.
                if let Some(live) = req.live_stock {
                    // Use the slope of the offset surface: on a steep
                    // wall the ball contacts well away from the tool axis.
                    if raw_tip.slope_at(p.x, p.y).unwrap_or(0.) < 1.19
                        || live.ceiling(p, profile.radius) <= z + req.residual_tolerance
                        || !req.accessible(p, z)
                    {
                        return false;
                    }
                }
                let near_air = !raw_tip.cell_top(i0 - 1, j0).is_finite()
                    || !raw_tip.cell_top(i0 + 2, j0).is_finite()
                    || !raw_tip.cell_top(i0, j0 - 1).is_finite()
                    || !raw_tip.cell_top(i0, j0 + 2).is_finite()
                    || !raw_tip.cell_top(i0 + 1, j0 - 1).is_finite()
                    || !raw_tip.cell_top(i0 + 1, j0 + 2).is_finite()
                    || !raw_tip.cell_top(i0 - 1, j0 + 1).is_finite()
                    || !raw_tip.cell_top(i0 + 2, j0 + 1).is_finite();
                if near_air {
                    return req.contact(p, &profile).is_some_and(|t| t - target <= 0.045);
                }
                true
            };
            // Marching squares linearly interpolates across each grid cell, but a ball's flank
            // rise `R - sqrt(R² - d²)` is sharply concave near `d = R` (vertical walls), so a
            // linearly interpolated vertex can land inside a vertical wall (`tip_z(p) > target`).
            // Push any such vertex outward along `-∇raw_tip` until exact `tip_z(p) <= target`.
            let snap_clear = |p: P2| -> P2 {
                let Some(t0) = req.contact(p, &profile) else { return p };
                if t0 <= target + 0.005 && (req.live_stock.is_none() || t0 >= target - 0.005) {
                    return p;
                }
                let h = cell * 0.5;
                let gx = raw_tip.top_at(p.x + h, p.y).unwrap_or(t0) - raw_tip.top_at(p.x - h, p.y).unwrap_or(t0);
                let gy = raw_tip.top_at(p.x, p.y + h).unwrap_or(t0) - raw_tip.top_at(p.x, p.y - h).unwrap_or(t0);
                let gn = gx.hypot(gy);
                if gn <= 1e-9 {
                    return p;
                }
                // Unit outward vector pointing down-gradient (away from the higher wall).
                let (ux, uy) = (-gx / gn, -gy / gn);
                // At a truly vertical face the clearance field jumps from
                // the rim to the floor. Back off by the chord sagitta so
                // adjacent samples can be joined without clipping the face.
                // Do not shift continuous (even very steep) contacts.
                let at_edge = |q: P2| {
                    if req.live_stock.is_some() && req.contact(q, &profile).is_none_or(|t| t < target - cell) {
                        let sag = (cell * cell / (4. * profile.radius)).min(0.01);
                        q + P2::new(ux, uy) * sag
                    } else {
                        q
                    }
                };
                if t0 < target {
                    // The interpolated crossing may be too far into air on
                    // a convex flank. Approach from the clear side.
                    let mut lo = 0.;
                    let mut hi = cell;
                    let point = |s| P2::new(p.x - ux * s, p.y - uy * s);
                    if req.contact(point(hi), &profile).is_none_or(|t| t < target) {
                        return p;
                    }
                    for _ in 0..7 {
                        let mid = (lo + hi) * 0.5;
                        if req.contact(point(mid), &profile).is_some_and(|v| v <= target) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    return at_edge(point(lo));
                }
                // Bracket the exact `tip_z == target` crossing up to `1.5 * cell` outward.
                let mut lo = 0.0_f64;
                let mut hi = 0.0_f64;
                let step = cell * 0.15;
                let mut found = false;
                for k in 1..=12 {
                    let s = k as f64 * step;
                    let q = P2::new(p.x + ux * s, p.y + uy * s);
                    match req.contact(q, &profile) {
                        Some(t) if t <= target + 0.005 => {
                            hi = s;
                            found = true;
                            break;
                        }
                        None => {
                            hi = s;
                            found = true;
                            break;
                        }
                        _ => lo = s,
                    }
                }
                if !found {
                    return P2::new(p.x + ux * (12.0 * step), p.y + uy * (12.0 * step));
                }
                for _ in 0..8 {
                    let mid = 0.5 * (lo + hi);
                    let q = P2::new(p.x + ux * mid, p.y + uy * mid);
                    let ok = req.contact(q, &profile).is_none_or(|t| t <= target + 0.005);
                    if ok {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                at_edge(P2::new(p.x + ux * hi, p.y + uy * hi))
            };
            let mut closed_rings: Vec<Vec<P2>> = Vec::new();
            for ring in raw_tip.section(target) {
                if ring.len() < 3 {
                    continue;
                }
                let flags: Vec<bool> = ring.iter().map(|&p| on_level(p)).collect();
                if req.live_stock.is_some() {
                    // Split at obstructed chords. A single sharp corner must not discard
                    // the whole of an otherwise accessible level.
                    let mut run = Vec::new();
                    let seam = flags.iter().position(|&ok| !ok).unwrap_or(0);
                    for (p, ok) in ring.iter().zip(&flags).cycle().skip(seam).take(ring.len() + 1) {
                        let next = ok.then(|| snap_clear(*p));
                        if next.is_none_or(|q| run.last().is_some_and(|&a| !waterline_clear(req, &[a, q], z, false))) {
                            if run.len() >= 2 {
                                open_runs.push(std::mem::take(&mut run));
                            }
                            run.clear();
                        }
                        if let Some(q) = next {
                            run.push(q);
                        }
                    }
                    if run.len() >= 2 {
                        open_runs.push(run);
                    }
                } else if flags.iter().all(|&ok| ok) {
                    closed_rings.push(ring.into_iter().map(&snap_clear).collect());
                } else if flags.iter().any(|&ok| ok) {
                    // Partial crossing (open wall terminating at the map's air boundary): extract
                    // contiguous runs that stay strictly on the level crossing and never walk the
                    // map's air-padded border.
                    let n = ring.len();
                    let start_bad = flags.iter().position(|&ok| !ok).unwrap_or(0);
                    let mut cur: Vec<P2> = Vec::new();
                    for step in 0..n {
                        let idx = (start_bad + step) % n;
                        if flags.get(idx).copied().unwrap_or(false) {
                            if let Some(&p) = ring.get(idx) {
                                cur.push(snap_clear(p));
                            }
                        } else if cur.len() >= 2 {
                            open_runs.push(std::mem::take(&mut cur));
                        } else {
                            cur.clear();
                        }
                    }
                    if cur.len() >= 2 {
                        open_runs.push(cur);
                    }
                }
            }
            (closed_rings, 0.0)
        } else {
            (req.map.section(z + profile.reach_above_tip()), offset)
        };
        let grown = if section.is_empty() {
            Region::empty()
        } else if offset > 0.0 {
            Region::new(section).inflate(offset)
        } else {
            Region::new(section)
        };
        if grown.is_empty() && open_runs.is_empty() {
            continue;
        }
        report.levels_cut += 1;
        first_z.get_or_insert(z);
        last_z = z;
        // Largest ring first, then nearest: the order a machinist walks them, so the tool is not
        // sent across the part between two rings it could have cut in one move.
        let mut order: Vec<usize> = (0..grown.loops().len()).collect();
        order.sort_by(|a, b| {
            let area = |i: usize| grown.loops().get(i).map_or(0.0, |l| polygon_signed_area(l).abs());
            area(*b).total_cmp(&area(*a))
        });
        if let Some(from) = here {
            order.sort_by(|a, b| {
                let dist = |i: usize| {
                    grown
                        .loops()
                        .get(i)
                        .and_then(|l| l.iter().copied().min_by(|p, q| p.dist(from).total_cmp(&q.dist(from))))
                        .map_or(f64::INFINITY, |p| p.dist(from))
                };
                dist(*a).total_cmp(&dist(*b))
            });
        }
        for i in order {
            let Some(ring) = grown.loops().get(i) else { continue };
            if ring.len() < 3 {
                continue;
            }
            // The material this ring bounds is inside it when it is an outline and outside it when
            // it is a hole; the direction policy needs that to pick the side the teeth enter from.
            let material_inside = !grown.is_hole(i);
            let oriented = req.policy.orient(ring, material_inside);
            // Rotate the ring seam to the vertex nearest the cutter's current position so
            // transitions between adjacent Z levels stay short instead of touring the part.
            let pts = rotate_ring_nearest(&oriented, here);
            let Some(start) = pts.first().copied() else { continue };
            let direct_step = req.parallel_ramp_deg.is_none()
                && b.position().is_some_and(|cur| {
                    let d_xy = cur.xy().dist(start);
                    let max_link = (4.0 * settings.stepdown).max(tool.diameter * 2.0);
                    if cur.z < z - 1e-6 || cur.z > settings.safe_z + 1e-6 || d_xy > max_link {
                        return false;
                    }
                    // Verify linear ramp from `cur` to `(start, z)` clears the part everywhere.
                    let samples = ((d_xy / (req.map.cell_mm().max(0.1))).ceil() as usize).clamp(3, 24);
                    for k in 0..=samples {
                        #[allow(clippy::cast_precision_loss)]
                        let t = k as f64 / samples as f64;
                        let qx = cur.x + (start.x - cur.x) * t;
                        let qy = cur.y + (start.y - cur.y) * t;
                        let qz = cur.z + (z - cur.z) * t;
                        if let Some(tz) = req.map.tip_z(qx, qy, &profile) {
                            if tz + req.stock_to_leave > qz + 0.015 {
                                return false;
                            }
                        }
                    }
                    true
                });
            if req.parallel_ramp_deg.is_some() {
                if !waterline_clear(req, &pts, z, true) { continue; }
                if !enter_finish(&mut b, req, P3::at(start, z), pts.iter().map(|&p| P3::at(p, z)))? {
                    continue;
                }
            } else if direct_step {
                b.feed(P3::at(start, z))?;
            } else {
                b.hop_to(start)?;
                // Down to the level at a point the tool's own radius keeps clear of the wall.
                // When the column above `start` is open air down to `z + stepdown`, descend
                // rapidly through open air at cutting feed and enter the last step at plunge rate.
                let air_z = (z + settings.stepdown).min(settings.safe_z);
                if air_z < settings.safe_z - 0.5
                    && air_z > z + 0.1
                    && req.map.tip_z(start.x, start.y, &profile).is_none_or(|t| t + req.stock_to_leave <= z + 0.03)
                {
                    b.air_reenter_to(P3::at(start, air_z))?;
                }
                b.feed_to(P3::at(start, z), settings.plunge)?;
            }
            let mut closed = Vec::with_capacity(pts.len() + 1);
            closed.extend_from_slice(&pts);
            closed.push(start);
            b.feed_polyline(&closed, z)?;
            let ccw = polygon_signed_area(&pts) > 0.0;
            direction.pass(req.policy.sense_of(material_inside, ccw), crate::direction::loop_length(&pts));
            here = Some(start);
            report.rings += 1;
        }
        for mut run in open_runs {
            if req.live_stock.is_some() {
                let dense: Vec<_> = run.iter().map(|&p| P3::at(p, z)).collect();
                let simple: Vec<_> = simplify_3d(&dense, 0.003).iter().map(|p| p.xy()).collect();
                if simple.len() >= 2 && simple.len() < run.len() && waterline_clear(req, &simple, z, false) {
                    run = simple;
                }
            }
            let Some(mut start) = run.first().copied() else { continue };
            let mut len = 0.0;
            let joined = b.position().is_some_and(|prev| {
                req.live_stock.is_some()
                    && (prev.z - z).abs() < 1e-9
                    && prev.xy().dist(start) <= tool.diameter
                    && waterline_clear(req, &[prev.xy(), start], z, false)
            });
            if joined {
                b.feed(P3::at(start, z))?;
                report.links += 1;
            } else if !enter_finish(&mut b, req, P3::at(start, z), run.iter().map(|&p| P3::at(p, z)))? {
                run.reverse();
                start = run[0];
                if !enter_finish(&mut b, req, P3::at(start, z), run.iter().map(|&p| P3::at(p, z)))? {
                    continue;
                }
            }
            let mut prev = start;
            for &p in run.iter().skip(1) {
                b.feed(P3::at(p, z))?;
                len += prev.dist(p);
                prev = p;
            }
            // An open run has no polygon winding. Read the actual
            // material side after choosing the accessible entry end.
            let mut climb = 0.;
            let mut conventional = 0.;
            for w in run.windows(2) {
                let d = w[1] - w[0];
                let length = w[0].dist(w[1]);
                if length > 1e-9 {
                    let left = P2::new(-d.y / length, d.x / length);
                    match climb_at(req, P3::at(w[0], z), left) {
                        Some(true) => climb += length,
                        Some(false) => conventional += length,
                        None => {}
                    }
                }
            }
            let sense = if climb > 0. && conventional == 0. {
                CutSense::Climb
            } else if conventional > 0. && climb == 0. {
                CutSense::Conventional
            } else {
                CutSense::Mixed
            };
            direction.pass(sense, len);
            here = Some(prev);
            report.rings += 1;
        }

    }

    if report.rings == 0 {
        return Err(Error::geometry(format!(
            "{}: no level between {:.3} mm and {:.3} mm crosses the part, so a constant-Z pass has nothing to follow: the part is shallower than the finish's floor, or its walls are outside the stock",
            req.id, req.from, req.depth
        )));
    }
    report.length_mm = direction.climb_mm + direction.conventional_mm + direction.mixed_mm;
    report.from_z = first_z.unwrap_or(0.0);
    report.to_z = last_z;
    // What the cutter cannot reach anywhere the pass went: the corner it cannot put into a corner.
    report.leftover_mm = worst_leftover(req);
    let op = finish_with(&req.id, OpType::Waterline, tool, settings, b.into_segments(), Some(direction));
    Ok((op, report))
}

// ---------------------------------------------------------------- parallel

/// **Parallel finishing**: straight passes at the stepover, the cutter's tip riding the surface.
///
/// Each row samples [`HeightMap::tip_z`], which is the shallowest the cutter's point may stand
/// without its own flanks cutting into what is around it — the surface itself for a ball nose on a
/// surface it can follow, and lifted where it cannot. So the pass is gouge-free by construction
/// rather than by being checked afterwards, and the only material it leaves is what the cutter's
/// shape leaves ([`FinishReport::leftover_mm`]) and the cusp the stepover leaves
/// ([`FinishReport::scallop_mm`]).
///
/// Ground steeper than [`PARALLEL_MAX_SLOPE`] is not cut: it is counted in
/// [`FinishReport::steep_left_mm2`] and left to the constant-Z pass, which is the pass that can
/// follow a wall.
///
/// One-way and rest cuts withdraw vertically under feed before returning at clearance.
/// **Alternating rows normally join along the surface.** A `hop_to` at the
/// end of a row lifts the cutter straight up from cut depth to the clearance plane, and the cusp
/// the riser beside it left standing is inside the ball's radius and above its flank at that
/// offset: the machine then takes a G0 up through up to a couple of tenths of material at every
/// row end, and a checker judging the lift with the cutter's whole body is right to call it a
/// rapid into material. So a row that follows another is reached with a short feed polyline at the
/// cutter's own tip height, sampled no coarser than the row is (the map's cell), which cuts the
/// cusp it would otherwise lift through. A join that cannot follow the surface — it would leave
/// the part, or go below this pass's floor or above where it starts — falls back to the
/// clearance-plane retract and plunge, and the count of both is in [`FinishReport`].
pub fn plan_parallel(req: &FinishRequest<'_>) -> Result<(Operation, FinishReport)> {
    let tool = req.tool;
    let settings = req.settings;
    req.check_surface()?;
    if req.map.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the part's surface is empty, so there is nothing to raster",
            req.id
        )));
    }
    if !req.angle_deg.is_finite() {
        return Err(Error::config(format!("{}: the raster angle must be a number of degrees", req.id)));
    }
    let profile = req.profile();
    let stepover = settings.effective_stepover(tool);
    let cell = req.map.cell_mm();
    // Sample at or finer than the map cell (capped at 0.15 mm) so linear chords across convex
    // ridges and bevel shoulders never cut into the surface between samples.
    let sample = cell.clamp(0.05, 0.15);
    // The joins between rows are short and few, so they are sampled at the map's own cell — the
    // finest the surface is known — rather than at the rows' coarser walking pitch.
    let join_sample = cell.max(0.01);
    let angle = req.angle_deg.to_radians();
    let (sin, cos) = angle.sin_cos();
    let u = P2::new(cos, sin);
    let v = P2::new(-sin, cos);
    let bounds = req.map.bounds();
    // The raster's extent, in the raster's own frame: both axes of the map's rectangle, projected.
    let corners = [
        P2::new(bounds.min.x, bounds.min.y),
        P2::new(bounds.max.x, bounds.min.y),
        P2::new(bounds.max.x, bounds.max.y),
        P2::new(bounds.min.x, bounds.max.y),
    ];
    let mut u0 = f64::INFINITY;
    let mut u1 = f64::NEG_INFINITY;
    let mut v0 = f64::INFINITY;
    let mut v1 = f64::NEG_INFINITY;
    for c in corners {
        let (cu, cv) = (c.x * u.x + c.y * u.y, c.x * v.x + c.y * v.y);
        u0 = u0.min(cu);
        u1 = u1.max(cu);
        v0 = v0.min(cv);
        v1 = v1.max(cv);
    }
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(false);
    let mut report = FinishReport::new(cell);
    report.scallop_mm = scallop_of(&profile, stepover);
    let mut first_z: Option<f64> = None;
    let mut last_z = req.from;
    // Where the cut last stopped — the point the next row's join starts from. `None` until the
    // first run, which has nothing to join to and takes the clearance-plane approach.
    let mut cursor: Option<P3> = None;
    // The row `cursor` belongs to. A link only makes sense into the row after it (or the next
    // stretch of the same row); across rows with no material the step is not a stepover, and a
    // diagonal across the gap is a cut nobody asked for.
    let mut cursor_row: Option<usize> = None;
    let rows = (((v1 - v0) / stepover).ceil().max(1.0)) as usize;
    let one_way = req.parallel_mode == Some(ParallelMode::OneWayClimb);
    // A rest mask breaks the surface into separate runs even on an alternating
    // raster. Every run needs the same entry and withdrawal as a one-way cut.
    let link_rest = !one_way && req.live_stock.is_some();
    let separate_runs = one_way || (req.parallel_stock.is_some() && !link_rest);
    // The ball may be touching a gentle lip while its axis is over a
    // steep wall. Split at the same offset-surface slope as waterline.
    let offset = link_rest.then(|| req.map.sampled_like(|p| req.contact(p, &profile).unwrap_or(f64::NEG_INFINITY)));
    let slope_map = offset.as_ref().unwrap_or(req.map);
    let mut lanes = Vec::new();
    let mut flip = false;
    for row in 0..=rows {
        #[allow(clippy::cast_precision_loss)]
        let vv = v0 + row as f64 * stepover;
        if vv > v1 + 1e-9 {
            break;
        }
        // The row, sampled no coarser than the cell, in whichever direction this row runs.
        let steps = (((u1 - u0) / sample).ceil().max(1.0)) as usize;
        let mut run: Vec<P3> = Vec::new();
        let mut runs: Vec<Vec<P3>> = Vec::new();
        for k in 0..=steps {
            #[allow(clippy::cast_precision_loss)]
            let t = if flip { u1 - (u1 - u0) * k as f64 / steps as f64 } else { u0 + (u1 - u0) * k as f64 / steps as f64 };
            let p = P2::new(u.x * t + v.x * vv, u.y * t + v.y * vv);
            if req.map.top_at(p.x, p.y).is_none() || req.parallel_stock.is_some_and(|stock| stock.top_at(p.x, p.y).is_none()) {
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
                continue;
            };
            // Steep ground is the waterline's: a raster row across a wall measures a stepover in a
            // direction the surface does not have.
            if req
                .live_stock
                .is_some_and(|stock| stock.ceiling(p, profile.radius) <= req.map.top_at(p.x, p.y).unwrap_or(0.) + req.residual_tolerance)
            {
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
                continue;
            }
            let slope = slope_map.slope_at(p.x, p.y).unwrap_or(0.0);
            if slope > PARALLEL_MAX_SLOPE {
                report.steep_left_mm2 += stepover * sample;
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
                continue;
            }
            let Some(mut z) = req.contact(p, &profile) else {
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
                continue;
            };
            // A point the finish's floor is below belongs to a deeper operation, not this one, and
            // a point above the highest the blank reaches is air.
            if z < req.depth - 1e-9
                || z > req.from + 1e-9
                || !req.accessible(p, z)
                || req.live_stock.is_some_and(|stock| stock.ceiling(p, profile.radius) <= z + req.residual_tolerance)
            {
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
                continue;
            }
            // The finishing allowance is material deliberately left standing: the pass rides that
            // much above the surface.
            z += req.stock_to_leave;
            run.push(P3::new(p.x, p.y, z));
        }
        if !run.is_empty() {
            runs.push(run);
        }
        lanes.push((flip, runs));
        flip = !one_way && !flip;
    }
    // Walk one island at a time. Follow neighbouring lanes before
    // starting another island, preserving each lane's feed direction.
    for first in 0..lanes.len() {
        let mut row = first;
        while !lanes[first].1.is_empty() || row != first {
            let (flip, runs) = &mut lanes[row];
            let mut flip = *flip;
            let mut pick = 0;
            if row != first {
                let Some(prev) = cursor else {
                    row = first;
                    continue;
                };
                let nearest =
                    runs.iter().enumerate().filter_map(|(i, r)| r.first().map(|p| (i, span(prev, *p)))).min_by(|a, b| a.1.total_cmp(&b.1));
                match nearest {
                    Some((i, d)) if d <= tool.diameter => pick = i,
                    _ => {
                        row = first;
                        continue;
                    }
                }
            }
            let mut r = runs.remove(pick);
            if link_rest && r.len() < 2 {
                continue;
            }
            if one_way {
                // A lone boundary sample has no cutting stroke or tangent.
                if r.len() < 2 {
                    continue;
                }
                // An isolated run can be on the opposite flank from the
                // previous one. A neutral vote keeps the default +u travel.
                let mut vote = 0.;
                for pair in r.windows(2) {
                    if let Some(climb) = climb_at(req, pair[0], v) {
                        let mm = pair[0].xy().dist(pair[1].xy());
                        vote += if climb { mm } else { -mm };
                    }
                }
                if vote < -1e-9 {
                    r.reverse();
                }
            }
            let Some(mut start) = r.first().copied() else { continue };
            let mut dense = Vec::with_capacity(r.len());
            dense.push(start);
            let mut prev = start;
            for q in r.iter().skip(1) {
                collect_surface_segment(&mut dense, req, &profile, prev, *q, 0);
                prev = *q;
            }
            // **Join the row to the one before it along the surface.** The alternative here —
            // `hop_to` — lifts vertically out of the cut, through the cusp the previous row left
            // standing beside it. The join is a feed polyline sampled no coarser than the rows are,
            // at the tip the ball must stand at to clear the part with its whole underside, so the
            // ball cuts that cusp on its way across instead of goring it at rapid rate.
            let mut joined = false;
            let next_to_cursor = matches!(cursor_row, Some(rr) if rr == row || rr + 1 == row);
            if !separate_runs && next_to_cursor {
                if let Some(prev) = cursor {
                    if let Some(points) = join_along_surface(req, &profile, prev, start, join_sample) {
                        let mut at = prev;
                        let mut moved = 0.0;
                        for q in points {
                            b.feed(q)?;
                            moved += span(at, q);
                            at = q;
                        }
                        report.links += 1;
                        report.link_mm += moved;
                        joined = true;
                    }
                }
            }
            if !joined {
                if !enter_finish(&mut b, req, start, dense.iter().copied())? {
                    // A run can end at a wall on one side only. Try the
                    // other end before leaving a gap across the basin.
                    if !link_rest {
                        continue;
                    }
                    dense.reverse();
                    let other = dense[0];
                    if !enter_finish(&mut b, req, other, dense.iter().copied())? {
                        row = first;
                        continue;
                    }
                    start = other;
                    r.reverse();
                    flip = !flip;
                }
                if cursor.is_some() {
                    report.retracts += 1;
                }
            }
            first_z.get_or_insert(start.z);
            last_z = start.z;
            let simplified = simplify_3d(&dense, 0.003);
            let mut emit_prev = start;
            let mut len = 0.0;
            let mut rate = settings.feed;
            if req.parallel_mode == Some(ParallelMode::CompensatedBidirectional) && !settings.pin_feed {
                let left = if flip { v * -1. } else { v };
                if let Some(floor) = req.parallel_min_feed.filter(|_| r.iter().all(|&p| climb_at(req, p, left) == Some(false))) {
                    rate = rate.min((0.9 * rate).max(floor));
                }
            }
            for (index, &q) in simplified.iter().enumerate().skip(1) {
                // Refinement can also produce a vertical corner within
                // a row. Split at that corner just as for a refused link.
                if req.parallel_ramp_deg.is_some() && emit_prev.z > q.z + 1e-9
                    && emit_prev.xy().dist(q.xy()) <= 1e-8
                {
                    if !req.accessible(q.xy(), q.z) || !enter_finish(&mut b, req, q, simplified[index..].iter().copied())? {
                        break;
                    }
                    report.retracts += 1;
                    emit_prev = q;
                    continue;
                }
                b.feed_to(q, rate)?;
                len += span(emit_prev, q);
                emit_prev = q;
            }
            if separate_runs {
                // Lift through the remaining cusp under feed. The next hop
                // traverses only at safe Z, including between disjoint runs.
                b.feed_to(P3::at(emit_prev.xy(), settings.safe_z), if req.live_stock.is_some() { settings.feed } else { settings.plunge })?;
            }
            report.length_mm += len;
            report.passes += 1;
            cursor = Some(emit_prev);
            cursor_row = Some(row);
            if link_rest && row + 1 < lanes.len() {
                row += 1;
            } else {
                row = first;
            }
        }
    }
    if report.passes == 0 {
        return Err(Error::geometry(format!(
            "{}: no row of the raster met the part between {:.3} mm and {:.3} mm — every point was either outside the part, steeper than {:.0}°, or below the finish's floor",
            req.id,
            req.from,
            req.depth,
            PARALLEL_MAX_SLOPE.atan().to_degrees()
        )));
    }
    report.from_z = first_z.unwrap_or(0.0);
    report.to_z = last_z;
    report.leftover_mm = worst_leftover(req);
    let op = finish_with(&req.id, OpType::Parallel, tool, settings, b.into_segments(), None);
    Ok((op, report))
}

fn waterline_clear(req: &FinishRequest<'_>, run: &[P2], z: f64, closed: bool) -> bool {
    if req.live_stock.is_none() {
        return true;
    }
    let profile = req.profile();
    run.iter().zip(run.iter().cycle().skip(1)).take(run.len() - usize::from(!closed)).all(|(&p, &q)| {
        let n = (p.dist(q) / (0.5 * req.map.cell_mm())).ceil().max(1.) as usize;
        (0..=n).all(|k| {
            let a = p.lerp(q, k as f64 / n as f64);
            req.accessible(a, z) && req.contact(a, &profile).is_none_or(|v| v + req.stock_to_leave <= z + 0.02)
        })
    })
}

/// Enter along the run itself. The final leg is the lowest, so every
/// previous leg clears the same refined cutter envelope. Never extend a
/// short run into a gap, or substitute a plunge if the surface rises too fast.
fn ramp_leg(start: P3, dense: &[P3], angle: f64, stepdown: f64, high: f64) -> Option<(P2, f64, u32)> {
    let slope = angle.min(crate::entry::DEFAULT_RAMP_ANGLE_DEG).to_radians().tan();
    let max_leg = (0.5 * stepdown).min(high - start.z) / slope;
    let mut end = start.xy();
    for p in dense.iter().skip(1) {
        let d = start.xy().dist(p.xy());
        if p.z > start.z + d * slope + 1e-9 {
            break;
        }
        if d >= max_leg {
            end = start.xy().lerp(p.xy(), max_leg / d);
            break;
        }
        end = p.xy();
    }
    let drop = slope * end.dist(start.xy());
    let legs = ((high - start.z) / drop).ceil();
    if !legs.is_finite() || !(1.0..=512.).contains(&legs) || start.xy().dist(end) < 0.01 {
        return None;
    }
    Some((end, drop, legs as u32))
}

/// Cross a short gap at feed only if the entire chord, including
/// the disc between samples, is in air. Unlike a rapid this link never
/// leaves the local pocket. Both columns remain subject to stack replay.
fn approach_air(b: &mut PathBuilder, req: &FinishRequest<'_>, entry: P3) -> Result<()> {
    if let (Some(stock), Some(prev)) = (req.live_stock, b.position()) {
        let d = prev.xy().dist(entry.xy());
        if prev.z < 0. && d <= 4. * req.tool.diameter {
            let n = (d / stock.cell_mm()).ceil().max(1.) as usize;
            let pad = 0.5 * d / n as f64;
            let mut z = entry.z.max(prev.z);
            for i in 0..=n {
                let p = prev.xy().lerp(entry.xy(), i as f64 / n as f64);
                z = z.max(stock.ceiling(p, req.tool.radius() + pad) + 0.1);
                for &(r, lift) in req.assembly {
                    if z + lift <= 0. {
                        z = z.max(req.initial_stock.unwrap_or(stock).ceiling(p, r + pad) + 0.1 - lift);
                    }
                }
                if z >= 0. {
                    break;
                }
            }
            if z < 0. {
                b.feed(P3::at(prev.xy(), z))?;
                b.feed(P3::at(entry.xy(), z))?;
                return b.air_reenter_to(entry);
            }
        }
    }
    b.hop_to(entry.xy())?;
    b.air_reenter_to(entry)
}

/// Enter along the low side when it has already been cleared. The
/// descent stops above the highest stock under the *whole* cutter.
/// With no live model the only proven plane is the top of the blank.
fn enter_finish(b: &mut PathBuilder, req: &FinishRequest<'_>, start: P3, points: impl Iterator<Item = P3>) -> Result<bool> {
    let settings = *b.settings();
    let Some(angle) = req.parallel_ramp_deg.filter(|_| start.z < 0.) else {
        b.hop_to(start.xy())?;
        b.feed_to(start, settings.plunge)?;
        return Ok(true);
    };
    let slope = angle.min(crate::entry::DEFAULT_RAMP_ANGLE_DEG).to_radians().tan();
    let mut high = 0.;
    if let Some(stock) = req.live_stock {
        let profile = req.profile();
        let ceiling = |p| (stock.ceiling(p, profile.radius) + 0.05).min(0.);
        high = ceiling(start.xy()).max(start.z + 0.01).min(0.);
        // Prefer an entry from air on the low side. Try both sides of a
        // ridge and across the lane when the local surface is flat.
        let (dx, dy) = req.map.gradient_at(start.x, start.y).unwrap_or_default();
        let angle = if dx.is_finite() && dy.is_finite() { (-dy).atan2(-dx) } else { 0. };
        for turn in [0., 1., -1., 2., -2., 3., -3., 4.] {
            let (sin, cos) = (angle + turn * std::f64::consts::FRAC_PI_4).sin_cos();
            let dir = P2::new(cos, sin);
            for k in 1..=64 {
                let d = f64::from(k) * stock.cell_mm() * 0.5;
                let p = start.xy() + dir * d;
                let z = start.z + d * slope;
                if !req.accessible(p, z) || req.contact(p, &profile).is_none_or(|v| v + req.stock_to_leave > z + 0.01) {
                    break;
                }
                if ceiling(p) <= z {
                    approach_air(b, req, P3::at(p, z))?;
                    b.feed_to(start, settings.plunge)?;
                    return Ok(true);
                }
            }
        }
    }
    let dense: Vec<_> = points.collect();
    let Some((end, drop, mut legs)) = ramp_leg(start, &dense, angle, settings.stepdown, high) else {
        if req.live_stock.is_some() || req.parallel_stock.is_some() {
            return Ok(false);
        }
        return Err(Error::geometry(format!("{}: insufficient room for a gentle entry at {start:?}", req.id)));
    };
    let xy = |n| if n % 2 == 0 { start.xy() } else { end };
    if let Some(stock) = req.live_stock {
        high = high.max((stock.ceiling(end, req.tool.radius()) + 0.05).min(0.));
        legs = ((high - start.z) / drop).ceil() as u32;
        if legs > 24 {
            return Ok(false);
        }
    }
    // A chord across a bent waterline need not clear the intervening wall.
    // Check the lowest leg, including the non-cutting assembly.
    let profile = req.profile();
    let n = (start.xy().dist(end) / (req.map.cell_mm() * 0.5)).ceil() as usize;
    for k in 1..=n {
        let t = k as f64 / n as f64;
        let p = start.xy().lerp(end, t);
        let z = start.z + drop * t;
        if !req.accessible(p, z) || req.contact(p, &profile).is_some_and(|v| v + req.stock_to_leave > z + 0.01) {
            return Ok(false);
        }
    }
    if high < 0. {
        approach_air(b, req, P3::at(xy(legs), high))?;
    } else {
        b.hop_to(xy(legs))?;
        b.feed_to(P3::at(xy(legs), high), settings.plunge)?;
    }
    for n in (0..legs).rev() {
        b.feed_to(P3::at(xy(n), start.z + f64::from(n) * drop), settings.plunge)?;
    }
    Ok(true)
}

/// **The points of a join from `from` to `to` along the part's surface, or `None` where the join
/// cannot follow it.**
///
/// Both ends are planned row points: each stands at the tip the cutter must occupy to clear the
/// part there (`HeightMap::tip_z`). The join samples the straight line between them no coarser than
/// the rows are sampled (`sample`, the map's cell clamped like theirs) and asks the same map what
/// tip it takes at each sample — so the polyline is a series of legal cutter positions, and the
/// cutter rides the cusp the stepover left rather than retracting through it.
///
/// `None` — the caller retracts and plunges — when a sample leaves the part, or wants a tip below
/// this pass's floor or above where it starts (another operation's ground, or air).
///
/// **Steep ground is not a reason to lift here.** A row refuses ground steeper than
/// [`PARALLEL_MAX_SLOPE`] because a pass *along* a wall measures a stepover in a direction the
/// surface does not have there; a join is one transit across the stepover, not a row, and its
/// samples stand at `tip_z`, the height that clears the part with the cutter's whole body. On the
/// dome's foot that is exactly the cusp this exists to cut: refusing the join there would put the
/// vertical lift back at every row end beside the steepest ground on the part.
fn join_along_surface(req: &FinishRequest<'_>, profile: &Profile, from: P3, to: P3, sample: f64) -> Option<Vec<P3>> {
    let d = from.xy().dist(to.xy());
    if req.live_stock.is_some() && d > req.tool.diameter {
        return None;
    }
    if !(d > 1e-9) || !sample.is_finite() || sample <= 0.0 {
        return None;
    }
    // At least two steps, so a join narrower than one sample (a row split by a single-cell seam)
    // still has a point judged in its middle instead of being accepted on its two ends alone.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let steps = ((d / sample).ceil() as usize).max(2);
    let mut points = Vec::with_capacity(steps);
    for k in 1..steps {
        #[allow(clippy::cast_precision_loss)]
        let t = k as f64 / steps as f64;
        let p = P2::new(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t);
        if req.map.top_at(p.x, p.y).is_none() {
            return None;
        }
        let mut z = req.contact(p, profile)?;
        if !req.accessible(p, z) {
            return None;
        }
        if z < req.depth - 1e-9 || z > req.from + 1e-9 {
            return None;
        }
        z += req.stock_to_leave;
        let previous = points.last().copied().unwrap_or(from);
        collect_surface_segment(&mut points, req, profile, previous, P3::at(p, z), 0);
    }
    // The arrival point is the row's own planned start: the join must land on it exactly, so the
    // row's first feed continues from where the join stopped instead of a rounding apart.
    let previous = points.last().copied().unwrap_or(from);
    collect_surface_segment(&mut points, req, profile, previous, to, 0);
    // Refinement may put an L-step at a cliff. For a link steeper
    // than the entry angle, prove the descending capsule is air or
    // decline it before emitting anything and use the normal ramp.
    if let Some(angle) = req.parallel_ramp_deg {
        let slope = angle.min(crate::entry::DEFAULT_RAMP_ANGLE_DEG).to_radians().tan();
        let mut prev = from;
        for &next in &points {
            let d = prev.xy().dist(next.xy());
            if prev.z - next.z > slope * d + 1e-9 {
                let mid = prev.xy().lerp(next.xy(), 0.5);
                if req.live_stock?.ceiling(mid, profile.radius + d * 0.5) > next.z + 1e-9
                    || !req.accessible(next.xy(), next.z)
                    || req.contact(next.xy(), profile)? + req.stock_to_leave > next.z + 1e-9
                {
                    return None;
                }
            }
            prev = next;
        }
    }
    Some(points)
}

/// The corner radius a profile's cusp is measured from, mm: the corner itself, capped at the radius.
fn corner_of(profile: &Profile) -> f64 {
    profile.corner.clamp(0.0, profile.radius.max(0.0))
}

/// The cusp height a stepover leaves under a rounded cutter, mm.
///
/// Two adjacent passes of a ball of radius `c`, centres `s` apart, cross at
/// `c − √(c² − (s/2)²)` above the bottom of the valley between them. A stepover wider than the
/// cutter's corner leaves the full corner standing, and the formula is clipped there.
pub fn scallop(corner: f64, stepover: f64) -> f64 {
    if !(corner.is_finite() && corner > 0.0) || !(stepover.is_finite() && stepover > 0.0) {
        return 0.0;
    }
    let half = (stepover / 2.0).min(corner);
    corner - (corner * corner - half * half).max(0.0).sqrt()
}

fn scallop_of(profile: &Profile, stepover: f64) -> f64 {
    scallop(corner_of(profile), stepover)
}

/// Rotate a closed ring so it starts at the vertex nearest `from`.
fn rotate_ring_nearest(ring: &[P2], from: Option<P2>) -> Vec<P2> {
    let Some(at) = from else {
        return ring.to_vec();
    };
    if ring.len() < 2 {
        return ring.to_vec();
    }
    let best = ring
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.dist(at).total_cmp(&b.dist(at)))
        .map_or(0, |(i, _)| i);
    let mut out = Vec::with_capacity(ring.len());
    if let Some(tail) = ring.get(best..) {
        out.extend_from_slice(tail);
    }
    if let Some(head) = ring.get(..best) {
        out.extend_from_slice(head);
    }
    out
}

/// 3D Douglas-Peucker polyline simplification keeping every point within `tol` mm of the exact
/// surface chain, eliminating flat-floor micro-chords and height-map jitter corner braking.
fn simplify_3d(pts: &[P3], tol: f64) -> Vec<P3> {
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
        let dz = b.z - a.z;
        let len2 = dx * dx + dy * dy + dz * dz;
        let mut best_d = -1.0_f64;
        let mut best_idx = i0;
        for idx in (i0 + 1)..i1 {
            let Some(&p) = pts.get(idx) else { continue };
            let d = if len2 <= 1e-18 {
                span(a, p)
            } else {
                let t = (((p.x - a.x) * dx + (p.y - a.y) * dy + (p.z - a.z) * dz) / len2)
                    .clamp(0.0, 1.0);
                let q = P3::new(a.x + t * dx, a.y + t * dy, a.z + t * dz);
                span(q, p)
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

/// Collect a gouge-free point chain from `a` to `target` along the surface without letting a
/// linear chord slash through a sharp convex shoulder or vertical wall.
fn collect_surface_segment(
    out: &mut Vec<P3>,
    req: &FinishRequest<'_>,
    profile: &Profile,
    a: P3,
    target: P3,
    depth: u8,
) {
    let d_xy = a.xy().dist(target.xy());
    let dz = (target.z - a.z).abs();
    if d_xy > 0.02 && (dz > 0.04 || depth == 0) {
        let mid_xy = P2::new(0.5 * (a.x + target.x), 0.5 * (a.y + target.y));
        let z_lin = 0.5 * (a.z + target.z);
        if let Some(tip_mid) = req.contact(mid_xy, profile) {
            let z_req = (tip_mid + req.stock_to_leave).min(req.from);
            if z_req > z_lin + 0.01 {
                if depth < 4 && d_xy > 0.04 {
                    let mid = P3::new(mid_xy.x, mid_xy.y, z_req);
                    collect_surface_segment(out, req, profile, a, mid, depth + 1);
                    collect_surface_segment(out, req, profile, mid, target, depth + 1);
                    return;
                }
                // Unresolvable vertical step within 0.04 mm: take a gouge-free L-step over the lip.
                let corner = if target.z > a.z {
                    P3::new(a.x, a.y, target.z)
                } else {
                    P3::new(target.x, target.y, a.z)
                };
                out.push(corner);
                out.push(target);
                return;
            }
        }
    }
    out.push(target);
}

/// The distance between two tool positions, mm, including Z.
fn span(a: P3, b: P3) -> f64 {
    ((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z)).sqrt()
}

// ---------------------------------------------------------------- pencil

/// **Pencil finishing**: a pass along the bands the cutter cannot reach the surface in.
///
/// The criterion is the cutter's own geometry, not a guess about corners. `tip_z(p) − top(p)` is
/// how far above the surface the cutter's point has to stand for its flanks to clear the material
/// around `p`; it is zero on a ball nose over any surface it can follow, and it is the corner depth
/// in a valley tighter than the cutter's corner. So the band this pass walks is exactly the
/// material the two passes before it could not take off, and a part with no such band gets no
/// pencil pass at all rather than a pass along every edge.
///
/// Only **concave** ground counts: a flat cutter on a slope also cannot reach the surface (its rim
/// lifts it), but that is a step the stepdown fixes, not a corner a pencil pass fixes, and the
/// discrete Laplacian tells the two apart. The band is thinned to its ridge before it is walked, so
/// a pass is one line through the corner rather than every cell of it.
pub fn plan_pencil(req: &FinishRequest<'_>) -> Result<(Operation, FinishReport)> {
    let tool = req.tool;
    let settings = req.settings;
    req.check_surface()?;
    if req.map.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the part's surface is empty, so there is no corner to follow",
            req.id
        )));
    }
    let profile = req.profile();
    if let Some(min) = req.pencil_min_mm {
        if !min.is_finite() || min < 0.0 {
            return Err(Error::config(format!(
                "{}: the pencil threshold is the least material a corner is worth a line for, in mm, so it is zero or positive (got {min})",
                req.id
            )));
        }
    }
    let (nx, ny) = req.map.size();
    let mut report = FinishReport::new(req.map.cell_mm());
    report.min_leftover_mm = req.pencil_min_mm.unwrap_or(PENCIL_MIN_MM);
    // **How sharp the crease is at each cell** — the discrete Laplacian — and `NEG_INFINITY` where
    // the cell is not on one. The ridge is the line where this peaks, which is the corner: on a 45°
    // V every cell of both faces is equally *unreachable* by a ball (its tip stands the same
    // r(sec θ − 1) above the face), so "where the cutter cannot reach" cannot tell the corner from
    // the walls — the curvature can, and does.
    let mut crease = vec![f64::NEG_INFINITY; nx * ny];
    let mut on_the_crease = 0usize;
    let mut worst: f64 = 0.0;
    for j in 0..ny {
        for i in 0..nx {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let (i, j) = (i as isize, j as isize);
            let top = req.map.cell_top(i, j);
            if !top.is_finite() {
                continue;
            }
            // **Concave only, and tested first.** A valley is where the cell sits below its
            // neighbours — `h(i−1) + h(i+1) + h(j−1) + h(j+1) − 4h > 0` — and a convex or flat cell
            // cannot hold a crease however the cutter is shaped. Testing it before the disc below is
            // walked is the difference between a pencil pass that plans in a second on a real part
            // and one that does not.
            //
            // The threshold is a millionth of a millimetre and not zero on purpose: a straight slope
            // in floating point sums to ±1e-16, and `> 0.0` would call every 45° face in the part a
            // corner — the band would then be the whole face, which is what a pencil pass must not
            // become.
            let lap = req.map.cell_top(i - 1, j)
                + req.map.cell_top(i + 1, j)
                + req.map.cell_top(i, j - 1)
                + req.map.cell_top(i, j + 1)
                - 4.0 * top;
            if !(lap > 1e-6)
                || req.live_stock.is_some_and(|stock| lap < req.residual_tolerance || stock.cell_top(i, j) <= top + req.residual_tolerance)
            {
                continue;
            }
            let p = req.map.cell_centre(i.max(0) as usize, j.max(0) as usize);
            // **A crease is between two surfaces a pass could ride.** The foot of a sheer wall is
            // concave too, but the pass along it is the 2.5D operation that finishes that wall, and
            // a pencil pass there would ride the cutter's own tangent plane five millimetres above
            // the floor and cut air. The steep ground is the waterline's, as it is for the raster.
            let Some(slope) = req.map.slope_at(p.x, p.y) else { continue };
            if slope > PARALLEL_MAX_SLOPE {
                continue;
            }
            let Some(tip) = req.contact(p, &profile) else { continue };
            // The finish's own Z range: a corner above where this operation starts or below its
            // floor belongs to another level of the job.
            if tip < req.depth - 1e-9 || tip > req.from + 1e-9 {
                continue;
            }
            // **A corner shallower than the operator's threshold is not worth a line.** The
            // reach is what the pass would have to take off; below the threshold the line cuts
            // air at the map's own rounding, and on a real part that is thousands of lines of it.
            // No threshold is every concave cell, which is what a pencil pass always walked.
            if let Some(min) = req.pencil_min_mm {
                if (tip - top) < min {
                    continue;
                }
            }
            #[allow(clippy::cast_sign_loss)]
            let at = j as usize * nx + i as usize;
            if let Some(slot) = crease.get_mut(at) {
                *slot = lap;
                on_the_crease += 1;
                worst = worst.max((tip - top).max(0.0));
            }
        }
    }
    report.leftover_mm = worst;
    if on_the_crease == 0 {
        return Err(Error::geometry(format!(
            "{}: the part has no crease for a pencil pass — every millimetre of it is flat, convex, a wall steeper than {:.0}°, or a crease shallower than the {:.3} mm threshold, so there is no line through a corner for {} to follow",
            req.id,
            PARALLEL_MAX_SLOPE.atan().to_degrees(),
            req.pencil_min_mm.unwrap_or(PENCIL_MIN_MM),
            profile.words()
        )));
    }
    // The band, as a lookup: the crease value at a cell, or `NEG_INFINITY` where the cell is not on
    // a crease. Off the map is off the band.
    let band = |i: isize, j: isize| -> f64 {
        if i < 0 || j < 0 || i >= nx as isize || j >= ny as isize {
            return f64::NEG_INFINITY;
        }
        #[allow(clippy::cast_sign_loss)]
        let k = j as usize * nx + i as usize;
        crease.get(k).copied().unwrap_or(f64::NEG_INFINITY)
    };
    // **The band, as a grid.** A cell is on the crease when the Laplacian found it concave; the line
    // this pass walks is the middle of that band, and finding the middle needs the band's own
    // extent on either side of a cell.
    let mut in_band = vec![false; nx * ny];
    for (k, v) in crease.iter().enumerate() {
        in_band[k] = *v >= 0.0;
    }
    let on = |i: isize, j: isize| -> bool {
        i >= 0 && j >= 0 && i < nx as isize && j < ny as isize && in_band[j as usize * nx + i as usize]
    };
    // **The band's cross-section through a cell**, as the first and last cell of the run it lies in:
    // along X when `along_y` is false, along Y when it is true.
    #[allow(clippy::cast_precision_loss)]
    let run = |i: isize, j: isize, along_y: bool| -> (f64, f64) {
        let (mut lo, mut hi) = if along_y { (j, j) } else { (i, i) };
        while on(if along_y { i } else { lo - 1 }, if along_y { lo - 1 } else { j }) {
            lo -= 1;
        }
        while on(if along_y { i } else { hi + 1 }, if along_y { hi + 1 } else { j }) {
            hi += 1;
        }
        (lo as f64, hi as f64)
    };
    // **Where a line point stands across the crease: the crease's own minimum, found on the surface
    // to better than a cell.**
    //
    // A cell cannot place the line closer than half a cell, and on a channel the crease falls
    // *between* the two cells the raster sampled, so the line ends up offset by whatever phase the
    // grid happens to have — here 0.05 mm. A ball riding 0.05 mm off a channel's axis runs down one
    // flank and leaves the other standing by its own fall-off, which is `r − √(r² − off²)` growing
    // roughly quadratically: at the Ø2 ball's own rim, a twentieth of a millimetre of offset is a
    // tenth of a millimetre of witness on the far flank. The middle of a two-cell band is no better:
    // it is the average of two samples that are not the same distance from the crease.
    //
    // The cross-section of a crease is a valley, so it is locally a parabola, and a least-squares
    // parabola through the samples *across the cutter's own footprint* puts its vertex on the crease
    // to a fraction of a cell without trusting any single sample. The footprint is the window
    // because that is the ground the cutter's flank can reach: further out is the wall the other
    // passes finish, and it pulls the vertex off the crease. Three guards keep a fit the samples do
    // not support from walking the line off the band: it is used only where the parabola opens
    // upwards with a real curvature (a flat-bottomed band has none and keeps its middle), only with
    // enough samples to fit three unknowns, and never further than a cell and a half from the band's
    // middle.
    #[allow(clippy::cast_precision_loss)]
    let across = |c: (isize, isize)| -> P2 {
        let (i, j) = c;
        let (xl, xh) = run(i, j, false);
        let (yl, yh) = run(i, j, true);
        let origin = req.map.cell_centre(0, 0);
        let cell = req.map.cell_mm();
        // The crease runs along the *longer* run; the line is placed across the shorter one.
        let across_y = xh - xl > yh - yl;
        let (lo, hi) = if across_y { (yl, yh) } else { (xl, xh) };
        let mid = 0.5 * (lo + hi);
        // The window: the band's own run, widened to the cutter's footprint on both sides.
        let reach = (profile.radius / cell.max(1e-9)).max(1.0);
        let n_cross = if across_y { ny } else { nx } as f64;
        let k0 = ((mid - reach).floor()).min(lo).max(0.0) as isize;
        let k1 = ((mid + reach).ceil()).max(hi).min(n_cross - 1.0) as isize;
        let (mut s0, mut s1, mut s2, mut s3, mut s4) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
        let (mut t0, mut t1, mut t2) = (0.0_f64, 0.0_f64, 0.0_f64);
        for k in k0..=k1 {
            let h = if across_y { req.map.cell_top(i, k) } else { req.map.cell_top(k, j) };
            if !h.is_finite() {
                continue;
            }
            let u = k as f64 - mid;
            s0 += 1.0;
            s1 += u;
            s2 += u * u;
            s3 += u * u * u;
            s4 += u * u * u * u;
            t0 += h;
            t1 += u * h;
            t2 += u * u * h;
        }
        // h(u) = a + b·u + c·u², solved from the normal equations by elimination with pivoting.
        let mut m3 = [[s0, s1, s2, t0], [s1, s2, s3, t1], [s2, s3, s4, t2]];
        let mut solvable = s0 >= 5.0;
        for col in 0..3 {
            let mut piv = col;
            for r in col + 1..3 {
                if m3[r][col].abs() > m3[piv][col].abs() {
                    piv = r;
                }
            }
            m3.swap(col, piv);
            let d = m3[col][col];
            if !(d.abs() > 1e-12) {
                solvable = false;
                break;
            }
            for r in 0..3 {
                if r == col {
                    continue;
                }
                let f = m3[r][col] / d;
                for q in col..4 {
                    m3[r][q] -= f * m3[col][q];
                }
            }
        }
        let mut vertex = 0.0_f64;
        if solvable {
            let (b, a2) = (m3[1][3] / m3[1][1], m3[2][3] / m3[2][2]);
            // Opening upwards with a curvature the raster can resolve, and near enough the band.
            if a2 > 1e-6 {
                vertex = (-b / (2.0 * a2)).clamp(-1.5, 1.5);
            }
        }
        if !vertex.is_finite() {
            vertex = 0.0;
        }
        let cross = if across_y { origin.y } else { origin.x } + (mid + vertex) * cell;
        let mut p = if across_y {
            P2::new(origin.x + i as f64 * cell, cross)
        } else {
            P2::new(cross, origin.y + j as f64 * cell)
        };
        // On an asymmetric floor-to-wall concave fillet (flat floor on one side, steep wall on the
        // other), the ridge cell can sit inside the wall-lifted band where `tip_z >> top`. Slide
        // orthogonally down-gradient of `tip_z` until `tip_z` reaches its bitangent floor contact
        // (stops dropping while still kissing the fillet/wall). Symmetric V-grooves and channels sit
        // at a local minimum of `tip_z` already, so neither direction lowers `tip_z` and `p` stays.
        if let (Some(t0), Some(h0)) = (req.contact(p, &profile), req.map.top_at(p.x, p.y)) {
            if t0 - h0 > 0.05 {
                let step_d = (cell * 0.25).clamp(0.02, 0.05);
                let dir_vec = if across_y { P2::new(0.0, 1.0) } else { P2::new(1.0, 0.0) };
                let z_pos = req.map.tip_z(p.x + dir_vec.x * step_d, p.y + dir_vec.y * step_d, &profile);
                let z_neg = req.map.tip_z(p.x - dir_vec.x * step_d, p.y - dir_vec.y * step_d, &profile);
                let sign = match (z_pos, z_neg) {
                    (Some(zp), Some(zn)) if zp < t0 - 1e-4 && zp <= zn => Some(1.0_f64),
                    (Some(zp), Some(zn)) if zn < t0 - 1e-4 && zn < zp => Some(-1.0_f64),
                    (Some(zp), None) if zp < t0 - 1e-4 => Some(1.0_f64),
                    (None, Some(zn)) if zn < t0 - 1e-4 => Some(-1.0_f64),
                    _ => None,
                };
                if let Some(sgn) = sign {
                    let max_steps = ((profile.radius * 1.25) / step_d).ceil() as usize;
                    let mut cur_p = p;
                    let mut cur_z = t0;
                    let mut best_p = p;
                    let mut best_z = t0;
                    let mut flat_steps = 0usize;
                    for _ in 0..max_steps {
                        let next_p = P2::new(
                            cur_p.x + sgn * dir_vec.x * step_d,
                            cur_p.y + sgn * dir_vec.y * step_d,
                        );
                        let Some(next_z) = req.map.tip_z(next_p.x, next_p.y, &profile) else {
                            break;
                        };
                        let next_h = req.map.top_at(next_p.x, next_p.y).unwrap_or(next_z);
                        if next_z < best_z - 1e-3 {
                            best_p = next_p;
                            best_z = next_z;
                            flat_steps = 0;
                        } else if next_z <= cur_z + 1e-3 && (next_z - next_h) > 0.03 {
                            // Still high above the floor on a discrete sampling step: keep sliding.
                            flat_steps += 1;
                            if flat_steps > 4 {
                                break;
                            }
                        } else {
                            // Reached bitangent floor contact or began climbing the far wall.
                            break;
                        }
                        cur_p = next_p;
                        cur_z = next_z;
                    }
                    p = best_p;
                }
            }
        }
        p
    };
    // **The line through the corner is the band's lowest contour.** A rounded crease on a height
    // field is a band several cells wide whose middle is a *plateau* of equal depth: the medial axis
    // of a plateau is a blob, and a blob is not a pass. The material a pencil pass is for stands
    // where the surface is lowest, so a band cell is on the line when nothing beside it is lower
    // and, on a plateau, when the cell before it on both axes is not equal too — which leaves one
    // line down a channel that runs along either axis and one line down a V. Where each of its cells
    // *stands* is then the crease's own minimum across the band, found on the surface, above.
    let mut ridge: Vec<(isize, isize)> = Vec::new();
    for j in 0..ny as isize {
        for i in 0..nx as isize {
            if !(band(i, j) >= 0.0) {
                continue;
            }
            let top = req.map.cell_top(i, j);
            let lower = |di: isize, dj: isize| req.map.cell_top(i + di, j + dj) < top - 1e-9;
            let equal = |di: isize, dj: isize| (req.map.cell_top(i + di, j + dj) - top).abs() <= 1e-9;
            if lower(-1, 0) || lower(1, 0) || lower(0, -1) || lower(0, 1) {
                continue;
            }
            if equal(-1, 0) && equal(0, -1) {
                continue;
            }
            ridge.push((i, j));
        }
    }
    if ridge.is_empty() {
        // Every cell of the band is on its edge: a band with no interior. Walk all of it rather than
        // none — the material is still there.
        for j in 0..ny as isize {
            for i in 0..nx as isize {
                if band(i, j) >= 0.0 {
                    ridge.push((i, j));
                }
            }
        }
    }
    // **Where each ridge cell sits**, so a step along the band is a lookup rather than a scan: a
    // corner band on a real part is thousands of cells, and scanning them for the next one was
    // quadratic in them — minutes on a part this build plans, for a pass that is a few hundred
    // millimetres long.
    let mut index: std::collections::HashMap<(isize, isize), usize> = std::collections::HashMap::with_capacity(ridge.len());
    for (k, c) in ridge.iter().enumerate() {
        index.insert(*c, k);
    }
    let mut taken = vec![false; ridge.len()];
    // A ridge cell as a point of the pass: the cutter's tip where its own corner can reach, lifted
    // by the material the operation was asked to leave.
    let point = |c: (isize, isize)| -> Option<P3> {
        let p = across(c);
        let tip = req.contact(p, &profile)?;
        let z = (tip + req.stock_to_leave).min(req.from);
        (z >= req.depth - 1e-9).then_some(P3::new(p.x, p.y, z))
    };
    // The next cell of this line: the nearest one not yet walked, within two cells — a ridge step
    // is a cell step, and two allows for the diagonal a square grid cannot express.
    let nearest = |from: (isize, isize), done: &[bool]| -> Option<usize> {
        let mut best: Option<(usize, isize)> = None;
        for dj in -2..=2 {
            for di in -2..=2 {
                if di == 0 && dj == 0 {
                    continue;
                }
                let Some(&k) = index.get(&(from.0 + di, from.1 + dj)) else { continue };
                if done.get(k).copied().unwrap_or(true) {
                    continue;
                }
                let d = di * di + dj * dj;
                if best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((k, d));
                }
            }
        }
        best.map(|(k, _)| k)
    };
    let degree = |k: usize| -> usize {
        let c = ridge.get(k).copied().unwrap_or((0, 0));
        let mut n = 0;
        for dj in -1..=1 {
            for di in -1..=1 {
                if di == 0 && dj == 0 {
                    continue;
                }
                if index.contains_key(&(c.0 + di, c.1 + dj)) {
                    n += 1;
                }
            }
        }
        n
    };
    // Start at the ends of the band — the cells with the fewest neighbours — so each line is walked
    // once from one end to the other instead of stopping in its middle and starting again.
    let mut start_order: Vec<usize> = (0..ridge.len()).collect();
    start_order.sort_by_key(|k| degree(*k));
    let mut lines: Vec<Vec<P3>> = Vec::new();
    for start in start_order {
        if taken.get(start).copied().unwrap_or(true) {
            continue;
        }
        if let Some(slot) = taken.get_mut(start) {
            *slot = true;
        }
        let Some(seed) = ridge.get(start).copied() else { continue };
        let mut cells: Vec<(isize, isize)> = vec![seed];
        let mut cur = start;
        while let Some(k) = nearest(ridge.get(cur).copied().unwrap_or(seed), &taken) {
            if let Some(slot) = taken.get_mut(k) {
                *slot = true;
            }
            if let Some(c) = ridge.get(k).copied() {
                cells.push(c);
            }
            cur = k;
        }
        // The half of the line behind the seed, walked and prepended: a closed band has no end and
        // the seed can be anywhere on it.
        let mut back: Vec<(isize, isize)> = Vec::new();
        let mut cur = start;
        while let Some(k) = nearest(ridge.get(cur).copied().unwrap_or(seed), &taken) {
            if let Some(slot) = taken.get_mut(k) {
                *slot = true;
            }
            if let Some(c) = ridge.get(k).copied() {
                back.push(c);
            }
            cur = k;
        }
        back.reverse();
        back.extend(cells);
        let line: Vec<P3> = back.iter().filter_map(|c| point(*c)).collect();
        if line.len() >= 2 {
            lines.push(line);
        }
    }
    if lines.is_empty() {
        return Err(Error::geometry(format!(
            "{}: the corner band {:.3} mm deep has no line through it wider than one cell, so there is nothing a pass could follow",
            req.id, worst
        )));
    }
    let mut b = PathBuilder::new(settings, req.depth).with_arc_fitting(false);
    let mut first_z: Option<f64> = None;
    let mut last_z = req.from;
    for line in lines {
        let Some(start) = line.first().copied() else { continue };
        if req
            .live_stock
            .is_some_and(|stock| !line.iter().any(|p| stock.top_at(p.x, p.y).is_some_and(|h| h > p.z + req.residual_tolerance)))
            || !line.iter().all(|p| req.accessible(p.xy(), p.z))
            || !enter_finish(&mut b, req, start, line.iter().copied())?
        {
            continue;
        }
        first_z.get_or_insert(start.z);
        last_z = start.z;
        let mut prev = start;
        for q in line.iter().skip(1) {
            b.feed(*q)?;
            report.length_mm += span(prev, *q);
            prev = *q;
        }
        report.passes += 1;
    }
    if report.passes == 0 {
        return Err(Error::geometry("pencil: no accessible corner with a safe entry"));
    }
    report.from_z = first_z.unwrap_or(0.0);
    report.to_z = last_z;
    let op = finish_with(&req.id, OpType::Pencil, tool, settings, b.into_segments(), None);
    Ok((op, report))
}

// ---------------------------------------------------------------- shared

/// The worst `tip_z − top` anywhere the part is, mm: how far the cutter has to stand above the
/// surface at the place it can reach least closely.
///
/// It is not a measure of what is left after the pass — the pass takes what its shape allows — it
/// is the material its shape makes unreachable, which is the number the report has to state.
fn worst_leftover(req: &FinishRequest<'_>) -> f64 {
    let profile = req.profile();
    let (nx, ny) = req.map.size();
    let stride = 1.max((nx * ny / 40_000).max(1));
    let mut worst: f64 = 0.0;
    let mut seen = 0usize;
    for j in 0..ny {
        for i in 0..nx {
            seen += 1;
            if seen % stride != 0 {
                continue;
            }
            let p = req.map.cell_centre(i, j);
            let Some(top) = req.map.top_at(p.x, p.y) else { continue };
            let Some(tip) = req.contact(p, &profile) else { continue };
            worst = worst.max(tip - top);
        }
    }
    worst
}

/// How long the pass is, mm — the number the estimate is built from, exposed so a report can state
/// it without walking the segments twice.
pub fn cut_length(op: &Operation) -> f64 {
    let mut prev: Option<P3> = None;
    let mut len = 0.0;
    for seg in &op.segments {
        let to = P3::from_array(seg.to());
        if let Some(p) = prev {
            if !matches!(seg, crate::model::Segment::Rapid { .. }) {
                len += span(p, to);
            }
        }
        prev = Some(to);
    }
    len
}

/// The sense a closed ring is walked in, for a report that has to say what it cut.
pub fn ring_sense(material_inside: bool, points: &[P2], policy: &DirectionPolicy) -> CutSense {
    policy.sense_of(material_inside, polygon_signed_area(points) > 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Bounds;

    fn square() -> Bounds {
        Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0))
    }

    fn ball(d: f64) -> Tool {
        Tool::new("B", crate::ToolType::Ball, d)
    }

    fn flat(d: f64) -> Tool {
        Tool::new("F", crate::ToolType::Flat, d)
    }

    /// The edge of a filleted lid: a flat top at z = 0 curving through a quarter circle of `radius`
    /// down to a floor at z = −radius, then flat. The circle's centre is at (radius, 0), so the
    /// surface stands vertical at x = 0 and level at x = radius — the geometry a fillet really is.
    fn fillet_map(radius: f64) -> HeightMap {
        HeightMap::from_fn(square(), 0.1, |x, y| {
            if y.abs() > 15.0 {
                return f64::NEG_INFINITY;
            }
            if x <= 0.0 {
                return 0.0;
            }
            if x >= radius {
                return -radius;
            }
            let d = radius - x;
            -(radius * radius - d * d).max(0.0).sqrt()
        })
    }

    #[test]
    fn a_waterline_pass_follows_a_curved_wall_at_every_level() {
        let map = fillet_map(8.0);
        let tool = flat(6.0);
        let mut req = FinishRequest::new("w", &tool, Settings { stepdown: 1.0, ..Settings::default() }, &map, -7.0);
        req.from = -0.5;
        let (op, report) = plan_waterline(&req).expect("a waterline");
        assert_eq!(op.kind, OpType::Waterline);
        assert!(report.levels_cut >= 6, "{report:?}");
        assert!(report.rings >= report.levels_cut, "{report:?}");
        // Every cutting move stays at its own level and never below the floor.
        let mut zs: Vec<f64> = Vec::new();
        for s in &op.segments {
            if matches!(s, crate::model::Segment::Feed { .. }) {
                let z = s.to()[2];
                assert!(z >= -7.0 - 1e-9 && z <= -0.5 + 1e-9, "feed at {z}");
                zs.push(z);
            }
        }
        zs.sort_by(f64::total_cmp);
        zs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        // One Z per level, not a ramp: a constant-Z pass cuts at constant Z.
        assert!(zs.len() >= 6, "levels {zs:?}");
        // And it says how closely it could follow the surface: the cell it was read at.
        assert!((report.cell_mm - 0.1).abs() < 1e-9, "{report:?}");
    }

    /// The distance from `p` to the nearest point of a set of closed rings, mm.
    fn distance_to_rings(p: P2, rings: &[Vec<P2>]) -> f64 {
        let mut best = f64::INFINITY;
        for r in rings {
            for k in 0..r.len() {
                let (a, b) = (r[k], r[(k + 1) % r.len()]);
                let (dx, dy) = (b.x - a.x, b.y - a.y);
                let len2 = dx * dx + dy * dy;
                let t = if len2 <= 1e-12 { 0.0 } else { (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0) };
                let q = P2::new(a.x + dx * t, a.y + dy * t);
                best = best.min(p.dist(q));
            }
        }
        best
    }

    #[test]
    fn a_waterline_ring_sits_a_radius_outside_the_wall_it_finishes() {
        // A block whose top is at -2 and whose wall stands at x = 0, so the section at -2.5 is a
        // rectangle and the tool centre has to be the cutter's radius outside it — everywhere,
        // including round the corners, where a ring offset by a radius is not a rectangle.
        let map = HeightMap::from_fn(square(), 0.1, |x, y| {
            if x > 0.0 && y.abs() <= 10.0 { -2.0 } else { f64::NEG_INFINITY }
        });
        let tool = flat(6.0);
        let mut req = FinishRequest::new("w", &tool, Settings { stepdown: 1.0, ..Settings::default() }, &map, -2.5);
        req.from = 0.0;
        let (op, report) = plan_waterline(&req).expect("a waterline");
        // The level at -1.0 is in the air above a part whose top is -2: it is skipped, and said.
        assert!(report.levels > report.levels_cut, "a level above the part is skipped: {report:?}");
        let section = map.section(-2.5);
        let mut nearest = f64::INFINITY;
        let mut furthest: f64 = 0.0;
        for s in &op.segments {
            if !matches!(s, crate::model::Segment::Feed { .. }) {
                continue;
            }
            let p = P2::new(s.to()[0], s.to()[1]);
            let d = distance_to_rings(p, &section);
            nearest = nearest.min(d);
            furthest = furthest.max(d);
        }
        // Every cutting move is the cutter's radius from the material: never closer (that would be
        // a gouge) and never further (that would leave the wall uncut).
        assert!(nearest >= 3.0 - 0.15, "a move cuts {:.3} mm from the wall, inside the radius", 3.0 - nearest);
        assert!(furthest <= 3.0 + 0.15, "a move stands {:.3} mm off the wall", furthest - 3.0);
    }

    /// **A ball's waterline is the level set of the tool's own clearance, not a section pushed a
    /// radius up a leaning wall.** The fillet falls from horizontal to vertical over 8 mm; on it,
    /// sectioning the part one radius *above* the level and offsetting that by the radius put the
    /// ball's equator into material the level had not cut — on the Ø24 dome of the acceptance
    /// fixture that was 2.7 mm of gouge, and `cam.verify` refused the program. Measured the way the
    /// raster is — the move against [`HeightMap::tip_z`] — every pass position now clears the part
    /// with the ball's whole underside, and every ring hugs the wall instead of chaining round the
    /// border of the map.
    #[test]
    fn a_ball_waterline_clears_a_leaning_wall_instead_of_bearing_into_it() {
        let map = fillet_map(8.0);
        let tool = ball(6.0);
        let profile = Profile::ball(3.0);
        let mut req = FinishRequest::new("w", &tool, Settings { stepdown: 1.0, ..Settings::default() }, &map, -7.0);
        req.from = -1.0;
        let (op, report) = plan_waterline(&req).expect("a waterline");
        assert_eq!(op.kind, OpType::Waterline);
        assert!(report.levels_cut >= 4, "the ball has to follow several levels: {report:?}");
        let mut worst: f64 = 0.0;
        let mut deepest_y: f64 = 0.0;
        let mut where_worst = (0.0, 0.0, 0.0);
        for s in &op.segments {
            if !matches!(s, crate::model::Segment::Feed { .. }) {
                continue;
            }
            let p = s.to();
            deepest_y = deepest_y.max(p[1].abs());
            let Some(tip) = map.tip_z(p[0], p[1], &profile) else { continue };
            // Never below the gouge-free tip: the ball's underside has to clear the part.
            if tip - p[2] > worst {
                worst = tip - p[2];
                where_worst = (p[0], p[1], p[2]);
            }
        }
        assert!(
            worst <= 0.05,
            "the ball's flank bears {worst:.3} mm into the part at {where_worst:?} (x, y, z): {report:?}"
        );
        // The map is 40 mm wide but the wall only runs |y| = 15: a ring found on the map's border
        // is the padding artifact that cut 7 mm into the plateau, not a wall.
        assert!(deepest_y <= 16.0, "a ring ran out to y = {deepest_y:.1} mm: {report:?}");
    }

    #[test]
    fn wave14_aluminum_one_way_ramps_every_run_in_stock() {
        let map = HeightMap::from_fn(square(), 0.2, |x, _| if x.abs() < 1. { f64::NEG_INFINITY } else { -2. });
        let tool = ball(3.);
        let mut req = FinishRequest::new("metal", &tool, Settings { stepover: 1., ..Settings::default() }, &map, -3.);
        req.parallel_mode = Some(ParallelMode::OneWayClimb);
        assert!(!crate::ops::allows_plunge("aluminum"));
        req.parallel_ramp_deg = Some(2.);
        let (op, report) = plan_parallel(&req).unwrap();
        let mut arrivals = 0;
        for w in op.segments.windows(2) {
            let (a, b) = (w[0].to(), w[1].to());
            if b[2] < a[2] && b[2] < 0. {
                let dx = (a[0] - b[0]).abs();
                assert!(w[1].is_cut() && dx > 0. && a[1] == b[1] && a[0] * b[0] > 0.);
                assert!(a[2] - b[2] <= dx * 2_f64.to_radians().tan() + 1e-9);
                arrivals += usize::from(b[2] == -2.);
            }
        }
        assert!(report.passes > 10);
        assert_eq!(arrivals, report.passes);
    }

    #[test]
    fn wave17_aluminum_bidirectional_parallel_rest_ramps_each_island() {
        let bounds = Bounds::new(P2::new(-8., -3.), P2::new(8., 3.));
        let map = HeightMap::from_fn(bounds, 0.2, |_, _| -2.);
        let stock = HeightMap::from_fn(bounds, 0.2, |x, _| if x.abs() < 1. { f64::NEG_INFINITY } else { 0. });
        let tool = ball(2.);
        let mut req = FinishRequest::new("rest", &tool, Settings { stepover: 1., ..Settings::default() }, &map, -3.);
        assert!(!crate::ops::allows_plunge("aluminum_6061"));
        req.parallel_stock = Some(&stock);
        req.parallel_ramp_deg = Some(2.);
        for mode in [None, Some(ParallelMode::CompensatedBidirectional), Some(ParallelMode::OneWayClimb)] {
            req.parallel_mode = mode;
            let (op, report) = plan_parallel(&req).unwrap();
            assert_eq!(report.links, 0);
            assert!(report.passes > 2);
            let mut arrivals = 0;
            for pair in op.segments.windows(2) {
                let (a, b) = (pair[0].to(), pair[1].to());
                if b[2] < a[2] && b[2] < 0. {
                    let dx = (b[0] - a[0]).abs();
                    assert!(pair[1].is_cut() && dx > 0. && a[1] == b[1] && a[0] * b[0] > 0., "{mode:?} {pair:?}");
                    assert!(a[2] - b[2] <= dx * 2_f64.to_radians().tan() + 1e-9);
                    arrivals += usize::from(b[2] == -2.);
                }
            }
            assert_eq!(arrivals, report.passes);
        }
    }

    #[test]
    fn wave14_opposite_dome_flanks_each_climb() {
        let map = HeightMap::from_fn(square(), 0.2, |x, y| -0.2 - 0.003 * (x*x + y*y));
        let tool = ball(3.);
        let mut req = FinishRequest::new("dome", &tool, Settings { stepover: 1., ..Settings::default() }, &map, -8.);
        req.parallel_mode = Some(ParallelMode::OneWayClimb);
        for cw in [true, false] {
            use crate::direction::SpindleRotation;
            req.policy.rotation = if cw { SpindleRotation::Clockwise } else { SpindleRotation::CounterClockwise };
            let (op, _) = plan_parallel(&req).unwrap();
            let mut seen = [false; 2];
            for w in op.segments.windows(2).filter(|w| w[1].is_cut()) {
                let (a, b) = (w[0].to(), w[1].to());
                if a[1].abs() > 1. && a[0] != b[0] {
                    assert_eq!((b[0] - a[0]) * a[1] > 0., cw, "{w:?}");
                    seen[usize::from(a[1] > 0.)] = true;
                }
            }
            assert_eq!(seen, [true, true]);
        }
    }

    #[test]
    fn wave14_parallel_side_safe_returns_floor_and_legacy() {
        use crate::direction::SpindleRotation;
        use crate::model::Segment;
        let slope = HeightMap::from_fn(square(), 0.2, |_, y| -4. + 0.05 * y);
        let flat = HeightMap::from_fn(square(), 0.2, |_, _| -4.);
        let dome = fillet_map(8.);
        let tool = ball(4.);
        let settings = Settings { feed: 500., stepover: 1., ..Settings::default() };
        let mut req = FinishRequest::new("p", &tool, settings, &slope, -8.);
        let legacy = plan_parallel(&req).unwrap().0;
        req.parallel_mode = Some(ParallelMode::OneWayClimb);
        for cw in [true, false] {
            req.policy.rotation = if cw { SpindleRotation::Clockwise } else { SpindleRotation::CounterClockwise };
            let (op, report) = plan_parallel(&req).unwrap();
            assert_eq!(report.retracts + 1, report.passes);
            assert!(report.passes > 5);
            for w in op.segments.windows(2).filter(|w| w[1].is_cut()) {
                let dx = w[1].to()[0] - w[0].to()[0];
                assert!(dx == 0. || (dx < 0.) == cw, "{w:?} cw={cw}");
            }
        }
        req.policy.rotation = SpindleRotation::Clockwise;
        req.parallel_mode = Some(ParallelMode::CompensatedBidirectional);
        req.parallel_min_feed = Some(480.);
        let op = plan_parallel(&req).unwrap().0;
        assert!(op.segments.iter().any(|s| matches!(s, Segment::Feed { feed, .. } if *feed == 480.)));
        assert!(op.segments.iter().any(|s| matches!(s, Segment::Feed { feed, .. } if *feed == 500.)));
        req.settings.pin_feed = true;
        assert_eq!(legacy.segments, plan_parallel(&req).unwrap().0.segments);
        req.settings.pin_feed = false;
        req.parallel_mode = None;
        assert_eq!(legacy, plan_parallel(&req).unwrap().0);
        req.map = &flat;
        assert_eq!(climb_at(&req, P3::new(0., 0., -4.), P2::new(0., 1.)), None);
        req.map = &dome;
        req.parallel_mode = Some(ParallelMode::OneWayClimb);
        let (_, report) = plan_parallel(&req).unwrap();
        assert_eq!(report.links, 0);
        assert_eq!(report.retracts + 1, report.passes);
    }

    #[test]
    fn a_parallel_pass_rides_a_ball_over_a_shallow_dome_and_leaves_only_the_cusp() {
        // A shallow paraboloid, 2 mm of fall over 10 mm of radius: ground a raster is the right pass
        // for, and the ground on which a ball's point really is on the surface.
        let map = HeightMap::from_fn(square(), 0.1, |x, y| {
            let r2 = x * x + y * y;
            if r2 <= 100.0 { -0.5 - 0.01 * r2 } else { f64::NEG_INFINITY }
        });
        let tool = ball(6.0);
        let settings = Settings { stepdown: 1.0, stepover: 0.5, ..Settings::default() };
        let mut req = FinishRequest::new("p", &tool, settings, &map, -3.0);
        req.from = -0.0;
        let (op, report) = plan_parallel(&req).expect("a raster");
        assert_eq!(op.kind, OpType::Parallel);
        assert!(report.passes > 10, "{report:?}");
        assert!(report.scallop_mm > 0.0 && report.scallop_mm < 0.02, "{report:?}");
        let profile = Profile::ball(3.0);
        let mut worst: f64 = 0.0;
        for s in &op.segments {
            if !matches!(s, crate::model::Segment::Feed { .. }) {
                continue;
            }
            let p = s.to();
            let Some(top) = map.top_at(p[0], p[1]) else { continue };
            // Never below the gouge-free tip: the pass cannot cut into what it has not cleared.
            let tip = map.tip_z(p[0], p[1], &profile).expect("over the part");
            assert!(p[2] <= tip + 1e-6, "a cut {} below the gouge-free tip {tip}", tip - p[2]);
            worst = worst.max((p[2] - top).abs());
        }
        // On ground this shallow a Ø6 ball's point stands `r(sec θ − 1)` above the surface, which at
        // 11° is 0.06 mm: the pass follows the surface, it does not step over it.
        assert!(worst < 0.2, "the ball rides {worst:.3} mm off the surface");
    }

    #[test]
    fn a_parallel_pass_joins_its_rows_on_the_surface_instead_of_lifting_out_of_the_cut() {
        // The same shallow dome: every row ends at cut depth and the next starts a stepover away.
        // Lifting straight up there is the defect — the cutter climbs out through whatever stands
        // between the two rows. The pass must step across on the surface instead, as a feed.
        let map = HeightMap::from_fn(square(), 0.1, |x, y| {
            let r2 = x * x + y * y;
            if r2 <= 100.0 { -0.5 - 0.01 * r2 } else { f64::NEG_INFINITY }
        });
        let tool = ball(6.0);
        let settings = Settings { stepdown: 1.0, stepover: 0.5, ..Settings::default() };
        let mut req = FinishRequest::new("p", &tool, settings, &map, -3.0);
        req.from = 0.0;
        let (op, report) = plan_parallel(&req).expect("a raster");
        assert!(report.passes > 10, "{report:?}");
        // Every row after the first is reached either by a surface join or by the documented
        // fallback — never by an undocumented lift — and on this ground almost all are joins.
        assert_eq!(report.links + report.retracts, report.passes - 1, "a row was reached without a join or a counted retract: {report:?}");
        assert!(report.links * 4 > report.passes * 3, "most rows must join on the surface: {report:?}");
        assert!(report.link_mm > 0.0, "the joins have a cutting length: {report:?}");
        // One hop's worth of rapids per retract, plus the approach to the first row; no join is
        // written as a rapid (`hop_to` writes a lift and a travel, so allow the two).
        let rapids = op.segments.iter().filter(|s| matches!(s, crate::model::Segment::Rapid { .. })).count();
        assert!(
            rapids <= 2 * (report.retracts + 1),
            "a join was written as a rapid instead of a cut: {} rapids for {} retracts: {report:?}",
            rapids,
            report.retracts
        );
        let words = report.words(&Profile::ball(3.0));
        assert!(words.contains("join(s) between rows step across the stepover on the surface"), "{words}");
        assert!(words.contains(&format!("{:.1} mm of cut", report.link_mm)), "{words}");
        assert!(!words.contains("retract to the clearance plane"), "nothing had to retract: {words}");
    }

    #[test]
    fn a_parallel_pass_skips_ground_a_raster_cannot_ride() {
        // Two plateaus 8 mm apart with a vertical face between them: 90°, past the sixty a raster
        // is planned for. The map can only place that wall to a cell, and a raster that rode it
        // would drive the cutter's flank into the material.
        let map = HeightMap::from_fn(square(), 0.2, |x, y| {
            if y.abs() > 10.0 {
                return f64::NEG_INFINITY;
            }
            if x < 0.0 { -1.0 } else { -9.0 }
        });
        let tool = ball(6.0);
        let req = FinishRequest::new("p", &tool, Settings { stepover: 1.0, ..Settings::default() }, &map, -9.0);
        let (op, report) = plan_parallel(&req).expect("a raster");
        assert!(report.steep_left_mm2 > 0.0, "the wall must be counted as left: {report:?}");
        assert!(report.passes > 1, "both plateaus are still rastered: {report:?}");
        // And the words say whose ground it is, rather than leaving the operator to notice.
        let words = report.words(&Profile::ball(3.0));
        assert!(words.contains("steeper than 60"), "{words:?}");
        let _ = op;
    }

    #[test]
    fn a_pencil_pass_fires_in_a_corner_tighter_than_the_cutter() {
        // A valley: two 45° faces meeting at x = 0, floor at -6 — a corner of radius 0, which is
        // tighter than any ball's own corner. A Ø6 ball cannot reach the bottom of it: its tip has
        // to stand `r(√2 − 1)` = 1.243 mm above the corner.
        let map = HeightMap::from_fn(square(), 0.1, |x, y| {
            if y.abs() > 10.0 {
                return f64::NEG_INFINITY;
            }
            -6.0 + x.abs().min(6.0)
        });
        let tool = ball(6.0);
        let req = FinishRequest::new("c", &tool, Settings::default(), &map, -7.0);
        let (op, report) = plan_pencil(&req).expect("a pencil pass");
        assert_eq!(op.kind, OpType::Pencil);
        let expected = 3.0 * (std::f64::consts::SQRT_2 - 1.0);
        assert!((report.leftover_mm - expected).abs() < 0.2, "leftover {} vs {expected}", report.leftover_mm);
        assert!(report.passes >= 1, "{report:?}");
        // The band is the corner and nothing else: the pass stays within a millimetre of x = 0.
        for s in &op.segments {
            if matches!(s, crate::model::Segment::Feed { .. }) {
                assert!(s.to()[0].abs() < 1.5, "the pass wandered to x = {}", s.to()[0]);
            }
        }
    }

    #[test]
    fn a_pencil_pass_puts_its_line_on_a_channels_axis_between_the_cells() {
        // The fixture the offset was found on: a Ø4 channel across a 60 × 40 blank, read at the
        // check's 0.15 mm cell. That raster's rows land at …, −0.125, +0.025, …, so the axis lies
        // *between* two samples and no cell is on it. A line placed on a cell — or on the middle of
        // a two-cell band — stands a twentieth of a millimetre off the axis, and a Ø2 ball riding
        // there leaves `rise(off + 0.6) − rise(off − 0.6)` more standing on one flank than the
        // other: 0.12 mm at 0.05 mm of offset, which is the witness this test exists for.
        let bounds = Bounds::new(P2::new(-30.0, -20.0), P2::new(30.0, 20.0));
        let map = HeightMap::from_fn(bounds, 0.15, |_x, y| {
            if y.abs() <= 2.0 { -(4.0 - y * y).sqrt() } else { 0.0 }
        });
        let tool = ball(2.0);
        let req = FinishRequest::new("channel", &tool, Settings::default(), &map, -2.0);
        let (op, report) = plan_pencil(&req).expect("a pencil pass");
        assert_eq!(report.passes, 1, "a channel is one line: {report:?}");
        let mut worst_off: f64 = 0.0;
        let mut deepest = 0.0_f64;
        for s in &op.segments {
            if !matches!(s, crate::model::Segment::Feed { .. }) {
                continue;
            }
            worst_off = worst_off.max(s.to()[1].abs());
            deepest = deepest.min(s.to()[2]);
        }
        assert!(worst_off <= 0.05, "the pencil line stands {worst_off:.3} mm off the channel's axis");
        assert!(deepest <= -1.95, "the pass only reached z = {deepest:.3} in a channel 2 mm deep");
    }

    #[test]
    fn a_pencil_pass_leaves_the_corners_shallower_than_the_threshold_it_is_given() {
        // The same 45° valley, whose corner is 1.243 mm beyond a Ø6 ball. Raising the threshold past
        // that leaves the pass with nothing to chase and it says why, naming the number; a
        // threshold under it plans the corner the pass was always planned for, and the words name
        // the number the decision was made at.
        let map = HeightMap::from_fn(square(), 0.1, |x, y| {
            if y.abs() > 10.0 {
                return f64::NEG_INFINITY;
            }
            -6.0 + x.abs().min(6.0)
        });
        let tool = ball(6.0);
        let mut req = FinishRequest::new("c", &tool, Settings::default(), &map, -7.0);
        req.pencil_min_mm = Some(2.0);
        let err = plan_pencil(&req).expect_err("a corner shallower than the threshold is not chased");
        let said = format!("{err}");
        assert!(said.contains("2.000 mm threshold"), "{said}");

        req.pencil_min_mm = Some(0.5);
        let (_op, report) = plan_pencil(&req).expect("the corner is deeper than 0.5 mm");
        assert!(report.passes >= 1, "{report:?}");
        assert!((report.min_leftover_mm - 0.5).abs() < 1e-9, "{report:?}");
        let words = report.words(&Profile::ball(3.0));
        assert!(words.contains("0.500 mm threshold"), "the report states the threshold it used: {words}");

        // The engine's own default is no threshold, so a request that says nothing chases every
        // corner the map can resolve — which is what every plan before this field did.
        let def = FinishRequest::new("c", &tool, Settings::default(), &map, -7.0);
        assert_eq!(def.pencil_min_mm, None);
    }

    #[test]
    fn a_pencil_pass_refuses_a_part_it_can_reach_everywhere() {
        // A plane at 14°, cut by a ball: the ball's point rides it exactly, so nothing is left.
        let map = HeightMap::from_fn(square(), 0.2, |x, _| -10.0 + 0.25 * (x + 20.0));
        let tool = ball(6.0);
        let req = FinishRequest::new("c", &tool, Settings::default(), &map, -10.0);
        let err = plan_pencil(&req).expect_err("nothing to pencil");
        assert!(format!("{err}").contains("no crease for a pencil pass"), "{err}");
    }

    #[test]
    fn wave18_local_entry_reduces_metal_ramp_travel() {
        let bounds = Bounds::new(P2::new(-10., -3.), P2::new(10., 3.));
        let map = HeightMap::from_fn(bounds, 0.15, |_, _| -8.);
        let stock = map.sampled_like(|_| -7.88);
        let tool = ball(2.);
        let mut req = FinishRequest::new("metal", &tool, Settings { stepover: 0.4, stepdown: 0.4, ..Settings::default() }, &map, -8.);
        req.parallel_mode = Some(ParallelMode::OneWayClimb);
        req.parallel_ramp_deg = Some(2.);
        req.parallel_stock = Some(&stock);
        let (blank, _) = plan_parallel(&req).unwrap();
        req.live_stock = Some(&stock);
        let (rest, report) = plan_parallel(&req).unwrap();
        assert!(report.passes > 5);
        assert!(rest.segments.len() * 5 < blank.segments.len());
        assert!(rest.feed_length() * 3. < blank.feed_length());
        for w in rest.segments.windows(2) {
            let (a, b) = (w[0].to(), w[1].to());
            if b[2] < a[2] && b[2] < -7.88 {
                assert!(a[2] - b[2] <= (a[0] - b[0]).abs() * 2_f64.to_radians().tan() + 1e-8);
            }
        }
    }

    #[test]
    fn wave18_steep_open_waterlines_ramp_in_aluminum() {
        for degrees in [65_f64, 72., 80.] {
            let grade = degrees.to_radians().tan();
            let bounds = Bounds::new(P2::new(-6., -8.), P2::new(6., 8.));
            let map = HeightMap::from_fn(bounds, 0.1, |x, _| (-3. + x * grade).clamp(-6., 0.));
            let live = map.sampled_like(|_| 0.);
            let tool = ball(2.);
            let mut req = FinishRequest::new("steep", &tool, Settings { stepdown: 0.35, ..Settings::default() }, &map, -6.);
            req.live_stock = Some(&live);
            req.parallel_ramp_deg = Some(2.);
            let (op, report) = plan_waterline(&req).unwrap();
            assert!(report.rings >= 8);
            for w in op.segments.windows(2) {
                let (a, b) = (w[0].to(), w[1].to());
                if b[2] < a[2] && b[2] < 0. {
                    assert!(a[2] - b[2] <= (a[0] - b[0]).hypot(a[1] - b[1]) * 2_f64.to_radians().tan() + 1e-8);
                }
            }
        }
    }

    #[test]
    fn wave18_shank_and_holder_check_unmasked_live_stock() {
        let map = HeightMap::from_fn(square(), 0.2, |_, _| -15.);
        let live = map.sampled_like(|p| if p.x > 4. { -2. } else { -14.8 });
        let mut tool = ball(2.);
        tool.flute_length = 6.;
        let mut req = FinishRequest::new("stack", &tool, Settings::default(), &map, -15.);
        req.live_stock = Some(&live);
        assert!(req.check_surface().is_err());
        req.assembly = &[(f64::NAN, 6.)];
        assert!(req.check_surface().is_err());
        req.assembly = &[(2.1, 6.), (5., 11.), (9., 18.)];
        assert!(req.check_surface().is_ok());
        assert!(req.accessible(P2::new(-3., 0.), -15.));
        assert!(!req.accessible(P2::new(0., 0.), -15.));
        assert!(!req.accessible(P2::new(3., 0.), -9.));
    }

    #[test]
    fn wave18_cliff_link_requires_a_cleared_descent_column() {
        let map = HeightMap::from_fn(square(), 0.1, |x, _| if x < 0. { 0. } else { -3. })
            .with_facets(&[[[0., -5., 0.], [0., 5., 0.], [-5., 0., 0.]], [[-5., -5., -3.], [5., -5., -3.], [0., 5., -3.]]], 1.);
        let live = map.sampled_like(|p| if p.x < 0. { 0. } else { -2.8 });
        let tool = ball(2.);
        let mut req = FinishRequest::new("cliff", &tool, Settings::default(), &map, -3.);
        req.live_stock = Some(&live);
        req.parallel_mode = Some(ParallelMode::CompensatedBidirectional);
        let profile = req.profile();
        let from = P3::new(-0.199, 0., 0.);
        let to = P3::new(1.501, 0., -3.);
        let link = join_along_surface(&req, &profile, from, to, 0.1).unwrap();
        assert!(link.windows(2).any(|w| w[0].xy() == w[1].xy() && w[0].z - w[1].z > 2.), "{link:?}");
        req.parallel_ramp_deg = Some(2.);
        assert!(join_along_surface(&req, &profile, from, to, 0.1).is_none());
        let floor = HeightMap::from_fn(square(), 0.1, |_, _| -3.);
        req.map = &floor;
        let blank = map.sampled_like(|_| 0.);
        req.live_stock = Some(&blank);
        assert!(plan_parallel(&req).is_err(), "long flutes alone cannot authorize bulk engagement");
        let standing = map.sampled_like(|_| -2.8);
        req.live_stock = Some(&standing);
        assert!(join_along_surface(&req, &profile, from, to, 0.1).is_none());
        req.live_stock = Some(&floor);
        assert!(join_along_surface(&req, &profile, from, to, 0.1).is_some());
    }

    #[test]
    fn wave18_one_way_climb_retains_exact_facets_above_bin_budget() {
        let bounds = Bounds::new(P2::new(0., 0.), P2::new(80., 80.));
        // 1,300 * 80 * 80 = 8,320,000 entries at the initial 1 mm pitch.
        let facets = vec![[[0., 0., -1.], [80., 0., -1.], [0., 80., -1.]]; 1300];
        let map = HeightMap::from_fn(bounds, 0.2, |_, _| -4.).with_facets(&facets, 1.);
        let live = map.sampled_like(|_| 0.);
        let tool = ball(2.);
        let mut req = FinishRequest::new("one-way", &tool, Settings::default(), &map, -5.);
        req.parallel_mode = Some(ParallelMode::OneWayClimb);
        req.live_stock = Some(&live);
        assert_eq!(req.contact(P2::new(20., 20.), &req.profile()), Some(-1.));
        req.live_stock = None;
        assert_eq!(req.contact(P2::new(20., 20.), &req.profile()), Some(-1.));
    }
}
