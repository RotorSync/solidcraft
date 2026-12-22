//! **Level-set roughing: the bulk-removal pass a relief gets before anything finishes it.**
//!
//! Every other roughing planner in this crate is planar. [`crate::ops::adaptive::plan`] and
//! [`crate::ops::pocket::plan`] are handed an *area in XY at one Z* and clear it: correct for a
//! pocket, and the wrong tool for a relief, whose floor is not a plane. On a curved part the first
//! pass that meets the full blank takes a full-width bite for its whole length, and that is the
//! slot adaptive clearing exists to avoid.
//!
//! This planner steps a series of Z levels down through the part's own surface and clears each one
//! with [`crate::ops::adaptive::plan`], to a stock allowance, and welds the levels into one
//! operation. It is the classic *constant-Z roughing* pass of a three-axis relief job: the shapes
//! the finishing passes then meet are a staircase of terraces with [`stock_to_leave`] standing on
//! the surface and on the walls, not a wall of material as tall as the part.
//!
//! # What a level removes, and why it is the complement of the section
//!
//! The map holds the **part**, one top per cell: the surface the finishing pass and the check read.
//! The blank is the solid the dispatch holds — the map's own rectangle — and a level at `z` removes
//! the stock standing **above** the part's surface, so the material a level clears is exactly
//!
//! ```text
//!   region(z) = the blank's footprint − { p : the part is at or above z }
//! ```
//!
//! which is [`HeightMap::section`]'s loops subtracted from the blank. Two consequences are worth
//! stating because they are the whole design:
//!
//! * **A level never cuts the part.** Cutting to `z` where the surface is *below* `z` leaves the
//!   material between the two alone; cutting where it is above would take a bite out of the part.
//!   The region is the set of columns where the tool's floor at `z` is above the surface, and
//!   [`crate::ops::adaptive::plan`] then holds the cutter's own radius plus the wall allowance
//!   *inside* it, so the part's wall is never approached closer than the stock it was promised.
//! * **The regions nest.** `{ top ≥ z }` grows as `z` falls, so `region(z)` shrinks: every level
//!   is a subset of the level above it, which is what makes the chained [`Reach`] honest — the
//!   material a level starts its cut on is the level above's floor, and every level above it has
//!   already been taken off.
//!
//! A **valley** in the part is a hole in the section at that height and so a hole in the part —
//! which means the columns in it are *stock*: they arrive back in `region(z)` as material to clear,
//! for free, with no special case. That is what makes a grooved relief rough correctly: the low
//! ground is cleared at the levels that cross it, and only the narrowest of those grooves is left
//! for a smaller cutter, reported and counted rather than silently dropped (see
//! [`Rough3DReport::unreachable_area`]).
//!
//! # The surface allowance is bought by sectioning *low*
//!
//! The body of this card says "sectioning high", and that is right for a map of the *remaining
//! stock*: there, the region a level clears is `{ stock top ≥ z + allowance }` and cutting it to
//! `z` leaves the allowance behind. This map is the *part's*, and the region is the complement, so
//! the same end is reached the other way round: a column is cut at `z` only when the part stands
//! at or below `z − allowance`, and the material between the two is the allowance that survives.
//! Sectioning **high** on this map would put the tool's floor `allowance` mm *below* the surface
//! wherever the surface lies between the two heights — the one gouge this pass exists to prevent.
//!
//! # Rest roughing
//!
//! With a starting-stock map or intermediate step-ups, each target section is also clipped
//! to stock remaining above the finished allowance. Only the cutter footprint may overlap air.
//! Actual feeds update that stock after every level. Once the bulk cuts have descended, the
//! planner works back up the intervening terraces. Recheck the standing stock before each
//! entry because a clipped or skipped level may have left material above the nominal terrace.
//!
//! # How a level is cleared
//!
//! [`crate::ops::adaptive::plan`] at the level's own `z`, with the stock allowance as
//! `radial_stock` and the entry height supplied in [`Reach`]. A stock-aware level can
//! require more than one axial cut if the nominal terrace was never cleared.
//! Levels are welded with a [`Segment::Rapid`] to the clearance plane between them;
//! never a feed at depth from one terrace to the next.
//!
//! The operation that comes back carries the roughing tool's own settings, with `stepdown` set to
//! the step that was really taken: the post's banner quotes the rack from `Operation::settings`,
//! and a settings block borrowed from another row would name a cutter this pass does not use.

use crate::direction::{DirectionPolicy, DirectionReport};
use crate::emit::{PathBuilder, Z_EPS};
use crate::entry::{EntryMode, DEFAULT_RAMP_ANGLE_DEG};
use crate::error::{Error, Result};
use crate::geom::{Arc, P2, P3, wrap_positive};
use crate::model::{OpType, Operation, Segment};
use crate::ops::adaptive::{self, AdaptiveRequest};
use crate::ops::{finish_with, z_levels_from, Reach};
use crate::region::Region;
use crate::surface::{HeightMap, Profile};
use crate::tool::{Settings, Tool};

/// The tolerance a level's section is lifted by, mm.
///
/// A column standing exactly one allowance below the cut is material the level may take — with a
/// strict comparison it would be classified as part and left standing, and on a part whose own base
/// is the floor that is a whole level of the plate left uncut. One micrometre is a hundredth of the
/// finest cell this crate plans at, so it buys the equality without buying a gouge.
const ROUGH_EPS: f64 = 1e-6;

/// What one level-set roughing pass plans from: the surface, the cutter, the floor and the numbers
/// the job states.
#[derive(Clone, Debug)]
pub struct Rough3DRequest<'a> {
    pub id: String,
    pub tool: &'a Tool,
    pub settings: Settings,
    /// The part's own surface, in the stock frame — the map every finishing pass reads, not a
    /// second rasterisation of it.
    pub map: &'a HeightMap,
    /// Remaining stock at the same sample centres, before this operation. Absent means full stock.
    pub starting_stock: Option<&'a HeightMap>,
    /// After bulk roughing, revisit intermediate terraces from the bottom up.
    pub step_up_mm: Option<f64>,
    /// Ignore stock no higher than this above the requested floor or surface allowance.
    pub residual_tolerance_mm: Option<f64>,
    /// The floor of the roughing, mm in the stock frame: negative, and at or above the part's own
    /// lowest surface (a floor under the part is a level of air beneath it, and is refused).
    ///
    /// The deepest **level** stops at `floor + stock_to_leave`, not at the floor: the last cut may
    /// not take off material the finishing pass was promised, and the report's `deepest` says where
    /// the program really went.
    pub floor: f64,
    /// The Z the levels start from: the stock's top (`0.0`, the blank's own face) or the part's
    /// own highest surface. Never above zero.
    pub from: f64,
    /// **Material left standing on the part for a finishing pass**, mm. It is the `radial_stock`
    /// every level is cleared with — the wall — and the amount the section is lifted by — the
    /// surface.
    pub stock_to_leave: f64,
    /// Largest radial engagement of each level's clearing pass, mm. Positive, and smaller than the
    /// cutter's diameter, or the pass is the full-width slot the adaptive planner refuses.
    pub engagement: f64,
    /// Axial depth of one level, mm. `None` uses [`adaptive::adaptive_axial_depth`] — the crate's
    /// own rule for how deep this cutter may go in this material — rather than a number invented
    /// here.
    pub axial_depth: Option<f64>,
    pub entry: EntryMode,
    pub ramp_angle_deg: f64,
    /// Material name, used only for the plunge policy of each level's entry.
    pub material: String,
    /// Whether each level's rings are fitted with arcs.
    pub arcs: bool,
    /// How the spindle turns and which way each ring is asked to cut.
    pub policy: DirectionPolicy,
    /// Radial room between the cutter's shank and the wall of the terrace each level cuts down
    /// beside, mm. Assume no relief unless the caller establishes it.
    pub clearance: f64,
    /// For residual raster clearing, non-cutting section radius and bottom above tip.
    pub assembly: Option<&'a [(f64, f64)]>,
}

impl<'a> Rough3DRequest<'a> {
    pub fn new(
        id: impl Into<String>,
        tool: &'a Tool,
        settings: Settings,
        map: &'a HeightMap,
        floor: f64,
    ) -> Self {
        Rough3DRequest {
            id: id.into(),
            tool,
            settings,
            map,
            starting_stock: None,
            step_up_mm: None,
            residual_tolerance_mm: None,
            floor,
            from: 0.0,
            stock_to_leave: 0.0,
            engagement: adaptive::default_engagement(tool),
            axial_depth: None,
            entry: EntryMode::default(),
            ramp_angle_deg: DEFAULT_RAMP_ANGLE_DEG,
            material: "aluminum_6061".to_string(),
            arcs: true,
            policy: DirectionPolicy::default(),
            clearance: 0.,
            assembly: None,
        }
    }
}

/// What a level-set roughing pass is, in the numbers a caller can check it by.
///
/// Not a report of success: a report of **what was planned, what was left and what the cutter
/// cannot reach**, so the operation's notes carry the tolerance instead of leaving it to be
/// inferred.
#[derive(Clone, Debug, PartialEq)]
pub struct Rough3DReport {
    /// The cell the part's surface was read at, mm. Every statement here is limited by it.
    pub cell: f64,
    /// The levels that were planned (each one an adaptive pass at its own Z).
    pub levels: usize,
    /// Number of the planned levels that are ascending rest shelves.
    pub step_up_levels: usize,
    /// The levels that were **not** planned: the level's own material came to less than one cell of
    /// the map (it is nothing the map can resolve), or it is material this cutter does not fit into
    /// at all — counted here and in [`Rough3DReport::unreachable_area`], because a level of its own
    /// would be a plunge into a slot rather than a clearing pass.
    pub skipped_levels: usize,
    /// Total cutting length of the merged operation, mm.
    pub cut_len: f64,
    /// Material, mm², in the levels that were planned, that this cutter cannot reach — floor area
    /// summed over the levels, because a level's material is its own. A valley narrower than the
    /// cutter, a fin between two walls, the inside of a sharp corner: a finishing pass with a
    /// smaller cutter is the one that has to take it, and this is the number that says so.
    pub unreachable_area: f64,
    /// The deepest Z any cutting move reaches, mm in the stock frame. The floor plus the allowance
    /// the pass was asked to leave, unless the deepest level's own material came to nothing on this
    /// part — the pass then stops one level higher and says so here rather than claiming a cut it
    /// did not make.
    pub deepest: f64,
}

impl Rough3DReport {
    /// The report as a sentence, for the operation's notes.
    pub fn words(&self, tool: &Tool) -> String {
        let mut said = format!(
            "{:.1} mm of cut in {} level(s) through the part's own height map at a {:.3} mm cell, down to z = {:.3} mm",
            self.cut_len, self.levels, self.cell, self.deepest
        );
        if self.step_up_levels > 0 {
            said.push_str(&format!(", including {} ascending rest shelves", self.step_up_levels));
        }
        if self.skipped_levels > 0 {
            said.push_str(&format!(
                "; {} level(s) were skipped because they would have cut nothing — there is no reachable stock there at this resolution",
                self.skipped_levels
            ));
        }
        if self.unreachable_area > 0.01 {
            said.push_str(&format!(
                "; {:.1} mm² of that material is out of reach of a Ø{:.3} mm cutter, which a smaller cutter or a finishing pass has to take",
                self.unreachable_area, tool.diameter
            ));
        }
        said
    }
}

/// The material a level at `z` removes: the blank's footprint, less the part's own
/// cross-section there, lifted by `stock_to_leave`.
///
/// This is the one function that decides what a level cuts, so it is public: the planner, the
/// report and a test all read the same region, and the sentence "this level removes nothing" means
/// the same thing in all three. Empty (or a sliver under a cell) is a level with nothing to take
/// off; see [`Rough3DReport::skipped_levels`].
///
/// `stock_to_leave` is the surface allowance: a column is cut only where the part stands at or
/// below `z − stock_to_leave`, so the material between the two is the allowance that survives. The
/// threshold is lifted by [`ROUGH_EPS`] so that a column standing **exactly** one allowance below
/// the cut is taken: with a strict comparison the deepest level would stand on the allowance above
/// every flat face on the part — a plate whose own face is the floor would never be cut at all —
/// and the pass would finish a whole level high. A micrometre of lift is a tolerance, not a cut:
/// it is far under the map's own cell.
pub fn level_region(map: &HeightMap, z: f64, stock_to_leave: f64) -> Result<Region> {
    let blank = Region::rect(map.bounds());
    let part = Region::resolved(map.section(z - stock_to_leave + ROUGH_EPS))?;
    if part.is_empty() {
        return Ok(blank);
    }
    blank.difference(&part)
}

/// The upper terrace is a nominal entry height, subject to the remaining stock check.
/// Appending the shelves in reverse interval order keeps their cutting depths ascending.
fn shelves(from: f64, bulk: &[f64], step_up: Option<f64>) -> Result<Vec<(f64, f64)>> {
    let mut out = Vec::new();
    let Some(up) = step_up else { return Ok(out) };
    if !up.is_finite() || up < 0.001 {
        return Err(Error::config("step_up_mm must be finite and at least 0.001 mm"));
    }
    let ceilings = bulk.iter().rev().skip(1).copied().chain(std::iter::once(from));
    for (&lower, upper) in bulk.iter().rev().zip(ceilings) {
        let mut z = lower + up;
        while upper - z >= 0.001 {
            if out.len() + bulk.len() >= 100_000 {
                return Err(Error::config("step_up_mm would require more than 100000 levels"));
            }
            out.push((upper, z));
            z += up;
        }
    }
    Ok(out)
}

/// The working surface is independent of the target. Never credit the ideal polygon as cleared:
/// a cutting edge may miss a concave corner even inside the nominally reachable region.
struct WorkingStock<'a> {
    grid: &'a HeightMap,
    tops: Vec<f64>,
    cutter: Profile,
    tolerance: f64,
    floor: f64,
}

impl<'a> WorkingStock<'a> {
    fn new(req: &Rough3DRequest<'a>) -> Result<Self> {
        let grid = req.map;
        let (nx, ny) = grid.size();
        let tolerance = req.residual_tolerance_mm.unwrap_or(0.0);
        if !tolerance.is_finite() || tolerance < 0.0 {
            return Err(Error::config("residual_tolerance_mm must be finite and nonnegative"));
        }
        if nx.saturating_mul(ny) > HeightMap::MAX_CELLS {
            return Err(Error::config("the roughing stock grid exceeds the cell limit"));
        }
        let mut tops = vec![req.from; nx * ny];
        if let Some(start) = req.starting_stock {
            if start.size() != grid.size() || start.bounds() != grid.bounds() {
                return Err(Error::config("starting stock and target must have identical grids"));
            }
            for (k, top) in tops.iter_mut().enumerate() {
                *top = start.cell_top((k % nx) as isize, (k / nx) as isize);
                if top.is_nan() || *top > req.from + ROUGH_EPS {
                    return Err(Error::config("starting stock must not exceed the entry surface"));
                }
            }
        }
        Ok(Self {
            grid,
            tops,
            cutter: Profile::of_tool(req.tool),
            tolerance,
            floor: req.floor,
        })
    }

    /// Intersect the stock that stands proud of z with material this cutter can touch.
    /// Discount the half-diagonal of a cell at the swept edge: a fringe narrower than one
    /// sample does not justify re-entering an already cleared pocket. The cutter may overlap
    /// air on the open side of a shelf, but is still constrained by the original target.
    fn residual(&self, region: &Region, z: f64, offset: f64) -> Result<Region> {
        let (nx, ny) = self.grid.size();
        let cell = self.grid.cell_mm();
        // Compare the residual to the final target. Comparing to the next step instead
        // would let a tolerance larger than stepdown skip an entire required bulk cut.
        let allowance = offset - self.cutter.radius;
        let mask = self
            .tops
            .iter()
            .enumerate()
            .map(|(k, top)| {
                let part = self.grid.cell_top((k % nx) as isize, (k / nx) as isize);
                let target = part.max(self.floor) + allowance;
                if *top > z + ROUGH_EPS && *top > target + self.tolerance && target <= z + ROUGH_EPS {
                    1.0
                } else {
                    f64::NEG_INFINITY
                }
            })
            .collect();
        let remains = HeightMap::from_rows(self.grid.bounds(), nx, ny, mask);
        let standing = Region::resolved(remains.section(0.0))?;
        if standing.is_empty() {
            return Ok(Region::empty());
        }
        let inset = region.try_inflate(-offset)?;
        let edge = (self.cutter.radius - cell * std::f64::consts::FRAC_1_SQRT_2).max(0.0);
        let reachable = standing.intersection(&inset.try_inflate(edge)?)?;
        if reachable.area() <= cell * cell {
            return Ok(Region::empty());
        }
        // Both cutter edges need room when the residual strip is thinner than a diameter.
        region.intersection(&reachable.try_inflate(2.0 * offset + self.cutter.radius)?)
    }

    /// Adaptive entry is chosen separately for every connected component and can
    /// change with the drop. Cover every possible arrival disc, including ring
    /// re-entries. A cell too small to justify a bulk pass can still block a plunge.
    fn entry_surface(&self, allowed: &Region, nominal: f64) -> Result<f64> {
        let (nx, _) = self.grid.size();
        // Include cells touching the disc and allow for micron-grid offsets.
        let pad = self.cutter.radius + self.grid.cell_mm() * std::f64::consts::FRAC_1_SQRT_2 + 0.005;
        let footprint = allowed.try_inflate(pad)?;
        if footprint.is_empty() {
            return Err(Error::geometry("rough3d: could not establish the entry footprint"));
        }
        let mut surface = nominal;
        for (k, &top) in self.tops.iter().enumerate() {
            if top > surface && footprint.contains(self.grid.cell_centre(k % nx, k / nx)) {
                surface = top;
            }
        }
        Ok(surface)
    }

    /// Update only cells under a feed or arc, never the rapid between passes. On a ramp,
    /// evaluate the cutter at the nearest XY point, a conservative witness of the cut.
    fn sweep(&mut self, segments: &[Segment]) -> bool {
        let mut removed = false;
        for pair in segments.windows(2) {
            let [prev, seg] = pair else { continue };
            let a = P3::from_array(prev.to());
            let b = P3::from_array(seg.to());
            match seg {
                Segment::Rapid { .. } => {}
                Segment::Feed { .. } => removed |= self.line(a, b, 0.0),
                Segment::Arc { arc, .. } => {
                    let centre = P2::new(arc.center[0], arc.center[1]);
                    let start = (a.xy() - centre).angle();
                    let sign = if arc.clockwise { -1.0 } else { 1.0 };
                    let angle = wrap_positive(sign * ((b.xy() - centre).angle() - start));
                    let span = if angle < 1e-12 { std::f64::consts::TAU } else { angle };
                    let curve = Arc::new(centre, a.xy().dist(centre), start, span * sign);
                    let n = curve.segments_for(0.001).clamp(1, 4096);
                    // A chord can overstate the cut on the inside of the arc. Reserve
                    // the interpolation error rather than crediting that edge as air.
                    let error = curve.r * (span / n as f64).powi(2) / 8.0;
                    let mut prev = a;
                    for k in 1..=n {
                        let t = k as f64 / n as f64;
                        let next = P3::at(curve.point_at(t), a.z + t * (b.z - a.z));
                        removed |= self.line(prev, next, error);
                        prev = next;
                    }
                }
            }
        }
        removed
    }

    /// Highest uncut cell under a horizontal capsule, including both caps.
    fn crest(&self, first: usize, last: usize, j: usize, radius: f64) -> f64 {
        let (nx, ny) = self.grid.size();
        let pitch = self.grid.pitch();
        // An air descent must clear overlapping cells, including a
        // corner whose centre lies outside the nominal cutter disc.
        let radius = radius + 0.5 * pitch.x.hypot(pitch.y);
        let dy = (radius / pitch.y).ceil() as usize;
        let mut high = f64::NEG_INFINITY;
        for y in j.saturating_sub(dy)..=j.saturating_add(dy).min(ny - 1) {
            let yoff = y.abs_diff(j) as f64 * pitch.y;
            if yoff > radius {
                continue;
            }
            let width = ((radius * radius - yoff * yoff).sqrt() / pitch.x).floor() as usize;
            let lo = y * nx + first.saturating_sub(width);
            let hi = y * nx + last.saturating_add(width).min(nx - 1);
            for &h in &self.tops[lo..=hi] {
                high = high.max(h);
            }
        }
        high
    }

    fn line(&mut self, a: P3, b: P3, error: f64) -> bool {
        let r = self.cutter.radius - error;
        if r <= 0.0 {
            return false;
        }
        let pitch = self.grid.pitch();
        let min = self.grid.bounds().min;
        let (nx, ny) = self.grid.size();
        let range = |p: f64, q: f64, origin: f64, count: usize, cell: f64| {
            let begin = ((p.min(q) - r - origin) / cell).floor() as usize;
            let end = ((p.max(q) + r - origin) / cell).ceil() as usize;
            begin..end.min(count)
        };
        let d = b.xy() - a.xy();
        let len2 = d.dot(d);
        let mut removed = false;
        for j in range(a.y, b.y, min.y, ny, pitch.y) {
            for i in range(a.x, b.x, min.x, nx, pitch.x) {
                let p = self.grid.cell_centre(i, j);
                let t = if len2 > 1e-18 {
                    ((p - a.xy()).dot(d) / len2).clamp(0.0, 1.0)
                } else if a.z > b.z {
                    1.0
                } else {
                    0.0
                };
                let delta = p - a.xy().lerp(b.xy(), t);
                let dist2 = delta.dot(delta);
                if dist2 > r * r {
                    continue;
                }
                if let Some(top) = self.tops.get_mut(j * nx + i) {
                    let z = a.z + t * (b.z - a.z) + self.cutter.rise(dist2.sqrt() + error);
                    if *top > z + ROUGH_EPS {
                        removed = true;
                        *top = z;
                    }
                }
            }
        }
        removed
    }
}

/// Plan one operation of constant-Z levels through a height map.
///
/// See the module documentation for what a level removes and why the regions nest. The returned
/// report says how many levels ran, what was skipped, how long the cut is and what the cutter
/// cannot reach — never "finished": `cam.verify`'s missed-material cells are what say whether the
/// roughing (and the finishing after it) took the stock off.
pub fn plan(req: &Rough3DRequest<'_>) -> Result<(Operation, Rough3DReport)> {
    let id = req.id.trim();
    let tool = req.tool;
    let settings = req.settings;
    if id.is_empty() {
        return Err(Error::config("operation id must not be empty".to_string()));
    }
    tool.validate()?;
    settings.validate()?;
    if !req.from.is_finite() || req.from > 1e-9 {
        return Err(Error::config(format!(
            "`{id}`: the surface the levels start from is z = {:.3} mm, and the stock's top is z = 0: \
             a level above the blank is a level of air",
            req.from
        )));
    }
    if !req.floor.is_finite() || req.floor >= req.from - 1e-9 {
        return Err(Error::config(format!(
            "`{id}`: the floor is z = {:.3} mm, at or above the surface the pass starts at \
             (z = {:.3} mm): roughing steps down through material, so its floor is below that",
            req.floor, req.from
        )));
    }
    if !req.stock_to_leave.is_finite() || req.stock_to_leave < 0.0 {
        return Err(Error::config(format!(
            "`{id}`: stock_to_leave is {} mm, and material left standing on the part is zero or \
             positive",
            req.stock_to_leave
        )));
    }
    if !req.engagement.is_finite() || req.engagement <= 0.0 {
        return Err(Error::config(format!(
            "`{id}`: the engagement is {} mm, and a constant-engagement pass takes a positive \
             radial bite",
            req.engagement
        )));
    }
    if req.engagement >= tool.diameter - 1e-9 {
        return Err(Error::config(format!(
            "`{id}`: an engagement of {} mm on a {} mm cutter is a full-width slot, which is \
             exactly what adaptive clearing — and so this pass — exists to avoid",
            req.engagement, tool.diameter
        )));
    }
    let cell = req.map.cell_mm();
    if !cell.is_finite() || cell <= 0.0 {
        return Err(Error::config(format!(
            "`{id}`: the height map has no cell to read it at (cell {cell} mm)"
        )));
    }
    if cell > tool.diameter + 1e-12 {
        return Err(Error::config(format!(
            "`{id}`: the height map's cell is {cell:.3} mm and the cutter is {:.3} mm across, so \
             one cell is wider than the cutter: the map cannot resolve where the cutter goes — \
             plan the pass on a finer cell (`cell`), or rough with a bigger cutter",
            tool.diameter
        )));
    }
    let Some((_, lowest)) = req.map.extent() else {
        return Err(Error::geometry(format!(
            "`{id}`: the part's height map holds no material over the stock's footprint, so there \
             is nothing to rough"
        )));
    };
    // The part is not there at all, or it is not anywhere below the stock's top: either way there
    // is no column this pass could cut without taking the part with it.
    if req.floor < lowest - 1e-9 {
        return Err(Error::config(format!(
            "`{id}`: the floor is z = {:.3} mm and the part's own surface stops at z = {lowest:.3} \
             mm, so below that is a level of air under the part and there is nothing there to \
             rough: give `depth` at most {:.3}",
            req.floor, -lowest
        )));
    }
    // The step. The crate's own rule (`adaptive_axial_depth`) is what decides how deep this cutter
    // may go in this material; a number is never invented here.
    let step = match req.axial_depth {
        Some(a) if a.is_finite() && a > 0.0 => a,
        Some(a) => {
            return Err(Error::config(format!(
                "`{id}`: axial_depth is {a} mm, and one axial pass is a positive depth"
            )));
        }
        // **The depth is handed over as the Z it is, negative** — `adaptive_axial_depth` computes
        // its cap as `-depth`, exactly as [`crate::ops::adaptive::plan`] calls it with its own
        // `req.depth`. A positive number here reads as "a pocket 0.05 mm deep" and collapses every
        // level onto the crate's 0.05 mm floor: the 7.8 mm relief below came out at 156 levels and
        // eleven hours of cut instead of two levels and twenty minutes.
        None => adaptive::adaptive_axial_depth(tool, req.floor, 0.0),
    };
    // **The deepest level is the floor plus the allowance, not the floor.** The last cut may not be
    // lower than the material the finishing pass is owed: a level planned at the floor would take
    // the allowance off every flat face of the part. So the levels run from the surface the pass
    // starts at down to `floor + stock_to_leave`, and the section each one follows is lifted by the
    // same allowance (see [`level_region`]).
    let stop = req.floor + req.stock_to_leave;
    if stop >= req.from - 1e-9 {
        return Err(Error::config(format!(
            "`{id}`: the floor is z = {:.3} mm and {:.3} mm of stock is left standing on the part, \
             so the deepest level this pass could cut is z = {stop:.3} mm — at or above the surface \
             it starts at (z = {:.3} mm), and there is no material between the two to rough: give \
             `depth` more than {:.3} mm",
            req.floor,
            req.stock_to_leave,
            req.from,
            req.stock_to_leave - req.from
        )));
    }
    let levels = z_levels_from(req.from, stop, step)?;
    let rest = shelves(req.from, &levels, req.step_up_mm)?;
    let mut working = (req.starting_stock.is_some() || req.step_up_mm.is_some() || req.residual_tolerance_mm.is_some())
        .then(|| WorkingStock::new(req))
        .transpose()?;
    if let (Some(stack), Some(stock)) = (req.assembly, working.as_mut()) {
        return raster_rest(req, stock, stack, &levels, &rest, step);
    }
    let mut step_up_levels = 0;
    // The operation reports the step it really took, so the post's banner and the cycle time read
    // the pass that was planned rather than the job's nominal stepdown.
    let pass = Settings { stepdown: step, ..settings };

    let offset = tool.radius() + req.stock_to_leave;
    let mut segments: Vec<Segment> = Vec::new();
    let mut at: Option<P3> = None;
    let mut direction = DirectionReport::new(&req.policy);
    let mut planned = 0usize;
    let mut skipped = 0usize;
    let mut unreachable = 0.0_f64;
    let mut deepest = f64::INFINITY;
    // **The surface the next level's cut starts from.** Level 0 starts at the blank's own top (or
    // the part's, when the caller stated one); every level after it starts on the floor of the one
    // above, which is what the chained `Reach` tells the adaptive planner.
    let mut above = req.from;

    let bulk = levels.iter().map(|&z| (None, z));
    for (ceiling, z) in bulk.chain(rest.into_iter().map(|(upper, z)| (Some(upper), z))) {
        let mut region = level_region(req.map, z, req.stock_to_leave)?;
        if let Some(stock) = &working {
            region = stock.residual(&region, z, offset)?;
        }
        let area = region.area();
        // Less than one cell of the map is a level with nothing to take off: the part covers the
        // blank's footprint there, or the material left is finer than the map can resolve.
        if region.is_empty() || area <= cell * cell {
            skipped += 1;
            continue;
        }
        // What the cutter can get to: the region eroded by its own radius and the wall allowance.
        let allowed = region.inflate(-offset);
        unreachable += unreachable_in(&region, &allowed, offset)?;
        if allowed.is_empty() {
            // Material this cutter does not fit into at all: counted above, and not planned as a
            // level of its own — a plumb-return plunge into it would be a slot, not a roughing pass.
            skipped += 1;
            continue;
        }
        if working.is_some() && req.from - z > tool.flute_length + ROUGH_EPS {
            // Clipped slices do not prove that a shank-width column was opened above.
            super::check(id, tool, &pass, z, Reach { surface: req.from, ..Reach::default() })?;
        }
        let mut surface = ceiling.unwrap_or(above);
        if let Some(stock) = &working {
            surface = stock.entry_surface(&allowed, surface)?;
        }
        let mut level = level_path(req, &region, surface, z)?;
        if let Some(stock) = &mut working {
            // A clipped layer need not contain every later entry column.
            // Never carry an unproved fast re-entry below the blank surface.
            for seg in &mut level.segments {
                if let Segment::Feed { to, air_reentry, feed } = seg {
                    if *air_reentry && to[2] < req.from {
                        *air_reentry = false;
                        *feed = feed.min(settings.plunge);
                    }
                }
            }
            if !stock.sweep(&level.segments) {
                skipped += 1;
                continue;
            }
        }
        if let Some(said) = &level.direction {
            direction.absorb(said);
        }
        splice(&mut segments, &mut at, &level.segments, settings.safe_z);
        planned += 1;
        deepest = deepest.min(z);
        if ceiling.is_some() {
            step_up_levels += 1;
        } else {
            above = z;
        }
    }

    if planned == 0 && req.starting_stock.is_none() {
        return Err(Error::geometry(format!(
            "`{id}`: no level between z = {:.3} and z = {:.3} mm removes anything — every level \
             either stands over material this cutter does not fit into or under the part's own base",
            req.from, req.floor
        )));
    }
    check_segments(&segments, settings.safe_z, req.floor)?;
    let operation = finish_with(id, OpType::Rough3D, tool, pass, segments, Some(direction));
    let report = Rough3DReport {
        cell,
        levels: planned,
        step_up_levels,
        skipped_levels: skipped,
        cut_len: operation.feed_length(),
        unreachable_area: unreachable,
        deepest: if deepest.is_finite() { deepest } else { req.from },
    };
    Ok((operation, report))
}

/// Horizontal rest lanes on a single, immutable target. The cutter envelope
/// is computed once per lane. Stock is only lowered under emitted sweeps.
fn raster_rest(
    req: &Rough3DRequest<'_>,
    stock: &mut WorkingStock<'_>,
    stack: &[(f64, f64)],
    levels: &[f64],
    rest: &[(f64, f64)],
    step: f64,
) -> Result<(Operation, Rough3DReport)> {
    HeightMap::check_sections(stack, req.tool.flute_length, req.from - req.floor)?;
    let map = req.map;
    let (nx, ny) = map.size();
    let pitch = map.pitch();
    let r = req.tool.radius();
    let stride = ((req.engagement / pitch.y).floor() as usize).max(1);
    let settings = Settings { stepdown: step, ..req.settings };
    let mut path = PathBuilder::new(settings, req.floor).with_arc_fitting(false);
    let mut report = Rough3DReport {
        cell: map.cell_mm(),
        levels: 0,
        step_up_levels: 0,
        skipped_levels: 0,
        cut_len: 0.,
        unreachable_area: 0.,
        deepest: req.from,
    };
    let slope = req.ramp_angle_deg.min(DEFAULT_RAMP_ANGLE_DEG).to_radians().tan();
    if !slope.is_finite() || slope <= 0. || req.tool.kind != crate::ToolType::Flat {
        return Err(Error::config("rough3d residual raster requires a flat end mill and a positive ramp angle"));
    }
    // Include the half-sample between adjacent tested positions.
    let guard = r + req.stock_to_leave + pitch.x * 0.5;
    let mut lanes = Vec::new();
    for j in (0..ny).step_by(stride) {
        let mut lane = Vec::new();
        for i in 0..nx {
            let p = map.cell_centre(i, j);
            let top = map.cell_top(i as isize, j as isize);
            if !top.is_finite() || top >= req.from - stock.tolerance {
                continue;
            }
            let floor = map.ceiling(p, guard) + req.stock_to_leave;
            // A smaller rest cutter should never raster an entire basin
            // just because its rim can graze one leftover terrace.
            if floor < stock.tops[j * nx + i] - stock.tolerance {
                lane.push((i, floor));
            }
        }
        if !lane.is_empty() {
            lanes.push((j, lane));
        }
    }
    // Entry needs a whole-cell air proof. Axial engagement can also
    // be proved by a previous, identical flat-end sweep: store the
    // deepest *emitted* cut over each edge between adjacent centres.
    // This avoids shrinking the same terrace a cell at every level.
    let mut swept = vec![req.from; nx * ny];
    for (shelf, z) in levels.iter().map(|&z| (false, z)).chain(rest.iter().map(|&(_, z)| (true, z))) {
        let before = path.segments().len();
        // Clip using the stock at the beginning of this level. A neighbouring
        // lane clears the next centreline, but not its leading edge.
        let incoming = stock.tops.clone();
        for (j, lane) in &lanes {
            let j = *j;
            let mut start = None;
            let mut last = 0;
            let mut flush = |first: usize, last: usize, stock: &mut WorkingStock<'_>| -> Result<()> {
                // Split at a blocked end instead of losing the entire row
                // (and every deeper terrace that depends on the row).
                let mut spans = vec![(first, last)];
                while let Some((lo, hi)) = spans.pop() {
                    let a = map.cell_centre(lo, j);
                    let b = map.cell_centre(hi, j);
                    let len = b.x - a.x;
                    if len < 0.6 {
                        continue;
                    }
                    let high = stock.crest(lo, hi, j, r);
                    if high <= z + stock.tolerance {
                        continue;
                    }
                    let blocked = stack
                        .iter()
                        .any(|&(rad, lift)| z + lift < req.from && stock.crest(lo, hi, j, rad + map.cell_mm()) > z + lift - 0.01);
                    let edges = &mut swept[j * nx + lo..j * nx + hi];
                    let prior = edges.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                    if prior <= z + stock.tolerance {
                        continue;
                    }
                    if blocked || high.min(prior) - z > step + 1e-5 {
                        if hi - lo >= 2 && len >= 1.2 {
                            let mid = (lo + hi) / 2;
                            spans.extend([(mid, hi), (lo, mid)]);
                        } else if blocked {
                            report.unreachable_area += len * stride as f64 * pitch.y;
                        }
                        continue;
                    }
                    // Find an air column *inside* a previous strip. Move
                    // across the overlap along a checked Y line, then
                    // follow the already checked lane to its endpoint.
                    let side = j.checked_sub(stride + 1).and_then(|y| {
                        [lo, lo + 1, lo + stride, lo + 2 * stride, lo + 4 * stride]
                            .into_iter()
                            .filter(|&i| i <= hi)
                            .find(|&i| {
                                stock.crest(i, i, y, r) <= z + 1e-6
                                    && (y..=j).all(|row| {
                                        let p = map.cell_centre(i, row);
                                        map.ceiling(p, r + pitch.y * 0.5 + req.stock_to_leave) + req.stock_to_leave <= z + ROUGH_EPS
                                            && stock.crest(i, i, row, r) <= z + step + 1e-5
                                            && stack.iter().all(|&(rad, lift)| {
                                                z + lift >= req.from || stock.crest(i, i, row, rad + map.cell_mm()) < z + lift - 0.01
                                            })
                                    })
                            })
                            .map(|i| (i, y))
                    });
                    if let Some((i, y)) = side {
                        let p = map.cell_centre(i, y);
                        let land = map.cell_centre(i, j);
                        path.hop_to(p)?;
                        path.air_reenter_to(P3::at(p, z + slope * p.dist(land)))?;
                        path.feed_to(P3::at(land, z), settings.plunge)?;
                        path.feed(P3::at(a, z))?;
                    } else {
                        // Prefer a ramp starting just inside the lane if
                        // its boundary still overlaps a standing cell.
                        let entry = if high - z > step + 1e-5 {
                            [lo + 1, lo + stride, lo + 2 * stride, (lo + hi) / 2]
                                .into_iter()
                                .filter(|&i| i < hi)
                                .min_by(|&i, &k| stock.crest(i, i, j, r).total_cmp(&stock.crest(k, k, j, r)))
                                .unwrap_or(lo)
                        } else {
                            lo
                        };
                        let start = map.cell_centre(entry, j);
                        let air = stock.crest(entry, entry, j, r);
                        let top = air.max(high.min(prior)).max(z);
                        let length = b.x - start.x;
                        let drop = (step * 0.5).min(slope * length);
                        let n = ((top - z) / drop).ceil().max(1.);
                        if !(1.0..=48.).contains(&n) || drop <= 0. {
                            continue;
                        }
                        let end = start.lerp(b, (drop / slope / length).min(1.));
                        let n = n as usize;
                        path.hop_to(start)?;
                        path.air_reenter_to(P3::at(start, (top + 0.05).min(0.)))?;
                        path.feed_to(P3::at(start, top), settings.plunge)?;
                        for k in 1..=n {
                            let p = if k % 2 == 0 { start } else { end };
                            path.feed_to(P3::at(p, z + (n - k) as f64 * drop), settings.plunge)?;
                        }
                        path.feed(P3::at(a, z))?;
                    }
                    path.feed(P3::at(b, z))?;
                    for edge in edges {
                        *edge = edge.min(z);
                    }
                    stock.line(P3::at(a, z), P3::at(b, z), 0.);
                }
                Ok(())
            };
            for &(i, floor) in lane {
                let active = floor <= z + ROUGH_EPS && incoming[j * nx + i] > z + stock.tolerance;
                if (!active || i != last + 1) && start.is_some() {
                    if let Some(first) = start.take() {
                        flush(first, last, stock)?;
                    }
                }
                if active {
                    start.get_or_insert(i);
                    last = i;
                }
            }
            if let Some(first) = start {
                flush(first, last, stock)?;
            }
        }
        if before == path.segments().len() {
            report.skipped_levels += 1;
            continue;
        }
        report.levels += 1;
        report.deepest = report.deepest.min(z);
        report.step_up_levels += usize::from(shelf);
        if path.segments().len() > 1_000_000 {
            return Err(Error::geometry("rough3d raster exceeds the move budget"));
        }
    }
    if path.segments().is_empty() {
        return Err(Error::geometry("no residual lane has a safe entry and full tool clearance"));
    }
    check_segments(path.segments(), settings.safe_z, req.floor)?;
    let operation = finish_with(&req.id, OpType::Rough3D, req.tool, settings, path.into_segments(), None);
    report.cut_len = operation.feed_length();
    Ok((operation, report))
}

/// One level of the pass: an adaptive clear at `z`, from the level above it down.
///
/// Split out so a test can hold one level's path against its own `z`, which is the invariant the
/// merged operation must not lose: **no move of a level feeds below that level.**
fn level_path(req: &Rough3DRequest<'_>, region: &Region, above: f64, z: f64) -> Result<Operation> {
    // A missed terrace can require multiple axial passes. Keep the requested
    // bite while adaptive chooses a helix or ramp from the measured surface.
    let step = req.axial_depth.unwrap_or_else(|| adaptive::adaptive_axial_depth(req.tool, req.floor, 0.0));
    let axial = (above - z).max(1e-6).min(step);
    let settings = Settings { stepdown: axial, ..req.settings };
    let mut asked = AdaptiveRequest::new(req.id.trim(), req.tool, settings, region, z);
    asked.radial_stock = req.stock_to_leave;
    asked.engagement = req.engagement;
    asked.axial_depth = Some(axial);
    asked.entry = req.entry;
    asked.ramp_angle_deg = req.ramp_angle_deg;
    asked.material = req.material.clone();
    asked.arcs = req.arcs;
    asked.policy = req.policy;
    asked.reach = Reach {
        surface: above,
        clearance: req.clearance,
        bottom: f64::NEG_INFINITY,
    };
    adaptive::plan_slice(&asked)
}

/// Material in `region` that the cutter's disc cannot touch, mm², given where its centre may go.
///
/// The disc is a radius, so the material the pass can take off is the region swept by a disc of
/// `offset` whose centre runs anywhere in `allowed`, and everything else in the region is left
/// standing. `allowed` is already eroded by that same offset, so growing it back is the sweep.
fn unreachable_in(region: &Region, allowed: &Region, offset: f64) -> Result<f64> {
    if allowed.is_empty() {
        return Ok(region.area().max(0.0));
    }
    let swept = allowed.inflate(offset);
    Ok(region.difference(&swept)?.area().max(0.0))
}

/// The moves between one level's path and the next's: **a rapid to the clearance plane**, never a
/// feed at depth.
///
/// Each level's own path opens with the positioning rapids an adaptive pass emits (out to the
/// retract plane, across to the column it enters by). Those are replaced here by one lift and one
/// traverse from where the last level finished, and the level's cutting moves are appended after
/// them. That is the whole composition: the segments of the levels, in order, with the cutter put
/// back above the stock between them.
fn splice(out: &mut Vec<Segment>, at: &mut Option<P3>, level: &[Segment], safe: f64) {
    // The positioning prefix: leading rapids that never go below the clearance plane.
    let split = level
        .iter()
        .take_while(|s| matches!(s, Segment::Rapid { to } if to[2] >= safe - Z_EPS))
        .count();
    let anchor = match split.checked_sub(1).and_then(|i| level.get(i)) {
        Some(s) => P3::from_array(s.to()),
        None => match level.first() {
            Some(s) => P3::from_array(s.to()).with_z(safe),
            None => return,
        },
    };
    let target = P3::at(anchor.xy(), anchor.z.max(safe));
    match *at {
        Some(here) => {
            if here.z < safe - Z_EPS {
                out.push(Segment::Rapid { to: P3::at(here.xy(), safe).to_array() });
            }
            if here.xy().dist(target.xy()) > 1e-9 {
                out.push(Segment::Rapid { to: target.to_array() });
            }
        }
        None => out.push(Segment::Rapid { to: target.to_array() }),
    }
    out.extend_from_slice(&level[split..]);
    if let Some(last) = level.last() {
        *at = Some(P3::from_array(last.to()));
    }
}

/// The invariants the merged path must hold, checked on the composed list because it never goes
/// through a single [`crate::emit::PathBuilder`].
///
/// The rules are that builder's own, and they are the card's "do not cut any material state you
/// did not plan for":
///
/// 1. the path begins with a rapid at or above the clearance plane;
/// 2. every rapid is at or above it, or is a pure lift out of the cut at the same X/Y;
/// 3. no cut goes below the floor;
/// 4. every cutting move carries a positive feed.
fn check_segments(segments: &[Segment], safe_z: f64, floor: f64) -> Result<()> {
    let mut prev: Option<P3> = None;
    for (i, seg) in segments.iter().enumerate() {
        let to = P3::from_array(seg.to());
        if let Some(p) = prev {
            match seg {
                Segment::Rapid { .. } => {
                    let pure_lift = p.xy().dist(to.xy()) <= 1e-9 && to.z > p.z && p.z < safe_z;
                    if to.z < safe_z - Z_EPS && !pure_lift {
                        return Err(Error::invariant(format!(
                            "segment {i}: rapid to z={} below the clearance plane {safe_z}",
                            to.z
                        )));
                    }
                }
                Segment::Feed { feed, .. } => {
                    if *feed <= 0.0 {
                        return Err(Error::invariant(format!(
                            "segment {i}: feed rate {feed} is not positive"
                        )));
                    }
                    if to.z < floor - Z_EPS {
                        return Err(Error::invariant(format!(
                            "segment {i}: cut to z={} below the floor {floor}",
                            to.z
                        )));
                    }
                }
                Segment::Arc { .. } => {
                    if to.z < floor - Z_EPS {
                        return Err(Error::invariant(format!(
                            "segment {i}: arc to z={} below the floor {floor}",
                            to.z
                        )));
                    }
                }
            }
        }
        prev = Some(to);
    }
    match segments.first() {
        None => Ok(()),
        Some(Segment::Rapid { to }) if to[2] >= safe_z - Z_EPS => Ok(()),
        Some(_) => Err(Error::invariant(
            "the merged path does not begin with a rapid at or above the clearance plane".to_string(),
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::tool::ToolType;

    fn bounds(side: f64) -> Bounds {
        Bounds::new(P2::new(-side / 2.0, -side / 2.0), P2::new(side / 2.0, side / 2.0))
    }

    /// A hemisphere of `radius` with its pole at the stock's top: the dome every finishing pass is
    /// written for, and the shape this pass has to leave as terraces.
    fn dome(side: f64, radius: f64) -> HeightMap {
        HeightMap::from_fn(bounds(side), 0.15, |x, y| {
            let r2 = x * x + y * y;
            if r2 <= radius * radius {
                -radius + (radius * radius - r2).sqrt()
            } else {
                f64::NEG_INFINITY
            }
        })
    }

    fn three_mm_flat() -> Tool {
        Tool::new("T1", ToolType::Flat, 3.175)
    }

    fn length(op: &Operation) -> f64 {
        op.feed_length()
    }

    /// **Every level is smaller than the one above it, and the deepest is the smallest.** The
    /// regions nest because the part's section grows as the level falls, and the pass ends exactly
    /// on its floor. The cut a level plans shrinks with its region: a level's own path is one
    /// adaptive clear of the terraces left standing around the dome.
    #[test]
    fn a_dome_is_roughed_level_by_level_and_every_level_shrinks_beneath_the_one_above_it() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let mut req = Rough3DRequest::new("rough", &tool, Settings::default(), &map, -5.0);
        req.axial_depth = Some(1.0);
        let (op, report) = plan(&req).expect("plan");

        assert_eq!(op.kind, OpType::Rough3D);
        assert_eq!(op.tool, "T1");
        assert_eq!(report.levels, 5, "one level per millimetre down to -5: {report:?}");
        assert_eq!(report.skipped_levels, 0, "{report:?}");
        assert!((op.min_z() + 5.0).abs() < 1e-9, "the pass ends on its floor: {}", op.min_z());
        assert!((report.deepest + 5.0).abs() < 1e-9, "{report:?}");

        let mut above = f64::INFINITY;
        let mut total = 0.0_f64;
        for k in 1..=5 {
            let z = -(k as f64);
            let region = level_region(&map, z, 0.0).expect("a region");
            let area = region.area();
            assert!(
                area > 0.0 && area < above,
                "level {z}: {area} mm² is not smaller than the level above's {above}"
            );
            above = area;
            let level = level_path(&req, &region, z + 1.0, z).expect("a level");
            let cut = length(&level);
            assert!(cut > 0.0, "level {z} cuts nothing");
            total += cut;
            // And it never reaches below its own terrace.
            for seg in &level.segments {
                assert!(
                    seg.to()[2] >= z - 1e-6,
                    "level {z} feeds to {}",
                    seg.to()[2]
                );
            }
        }
        // **The merge is the levels and nothing else**: every cutting move of every level is in the
        // operation (the welds between them are rapids, which are not cut), so the merged length is
        // the sum of the levels'.
        assert!(
            (report.cut_len - total).abs() < 1e-6,
            "the merged cut is {:.3} mm and its levels are {total:.3}",
            report.cut_len
        );
    }

    /// **A ramp is not a set of concentric rings.** The part falls away to the right, so each
    /// level's cut is a band whose left wall walks across the blank as the level falls — the
    /// geometry that separates a level-set roughing from a pocket — and no level's own path feeds
    /// below the level it is cutting.
    #[test]
    fn a_ramp_is_cut_as_a_band_that_shifts_and_never_feeds_below_its_level() {
        let map = HeightMap::from_fn(bounds(20.0), 0.1, |x, _| -2.0 - 0.2 * x);
        let tool = three_mm_flat();
        let mut req = Rough3DRequest::new("ramp", &tool, Settings::default(), &map, -3.0);
        req.axial_depth = Some(1.0);
        let (_op, report) = plan(&req).expect("plan");
        assert!(report.levels >= 2, "{report:?}");

        let mut walls: Vec<f64> = Vec::new();
        for k in 1..=3 {
            let z = -(k as f64);
            // The part's own wall at this height: the furthest-right place the part stands. On a
            // ramp it walks across the blank as the level falls, and the band the level clears is
            // everything on the far side of it.
            let part = Region::resolved(map.section(z)).expect("a section");
            let wall = part
                .loops()
                .iter()
                .flatten()
                .map(|p| p.x)
                .fold(f64::NEG_INFINITY, f64::max);
            walls.push(wall);
            let region = level_region(&map, z, 0.0).expect("a region");
            assert!(
                region.contains(P2::new(wall + 0.5, 0.0)),
                "level {z} leaves the ground past the wall at x = {wall:.2} uncut"
            );
            assert!(
                !region.contains(P2::new(wall - 0.5, 0.0)),
                "level {z} claims the part's own ground at x = {wall:.2}"
            );
            let level = level_path(&req, &region, z + 1.0, z).expect("a level");
            for seg in &level.segments {
                assert!(
                    seg.to()[2] >= z - 1e-6,
                    "the level at {z} has a move at {}",
                    seg.to()[2]
                );
            }
        }
        for pair in walls.windows(2) {
            assert!(
                pair[1] > pair[0] + 0.5,
                "the bands are concentric rather than shifting: their left walls are {walls:?}"
            );
        }
    }

    /// **A valley arrives as a hole in the section, and stays a hole.** The map's own level set is
    /// what the region is built from, so a valley that dips below the height is a hole in the part
    /// — material the pass has to clear — and an island inside that valley is part again.
    #[test]
    fn a_valley_is_a_hole_in_the_section_and_material_in_the_level() {
        // A plate at the stock's top with a closed valley 6 mm across and 3 mm deep, and a ridge
        // 2 mm wide left standing down the middle of it.
        let map = HeightMap::from_fn(bounds(20.0), 0.1, |x, y| {
            if x.abs() <= 3.0 && y.abs() <= 5.0 {
                if x.abs() <= 1.0 {
                    0.0
                } else {
                    -3.0
                }
            } else {
                0.0
            }
        });
        let part = Region::resolved(map.section(-1.0)).expect("a section");
        assert_eq!(part.loops().len(), 3, "the plate, two valley holes: {:?}", part.loops());
        assert_eq!(part.loops().iter().filter(|_| true).count() - 1, 2, "two holes");
        assert!(
            !part.contains(P2::new(2.0, 0.0)),
            "a point in the valley is not part at this height"
        );
        assert!(
            part.contains(P2::new(0.0, 0.0)),
            "the ridge stood in the valley's middle is part again"
        );
        // And the level's material is the other side of the same statement: the valley is stock
        // this level takes off, the ridge is not.
        let region = level_region(&map, -1.0, 0.0).expect("a region");
        assert!(region.contains(P2::new(2.0, 0.0)), "the valley's stock is this level's work");
        assert!(!region.contains(P2::new(0.0, 0.0)), "the ridge is not cut at this level");
    }

    /// **A level that would remove nothing is counted, not planned.** Below the boss the plate is
    /// the part: the level's material there is nothing but the ring the boss stands in, and once the
    /// ring is narrower than the map can resolve the level is counted and skipped instead of
    /// spending a pass on it. Here the deepest level is the plate's own face, and the pass still
    /// ends where the caller asked.
    #[test]
    fn levels_are_measured_and_the_pass_stops_on_its_floor() {
        // A 6 mm boss on a plate that fills the blank's footprint: everything below z = -2 is
        // part, and only the stock around the boss is a roughing pass's work.
        let map = HeightMap::from_fn(bounds(20.0), 0.2, |x, y| {
            if x * x + y * y <= 9.0 {
                0.0
            } else {
                -2.0
            }
        });
        let tool = three_mm_flat();
        let mut req = Rough3DRequest::new("boss", &tool, Settings::default(), &map, -2.0);
        req.axial_depth = Some(1.0);
        let (op, report) = plan(&req).expect("plan");
        assert_eq!(report.levels, 2, "the millimetre around the boss, and the slab under it: {report:?}");
        assert_eq!(report.skipped_levels, 0, "{report:?}");
        assert!((op.min_z() + 2.0).abs() < 1e-9, "the pass ends on its floor: {}", op.min_z());
        // The last level's material is the ring round the boss: the boss's own footprint is part at
        // every level, and no move goes inside it.
        let region = level_region(&map, -2.0, 0.0).expect("a region");
        assert!(!region.contains(P2::ORIGIN), "the boss is part at its own base");
        assert!(region.contains(P2::new(6.0, 0.0)), "the plate round it is stock");
    }

    /// **A valley narrower than the cutter is reported, and the rest is still planned.** A 1.4 mm
    /// groove cannot be entered by a Ø3.175 mm cutter; the pass must say so with the area it leaves
    /// standing, and still clear the ground around it.
    #[test]
    fn a_valley_narrower_than_the_cutter_is_reported_and_the_rest_is_still_planned() {
        // A tall half (x < 0, top -1), a low half (x > 0, top -5) with a 1.4 mm groove in it
        // (floor -7). The groove's columns are stock at every level above -7, and the cutter fits
        // in none of them.
        let map = HeightMap::from_fn(bounds(20.0), 0.1, |x, y| {
            if x < 0.0 {
                -1.0
            } else if (2.0..8.0).contains(&x) && y.abs() <= 0.7 {
                -7.0
            } else {
                -5.0
            }
        });
        let tool = three_mm_flat();
        let mut req = Rough3DRequest::new("groove", &tool, Settings::default(), &map, -7.0);
        req.axial_depth = Some(2.0);
        let (_op, report) = plan(&req).expect("plan");
        assert!(
            report.unreachable_area > 0.0,
            "a groove 1.4 mm wide cannot be roughed by a 3.175 mm cutter: {report:?}"
        );
        assert!(report.levels >= 1, "the rest of the ground is still planned: {report:?}");
        assert!(
            report.skipped_levels >= 1,
            "the level that is nothing but the groove is counted and not planned: {report:?}"
        );
        // The groove is 6 mm long and 1.4 mm wide: a little over eight square millimetres of stock
        // it cannot take, so the number is the groove's own size and not a rounding artefact.
        assert!(
            report.unreachable_area >= 6.0 * 1.4 * 0.5,
            "the reported area {:.2} mm² is smaller than the groove",
            report.unreachable_area
        );
    }

    /// **The merged operation is the roughing tool's own.** The post's banner quotes the rack from
    /// `Operation::settings`, so a settings block borrowed from another row would name a cutter
    /// this pass does not use; and every rapid sits at or above the clearance plane, with the
    /// levels separated by one.
    #[test]
    fn the_merged_operation_keeps_the_roughing_tools_settings_and_clears_between_levels() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let mut req = Rough3DRequest::new("rough", &tool, Settings::default(), &map, -4.0);
        req.axial_depth = Some(2.0);
        let settings = req.settings;
        let (op, report) = plan(&req).expect("plan");
        assert_eq!(op.tool, tool.id);
        assert_eq!(op.settings, Settings { stepdown: 2.0, ..settings });
        assert_eq!(op.kind, OpType::Rough3D);
        assert_eq!(op.kind.as_str(), "rough3d");
        let safe = settings.safe_z;
        for seg in &op.segments {
            if let Segment::Rapid { to } = seg {
                assert!(to[2] >= safe - 1e-9, "a rapid at z={} under the clearance plane", to[2]);
            }
        }
        let plane = op
            .segments
            .iter()
            .filter(|s| matches!(s, Segment::Rapid { to } if (to[2] - safe).abs() < 1e-9))
            .count();
        assert!(
            plane >= report.levels - 1,
            "the levels are not separated by a rapid to the clearance plane ({plane} for {} levels)",
            report.levels
        );
    }

    /// **A level that would remove nothing is counted, not planned.** Once the part covers the
    /// blank's footprint there is no material left for a level to take, and one whose residue is
    /// finer than the map can resolve — or narrower than the cutter's own disc — is counted in
    /// `skipped_levels` rather than spent on a pass. Here the plate fills the blank at -1 and the
    /// only stock left below it is a dip 0.3 mm across: a level of its own would be a plunge into a
    /// slot, so it is skipped, the pass stops at the deepest level it could cut, and the material it
    /// cannot reach is reported.
    #[test]
    fn a_level_that_would_remove_nothing_is_counted_and_skipped_rather_than_planned_in_air() {
        let cell = 0.05;
        let map = HeightMap::from_fn(bounds(20.0), cell, |x, y| {
            if x.abs() <= 0.15 && y.abs() <= 0.15 {
                -2.0
            } else {
                -1.0
            }
        });
        let tool = three_mm_flat();
        let mut req = Rough3DRequest::new("plate", &tool, Settings::default(), &map, -1.5);
        req.axial_depth = Some(0.5);
        let (op, report) = plan(&req).expect("plan");
        assert_eq!(report.levels, 2, "the two slabs over the plate: {report:?}");
        assert_eq!(report.skipped_levels, 1, "the dip is not a level of its own: {report:?}");
        assert!(
            report.unreachable_area > 0.0,
            "the dip is material this cutter cannot enter, and the report has to say so: {report:?}"
        );
        // The pass stops on the deepest level it could cut, not on a level it never planned: a
        // report that claimed `floor` here would be describing a cut that is not in the program.
        assert!((report.deepest + 1.0).abs() < 1e-9, "{report:?}");
        assert!((op.min_z() + 1.0).abs() < 1e-9, "the plan reaches {}", op.min_z());
        // The reported area is the dip's own, plus the sweep's own slack at the blank's corners (a
        // disc grown back over a polygonal boundary does not tile a rectangle exactly) — it is a
        // number about the dip, not about the whole blank.
        assert!(
            report.unreachable_area < 0.02 * 20.0 * 20.0,
            "the reported area {:.3} mm² is not the dip's own",
            report.unreachable_area
        );
    }

    /// **The step nobody asked for is the crate's own axial rule, at the depth it really has.**
    /// [`adaptive::adaptive_axial_depth`] takes the pocket's Z (negative) and caps its policy by
    /// `-depth`: handing it a positive number reads as a 0.05 mm pocket, and every level collapses
    /// onto the crate's 0.05 mm floor — 400 levels for the 20 mm below, and an eleven-hour program
    /// for a two-hour cut. This pins the rule against the crate's own function and the level count
    /// that follows from it.
    #[test]
    fn the_step_no_one_asked_for_is_the_crates_own_axial_rule_at_the_floor_it_has() {
        let tool = three_mm_flat();
        // A blank whose part falls away to -20 on one side: 20 mm to rough, so the rule is capped
        // neither by the flute nor by the depth, and the step is its policy — 2 × diameter.
        let map = HeightMap::from_fn(bounds(20.0), 0.2, |x, _| if x < 0.0 { -20.0 } else { -2.0 });
        let settings = Settings::default();
        let mut req = Rough3DRequest::new("rule", &tool, settings, &map, -20.0);
        req.axial_depth = None;
        let want = adaptive::adaptive_axial_depth(&tool, -20.0, 0.0);
        assert!(
            (want - 2.0 * tool.diameter).abs() < 1e-9,
            "the crate's rule for a 3.175 mm cutter is 2 × D: {want}"
        );
        let (_op, report) = plan(&req).expect("plan");
        // 20 mm over 6.35 mm steps: the levels clamp the last one onto the floor.
        assert_eq!(report.levels, 4, "one level per 6.35 mm down to -20: {report:?}");
        assert!((report.deepest + 20.0).abs() < 1e-9, "{report:?}");
    }

    #[test]
    fn a_floor_at_the_surface_the_pass_starts_at_is_refused_by_its_number() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let e = plan(&Rough3DRequest::new("r", &tool, Settings::default(), &map, 0.0))
            .expect_err("a floor at the stock top is not a roughing pass");
        let said = e.to_string();
        assert!(said.contains("0.000"), "{said}");
        assert!(said.contains("stock") || said.contains("starts at"), "{said}");
    }

    #[test]
    fn a_floor_under_the_parts_own_lowest_surface_is_refused_by_its_number() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let lowest = map.extent().expect("a part").1;
        let e = plan(&Rough3DRequest::new("r", &tool, Settings::default(), &map, -9.0))
            .expect_err("a floor under the part has nothing to rough");
        let said = e.to_string();
        assert!(said.contains("-9.000"), "{said}");
        assert!(
            said.contains(&format!("{lowest:.3}")),
            "the part's own lowest surface is not named: {said}"
        );
        assert!(said.contains("under the part") || said.contains("air"), "{said}");
    }

    #[test]
    fn an_engagement_that_is_not_a_bite_is_refused_by_its_number() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let mut req = Rough3DRequest::new("r", &tool, Settings::default(), &map, -3.0);
        req.engagement = -0.771;
        let said = plan(&req).expect_err("a negative engagement is refused").to_string();
        assert!(said.contains("-0.771"), "{said}");
        req.engagement = 3.7975;
        let said = plan(&req).expect_err("a full-width bite is refused").to_string();
        assert!(said.contains("3.7975"), "{said}");
        assert!(said.contains("3.175"), "the cutter's own size is not named: {said}");
    }

    #[test]
    fn a_negative_stock_to_leave_is_refused_by_its_number() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let mut req = Rough3DRequest::new("r", &tool, Settings::default(), &map, -3.0);
        req.stock_to_leave = -0.214;
        let said = plan(&req).expect_err("negative stock is refused").to_string();
        assert!(said.contains("-0.214"), "{said}");
    }

    /// A cell wider than the cutter is not a tolerance, it is a map that cannot say where the
    /// cutter goes: refused with both numbers.
    #[test]
    fn a_map_coarser_than_the_cutter_is_refused_by_its_number() {
        let tool = three_mm_flat();
        let coarse = HeightMap::from_fn(bounds(8.0), 4.0, |_, _| -1.0);
        assert!((coarse.cell_mm() - 4.0).abs() < 1e-12, "cell {}", coarse.cell_mm());
        let said = plan(&Rough3DRequest::new("r", &tool, Settings::default(), &coarse, -3.0))
            .expect_err("a cell wider than the cutter is refused")
            .to_string();
        assert!(said.contains("4.000"), "{said}");
        assert!(said.contains("3.175"), "{said}");
    }

    #[test]
    fn wave17_ascending_rest_shelves_reduce_dome_terraces_without_recutting() {
        let tool = three_mm_flat();
        let map = HeightMap::from_fn(bounds(24.0), 0.15, |x, y| -6.0 + (36.0 - x * x - y * y).max(0.0).sqrt());
        let (nx, ny) = map.size();
        let mut req = Rough3DRequest::new("bulk", &tool, Settings::default(), &map, -6.0);
        req.axial_depth = Some(2.0);
        req.stock_to_leave = 0.15;
        req.residual_tolerance_mm = Some(0.01);
        let (bulk, coarse) = plan(&req).expect("bulk");
        assert_eq!(coarse.levels, 3);
        let mut stock = WorkingStock::new(&req).expect("grid");
        assert!(stock.sweep(&bulk.segments));
        let remaining = |tops: &[f64]| {
            tops.iter()
                .enumerate()
                .map(|(k, top)| {
                    let part = map.cell_top((k % nx) as isize, (k / nx) as isize);
                    assert!(*top >= part - ROUGH_EPS, "gouge at {k}: {top} < {part}");
                    if part > -6.0 {
                        *top - part
                    } else {
                        0.0
                    }
                })
                .sum::<f64>()
        };
        let before = remaining(&stock.tops);
        let initial = HeightMap::from_rows(map.bounds(), nx, ny, stock.tops.clone());
        req.starting_stock = Some(&initial);
        req.step_up_mm = Some(0.5);
        let (rest, report) = plan(&req).expect("shelves");
        assert!(report.step_up_levels > 1, "{report:?}");
        assert_eq!(report.levels, report.step_up_levels, "no bulk recut");
        assert!(stock.sweep(&rest.segments));
        let after = remaining(&stock.tops);
        assert!(after < before * 0.85, "{after} vs {before}");
        let cleared = HeightMap::from_rows(map.bounds(), nx, ny, stock.tops);
        req.starting_stock = Some(&cleared);
        let (empty, report) = plan(&req).expect("second rest");
        assert!(empty.segments.is_empty(), "{report:?}");
        assert_eq!(report.levels, 0);
        assert_eq!(report.cut_len, 0.0);
    }

    #[test]
    fn wave17_skipped_bulk_level_starts_metal_shelf_entry_above_standing_stock() {
        let tool = three_mm_flat();
        // The tiny pit cannot take the cutter at -4. The single raised cell at
        // the centre is too small to trigger the -2 bulk pass, but lies under
        // the entry disc for the -3 shelf. The rest of the plate is already at -2.
        let map = HeightMap::from_fn(bounds(12.0), 0.25, |x, y| {
            if x > 5.75 && y > 5.75 { -4.0 } else { -3.0 }
        });
        let initial = HeightMap::from_fn(bounds(12.0), 0.25, |x, y| {
            if x == 0.125 && y == 0.125 { -1.5 } else { -2.0 }
        });
        let mut req = Rough3DRequest::new("skipped", &tool, Settings::default(), &map, -4.0);
        req.starting_stock = Some(&initial);
        req.axial_depth = Some(2.0);
        req.step_up_mm = Some(1.0);
        req.material = "aluminum_6061".into();
        let (op, report) = plan(&req).expect("safe shelf entry");
        assert_eq!(report.levels, 1, "{report:?}");
        assert_eq!(report.step_up_levels, 1);
        let approach = op.segments.iter().find(|s| s.is_cut()).unwrap().to();
        assert!((approach[2] + 1.5).abs() < ROUGH_EPS, "{approach:?}");
        let first_cut = op.segments.windows(2).find(|w| w[1].to()[2] < -1.5).unwrap();
        let a = P3::from_array(first_cut[0].to());
        let b = P3::from_array(first_cut[1].to());
        assert!(a.xy().dist(b.xy()) > 0.001, "vertical entry into metal: {a:?} -> {b:?}");
        req.entry = EntryMode::Plunge;
        assert!(plan(&req).is_err());
    }

    #[test]
    fn wave17_roughing_rejects_invalid_rest_grids_and_shelf_heights() {
        let tool = three_mm_flat();
        let map = dome(20.0, 6.0);
        let mut req = Rough3DRequest::new("rough", &tool, Settings::default(), &map, -4.0);
        for up in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            req.step_up_mm = Some(up);
            assert!(plan(&req).is_err());
        }
        req.step_up_mm = Some(0.5);
        req.residual_tolerance_mm = Some(-1.0);
        assert!(plan(&req).is_err());
        req.residual_tolerance_mm = None;
        let wrong = HeightMap::from_fn(bounds(21.0), 0.15, |_, _| 0.0);
        req.starting_stock = Some(&wrong);
        assert!(plan(&req).is_err());
    }

    #[test]
    fn wave17_stock_clips_roughing_to_the_uncleared_side() {
        let tool = three_mm_flat();
        let map = HeightMap::from_fn(bounds(24.0), 0.15, |_, _| -3.0);
        let initial = HeightMap::from_fn(bounds(24.0), 0.15, |x, _| if x < 4.0 { -2.95 } else { 0.0 });
        let mut req = Rough3DRequest::new("patch", &tool, Settings::default(), &map, -3.0);
        req.axial_depth = Some(1.0);
        req.starting_stock = Some(&initial);
        req.residual_tolerance_mm = Some(0.1);
        let (path, report) = plan(&req).expect("localized rest");
        assert_eq!(report.levels, 3);
        assert!(path.segments.iter().all(|seg| seg.to()[0] > 0.0));
        assert!((path.min_z() + 3.0).abs() < ROUGH_EPS);
    }

    #[test]
    fn wave18_residual_lanes_ascend_after_the_bulk_pass() {
        let tool = three_mm_flat();
        let map = HeightMap::from_fn(bounds(30.), 0.15, |x, y| (-7. + 0.025 * (x * x + y * y)).min(0.));
        let stock = map.sampled_like(|_| 0.);
        let mut req = Rough3DRequest::new("rest", &tool, Settings::default(), &map, map.extent().unwrap().1);
        req.axial_depth = Some(1.);
        req.step_up_mm = Some(0.5);
        req.starting_stock = Some(&stock);
        req.assembly = Some(&[(2., 12.), (8., 23.)]);
        let (op, report) = plan(&req).unwrap();
        assert!(report.step_up_levels > 1, "{report:?}");
        let floors: Vec<_> = op
            .segments
            .windows(2)
            .filter_map(|w| {
                let a = w[0].to();
                let b = w[1].to();
                (w[1].is_cut() && a[2] == b[2] && a[2] < 0.).then_some(b[2])
            })
            .collect();
        let start = floors.iter().position(|z| z.fract() != 0.).unwrap();
        assert!(start > 0);
        assert!(floors[start..].windows(2).all(|w| w[0] <= w[1]));
    }

    #[test]
    fn wave18_crest_includes_overlapping_edge_cells_in_both_axes() {
        let map = HeightMap::from_fn(bounds(8.), 0.2, |_, _| -3.);
        let tool = three_mm_flat();
        let req = Rough3DRequest::new("edge", &tool, Settings::default(), &map, -3.);
        let mut stock = WorkingStock::new(&req).unwrap();
        let nx = map.size().0;
        for (i, j) in [(12, 20), (30, 20), (21, 28), (21, 12)] {
            stock.tops.fill(-3.);
            stock.tops[j * nx + i] = 0.;
            assert_eq!(stock.crest(20, 22, 20, 1.52), 0.);
            assert_eq!(stock.crest(20, 22, 20, 1.4), -3.);
        }
    }
}
