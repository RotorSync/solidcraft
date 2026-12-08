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
//! # How a level is cleared
//!
//! [`crate::ops::adaptive::plan`] at the level's own `z`, with the axial pass measured from the
//! level above (`axial_depth = Some(z_above − z)`, which makes the pass exactly one axial cut),
//! the stock allowance as its `radial_stock` (the wall), and a [`Reach`] whose `surface` is the
//! level above — that is how a level knows the material it starts cutting at has already been
//! taken off. Levels are welded with a [`Segment::Rapid`] to the clearance plane between them;
//! never a feed at depth from one terrace to the next.
//!
//! The operation that comes back carries the roughing tool's own settings, with `stepdown` set to
//! the step that was really taken: the post's banner quotes the rack from `Operation::settings`,
//! and a settings block borrowed from another row would name a cutter this pass does not use.

use crate::direction::{DirectionPolicy, DirectionReport};
use crate::emit::Z_EPS;
use crate::entry::{EntryMode, DEFAULT_RAMP_ANGLE_DEG};
use crate::error::{Error, Result};
use crate::geom::P3;
use crate::model::{OpType, Operation, Segment};
use crate::ops::adaptive::{self, AdaptiveRequest};
use crate::ops::{finish_with, z_levels_from, Reach};
use crate::region::Region;
use crate::surface::HeightMap;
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
    /// beside, mm. A roughing pass runs across ground the level above has already opened, so this
    /// is open air by default (`INFINITY`): the shank cannot bear on a wall that is not there.
    pub clearance: f64,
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
            clearance: f64::INFINITY,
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
        if self.skipped_levels > 0 {
            said.push_str(&format!(
                "; {} level(s) were skipped because they would have cut nothing — the part covers the blank there",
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
    let Some((top, lowest)) = req.map.extent() else {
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
        None => adaptive::adaptive_axial_depth(tool, req.floor, settings.stepdown),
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

    for z in &levels {
        let z = *z;
        let region = level_region(req.map, z, req.stock_to_leave)?;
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
        let level = level_path(req, &region, above, z)?;
        if let Some(said) = &level.direction {
            direction.absorb(said);
        }
        splice(&mut segments, &mut at, &level.segments, settings.safe_z);
        planned += 1;
        deepest = deepest.min(z);
        above = z;
        let _ = top;
    }

    if planned == 0 {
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
        skipped_levels: skipped,
        cut_len: operation.feed_length(),
        unreachable_area: unreachable,
        deepest: if deepest.is_finite() { deepest } else { req.floor },
    };
    Ok((operation, report))
}

/// One level of the pass: an adaptive clear at `z`, from the level above it down.
///
/// Split out so a test can hold one level's path against its own `z`, which is the invariant the
/// merged operation must not lose: **no move of a level feeds below that level.**
fn level_path(req: &Rough3DRequest<'_>, region: &Region, above: f64, z: f64) -> Result<Operation> {
    // **Exactly one axial pass.** `adaptive` splits its own depth into passes of `axial_depth`, so
    // the number that makes it take this level in one cut is the level's whole depth from the
    // surface the pass starts at: with `axial = above − z` the planner would step from the stock's
    // own top again and cut this level in several bites of its own choosing. `reach.surface` is
    // still the level above — that is what tells the planner what material stands over this cut —
    // but the step is not left to it.
    let axial = (z - req.from).abs().max(1e-6);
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
    adaptive::plan(&asked)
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
    use crate::geom::{Bounds, P2};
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
        let want = adaptive::adaptive_axial_depth(&tool, -20.0, settings.stepdown);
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
}

