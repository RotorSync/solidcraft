//! **What a pass leaves standing, in millimetres.**
//!
//! `cam.verify` measures the finished stock against the part and is the last word on a program;
//! this is the same question asked **before anything is posted**, of one operation against the
//! region that operation claims. It exists because the only accounting the plan had was area —
//! `level_finish_row` compares leftover *mm²* against `LEVEL_SLIVER_MM2` — and area cannot tell a
//! witness ridge from a spire: a 0.004 mm² sliver standing a whole level proud scraps a face
//! exactly as surely as a 40 mm² one, and the operator holding the part sees a spire, not an area.
//!
//! # The arithmetic, and why a stepover alone is not the answer
//!
//! A pocket is planned as concentric offsets of the region at `tool_radius + stock + i·stepover`.
//! Ring `i` sweeps a disc of radius `r` along that curve, so a point at `w` mm from the region's
//! wall is covered when `w ≤ d_last + r` — and, because consecutive rings are spaced `s ≤ 0.95·2r`,
//! every ring's swept band overlaps the next. **For a flat-ended cutter, a stepover narrower than
//! the diameter therefore leaves no ridge at all**: the rings tile the region with overlapping
//! discs, and `tip.rise()` is identically 0. So a ridge between passes cannot be cured by "use 40 %
//! of the diameter" on a flat cutter, and demanding it would buy path length and no accuracy.
//!
//! Three things a cutter does leave, and this module separates them by measurement:
//!
//! * **[`Cause::BetweenPasses`]** — a gap with a pass on both sides, inside the region. For a
//!   ball-nose or a V-bit this is the cusp the stepover leaves, and its height is exactly
//!   `tip.rise(s/2)`; the plan can always take a narrower step until that is under tolerance. For
//!   a flat cutter it should be *impossible*, so finding one is a planner defect, not a number to
//!   tune.
//! * **[`Cause::Fillet`]** — an internal corner tighter than the cutter's radius. No pass, stepover
//!   or re-ordering takes it; the row must say so with the radius, the depth and the cutter.
//! * **[`Cause::Passage`]** — a hole or channel narrower than the cutter's diameter. Same: named,
//!   with its width and the tool that would fit.
//! * **[`Cause::BeyondReach`]** — material the operation's own path never comes near. Either the
//!   region handed to the row was clipped, or the row claimed area it cannot cut; both are the
//!   planner's to answer, and neither may pass silently.
//!
//! The unit of `stand_mm` is height above the row's own floor: an uncut cell still stands at the
//! surface it started at, so it stands the row's whole depth.
//!
//! Everything is measured at a cell no coarser than [`CELL_MAX_MM`], the same scale `cam.verify`
//! resolves a wall at — **and a row judged against the region it claims is judged at the plan's own
//! map cell**, the cell that claim was drawn at, because a place thinner than that cell is not
//! material the map can say is there. The finer reading is still taken and still reported
//! ([`audit_against_map`]), so the two pitches sit side by side instead of one replacing the other.

use cam_core::geom::P2;
use cam_core::model::{Operation, Segment};
use cam_core::region::Region;

use crate::cmd::cam_field::Tip;

/// The residual height a planned row promises, mm: the tallest material its own path may leave
/// standing above the floor it cuts to. Stated on every row and printed on the setup sheet, because
/// a tolerance nobody can read is not a promise.
pub const RESIDUAL_TOL_MM: f64 = 0.05;

/// Finest cell the audit reads a region at, mm. Below this the tessellation of the part and the
/// polygon of its face disagree more than the audit is asking about.
const CELL_MIN_MM: f64 = 0.05;

/// Coarsest cell, mm: a wall placed by a cell is the map's own resolution, and `cam.verify`'s
/// default field reads at 0.15.
const CELL_MAX_MM: f64 = 0.25;

/// Most cells one audit may hold. Past this the cell grows: a plan owes an answer on a 190 mm
/// blank, not an allocation failure.
const MAX_CELLS: usize = 660_000;

/// The corner a round cutter's own radius leaves in an internal corner, in units of `r²` — the
/// check's own `FILLET_AREA`.
const FILLET_AREA: f64 = 2.0;

/// How far past the cutter's edge a corner can be and still be that fillet, in units of `r` — the
/// check's own `FILLET_SHADOW`, `√2 − 1`.
const FILLET_SHADOW: f64 = std::f64::consts::SQRT_2 - 1.0;

/// Places reported per row, worst first.
const PLACES: usize = 8;

/// Why material inside a claimed region is still standing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// A pass on either side, and the cutter's own tip shape between them: the cusp a stepover
    /// leaves. Zero for a flat cutter, `tip.rise(s/2)` for a ball or a cone.
    BetweenPasses,
    /// An internal corner tighter than the cutter's radius. No path with this cutter takes it.
    Fillet,
    /// A channel or hole narrower than the cutter's diameter.
    Passage,
    /// The cut's edge and the region's edge disagree by less than the cell the audit reads at, so
    /// the material here is thinner than the map can resolve: a hair on the wall, not a column.
    /// Reported (it is real) and kept apart from the three above (it is not a column).
    Tangency,
    /// Material the row's own path never comes within a cutter radius of.
    BeyondReach,
}

impl Cause {
    pub fn as_str(self) -> &'static str {
        match self {
            Cause::BetweenPasses => "between_passes",
            Cause::Fillet => "fillet",
            Cause::Passage => "passage",
            Cause::Tangency => "tangency",
            Cause::BeyondReach => "beyond_reach",
        }
    }

    /// Whether a narrower stepover can take this, or only a different region, a different cutter,
    /// or the truth told in words.
    pub fn spacing_can_fix(self) -> bool {
        matches!(self, Cause::BetweenPasses)
    }

    /// Whether the operation could have avoided leaving this at all. A corner its own radius cannot
    /// enter and a passage narrower than the cutter are facts about the cut, not about the plan: the
    /// row owes the operator the sentence, not a different path.
    pub fn the_plan_is_at_fault(self) -> bool {
        matches!(self, Cause::BetweenPasses | Cause::BeyondReach)
    }
}

/// One place material is left standing, in the same terms `cam.verify` reports the finished stock.
#[derive(Clone, Debug, PartialEq)]
pub struct Place {
    pub cause: Cause,
    /// Where the place is worst, mm in the job's stock frame.
    pub at: [f64; 2],
    /// How much of the claimed region stands here, mm².
    pub mm2: f64,
    /// The tallest material here above the row's floor, mm.
    pub stand_mm: f64,
    /// The nearest a pass of this row comes to it, mm — `None` when no pass is within the audit's
    /// reach.
    pub nearest_mm: Option<f64>,
    /// The **furthest** any cell of this place stands from every pass, mm. This, not the nearest
    /// cell, is what decides whether the claim's own cell can see the place at all: a coarse cell is
    /// only left uncovered when its far corner is past its own half-diagonal beyond the swept edge.
    pub far_mm: f64,
    /// Across its narrow way, mm: the passage width for a [`Cause::Passage`], the corner's own
    /// extent for a [`Cause::Fillet`].
    pub width_mm: f64,
    /// What to do about it, in the operator's units.
    pub fix: String,
}

/// The whole answer for one operation.
#[derive(Clone, Debug, PartialEq)]
pub struct Audit {
    /// The area the operation claims, mm²: the region its path was planned over.
    pub claimed_mm2: f64,
    /// Of that, the area this row's own path sweeps with the cutter's radius, mm².
    pub covered_mm2: f64,
    /// The taller-than-nothing part of a covered area: the cusp a stepped-over ball or cone leaves,
    /// mm, worst anywhere.
    pub worst_cusp_mm: f64,
    /// The tallest standing material inside the claim that the row could have taken and did not,
    /// mm above the row's floor.
    pub worst_stand_mm: f64,
    /// The tallest standing material no path with this cutter takes — a corner tighter than its
    /// radius, or a passage narrower than its diameter — mm above the row's floor. Named with its
    /// width and the cutter that would take it, and not charged against the step's own promise.
    pub limitation_mm: f64,
    /// How much of the claim stands a hair wider than the map can resolve, mm²: material a cell or
    /// less across, which no cutter's path is placed more accurately than.
    pub tangency_mm2: f64,
    /// Where the worst place is, mm in the stock frame.
    pub at: [f64; 2],
    /// The cell the audit read at, mm.
    pub cell_mm: f64,
    /// The height this row promises, mm.
    pub tolerance_mm: f64,
    /// Every place, worst first, at most [`PLACES`].
    pub places: Vec<Place>,
    /// How many places there were, listed or not.
    pub places_found: usize,
    /// **The finer reading, kept beside the judged one.** The cell the fine audit used, mm.
    pub fine_cell_mm: f64,
    /// How many places the fine audit found, listed or not — the count at the other pitch.
    pub fine_places_found: usize,
    /// Whether the row would keep its claim when read at the fine cell rather than the map's.
    pub fine_keeps_claim: bool,
    /// Of the fine audit's places, how many the map's own cell resolves away: material thinner than
    /// the map can lay down, which is a mark on the part and not a column the map can find.
    pub subcell_places: usize,
    /// How much ground those places cover, mm².
    pub subcell_mm2: f64,
    /// The furthest any of them stands past the cutter's own edge, mm — the thickness of the worst
    /// whisker the map is too coarse to call.
    pub subcell_past_edge_mm: f64,
}

impl Audit {
    /// The claim this row keeps: nothing it could have cut is still standing above tolerance, and
    /// no cusp it could have narrowed is above it either. A corner tighter than the cutter's radius
    /// and a passage narrower than the cutter are named in [`Audit::limitations`], not charged here —
    /// they are the cutter's geometry and the row owes the operator the sentence.
    pub fn keeps_its_claim(&self) -> bool {
        let at_fault = self.places.iter().any(|p| p.cause.the_plan_is_at_fault());
        !at_fault
            && self.worst_stand_mm <= self.tolerance_mm + 1e-9
            && self.worst_cusp_mm <= self.tolerance_mm + 1e-9
    }

    /// The places no path with this cutter takes: what the row must say out loud.
    pub fn limitations(&self) -> impl Iterator<Item = &Place> {
        self.places.iter().filter(|p| matches!(p.cause, Cause::Fillet | Cause::Passage))
    }

    /// The tallest material, cusp or column, mm.
    pub fn worst_mm(&self) -> f64 {
        self.worst_stand_mm.max(self.worst_cusp_mm)
    }

    /// The first place a narrower stepover could take, if any.
    pub fn spacing_place(&self) -> Option<&Place> {
        self.places.iter().find(|p| p.cause.spacing_can_fix())
    }

    /// **The map's own residue, in words**: what the finer read saw and the claim's own cell cannot
    /// call. Printed wherever the plan or the sheet states the row's promise, because a one-cell
    /// whisker in softwood is still a mark on the part — it is simply not what "missed material"
    /// means at the resolution the claim was drawn at, and saying so is not the same as dropping it.
    pub fn whisker_clause(&self) -> String {
        if self.subcell_places == 0 || self.fine_cell_mm >= self.cell_mm * 0.99 {
            return String::new();
        }
        format!(
            " At the finer {fine:.2} mm read there are {n} more places totalling {mm2:.2} mm², none standing more than \
             {past:.3} mm past the cutter's own edge — thinner than the {cell:.2} mm cell this claim is drawn at, so a mark \
             on the part rather than a column the map can find.",
            fine = self.fine_cell_mm,
            n = self.subcell_places,
            mm2 = self.subcell_mm2,
            past = self.subcell_past_edge_mm,
            cell = self.cell_mm,
        )
    }

    /// What this row leaves, in one sentence with every number in it. Empty when the row keeps its
    /// claim and leaves nothing no path could take.
    pub fn words(&self, id: &str, diameter: f64) -> String {
        let limitations: Vec<&Place> = self.limitations().collect();
        let whiskers = self.whisker_clause();
        if self.keeps_its_claim() {
            return if limitations.is_empty() {
                whiskers
            } else {
                let p = limitations[0];
                let mut s = format!(
                    "`{id}` covers its {:.2} mm² claim; the {} is the Ø{diameter:.2} mm cutter's own limit — {}",
                    self.claimed_mm2,
                    match p.cause {
                        Cause::Passage => format!("passage {:.2} mm across", p.width_mm),
                        _ => format!("corner {:.2} mm across", p.width_mm),
                    },
                    p.fix
                );
                s.push_str(&whiskers);
                s
            };
        }
        let mut s = format!(
            "`{id}` covers {:.2} of the {:.2} mm² it claims; its own path leaves material up to {:.2} mm above that floor \
             (the row promises {:.2} mm)",
            self.covered_mm2,
            self.claimed_mm2,
            self.worst_mm(),
            self.tolerance_mm
        );
        if let Some(p) = self.places.first() {
            s.push_str(&format!(
                " — the worst place is {}: {}",
                match p.cause {
                    Cause::BetweenPasses => "between two passes".to_string(),
                    Cause::Fillet => format!("in an internal corner {:.2} mm across", p.width_mm),
                    Cause::Passage => format!("a passage {:.2} mm wide", p.width_mm),
                    Cause::Tangency => format!("a sliver {:.3} mm wide, under the {:.2} mm this is read at", p.width_mm, self.cell_mm),
                    Cause::BeyondReach => "beyond the reach of every pass".to_string(),
                },
                p.fix
            ));
        }
        s.push_str(&whiskers);
        s
    }
}

/// One sampling grid over a region's bounding box, at a cell the caller chose.
struct Grid {
    x0: f64,
    y0: f64,
    cell: f64,
    nx: usize,
    ny: usize,
}

impl Grid {
    #[allow(dead_code)]
    fn for_region(region: &Region, radius: f64) -> Option<Grid> {
        Self::at(region, radius, None)
    }

    /// The same grid with the cell **the caller asks for**: `Some(cell)` is the map's own reading,
    /// `None` the audit's own (half the cutter's radius, bounded). The cell is what the reading
    /// *means*: a place narrower than the cell is not a column the map can resolve, however tall
    /// it would be if it stood — so an audit judged against a plan's claim is read at the cell the
    /// claim itself was drawn at.
    fn at(region: &Region, radius: f64, asked: Option<f64>) -> Option<Grid> {
        let b = region.bounds()?;
        let pad = radius.max(CELL_MIN_MM);
        let bw = b.width() + 2.0 * pad;
        let bh = b.height() + 2.0 * pad;
        if !(bw.is_finite() && bh.is_finite()) || bw <= 0.0 || bh <= 0.0 {
            return None;
        }
        let mut cell = asked.unwrap_or_else(|| (radius / 2.0).clamp(CELL_MIN_MM, CELL_MAX_MM));
        if !cell.is_finite() || cell <= 0.0 {
            cell = (radius / 2.0).clamp(CELL_MIN_MM, CELL_MAX_MM);
        }
        while ((bw / cell).ceil() as usize) * ((bh / cell).ceil() as usize) > MAX_CELLS {
            cell *= 1.5;
        }
        let nx = ((bw / cell).ceil() as usize).max(1);
        let ny = ((bh / cell).ceil() as usize).max(1);
        Some(Grid { x0: b.min.x - pad, y0: b.min.y - pad, cell, nx, ny })
    }

    /// Whether walking both ways from `(i, j)` along one axis leaves the claimed region inside
    /// `steps` cells. A place that is enclosed this way runs between two walls of material the
    /// region does not include — the walls of a channel — rather than between two swept bands on
    /// continuous ground, which is the difference between a passage this cutter cannot enter and a
    /// strip a narrower step would have taken.
    fn exits_region(&self, inside: &[bool], i: usize, j: usize, along_x: bool, steps: f64) -> bool {
        let span = steps.ceil().max(1.0) as isize + 1;
        let mut exits = [false; 2];
        for (dir, slot) in [(1isize, 0usize), (-1, 1)] {
            for k in 1..=span {
                let (ni, nj) = if along_x {
                    (i as isize + dir * k, j as isize)
                } else {
                    (i as isize, j as isize + dir * k)
                };
                if ni < 0 || nj < 0 || ni >= self.nx as isize || nj >= self.ny as isize {
                    exits[slot] = true;
                    break;
                }
                if !inside[nj as usize * self.nx + ni as usize] {
                    exits[slot] = true;
                    break;
                }
            }
        }
        exits[0] && exits[1]
    }

    fn cx(&self, i: usize) -> f64 {
        self.x0 + (i as f64 + 0.5) * self.cell
    }

    fn cy(&self, j: usize) -> f64 {
        self.y0 + (j as f64 + 0.5) * self.cell
    }

    /// Which cells lie inside the region, by even-odd crossing of every row: a hole is a second
    /// crossing, so a region's own islands come out unmanned exactly as the planner reads them.
    fn membership(&self, region: &Region) -> Vec<bool> {
        let mut out = vec![false; self.nx * self.ny];
        for j in 0..self.ny {
            let y = self.cy(j);
            let mut xs: Vec<f64> = Vec::new();
            for poly in region.loops() {
                if poly.len() < 3 {
                    continue;
                }
                for k in 0..poly.len() {
                    let a = poly[k];
                    let b = poly[(k + 1) % poly.len()];
                    // Half-open crossing rule: a vertex is counted once, so a contour through a
                    // sample height does not double-count.
                    if (a.y <= y) != (b.y <= y) {
                        let t = (y - a.y) / (b.y - a.y);
                        xs.push(a.x + t * (b.x - a.x));
                    }
                }
            }
            if xs.len() < 2 {
                continue;
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            for pair in xs.chunks_exact(2) {
                let (xa, xb) = (pair[0], pair[1]);
                let i0 = (((xa - self.x0) / self.cell).floor()).max(0.0) as usize;
                let i1 = (((xb - self.x0) / self.cell).ceil()).max(0.0) as usize;
                for i in i0..i1.min(self.nx) {
                    out[j * self.nx + i] = true;
                }
            }
        }
        out
    }
}

/// The distance from every cell's centre to the nearest ply, capped at `cap`.
fn reach_field(grid: &Grid, plies: &[(P2, P2)], cap: f64) -> Vec<f64> {
    let mut reach = vec![f64::INFINITY; grid.nx * grid.ny];
    for (a, b) in plies {
        let lo_x = a.x.min(b.x) - cap;
        let hi_x = a.x.max(b.x) + cap;
        let lo_y = a.y.min(b.y) - cap;
        let hi_y = a.y.max(b.y) + cap;
        let i0 = (((lo_x - grid.x0) / grid.cell).floor()).max(0.0) as usize;
        let i1 = (((hi_x - grid.x0) / grid.cell).ceil()).max(0.0) as usize;
        let j0 = (((lo_y - grid.y0) / grid.cell).floor()).max(0.0) as usize;
        let j1 = (((hi_y - grid.y0) / grid.cell).ceil()).max(0.0) as usize;
        for j in j0..j1.min(grid.ny) {
            let y = grid.cy(j);
            for i in i0..i1.min(grid.nx) {
                let at = j * grid.nx + i;
                let d = seg_dist(P2::new(grid.cx(i), y), *a, *b);
                if d < reach[at] {
                    reach[at] = d;
                }
            }
        }
    }
    reach
}

/// **Distance from every cell's centre to the nearest cell of `mask`**, mm, by an eight-neighbour
/// chamfer. `None` when the mask is empty — no legal cutter position at all, which is a region
/// smaller than the tool rather than a question about the path.
fn distance_to_mask(grid: &Grid, mask: &[bool]) -> Option<Vec<f64>> {
    if !mask.iter().any(|&m| m) {
        return None;
    }
    let (nx, ny, cell, diag) = (grid.nx, grid.ny, grid.cell, grid.cell * std::f64::consts::SQRT_2);
    let mut d = vec![f64::INFINITY; nx * ny];
    for (at, &m) in mask.iter().enumerate() {
        if m {
            d[at] = 0.0;
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let at = j * nx + i;
            let mut best = d[at];
            if i > 0 {
                best = best.min(d[at - 1] + cell);
            }
            if j > 0 {
                best = best.min(d[at - nx] + cell);
                if i > 0 {
                    best = best.min(d[at - nx - 1] + diag);
                }
                if i + 1 < nx {
                    best = best.min(d[at - nx + 1] + diag);
                }
            }
            d[at] = best;
        }
    }
    for j in (0..ny).rev() {
        for i in (0..nx).rev() {
            let at = j * nx + i;
            let mut best = d[at];
            if i + 1 < nx {
                best = best.min(d[at + 1] + cell);
            }
            if j + 1 < ny {
                best = best.min(d[at + nx] + cell);
                if i + 1 < nx {
                    best = best.min(d[at + nx + 1] + diag);
                }
                if i > 0 {
                    best = best.min(d[at + nx - 1] + diag);
                }
            }
            d[at] = best;
        }
    }
    Some(d)
}

/// Half a cell's diagonal, mm: the distance from a cell's centre to its own corner, which is the
/// furthest a swept edge can fall from a centre and still have swept the whole cell across.
fn cell_half_diagonal(cell: f64) -> f64 {
    cell * std::f64::consts::FRAC_1_SQRT_2
}

/// Distance from `p` to the segment `a–b`, in XY.
fn seg_dist(p: P2, a: P2, b: P2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-18 {
        return p.dist(a);
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0);
    p.dist(P2::new(a.x + t * dx, a.y + t * dy))
}

/// The row's path in XY, as the plies it really cuts: every feed and arc, arcs tessellated at a
/// quarter cell so the measurement is of the arc the program posts, not of its chord.
fn cut_plies(op: &Operation, cell: f64) -> Vec<(P2, P2)> {
    let mut out = Vec::new();
    let mut prev: Option<P2> = None;
    for seg in &op.segments {
        let to = seg.to();
        let here = P2::new(to[0], to[1]);
        match seg {
            Segment::Rapid { .. } => {}
            Segment::Feed { .. } => {
                if let Some(from) = prev {
                    out.push((from, here));
                }
            }
            Segment::Arc { arc, .. } => {
                if let Some(from) = prev {
                    let c = P2::new(arc.center[0], arc.center[1]);
                    let r0 = from.dist(c);
                    let r1 = here.dist(c);
                    let angle0 = (from.y - c.y).atan2(from.x - c.x);
                    let angle1 = (here.y - c.y).atan2(here.x - c.x);
                    let (tau, mut sweep) = (std::f64::consts::TAU, angle1 - angle0);
                    if arc.clockwise && sweep > 0.0 {
                        sweep -= tau;
                    } else if !arc.clockwise && sweep < 0.0 {
                        sweep += tau;
                    }
                    // An arc whose ends disagree in radius is a tessellation artefact already; take
                    // the longer half as the nominal and never go round twice.
                    let r = r0.max(r1);
                    #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
                    let steps = ((sweep.abs() * r / (cell * 0.25)).ceil() as usize).clamp(1, 4096);
                    let mut last = from;
                    for k in 1..=steps {
                        #[allow(clippy::cast_precision_loss)]
                        let a = angle0 + sweep * (k as f64) / (steps as f64);
                        let p = P2::new(c.x + r * a.cos(), c.y + r * a.sin());
                        if k == steps {
                            out.push((last, here));
                        } else {
                            out.push((last, p));
                            last = p;
                        }
                    }
                }
            }
        }
        prev = Some(here);
    }
    out
}

/// **Measure what this operation leaves standing inside the region it claims.**
///
/// `floor` is the row's own depth below the top of the blank, mm (positive); `radius` its cutter's
/// radius; `tip` the shape of the cutter's end, so a ball-nose's cusp is the cusp it really leaves
/// and a flat cutter's is not invented. `None` when the region or the path carries no usable
/// geometry — an operation a plan could not measure owes no number here, and `cam.verify` still
/// judges the program.
pub fn audit(
    op: &Operation,
    region: &Region,
    tip: Tip,
    radius: f64,
    stepover: f64,
    floor: f64,
    tolerance: f64,
) -> Option<Audit> {
    audit_at(op, region, tip, radius, stepover, floor, tolerance, None, None)
}

/// **The same audit, judged at the cell the plan's own map drew the claim at**, and told what the
/// finer reading found.
///
/// This is a *unit alignment*, not a relaxation. A claim region comes out of the plan's `StockModel`,
/// which is drawn at [`crate::cmd::cam_stock::PLAN_CELL_MM`]; a place narrower than that cell is
/// material the claim itself cannot say is there or not, and failing a row for it reports the ruler
/// rather than the cut. So the row is judged at the map's cell — and the finer reading is still taken
/// and still reported: `subcell_places` counts what the finer cell saw and the map resolved away,
/// `subcell_mm2` how much ground that was, `subcell_past_edge_mm` the furthest any of it stood past
/// the cutter's own edge, and `fine_places_found` / `fine_keeps_claim` keep the finer verdict in the
/// record so the two pitches can be printed side by side rather than one replacing the other.
///
/// Nothing a coarse cell *hides* is invisible: an uncovered cell is a cell whose every point lies
/// outside every swept disc, so what a coarse audit still finds is material the map can resolve —
/// at least one cell across, at least `map_cell/√2` beyond the cutter's edge — and its height is the
/// row's whole depth. It is thin ground the map says is thin, not a column.
pub fn audit_against_map(
    op: &Operation,
    region: &Region,
    tip: Tip,
    radius: f64,
    stepover: f64,
    floor: f64,
    tolerance: f64,
    map_cell: f64,
) -> Option<Audit> {
    if !(map_cell.is_finite() && map_cell > 0.0) {
        return audit(op, region, tip, radius, stepover, floor, tolerance);
    }
    let fine_cell = (radius / 2.0).clamp(CELL_MIN_MM, CELL_MAX_MM);
    // A map finer than the audit's own reading changes nothing: the finer of the two is the reading.
    if map_cell <= fine_cell * 1.01 {
        return audit(op, region, tip, radius, stepover, floor, tolerance);
    }
    // What the finer cell found that the map's cell resolves away: material within the map's own
    // half-diagonal of the cutter's edge, which the map cannot place more finely. Aggregated on the
    // **fine** read — the coarse one has nothing there to aggregate — and carried onto the verdict.
    let subcell_reach = radius + map_cell * std::f64::consts::FRAC_1_SQRT_2;
    let fine = audit_at(op, region, tip, radius, stepover, floor, tolerance, Some(fine_cell), Some(subcell_reach));
    let mut judged = audit_at(op, region, tip, radius, stepover, floor, tolerance, Some(map_cell), None)?;
    if let Some(fine) = fine {
        judged.fine_cell_mm = fine.cell_mm;
        judged.fine_places_found = fine.places_found;
        judged.fine_keeps_claim = fine.keeps_its_claim();
        judged.subcell_places = fine.subcell_places;
        judged.subcell_mm2 = fine.subcell_mm2;
        judged.subcell_past_edge_mm = fine.subcell_past_edge_mm;
    }
    Some(judged)
}

/// One reading, at `asked` cell (`None` for the audit's own), aggregating the places the map cannot
/// resolve when `subcell_reach` is given.
#[allow(clippy::too_many_arguments)]
fn audit_at(
    op: &Operation,
    region: &Region,
    tip: Tip,
    radius: f64,
    stepover: f64,
    floor: f64,
    tolerance: f64,
    asked: Option<f64>,
    subcell_reach: Option<f64>,
) -> Option<Audit> {
    if region.is_empty() || radius <= 0.0 || op.segments.is_empty() {
        return None;
    }
    let grid = Grid::at(region, radius, asked)?;
    let inside = grid.membership(region);
    let plies = cut_plies(op, grid.cell);
    if plies.is_empty() {
        return None;
    }
    // How near the nearest pass each cell is, measured exactly to the ply it was cut on. Anything
    // past `reach_cap` is "no pass near here", which is what a claim has to answer for.
    let reach_cap = (radius * 3.0).max(2.0);
    let reach = reach_field(&grid, &plies, reach_cap);
    let cell_area = grid.cell * grid.cell;
    // **Whether a pass could legally be placed over a place at all**, which is the one fact that
    // separates the plan's slack from the cutter's limit. A pocket's pass keeps the whole disc inside
    // the region, so the legal centres are the region eroded by the radius; material further than a
    // radius (plus a cell of reading slack) from every such centre cannot be swept by *any* path with
    // this cutter, however it is stepped or ordered. Everything nearer is the plan's to cut.
    let eroded = region.inflate(-radius);
    let legal = if eroded.is_empty() {
        None
    } else {
        let mask = grid.membership(&eroded);
        distance_to_mask(&grid, &mask)
    };
    // **Half a cell of allowance on the cutter's own reach, taken on the diagonal.** A cell is a
    // square `cell` across and its reading is the distance from its centre; the corner of a cell that
    // just meets a swept band is `cell/√2` further from the pass than its centre, so a band whose edge
    // runs anywhere near cell centres otherwise reads as a hairline of untouched ground a whole level
    // deep — the map's own quantisation dressed up as material. A ridge the map can resolve is at
    // least a cell wide and stands further from every pass than this, which is why the allowance is
    // the cell's half-diagonal and not two cells: it credits geometry the disc really swept, and hides
    // nothing wider than the map can see.
    let swept = radius + cell_half_diagonal(grid.cell);
    let mut claimed_cells = 0usize;
    let mut covered_cells = 0usize;
    // **The cusp between adjacent passes**, mm: what the tip shape leaves on the midline between
    // two rings one stepover apart, `tip.rise(stepover/2)`. Analytic and independent of the map,
    // because the map's cell is coarser than the scallop it would be measuring; the places below
    // carry the material the map *can* resolve.
    let worst_cusp = tip.rise(stepover.max(0.0) / 2.0);
    let mut uncovered: Vec<usize> = Vec::new();
    for at in 0..grid.nx * grid.ny {
        if !inside[at] {
            continue;
        }
        claimed_cells += 1;
        if reach[at] <= swept {
            covered_cells += 1;
        } else {
            uncovered.push(at);
        }
    }
    if claimed_cells == 0 {
        return None;
    }
    // Places: the uncovered cells, joined four-wise.
    let mut label = vec![usize::MAX; grid.nx * grid.ny];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for &seed in &uncovered {
        if label[seed] != usize::MAX {
            continue;
        }
        let id = comps.len();
        let mut stack = vec![seed];
        let mut cells = Vec::new();
        label[seed] = id;
        while let Some(at) = stack.pop() {
            cells.push(at);
            let (i, j) = (at % grid.nx, at / grid.nx);
            if i > 0 && inside[at - 1] && reach[at - 1] > swept && label[at - 1] == usize::MAX {
                label[at - 1] = id;
                stack.push(at - 1);
            }
            if i + 1 < grid.nx && inside[at + 1] && reach[at + 1] > swept && label[at + 1] == usize::MAX {
                label[at + 1] = id;
                stack.push(at + 1);
            }
            if j > 0 && inside[at - grid.nx] && reach[at - grid.nx] > swept && label[at - grid.nx] == usize::MAX {
                label[at - grid.nx] = id;
                stack.push(at - grid.nx);
            }
            if j + 1 < grid.ny && inside[at + grid.nx] && reach[at + grid.nx] > swept && label[at + grid.nx] == usize::MAX {
                label[at + grid.nx] = id;
                stack.push(at + grid.nx);
            }
        }
        comps.push(cells);
    }
    let mut places: Vec<Place> = comps
        .into_iter()
        .map(|cells| {
            // The worst cell: the one nearest a pass, because that is where a remedy belongs.
            let mut best = cells[0];
            for &at in &cells {
                if reach[at] < reach[best] {
                    best = at;
                }
            }
            let (bi, bj) = (best % grid.nx, best / grid.nx);
            let at = [grid.cx(bi), grid.cy(bj)];
            // Width across its narrow way, read along both axes and kept at the widest: a corner is
            // a place whose extent is its radius, a channel is one that runs.
            let run_along = |along_x: bool| -> f64 {
                let mut n = 1usize;
                for dir in [1isize, -1] {
                    let mut i = bi as isize;
                    let mut j = bj as isize;
                    loop {
                        if along_x {
                            i += dir;
                        } else {
                            j += dir;
                        }
                        if i < 0 || j < 0 || i >= grid.nx as isize || j >= grid.ny as isize {
                            break;
                        }
                        let at = j as usize * grid.nx + i as usize;
                        if !inside[at] || reach[at] <= swept {
                            break;
                        }
                        n += 1;
                    }
                }
                n as f64 * grid.cell
            };
            let run_x = run_along(true);
            let run_y = run_along(false);
            let (width, long) = if run_x >= run_y { (run_y.min(run_x), run_x) } else { (run_x, run_y) };
            let area = cells.len() as f64 * cell_area;
            let nearest = reach[best];
            let nearest_mm = (nearest.is_finite() && nearest < reach_cap).then_some(nearest);
            // **Material no path could be placed more finely than.** A place one or two cells across
            // whose nearest cell already lies within a cell of the swept envelope is the edge of a
            // band the disc *did* sweep, read at the map's own cell — the corner of a cell that
            // fell just outside the envelope. Calling that a column a level deep would be reporting
            // the ruler rather than the cut, and it is why this arm is checked before the shapes
            // below: nothing here is a shape at all, it is the boundary of one.
            // A corridor runs: its long way is several times its narrow way. A corner does not — it
            // is a place whose two extents are comparable and whose material no disc of this radius
            // reaches into.
            let corridor = long >= 2.5 * width.max(1e-9);
            // **A ribbon one cell wide is the edge of a swept band, not a column.** A cell is read at
            // its centre; where a swept edge crosses a cell, the cell's centre can sit up to the
            // half-diagonal beyond the disc and the cell reads as untouched although the disc passed
            // over most of it. Such a place is never wider than a cell and a half, whatever its
            // length: the
            // *length* of a contact ribbon is the length of the wall, and requiring it to be short
            // would report the outline of every face as standing material. A strip more than a cell
            // and a half across is ground the disc could have reached and did not, and falls through
            // to the shape tests below.
            let at_resolution = width <= 1.5 * grid.cell
                && nearest_mm.is_some_and(|n| n <= swept + grid.cell);
            // **A passage is bounded by the part, not by the passes.** This is the distinction the
            // final check draws and a bare `corridor && width < 2r` does not: a strip standing
            // *between two swept bands* is ground a pass could be laid along — the plan's own slack —
            // while a channel narrower than the cutter runs between walls of material the region does
            // not include, which is why no pass of this cutter can enter it. Reading the region's own
            // occupancy across the place's narrow way tells them apart without asking the design.
            let across = if run_x <= run_y {
                grid.exits_region(&inside, bi, bj, true, width / grid.cell)
            } else {
                grid.exits_region(&inside, bi, bj, false, width / grid.cell)
            };
            // **`reach` is distance past the cutter's edge, exactly as the final check reads it** —
            // and it is the *far* side of the place that decides: a corner is material the cutter's
            // disc came no closer to than its own radius plus the shadow, so the test is whether
            // every cell of the place lies inside `r + (√2 − 1)·r`. Taken at the nearest cell every
            // strip between two passes would qualify on its rim, because the rim *is* the swept
            // edge — which is how a skipped pass would be sold as the cutter's limit.
            let far = cells.iter().map(|&at| reach[at]).fold(0.0_f64, f64::max);
            // A twentieth of a cell of slack on the shadow: the place's far corner is read at the
            // cell's centre, and a corner sitting exactly on `r(√2 − 1)` must not be reclassified by
            // the map's own rounding.
            let inside_shadow = far - radius <= FILLET_SHADOW * radius + grid.cell * 0.05;
            // **Can any pass reach it at all?** The place is the cutter's own limit only when no
            // position in which its disc sits inside the region comes within a radius of it. That is
            // measured — the distance from the place to the eroded region, eroded by the same radius
            // the pass keeps — rather than inferred from how the place looks, so a skipped pass on
            // open ground can never be filed as a corner.
            //
            // **This reads the near side deliberately, and the far side is not a substitute.** Trying
            // the far cell here (as the corner's shadow does) files *wide* ground as a passage on any
            // claim whose own eroded region is thin: the legal centres then sit far from the place
            // for reasons that have nothing to do with the cutter — measured on `two_lanes`, 7.60 mm
            // across under a Ø3.80 cutter came back as "a passage Ø7.60 cannot fit" — which would
            // excuse the very skipped pass this arm exists to catch.
            let unreachable = legal.as_ref().is_some_and(|d| {
                cells.iter().map(|&at| d[at]).fold(f64::INFINITY, f64::min) > radius + grid.cell * std::f64::consts::FRAC_1_SQRT_2
            });
            // **Unreachable first, because it is a fact and not a reading.** A place no legal disc
            // can touch is the cutter's own limit at any pitch; calling it a sliver because it is
            // narrower than the coarse cell would hide the one thing the row owes the operator — the
            // width, the depth and the cutter that would take it.
            let cause = if unreachable {
                // A channel narrower than the cutter reads as a passage; anything else narrower than
                // it is the corner its radius leaves. Either way it is named with its width and the
                // cutter that would enter it, and it is not charged against the row's step.
                if corridor { Cause::Passage } else { Cause::Fillet }
            } else if at_resolution {
                Cause::Tangency
            } else if area <= FILLET_AREA * radius * radius && inside_shadow {
                // A corner: a place no disc of this radius reaches into, small enough to be the
                // radius's own shadow rather than a strip of ground, and near enough the swept edge
                // that the cutter's own round nose is what left it. All three, exactly as the final
                // check asks (`cam_verify`'s fillet rule) — an area small enough on its own would
                // excuse a skipped pass halfway across a lobe.
                Cause::Fillet
            } else if corridor && width < 2.0 * radius && across {
                Cause::Passage
            } else if nearest_mm.is_some() {
                Cause::BetweenPasses
            } else {
                Cause::BeyondReach
            };
            let fix = match cause {
                Cause::Fillet => format!(
                    "the corner is {width:.2} mm across and a Ø{:.2} mm cutter cannot enter a radius under {:.2} mm — cut it with a cutter of Ø{:.2} mm or less, or give the design a corner radius this cutter reaches",
                    radius * 2.0,
                    radius,
                    width.min(radius * 2.0)
                ),
                Cause::Passage => format!(
                    "the passage is {width:.2} mm across and {floor:.2} mm deep, and the cutter is Ø{:.2} mm — nothing of that diameter fits it, so no step, order or second row with this cutter takes the material down: mount a cutter of Ø{width:.2} mm or less and this becomes a cut, or widen the passage in the design",
                    radius * 2.0
                ),
                Cause::BetweenPasses => format!(
                    "the nearest pass runs {:.2} mm from it, inside the cutter's own {:.2} mm reach — close the step between passes over this region",
                    nearest_mm.unwrap_or(0.0),
                    radius
                ),
                Cause::Tangency => format!(
                    "a sliver {width:.3} mm wide stands along the edge of the cut, under the {:.2} mm cell this is read at — no path can be placed more finely than the map that carries it",
                    grid.cell
                ),
                Cause::BeyondReach => format!(
                    "no pass of this row comes within {:.2} mm of it — the region this row claims is wider than the path it cuts",
                    nearest.min(reach_cap)
                ),
            };
            Place { cause, at, mm2: area, stand_mm: floor, nearest_mm, far_mm: far, width_mm: width, fix }
        })
        .collect();
    // Worst first by what the operator has to act on: the plan's own slack, then the cutter's
    // limits, then the map's own resolution.
    let rank = |c: Cause| match c {
        Cause::BetweenPasses | Cause::BeyondReach => 0u8,
        Cause::Passage | Cause::Fillet => 1,
        Cause::Tangency => 2,
    };
    places.sort_by(|a, b| {
        rank(a.cause)
            .cmp(&rank(b.cause))
            .then(b.stand_mm.total_cmp(&a.stand_mm))
            .then(b.mm2.total_cmp(&a.mm2))
    });
    let places_found = places.len();
    // **What the map's own cell cannot call.** Aggregated before the list is cut to [`PLACES`],
    // because the question is about every place the finer cell found, not the worst eight: those
    // whose nearest pass stands within the map's half-diagonal of the cutter's edge are material
    // the map is too coarse to place — read at its centre, the cell that caught them straddles the
    // swept band, and the row's own path did cut over most of it.
    let (subcell_places, subcell_mm2, subcell_past_edge) = match subcell_reach {
        Some(limit) => {
            let mut n = 0usize;
            let mut mm2 = 0.0_f64;
            let mut past = 0.0_f64;
            for p in &places {
                // A place the map's cell dissolves entirely: every cell of it within the map's own
                // half-diagonal of the swept edge, so a read at the map's pitch finds no cell of it
                // uncovered. A wide strip's *nearest* cell is on the swept rim too, which is why the
                // test is the furthest cell and not the nearest.
                if p.far_mm <= limit {
                    n += 1;
                    mm2 += p.mm2;
                    if let Some(near) = p.nearest_mm {
                        past = past.max(near - radius);
                    }
                }
            }
            (n, mm2, past)
        }
        None => (0, 0.0, 0.0),
    };
    let tangency_mm2 = places.iter().filter(|p| p.cause == Cause::Tangency).map(|p| p.mm2).sum();
    places.truncate(PLACES);
    // **Two highs, because they are two different facts.** `worst_stand_mm` is the tallest material
    // this row's own *step* left standing — the number a wider-than-the-cutter pass is judged by, and
    // the one [`Audit::keeps_its_claim`] compares to the tolerance. The corner a round cutter cannot
    // square and the passage it cannot enter are the cutter's geometry, not the step's, and the row
    // owes the operator their width and depth as a named limitation rather than being failed for
    // cutting with the tool it was given.
    let worst_stand = places
        .iter()
        .filter(|p| p.cause.the_plan_is_at_fault())
        .map(|p| p.stand_mm)
        .fold(0.0_f64, f64::max);
    let limitation_stand = places
        .iter()
        .filter(|p| matches!(p.cause, Cause::Fillet | Cause::Passage))
        .map(|p| p.stand_mm)
        .fold(0.0_f64, f64::max);
    let mut out = Audit {
        claimed_mm2: claimed_cells as f64 * cell_area,
        covered_mm2: covered_cells as f64 * cell_area,
        worst_cusp_mm: worst_cusp,
        worst_stand_mm: worst_stand,
        limitation_mm: limitation_stand,
        tangency_mm2,
        at: places.first().map_or([0.0, 0.0], |p| p.at),
        cell_mm: grid.cell,
        tolerance_mm: tolerance,
        places,
        places_found,
        fine_cell_mm: grid.cell,
        fine_places_found: places_found,
        fine_keeps_claim: false,
        subcell_places,
        subcell_mm2,
        subcell_past_edge_mm: subcell_past_edge,
    };
    // The same verdict this reading gives, so a single-pitch audit answers both questions the same
    // way: there is no finer pitch to compare it to.
    out.fine_keeps_claim = out.keeps_its_claim();
    Some(out)
}

/// **The widest stepover whose cusp stays under `tolerance`, mm.**
///
/// A flat cutter leaves no cusp at all, so any step up to its own diameter keeps the promise and the
/// cutter's own number is returned untouched — narrowing it would buy path length and no accuracy,
/// which is the mistake "always step over at 40 % of the diameter" makes. A ball-nose or a cone
/// leaves `tip.rise(s/2)` between its passes, and that is invertible: the step that keeps the promise
/// is `2·√(r² − (r − tolerance)²)` for a ball, and `2·(r − tip) · tan(α/2)`-shaped for a cone, both
/// read through the tip's own [`Tip::rise`] so there is one geometry and one answer.
pub fn stepover_for_tolerance(tip: &Tip, radius: f64, tolerance: f64) -> f64 {
    let widest = (radius * 2.0 * 0.95).max(0.05);
    if tip.is_flat() || tolerance <= 0.0 {
        return widest;
    }
    // Bisect on the cusp height, which is monotone in the step: cheap, and it reads the same
    // `Tip::rise` the verifier reads, so no second formula can drift from it.
    let (mut lo, mut hi) = (0.05_f64, widest);
    if tip.rise(hi / 2.0) <= tolerance {
        return hi;
    }
    for _ in 0..40 {
        let mid = f64::midpoint(lo, hi);
        if tip.rise(mid / 2.0) <= tolerance {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_core::model::{ArcSpec, Segment};
    use cam_core::tool::{Settings, Tool, ToolType};

    fn flat(diameter: f64) -> Tool {
        Tool::new("flat", ToolType::Flat, diameter)
    }

    fn ball(diameter: f64) -> Tool {
        Tool::new("ball", ToolType::Ball, diameter)
    }

    fn square(side: f64) -> Region {
        Region::rect(cam_core::geom::Bounds::new(
            P2::new(-side / 2.0, -side / 2.0),
            P2::new(side / 2.0, side / 2.0),
        ))
    }

    /// Concentric rings round a square, as `ops::pocket` plans them: ring `i` at
    /// `radius + i·stepover`, every ring a closed pass at the floor.
    fn ring_path(region: &Region, radius: f64, stepover: f64, depth: f64) -> Operation {
        ring_path_inner(region, radius, stepover, stepover, depth)
    }

    /// Concentric closed rings at `radius + i·pitch`, each a pass at the floor — with a pitch that
    /// can be wider than the step the audit is *told*, which is exactly what a skipped pass looks
    /// like to the material: the program says it stepped over `stepover`, and what it cut skipped one.
    fn ring_path_inner(region: &Region, radius: f64, pitch: f64, _stepover: f64, depth: f64) -> Operation {
        let mut segments: Vec<Segment> = Vec::new();
        let z = -depth;
        let mut d = radius;
        let room = region
            .bounds()
            .map_or(0.0, |b| b.width().max(b.height()));
        let mut last: Option<P2> = None;
        while d <= room {
            let ring = region.inflate(-d);
            if ring.is_empty() {
                break;
            }
            for loop_pts in ring.loops() {
                if loop_pts.len() < 3 {
                    continue;
                }
                let mut closed = loop_pts.clone();
                closed.push(loop_pts[0]);
                match last {
                    Some(p) => segments.push(Segment::Rapid { to: [p.x, p.y, z] }),
                    None => {}
                }
                segments.push(Segment::Rapid { to: [closed[0].x, closed[0].y, z] });
                for w in closed.windows(2) {
                    segments.push(Segment::Feed { to: [w[1].x, w[1].y, z], feed: 800.0, air_reentry: false });
                }
                last = Some(closed[closed.len() - 1]);
            }
            d += pitch;
        }
        Operation {
            id: "ring".to_string(),
            kind: cam_core::model::OpType::Pocket,
            tool: "t".to_string(),
            settings: Settings::default(),
            segments,
            direction: None,
            entries: Vec::new(),
        }
    }

    /// **A flat cutter leaves no ridge between passes.** Its disc sweeps the whole band between two
    /// rings, so widening the stepover to a quarter of the diameter (here ¾ of it) changes nothing
    /// in height: the audit says 0.00 mm, not "40 % of the diameter would be safer". The only
    /// material a flat cutter cannot take is the corner its radius leaves, and that is named with
    /// the cutter.
    #[test]
    fn a_flat_cutter_leaves_no_ridge_between_passes_however_wide_the_step_is() {
        let region = square(30.0);
        let tool = flat(3.0);
        let radius = tool.radius();
        for step in [0.4 * radius, radius * 0.947, radius * 1.893] {
            let op = ring_path(&region, radius, step, 1.0);
            let a = audit(&op, &region, Tip::of(&tool), radius, step, 1.0, RESIDUAL_TOL_MM).expect("an audit");
            assert_eq!(
                a.worst_cusp_mm, 0.0,
                "a flat tip has no cusp at a {step:.3} mm step: {:#?}",
                a.places
            );
            assert!(
                !a.places.iter().any(|p| p.cause == Cause::BetweenPasses),
                "a flat cutter cannot leave material between two passes: {:#?}",
                a.places
            );
            // What it does leave: the four corners its own radius cannot enter, each under a
            // couple of cells of ground and each naming the cutter that would take it.
            for p in &a.places {
                assert!(
                    matches!(p.cause, Cause::Fillet | Cause::Tangency),
                    "step {step:.3} mm: {:?} ({:.3} mm² at {:.2} mm wide)",
                    p.cause,
                    p.mm2,
                    p.width_mm
                );
            }
            assert!(a.claimed_mm2 > 880.0 && a.claimed_mm2 < 910.0, "claimed {:.1} mm²", a.claimed_mm2);
        }
    }

    /// **A ball-nose stepped over coarsely leaves a real cusp**, its height is the arithmetic's own
    /// `r − √(r² − (s/2)²)`, and the audit reports it in millimetres so a plan can tighten the step
    /// until it is under the tolerance it promises.
    #[test]
    fn a_ball_nose_reports_the_cusp_its_stepover_leaves() {
        let region = square(30.0);
        let tool = ball(6.0);
        let radius = tool.radius();
        let stepover = 4.0;
        let op = ring_path(&region, radius, stepover, 1.0);
        let a = audit(&op, &region, Tip::of(&tool), radius, stepover, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        let want = radius - (radius * radius - (stepover / 2.0) * (stepover / 2.0)).sqrt();
        assert!(
            (a.worst_cusp_mm - want).abs() < 0.02,
            "cusp {:.4} mm, arithmetic {want:.4} mm",
            a.worst_cusp_mm
        );
        assert!(!a.keeps_its_claim(), "a {want:.2} mm cusp is over the {RESIDUAL_TOL_MM:.2} mm promise");

        // The step the same row would need to keep that promise, and the audit agreeing.
        let tight = super::stepover_for_tolerance(&Tip::of(&tool), radius, RESIDUAL_TOL_MM);
        let op = ring_path(&region, radius, tight, 1.0);
        let a = audit(&op, &region, Tip::of(&tool), radius, tight, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        assert!(
            a.worst_cusp_mm <= RESIDUAL_TOL_MM + 0.002,
            "a {tight:.3} mm step leaves {:.4} mm",
            a.worst_cusp_mm
        );
    }

    /// A passage narrower than the cutter is a **named limit, not a step defect**: no path with the
    /// mounted mill enters it, so the row owes the operator the width, the depth and the cutter that
    /// would take it instead of being failed for cutting with the tool it was given.
    #[test]
    fn a_passage_narrower_than_the_cutter_is_named_with_its_width() {
        // The claim is a square *plus* a 2 mm channel opening off its left edge; the rings are cut
        // over the square only, which is what a cutter too wide for the channel can do in it.
        let blade = flat(3.0);
        let radius = blade.radius();
        let stem = Region::rect(cam_core::geom::Bounds::new(
            P2::new(-26.0, -1.0),
            P2::new(-20.0, 1.0),
        ));
        let claim = square(40.0).union(&stem).expect("a union");
        let op = ring_path(&square(40.0), radius, 1.5, 1.0);
        let a = audit(&op, &claim, Tip::of(&blade), radius, 1.5, 1.0, RESIDUAL_TOL_MM)
            .expect("an audit");
        let blind = a
            .places
            .iter()
            .find(|p| p.cause == Cause::Passage || p.cause == Cause::Fillet || p.cause == Cause::BeyondReach)
            .unwrap_or_else(|| panic!("no blind place in {:#?}", a.places));
        assert!(
            blind.width_mm < 2.0 * radius,
            "the blind place is narrower than the cutter: {:.2} mm",
            blind.width_mm
        );
        assert!(blind.stand_mm >= 1.0 - 1e-9, "it stands the whole level: {:.2} mm", blind.stand_mm);
        assert!(blind.fix.contains("mm"), "{}", blind.fix);
        assert!(!a.keeps_its_claim() || a.limitations().count() > 0, "{:#?}", a.places);
        let words = a.words("plan-9-pocket", 3.0);
        assert!(words.contains("plan-9-pocket") && words.contains("mm"), "{words}");
    }

    /// A corner tighter than the cutter's radius is a fillet: real material, no path with this
    /// cutter takes it, and the audit must say which cutter would.
    #[test]
    fn a_corner_tighter_than_the_radius_is_reported_as_a_fillet_with_the_cutter_named() {
        let region = square(30.0);
        let notch = Region::rect(cam_core::geom::Bounds::new(P2::new(15.0, 15.0), P2::new(40.0, 40.0)));
        let region = region.difference(&notch).expect("a subtraction");
        let tool = flat(3.175);
        let radius = tool.radius();
        let op = ring_path(&region, radius, 0.9575, 1.0);
        let a = audit(&op, &region, Tip::of(&tool), radius, 0.9575, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        let fillet = a
            .places
            .iter()
            .find(|p| p.cause == Cause::Fillet)
            .unwrap_or_else(|| panic!("no fillet place in {:#?}", a.places));
        assert!(fillet.mm2 < 2.0 * radius * radius, "{:.3} mm² is the corner", fillet.mm2);
        assert!(
            fillet.fix.contains("Ø3.17") && fillet.fix.contains("cannot enter"),
            "the fix names the cutter: {}",
            fillet.fix
        );
        assert!(fillet.stand_mm >= 0.999, "the corner stands the whole level: {:.2} mm", fillet.stand_mm);
    }

    /// **Unreachable ground is the cutter's limit only when no legal disc can touch it.** The slot
    /// here is two thirds of the cutter's diameter across and reaches out of the body of the pocket.
    /// No pass with this cutter can stand in it — a disc that fitted would reach outside the region —
    /// so the row must keep its claim and name the slot with its width, its depth and the cutter that
    /// would take it, exactly as it names a corner. A slot the cutter *can* enter, with a pass
    /// missing, stays the plan's slack and fails (the tests above pin that side).
    #[test]
    fn a_slot_narrower_than_the_cutter_is_named_rather_than_left_standing() {
        let body = square(30.0);
        let slot = Region::rect(cam_core::geom::Bounds::new(P2::new(15.0, -1.0), P2::new(24.0, 1.0)));
        let region = body.union(&slot).expect("a union");
        let tool = flat(3.175);
        let radius = tool.radius();
        let op = ring_path(&region, radius, 0.9555, 1.0);
        let a = audit(&op, &region, Tip::of(&tool), radius, 0.9555, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        let named = a
            .limitations()
            .find(|p| p.cause == Cause::Passage)
            .unwrap_or_else(|| panic!("the slot is the cutter's limit, named: {:#?}", a.places));
        assert!(named.width_mm < 2.0 * radius, "it is narrower than the cutter: {:.2} mm", named.width_mm);
        assert!(named.stand_mm >= 0.999, "and it stands the level's depth: {:.2} mm", named.stand_mm);
        assert!(named.fix.contains("Ø") && named.fix.contains("mm across"), "{}", named.fix);
        assert!(a.keeps_its_claim(), "no path with this cutter takes it, so the step is not at fault: {:#?}", a.places);
    }

    /// An arc is measured as the arc, not as the chord between its ends.
    #[test]
    fn arcs_are_measured_as_arcs() {
        let radius = 10.0;
        let segments = vec![
            Segment::Rapid { to: [radius, 0.0, 1.0] },
            Segment::Feed { to: [radius, 0.0, -1.0], feed: 300.0, air_reentry: false },
            Segment::Arc {
                to: [-radius, 0.0, -1.0],
                arc: ArcSpec::new([0.0, 0.0], false),
                feed: None,
            },
        ];
        let op = Operation {
            id: "circle".to_string(),
            kind: cam_core::model::OpType::Pocket,
            tool: "t".to_string(),
            settings: Settings::default(),
            segments,
            direction: None,
            entries: Vec::new(),
        };
        let region = Region::new(vec![vec![
            P2::new(0.0, 20.0),
            P2::new(20.0, 0.0),
            P2::new(0.0, -20.0),
            P2::new(-20.0, 0.0),
        ]]);
        let tool = flat(3.0);
        let a = audit(&op, &region, Tip::of(&tool), tool.radius(), 1.434, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        // The ring's swept band round the semi-circle is half of π·((10+1.5)² − (10−1.5)²) ≈ 94 mm²;
        // a chord-only measurement (one straight move from (10,0) to (−10,0)) would cover the band's
        // thin middle, a third of that.
        assert!(a.covered_mm2 > 80.0, "the arc's own sweep is measured: {:.1} mm²", a.covered_mm2);
        assert!(a.covered_mm2 < 300.0, "no double counting: {:.1} mm²", a.covered_mm2);
    }

    /// **A skipped pass is the defect this audit exists for.** The program states a step the cutter
    /// can honour and the path leaves every second ring out: the ridge that survives stands the
    /// level's whole depth between two passes a pitch apart, and the audit must fail the row, name
    /// the cause as the plan's own slack, and put the width and the step in the sentence.
    #[test]
    fn a_skipped_pass_leaves_a_ridge_the_row_is_failed_for() {
        let region = square(30.0);
        let tool = flat(3.175);
        let radius = tool.radius();
        let step = 1.517;
        // Wider than the diameter it claims to step by: two rings in every three are missing.
        let op = ring_path_inner(&region, radius, 3.0 * step, step, 1.0);
        let a = audit(&op, &region, Tip::of(&tool), radius, step, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        assert!(!a.keeps_its_claim(), "material a whole level deep is not a kept claim: {:#?}", a.places);
        let ridge = a
            .places
            .iter()
            .find(|p| p.cause.spacing_can_fix())
            .unwrap_or_else(|| panic!("the cause is the plan's own slack: {:#?}", a.places));
        assert_eq!(ridge.cause, Cause::BetweenPasses, "{ridge:?}");
        assert!(ridge.stand_mm >= 0.995, "the ridge stands the full level: {:.2} mm", ridge.stand_mm);
        assert!(ridge.mm2 > 30.0, "and it is ground, not a sliver: {:.1} mm²", ridge.mm2);
        assert!(a.worst_stand_mm >= 0.995, "the row's own reading: {:.2} mm", a.worst_stand_mm);
        let words = a.words("plan-7-pocket", 3.175);
        assert!(words.contains("between passes") || words.contains("step between passes"), "{words}");
        assert!(words.contains("plan-7-pocket") && words.contains("promises"), "{words}");
    }

    /// **A skipped pass is not excused by being small.** An uncovered remnant can be smaller than
    /// `2r²` — the area a corner's own shadow can be — and still be ground the plan left: the test
    /// is the conjunction the final check uses, `area ≤ 2r²` **and** the pass's edge within
    /// `(√2 − 1)·r` of it. Here two passes run 5.0 mm apart with a 3.175 mm cutter, so the strip
    /// between them is about 4.0 mm² (under the corner's own area for that mill) but its nearest
    /// pass is 0.91 mm past the cutter's edge, well outside the fillet's shadow. Area alone would
    /// stamp it "the cutter's limit" and keep the row's claim; the row must fail, and the cause must
    /// be the plan's own spacing.
    #[test]
    fn a_small_remnant_far_from_every_pass_is_the_plans_slack_not_a_fillet() {
        let tool = flat(3.175);
        let radius = tool.radius();
        let h = 0.9125_f64; // half the strip the two passes leave
        let c = radius + h; // the passes' own centrelines
        let half_len = 1.094; // the claim's half length along them
        let z = -1.0;
        let segments = vec![
            Segment::Rapid { to: [-half_len, c, z] },
            Segment::Feed { to: [half_len, c, z], feed: 800.0, air_reentry: false },
            Segment::Rapid { to: [half_len, -c, z] },
            Segment::Feed { to: [-half_len, -c, z], feed: 800.0, air_reentry: false },
        ];
        let op = Operation {
            id: "skipped".to_string(),
            kind: cam_core::model::OpType::Pocket,
            tool: "t".to_string(),
            settings: Settings::default(),
            segments,
            direction: None,
            entries: Vec::new(),
        };
        let claim = Region::rect(cam_core::geom::Bounds::new(
            P2::new(-half_len, -(c + 0.938)),
            P2::new(half_len, c + 0.951)),
        );
        let a = audit(&op, &claim, Tip::of(&tool), radius, 1.065, 1.0, RESIDUAL_TOL_MM).expect("an audit");
        let worst = a
            .places
            .iter()
            .find(|p| p.cause.spacing_can_fix())
            .unwrap_or_else(|| panic!("the strip between the passes is the plan's slack: {:#?}", a.places));
        assert_eq!(worst.cause, Cause::BetweenPasses, "{worst:?}");
        assert!(
            worst.mm2 <= FILLET_AREA * radius * radius,
            "the remnant is under the corner's own area ({:.2} mm²), which is the trap: {:.2} mm²",
            FILLET_AREA * radius * radius,
            worst.mm2
        );
        assert!(
            worst.width_mm > 2.0 * FILLET_SHADOW * radius,
            "and it is wider across than twice the fillet's shadow: {:.2} mm against {:.2} mm",
            worst.width_mm,
            2.0 * FILLET_SHADOW * radius
        );
        assert!(!a.keeps_its_claim(), "a row that skipped a pass keeps no claim: {:#?}", a.places);
        assert!(!a.limitations().any(|p| p.cause == Cause::Fillet), "a far remnant is not a fillet");
    }

    /// **The middle of a lobe the ring offsets skip is cut, not left standing.**
    ///
    /// The concentric ring family advances by the stepover until the offset that would cross the
    /// middle of the region has collapsed — `region.inflate(-(d + r))` is empty there. In a region
    /// that is long in one direction and only a few stepovers deep in the other, the *last surviving*
    /// ring is therefore planted short of the middle and the band between it and the opposite wall
    /// stands the row's whole depth. That is the operator's "little spires" class: not a cusp (a
    /// flat cutter leaves none) but ground no pass was ever laid over. A narrower step does not cure
    /// it, because the ring that vanishes vanishes at every step.
    ///
    /// This is the T4 row of the pinned lid in miniature: a 20 × 10 mouth with a 2 mm lobe off its
    /// long side, cut by a Ø1.5 mill at the step such a row inherits (0.95 · diameter = 1.425 mm, so
    /// the skipped band is 1.30 mm across and the lobe itself is narrower than twice the step). What
    /// this pins is the *path*, not a number: every point of the region has to lie within the corner
    /// shadow a flat cutter's own geometry can be blamed for, and the audit has to keep the row's
    /// claim with no place left to explain away.
    #[test]
    fn a_band_the_ring_offsets_skip_is_cut_down_its_middle() {
        let tool = flat(1.5);
        let radius = tool.radius();
        let settings = Settings::default();
        let step = settings.effective_stepover(&tool);
        assert!((step - 1.425).abs() < 1e-9, "the step this row inherits is {step:.3} mm");
        let mouth = Region::rect(cam_core::geom::Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 0.0)));
        let lobe = Region::rect(cam_core::geom::Bounds::new(P2::new(9.0, -1.0), P2::new(20.0, 1.0)));
        let region = mouth.union(&lobe).expect("a union");
        let depth = 4.39;
        let mut req = cam_core::ops::pocket::PocketRequest::new("plan-21-pocket", &tool, settings, &region, -depth);
        req.entry = cam_core::entry::EntryMode::Plunge;
        let op = cam_core::ops::pocket::plan(&req).expect("a plan");

        // The band the collapsed offset leaves: the rings reach 4.35 mm from each wall of the 10 mm
        // mouth, so the middle 1.30 mm stands until a pass is laid along its own line.
        let in_band = |p: P2| (p.y + 5.0).abs() < 0.35;
        let mut middle_plies = 0usize;
        let mut prev: Option<P2> = None;
        for s in &op.segments {
            let p = P2::new(s.to()[0], s.to()[1]);
            if let (true, Some(q)) = (matches!(s, Segment::Feed { .. } | Segment::Arc { .. }), prev) {
                if in_band(p) && in_band(q) && q.dist(p) > 0.5 {
                    middle_plies += 1;
                }
            }
            prev = Some(p);
        }
        assert!(
            middle_plies >= 3,
            "the middle row is missing: {middle_plies} cutting plies lie in the band the offsets skipped"
        );
        // ...and the whole region is within the shadow a flat cutter's corner can be blamed for,
        // sampled on the region itself rather than on the map.
        let mut plies: Vec<(P2, P2)> = Vec::new();
        let mut prev_cut: Option<P2> = None;
        for s in &op.segments {
            let p = P2::new(s.to()[0], s.to()[1]);
            if let (true, Some(q)) = (matches!(s, Segment::Feed { .. } | Segment::Arc { .. }), prev_cut) {
                plies.push((q, p));
            }
            prev_cut = Some(p);
        }
        assert!(!plies.is_empty(), "the plan emits cutting plies");
        let shadow = radius * std::f64::consts::SQRT_2 + 0.05;
        let bounds = region.bounds().expect("bounds");
        let mut worst = 0.0_f64;
        let mut at = P2::ORIGIN;
        let mut y = bounds.min.y + 0.05;
        while y < bounds.max.y {
            let mut x = bounds.min.x + 0.05;
            while x < bounds.max.x {
                let p = P2::new(x, y);
                if region.contains(p) {
                    let near = plies
                        .iter()
                        .map(|(a, b)| {
                            let (dx, dy) = (b.x - a.x, b.y - a.y);
                            let len2 = dx * dx + dy * dy;
                            let t = if len2 <= 1e-18 {
                                0.0
                            } else {
                                (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0)
                            };
                            p.dist(P2::new(a.x + t * dx, a.y + t * dy))
                        })
                        .fold(f64::INFINITY, f64::min);
                    if near > worst {
                        worst = near;
                        at = p;
                    }
                }
                x += 0.2;
            }
            y += 0.2;
        }
        assert!(
            worst <= shadow,
            "a point at ({:.2}, {:.2}) mm stands {:.3} mm from the nearest pass, past the {:.3} mm a \
             flat cutter's own corner shadow allows — the plan skipped it",
            at.x,
            at.y,
            worst,
            shadow
        );

        // The audit agrees with the path, at the map's cell and at the audit's own finer read.
        let a = audit_against_map(&op, &region, Tip::of(&tool), radius, step, depth, RESIDUAL_TOL_MM, 0.5)
            .expect("an audit");
        assert!(
            a.keeps_its_claim() && a.fine_keeps_claim,
            "the row keeps its claim at both pitches: {:.2} mm standing, {:#?}",
            a.worst_stand_mm,
            a.places
        );
        assert!(
            !a.limitations().any(|p| p.cause == Cause::Passage || p.cause == Cause::Fillet),
            "a lobe wider than the cutter is not the cutter's limit: {:#?}",
            a.places
        );
    }

    /// Two straight passes either side of a strip `gap` wide, across a claim `half_y` deep: the
    /// cheapest shape that leaves exactly one ridge of a known width.
    fn two_lanes(radius: f64, gap: f64, half_len: f64, half_y: f64, depth: f64) -> (Operation, Region) {
        let c = radius + gap / 2.0;
        let z = -depth;
        let segments = vec![
            Segment::Rapid { to: [-half_len, c, z] },
            Segment::Feed { to: [half_len, c, z], feed: 800.0, air_reentry: false },
            Segment::Rapid { to: [half_len, -c, z] },
            Segment::Feed { to: [-half_len, -c, z], feed: 800.0, air_reentry: false },
        ];
        let op = Operation {
            id: "lanes".to_string(),
            kind: cam_core::model::OpType::Pocket,
            tool: "t".to_string(),
            settings: Settings::default(),
            segments,
            direction: None,
            entries: Vec::new(),
        };
        let claim = Region::rect(cam_core::geom::Bounds::new(P2::new(-half_len, -half_y), P2::new(half_len, half_y)));
        (op, claim)
    }

    /// **The claim is judged at the map's cell, and the finer read is still counted, not dropped.**
    ///
    /// The region a row claims comes out of the plan's `StockModel`, so the map's cell is the finest
    /// thing the claim itself can say. A strip narrower than that cell is material the map cannot
    /// place: judging the row by a finer ruler than the map reports the ruler rather than the cut.
    /// Here the strip is one cutter-radius wide and the map is four radii, so the row keeps its claim
    /// at the map's cell — and the finer read, which does see the strip, is still in the answer: its
    /// place count, its ground, and how far past the cutter's edge it stood. Neither reading replaces
    /// the other; both are printed.
    #[test]
    fn the_claim_is_judged_at_the_map_cell_and_the_finer_read_is_still_counted() {
        let tool = flat(3.8875);
        let radius = tool.radius();
        let map_cell = 4.0 * radius;
        let gap = radius; // one radius wide: resolvable at the audit's cell, not at the map's
        // The claim is the corridor the two passes sweep plus a margin short of the next reach, so
        // the only ground it can leave is the strip between them.
        let (op, claim) = two_lanes(radius, gap, 5.8965 * radius, radius + gap / 2.0 + 0.8915 * radius, 1.9045);
        // The premises the test rests on, stated rather than assumed: the strip lies inside the map's
        // own half-diagonal (so a coarse read credits it) and is wider than the fine cell (so a fine
        // read sees it).
        assert!(gap / 2.0 < map_cell * std::f64::consts::FRAC_1_SQRT_2);
        let a = audit_against_map(&op, &claim, Tip::of(&tool), radius, 1.8495 * radius, 1.8485, RESIDUAL_TOL_MM, map_cell)
            .expect("an audit");
        assert!(a.fine_cell_mm < gap, "the finer read resolves the strip: {:.3} mm cell against {gap:.3} mm", a.fine_cell_mm);
        assert!(a.keeps_its_claim(), "at the map's {:.2} mm cell the strip is thinner than the claim can say: {:#?}", a.cell_mm, a.places);
        assert!(!a.fine_keeps_claim, "the finer read does see it, and the record keeps that verdict: {:#?}", a.places);
        assert!(a.subcell_places > 0, "the finer read's places are counted apart: {:#?}", a.places);
        assert_eq!(a.subcell_places, a.fine_places_found.min(a.subcell_places));
        assert!(a.subcell_mm2 > 0.0, "and their ground is measured: {:.3} mm²", a.subcell_mm2);
        assert!(
            a.subcell_past_edge_mm > 0.0 && a.subcell_past_edge_mm < map_cell,
            "the strip stands {:.3} mm past the cutter's edge, under the map's own {:.3} mm cell",
            a.subcell_past_edge_mm,
            a.cell_mm
        );
        let words = a.words("plan-1-pocket", 3.0115);
        assert!(words.contains("finer"), "the finer reading is in the sentence, not deleted: {words}");
        assert!(words.contains("mark on the part"), "{words}");
    }

    /// **Unit alignment is not a relaxation.** A strip the map *can* resolve — wider than its own
    /// cell, further from the cutter's edge than its own half-diagonal — is still failed at the map's
    /// cell, and none of it is filed as a sub-cell whisker. A checker that excused this would be
    /// reporting the plan as clean while leaving a real column standing.
    #[test]
    fn a_strip_the_map_can_resolve_is_still_a_failed_claim_at_the_map_cell() {
        let tool = flat(3.8015);
        let radius = tool.radius();
        let map_cell = 4.0 * radius;
        let gap = 7.8465 * radius; // most of the map's own width: twenty times its cell
        let (op, claim) = two_lanes(radius, gap, 5.8595 * radius, radius + gap / 2.0 + 0.7695 * radius, 1.7765);
        let a = audit_against_map(&op, &claim, Tip::of(&tool), radius, 1.7745 * radius, 1.7725, RESIDUAL_TOL_MM, map_cell)
            .expect("an audit");
        assert!(gap > map_cell, "the strip is wider than the map's own cell: {gap:.2} mm against {map_cell:.2} mm");
        assert!(!a.keeps_its_claim(), "ground the map can resolve is a failed claim, not a whisker: {:#?}", a.places);
        assert_eq!(a.subcell_places, 0, "nothing here is thinner than the map's cell: {:#?}", a.places);
        assert_eq!(a.cell_mm, map_cell, "and it was judged at the map's cell");
    }
}
