//! **The stock as the sequence leaves it**: one height map, advanced operation by operation.
//!
//! Planning is a sequence, and every material decision has to be made against the stock **as it
//! exists when that operation runs** — not against the pristine blank. A level a previous pocket
//! already took down to z = −8.80 is the surface the hole in it opens on, so a bore through that
//! hole is 17.2 mm deep and not 26.0, and a Ø6 mill with a 22 mm flute cuts it. A clamp that stood
//! 30 mm over the blank stands 21 mm over that level. Measuring everything from the stock's top
//! was a depth error on every operation that followed a roughing pass.
//!
//! This is the planner's view of the same object [`crate::cmd::cam_field::Field`] already is in
//! the simulator and `cam.verify`: a grid over the stock holding how far each cell has been cut
//! down from the top. It is reused rather than re-invented ([`Field`] is the storage), and it is:
//!
//! * **Queryable** — [`StockModel::surface_at`] answers "what surface is here, now", and
//!   [`StockModel::highest_surface_in`] answers it for a whole region, which is what a cut's
//!   flute reach is measured against.
//! * **Carryable** — [`StockModel::into_field`] / [`StockModel::from_field`] hand the end-of-
//!   sequence state to the next consumer. A second setup starts from the first setup's field,
//!   transformed by the same flip matrix the setup page draws; it does not start from a second
//!   representation of the blank.
//! * **Keyed to the sequence** — [`StockModel::advance`] takes one cut in program order, so a
//!   row that is reordered, re-depened, retooled or deleted invalidates the model from that row
//!   onward. Callers rebuild from the row that changed; nothing here is cached across an edit.
//!
//! A cut is applied as the material the operation leaves: its footprint at its floor. A pocket
//! clears its region to its depth, a bore its hole, a facing pass the face it skims. That is the
//! material that is gone when the next operation starts, which is exactly what the next
//! operation's own check has to read.

use cam_core::geom::P2;
use cam_core::region::Region;
use cam_core::surface::HeightMap;

use crate::cmd::cam_field::{Field, NonDiscIntervals};
use rustc_hash::FxHashMap;

/// How much thinner than a cell a feature's material may be and still count as gone, mm.
///
/// A carried stock's floor is read off a grid, so a hole that setup A cut through leaves cells
/// whose material is zero to within the interpolation of the table it was cut from. A micron is
/// below anything a machine does and well below one cell of the planner's own grid.
pub const GONE_MM: f64 = 1e-3;

/// How coarse the planner's reading of the stock is, mm.
///
/// A cell is a sixth of the smallest cutter this build plans for, so a hole the size of a cutter
/// is several cells across and a pocket's floor is never a single cell. Coarser than the
/// simulator's 0.10 mm on purpose: the planner asks "is the surface here roughly z", not "where
/// is the wall to a tenth of a micron", and `cam.plan` runs on every keystroke that changes a row.
pub const PLAN_CELL_MM: f64 = 0.5;

/// The most cells a planner's field may hold: a 700 mm square stock at [`PLAN_CELL_MM`]. Larger
/// stocks coarsen rather than refuse, because a plan over a big plate is still a plan.
const MAX_CELLS: usize = 2_000_000;

/// Where the material a setup starts from came from.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum StockOrigin {
    /// The blank the job was created with.
    #[default]
    Blank,
    /// A previous setup's cut stock, turned over on the plate: the same block, cut on its far
    /// side, read from the face the flip left on top.
    Carried {
        /// The setup whose cuts this stock holds.
        setup: u8,
        /// The blank's thickness, mm: the depth the flip reads through.
        thickness: f64,
        /// The sentence the plan, the sheet and the row print: which stock this setup starts
        /// from, in the words the operator can check against the plate in his hand.
        words: String,
    },
}

/// The stock as every accepted operation ahead of a row leaves it.
#[derive(Clone, Debug, PartialEq)]
pub struct StockModel {
    /// How far below the top each cell has been cut by the rows of **this** setup.
    field: Field,
    /// Where the material **ends**, mm below the top, per cell: the far face of the block.
    /// `None` for a blank, whose far face is the stock's own floor ([`Field::stock`]).
    ///
    /// A carried stock is what makes this a field and not a number: setup A cut part-way into
    /// the block from the other side, so how much material stands under this setup's face
    /// varies across the plate — 0 where A cut through, 0.7 mm where A bored 25.3 of a 26 mm
    /// blank, the whole blank where A only faced it.
    floor: Option<Field>,
    /// R9-P0-04: Exact surviving depth intervals `[lo, hi]` (mm below top, sorted & non-overlapping)
    /// for split rotary columns separated by an internal void (`intervals.len() > 1`). Ordinary
    /// single-interval columns remain absent so flat and unsplit rotary stocks stay zero-overhead.
    split_intervals: FxHashMap<usize, Vec<(f64, f64)>>,
    /// Where this stock came from.
    origin: StockOrigin,
}

/// **The sentence a carried stock is described by**, without a model in hand.
///
/// [`StockModel::carried_from`] builds the words with it, and so does the setup sheet's side-B
/// page — which has the job's frame and its declared flip but no plan to take a `StockModel` from.
/// One function, so the page, the proposal and the model cannot describe three different blocks.
pub fn carried_words(setup: u8, size: [f64; 3], thickness: f64, mirrors_y: bool) -> String {
    carried_words_over(
        setup,
        size,
        thickness,
        if mirrors_y { "front-to-back (about an axis along X)" } else { "left-to-right (about an axis along Y)" },
    )
}

/// The same sentence with **the flip's own words**, for a page that knows the line the blank is
/// folded about: a pinned side B turns about the pins, and a sentence that called that a compass
/// direction would describe a different fold.
pub fn carried_words_over(setup: u8, size: [f64; 3], thickness: f64, over: &str) -> String {
    let before = char::from(b'a' + setup.saturating_sub(1));
    format!(
        "setup {before}'s cut stock, {:.2} × {:.2} × {:.2} mm, turned over {over}: the face this setup cuts is the one that lay on the plate, and the material under it is what setup {before} left standing",
        size[0],
        size[1],
        thickness
    )
}


/// Mirror a `Region`'s loop vertices across X and/or Y.
fn mirror_region(region: &Region, mirror_x: bool, mirror_y: bool) -> Region {
    if !mirror_x && !mirror_y {
        return region.clone();
    }
    let loops = region
        .loops()
        .iter()
        .map(|lp| {
            lp.iter()
                .map(|p| P2::new(if mirror_x { -p.x } else { p.x }, if mirror_y { -p.y } else { p.y }))
                .collect()
        })
        .collect();
    Region::new(loops)
}

/// True when segment `a -> b` enters or intersects the open box `(x0, x1) x (y0, y1)` (Liang-Barsky).
fn seg_intersects_box(a: [f64; 2], b: [f64; 2], x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
    if (a[0] <= x0 && b[0] <= x0)
        || (a[0] >= x1 && b[0] >= x1)
        || (a[1] <= y0 && b[1] <= y0)
        || (a[1] >= y1 && b[1] >= y1)
    {
        return false;
    }
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p0, d, lo, hi) in [(a[0], dx, x0, x1), (a[1], dy, y0, y1)] {
        if d.abs() <= 1e-12 {
            if p0 <= lo || p0 >= hi {
                return false;
            }
        } else {
            let s1 = (lo - p0) / d;
            let s2 = (hi - p0) / d;
            t0 = t0.max(s1.min(s2));
            t1 = t1.min(s1.max(s2));
            if t0 >= t1 {
                return false;
            }
        }
    }
    t1 > t0
}

/// Conservative broad phase for repeated closed-box queries against a
/// fixed polygon. Each edge is stored in all Y bands it touches. Only a
/// boundary-free box can be classified by parity at a single point. Near
/// any edge, defer to the original predicate (including its seam rules).
pub(crate) struct RegionBands {
    y0: f64,
    scale: f64,
    rows: Vec<Vec<(P2, P2)>>,
}

impl RegionBands {
    pub(crate) fn new(reg: &Region) -> Self {
        let mut index = Self { y0: 0.0, scale: 0.0, rows: Vec::new() };
        let edges: usize = reg.loops().iter().map(Vec::len).sum();
        if edges < 24 {
            return index;
        }
        let Some(b) = reg.bounds() else { return index };
        let n = edges.min(256);
        index.y0 = b.min.y;
        index.scale = n as f64 / (b.max.y - b.min.y).max(1e-6);
        index.rows.resize_with(n, Vec::new);
        let mut budget = edges.saturating_mul(16);
        for lp in reg.loops() {
            for (&p, &q) in lp.iter().zip(lp.iter().cycle().skip(1)) {
                let lo = index.row(p.y.min(q.y));
                let hi = index.row(p.y.max(q.y));
                if hi - lo + 1 > budget {
                    index.rows.clear();
                    return index;
                }
                budget -= hi - lo + 1;
                for row in &mut index.rows[lo..=hi] {
                    row.push((p, q));
                }
            }
        }
        index
    }

    fn row(&self, y: f64) -> usize {
        (((y - self.y0) * self.scale) as usize).min(self.rows.len() - 1)
    }

    /// All directed edges whose Y extent may meet this interval. Long edges
    /// can occur in multiple rows, so use only for order-independent tests
    /// that tolerate duplicates. None requests a full polygon scan.
    pub(crate) fn edges_over_y(&self, lo: f64, hi: f64) -> Option<impl Iterator<Item = (P2, P2)> + '_> {
        if self.rows.is_empty() || lo > hi {
            return None;
        }
        Some(self.rows[self.row(lo)..=self.row(hi)].iter().flatten().copied())
    }

    pub(crate) fn uniform(&self, [x0, y0, x1, y1]: [f64; 4]) -> Option<bool> {
        if self.rows.is_empty() || x1 <= x0 || y1 <= y0 {
            return None;
        }
        let lo = self.row(y0 - 1e-7);
        let hi = self.row(y1 + 1e-7);
        let (x, y) = ((x0 + x1) * 0.5, (y0 + y1) * 0.5);
        let mid = self.row(y);
        let mut inside = false;
        for row in lo..=hi {
            for &(a, b) in &self.rows[row] {
                if seg_intersects_box([a.x, a.y], [b.x, b.y], x0 - 1e-7, y0 - 1e-7, x1 + 1e-7, y1 + 1e-7) {
                    return None;
                }
                if row == mid && (a.y > y) != (b.y > y) && a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x) > x {
                    inside = !inside;
                }
            }
        }
        Some(inside)
    }
}

/// R35-P0-04: Zero-inset exact positive-area intersection predicate between `region` and the
/// open box `(x0, x1) x (y0, y1)`. Returns `false` for exact zero-area boundary tangency (e.g.
/// a neighboring cell touching `x = 2.0` on its edge) while returning `true` for ANY positive
/// overlap down to sub-micron scale (e.g. `2.00001`, `2.00005`, `2.00009 mm`)!
pub(crate) fn region_overlaps_box_interior(region: &Region, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
    if region.is_empty() || x1 <= x0 + 1e-12 || y1 <= y0 + 1e-12 {
        return false;
    }
    if let Some(rb) = region.bounds()
        && (rb.max.x <= x0 + 1e-12
            || rb.min.x >= x1 - 1e-12
            || rb.max.y <= y0 + 1e-12
            || rb.min.y >= y1 - 1e-12)
    {
        return false;
    }
    if region.contains(P2::new(0.5 * (x0 + x1), 0.5 * (y0 + y1))) {
        return true;
    }
    let boxes = region.loop_boxes();
    for (li, lp) in region.loops().iter().enumerate() {
        if let Some(b) = boxes.get(li)
            && (b[2] <= x0 + 1e-12 || b[0] >= x1 - 1e-12 || b[3] <= y0 + 1e-12 || b[1] >= y1 - 1e-12)
        {
            continue;
        }
        let n = lp.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let p = lp[i];
            if p.x > x0 + 1e-12 && p.x < x1 - 1e-12 && p.y > y0 + 1e-12 && p.y < y1 - 1e-12 {
                return true;
            }
            let q = lp[(i + 1) % n];
            if seg_intersects_box([p.x, p.y], [q.x, q.y], x0, y0, x1, y1) {
                return true;
            }
        }
    }
    false
}

/// R34-P0-03: Zero-inset exact proof that `region` covers 100% of closed box `[x0, x1] x [y0, y1]`.
/// Unlike `region_strictly_covers_box` (which insets by `1e-4`), a removal ending `0.00005 mm`
/// short of a cell edge can NEVER claim full coverage of the cell!
/// Closed point-in-region membership: `true` when `p` lies strictly inside `region` OR within
/// `1e-9 mm` of its boundary (`InOut::Boundary`), unlike `Region::contains` which excludes boundaries.
pub(crate) fn region_contains_closed(region: &Region, p: P2) -> bool {
    let mut inside = false;
    let boxes = region.loop_boxes();
    for (li, lp) in region.loops().iter().enumerate() {
        if let Some(b) = boxes.get(li)
            && (p.x < b[0] - 1e-9 || p.x > b[2] + 1e-9 || p.y < b[1] - 1e-9 || p.y > b[3] + 1e-9)
        {
            continue;
        }
        match cam_core::region::point_in_polygon(p, lp) {
            cam_core::region::InOut::Boundary => return true,
            cam_core::region::InOut::Inside => inside = !inside,
            cam_core::region::InOut::Outside => {}
        }
    }
    inside
}

pub(crate) fn region_strictly_covers_box_exact(region: &Region, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
    if region.is_empty() || x1 <= x0 || y1 <= y0 {
        return false;
    }
    if let Some(rb) = region.bounds()
        && (rb.min.x > x0 + 1e-9 || rb.max.x < x1 - 1e-9 || rb.min.y > y0 + 1e-9 || rb.max.y < y1 - 1e-9)
    {
        return false;
    }
    let xm = 0.5 * (x0 + x1);
    let ym = 0.5 * (y0 + y1);
    if !(region_contains_closed(region, P2::new(x0, y0))
        && region_contains_closed(region, P2::new(x1, y0))
        && region_contains_closed(region, P2::new(x0, y1))
        && region_contains_closed(region, P2::new(x1, y1))
        && region.contains(P2::new(xm, ym)))
    {
        return false;
    }
    let boxes = region.loop_boxes();
    for (li, lp) in region.loops().iter().enumerate() {
        if let Some(b) = boxes.get(li)
            && (b[2] <= x0 + 1e-12 || b[0] >= x1 - 1e-12 || b[3] <= y0 + 1e-12 || b[1] >= y1 - 1e-12)
        {
            continue;
        }
        let n = lp.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let p = lp[i];
            if p.x > x0 + 1e-12 && p.x < x1 - 1e-12 && p.y > y0 + 1e-12 && p.y < y1 - 1e-12 {
                return false;
            }
            let q = lp[(i + 1) % n];
            if seg_intersects_box([p.x, p.y], [q.x, q.y], x0, y0, x1, y1) {
                return false;
            }
        }
    }
    true
}

/// R34-P0-02: Zero-inset exact proof that `region` is completely disjoint from closed box
/// `[x0, x1] x [y0, y1]` (catches sub-micron interior slits even within `1e-4 mm` of a box edge!).
pub(crate) fn region_strictly_disjoint_from_box_exact(region: &Region, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
    if region.is_empty() {
        return true;
    }
    if let Some(rb) = region.bounds()
        && (rb.max.x < x0 - 1e-8 || rb.min.x > x1 + 1e-8 || rb.max.y < y0 - 1e-8 || rb.min.y > y1 + 1e-8)
    {
        return true;
    }
    let xm = 0.5 * (x0 + x1);
    let ym = 0.5 * (y0 + y1);
    if region_contains_closed(region, P2::new(x0, y0))
        || region_contains_closed(region, P2::new(x1, y0))
        || region_contains_closed(region, P2::new(x0, y1))
        || region_contains_closed(region, P2::new(x1, y1))
        || region_contains_closed(region, P2::new(xm, ym))
    {
        return false;
    }
    let boxes = region.loop_boxes();
    for (li, lp) in region.loops().iter().enumerate() {
        if let Some(b) = boxes.get(li)
            && (b[2] < x0 - 1e-12 || b[0] > x1 + 1e-12 || b[3] < y0 - 1e-12 || b[1] > y1 + 1e-12)
        {
            continue;
        }
        let n = lp.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let p = lp[i];
            if p.x >= x0 - 1e-12 && p.x <= x1 + 1e-12 && p.y >= y0 - 1e-12 && p.y <= y1 + 1e-12 {
                return false;
            }
            let q = lp[(i + 1) % n];
            if seg_intersects_box([p.x, p.y], [q.x, q.y], x0 - 1e-12, y0 - 1e-12, x1 + 1e-12, y1 + 1e-12) {
                return false;
            }
        }
    }
    true
}

/// R17-P1-01: Exact parameter sub-intervals `[t0, t1] ⊆ [0, 1]` where line segment `a -> b` lies
/// inside `region` (handles segments whose endpoints and midpoint are all outside `region`!).
pub(crate) fn clip_segment_to_region(a: [f64; 2], b: [f64; 2], region: &Region) -> Vec<(f64, f64)> {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    if dx.hypot(dy) <= 1e-9 {
        return if region.contains(P2::new(a[0], a[1])) { vec![(0.0, 1.0)] } else { Vec::new() };
    }
    let mut ts: Vec<f64> = vec![0.0, 1.0];
    for lp in region.loops() {
        let n = lp.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let p = lp[i];
            let q = lp[(i + 1) % n];
            let ex = q.x - p.x;
            let ey = q.y - p.y;
            let denom = dx * ey - dy * ex;
            if denom.abs() <= 1e-12 {
                // Parallel / collinear: project edge endpoints onto segment
                let l2 = dx * dx + dy * dy;
                for pt in [p, q] {
                    let t = ((pt.x - a[0]) * dx + (pt.y - a[1]) * dy) / l2;
                    if t > 1e-9 && t < 1.0 - 1e-9 {
                        ts.push(t);
                    }
                }
                continue;
            }
            let rx = p.x - a[0];
            let ry = p.y - a[1];
            let t = (rx * ey - ry * ex) / denom;
            let u = (rx * dy - ry * dx) / denom;
            if (-1e-7..=1.0 + 1e-7).contains(&t) && (-1e-7..=1.0 + 1e-7).contains(&u) {
                ts.push(t.clamp(0.0, 1.0));
            }
        }
    }
    ts.sort_by(|x, y| x.total_cmp(y));
    let mut uniq: Vec<f64> = Vec::with_capacity(ts.len());
    for t in ts {
        if uniq.last().is_none_or(|&prev| (t - prev).abs() > 1e-7) {
            uniq.push(t);
        }
    }
    let mut out: Vec<(f64, f64)> = Vec::new();
    for win in uniq.windows(2) {
        let (t0, t1) = (win[0], win[1]);
        if t1 - t0 <= 1e-7 {
            continue;
        }
        let tm = 0.5 * (t0 + t1);
        let mid = P2::new(a[0] + dx * tm, a[1] + dy * tm);
        if region.contains(mid) {
            if let Some(last) = out.last_mut()
                && (t0 - last.1).abs() <= 1e-6
            {
                last.1 = t1;
            } else {
                out.push((t0, t1));
            }
        }
    }
    out
}

/// Verification may inspect a side never indexed by the machine. Use one
/// common swing datum for the CAD, native sweeps and all their projections.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct RotaryFrame {
    pub size: [f64; 3],
    pub axis_z: f64,
}

impl RotaryFrame {
    pub fn configured(job: &crate::cmd::cam::CamJob) -> Self {
        Self { size: job.stock_envelope(), axis_z: job.rotary_axis_z() }
    }

    pub fn verification(job: &crate::cmd::cam::CamJob) -> Self {
        let mut frame = Self::configured(job);
        let mut bottom = frame.axis_z + frame.size[2];
        for angle in crate::cmd::cam_access::rotary_views(job) {
            if let Some(section) = job.section_at(angle) {
                frame.size[1] = frame.size[1].max(2. * section.y[0].abs().max(section.y[1].abs()));
                frame.axis_z = frame.axis_z.min(-section.z[1]);
                bottom = bottom.max(-section.z[0]);
            }
        }
        frame.size[2] = bottom - frame.axis_z;
        frame
    }
}

impl StockModel {
    /// Return a conservative lower bound on the untouched floor thickness.
    /// Even when this is zero, Some proves vertical monotonicity. At fixed XY
    /// a union of top-down sweeps (including clipped and profiled tools) can
    /// only remove an initial depth interval. Check both stock representations.
    pub(crate) fn top_down_floor(&self) -> Option<f64> {
        let f = &self.field;
        if !matches!(self.origin, StockOrigin::Blank)
            || self.floor.is_some() || !self.split_intervals.is_empty()
            || f.end.is_some() || !f.split_bands.is_empty() || f.blank_section.is_some()
            || !f.oblique_cuts.is_empty() || !f.oblique_regions.is_empty()
            || f.pristine != 0.0 || f.surface != 0.0 || f.solid != f.stock
            || !f.stock.is_finite() || f.stock <= 0.0
            || f.depth.len() != f.nx * f.ny || f.material.len() != f.depth.len()
            || f.material.iter().any(|&m| m != 1)
        {
            return None;
        }
        let mut deepest = 0.0_f64;
        let mut record = |lo: f64, hi: f64| {
            if lo != 0.0 || !hi.is_finite() || hi < 0.0 {
                return None;
            }
            deepest = deepest.max(hi);
            Some(())
        };
        for &d in &f.depth {
            record(0.0, d)?;
        }
        for (&k, spans) in &f.non_disc_intervals {
            let &[(lo, hi)] = spans.as_slice() else { return None };
            if k >= f.depth.len() || hi != f.stock || lo >= hi {
                return None;
            }
            record(0.0, lo)?;
        }
        for &(_, _, lo, hi) in &f.subcell_holes {
            record(lo, hi)?;
        }
        for (_, lo, hi) in &f.subcell_regions {
            record(*lo, *hi)?;
        }
        for cut in &f.subcell_capsules {
            if cut.flipped || cut.clip_idx.is_some_and(|i| i >= f.clip_regions.len()) {
                return None;
            }
            record(cut.d_lo_a, cut.d_hi_a)?;
            record(cut.d_lo_b, cut.d_hi_b)?;
        }
        Some((f.stock - deepest).max(0.0))
    }

    /// The pristine blank: every cell at the stock's top.
    pub fn blank(size: [f64; 3]) -> Self {
        let [w, h] = [size[0].max(1e-3), size[1].max(1e-3)];
        let mut cell = PLAN_CELL_MM;
        // A stock so big that the plan grid would be enormous is read coarser, not refused: the
        // surface a check needs is a height, and half a millimetre is already finer than any
        // cutter's own reach arithmetic.
        while cells(w, h, cell) > MAX_CELLS {
            cell *= 2.0;
        }
        StockModel { field: Field::at_cell([w, h, size[2].max(1e-3)], cell), floor: None, split_intervals: FxHashMap::default(), origin: StockOrigin::Blank }
    }

    /// A model that stands on a field some earlier consumer left: a plan rebuilt from a saved
    /// program. The field is already in this job's stock frame.
    pub fn from_field(mut field: Field) -> Self {
        let split_intervals = field.split_bands.clone();
        let floor = field.end.as_ref().map(|ends| {
            let mut fl = field.clone();
            fl.depth = ends.clone();
            fl.end = None;
            fl.split_bands.clear();
            fl.subcell_holes.clear();
            fl.non_disc_intervals.clear();
            fl.clear_swept_cuts();
            fl.subcell_regions.clear();
            fl.clip_regions.clear();
            fl.oblique_cuts.clear();
            fl.oblique_regions.clear();
            for (&idx, spans) in &split_intervals {
                if let Some(&(_, deepest_hi)) = spans.last()
                    && let Some(slot) = fl.depth.get_mut(idx)
                {
                    *slot = deepest_hi.clamp(0.0, fl.stock);
                }
            }
            fl
        });
        field.split_bands.clear();
        StockModel { field, floor, split_intervals, origin: StockOrigin::Blank }
    }

    /// The pristine blank of a job **at one index**: the material where the blank's section really
    /// is, at the size a height map needs to cover every index.
    ///
    /// Round stock, a square bar and every flat job come back exactly as [`StockModel::blank`] gave
    /// them — the box they were always modelled as — because a section that is its own box has
    /// nothing to say that the box does not. A bar that is not square is different at each index:
    /// its surface stands where the bar's face is, and the cells beside it hold nothing at all.
    pub fn blank_of(job: &crate::cmd::cam::CamJob, a_deg: f64) -> Self {
        Self::blank_at(job, a_deg, PLAN_CELL_MM, RotaryFrame::configured(job))
    }

    fn blank_at(job: &crate::cmd::cam::CamJob, a_deg: f64, cell: f64, frame: RotaryFrame) -> Self {
        let size = frame.size;
        let thickness = size[2].max(1e-3);
        let axis_depth = (-frame.axis_z).clamp(0.0, thickness);
        let (mut sa, mut ca) = a_deg.to_radians().sin_cos();
        if sa.abs() < 1e-12 {
            sa = 0.0;
        }
        if ca.abs() < 1e-12 {
            ca = 0.0;
        }
        let Some(section) = job.blank_section() else {
            let mut sm = StockModel::from_field(Field::at_cell(size, cell));
            if job.is_rotary() {
                let r_cyl = job.stock.size[1].min(job.stock.size[2]) * 0.5;
                let [ox, oy] = job.setup.rotary.as_ref().map_or([0.0, 0.0], |r| r.centre);
                let (s0, c0) = (-sa, ca);
                sm.field.blank_section = Some(crate::cmd::cam_field::BlankSectionConstraint::Cylinder {
                    axis_depth,
                    y_c: ox * c0 + oy * s0,
                    z_c: -ox * s0 + oy * c0,
                    radius: r_cyl + 1e-4,
                });
            }
            return sm;
        };
        if !section.is_bar() {
            let mut sm = StockModel::from_field(Field::at_cell(size, cell));
            if job.is_rotary() {
                let r_cyl = job.stock.size[1].min(job.stock.size[2]) * 0.5;
                let [ox, oy] = job.setup.rotary.as_ref().map_or([0.0, 0.0], |r| r.centre);
                let (s0, c0) = (-sa, ca);
                sm.field.blank_section = Some(crate::cmd::cam_field::BlankSectionConstraint::Cylinder {
                    axis_depth,
                    y_c: ox * c0 + oy * s0,
                    z_c: -ox * s0 + oy * c0,
                    radius: r_cyl + 1e-4,
                });
            }
            return sm;
        }
        let at = section.at(a_deg);
        let top = -frame.axis_z - section.top_at(a_deg);
        let solid = at.z_span();
        let (y0, y1) = (at.y[0], at.y[1]);
        let mut field = Field::on_section(size, cell, top, solid, |_, y| y >= y0 && y <= y1);
        field.blank_section = Some(crate::cmd::cam_field::BlankSectionConstraint::Rect {
            axis_depth,
            sa,
            ca,
            cy: section.centre[0],
            cz: section.centre[1],
            hw: section.width * 0.5 + 1e-5,
            hh: section.height * 0.5 + 1e-5,
        });
        // R20-P0-03: If a boundary cell's center lies outside `[y0, y1]` while its full Y span
        // `[y - ch*0.5, y + ch*0.5]` overlaps `[y0, y1]`, preserve the conservative blank span
        // in `non_disc_intervals` so entry-height probes never drop below surviving edge stock!
        let [_cw, ch] = field.cell_size();
        let hy = ch * 0.5;
        let cons_lo = top.clamp(0.0, field.stock);
        let cons_hi = (cons_lo + solid).min(field.stock);
        if cons_hi - cons_lo > 1e-5 {
            for j in 0..field.ny {
                let y = -field.height * 0.5 + (j as f64 + 0.5) * ch;
                if y + hy >= y0 - 1e-6 && y - hy <= y1 + 1e-6 {
                    for i in 0..field.nx {
                        let k = j * field.nx + i;
                        if field.material[k] == 0 {
                            field.non_disc_intervals.insert(k, vec![(cons_lo, cons_hi)]);
                        }
                    }
                }
            }
        }
        StockModel { field, floor: None, split_intervals: FxHashMap::default(), origin: StockOrigin::Blank }
    }

    /// The same carry, read from a **field** instead of a `StockModel`: what a check needs when it
    /// has simulated the earlier setup itself rather than replayed the plan.
    ///
    /// `src` is the earlier setup's own cut field in that setup's stock frame (a simulation of its
    /// program, not a projection of it), and everything else is [`StockModel::carried_from`]'s
    /// arithmetic unchanged — including the refusal of a flip whose matrix is not one reflection.
    pub fn carried_from_cut(src: &Field, frame: &crate::cmd::cam::StockFrame, thickness: f64, mirrors_y: bool, setup: u8) -> Option<Self> {
        if !thickness.is_finite() || thickness <= 0.0 {
            return None;
        }
        let (mirror_x, mirror_y) = crate::cmd::cam_flip::stock_axes(frame, thickness, mirrors_y);
        if mirror_x == mirror_y {
            // Neither axis mirrors: the matrix is not a flip. Two mirrors is not one either, and
            // a 180° turn in the plate is not a turn-over of the block.
            return None;
        }
        let mut floor = src.clone();
        floor.subcell_holes.clear();
        floor.clear_swept_cuts();
        floor.subcell_regions.clear();
        floor.clip_regions.clear();
        floor.oblique_cuts.clear();
        floor.oblique_regions.clear();
        floor.non_disc_intervals.clear();
        let (nx, ny) = (src.nx, src.ny);
        let mut field = src.clone();
        field.depth.fill(0.0);
        field.non_disc_intervals.clear();
        // R15-P0-02..03: Flip conservative non-disc surviving interval sets across the flat flip
        // (turning `[lo, hi]` into `[thickness - hi, thickness - lo]` in sorted ascending order)!
        for (&src_idx, spans) in &src.non_disc_intervals {
            let si = src_idx % nx;
            let sj = src_idx / nx;
            let di = if mirror_x { nx - 1 - si } else { si };
            let dj = if mirror_y { ny - 1 - sj } else { sj };
            let mut flipped: Vec<(f64, f64)> = spans
                .iter()
                .rev()
                .filter_map(|&(lo, hi)| {
                    let a = (thickness - hi).clamp(0.0, thickness);
                    let b = (thickness - lo).clamp(0.0, thickness);
                    (b - a > 1e-5).then_some((a, b))
                })
                .collect();
            if !flipped.is_empty() {
                flipped.sort_by(|x, y| x.0.total_cmp(&y.0));
                field.non_disc_intervals.insert(dj * nx + di, flipped);
            }
        }
        // R12-P1-05: Transform analytical subcell holes across the flat flip!
        // A cut `[d_lo, d_hi]` from Setup A's top becomes `[t - d_hi, t - d_lo]` from Setup B's top.
        field.subcell_holes = src
            .subcell_holes
            .iter()
            .filter_map(|&([x, y], r, d_lo, d_hi)| {
                let fx = if mirror_x { -x } else { x };
                let fy = if mirror_y { -y } else { y };
                let lo = (thickness - d_hi).clamp(0.0, thickness);
                let hi = (thickness - d_lo).clamp(0.0, thickness);
                (hi - lo > 1e-5).then_some(([fx, fy], r, lo, hi))
            })
            .collect();
        field.clip_regions = src
            .clip_regions
            .iter()
            .map(|reg| mirror_region(reg, mirror_x, mirror_y))
            .collect();
        field.subcell_capsules = src
            .subcell_capsules
            .iter()
            .filter_map(|cut| cut.flipped_flat(mirror_x, mirror_y, thickness))
            .collect();
        field.subcell_regions = src
            .subcell_regions
            .iter()
            .filter_map(|(reg, d_lo, d_hi)| {
                let lo = (thickness - d_hi).clamp(0.0, thickness);
                let hi = (thickness - d_lo).clamp(0.0, thickness);
                (hi - lo > 1e-5).then(|| (mirror_region(reg, mirror_x, mirror_y), lo, hi))
            })
            .collect();
        field.rebuild_swept_index();
        field.oblique_cuts.clear();
        field.oblique_regions.clear();
        for j in 0..ny {
            // Which row of A's stock lands in this row of B's: the flip is a reflection, so the
            // map is its own inverse — read A where B's cell came from.
            let sj = if mirror_y { ny - 1 - j } else { j };
            for i in 0..nx {
                let si = if mirror_x { nx - 1 - i } else { i };
                let cut = src.depth[sj * nx + si];
                floor.depth[j * nx + i] = (thickness - cut).max(0.0).min(thickness);
            }
        }
        let words = carried_words(setup, [src.width, src.height, thickness], thickness, mirrors_y);
        Some(StockModel { field, floor: Some(floor), split_intervals: FxHashMap::default(), origin: StockOrigin::Carried { setup: setup.saturating_sub(1), thickness, words } })
    }

    /// **The stock a flip carries: the previous setup's cut stock, turned over.**
    ///
    /// Setup B is the same block cut on its other side, so the material it meets is A's result
    /// turned over — not a second blank. The turn is [`cam_flip::stock_axes`], which reads the
    /// axis off [`cam_flip::flip_matrix`], the matrix `flipped_body` turns the part with: the
    /// picture and the arithmetic are the same reflection because there is one of it.
    ///
    /// The reading is taken from the far side. A cell A cut `d` mm into its top holds material
    /// from `−t` up to `−d`; turned over, that block hangs from B's top and reaches `t − d` mm
    /// down from it. So B's `field` starts at zero everywhere (B has cut nothing) and its
    /// `floor` is `t − d` — how much material each column really has.
    ///
    /// `None` when `a` is itself a carried stock: a height map holds one face, and a second flip
    /// would need the gap A's own flip left inside the block (a pocket A cut is a void under
    /// this model's floor, not a surface). Two flips is a three-setup job, and this build does
    /// not plan one — the caller refuses rather than plans against a stock it cannot read.
    pub fn carried_from(a: &StockModel, frame: &crate::cmd::cam::StockFrame, thickness: f64, mirrors_y: bool, setup: u8) -> Option<Self> {
        if a.carried() {
            return None;
        }
        Self::carried_from_cut(&a.field, frame, thickness, mirrors_y, setup)
    }

    /// **4th-axis multi-index stock projection**: build the remaining stock at rotary angle
    /// `target_a` after replaying every earlier rotary setup `(prev_a, prev_field)`.
    ///
    /// Projects every column `(x, y_t)` at `target_a` through the 3D cross-section of the blank
    /// and every prior setup's cut height-map (rotated around the X rotary axis using the exact
    /// convention of `cam::face::rotated_body_about`), producing both the remaining top surface
    /// (`field`) and the remaining bottom extent (`floor`). This lets `cam.plan` plan any number
    /// of indexed rotary setups (`A0`, `A90`, `A180`, `A270`, or arbitrary angles) without
    /// re-cutting material already removed at earlier indexes.
    pub fn carried_from_rotary(
        job: &crate::cmd::cam::CamJob,
        prior: &[(f64, Field)],
        target_a: f64,
        setup: u8,
    ) -> Self {
        Self::project_rotary(job, prior, target_a, setup, PLAN_CELL_MM)
    }

    pub(crate) fn project_rotary(
        job: &crate::cmd::cam::CamJob, prior: &[(f64, Field)], target_a: f64, setup: u8, cell: f64,
    ) -> Self {
        Self::project_in_frame(job, prior, target_a, setup, cell, RotaryFrame::configured(job))
    }

    pub(crate) fn project_in_frame(
        job: &crate::cmd::cam::CamJob, prior: &[(f64, Field)], target_a: f64, setup: u8, cell: f64, frame: RotaryFrame,
    ) -> Self {
        let mut out = StockModel::blank_at(job, target_a, cell, frame);
        let is_cyl = job.blank_section().is_none_or(|s| !s.is_bar());
        let size = frame.size;
        let thickness = size[2].max(1e-3);
        let axis_depth = (-frame.axis_z).clamp(0.0, thickness);
        let r_cyl = job.stock.size[1].min(job.stock.size[2]) * 0.5;
        let [ox, oy] = job
            .setup
            .rotary
            .as_ref()
            .map_or([0.0, 0.0], |r| r.centre);
        let mut aligned_prior: Vec<(bool, &Field)> = Vec::new();
        let mut oblique_prior: Vec<(f64, f64, &Field)> = Vec::new();
        for &(pa, ref f) in prior {
            let da = (pa - target_a).rem_euclid(360.0);
            if da <= 1e-3 || (360.0 - da).abs() <= 1e-3 {
                aligned_prior.push((false, f));
            } else if (da - 180.0).abs() <= 1e-3 {
                aligned_prior.push((true, f));
            } else {
                let (s, c) = (pa - target_a).to_radians().sin_cos();
                oblique_prior.push((s, c, f));
            }
        }

        let (nx, ny) = (out.field.nx, out.field.ny);
        let mut floor = out.field.clone();
        floor.depth.fill(0.0);
        floor.stock = thickness;
        let sample_prior_cell = |pf: &Field, x: f64, y_p: f64| -> usize {
            let [pcw, pch] = pf.cell_size();
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let pi = (((x + pf.width * 0.5) / pcw).floor().clamp(0.0, (pf.nx.saturating_sub(1)) as f64)) as usize;
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let pj = (((y_p + pf.height * 0.5) / pch).floor().clamp(0.0, (pf.ny.saturating_sub(1)) as f64)) as usize;
            pj * pf.nx + pi
        };

        let (mut sa, mut ca) = target_a.to_radians().sin_cos();
        if sa.abs() < 1e-12 {
            sa = 0.0;
        }
        if ca.abs() < 1e-12 {
            ca = 0.0;
        }
        let (s0, c0) = (-sa, ca);
        let rect_sec = job.blank_section().filter(|s| s.is_bar());
        out.field.blank_section = if is_cyl {
            Some(crate::cmd::cam_field::BlankSectionConstraint::Cylinder {
                axis_depth,
                y_c: ox * c0 + oy * s0,
                z_c: -ox * s0 + oy * c0,
                radius: r_cyl + 1e-4,
            })
        } else {
            rect_sec.map(|sec| crate::cmd::cam_field::BlankSectionConstraint::Rect {
                axis_depth,
                sa,
                ca,
                cy: sec.centre[0],
                cz: sec.centre[1],
                hw: sec.width * 0.5 + 1e-5,
                hh: sec.height * 0.5 + 1e-5,
            })
        };
        let clip_linear_slab = |z_lo: f64, z_hi: f64, coeff: f64, offset: f64, half: f64| -> Option<(f64, f64)> {
            if coeff.abs() <= 1e-12 {
                if offset.abs() <= half { Some((z_lo, z_hi)) } else { None }
            } else {
                let t1 = (-half - offset) / coeff;
                let t2 = (half - offset) / coeff;
                let lo = z_lo.max(t1.min(t2));
                let hi = z_hi.min(t1.max(t2));
                if hi > lo + 1e-6 { Some((lo, hi)) } else { None }
            }
        };

        // Exact 2D Sutherland-Hodgman half-plane clip in `(y, z)` space: keeps `ay * y + az * z <= rhs`.
        let clip_poly_hp = |poly: &[(f64, f64)], ay: f64, az: f64, rhs: f64| -> Vec<(f64, f64)> {
            let n = poly.len();
            if n == 0 {
                return Vec::new();
            }
            let mut res: Vec<(f64, f64)> = Vec::with_capacity(n + 2);
            let eval = |p: (f64, f64)| ay * p.0 + az * p.1 - rhs;
            for idx in 0..n {
                let a = poly[idx];
                let b = poly[(idx + 1) % n];
                let da = eval(a);
                let db = eval(b);
                let in_a = da <= 1e-10;
                let in_b = db <= 1e-10;
                if in_a {
                    res.push(a);
                }
                if in_a != in_b {
                    let denom = da - db;
                    if denom.abs() > 1e-15 {
                        let t = (da / denom).clamp(0.0, 1.0);
                        res.push((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
                    }
                }
            }
            res
        };
        let [_tcw_init, tch_init] = out.field.cell_size();
        let half_cell_y = tch_init * 0.5;

        for j in 0..ny {
            // Both the centre ray and the full-cell extrema depend only on Y.
            let y_t = out.field.cell_centre(0, j)[1];
            let y_cell_lo = y_t - half_cell_y;
            let y_cell_hi = y_t + half_cell_y;
            let row_blank = if is_cyl {
                let y_c = ox * c0 + oy * s0;
                let z_c = -ox * s0 + oy * c0;
                let r_eff = r_cyl + 1e-4;
                let dy = y_t - y_c;
                let rem2 = r_eff * r_eff - dy * dy;
                let raster_blank = if rem2 > 0.0 {
                    let dz_cyl = rem2.sqrt();
                    let lo = (axis_depth - (z_c + dz_cyl)).clamp(0.0, thickness);
                    let hi = (axis_depth - (z_c - dz_cyl)).clamp(0.0, thickness);
                    (hi - lo > 1e-5).then_some((lo, hi))
                } else {
                    None
                };
                // R20-P0-03: Exact conservative near/far extrema over ALL `y in [y_cell_lo, y_cell_hi]`:
                // achieved at the closest `y` in the cell to cylinder axis `y_c`!
                let dy_min = if y_c < y_cell_lo {
                    y_cell_lo - y_c
                } else if y_c > y_cell_hi {
                    y_c - y_cell_hi
                } else {
                    0.0
                };
                let rem2_cons = r_eff * r_eff - dy_min * dy_min;
                let cons_blank = if rem2_cons > 0.0 {
                    let dz_max = rem2_cons.sqrt();
                    let lo = (axis_depth - (z_c + dz_max)).clamp(0.0, thickness);
                    let hi = (axis_depth - (z_c - dz_max)).clamp(0.0, thickness);
                    (hi - lo > 1e-5).then_some((lo, hi))
                } else {
                    None
                };
                Some((raster_blank, cons_blank))
            } else if let Some(sec) = rect_sec {
                // R8-P0-04: Exact analytical per-column intersection of the vertical ray at
                // `y_t` with the rotated rectangular/square section in the A0 section frame:
                //   y_0(z_t) =  y_t * ca + z_t * sa  in [cy - hw, cy + hw]
                //   z_0(z_t) = -y_t * sa + z_t * ca  in [cz - hh, cz + hh]
                let hw = sec.width * 0.5 + 1e-5;
                let hh = sec.height * 0.5 + 1e-5;
                let [cy, cz] = sec.centre;
                let z_min = axis_depth - thickness;
                let z_max = axis_depth;
                let raster_blank = clip_linear_slab(z_min, z_max, sa, y_t * ca - cy, hw)
                    .and_then(|(lo, hi)| clip_linear_slab(lo, hi, ca, -y_t * sa - cz, hh))
                    .and_then(|(z1, z2)| {
                        let lo = (axis_depth - z2).clamp(0.0, thickness);
                        let hi = (axis_depth - z1).clamp(0.0, thickness);
                        (hi - lo > 1e-5).then_some((lo, hi))
                    });
                // R20-P0-03: Exact 2D convex polygon clipping of `[y_cell_lo, y_cell_hi] x [z_min, z_max]`
                // against the 4 half-planes of the rotated rectangular section so even a rotated
                // corner peaking inside `(y_cell_lo, y_cell_hi)` is captured with zero error!
                let box_poly = [
                    (y_cell_lo, z_min),
                    (y_cell_hi, z_min),
                    (y_cell_hi, z_max),
                    (y_cell_lo, z_max),
                ];
                let p1 = clip_poly_hp(&box_poly, ca, sa, cy + hw);
                let p2 = clip_poly_hp(&p1, -ca, -sa, -(cy - hw));
                let p3 = clip_poly_hp(&p2, -sa, ca, cz + hh);
                let p4 = clip_poly_hp(&p3, sa, -ca, -(cz - hh));
                let cons_blank = if p4.len() >= 3 {
                    let zc_min = p4.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                    let zc_max = p4.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                    let lo = (axis_depth - zc_max).clamp(0.0, thickness);
                    let hi = (axis_depth - zc_min).clamp(0.0, thickness);
                    (hi - lo > 1e-5).then_some((lo, hi))
                } else {
                    None
                };
                Some((raster_blank, cons_blank))
            } else {
                None
            };
            for i in 0..nx {
                let cell = j * nx + i;
                let x = out.field.cell_centre(i, j)[0];
                let (raster_blank, cons_blank);
                if let Some((raster, conservative)) = row_blank {
                    raster_blank = raster;
                    cons_blank = conservative;
                    out.field.material[cell] = u8::from(raster.is_some());
                } else if out.field.material[cell] == 0 {
                    raster_blank = None;
                    cons_blank = out
                        .field
                        .non_disc_intervals
                        .get(&cell)
                        .and_then(|v| Some((v.first()?.0, v.last()?.1)));
                } else {
                    let lo = out.field.depth[cell].clamp(0.0, thickness);
                    let hi = (lo + out.field.solid).min(thickness);
                    let span = (hi - lo > 1e-5).then_some((lo, hi));
                    raster_blank = span;
                    cons_blank = span;
                }

                if raster_blank.is_none() && cons_blank.is_none() {
                    out.field.material[cell] = 0;
                    out.field.depth[cell] = thickness;
                    floor.depth[cell] = 0.0;
                    out.field.non_disc_intervals.remove(&cell);
                    continue;
                }

                let (mut cur_lo, mut cur_hi) = raster_blank.unwrap_or((thickness, 0.0));
                let (blank_cons_lo, blank_cons_hi) = cons_blank.unwrap_or((cur_lo, cur_hi));
                let cons_differs_from_raster = match (raster_blank, cons_blank) {
                    (Some((rlo, rhi)), Some((clo, chi))) => {
                        (rlo - clo).abs() > 1e-4 || (rhi - chi).abs() > 1e-4
                    }
                    (None, Some(_)) => true,
                    _ => false,
                };
                // R15-P0-02..04 & R20-P0-03: Initialize conservative `nd_intervals` from the exact
                // full-cell blank extrema `(blank_cons_lo, blank_cons_hi)` BEFORE aligned AND oblique
                // prior clipping whenever full-cell blank bounds exceed cell-center raster bounds
                // or whenever any oblique prior exists!
                let mut nd_intervals: Option<Vec<(f64, f64)>> =
                    if (cons_differs_from_raster || !oblique_prior.is_empty())
                        && blank_cons_hi > blank_cons_lo + 1e-5
                    {
                        Some(vec![(blank_cons_lo, blank_cons_hi)])
                    } else {
                        None
                    };
                let mut raster_wiped = raster_blank.is_none();
                for &(is_180, pf) in &aligned_prior {
                    let y_p = if is_180 { -y_t } else { y_t };
                    let pcell = sample_prior_cell(pf, x, y_p);
                    let pf_nd_opt = pf.non_disc_intervals.get(&pcell);
                    if pf.material[pcell] == 0 {
                        raster_wiped = true;
                        cur_lo = thickness;
                        cur_hi = 0.0;
                        if pf_nd_opt.is_none() {
                            nd_intervals = None;
                            break;
                        }
                    }
                    let pd = pf.depth[pcell].clamp(0.0, thickness);
                    let prev_cur_lo = cur_lo;
                    let prev_cur_hi = cur_hi;
                    if !raster_wiped {
                        if is_180 {
                            let cut_top_in_target = (2.0 * axis_depth - pd).clamp(0.0, thickness);
                            cur_hi = cur_hi.min(cut_top_in_target);
                        } else {
                            cur_lo = cur_lo.max(pd);
                        }
                    }
                    if let Some(pf_nd) = pf_nd_opt {
                        let cur_nd = nd_intervals.get_or_insert_with(|| {
                            if prev_cur_hi > prev_cur_lo + 1e-5 {
                                vec![(prev_cur_lo, prev_cur_hi)]
                            } else {
                                Vec::new()
                            }
                        });
                        let mapped: Vec<(f64, f64)> = if is_180 {
                            let mut v: Vec<(f64, f64)> = pf_nd
                                .iter()
                                .rev()
                                .filter_map(|&(lo, hi)| {
                                    let a = (2.0 * axis_depth - hi).clamp(0.0, thickness);
                                    let b = (2.0 * axis_depth - lo).clamp(0.0, thickness);
                                    (b - a > 1e-5).then_some((a, b))
                                })
                                .collect();
                            v.sort_by(|x, y| x.0.total_cmp(&y.0));
                            v
                        } else {
                            pf_nd
                                .iter()
                                .filter_map(|&(lo, hi)| {
                                    let a = lo.clamp(0.0, thickness);
                                    let b = hi.clamp(0.0, thickness);
                                    (b - a > 1e-5).then_some((a, b))
                                })
                                .collect()
                        };
                        *cur_nd = Self::intersect_interval_sets(cur_nd, &mapped);
                    } else if let Some(cur_nd) = nd_intervals.as_mut() {
                        let mask = if is_180 {
                            let cut_top = (2.0 * axis_depth - pd).clamp(0.0, thickness);
                            vec![(0.0, cut_top)]
                        } else {
                            vec![(pd, thickness)]
                        };
                        *cur_nd = Self::intersect_interval_sets(cur_nd, &mask);
                    }
                }
                let raster_empty = raster_wiped || cur_hi <= cur_lo + 1e-4;
                let nd_empty = nd_intervals.as_ref().is_none_or(|v| v.is_empty());
                if raster_empty && nd_empty {
                    out.field.depth[cell] = thickness;
                    floor.depth[cell] = 0.0;
                    continue;
                }

                // R4-P0-04, R15-P0-04 & R19-P0-01: Exact analytical interval clipping for oblique
                // rotary projections.
                // - When `conservative == false` (raster): evaluates at cell center `(x, y_t)`.
                // - When `conservative == true` (non-disc upper bound): evaluates exact interval
                //   arithmetic over the ENTIRE target cell `[x - hx, x + hx] x [y_t - hy, y_t + hy]`
                //   so a depth `d` is subtracted ONLY if EVERY `(sx, sy)` in the target cell lies
                //   inside a removed band of its prior cell `(pi, pj)`. This provably preserves
                //   both non-grid-aligned A0 steps (e.g. 4.90 mm -> 0.10 mm surviving strip in A90)
                //   AND arbitrary sub-cell surviving ribs at any rotation angle!
                let [tcw, tch] = out.field.cell_size();
                let cell_hx = (tcw * 0.5 - 2e-4).max(0.0);
                let cell_hy = (tch * 0.5 - 2e-4).max(0.0);
                let clip_oblique = |mut intervals: Vec<(f64, f64)>, conservative: bool| -> Vec<(f64, f64)> {
                    if oblique_prior.is_empty() || intervals.is_empty() {
                        return intervals;
                    }
                    let (x_lo, x_hi, y_lo, y_hi) = if conservative {
                        (x - cell_hx, x + cell_hx, y_t - cell_hy, y_t + cell_hy)
                    } else {
                        (x, x, y_t, y_t)
                    };
                    for &(s, c, pf) in &oblique_prior {
                        if intervals.is_empty() {
                            break;
                        }
                        let [pcw, pch] = pf.cell_size();
                        let max_i = pf.nx.saturating_sub(1);
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let pi_lo = (((x_lo + pf.width * 0.5) / pcw).floor().clamp(0.0, max_i as f64)) as usize;
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let pi_hi = (((x_hi + pf.width * 0.5) / pcw).floor().clamp(0.0, max_i as f64)) as usize;
                        let y0_a = y_lo * c - axis_depth * s;
                        let y0_b = y_hi * c - axis_depth * s;
                        let y0_min = y0_a.min(y0_b);
                        let y0_max = y0_a.max(y0_b);
                        let p0_a = axis_depth * (1.0 - c) - y_lo * s;
                        let p0_b = axis_depth * (1.0 - c) - y_hi * s;
                        let p0_min = p0_a.min(p0_b);
                        let p0_max = p0_a.max(p0_b);
                        let mut next_intervals: Vec<(f64, f64)> = Vec::with_capacity(intervals.len() * 2);

                        // Helper: sub-interval of `[lo, hi]` where `[p0_min + c*d, p0_max + c*d] ⊆ [ra, rb]`.
                        let p_slab_contained = |lo: f64, hi: f64, ra: f64, rb: f64| -> (f64, f64) {
                            if c.abs() <= 1e-9 {
                                if p0_min >= ra && p0_max <= rb { (lo, hi) } else { (hi, lo) }
                            } else if c > 0.0 {
                                (lo.max((ra - p0_min) / c), hi.min((rb - p0_max) / c))
                            } else {
                                (lo.max((rb - p0_max) / c), hi.min((ra - p0_min) / c))
                            }
                        };

                        for (a, b) in intervals {
                            let mut splits: Vec<f64> = Vec::new();
                            splits.push(a);
                            splits.push(b);
                            if s.abs() > 1e-9 && pch > 1e-9 {
                                let y_endpoints = [y0_min + s * a, y0_min + s * b, y0_max + s * a, y0_max + s * b];
                                let y_min = y_endpoints.iter().copied().fold(f64::INFINITY, f64::min);
                                let y_max = y_endpoints.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                                #[allow(clippy::cast_possible_truncation)]
                                let j_lo = ((y_min + pf.height * 0.5) / pch).floor() as isize;
                                #[allow(clippy::cast_possible_truncation)]
                                let j_hi = ((y_max + pf.height * 0.5) / pch).ceil() as isize;
                                let max_j = pf.ny as isize;
                                for j in j_lo.max(1)..=j_hi.min(max_j - 1) {
                                    #[allow(clippy::cast_precision_loss)]
                                    let y_row = -pf.height * 0.5 + (j as f64) * pch;
                                    for y0_bound in [y0_min, y0_max] {
                                        let d_cross = (y_row - y0_bound) / s;
                                        if d_cross > a + 1e-9 && d_cross < b - 1e-9 {
                                            splits.push(d_cross);
                                        }
                                    }
                                }
                            }
                            splits.sort_by(f64::total_cmp);

                            for w in splits.windows(2) {
                                let (u, v) = (w[0], w[1]);
                                if v - u <= 1e-9 {
                                    continue;
                                }
                                let mid = 0.5 * (u + v);
                                let y_mid_lo = y0_min + s * mid;
                                let y_mid_hi = y0_max + s * mid;
                                let max_j = pf.ny.saturating_sub(1);
                                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                                let pj_lo = (((y_mid_lo + pf.height * 0.5) / pch).floor().clamp(0.0, max_j as f64)) as usize;
                                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                                let pj_hi = (((y_mid_hi + pf.height * 0.5) / pch).floor().clamp(0.0, max_j as f64)) as usize;

                                let (dom_lo, dom_hi) = p_slab_contained(u, v, 0.0, thickness);
                                if dom_hi <= dom_lo + 1e-9 {
                                    next_intervals.push((u, v));
                                    continue;
                                }

                                // Compute the INTERSECTION of guaranteed-removed `d`-intervals across
                                // every touched prior cell `(pi, pj)` in `[pi_lo..=pi_hi] x [pj_lo..=pj_hi]`.
                                let mut all_removed: Vec<(f64, f64)> = vec![(dom_lo, dom_hi)];
                                'cells: for pj in pj_lo..=pj_hi {
                                    for pi in pi_lo..=pi_hi {
                                        let pcell = pj * pf.nx + pi;
                                        // R21-P0-01: Check explicit conservative `non_disc_intervals`
                                        // BEFORE `pf.material[pcell] == 0` so boundary cells whose
                                        // raster center fell outside a bar still retain surviving stock!
                                        let cell_removed: Vec<(f64, f64)> = if conservative
                                            && let Some(nd_spans) = pf.non_disc_intervals.get(&pcell)
                                        {
                                            let mut rem_d: Vec<(f64, f64)> = Vec::new();
                                            let mut cur_d = 0.0_f64;
                                            for &(slo, shi) in nd_spans {
                                                if slo - cur_d > 1e-4 {
                                                    let (r_lo, r_hi) = p_slab_contained(dom_lo, dom_hi, cur_d, slo - 1e-4);
                                                    if r_hi > r_lo + 1e-9 {
                                                        rem_d.push((r_lo, r_hi));
                                                    }
                                                }
                                                cur_d = cur_d.max(shi);
                                            }
                                            if thickness - cur_d > 1e-4 {
                                                let (r_lo, r_hi) = p_slab_contained(dom_lo, dom_hi, cur_d + 1e-4, thickness);
                                                if r_hi > r_lo + 1e-9 {
                                                    rem_d.push((r_lo, r_hi));
                                                }
                                            }
                                            rem_d.sort_by(|x, y| x.0.total_cmp(&y.0));
                                            rem_d
                                        } else if pf.material[pcell] == 0 {
                                            vec![(dom_lo, dom_hi)]
                                        } else {
                                            let thresh = pf.depth[pcell] - 1e-4;
                                            let (r_lo, r_hi) = p_slab_contained(dom_lo, dom_hi, -1e9, thresh);
                                            if r_hi > r_lo + 1e-9 {
                                                vec![(r_lo, r_hi)]
                                            } else {
                                                Vec::new()
                                            }
                                        };
                                        all_removed = Self::intersect_interval_sets(&all_removed, &cell_removed);
                                        if all_removed.is_empty() {
                                            break 'cells;
                                        }
                                    }
                                }

                                // Subtract `all_removed` from `(u, v)`.
                                let mut pieces = vec![(u, v)];
                                let mut next_p: Vec<(f64, f64)> = Vec::new();
                                for (r_lo, r_hi) in all_removed {
                                    next_p.clear();
                                    for (pa, pb) in pieces.drain(..) {
                                        if r_hi <= pa + 1e-9 || r_lo >= pb - 1e-9 {
                                            next_p.push((pa, pb));
                                        } else {
                                            if r_lo > pa + 1e-9 {
                                                next_p.push((pa, r_lo));
                                            }
                                            if r_hi < pb - 1e-9 {
                                                next_p.push((r_hi, pb));
                                            }
                                        }
                                    }
                                    std::mem::swap(&mut pieces, &mut next_p);
                                    if pieces.is_empty() {
                                        break;
                                    }
                                }
                                next_intervals.extend(pieces);
                            }
                        }
                        next_intervals.sort_by(|x, y| x.0.total_cmp(&y.0));
                        let mut merged: Vec<(f64, f64)> = Vec::with_capacity(next_intervals.len());
                        for (lo, hi) in next_intervals {
                            if hi - lo <= 1e-9 {
                                continue;
                            }
                            if let Some(last) = merged.last_mut()
                                && lo <= last.1 + 1e-7
                            {
                                last.1 = last.1.max(hi);
                            } else {
                                merged.push((lo, hi));
                            }
                        }
                        intervals = merged;
                    }
                    intervals
                };

                let clamped: Vec<(f64, f64)> = if raster_empty {
                    Vec::new()
                } else {
                    clip_oblique(vec![(cur_lo, cur_hi)], false)
                        .into_iter()
                        .filter_map(|(lo, hi)| {
                            let a = lo.clamp(cur_lo, cur_hi).clamp(0.0, thickness);
                            let b = hi.clamp(cur_lo, cur_hi).clamp(0.0, thickness);
                            if b - a > 1e-5 { Some((a, b)) } else { None }
                        })
                        .collect()
                };
                if clamped.len() == 1 {
                    let (top_d, bot_d) = clamped[0];
                    out.field.depth[cell] = top_d;
                    floor.depth[cell] = bot_d;
                } else if clamped.len() > 1 {
                    let top_d = clamped[0].0;
                    let deepest_bot = clamped.last().map_or(top_d, |&(_, b)| b);
                    out.field.depth[cell] = top_d;
                    floor.depth[cell] = deepest_bot;
                    out.split_intervals.insert(cell, clamped.clone());
                } else {
                    out.field.depth[cell] = thickness;
                    floor.depth[cell] = 0.0;
                }

                if let Some(nd_raw) = nd_intervals {
                    let nd_clipped: Vec<(f64, f64)> = clip_oblique(nd_raw, true)
                        .into_iter()
                        .filter_map(|(lo, hi)| {
                            let a = lo.clamp(blank_cons_lo, blank_cons_hi).clamp(0.0, thickness);
                            let b = hi.clamp(blank_cons_lo, blank_cons_hi).clamp(0.0, thickness);
                            if b - a > 1e-5 { Some((a, b)) } else { None }
                        })
                        .collect();
                    if !nd_clipped.is_empty() && nd_clipped != clamped {
                        out.field.non_disc_intervals.insert(cell, nd_clipped);
                    } else {
                        out.field.non_disc_intervals.remove(&cell);
                    }
                } else {
                    out.field.non_disc_intervals.remove(&cell);
                }
            }
        }
        // R12-P1-05, R16-P0-01 & R17-P0-02: Preserve analytical holes, swept cuts, and region
        // cuts across BOTH aligned (0° / 180°) AND oblique (90° / 45° / 270° / ...) rotary setups!
        for &(is_180, pf) in &aligned_prior {
            let clip_base = out.field.clip_regions.len();
            for reg in &pf.clip_regions {
                out.field.clip_regions.push(mirror_region(reg, false, is_180));
            }
            for &([x, y], r, d_lo, d_hi) in &pf.subcell_holes {
                let (ty, lo, hi) = if is_180 {
                    (
                        -y,
                        (2.0 * axis_depth - d_hi).clamp(0.0, thickness),
                        (2.0 * axis_depth - d_lo).clamp(0.0, thickness),
                    )
                } else {
                    (y, d_lo.clamp(0.0, thickness), d_hi.clamp(0.0, thickness))
                };
                if hi - lo > 1e-5 {
                    out.field.subcell_holes.push(([x, ty], r, lo, hi));
                }
            }
            for cut in &pf.subcell_capsules {
                if let Some(mut tc) = cut.transformed_rotary_aligned(is_180, axis_depth, thickness) {
                    tc.clip_idx = tc.clip_idx.map(|i| i + clip_base);
                    out.field.push_swept_cut(tc);
                }
            }
            for (reg, d_lo, d_hi) in &pf.subcell_regions {
                let (lo, hi) = if is_180 {
                    (
                        (2.0 * axis_depth - d_hi).clamp(0.0, thickness),
                        (2.0 * axis_depth - d_lo).clamp(0.0, thickness),
                    )
                } else {
                    (d_lo.clamp(0.0, thickness), d_hi.clamp(0.0, thickness))
                };
                if hi - lo > 1e-5 {
                    out.field.subcell_regions.push((mirror_region(reg, false, is_180), lo, hi));
                }
            }
        }
        for &(s, c, pf) in &oblique_prior {
            if pf.subcell_holes.is_empty() && pf.subcell_capsules.is_empty() && pf.subcell_regions.is_empty() {
                continue;
            }
            let clip_base = out.field.clip_regions.len();
            for reg in &pf.clip_regions {
                out.field.clip_regions.push(reg.clone());
            }
            for &([hx, hy], hr, d_lo, d_hi) in &pf.subcell_holes {
                if hr > 1e-6 && d_hi - d_lo > 1e-5 {
                    out.field.oblique_cuts.push(crate::cmd::cam_field::ObliqueCut {
                        sin_d: s,
                        cos_d: c,
                        axis_depth,
                        cut: crate::cmd::cam_field::SweptCut::flat_const([hx, hy], [hx, hy], hr, d_lo, d_hi),
                    });
                }
            }
            for &cap in &pf.subcell_capsules {
                let mut sc = cap;
                sc.clip_idx = sc.clip_idx.map(|i| i + clip_base);
                out.field.oblique_cuts.push(crate::cmd::cam_field::ObliqueCut {
                    sin_d: s,
                    cos_d: c,
                    axis_depth,
                    cut: sc,
                });
            }
            for (reg, d_lo, d_hi) in &pf.subcell_regions {
                if !reg.is_empty() && d_hi - d_lo > 1e-5 {
                    out.field.oblique_regions.push(crate::cmd::cam_field::ObliqueRegion {
                        sin_d: s,
                        cos_d: c,
                        axis_depth,
                        region: reg.clone(),
                        d_lo: *d_lo,
                        d_hi: *d_hi,
                    });
                }
            }
        }
        out.floor = Some(floor);
        if prior.is_empty() {
            out.origin = StockOrigin::Blank;
        } else {
            out.origin = StockOrigin::Carried {
                setup,
                thickness,
                words: format!(
                    "4th-axis rotary stock at A{target_a:.0}°, {:.2} × {:.2} × {:.2} mm, projected from {} prior index(es)",
                    size[0],
                    size[1],
                    thickness,
                    prior.len()
                ),
            };
        }
        out
    }

    /// Whether this stock is a previous setup's work rather than a blank.
    pub fn carried(&self) -> bool {
        matches!(self.origin, StockOrigin::Carried { .. })
    }

    /// Where this stock came from, and the sentence that says so.
    pub fn origin(&self) -> &StockOrigin {
        &self.origin
    }

    /// **Restate where this stock came from**, when the dimensions alone would overstate what has
    /// been cut: a carried stock whose predecessor holds no operation yet is the blank turned over,
    /// and calling it "setup a's cut stock" would be a claim about a cut nobody has made.
    pub fn restate(&mut self, words: String) {
        if let StockOrigin::Carried { words: at, .. } = &mut self.origin {
            *at = words;
        }
    }

    /// **What this stock is, in words** — the sentence the proposal and the setup sheet print, so
    /// the operator can hold the plate in his hand and check it against the screen.
    ///
    /// A blank says so with its own size, because a two-sided job's first page and second page
    /// print the same sentence in the same place: "the job's blank" and "setup a's cut stock,
    /// turned over …" are the two answers, and a page that prints neither leaves the operator
    /// guessing which block the depths were measured from.
    pub fn words(&self) -> String {
        match &self.origin {
            StockOrigin::Blank => format!(
                "the job's blank, {:.2} × {:.2} × {:.2} mm, uncut: this is the first setup, so every depth on it is measured from the blank's own top",
                self.field.width, self.field.height, self.field.stock
            ),
            StockOrigin::Carried { words, .. } => words.clone(),
        }
    }

    /// R10-P2-01: Zero-allocation visitor over every surviving physical material depth interval
    /// `[lo, hi]` (mm below stock top) in cell `idx`, clipped against cuts on this setup.
    pub fn for_each_cell_interval(&self, idx: usize, mut f: impl FnMut(f64, f64)) {
        if idx >= self.field.depth.len() || self.field.material.get(idx).copied().unwrap_or(0) == 0 {
            return;
        }
        let stock = self.field.stock;
        let cut_d = self.field.depth[idx].clamp(0.0, stock);
        if let Some(spans) = self.split_intervals.get(&idx) {
            for &(lo, hi) in spans {
                let a = lo.max(cut_d).clamp(0.0, stock);
                let b = hi.clamp(0.0, stock);
                if b - a > 1e-5 {
                    f(a, b);
                }
            }
            return;
        }
        let end = self.floor_at_cell(idx).clamp(0.0, stock);
        if end - cut_d > 1e-5 {
            f(cut_d, end);
        }
    }

    /// R9-P0-04: Exact surviving physical material depth intervals `[lo, hi]` (mm below stock top)
    /// in cell `idx`, clipped against any cuts made on this setup. Ordinary single-interval columns
    /// return 0 or 1 interval directly; split rotary columns return all surviving separated spans.
    pub fn cell_intervals(&self, idx: usize) -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        self.for_each_cell_interval(idx, |a, b| out.push((a, b)));
        out
    }

    /// Total surviving material thickness in cell `idx`, mm (summing exact disjoint intervals when
    /// split so internal voids never count as solid thickness).
    pub fn remaining_at_cell(&self, idx: usize) -> f64 {
        if idx >= self.field.depth.len() || self.field.material.get(idx).copied().unwrap_or(0) == 0 {
            return 0.0;
        }
        let stock = self.field.stock;
        let cut_d = self.field.depth[idx].clamp(0.0, stock);
        if let Some(spans) = self.split_intervals.get(&idx) {
            return spans
                .iter()
                .map(|&(lo, hi)| (hi.clamp(0.0, stock) - lo.max(cut_d).clamp(0.0, stock)).max(0.0))
                .sum();
        }
        let end = self.floor_at_cell(idx).clamp(0.0, stock);
        (end - cut_d).max(0.0)
    }

    /// Reconcile any sparse split rotary columns after `self.field.depth` advances: clips each
    /// stored interval against the near-side cut depth so cutting through a near web advances the
    /// near surface to the next intact far web instead of erasing the separated far web!
    fn reconcile_split_intervals(&mut self) {
        if self.split_intervals.is_empty() {
            return;
        }
        let stock = self.field.stock;
        let keys: Vec<usize> = self.split_intervals.keys().copied().collect();
        for idx in keys {
            let cut_d = self.field.depth.get(idx).copied().unwrap_or(stock).clamp(0.0, stock);
            let Some(spans) = self.split_intervals.get(&idx) else { continue };
            let remaining: Vec<(f64, f64)> = spans
                .iter()
                .filter_map(|&(lo, hi)| {
                    let a = lo.max(cut_d).clamp(0.0, stock);
                    let b = hi.clamp(0.0, stock);
                    if b - a > 1e-5 { Some((a, b)) } else { None }
                })
                .collect();
            match remaining.len() {
                0 => {
                    self.split_intervals.remove(&idx);
                    if let Some(d) = self.field.depth.get_mut(idx) {
                        *d = stock;
                    }
                    if let Some(fl) = self.floor.as_mut()
                        && let Some(fd) = fl.depth.get_mut(idx)
                    {
                        *fd = 0.0;
                    }
                }
                1 => {
                    let (a, b) = remaining[0];
                    self.split_intervals.remove(&idx);
                    if let Some(d) = self.field.depth.get_mut(idx) {
                        *d = a;
                    }
                    if let Some(fl) = self.floor.as_mut()
                        && let Some(fd) = fl.depth.get_mut(idx)
                    {
                        *fd = b;
                    }
                }
                _ => {
                    let top_d = remaining[0].0;
                    let bot_d = remaining.last().map_or(top_d, |&(_, b)| b);
                    if let Some(d) = self.field.depth.get_mut(idx) {
                        *d = top_d;
                    }
                    if let Some(fl) = self.floor.as_mut()
                        && let Some(fd) = fl.depth.get_mut(idx)
                    {
                        *fd = bot_d;
                    }
                    self.split_intervals.insert(idx, remaining);
                }
            }
        }
    }

    /// How thick the material stands at `(x, y)`, mm: total surviving thickness across all intact
    /// depth bands in this column. Zero where there is nothing left to cut.
    pub fn material_at(&self, x: f64, y: f64) -> f64 {
        if self.field.nx == 0 || self.field.ny == 0 {
            return 0.0;
        }
        self.remaining_at_cell(self.cell(x, y))
    }

    /// The **thickest** material anywhere inside `region`, mm: the material a cut reaching to a
    /// single depth has to get down through. `0.0` when there is nothing left in it at all —
    /// the feature is already open — and also when the region covers no cell, which is the
    /// conservative direction for a depth and the honest one for an emptiness test that a caller
    /// must not read as "gone".
    /// True when this stock carries one or more split rotary columns separated by internal voids
    /// (so single-band `field_on` projections omit deeper disjoint webs).
    pub fn has_split_columns(&self) -> bool {
        !self.split_intervals.is_empty()
    }

    /// Exact 2D distance from point `p` to segment `[a, b]`.
    fn point_seg_dist(p: P2, a: [f64; 2], b: [f64; 2]) -> f64 {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 0.0 {
            (((p.x - a[0]) * dx + (p.y - a[1]) * dy) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p.x - (a[0] + dx * t)).hypot(p.y - (a[1] + dy * t))
    }

    /// Conservative top cut depth of cell `idx`, mm below stock top (R16-P0-04): returns the
    /// shallowest surviving conservative interval start when `non_disc_intervals` holds a partial-
    /// cell override so `stock_open_below` never claims a micro-drilled cell is completely open!
    pub fn conservative_depth_at_cell(&self, idx: usize) -> f64 {
        if idx >= self.field.depth.len() {
            return 0.0;
        }
        if let Some(spans) = self.field.non_disc_intervals.get(&idx) {
            return spans.first().map_or(self.field.stock, |&(lo, _)| lo).max(0.0);
        }
        self.field.depth[idx].max(0.0)
    }

    /// Pre-filter analytical holes and guaranteed-cylinder swept cuts against `region.bounds()`
    /// once per region query (R17-P1-04).
    fn region_candidate_obstacles(
        &self,
        region: &Region,
    ) -> (Vec<([f64; 2], f64, f64, f64)>, Vec<([f64; 2], [f64; 2], f64, f64, f64, Option<usize>)>) {
        let Some(b) = region.bounds() else {
            return (Vec::new(), Vec::new());
        };
        let [cw, ch] = self.field.cell_size();
        let pad_x = cw + 1e-4;
        let pad_y = ch + 1e-4;
        let holes = self
            .field
            .subcell_holes
            .iter()
            .copied()
            .filter(|&([hx, hy], hr, _, _)| {
                hx + hr >= b.min.x - pad_x
                    && hx - hr <= b.max.x + pad_x
                    && hy + hr >= b.min.y - pad_y
                    && hy - hr <= b.max.y + pad_y
            })
            .collect();
        let caps = self
            .field
            .subcell_capsules
            .iter()
            .filter_map(|cut| {
                let (cr, d_lo, d_hi) = cut.guaranteed_cyl()?;
                let min_x = cut.a[0].min(cut.b[0]) - cr;
                let max_x = cut.a[0].max(cut.b[0]) + cr;
                let min_y = cut.a[1].min(cut.b[1]) - cr;
                let max_y = cut.a[1].max(cut.b[1]) + cr;
                (max_x >= b.min.x - pad_x
                    && min_x <= b.max.x + pad_x
                    && max_y >= b.min.y - pad_y
                    && min_y <= b.max.y + pad_y)
                    .then_some((cut.a, cut.b, cr, d_lo, d_hi, cut.clip_idx))
            })
            .collect();
        (holes, caps)
    }

    /// A conservative interval is only a possible survivor. For a bevel's
    /// backing point, also rule out each physical cut, including subcell cuts.
    pub(crate) fn cad_backing_at(&self, p: P2, crest: f64) -> bool {
        use crate::cmd::cam_field::{CutPtClass, SweptCut};
        let f = &self.field;
        let depth = crest + 0.01; // just under the top, off the facing plane
        if !(p.x.abs() < f.width * 0.5 && p.y.abs() < f.height * 0.5 && depth.is_finite())
            || f.blank_section.is_some_and(|section| !section.contains_yz(p.y, depth))
        {
            return false;
        }
        let mut solid = false;
        self.for_each_non_disc_cell_interval(self.cell(p.x, p.y), |lo, hi| solid |= lo < depth && depth < hi);
        if !solid {
            return false;
        }
        let survives = |c: &SweptCut, y: f64, d: f64| {
            c.classify_3d_pt(p.x, y, d) == CutPtClass::Survives
                || c.clip_idx.is_some_and(|i| f.clip_regions.get(i).is_some_and(|r| !region_contains_closed(r, P2::new(p.x, y))))
        };
        let source = |axis: f64, cos: f64, sin: f64| {
            (p.y * cos + (depth - axis) * sin, axis + (depth - axis) * cos - p.y * sin)
        };
        !f.subcell_holes.iter().any(|&([x, y], r, lo, hi)| lo <= depth && depth <= hi && (p.x - x).hypot(p.y - y) <= r)
            && !f.subcell_regions.iter().any(|(r, lo, hi)| *lo <= depth && depth <= *hi && region_contains_closed(r, p))
            && f.subcell_capsules.iter().all(|c| survives(c, p.y, depth))
            && f.oblique_cuts.iter().all(|o| {
                let (y, d) = source(o.axis_depth, o.cos_d, o.sin_d);
                survives(&o.cut, y, d)
            })
            && !f.oblique_regions.iter().any(|o| {
                let (y, d) = source(o.axis_depth, o.cos_d, o.sin_d);
                o.d_lo <= d && d <= o.d_hi && region_contains_closed(&o.region, P2::new(p.x, y))
            })
    }

    /// Certify a superset of the cutter footprint in this cell. A cell which
    /// straddles the crest need only be empty on its air side, but stock above
    /// the crest is always an obstruction. Never infer clearance from centres.
    pub(crate) fn cad_air_clear(&self, idx: usize, parent: &Region, hole: bool, crest: f64, depth: f64) -> bool {
        let f = &self.field;
        let [w, h] = f.cell_size();
        let lo = P2::new((idx % f.nx) as f64 * w - f.width * 0.5, (idx / f.nx) as f64 * h - f.height * 0.5);
        let hi = lo + P2::new(w, h);
        let cell = Region::rect(cam_core::geom::Bounds::new(lo, hi));
        if self.conservative_depth_at_cell(idx) < crest - 1e-5 && self.has_material_in_depth_range(&cell, 0., crest) {
            return false;
        }
        let mut spans = Vec::new();
        self.for_each_non_disc_cell_interval(idx, |a, b| {
            if b.min(depth) > a + 1e-6 {
                spans.push((a, b.min(depth)));
            }
        });
        if spans.is_empty() {
            return true;
        }
        let (holes, mut caps) = self.region_candidate_obstacles(&cell);
        caps.extend(holes.into_iter().map(|(p, r, a, b)| (p, p, r, a, b, None)));
        caps.retain(|&(_, _, _, a, b, _)| spans.iter().any(|&(u, v)| a < v && b > u));
        let mut stack = vec![(lo, hi, 0)];
        let mut work = 5_000_000usize;
        let mut cuts = Vec::new();
        while let Some((l, r, level)) = stack.pop() {
            let Some(left) = work.checked_sub(caps.len() + 1) else { return false };
            work = left;
            let m = l.lerp(r, 0.5);
            let half = m.dist(l);
            let signed = parent.clearance(m) * if parent.contains(m) == hole { 1. } else { -1. };
            if signed + half <= 0. {
                continue;
            }
            let corners = [l, r, P2::new(l.x, r.y), P2::new(r.x, l.y)];
            cuts.clear();
            for &(a, b, rad, start, end, clip) in &caps {
                if corners.iter().all(|&p| Self::point_seg_dist(p, a, b) <= rad)
                    && clip.is_none_or(|i| f.clip_regions.get(i).is_some_and(|reg| region_strictly_covers_box_exact(reg, l.x, l.y, r.x, r.y)))
                {
                    cuts.push((start, end));
                    if spans.iter().all(|&(u, v)| start <= u && end >= v) {
                        break;
                    }
                }
            }
            let mut standing = false;
            for &(a, b) in &spans {
                Self::subtract_depth_cuts(a, b, &cuts, |_, _| standing = true);
            }
            if !standing {
                continue;
            }
            if level == 7 {
                // The physical crest can differ from the CAD chord by two
                // sagittas (arc subdivision + guaranteed_cyl contraction).
                // Require a single adjacent full-depth sweep including its
                // clip, not just proximity to the drawing or a centre hit.
                const CREST_MM: f64 = 0.015;
                if signed + half > CREST_MM {
                    return false;
                }
                let witnessed = caps.iter().any(|&(a, b, rad, start, end, clip)| {
                    if start > crest + 1e-6 || end < depth {
                        return false;
                    }
                    let a0 = P2::new(a[0], a[1]);
                    let delta = P2::new(b[0], b[1]) - a0;
                    let foot = a0 + delta * ((m - a0).dot(delta) / delta.dot(delta).max(1e-18)).clamp(0., 1.);
                    let shift = (foot - m).unit() * CREST_MM;
                    parent.contains(m + shift) == hole
                        && corners.iter().all(|&p| Self::point_seg_dist(p + shift, a, b) <= rad)
                        && clip.is_none_or(|i| {
                            f.clip_regions
                                .get(i)
                                .is_some_and(|reg| region_strictly_covers_box_exact(reg, l.x + shift.x, l.y + shift.y, r.x + shift.x, r.y + shift.y))
                        })
                });
                if !witnessed {
                    return false;
                }
                continue;
            }
            stack.extend([
                (l, m, level + 1),
                (m, r, level + 1),
                (P2::new(l.x, m.y), P2::new(m.x, r.y), level + 1),
                (P2::new(m.x, l.y), P2::new(r.x, m.y), level + 1),
            ]);
        }
        true
    }

    /// R16-P0-04 & R17-P0-05: Conservative per-cell `(remaining_thickness, deepest_surviving_depth,
    /// overlaps_depth_range)` for cell `(i, j)` intersected with `region`.
    ///
    /// Uses **geometric coverage proof** (never fixed-point sampling!) to subtract any analytical
    /// cut: because discs and capsules are convex, a single obstacle provably covers 100% of a
    /// rectangular sub-tile `[tx0, tx1] x [ty0, ty1]` IFF all 4 corners lie inside that obstacle
    /// (and inside `clip_regions[ci]` when clipped). Uncovered narrow strips between parallel cuts
    /// (e.g. 0.10 mm webs between r=0.20 feeds) ALWAYS remain conservatively occupied!
    fn conservative_cell_in_region(
        &self,
        i: usize,
        j: usize,
        region: &Region,
        cand_holes: &[([f64; 2], f64, f64, f64)],
        cand_caps: &[([f64; 2], [f64; 2], f64, f64, f64, Option<usize>)],
        range_check: Option<(f64, f64)>,
    ) -> (f64, f64, bool) {
        let f = &self.field;
        let k = j * f.nx + i;
        if !f.non_disc_intervals.contains_key(&k) {
            let mut rem = 0.0_f64;
            let mut deep = 0.0_f64;
            let mut hit = false;
            self.for_each_cell_interval(k, |lo, hi| {
                rem += (hi - lo).max(0.0);
                deep = deep.max(hi);
                if let Some((d_lo, d_hi)) = range_check
                    && hi.min(d_hi) - lo.max(d_lo) > GONE_MM
                {
                    hit = true;
                }
            });
            return (rem, deep, hit);
        }
        let Some(nd_spans) = f.non_disc_intervals.get(&k) else {
            return (0.0, 0.0, false);
        };
        let [cw, ch] = f.cell_size();
        let x0 = -f.width * 0.5 + (i as f64) * cw;
        let y0 = -f.height * 0.5 + (j as f64) * ch;
        let cx = x0 + cw * 0.5;
        let cy = y0 + ch * 0.5;
        let half_w = cw * 0.5;
        let half_h = ch * 0.5;
        let near_holes: Vec<([f64; 2], f64, f64, f64)> = cand_holes
            .iter()
            .copied()
            .filter(|&([hx, hy], hr, _, _)| {
                let dx = ((hx - cx).abs() - half_w).max(0.0);
                let dy = ((hy - cy).abs() - half_h).max(0.0);
                dx.hypot(dy) <= hr + 1e-6
            })
            .collect();
        let near_caps: Vec<([f64; 2], [f64; 2], f64, f64, f64, Option<usize>)> = cand_caps
            .iter()
            .copied()
            .filter(|&([ax, ay], [bx, by], r, _, _, _)| {
                let min_x = ax.min(bx) - r;
                let max_x = ax.max(bx) + r;
                let min_y = ay.min(by) - r;
                let max_y = ay.max(by) + r;
                max_x >= x0 - 1e-6 && min_x <= x0 + cw + 1e-6 && max_y >= y0 - 1e-6 && min_y <= y0 + ch + 1e-6
            })
            .collect();
        let mut best_rem = 0.0_f64;
        let mut best_deep = 0.0_f64;
        let mut any_hit = false;
        let mut cuts: Vec<(f64, f64)> = Vec::new();
        let tw = cw * 0.25;
        let th = ch * 0.25;
        for sy in 0..4 {
            let ty0 = y0 + (sy as f64) * th;
            let ty1 = ty0 + th;
            for sx in 0..4 {
                let tx0 = x0 + (sx as f64) * tw;
                let tx1 = tx0 + tw;
                if !region_overlaps_box_interior(region, tx0, ty0, tx1, ty1) {
                    continue;
                }
                let corners = [
                    P2::new(tx0, ty0),
                    P2::new(tx1, ty0),
                    P2::new(tx0, ty1),
                    P2::new(tx1, ty1),
                ];
                cuts.clear();
                for &([hx, hy], hr, d_lo, d_hi) in &near_holes {
                    if corners.iter().all(|c| (c.x - hx).hypot(c.y - hy) <= hr) {
                        cuts.push((d_lo, d_hi));
                    }
                }
                for &(a, b, r, d_lo, d_hi, clip_idx) in &near_caps {
                    if corners.iter().all(|&c| Self::point_seg_dist(c, a, b) <= r)
                        && clip_idx.is_none_or(|ci| {
                            f.clip_regions
                                .get(ci)
                                .is_some_and(|reg| region_strictly_covers_box_exact(reg, tx0, ty0, tx1, ty1))
                        })
                    {
                        cuts.push((d_lo, d_hi));
                    }
                }
                let mut tile_rem = 0.0_f64;
                let mut tile_deep = 0.0_f64;
                for &(lo, hi) in nd_spans {
                    Self::subtract_depth_cuts(lo, hi, &cuts, |a, b| {
                        tile_rem += (b - a).max(0.0);
                        tile_deep = tile_deep.max(b);
                        if let Some((d_lo, d_hi)) = range_check
                            && b.min(d_hi) - a.max(d_lo) > GONE_MM
                        {
                            any_hit = true;
                        }
                    });
                }
                best_rem = best_rem.max(tile_rem);
                best_deep = best_deep.max(tile_deep);
            }
        }
        (best_rem, best_deep, any_hit)
    }

    /// R18-P0-05: Visit EVERY cell `(i, j)` whose open interior box `[x0, x1] x [y0, y1]`
    /// intersects `region` (including boundary-only cells whose center sits outside `region`!).
    /// Uses exact row-bucketed edge indexing + horizontal scanline parity so dense circular
    /// polygons (e.g. 2,000-vertex rings on 430x430 grids) run in O(|∂region| + nx*ny*log k).
    pub(crate) fn region_intersecting_cells_filtered(
        &self,
        region: &Region,
        mut should_check: impl FnMut(usize, usize) -> bool,
        mut visit: impl FnMut(usize, usize) -> bool,
    ) {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return;
        }
        let Some(b) = region.bounds() else {
            return;
        };
        let [cw, ch] = f.cell_size();
        let hw = f.width * 0.5;
        let hh = f.height * 0.5;
        #[allow(clippy::cast_possible_truncation)]
        let i0 = ((b.min.x + hw) / cw).floor().clamp(0.0, (f.nx.saturating_sub(1)) as f64) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let i1 = ((b.max.x + hw) / cw).floor().clamp(0.0, (f.nx.saturating_sub(1)) as f64) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let j0 = ((b.min.y + hh) / ch).floor().clamp(0.0, (f.ny.saturating_sub(1)) as f64) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let j1 = ((b.max.y + hh) / ch).floor().clamp(0.0, (f.ny.saturating_sub(1)) as f64) as usize;

        let n_rows = j1 - j0 + 1;
        let y_grid_lo = -hh + (j0 as f64) * ch;
        let y_grid_hi = -hh + ((j1 + 1) as f64) * ch;
        let mut row_edges: Vec<Vec<(P2, P2)>> = vec![Vec::new(); n_rows];
        let boxes = region.loop_boxes();
        for (li, lp) in region.loops().iter().enumerate() {
            if let Some(lb) = boxes.get(li)
                && (lb[3] < y_grid_lo - 1e-9 || lb[1] > y_grid_hi + 1e-9)
            {
                continue;
            }
            let n = lp.len();
            if n < 2 {
                continue;
            }
            for k in 0..n {
                let p = lp[k];
                let q = lp[(k + 1) % n];
                let ey0 = p.y.min(q.y);
                let ey1 = p.y.max(q.y);
                if ey1 < y_grid_lo - 1e-9 || ey0 > y_grid_hi + 1e-9 {
                    continue;
                }
                #[allow(clippy::cast_possible_truncation)]
                let rj0 = (((ey0 - 1e-9 + hh) / ch).floor() as isize).clamp(j0 as isize, j1 as isize) as usize;
                #[allow(clippy::cast_possible_truncation)]
                let rj1 = (((ey1 + 1e-9 + hh) / ch).floor() as isize).clamp(j0 as isize, j1 as isize) as usize;
                for rj in rj0..=rj1 {
                    row_edges[rj - j0].push((p, q));
                }
            }
        }

        let mut xs: Vec<f64> = Vec::with_capacity(32);
        for j in j0..=j1 {
            let y0 = -hh + (j as f64) * ch;
            let y1 = y0 + ch;
            let ym = 0.5 * (y0 + y1);
            let edges = &row_edges[j - j0];
            if edges.is_empty() {
                // No edge enters row `j`, so the entire row lies in one connected component of `R² \ ∂region`.
                if region.contains(P2::new(-hw + (i0 as f64 + 0.5) * cw, ym)) {
                    for i in i0..=i1 {
                        if should_check(i, j) && !visit(i, j) {
                            return;
                        }
                    }
                }
                continue;
            }
            xs.clear();
            for &(p, q) in edges {
                if (p.y > ym) != (q.y > ym) {
                    let xi = p.x + (ym - p.y) / (q.y - p.y) * (q.x - p.x);
                    xs.push(xi);
                }
            }
            xs.sort_by(|a, b| a.total_cmp(b));

            for i in i0..=i1 {
                if !should_check(i, j) {
                    continue;
                }
                let x0 = -hw + (i as f64) * cw;
                let x1 = x0 + cw;
                let mut hit = false;
                for &(p, q) in edges {
                    if (p.x > x0 + 1e-12 && p.x < x1 - 1e-12 && p.y > y0 + 1e-12 && p.y < y1 - 1e-12)
                        || seg_intersects_box([p.x, p.y], [q.x, q.y], x0, y0, x1, y1)
                    {
                        hit = true;
                        break;
                    }
                }
                if !hit {
                    let xm = 0.5 * (x0 + x1);
                    hit = (xs.partition_point(|&x| x < xm) & 1) == 1;
                }
                if hit && !visit(i, j) {
                    return;
                }
            }
        }
    }

    pub(crate) fn region_intersecting_cells(&self, region: &Region, mut visit: impl FnMut(usize, usize)) {
        self.region_intersecting_cells_filtered(
            region,
            |_, _| true,
            |i, j| {
                visit(i, j);
                true
            },
        );
    }

    /// R11-P0-05, R16-P0-04, R17-P0-05 & R18-P0-05: Conservative maximum surviving material
    /// thickness inside `region`, mm (enumerating all intersecting cell boxes!).
    pub fn most_material_in(&self, region: &Region) -> f64 {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return 0.0;
        }
        let (cand_holes, cand_caps) = self.region_candidate_obstacles(region);
        let mut most = 0.0_f64;
        self.region_intersecting_cells(region, |i, j| {
            let (rem, _, _) = self.conservative_cell_in_region(i, j, region, &cand_holes, &cand_caps, None);
            most = most.max(rem);
        });
        most
    }

    /// R11-P0-05, R16-P0-04, R17-P0-05 & R18-P0-05: Conservative deepest surviving material bottom
    /// depth inside `region`, mm (enumerating all intersecting cell boxes!).
    pub fn deepest_surviving_depth_in(&self, region: &Region) -> f64 {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return 0.0;
        }
        let (cand_holes, cand_caps) = self.region_candidate_obstacles(region);
        let mut deepest = 0.0_f64;
        self.region_intersecting_cells(region, |i, j| {
            let (_, deep, _) = self.conservative_cell_in_region(i, j, region, &cand_holes, &cand_caps, None);
            deepest = deepest.max(deep);
        });
        deepest
    }

    /// R11-P0-05: Deepest absolute surviving material bottom depth (`hi`, mm below stock top)
    /// under a set of holes `(centre, radius)`.
    /// R13-P0-04: Iterate surviving depth intervals of cell `idx` using conservative non-disc
    /// bounds on any boundary cell that was only partially covered by a `cut_disc` (of ANY radius),
    /// so partial-cell disc cuts never erase disjoint untouched holes sharing the same raster cell.
    /// Exact sorted intersection of two disjoint sorted interval lists `a` and `b`.
    fn intersect_interval_sets(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<(f64, f64)> {
        let mut out: Vec<(f64, f64)> = Vec::new();
        let (mut i, mut j) = (0usize, 0usize);
        while i < a.len() && j < b.len() {
            let lo = a[i].0.max(b[j].0);
            let hi = a[i].1.min(b[j].1);
            if hi - lo > 1e-5 {
                if let Some(last) = out.last_mut()
                    && lo <= last.1 + 1e-6
                {
                    last.1 = last.1.max(hi);
                } else {
                    out.push((lo, hi));
                }
            }
            if a[i].1 < b[j].1 {
                i += 1;
            } else {
                j += 1;
            }
        }
        out
    }

    pub(crate) fn for_each_non_disc_cell_interval(&self, idx: usize, mut visit: impl FnMut(f64, f64)) {
        if idx >= self.field.depth.len() {
            return;
        }
        // R21-P0-01: Explicit conservative intervals MUST be consulted BEFORE `material[idx] == 0`,
        // because boundary rotary cells whose raster center lies outside the bar still hold real
        // physical stock in their inner fraction!
        if let Some(spans) = self.field.non_disc_intervals.get(&idx) {
            let stock = self.field.stock;
            for &(lo, hi) in spans {
                let a = lo.clamp(0.0, stock);
                let b = hi.clamp(0.0, stock);
                if b - a > 1e-5 {
                    visit(a, b);
                }
            }
            return;
        }
        self.for_each_cell_interval(idx, visit);
    }

    /// Subtract analytical subcell drill removal intervals `cuts` from surviving material span `(lo, hi)`.
    fn subtract_depth_cuts(lo: f64, hi: f64, cuts: &[(f64, f64)], mut visit: impl FnMut(f64, f64)) {
        if hi <= lo + GONE_MM {
            return;
        }
        if cuts.is_empty() {
            visit(lo, hi);
            return;
        }
        let mut cur = vec![(lo, hi)];
        let mut next: Vec<(f64, f64)> = Vec::new();
        for &(c_lo, c_hi) in cuts {
            if c_hi <= c_lo + 1e-6 {
                continue;
            }
            next.clear();
            for &(a, b) in &cur {
                if c_hi <= a + 1e-6 || c_lo >= b - 1e-6 {
                    next.push((a, b));
                } else {
                    if c_lo > a + GONE_MM {
                        next.push((a, c_lo));
                    }
                    if c_hi < b - GONE_MM {
                        next.push((c_hi, b));
                    }
                }
            }
            std::mem::swap(&mut cur, &mut next);
            if cur.is_empty() {
                return;
            }
        }
        for (a, b) in cur {
            if b - a > GONE_MM {
                visit(a, b);
            }
        }
    }

    pub fn deepest_surviving_depth_under(&self, holes: impl Iterator<Item = (P2, f64)>) -> f64 {
        if self.field.nx == 0 || self.field.ny == 0 {
            return 0.0;
        }
        let [cw, ch] = self.field.cell_size();
        let half_w = cw * 0.5;
        let half_h = ch * 0.5;
        let mut deepest = 0.0_f64;
        let mut cuts_buf: Vec<(f64, f64)> = Vec::new();
        for (centre, radius) in holes {
            let r = radius.max(0.0);
            cuts_buf.clear();
            for &([hx, hy], hr, d_lo, d_hi) in &self.field.subcell_holes {
                if P2::new(hx, hy).dist(centre) + r <= hr {
                    cuts_buf.push((d_lo, d_hi));
                }
            }
            for cut in &self.field.subcell_capsules {
                if let Some((cr, d_lo, d_hi)) = cut.guaranteed_cyl()
                    && Self::point_seg_dist(centre, cut.a, cut.b) + r <= cr
                    && cut.clip_idx.is_none_or(|ci| {
                        self.field.clip_regions.get(ci).is_some_and(|reg| {
                            region_strictly_covers_box_exact(reg, centre.x - r, centre.y - r, centre.x + r, centre.y + r)
                        })
                    })
                {
                    cuts_buf.push((d_lo, d_hi));
                }
            }
            let mut seen = false;
            let mut hole_deep = 0.0_f64;
            for j in self.rows(centre.y - r - half_h, centre.y + r + half_h) {
                let cy = -self.field.height / 2.0 + (j as f64 + 0.5) * ch;
                let dy = ((centre.y - cy).abs() - half_h).max(0.0);
                for i in self.cols(centre.x - r - half_w, centre.x + r + half_w) {
                    let cx = -self.field.width / 2.0 + (i as f64 + 0.5) * cw;
                    let dx = ((centre.x - cx).abs() - half_w).max(0.0);
                    if dx.hypot(dy) > r + 1e-9 {
                        continue;
                    }
                    let k = j * self.field.nx + i;
                    self.for_each_non_disc_cell_interval(k, |lo, hi| {
                        Self::subtract_depth_cuts(lo, hi, &cuts_buf, |_, b| {
                            hole_deep = hole_deep.max(b);
                        });
                    });
                    seen = true;
                }
            }
            if !seen {
                let k = self.cell(centre.x, centre.y);
                self.for_each_non_disc_cell_interval(k, |lo, hi| {
                    Self::subtract_depth_cuts(lo, hi, &cuts_buf, |_, b| {
                        hole_deep = hole_deep.max(b);
                    });
                });
            }
            deepest = deepest.max(hole_deep);
        }
        deepest
    }

    /// True when any cell inside `region` contains surviving stock overlapping depth range `(d_lo, d_hi)`.
    pub fn has_material_in_depth_range(&self, region: &Region, d_lo: f64, d_hi: f64) -> bool {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() || d_hi <= d_lo + GONE_MM {
            return false;
        }
        let (cand_holes, cand_caps) = self.region_candidate_obstacles(region);
        let mut found = false;
        self.region_intersecting_cells_filtered(
            region,
            |_, _| true,
            |i, j| {
                let (_, _, hit) = self.conservative_cell_in_region(
                    i,
                    j,
                    region,
                    &cand_holes,
                    &cand_caps,
                    Some((d_lo, d_hi)),
                );
                if hit {
                    found = true;
                    return false;
                }
                true
            },
        );
        found
    }

    /// The thickest material under a set of holes' mouths, mm: each hole sweeps a disc of its own
    /// radius, and the answer is the most material anywhere in any of them.
    ///
    /// R10-P1-06 & R11-P1-01: Uses exact disc-to-cell-AABB overlap, per-cell surviving thickness,
    /// AND analytical `subcell_holes` subtraction so tiny holes (e.g. Ø0.60 mm on a 0.50 mm grid
    /// intersection) accurately report stock BEFORE drilling and 0 mm AFTER through-drilling!
    pub fn most_material_under(&self, holes: impl Iterator<Item = (P2, f64)>) -> f64 {
        if self.field.nx == 0 || self.field.ny == 0 {
            return 0.0;
        }
        let [cw, ch] = self.field.cell_size();
        let half_w = cw * 0.5;
        let half_h = ch * 0.5;
        let mut most = 0.0_f64;
        let mut cuts_buf: Vec<(f64, f64)> = Vec::new();
        for (centre, radius) in holes {
            let r = radius.max(0.0);
            cuts_buf.clear();
            for &([hx, hy], hr, d_lo, d_hi) in &self.field.subcell_holes {
                if P2::new(hx, hy).dist(centre) + r <= hr {
                    cuts_buf.push((d_lo, d_hi));
                }
            }
            for cut in &self.field.subcell_capsules {
                if let Some((cr, d_lo, d_hi)) = cut.guaranteed_cyl()
                    && Self::point_seg_dist(centre, cut.a, cut.b) + r <= cr
                    && cut.clip_idx.is_none_or(|ci| {
                        self.field.clip_regions.get(ci).is_some_and(|reg| {
                            region_strictly_covers_box_exact(reg, centre.x - r, centre.y - r, centre.x + r, centre.y + r)
                        })
                    })
                {
                    cuts_buf.push((d_lo, d_hi));
                }
            }
            let remaining_clipped = |k: usize| -> f64 {
                let mut sum = 0.0_f64;
                self.for_each_non_disc_cell_interval(k, |lo, hi| {
                    Self::subtract_depth_cuts(lo, hi, &cuts_buf, |a, b| {
                        sum += b - a;
                    });
                });
                sum
            };
            let mut hole_seen = false;
            let mut hole_most = 0.0_f64;
            for j in self.rows(centre.y - r - half_h, centre.y + r + half_h) {
                let cy = -self.field.height / 2.0 + (j as f64 + 0.5) * ch;
                let dy = ((centre.y - cy).abs() - half_h).max(0.0);
                for i in self.cols(centre.x - r - half_w, centre.x + r + half_w) {
                    let cx = -self.field.width / 2.0 + (i as f64 + 0.5) * cw;
                    let dx = ((centre.x - cx).abs() - half_w).max(0.0);
                    if dx.hypot(dy) > r + 1e-9 {
                        continue;
                    }
                    let k = j * self.field.nx + i;
                    hole_most = hole_most.max(remaining_clipped(k));
                    hole_seen = true;
                }
            }
            if !hole_seen {
                hole_most = remaining_clipped(self.cell(centre.x, centre.y));
            }
            most = most.max(hole_most);
        }
        most
    }

    /// **How much of a region already stands open**, as `(open cells, cells)`: the cells with no
    /// material left in them at all. A loop whose cells all read open is setup A's own cut; one
    /// with some open and some solid is a cut that breaks through into A's work part way.
    pub fn open_share_in(&self, region: &Region) -> (usize, usize) {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return (0, 0);
        }
        let [_, ch] = f.cell_size();
        let (mut open, mut cells) = (0usize, 0usize);
        for j in 0..f.ny {
            let y = -f.height / 2.0 + (j as f64 + 0.5) * ch;
            for (i0, i1) in self.spans(region, y) {
                for i in i0..=i1 {
                    let cell = j * f.nx + i;
                    cells += 1;
                    if self.remaining_at_cell(cell) <= GONE_MM {
                        open += 1;
                    }
                }
            }
        }
        (open, cells)
    }

    /// The **deepest** far face anywhere inside `region`, mm.
    #[allow(dead_code)]
    fn most_floor_in(&self, region: &Region) -> Option<f64> {
        let f = &self.field;
        let Some(floor) = &self.floor else { return Some(f.stock) };
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return None;
        }
        let [_, ch] = f.cell_size();
        let mut most: Option<f64> = None;
        for j in 0..f.ny {
            let y = -f.height / 2.0 + (j as f64 + 0.5) * ch;
            for (i0, i1) in self.spans(region, y) {
                for i in i0..=i1 {
                    let d = floor.depth[j * f.nx + i];
                    most = Some(most.map_or(d, |a: f64| a.max(d)));
                }
            }
        }
        most
    }

    /// **How much of this cell's material stands above a plane `plane` mm below the top.**
    ///
    /// A blank's answer is `plane − depth`: every column is solid from its first cut down to the
    /// table. A **carried** stock's is not — setup A cut from the other side, so a column can end
    /// above the plane (a hole A took through holds nothing at all, however shallow this setup's
    /// own cuts are). Reading `depth` alone calls that empty column "material standing above the
    /// floor" and sends a rest pass chasing a hole, which is the one thing a leftover must never be.
    pub fn standing_above(&self, cell: usize, plane: f64) -> f64 {
        if self.split_intervals.contains_key(&cell) {
            return self
                .cell_intervals(cell)
                .into_iter()
                .map(|(lo, hi)| (plane.min(hi) - lo).max(0.0))
                .sum();
        }
        let depth = self.field.depth[cell];
        let end = self.floor_at_cell(cell);
        (plane.min(end) - depth).max(0.0)
    }

    /// Where the material ends in one cell, mm below the top: the blank's floor unless this is a
    /// carried stock.
    fn floor_at_cell(&self, cell: usize) -> f64 {
        self.floor.as_ref().map_or(self.field.stock, |f| f.depth[cell])
    }

    /// The stock as a picture taken from this setup's own top: a carried stock is solid from its
    /// face down to where A stopped, and stands open where A took the whole column. That is what
    /// a height map can show of the far side — a pocket A cut is a void *under* this face, which
    /// no single height map can hold, and this does not pretend otherwise.
    ///
    /// **Where the void is, and where the picture puts it.** A column that A cut `d` mm into from
    /// the other side has `t − d` mm of material left, standing at *this* face. A height map has
    /// one number per column and draws material from the face down, so it cannot say "solid for
    /// 0.70 mm, then open" — it can only show the column as `t − (t − d)` = `d` mm deep, which is
    /// the same amount of material in the same column, drawn from the top instead of from the
    /// bottom. That is the projection this makes, and it is the one that shows the operator *what
    /// setup A did*: the bore, the levels and the openings read as the cuts they are. What it does
    /// not claim is which end of the column the void sits at — for the planning arithmetic that
    /// question is answered exactly, by [`StockModel::floor`], and the plan never reads this
    /// picture.
    pub fn surface_field(&self) -> Field {
        let Some(_) = &self.floor else { return self.field.clone() };
        let mut out = self.field.clone();
        for (cell, d) in out.depth.iter_mut().enumerate() {
            let left = self.remaining_at_cell(cell);
            *d = (self.field.stock - left).clamp(0.0, self.field.stock);
        }
        out
    }

    /// Physical near-side surface field for edge extraction (`cam.edges`, `deburr_rims`, and
    /// auto-deburr): preserves the actual near-side depths `self.field.depth` and only opens
    /// columns where remaining thickness `<= 1e-6` (already cut all the way through into air),
    /// never projecting blind far-side pockets onto an untouched near surface.
    pub fn near_surface_field(&self) -> Field {
        let Some(_) = &self.floor else { return self.field.clone() };
        let mut out = self.field.clone();
        for (cell, d) in out.depth.iter_mut().enumerate() {
            if self.remaining_at_cell(cell) <= 1e-6 {
                *d = self.field.stock;
            }
        }
        out
    }

    /// **The starting field at another cell size**: the stock a simulator or a check sweeps, onto
    /// the grid it reads at, which is finer (0.10–0.15 mm) than the plan's own (0.5 mm).
    /// Nearest-neighbour on purpose: the planner's cells are the authority on where the surface A
    /// left is, and interpolating between two of them would invent a surface between a floor and a
    /// wall that no cutter left.
    ///
    /// A blank is `Field::at_cell` exactly — nothing to resample. A carried stock is **two**
    /// channels: `depth` is where each column's material starts (zero until this setup cuts) and
    /// `end` is where it ends, because material that hangs `0.70 mm` from this face and is open
    /// below it is not the same stock as `0.70 mm` resting on the block's floor. Resampling the
    /// projection [`StockModel::surface_field`] instead — the picture — would give the field the
    /// one reading of the block that puts the material at the wrong end, which is how the check
    /// and the plan came to disagree.
    pub fn field_on(&self, cell: f64) -> Field {
        self.resample::<true>(cell)
    }

    fn resample<const FAST: bool>(&self, cell: f64) -> Field {
        let mut out = Field::at_cell([self.field.width, self.field.height, self.field.stock], cell);
        out.blank_section = self.field.blank_section;
        let [sw, sh] = self.field.cell_size();
        let [dw, dh] = out.cell_size();
        let (snx, sny) = (self.field.nx, self.field.ny);
        let half_w = self.field.width * 0.5;
        let half_h = self.field.height * 0.5;
        let merge_spans = |raw: &mut Vec<(f64, f64)>| -> Vec<(f64, f64)> {
            raw.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut merged: Vec<(f64, f64)> = Vec::new();
            for &(a, b) in raw.iter() {
                if b - a <= 1e-5 {
                    continue;
                }
                if let Some(last) = merged.last_mut()
                    && a <= last.1 + 1e-5
                {
                    last.1 = last.1.max(b);
                } else {
                    merged.push((a, b));
                }
            }
            merged
        };
        let src_range = |i: usize, j: usize| -> (usize, usize, usize, usize) {
            let dx0 = -half_w + (i as f64) * dw;
            let dx1 = dx0 + dw;
            let dy0 = -half_h + (j as f64) * dh;
            let dy1 = dy0 + dh;
            let eps_x = (dw * 1e-6).min(1e-9);
            let eps_y = (dh * 1e-6).min(1e-9);
            #[allow(clippy::cast_possible_truncation)]
            let si0 = (((dx0 + eps_x + half_w) / sw).floor() as isize).clamp(0, snx as isize - 1) as usize;
            #[allow(clippy::cast_possible_truncation)]
            let si1 = (((dx1 - eps_x + half_w) / sw).floor() as isize).clamp(0, snx as isize - 1) as usize;
            #[allow(clippy::cast_possible_truncation)]
            let sj0 = (((dy0 + eps_y + half_h) / sh).floor() as isize).clamp(0, sny as isize - 1) as usize;
            #[allow(clippy::cast_possible_truncation)]
            let sj1 = (((dy1 - eps_y + half_h) / sh).floor() as isize).clamp(0, sny as isize - 1) as usize;
            (si0.min(si1), si0.max(si1), sj0.min(sj1), sj0.max(sj1))
        };

        // A single ordinary source has identical raster and conservative
        // channels. An explicit override (even an empty one) always wins.
        let ordinary = |src: usize| {
            self.field.depth[src].is_finite() && !self.field.non_disc_intervals.contains_key(&src)
                && (self.split_intervals.is_empty() || !self.split_intervals.contains_key(&src))
        };
        let Some(floor) = &self.floor else {
            // R16-P1-03 & R23-P1-02: Conservatively aggregate ALL overlapping source cells when
            // resampling (coarsening NEVER erases surviving material in a half-cleared cell!).
            let mut raw_nd: Vec<(f64, f64)> = Vec::new();
            for j in 0..out.ny {
                for i in 0..out.nx {
                    let (si0, si1, sj0, sj1) = src_range(i, j);
                    let dst = j * out.nx + i;
                    let src = sj0 * snx + si0;
                    if FAST && si0 == si1 && sj0 == sj1 && ordinary(src) {
                        let mat = self.field.material.get(src).copied().unwrap_or(0) != 0;
                        out.material[dst] = u8::from(mat);
                        out.depth[dst] = if mat { self.field.depth[src].clamp(0.0, out.stock) } else { out.stock };
                        continue;
                    }
                    let mut min_depth = out.stock;
                    let mut any_mat = false;
                    let mut any_src_nd = false;
                    raw_nd.clear();
                    for sj in sj0..=sj1 {
                        for si in si0..=si1 {
                            let src = sj * snx + si;
                            if self.field.material.get(src).copied().unwrap_or(0) != 0 {
                                any_mat = true;
                                min_depth = min_depth.min(self.field.depth[src].clamp(0.0, out.stock));
                            }
                            if self.field.non_disc_intervals.contains_key(&src) {
                                any_src_nd = true;
                            }
                            self.for_each_non_disc_cell_interval(src, |lo, hi| {
                                let a = lo.clamp(0.0, out.stock);
                                let b = hi.clamp(a, out.stock);
                                if b - a > 1e-5 {
                                    raw_nd.push((a, b));
                                }
                            });
                        }
                    }
                    out.material[dst] = u8::from(any_mat);
                    out.depth[dst] = if any_mat { min_depth } else { out.stock };
                    let merged_nd = merge_spans(&mut raw_nd);
                    let raster_single = if any_mat && out.stock - out.depth[dst] > 1e-5 {
                        vec![(out.depth[dst], out.stock)]
                    } else {
                        Vec::new()
                    };
                    if any_src_nd || merged_nd != raster_single {
                        out.non_disc_intervals.insert(dst, merged_nd);
                    }
                }
            }
            out.subcell_holes = self.field.subcell_holes.clone();
            out.subcell_capsules = self.field.subcell_capsules.clone();
            out.subcell_regions = self.field.subcell_regions.clone();
            out.clip_regions = self.field.clip_regions.clone();
            out.oblique_cuts = self.field.oblique_cuts.clone();
            out.oblique_regions = self.field.oblique_regions.clone();
            out.rebuild_swept_index();
            return out;
        };
        // **A carried stock starts where its material really is.** Aggregate ALL overlapping
        // source cells conservatively so coarsening preserves surviving bands & conservative intervals!
        let aligned = floor.nx == snx && floor.ny == sny && floor.width == self.field.width && floor.height == self.field.height;
        let [fw, fh] = floor.cell_size();
        let mut depth = Vec::with_capacity(out.nx * out.ny);
        let mut ends = Vec::with_capacity(out.nx * out.ny);
        let mut material = vec![0u8; out.nx * out.ny];
        let mut split_bands: FxHashMap<usize, Vec<(f64, f64)>> = FxHashMap::default();
        let mut non_disc_intervals = NonDiscIntervals::default();
        let mut raw_bands: Vec<(f64, f64)> = Vec::new();
        let mut raw_nd: Vec<(f64, f64)> = Vec::new();
        for j in 0..out.ny {
            for i in 0..out.nx {
                let (si0, si1, sj0, sj1) = src_range(i, j);
                let dst = j * out.nx + i;
                let src = sj0 * snx + si0;
                if FAST && aligned && si0 == si1 && sj0 == sj1 && ordinary(src) {
                    let mat = self.field.material.get(src).copied().unwrap_or(0) != 0;
                    let lo = self.field.depth[src].clamp(0.0, out.stock);
                    let hi = floor.depth[src].clamp(lo, out.stock);
                    material[dst] = u8::from(mat);
                    depth.push(lo);
                    ends.push(if mat && hi - lo > 1e-5 { hi } else { lo });
                    continue;
                }
                raw_bands.clear();
                raw_nd.clear();
                let mut any_mat = false;
                let mut any_src_nd = false;
                let mut min_s0 = out.stock;
                for sj in sj0..=sj1 {
                    for si in si0..=si1 {
                        let src = sj * snx + si;
                        min_s0 = min_s0.min(self.field.depth[src].clamp(0.0, out.stock));
                        if self.field.material.get(src).copied().unwrap_or(0) != 0 {
                            any_mat = true;
                        }
                        if self.field.non_disc_intervals.contains_key(&src) {
                            any_src_nd = true;
                        }
                        self.for_each_non_disc_cell_interval(src, |lo, hi| {
                            let a = lo.clamp(0.0, out.stock);
                            let b = hi.clamp(a, out.stock);
                            if b - a > 1e-5 {
                                raw_nd.push((a, b));
                            }
                        });
                        if let Some(spans) = self.split_intervals.get(&src) {
                            for &(lo, hi) in spans {
                                let a = lo.clamp(0.0, out.stock);
                                let b = hi.clamp(a, out.stock);
                                if b - a > 1e-5 {
                                    raw_bands.push((a, b));
                                }
                            }
                        } else if self.field.material.get(src).copied().unwrap_or(0) != 0 {
                            let s0 = self.field.depth[src].clamp(0.0, out.stock);
                            let [sx, sy] = self.field.cell_centre(si, sj);
                            #[allow(clippy::cast_possible_truncation)]
                            let fi = (((sx + floor.width / 2.0) / fw).floor() as isize).clamp(0, floor.nx as isize - 1) as usize;
                            #[allow(clippy::cast_possible_truncation)]
                            let fj = (((sy + floor.height / 2.0) / fh).floor() as isize).clamp(0, floor.ny as isize - 1) as usize;
                            let e0 = floor.depth[fj * floor.nx + fi].clamp(s0, out.stock);
                            if e0 - s0 > 1e-5 {
                                raw_bands.push((s0, e0));
                            }
                        }
                    }
                }
                material[dst] = u8::from(any_mat);
                let merged_bands = merge_spans(&mut raw_bands);
                let merged_nd = merge_spans(&mut raw_nd);
                let (start, end) = if merged_bands.len() >= 2 {
                    let first = merged_bands[0];
                    split_bands.insert(dst, merged_bands.clone());
                    first
                } else if let Some(&only) = merged_bands.first() {
                    only
                } else {
                    (min_s0, min_s0)
                };
                if any_src_nd || merged_nd != merged_bands {
                    non_disc_intervals.insert(dst, merged_nd);
                }
                depth.push(start);
                ends.push(end);
            }
        }
        let mut out = out.with_ends(ends);
        out.depth = depth;
        out.material = material;
        out.split_bands = split_bands;
        out.non_disc_intervals = non_disc_intervals;
        out.subcell_holes = self.field.subcell_holes.clone();
        out.subcell_capsules = self.field.subcell_capsules.clone();
        out.subcell_regions = self.field.subcell_regions.clone();
        out.clip_regions = self.field.clip_regions.clone();
        out.oblique_cuts = self.field.oblique_cuts.clone();
        out.oblique_regions = self.field.oblique_regions.clone();
        out.rebuild_swept_index();
        out
    }

    /// The field itself, for the consumer that carries this stock on: a second setup, a
    /// simulation, a picture. `field.depth[i]` is how far cell `i` has been cut down.
    pub fn field(&self) -> &Field {
        &self.field
    }

    pub fn floor_field(&self) -> Option<&Field> {
        self.floor.as_ref()
    }

    /// Merge cuts already made on this same setup index into a freshly re-projected rotary stock.
    pub fn merge_cuts_from(&mut self, prev: &Field) {
        if prev.nx != self.field.nx || prev.ny != self.field.ny {
            return;
        }
        // R15-P0-02 & R15-P0-03: Compute exact conservative non-disc surviving interval sets
        // BEFORE mutating raster depths or wiping exhausted raster floors!
        let has_ndi = !self.field.non_disc_intervals.is_empty() || !prev.non_disc_intervals.is_empty();
        let mut next_ndi: FxHashMap<usize, Vec<(f64, f64)>> = FxHashMap::default();
        if has_ndi {
            let stock = self.field.stock;
            let mut touched: std::collections::HashSet<usize> = std::collections::HashSet::new();
            touched.extend(self.field.non_disc_intervals.keys().copied());
            touched.extend(prev.non_disc_intervals.keys().copied());
            for i in touched {
                let mut cur_nd: Vec<(f64, f64)> = Vec::new();
                self.for_each_non_disc_cell_interval(i, |a, b| cur_nd.push((a, b)));
                if cur_nd.is_empty() {
                    continue;
                }
                let merged = if let Some(prev_nd) = prev.non_disc_intervals.get(&i) {
                    Self::intersect_interval_sets(&cur_nd, prev_nd)
                } else {
                    let cut_d = prev.depth[i].clamp(0.0, stock);
                    cur_nd
                        .into_iter()
                        .filter_map(|(a, b)| {
                            let lo = a.max(cut_d);
                            (b - lo > 1e-5).then_some((lo, b))
                        })
                        .collect()
                };
                if !merged.is_empty() {
                    next_ndi.insert(i, merged);
                }
            }
        }
        for (dst, &src) in self.field.depth.iter_mut().zip(prev.depth.iter()) {
            if src > *dst {
                *dst = src;
            }
        }
        let clip_base = self.field.clip_regions.len();
        if !prev.clip_regions.is_empty() {
            self.field.clip_regions.extend(prev.clip_regions.iter().cloned());
        }
        if !prev.subcell_holes.is_empty() {
            self.field.subcell_holes.extend_from_slice(&prev.subcell_holes);
        }
        if !prev.subcell_capsules.is_empty() {
            for &cap in &prev.subcell_capsules {
                let mut sc = cap;
                sc.clip_idx = sc.clip_idx.map(|i| i + clip_base);
                self.field.push_swept_cut(sc);
            }
        }
        if !prev.subcell_regions.is_empty() {
            self.field.subcell_regions.extend(prev.subcell_regions.iter().cloned());
        }
        if !prev.oblique_cuts.is_empty() {
            for &oc in &prev.oblique_cuts {
                let mut o2 = oc;
                o2.cut.clip_idx = o2.cut.clip_idx.map(|i| i + clip_base);
                self.field.oblique_cuts.push(o2);
            }
        }
        if !prev.oblique_regions.is_empty() {
            self.field.oblique_regions.extend(prev.oblique_regions.iter().cloned());
        }
        self.reconcile_split_intervals();
        if let Some(floor) = self.floor.as_mut() {
            for (i, fl) in floor.depth.iter_mut().enumerate() {
                if self.split_intervals.contains_key(&i) {
                    continue;
                }
                if self.field.depth[i] >= *fl - 1e-4 {
                    self.field.depth[i] = self.field.stock;
                    *fl = 0.0;
                }
            }
        }
        if self.field.blank_section.is_none() {
            self.field.blank_section = prev.blank_section;
        }
        self.field.non_disc_intervals.clear();
        for (i, spans) in next_ndi {
            let raster_now = self.cell_intervals(i);
            if spans != raster_now {
                self.field.non_disc_intervals.insert(i, spans);
            }
        }
    }

    /// The field itself, moved out.
    pub fn into_field(self) -> Field {
        self.field
    }

    /// How far the stock has been cut down at `(x, y)`, mm below its top; `0.0` is untouched.
    pub fn depth_at(&self, x: f64, y: f64) -> f64 {
        if self.field.nx == 0 || self.field.ny == 0 {
            return 0.0;
        }
        self.conservative_depth_at_cell(self.cell(x, y))
    }

    /// The Z of the surface standing at `(x, y)` in the stock frame, mm: `0.0` at the blank's
    /// top, negative below it.
    pub fn surface_at(&self, x: f64, y: f64) -> f64 {
        -self.depth_at(x, y)
    }

    /// Carry the highest standing column touching each target cell's interior.
    /// A centre sample alone can turn a narrow overlap into a false air entry.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub(super) fn surface_map(&self, target: &HeightMap) -> HeightMap {
        let field = &self.field;
        if field.nx == 0 || field.ny == 0 {
            return target.sampled_like(|_| 0.0); // Unknown stock starts at the blank top.
        }
        let (nx, ny) = target.size();
        let bounds = target.bounds();
        let pitch = target.pitch();
        // Half-open index ranges. Use integer ratios on coincident grids so
        // rounding at a shared boundary cannot grow a wall by a whole cell.
        let overlaps = |min: f64, step: f64, n: usize, width: f64, count: usize| {
            let aligned = min == -width / 2. && step == width / n as f64;
            let edge = |i: usize| (min + i as f64 * step + width / 2.) * count as f64 / width;
            (0..n).map(|i| {
                if aligned {
                    i * count / n..((i + 1) * count).div_ceil(n)
                } else {
                    (edge(i).floor() as usize).min(count)..(edge(i + 1).ceil() as usize).min(count)
                }
            }).collect::<Vec<_>>()
        };
        let xs = overlaps(bounds.min.x, pitch.x, nx, field.width, field.nx);
        let ys = overlaps(bounds.min.y, pitch.y, ny, field.height, field.ny);
        let mut top = Vec::with_capacity(nx * ny);
        for rows in ys {
            for cols in &xs {
                let mut z = f64::NEG_INFINITY;
                for j in rows.clone() {
                    for i in cols.clone() {
                        // Partial columns can still stand above a raster
                        // cell marked empty, including on carried stock.
                        self.for_each_non_disc_cell_interval(j * field.nx + i, |lo, _| z = z.max(-lo));
                    }
                }
                top.push(z);
            }
        }
        HeightMap::from_rows(bounds, nx, ny, top)
    }

    /// The **highest** surface over a region, mm in the stock frame: the material a cut into that
    /// region starts from, and therefore the worst case for its flute reach. A region with no
    /// cells inside it reads the blank's top, which is the conservative answer.
    /// XY bounding box of stock cells standing strictly above `floor_z` (stock-frame Z, `<= 0`),
    /// grown by one cell on each side so edge material is never missed. Returns `None` when no
    /// cell stands above `floor_z`.
    pub fn bounds_above(&self, floor_z: f64) -> Option<cam_core::geom::Bounds> {
        let nx = self.field.nx;
        let ny = self.field.ny;
        if nx == 0 || ny == 0 {
            return None;
        }
        let hw = self.field.width / 2.0;
        let hh = self.field.height / 2.0;
        let dx = self.field.width / nx as f64;
        let dy = self.field.height / ny as f64;
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for iy in 0..ny {
            let y = (iy as f64 + 0.5) * dy - hh;
            for ix in 0..nx {
                let z_surf = -self.conservative_depth_at_cell(iy * nx + ix);
                if z_surf > floor_z + 1e-4 {
                    let x = (ix as f64 + 0.5) * dx - hw;
                    min_x = min_x.min(x);
                    min_y = min_y.min(y);
                    max_x = max_x.max(x);
                    max_y = max_y.max(y);
                }
            }
        }
        if !min_x.is_finite() {
            return None;
        }
        Some(cam_core::geom::Bounds {
            min: P2::new((min_x - dx).max(-hw), (min_y - dy).max(-hh)),
            max: P2::new((max_x + dx).min(hw), (max_y + dy).min(hh)),
        })
    }

    pub fn highest_surface_in(&self, region: &Region) -> f64 {
        let Some(deepest) = self.least_depth_in(region) else { return 0.0 };
        -deepest
    }

    /// The **highest** surface any of these points opens on, mm in the stock frame. For a hole,
    /// that is the surface its mouth is in: the material the cutter enters. A point with no model
    /// under it reads the blank's top, which is the conservative answer; no points at all is also
    /// the blank's top — a row with no centre has nothing that says otherwise.
    pub fn highest_surface_under(&self, points: impl Iterator<Item = P2>) -> f64 {
        let mut highest = f64::NEG_INFINITY;
        for p in points {
            highest = highest.max(self.surface_at(p.x, p.y));
        }
        if highest.is_finite() { highest } else { 0.0 }
    }

    /// The **highest** surface within `radius` mm of any point in `points`, mm in the stock frame.
    /// Used by `trace` operations (such as an O-ring groove on an already-cleared flange around a
    /// taller hub) so flute-reach and Z-start checks measure the actual stock swept by the groove
    /// and its shank halo instead of an unrelated boss inside the path's bounding box.
    pub fn highest_surface_along(&self, points: &[P2], radius: f64) -> f64 {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || points.is_empty() {
            return 0.0;
        }
        let r = radius.max(0.0);
        let [cw, ch] = f.cell_size();
        let (w, h) = (f.width, f.height);
        let mut least: Option<f64> = None;
        for &p in points {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let i0 = (((p.x - r + w / 2.0) / cw).floor() as isize).clamp(0, f.nx as isize - 1) as usize;
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let i1 = (((p.x + r + w / 2.0) / cw).ceil() as isize).clamp(0, f.nx as isize - 1) as usize;
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let j0 = (((p.y - r + h / 2.0) / ch).floor() as isize).clamp(0, f.ny as isize - 1) as usize;
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let j1 = (((p.y + r + h / 2.0) / ch).ceil() as isize).clamp(0, f.ny as isize - 1) as usize;
            for j in j0..=j1 {
                let cy = -h / 2.0 + (j as f64 + 0.5) * ch;
                let dy = cy - p.y;
                for i in i0..=i1 {
                    let cx = -w / 2.0 + (i as f64 + 0.5) * cw;
                    let dx = cx - p.x;
                    let eff_r = r + cw.hypot(ch) * 0.5;
                    if dx * dx + dy * dy <= eff_r * eff_r {
                        let d = self.conservative_depth_at_cell(j * f.nx + i);
                        least = Some(least.map_or(d, |a: f64| a.min(d)));
                    }
                }
            }
        }
        least.map_or(0.0, |d| -d)
    }

    /// The least depth of material taken off anywhere inside `region`, mm. `None` when the
    /// region covers no cell at all.
    /// R18-P0-01 & R18-P0-05: Conservative least removed depth across ALL cells intersecting
    /// `region` (so lowered entry Z and `already_past_floor` NEVER trust approximate raster depth
    /// over surviving subcell strips or boundary-only rings!).
    fn least_depth_in(&self, region: &Region) -> Option<f64> {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return None;
        }
        let mut least: Option<f64> = None;
        let least_cell = std::cell::Cell::new(None::<f64>);
        self.region_intersecting_cells_filtered(
            region,
            |i, j| {
                let d = self.conservative_depth_at_cell(j * f.nx + i);
                least_cell.get().is_none_or(|best| d < best)
            },
            |i, j| {
                let d = self.conservative_depth_at_cell(j * f.nx + i);
                let next = least.map_or(d, |a: f64| a.min(d));
                least = Some(next);
                least_cell.set(Some(next));
                next > 0.0
            },
        );
        least
    }

    /// Take one cut: lower every cell inside `region` to `depth` mm below the stock's top.
    ///
    /// This is the material an operation leaves behind, so it is applied **once**, in program
    /// order, right after the operation that made it. A later row reads the stock this leaves.
    /// A carried stock caps every cell at its own far face: a cut cannot claim material the far
    /// side of the block has not got, and a column setup A took out entirely stays empty.
    pub fn cut_region(&mut self, region: &Region, depth: f64) {
        if !depth.is_finite() || depth <= 0.0 || region.is_empty() {
            return;
        }
        let stock = self.field.stock;
        let depth = depth.min(stock);
        let [cw, ch] = self.field.cell_size();
        let (hw, hh) = (cw * 0.5, ch * 0.5);
        let (nx, ny, width, height) = (self.field.nx, self.field.ny, self.field.width, self.field.height);

        let bands = RegionBands::new(region);
        for j in 0..ny {
            let y = -height / 2.0 + (j as f64 + 0.5) * ch;
            let spans = self.spans(region, y);
            for (i0, i1) in spans {
                for i in i0..=i1 {
                    let k = j * nx + i;
                    let x = -width / 2.0 + (i as f64 + 0.5) * cw;
                    let fully_covered = bands.uniform([x - hw, y - hh, x + hw, y + hh])
                        .unwrap_or_else(|| region_strictly_covers_box_exact(region, x - hw, y - hh, x + hw, y + hh));
                    let cap = self.floor_at_cell(k);
                    let d_eff = depth.min(cap);
                    if fully_covered {
                        if d_eff > self.field.depth[k] {
                            self.field.depth[k] = d_eff;
                        }
                        self.field.advance_non_disc_top(k, depth);
                    } else {
                        if d_eff > self.field.depth[k] {
                            if !self.field.non_disc_intervals.contains_key(&k) {
                                let snap = self.cell_intervals(k);
                                if !snap.is_empty() {
                                    self.field.non_disc_intervals.insert(k, snap);
                                }
                            }
                            self.field.depth[k] = d_eff;
                        }
                    }
                }
            }
        }
        // R20-P0-02: Always preserve analytical region cuts regardless of nominal grid alignment,
        // because actual grid pitch (e.g. 10.24 mm -> 0.512 mm), offset rotary centers, or oblique
        // index projection can turn any source-aligned region into a sub-cell target obstacle!
        if depth > 1e-5 {
            self.field.subcell_regions.push((region.clone(), 0.0, depth));
        }
        self.reconcile_split_intervals();
    }

    /// Take one round cut: a disc of `radius` at `centre`, down to `depth`. A drill's hole, a
    /// bore's opening, or the core a pocket's first plunge clears.
    pub fn cut_disc(&mut self, centre: P2, radius: f64, depth: f64) {
        if !depth.is_finite() || depth <= 0.0 || !radius.is_finite() || radius <= 0.0 {
            return;
        }
        let depth = depth.min(self.field.stock);
        let [cw, ch] = self.field.cell_size();
        // R13-P0-04 & R36-P1-03: Record analytical disc coverage for EVERY drill/bore diameter
        // using EXACT containment (zero radial/depth slack!) and replace any strictly dominated
        // smaller/shallower disc so an enlargement drill is never lost.
        let already_covered = self.field.subcell_holes.iter().any(|&([hx, hy], hr, lo, hi)| {
            lo <= 0.0 && hi >= depth && P2::new(hx, hy).dist(centre) + radius <= hr
        });
        if !already_covered {
            self.field.subcell_holes.retain(|&([hx, hy], hr, lo, hi)| {
                !(lo >= 0.0 && hi <= depth && P2::new(hx, hy).dist(centre) + hr <= radius)
            });
            self.field.subcell_holes.push(([centre.x, centre.y], radius, 0.0, depth));
        }
        let half_w = cw * 0.5;
        let half_h = ch * 0.5;
        let nx = self.field.nx;
        let (x0, x1) = (centre.x - radius, centre.x + radius);
        let (y0, y1) = (centre.y - radius, centre.y + radius);
        for j in self.rows(y0, y1) {
            let cy = -self.field.height / 2.0 + (j as f64 + 0.5) * ch;
            for i in self.cols(x0, x1) {
                let cx = -self.field.width / 2.0 + (i as f64 + 0.5) * cw;
                if (cx - centre.x).hypot(cy - centre.y) > radius {
                    continue;
                }
                let k = j * nx + i;
                let fully_covered = ((cx - centre.x).abs() + half_w).hypot((cy - centre.y).abs() + half_h) <= radius + 1e-9;
                let cap = self.floor_at_cell(k);
                let prev_d = self.field.depth[k];
                let d_eff = depth.min(cap);
                if fully_covered {
                    if d_eff > prev_d {
                        self.field.depth[k] = d_eff;
                    }
                    self.field.advance_non_disc_top(k, depth);
                } else if d_eff > prev_d {
                    // R15-P0-03: Snapshot the full surviving interval set BEFORE mutating raster
                    // depth and before `reconcile_split_intervals` can collapse or drop bands!
                    if !self.field.non_disc_intervals.contains_key(&k) {
                        let snap = self.cell_intervals(k);
                        if !snap.is_empty() {
                            self.field.non_disc_intervals.insert(k, snap);
                        }
                    }
                    self.field.depth[k] = d_eff;
                }
            }
        }
        self.reconcile_split_intervals();
    }

    /// The same sweep, clipped to a region: only ground that lies **both** inside `region` and
    /// inside the cutter's footprint is claimed.
    ///
    /// A row's region is the ground it is responsible for. Its path may stray outside that ground —
    /// a ramp from the face dips across the pocket's rim, a lead-out runs off the island's edge — and
    /// claiming the stray would blame the design's face for a cut the row made beside it. The
    /// intersection is what both the model and the check agree on: what the row cut, of what it owned.
    pub fn cut_operation_in(
        &mut self,
        region: &Region,
        segments: &[cam_core::model::Segment],
        radius: f64,
        tip: crate::cmd::cam_field::Tip,
    ) {
        self.cut_operation_in_padded(region, segments, radius, 0.0, tip);
    }

    /// Like [`StockModel::cut_operation_in`], applying `raster_pad` ONLY to the approximate raster
    /// `depth` grid while keeping conservative `non_disc_intervals` and clipped analytical
    /// `SweptCut` records strictly bound to `(phys_radius, tip)` and intersected with `region`
    /// (R17-P0-04 & R17-P1-01).
    pub fn cut_operation_in_padded(
        &mut self,
        region: &Region,
        segments: &[cam_core::model::Segment],
        phys_radius: f64,
        raster_pad: f64,
        tip: crate::cmd::cam_field::Tip,
    ) {
        if region.is_empty() {
            self.cut_operation_padded(segments, phys_radius, raster_pad, tip);
            return;
        }
        let before = self.field.depth.clone();
        let before_ndi = self.field.non_disc_intervals.clone();
        let before_caps = self.field.subcell_capsules.clone();
        let before_split = if self.split_intervals.is_empty() {
            None
        } else {
            Some((self.split_intervals.clone(), self.floor.as_ref().map(|f| f.depth.clone())))
        };
        let before_floor_depth = self.floor.as_ref().map(|f| f.depth.clone());
        // Collect new raw swept moves cleanly without merging into prior unclipped entries.
        let clip_idx = self.field.clip_regions.len();
        self.field.clip_regions.push(region.clone());
        self.field.clear_swept_cuts();
        self.cut_operation_padded(segments, phys_radius, raster_pad, tip);
        let new_raw_caps = std::mem::replace(&mut self.field.subcell_capsules, before_caps);
        self.field.rebuild_swept_index();
        let max_ce = new_raw_caps.iter().map(|c| c.chord_err.max(0.0)).fold(0.0_f64, f64::max);
        // R37-P0-02: Never substitute uninflated `region.clone()` when `inflate` collapses, and
        // pad inflation by `+0.003 mm` (> Clipper2 micron grid quantization) while keeping exact
        // unquantized `seg_hits_region_exact` as the authoritative exclusion predicate!
        let reg_inf = region.inflate(phys_radius + max_ce + 0.003);
        let reg_inf_valid = !reg_inf.is_empty()
            && region.loops().iter().all(|lp| {
                if lp.len() < 3 {
                    return true;
                }
                let mut area2 = 0.0_f64;
                for idx in 0..lp.len() {
                    let a = lp[idx];
                    let b = lp[(idx + 1) % lp.len()];
                    area2 += a.x * b.y - b.x * a.y;
                }
                area2 <= 1e-12 || lp.iter().all(|&pt| region_contains_closed(&reg_inf, pt))
            });
        let seg_hits_region_exact = |a: [f64; 2], b: [f64; 2], rad: f64| -> bool {
            let r_lim = rad + 1e-4;
            let sx0 = a[0].min(b[0]) - r_lim;
            let sx1 = a[0].max(b[0]) + r_lim;
            let sy0 = a[1].min(b[1]) - r_lim;
            let sy1 = a[1].max(b[1]) + r_lim;
            if let Some(rb) = region.bounds()
                && (rb.max.x < sx0 || rb.min.x > sx1 || rb.max.y < sy0 || rb.min.y > sy1)
            {
                return false;
            }
            if region_contains_closed(region, P2::new(a[0], a[1]))
                || region_contains_closed(region, P2::new(b[0], b[1]))
            {
                return true;
            }
            let abx = b[0] - a[0];
            let aby = b[1] - a[1];
            let ab2 = abx * abx + aby * aby;
            let pt_seg = |p: [f64; 2], s0: [f64; 2], s1: [f64; 2]| -> f64 {
                let dx = s1[0] - s0[0];
                let dy = s1[1] - s0[1];
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 1e-18 {
                    (((p[0] - s0[0]) * dx + (p[1] - s0[1]) * dy) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (p[0] - (s0[0] + dx * t)).hypot(p[1] - (s0[1] + dy * t))
            };
            let segs_intersect = |p0: [f64; 2], p1: [f64; 2], q0: [f64; 2], q1: [f64; 2]| -> bool {
                let o = |u: [f64; 2], v: [f64; 2], w: [f64; 2]| (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0]);
                let o1 = o(p0, p1, q0);
                let o2 = o(p0, p1, q1);
                let o3 = o(q0, q1, p0);
                let o4 = o(q0, q1, p1);
                (o1 * o2 < 0.0) && (o3 * o4 < 0.0)
            };
            for lp in region.loops() {
                let n = lp.len();
                for idx in 0..n {
                    let p0 = [lp[idx].x, lp[idx].y];
                    let p1 = [lp[(idx + 1) % n].x, lp[(idx + 1) % n].y];
                    if ab2 > 1e-18 && segs_intersect(a, b, p0, p1) {
                        return true;
                    }
                    if pt_seg(p0, a, b) <= r_lim
                        || pt_seg(p1, a, b) <= r_lim
                        || pt_seg(a, p0, p1) <= r_lim
                        || pt_seg(b, p0, p1) <= r_lim
                    {
                        return true;
                    }
                }
            }
            false
        };
        let mut added_any_clipped = false;
        for cut in new_raw_caps {
            let eff_r = cut.radius + cut.chord_err.max(0.0);
            if !seg_hits_region_exact(cut.a, cut.b, eff_r) {
                continue;
            }
            let sub_ts = if reg_inf_valid {
                let raw_ts = clip_segment_to_region(cut.a, cut.b, &reg_inf);
                if raw_ts.is_empty() {
                    vec![(0.0, 1.0)]
                } else {
                    // Verify no truncated complement interval can still touch `region` in exact f64!
                    let mut truncated_missed = false;
                    let mut prev_t = 0.0_f64;
                    for &(t0, t1) in &raw_ts {
                        if t0 > prev_t + 1e-9 {
                            let pa = [cut.a[0] + (cut.b[0] - cut.a[0]) * prev_t, cut.a[1] + (cut.b[1] - cut.a[1]) * prev_t];
                            let pb = [cut.a[0] + (cut.b[0] - cut.a[0]) * t0, cut.a[1] + (cut.b[1] - cut.a[1]) * t0];
                            if seg_hits_region_exact(pa, pb, eff_r) {
                                truncated_missed = true;
                                break;
                            }
                        }
                        prev_t = prev_t.max(t1);
                    }
                    if !truncated_missed && prev_t < 1.0 - 1e-9 {
                        let pa = [cut.a[0] + (cut.b[0] - cut.a[0]) * prev_t, cut.a[1] + (cut.b[1] - cut.a[1]) * prev_t];
                        if seg_hits_region_exact(pa, cut.b, eff_r) {
                            truncated_missed = true;
                        }
                    }
                    if truncated_missed { vec![(0.0, 1.0)] } else { raw_ts }
                }
            } else {
                vec![(0.0, 1.0)]
            };
            for (t0, t1) in sub_ts {
                let full_span = t0 <= 1e-9 && t1 >= 1.0 - 1e-9;
                let p0 = [cut.a[0] + (cut.b[0] - cut.a[0]) * t0, cut.a[1] + (cut.b[1] - cut.a[1]) * t0];
                let p1 = [cut.a[0] + (cut.b[0] - cut.a[0]) * t1, cut.a[1] + (cut.b[1] - cut.a[1]) * t1];
                let d_lo_a = cut.d_lo_a + (cut.d_lo_b - cut.d_lo_a) * t0;
                let d_hi_a = cut.d_hi_a + (cut.d_hi_b - cut.d_hi_a) * t0;
                let d_lo_b = cut.d_lo_a + (cut.d_lo_b - cut.d_lo_a) * t1;
                let d_hi_b = cut.d_hi_a + (cut.d_hi_b - cut.d_hi_a) * t1;
                self.field.push_swept_cut(crate::cmd::cam_field::SweptCut {
                    a: p0,
                    b: p1,
                    radius: cut.radius,
                    d_lo_a,
                    d_hi_a,
                    d_lo_b,
                    d_hi_b,
                    tip: cut.tip,
                    flipped: cut.flipped,
                    clip_idx: Some(clip_idx),
                    chord_err: cut.chord_err,
                    arc: if full_span { cut.arc } else { None },
                });
                added_any_clipped = true;
            }
        }
        if !added_any_clipped {
            self.field.clip_regions.pop();
        }
        if let Some((orig_split, orig_floor)) = before_split {
            self.split_intervals = orig_split;
            if let (Some(fl), Some(of)) = (self.floor.as_mut(), orig_floor) {
                fl.depth = of;
            }
        }
        let [cw, ch] = self.field.cell_size();
        let (hw, hh) = (cw * 0.5, ch * 0.5);
        let (nx, ny, width, height) = (self.field.nx, self.field.ny, self.field.width, self.field.height);
        let restore_ndi = |ndi: &mut NonDiscIntervals, orig: &NonDiscIntervals, cell: usize| {
            if let Some(v) = orig.get(&cell) {
                ndi.insert(cell, v.clone());
            } else {
                ndi.remove(&cell);
            }
        };
        for j in 0..ny {
            let y = -height / 2.0 + (j as f64 + 0.5) * ch;
            let spans = self.spans(region, y);
            if spans.is_empty() {
                self.field.depth[j * nx..(j + 1) * nx].copy_from_slice(&before[j * nx..(j + 1) * nx]);
                for i in 0..nx {
                    restore_ndi(&mut self.field.non_disc_intervals, &before_ndi, j * nx + i);
                }
                continue;
            }
            let mut k = 0usize;
            for (i0, i1) in spans {
                if i1 < k {
                    continue;
                }
                while k < i0 {
                    let cell = j * nx + k;
                    self.field.depth[cell] = before[cell];
                    restore_ndi(&mut self.field.non_disc_intervals, &before_ndi, cell);
                    k += 1;
                }
                for i in i0..=i1 {
                    let cell = j * nx + i;
                    let x = -width / 2.0 + (i as f64 + 0.5) * cw;
                    // R18-P0-04: Any cell only partially inside `region` MUST unconditionally
                    // restore its pre-op conservative `non_disc_intervals` regardless of whether
                    // raster `depth[cell]` changed (e.g. already 10 mm from a prior partial disc!),
                    // and preserve exact split-column bands without recreating internal voids!
                    if !region_strictly_covers_box_exact(region, x - hw, y - hh, x + hw, y + hh) {
                        if let Some(v) = before_ndi.get(&cell) {
                            self.field.non_disc_intervals.insert(cell, v.clone());
                        } else if self.field.depth[cell] > before[cell] + 1e-9 {
                            let stock = self.field.stock;
                            let pre_spans: Vec<(f64, f64)> = if let Some(spans) = self.split_intervals.get(&cell) {
                                spans
                                    .iter()
                                    .filter_map(|&(lo, hi)| {
                                        let a = lo.max(before[cell]).clamp(0.0, stock);
                                        let b = hi.clamp(0.0, stock);
                                        (b - a > 1e-5).then_some((a, b))
                                    })
                                    .collect()
                            } else {
                                let end = before_floor_depth
                                    .as_ref()
                                    .map_or(stock, |fl| fl[cell])
                                    .clamp(0.0, stock);
                                if end - before[cell] > 1e-5 { vec![(before[cell], end)] } else { Vec::new() }
                            };
                            if !pre_spans.is_empty() {
                                self.field.non_disc_intervals.insert(cell, pre_spans);
                            }
                        }
                    }
                }
                k = i1 + 1;
            }
            while k < nx {
                let cell = j * nx + k;
                self.field.depth[cell] = before[cell];
                restore_ndi(&mut self.field.non_disc_intervals, &before_ndi, cell);
                k += 1;
            }
        }
        self.reconcile_split_intervals();
    }

    /// Apply one linear cutting move while preserving sparse conservative `non_disc_intervals`
    /// on partial-cell hits (R16-P0-02) and recording exact sloping physical `SweptCut`
    /// (R17-P0-01 & R17-P0-04).
    fn cut_linear_move_padded(
        &mut self,
        from: [f64; 3],
        to: [f64; 3],
        phys_radius: f64,
        raster_pad: f64,
        tip: crate::cmd::cam_field::Tip,
    ) {
        self.cut_linear_move_padded_arc(from, to, phys_radius, raster_pad, tip, 0.0, None);
    }

    fn cut_linear_move_padded_arc(
        &mut self,
        from: [f64; 3],
        to: [f64; 3],
        phys_radius: f64,
        raster_pad: f64,
        tip: crate::cmd::cam_field::Tip,
        chord_err: f64,
        arc: Option<crate::cmd::cam_field::ArcGeom>,
    ) {
        let stock = self.field.stock;
        let floor_ref = self.floor.as_ref();
        let split_ref = &self.split_intervals;
        self.field.cut_with_snapshot_padded_arc(from, to, phys_radius, raster_pad, tip, chord_err, |f, k| {
            if f.material.get(k).copied().unwrap_or(0) == 0 {
                return Vec::new();
            }
            let cut_d = f.depth[k].clamp(0.0, stock);
            if let Some(spans) = split_ref.get(&k) {
                spans
                    .iter()
                    .filter_map(|&(lo, hi)| {
                        let a = lo.max(cut_d).clamp(0.0, stock);
                        let b = hi.clamp(0.0, stock);
                        (b - a > 1e-5).then_some((a, b))
                    })
                    .collect()
            } else {
                let end = floor_ref.map_or(stock, |fl| fl.depth[k]).clamp(0.0, stock);
                if end - cut_d > 1e-5 { vec![(cut_d, end)] } else { Vec::new() }
            }
        });
        // R19-P0-05 & R20-P1-03: Clip above-stock crossing ramps parametrically at the exact
        // `z == 0.0` stock plane so air portions never create fictitious analytical removal, while
        // keeping below-floor tip depths unclamped so ball/cone/bull breakthrough cross-sections
        // stay physically exact!
        let za = from[2];
        let zb = to[2];
        if za >= -1e-6 && zb >= -1e-6 {
            return;
        }
        let (ca, cb, raw_da, raw_db) = if za <= 0.0 && zb <= 0.0 {
            ([from[0], from[1]], [to[0], to[1]], -za, -zb)
        } else if za > 0.0 && zb < 0.0 {
            let t0 = (za / (za - zb)).clamp(0.0, 1.0);
            ([from[0] + (to[0] - from[0]) * t0, from[1] + (to[1] - from[1]) * t0], [to[0], to[1]], 0.0, -zb)
        } else {
            let t1 = (za / (za - zb)).clamp(0.0, 1.0);
            ([from[0], from[1]], [from[0] + (to[0] - from[0]) * t1, from[1] + (to[1] - from[1]) * t1], -za, 0.0)
        };
        // R37-P0-06: Only normalize to a constant-depth plunge when XY is strictly stationary
        // (`ca == cb`). Any non-zero XY feed preserves both depth endpoints so `guaranteed_cyl()`
        // and `most_material_under` can never overcredit the deeper endpoint across the move!
        let is_plunge = ca[0] == cb[0] && ca[1] == cb[1];
        let (d_a, d_b) = if is_plunge {
            let dm = raw_da.max(raw_db);
            (dm, dm)
        } else {
            (raw_da, raw_db)
        };
        if d_a.max(d_b) > 1e-4 {
            // If vertical entry/exit clipped the move in XY, drop exact ArcGeom (still keeping
            // conservative `chord_err` so the two-bound invariant holds everywhere!).
            let full_xy = (ca[0] - from[0]).abs() <= 1e-9
                && (ca[1] - from[1]).abs() <= 1e-9
                && (cb[0] - to[0]).abs() <= 1e-9
                && (cb[1] - to[1]).abs() <= 1e-9;
            self.field.push_swept_cut(crate::cmd::cam_field::SweptCut {
                a: ca,
                b: cb,
                radius: phys_radius,
                d_lo_a: 0.0,
                d_hi_a: d_a,
                d_lo_b: 0.0,
                d_hi_b: d_b,
                tip,
                flipped: false,
                clip_idx: None,
                chord_err: chord_err.max(0.0),
                arc: if full_xy { arc } else { None },
            });
        }
    }

    pub fn cut_operation(&mut self, segments: &[cam_core::model::Segment], radius: f64, tip: crate::cmd::cam_field::Tip) {
        self.cut_operation_padded(segments, radius, 0.0, tip);
    }

    /// Sweep `segments` using true physical `(phys_radius, tip)` for conservative intervals and
    /// analytical `SweptCut` records, with optional `raster_pad` applied ONLY to raster `field.depth`.
    pub fn cut_operation_padded(
        &mut self,
        segments: &[cam_core::model::Segment],
        phys_radius: f64,
        raster_pad: f64,
        tip: crate::cmd::cam_field::Tip,
    ) {
        if !phys_radius.is_finite() || phys_radius <= 0.0 {
            return;
        }
        let mut prev: Option<[f64; 3]> = None;
        for segment in segments {
            let to = segment.to();
            if let Some(from) = prev {
                match segment {
                    cam_core::model::Segment::Feed { .. } => {
                        self.cut_linear_move_padded(from, to, phys_radius, raster_pad, tip);
                    }
                    cam_core::model::Segment::Arc { arc, .. } => {
                        let (cx, cy) = (arc.center[0], arc.center[1]);
                        let r0 = (from[0] - cx).hypot(from[1] - cy);
                        let r1 = (to[0] - cx).hypot(to[1] - cy);
                        let a0 = (from[1] - cy).atan2(from[0] - cx);
                        let mut sweep = (to[1] - cy).atan2(to[0] - cx) - a0;
                        if arc.clockwise {
                            while sweep > 0.0 {
                                sweep -= std::f64::consts::TAU;
                            }
                            if sweep.abs() < 1e-9 && (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-6 && r0 > 1e-6 {
                                sweep = -std::f64::consts::TAU;
                            }
                        } else {
                            while sweep < 0.0 {
                                sweep += std::f64::consts::TAU;
                            }
                            if sweep.abs() < 1e-9 && (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-6 && r0 > 1e-6 {
                                sweep = std::f64::consts::TAU;
                            }
                        }
                        let r_max = r0.max(r1);
                        // R31-P0-04: Keep chord sagitta tight (<= 0.005 mm when within budget) AND
                        // attach the exact certified chord-error bound `δ` + `ArcGeom` to EVERY chord!
                        // Avoid redundant `arc_len / 0.25` over-subdivision on large-radius rings
                        // (sagitta <= 0.005 mm already bounds XY deviation to 1/100th of a cell).
                        let n_sag = if r_max > 1e-6 {
                            let cos_lim = (1.0 - (0.005 / r_max).min(0.5)).clamp(-1.0, 1.0);
                            let dtheta = 2.0 * cos_lim.acos();
                            if dtheta > 1e-9 {
                                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                                { (sweep.abs() / dtheta).ceil() as usize }
                            } else {
                                4
                            }
                        } else {
                            4
                        };
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let n_ang = (sweep.abs() / std::f64::consts::FRAC_PI_8).ceil() as usize;
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let n_spiral = if (r1 - r0).abs() > 1e-6 {
                            ((r1 - r0).abs() / 0.005).ceil() as usize
                        } else {
                            0
                        };
                        // R32-P1-03: Cap at 2048 chords (keeps sagitta <= 0.005 mm for full circles
                        // up to R ~ 4240 mm!). Beyond that cap, the exact computed `chord_err` below
                        // is still propagated everywhere so the two-bound invariant remains 100% sound.
                        let n = n_sag.max(n_ang).max(n_spiral).clamp(4, 2048);
                        let sub_sweep = sweep / (n as f64);
                        let sagitta = r_max * (1.0 - (0.5 * sub_sweep.abs()).cos()).max(0.0);
                        let dr_step = (r1 - r0).abs() / (n as f64);
                        let chord_err = sagitta + dr_step;
                        // R33-P1-02: Reserve exact constant-radius `ArcGeom` for genuinely
                        // constant-radius arcs (`|r1 - r0| <= 1e-9`, 100x tighter than `1e-7`
                        // classification skin) so slightly spiral arcs stay on conservative chord bounds!
                        let is_circular = (r1 - r0).abs() <= 1e-9 && r0 > 1e-6;
                        let mut p_prev = from;
                        for k in 1..=n {
                            #[allow(clippy::cast_precision_loss)]
                            let t_prev = (k - 1) as f64 / n as f64;
                            #[allow(clippy::cast_precision_loss)]
                            let t = k as f64 / n as f64;
                            let ang = a0 + sweep * t;
                            let r_here = r0 + (r1 - r0) * t;
                            let p_cur = if k == n {
                                to
                            } else {
                                [cx + r_here * ang.cos(), cy + r_here * ang.sin(), from[2] + (to[2] - from[2]) * t]
                            };
                            let ag = is_circular.then_some(crate::cmd::cam_field::ArcGeom {
                                center: [cx, cy],
                                radius: r0,
                                a0: a0 + sweep * t_prev,
                                sweep: sub_sweep,
                                r_tol: (r1 - r0).abs(),
                            });
                            self.cut_linear_move_padded_arc(p_prev, p_cur, phys_radius, raster_pad, tip, chord_err, ag);
                            p_prev = p_cur;
                        }
                    }
                    cam_core::model::Segment::Rapid { .. } => {}
                }
            }
            prev = Some(to);
        }
        self.reconcile_split_intervals();
    }

    /// Take one cut along a path: every cell within `radius` of `points`, down to `depth`. A
    /// contour's kerf, which is neither a region nor a hole.
    pub fn cut_along(&mut self, points: &[P2], radius: f64, depth: f64) {
        if !depth.is_finite() || depth <= 0.0 || !radius.is_finite() || radius <= 0.0 || points.is_empty() {
            return;
        }
        let depth = depth.min(self.field.stock);
        let [cw, ch] = self.field.cell_size();
        let nx = self.field.nx;
        let n = points.len();
        for k in 0..n {
            let a = points[k];
            let b = points[(k + 1) % n];
            self.field.push_swept_cut(crate::cmd::cam_field::SweptCut::flat_const([a.x, a.y], [b.x, b.y], radius, 0.0, depth));
            let (x0, x1) = (a.x.min(b.x) - radius, a.x.max(b.x) + radius);
            let (y0, y1) = (a.y.min(b.y) - radius, a.y.max(b.y) + radius);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len2 = dx * dx + dy * dy;
            for j in self.rows(y0, y1) {
                let cy = -self.field.height / 2.0 + (j as f64 + 0.5) * ch;
                for i in self.cols(x0, x1) {
                    let cx = -self.field.width / 2.0 + (i as f64 + 0.5) * cw;
                    let t = if len2 > 1e-12 { (((cx - a.x) * dx + (cy - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                    if (cx - (a.x + dx * t)).hypot(cy - (a.y + dy * t)) > radius {
                        continue;
                    }
                    let cell_idx = j * nx + i;
                    let hw = cw * 0.5;
                    let hh = ch * 0.5;
                    let fully_covered = [
                        (cx - hw, cy - hh),
                        (cx + hw, cy - hh),
                        (cx - hw, cy + hh),
                        (cx + hw, cy + hh),
                    ]
                    .iter()
                    .all(|&(qx, qy)| {
                        let tc = if len2 > 1e-12 { (((qx - a.x) * dx + (qy - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                        (qx - (a.x + dx * tc)).hypot(qy - (a.y + dy * tc)) <= radius + 1e-9
                    });
                    let cap = self.floor_at_cell(cell_idx);
                    let d_eff = depth.min(cap);
                    if fully_covered {
                        if d_eff > self.field.depth[cell_idx] {
                            self.field.depth[cell_idx] = d_eff;
                        }
                        self.field.advance_non_disc_top(cell_idx, depth);
                    } else if d_eff > self.field.depth[cell_idx] {
                        if !self.field.non_disc_intervals.contains_key(&cell_idx) {
                            let snap = self.cell_intervals(cell_idx);
                            if !snap.is_empty() {
                                self.field.non_disc_intervals.insert(cell_idx, snap);
                            }
                        }
                        self.field.depth[cell_idx] = d_eff;
                    }
                }
            }
        }
        self.reconcile_split_intervals();
    }

    /// Take one cut along a path **except across its holding tabs**: every cell within `radius` of
    /// `points` is lowered to `depth`, but a cell whose foot along the path lands inside one of
    /// `kept` — half-open arc-length spans round the path, mm — is lowered only to `kept_depth`.
    ///
    /// This is what makes a release cut a cut that *holds* the part rather than a partitioning of
    /// it. A model that cuts the whole kerf thinks the part is free the instant the row runs, so
    /// every reading taken off it afterwards — the next row's flute reach, and the holding pass
    /// that asks whether the part is still attached — is about a part that has floated away. The
    /// spans come from [`cam_core::ops::contour::boundary_tab_spans`], the same ruler the program
    /// bridges on, so what the model leaves standing is what the mill leaves standing.
    pub fn cut_along_kept(&mut self, points: &[P2], radius: f64, depth: f64, kept: &[(f64, f64)], kept_depth: f64) {
        if !depth.is_finite() || depth <= 0.0 || !radius.is_finite() || radius <= 0.0 || points.is_empty() {
            return;
        }
        let depth = depth.min(self.field.stock);
        let kept_depth = kept_depth.clamp(0.0, depth);
        let [cw, ch] = self.field.cell_size();
        let nx = self.field.nx;
        let n = points.len();
        // Arc length round the closed path, walked the way `cut_along` walks it: point k to k+1.
        let mut cum: Vec<f64> = Vec::with_capacity(n + 1);
        let mut walked = 0.0;
        cum.push(0.0);
        for k in 0..n {
            let a = points[k];
            let b = points[(k + 1) % n];
            walked += a.dist(b);
            cum.push(walked);
        }
        let total = walked;
        // A span may be written on either side of the seam; test both copies.
        let inside = |s: f64| kept.iter().any(|(a, b)| (s >= *a && s < *b) || (s + total >= *a && s + total < *b));
        for k in 0..n {
            let a = points[k];
            let b = points[(k + 1) % n];
            let (x0, x1) = (a.x.min(b.x) - radius, a.x.max(b.x) + radius);
            let (y0, y1) = (a.y.min(b.y) - radius, a.y.max(b.y) + radius);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len2 = dx * dx + dy * dy;
            let seg = len2.sqrt();
            for j in self.rows(y0, y1) {
                let cy = -self.field.height / 2.0 + (j as f64 + 0.5) * ch;
                for i in self.cols(x0, x1) {
                    let cx = -self.field.width / 2.0 + (i as f64 + 0.5) * cw;
                    let t = if len2 > 1e-12 { (((cx - a.x) * dx + (cy - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                    if (cx - (a.x + dx * t)).hypot(cy - (a.y + dy * t)) > radius {
                        continue;
                    }
                    let foot = cum[k] + t * seg;
                    let cut_raw = if kept.is_empty() || !inside(foot) { depth } else { kept_depth };
                    let cell_idx = j * nx + i;
                    let hw = cw * 0.5;
                    let hh = ch * 0.5;
                    let mut min_corner_cut = f64::INFINITY;
                    let mut all_corners = true;
                    for &(qx, qy) in &[
                        (cx - hw, cy - hh),
                        (cx + hw, cy - hh),
                        (cx - hw, cy + hh),
                        (cx + hw, cy + hh),
                    ] {
                        let tc = if len2 > 1e-12 { (((qx - a.x) * dx + (qy - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                        if (qx - (a.x + dx * tc)).hypot(qy - (a.y + dy * tc)) > radius + 1e-9 {
                            all_corners = false;
                            break;
                        }
                        let c_foot = cum[k] + tc * seg;
                        let c_cut = if kept.is_empty() || !inside(c_foot) { depth } else { kept_depth };
                        min_corner_cut = min_corner_cut.min(c_cut);
                    }
                    let full_cut = if all_corners && min_corner_cut.is_finite() { min_corner_cut } else { 0.0 };
                    let cap = self.floor_at_cell(cell_idx);
                    let cut_eff = cut_raw.min(cap);
                    if full_cut + 1e-6 >= cut_raw {
                        if cut_eff > self.field.depth[cell_idx] {
                            self.field.depth[cell_idx] = cut_eff;
                        }
                        self.field.advance_non_disc_top(cell_idx, full_cut);
                    } else {
                        if cut_eff > self.field.depth[cell_idx] {
                            if !self.field.non_disc_intervals.contains_key(&cell_idx) {
                                let snap = self.cell_intervals(cell_idx);
                                if !snap.is_empty() {
                                    self.field.non_disc_intervals.insert(cell_idx, snap);
                                }
                            }
                            self.field.depth[cell_idx] = cut_eff;
                        }
                        if full_cut > 1e-6 {
                            self.field.advance_non_disc_top(cell_idx, full_cut);
                        }
                    }
                }
            }
        }
        self.reconcile_split_intervals();
    }

    /// One cell of the planner's grid, mm: the grid every reading on this model is taken on.
    pub fn cell_mm(&self) -> f64 {
        self.field.cell_size()[0]
    }

    /// The grid this model reads: `(nx, ny)` cells.
    pub fn grid(&self) -> (usize, usize) {
        (self.field.nx, self.field.ny)
    }

    /// The cell `(x, y)` falls in, on this model's own grid — the index [`StockModel::band`] takes.
    pub fn index_of(&self, x: f64, y: f64) -> usize {
        self.cell(x, y)
    }

    /// The stock's own footprint, mm `(x, y)`: the rectangle every cell centre on this grid lies in.
    pub fn size_xy(&self) -> (f64, f64) {
        (self.field.width, self.field.height)
    }

    /// **The material standing in one cell**, as the band it occupies, mm below the stock's top:
    /// it starts at `0` here (the cut has not touched it) and ends where the material ends.
    ///
    /// `(top, end)`: the cell has been cut down to `top` mm below the blank's top, and there is
    /// material from there down to `end` mm below it. `top >= end` is an empty cell — cut through,
    /// or a column the far side of the block never had. This is the reading a holding pass needs:
    /// two neighbouring cells are joined at a height only when **both** have material at it.
    pub fn band(&self, index: usize) -> (f64, f64) {
        if self.split_intervals.contains_key(&index) {
            return self
                .cell_intervals(index)
                .into_iter()
                .next()
                .unwrap_or((self.field.stock, 0.0));
        }
        let top = self.field.depth.get(index).copied().unwrap_or(self.field.stock);
        let end = self.floor_at_cell(index);
        (top, end)
    }

    /// **Whether the column at `index` still holds material.** Material stands while the band's
    /// `end` is more than [`GONE_MM`] past its `top`; a column at the seat, or one the far side of
    /// the block cut through, holds nothing.
    ///
    /// This is the test every caller must make about a column's *contents*, and it is not `top`
    /// alone: `top` is how far this side has cut, so a row that merely raised a floor in a column —
    /// a level pass over a place the design leaves open through the part — leaves `top` at that
    /// floor while material stays underneath it. [`StockModel::open_share_in`] and
    /// [`StockModel::standing_above`] already read the band this way; this names it once so a new
    /// caller cannot invert it (t_8c6a7260, t_c149ac5e).
    pub fn holds_material(&self, index: usize) -> bool {
        self.remaining_at_cell(index) > GONE_MM
    }

    /// The stock's own top-to-bottom depth, mm: where a band with nothing under it ends.
    pub fn stock_bottom(&self) -> f64 {
        self.field.stock
    }

    /// How many cells have had material taken off them: how much of the stock this sequence has
    /// told the model about. Reported, not judged.
    pub fn cut_cells(&self) -> usize {
        self.field.depth.iter().filter(|d| **d > 1e-9).count()
    }

    /// The cells whose centre lies between `x0` and `x1`, clamped to the field.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    fn cols(&self, x0: f64, x1: f64) -> std::ops::Range<usize> {
        let [cw, _] = self.field.cell_size();
        let i0 = (((x0 + self.field.width / 2.0) / cw - 0.5).ceil().max(0.0) as usize).min(self.field.nx);
        let i1 = (((x1 + self.field.width / 2.0) / cw - 0.5).floor().max(-1.0) + 1.0).max(0.0) as usize;
        i0..i1.min(self.field.nx).max(i0)
    }

    /// The rows whose centre lies between `y0` and `y1`, clamped to the field.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    fn rows(&self, y0: f64, y1: f64) -> std::ops::Range<usize> {
        let [_, ch] = self.field.cell_size();
        let j0 = (((y0 + self.field.height / 2.0) / ch - 0.5).ceil().max(0.0) as usize).min(self.field.ny);
        let j1 = (((y1 + self.field.height / 2.0) / ch - 0.5).floor().max(-1.0) + 1.0).max(0.0) as usize;
        j0..j1.min(self.field.ny).max(j0)
    }

    /// The runs of cells at row height `y` whose centres lie inside `region`, as inclusive index
    /// pairs: one pass over the loops' edges, sorted, filled pairwise — the even-odd rule
    /// [`Region::contains`] applies, at a cost that does not grow with the loop count times the
    /// cell count.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    fn spans(&self, region: &Region, y: f64) -> Vec<(usize, usize)> {
        let [cw, _] = self.field.cell_size();
        let mut xs: Vec<f64> = Vec::new();
        for l in region.loops() {
            let n = l.len();
            for k in 0..n {
                let a = l[k];
                let b = l[(k + 1) % n];
                if (a.y > y) != (b.y > y) {
                    let t = (y - a.y) / (b.y - a.y);
                    xs.push(a.x + t * (b.x - a.x));
                }
            }
        }
        if xs.len() < 2 {
            return Vec::new();
        }
        xs.sort_by(f64::total_cmp);
        let mut out = Vec::with_capacity(xs.len() / 2);
        for pair in xs.chunks_exact(2) {
            let (x0, x1) = (pair[0], pair[1]);
            if !(x1 > x0) {
                continue;
            }
            let i0 = (((x0 + self.field.width / 2.0) / cw - 0.5).ceil().max(0.0) as usize).min(self.field.nx);
            let i1f = ((x1 + self.field.width / 2.0) / cw - 0.5).floor();
            if i1f < 0.0 {
                continue;
            }
            let i1 = (i1f as usize).min(self.field.nx.saturating_sub(1));
            if i1 < i0 {
                continue;
            }
            out.push((i0, i1));
        }
        out
    }

    /// The cell `(x, y)` falls in, clamped to the field.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    fn cell(&self, x: f64, y: f64) -> usize {
        let [cw, ch] = self.field.cell_size();
        let i = (((x + self.field.width / 2.0) / cw).floor() as isize).clamp(0, self.field.nx as isize - 1) as usize;
        let j = (((y + self.field.height / 2.0) / ch).floor() as isize).clamp(0, self.field.ny as isize - 1) as usize;
        j * self.field.nx + i
    }
}

/// How many cells a field over `w × h` at `cell` needs.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
fn cells(w: f64, h: f64, cell: f64) -> usize {
    ((w / cell).ceil().max(2.0) as usize) * ((h / cell).ceil().max(2.0) as usize)
}

// One continuous path in stock-frame XY. Never chord the output to sample
// material: the same parameter interpolates both the arc and its axial travel.
struct Stroke {
    a: P2,
    b: P2,
    arc: Option<cam_core::geom::Arc>,
    length: f64,
}

impl Stroke {
    fn new(from: [f64; 3], segment: &cam_core::model::Segment) -> Self {
        let to = segment.to();
        let a = P2::new(from[0], from[1]);
        let b = P2::new(to[0], to[1]);
        let arc = if let cam_core::model::Segment::Arc { arc, .. } = segment {
            let c = P2::new(arc.center[0], arc.center[1]);
            let sign = if arc.clockwise { -1. } else { 1. };
            let start = (a - c).angle();
            let sweep = if a.dist(b) < 1e-8 { std::f64::consts::TAU }
                else { (sign * ((b - c).angle() - start)).rem_euclid(std::f64::consts::TAU) };
            Some(cam_core::geom::Arc::new(c, a.dist(c), start, sign * sweep))
        } else {
            None
        };
        Self { a, b, length: arc.as_ref().map_or_else(|| a.dist(b), |c| c.length()), arc }
    }

    fn sample(&self, t: f64) -> (P2, P2) {
        match &self.arc {
            Some(c) => (c.point_at(t), c.tangent_at(t)),
            None => (self.a.lerp(self.b, t), (self.b - self.a).unit()),
        }
    }
}

impl StockModel {
    // Private flat-tip replay. Only newly swept material contributes, and
    // depth intervals on the far side of a rotary void stay separate.
    fn contact(&self, cleared: &mut [f64], p: P2, tangent: P2, r: f64, d: f64) -> u8 {
        let mut sides = [0.; 2];
        for j in self.rows(p.y - r, p.y + r) {
            for i in self.cols(p.x - r, p.x + r) {
                let [x, y] = self.field.cell_centre(i, j);
                let delta = P2::new(x, y) - p;
                if delta.dot(delta) > r * r { continue; }
                let idx = j * self.field.nx + i;
                if cleared[idx] >= d { continue; }
                let side = usize::from(tangent.cross(delta) > 0.);
                self.for_each_cell_interval(idx, |lo, hi| {
                    sides[side] += (hi.min(d) - lo.max(cleared[idx])).max(0.);
                });
                cleared[idx] = d;
            }
        }
        let peak = sides[0].max(sides[1]);
        if peak < 1e-6 { 0 } else if sides[0].min(sides[1]) > 0.15 * peak { 2 } else { 1 }
    }

    /// Separate screening scenario: outward normal reaction at the mean
    /// milling force. Workpiece X load is axial and does not bend the beam.
    pub(crate) fn wall_sensitivity(&self, motion: &[cam_core::model::Segment], force: f64, modulus: f64) -> Option<f64> {
        let beam = crate::cmd::cam_hold::DynamicSections::new(self, self.field(), true);
        let mut worst: Option<f64> = None;
        for pair in motion.windows(2) {
            let from = pair[0].to();
            if !pair[1].is_cut() || (from[2] - pair[1].to()[2]).abs() > 1e-8 { continue; }
            let path = Stroke::new(from, &pair[1]);
            if path.length <= 1e-9 { continue; }
            let n = path.arc.as_ref().map_or(1, |arc| (arc.sweep.abs() / 0.1).ceil() as usize).max(1);
            for i in 0..=n {
                let (at, tangent) = path.sample(i as f64 / n as f64);
                if let Some([dy, _]) = beam.flex_vector_at_x(at.x, force * tangent.x, 0., modulus) {
                    worst = Some(worst.unwrap_or_default().max(dy * tangent.x));
                }
            }
        }
        worst
    }

    pub(crate) fn schedule_transitions(&self, segments: &mut Vec<cam_core::model::Segment>, r: f64, base: f64, floor: f64, direction: Option<&mut cam_core::direction::DirectionReport>) {
        use cam_core::model::Segment;
        let cap = (0.8 * base).max(floor);
        if cap >= base || r <= 0. || segments.is_empty() { return; }
        let [cw, ch] = self.field.cell_size();
        let pitch = (r * 0.25).max(cw.max(ch) * 1.5);
        let mut cleared = vec![0.; self.field.depth.len()];
        let mut out = Vec::with_capacity(segments.len());
        let mut prev = segments[0].to();
        let mut old_cut = 0;
        let mut new_cut = 0;
        let mut non_wall = Vec::new();
        for run in segments.split_inclusive(|s| !s.is_cut()) {
            let mut distance = 0.;
            let mut next = 0.;
            let mut state = None;
            let mut candidate = None;
            let mut events = Vec::new();
            let mut from = prev;
            for seg in run.iter().take_while(|s| s.is_cut()) {
                let path = Stroke::new(from, seg);
                let to = seg.to();
                if path.length <= 1e-9 {
                    self.contact(&mut cleared, path.b, P2::new(0., 0.), r, -from[2].min(to[2]));
                } else {
                    while next < distance + path.length {
                        let t = (next - distance) / path.length;
                        let (p, tangent) = path.sample(t);
                        let contact = self.contact(&mut cleared, p, tangent, r, -(from[2] + t * (to[2] - from[2])));
                        // Debounce single-cell flicker. Backdate confirmed changes.
                        if state.is_none() || state == Some(contact) {
                            state = Some(contact);
                            candidate = None;
                        } else if candidate == Some(contact) {
                            events.push(next - pitch);
                            state = Some(contact);
                            candidate = None;
                        } else {
                            candidate = Some(contact);
                        }
                        if next + pitch <= next { return; }
                        next += pitch;
                    }
                }
                distance += path.length;
                from = to;
            }
            let zones = cam_core::ops::transition_zones(&events, distance, r);
            let mut s = 0.;
            let mut z = 0;
            for seg in run {
                let path = Stroke::new(prev, seg);
                let to = seg.to();
                let end = s + path.length;
                let first = out.len();
                // Do not re-segment a peel or a corner already at a lower rate.
                let eligible = match seg {
                    Segment::Feed { feed, air_reentry, .. } => !air_reentry && *feed > cap,
                    Segment::Arc { feed, .. } => feed.unwrap_or(base) > cap,
                    Segment::Rapid { .. } => false,
                };
                if !eligible || path.length <= 1e-9 || zones.is_empty() {
                    out.push(seg.clone());
                } else {
                    let mut pos = s;
                    while pos < end {
                        while z < zones.len() && zones[z].1 <= pos { z += 1; }
                        // Snap outwards rather than creating sub-resolution
                        // motion that the post could round to a zero-length arc.
                        let eps = 2. * cam_core::emit::MOVE_RESOLUTION_MM;
                        let (slow, stop) = match zones.get(z) {
                            Some(&(lo, _)) if lo >= end => (false, end),
                            Some(&(lo, _)) if lo > pos + eps && end > pos + 2. * eps => (false, lo.min(end - eps)),
                            Some(&(_, hi)) if hi < end - eps && end > pos + 2. * eps => (true, hi.max(pos + eps)),
                            Some(_) => (true, end),
                            None => (false, end),
                        };
                        let mut piece = seg.clone();
                        let target = match &mut piece {
                            Segment::Feed { to, feed, .. } => {
                                if slow { *feed = feed.min(cap); }
                                to
                            }
                            Segment::Arc { to, feed, .. } => {
                                if slow { *feed = Some(feed.unwrap_or(base).min(cap)); }
                                to
                            }
                            Segment::Rapid { to } => to,
                        };
                        if stop < end {
                            let t = (stop - s) / path.length;
                            let (p, _) = path.sample(t);
                            *target = [p.x, p.y, prev[2] + t * (to[2] - prev[2])];
                        }
                        out.push(piece);
                        pos = stop;
                    }
                }
                if seg.is_cut() {
                    let after = new_cut + out.len() - first;
                    if direction.as_ref().is_some_and(|d| d.non_wall_cuts.binary_search(&old_cut).is_ok()) {
                        non_wall.extend(new_cut..after);
                    }
                    old_cut += 1;
                    new_cut = after;
                }
                s = end;
                prev = to;
            }
        }
        if let Some(report) = direction {
            report.non_wall_cuts = non_wall;
        }
        *segments = out;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wave18_stock_resampling_keeps_overlapping_edge_cells() {
        let mut field = Field::at_cell([2., 2., 5.], 0.5);
        field.depth.fill(4.);
        field.depth[0] = 0.; // [-1, -0.5] on both axes.
        field.depth[15] = 5.; // Through cut.
        field.material[12] = 0;
        field.non_disc_intervals.insert(12, vec![(1., 2.)]);
        let stock = StockModel::from_field(field);
        let bounds = cam_core::geom::Bounds::new(P2::new(-1., -1.), P2::new(1., 1.));
        let grid = HeightMap::from_rows(bounds, 13, 13, vec![0.; 169]);
        let p = grid.cell_centre(3, 3);
        assert_eq!(stock.surface_at(p.x, p.y), -4.);
        let live = stock.surface_map(&grid);
        assert_eq!(live.cell_top(3, 3), 0.); // Only a corner overlaps.
        assert_eq!(live.cell_top(4, 3), -4.);
        assert_eq!(live.cell_top(12, 12), f64::NEG_INFINITY);
        assert_eq!(live.cell_top(0, 12), -1.); // Surviving partial column.
        let aligned = stock.surface_map(&HeightMap::from_rows(bounds, 4, 4, vec![0.; 16]));
        assert_eq!(aligned.cell_top(0, 1), -4.);
        assert_eq!(aligned.cell_top(0, 0), 0.);
    }

    #[test]
    fn wave14_arc_and_tab_ramp_geometry_and_slower_corner_feed_survive() {
        use cam_core::model::{ArcSpec, Segment};
        let stock = StockModel::blank([20., 20., 4.]);
        let a = Segment::Rapid { to: [-14., 0., -1.] };
        let tab = Segment::Feed { to: [-7., 0., -0.5], feed: 180., air_reentry: false };
        let arc = Segment::Arc { to: [7., 0., -0.5], arc: ArcSpec::new([0., 0.], true), feed: Some(180.) };
        let mut path = vec![a, tab, arc];
        stock.schedule_transitions(&mut path, 1., 500., 350., None);
        assert_eq!(path.last().unwrap().to(), [7., 0., -0.5]);
        for s in path.iter().skip(1) {
            let [x,y,z] = s.to();
            match s {
                Segment::Feed { feed, .. } => {
                    assert_eq!(*feed, 180.);
                    assert!((z + 1. - (x + 14.) / 14.).abs() < 1e-10);
                }
                Segment::Arc { arc, feed, .. } => {
                    assert!(arc.clockwise && (x.hypot(y) - 7.).abs() < 1e-10);
                    assert_eq!(*feed, Some(180.));
                }
                _ => panic!("unexpected rapid"),
            }
        }
    }

    #[test]
    fn wave14_split_stock_and_two_transition_zones_are_local() {
        use cam_core::model::Segment;
        let mut stock = StockModel::blank([40., 8., 4.]);
        for k in 0..stock.field.depth.len() {
            let x = stock.field.cell_centre(k % stock.field.nx, k / stock.field.nx)[0];
            if !(6.0..=10.0).contains(&x.abs()) {
                stock.split_intervals.insert(k, vec![(0., 0.2), (2., 4.)]);
                stock.field.depth[k] = 0.2;
            }
        }
        let pass = |n: i32| {
            let mut path = vec![Segment::Rapid { to: [-18., 0., -1.] }];
            for i in 1..=n {
                path.push(Segment::Feed { to: [-18. + 36. * f64::from(i) / f64::from(n), 0., -1.], feed: 500., air_reentry: false });
            }
            let copy = path.clone();
            path.extend(copy);
            stock.schedule_transitions(&mut path, 1., 500., 450., None);
            let mut changes = Vec::new();
            let mut last = 500.;
            let mut first = true;
            for pair in path.windows(2) {
                if let Segment::Feed { feed, .. } = pair[1] {
                    if !first { assert_eq!(feed, 500.); }
                    if feed != last {
                        changes.push((pair[0].to()[0], feed));
                        last = feed;
                    }
                } else { first = false; }
            }
            changes
        };
        let changes = pass(1);
        assert_eq!(changes, pass(144));
        assert_eq!(changes.iter().filter(|(_, f)| *f == 450.).count(), 4, "{changes:?}");
        assert!(changes.iter().all(|(x, _)| x.abs() > 3.));
    }

    #[test]
    fn wave8_ordinary_resampling_matches_interval_merge() {
        for carried in [false, true] {
            let mut field = Field::at_cell([6.7, 0.5, 5.0], 0.1);
            let mut ends = vec![5.0; field.depth.len()];
            ends[..4].copy_from_slice(&[0.0, 1e-5, 1.00001e-5, 1.0]);
            field.depth[3] = 2.0;
            field.material[4] = 0;
            field.material[63] = 0;
            field.non_disc_intervals.insert(63, vec![(0.1, 1.0)]);
            field.non_disc_intervals.insert(64, Vec::new());
            field.split_bands.insert(65, vec![(0.0, 1.0), (2.0, 4.0)]);
            if carried {
                field = field.with_ends(ends);
            }
            let stock = StockModel::from_field(field);
            for cell in [0.05, 0.1, 0.2] {
                let fast = stock.field_on(cell);
                let slow = stock.resample::<false>(cell);
                assert_eq!(fast.depth, slow.depth);
                assert_eq!(fast.end, slow.end);
                assert_eq!(fast.material, slow.material);
                assert_eq!(fast.split_bands, slow.split_bands);
                for i in 0..fast.depth.len() {
                    assert_eq!(fast.non_disc_intervals.get(&i), slow.non_disc_intervals.get(&i));
                }
            }
        }
    }

    #[test]
    fn a_cut_lowers_the_surface_and_leaves_the_rest_of_the_blank() {
        let mut stock = StockModel::blank([100.0, 100.0, 26.0]);
        assert_eq!(stock.surface_at(0.0, 0.0), 0.0, "a blank is at its top");
        let region = Region::new(vec![vec![
            P2::new(-10.0, -10.0),
            P2::new(10.0, -10.0),
            P2::new(10.0, 10.0),
            P2::new(-10.0, 10.0),
        ]]);
        stock.cut_region(&region, 8.8);
        assert!((stock.surface_at(0.0, 0.0) + 8.8).abs() < 1e-9, "the pocket's floor is the surface now: {}", stock.surface_at(0.0, 0.0));
        assert_eq!(stock.surface_at(40.0, 40.0), 0.0, "outside the pocket the blank is untouched");
        assert!((stock.highest_surface_in(&region) + 8.8).abs() < 1e-9, "and the region reads its own floor");
    }

    #[test]
    fn a_cut_never_raises_material_back_and_never_passes_the_table() {
        let mut stock = StockModel::blank([50.0, 50.0, 10.0]);
        stock.cut_disc(P2::new(0.0, 0.0), 4.0, 3.0);
        stock.cut_disc(P2::new(0.0, 0.0), 4.0, 1.0);
        assert!((stock.depth_at(0.0, 0.0) - 3.0).abs() < 1e-9, "a shallower second pass does not put material back");
        stock.cut_disc(P2::new(0.0, 0.0), 4.0, 40.0);
        assert!((stock.depth_at(0.0, 0.0) - 10.0).abs() < 1e-9, "and nothing is cut past the table");
    }

    #[test]
    fn a_region_with_a_hole_leaves_the_hole_standing() {
        let mut stock = StockModel::blank([40.0, 40.0, 20.0]);
        let region = Region::new(vec![
            vec![P2::new(-15.0, -15.0), P2::new(15.0, -15.0), P2::new(15.0, 15.0), P2::new(-15.0, 15.0)],
            vec![P2::new(-5.0, -5.0), P2::new(-5.0, 5.0), P2::new(5.0, 5.0), P2::new(5.0, -5.0)],
        ]);
        stock.cut_region(&region, 6.0);
        assert!((stock.depth_at(10.0, 0.0) - 6.0).abs() < 1e-9, "the ring is cleared");
        assert_eq!(stock.depth_at(0.0, 0.0), 0.0, "the island in it is not");
    }

    /// A frame with nothing special about it: a stock centred on the model origin, its top at Z = 0.
    fn frame() -> crate::cmd::cam::StockFrame {
        crate::cmd::cam::StockFrame { centre: solidcore_record::Vec2::new(0.0, 0.0), top: 0.0 }
    }

    /// **Setup B's stock is setup A's, turned over** — the same block, cut on its other side. A
    /// column A took through holds nothing; a column A cut 8 mm into a 20 mm block holds 12 mm from
    /// B's face; and the picture B starts from is solid where A left material and open where A went
    /// through.
    #[test]
    fn a_carried_stock_is_the_previous_setups_block_turned_over() {
        let mut a = StockModel::blank([40.0, 40.0, 20.0]);
        a.cut_disc(P2::new(-10.0, 0.0), 3.0, 20.0);
        let pocket = Region::new(vec![vec![
            P2::new(6.0, -4.0),
            P2::new(14.0, -4.0),
            P2::new(14.0, 4.0),
            P2::new(6.0, 4.0),
        ]]);
        a.cut_region(&pocket, 8.0);
        let b = StockModel::carried_from(&a, &frame(), 20.0, true, 1).expect("a flip about the mid-line is a flip");
        assert!(b.carried(), "the second setup's stock is a carried one");
        assert!(b.words().contains("setup a's cut stock"), "and says whose: {}", b.words());
        assert!(b.words().contains("turned over"), "and that it came through the flip: {}", b.words());
        assert!(b.material_at(-10.0, 0.0) <= GONE_MM, "a column A took through holds nothing: {}", b.material_at(-10.0, 0.0));
        let left = b.material_at(10.0, 0.0);
        assert!((left - 12.0).abs() < 0.75, "a column A cut 8 of 20 mm holds 12 mm from B's face, not {left:.2}");
        assert_eq!(b.material_at(19.0, 19.0), 20.0, "a column A never touched holds the whole blank");
        // The field a simulator or a check starts on: **the band each column's material occupies**,
        // drawn from the face this setup cuts. `depth` is where it starts and `end` where it stops,
        // because the block came through a flip: the material hangs from B's face and the void A
        // cut is open *below* it. A through column holds nothing (`0 .. 0`), a column A cut 8 mm
        // into the 20 mm block holds `0 .. 12`, and a column A never touched holds `0 .. 20`.
        let f = b.field_on(0.5);
        let [cw, ch] = f.cell_size();
        let span = |x: f64, y: f64| {
            let i = (((x + f.width / 2.0) / cw).floor() as usize).min(f.nx - 1);
            let j = (((y + f.height / 2.0) / ch).floor() as usize).min(f.ny - 1);
            let k = j * f.nx + i;
            (f.depth[k], f.end_at(k))
        };
        let (start, end) = span(-10.0, 0.0);
        assert!(
            start.abs() < 1e-9 && end.abs() < 1e-9,
            "the through hole is already open in the field B starts on: it holds {start}..{end} of 20 mm"
        );
        let (start, end) = span(10.0, 0.0);
        assert!(
            start.abs() < 1e-9 && (end - 12.0).abs() < 0.75,
            "the pocket A cut 8 mm into the block leaves 12 mm hanging from B's face: {start}..{end}"
        );
        let (start, end) = span(19.0, 19.0);
        assert!(
            start.abs() < 1e-9 && (end - 20.0).abs() < 1e-9,
            "an untouched column holds the whole blank: {start}..{end}"
        );
        assert!(b.material_at(19.0, 19.0) > 0.0);
    }

    /// A stock that is already carried cannot be turned over again: a height map holds one face,
    /// and a third setup would need the void A's own flip left inside the block. The caller refuses
    /// rather than planning against a stock it cannot read.
    #[test]
    fn a_second_flip_has_no_stock_to_plan_on() {
        let a = StockModel::blank([40.0, 40.0, 20.0]);
        let b = StockModel::carried_from(&a, &frame(), 20.0, true, 1).expect("the first flip");
        assert!(StockModel::carried_from(&b, &frame(), 20.0, true, 2).is_none());
    }

    /// **A column holds material until its band is spent.** A row that only raised a floor in it —
    /// a level pass over a place the design leaves open through the part — leaves material
    /// underneath, and reading the cut depth (`top`) alone calls that column empty, which is how
    /// the reconciliation pass came to see nothing to decline on the E13g lid's five wafer places
    /// (t_c149ac5e). Only a column cut through to the seat holds none.
    #[test]
    fn a_column_holds_material_until_its_band_is_spent() {
        let mut stock = StockModel::blank([40.0, 40.0, 20.0]);
        let at = stock.index_of(0.0, 0.0);
        assert!(stock.holds_material(at), "a blank column holds the whole block");
        let pocket = Region::new(vec![vec![
            P2::new(-6.0, -6.0),
            P2::new(6.0, -6.0),
            P2::new(6.0, 6.0),
            P2::new(-6.0, 6.0),
        ]]);
        stock.cut_region(&pocket, 6.0);
        let (top, end) = stock.band(at);
        assert!(top > GONE_MM, "the row did raise a floor in the column: top={top}");
        assert!(
            stock.holds_material(at),
            "material stands under the raised floor (top={top}, end={end}), so the column is not empty"
        );
        stock.cut_region(&pocket, 20.0);
        assert!(!stock.holds_material(at), "a column cut through to the seat holds nothing");
    }

    #[test]
    fn conservative_membership_survives_carry_resampling_merge_and_clipped_restore() {
        use crate::cmd::cam_field::Tip;
        use cam_core::model::Segment;

        fn check(field: &Field) {
            // Iteration reads the underlying map directly, independently of the bitmap.
            let keys: std::collections::HashSet<_> = field.non_disc_intervals.keys().copied().collect();
            assert!(!keys.is_empty());
            for k in 0..field.depth.len() {
                assert_eq!(field.non_disc_intervals.contains_key(&k), keys.contains(&k));
                assert_eq!(field.non_disc_intervals.get(&k).is_some(), keys.contains(&k));
            }
        }

        let mut src = Field::at_cell([16.0, 8.0, 10.0], 0.5);
        for k in [511, 0, 63, 64, 128] {
            src.depth[k] = 4.0;
            src.non_disc_intervals.insert(k, vec![(1.0, 10.0)]);
        }
        src.non_disc_intervals.insert(64, vec![(2.0, 10.0)]);
        src.non_disc_intervals.remove(&63);
        check(&src);
        let carried = StockModel::carried_from_cut(&src, &frame(), 10.0, true, 1).unwrap();
        check(carried.field());
        check(&carried.field_on(0.25));
        check(&src.downsampled(2));

        let mut stock = StockModel::blank([16.0, 8.0, 10.0]);
        stock.merge_cuts_from(&src);
        check(stock.field());
        let clip = Region::new(vec![vec![
            P2::new(-2.0, -4.0), P2::new(2.0, -4.0), P2::new(2.0, 4.0), P2::new(-2.0, 4.0),
        ]]);
        let moves = [
            Segment::Rapid { to: [-8.0, -3.75, -10.0] },
            Segment::Feed { to: [8.0, -3.75, -10.0], feed: 600.0, air_reentry: false },
        ];
        stock.cut_operation_in(&clip, &moves, 1.0, Tip::Flat);
        check(stock.field());
        assert_eq!(stock.field().non_disc_intervals.get(&0), src.non_disc_intervals.get(&0));
        let mut restored = stock.into_field();
        let saved = std::mem::take(&mut restored.non_disc_intervals);
        assert!(!restored.non_disc_intervals.contains_key(&0));
        restored.non_disc_intervals = saved;
        check(&restored);
        restored.non_disc_intervals.clear();
        assert!((0..restored.depth.len()).all(|k| !restored.non_disc_intervals.contains_key(&k)));
    }

    #[test]
    fn carried_from_cut_non_integral_stock_does_not_panic() {
        let src = crate::cmd::cam_field::Field::at_cell([10.2, 50.0, 10.0], 0.5);
        let frame = frame();
        let carried = StockModel::carried_from_cut(&src, &frame, 10.0, true, 1)
            .expect("valid flip carry");
        assert_eq!(carried.field.nx, src.nx);
        assert_eq!(carried.field.ny, src.ny);
        let floor = carried.floor.as_ref().expect("floor field");
        assert_eq!(floor.nx, src.nx);
        assert_eq!(floor.ny, src.ny);
    }

}
