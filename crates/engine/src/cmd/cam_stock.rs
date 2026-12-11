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

use crate::cmd::cam_field::Field;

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
#[derive(Clone, Debug)]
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

impl StockModel {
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
        StockModel { field: Field::at_cell([w, h, size[2].max(1e-3)], cell), floor: None, origin: StockOrigin::Blank }
    }

    /// A model that stands on a field some earlier consumer left: a plan rebuilt from a saved
    /// program. The field is already in this job's stock frame.
    pub fn from_field(field: Field) -> Self {
        StockModel { field, floor: None, origin: StockOrigin::Blank }
    }

    /// The pristine blank of a job **at one index**: the material where the blank's section really
    /// is, at the size a height map needs to cover every index.
    ///
    /// Round stock, a square bar and every flat job come back exactly as [`StockModel::blank`] gave
    /// them — the box they were always modelled as — because a section that is its own box has
    /// nothing to say that the box does not. A bar that is not square is different at each index:
    /// its surface stands where the bar's face is, and the cells beside it hold nothing at all.
    pub fn blank_of(job: &crate::cmd::cam::CamJob, a_deg: f64) -> Self {
        let size = job.stock_envelope();
        let Some(section) = job.blank_section() else { return StockModel::blank(size) };
        if !job.is_rotary_bar() {
            return StockModel::blank(size);
        }
        let at = section.at(a_deg);
        let top = -job.blank_top_at(a_deg);
        let solid = at.z_span();
        let (y0, y1) = (at.y[0], at.y[1]);
        let field = Field::on_section(size, PLAN_CELL_MM, top, solid, |_, y| y >= y0 && y <= y1);
        StockModel { field, floor: None, origin: StockOrigin::Blank }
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
        let (nx, ny) = (src.nx, src.ny);
        let field = Field::at_cell([src.width, src.height, src.stock], src.cell_size()[0]);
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
        Some(StockModel { field, floor: Some(floor), origin: StockOrigin::Carried { setup: setup.saturating_sub(1), thickness, words } })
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
        let mut out = StockModel::blank_of(job, target_a);
        if prior.is_empty() {
            return out;
        }
        let size = job.stock_envelope();
        let thickness = size[2].max(1e-3);
        let r_env = thickness * 0.5;
        let is_cyl = !job.is_rotary_bar();
        let r_cyl = job.stock.size[1].min(job.stock.size[2]) * 0.5;
        let [ox, oy] = job
            .setup
            .rotary
            .as_ref()
            .map_or([0.0, 0.0], |r| r.centre);
        // Rotation parameters `(sin(da), cos(da))` mapping a point in `target_a`'s axis-centered
        // `(y_t, z_t)` plane back into each earlier setup `prev_a`'s frame (`da = prev_a - target_a`).
        let rot_prior: Vec<(f64, f64, &Field)> = prior
            .iter()
            .map(|(pa, f)| {
                let (s, c) = (pa - target_a).to_radians().sin_cos();
                (s, c, f)
            })
            .collect();

        let (nx, ny) = (out.field.nx, out.field.ny);
        let mut floor = Field::at_cell([out.field.width, out.field.height, thickness], out.field.cell_size()[0]);
        let dz = 0.25_f64;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let nz = ((thickness / dz).ceil() as usize).max(4);

        for j in 0..ny {
            for i in 0..nx {
                let cell = j * nx + i;
                if out.field.material[cell] == 0 {
                    out.field.depth[cell] = thickness;
                    floor.depth[cell] = 0.0;
                    continue;
                }
                let [x, y_t] = out.field.cell_centre(i, j);
                let d_lo = out.field.depth[cell].clamp(0.0, thickness);
                let d_hi = if is_cyl { thickness } else { (d_lo + out.field.solid).min(thickness) };
                let mut first_d: Option<f64> = None;
                let mut last_d: Option<f64> = None;

                for k in 0..=nz {
                    #[allow(clippy::cast_precision_loss)]
                    let d_t = d_lo + (d_hi - d_lo) * (k as f64 / nz as f64);
                    let z_t = r_env - d_t;
                    if is_cyl {
                        let (s0, c0) = (-target_a).to_radians().sin_cos();
                        let y0 = y_t * c0 - z_t * s0 - ox;
                        let z0 = y_t * s0 + z_t * c0 - oy;
                        if y0 * y0 + z0 * z0 > (r_cyl + 1e-4) * (r_cyl + 1e-4) {
                            continue;
                        }
                    }
                    let mut alive = true;
                    for &(s, c, pf) in &rot_prior {
                        let y_p = y_t * c - z_t * s;
                        let z_p = y_t * s + z_t * c;
                        let d_p = r_env - z_p;
                        if d_p < 0.0 || d_p > thickness {
                            continue;
                        }
                        let [pcw, pch] = pf.cell_size();
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let pi = (((x + pf.width * 0.5) / pcw).floor().clamp(0.0, (pf.nx.saturating_sub(1)) as f64)) as usize;
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let pj = (((y_p + pf.height * 0.5) / pch).floor().clamp(0.0, (pf.ny.saturating_sub(1)) as f64)) as usize;
                        let pcell = pj * pf.nx + pi;
                        if pf.material[pcell] == 0 || d_p < pf.depth[pcell] - 1e-4 {
                            alive = false;
                            break;
                        }
                    }
                    if alive {
                        if first_d.is_none() {
                            first_d = Some(d_t);
                        }
                        last_d = Some(d_t);
                    }
                }

                if let (Some(top_d), Some(bot_d)) = (first_d, last_d) {
                    out.field.depth[cell] = top_d.clamp(0.0, thickness);
                    floor.depth[cell] = bot_d.clamp(top_d, thickness);
                } else {
                    out.field.depth[cell] = thickness;
                    floor.depth[cell] = 0.0;
                }
            }
        }
        out.floor = Some(floor);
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
        out
    }

    /// Whether this stock is a previous setup's work rather than a blank.
    pub fn carried(&self) -> bool {
        self.floor.is_some()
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

    /// How thick the material stands at `(x, y)`, mm: the far face less the surface this setup
    /// has cut down to. Zero where there is nothing left to cut.
    pub fn material_at(&self, x: f64, y: f64) -> f64 {
        if self.field.nx == 0 || self.field.ny == 0 {
            return 0.0;
        }
        let cell = self.cell(x, y);
        let floor = self.floor.as_ref().map_or(self.field.stock, |f| f.depth[cell]);
        (floor - self.field.depth[cell]).max(0.0)
    }

    /// The **thickest** material anywhere inside `region`, mm: the material a cut reaching to a
    /// single depth has to get down through. `0.0` when there is nothing left in it at all —
    /// the feature is already open — and also when the region covers no cell, which is the
    /// conservative direction for a depth and the honest one for an emptiness test that a caller
    /// must not read as "gone".
    pub fn most_material_in(&self, region: &Region) -> f64 {
        let Some(least_depth) = self.least_depth_in(region) else { return 0.0 };
        let Some(most_floor) = self.most_floor_in(region) else { return 0.0 };
        (most_floor - least_depth).max(0.0)
    }

    /// The thickest material under a set of holes' mouths, mm: each hole sweeps a disc of its own
    /// radius, and the answer is the most material anywhere in any of them.
    pub fn most_material_under(&self, holes: impl Iterator<Item = (P2, f64)>) -> f64 {
        let mut most = 0.0_f64;
        let mut seen = false;
        for (centre, radius) in holes {
            let r = radius.max(0.0);
            let mut least_depth = f64::INFINITY;
            let mut most_floor = f64::NEG_INFINITY;
            for j in self.rows(centre.y - r, centre.y + r) {
                let cy = -self.field.height / 2.0 + (j as f64 + 0.5) * self.field.cell_size()[1];
                for i in self.cols(centre.x - r, centre.x + r) {
                    let cx = -self.field.width / 2.0 + (i as f64 + 0.5) * self.field.cell_size()[0];
                    if (cx - centre.x).hypot(cy - centre.y) > r {
                        continue;
                    }
                    let k = j * self.field.nx + i;
                    least_depth = least_depth.min(self.field.depth[k]);
                    most_floor = most_floor.max(self.floor.as_ref().map_or(self.field.stock, |f| f.depth[k]));
                    seen = true;
                }
            }
            if seen && least_depth.is_finite() && most_floor.is_finite() {
                most = most.max((most_floor - least_depth).max(0.0));
            }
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
                    if self.floor_at_cell(cell) - f.depth[cell] <= GONE_MM {
                        open += 1;
                    }
                }
            }
        }
        (open, cells)
    }

    /// The **deepest** far face anywhere inside `region`, mm.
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
        let Some(floor) = &self.floor else { return self.field.clone() };
        let mut out = self.field.clone();
        for (cell, d) in out.depth.iter_mut().enumerate() {
            let left = (floor.depth[cell] - self.field.depth[cell]).max(0.0);
            *d = (self.field.stock - left).clamp(0.0, self.field.stock);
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
        let out = Field::at_cell([self.field.width, self.field.height, self.field.stock], cell);
        let Some(floor) = &self.floor else { return out };
        // **A carried stock starts where its material really is.** The block A cut and this setup
        // received turned over holds `t − d` mm of material in a column A cut `d` mm into, hanging
        // from *this* setup's top. The simulation needs both ends of that band: where the material
        // starts (`self.field.depth`, zero until this setup cuts) and where it ends (`floor`), and
        // `Field::end` is the channel that says the second. Without it the start field could only
        // be built as `stock − left` — the same amount of material drawn resting on the block's
        // floor — and every later reading of the field disagreed with the plan about where the
        // remnant sat.
        let [sw, sh] = self.field.cell_size();
        let (snx, sny) = (self.field.nx, self.field.ny);
        let mut depth = Vec::with_capacity(out.nx * out.ny);
        let mut ends = Vec::with_capacity(out.nx * out.ny);
        for j in 0..out.ny {
            for i in 0..out.nx {
                let [x, y] = out.cell_centre(i, j);
                let si = (((x + self.field.width / 2.0) / sw).floor() as isize).clamp(0, snx as isize - 1) as usize;
                let sj = (((y + self.field.height / 2.0) / sh).floor() as isize).clamp(0, sny as isize - 1) as usize;
                let src = sj * snx + si;
                let start = self.field.depth[src].clamp(0.0, out.stock);
                // `floor` is the **material left** per column (`thickness − A's cut` — see
                // `carried_from`), which is exactly where this setup's column ends: a column A took
                // through holds 0, an untouched one holds the whole blank. The inversion that reads
                // it as a cut depth turns the block inside out (holes solid, untouched open).
                //
                // It is indexed on **its own grid**, not this stock's: a carried stock's `floor`
                // is the field the previous setup left, and that field can be a finer one (a
                // surface pass hands on the cell it planned at), so one stock's `nx × ny` is not
                // the other's. Reading it with this grid's stride ran off the end of the vector on
                // the E13g lid's side B (`len is 1756170 but the index is 1756170`) and took
                // `cam.setup.sheet` down with it. Coordinates are the same in both frames — same
                // blank, same origin — so the column is the one this cell's centre falls in.
                let [fw, fh] = floor.cell_size();
                let fi = (((x + floor.width / 2.0) / fw).floor() as isize).clamp(0, floor.nx as isize - 1) as usize;
                let fj = (((y + floor.height / 2.0) / fh).floor() as isize).clamp(0, floor.ny as isize - 1) as usize;
                let end = floor.depth[fj * floor.nx + fi].clamp(start, out.stock);
                depth.push(start);
                ends.push(end);
            }
        }
        let mut out = out.with_ends(ends);
        out.depth = depth;
        out
    }

    /// The field itself, for the consumer that carries this stock on: a second setup, a
    /// simulation, a picture. `field.depth[i]` is how far cell `i` has been cut down.
    pub fn field(&self) -> &Field {
        &self.field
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
        self.field.depth[self.cell(x, y)].max(0.0)
    }

    /// The Z of the surface standing at `(x, y)` in the stock frame, mm: `0.0` at the blank's
    /// top, negative below it.
    pub fn surface_at(&self, x: f64, y: f64) -> f64 {
        -self.depth_at(x, y)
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
                let z_surf = -self.field.depth[iy * nx + ix].max(0.0);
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
        let r2 = r * r;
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
                    if dx * dx + dy * dy <= r2 + (cw.max(ch) * 0.5).powi(2) {
                        let d = f.depth[j * f.nx + i];
                        least = Some(least.map_or(d, |a: f64| a.min(d)));
                    }
                }
            }
        }
        least.map_or(0.0, |d| -d)
    }

    /// The least depth of material taken off anywhere inside `region`, mm. `None` when the
    /// region covers no cell at all.
    fn least_depth_in(&self, region: &Region) -> Option<f64> {
        let f = &self.field;
        if f.nx == 0 || f.ny == 0 || region.is_empty() {
            return None;
        }
        let [_, ch] = f.cell_size();
        let mut least: Option<f64> = None;
        for j in 0..f.ny {
            let y = -f.height / 2.0 + (j as f64 + 0.5) * ch;
            for (i0, i1) in self.spans(region, y) {
                for i in i0..=i1 {
                    let d = f.depth[j * f.nx + i];
                    least = Some(least.map_or(d, |a: f64| a.min(d)));
                }
            }
        }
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
        let [_, ch] = self.field.cell_size();
        let (nx, ny, height) = (self.field.nx, self.field.ny, self.field.height);
        for j in 0..ny {
            let y = -height / 2.0 + (j as f64 + 0.5) * ch;
            let spans = self.spans(region, y);
            for (i0, i1) in spans {
                for i in i0..=i1 {
                    let cap = self.floor_at_cell(j * nx + i);
                    let cell = &mut self.field.depth[j * nx + i];
                    let depth = depth.min(cap);
                    if depth > *cell {
                        *cell = depth;
                    }
                }
            }
        }
    }

    /// Take one round cut: a disc of `radius` at `centre`, down to `depth`. A drill's hole, a
    /// bore's opening, or the core a pocket's first plunge clears.
    pub fn cut_disc(&mut self, centre: P2, radius: f64, depth: f64) {
        if !depth.is_finite() || depth <= 0.0 || !radius.is_finite() || radius <= 0.0 {
            return;
        }
        let depth = depth.min(self.field.stock);
        let [cw, ch] = self.field.cell_size();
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
                let cap = self.floor_at_cell(j * nx + i);
                let cell = &mut self.field.depth[j * nx + i];
                let depth = depth.min(cap);
                if depth > *cell {
                    *cell = depth;
                }
            }
        }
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
        if region.is_empty() {
            self.cut_operation(segments, radius, tip);
            return;
        }
        let before = self.field.depth.clone();
        self.cut_operation(segments, radius, tip);
        let [_, ch] = self.field.cell_size();
        let (nx, ny, height) = (self.field.nx, self.field.ny, self.field.height);
        for j in 0..ny {
            let y = -height / 2.0 + (j as f64 + 0.5) * ch;
            let spans = self.spans(region, y);
            if spans.is_empty() {
                self.field.depth[j * nx..(j + 1) * nx].copy_from_slice(&before[j * nx..(j + 1) * nx]);
                continue;
            }
            let mut k = 0usize;
            for (i0, i1) in spans {
                if i1 < k {
                    continue;
                }
                while k < i0 {
                    self.field.depth[j * nx + k] = before[j * nx + k];
                    k += 1;
                }
                k = i1 + 1;
            }
            while k < nx {
                self.field.depth[j * nx + k] = before[j * nx + k];
                k += 1;
            }
        }
    }

    /// Take one **planned operation** off the stock: every cutting move it makes, swept by the
    /// cutter's radius, to the height the move reaches.
    ///
    /// This is the other way a row advances the model, and it is the one a job that already holds
    /// motion uses. The planner advances a row by its *target* ([`StockModel::cut_region`] and
    /// friends) because a proposal has no motion yet; a job has the motion, and what a reorder has
    /// to be judged against is what the program will really cut — the same sweep the simulator and
    /// `cam.verify` run, not a second guess at it. A rapid is not a cut: moving over material at
    /// clearance takes nothing off, and counting it would make every row look like it cut its whole
    /// travel.
    pub fn cut_operation(&mut self, segments: &[cam_core::model::Segment], radius: f64, tip: crate::cmd::cam_field::Tip) {
        if !radius.is_finite() || radius <= 0.0 {
            return;
        }
        let mut prev: Option<[f64; 3]> = None;
        for segment in segments {
            let to = segment.to();
            if let Some(from) = prev {
                match segment {
                    cam_core::model::Segment::Feed { .. } => {
                        self.field.cut(from, to, radius, tip);
                    }
                    cam_core::model::Segment::Arc { arc, .. } => {
                        // Sweep circular arcs along their true curve (not a straight chord from
                        // `from` to `to`, which cuts straight through the centre of circular grooves
                        // and leaves the actual circular band uncut in StockModel).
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
                        let arc_len = f64::midpoint(r0, r1) * sweep.abs();
                        let step = (self.cell_mm().max(0.15) * 0.5).min(radius * 0.5).max(0.1);
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let n = ((arc_len / step).ceil() as usize).clamp(4, 512);
                        let mut p_prev = from;
                        for k in 1..=n {
                            #[allow(clippy::cast_precision_loss)]
                            let t = k as f64 / n as f64;
                            let ang = a0 + sweep * t;
                            let r_here = r0 + (r1 - r0) * t;
                            let p_cur = if k == n {
                                to
                            } else {
                                [cx + r_here * ang.cos(), cy + r_here * ang.sin(), from[2] + (to[2] - from[2]) * t]
                            };
                            self.field.cut(p_prev, p_cur, radius, tip);
                            p_prev = p_cur;
                        }
                    }
                    cam_core::model::Segment::Rapid { .. } => {}
                }
            }
            prev = Some(to);
        }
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
                    let cap = self.floor_at_cell(j * nx + i);
                    let cell = &mut self.field.depth[j * nx + i];
                    let depth = depth.min(cap);
                    if depth > *cell {
                        *cell = depth;
                    }
                }
            }
        }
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
                    let cut = if kept.is_empty() || !inside(foot) { depth } else { kept_depth };
                    let cap = self.floor_at_cell(j * nx + i);
                    let cell = &mut self.field.depth[j * nx + i];
                    let cut = cut.min(cap);
                    if cut > *cell {
                        *cell = cut;
                    }
                }
            }
        }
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
        let (top, end) = self.band(index);
        end - top > GONE_MM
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

#[cfg(test)]
mod tests {
    use super::*;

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
}