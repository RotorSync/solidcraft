//! The simulated stock: a height field over the top of the stock, and the swept-disc cut that
//! lowers it.
//!
//! `cam.sim.*` reports this field to a caller and the Manufacture viewport draws it, so both
//! read one implementation: the checksum `cam.sim.run` returns is a checksum of the field the
//! window draws at that time, at the cell size the caller asked for (the window draws at
//! [`FIELD_CELL_MM`]).
//!
//! The frame is the CAM frame of `cam_core`: X and Y are centred on the stock, Z = 0 at its top
//! and cutting is negative. A cell holds how far its material has been cut down from the top,
//! never more than the stock is thick.

use crate::cmd::cam_mesh::CellRect;

/// Cells across the longer side of the field the viewport draws.
pub const FIELD_SIDE: usize = 220;
/// No drawn cell is bigger than this, in millimetres, so the edge of a cut is as smooth as the
/// resolution the view can afford rather than as coarse as the stock is big.
pub const FIELD_CELL_MM: f64 = 0.10;
/// The cell size `cam.sim.reset` builds when the caller names none, mm: a third of the default
/// 3.175 mm cutter, fine enough to resolve a wall and coarse enough to answer at once.
pub const DEFAULT_CELL_MM: f64 = 0.15;
/// The most cells a field may hold. A field carries two numbers per cell (the cut depth and how
/// much of the cell the cutter's rim reached), so this is 24 MB: enough for a 0.15 mm field over
/// a 180 mm square stock, and a refusal rather than an allocation when asked for more.
pub const MAX_CELLS: usize = 1_500_000;
/// The depth a cell's checksum is computed at, mm: a tenth of a micron, so a field's checksum does
/// not depend on the last bit of a `hypot` that differs between two machines.
const CHECKSUM_MM: f64 = 1e-4;

/// How long a piece of a move is cut in, mm: a quarter of the cutter's diameter and never more
/// than a quarter of a millimetre, which is Kiri:Moto's `rezstep = min(tool.maxDiameter(), 1) / 4`
/// (`src/kiri/mode/cam/work/anim-3d.js`).
///
/// A move cut whole would take its material off at once and the picture would jump a segment at a
/// time; cut in pieces this long, the material comes off where the cutter has actually been. The
/// pieces are also cheap: a piece's box is the width of the cutter and a step long, so cutting a
/// move in pieces costs less than cutting its whole bounding box in one go.
pub fn rezstep(radius: f64) -> f64 {
    let diameter = (2.0 * radius).max(1e-3);
    (diameter.min(1.0) / 4.0).max(1e-3)
}

/// One straight run of the tool, timed, as the simulator plays it.
#[derive(Clone, Copy, Debug)]
pub struct Move {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub rapid: bool,
    pub t0: f64,
    pub t1: f64,
    /// The radius of the cutter that makes this move, mm.
    ///
    /// Per move rather than per field: a job whose roughing pass is a 6 mm cutter and whose
    /// finishing pass is a 1 mm one sweeps a different disc for each, and a field built for the
    /// wide one would cut the finish pass too wide.
    pub radius: f64,
    /// The **shape of the cutter's cutting end**: a flat cylinder ([`Tip::Flat`], every cutter
    /// that is not a cone or a ball), a cone (a V-bit, a chamfer mill, an engraving bit) or a
    /// ball nose.
    ///
    /// The same outline the planner offsets by and the verifier sweeps is the one the simulator
    /// removes material with — `half_width(z) = tip_radius + z·tan(α/2)` for a cone, and
    /// `r − sqrt(r² − off²)` of rise for a ball — so a V-carve's or a deburr's mesh shows the
    /// sloped walls the plan really cuts instead of a uniform trench of the bit's waist. One
    /// shape, three consumers.
    pub tip: Tip,
}

/// The shape of a cutter's cutting end, as every consumer of a [`Move`] reads it.
///
/// Three shapes, one question: how far **above** its lowest point does the cutter's surface stand
/// `off` mm from its axis. [`Tip::rise`] is that one answer, and [`Tip::depth_at`] turns it into
/// the depth a cell is cut to; a cylinder answers 0 (a flat bottom), a cone answers the flank's
/// slope, a ball answers `r − sqrt(r² − off²)`. The simulator cuts with it and the verifier judges
/// with it, so neither can see a shape the other does not.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Tip {
    /// A flat-ended cutter: the whole disc reaches the move's Z.
    #[default]
    Flat,
    /// A cone: a V-bit, a chamfer mill, an engraving bit.
    Cone(Cone),
    /// A ball nose: a hemisphere of [`Ball::radius`].
    Ball(Ball),
}

impl Tip {
    /// The shape of a tool, or [`Tip::Flat`] for one whose cutting end is a cylinder.
    pub fn of(tool: &cam_core::Tool) -> Tip {
        if let Some(cone) = Cone::of(tool) {
            return Tip::Cone(cone);
        }
        if tool.kind == cam_core::ToolType::Ball
            && let Some(ball) = Ball::new(tool.radius())
        {
            return Tip::Ball(ball);
        }
        Tip::Flat
    }

    /// How far above its lowest point the cutting end stands `off` mm from its axis, mm.
    pub fn rise(&self, off: f64) -> f64 {
        match self {
            Tip::Flat => 0.0,
            Tip::Cone(c) => c.rise(off),
            Tip::Ball(b) => b.rise(off),
        }
    }

    /// The Z the cutting end reaches `off` mm from its axis, when its lowest point is at `tip_z`.
    pub fn z_at(&self, off: f64, tip_z: f64) -> f64 {
        tip_z + self.rise(off)
    }

    /// How deep below the surface the cutting end stands `off` mm from its axis, mm, when its
    /// lowest point is `tip_z` mm below the surface (negative, as every cut is).
    pub fn depth_at(&self, off: f64, tip_z: f64) -> f64 {
        (-self.z_at(off, tip_z)).max(0.0)
    }

    /// Whether the shape is a cylinder, whose cut does not depend on the distance from the axis.
    pub fn is_flat(&self) -> bool {
        matches!(self, Tip::Flat)
    }
}

/// A ball nose's hemisphere, as a move sweeps it: the cutting end of a ball mill.
///
/// The rise is the sphere's own: at `off` mm from the axis the surface stands
/// `r − sqrt(r² − off²)` above the ball's lowest point, which is 0 at the axis, `r(1 − √3/2)` at
/// half the radius and `r` at the waist. That curve — not the disc of the cutter's diameter — is
/// what makes a deburr pass leave a rounded bevel instead of a square-bottomed slot, and what
/// stops a shallow ball pass beside a wall being judged as though a flat of the same diameter had
/// been there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ball {
    /// The radius of the ball, mm.
    pub radius: f64,
}

impl Ball {
    /// A ball of `radius` mm, or `None` for a radius that is not one.
    pub fn new(radius: f64) -> Option<Ball> {
        (radius.is_finite() && radius > 0.0).then_some(Ball { radius })
    }

    /// How far above its lowest point the ball stands `off` mm from its axis, mm.
    ///
    /// Past the waist the sphere is gone and the cutter is its own shank; the rise stops at the
    /// radius, which is what keeps a deep pass from being drawn as a full sphere's flank.
    pub fn rise(&self, off: f64) -> f64 {
        let r = self.radius;
        let t = off.abs().min(r);
        r - (r * r - t * t).max(0.0).sqrt()
    }

    /// The radius the ball's surface stands at, `depth` mm above its lowest point: the inverse of
    /// [`Ball::rise`], mm.
    pub fn half_width_at(&self, depth: f64) -> f64 {
        let r = self.radius;
        let d = depth.max(0.0).min(r);
        (2.0 * r * d - d * d).max(0.0).sqrt()
    }

    /// The depth at which the ball's contact patch is `width` mm across, mm: `r − sqrt(r² −
    /// (width/2)²)`, the relation a deburr pass needs to turn a commanded edge break into a Z.
    ///
    /// `None` for a width the ball cannot cut — one wider than its own diameter.
    pub fn depth_for_width(&self, width: f64) -> Option<f64> {
        let half = width / 2.0;
        if !width.is_finite() || width <= 0.0 || half > self.radius + 1e-12 {
            return None;
        }
        Some(self.radius - (self.radius * self.radius - half * half).max(0.0).sqrt())
    }
}

/// A cone's cutting outline, as a move sweeps it.
///
/// The widths, not the angle: [`Cone::cot`] is `1 / tan(α/2)` — the millimetres of depth per
/// millimetre of half-width — because that is the direction every consumer works in here (from a
/// horizontal distance to the depth that reaches it), and a tangent recomputed per cell is a
/// tangent per cell too many.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    /// The radius of the flat at the point, mm: 0 for a sharp V.
    pub tip_radius: f64,
    /// `1 / tan(α/2)`, α the full included angle.
    pub cot: f64,
    /// How far above the point the cone reaches the cutter's full diameter, mm: the flank stops
    /// rising there and the cutter is a cylinder above it. Without it a groove deeper than the
    /// bit's own cone would be drawn with walls that go on sloping for ever.
    pub waist_rise: f64,
}

impl Cone {
    /// The cone of a tool, or `None` for a shape that is not one.
    pub fn of(tool: &cam_core::Tool) -> Option<Cone> {
        Cone::new(tool.tip_radius(), tool.half_angle()?, tool.radius())
    }

    /// A cone from the numbers a consumer holds: the flat at its point, its **half** angle in
    /// radians, and the radius of its waist.
    ///
    /// The verifier, the simulator and the planner each carry the tool in a different shape, and
    /// this is where they agree: one outline, three readers.
    pub fn new(tip_radius: f64, half_angle: f64, radius: f64) -> Option<Cone> {
        let tan = half_angle.tan();
        if !tan.is_finite() || tan <= 1e-9 || !radius.is_finite() || radius <= 0.0 {
            return None;
        }
        Some(Cone {
            tip_radius: tip_radius.max(0.0),
            cot: 1.0 / tan,
            waist_rise: (radius - tip_radius).max(0.0) / tan,
        })
    }

    /// How far **above** its point the cone's flank stands `off` mm from its axis, mm.
    ///
    /// Zero under the flat at the point, growing at `cot` per millimetre outwards, and stopping at
    /// the waist: past that the cutter is a cylinder and the wall is vertical.
    pub fn rise(&self, off: f64) -> f64 {
        (off - self.tip_radius).max(0.0).min(self.waist_rise) * self.cot
    }

    /// The Z the cone's flank reaches `off` mm from its axis, when its point is at `tip_z` mm.
    pub fn z_at(&self, off: f64, tip_z: f64) -> f64 {
        tip_z + self.rise(off)
    }

    /// How deep below the surface the cone's flank stands `off` mm from its axis, mm, when the
    /// point is `tip_z` mm below the surface (negative, as every cut is). 0 at the groove's own
    /// edge, `-tip_z` under the flat: the profile of a V.
    pub fn depth_at(&self, off: f64, tip_z: f64) -> f64 {
        (-self.z_at(off, tip_z)).max(0.0)
    }
}

/// The stock as a height field: the removed depth at each cell, mm below the top of the stock.
#[derive(Clone, Debug, Default)]
pub struct Field {
    pub nx: usize,
    pub ny: usize,
    pub width: f64,
    pub height: f64,
    /// How thick the stock is, so the field can say what fraction of it has come off.
    pub stock: f64,
    /// The mean depth the field started at, mm: 0 for a blank whose material starts at the top of
    /// the box it is drawn in (every flat job, every round blank), and more where a section leaves
    /// part of the box empty — a 4th-axis bar stands below the datum its index is planned in, and
    /// the cells beside it hold nothing at all.
    pub pristine: f64,
    /// Where the material's own surface stood when the field was built, mm below the datum: 0 for
    /// a blank that reaches the top of its box, and where the bar's face is at this index for one
    /// that does not. [`Field::deepest`] reports a cut from here, so a bar's face is not a cut.
    pub surface: f64,
    /// How thick the material at this index is, mm — the section's own height, where the box
    /// drawn round it is taller. [`Field::removed_fraction`] divides by this.
    pub solid: f64,
    /// 1 where there is material to cut, 0 where the section leaves the box empty. Every cell of a
    /// box blank is 1, which is what every field was before a bar had a section.
    pub material: Vec<u8>,
    pub depth: Vec<f64>,
    /// **Where each column's material ends**, mm below the top of the stock. `None` for a stock
    /// whose material reaches its own floor — every blank, every bar section, and every field this
    /// build drew before a carried stock existed — and `Some` for a **carried** stock: the block
    /// the previous setup cut, turned over, whose columns hold material from [`Field::depth`] down
    /// to here and are open below.
    ///
    /// A single depth channel cannot say this. The block turned over holds `t − d` mm of material
    /// in a column setup A cut `d` mm into; a lone height map can only draw that column either
    /// hanging from the top (depth 0, material `0 .. t − d`) or resting on the floor (depth `d`,
    /// material `d .. t`), and the two readings disagree about *where* the remnant sits. The
    /// planner read the first and the simulator the second, so a facing pass was credited with
    /// material the playback still showed standing — and a pass shallow enough to leave the
    /// remnant standing was credited with opening the mouth. Carrying the end as a second channel
    /// makes the two readings one: the material in a cell is `depth .. end`, whoever reads it.
    pub end: Option<Vec<f64>>,
    /// How much of each cell the cutter's edge reached: 1 well inside the disc, a half on the
    /// rim, 0 a cell outside it. The depth is all-or-nothing, but this says *where* the rim ran,
    /// so a wall can be drawn between two cell centres instead of snapped to the grid.
    pub cover: Vec<f64>,
}

/// The cells a field over `size` at `cell_mm` needs, `[nx, ny]`: as close to `cell_mm` as the
/// stock divides into, never fewer than two on either axis.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
pub fn cells_for(size: [f64; 3], cell_mm: f64) -> [usize; 2] {
    let (w, h) = (size[0].max(1e-3), size[1].max(1e-3));
    let nx = ((w / cell_mm).round() as usize).max(2);
    let ny = ((h / cell_mm).round() as usize).max(2);
    [nx, ny]
}

impl Field {
    /// A field for a stock of `size` millimetres at the resolution the viewport draws:
    /// [`FIELD_SIDE`] cells across its longer side, and square cells no bigger than
    /// [`FIELD_CELL_MM`].
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn for_stock(size: [f64; 3]) -> Self {
        let (w, h) = (size[0].max(1e-3), size[1].max(1e-3));
        // The longer side carries FIELD_SIDE cells and the cells are square, so both sides share
        // one step.
        let long = w.max(h);
        let step = (long / FIELD_SIDE as f64).min(FIELD_CELL_MM);
        let nx = ((w / step).round() as usize).clamp(2, FIELD_SIDE * 4);
        let ny = ((h / step).round() as usize).clamp(2, FIELD_SIDE * 4);
        Field::filled(nx, ny, w, h, size[2].max(1e-3))
    }

    /// A field for a stock of `size` millimetres with cells of `cell_mm`: the grid
    /// `cam.sim.reset` reports. The caller checks the cell count against [`MAX_CELLS`] first
    /// ([`cells_for`] says what it would be).
    pub fn at_cell(size: [f64; 3], cell_mm: f64) -> Self {
        let [nx, ny] = cells_for(size, cell_mm);
        Field::filled(nx, ny, size[0].max(1e-3), size[1].max(1e-3), size[2].max(1e-3))
    }

    fn filled(nx: usize, ny: usize, width: f64, height: f64, stock: f64) -> Self {
        Field {
            nx,
            ny,
            width,
            height,
            stock,
            pristine: 0.0,
            surface: 0.0,
            solid: stock,
            material: vec![1; nx * ny],
            depth: vec![0.0; nx * ny],
            end: None,
            cover: vec![0.0; nx * ny],
        }
    }

    /// **Give every cell an end**: how far below the top its material reaches, mm. A carried stock
    /// calls this with the previous setup's far face; every other stock reaches its own floor and
    /// leaves [`Field::end`] `None`, so a blank pays nothing for a channel it does not use.
    ///
    /// A vector of the wrong length is ignored rather than panicking: a field with an end the map
    /// does not cover would report material in cells it has no answer for.
    pub fn with_ends(mut self, ends: Vec<f64>) -> Self {
        if ends.len() == self.depth.len() {
            self.end = Some(ends.into_iter().map(|e| e.clamp(0.0, self.stock)).collect());
        }
        self
    }

    /// Where the material in one cell ends, mm below the top: the stock's own floor unless the
    /// field carries per-cell ends (a carried stock).
    pub fn end_at(&self, cell: usize) -> f64 {
        self.end.as_ref().map_or(self.stock, |e| e[cell])
    }

    /// **How much material stands in one cell**, mm: from the cut reached down to the cell's end,
    /// nothing where the cutter has been past the end of the column.
    pub fn material_left(&self, cell: usize) -> f64 {
        (self.end_at(cell) - self.depth[cell]).max(0.0)
    }

    /// A field that starts on the **section** a 4th-axis blank really is at one index, rather than
    /// on the top of the box drawn round it.
    ///
    /// `top` is where the material's own surface stands, mm below the field's datum, `solid` how
    /// thick the material at this index is, and `inside` says whether the section covers a cell. A
    /// cell the bar does not cover holds no material: it starts at the full thickness, which no
    /// cut can deepen, and it is not counted in what the program removed.
    ///
    /// A blank whose section **is** the box (every flat job, and round stock as this model reads
    /// it) is `Field::at_cell`: `top = 0`, `solid = stock`, every cell inside — the identical
    /// field, which is what keeps every program that already exists looking the same.
    pub fn on_section(size: [f64; 3], cell_mm: f64, top: f64, solid: f64, inside: impl Fn(f64, f64) -> bool) -> Self {
        let mut f = Field::at_cell(size, cell_mm);
        let stock = f.stock;
        let top = top.clamp(0.0, stock);
        for j in 0..f.ny {
            for i in 0..f.nx {
                let [x, y] = f.cell_centre(i, j);
                let cell = j * f.nx + i;
                if inside(x, y) {
                    f.depth[cell] = top;
                    f.material[cell] = 1;
                } else {
                    f.depth[cell] = stock;
                    f.material[cell] = 0;
                }
            }
        }
        let cells = f.depth.len().max(1) as f64;
        f.pristine = f.depth.iter().sum::<f64>() / cells;
        f.surface = top;
        f.solid = solid.max(1e-9);
        f
    }

    /// The size of one cell, mm.
    pub fn cell_size(&self) -> [f64; 2] {
        [self.width / self.nx as f64, self.height / self.ny as f64]
    }

    /// The X and Y of a cell's centre, mm in the stock frame.
    pub fn cell_centre(&self, i: usize, j: usize) -> [f64; 2] {
        let [cw, ch] = self.cell_size();
        #[allow(clippy::cast_precision_loss)]
        [(-self.width / 2.0 + (i as f64 + 0.5) * cw), (-self.height / 2.0 + (j as f64 + 0.5) * ch)]
    }

    /// This field drawn on a grid `factor` cells a cell: each `factor × factor` block of cells
    /// becomes one, holding the deepest depth in the block.
    ///
    /// This is the viewport's far zoom. The field's own cells are a tenth of a millimetre because
    /// that is what the cutter's swept disc needs; at the machine's framing that cell is a fifth
    /// of a pixel, and the 814 k triangles the mesh builds from it cost ~8 ms a frame to rasterise
    /// at under a pixel each. Detail finer than the screen is not drawn, so a mesh is built over
    /// this copy instead and the stock costs what can be seen.
    ///
    /// The block keeps the *deepest* cell, not the mean: a block the cutter entered is drawn cut,
    /// so coarsening rounds a cut out by at most one drawn cell and never leaves material standing
    /// where the tool demonstrably went. Coverage is carried the same way, by its deepest value:
    /// the painter reads it to light the walls it finds, and a coarse copy with the coverage
    /// blanked would light a stock the cut never touched.
    pub fn downsampled(&self, factor: usize) -> Field {
        let factor = factor.max(1);
        let mut out = Field::filled(self.nx.div_ceil(factor).max(2), self.ny.div_ceil(factor).max(2), self.width, self.height, self.stock);
        if self.end.is_some() {
            out.end = Some(vec![self.stock; out.depth.len()]);
        }
        self.downsample_into(&mut out, factor, CellRect::whole(self.nx, self.ny));
        out
    }

    /// Bring `out` — a downsampled copy of this field at `factor` cells a cell — up to date over
    /// `rect` of *this* field's cells: the region a simulation step cut.
    ///
    /// A step then costs the cells it touched rather than a pass over the stock, which is what
    /// makes a coarse copy cheap enough to stay in step with playback instead of lagging behind
    /// the cut. `rect` is widened to whole blocks, so no drawn cell is left half recomputed.
    pub fn downsample_into(&self, out: &mut Field, factor: usize, rect: CellRect) {
        let factor = factor.max(1);
        if out.nx == 0 || out.ny == 0 {
            return;
        }
        let i0 = rect.i0 / factor;
        let i1 = rect.i1.div_ceil(factor).min(out.nx);
        let j0 = rect.j0 / factor;
        let j1 = rect.j1.div_ceil(factor).min(out.ny);
        for j in j0..j1 {
            for i in i0..i1 {
                let mut deep = 0.0_f64;
                let mut cov = 0.0_f64;
                let mut least = f64::INFINITY;
                for jj in j * factor..((j + 1) * factor).min(self.ny) {
                    for ii in i * factor..((i + 1) * factor).min(self.nx) {
                        let at = jj * self.nx + ii;
                        deep = deep.max(self.depth[at]);
                        cov = cov.max(self.cover[at]);
                        if let Some(e) = &self.end {
                            least = least.min(e[at]);
                        }
                    }
                }
                out.depth[j * out.nx + i] = deep;
                out.cover[j * out.nx + i] = cov;
                if self.end.is_some() {
                    // A carried stock's coarse copy keeps the **shallowest** end in the block: a
                    // drawn cell that hangs deeper than the block's own material would show
                    // material under an opening the block does not have.
                    if let Some(e) = out.end.as_mut() {
                        e[j * out.nx + i] = least.min(self.stock);
                    }
                }
            }
        }
    }

    /// Lower every cell the cutter covers while it runs along one move. The disc is the tool's
    /// radius; the height is the tool's Z at the closest point of the move, so a ramp cuts a
    /// ramp and a plunge cuts where it lands.
    ///
    /// A **cone** cuts to its own outline instead of to a flat: a cell `off` mm from the axis is
    /// taken down to where the flank stands there, `(off − tip_radius) / tan(α/2)` above the point's
    /// depth — so the groove is deepest under the point and shallower towards its edge, which is
    /// what makes the walls of an engraving or a V-carve slope in the mesh.
    ///
    /// Returns the box of the cells whose depth it changed — nothing but a dry pass over air
    /// returns `None` — which is the region a mesh or a picture of the stock has to be rebuilt
    /// for. A cell that was already deeper is not in it.
    pub fn cut(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip) -> Option<CellRect> {
        let [cw, ch] = self.cell_size();
        let r = radius.max(cw.min(ch) * 0.5);
        let (x0, x1) = (from[0].min(to[0]) - r, from[0].max(to[0]) + r);
        let (y0, y1) = (from[1].min(to[1]) - r, from[1].max(to[1]) + r);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (i0, i1) =
            ((((x0 + self.width / 2.0) / cw).floor().max(0.0)) as usize, (((x1 + self.width / 2.0) / cw).ceil().min(self.nx as f64)) as usize);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (j0, j1) =
            ((((y0 + self.height / 2.0) / ch).floor().max(0.0)) as usize, (((y1 + self.height / 2.0) / ch).ceil().min(self.ny as f64)) as usize);
        let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
        let len2 = dx * dx + dy * dy;
        let mut changed: Option<CellRect> = None;
        for j in j0..j1.min(self.ny) {
            #[allow(clippy::cast_precision_loss)]
            let cy = -self.height / 2.0 + (j as f64 + 0.5) * ch;
            for i in i0..i1.min(self.nx) {
                #[allow(clippy::cast_precision_loss)]
                let cx = -self.width / 2.0 + (i as f64 + 0.5) * cw;
                // The closest point of the move to this cell's centre.
                let t = if len2 > 0.0 { (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                let px = from[0] + dx * t;
                let py = from[1] + dy * t;
                let off = (cx - px).hypot(cy - py);
                if off > r {
                    continue;
                }
                let z = if len2 > 0.0 { from[2] + (to[2] - from[2]) * t } else { from[2].min(to[2]) };
                if z >= -1e-9 {
                    continue;
                }
                // A cell is either under the tool's edge or it is not. Sharing it out by the
                // fraction the rim covers leaves a fringe of cells standing at a dozen different
                // heights along every wall, and a dozen heights is what fur looks like. The wall
                // belongs to the mesh, which draws it as a vertical face. Never deeper than the
                // stock, either.
                //
                // A cone is the exception, and it is not a rim effect: its flank *is* the wall,
                // a straight slope from the point out to the groove's edge, and the depth a cell
                // is taken to is that slope's own — which is what makes the mesh's wall sloped
                // rather than vertical.
                let taken = tip.depth_at(off, z).min(self.end_at(j * self.nx + i));
                if taken > 0.0 {
                    let cell = &mut self.depth[j * self.nx + i];
                    if taken > *cell {
                        *cell = taken;
                        let one = CellRect::new(i, j, i + 1, j + 1);
                        changed = Some(match changed {
                            Some(c) => c.union(one),
                            None => one,
                        });
                    }
                }
                // Where the rim ran through this cell, kept as a share so a drawn wall can sit on
                // the curve the cutter traced rather than on the nearest cell edge.
                let share = ((r - off) / cw.min(ch) + 0.5).clamp(0.0, 1.0);
                let seen = &mut self.cover[j * self.nx + i];
                if share > *seen {
                    *seen = share;
                }
            }
        }
        changed
    }

    /// Lower the stock along the part of a move between `f0` and `f1` of the way along it, 0 being
    /// its start and 1 its end. The move is cut in pieces no longer than [`rezstep`], and a piece is
    /// only begun once the clock has reached it, so material comes off where the cutter has been
    /// rather than all at once when the move ends. A step that crosses a move from `f0` to `f1`
    /// cuts the pieces it crossed and leaves the ones it crossed before alone: the cost of a step
    /// is the ground the tool covered, not the length of the move.
    ///
    /// The pieces are anchored to the move's own start, so the piece a fraction falls in does not
    /// depend on where a step began: cutting a move step by step leaves the field one call leaves.
    ///
    /// Returns the box of the cells whose depth changed, exactly as [`Field::cut`] does.
    pub fn sweep_between(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip, f0: f64, f1: f64) -> Option<CellRect> {
        let step = rezstep(radius);
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let span = dx.abs().max(dy.abs()).max(dz.abs());
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let steps = if span <= step { 1 } else { (span / step).ceil() as usize };
        let (f0, f1) = (f0.clamp(0.0, 1.0), f1.clamp(0.0, 1.0));
        if f1 <= f0 + 1e-12 {
            return None;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let at = |k: usize| {
            let t = k as f64 / steps as f64;
            [from[0] + dx * t, from[1] + dy * t, from[2] + dz * t]
        };
        // The pieces are anchored to the move's own start, so the piece a fraction falls in is the
        // same one however the move is cut up: a step cuts the pieces it crossed and nothing it
        // crossed before, and the field a whole move leaves is the field these steps leave.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let piece = |f: f64| ((f * steps as f64) + 1e-9).floor().min(steps as f64) as usize;
        let (done0, done1) = (piece(f0), piece(f1));
        let mut changed: Option<CellRect> = None;
        for k in done0..done1 {
            merge(&mut changed, self.cut(at(k), at(k + 1), radius, tip));
        }
        // The piece the clock is standing in, cut as far as the clock has reached — always a
        // shorter piece of the one the next step will cut whole, so it can never cut deeper than
        // that step will.
        #[allow(clippy::cast_precision_loss)]
        let into = f1 * steps as f64 - done1 as f64;
        if into > 1e-9 && done1 < steps {
            let q = [from[0] + dx * f1, from[1] + dy * f1, from[2] + dz * f1];
            merge(&mut changed, self.cut(at(done1), q, radius, tip));
        }
        changed
    }

    /// Lower the stock along the first `f` of a move, in pieces no longer than [`rezstep`].
    pub fn sweep_to(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip, f: f64) -> Option<CellRect> {
        self.sweep_between(from, to, radius, tip, 0.0, f)
    }

    /// Lower the stock along one whole move, in pieces no longer than [`rezstep`]: what
    /// [`Field::sweep_to`] does at `f = 1`.
    pub fn sweep(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip) -> Option<CellRect> {
        self.sweep_to(from, to, radius, tip, 1.0)
    }

    /// The share of the material that has come off: the cut over the cells that hold material, in
    /// mm, over how thick that material is, 0..1.
    ///
    /// Measured from the material's **own** surface and its own thickness, so a blank whose
    /// section leaves part of its box empty starts at 0 and a cut is the only thing that moves it.
    /// On a box blank — every flat job, every round blank — this is the mean cut over the stock,
    /// which is the number it has always been.
    pub fn removed_fraction(&self) -> f64 {
        let mut cut = 0.0;
        let mut cells = 0usize;
        for (i, d) in self.depth.iter().enumerate() {
            if self.material.get(i).copied().unwrap_or(1) != 0 {
                // A carried stock's cells do not all hold the full thickness: what came off a cell
                // is measured from the stock's own top down to where its material still ends, not
                // from the cut alone — a column that was mostly void before the program began has
                // never "had 25 mm taken off it".
                match &self.end {
                    Some(ends) => cut += self.stock - (ends[i] - *d).max(0.0),
                    None => cut += (*d - self.surface).max(0.0),
                }
                cells += 1;
            }
        }
        if cells == 0 {
            return 0.0;
        }
        #[allow(clippy::cast_precision_loss)]
        let mean = cut / cells as f64;
        (mean / self.solid.max(1e-9)).clamp(0.0, 1.0)
    }

    /// The deepest cut, mm below the surface the material was at, never negative: the deepest
    /// cell that holds material and has been reached.
    ///
    /// Cells beside a bar hold nothing, and reporting their full thickness as a depth of cut would
    /// say the program had gone through the whole blank at every index.
    pub fn deepest(&self) -> f64 {
        let mut deepest = 0.0_f64;
        for (i, d) in self.depth.iter().enumerate() {
            if self.material.get(i).copied().unwrap_or(1) != 0 {
                deepest = deepest.max(*d - self.surface);
            }
        }
        deepest.max(0.0)
    }

    /// How many cells have had material taken off them.
    pub fn cut_cells(&self) -> usize {
        self.depth
            .iter()
            .enumerate()
            .filter(|(i, d)| **d > self.surface + 1e-9 && self.material.get(*i).copied().unwrap_or(1) != 0)
            .count()
    }

    /// A fingerprint of the whole field: its size, its cell size, and the depth of every cell at
    /// [`CHECKSUM_MM`], so two calls that cut the same stock to the same shape agree and a call
    /// that differs anywhere does not.
    pub fn checksum(&self) -> u64 {
        let mut h = FNV_OFFSET;
        for v in [self.nx as f64, self.ny as f64, self.width, self.height, self.stock] {
            h = fnv(h, quantised(v));
        }
        for d in &self.depth {
            h = fnv(h, quantised(*d));
        }
        if let Some(ends) = &self.end {
            // A carried stock's ends are part of its shape: two fields with the same depths but a
            // block on the floor and a block hanging from the top are not the same stock.
            // The marker is a `u64` sentinel, not a quantised millimetre: `quantised(255.0)` would
            // collide with a real end 255 mm below the face, and the point of the marker is that no
            // field value can produce it.
            h = fnv(h, u64::from(u8::MAX));
            for e in ends {
                h = fnv(h, quantised(*e));
            }
        }
        h
    }

    /// A fingerprint of one row of the field, row `j`: enough to compare against another field's
    /// same row without carrying every cell.
    pub fn row_digest(&self, j: usize) -> u64 {
        let mut h = FNV_OFFSET;
        if j >= self.ny {
            return h;
        }
        for i in 0..self.nx {
            h = fnv(h, quantised(self.depth[j * self.nx + i]));
        }
        h
    }
}

/// The stock after every move up to `t`: the height field, the material taken off, and the
/// deepest cut. This is the removal itself — each move that reaches the material sweeps the
/// cutter's disc along its whole length.
pub struct Frame {
    /// The field itself, so the view can stand it up in 3D rather than paste a picture of it.
    pub grid: Field,
    pub removed: f64,
    pub min_z: f64,
    pub time: f64,
    /// Moves that reached the material, of the ones played.
    pub cut_moves: usize,
    /// Moves played up to `t`.
    pub played: usize,
}

pub fn build(moves: &[Move], base: &Field, t: f64) -> Frame {
    let mut grid = base.clone();
    let mut cut_moves = 0usize;
    let mut played = 0usize;
    for m in moves {
        if m.t0 >= t {
            break;
        }
        played += 1;
        let f = if m.t1 <= m.t0 + 1e-9 { 1.0 } else { ((t - m.t0) / (m.t1 - m.t0)).clamp(1e-9, 1.0) };
        let to = [m.from[0] + (m.to[0] - m.from[0]) * f, m.from[1] + (m.to[1] - m.from[1]) * f, m.from[2] + (m.to[2] - m.from[2]) * f];
        if to[2] < -1e-9 || m.from[2] < -1e-9 {
            grid.sweep_to(m.from, m.to, m.radius, m.tip, f);
            cut_moves += 1;
        }
    }
    let removed = grid.removed_fraction();
    let deepest = grid.deepest();
    // Nothing cut is 0, not -0: the reply is read by an agent, and "-0.0 mm" reads as a cut.
    let min_z = if deepest > 0.0 { -deepest } else { 0.0 };
    Frame { grid, removed, min_z, time: t, cut_moves, played }
}

/// Carry `grid` forward from the motion up to `from_t` to the motion up to `to_t`, in place, and
/// return the box of the cells whose depth changed.
///
/// This is what a playback step costs: `from_t` must be a time `grid` already stands at (the
/// field [`build`] gives for it), and only what the cutter swept since then is cut. Rebuilding the
/// whole job per frame — replaying every move of a nineteen-thousand-move program for a tenth of a
/// second of motion — is what a step used to cost, and it is why the material arrived in lumps.
///
/// The move the clock is part-way through has its own slice re-cut from its start. Removal only
/// ever deepens a cell, so cutting the same slice twice leaves the field where cutting it once
/// does, and the field this leaves is the one [`build`] gives for `to_t`.
///
/// A `to_t` before `from_t` cannot be carried forward (material does not go back on), so the
/// caller rebuilds instead; nothing here lowers that guard.
pub fn advance(moves: &[Move], grid: &mut Field, from_t: f64, to_t: f64) -> Option<CellRect> {
    let mut changed = None;
    if to_t <= from_t {
        return None;
    }
    for m in moves {
        if m.t0 >= to_t {
            break;
        }
        // A move that ended before the clock reached `from_t` is already in the field.
        if m.t1 <= from_t {
            continue;
        }
        let span = m.t1 - m.t0;
        // The part of this move the clock crossed: everything after the last frame is cut, and the
        // pieces it crossed before are left alone. That is what keeps a step's cost and its dirty
        // box to the ground the tool actually covered, however long the move is.
        let f0 = if span <= 1e-9 { 0.0 } else { ((from_t - m.t0) / span).clamp(0.0, 1.0) };
        let f1 = if span <= 1e-9 { 1.0 } else { ((to_t - m.t0) / span).clamp(0.0, 1.0) };
        if f1 <= f0 {
            continue;
        }
        let z0 = m.from[2] + (m.to[2] - m.from[2]) * f0;
        let z1 = m.from[2] + (m.to[2] - m.from[2]) * f1;
        if z0 < -1e-9 || z1 < -1e-9 {
            merge(&mut changed, grid.sweep_between(m.from, m.to, m.radius, m.tip, f0, f1));
        }
    }
    changed
}

/// **What a program spends its cutting moves on**: the material, or the air over it.
///
/// A move is a *cutting* move when either end is below the stock's top — the simulator counts
/// those as `cut_moves`. That number cannot tell a pass that takes material from one that travels
/// through a region an earlier pass already opened, and on a second setup that is exactly the
/// difference between rest machining and cutting air. This walks one program over the stock it
/// starts on and splits the cutting moves by whether the field under them got deeper.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Air {
    /// Cutting moves that lowered a cell: they took material off.
    pub engaged: usize,
    /// Cutting moves that lowered nothing: a pass over ground the program ahead of them cleared.
    pub air: usize,
}

/// Count one program's cutting moves by whether they removed anything, from `base`.
///
/// `base` is the stock the program starts on — the blank, or a carried setup's block. The moves
/// are swept in program order into a copy of it, so "nothing to cut" means nothing left by the
/// moves before this one, which is the same order the planner measured the rows in.
///
/// A move's box is the cutter's disc round both ends, padded by a cell: the field is only ever
/// lowered, so the depth sum over that box answers "did anything come off" without a second sweep.
pub fn air_moves(moves: &[Move], base: &Field) -> Air {
    let mut grid = base.clone();
    let [cw, ch] = grid.cell_size();
    let mut out = Air::default();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let cell = |v: f64, span: f64, c: f64| -> usize {
        let n = ((v + span / 2.0) / c).floor();
        if n < 0.0 { 0 } else { n as usize }
    };
    for m in moves {
        if m.from[2] >= -1e-9 && m.to[2] >= -1e-9 {
            continue;
        }
        let pad = m.radius + cw.max(ch);
        let i0 = cell(m.from[0].min(m.to[0]) - pad, grid.width, cw);
        let i1 = (cell(m.from[0].max(m.to[0]) + pad, grid.width, cw) + 1).min(grid.nx);
        let j0 = cell(m.from[1].min(m.to[1]) - pad, grid.height, ch);
        let j1 = (cell(m.from[1].max(m.to[1]) + pad, grid.height, ch) + 1).min(grid.ny);
        let before = depth_sum(&grid, i0, i1, j0, j1);
        grid.sweep_between(m.from, m.to, m.radius, m.tip, 0.0, 1.0);
        if depth_sum(&grid, i0, i1, j0, j1) > before + 1e-9 {
            out.engaged += 1;
        } else {
            out.air += 1;
        }
    }
    out
}

/// The material taken off over one box of cells, in cell-millimetres: the field is only ever
/// lowered, so a larger number after a sweep is a sweep that cut.
fn depth_sum(field: &Field, i0: usize, i1: usize, j0: usize, j1: usize) -> f64 {
    let mut sum = 0.0;
    for j in j0..j1.min(field.ny) {
        let row = j * field.nx;
        for i in i0..i1.min(field.nx) {
            sum += field.depth[row + i];
        }
    }
    sum
}

/// Add `r` to the running box `into`, which stays `None` while nothing was cut.
fn merge(into: &mut Option<CellRect>, r: Option<CellRect>) {
    let Some(r) = r else { return };
    *into = Some(match *into {
        Some(c) => c.union(r),
        None => r,
    });
}

/// The offset basis of FNV-1a, 64 bit.
const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;

/// FNV-1a over the bytes of one number, so a fingerprint is stable across builds and machines.
fn fnv(mut h: u64, v: u64) -> u64 {
    for shift in [0, 8, 16, 24, 32, 40, 48, 56] {
        h ^= (v >> shift) & 0xff;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// A depth as the whole number of [`CHECKSUM_MM`] steps it is, so a fingerprint does not depend on
/// the last bit of the arithmetic that produced it.
fn quantised(v: f64) -> u64 {
    let q = (v / CHECKSUM_MM).round();
    if q.is_finite() && q >= 0.0 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = q as u64;
        n
    } else {
        0
    }
}

#[cfg(test)]
#[path = "cam_field_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
