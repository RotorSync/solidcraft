//! The simulated stock as a closed triangle mesh: the height field of [`crate::cmd::cam_field`]
//! stood up as real geometry, so the viewport can draw it through the GPU's depth buffer instead
//! of painting flat quads in a hand-written order.
//!
//! # The frame, and which axis is up
//!
//! The CAM frame of `cam_core`: X and Y are centred on the stock and **Z is up**, Z = 0 at the top
//! of the stock, every cut going down (negative). That is read from the code, not assumed:
//! `cam_field`'s own doc comment says "Z = 0 at its top and cutting is negative", `Field::cut`
//! stores `-z` as a cell's depth, and the Manufacture viewport draws the block from `z = 0` down
//! to `-size[2]` (`crates/ui-egui/src/manufacture.rs`, the `edge` closure). So a cell's surface
//! sits at `z = -depth`, the top surface's normal is `(0, 0, 1)`, and row 0 of the field is the
//! stock's -Y row ([`crate::cmd::cam_field::Field::cell_centre`]).
//!
//! # Winding
//!
//! Triangles are **counter-clockwise seen from outside**, the convention
//! `solidcraft_geom::Mesh::triangles` documents and the one the GPU's solid pipelines draw:
//! `crates/gpu/src/view.rs` leaves `front_face` at wgpu's default (`Ccw`) and passes
//! `cull_mode: None` for every solid triangle pipeline, so nothing is culled by winding — but the
//! fragment shader does read `@builtin(front_facing)` for the section cap, so a face has to be
//! wound the right way round to read as the outside of the stock. Every face here is wound so that
//! `cross(b - a, c - a)` points out of the material, and each vertex normal is that same
//! direction at unit length.
//!
//! # Heights, and what `wall_eps` is for
//!
//! A cell is drawn at its field depth rounded to the nearest multiple of `wall_eps` — the mesh's
//! height grid. Two neighbouring cells on the same multiple are coplanar, so no wall is emitted
//! between them: the step is *flattened* into that plane, and the two surfaces really do meet.
//! Two cells on different multiples get a real wall, of the difference between their multiples:
//! thin, but never dropped, and never of zero area. So the choice is made once, by `wall_eps`, and
//! not by the size of the step in front of it. With the default 0.01 mm the drawn height is within
//! 0.005 mm of the field's — a twentieth of a 0.1 mm cell — and a step of exactly `wall_eps` is a
//! wall exactly `wall_eps` tall.
//!
//! # What is emitted
//!
//! - **Top**: one quad per cell at that cell's height, normal `(0, 0, 1)`. With
//!   [`MeshOpts::merge_runs`] a run of equal-depth cells in a row becomes a single quad instead.
//! - **Step walls**: for every 4-neighbour pair on different height-grid multiples, a vertical
//!   quad from the lower surface up to the higher one, facing away from the higher cell: the
//!   pocket edge as a real edge. A wall is cut into bands at every height its two end corners
//!   carry between its own, so the vertical edge it shares with the walls at that corner is the
//!   same edge. Without that cut, a step meeting a step at a corner leaves an edge used once and
//!   the mesh is not watertight.
//! - **Skirt**: the stock's four sides, from its top edge down to its underside, cell by cell.
//! - **Bottom**: the stock's underside, when [`MeshOpts::bottom`], as a fan from the middle out to
//!   the perimeter, so its boundary is the skirt's bottom edge segment for segment and the two
//!   close exactly rather than leaving a T-junction along every side.
//!
//! # Layout, and the dirty rebuild
//!
//! Everything is written in one fixed order: the top (per cell, in cell order), the walls (per row
//! of cells), the bottom. A cell's top quad therefore has a fixed slot — vertex `4k`, index `6k`
//! for cell `k = j * nx + i` — and a row's walls sit in one contiguous span. [`CamMesh::rebuild_dirty`]
//! rewrites exactly those: the dirty cells' top quads in place, and the walls of the rows a dirty
//! cell can reach, spliced into the wall span. The result is bitwise the mesh [`CamMesh::build`]
//! gives for the same field.
//!
//! `merge_runs` makes the top's layout depend on the whole field, so a dirty rebuild there is a
//! full build: run merging buys triangles at the cost of the incremental update.

use cam_core::model::Stock;

use crate::cmd::cam_field::Field;

/// The height difference, mm, at or below which two neighbouring cells are drawn as one plane
/// rather than as a wall.
pub const DEFAULT_WALL_EPS: f32 = 0.01;

/// How many cells either side of a wall its normal is read over. A pocket's wall is a staircase
/// of cell-wide risers; over this window the gradient is the direction the wall faces, and it is
/// slow enough that one riser does not answer for its own step alone (see `face_normal`). It is
/// also the radius the field is averaged over before that read (see [`CamMesh::build_shade`]).
const WALL_NORMAL_CELLS: usize = 8;

/// How far, mm, a single cell has to stand above all four of its neighbours before it is read as
/// a sampling pinhole rather than as a feature (see [`Grid::depth`]). A cell is 0.1 mm across on
/// the pinned job and the cutter is 3.175 mm wide, so nothing a cutter leaves is one cell across
/// and half a millimetre tall.
const PINHOLE_MM: f64 = 0.5;

/// A rectangle of cells, `[i0, i1) x [j0, j1)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CellRect {
    pub i0: usize,
    pub j0: usize,
    pub i1: usize,
    pub j1: usize,
}

/// One piece of a mesh, indexed from zero over its own vertices: the vertices it uses and the
/// triangles among them.
///
/// A band of rows owns two of these — its cells' top quads and its rows' walls — and the stock's
/// underside is a third that never changes. Each piece is self-contained (every index names a
/// vertex inside `vertices`), so a band can be handed to the renderer as a block of its own and
/// uploaded without touching any other band.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MeshSlice {
    pub vertices: std::ops::Range<u32>,
    pub indices: std::ops::Range<u32>,
}

impl CellRect {
    /// The rectangle over cells `i0..i1` and `j0..j1`.
    pub fn new(i0: usize, j0: usize, i1: usize, j1: usize) -> CellRect {
        CellRect { i0, j0, i1, j1 }
    }

    /// Every cell of a field `nx` by `ny`.
    pub fn whole(nx: usize, ny: usize) -> CellRect {
        CellRect { i0: 0, j0: 0, i1: nx, j1: ny }
    }

    /// The one cell `(i, j)`.
    pub fn cell(i: usize, j: usize) -> CellRect {
        CellRect { i0: i, j0: j, i1: i + 1, j1: j + 1 }
    }

    /// Whether it covers no cell.
    pub fn is_empty(&self) -> bool {
        self.i1 <= self.i0 || self.j1 <= self.j0
    }

    /// The cells either rectangle covers.
    pub fn union(self, o: CellRect) -> CellRect {
        if self.is_empty() {
            return o;
        }
        if o.is_empty() {
            return self;
        }
        CellRect { i0: self.i0.min(o.i0), j0: self.j0.min(o.j0), i1: self.i1.max(o.i1), j1: self.j1.max(o.j1) }
    }

    /// The rectangle grown by `n` cells on every side and clipped to a field `nx` by `ny`.
    pub fn grown(self, n: usize, nx: usize, ny: usize) -> CellRect {
        CellRect {
            i0: self.i0.saturating_sub(n),
            j0: self.j0.saturating_sub(n),
            i1: self.i1.saturating_add(n).min(nx),
            j1: self.j1.saturating_add(n).min(ny),
        }
    }
}

/// How to build the mesh.
#[derive(Clone, Copy, Debug)]
pub struct MeshOpts {
    /// The height difference, mm, at or below which neighbouring cells are one plane and above
    /// which they are a wall. See the module docs.
    pub wall_eps: f32,
    /// Emit the stock's four sides, from its top edge down to its underside.
    pub skirt: bool,
    /// Emit the stock's underside, so the surface is closed.
    pub bottom: bool,
    /// Merge runs of equal-depth cells in a row into one quad. Trades the in-place dirty rebuild
    /// for a lower triangle count.
    pub merge_runs: bool,
}

impl Default for MeshOpts {
    fn default() -> Self {
        MeshOpts { wall_eps: DEFAULT_WALL_EPS, skirt: true, bottom: true, merge_runs: false }
    }
}

/// A closed triangle mesh of the simulated stock.
#[derive(Clone, Debug)]
pub struct CamMesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
    /// `[min_x, min_y, min_z, max_x, max_y, max_z]` of `positions`.
    pub bounds: [f32; 6],
    /// The grid the mesh was built over, so a rebuild can tell whether it is the same field.
    grid: Grid,
    opts: MeshOpts,
    /// The cells marked dirty since the last rebuild.
    dirty: Option<CellRect>,
    /// Where each row's wall geometry starts in this mesh's buffers, and the end of the last one:
    /// `wall_v[j]` is the first vertex of row `j`'s walls, `wall_i[j]` its first index.
    wall_v: Vec<u32>,
    wall_i: Vec<u32>,
    /// The deepest cell surface in the mesh, mm, as a positive depth: with the stock's thickness
    /// it fixes `bounds[2]`.
    peak: f32,
    /// The drawn depth averaged over the window a wall's normal is read across, row-major like the
    /// field: `shade[j * nx + i]` is cell `(i, j)`'s mean. Rebuilt with the walls — see
    /// [`CamMesh::build_shade`].
    shade: Vec<f64>,
}

impl Default for CamMesh {
    fn default() -> Self {
        CamMesh {
            positions: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
            bounds: [0.0; 6],
            grid: Grid::default(),
            opts: MeshOpts::default(),
            dirty: None,
            wall_v: Vec::new(),
            wall_i: Vec::new(),
            peak: 0.0,
            shade: Vec::new(),
        }
    }
}

/// The grid a mesh is built over, in the CAM frame, mm.
#[derive(Clone, Copy, Debug, Default)]
struct Grid {
    nx: usize,
    ny: usize,
    /// The stock's X and Y size, mm; it is centred on the origin.
    width: f64,
    height: f64,
    /// The stock's thickness, mm.
    thickness: f64,
    /// The height grid, mm: `0` draws a cell at its own depth.
    eps: f64,
}

impl Grid {
    fn of(field: &Field, stock: &Stock, opts: &MeshOpts) -> Grid {
        // The block has to close below the deepest cut, so the deeper of the field's own stock and
        // the stock it is drawn as wins.
        let given = stock.size[2];
        let thickness = if given.is_finite() && given > 0.0 { given.max(field.stock) } else { field.stock };
        Grid {
            nx: field.nx.max(1),
            ny: field.ny.max(1),
            width: field.width,
            height: field.height,
            thickness: if thickness.is_finite() && thickness > 0.0 { thickness } else { 1.0 },
            eps: f64::from(opts.wall_eps).max(0.0),
        }
    }

    fn cw(&self) -> f64 {
        self.width / self.nx as f64
    }

    fn ch(&self) -> f64 {
        self.height / self.ny as f64
    }

    /// The X of grid line `i`, mm: line 0 is the stock's -X edge.
    fn x(&self, i: usize) -> f64 {
        -self.width / 2.0 + i as f64 * self.cw()
    }

    /// The Y of grid line `j`, mm: line 0 is the stock's -Y edge, which is field row 0.
    fn y(&self, j: usize) -> f64 {
        -self.height / 2.0 + j as f64 * self.ch()
    }

    /// The Z of the stock's underside, mm.
    fn floor(&self) -> f64 {
        -self.thickness
    }

    /// A cell's surface, mm: `-depth`, on the `eps` height grid, never below the underside.
    fn z(&self, depth: f64) -> f64 {
        let d = if self.eps > 0.0 { (depth / self.eps).round() * self.eps } else { depth };
        -d.clamp(0.0, self.thickness)
    }

    fn cell_z(&self, field: &Field, i: usize, j: usize) -> f64 {
        self.z(self.depth(field, i, j))
    }

    /// The depth cell `(i, j)` is drawn at: the field's own, unless the cell is a sampling
    /// pinhole, which is closed to its shallowest neighbour.
    ///
    /// The field is sampled at cell centres, so a cell whose centre falls just outside every pass
    /// that cut its neighbours stays uncut. On the pinned job there are 36 of them, each 0.1 mm
    /// square and standing the whole depth of the pocket: drawn as they are they read as
    /// razor-thin plates rising out of the floor, which is what the GPU path showed and the
    /// painter never did (a painter quad has no height to stand up with). No cutter can leave one
    /// — the discs that cut the four neighbours cover this cell — so the field is right about the
    /// material and wrong about the surface, and the mesh draws the surface.
    ///
    /// A cell standing more than [`PINHOLE_MM`] above *all four* orthogonal neighbours, all of
    /// which are cut, is closed to the shallowest of them: the plate goes, and the cell is never
    /// claimed deeper than a pass demonstrably cut next to it. A rib one cell thick and several
    /// cells long survives, because its cells are level with each other and so none is a pinhole.
    fn depth(&self, field: &Field, i: usize, j: usize) -> f64 {
        let (nx, ny) = (self.nx, self.ny);
        let at = |i: usize, j: usize| field.depth[j * nx + i];
        let d = at(i, j);
        if nx < 3 || ny < 3 || i == 0 || j == 0 || i + 1 == nx || j + 1 == ny {
            return d;
        }
        let shallowest = at(i - 1, j).min(at(i + 1, j)).min(at(i, j - 1)).min(at(i, j + 1));
        if shallowest > d + PINHOLE_MM { shallowest } else { d }
    }

    /// The box of the block: the stock's footprint, the underside and the top of the stock.
    fn bounds_of(&self, peak: f64) -> [f32; 6] {
        let z_min = -peak.max(self.thickness);
        [self.x(0) as f32, self.y(0) as f32, z_min as f32, self.x(self.nx) as f32, self.y(self.ny) as f32, 0.0]
    }
}

/// The vertices and indices of one piece of the mesh, indexed from zero: what a wall row is built
/// into before it is written into the mesh, so the same code builds the whole mesh and one row of
/// a rebuild.
#[derive(Default)]
struct Band {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

impl Band {
    /// Wound so the face looks along `winding`, which is the face's own axis direction and not its
    /// shaded normal: a wall's normal is the field's gradient there (see `face_normal`) and can
    /// point well away from the plane the quad stands in, so it cannot decide which way round the
    /// quad is wound — the two are the same only for an axis-aligned face. `n` is what the vertex
    /// carries.
    fn tri(&mut self, p: [[f64; 3]; 3], n: [f32; 3], winding: [f32; 3]) {
        let a = to_f32(p[0]);
        let b = to_f32(p[1]);
        let c = to_f32(p[2]);
        let (b, c) = if dot(cross(sub(b, a), sub(c, a)), winding) < 0.0 { (c, b) } else { (b, c) };
        let base = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
        self.positions.extend_from_slice(&[a, b, c]);
        self.normals.extend_from_slice(&[n, n, n]);
        self.indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
}

/// The mesh of `field` over a stock `size` millimetres (`[x, y, thickness]`), for a caller that
/// has the stock's size and not a `Stock`: the viewport draws the field the simulation worker
/// hands it, and has no job in hand at that point.
pub fn mesh_for(field: &Field, size: [f64; 3], opts: &MeshOpts) -> CamMesh {
    let stock = Stock::new(size, "");
    CamMesh::build(field, &stock, opts)
}

impl CamMesh {
    /// The mesh of `field` over `stock`, built whole.
    pub fn build(field: &Field, stock: &Stock, opts: &MeshOpts) -> CamMesh {
        let grid = Grid::of(field, stock, opts);
        let mut mesh = CamMesh { grid, opts: *opts, ..CamMesh::default() };
        mesh.write_all(field);
        mesh
    }

    /// The number of triangles.
    pub fn triangles(&self) -> usize {
        self.indices.len() / 3
    }

    /// Whether a dirty rebuild can rewrite cells in place, which it cannot when the top is merged
    /// into runs of cells.
    pub fn rebuilds_in_place(&self) -> bool {
        !self.opts.merge_runs && self.grid.nx > 0 && self.grid.ny > 0
    }

    /// The cells this mesh was built over, `[nx, ny]`.
    pub fn cells(&self) -> [usize; 2] {
        [self.grid.nx, self.grid.ny]
    }

    /// The pieces of the mesh a band of rows `j0..j1` owns: the top quads of those cells and the
    /// walls of those rows, each a self-contained slice.
    ///
    /// `None` when the layout does not let a band stand on its own — a mesh whose top is merged
    /// into runs, where a run straddles the band's edge — and the caller then has to draw the
    /// whole mesh as one block.
    pub fn row_slices(&self, j0: usize, j1: usize) -> Option<Vec<MeshSlice>> {
        let (nx, ny) = (self.grid.nx, self.grid.ny);
        if !self.rebuilds_in_place() || self.wall_v.len() != ny + 1 || j0 >= j1 || j1 > ny {
            return None;
        }
        let top_v = 4 * j0 * nx;
        let top_i = 6 * j0 * nx;
        let mut out = vec![
            // The cells' top quads: fixed slots, `4k` and `6k` for cell `k`.
            MeshSlice {
                vertices: u32::try_from(top_v).ok()?..u32::try_from(4 * j1 * nx).ok()?,
                indices: u32::try_from(top_i).ok()?..u32::try_from(6 * j1 * nx).ok()?,
            },
            // The rows' walls, one contiguous span that every wall of the band shares.
            MeshSlice { vertices: self.wall_v[j0]..self.wall_v[j1], indices: self.wall_i[j0]..self.wall_i[j1] },
        ];
        out.retain(|s| !s.vertices.is_empty() && !s.indices.is_empty());
        Some(out)
    }

    /// The stock's underside, when it has one: the same triangles whatever the cut is, so it goes
    /// in a block of its own and is uploaded once.
    pub fn bottom_slice(&self) -> Option<MeshSlice> {
        let ny = self.grid.ny;
        if self.wall_v.len() != ny + 1 || self.indices.is_empty() {
            return None;
        }
        let v = *self.wall_v.get(ny)?;
        let i = *self.wall_i.get(ny)?;
        let vertices = v..u32::try_from(self.positions.len()).ok()?;
        let indices = i..u32::try_from(self.indices.len()).ok()?;
        (!vertices.is_empty() && !indices.is_empty()).then_some(MeshSlice { vertices, indices })
    }

    /// The box of the cells whose drawn height differs from `field`'s, or `None` when the two agree
    /// everywhere — the mesh's own record of the stock it was built from, for a step that has to
    /// find out what changed instead of being told (a scrub back, where the whole field is cut
    /// again). Reading it costs one pass over the cells and no copy of the field.
    ///
    /// A field over another grid is not this mesh's at all, so every cell is dirty.
    pub fn dirty_cells(&self, field: &Field) -> Option<CellRect> {
        let (nx, ny) = (self.grid.nx, self.grid.ny);
        if field.nx != nx || field.ny != ny || self.positions.len() < 4 * nx * ny {
            return Some(CellRect::whole(field.nx, field.ny));
        }
        let (mut i0, mut j0, mut i1, mut j1) = (usize::MAX, usize::MAX, 0usize, 0usize);
        for j in 0..ny {
            for i in 0..nx {
                let drawn = f64::from(-self.positions[(j * nx + i) * 4][2]);
                if (drawn - self.grid.cell_z(field, i, j)).abs() > 1e-6 {
                    i0 = i0.min(i);
                    i1 = i1.max(i + 1);
                    j0 = j0.min(j);
                    j1 = j1.max(j + 1);
                }
            }
        }
        (i1 > i0).then(|| CellRect::new(i0, j0, i1, j1))
    }

    /// Say that the cells of `cell_rect` have changed: the next [`CamMesh::rebuild_dirty`]
    /// rewrites the triangles they can change, and no others.
    /// More than one call before the next rebuild is fine; the rects are unioned, so a rebuild is
    /// never narrower than what was marked.
    pub fn mark_dirty(&mut self, cell_rect: CellRect) {
        let r = cell_rect.grown(0, self.grid.nx, self.grid.ny);
        self.dirty = Some(match self.dirty {
            Some(d) => d.union(r),
            None => r,
        });
    }

    /// Rewrite what the dirty cells changed, from `field`. Afterwards the mesh is the mesh
    /// [`CamMesh::build`] gives for `field`: the same triangles, positions and indices, bit for
    /// bit, and the same normals to within the last bit of a float — [`CamMesh::shade`] averages
    /// the field with running sums, and a banded rebuild sums a narrower run, so a normal can move
    /// by ~1e-16 where a stale one would move by 1e-2 or more.
    ///
    /// A cell's triangles depend on its own depth and its neighbours' — a wall exists where two
    /// neighbouring cells are on different height steps — and a wall's bands depend on the cells
    /// round its corners and its normal on the shading window twice over, so the marked rect is
    /// grown before it is rebuilt: the top quads of the marked cells, written at their own slots,
    /// and the walls of the rows within [`CamMesh::wall_row_margin`] of them.
    pub fn rebuild_dirty(&mut self, field: &Field) {
        let Some(dirty) = self.dirty.take() else { return };
        if field.nx != self.grid.nx || field.ny != self.grid.ny || !self.rebuilds_in_place() {
            let stock = Stock::new([self.grid.width, self.grid.height, self.grid.thickness], "");
            *self = CamMesh::build(field, &stock, &self.opts);
            return;
        }
        let rect = dirty.grown(1, self.grid.nx, self.grid.ny);
        if rect.is_empty() {
            return;
        }
        let nx = self.grid.nx;
        let mut peak = self.peak;
        let mut peak_gone = false;
        for j in rect.j0..rect.j1 {
            for i in rect.i0..rect.i1 {
                let slot = (j * nx + i) * 4;
                let old = -self.positions[slot][2];
                self.put_top_cell(field, i, j);
                let new = -self.positions[slot][2];
                if old == peak && new < peak {
                    // The cell that held the peak is coming up: the peak has to be found again.
                    peak_gone = true;
                }
                if new > peak {
                    peak = new;
                }
            }
        }
        let margin = self.wall_row_margin();
        let ra = dirty.j0.saturating_sub(margin);
        let rb = dirty.j1.saturating_add(margin).min(self.grid.ny);
        self.rebuild_wall_rows(field, ra, rb);
        if peak_gone {
            peak = self.peak_of_cells();
        }
        self.peak = peak;
        self.bounds = self.grid.bounds_of(f64::from(peak));
    }

    /// Write the whole mesh, in the fixed order a dirty rebuild assumes.
    fn write_all(&mut self, field: &Field) {
        let (nx, ny) = (self.grid.nx, self.grid.ny);
        self.positions.clear();
        self.normals.clear();
        self.indices.clear();
        // The top, then room for a wall per neighbour, so the build does not keep reallocating.
        let cells = nx.saturating_mul(ny);
        self.positions.reserve_exact(cells * 12);
        self.normals.reserve_exact(cells * 12);
        self.indices.reserve_exact(cells * 18);
        let mut peak = 0.0_f32;
        if self.opts.merge_runs {
            for j in 0..ny {
                let mut i = 0;
                while i < nx {
                    let d = self.grid.depth(field, i, j);
                    let mut end = i + 1;
                    while end < nx && self.grid.depth(field, end, j) == d {
                        end += 1;
                    }
                    let z = self.grid.z(d);
                    peak = peak.max(-z as f32);
                    self.append_top_quad(i, end, j, z);
                    i = end;
                }
            }
        } else {
            self.positions.resize(cells * 4, [0.0; 3]);
            self.normals.resize(cells * 4, [0.0; 3]);
            self.indices.resize(cells * 6, 0);
            for j in 0..ny {
                for i in 0..nx {
                    self.put_top_cell(field, i, j);
                    peak = peak.max(-self.positions[(j * nx + i) * 4][2]);
                }
            }
        }
        // Walls and skirt, a row at a time, shaded from the surface averaged over the window their
        // normals are read across (see `face_normal`).
        self.build_shade(field, 0..ny);
        self.wall_v.clear();
        self.wall_i.clear();
        self.wall_v.reserve(ny + 1);
        self.wall_i.reserve(ny + 1);
        for j in 0..ny {
            let mut band = Band::default();
            self.wall_row(field, j, &mut band);
            let base = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
            self.wall_v.push(base);
            self.wall_i.push(u32::try_from(self.indices.len()).unwrap_or(u32::MAX));
            self.append(&band, base);
        }
        self.wall_v.push(u32::try_from(self.positions.len()).unwrap_or(u32::MAX));
        self.wall_i.push(u32::try_from(self.indices.len()).unwrap_or(u32::MAX));
        if self.opts.bottom {
            self.write_bottom();
        }
        self.peak = peak;
        self.bounds = self.grid.bounds_of(f64::from(peak));
    }

    /// The four corners of the top quad over cells `i0..i1` of row `j` at surface `z`, in the
    /// order that is counter-clockwise seen from +Z.
    fn top_points(&self, i0: usize, i1: usize, j: usize, z: f64) -> [[f32; 3]; 4] {
        let (x0, x1) = (self.grid.x(i0), self.grid.x(i1));
        let (y0, y1) = (self.grid.y(j), self.grid.y(j + 1));
        [to_f32([x0, y0, z]), to_f32([x1, y0, z]), to_f32([x1, y1, z]), to_f32([x0, y1, z])]
    }

    /// Write cell `(i, j)`'s top quad at its own slot.
    fn put_top_cell(&mut self, field: &Field, i: usize, j: usize) {
        let z = self.grid.cell_z(field, i, j);
        let p = self.top_points(i, i + 1, j, z);
        let v = (j * self.grid.nx + i) * 4;
        let n = [0.0, 0.0, 1.0];
        self.positions[v..v + 4].copy_from_slice(&p);
        self.normals[v..v + 4].copy_from_slice(&[n, n, n, n]);
        let b = u32::try_from(v).unwrap_or(u32::MAX);
        self.indices[v / 4 * 6..v / 4 * 6 + 6].copy_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
    }

    /// Append the top quad over cells `i0..i1` of row `j` at surface `z`.
    fn append_top_quad(&mut self, i0: usize, i1: usize, j: usize, z: f64) {
        let p = self.top_points(i0, i1, j, z);
        let base = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
        let n = [0.0, 0.0, 1.0];
        for q in p {
            self.positions.push(q);
            self.normals.push(n);
        }
        self.indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    /// One row of walls: each cell's wall to its +X and +Y neighbour, and the skirt of every cell
    /// on the stock's edge. Each wall is emitted by the cell on its -X or -Y side, so it is written
    /// once.
    fn wall_row(&self, field: &Field, j: usize, out: &mut Band) {
        let (nx, ny) = (self.grid.nx, self.grid.ny);
        for i in 0..nx {
            let za = self.grid.cell_z(field, i, j);
            if i + 1 < nx {
                let zb = self.grid.cell_z(field, i + 1, j);
                if za != zb {
                    let x = self.grid.x(i + 1);
                    let axis = if za > zb { [1.0, 0.0, 0.0] } else { [-1.0, 0.0, 0.0] };
                    let (y0, y1) = (self.grid.y(j), self.grid.y(j + 1));
                    let n = self.face_normal(i, j);
                    self.wall(field, [x, y0], [x, y1], za, zb, n, axis, (i + 1, j), (i + 1, j + 1), out);
                }
            }
            if j + 1 < ny {
                let zb = self.grid.cell_z(field, i, j + 1);
                if za != zb {
                    let y = self.grid.y(j + 1);
                    let axis = if za > zb { [0.0, 1.0, 0.0] } else { [0.0, -1.0, 0.0] };
                    let (x0, x1) = (self.grid.x(i), self.grid.x(i + 1));
                    let n = self.face_normal(i, j);
                    self.wall(field, [x0, y], [x1, y], za, zb, n, axis, (i, j + 1), (i + 1, j + 1), out);
                }
            }
            if !self.opts.skirt {
                continue;
            }
            // The skirt: from this cell's own surface down to the underside, on each stock edge.
            let floor = self.grid.floor();
            let (x0, x1) = (self.grid.x(i), self.grid.x(i + 1));
            let (y0, y1) = (self.grid.y(j), self.grid.y(j + 1));
            if j == 0 {
                self.wall(field, [x0, y0], [x1, y0], za, floor, [0.0, -1.0, 0.0], [0.0, -1.0, 0.0], (i, 0), (i + 1, 0), out);
            }
            if j + 1 == ny {
                self.wall(field, [x0, y1], [x1, y1], za, floor, [0.0, 1.0, 0.0], [0.0, 1.0, 0.0], (i, ny), (i + 1, ny), out);
            }
            if i == 0 {
                self.wall(field, [x0, y0], [x0, y1], za, floor, [-1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], (0, j), (0, j + 1), out);
            }
            if i + 1 == nx {
                self.wall(field, [x1, y0], [x1, y1], za, floor, [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], (nx, j), (nx, j + 1), out);
            }
        }
    }

    /// The direction the cut surface faces at cell `(i, j)`: the height field's own gradient,
    /// read over a window and turned into a normal.
    ///
    /// A wall between two cells stands on one of the grid's own lines, so a machined pocket's
    /// rounded wall arrives as a staircase of cell-wide risers. Lit by their own ±X and ±Y
    /// normals the risers alternate tone from cell to cell, and the wall reads as a comb of 1-px
    /// vertical stripes — the same defect the painter smoothed by hand (`shade_soft`). The
    /// gradient over a window is the direction the surface really faces there, so a wall round a
    /// circle is lit as a cylinder instead of as a grid, while a tenth-of-a-millimetre step in a
    /// floor stays very nearly flat.
    ///
    /// The window is read from the field *averaged over its own width* ([`CamMesh::build_shade`]),
    /// not from the raw cells. On a wall at an angle to the grid the raw field steps a whole cell
    /// every cell or two, so one window crosses the wall in x while the next crosses it in x and y
    /// both, and the normal turns a quarter circle and back between neighbouring risers: read that
    /// way, one wall is lit as bars two or three pixels wide standing 40–60 L above their
    /// neighbours, on a surface the painter draws flat (t_ccadf40c). Averaged first, the same
    /// staircase is one ramp, and the normal turns with the wall.
    fn face_normal(&self, i: usize, j: usize) -> [f32; 3] {
        let (nx, ny) = (self.grid.nx.max(1), self.grid.ny.max(1));
        let r = self.shade_radius();
        let (i0, i1) = (i.saturating_sub(r), (i + r).min(nx - 1));
        let (j0, j1) = (j.saturating_sub(r), (j + r).min(ny - 1));
        let dx = (self.shade_at(i1, j) - self.shade_at(i0, j)) / ((i1 - i0).max(1) as f64 * self.grid.cw());
        let dy = (self.shade_at(i, j1) - self.shade_at(i, j0)) / ((j1 - j0).max(1) as f64 * self.grid.ch());
        // The surface is `z = -depth`, so `(dh/dx, dh/dy, 1)` is the way it faces: it points into
        // the deeper side, which is the side a wall stands open to (a pocket wall looks into its
        // own pocket) and the side the axis rule picked before it.
        let len = (dx * dx + dy * dy + 1.0).sqrt();
        [(dx / len) as f32, (dy / len) as f32, (1.0 / len) as f32]
    }

    /// The rows either side of a rebuilt rect whose walls have to be re-emitted: the two the wall
    /// quads read directly, plus the shading window's own reach, because a wall's normal is
    /// differenced over [`CamMesh::shade`] — the field averaged over `shade_radius` cells — so a cut
    /// up to *two* shading windows away still moves the normal of a wall whose cells it never
    /// touched. Emitting only the two leaves those walls lit by the field they were built from, for
    /// as long as the mesh lives; the app sidesteps this with the same margin on its GPU bands.
    pub fn wall_row_margin(&self) -> usize {
        2 + 2 * self.shade_radius()
    }

    /// The cells either side of a wall its shading normal is read over: [`WALL_NORMAL_CELLS`], but
    /// never more than a sixty-fourth of the field.
    ///
    /// The window has to be narrower than the field's own features: read across a whole small
    /// pocket and its two opposite walls cancel, leaving a flat normal and a wall lit as if it
    /// were a floor. Eight cells on a 635-cell field is 1.7 mm across; on a small grid the window
    /// shrinks with it.
    fn shade_radius(&self) -> usize {
        let (nx, ny) = (self.grid.nx.max(1), self.grid.ny.max(1));
        WALL_NORMAL_CELLS.min((nx / 64).max(1)).min((ny / 64).max(1))
    }

    /// The drawn depth at cell `(i, j)`, averaged with its neighbours over the shading window: what
    /// [`CamMesh::face_normal`] reads the gradient from.
    fn shade_at(&self, i: usize, j: usize) -> f64 {
        let (nx, ny) = (self.grid.nx.max(1), self.grid.ny.max(1));
        self.shade.get(j.min(ny - 1) * nx + i.min(nx - 1)).copied().unwrap_or(0.0)
    }

    /// Average the drawn depth over the shading window into `self.shade`, for the rows `rows`.
    ///
    /// Two passes with a running sum, so it costs a couple of reads a cell however wide the window
    /// is, and only the rows a rebuild needs are swept: a wall's normal reads `r` cells either
    /// side, so the mean has to be right for the rows being rebuilt plus that band — the rest of
    /// the array keeps the mean of the field it was built from, which nothing reads. It is rebuilt
    /// with the walls rather than with the mesh, and it is why a wall's normal is read from a
    /// surface that has no grid in it (see `face_normal`).
    fn build_shade(&mut self, field: &Field, rows: std::ops::Range<usize>) {
        let (nx, ny) = (self.grid.nx, self.grid.ny);
        if nx == 0 || ny == 0 || rows.start >= rows.end {
            return;
        }
        let r = self.shade_radius();
        let n = (2 * r + 1) as f64;
        let grid = self.grid;
        let at = |i: isize, j: isize| grid.depth(field, clamp_index(i, nx), clamp_index(j, ny));
        if self.shade.len() != nx * ny {
            self.shade.clear();
            self.shade.resize(nx * ny, 0.0);
        }
        // The rows whose mean is wanted, and the rows the horizontal pass has to have ready for
        // their windows.
        let band = rows.start.min(ny).saturating_sub(r)..(rows.end + r).min(ny);
        let wide = band.start.saturating_sub(r)..(band.end + r).min(ny);
        // Rows first: the window along x, clamped to the stock's edge.
        for j in wide.clone() {
            let rr = r as isize;
            let mut acc: f64 = (-rr..=rr).map(|k| at(k, j as isize)).sum();
            for i in 0..nx {
                self.shade[j * nx + i] = acc / n;
                acc += at(i as isize + 1 + rr, j as isize) - at(i as isize - rr, j as isize);
            }
        }
        // Then the window down y, a column at a time so the pass reads what the first pass wrote.
        let mut col = vec![0.0_f64; wide.len()];
        let mut out = vec![0.0_f64; band.len()];
        // The slot of row `j` in `col`; the last window's trailing read lands past the band, and
        // its sum is thrown away with the loop, so it clamps there too.
        let slot = |j: isize| clamp_index(j, ny).clamp(wide.start, wide.end - 1) - wide.start;
        for i in 0..nx {
            for (k, j) in wide.clone().enumerate() {
                col[k] = self.shade[j * nx + i];
            }
            let rr = r as isize;
            let mut acc: f64 = (-rr..=rr).map(|k| col[slot(band.start as isize + k)]).sum();
            for j in band.clone() {
                out[j - band.start] = acc / n;
                acc += col[slot(j as isize + 1 + rr)] - col[slot(j as isize - rr)];
            }
            for (k, j) in band.clone().enumerate() {
                self.shade[j * nx + i] = out[k];
            }
        }
    }

    /// A vertical face on the line `a`–`b`, from `za` to `zb`, shaded by `n` and wound so it
    /// looks along `winding` (the face's axis direction; the two differ once `n` is the field's
    /// gradient — see `Band::tri`).
    ///
    /// The face's two ends are cut at the heights the cells round their end corners carry between
    /// `lo` and `hi`, and the face is triangulated as a strip between the two ends — the corners of
    /// the strip are exactly the segments the faces meeting at that corner use. That is what makes
    /// the vertical edge it shares with them the same edge, and it is why a face is not cut straight
    /// across: one end may need a cut the other end does not.
    #[allow(clippy::too_many_arguments)]
    fn wall(
        &self,
        field: &Field,
        a: [f64; 2],
        b: [f64; 2],
        za: f64,
        zb: f64,
        n: [f32; 3],
        winding: [f32; 3],
        ca: (usize, usize),
        cb: (usize, usize),
        out: &mut Band,
    ) {
        let (lo, hi) = if za < zb { (za, zb) } else { (zb, za) };
        let mut left = [0.0_f64; 6];
        let mut right = [0.0_f64; 6];
        let nl = self.end_heights(field, ca, lo, hi, &mut left);
        let nr = self.end_heights(field, cb, lo, hi, &mut right);
        let pl = |h: f64| [a[0], a[1], h];
        let pr = |h: f64| [b[0], b[1], h];
        let (mut i, mut j) = (0usize, 0usize);
        while i + 1 < nl || j + 1 < nr {
            let take_left = j + 1 == nr || (i + 1 < nl && left[i + 1] <= right[j + 1]);
            if take_left {
                out.tri([pl(left[i]), pl(left[i + 1]), pr(right[j])], n, winding);
                i += 1;
            } else {
                out.tri([pl(left[i]), pr(right[j + 1]), pr(right[j])], n, winding);
                j += 1;
            }
        }
    }

    /// The heights one end of a face is cut at, ascending: `lo`, every surface the cells round that
    /// corner carry strictly between `lo` and `hi`, and `hi`. Returns how many there are.
    fn end_heights(&self, field: &Field, corner: (usize, usize), lo: f64, hi: f64, out: &mut [f64; 6]) -> usize {
        let mut round = [0.0_f64; 4];
        let n = self.corner_heights(field, corner, &mut round);
        out[0] = lo;
        let mut count = 1;
        for h in &round[..n] {
            if *h > lo && *h < hi {
                out[count] = *h;
                count += 1;
            }
        }
        for k in 2..count {
            let v = out[k];
            let mut at = k;
            while at > 1 && out[at - 1] > v {
                out[at] = out[at - 1];
                at -= 1;
            }
            out[at] = v;
        }
        let mut kept = 1;
        for r in 1..count {
            if out[r] != out[kept - 1] {
                out[kept] = out[r];
                kept += 1;
            }
        }
        out[kept] = hi;
        kept + 1
    }

    /// The surfaces of the cells round the grid point `(ci, cj)`: the heights a vertical edge
    /// ending at that corner is cut at. Written into `out`, returning how many there are.
    fn corner_heights(&self, field: &Field, (ci, cj): (usize, usize), out: &mut [f64]) -> usize {
        let mut n = 0;
        for j in [cj.checked_sub(1), Some(cj)].into_iter().flatten() {
            if j >= self.grid.ny {
                continue;
            }
            for i in [ci.checked_sub(1), Some(ci)].into_iter().flatten() {
                if i >= self.grid.nx || n >= out.len() {
                    continue;
                }
                out[n] = self.grid.cell_z(field, i, j);
                n += 1;
            }
        }
        n
    }

    /// The stock's underside, as a fan from the middle out to the perimeter of the skirt's bottom
    /// edge, so its boundary is that edge segment for segment.
    fn write_bottom(&mut self) {
        let (nx, ny) = (self.grid.nx, self.grid.ny);
        let z = self.grid.floor();
        let n = [0.0, 0.0, -1.0];
        let (x0, x1, y0, y1) = (self.grid.x(0), self.grid.x(nx), self.grid.y(0), self.grid.y(ny));
        let cx = (x0 + x1) / 2.0;
        let cy = (y0 + y1) / 2.0;
        let mut ring: Vec<[f64; 2]> = Vec::with_capacity(2 * (nx + ny));
        for i in 0..=nx {
            ring.push([self.grid.x(i), y0]);
        }
        for j in 1..=ny {
            ring.push([x1, self.grid.y(j)]);
        }
        for i in (0..nx).rev() {
            ring.push([self.grid.x(i), y1]);
        }
        for j in (1..ny).rev() {
            ring.push([x0, self.grid.y(j)]);
        }
        let centre = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
        self.positions.push(to_f32([cx, cy, z]));
        self.normals.push(n);
        let first = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
        for p in &ring {
            self.positions.push(to_f32([p[0], p[1], z]));
            self.normals.push(n);
        }
        for k in 0..ring.len() as u32 {
            let a = first + k;
            let b = first + (k + 1) % ring.len() as u32;
            // Counter-clockwise seen from -Z, which is from under the stock.
            self.indices.extend_from_slice(&[centre, b, a]);
        }
    }

    /// Add a band's vertices and indices, its indices moved up by `base` (where its first vertex
    /// went in this mesh).
    fn append(&mut self, band: &Band, base: u32) {
        self.positions.extend_from_slice(&band.positions);
        self.normals.extend_from_slice(&band.normals);
        self.indices.extend_from_slice(&band.indices.iter().map(|k| k + base).collect::<Vec<u32>>());
    }

    /// Regenerate the walls of rows `ra..rb` and splice them into the wall span.
    fn rebuild_wall_rows(&mut self, field: &Field, ra: usize, rb: usize) {
        if ra >= rb || rb > self.grid.ny || self.wall_v.len() != self.grid.ny + 1 {
            return;
        }
        let mut band = Band::default();
        let mut v_starts = Vec::with_capacity(rb - ra + 1);
        let mut i_starts = Vec::with_capacity(rb - ra + 1);
        // The normals of every rebuilt row read the field through the same average `build` takes,
        // so a rebuilt mesh is the mesh `build` gives for `field` (positions and indices bit for
        // bit; normals to within the last bit, the running sum being over a narrower band).
        self.build_shade(field, ra..rb);
        for j in ra..rb {
            v_starts.push(band.positions.len() as u32);
            i_starts.push(band.indices.len() as u32);
            self.wall_row(field, j, &mut band);
        }
        v_starts.push(band.positions.len() as u32);
        i_starts.push(band.indices.len() as u32);
        let (v0, v1) = (self.wall_v[ra] as usize, self.wall_v[rb] as usize);
        let (i0, i1) = (self.wall_i[ra] as usize, self.wall_i[rb] as usize);
        let delta_v = band.positions.len() as i64 - (v1 - v0) as i64;
        let delta_i = band.indices.len() as i64 - (i1 - i0) as i64;
        self.positions.splice(v0..v1, band.positions.iter().copied());
        self.normals.splice(v0..v1, band.normals.iter().copied());
        let moved: Vec<u32> = band.indices.iter().map(|k| k + v0 as u32).collect();
        let count = moved.len();
        self.indices.splice(i0..i1, moved);
        if delta_v != 0 {
            // Every index past the span names a vertex the splice moved, so it moves with it.
            for k in &mut self.indices[i0 + count..] {
                *k = (i64::from(*k) + delta_v).clamp(0, i64::from(u32::MAX)) as u32;
            }
        }
        for (k, j) in (ra..rb).enumerate() {
            self.wall_v[j] = v0 as u32 + v_starts[k];
            self.wall_i[j] = i0 as u32 + i_starts[k];
        }
        for j in rb..=self.grid.ny {
            self.wall_v[j] = (i64::from(self.wall_v[j]) + delta_v).clamp(0, i64::from(u32::MAX)) as u32;
            self.wall_i[j] = (i64::from(self.wall_i[j]) + delta_i).clamp(0, i64::from(u32::MAX)) as u32;
        }
    }

    /// The deepest cell surface in the mesh, as a positive depth, mm: cell `k`'s top quad starts
    /// at vertex `4k`, so this walks the cells and not every vertex.
    fn peak_of_cells(&self) -> f32 {
        self.positions.chunks_exact(4).map(|q| -q[0][2]).fold(0.0_f32, f32::max)
    }
}

fn to_f32(p: [f64; 3]) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

/// `k` clamped to a grid of `n` cells, as an index.
fn clamp_index(k: isize, n: usize) -> usize {
    k.clamp(0, n as isize - 1) as usize
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
#[path = "cam_mesh_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
