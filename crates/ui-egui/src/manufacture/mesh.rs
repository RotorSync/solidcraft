//! `manufacture` — mesh.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// The height field and the stock's geometry are rebuilt off the UI thread: the view publishes
/// the time it wants and takes whatever is ready, so a long rebuild costs lag rather than frames.
pub(super) struct Worker {
    pub(super) want: Arc<Mutex<Option<Want>>>,
    pub(super) got: Arc<Mutex<Option<Solved>>>,
    pub(super) quit: Arc<AtomicBool>,
    pub(super) handle: Option<std::thread::JoinHandle<()>>,
}

pub(super) fn spawn(moves: Vec<Move>, turns: Vec<f64>, grid: Field, mesher: Mesher) -> Worker {
    let want: Arc<Mutex<Option<Want>>> = Arc::new(Mutex::new(Some(Want { t: 0.0, base_s: None })));
    let got: Arc<Mutex<Option<Solved>>> = Arc::new(Mutex::new(None));
    let quit = Arc::new(AtomicBool::new(false));
    let (w2, g2, q2) = (want.clone(), got.clone(), quit.clone());
    let handle = std::thread::Builder::new()
        .name("sc-manufacture-sim".to_string())
        .spawn(move || {
            let mut mesher = mesher;
            // The field the clock stands at, and the untouched stock a rewind cuts again from.
            // Keeping the field is what makes a step cost what the cutter swept since the last
            // one instead of the whole program: a nineteen-thousand-move job rebuilt per frame
            // is what made the material arrive in lumps.
            let base = grid;
            let mut here = base.clone();
            let mut at = 0.0_f64;
            // Which 4th-axis index the field in `here` holds. A turn of the axis is a new face,
            // and a height map cannot hold two: at every change the field starts again from the
            // blank of the index the clock has entered, and only that index's moves cut it.
            let mut held = turns.iter().filter(|b| **b <= 1e-12).count();
            while !q2.load(Ordering::Relaxed) {
                let target = w2.lock().ok().and_then(|mut slot| slot.take());
                let Some(wanted) = target else {
                    std::thread::sleep(std::time::Duration::from_millis(2));
                    continue;
                };
                // While playing, one step may not advance further than a frame of this view: the
                // rest is carried to the frames that follow, so a hitch is smoothed instead of
                // paid for in one burst of bands (`step_end`).
                let t = step_end(at, wanted.t, wanted.base_s);
                // The index the clock is now inside, and the start of its stretch of program.
                let seg = turns.iter().filter(|b| **b <= t + 1e-12).count();
                let from = if seg == 0 { 0.0 } else { turns[seg - 1] };
                let t0 = Instant::now();
                let want_at = crate::control::clock_ms();
                let (field, cut) = if t + 1e-9 >= at && seg == held {
                    let rect = advance(&moves, &mut here, at, t);
                    at = t;
                    (here.clone(), rect.map_or(Dirty::Nothing, Dirty::Cells))
                } else {
                    // Material does not go back on, so a step back cuts the stock again from the
                    // start of the segment the clock is in — once, and the timer only ever asks
                    // for the newest time it was given. A turn of the 4th axis rebuilds the same
                    // way, from the blank the new face is cut out of.
                    let mut next = base.clone();
                    let _ = advance(&moves, &mut next, from, t);
                    here = next.clone();
                    at = t;
                    held = seg;
                    // The whole field is new material: the face that was up is not in it.
                    (next, Dirty::All)
                };
                let field_ms = t0.elapsed().as_secs_f64() * 1e3;
                // The two numbers the panel shows. They are read over the whole field, which is
                // the one pass left that is not bounded by what was cut.
                let removed = field.removed_fraction();
                let deepest = field.deepest();
                let min_z = if deepest > 0.0 { -deepest } else { 0.0 };
                // The mesh and the renderer's blocks are built from the field this frame cut,
                // here, and not on the UI thread: what a step uploads is the bands it cut.
                let meshed = mesher.update(&field, cut);
                let (version, blocks) = mesher.blocks();
                let solve_ms = t0.elapsed().as_secs_f64() * 1e3;
                // A step the view never took is still in the mesh, so its box has to go with this
                // one or the bands it changed would never be re-encoded.
                let unseen = g2.lock().ok().and_then(|mut slot| slot.take());
                let carried = unseen.as_ref().map_or(Dirty::Nothing, |s| s.dirty);
                let dirty = carried.union(meshed.dirty);
                let dirty_cells = match dirty {
                    Dirty::Nothing => 0,
                    Dirty::All => field.nx * field.ny,
                    Dirty::Cells(r) => (r.i1 - r.i0) * (r.j1 - r.j0),
                };
                let solved = Solved {
                    field,
                    want_at,
                    solved_at: crate::control::clock_ms(),
                    at: t,
                    removed,
                    min_z,
                    version,
                    blocks: Arc::new(blocks),
                    cells: meshed.cells,
                    ms: meshed.ms,
                    lod: meshed.lod,
                    dirty,
                    field_ms,
                    solve_ms,
                    encode_ms: meshed.encode_ms,
                    encoded: meshed.encoded,
                    bytes: meshed.bytes,
                    total: meshed.total,
                    dirty_cells,
                };
                if let Ok(mut slot) = g2.lock() {
                    *slot = Some(solved);
                }
            }
        })
        .ok();
    Worker { want, got, quit, handle }
}

/// The GPU path's mesh, kept across simulation steps.
///
/// The mesh is not rebuilt from scratch for every frame the worker finishes: what the cut changed
/// since the last step is handed to `CamMesh::mark_dirty`, so what is rewritten is the cells the
/// cutter actually touched — and when the step does not know (a scrub back), the mesh's own drawn
/// heights say which cells moved, which is cheaper than keeping a copy of the field. A step that
/// changes no cell keeps the mesh it has, and its `version` does too, so the renderer uploads
/// nothing at all.
pub(super) struct Mesher {
    pub(super) opts: MeshOpts,
    /// The stock the field is over, mm: the mesh closes below its top.
    pub(super) size: [f64; 3],
    pub(super) mesh: Option<CamMesh>,
    pub(super) version: u64,
    /// The mesh as the renderer takes it: one block per band of rows.
    pub(super) bands: StockBands,
    /// The band the drawn mesh was built at, and the one the view is asking for.
    pub(super) lod: usize,
    pub(super) want_lod: LodBand,
    /// The field gathered into `lod`-sized cells, kept in step with the cut: the grid the mesh is
    /// built over while the stock is small on screen. `None` while the band is 1 — the field's own
    /// cells are what a close view draws, and gathering them would only cost the copy.
    pub(super) coarse: Option<Field>,
}

/// The level of detail the view asks the mesher for, shared with the worker thread.
///
/// 1 draws the field's own cells — a tenth of a millimetre each, which is what the cutter's swept
/// disc needs. 2, 4, 8 … draw blocks. It is one number rather than a channel because the answer is
/// a function of the projection: the view stores the band it is at, and the worker rebuilds when
/// the number it reads at the head of a step is not the one it last built.
#[derive(Clone)]
pub(super) struct LodBand(Arc<AtomicUsize>);

impl Default for LodBand {
    fn default() -> Self {
        LodBand(Arc::new(AtomicUsize::new(1)))
    }
}

impl LodBand {
    pub(super) fn get(&self) -> usize {
        self.0.load(Ordering::Relaxed).clamp(1, STOCK_LOD_MAX)
    }

    pub(super) fn set(&self, lod: usize) {
        self.0.store(lod.clamp(1, STOCK_LOD_MAX), Ordering::Relaxed);
    }
}

/// What a step of the mesh cost.
pub(super) struct Meshed {
    /// What the mesh — and so the renderer — changed.
    pub(super) dirty: Dirty,
    /// The band the mesh was built at: what the drawn stock's detail level is.
    pub(super) lod: usize,
    /// Cells this step rewrote.
    pub(super) cells: usize,
    /// How long the mesh took, milliseconds.
    pub(super) ms: f64,
    /// How long re-encoding the bands this step touched took, milliseconds. The mesh timer stops
    /// before it: a step pays the mesh rebuild and the re-encode separately.
    pub(super) encode_ms: f64,
    /// Bands the step re-encoded, and the vertex bytes that cost: the stock's own share of a step.
    pub(super) encoded: usize,
    pub(super) bytes: u64,
    /// What every band and the underside hold together: the stock the renderer keeps between steps.
    pub(super) total: u64,
}

impl Mesher {
    pub(super) fn of(size: [f64; 3], want_lod: LodBand) -> Self {
        let opts = MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() };
        Mesher { opts, size, mesh: None, version: 0, bands: StockBands::of(1, 1), lod: 1, want_lod, coarse: None }
    }

    /// The mesh of `field`, and what this step cost.
    ///
    /// `version` moves only when the mesh does, so a step that cuts nothing hands the renderer the
    /// mesh it already has. `dirty` is what the cut reported it touched; `Dirty::All` means "not
    /// known" (a scrub back cut the stock again from the start), and the mesh then finds the cells
    /// that moved by comparing itself with the field.
    pub(super) fn update(&mut self, field: &Field, dirty: Dirty) -> Meshed {
        let t0 = Instant::now();
        // The level of detail. It comes from the view, not from the step: the wheel crossing a
        // band is the only thing that moves it, and that is one rebuild — not a rebuild per frame,
        // which is what meshing from the projected size would be.
        let asked = self.want_lod.get();
        let banded = asked != self.lod;
        if banded {
            self.lod = asked;
            self.coarse = (asked > 1).then(|| field.downsampled(asked));
            // The mesh the renderer holds describes the grid it was built on: a different number
            // of cells is a different mesh, so it is built again below rather than patched.
            self.mesh = None;
        }
        // Carry the gathered copy over what this step cut. Without this the far picture would
        // freeze at the band's first frame: the cut lands in `field`, and the mesh is not built
        // from `field` any more.
        if let Some(coarse) = self.coarse.as_mut() {
            match dirty {
                _ if banded => {}
                Dirty::Cells(r) => field.downsample_into(coarse, self.lod, r),
                Dirty::All => *coarse = field.downsampled(self.lod),
                Dirty::Nothing => {}
            }
        }
        // What this step is meshed from, and what it touched in that grid.
        let lod = self.lod;
        let view: &Field = self.coarse.as_ref().map_or(field, |c| c);
        let dirty = match dirty {
            Dirty::Cells(r) if lod > 1 => Dirty::Cells(lod_rect(r, lod, view.nx, view.ny)),
            d => d,
        };
        let same_grid = self.mesh.as_ref().is_some_and(|m| m.cells() == [view.nx, view.ny]);
        let (changed, cells) = if same_grid {
            let rect = match dirty {
                Dirty::Nothing => None,
                Dirty::Cells(r) => Some(r),
                Dirty::All => self.mesh.as_ref().and_then(|m| m.dirty_cells(view)),
            };
            match (rect, &mut self.mesh) {
                (Some(rect), Some(mesh)) => {
                    mesh.mark_dirty(rect);
                    mesh.rebuild_dirty(view);
                    self.version += 1;
                    (Dirty::Cells(rect), (rect.i1 - rect.i0) * (rect.j1 - rect.j0))
                }
                _ => (Dirty::Nothing, 0),
            }
        } else {
            self.mesh = Some(mesh_for(view, self.size, &self.opts));
            self.version += 1;
            (Dirty::All, view.nx * view.ny)
        };
        // Debug aid, off by default: the incremental rebuild is only as good as its band
        // bookkeeping, and a span that slips leaves the previous step's walls in the buffer as
        // razor-thin full-depth plates. With `SOLIDCRAFT_CAM_MESH_CHECK=1` every step is also
        // built whole and compared, so that failure shows up in the log and not only on screen.
        if std::env::var_os("SOLIDCRAFT_CAM_MESH_CHECK").is_some()
            && let Some(mesh) = &self.mesh
        {
            let fresh = mesh_for(view, self.size, &self.opts);
            // Normals are compared too: they are the half of the mesh a full build can differ in
            // while every position and index agrees (task t_9e49c5a4 — a wall two shading windows
            // from the cut kept the normal of the field it was built from). The comparison is a
            // tolerance, not equality, and deliberately so: `CamMesh.shade` averages the field with
            // running sums, and a rebuild sums only the band it swept, so the last bit of a normal
            // can move (seen: 5e-17 on one wall, a fifth of one ulp of a unit vector). A stale wall
            // differs by 1e-2 to 1, four orders above this.
            const NORMAL_TOL: f32 = 1e-5;
            let (stale_normals, worst) = if fresh.normals.len() == mesh.normals.len() {
                let mut worst: f32 = 0.0;
                let mut bad = 0;
                for (a, b) in fresh.normals.iter().zip(&mesh.normals) {
                    let d = (a[0] - b[0]).abs().max((a[1] - b[1]).abs()).max((a[2] - b[2]).abs());
                    if d > NORMAL_TOL {
                        bad += 1;
                    }
                    worst = worst.max(d);
                }
                (bad, worst)
            } else {
                (usize::MAX, f32::INFINITY)
            };
            if fresh.triangles() != mesh.triangles()
                || fresh.positions != mesh.positions
                || fresh.indices != mesh.indices
                || stale_normals != 0
            {
                eprintln!(
                    "SolidCraft CAM mesh CHECK FAILED: incremental {} triangles / {} vertices, full build {} / {}, {stale_normals} normals differ (worst {worst:e}, version {}, step {changed:?} on {}x{})",
                    mesh.triangles(),
                    mesh.positions.len(),
                    fresh.triangles(),
                    fresh.positions.len(),
                    self.version,
                    view.nx,
                    view.ny
                );
                // Which vertices: a stale wall names itself by where it stands.
                let mut shown = 0;
                for (k, (a, b)) in mesh.normals.iter().zip(&fresh.normals).enumerate() {
                    let d = (a[0] - b[0]).abs().max((a[1] - b[1]).abs()).max((a[2] - b[2]).abs());
                    if d <= NORMAL_TOL {
                        continue;
                    }
                    eprintln!("  vertex {k} at {:?}: incremental {a:?}, full {b:?}", mesh.positions[k]);
                    shown += 1;
                    if shown == 6 {
                        break;
                    }
                }
            } else {
                // Cells that stand alone — deeper than every neighbour by more than a millimetre —
                // are the shapes that draw as razor-thin plates. Counted here so a plate can be
                // attributed to the field or to the mesh without guessing.
                let (nx, ny) = (view.nx, view.ny);
                let at = |i: usize, j: usize| view.depth[j.min(ny - 1) * nx + i.min(nx - 1)];
                let mut spikes = 0;
                for j in 1..ny.saturating_sub(1) {
                    for i in 1..nx.saturating_sub(1) {
                        let d = at(i, j);
                        let n = at(i - 1, j).max(at(i + 1, j)).max(at(i, j - 1)).max(at(i, j + 1));
                        if d > 1.0 && d - n > 1.0 {
                            spikes += 1;
                        }
                    }
                }
                eprintln!(
                    "SolidCraft CAM mesh check ok: {} triangles, {spikes} isolated deep cells in the field, worst normal delta {worst:e}",
                    mesh.triangles()
                );
            }
        }
        if let Some(path) = std::env::var_os("SOLIDCRAFT_CAM_FIELD_DUMP") {
            let mut bytes = Vec::with_capacity(8 + field.depth.len() * 4);
            bytes.extend_from_slice(&(field.nx as u32).to_le_bytes());
            bytes.extend_from_slice(&(field.ny as u32).to_le_bytes());
            for d in &field.depth {
                bytes.extend_from_slice(&(*d as f32).to_le_bytes());
            }
            let _ = std::fs::write(path, bytes);
        }
        let ms = t0.elapsed().as_secs_f64() * 1e3;
        let enc0 = Instant::now();
        let (encoded, bytes) = match self.mesh.as_ref() {
            Some(mesh) => self.bands.update(mesh, changed),
            None => (0, 0),
        };
        let encode_ms = enc0.elapsed().as_secs_f64() * 1e3;
        Meshed { dirty: changed, lod: self.lod, cells, ms, encode_ms, encoded, bytes, total: self.bands.total_bytes() }
    }

    /// The stock's blocks as the renderer takes them, and the mesh version they belong to.
    pub(super) fn blocks(&self) -> (u64, Vec<SceneBlock>) {
        (self.version, self.bands.blocks())
    }
}

/// How many bands the stock's geometry is cut into for the renderer.
pub(super) const STOCK_BANDS: usize = 48;

/// One band of the stock's geometry, as the renderer takes it.
pub(super) struct BandBlock {
    pub(super) bytes: Arc<BlockBytes>,
    /// Names exactly this content: the renderer keeps the buffers it uploaded for a key that comes
    /// back, so an unchanged band is not uploaded again.
    pub(super) key: u64,
}

/// The stock's geometry on the GPU: one block per band of rows of cells, and one for the
/// underside that never changes.
///
/// This is Kiri:Moto's stock slab, which is the one part of its 3D simulation that transfers to a
/// height field: `sharedVertexBuffer` keeps one allocation per slab, grows it only when it must,
/// and a step sends "same buffer, new length" (`mesh_update`) for the slabs the tool touched and
/// nothing at all for the rest. The renderer's blocks are cached by key, so a band whose key comes
/// back is not uploaded — a step re-uploads the one or two bands it cut and costs nothing for the
/// forty it did not.
pub(super) struct StockBands {
    pub(super) nx: usize,
    pub(super) ny: usize,
    /// Rows of cells one band holds.
    pub(super) rows: usize,
    pub(super) bands: Vec<BandBlock>,
    pub(super) bottom: Option<BandBlock>,
    /// Names the content of the next band to be re-encoded, so two contents never share a key.
    pub(super) seal: u64,
    /// The bands the last update re-encoded, and the vertex bytes all the blocks hold.
    pub(super) encoded: usize,
    pub(super) bytes: u64,
}

impl StockBands {
    pub(super) fn of(nx: usize, ny: usize) -> Self {
        let rows = (ny / STOCK_BANDS.max(1)).max(1);
        StockBands { nx, ny, rows, bands: Vec::new(), bottom: None, seal: 1, encoded: 0, bytes: 0 }
    }

    /// The row band `k` covers, `[j0, j1)`.
    pub(super) fn rows_of(&self, k: usize) -> (usize, usize) {
        (k * self.rows, ((k + 1) * self.rows).min(self.ny))
    }

    /// How many bands there are.
    pub(super) fn len(&self) -> usize {
        self.ny.div_ceil(self.rows)
    }

    /// Re-encode the bands `dirty` touches, and build the blocks from scratch when the mesh was.
    ///
    /// Returns how many bands were re-encoded and how many bytes they hold: a step that cuts one
    /// patch of cells re-encodes the band it is in, not the stock.
    pub(super) fn update(&mut self, mesh: &CamMesh, dirty: Dirty) -> (usize, u64) {
        if mesh.cells() != [self.nx, self.ny] {
            *self = StockBands::of(mesh.cells()[0], mesh.cells()[1]);
        }
        self.encoded = 0;
        // A wall is emitted for the pair of cells either side of it, and its normal is read over a
        // window twice that wide, so a band is re-encoded when the rows within the mesh's own
        // margin below or above it were cut too: `wall_row_margin` is what `rebuild_dirty` grows
        // by to re-emit exactly those walls, and a band left out here keeps the block it had.
        let (first, last) = match dirty {
            Dirty::Nothing => return (0, 0),
            Dirty::All => (0, self.len()),
            Dirty::Cells(r) => {
                let margin = mesh.wall_row_margin();
                let j0 = r.j0.saturating_sub(margin);
                let j1 = r.j1.saturating_add(margin).min(self.ny);
                (j0 / self.rows, j1.div_ceil(self.rows).min(self.len()))
            }
        };
        if self.bands.is_empty() {
            self.bands = (0..self.len()).map(|_| BandBlock { bytes: EMPTY_BLOCK.clone(), key: 0 }).collect();
        }
        let mut bytes = 0;
        for k in first..last {
            let (j0, j1) = self.rows_of(k);
            let Some(slices) = mesh.row_slices(j0, j1) else { continue };
            let Some(fresh) = encode(mesh, &slices) else { continue };
            let same = self.bands.get(k).is_some_and(|b| b.bytes.vertices == fresh.vertices);
            if !same {
                let key = self.seal.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
                self.seal += 1;
                let block = BandBlock { bytes: fresh, key };
                if k < self.bands.len() {
                    self.bands[k] = block;
                } else {
                    self.bands.push(block);
                }
                self.encoded += 1;
                bytes += u64::try_from(self.bands[k].bytes.vertices.len()).unwrap_or(u64::MAX);
            }
        }
        if self.bottom.is_none()
            && let Some(slice) = mesh.bottom_slice()
            && let Some(fresh) = encode(mesh, &[slice])
        {
            let key = self.seal.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
            self.seal += 1;
            self.bottom = Some(BandBlock { bytes: fresh, key });
            self.encoded += 1;
            bytes += self.bottom.as_ref().map_or(0, |b| b.bytes.vertices.len() as u64);
        }
        self.bytes = self.bands.iter().chain(self.bottom.iter()).map(|b| b.bytes.vertices.len() as u64).sum();
        (self.encoded, bytes)
    }

    /// The vertex bytes all the stock's blocks hold together: the size of what the renderer keeps
    /// between steps, as against `bytes`, what one step of it costs.
    pub(super) fn total_bytes(&self) -> u64 {
        self.bytes
    }

    /// The scene blocks, in drawing order: the bands, then the underside.
    pub(super) fn blocks(&self) -> Vec<SceneBlock> {
        self.bands.iter().chain(self.bottom.iter()).map(|b| SceneBlock { key: b.key, bytes: b.bytes.clone() }).collect()
    }
}

/// A block with nothing in it, for the bands of a mesh that has not been built yet.
pub(super) static EMPTY_BLOCK: std::sync::LazyLock<Arc<BlockBytes>> = std::sync::LazyLock::new(|| {
    Arc::new(BlockBytes {
        vertices: Arc::new(Vec::new()),
        bodies: Arc::new(Vec::new()),
        opaque: Arc::new(Vec::new()),
        closed: Arc::new(Vec::new()),
        glass: Arc::new(Vec::new()),
        faded: Arc::new(Vec::new()),
        pbr: Arc::new(Vec::new()),
        lines: Arc::new(Vec::new()),
        hidden: Arc::new(Vec::new()),
    })
});

