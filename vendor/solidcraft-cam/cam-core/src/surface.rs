//! **The part's surface**, as a 3D finishing path asks for it.
//!
//! The rest of this crate is planar: every planner it has lives on a face, a level or a loop, and
//! the geometry it is given is a [`crate::region::Region`] — an area in XY at one Z. A finishing
//! pass is not that. It follows a *surface*, so it has to ask a different question — **how high is
//! the part at (x, y)?** — and this module is that question, answered over the stock's own frame.
//!
//! # Why a height map, and what that cannot be
//!
//! [`HeightMap`] holds one top per cell: the part's highest material over that square. It is the
//! same representation the simulator and the verifier already keep, so a plan, the drawing of it and
//! the check of it are one reading of one surface rather than three guesses at it.
//!
//! What it **cannot** express is a part with two surfaces over the same (x, y) — an undercut, a
//! hole under a bridge, a back-drafted wall. That is not a gap in this module; it is the class of
//! part a three-axis mill cannot cut without turning it over, and `cam.job.create` already refuses
//! to plan a second setup without saying which way up the blank is held. The limitation is stated
//! here, in [`HeightMap::cell_mm`]'s words on every finishing operation's notes, and never hidden.
//!
//! # Resolution
//!
//! A pass can only follow the surface as closely as the map is sampled, and a section can only be
//! found as accurately as the cell. [`HeightMap::cell_mm`] reports the cell the caller built, and
//! every finishing planner states it with the tolerance its path is planned to. The honest reading
//! of any finishing result is therefore *"within the cell and the stepover"* — not *"exact"*.

use crate::geom::{Bounds, P2};
use crate::tool::Tool;

/// How the cutter's cutting end is shaped, as the planner needs it: **how far the tool's surface
/// stands above its lowest point, `off` mm from its axis**.
///
/// This is the one number that makes a 3D finish different from a 2.5D one. A flat cutter's tip
/// plane is flat, so on a slope its *rim* stands `radius × slope` above the tool's lowest point: a
/// path that put the tool's centre on the surface would cut the high side of the disc into it. A
/// ball nose's surface is a hemisphere: at the rim it stands a full radius above its point, and it
/// is exactly the shape that follows a curved surface without gouging what it has not cut yet.
///
/// A bull nose is between them: flat out to `radius - corner`, then rounded with the corner radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    /// The cutting radius, mm: the widest the flutes reach.
    pub radius: f64,
    /// The corner radius at the rim, mm. `0` is a square corner (a flat end mill); `radius` is a
    /// ball nose.
    pub corner: f64,
}

impl Profile {
    /// A square-cornered cutter: the tip plane is flat out to the rim.
    pub fn flat(radius: f64) -> Profile {
        Profile { radius: radius.max(0.0), corner: 0.0 }
    }

    /// A ball nose: the whole cutting end is a hemisphere of `radius`.
    pub fn ball(radius: f64) -> Profile {
        let radius = radius.max(0.0);
        Profile { radius, corner: radius }
    }

    /// A bull nose: flat to `radius - corner`, then a `corner` round to the rim.
    pub fn bull(radius: f64, corner: f64) -> Profile {
        let radius = radius.max(0.0);
        Profile { radius, corner: corner.clamp(0.0, radius) }
    }

    /// The profile a contract tool cuts with: its own corner, as [`Tool::corner`] states it.
    ///
    /// This is the one place the planner reads a cutter's shape, and it is derived rather than
    /// assumed: a ball nose is a hemisphere whatever the document says, a bull nose is flat to
    /// `radius − corner` and then rounded by the corner it states, and every other shape is its
    /// square-cornered self — the reading that never cuts outside what the real cutter would.
    pub fn of_tool(tool: &Tool) -> Profile {
        let radius = tool.diameter / 2.0;
        Profile { radius: radius.max(0.0), corner: tool.corner().clamp(0.0, radius.max(0.0)) }
    }

    /// Whether this profile is a full ball: the shape that follows a curved surface without
    /// leaving a step.
    pub fn is_ball(&self) -> bool {
        self.corner > 0.0 && (self.corner - self.radius).abs() <= 1e-9
    }

    /// How far above its lowest point the cutter's own surface stands `off` mm from its axis, mm.
    ///
    /// Zero under the flat, rising as the corner curves away and stopping at the rim — a point
    /// further out than the radius is not under the cutter at all, and reads the rim's own height.
    pub fn rise(&self, off: f64) -> f64 {
        if self.corner <= 0.0 {
            return 0.0;
        }
        let flat = (self.radius - self.corner).max(0.0);
        let d = (off.max(0.0) - flat).clamp(0.0, self.corner);
        self.corner - (self.corner * self.corner - d * d).max(0.0).sqrt()
    }

    /// What the cutter is, in the words an operation's notes use.
    pub fn words(&self) -> String {
        if self.radius <= 0.0 {
            "an unstated cutter".to_string()
        } else if self.corner <= 0.0 {
            format!("a flat Ø{:.3} mm cutter", self.radius * 2.0)
        } else if (self.corner - self.radius).abs() <= 1e-9 {
            format!("a Ø{:.3} mm ball nose", self.radius * 2.0)
        } else {
            format!("a Ø{:.3} mm bull nose with a {:.3} mm corner", self.radius * 2.0, self.corner)
        }
    }

    /// The greatest height the cutter's surface ever reaches above its lowest point, mm: the rim's
    /// rise, which is what a path has to clear when it steps over a wall.
    pub fn reach_above_tip(&self) -> f64 {
        self.rise(self.radius)
    }
}

/// How far a cell's four samples may span, in cells of height, before the map can no longer say
/// where inside it the surface stands. [`HeightMap::top_high_at`] then reads the cell on its high
/// side instead of joining the samples with a chord.
///
/// A 60° slope spans 1.732 cells of height across a cell, so 2.5 leaves every slope a raster may
/// follow resolvable and catches only the near-vertical skirt whose chord would cut the corner.
const CLIFF_CELLS: f64 = 2.5;

/// **The part's surface over the stock**, one top per cell, in the stock frame.
///
/// Built by whoever holds the part ([`crate::surface::HeightMap::from_fn`] for a shape that has a
/// formula, or a caller's own grid), and read by the finishing planners through [`HeightMap::top_at`]
/// and [`HeightMap::section`]. `NEG_INFINITY` is a cell the part does not cover.
#[derive(Clone, Debug, PartialEq)]
pub struct HeightMap {
    nx: usize,
    ny: usize,
    /// The map's rectangle, mm in the stock frame: cell `(i, j)`'s centre is
    /// `min + (i + 0.5, j + 0.5) * pitch`, component by component.
    min: P2,
    cell: f64,
    pitch: P2,
    top: Vec<f64>,
    /// Cells the map cannot resolve — vertical skirts or sharp convex shoulders — as
    /// `(centre, high, low, radial_guard_fraction)`. See [`HeightMap::tip_z`].
    cliffs: Vec<(P2, f64, f64, f64)>,
    mesh: Option<std::sync::Arc<ContactMesh>>,
}


/// Bucket the facets by the XY extent a ball of this radius can touch.
/// Each query walks just one bucket, highest candidates first.
#[derive(Clone, Debug, PartialEq)]
struct ContactMesh {
    radius: f64,
    width: f64,
    nx: usize,
    ny: usize,
    facets: Vec<Facet>,
    bins: Vec<Vec<usize>>,
}

#[derive(Clone, Debug, PartialEq)]
struct Facet {
    xy: [P2; 3],
    z: [f64; 3],
    high: f64,
    low_xy: P2,
    high_xy: P2,
    gradient: P2,
    offset: P2,
}

impl Facet {
    /// Maximize z(q) + sqrt(r² - |p-q|²) - r over a triangle. The
    /// maximum lies at tangency to the plane or on one of three edges.
    /// Projecting onto each edge leaves a circle in its vertical plane.
    fn lift(&self, p: P2, r: f64, tip: &mut f64) {
        let dx = (self.low_xy.x - p.x).max(p.x - self.high_xy.x).max(0.);
        let dy = (self.low_xy.y - p.y).max(p.y - self.high_xy.y).max(0.);
        if dx * dx + dy * dy > r * r {
            return;
        }
        let [a, b, c] = self.xy;
        let q = p + self.offset;
        if (b - a).cross(c - a) > 1e-14 && (b - a).cross(q - a) >= 0. && (c - b).cross(q - b) >= 0. && (a - c).cross(q - c) >= 0. {
            let z = self.z[0] + (q - a).dot(self.gradient);
            *tip = tip.max(z + (r * r - self.offset.dot(self.offset)).max(0.).sqrt() - r);
            return;
        }
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            if self.z[i].max(self.z[j]) <= *tip {
                continue;
            }
            let d = self.xy[j] - self.xy[i];
            let rel = p - self.xy[i];
            let len2 = d.dot(d);
            let dz = self.z[j] - self.z[i];
            let t = if len2 > 0. {
                let rad2 = r * r - rel.cross(d).powi(2) / len2;
                if rad2 < 0. {
                    continue;
                }
                (rel.dot(d) / len2 + dz * (rad2 / (len2 * (len2 + dz * dz))).sqrt()).clamp(0., 1.)
            } else if dz > 0. {
                1.
            } else {
                0.
            };
            let delta = rel - d * t;
            let height = r * r - delta.dot(delta);
            if height >= 0. {
                *tip = tip.max(self.z[i] + dz * t + height.sqrt() - r);
            }
        }
    }
}

impl HeightMap {
    /// Attach the source triangulation. Sample-only callers retain
    /// conservative cliff guards where no sub-cell geometry is known.
    pub fn with_facets(mut self, triangles: &[[[f64; 3]; 3]], radius: f64) -> Self {
        if triangles.is_empty() || !(radius.is_finite() && radius > 0.) {
            return self;
        }
        let mut facets = Vec::with_capacity(triangles.len());
        for t in triangles {
            let mut xy = t.map(|v| P2::new(v[0], v[1]));
            let mut z = t.map(|v| v[2]);
            if (xy[1] - xy[0]).cross(xy[2] - xy[0]) < 0. {
                xy.swap(1, 2);
                z.swap(1, 2);
            }
            let [a, b, c] = xy;
            let (u, v) = (b - a, c - a);
            let det = u.cross(v);
            let (h, k) = (z[1] - z[0], z[2] - z[0]);
            let gradient = if det > 1e-14 { P2::new((h * v.y - k * u.y) / det, (k * u.x - h * v.x) / det) } else { P2::new(0., 0.) };
            let offset = gradient * (radius / (1. + gradient.dot(gradient)).sqrt());
            let low_xy = P2::new(a.x.min(b.x).min(c.x), a.y.min(b.y).min(c.y));
            let high_xy = P2::new(a.x.max(b.x).max(c.x), a.y.max(b.y).max(c.y));
            let high = z[0].max(z[1]).max(z[2]);
            facets.push(Facet { xy, z, high, low_xy, high_xy, gradient, offset });
        }
        // Size the index before allocating buckets. Only the candidate lists
        // get coarser. Every contact is still solved against the source facets.
        const BUDGET: usize = 8_000_000;
        let mut width = radius.max(self.cell * 5.).max(0.5);
        let (nx, ny, mut bins) = loop {
            let nx = ((self.bounds().width() / width).ceil() as usize).max(1);
            let ny = ((self.bounds().height() / width).ceil() as usize).max(1);
            if nx == 1 && ny == 1 {
                // A single implicit bin needs no per-facet indices, even
                // when the triangle count itself exceeds the budget.
                facets.sort_unstable_by(|a, b| b.high.total_cmp(&a.high));
                break (nx, ny, Vec::new());
            }
            let window = |facet: &Facet| {
                let range = |lo: f64, hi: f64, origin: f64, n: usize| {
                    let first = ((lo - origin - radius) / width).floor() as usize;
                    let last = ((hi - origin + radius) / width).floor() as usize;
                    first..last.saturating_add(1).min(n)
                };
                (range(facet.low_xy.x, facet.high_xy.x, self.min.x, nx), range(facet.low_xy.y, facet.high_xy.y, self.min.y, ny))
            };
            let fits = nx.saturating_mul(ny) <= BUDGET
                && facets
                    .iter()
                    .try_fold(BUDGET, |left, facet| {
                        let (xs, ys) = window(facet);
                        left.checked_sub(xs.len().saturating_mul(ys.len()))
                    })
                    .is_some();
            if fits {
                let mut bins = vec![Vec::new(); nx * ny];
                for (index, facet) in facets.iter().enumerate() {
                    let (xs, ys) = window(facet);
                    for j in ys {
                        for i in xs.clone() {
                            bins[j * nx + i].push(index);
                        }
                    }
                }
                break (nx, ny, bins);
            }
            width *= 2.;
        };
        for bin in &mut bins {
            bin.sort_unstable_by(|&i, &j| facets[j].high.total_cmp(&facets[i].high));
        }
        self.mesh = Some(std::sync::Arc::new(ContactMesh { radius, width, nx, ny, facets, bins }));
        self
    }

    /// A map over `bounds` at `cell` millimetres, sampled from `f`.
    ///
    /// `f` is asked for the part's top at a point: the highest Z of the part's material there, in
    /// the stock frame, or `f64::NEG_INFINITY` where there is none. The cell is clamped to
    /// something a field can hold and a path can follow ([`HeightMap::MIN_CELL_MM`],
    /// [`HeightMap::MAX_CELLS`]), and the map is never smaller than two cells each way.
    pub fn from_fn(bounds: Bounds, cell: f64, f: impl Fn(f64, f64) -> f64) -> HeightMap {
        Self::sample_grid(bounds, cell, f, false)
    }

    /// Planar rest outlines use square marching cells. Preserve their
    /// isotropic offsets, including the fractional border at the far edge.
    /// Surface targets and their stock use the two exact pitches instead.
    pub fn from_square_mask(bounds: Bounds, cell: f64, f: impl Fn(f64, f64) -> f64) -> HeightMap {
        Self::sample_grid(bounds, cell, f, true)
    }

    fn sample_grid(bounds: Bounds, cell: f64, f: impl Fn(f64, f64) -> f64, square: bool) -> HeightMap {
        let cell = if cell.is_finite() && cell > 0.0 { cell } else { 0.2 };
        let mut cell = cell.clamp(HeightMap::MIN_CELL_MM, 1000.0);
        let (w, h) = (bounds.width().max(cell), bounds.height().max(cell));
        while HeightMap::cells(w, h, cell) > HeightMap::MAX_CELLS {
            cell *= 2.0;
        }
        let nx = (w / cell).round().max(2.0) as usize;
        let ny = (h / cell).round().max(2.0) as usize;
        let mut pitch = P2::new(w / nx as f64, h / ny as f64);
        if square {
            let step = pitch.x.max(pitch.y);
            pitch = P2::new(step, step);
        }
        let mut top = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            for i in 0..nx {
                let x = bounds.min.x + (i as f64 + 0.5) * pitch.x;
                let y = bounds.min.y + (j as f64 + 0.5) * pitch.y;
                top.push(f(x, y));
            }
        }
        Self::grid(bounds.min, pitch, nx, ny, top)
    }

    /// A map over `bounds` from an array of `nx × ny` heights, row-major from the `-Y` row.
    ///
    /// The caller has already decided the grid — the engine resamples the design's own
    /// triangulation this way, so the planner reads the same surface the check does — and `nx * ny`
    /// must equal `top.len()`; a list of the wrong length is a bug in the caller and is refused by
    /// [`HeightMap::try_from_rows`] rather than read past its end here.
    pub fn from_rows(bounds: Bounds, nx: usize, ny: usize, top: Vec<f64>) -> HeightMap {
        let pitch = P2::new(bounds.width() / nx.max(1) as f64, bounds.height() / ny.max(1) as f64);
        Self::grid(bounds.min, pitch, nx.max(1), ny.max(1), top)
    }

    fn grid(min: P2, pitch: P2, nx: usize, ny: usize, top: Vec<f64>) -> HeightMap {
        let cell = pitch.x.max(pitch.y);
        let mut m = HeightMap { pitch, nx, ny, min, cell, top, mesh: None, cliffs: Vec::new() };
        m.cliffs = cliffs_of(&m);
        m.cliffs.sort_unstable_by(|a, b| a.0.y.total_cmp(&b.0.y).then(a.0.x.total_cmp(&b.0.x)));
        m
    }

    /// [`HeightMap::from_rows`], refusing a list that is not one height per cell.
    pub fn try_from_rows(bounds: Bounds, nx: usize, ny: usize, top: Vec<f64>) -> Option<HeightMap> {
        if nx == 0 || ny == 0 || nx.checked_mul(ny) != Some(top.len()) {
            return None;
        }
        Some(HeightMap::from_rows(bounds, nx, ny, top))
    }

    /// The smallest cell a map may hold, mm: a hundredth of a millimetre is below the resolution of
    /// any cutter this build drives.
    pub const MIN_CELL_MM: f64 = 0.01;
    /// The most cells a map may hold: four million, which is a 0.1 mm map over a 200 mm square.
    pub const MAX_CELLS: usize = 4_000_000;

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    fn cells(w: f64, h: f64, cell: f64) -> usize {
        ((w / cell).ceil().max(2.0) as usize) * ((h / cell).ceil().max(2.0) as usize)
    }

    /// The cell, mm: the resolution every statement about this surface is limited by.
    pub fn cell_mm(&self) -> f64 {
        self.cell
    }

    pub fn pitch(&self) -> P2 {
        self.pitch
    }

    /// Preserve the original row and column count even when the two
    /// rounded pitches differ by a fraction of a cell.
    pub fn sampled_like(&self, f: impl Fn(P2) -> f64) -> Self {
        let top = (0..self.top.len()).map(|k| f(self.cell_centre(k % self.nx, k / self.nx))).collect();
        Self::from_rows(self.bounds(), self.nx, self.ny, top)
    }

    /// A local clearance proof can replace the global flute cap only
    /// when a measured section covers the entire unfluted shaft.
    pub(crate) fn check_sections(
        sections: &[(f64, f64)], flute: f64, cut: f64,
    ) -> crate::error::Result<()> {
        if sections.iter().any(|&(radius, lift)| !radius.is_finite() || radius <= 0. || !lift.is_finite() || lift < 0.) {
            return Err(crate::error::Error::config("invalid shank or holder radius or axial position"));
        }
        if cut > flute + 1e-9 && !sections.iter().any(|&(_, lift)| lift <= flute) {
            return Err(crate::error::Error::config("a cut beyond the flute requires a shank clearance model"));
        }
        Ok(())
    }

    /// Maximum stock under a disc, including cells intersecting the rim.
    pub fn ceiling(&self, p: P2, radius: f64) -> f64 {
        let half = self.pitch * 0.5;
        let lo = p - self.min - P2::new(radius, radius);
        let hi = p - self.min + P2::new(radius, radius);
        let mut z = f64::NEG_INFINITY;
        for j in (lo.y / self.pitch.y).floor() as usize..self.ny.min((hi.y / self.pitch.y).ceil() as usize) {
            let dy = ((self.cell_centre(0, j).y - p.y).abs() - half.y).max(0.);
            let span = (radius * radius - dy * dy).max(0.).sqrt();
            let left = ((p.x - self.min.x - span) / self.pitch.x).floor() as usize;
            let right = self.nx.min(((p.x - self.min.x + span) / self.pitch.x).ceil() as usize);
            for i in left..right {
                z = z.max(self.cell_top(i as isize, j as isize));
            }
        }
        z
    }

    /// Lower only cells completely covered by a cutting disc. The most
    /// distant corner sets the shallowest guaranteed cut across the cell.
    pub(crate) fn clear_disc(&mut self, p: P2, z: f64, profile: &Profile) {
        let half = self.pitch * 0.5;
        let r = profile.radius;
        let lo = p - self.min - P2::new(r, r);
        let hi = p - self.min + P2::new(r, r);
        for j in (lo.y / self.pitch.y).floor() as usize..self.ny.min((hi.y / self.pitch.y).ceil() as usize) {
            for i in (lo.x / self.pitch.x).floor() as usize..self.nx.min((hi.x / self.pitch.x).ceil() as usize) {
                let d = self.cell_centre(i, j) - p;
                let off2 = (d.x.abs() + half.x).powi(2) + (d.y.abs() + half.y).powi(2);
                if off2 <= r * r {
                    let cell = &mut self.top[j * self.nx + i];
                    *cell = cell.min(z + profile.rise(off2.sqrt()));
                }
            }
        }
    }

    /// The rectangle the map covers, mm in the stock frame.
    pub fn bounds(&self) -> Bounds {
        Bounds::new(self.min, P2::new(self.min.x + self.pitch.x * self.nx as f64, self.min.y + self.pitch.y * self.ny as f64))
    }

    /// The grid's size in cells.
    pub fn size(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    /// The centre of cell `(i, j)`, mm in the stock frame.
    pub fn cell_centre(&self, i: usize, j: usize) -> P2 {
        #[allow(clippy::cast_precision_loss)]
        P2::new(self.min.x + (i as f64 + 0.5) * self.pitch.x, self.min.y + (j as f64 + 0.5) * self.pitch.y)
    }

    /// The cell's own height, `NEG_INFINITY` where there is no part. Out of range reads the same
    /// absence, so a caller walking a disc near the border needs no bounds test of its own.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn cell_top(&self, i: isize, j: isize) -> f64 {
        if i < 0 || j < 0 || i >= self.nx as isize || j >= self.ny as isize {
            return f64::NEG_INFINITY;
        }
        self.top
            .get(j as usize * self.nx + i as usize)
            .copied()
            .unwrap_or(f64::NEG_INFINITY)
    }

    /// **The part's top at (x, y)**, mm in the stock frame, or `None` where the part is not.
    ///
    /// Bilinear between the four cells around the point when all four hold part material — the
    /// surface a curved wall really is — and the nearest cell's own height when they do not, so a
    /// point just inside the part's silhouette is not reported as air because the cell beside it is
    /// outside. The cell is the limit of the answer either way ([`HeightMap::cell_mm`]).
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn top_at(&self, x: f64, y: f64) -> Option<f64> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let fx = (x - self.min.x) / self.pitch.x - 0.5;
        let fy = (y - self.min.y) / self.pitch.y - 0.5;
        let i0 = fx.floor();
        let j0 = fy.floor();
        let (tx, ty) = (fx - i0, fy - j0);
        let (i0, j0) = (i0 as isize, j0 as isize);
        let h00 = self.cell_top(i0, j0);
        let h10 = self.cell_top(i0 + 1, j0);
        let h01 = self.cell_top(i0, j0 + 1);
        let h11 = self.cell_top(i0 + 1, j0 + 1);
        if h00.is_finite() && h10.is_finite() && h01.is_finite() && h11.is_finite() {
            let a = h00 + (h10 - h00) * tx;
            let b = h01 + (h11 - h01) * tx;
            return Some(a + (b - a) * ty);
        }
        // A partially covered cell is the part's silhouette: the nearest sample is the surface, and
        // it is the conservative one (the highest of the four would lift a pass off the wall).
        let nearest = if tx < 0.5 {
            if ty < 0.5 { h00 } else { h01 }
        } else if ty < 0.5 {
            h10
        } else {
            h11
        };
        nearest.is_finite().then_some(nearest)
    }

    /// **The part's top at (x, y), read on the high side where the map cannot resolve the surface.**
    ///
    /// [`HeightMap::top_at`] joins the four cells round a point with straight lines. That is the
    /// surface for ground the cell can resolve, but at a wall meeting the plate at a near-vertical
    /// tangent the chord cuts the corner: the four samples round the foot are at -8 and a little
    /// above it, while the surface between them climbs almost vertically, so the bilinear reading
    /// can stand nearly a millimetre below the part. A ball planned on that reading puts its flank
    /// through the skirt (kanban t_aa1946a7).
    ///
    /// Where a cell's own four samples span more than [`CLIFF_CELLS`] cells of height, the map
    /// cannot say where inside it the wall stands, so the only reading that cannot be too low is the
    /// cell's **highest** sample held over the whole cell. A cutter planned on it rides above the
    /// skirt and leaves the lip the cell's own pitch implies, which is material the check names
    /// rather than a gouge it reports.
    ///
    /// Off the part, or beside its silhouette, this is [`HeightMap::top_at`] exactly: a missing
    /// corner is not a wall and must not lift a pass off the part's edge.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn top_high_at(&self, x: f64, y: f64) -> Option<f64> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let fx = (x - self.min.x) / self.pitch.x - 0.5;
        let fy = (y - self.min.y) / self.pitch.y - 0.5;
        let i0 = fx.floor();
        let j0 = fy.floor();
        let (i0, j0) = (i0 as isize, j0 as isize);
        let h = [
            self.cell_top(i0, j0),
            self.cell_top(i0 + 1, j0),
            self.cell_top(i0, j0 + 1),
            self.cell_top(i0 + 1, j0 + 1),
        ];
        if h.iter().all(|v| v.is_finite()) {
            let low = h.iter().copied().fold(f64::INFINITY, f64::min);
            let high = h.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if high - low > CLIFF_CELLS * self.cell && self.is_cliff_quad(i0, j0, high - low) {
                return Some(high);
            }
        }
        self.top_at(x, y)
    }

    /// Radial guard fraction (in multiples of `self.cell`) for the quad `(i0..=i0+1, j0..=j0+1)`,
    /// or `None` when bilinear interpolation + exact cell centers resolve the surface accurately.
    ///
    /// - Vertical skirts (`span > 6.0 * cell`, > ~80°) get a `0.35 * cell` guard so a ball flank
    ///   never clips an unresolved vertical tangent.
    /// - Sharp convex shoulders/lips (`4*c - (l+r+d+u) > 0.45 * cell` on a `> 1.2 * cell` step,
    ///   e.g. a crown meeting a 70° skirt) get a tight `0.20 * cell` corner guard so the true lip
    ///   between cell centers is not clipped without over-inflating the smooth wall below it.
    fn cliff_guard_frac(&self, i0: isize, j0: isize, span: f64) -> Option<f64> {
        // Near-vertical walls / cylinder-to-floor tangents (`span > 6.0 * cell`, > 80.5°):
        // protect `high` out to the exact half-cell boundary (`0.52 * cell`, covering 90° vertical
        // walls like a nose-cone base cliff) and protect `0.5 * (high + low)` across the far half
        // of the 1-cell gap (`0.85 * cell`, covering curved vertical-tangent skirts without
        // creating a fake 1.5 mm overhang of `high`).
        if span > 6.0 * self.cell {
            return Some(0.60);
        }
        // Sharp convex plateau/crown lips (`> 1.2 * cell` step where the high side is much
        // shallower than the drop on the low side, e.g. a crown meeting a 70°-75° skirt) need a
        // half-cell Nyquist envelope (`0.48 * cell`) so the un-sampled corner vertex is not
        // clipped. Smoothly curved very steep convex walls (`> 4.0 * cell`, ~76°-80°) only need a
        // small sagitta guard (`0.18 * cell`) so bilinear chord sag does not gouge without
        // over-inflating moderate curved slopes (`< 4 * cell`).
        if span > 1.2 * self.cell {
            let lip_tol = 0.45 * self.cell;
            let curve_tol = 0.18 * self.cell;
            let mut is_plateau_lip = false;
            let mut is_steep_convex = false;
            for (ii, jj) in [(i0, j0), (i0 + 1, j0), (i0, j0 + 1), (i0 + 1, j0 + 1)] {
                let c = self.cell_top(ii, jj);
                let l = self.cell_top(ii - 1, jj);
                let r = self.cell_top(ii + 1, jj);
                let d = self.cell_top(ii, jj - 1);
                let u = self.cell_top(ii, jj + 1);
                if c.is_finite() && l.is_finite() && r.is_finite() && d.is_finite() && u.is_finite() {
                    let lap = 4.0 * c - (l + r + d + u);
                    let hi_nbr = l.max(r).max(d).max(u);
                    if lap > lip_tol && hi_nbr - c <= 0.55 * span {
                        is_plateau_lip = true;
                    } else if span > 2.5 * self.cell && lap > curve_tol {
                        is_steep_convex = true;
                    }
                }
            }
            if is_plateau_lip {
                return Some(0.48);
            }
            if is_steep_convex {
                return Some(0.20);
            }
        }
        None
    }

    fn is_cliff_quad(&self, _i0: isize, _j0: isize, span: f64) -> bool {
        span > 6.0 * self.cell
    }

    /// Whether any cell of the map holds part material.
    pub fn is_empty(&self) -> bool {
        !self.top.iter().any(|z| z.is_finite())
    }

    /// The highest and lowest the part reaches, mm in the stock frame: `(top, floor)`. `None` for a
    /// map with no part on it.
    pub fn extent(&self) -> Option<(f64, f64)> {
        let mut top = f64::NEG_INFINITY;
        let mut floor = f64::INFINITY;
        for z in &self.top {
            if z.is_finite() {
                top = top.max(*z);
                floor = floor.min(*z);
            }
        }
        (top.is_finite() && floor.is_finite()).then_some((top, floor))
    }

    /// The steepest slope of the surface at (x, y), as `|gradient|` — the tangent of its angle from
    /// horizontal. `None` off the part.
    ///
    /// A cell whose neighbour is **air** reads infinitely steep: the part's silhouette is a wall the
    /// map cannot place to better than a cell, and a pass planned as if it were flat ground would run
    /// its cutter into that wall. That reading is what leaves a vertical face to the constant-Z pass
    /// instead of pretending a raster can ride it. The difference is taken across one cell, which is
    /// the finest this map can say.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    pub fn slope_at(&self, x: f64, y: f64) -> Option<f64> {
        self.gradient_at(x, y).map(|(dx, dy)| dx.hypot(dy))
    }

    /// Signed central differences. Infinite components mark a missing neighbour.
    pub fn gradient_at(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let (i, j) = (((x - self.min.x) / self.pitch.x - 0.5).round() as isize, ((y - self.min.y) / self.pitch.y - 0.5).round() as isize);
        let c = self.cell_top(i, j);
        if !c.is_finite() {
            return None;
        }
        let (l, r) = (self.cell_top(i - 1, j), self.cell_top(i + 1, j));
        let (d, u) = (self.cell_top(i, j - 1), self.cell_top(i, j + 1));
        if !l.is_finite() || !r.is_finite() || !d.is_finite() || !u.is_finite() {
            return Some((f64::INFINITY, f64::INFINITY));
        }
        let (dx, dy) = ((r - l) / (2.0 * self.pitch.x), (u - d) / (2.0 * self.pitch.y));
        Some((dx, dy))
    }

    /// **The height the tool's lowest point may stand at (x, y) without cutting into the part**,
    /// mm in the stock frame, for a cutter of this profile.
    ///
    /// The rule, in one line: *the cutter's whole underside has to clear the part everywhere under
    /// it*, so the tool's point sits where the part is highest **after the profile's own rise is
    /// taken off** —
    ///
    /// `tip = max over the cutter's disc of (part top at p − rise(|p − (x,y)|))`.
    ///
    /// For a flat cutter this is the highest material under the disc: the corner that would
    /// otherwise dig into a slope. For a ball nose the rise grows exactly as the ball does, so on a
    /// surface that is locally a plane the answer is the surface itself at the point — which is why
    /// a ball nose follows a curved surface and a flat one leaves steps.
    ///
    /// `None` where the part is not under the point at all.
    /// `None` where there is no part under the cutter at all — a point more than the cutter's
    /// radius clear of the material. A point **outside** the part's silhouette but within its
    /// radius is not that: the cutter is over air but its flank is over the wall, and the wall is
    /// what its tip has to clear. That reading is what a constant-Z pass runs on, because on a
    /// vertical wall the tool centre is a radius *outside* the part by design.
    pub fn tip_z(&self, x: f64, y: f64, profile: &Profile) -> Option<f64> {
        let base = self.top_at(x, y);
        let r = profile.radius;
        if !r.is_finite() || r <= 0.0 {
            return base;
        }
        let mut tip = base.unwrap_or(f64::NEG_INFINITY);
        // **The disc is walked in rings at the cell's own pitch — every ring, not eight of them.**
        // The profile's rise is linear in nothing: near the cutter's rim it climbs as `d/√(r²−d²)`
        // and a ball's outermost fraction of a millimetre stands its edge several tenths above the
        // point below it. Capping the walk at eight rings, as this did, spaced the last ring 0.27 mm
        // inside a 3 mm radius on a 0.066 mm map and let a Ø6 ball plan 0.36 mm into the near-
        // vertical foot of an R8 dome: the sample that mattered (d ≈ 2.94 of 3.0 mm, rise 2.42)
        // fell between two rings. The rings are therefore at the map's resolution all the way out;
        // more rings than that only read the bilinear patch twice. At a cell that is fine beside a
        // large cutter the count is bounded as a guard, not as a sampling policy.
        //
        // **Spaced in rise, not in radius.** Pitch in radius is pitch in nothing the constraint
        // cares about: between d = r−cell and d = r a ball's flank climbs 0.72 mm, a third of its
        // radius, yet that is one pitch of the evenly-spaced walk — and it is the band a vertical
        // wall's top edge stands in. Evenly spaced rings left the four-hundredth of a millimetre
        // this planner was still low by on the dome's skirt, and `cam.verify` — which walks cells,
        // not rings — saw it as a gouge. `d = r·√(k/rings)` spaces the rings evenly in the rise
        // they hold, so the outermost pitch is `r/(2·rings)` and the walk is as fine at the rim as
        // at the point. The sample count is unchanged: the rings near the axis, where a flat
        // profile's rise is flat, are the ones that can afford the coarser step.
        // Hybrid radial sampling: dense uniform rings across the inner 85% of the cutter radius so
        // shallow/moderate slopes (contact at off* = r * sin(theta)) never fall into a gap near
        // the center, plus rise-dense rings over the outer 15% rim where ball rise steepens.
        let inner_r = r * 0.85;
        let dr = (self.cell * 0.5).clamp(0.04, 0.10);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let inner_rings = (inner_r / dr).ceil().clamp(1.0, 2048.0) as usize;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let rim_rings = ((r - inner_r) / (self.cell * 0.5).clamp(0.02, 0.08)).ceil().clamp(4.0, 2048.0) as usize;
        let mut sample_ring = |off: f64| {
            let rise = profile.rise(off);
            let step_pitch = self.cell.min(0.15).max(1e-3);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
            let steps = (std::f64::consts::TAU * off / step_pitch).ceil().clamp(8.0, 96.0) as usize;
            for s in 0..steps {
                #[allow(clippy::cast_precision_loss)]
                let a = std::f64::consts::TAU * s as f64 / steps as f64;
                if let Some(top) = self.top_high_at(x + off * a.cos(), y + off * a.sin()) {
                    let cleared = top - rise;
                    if cleared > tip {
                        tip = cleared;
                    }
                }
            }
        };
        for k in 1..=inner_rings {
            #[allow(clippy::cast_precision_loss)]
            let off = inner_r * (k as f64 / inner_rings as f64);
            sample_ring(off);
        }
        let u0 = (inner_r / r) * (inner_r / r);
        for k in 1..=rim_rings {
            #[allow(clippy::cast_precision_loss)]
            let u = u0 + (1.0 - u0) * (k as f64 / rim_rings as f64);
            let off = r * u.sqrt();
            sample_ring(off);
        }
        self.contact_z(x, y, profile, tip)
    }

    pub(crate) fn has_facets(&self) -> bool {
        self.mesh.is_some()
    }

    /// A ball on a plane touches it at r times the horizontal part of
    /// its unit normal. Refine that candidate on the sampled surface,
    /// retaining every grid and cliff constraint even across a crease.
    pub fn ball_contact(&self, p: P2, profile: &Profile) -> Option<f64> {
        if !profile.is_ball() {
            return self.tip_z(p.x, p.y, profile);
        }
        if let Some(mesh) = self.mesh.as_ref().filter(|m| m.radius == profile.radius) {
            let i = (((p.x - self.min.x) / mesh.width).floor() as usize).min(mesh.nx - 1);
            let j = (((p.y - self.min.y) / mesh.width).floor() as usize).min(mesh.ny - 1);
            let mut tip = f64::NEG_INFINITY;
            if mesh.bins.is_empty() {
                for facet in &mesh.facets {
                    if facet.high <= tip {
                        break;
                    }
                    facet.lift(p, mesh.radius, &mut tip);
                }
                return tip.is_finite().then_some(tip);
            }
            for &index in &mesh.bins[j * mesh.nx + i] {
                let facet = &mesh.facets[index];
                if facet.high <= tip {
                    break;
                }
                facet.lift(p, mesh.radius, &mut tip);
            }
            return tip.is_finite().then_some(tip);
        }
        let mut tip = self.top_at(p.x, p.y).unwrap_or(f64::NEG_INFINITY);
        let mut q = p;
        for _ in 0..3 {
            let Some((dx, dy)) = self.gradient_at(q.x, q.y) else {
                break;
            };
            let n = (1. + dx * dx + dy * dy).sqrt();
            if !n.is_finite() {
                break;
            }
            q = p + P2::new(dx, dy) * (profile.radius / n);
            if let Some(z) = self.top_high_at(q.x, q.y) {
                tip = tip.max(z - profile.rise(q.dist(p)));
            }
        }
        self.contact_z(p.x, p.y, profile, tip)
    }

    fn contact_z(&self, x: f64, y: f64, profile: &Profile, mut tip: f64) -> Option<f64> {
        let r = profile.radius;
        // Exact grid cell centers inside the cutter disc: prevents bilinear interpolation from
        // under-reading convex ridges/kinks or missing sharp step transitions between rings.
        #[allow(clippy::cast_possible_truncation)]
        let i_min = (((x - r - self.min.x) / self.pitch.x - 0.5).floor() as isize).max(0);
        #[allow(clippy::cast_possible_truncation)]
        let i_max = (((x + r - self.min.x) / self.pitch.x - 0.5).ceil() as isize).min(self.nx as isize - 1);
        #[allow(clippy::cast_possible_truncation)]
        let j_min = (((y - r - self.min.y) / self.pitch.y - 0.5).floor() as isize).max(0);
        #[allow(clippy::cast_possible_truncation)]
        let j_max = (((y + r - self.min.y) / self.pitch.y - 0.5).ceil() as isize).min(self.ny as isize - 1);
        for cj in j_min..=j_max {
            #[allow(clippy::cast_precision_loss)]
            let cy = self.min.y + (cj as f64 + 0.5) * self.pitch.y;
            let dy = cy - y;
            for ci in i_min..=i_max {
                #[allow(clippy::cast_precision_loss)]
                let cx = self.min.x + (ci as f64 + 0.5) * self.pitch.x;
                let dx = cx - x;
                let d2 = dx * dx + dy * dy;
                if d2 <= r * r {
                    let h = self.cell_top(ci, cj);
                    if h > tip {
                        let cleared = h - profile.rise(d2.sqrt());
                        if cleared > tip {
                            tip = cleared;
                        }
                    }
                }
            }
        }
        // Sharp convex lips/kinks (where slope jumps abruptly across a single cell so the true
        // corner vertex may sit up to half a cell beyond the sampled cell center) get a subtle
        // 0.35-cell radial guard so ball/bull passes never clip a sharp shoulder while smooth
        // steep walls (75° cones, ogive nose cones) are NOT over-inflated.
        let band = r + self.cell;
        let first = self.cliffs.partition_point(|c| c.0.y < y - band);
        for &(c, high, low, guard_frac) in self.cliffs.iter().skip(first).take_while(|c| c.0.y <= y + band) {
            if (c.x - x).abs() > band {
                continue;
            }
            let dx = (c.x - x).abs() - guard_frac * self.cell;
            let dy = (c.y - y).abs() - guard_frac * self.cell;
            let d = dx.max(0.0).hypot(dy.max(0.0));
            if d < r {
                let cleared = high - profile.rise(d);
                if cleared > tip {
                    tip = cleared;
                }
            }
            if high - low > 6.0 * self.cell {
                let dx2 = (c.x - x).abs() - 0.85 * self.cell;
                let dy2 = (c.y - y).abs() - 0.85 * self.cell;
                let d2 = dx2.max(0.0).hypot(dy2.max(0.0));
                if d2 < r {
                    let mid_h = 0.5 * (high + low);
                    let cleared = mid_h - profile.rise(d2);
                    if cleared > tip {
                        tip = cleared;
                    }
                }
            }
        }
        tip.is_finite().then_some(tip)
    }

    /// A point held inside the map's rectangle: a crossing computed on the border ring lands a cell
    /// out, and the section is clipped to the map it was read from.
    fn clamped(&self, p: P2) -> P2 {
        let b = self.bounds();
        P2::new(p.x.clamp(b.min.x, b.max.x), p.y.clamp(b.min.y, b.max.y))
    }

    /// **The part's own cross-section at height `z`**, mm in the stock frame: the closed loops that
    /// bound the material the part has at that height.
    ///
    /// This is the section a constant-Z pass follows, and it is found the way any height field's
    /// level set is: marching squares over the cells, one segment per crossed edge, chained into
    /// closed rings by their shared endpoints. The map is treated as surrounded by air, so every
    /// ring closes — a part that reaches the edge of the stock has its section clipped to the map's
    /// own boundary, which is the only reading a map can give.
    ///
    /// Empty when the part is nowhere as high as `z`: there is nothing at that height to follow.
    pub fn section(&self, z: f64) -> Vec<Vec<P2>> {
        let mut segs: Vec<(P2, P2)> = Vec::new();
        // A sample outside the map is one millimetre below the level — finite, so the crossing on
        // the map's border edge interpolates like any other, and the ring closes a cell out.
        let outside = -1.0;
        let nxi = self.nx as isize;
        let nyi = self.ny as isize;
        let at = |ii: isize, jj: isize| -> f64 {
            let v = self.cell_top(ii, jj);
            if v.is_finite() { v - z } else { outside }
        };
        for j in -1..nyi {
            for i in -1..nxi {
                // Corners, counter-clockwise in the map's frame: (i,j), (i+1,j), (i+1,j+1), (i,j+1).
                let c = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
                let inside = [c[0] > 0.0, c[1] > 0.0, c[2] > 0.0, c[3] > 0.0];
                let count = inside.iter().filter(|v| **v).count();
                if count == 0 || count == 4 {
                    continue;
                }
                #[allow(clippy::cast_precision_loss)]
                let corner = |k: usize| -> P2 {
                    let (ii, jj) = match k {
                        0 => (i, j),
                        1 => (i + 1, j),
                        2 => (i + 1, j + 1),
                        _ => (i, j + 1),
                    };
                    self.clamped(P2::new(self.min.x + (ii as f64 + 0.5) * self.pitch.x, self.min.y + (jj as f64 + 0.5) * self.pitch.y))
                };
                let edge = |k: usize| -> P2 {
                    let (a, b) = match k {
                        0 => (0, 1),
                        1 => (1, 2),
                        2 => (2, 3),
                        _ => (3, 0),
                    };
                    let (ca, cb) = (c.get(a).copied().unwrap_or(outside), c.get(b).copied().unwrap_or(outside));
                    let t = if (cb - ca).abs() <= f64::MIN_POSITIVE { 0.5 } else { (0.0 - ca) / (cb - ca) };
                    let t = t.clamp(0.0, 1.0);
                    let (pa, pb) = (corner(a), corner(b));
                    P2::new(pa.x + (pb.x - pa.x) * t, pa.y + (pb.y - pa.y) * t)
                };
                // Which edges the boundary crosses: an edge is crossed when its two corners are on
                // opposite sides.
                let mut crossed: Vec<usize> = Vec::with_capacity(4);
                for k in 0..4 {
                    let (a, b) = match k {
                        0 => (0, 1),
                        1 => (1, 2),
                        2 => (2, 3),
                        _ => (3, 0),
                    };
                    if inside.get(a).copied().unwrap_or(false) != inside.get(b).copied().unwrap_or(false) {
                        crossed.push(k);
                    }
                }
                match crossed.as_slice() {
                    [a, b] => segs.push((edge(*a), edge(*b))),
                    // A saddle: two corners in and two out, opposite each other. Both pairings are
                    // as true as each other at this resolution; the one that joins each inside
                    // corner to its nearest edge keeps the ambiguity inside one cell (half a cell's
                    // area) instead of drawing a diagonal across the part.
                    [a, b, d, e] => {
                        segs.push((edge(*a), edge(*b)));
                        segs.push((edge(*d), edge(*e)));
                    }
                    _ => {}
                }
            }
        }
        chain(segs)
    }
}

/// Chain segments into closed rings by their shared endpoints.
///
/// Each endpoint is snapped to a millionth of a millimetre so two segments that meet on a cell's
/// edge are the same point. Rings are returned largest first; a chain that does not close (which
/// the padded walk can only produce if two points are closer than the snap) is dropped, because a
/// half-ring is not a section.
fn chain(segs: Vec<(P2, P2)>) -> Vec<Vec<P2>> {
    if segs.is_empty() {
        return Vec::new();
    }
    #[allow(clippy::cast_possible_truncation)]
    let key = |p: P2| -> (i64, i64) { ((p.x * 1e6).round() as i64, (p.y * 1e6).round() as i64) };
    let mut at: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (k, (a, b)) in segs.iter().enumerate() {
        at.entry(key(*a)).or_default().push(k);
        at.entry(key(*b)).or_default().push(k);
    }
    let mut used = vec![false; segs.len()];
    let mut rings: Vec<Vec<P2>> = Vec::new();
    for start in 0..segs.len() {
        if used.get(start).copied().unwrap_or(true) {
            continue;
        }
        let Some((a, b)) = segs.get(start).copied() else { continue };
        used[start] = true;
        let mut ring = vec![a, b];
        let mut tail = b;
        loop {
            if key(tail) == key(a) {
                // Closed. The first point is the last one; drop the repeat.
                ring.pop();
                break;
            }
            let next = at.get(&key(tail)).and_then(|list| {
                list.iter().copied().find(|k| {
                    !used[*k] && segs.get(*k).is_some_and(|(p, q)| key(*p) == key(tail) || key(*q) == key(tail))
                })
            });
            let Some(k) = next else { break };
            let Some((p, q)) = segs.get(k).copied() else { break };
            used[k] = true;
            let far = if key(p) == key(tail) { q } else { p };
            ring.push(far);
            tail = far;
            if ring.len() > segs.len() + 2 {
                break;
            }
        }
        if ring.len() >= 3 && key(tail) == key(a) {
            rings.push(ring);
        }
    }
    rings.sort_by(|a, b| {
        let area = |r: &[P2]| {
            let mut s = 0.0;
            for k in 0..r.len() {
                let a = r.get(k).copied();
                let b = r.get((k + 1) % r.len()).copied();
                if let (Some(a), Some(b)) = (a, b) {
                    s += a.x * b.y - b.x * a.y;
                }
            }
            s.abs() / 2.0
        };
        area(b).total_cmp(&area(a))
    });
    rings
}

/// Every cell the map cannot resolve, as `(centre, highest of its four samples)`, for
/// [`HeightMap::tip_z`]'s high-side pass (see [`HeightMap::top_high_at`]).
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
fn cliffs_of(m: &HeightMap) -> Vec<(P2, f64, f64, f64)> {
    let nxi = m.nx as isize;
    let nyi = m.ny as isize;
    // Deduplicate by the actual high-corner cell `(hi_i, hi_j)` so the guard sits at the true
    // high cell center (not shifted half a cell outward to the quad midpoint!) and keeps the
    // strongest guard fraction + deepest adjacent low if adjacent quads both flag it.
    let mut best: std::collections::HashMap<(isize, isize), (f64, f64, f64)> = std::collections::HashMap::new();
    for j in 0..nyi {
        for i in 0..nxi {
            let corners = [
                (i, j, m.cell_top(i, j)),
                (i + 1, j, m.cell_top(i + 1, j)),
                (i, j + 1, m.cell_top(i, j + 1)),
                (i + 1, j + 1, m.cell_top(i + 1, j + 1)),
            ];
            if !corners.iter().all(|c| c.2.is_finite()) {
                continue;
            }
            let low = corners.iter().map(|c| c.2).fold(f64::INFINITY, f64::min);
            let high = corners.iter().map(|c| c.2).fold(f64::NEG_INFINITY, f64::max);
            if let Some(guard_frac) = m.cliff_guard_frac(i, j, high - low) {
                // Insert EVERY corner tied at `high` (e.g. a wall running along X or Y has two
                // tied high corners per quad; using `max_by` alone drops the `j = 0` / `i = 0`
                // border cell on ties!).
                for &(hi_i, hi_j, h_c) in &corners {
                    if h_c >= high - 1e-9 {
                        best.entry((hi_i, hi_j))
                            .and_modify(|e| {
                                e.1 = e.1.min(low);
                                if guard_frac > e.2 {
                                    e.2 = guard_frac;
                                }
                            })
                            .or_insert((high, low, guard_frac));
                    }
                }
            }
        }
    }
    best.into_iter()
        .map(|((ci, cj), (high, low, guard_frac))| {
            (P2::new(m.min.x + (ci as f64 + 0.5) * m.pitch.x, m.min.y + (cj as f64 + 0.5) * m.pitch.y), high, low, guard_frac)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map(bounds: Bounds, f: impl Fn(f64, f64) -> f64) -> HeightMap {
        HeightMap::from_fn(bounds, 0.1, f)
    }

    fn square() -> Bounds {
        Bounds::new(P2::new(-10.0, -10.0), P2::new(10.0, 10.0))
    }

    /// z = -1 - 0.1·x: a surface that falls to the right, one millimetre down at x = 0.
    fn plane() -> HeightMap {
        map(square(), |x, _| -1.0 - 0.1 * x)
    }

    #[test]
    fn a_ball_beside_a_steep_skirt_is_lifted_by_its_flank_not_by_the_cell_under_its_point() {
        // The fixture this regressed on: a real R8 hemisphere standing on the plate at z = -8.
        // Its foot meets the plate with a near-vertical tangent, so the ground a Ø6 ball *point*
        // stands over is flat, while the ground its flank reaches 2.9 mm away is most of the way up
        // the wall. Planning from the tip cell alone puts the tool 0.36 mm into the skirt.
        let bounds = Bounds::new(P2::new(-30.0, -20.0), P2::new(30.0, 20.0));
        let m = HeightMap::from_fn(bounds, 0.071, |x, y| {
            let r2 = x * x + y * y;
            if r2 <= 64.0 { -8.0 + (64.0 - r2).sqrt() } else { -8.0 }
        });
        let ball = Profile::ball(3.0);
        // Centres of the rows that gouged: one ball radius to twenty-five hundredths outside the
        // foot, all the way round it.
        let cc = |a: f64| (10.445 * a.cos(), 10.445 * a.sin());
        for a in [0.0_f64, 0.9, 2.1, 3.5, 4.6, 5.7] {
            let (x, y) = cc(a);
            let tip = m.tip_z(x, y, &ball).expect("a tip");
            // Brute force the same rule the doc states: max over the whole disc of the part's top
            // less the ball's rise. This is the reader the sampled walk is trying to be, and it
            // cannot miss a ring because a ring is not in it.
            let mut best = f64::NEG_INFINITY;
            let n = 601;
            for k in 0..=n {
                #[allow(clippy::cast_precision_loss)]
                let d = 3.0 * k as f64 / n as f64;
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
                let steps = (std::f64::consts::TAU * d / 0.006).ceil().max(1.0) as usize;
                let rise = ball.rise(d);
                for s in 0..steps {
                    #[allow(clippy::cast_precision_loss)]
                    let a = std::f64::consts::TAU * s as f64 / steps as f64;
                    if let Some(top) = m.top_high_at(x + d * a.cos(), y + d * a.sin()) {
                        best = best.max(top - rise);
                    }
                }
            }
            assert!(
                best - tip < 0.06,
                "the planned tip at ({x:.3}, {y:.3}) is {tip:.4} but the ball's flank meets {best:.4}: \
                 {:.3} mm of the skirt is left uncounted",
                best - tip
            );
            // And the lift is real: the point sits over plate at -8, and the flank is on the wall.
            // How far it rises is the map's own answer, not the analytic sphere's: a bilinear map
            // cannot put the foot's last half-cell higher than the two samples it interpolates, so
            // the rise is a little under the 0.39 mm the continuous wall would ask for. It is still
            // a lift of several cells, and the check against the part's own triangles is the test
            // of whether the placement is safe.
            let under = m.top_at(x, y).expect("the plate is here");
            assert!(tip - under > 0.15, "the tip only rose {:.3} mm over the cell below it: the flank was not read", tip - under);
            // And the one that matters on a real machine: against the *continuous* sphere the tip
            // may stand above the flank (the cell's high side is the safe side) but never below it.
            // A map cell cannot place a vertical wall to better than its own pitch, so reading the
            // unresolvable cell at its highest sample is what buys this inequality.
            let mut true_best = f64::NEG_INFINITY;
            for k in 0..=n {
                #[allow(clippy::cast_precision_loss)]
                let d = 3.0 * k as f64 / n as f64;
                let rise = ball.rise(d);
                let steps = 64;
                for s in 0..steps {
                    #[allow(clippy::cast_precision_loss)]
                    let a = std::f64::consts::TAU * s as f64 / steps as f64;
                    let (qx, qy) = (x + d * a.cos(), y + d * a.sin());
                    let r2 = qx * qx + qy * qy;
                    let top = if r2 <= 64.0 { -8.0 + (64.0 - r2).sqrt() } else { -8.0 };
                    true_best = true_best.max(top - rise);
                }
            }
            assert!(
                tip >= true_best - 0.02,
                "the plan at ({x:.3}, {y:.3}) stands {:.3} mm below where the ball meets the sphere",
                true_best - tip
            );
            assert!(
                tip - true_best < 1.1,
                "the high-side reading lifted the plan {:.3} mm over the sphere at ({x:.3}, {y:.3})",
                tip - true_best
            );
        }
    }

    #[test]
    fn a_flat_cutter_is_lifted_by_its_rim_on_a_slope_and_a_ball_is_not() {
        let m = plane();
        let flat = Profile::flat(1.0);
        let ball = Profile::ball(1.0);
        let axis = m.top_at(0.0, 0.0).expect("the part is here");
        let flat_tip = m.tip_z(0.0, 0.0, &flat).expect("a tip");
        let ball_tip = m.tip_z(0.0, 0.0, &ball).expect("a tip");
        // The flat cutter's disc reaches 1 mm to the left, where the part is 0.1 mm higher.
        assert!((flat_tip - (axis + 0.1)).abs() < 0.02, "{flat_tip} vs {axis}");
        // The ball's own rise is exactly the surface's rise, so its point sits on the surface.
        assert!((ball_tip - axis).abs() < 0.02, "{ball_tip} vs {axis}");
        assert!(flat_tip > ball_tip);
    }

    #[test]
    fn a_section_of_a_step_is_the_step_and_a_section_above_it_is_empty() {
        // A block from -5 to +5 in X and Y, one millimetre tall, its top at -1.
        let m = map(square(), |x, y| if x.abs() <= 5.0 && y.abs() <= 5.0 { -1.0 } else { f64::NEG_INFINITY });
        assert!(m.section(-0.5).is_empty(), "nothing is as high as -0.5");
        let rings = m.section(-2.0);
        assert_eq!(rings.len(), 1, "{rings:?}");
        let mut x0 = f64::INFINITY;
        let mut x1 = f64::NEG_INFINITY;
        for p in &rings[0] {
            x0 = x0.min(p.x);
            x1 = x1.max(p.x);
        }
        assert!((x0 + 5.0).abs() < 0.2 && (x1 - 5.0).abs() < 0.2, "{x0} {x1}");
    }

    #[test]
    fn a_section_of_a_dome_shrinks_as_it_rises() {
        // A hemisphere of radius 5 with its centre at -5: its top is at 0.
        let m = map(square(), |x, y| {
            let r2 = x * x + y * y;
            if r2 <= 25.0 { -5.0 + (25.0 - r2).sqrt() } else { f64::NEG_INFINITY }
        });
        let area = |z: f64| {
            m.section(z)
                .iter()
                .map(|r| {
                    let mut s = 0.0;
                    for k in 0..r.len() {
                        let a = r[k];
                        let b = r[(k + 1) % r.len()];
                        s += a.x * b.y - b.x * a.y;
                    }
                    s.abs() / 2.0
                })
                .sum::<f64>()
        };
        let low = area(-4.0);
        let high = area(-1.0);
        // The ring at z = −4 has radius √(25 − 1²) = 4.899, so its area is π · 24; the one at
        // z = −1 has radius 3 and area π · 9. The section *shrinks* as it rises — a dome, not a
        // funnel — and that is the pair the map has to get right.
        assert!((low - std::f64::consts::PI * 24.0).abs() < 0.5, "{low}");
        assert!((high - std::f64::consts::PI * 9.0).abs() < 0.5, "{high}");
        assert!(low > high, "the section shrinks as it rises: {low} {high}");
    }

    #[test]
    fn a_part_that_reaches_the_edge_of_the_map_still_closes_its_section() {
        let m = map(square(), |_, _| -1.0);
        let rings = m.section(-2.0);
        assert_eq!(rings.len(), 1, "one ring round the whole map: {rings:?}");
        assert!(rings[0].len() >= 4);
    }

    #[test]
    fn wave18_ball_contact_uses_face_edge_and_vertex_between_samples() {
        let bounds = Bounds::new(P2::new(-5., -5.), P2::new(5., 5.));
        let map = HeightMap::from_fn(bounds, 0.2, |x, _| 3. * x)
            .with_facets(&[[[-4., -4., -12.], [0., -4., 0.], [0., 4., 0.]]], 1.);
        let ball = Profile::ball(1.);
        for (x, y, tip) in [
            (-2., 0., -6. + 10_f64.sqrt() - 1.),
            (0.6, 0., -0.2),
            (0.36, 4.48, -0.2),
        ] {
            let z = map.ball_contact(P2::new(x, y), &ball).unwrap();
            assert!((z - tip).abs() < 1e-8, "({x}, {y}): {z} vs {tip}");
        }
    }

    #[test]
    fn wave18_non_divisible_grid_keeps_both_boundary_pitches() {
        let b = Bounds::new(P2::new(-95., -55.), P2::new(95., 55.));
        let grid = HeightMap::from_fn(b, 0.15, |x, y| x + y);
        assert_eq!(grid.size(), (1267, 733));
        let mask = HeightMap::from_square_mask(b, 0.15, |_, _| 0.);
        assert_eq!(mask.pitch().x, mask.pitch().y);
        assert_eq!(mask.cell_mm(), grid.cell_mm());
        let p = grid.cell_centre(1266, 732);
        assert!((p.x - 95. + 95. / 1267.).abs() < 1e-10);
        assert!((p.y - 55. + 55. / 733.).abs() < 1e-10);
        assert!((grid.cell_top(1266, 732) - p.x - p.y).abs() < 1e-10);
    }
}
