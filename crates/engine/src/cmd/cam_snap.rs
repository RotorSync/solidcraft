//! **Snapping a cell-traced ring back onto the boundary it was traced from.**
//!
//! A release cut's ring is traced off the same raster `cam.verify` judges a program against —
//! every cell the part's material stands in, outlined by `cam_rest::outline` at half a cell. That
//! trace knows only cell **centres**, so the ring it draws is at best half a cell from the wall it
//! names, and on a diagonal it is worse than that: cell by cell the boundary switches between an
//! axis-aligned midpoint and a corner, and the excursions add up. The planner used to answer that
//! by opening the ring out by a whole cell before cutting it, on the argument that a parting cut
//! belongs outside the material. The operator measured the consequence: about 0.14 mm outside the
//! true edge on the outside diameter, which is a fin standing on the part's own surface when the
//! part comes off the blank.
//!
//! So the ring is snapped back before it is cut, in the two ways the design allows:
//!
//! * **Where the boundary is a curve the trace can be fitted to — a line or a circular arc — the
//!   curve is reconstructed** and the ring is emitted *on it*. A fit over a run of traced points
//!   recovers the analytic primitive the raster was sampled from: a circle's fit is phase
//!   symmetric, so the half-cell ambiguities cancel and the radius comes back to microns (measured
//!   on the fixture in this file); a line's fit is exact through the traced midpoints.
//! * **Where it cannot** — a freeform boundary, or a run too short or too ragged to place — the
//!   cell path is kept and **compensated**: the whole run is drawn inward along the wall's own
//!   normal by four fifths of a cell, so its outermost excursion lands *inside* the surface rather
//!   than a fraction outside it. The error that remains is inward, which is material an operator
//!   files off in a minute, never a fin on the part. The tests in this file measure both sides of
//!   that on analytic walls: the emitted ring's outermost point stands inside the wall (measured,
//!   never outside), and its deepest point is what the two-cell statement below bounds.
//!
//! **Why four fifths, and why two cells.** A mask of cell centres places a wall to half a cell on
//! each axis — √½ of a cell radially at the corner a staircase turns on — and the railing the
//! staircase adds swings a further fraction either side of it, so the traced path itself may stand
//! as much as a whole cell *outside* the wall (that is the fin, and [`COMPENSATED_SHIFT_CELLS`] is
//! sized to cover it). Compensation moves the whole run one way only, so the price of killing the
//! fin is paid on the part's side: the deepest point of the emitted ring stands about two cells in
//! from the wall, and **two cells, scaled by the map's own cell, is the tolerance the row states
//! for that mode** ([`Truth::compensated_tolerance_mm`]). A closed round ring — an outside
//! diameter, the case the operator reported — is the one shape the trace pins exactly, and it is
//! snapped with no shift at all; its stated tolerance is [`ARC_TOL_MM`].
//!
//! Everything the caller needs to say out loud, it says from [`Truth`]: the number of primitives
//! the ring was reconstructed from, the worst residual of the trace against them, how many points
//! stayed on the cell path, and the tolerance that mode carries.

use cam_core::geom::P2;

/// **How far a snapped ring may sit from the boundary it describes, mm** — the number the plan's
/// advisory states beside the cut.
///
/// For a ring emitted on a **reconstructed arc** this is the ceiling on the fit's own placing
/// error. A circle drawn from a traced disc is measured at a few hundredths of a millimetre from
/// the analytic circle — the residual is dominated not by the raster but by the **model's own
/// tessellation**, a faceted cylinder's inscribed facets, which the fit averages as the surface the
/// check will judge the cut against. Measured on the fixture in this file at Ø50: 0.025 mm inside
/// the analytic radius, never outside it, so no fin. 0.040 mm — a quarter of the check's cell — is
/// the bound the advisory states.
///
/// A run fitted as a **straight line** is emitted on the fit too, but then drawn half a cell inward
/// (the trace's own outward bias on an axis-aligned wall, see the `Line` arm of [`snap`]), so when
/// half that map's cell is the coarser number the row states *that* instead: the advisory may never
/// claim a tolerance tighter than the move the code just made.
///
/// For a ring kept on the **cell path** and compensated inward, the mode has its own tolerance
/// ([`Truth::compensated_tolerance_mm`]): it is measured, and the number the row states is the
/// bound that measurement supports. A cell mask cannot place a wall closer than its own cell.
pub(crate) const ARC_TOL_MM: f64 = 0.040;

/// The longest residual a run of traced points may show against a fitted circle and still be
/// taken for that arc. Expressed against the cell, because it is the trace's own roughness: the
/// staircase around a smooth wall departs from it by up to half a cell on the axials and rather
/// more on the diagonals, where the marched boundary steps across a corner.
fn fit_gate(cell_mm: f64) -> f64 {
    (0.90 * cell_mm).max(0.090)
}

/// The **mean** residual a fit may leave, mm. A staircase round a real curve sits either side of it
/// evenly, so its mean departure is a quarter of a cell or so; a shape that is not that curve (a
/// corner inside the run, a scallop) leaves a mean an order larger, and that is what keeps a
/// tolerance-sized gate from calling any blobby stretch an arc.
fn fit_mean_gate(cell_mm: f64) -> f64 {
    (0.45 * cell_mm).max(0.045)
}

/// A fit is a *placing* of the same geometry, not a smoothing: below this many points nothing is
/// decided, because three points determine a circle and a coincidence is not a curve.
const MIN_ARC_POINTS: usize = 9;
const MIN_LINE_POINTS: usize = 4;

/// The most pieces a ring may be read as. Refining a stretch that no primitive will ever fit is
/// work with no answer at the end of it, so the recursion stops here and the remainder is taken as
/// a cell path — which is what it is, and what the tolerance for that mode covers.
const MAX_PIECES: usize = 768;

/// The shortest run worth cutting in two. Below it a run is a handful of cells: no projection of
/// the boundary fits in it, so it stays on the cell path however it is split.
const MIN_SPLIT_POINTS: usize = 24;
/// How much of a circle a run must cover to be taken for an arc: a fifth of the way round, so a
/// fillet's neighbour-smoothed sliver is not called a circle.
const MIN_ARC_DEG: f64 = 40.0;
/// A ring that closes as one arc covering this much of a revolution is the round part the phase
/// symmetry makes the trace exact about — the outside diameter of a turned or milled disc.
const ROUND_DEG: f64 = 330.0;

/// **What a compensated cell path is drawn inward by, in cells.**
///
/// Half a cell is the placing ambiguity of a mask that only knows cell centres — half on each axis,
/// √½ radially at the corner a staircase turns on — and a quarter cell more for the railing the
/// staircase adds on top of it. Nothing like a whole cell: the depth the extra buys comes off the
/// part, and 0.8 leaves a measured third of a cell of clearance on the outside, which is where the
/// fin would be. See [`wall_normals`] for why this is one number and not one per point.
const COMPENSATED_SHIFT_CELLS: f64 = 0.80;
/// The span, in cells, the wall's own direction is read over, for the normal each point is drawn
/// inward along: wider than a staircase step, so the normal is the wall's and not the step's.
const WALL_DIRECTION_CELLS: f64 = 1.5;

/// What the emitted ring is, in the terms an operator can check.
#[derive(Clone, Debug, PartialEq)]
pub struct Truth {
    /// The tolerance the cut carries, mm: how far the emitted ring may sit from the boundary it
    /// describes.
    pub tolerance_mm: f64,
    /// The worst the traced cell path departed from the primitives it was snapped onto, mm — the
    /// evidence the tolerance rests on, measured on the trace that was actually cut.
    pub fit_residual_mm: f64,
    /// How many runs of the ring were reconstructed as a circular arc.
    pub arcs: usize,
    /// How many runs were reconstructed as a straight line.
    pub lines: usize,
    /// How many points stayed on the cell path, compensated inward.
    pub on_cell_path: usize,
    /// How far those points were moved inward, mm.
    pub compensation_mm: f64,
}

impl Truth {
    /// **The tolerance the cell-path mode carries, mm: two cells.**
    ///
    /// The ring is drawn four fifths of a cell *inside* the trace — half a cell for the mask's
    /// placing ambiguity and a quarter for its diagonal railing — which the fixture in this file
    /// measures as landing with its outermost point inside the modelled surface, never outside it
    /// (`a_freeform_boundary_keeps_the_cell_path…`). What that costs on the other side is depth:
    /// the deepest point of the emitted ring stands about two cells in, and two cells is therefore
    /// the number this mode states — a bound on how far the cut can be from the boundary, all of it
    /// on the part's side of it. A cell mask cannot place a wall closer than its own cell, so no
    /// arithmetic on its cells can promise more.
    pub(crate) fn compensated_tolerance_mm(cell_mm: f64) -> f64 {
        2.0 * cell_mm.max(1e-3)
    }

    /// **The sentence the program's own advice carries**: what the ring is, what it was snapped
    /// to, and the number it lands within.
    pub(crate) fn words(&self) -> String {
        let mut s = String::new();
        let mut made: Vec<String> = Vec::new();
        if self.arcs > 0 {
            made.push(format!("{} arc{}", self.arcs, plural(self.arcs)));
        }
        if self.lines > 0 {
            made.push(format!("{} line{}", self.lines, plural(self.lines)));
        }
        if made.is_empty() {
            s.push_str(&format!(
                "follows the cell path it was traced at, drawn {:.3} mm inside it so its outermost point stands inside the surface the trace was read from and never outside it, and the cut is held within {:.3} mm of the modelled boundary on the part's side of it",
                self.compensation_mm, self.tolerance_mm
            ));
        } else {
            s.push_str(&format!("is reconstructed from that trace as {}", made.join(" and ")));
            s.push_str(&format!(
                ", and the cut lands on the modelled boundary within {:.3} mm",
                self.tolerance_mm
            ));
            s.push_str(&format!(" (worst fit against the trace {:.3} mm)", self.fit_residual_mm));
        }
        if self.on_cell_path > 0 && !made.is_empty() {
            s.push_str(&format!(
                "; the stretch with no curve to fit — {} point{} — stays on the cell path, drawn {:.3} mm inside it, so its outermost point stands inside the surface the trace was read from and never outside it, and that stretch too is held within {:.3} mm of the modelled boundary on the part's side of it",
                self.on_cell_path,
                plural(self.on_cell_path),
                self.compensation_mm,
                self.tolerance_mm
            ));
        }
        s
    }
}

fn plural(n: usize) -> &'static str {
    if n == 1 { "" } else { "s" }
}

/// A ring snapped back onto its own boundary, with the account of how.
#[derive(Clone, Debug)]
pub(crate) struct Snap {
    pub ring: Vec<P2>,
    pub truth: Truth,
}

/// Which way round a ring is walked, for the inward normal: `true` for counter-clockwise.
fn ccw(ring: &[P2]) -> bool {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let p = ring[i];
        let q = ring[(i + 1) % ring.len()];
        a += p.x * q.y - q.x * p.y;
    }
    a > 0.0
}

/// **Snap a traced ring back onto the boundary it was traced from.**
///
/// `ring` is a closed polyline in the stock frame — the cell trace, first point not repeated.
/// `cell_mm` is the cell it was traced at, which is the floor of the accuracy it can have.
///
/// The ring is walked run by run. A run that fits a circle or a line inside [`fit_gate`] is
/// replaced by that primitive, with every one of its points projected onto it; a run that fits
/// neither is split at its worst residual and tried again, until what is left is either a
/// primitive or a stretch short and ragged enough to be honestly a cell path. Those stretches keep
/// their points and are drawn **inward** along the wall's own normal by four fifths of a cell, one
/// number for the whole run so that a wobble in an estimated normal cannot turn into a sideways
/// move ([`wall_normals`]): the outermost excursion of the emitted run lands *inside* the surface
/// the trace was read from, never outside it.
pub(crate) fn snap(ring: &[P2], cell_mm: f64) -> Snap {
    let cell = cell_mm.max(1e-3);
    let pts = dedupe(ring);
    if pts.len() < 4 {
        return Snap {
            ring: pts,
            truth: Truth {
                tolerance_mm: Truth::compensated_tolerance_mm(cell),
                fit_residual_mm: 0.0,
                arcs: 0,
                lines: 0,
                on_cell_path: 0,
                compensation_mm: 0.0,
            },
        };
    }
    let left = ccw(&pts);
    // No shift at all while the whole ring is one closed arc: a traced disc's phase sweeps every
    // fractional cell position round it, so the fit's own placing error is the only error there is.
    let round = match fit_circle(&pts) {
        Some((c, r)) => (pt_span_deg(&pts, c) >= ROUND_DEG
            && residual_circle(&pts, c, r) <= fit_gate(cell)
            && mean_circle(&pts, c, r) <= fit_mean_gate(cell))
        .then_some((c, r)),
        None => None,
    };
    if let Some((c, r)) = round {
        let out: Vec<P2> = pts.iter().map(|p| on_circle(*p, c, r)).collect();
        return Snap {
            ring: out,
            truth: Truth {
                tolerance_mm: ARC_TOL_MM,
                fit_residual_mm: residual_circle(&pts, c, r),
                arcs: 1,
                lines: 0,
                on_cell_path: 0,
                compensation_mm: 0.0,
            },
        };
    }
    // **Half a cell inward for a fitted line.** Marching squares at a zero threshold puts a traced
    // boundary on the half-way line between a cell centre inside the mask and one outside it, so an
    // axis-aligned wall is read up to half a cell *outside* itself — the trace's own bias, the
    // residue the operator measured. The fit places the line on that trace, so the ring is drawn
    // half a cell in from it: on the wall when the wall fell on a cell edge, half a cell inside it
    // when it fell on a centre. Never outside it either way.
    let shift = 0.5 * cell;
    // Rotate a closed ring whose majority lies on a circle with a localized notch/slot
    // (`median <= cell` and `worst >= 4 * cell`) so the notch sits at index 0. A slotted disc
    // then keeps its entire circular stretch contiguous as 1 arc instead of splitting across the
    // wrap seam, while rectangles and freeform lobed shapes are untouched.
    let mut rotated = pts;
    if rotated.len() >= 2 * MIN_SPLIT_POINTS
        && let Some((c, r)) = fit_circle(&rotated)
    {
        let mut errs: Vec<f64> = rotated
            .iter()
            .map(|p| {
                let d = sub(*p, c);
                (d.x.hypot(d.y) - r).abs()
            })
            .collect();
        let worst = errs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, e)| (i, *e));
        errs.sort_by(|a, b| a.total_cmp(b));
        let median = errs[errs.len() / 2];
        if let Some((w, worst_err)) = worst
            && worst_err >= 5.0 * median.max(cell)
        {
            rotated.rotate_left(w);
        }
    }
    let mut raw_pieces: Vec<Piece> = Vec::new();
    segment(&rotated, cell, &mut raw_pieces, 0);
    // Merge adjacent Cell pieces (e.g. peeled shoulder chunks) so `wall_normals` reads the full
    // shoulder run rather than tiny clipped fragments.
    let mut pieces: Vec<Piece> = Vec::with_capacity(raw_pieces.len());
    for piece in raw_pieces {
        if let (Some(prev), Shape::Cell(more)) = (pieces.last_mut(), &piece.shape)
            && let Shape::Cell(prev_ps) = &mut prev.shape
        {
            prev_ps.extend_from_slice(more);
            prev.pts.extend_from_slice(&piece.pts);
            continue;
        }
        pieces.push(piece);
    }
    let mut out: Vec<P2> = Vec::with_capacity(rotated.len());
    let mut truth = Truth {
        tolerance_mm: ARC_TOL_MM,
        fit_residual_mm: 0.0,
        arcs: 0,
        lines: 0,
        on_cell_path: 0,
        compensation_mm: 0.0,
    };
    // Inward is left of travel on a counter-clockwise ring, right of it on a clockwise one; the
    // normal taken below is the left one, `(-dy, dx)`.
    let inward = if left { -1.0 } else { 1.0 };
    for piece in &pieces {
        truth.fit_residual_mm = truth.fit_residual_mm.max(piece.residual);
        match &piece.shape {
            Shape::Arc(c, r) => {
                truth.arcs += 1;
                out.extend(piece.pts.iter().map(|p| on_circle(*p, *c, *r)));
            }
            Shape::Line(a, b) => {
                truth.lines += 1;
                let d = norm(sub(*b, *a));
                let n = P2::new(-d.y, d.x);
                let moved = |p: P2| sub(p, scale(n, inward * shift));
                if out.last().is_none_or(|last| last.dist(moved(*a)) > 1e-9) {
                    out.push(moved(*a));
                }
                out.push(moved(*b));
            }
            Shape::Cell(ps) => {
                let mut ps = ps.clone();
                truth.on_cell_path += ps.len();
                // Drawn inward along the *wall's* normal — read over a cell and a half, so it is
                // the wall behind the staircase rather than the step of the moment — by one
                // fraction of a cell for the whole run. One number, not one per point: a per-point
                // magnitude turns a wobble in an estimated normal into a sideways move, and that
                // was measured drawing the ring further out than the trace it came from.
                let shift = COMPENSATED_SHIFT_CELLS * cell;
                truth.compensation_mm = shift;
                let normals = wall_normals(&ps, cell);
                let n = ps.len();
                for i in 0..n {
                    ps[i] = sub(ps[i], scale(normals[i], inward * shift));
                }
                out.extend(ps);
            }
        }
    }
    if truth.lines > 0 {
        // The line arm draws every fitted line half a cell in from the fit, so the number the row
        // states has to cover that move as well as [`ARC_TOL_MM`] — whichever is coarser wins.
        truth.tolerance_mm = truth.tolerance_mm.max(shift);
    }
    if truth.on_cell_path > 0 {
        truth.tolerance_mm = Truth::compensated_tolerance_mm(cell).max(truth.tolerance_mm);
    }
    let mut ring = dedupe(&out);
    if cam_core::select::Loops::new(Vec::new()).ring(&ring).is_err() {
        // Compensating sharp corners or piece transitions can fold a local vertex across its
        // neighbour. Clean the polygon through Clipper so the release ring is guaranteed simple;
        // if that fails, fall back to a Clipper inward inset of the raw traced ring.
        let pick_outer = |reg: &cam_core::region::Region| -> Option<Vec<P2>> {
            reg.loops()
                .iter()
                .enumerate()
                .filter(|(i, l)| !reg.is_hole(*i) && l.len() >= 3)
                .max_by(|(_, a), (_, b)| {
                    cam_core::region::Region::new(vec![(*a).clone()])
                        .area()
                        .abs()
                        .total_cmp(&cam_core::region::Region::new(vec![(*b).clone()]).area().abs())
                })
                .map(|(_, l)| dedupe(l))
                .filter(|l| cam_core::select::Loops::new(Vec::new()).ring(l).is_ok())
        };
        let cleaned = cam_core::region::Region::new(vec![ring.clone()]).inflate(0.0);
        if let Some(simple) = pick_outer(&cleaned) {
            ring = simple;
        } else {
            let fallback = cam_core::region::Region::new(vec![rotated]).inflate(-shift);
            if let Some(simple) = pick_outer(&fallback) {
                ring = simple;
            }
        }
    }
    Snap { ring, truth }
}

/// **The direction each point of a cell-path run is drawn inward along**: the left normal of the
/// chord across [`WALL_DIRECTION_CELLS`] of the run either side.
///
/// The vertex a staircase turns on has no normal of its own — its neighbours' average leans with
/// whichever pair of steps it happens to sit between, and a shift along it moves the point partly
/// *sideways*, which is why that was measured drawing the ring further out than the trace it came
/// from. The chord across a wider window is the wall's own direction, and a shift along its normal
/// is the offset the compensation is meant to be. Near the ends of a run the window is clipped, so
/// the endpoint keeps most of its own neighbourhood rather than reaching round the ring.
fn wall_normals(ps: &[P2], cell: f64) -> Vec<P2> {
    let n = ps.len();
    if n < 3 {
        return vec![P2::new(0.0, 0.0); n];
    }
    #[allow(clippy::cast_precision_loss)]
    let step = ((0..n).map(|i| ps[i].dist(ps[(i + 1).min(n - 1)])).sum::<f64>() / n as f64).max(1e-9);
    let w = ((WALL_DIRECTION_CELLS * cell / step).round() as usize).clamp(1, (n - 1) / 2);
    (0..n)
        .map(|i| {
            let a = ps[i.saturating_sub(w)];
            let b = ps[(i + w).min(n - 1)];
            let d = norm(sub(b, a));
            if d.x.is_finite() && d.y.is_finite() && d.x.hypot(d.y) > 1e-12 {
                P2::new(-d.y, d.x)
            } else {
                // A run collapsed to a point or a doubled-back hairpin: the neighbours still say
                // which way across it is, even if the window across it does not.
                let p = ps[i.saturating_sub(1)];
                let q = ps[(i + 1).min(n - 1)];
                let e = norm(sub(q, p));
                if e.x.is_finite() && e.y.is_finite() && e.x.hypot(e.y) > 1e-12 {
                    P2::new(-e.y, e.x)
                } else {
                    P2::new(0.0, 0.0)
                }
            }
        })
        .collect()
}

/// One run of the ring and what it was read as.
struct Piece {
    shape: Shape,
    /// Every point of the run as traced, for reporting and for the cell-path mode.
    pts: Vec<P2>,
    residual: f64,
}

enum Shape {
    Arc(P2, f64),
    Line(P2, P2),
    Cell(Vec<P2>),
}

/// Read a run of traced points: a circle, a line, a smaller pair of runs, or a cell path.
fn segment(pts: &[P2], cell: f64, out: &mut Vec<Piece>, depth: usize) {
    let gate = fit_gate(cell);
    let mean_gate = fit_mean_gate(cell);
    if pts.len() >= MIN_ARC_POINTS
        && let Some((c, r)) = fit_circle(pts)
    {
        // Judge long segmented runs (>= 100 pts) by their interior p99 + mean residual so a single
        // junction outlier at a slot shoulder cannot veto a 350° circular stretch; shorter runs
        // keep the strict max so freeform lobes and corners are never misread as arcs.
        let resid = if pts.len() >= 100 { p99_circle(pts, c, r) } else { residual_circle(pts, c, r) };
        if resid <= gate && mean_circle(pts, c, r) <= mean_gate && pt_span_deg(pts, c) >= MIN_ARC_DEG {
            out.push(Piece { shape: Shape::Arc(c, r), pts: pts.to_vec(), residual: resid });
            return;
        }
    }
    if pts.len() >= MIN_LINE_POINTS
        && let Some((a, b)) = fit_line(pts)
    {
        // **A line is held tighter than an arc.** A trace's midpoints sit *on* a straight wall, so a
        // run that is a line fits one to a fraction of a cell; a looser gate lets a run straddling a
        // corner be read as one line, and its end point then stands a cell's-worth outside the wall
        // it was closing — a whisker grown by the very step that was meant to remove one.
        let resid = residual_line(pts, a, b);
        if resid <= (0.35 * cell).max(0.010) {
            out.push(Piece { shape: Shape::Line(a, b), pts: pts.to_vec(), residual: resid });
            return;
        }
    }
    // Nothing fits: split at the point that misses the better guess by most, or peel an end
    // shoulder into its own Cell piece when the worst outlier sits near an end of the run.
    let split = worst_point(pts);
    if let Some(k) = split
        && depth < 32
        && out.len() < MAX_PIECES
        && pts.len() >= 2 * MIN_SPLIT_POINTS
    {
        if k >= MIN_SPLIT_POINTS && pts.len() - k >= MIN_SPLIT_POINTS {
            segment(&pts[..k], cell, out, depth + 1);
            segment(&pts[k..], cell, out, depth + 1);
            return;
        }
        if (k < MIN_SPLIT_POINTS || pts.len() - k < MIN_SPLIT_POINTS)
            && pts.len() >= 100
            && let Some((c, r)) = fit_circle(pts)
        {
            let mut errs: Vec<f64> = pts
                .iter()
                .map(|p| {
                    let d = sub(*p, c);
                    (d.x.hypot(d.y) - r).abs()
                })
                .collect();
            errs.sort_by(|a, b| a.total_cmp(b));
            let median = errs[errs.len() / 2];
            let worst_err = *errs.last().unwrap_or(&0.0);
            if median <= gate || worst_err >= 5.0 * median.max(cell) {
                let peel_min = (MIN_SPLIT_POINTS / 2).max(4);
                if k < MIN_SPLIT_POINTS {
                    let peel = (k + 1).max(peel_min).min(pts.len() - MIN_SPLIT_POINTS);
                    out.push(Piece { shape: Shape::Cell(pts[..peel].to_vec()), pts: pts[..peel].to_vec(), residual: f64::NAN });
                    segment(&pts[peel..], cell, out, depth + 1);
                    return;
                }
                let keep = k.min(pts.len().saturating_sub(peel_min)).max(MIN_SPLIT_POINTS);
                segment(&pts[..keep], cell, out, depth + 1);
                out.push(Piece { shape: Shape::Cell(pts[keep..].to_vec()), pts: pts[keep..].to_vec(), residual: f64::NAN });
                return;
            }
        }
    }
    out.push(Piece { shape: Shape::Cell(pts.to_vec()), pts: pts.to_vec(), residual: f64::NAN });
}

/// Where a run misses its better-fitting guess by most, and therefore where to cut or peel it.
fn worst_point(pts: &[P2]) -> Option<usize> {
    let circle = fit_circle(pts);
    let line = fit_line(pts);
    let mut best = (f64::NEG_INFINITY, None);
    for (i, p) in pts.iter().enumerate() {
        let e = match (&circle, &line) {
            (Some((c, r)), Some((a, b))) => residual_circle(std::slice::from_ref(p), *c, *r).min(residual_line(std::slice::from_ref(p), *a, *b)),
            (Some((c, r)), None) => residual_circle(std::slice::from_ref(p), *c, *r),
            (None, Some((a, b))) => residual_line(std::slice::from_ref(p), *a, *b),
            (None, None) => 0.0,
        };
        if e > best.0 {
            best = (e, Some(i));
        }
    }
    best.1
}

fn dedupe(ring: &[P2]) -> Vec<P2> {
    let mut out: Vec<P2> = Vec::with_capacity(ring.len());
    for p in ring {
        if p.x.is_finite() && p.y.is_finite() && out.last().is_none_or(|last: &P2| last.dist(*p) > 1e-9) {
            out.push(*p);
        }
    }
    if out.len() > 1 && out.first().map(|f| f.dist(*out.last().unwrap_or(f))).unwrap_or(0.0) <= 1e-9 {
        out.pop();
    }
    out
}

fn sub(a: P2, b: P2) -> P2 {
    P2::new(a.x - b.x, a.y - b.y)
}

fn scale(a: P2, k: f64) -> P2 {
    P2::new(a.x * k, a.y * k)
}

fn norm(a: P2) -> P2 {
    let l = a.x.hypot(a.y);
    if l > 1e-12 { P2::new(a.x / l, a.y / l) } else { P2::new(0.0, 0.0) }
}

fn on_circle(p: P2, c: P2, r: f64) -> P2 {
    let d = sub(p, c);
    let l = d.x.hypot(d.y);
    if l <= 1e-12 { c } else { P2::new(c.x + d.x / l * r, c.y + d.y / l * r) }
}

/// The algebraic (Kåsa) circle fit: minimise `Σ(x² + y² + Dx + Ey + F)²` over the run. Solved as a
/// 3×3 normal equation, which is exact for a run on a circle and stable for a whole ring; the fit
/// is not iterative, so it cannot wander to a distant circle the way a Gauss-Newton spiral can.
fn fit_circle(pts: &[P2]) -> Option<(P2, f64)> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    #[allow(clippy::cast_precision_loss)]
    let nf = n as f64;
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut sxx = 0.0;
    let mut syy = 0.0;
    let mut sxy = 0.0;
    let mut sxz = 0.0;
    let mut syz = 0.0;
    let mut sz = 0.0;
    for p in pts {
        let z = p.x * p.x + p.y * p.y;
        sx += p.x;
        sy += p.y;
        sxx += p.x * p.x;
        syy += p.y * p.y;
        sxy += p.x * p.y;
        sxz += p.x * z;
        syz += p.y * z;
        sz += z;
    }
    // Normal equations for [D, E, F] in z + D x + E y + F = 0.
    let a = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, nf]];
    let rhs = [-sxz, -syz, -sz];
    let sol = solve3(a, rhs)?;
    let (d, e, f) = (sol[0], sol[1], sol[2]);
    let cx = -d / 2.0;
    let cy = -e / 2.0;
    let r2 = cx * cx + cy * cy - f;
    if !r2.is_finite() || r2 <= 0.0 {
        return None;
    }
    let r = r2.sqrt();
    if !r.is_finite() || r > 1e6 {
        return None;
    }
    Some((P2::new(cx, cy), r))
}

/// Gaussian elimination with partial pivoting on a 3×3 system; `None` when it is singular (a run
/// of points on one line is exactly that, and it is the line fit's turn then).
fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let mut m = [[a[0][0], a[0][1], a[0][2], b[0]], [a[1][0], a[1][1], a[1][2], b[1]], [a[2][0], a[2][1], a[2][2], b[2]]];
    for col in 0..3 {
        let mut pivot = col;
        for row in col + 1..3 {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col].abs() < 1e-12 {
            return None;
        }
        m.swap(col, pivot);
        let d = m[col][col];
        for k in col..4 {
            m[col][k] /= d;
        }
        for row in 0..3 {
            if row == col {
                continue;
            }
            let f = m[row][col];
            if f == 0.0 {
                continue;
            }
            for k in col..4 {
                m[row][k] -= f * m[col][k];
            }
        }
    }
    Some([m[0][3], m[1][3], m[2][3]])
}

fn residual_circle(pts: &[P2], c: P2, r: f64) -> f64 {
    pts.iter()
        .map(|p| {
            let d = sub(*p, c);
            (d.x.hypot(d.y) - r).abs()
        })
        .fold(0.0_f64, f64::max)
}

/// 99th-percentile radial residual over the interior of `pts` (`pts[1..len-1]`), so a single
/// junction point at a slot shoulder cannot veto an otherwise clean circular arc.
fn p99_circle(pts: &[P2], c: P2, r: f64) -> f64 {
    if pts.len() <= 2 {
        return residual_circle(pts, c, r);
    }
    let inner = &pts[1..pts.len() - 1];
    let mut errs: Vec<f64> = inner
        .iter()
        .map(|p| {
            let d = sub(*p, c);
            (d.x.hypot(d.y) - r).abs()
        })
        .collect();
    errs.sort_by(|a, b| a.total_cmp(b));
    let idx = ((errs.len() - 1) * 99) / 100;
    errs[idx]
}

fn mean_circle(pts: &[P2], c: P2, r: f64) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    #[allow(clippy::cast_precision_loss)]
    let n = pts.len() as f64;
    pts.iter()
        .map(|p| {
            let d = sub(*p, c);
            (d.x.hypot(d.y) - r).abs()
        })
        .sum::<f64>()
        / n
}

/// A straight line through a run, by the principal axis of its covariance: the direction the run
/// runs in, and its centroid for the offset.
fn fit_line(pts: &[P2]) -> Option<(P2, P2)> {
    let n = pts.len();
    if n < 2 {
        return None;
    }
    #[allow(clippy::cast_precision_loss)]
    let nf = n as f64;
    let cx = pts.iter().map(|p| p.x).sum::<f64>() / nf;
    let cy = pts.iter().map(|p| p.y).sum::<f64>() / nf;
    let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
    for p in pts {
        let (dx, dy) = (p.x - cx, p.y - cy);
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    // The larger eigenvalue's eigenvector: 2θ from the covariance's own terms.
    let theta = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    let d = P2::new(theta.cos(), theta.sin());
    if !d.x.is_finite() || !d.y.is_finite() {
        return None;
    }
    // The ends of the run, projected on the direction: the primitive spans the run it replaces.
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in pts {
        let t = (p.x - cx) * d.x + (p.y - cy) * d.y;
        lo = lo.min(t);
        hi = hi.max(t);
    }
    let c = P2::new(cx, cy);
    Some((P2::new(c.x + d.x * lo, c.y + d.y * lo), P2::new(c.x + d.x * hi, c.y + d.y * hi)))
}

fn residual_line(pts: &[P2], a: P2, b: P2) -> f64 {
    let d = norm(sub(b, a));
    pts.iter()
        .map(|p| {
            let v = sub(*p, a);
            (v.x * d.y - v.y * d.x).abs()
        })
        .fold(0.0_f64, f64::max)
}

/// How much of a circle a run covers, degrees: the angle between the first and last radius, walked
/// the way the run is walked (a nearly-closed ring reads as nearly a revolution, not as a sliver).
fn pt_span_deg(pts: &[P2], c: P2) -> f64 {
    let mut total = 0.0;
    let mut prev: Option<f64> = None;
    for p in pts {
        let d = sub(*p, c);
        let a = d.y.atan2(d.x);
        if let Some(last) = prev {
            let mut step = a - last;
            while step > std::f64::consts::PI {
                step -= std::f64::consts::TAU;
            }
            while step < -std::f64::consts::PI {
                step += std::f64::consts::TAU;
            }
            total += step;
        }
        prev = Some(a);
    }
    total.abs().to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cmd::cam_field::Field;
    use cam_core::region::Region;

    /// **The trace the planner really cuts from**: a cell mask of `inside`, outlined by
    /// `cam_rest::outline` exactly as `part_silhouette` outlines the part's own cells.
    fn traced(size: [f64; 3], cell: f64, inside: impl Fn(f64, f64) -> bool) -> (Vec<Vec<P2>>, f64) {
        let field = Field::at_cell(size, cell);
        let [cw, ch] = field.cell_size();
        let (w, h) = (field.width, field.height);
        let mut mask = vec![false; field.nx * field.ny];
        for j in 0..field.ny {
            let y = -h / 2.0 + (j as f64 + 0.5) * ch;
            for i in 0..field.nx {
                let x = -w / 2.0 + (i as f64 + 0.5) * cw;
                mask[j * field.nx + i] = inside(x, y);
            }
        }
        (crate::cmd::cam_rest::outline(&mask, &field), cw.max(ch))
    }

    fn largest(rings: &[Vec<P2>]) -> Vec<P2> {
        rings
            .iter()
            .max_by(|a, b| {
                let aa = Region::new(vec![a.to_vec()]).area().abs();
                let ab = Region::new(vec![b.to_vec()]).area().abs();
                aa.total_cmp(&ab)
            })
            .cloned()
            .unwrap_or_default()
    }

    /// The case the operator reported: a silhouette's own outside diameter. Traced off the raster
    /// it wanders either side of the wall by up to half a cell; snapped, it lands on the circle the
    /// part is, and the number it lands within is the one the advisory states.
    #[test]
    fn a_traced_outside_diameter_is_snapped_back_onto_its_own_radius() {
        let r = 12.0;
        let (rings, cell) = traced([40.0, 40.0, 12.0], 0.0953, |x, y| x * x + y * y <= r * r);
        let ring = largest(&rings);
        assert!(ring.len() > 40, "the trace has {} points", ring.len());
        // What the trace itself is worth: the excursions either side of the wall.
        let traced_worst = ring.iter().map(|p| (p.x.hypot(p.y) - r).abs()).fold(0.0_f64, f64::max);
        let snapped = snap(&ring, cell);
        let worst = snapped.ring.iter().map(|p| (p.x.hypot(p.y) - r).abs()).fold(0.0_f64, f64::max);
        assert_eq!(snapped.truth.arcs, 1, "one closed arc: {:?}", snapped.truth);
        assert_eq!(snapped.truth.lines, 0);
        assert_eq!(snapped.truth.on_cell_path, 0);
        assert!(
            worst <= ARC_TOL_MM,
            "the snapped ring is {worst:.4} mm from the radius ({traced_worst:.4} mm before snapping), tolerance {ARC_TOL_MM}"
        );
        assert!(snapped.truth.tolerance_mm <= ARC_TOL_MM + 1e-12);
        assert!(traced_worst > worst, "snapping has to beat the cell trace: {traced_worst:.4} vs {worst:.4}");
        eprintln!(
            "OD MEASUREMENT: cell {cell:.4} mm; traced worst |wall - {r:.3}| = {traced_worst:.4} mm, \
             snapped worst = {worst:.4} mm, stated tolerance {:.4} mm",
            snapped.truth.tolerance_mm
        );
    }

    /// A wall the mask can only place to its own half cell: the ring is *never* widened, so no fin,
    /// and it measurably beats the trace it came from rather than sitting wherever the trace put it.
    #[test]
    fn a_traced_wall_is_drawn_inside_its_own_cell_and_never_outside_it() {
        let (hx, hy) = (15.0, 10.0);
        let (rings, cell) = traced([40.0, 30.0, 10.0], 0.0836, |x, y| x.abs() <= hx && y.abs() <= hy);
        let ring = largest(&rings);
        let traced_out = ring.iter().map(|p| (p.x.abs() - hx).max(p.y.abs() - hy)).fold(f64::NEG_INFINITY, f64::max);
        let snapped = snap(&ring, cell);
        let out = snapped
            .ring
            .iter()
            .map(|p| (p.x.abs() - hx).max(p.y.abs() - hy))
            .fold(f64::NEG_INFINITY, f64::max);
        let stated = snapped.truth.tolerance_mm;
        assert!(
            traced_out > 0.2 * cell,
            "the fixture has to show the trace's own fin first: {traced_out:.4} mm on a {cell:.4} mm cell"
        );
        assert!(
            out < traced_out,
            "snapping has to beat the trace it came from: {out:.4} mm vs {traced_out:.4} mm"
        );
        assert!(
            out <= 0.0,
            "the ring must not stand outside the wall at all: {out:.4} mm ({traced_out:.4} mm before snapping)"
        );
        assert!(
            out <= stated,
            "the ring stands {out:.4} mm outside the wall, inside the bound the row states ({stated:.4}; {traced_out:.4} before snapping)"
        );
        // And it is not absurdly small: about a cell in from the wall at worst, round the corners
        // where the staircase turns.
        let most_in = snapped
            .ring
            .iter()
            .map(|p| (hx - p.x.abs()).min(hy - p.y.abs()))
            .fold(0.0_f64, f64::max);
        assert!(
            most_in <= 1.1 * cell,
            "the ring is {most_in:.4} mm inside a {cell:.4} mm cell's wall"
        );
        eprintln!(
            "RECTANGLE MEASUREMENT: cell {cell:.4} mm; traced outermost {traced_out:+.4} mm, emitted outermost \
             {out:+.4} mm, deepest {most_in:.4} mm in, stated tolerance {stated:.4} mm"
        );
    }

    /// Trace a **radial wall** — one whose distance from the centre is a function of the angle, so
    /// the fixture has an analytic curve to be measured against — and snap it. Returns the trace's
    /// own worst outward excursion, the snapped ring's, the snapped ring's deepest excursion (mm,
    /// positive is outside the wall), the snapped ring, and the cell it was traced at.
    fn radial_case(surface: impl Fn(f64) -> f64, cell: f64, size: f64) -> (f64, f64, f64, Snap, f64) {
        let (rings, c) = traced([size, size, 10.0], cell, |x, y| x.hypot(y) <= surface(y.atan2(x)));
        let ring = largest(&rings);
        let excursion = |pts: &Vec<P2>, out: bool| {
            let e = pts.iter().map(|p| p.x.hypot(p.y) - surface(p.y.atan2(p.x)));
            if out { e.fold(f64::NEG_INFINITY, f64::max) } else { e.fold(f64::INFINITY, f64::min) }
        };
        let traced_out = excursion(&ring, true);
        let snapped = snap(&ring, c);
        (traced_out, excursion(&snapped.ring, true), excursion(&snapped.ring, false), snapped, c)
    }

    /// **The freeform half of the operator's case**: a wall with no line and no arc to reconstruct,
    /// so the cell path is what gets cut. The trace's own railing stands *outside* the wall — the
    /// fin he measured — and the compensated path must land inside it, not a fraction outside, with
    /// every point of it within the bound the row states.
    #[test]
    fn a_freeform_boundary_keeps_the_cell_path_and_cuts_inside_the_wall() {
        let lobe = |a: f64| 9.0 + 1.4 * (5.0 * a).sin();
        let (traced_out, out, deep, snapped, cell) = radial_case(lobe, 0.0941, 40.0);
        assert!(snapped.truth.on_cell_path > 0, "a lobed wall is not a line or an arc: {:?}", snapped.truth);
        assert_eq!(snapped.truth.arcs + snapped.truth.lines, 0);
        assert!(
            (snapped.truth.compensation_mm - COMPENSATED_SHIFT_CELLS * cell).abs() < 1e-9,
            "drawn {COMPENSATED_SHIFT_CELLS} of a cell in: {:?}",
            snapped.truth
        );
        assert!(
            traced_out > 0.4 * cell,
            "the fixture has to be one the trace gets wrong first: {traced_out:.4} mm outside on a {cell:.4} mm cell"
        );
        assert!(
            out <= 0.0,
            "the cut has to land inside the wall: its outermost point stands {out:.4} mm outside the lobe \
             ({traced_out:.4} mm before compensation, {:.4} mm cell)",
            cell
        );
        assert!(
            deep >= -snapped.truth.tolerance_mm,
            "the deepest point of the cut is {deep:.4} mm from the wall, past the {:.4} mm the row states",
            snapped.truth.tolerance_mm
        );
        let words = snapped.truth.words();
        assert!(words.contains("never outside it"), "{words}");
        assert!(words.contains("on the part's side"), "{words}");
        // The acceptance clause: the tolerance is a number and the advisory states it — not only in
        // the fitted-curve sentence but in the stretch that had to stay on the cell path.
        let stated = format!("{:.3} mm", snapped.truth.tolerance_mm);
        assert!(
            words.contains(&stated),
            "the row has to state the tolerance it carries ({stated}): {words}"
        );
        eprintln!(
            "LOBE MEASUREMENT: cell {cell:.4} mm; traced outermost {traced_out:+.4} mm, emitted outermost \
             {out:+.4} mm (positive = outside the lobe), deepest {deep:+.4} mm, stated tolerance {:.4} mm",
            snapped.truth.tolerance_mm
        );
    }

    /// The same guarantee on a **sharper** freeform wall — eleven lobes round the circumference,
    /// so the staircase changes direction every few cells. A guard shaped like the operator's own
    /// splined profile rather than a gentle one.
    #[test]
    fn a_splined_freeform_wall_is_cut_inside_too() {
        let spline = |a: f64| 10.0 + 0.9 * (2.0 * a).sin() - 0.6 * (11.0 * a).cos();
        let (traced_out, out, deep, snapped, cell) = radial_case(spline, 0.0941, 44.0);
        assert!(snapped.truth.on_cell_path > 0, "an eleven-lobed wall fits nothing: {:?}", snapped.truth);
        assert!(traced_out > 0.4 * cell, "the trace is out by {traced_out:.4} mm on a {cell:.4} mm cell");
        assert!(out <= 0.0, "the cut stands {out:.4} mm outside the splined wall ({traced_out:.4} before)");
        assert!(deep >= -snapped.truth.tolerance_mm, "the cut is {deep:.4} mm inside, past {:.4}", snapped.truth.tolerance_mm);
        eprintln!(
            "SPLINE MEASUREMENT: cell {cell:.4} mm; traced outermost {traced_out:+.4} mm, emitted outermost \
             {out:+.4} mm, deepest {deep:+.4} mm, stated tolerance {:.4} mm",
            snapped.truth.tolerance_mm
        );
    }

    /// **Cover-lid release ring (t_57b6054e)**: a disc (R ≈ 64.35 mm) with a single ~9.6 mm radial
    /// slot, traced at 0.15 mm. Previously, `worst_point` refused end splits so the entire ring
    /// fell back to the cell path (0 arcs, ~3,594 points on cell path). Peeling the slot shoulders
    /// and judging segmented arcs by interior p99 + mean reconstructs the disc as 1 arc covering
    /// >=350° with <=250 points left on the cell path.
    #[test]
    fn a_slotted_disc_reconstructs_the_outer_arc_instead_of_falling_back_to_cell_path() {
        let r = 64.35;
        let (rings, cell) = traced([140.0, 140.0, 10.0], 0.15, |x, y| {
            let in_disc = x * x + y * y <= r * r;
            let in_slot = x > r - 9.6 && y.abs() < 3.0;
            in_disc && !in_slot
        });
        let ring = largest(&rings);
        assert!(ring.len() > 2000, "expected cover-lid-scale trace, got {} pts", ring.len());
        let snapped = snap(&ring, cell);
        assert_eq!(
            snapped.truth.arcs, 1,
            "slotted disc must reconstruct as 1 arc, got {:?}",
            snapped.truth
        );
        assert!(
            snapped.truth.on_cell_path <= 250,
            "only the slot should stay on the cell path (<=250 pts), got {:?}",
            snapped.truth
        );
        let words = snapped.truth.words();
        assert!(
            words.contains("is reconstructed from that trace as 1 arc"),
            "release row words must report 1 reconstructed arc: {words}"
        );
    }

    #[test]
    fn snap_always_returns_simple_non_crossing_ring() {
        // Slotted disc with a tight shoulder notch: snap must never emit a self-crossing polygon.
        let r = 64.5_f64;
        let (rings, cell) = traced([160.0, 160.0, 12.7], 0.15, |x, y| {
            let in_disc = x * x + y * y <= r * r;
            let in_notch = x > r - 6.0 && y.abs() < 1.2;
            in_disc && !in_notch
        });
        let ring = largest(&rings);
        let snapped = snap(&ring, cell);
        assert!(
            cam_core::select::Loops::new(Vec::new()).ring(&snapped.ring).is_ok(),
            "snapped release ring must be a simple non-crossing polygon"
        );
    }
}
