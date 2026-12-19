//! **The cut edges**: the rims the program itself leaves standing, read off the in-process stock.
//!
//! `model.edges` is the *design's* edge list — the arrises the part was drawn with. The edges a
//! deburr pass has to break are the ones the cut **creates**: the rim where a pocket meets the top
//! face, the mouth of a through hole, the top of the outline where a contour parted the part off.
//! Those exist only in the stock as the operations leave it, which is
//! [`crate::cmd::cam_field::Field`] — one height per cell over the top of the blank, holding how
//! far each cell has been cut down.
//!
//! A rim in that field is a boundary between neighbouring cells whose depths differ: a floor on
//! one side, a wall on the other. Two numbers make it useful to a chamfer op:
//!
//! * the **dihedral angle** — the angle between the upper face and the wall, measured through the
//!   material. A vertical pocket wall meeting the top face is 90°; a drafted wall or a ramp is
//!   wider, and a chamfer whose width is commanded in millimetres only lands where the cutter's
//!   flank agrees with that angle. It is measured from the **first cell into the low side**, so it
//!   is the angle at the rim itself and not the average of the wall below it.
//! * which side the **material** is on. A pocket's rim has its material outside the loop (the top
//!   face), an island's rim has it inside (the island), and the two are deburred from opposite
//!   sides of the line. [`Material`] carries it.
//!
//! A boundary is only a **crease** when one of its two sides is flat: a ramp's interior cell
//! boundaries are steps too, but the surface does not change slope there, and listing every one of
//! them would turn one bevel into a dozen parallel "edges". The plateau test in [`creases_here`]
//! is what separates the top and bottom of a bevel from the middle of it.
//!
//! A walked rim is a staircase of cell steps, and its walked length is that staircase's, not the
//! cut's: round a Ø6 hole at a quarter of a millimetre a cell it is 26 mm where the circle is
//! 18.85. Every rim is therefore **simplified** to the line it stands for ([`simplify`], Douglas–
//! Peucker at half a cell) before its length, its angle or its shape are reported, so a number
//! quoted from this list is the feature's rather than the field's resolution.
//!
//! ## What a height field cannot see
//!
//! The field holds one surface per column and nothing below the stock's bottom, so a through
//! hole's **lower** rim is not in it: both sides of that line are the bottom of the stock. The
//! upper rims — the ones a deburr reaches first — are here, and the reply says which rims it
//! cannot see rather than inventing them.

use std::collections::HashMap;

use cam_core::geom::P2;
use serde::{Deserialize, Serialize};

use crate::cmd::cam_field::Field;

/// How much lower a cell has to stand than its neighbour before the step between them is an edge,
/// mm: two hundredths, the tolerance `cam.verify` calls "on the surface" — under it a step is the
/// field's own rounding, not a wall.
pub const MIN_STEP_MM: f64 = 0.02;

/// How many loops a field may be walked for before the walk gives up: a guard against a field
/// whose boundaries do not close (they always do, but a hostile one must not spin).
const MAX_LOOPS: usize = 20_000;

/// Which side of a rim the material at its upper level is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Material {
    /// The material above the rim is **outside** the loop: a pocket, a hole, the cut round a part.
    Outside,
    /// The material above the rim is **inside** the loop: an island left standing in a pocket.
    Inside,
}

impl Material {
    pub fn as_str(self) -> &'static str {
        match self {
            Material::Outside => "outside",
            Material::Inside => "inside",
        }
    }
}

/// What kind of feature the rim bounds, as the field can tell them apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Rim {
    /// A floor inside the material: a pocket or a level, open at the top.
    Pocket,
    /// A rim whose floor is the bottom of the stock: a through hole or a parted-off outline.
    Through,
    /// Material standing inside a cleared area: an island.
    Island,
    /// A step between two cleared levels, whose upper side is a floor rather than the top face.
    Step,
}

impl Rim {
    pub fn as_str(self) -> &'static str {
        match self {
            Rim::Pocket => "pocket",
            Rim::Through => "through",
            Rim::Island => "island",
            Rim::Step => "step",
        }
    }
}

/// Certified arris spans and their actual tip depth below the crest.
/// Runtime-only. The verifier reconstructs the flank independently of the moves.
#[derive(Clone, Debug, PartialEq)]
pub struct DeburrCoverage {
    /// Closed CAD boundary and whether its interior is material.
    pub cad_parent: Option<(Vec<P2>, bool)>,
    pub spans: Vec<Vec<P2>>,
    pub depth: f64,
}

/// One edge the cut created: a closed rim, the two surfaces it joins, and what a chamfer op has to
/// know about it.
#[derive(Clone, Debug, PartialEq)]
pub struct CutEdge {
    /// A stable name (`e1`, `e2`, …), ordered by position so two runs over one field agree.
    pub id: String,
    /// The rim itself, a closed polyline in the stock frame, mm.
    pub rim: Vec<P2>,
    /// The Z of the **upper** surface the rim meets, mm in the stock frame (0 at the blank's top).
    pub above: f64,
    /// The Z of the **lower** surface (the floor the wall stands on), mm.
    pub below: f64,
    /// The angle between the upper face and the wall, measured through the material, degrees:
    /// 90 is a square corner, 135 a 45° draft, and anything past 90 is a wall a sharp chamfer
    /// cannot follow without cutting past it.
    pub dihedral_deg: f64,
    /// Which side of the rim the material at [`CutEdge::above`] is on.
    pub material: Material,
    /// Whether a cutter of the radius the caller asked about can reach the rim from above.
    pub reachable: bool,
    /// The rim's own length, mm.
    pub length: f64,
    /// What kind of feature it bounds.
    pub kind: Rim,
    /// The operation that made it, when the caller walked the sequence; `None` for a field read on
    /// its own.
    pub created_by: Option<String>,
    /// Whether [`CutEdge::rim`] is **the drawing's own line** rather than the field's reading of it.
    ///
    /// A height field places a wall to its own cell, so a rim it walks round a hole is a staircase.
    /// The planner snaps a rim onto the loop the cut was made on when one matches
    /// (`cam::plan::deburr_rims`), and sets this; a rim with no loop behind it keeps the field's
    /// own reading and says so, because a break of a few tenths placed half a cell into the
    /// material is a pass that leaves the arris standing.
    pub exact: bool,
    /// Radius of the prior cylindrical cutter that cut this rim, mm (`None` if unknown or if the
    /// rim was already traced from the cut stock height field). Used by deburr planning and
    /// verification so exact CAD rims follow the as-cut concave corner fillets instead of grooving
    /// uncut stock at sharp CAD corners.
    pub prior_cutter_radius: Option<f64>,
    /// Holding-tab bridges left by earlier contour operations on the same setup.
    pub tab_keepouts: Vec<cam_core::ops::deburr::TabKeepout>,
    /// True when the walked boundary chain closed back onto its starting lattice vertex; false
    /// for open edge chains (such as one side of a straight groove).
    pub closed: bool,
    /// Minimum local wall height `(low - high)` across every segment of this rim, mm. Unlike
    /// `above - below` (which is length-weighted), this bounds the shallowest spot on the rim so
    /// auto-deburr cannot gouge a shallow floor along a variable-depth edge.
    pub min_wall_mm: f64,
    /// Highest (shallowest) local floor Z (`-s.low`) anywhere along this rim, mm in stock frame.
    /// Checking `commanded_tip_z - clearance >= max_floor_z` prevents floor penetration even when
    /// the upper surface varies slightly across segments of the rim.
    pub max_floor_z: f64,
}

impl CutEdge {
    /// Offset paths are oriented with material on the left by cam-core.
    pub(crate) fn open_span(&self, path: &[P2]) -> Self {
        Self {
            rim: path.to_vec(),
            length: path.windows(2).map(|p| p[0].dist(p[1])).sum(),
            closed: false,
            ..self.clone()
        }
    }

    /// The rim as an open polyline (its first point repeated at the end), for a planner.
    pub fn closed_rim(&self) -> Vec<P2> {
        let mut r = self.rim.clone();
        if let (Some(a), Some(b)) = (r.first(), r.last())
            && a.dist(*b) > 1e-9
        {
            r.push(*a);
        }
        r
    }
}

/// One boundary cell-edge of the field: the lattice segment between `a` and `b`, and the two cells
/// it separates.
#[derive(Clone, Copy, Debug)]
struct Seg {
    a: (i32, i32),
    b: (i32, i32),
    /// The depth of the shallower cell (the rim's upper side), mm.
    high: f64,
    /// The depth of the deeper cell (the wall's foot), mm.
    low: f64,
    /// The cell on the low side, and the direction from the high cell to it.
    low_cell: (usize, usize),
    dir: (i32, i32),
}

/// Every crease in a field: the rims the cut has left, walked into closed loops.
///
/// `clear_mm` is the radius of the cutter the caller means to reach them with: a rim whose upper
/// face has material standing higher than it within that radius is one a tool cannot get down to
/// without cutting that material, and it is marked [`CutEdge::reachable`] `false` rather than
/// planned into a collision.
pub fn edges(field: &Field, clear_mm: f64) -> Vec<CutEdge> {
    let segs = boundary_segments(field, true);
    let mut loops = chain(&segs, field);
    // Stable names: by the top-left corner of each rim, so two runs over one field agree and an
    // operation that adds a rim at the end does not renumber the ones before it.
    loops.sort_by(|a, b| {
        let ka = a.0.first().map_or((f64::INFINITY, f64::INFINITY), |p| (p.y, p.x));
        let kb = b.0.first().map_or((f64::INFINITY, f64::INFINITY), |p| (p.y, p.x));
        ka.partial_cmp(&kb).unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut out = Vec::with_capacity(loops.len());
    let cell = field.cell_size()[0].max(1e-9);
    for (n, (rim, seg_indices, closed)) in loops.into_iter().enumerate() {
        // The walked line is a staircase of cell steps; the line it stands for is not. Simplifying
        // it first means the length, the rims the planner hands a break and the corners a bevel is
        // measured round are the cut's own line rather than the field's resolution.
        let rim = simplify(&rim, cell * 0.75);
        let Some(edge) = describe(field, rim, &seg_indices, &segs, clear_mm, n + 1, closed) else { continue };
        out.push(edge);
    }
    out
}

/// A conservative second boundary walk for automatic CAD-backed rim recovery only.
/// Every surviving segment must independently read as a sharp wall (`segment_slope >= 3.0`),
/// and every vertex in the cycle must have degree 2 (no ambiguous branches or bridged gaps).
pub(crate) fn sharp_cycles(field: &Field, clear_mm: f64) -> Vec<CutEdge> {
    let mut segs = boundary_segments(field, false);
    segs.retain(|s| segment_slope(field, s) >= 3.0);

    let mut degree = std::collections::HashMap::<(i32, i32), usize>::new();
    for s in &segs {
        *degree.entry(s.a).or_default() += 1;
        *degree.entry(s.b).or_default() += 1;
    }

    let mut out = Vec::new();
    for (rim, members, closed) in chain(&segs, field) {
        if !closed || rim.len() < 4 {
            continue;
        }
        if !members.iter().all(|&k| {
            segs.get(k).is_some_and(|s| degree.get(&s.a) == Some(&2) && degree.get(&s.b) == Some(&2))
        }) {
            continue;
        }
        let Some(mut edge) = describe(field, rim, &members, &segs, clear_mm, out.len() + 1, true) else {
            continue;
        };
        edge.id = format!("recovered-{}", out.len() + 1);
        out.push(edge);
    }
    out
}

/// The rims of a field **after each operation**, stamped with the operation that made them.
///
/// `steps` are the operations in program order, each with the field as that operation leaves it.
/// The rims reported are the ones the **last** field holds, numbered exactly as [`edges`] numbers
/// them on that field: `e1`, `e2`, … in the walk's own order.
///
/// The numbering is that field's and not the history's on purpose. A deburr is planned against the
/// stock the operations ahead of it leave, and the planner reads that stock with [`edges`] — so if
/// this function renumbered by first appearance, a rim that existed in an intermediate field and was
/// cut away later would shift every id after it, and the operator would tick `e3` on the panel only
/// for `cam.toolpath.add` to answer that the stock has `e1, e2`. The ids have to be the same string
/// in both places, and the only list both sides can compute is the final field's own.
///
/// `created_by` is what the history is for: each rim is stamped with the first step whose own field
/// already held it — held *it*, outline and both surfaces ([`same_rim`]), so a rim a later pass
/// deepened belongs to the pass that took the floor down to where it now stands.
/// That is the only way to answer "which pass made this edge" from a height field,
/// and it does not need the ids to move.
pub fn attributed(steps: &[(String, Field)], clear_mm: f64) -> Vec<CutEdge> {
    let Some((_, last)) = steps.last() else { return Vec::new() };
    let mut out = edges(last, clear_mm);
    if out.is_empty() {
        return out;
    }
    let cell = last.cell_size()[0].max(1e-6);
    // Every step's own rims, read once: a job of a dozen operations would otherwise re-walk the
    // whole field once per rim of the last one.
    let history: Vec<(String, Vec<CutEdge>)> = steps.iter().map(|(op, field)| (op.clone(), edges(field, clear_mm))).collect();
    if std::env::var_os("SC_RIM_DEBUG").is_some() {
        for (op, rims) in &history {
            eprintln!("STEP {op}: {} rims", rims.len());
            for r in rims {
                let mut bb = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                for p in &r.rim {
                    bb.0 = bb.0.min(p.x);
                    bb.1 = bb.1.max(p.x);
                    bb.2 = bb.2.min(p.y);
                    bb.3 = bb.3.max(p.y);
                }
                eprintln!("  {} {} above {:.3} below {:.3} len {:.2} pts {} bbox [{:.2},{:.2}]x[{:.2},{:.2}] tol-buffer", r.id, r.kind.as_str(), r.above, r.below, r.length, r.rim.len(), bb.0, bb.1, bb.2, bb.3);
            }
        }
    }
    for e in &mut out {
        e.created_by = history
            .iter()
            .find(|(_, rims)| rims.iter().any(|old| same_rim(old, e, cell * 2.5)))
            .map(|(op, _)| op.clone());
    }
    out
}

/// Whether two rims are the same edge seen in two fields: the nearest point of one within `tol` of
/// the nearest point of the other, and **both** of their surfaces at the same height.
///
/// The floor is half of what a rim is. A pass that deepens a rim already on the same outline — a
/// pocket fills a bore's mouth down to its own floor, then the bore takes that mouth to the bore's
/// floor — leaves the same outline standing on a deeper floor, and the arris a deburr is asked to
/// break is the one the *deeper* pass cut. Comparing only the upper surface handed the deeper rim
/// to the shallow pass: the E13g lid's Ø26.6 mouth read `pocket-boss` although its -9.0 floor is
/// `bore-1`'s alone and no earlier field ever held it.
fn same_rim(a: &CutEdge, b: &CutEdge, tol: f64) -> bool {
    if (a.above - b.above).abs() > tol || (a.below - b.below).abs() > tol {
        return false;
    }
    b.rim.iter().any(|p| a.rim.iter().any(|q| p.dist(*q) <= tol))
}

/// Every cell boundary in the field across which the surface steps down, and only where the step
/// is a crease.
fn boundary_segments(field: &Field, require_crease: bool) -> Vec<Seg> {
    let mut out = Vec::new();
    if field.nx < 2 || field.ny < 2 {
        return out;
    }
    let depth = |i: usize, j: usize| field.depth[j * field.nx + i];
    let material = |i: usize, j: usize| field.material.get(j * field.nx + i).copied().unwrap_or(1) != 0;
    // X boundaries: between (i, j) and (i + 1, j).
    for j in 0..field.ny {
        for i in 0..field.nx - 1 {
            if !material(i, j) || !material(i + 1, j) {
                continue;
            }
            let (a, b) = (depth(i, j), depth(i + 1, j));
            let step = (a - b).abs();
            if step <= MIN_STEP_MM {
                continue;
            }
            let (hi_cell, lo_cell, dir) = if a < b { ((i, j), (i + 1, j), (1, 0)) } else { ((i + 1, j), (i, j), (-1, 0)) };
            if require_crease && !creases_here(field, hi_cell, lo_cell, dir, step) {
                continue;
            }
            #[allow(clippy::cast_possible_wrap)]
            let (x, y0, y1) = ((i + 1) as i32, j as i32, (j + 1) as i32);
            out.push(Seg {
                a: (x, y0),
                b: (x, y1),
                high: a.min(b),
                low: a.max(b),
                low_cell: lo_cell,
                dir,
            });
        }
    }
    // Y boundaries: between (i, j) and (i, j + 1).
    for j in 0..field.ny - 1 {
        for i in 0..field.nx {
            if !material(i, j) || !material(i, j + 1) {
                continue;
            }
            let (a, b) = (depth(i, j), depth(i, j + 1));
            let step = (a - b).abs();
            if step <= MIN_STEP_MM {
                continue;
            }
            let (hi_cell, lo_cell, dir) = if a < b { ((i, j), (i, j + 1), (0, 1)) } else { ((i, j + 1), (i, j), (0, -1)) };
            if require_crease && !creases_here(field, hi_cell, lo_cell, dir, step) {
                continue;
            }
            #[allow(clippy::cast_possible_wrap)]
            let (y, x0, x1) = ((j + 1) as i32, i as i32, (i + 1) as i32);
            out.push(Seg {
                a: (x0, y),
                b: (x1, y),
                high: a.min(b),
                low: a.max(b),
                low_cell: lo_cell,
                dir,
            });
        }
    }
    out
}

/// Whether a step between two cells is a **crease** — the surface changes slope there — rather than
/// a cell boundary in the middle of a ramp.
///
/// One of the two sides has to be **flat for two cells**: it repeats its own depth within
/// [`MIN_STEP_MM`] going away from the boundary. A vertical wall is flat on both sides, the top of
/// a bevel is flat above and rising below, and the middle of a bevel is rising on both sides and is
/// not an edge at all. The tolerance is the field's own rounding and not a share of the step: a 45°
/// flank descends by half a cell, then a whole one, so *any* proportional tolerance calls one of
/// its terraces flat — and one rim becomes a dozen parallel lines. Two cells rather than one for
/// the same reason read the other way: the bottom of a V descends and comes back up, and its
/// shallowest cell repeats its own depth once before the surface climbs again.
fn creases_here(field: &Field, hi: (usize, usize), lo: (usize, usize), dir: (i32, i32), _step: f64) -> bool {
    let depth = |i: usize, j: usize| field.depth[j * field.nx + i];
    let at = |c: (usize, usize), d: (i32, i32), k: i32| -> Option<f64> {
        #[allow(clippy::cast_possible_wrap)]
        let (i, j) = (c.0 as i32 + d.0 * k, c.1 as i32 + d.1 * k);
        if i < 0 || j < 0 || i >= field.nx as i32 || j >= field.ny as i32 {
            return None;
        }
        #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
        Some(depth(i as usize, j as usize))
    };
    // Flat going away from the boundary: every one of the next two cells stands at this cell's own
    // depth. The field ending is not a contradiction — a rim at the stock's edge is a rim.
    let flat = |c: (usize, usize), d: (i32, i32)| -> bool {
        (1..=2).all(|k| at(c, d, k).is_none_or(|v| (v - depth(c.0, c.1)).abs() <= MIN_STEP_MM))
    };
    // The low side continues flat (a floor) … or the high side is flat going back (the face the rim
    // belongs to).
    flat(lo, dir) || flat(hi, (-dir.0, -dir.1))
}

/// Walk boundary segments into closed loops of lattice points.
///
/// Each segment joins two lattice corners; a corner normally carries exactly two segments (the
/// boundary passes through it), so the walk is a chain. Where four meet — two rims touching
/// diagonally — the walk takes whichever is unvisited, which closes both loops without merging
/// them into a figure-eight.
fn chain(segs: &[Seg], field: &Field) -> Vec<(Vec<P2>, Vec<usize>, bool)> {
    let mut at: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (k, s) in segs.iter().enumerate() {
        at.entry(s.a).or_default().push(k);
        at.entry(s.b).or_default().push(k);
    }
    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    let [cw, ch] = field.cell_size();
    let xy = |p: (i32, i32)| -> P2 {
        #[allow(clippy::cast_precision_loss)]
        P2::new(-field.width / 2.0 + f64::from(p.0) * cw, -field.height / 2.0 + f64::from(p.1) * ch)
    };
    for start in 0..segs.len() {
        if used[start] || loops.len() >= MAX_LOOPS {
            continue;
        }
        used[start] = true;
        let chain_high = segs[start].high;
        let mut points: Vec<(i32, i32)> = vec![segs[start].a, segs[start].b];
        let mut members: Vec<usize> = vec![start];
        let mut here = segs[start].b;
        let mut closed = false;
        loop {
            // At a T-junction or step/tab corner where multiple crease heights meet one vertex,
            // stay on the same upper surface (`high`) so a closed top rim is never split by a
            // lower holding-tab or step wall touching the same X/Y boundary.
            let next = at.get(&here).and_then(|list| {
                list.iter()
                    .copied()
                    .filter(|k| !used[*k])
                    .min_by(|&a, &b| {
                        let da = (segs[a].high - chain_high).abs();
                        let db = (segs[b].high - chain_high).abs();
                        let same_a = da <= MIN_STEP_MM * 2.5;
                        let same_b = db <= MIN_STEP_MM * 2.5;
                        same_b
                            .cmp(&same_a)
                            .then_with(|| da.total_cmp(&db))
                            .then_with(|| a.cmp(&b))
                    })
                    .filter(|&k| (segs[k].high - chain_high).abs() <= MIN_STEP_MM * 4.0)
            });
            let Some(k) = next else { break };
            used[k] = true;
            members.push(k);
            let s = segs[k];
            here = if s.a == here { s.b } else { s.a };
            if here == points[0] {
                closed = true;
                break;
            }
            points.push(here);
            if points.len() > segs.len() + 2 {
                break;
            }
        }
        if points.len() >= 4 {
            loops.push((points.into_iter().map(xy).collect::<Vec<P2>>(), members, closed));
        }
    }
    loops
}

/// Everything a [`CutEdge`] says about one walked loop: its two surfaces, the angle between them,
/// which side the material is on, and whether a cutter can reach it.
fn describe(field: &Field, rim: Vec<P2>, members: &[usize], segs: &[Seg], clear_mm: f64, number: usize, closed: bool) -> Option<CutEdge> {
    let [cw, ch] = field.cell_size();
    // The walked segments' own lengths, used to weight the two surfaces: a rim with a long flat
    // side and a short sloped one has the flat side's height as its height, not the mean of the
    // two. The rim's *reported* length is the simplified line's, below.
    let mut span = 0.0;
    let mut weighted_high = 0.0;
    let mut weighted_low = 0.0;
    let mut min_wall_mm = f64::INFINITY;
    let mut max_floor_z = f64::NEG_INFINITY;
    let mut longest: Option<(f64, usize)> = None;
    for k in members {
        let s = *segs.get(*k)?;
        let len = if s.dir.0 != 0 { ch } else { cw };
        span += len;
        weighted_high += s.high * len;
        weighted_low += s.low * len;
        min_wall_mm = min_wall_mm.min((s.low - s.high).max(0.0));
        max_floor_z = max_floor_z.max(-s.low);
        if longest.is_none_or(|(l, _)| len > l) {
            longest = Some((len, *k));
        }
    }
    if span <= 1e-9 {
        return None;
    }
    let high = weighted_high / span;
    let low = weighted_low / span;
    let length = closed_length(&rim);
    if length <= 1e-9 {
        return None;
    }
    let (_, k) = longest?;
    let s = segs[k];
    // **The angle at the rim, not the average of the wall.** Every segment of the rim knows the
    // step across itself, and the angle is the **median** of those: one segment cannot speak for a
    // loop (the end of a cone's groove is not the side of it), and a mean would let one steep end
    // pull a whole square wall off 90°. The slope at a segment is read from the steepest of two
    // steps — the drop from the rim's own upper cell into the first cell of the wall, and the next
    // cell down it — because one cell alone cannot see a 45° flank: a cell holds the mean of the
    // surface over its own width, so the first cell of a 45° wall stands half a cell deep and
    // reads 26.6°, while a vertical wall is steep on either reading.
    let mut slopes: Vec<f64> = members.iter().filter_map(|m| segs.get(*m)).map(|s| segment_slope(field, s)).collect();
    slopes.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let slope = slopes.get(slopes.len() / 2).copied().unwrap_or(0.0);
    let dihedral = if slope >= 3.0 { 90.0 } else { 180.0 - slope.atan().to_degrees() };
    // The rim's own direction at the longest segment, against the direction from the low cell to
    // the high one: a loop whose material is on its outside has the high side pointing away from
    // its interior.
    #[allow(clippy::cast_precision_loss)]
    let at = P2::new(
        -field.width / 2.0 + f64::from(s.a.0 + s.b.0) * 0.5 * cw,
        -field.height / 2.0 + f64::from(s.a.1 + s.b.1) * 0.5 * ch,
    );
    let material = match rim_run(&rim, at) {
        Some((a, b)) => {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let area = signed_area(&rim);
            let outward = if area >= 0.0 { (dy, -dx) } else { (-dy, dx) };
            #[allow(clippy::cast_precision_loss)]
            let up = (-f64::from(s.dir.0), -f64::from(s.dir.1));
            if outward.0 * up.0 + outward.1 * up.1 >= 0.0 { Material::Outside } else { Material::Inside }
        }
        None => Material::Outside,
    };
    let through = low >= field.stock - cw.max(ch) * 1.5;
    let kind = match (through, material) {
        (true, _) => Rim::Through,
        (false, Material::Inside) => Rim::Island,
        (false, Material::Outside) if high <= cw.max(ch) * 0.5 => Rim::Pocket,
        (false, Material::Outside) => Rim::Step,
    };
    let reachable = reachable_from_above(field, &rim, high, clear_mm);
    Some(CutEdge {
        id: format!("e{number}"),
        rim,
        above: -high,
        below: -low,
        dihedral_deg: (dihedral * 10.0).round() / 10.0,
        material,
        reachable,
        length,
        kind,
        created_by: None,
        exact: false,
        prior_cutter_radius: None,
        tab_keepouts: Vec::new(),
        closed,
        min_wall_mm: if min_wall_mm.is_finite() { min_wall_mm } else { (low - high).max(0.0) },
        max_floor_z: if max_floor_z.is_finite() { max_floor_z } else { -low },
    })
}

/// **How steep the wall is across one boundary segment**, as rise over run (a vertical wall is
/// large, a 45° flank is 1).
///
/// Three readings, and the steepest wins:
///
/// * the drop from the segment's own upper cell to the first cell of the wall, and from that cell
///   to the next one down it — the two steps the boundary itself knows about;
/// * the **gradient magnitude of the depth field at the wall's first cell**, from central
///   differences across both axes.
///
/// The third is what makes a curved or diagonal wall read its own angle. A rim in a height field
/// is a staircase of axis-aligned lattice edges, and a flank that runs at 45° across the grid is
/// crossed by each lattice edge at a glancing angle: the step *across that edge* is only
/// `tan(45°)·cos(45°) = 0.707` of the cell, which reads 35° where the wall is 45°. The gradient is
/// direction-free — it does not care which way the staircase runs — so the same flank reads 1.0
/// however the grid happens to cut it. The step readings stay because a vertical wall can have a
/// neighbour that is itself cut, where a central difference is halved and would read 63° for a
/// square corner.
fn segment_slope(field: &Field, s: &Seg) -> f64 {
    let [cw, ch] = field.cell_size();
    let across = if s.dir.0 != 0 { cw } else { ch };
    if across <= 1e-12 {
        return 0.0;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (i, j) = (s.low_cell.0 as i32 + s.dir.0, s.low_cell.1 as i32 + s.dir.1);
    let next = if i < 0 || j < 0 || i >= field.nx as i32 || j >= field.ny as i32 {
        None
    } else {
        Some(field.depth[j as usize * field.nx + i as usize])
    };
    let first = ((s.low - s.high) / across).max(0.0);
    let second = next.map_or(0.0, |d| ((d - s.low) / across).max(0.0));
    // Check whether both sides of this boundary are flat plateaus (a single-cell vertical drop
    // such as a shallow 0.3 mm pocket step), which is a true 90° vertical wall rather than a bevel.
    let hi_i = s.low_cell.0 as i32 - s.dir.0;
    let hi_j = s.low_cell.1 as i32 - s.dir.1;
    let prev_hi_i = hi_i - s.dir.0;
    let prev_hi_j = hi_j - s.dir.1;
    let prev_hi = if prev_hi_i < 0 || prev_hi_j < 0 || prev_hi_i >= field.nx as i32 || prev_hi_j >= field.ny as i32 {
        None
    } else {
        Some(field.depth[prev_hi_j as usize * field.nx + prev_hi_i as usize])
    };
    let flat_hi = prev_hi.is_none_or(|d| (d - s.high).abs() <= MIN_STEP_MM);
    let flat_lo = next.is_some_and(|d| (d - s.low).abs() <= MIN_STEP_MM);
    if flat_hi && flat_lo && (s.low - s.high) > MIN_STEP_MM {
        return f64::INFINITY;
    }
    // If a shallow bevel ledge (`first <= 2.0`) sits above a steep vertical wall (`second > first * 3.0`),
    // keep the bevel's own slope rather than letting the wall below mask the chamfer as 90°.
    let effective_second = if first > 0.15 && first <= 2.0 && second > first * 3.0 {
        0.0
    } else {
        second
    };
    let grad = if effective_second == 0.0 && second > first * 3.0 {
        first
    } else {
        wall_gradient(field, s.low_cell.0, s.low_cell.1)
    };
    first.max(effective_second).max(grad)
}

/// The steepest rise over run around one cell, from central differences over the depth field.
///
/// One-sided where the field ends. A cell on a flat floor gives zero; the first cell of a vertical
/// wall gives the full depth over a cell; the first cell of a 45° flank gives 1.0 whichever
/// direction the flank runs in, which the per-edge step cannot.
fn wall_gradient(field: &Field, i: usize, j: usize) -> f64 {
    let [cw, ch] = field.cell_size();
    if cw <= 1e-12 || ch <= 1e-12 {
        return 0.0;
    }
    let depth = |i: usize, j: usize| field.depth[j * field.nx + i];
    #[allow(clippy::cast_possible_wrap)]
    let (i, j) = (i as i32, j as i32);
    let sample = |di: i32, dj: i32| -> Option<f64> {
        let (a, b) = (i + di, j + dj);
        if a < 0 || b < 0 || a >= field.nx as i32 || b >= field.ny as i32 {
            return None;
        }
        #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
        Some(depth(a as usize, b as usize))
    };
    // Central where both neighbours exist, one-sided at the field's edge: the run is then one cell
    // rather than two, never a difference divided by a distance it does not span.
    let axis = |neg: Option<f64>, here: f64, pos: Option<f64>, cell: f64| -> f64 {
        match (neg, pos) {
            (Some(n), Some(p)) => (p - n) / (2.0 * cell),
            (None, Some(p)) => (p - here) / cell,
            (Some(n), None) => (here - n) / cell,
            (None, None) => 0.0,
        }
    };
    let here = sample(0, 0).unwrap_or(0.0);
    let gx = axis(sample(-1, 0), here, sample(1, 0), cw);
    let gy = axis(sample(0, -1), here, sample(0, 1), ch);
    (gx * gx + gy * gy).sqrt()
}

/// **The line a walked rim stands for**, with the field's own staircase taken out.
///
/// A rim read off a height field is a stair of cell steps: round a Ø6 hole at a quarter of a
/// millimetre a cell it is a hundred corners, and its walked length is 26 mm where the hole's own
/// circumference is 18.85 — the resolution, not the cut. So the walk is simplified before anything
/// is measured from it, by Douglas–Peucker with three quarters of a cell of tolerance: that is the
/// amplitude of the staircase the walk itself drew (a corner stands `h/√2` from the chord), so no
/// point of the line handed on is further out than the walk's own steps, a square corner survives
/// because it is a corner of the *walked* line and not a step in it, and a straight side collapses
/// to two points. A loop that would come back with fewer than three points (a feature narrower
/// than the tolerance — one or two cells) keeps its walked form rather than being simplified out
/// of existence.
fn simplify(rim: &[P2], tol: f64) -> Vec<P2> {
    if rim.len() < 5 || !(tol > 0.0) {
        return rim.to_vec();
    }
    // Split the closed loop at the point farthest from its first, so both halves are open lines
    // and the split point is one the walk really has.
    let a = rim[0];
    let (far, _) = rim.iter().enumerate().skip(1).fold((0usize, 0.0), |best, (i, p)| {
        let d = p.dist(a);
        if d > best.1 { (i, d) } else { best }
    });
    if far < 2 {
        return rim.to_vec();
    }
    let mut out = douglas_peucker(&rim[..=far], tol);
    let mut back: Vec<P2> = rim[far..].to_vec();
    back.push(a);
    let tail = douglas_peucker(&back, tol);
    // The far point is the first of the tail and the last of the head; the closing point is the
    // loop's own start, which a closed polyline does not repeat.
    out.pop();
    out.extend(tail);
    out.pop();
    if out.len() < 3 { rim.to_vec() } else { out }
}

/// Douglas–Peucker on an **open** polyline: the points an error of more than `tol` needs.
fn douglas_peucker(points: &[P2], tol: f64) -> Vec<P2> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut keep = vec![false; points.len()];
    keep[0] = true;
    keep[points.len() - 1] = true;
    let mut stack = vec![(0usize, points.len() - 1)];
    while let Some((i, j)) = stack.pop() {
        if j <= i + 1 {
            continue;
        }
        let (a, b) = (points[i], points[j]);
        let mut worst = (i + 1, 0.0);
        for (k, p) in points.iter().enumerate().take(j).skip(i + 1) {
            let d = point_line_distance(*p, a, b);
            if d > worst.1 {
                worst = (k, d);
            }
        }
        if worst.1 > tol {
            keep[worst.0] = true;
            stack.push((i, worst.0));
            stack.push((worst.0, j));
        }
    }
    points.iter().zip(keep).filter(|(_, k)| *k).map(|(p, _)| *p).collect()
}

/// How far `p` stands from the line through `a` and `b`, mm.
fn point_line_distance(p: P2, a: P2, b: P2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len = dx.hypot(dy);
    if len <= 1e-12 {
        return p.dist(a);
    }
    ((p.x - a.x) * dy - (p.y - a.y) * dx).abs() / len
}

/// The length of a closed polyline, mm: the last point joins the first.
fn closed_length(rim: &[P2]) -> f64 {
    let n = rim.len();
    if n < 2 {
        return 0.0;
    }
    (0..n).map(|i| rim[i].dist(rim[(i + 1) % n])).sum()
}

/// The stretch of the rim nearest `at`, as the loop walks it: the direction the rim runs there.
fn rim_run(rim: &[P2], at: P2) -> Option<(P2, P2)> {
    let n = rim.len();
    if n < 2 {
        return None;
    }
    let mut best = (0usize, f64::INFINITY);
    for i in 0..n {
        let a = rim[i];
        let b = rim[(i + 1) % n];
        let mid = P2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
        let d = mid.dist(at);
        if d < best.1 {
            best = (i, d);
        }
    }
    Some((rim[best.0], rim[(best.0 + 1) % n]))
}

/// Whether nothing stands above the rim's upper face within `clear_mm` of it: a rim under material
/// is one a cutter cannot descend to without cutting that material first.
fn reachable_from_above(field: &Field, rim: &[P2], high: f64, clear_mm: f64) -> bool {
    if rim.is_empty() {
        return false;
    }
    let [cw, ch] = field.cell_size();
    let tol = (cw.max(ch)) * 0.5;
    // Sample the rim every cell or so; a cutter's clearance is wider than that, so no run of it is
    // missed between two samples.
    let mut walked = 0.0;
    let step = clear_mm.max(cw).max(ch) * 0.5;
    let n = rim.len();
    for i in 0..n {
        let a = rim[i];
        let b = rim[(i + 1) % n];
        let len = a.dist(b);
        let mut at = walked;
        while at <= walked + len {
            let p = a.lerp(b, if len > 1e-9 { (at - walked) / len } else { 0.0 });
            if let Some(d) = highest_within(field, p, clear_mm)
                && d < high - tol
            {
                return false;
            }
            at += step;
        }
        walked += len;
    }
    true
}

/// The **highest** surface (the shallowest cut) among the cells within `radius` of `p`, mm of cut.
fn highest_within(field: &Field, p: P2, radius: f64) -> Option<f64> {
    let [cw, ch] = field.cell_size();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i0 = (((p.x - radius + field.width / 2.0) / cw).floor().max(0.0) as usize).min(field.nx.saturating_sub(1));
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i1 = (((p.x + radius + field.width / 2.0) / cw).ceil().max(0.0) as usize).min(field.nx.saturating_sub(1));
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j0 = (((p.y - radius + field.height / 2.0) / ch).floor().max(0.0) as usize).min(field.ny.saturating_sub(1));
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j1 = (((p.y + radius + field.height / 2.0) / ch).ceil().max(0.0) as usize).min(field.ny.saturating_sub(1));
    let mut highest = f64::INFINITY;
    for j in j0..=j1 {
        for i in i0..=i1 {
            let [cx, cy] = field.cell_centre(i, j);
            if (cx - p.x).hypot(cy - p.y) > radius {
                continue;
            }
            let d = field.depth[j * field.nx + i];
            if d < highest {
                highest = d;
            }
        }
    }
    highest.is_finite().then_some(highest)
}

/// The signed area of a polygon, mm²: positive when the loop runs anticlockwise.
fn signed_area(points: &[P2]) -> f64 {
    let n = points.len();
    if n < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        area += a.x * b.y - b.x * a.y;
    }
    area / 2.0
}

#[cfg(test)]
#[path = "cam_edges_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;