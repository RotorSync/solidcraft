//! Picking the part of a face an operation machines, and proving the cutter stays in it.
//!
//! A face's area is the loops its boundary chained into: the outline, and the openings inside it
//! (a pocket's mouth, a hole). An operation that clears "the face" clears all of it, which is
//! right for a facing pass and wrong for a part with two pockets on one face — nothing then lets
//! an operator cut them one at a time, or leave the rest of a large plate at its height.
//!
//! A [`Selection`] is a part of that area, named one of two ways:
//!
//! * **by loop** — the ordinals of the face's own loops ([`Loops::select`]). Selecting loop 2 of
//!   a plate with two pockets cuts the second pocket, because a hole in a face is a pocket's
//!   mouth. Whatever is nested inside a chosen loop comes with it, as a void: an island standing
//!   in the pocket is left standing, and the cutter is kept clear of it.
//! * **by polygon** — an explicit boundary ([`Loops::polygon`]), refused unless it is a simple,
//!   non-degenerate area lying on the face.
//!
//! Nothing here plans motion; the pocket, adaptive and contour planners already build every path
//! by offsetting the area they are given inwards by the cutter radius, so handing one a selection
//! is what keeps the cutter inside it. [`cutter_escape`] is how that promise is checked: it walks
//! an operation's cutting moves and reports the first one whose cutter does not fit in the area.
//!
//! Points are in the caller's 2D frame — the stock frame the planner works in — and lengths are
//! millimetres throughout.

use crate::error::{Error, Result};
use crate::geom::{Bounds, P2};
use crate::model::{Operation, Segment};
use crate::region::{point_in_polygon, probe_inside, InOut, Region};

/// The boundary loops of one face, in an order a caller can name.
///
/// The order is fixed by the face itself and not by whatever order the boundary edges happened to
/// arrive in: loop 1 is the outline (the loop that encloses the others), and the rest follow by
/// area, largest first, then by their lowest corner. That makes an ordinal — which is what a
/// command names, and what a viewport click binds — mean the same thing twice.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Loops {
    /// Boundary points, in the canonical order described above. No loop repeats its last point.
    loops: Vec<Vec<P2>>,
    /// How many of the other loops enclose each loop: even is material, odd is a void.
    depths: Vec<usize>,
    /// Enclosed area of each loop, mm² (always positive).
    areas: Vec<f64>,
}

impl Loops {
    /// Read a face's boundary loops into their canonical order.
    ///
    /// A loop with fewer than three points, or one that encloses no area, is not a boundary of
    /// anything and is dropped: it cannot be selected and it cannot be machined. Nothing else is
    /// refused here — a face that comes out of the kernel is what the kernel said it is — so this
    /// type on its own never changes whether a job can be planned.
    pub fn new(loops: Vec<Vec<P2>>) -> Self {
        let mut kept: Vec<Vec<P2>> = Vec::new();
        for loop_pts in loops {
            let mut loop_pts = loop_pts;
            if loop_pts.len() >= 2 && loop_pts.first().zip(loop_pts.last()).is_some_and(|(a, b)| a.dist(*b) <= 1e-9) {
                loop_pts.pop();
            }
            if loop_pts.len() >= 3 && crate::geom::polygon_signed_area(&loop_pts).abs() > 1e-9 {
                kept.push(loop_pts);
            }
        }
        let probes: Vec<Option<P2>> = kept.iter().map(|l| probe_inside(l)).collect();
        let mut depths: Vec<usize> = Vec::with_capacity(kept.len());
        for (i, probe) in probes.iter().enumerate() {
            let depth = match probe {
                Some(p) => kept.iter().enumerate().filter(|(j, other)| *j != i && point_in_polygon(*p, other) == InOut::Inside).count(),
                None => 0,
            };
            depths.push(depth);
        }
        let areas: Vec<f64> = kept.iter().map(|l| crate::geom::polygon_signed_area(l).abs()).collect();
        // Canonical order: shallowest first, then largest, then by position — a total order, so two
        // runs over the same face always give the same ordinals.
        let mut order: Vec<usize> = (0..kept.len()).collect();
        order.sort_by(|a, b| {
            let key = |i: usize| -> (usize, f64, f64, f64) {
                let b = kept.get(i).and_then(|l| Bounds::from_points(l));
                (
                    depths.get(i).copied().unwrap_or(0),
                    -areas.get(i).copied().unwrap_or(0.0),
                    b.map_or(0.0, |b| b.min.x),
                    b.map_or(0.0, |b| b.min.y),
                )
            };
            let (ka, kb) = (key(*a), key(*b));
            ka.0.cmp(&kb.0).then(ka.1.total_cmp(&kb.1)).then(ka.2.total_cmp(&kb.2)).then(ka.3.total_cmp(&kb.3))
        });
        let mut out = Loops { loops: Vec::with_capacity(kept.len()), depths: Vec::with_capacity(kept.len()), areas: Vec::with_capacity(kept.len()) };
        for i in order {
            let Some(l) = kept.get(i) else { continue };
            out.loops.push(l.clone());
            out.depths.push(depths.get(i).copied().unwrap_or(0));
            out.areas.push(areas.get(i).copied().unwrap_or(0.0));
        }
        out
    }

    /// How many loops the face's boundary chained into.
    pub fn len(&self) -> usize {
        self.loops.len()
    }

    pub fn is_empty(&self) -> bool {
        self.loops.is_empty()
    }

    /// Loop `index`, counting from 0 (a command's ordinal is this plus one).
    pub fn loop_at(&self, index: usize) -> Option<&[P2]> {
        self.loops.get(index).map(Vec::as_slice)
    }

    /// How many of the other loops enclose loop `index`.
    pub fn depth(&self, index: usize) -> usize {
        self.depths.get(index).copied().unwrap_or(0)
    }

    /// Whether loop `index` bounds a void of the face — the mouth of a pocket, or a hole.
    pub fn is_hole(&self, index: usize) -> bool {
        self.depth(index) % 2 == 1
    }

    /// Enclosed area of loop `index`, mm².
    pub fn area(&self, index: usize) -> f64 {
        self.areas.get(index).copied().unwrap_or(0.0)
    }

    pub fn bounds(&self, index: usize) -> Option<Bounds> {
        self.loops.get(index).and_then(|l| Bounds::from_points(l))
    }

    /// The mean of the loop's points, which for a convex loop is inside it.
    pub fn centroid(&self, index: usize) -> Option<P2> {
        let l = self.loops.get(index)?;
        if l.is_empty() {
            return None;
        }
        let (mut x, mut y) = (0.0, 0.0);
        for p in l {
            x += p.x;
            y += p.y;
        }
        #[allow(clippy::cast_precision_loss)]
        let n = l.len() as f64;
        Some(P2::new(x / n, y / n))
    }

    /// The whole face as a region: its outline, with its holes as voids.
    pub fn region(&self) -> Region {
        Region::new(self.loops.clone())
    }

    /// The face's outline as a region without its holes: what a contour profiles.
    pub fn outer(&self) -> Region {
        let material: Vec<Vec<P2>> =
            self.loops.iter().enumerate().filter(|(i, _)| self.depth(*i) == 0).map(|(_, l)| l.clone()).collect();
        Region::new(material)
    }

    /// Every loop that bounds a void of the face, in the canonical order.
    pub fn holes(&self) -> Vec<usize> {
        (0..self.loops.len()).filter(|i| self.is_hole(*i)).collect()
    }

    /// Whether loop `inner` lies inside loop `outer`.
    fn is_inside(&self, inner: usize, outer: usize) -> bool {
        if inner == outer || self.depth(inner) <= self.depth(outer) {
            return false;
        }
        match (self.loops.get(inner).and_then(|l| probe_inside(l)), self.loops.get(outer)) {
            (Some(p), Some(o)) => point_in_polygon(p, o) == InOut::Inside,
            _ => false,
        }
    }

    /// The area a choice of loops covers: the loops themselves, and everything nested inside them.
    ///
    /// `ordinals` are 0-based indices into the loop list — a command names them counting from 1,
    /// because a caller reads the ordinals [`Loops::len`] and the job's own loop list report.
    /// A loop nested inside a chosen one comes with it, as the void it is, so selecting a pocket's
    /// mouth clears the pocket and leaves an island standing in it alone.
    pub fn select(&self, ordinals: &[usize]) -> Result<Selection> {
        if ordinals.is_empty() {
            return Err(Error::geometry("a region is at least one loop of the face: `loops` is empty, so there is no area to cut"));
        }
        let mut chosen: Vec<usize> = Vec::new();
        for &i in ordinals {
            if i >= self.loops.len() {
                return Err(Error::geometry(format!(
                    "the face has {} loop(s), so there is no loop {} (loops are numbered from 1, the face's outline first)",
                    self.loops.len(),
                    i + 1
                )));
            }
            if !chosen.contains(&i) {
                chosen.push(i);
            }
        }
        chosen.sort_unstable();
        let mut included = chosen.clone();
        for i in 0..self.loops.len() {
            if !included.contains(&i) && chosen.iter().any(|c| self.is_inside(i, *c)) {
                included.push(i);
            }
        }
        included.sort_unstable();
        let area_loops: Vec<Vec<P2>> = included.iter().filter_map(|i| self.loop_at(*i).map(<[P2]>::to_vec)).collect();
        let area = Region::new(area_loops);
        if area.area() <= 1e-9 {
            return Err(Error::geometry(format!("loop(s) {} enclose no area: there is nothing to machine", joined(&chosen))));
        }
        let outer = outer_region(&area);
        let holes: Vec<usize> = included.iter().copied().filter(|i| self.is_hole(*i)).collect();
        Ok(Selection { area, outer, loops: included, holes, chosen })
    }

    /// The area inside an explicit boundary polygon, refused unless it is usable.
    ///
    /// A polygon is a *shape*, and a shape that cannot be an area is refused by name: fewer than
    /// three distinct points, no enclosed area, or a boundary that crosses itself (a figure-eight
    /// has no inside, and no offset of one has an answer). A polygon that reaches off the face —
    /// or across one of its holes — is refused too, because the cutter would be asked to cut air,
    /// or to run through an opening that is already there. The voids the polygon encloses whole
    /// come with it, so a patch of plate with a hole in the middle is cut with the hole left clear.
    pub fn polygon(&self, points: &[P2]) -> Result<Selection> {
        let poly = shaped_boundary(points)?;
        let face = self.region();
        let off = poly.difference(&face)?;
        let tol = (face.area().abs() * 1e-6).max(1e-4);
        if off.area() > tol {
            return Err(Error::geometry(format!(
                "the region polygon does not lie on the face: {:.3} mm² of it is off the face's material (outside its \
                 outline, or across one of its holes)",
                off.area()
            )));
        }
        // The voids the polygon encloses whole stay voids: the cutter is kept clear of them.
        let mut area = poly;
        let mut holes: Vec<usize> = Vec::new();
        let mut included: Vec<usize> = Vec::new();
        for i in 0..self.loops.len() {
            let Some(probe) = self.loops.get(i).and_then(|l| probe_inside(l)) else { continue };
            if !area.contains(probe) {
                continue;
            }
            included.push(i);
            if self.is_hole(i) {
                if let Some(l) = self.loop_at(i) {
                    let void = Region::new(vec![l.to_vec()]);
                    if void.area() > 0.0 {
                        area = area.difference(&void)?;
                    }
                }
                holes.push(i);
            }
        }
        included.sort_unstable();
        let outer = outer_region(&area);
        Ok(Selection { area, outer, loops: included, holes, chosen: Vec::new() })
    }

    /// **The area inside a boundary that is not part of a face**: the same shape checks as
    /// [`Loops::polygon`], without the test that the boundary lies on the face's own material.
    ///
    /// A release cut is the other animal from a pocket. A pocket names a piece of the face it
    /// machines and must lie on that face's material; a contour with `side: outside` rides its
    /// cutter *beside* its boundary, and on a part whose machined face is narrower than its body —
    /// a lid turned over onto the pad it stands on — the boundary that releases the part is the
    /// part's own **silhouette**, which the machined face does not contain at all (t_c0d77203, the
    /// E13g lid's side B: a 52 mm pad face inside a 141 mm part, and a release cut planned round
    /// the pad's loop ran 200 gouges through the body 17.40 mm deep).
    ///
    /// What is kept is what makes a boundary a boundary: finite points, three distinct corners, a
    /// simple closed curve, and an area to cut. What is dropped is only the on-face test, because
    /// off the face is exactly where this ring is.
    ///
    /// **Two callers, and both mean "the design says nothing here".** A release cut rides its
    /// cutter beside a ring outside the face, and a row clearing the column of stock standing in a
    /// hole right through the part cuts a mouth that is no loop of the machined face at all
    /// (`CamRegion::column`, t_b4be9a31). In both cases the caller has proved the ring is not part
    /// material — the release ring is the part's own silhouette, the column's mouth has no material
    /// anywhere in it — and both are refused elsewhere if that proof does not hold.
    pub fn ring(&self, points: &[P2]) -> Result<Selection> {
        let poly = shaped_boundary(points)?;
        let area = poly.clone();
        Ok(Selection { area, outer: poly, loops: Vec::new(), holes: Vec::new(), chosen: Vec::new() })
    }
}

/// **A closed boundary, checked to be a shape**: finite points, three distinct corners, no
/// self-crossing, and an area it encloses. The reading [`Loops::polygon`] and [`Loops::ring`]
/// share, so the two can differ only in whether the boundary has to lie on the face.
fn shaped_boundary(points: &[P2]) -> Result<Region> {
    let mut pts: Vec<P2> = Vec::with_capacity(points.len());
    for p in points {
        if !p.x.is_finite() || !p.y.is_finite() {
            return Err(Error::geometry("a region polygon has a point that is not a number"));
        }
        if pts.last().is_none_or(|l: &P2| l.dist(*p) > 1e-9) {
            pts.push(*p);
        }
    }
    if pts.len() >= 2 && pts.first().zip(pts.last()).is_some_and(|(a, b)| a.dist(*b) <= 1e-9) {
        pts.pop();
    }
    if pts.len() < 3 {
        return Err(Error::geometry(format!(
            "a region polygon needs at least three corners, and {} distinct one(s) enclose no area: a region is an area, \
             not a line",
            pts.len()
        )));
    }
    if let Some((i, j)) = self_intersection(&pts) {
        return Err(Error::geometry(format!(
            "the region polygon crosses itself between corner {i} and corner {j}: a region is a simple boundary, and a \
             boundary that crosses itself has no inside to cut"
        )));
    }
    let poly = Region::new(vec![pts]);
    if poly.area() <= 1e-9 {
        return Err(Error::geometry("the region polygon encloses no area: there is nothing to machine"));
    }
    Ok(poly)
}

/// A part of a face's area, ready to plan from.
#[derive(Clone, Debug)]
pub struct Selection {
    /// The area to cut, with the voids inside it as holes. Every planner offsets this inwards by
    /// the cutter radius, so a path built from it keeps the cutter inside it.
    pub area: Region,
    /// The same boundary without its holes: what a contour profiles.
    pub outer: Region,
    /// Every loop of the face the selection is made of: the ones chosen, and the ones nested
    /// inside them.
    pub loops: Vec<usize>,
    /// The loops that bound a void inside the selection — the holes a drill cuts.
    pub holes: Vec<usize>,
    /// The loops the caller chose, in canonical order (empty for a polygon).
    pub chosen: Vec<usize>,
}

impl Selection {
    /// How many loops of the face the selection is made of.
    pub fn loop_count(&self) -> usize {
        self.loops.len()
    }
}

/// A region from the loops of `area` that have no other loop of it inside them.
fn outer_region(area: &Region) -> Region {
    let material: Vec<Vec<P2>> =
        area.loops().iter().zip(area.depths()).filter(|(_, d)| **d == 0).map(|(l, _)| l.clone()).collect();
    Region::new(material)
}

/// The ordinals as a caller reads them: 1-based, comma separated.
fn joined(ordinals: &[usize]) -> String {
    ordinals.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(", ")
}

/// The first pair of non-adjacent edges of `points` that touch or cross, as their corner indices.
fn self_intersection(points: &[P2]) -> Option<(usize, usize)> {
    let n = points.len();
    if n < 4 {
        return None;
    }
    for i in 0..n {
        let a = points.get(i).copied()?;
        let b = points.get((i + 1) % n).copied()?;
        for j in (i + 1)..n {
            // Edges that share a corner are not a crossing.
            if (j + 1) % n == i || (i + 1) % n == j {
                continue;
            }
            let c = points.get(j).copied()?;
            let d = points.get((j + 1) % n).copied()?;
            if segments_intersect(a, b, c, d) {
                return Some((i, j));
            }
        }
    }
    None
}

/// Whether two segments cross, or touch at a point that is not an end of both.
///
/// A boundary that merely touches itself — a pinch — counts: the two sides of a pinch enclose
/// different areas, and no single offset of it has an answer.
fn segments_intersect(a: P2, b: P2, c: P2, d: P2) -> bool {
    const EPS: f64 = 1e-12;
    let orient = |p: P2, q: P2, r: P2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2, d3, d4) = (orient(c, d, a), orient(c, d, b), orient(a, b, c), orient(a, b, d));
    let opposite = |x: f64, y: f64| (x > EPS && y < -EPS) || (x < -EPS && y > EPS);
    if opposite(d1, d2) && opposite(d3, d4) {
        return true;
    }
    let on = |p: P2, q: P2, r: P2, o: f64| {
        o.abs() <= EPS
            && p.x >= q.x.min(r.x) - EPS
            && p.x <= q.x.max(r.x) + EPS
            && p.y >= q.y.min(r.y) - EPS
            && p.y <= q.y.max(r.y) + EPS
    };
    on(a, c, d, d1) || on(b, c, d, d2) || on(c, a, b, d3) || on(d, a, b, d4)
}

/// Where an operation's cutting motion takes the cutter out of `area`, if it does.
///
/// Only motion *in the material* is judged — a rapid between cuts lifts to the clearance height
/// and may cross anything — and the test is the cutter's own swarf: its centre has to be inside
/// the area and at least `radius` from its boundary. `tol` is the allowance for the micron the
/// offsets are simplified to, so a ring running exactly against the wall is not a leak.
///
/// This is the check a plan made from a [`Selection`] has to pass before it joins a job: the
/// planners build every path by offsetting the area inwards, and this says so with the plan in
/// hand instead of trusting them to.
pub fn cutter_escape(op: &Operation, area: &Region, radius: f64, tol: f64) -> Option<Escape> {
    if area.is_empty() {
        return None;
    }
    const HATCH: f64 = 0.25;
    let mut prev: Option<[f64; 3]> = None;
    for (i, seg) in op.segments.iter().enumerate() {
        let to = seg.to();
        if let Some(from) = prev {
            // A move in the material: either end below the stock's top.
            if from[2].min(to[2]) < -1e-6 {
                for p in samples(from, to, seg, HATCH) {
                    let clearance = area.clearance(p);
                    if !area.contains(p) || clearance + tol < radius {
                        return Some(Escape { at: p, clearance, segment: i });
                    }
                }
            }
        }
        prev = Some(to);
    }
    None
}

/// The cutter leaving the region its operation was given.
#[derive(Clone, PartialEq)]
pub struct Escape {
    /// Where the tool centre was, mm in the stock frame.
    pub at: P2,
    /// Its distance to the region's boundary there, mm.
    pub clearance: f64,
    /// Which segment of the operation it was on.
    pub segment: usize,
}

impl std::fmt::Debug for Escape {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "cutter at ({:.3}, {:.3}) mm, {:.3} mm from the region's boundary, on segment {}", self.at.x, self.at.y, self.clearance, self.segment)
    }
}

/// The points a move passes through, from `from` to `to`, at most `step` apart.
///
/// An arc is sampled along its own curve and not across its chord: a chord of an arc round an
/// island's corner runs *inside* the cutter's clearance and would read as a leak that is not one.
fn samples(from: [f64; 3], to: [f64; 3], seg: &Segment, step: f64) -> Vec<P2> {
    let step = step.max(1e-3);
    if let Segment::Arc { arc, .. } = seg {
        let centre = P2::new(arc.center[0], arc.center[1]);
        let a = P2::new(from[0], from[1]);
        let b = P2::new(to[0], to[1]);
        let radius = a.dist(centre);
        if radius > 1e-9 && (b.dist(centre) - radius).abs() <= radius * 1e-3 {
            let start = (a.y - centre.y).atan2(a.x - centre.x);
            let end = (b.y - centre.y).atan2(b.x - centre.x);
            let mut sweep = end - start;
            let two_pi = std::f64::consts::TAU;
            if arc.clockwise {
                while sweep > 0.0 {
                    sweep -= two_pi;
                }
            } else {
                while sweep < 0.0 {
                    sweep += two_pi;
                }
            }
            let arc_len = (sweep.abs() * radius).max(1e-9);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let n = ((arc_len / step).ceil() as usize).max(1);
            let mut out = Vec::with_capacity(n + 1);
            for k in 0..=n {
                #[allow(clippy::cast_precision_loss)]
                let t = k as f64 / n as f64;
                let angle = start + sweep * t;
                out.push(P2::new(centre.x + radius * angle.cos(), centre.y + radius * angle.sin()));
            }
            return out;
        }
    }
    let a = P2::new(from[0], from[1]);
    let b = P2::new(to[0], to[1]);
    let len = a.dist(b);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = ((len / step).ceil() as usize).max(1);
    let mut out = Vec::with_capacity(n + 1);
    for k in 0..=n {
        #[allow(clippy::cast_precision_loss)]
        let t = k as f64 / n as f64;
        out.push(a.lerp(b, t));
    }
    out
}