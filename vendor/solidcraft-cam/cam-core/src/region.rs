//! Closed regions, and the polygon offsetting that pockets and profiles are built from.
//!
//! Everything that has to be *offset* goes through Clipper2 (`Milli` scaler: input units
//! are millimetres with 1 µm resolution). Clipper's own conventions are not trusted: this
//! module normalises every region so that **outer loops run counter-clockwise and holes
//! run clockwise**, decided by nesting depth, not by whatever order the library or the DXF
//! happened to emit.
//!
//! Joins are always [`JoinType::Round`], which is not a stylistic choice: the centre line
//! of a round cutter following a corner *is* the Minkowski sum of the boundary with a disc,
//! so a round join is the only geometrically correct offset. Square joins leave the cutter
//! outside the true envelope at convex corners and inside it at concave ones.

use clipper2::{
    difference, inflate, intersect, simplify, union, EndType, FillRule, JoinType, Milli, Path,
    Paths, Point,
};

use crate::error::{Error, Result};
use crate::geom::{point_segment_distance, Bounds, Contour, P2};

/// Simplification tolerance applied after every offset, mm.
///
/// Clipper emits a dense run of points on every round join; the ones that lie within this
/// distance of the chord between their neighbours carry no information. The value is set
/// to one micron — 1 µm, the resolution of the [`Milli`] grid — rather than to a "round"
/// number like 5 µm, because every micron of simplification tolerance is a micron the
/// cutter is allowed to wander off the compensated path.
pub const OFFSET_SIMPLIFY_MM: f64 = 0.001;

/// A set of closed loops describing a 2D area: outer loops CCW, holes CW.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region {
    loops: Vec<Vec<P2>>,
    /// Nesting depth of each loop: how many other loops contain it. Even is material,
    /// odd is a void.
    depths: Vec<usize>,
    /// A point just inside each loop's own boundary. Used for nesting, because the
    /// centroid of an outline that surrounds a hole lands *in the hole* and would report
    /// the outline as nested a level too deep.
    probes: Vec<P2>,
    /// Bounding box of each loop, parallel to [`Region::loops`]: `[min_x, min_y, max_x, max_y]`.
    /// Kept because containment is asked point by point over pockets carrying hundreds of loops —
    /// `contains` and `clearance` are called from the both-sides span search thousands of times per
    /// operation, and without a box every call walks every edge of every loop (t_439a6f36).
    boxes: Vec<[f64; 4]>,
}

impl Region {
    /// Build a region from arbitrary loops, fixing orientation by nesting depth.
    ///
    /// The loops are assumed not to cross each other; where they do (two overlapping
    /// outlines from a sketch), call [`Region::resolved`] to union them first.
    pub fn new(loops: Vec<Vec<P2>>) -> Self {
        let mut region = Region {
            loops: Vec::new(),
            depths: Vec::new(),
            probes: Vec::new(),
            boxes: Vec::new(),
        };
        let (loops, depths, probes) = normalize(loops);
        region.boxes = loops.iter().map(|l| loop_box(l)).collect();
        region.loops = loops;
        region.depths = depths;
        region.probes = probes;
        region
    }

    /// Build a region from contours, discretising arcs to `tol`.
    pub fn from_contours(contours: &[Contour], tol: f64) -> Self {
        let loops: Vec<Vec<P2>> = contours
            .iter()
            .filter(|c| c.closed)
            .map(|c| c.to_polyline(tol))
            .filter(|l| l.len() >= 3)
            .collect();
        Region::new(loops)
    }

    /// Like [`Region::new`], but unions the input first so overlapping outlines become one
    /// region. This is what a sketch with two crossing rectangles needs before offsetting.
    pub fn resolved(loops: Vec<Vec<P2>>) -> Result<Self> {
        let region = Region::new(loops);
        if region.loops.len() < 2 {
            return Ok(region);
        }
        region.union(&Region::empty())
    }

    pub fn empty() -> Self {
        Region::default()
    }

    pub fn is_empty(&self) -> bool {
        self.loops.is_empty()
    }

    pub fn loops(&self) -> &[Vec<P2>] {
        &self.loops
    }

    pub fn into_loops(self) -> Vec<Vec<P2>> {
        self.loops
    }

    pub fn area(&self) -> f64 {
        self.loops
            .iter()
            .map(|l| crate::geom::polygon_signed_area(l))
            .sum()
    }

    pub fn loop_boxes(&self) -> &[[f64; 4]] {
        &self.boxes
    }

    pub fn bounds(&self) -> Option<Bounds> {
        if self.boxes.is_empty() {
            return None;
        }
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for b in &self.boxes {
            min_x = min_x.min(b[0]);
            min_y = min_y.min(b[1]);
            max_x = max_x.max(b[2]);
            max_y = max_y.max(b[3]);
        }
        if min_x.is_finite() {
            Some(Bounds { min: P2::new(min_x, min_y), max: P2::new(max_x, max_y) })
        } else {
            None
        }
    }

    /// Grow (positive) or shrink (negative) the region by `delta`.
    ///
    /// Growing a solid region by `r` is exactly the area a cutter of radius `r` sweeps
    /// when it runs around the outside; shrinking is the area its centre may occupy
    /// inside. Both are the operation every pocket and profile path is built from.
    pub fn inflate(&self, delta: f64) -> Self {
        self.inflate_impl(delta, false).unwrap_or_else(|_| Region::empty())
    }

    /// Compare every loop in order, preserving the sign of zero for exact
    /// planner cache keys.
    pub fn same_bits(&self, other: &Self) -> bool {
        let same = |(p, q): (&P2, &P2)| p.x.to_bits() == q.x.to_bits() && p.y.to_bits() == q.y.to_bits();
        self == other
            && self.loops.iter().flatten().zip(other.loops.iter().flatten()).all(same)
            && self.probes.iter().zip(&other.probes).all(same)
            && self
                .boxes
                .iter()
                .zip(&other.boxes)
                .all(|(a, b)| a.map(f64::to_bits) == b.map(f64::to_bits))
    }

    /// Repeated tool trials on the same ground. Bound both the entry count
    /// and the retained geometry per worker. Never use this for strict offsets.
    pub(crate) fn cutter_offset(&self, delta: f64) -> Self {
        thread_local! {
            static RECENT: std::cell::RefCell<Vec<(u64, Region, Region)>> = const { std::cell::RefCell::new(Vec::new()) };
        }
        let fits = |r: &Region| r.loops.len() <= 2048 && r.loops.iter().map(Vec::len).sum::<usize>() <= 65_536;
        if !fits(self) || !delta.is_finite() {
            return self.inflate(delta);
        }
        let bits = delta.to_bits();
        if let Some(hit) = RECENT.with(|entries| {
            entries
                .borrow()
                .iter()
                .rev()
                .find(|(d, src, _)| *d == bits && src.same_bits(self))
                .map(|(_, _, result)| result.clone())
        }) {
            return hit;
        }
        let result = self.inflate(delta);
        if fits(&result) && !result.is_empty() {
            RECENT.with(|entries| {
                let mut entries = entries.borrow_mut();
                if entries.len() == 4 {
                    entries.remove(0);
                }
                entries.push((bits, self.clone(), result.clone()));
            });
        }
        result
    }

    /// Fallible exact offset (R34-P1-02): propagates non-finite inputs and all Clipper2 Boolean
    /// errors instead of silently degrading via `.unwrap_or(...)`, for safety-critical callers.
    pub fn try_inflate(&self, delta: f64) -> Result<Self> {
        self.inflate_impl(delta, true)
    }

    fn inflate_impl(&self, delta: f64, strict: bool) -> Result<Self> {
        if !delta.is_finite() {
            return Err(Error::Offset("inflate: non-finite delta".into()));
        }
        if self.is_empty() {
            return Ok(Region::empty());
        }
        if delta.abs() <= 1e-12 {
            return Ok(self.clone());
        }
        // When the region contains holes (odd nesting depth), eroding or inflating outer loops
        // and holes in one ClipperOffset pass can invert an annular region once a growing hole
        // overtakes its shrinking parent outer loop (Clipper outputs a negative-area residual that
        // `Region::new` would normalize back into solid material, destroying islands).
        // Exact set-theoretic Minkowski identity per solid component `(outer, direct_holes)`:
        //   erode(Outer \ Holes, d)   = erode(Outer, d)   \ inflate(Holes, +d)
        //   inflate(Outer \ Holes, d) = inflate(Outer, d) \ erode(Holes, d)
        if self.depths.iter().any(|&d| d % 2 == 1) {
            return self.try_inflate_with_holes(delta, strict);
        }
        let delta_filter = if delta < 0.0 { -delta } else { 0.0 };
        let mut kept: Vec<Vec<P2>> = Vec::with_capacity(self.loops.len());
        let mut depths: Vec<usize> = Vec::with_capacity(self.loops.len());
        let mut dropped_unrepresentable = 0usize;
        let mut dropped_unreachable = 0usize;
        for (index, loop_) in self.loops.iter().enumerate() {
            let depth = self.depths.get(index).copied().unwrap_or(0);
            if loop_.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
                if strict {
                    return Err(Error::Offset("inflate: non-finite vertex".into()));
                }
                dropped_unrepresentable += 1;
                continue;
            }
            if delta_filter > 0.0 && depth % 2 == 0 {
                if let Some(b) = self.boxes.get(index) {
                    if b[2] - b[0] < 2.0 * delta_filter || b[3] - b[1] < 2.0 * delta_filter {
                        let encloses_another = self.boxes.iter().enumerate().any(|(other, o)| {
                            other != index
                                && o[0] >= b[0]
                                && o[1] >= b[1]
                                && o[2] <= b[2]
                                && o[3] <= b[3]
                        });
                        if !encloses_another {
                            dropped_unreachable += 1;
                            continue;
                        }
                    }
                }
            }
            kept.push(loop_.clone());
            depths.push(depth);
        }
        if dropped_unrepresentable > 0 {
            eprintln!(
                "region.inflate({delta:.3}): dropped {dropped_unrepresentable} loop(s) with a \
                 non-finite point (not representable on the 1 um grid)"
            );
        }
        if kept.is_empty() {
            return Ok(Region::empty());
        }
        if std::env::var_os("SC_CAM_TRACE_REGION").is_some() {
            eprintln!(
                "region.inflate({delta:.3}): loops {} -> {} (dropped {dropped_unreachable} too small \
                 to survive the offset)",
                self.loops.len(),
                kept.len()
            );
        }
        let out = inflate(
            to_paths(&kept),
            delta,
            JoinType::Round,
            EndType::Polygon,
            2.0,
        );
        let mut rebuilt = Region::new(from_paths(simplify(out, OFFSET_SIMPLIFY_MM, false)));
        if rebuilt.depths.len() != rebuilt.loops.len() {
            rebuilt.depths = depths;
        }
        Ok(rebuilt)
    }

    /// Component-wise exact offset for regions containing holes (odd nesting depths).
    /// R34-P0-01 & R34-P1-02: Uses exact area + bbox + non-boundary vertex/midpoint nesting
    /// (`loop_enclosed_by`) and propagates ALL Boolean errors when `strict == true`.
    fn try_inflate_with_holes(&self, delta: f64, strict: bool) -> Result<Self> {
        let abs_areas: Vec<f64> = self
            .loops
            .iter()
            .map(|l| crate::geom::polygon_signed_area(l).abs())
            .collect();
        let mut acc: Option<Region> = None;
        for (i, outer_loop) in self.loops.iter().enumerate() {
            let depth = self.depths.get(i).copied().unwrap_or(0);
            if depth % 2 != 0 {
                continue;
            }
            if outer_loop.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
                if strict {
                    return Err(Error::Offset("inflate_with_holes: non-finite outer vertex".into()));
                }
                continue;
            }
            let outer_box = self.boxes.get(i).copied().unwrap_or_else(|| loop_box(outer_loop));
            // Fast bounding-box reject for erosion: a solid loop narrower than 2*|delta| vanishes.
            if delta < 0.0 && (outer_box[2] - outer_box[0] < -2.0 * delta || outer_box[3] - outer_box[1] < -2.0 * delta) {
                continue;
            }
            let outer_reg = Region::new(vec![outer_loop.clone()]).inflate_impl(delta, strict)?;
            if outer_reg.is_empty() {
                continue;
            }
            // Direct child holes: odd loops at `depth + 1` enclosed by `outer_loop`.
            let mut holes_acc: Option<Region> = None;
            for (j, hole_loop) in self.loops.iter().enumerate() {
                let hdepth = self.depths.get(j).copied().unwrap_or(0);
                if hdepth != depth + 1 {
                    continue;
                }
                if hole_loop.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
                    if strict {
                        return Err(Error::Offset("inflate_with_holes: non-finite hole vertex".into()));
                    }
                    continue;
                }
                let hole_box = self.boxes.get(j).copied().unwrap_or_else(|| loop_box(hole_loop));
                let hole_probe = self.probes.get(j).copied().unwrap_or(P2::ORIGIN);
                if !loop_enclosed_by(
                    hole_loop,
                    hole_box,
                    abs_areas[j],
                    hole_probe,
                    outer_loop,
                    outer_box,
                    abs_areas[i],
                ) {
                    continue;
                }
                // Treat the hole as a positive solid region and offset by `-delta`:
                // eroding the parent (`delta < 0`) grows the hole (`-delta > 0`);
                // inflating the parent (`delta > 0`) shrinks the hole (`-delta < 0`).
                let hole_offset = Region::new(vec![hole_loop.clone()]).inflate_impl(-delta, strict)?;
                if hole_offset.is_empty() {
                    continue;
                }
                holes_acc = Some(match holes_acc {
                    None => hole_offset,
                    Some(prev) => {
                        if strict {
                            prev.union(&hole_offset)?
                        } else {
                            prev.union(&hole_offset).unwrap_or(prev)
                        }
                    }
                });
            }
            let component = match holes_acc {
                None => outer_reg,
                Some(holes) => {
                    if strict {
                        outer_reg.difference(&holes)?
                    } else {
                        outer_reg.difference(&holes).unwrap_or(Region::empty())
                    }
                }
            };
            if component.is_empty() {
                continue;
            }
            acc = Some(match acc {
                None => component,
                Some(prev) => {
                    if strict {
                        prev.union(&component)?
                    } else {
                        prev.union(&component).unwrap_or(prev)
                    }
                }
            });
        }
        Ok(acc.unwrap_or_else(Region::empty))
    }

    /// Shrink by `delta` (positive means inward offset).
    pub fn erode(&self, delta: f64) -> Self {
        self.inflate(-delta)
    }

    /// Intersection of two regions.
    pub fn intersection(&self, other: &Region) -> Result<Self> {
        if self.is_empty() || other.is_empty() {
            return Ok(Region::empty());
        }
        let out = intersect(
            to_paths(&self.loops),
            to_paths(&other.loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("intersection: {e:?}")))?;
        Ok(Region::new(from_paths(simplify(out, OFFSET_SIMPLIFY_MM, false))))
    }

    /// Erase another region from this one.
    pub fn difference(&self, other: &Region) -> Result<Self> {
        if self.is_empty() {
            return Ok(Region::empty());
        }
        if other.is_empty() {
            return Ok(self.clone());
        }
        let out = difference(
            to_paths(&self.loops),
            to_paths(&other.loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("difference: {e:?}")))?;
        Ok(Region::new(from_paths(simplify(out, OFFSET_SIMPLIFY_MM, false))))
    }

    /// Subtract ALL `clips` in a SINGLE Clipper2 `NonZero` difference pass with ZERO
    /// post-boolean `simplify(..., OFFSET_SIMPLIFY_MM)` distortion (R33-P0-01).
    /// Because every `Region` has normalized winding `+1` inside and `0` outside, summing all
    /// clip paths in one `FillRule::NonZero` call computes the exact union `⋃ clips` while
    /// bounding total quantization error strictly to a single micron-grid conversion (`<= √2 µm`),
    /// independent of the number of clips!
    /// Exact Clipper2 `NonZero` intersection with ZERO post-boolean `OFFSET_SIMPLIFY_MM` simplification.
    pub fn intersection_unsimplified(&self, other: &Region) -> Result<Self> {
        if self.is_empty() || other.is_empty() {
            return Ok(Region::empty());
        }
        let out = intersect(
            to_paths(&self.loops),
            to_paths(&other.loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("intersection_unsimplified: {e:?}")))?;
        Ok(Region::new(from_paths(out)))
    }

    /// Exact Clipper2 `NonZero` difference with ZERO post-boolean `OFFSET_SIMPLIFY_MM` simplification.
    pub fn difference_unsimplified(&self, other: &Region) -> Result<Self> {
        if self.is_empty() {
            return Ok(Region::empty());
        }
        if other.is_empty() {
            return Ok(self.clone());
        }
        let out = difference(
            to_paths(&self.loops),
            to_paths(&other.loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("difference_unsimplified: {e:?}")))?;
        Ok(Region::new(from_paths(out)))
    }

    /// Exact Clipper2 `NonZero` union with ZERO post-boolean `OFFSET_SIMPLIFY_MM` simplification.
    pub fn union_unsimplified(&self, other: &Region) -> Result<Self> {
        if self.is_empty() {
            return Ok(other.clone());
        }
        if other.is_empty() {
            return Ok(self.clone());
        }
        let out = union(
            to_paths(&self.loops),
            to_paths(&other.loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("union_unsimplified: {e:?}")))?;
        Ok(Region::new(from_paths(out)))
    }

    pub fn difference_many_unsimplified(&self, clips: &[Region]) -> Result<Self> {
        if self.is_empty() {
            return Ok(Region::empty());
        }
        let mut all_clip_loops: Vec<Vec<P2>> = Vec::new();
        for c in clips {
            if !c.is_empty() {
                all_clip_loops.extend(c.loops.iter().cloned());
            }
        }
        if all_clip_loops.is_empty() {
            return Ok(self.clone());
        }
        let out = difference(
            to_paths(&self.loops),
            to_paths(&all_clip_loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("difference_many_unsimplified: {e:?}")))?;
        Ok(Region::new(from_paths(out)))
    }

    pub fn union(&self, other: &Region) -> Result<Self> {
        if self.is_empty() && other.is_empty() {
            return Ok(Region::empty());
        }
        let out = union(
            to_paths(&self.loops),
            to_paths(&other.loops),
            FillRule::NonZero,
        )
        .map_err(|e| Error::Offset(format!("union: {e:?}")))?;
        Ok(Region::new(from_paths(simplify(out, OFFSET_SIMPLIFY_MM, false))))
    }

    /// Nesting depth of every loop, parallel to [`Region::loops`].
    pub fn depths(&self) -> &[usize] {
        &self.depths
    }

    /// A point just inside loop `index`, safe to test against other loops.
    pub fn probe(&self, index: usize) -> Option<P2> {
        self.probes.get(index).copied()
    }

    /// Whether loop `index` bounds a void rather than material.
    pub fn is_hole(&self, index: usize) -> bool {
        self.depths.get(index).is_some_and(|d| d % 2 == 1)
    }

    /// Loops that bound the material (CCW, depth even) versus loops that bound voids.
    pub fn is_hole_area(&self, index: usize) -> bool {
        self.loops
            .get(index)
            .is_some_and(|l| crate::geom::polygon_signed_area(l) < 0.0)
    }

    /// Point-in-region by the even-odd rule over the normalised loops. Points on a loop
    /// count as outside: a path that grazes a boundary is a path worth not taking.
    pub fn contains(&self, p: P2) -> bool {
        let mut inside = false;
        for (index, l) in self.loops.iter().enumerate() {
            // Every loop whose box the point is outside can still change the answer by one flip, so
            // it cannot simply be skipped in a parity test — a hole outside the point is not the
            // same as no box at all. What the box buys is the cheap reject on the inner edge walk:
            // ray casting a loop that cannot contain the point is pure waste.
            if let Some(b) = self.boxes.get(index) {
                if p.x < b[0] || p.y < b[1] || p.x > b[2] || p.y > b[3] {
                    continue;
                }
            }
            if point_in_polygon(p, l) == InOut::Inside {
                inside = !inside;
            }
        }
        inside
    }

    /// Distance from `p` to the nearest boundary loop (0 when `p` is on a boundary).
    pub fn clearance(&self, p: P2) -> f64 {
        let mut best = f64::INFINITY;
        for (index, l) in self.loops.iter().enumerate() {
            // A loop whose box is already farther away than the best edge found cannot hold a
            // closer one, so its edges never need walking.
            if let Some(b) = self.boxes.get(index) {
                let dx = (b[0] - p.x).max(0.0).max(p.x - b[2]);
                let dy = (b[1] - p.y).max(0.0).max(p.y - b[3]);
                if dx.hypot(dy) >= best {
                    continue;
                }
            }
            for i in 0..l.len() {
                let a = l.get(i).copied().unwrap_or(P2::ORIGIN);
                let b = l.get((i + 1) % l.len()).copied().unwrap_or(P2::ORIGIN);
                best = best.min(point_segment_distance(p, a, b));
            }
        }
        best
    }

    /// True when every point of the segment `a`-`b`, sampled every `step`, is inside.
    ///
    /// This is the test a planner uses to decide whether it may keep the tool down while
    /// repositioning: inside the region the cutter has already cleared, a move at depth
    /// crosses air; outside it, it would cross material.
    pub fn segment_inside(&self, a: P2, b: P2, _step: f64) -> bool {
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let len2 = dx * dx + dy * dy;
        if len2 <= 1e-18 {
            return self.contains(a);
        }
        if !self.contains(a) || !self.contains(b) {
            return false;
        }
        // Exact O(|∂self|) boundary-intersection partition: collect all parameters t ∈ (0, 1)
        // where segment (a, b) intersects or grazes any edge of `self`, then test each sub-interval
        // midpoint with `self.contains` (100x-1000x faster than marching AND cannot jump thin walls!).
        let sx0 = a.x.min(b.x) - 1e-8;
        let sx1 = a.x.max(b.x) + 1e-8;
        let sy0 = a.y.min(b.y) - 1e-8;
        let sy1 = a.y.max(b.y) + 1e-8;
        let mut ts: Vec<f64> = Vec::with_capacity(8);
        ts.push(0.0);
        ts.push(1.0);
        for lp in &self.loops {
            let m = lp.len();
            if m < 2 {
                continue;
            }
            for j in 0..m {
                let p = lp[j];
                let q = lp[(j + 1) % m];
                if p.x.max(q.x) < sx0
                    || p.x.min(q.x) > sx1
                    || p.y.max(q.y) < sy0
                    || p.y.min(q.y) > sy1
                {
                    continue;
                }
                let ex = q.x - p.x;
                let ey = q.y - p.y;
                let denom = dx * ey - dy * ex;
                if denom.abs() > 1e-12 {
                    let rx = p.x - a.x;
                    let ry = p.y - a.y;
                    let t = (rx * ey - ry * ex) / denom;
                    let u = (rx * dy - ry * dx) / denom;
                    if t > 1e-9 && t < 1.0 - 1e-9 && (-1e-7..=1.0 + 1e-7).contains(&u) {
                        ts.push(t);
                    }
                } else {
                    let tp = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
                    let tq = ((q.x - a.x) * dx + (q.y - a.y) * dy) / len2;
                    if tp > 1e-9 && tp < 1.0 - 1e-9 {
                        ts.push(tp);
                    }
                    if tq > 1e-9 && tq < 1.0 - 1e-9 {
                        ts.push(tq);
                    }
                }
            }
        }
        ts.sort_by(|x, y| x.total_cmp(y));
        ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-9);
        for w in ts.windows(2) {
            if w[1] - w[0] <= 1e-9 {
                continue;
            }
            if !self.contains(a.lerp(b, 0.5 * (w[0] + w[1]))) {
                return false;
            }
        }
        true
    }

    /// The point furthest from any boundary, and its clearance.
    ///
    /// Found by eroding until nothing is left and scoring the surviving candidates with
    /// the exact clearance: this is where a helical entry can run with the largest safe
    /// radius, and it is also a sane place to start a pocket.
    pub fn max_inscribed_point(&self) -> Option<(P2, f64)> {
        if self.is_empty() {
            return None;
        }
        let diag = self.bounds().map_or(0.0, |b| b.width().hypot(b.height()));
        let mut candidates: Vec<P2> = Vec::new();
        let short = self.bounds().map_or(diag, |b| b.width().min(b.height()));
        let max_d = diag * 0.5;
        let base_step = (short / 4.0).max(0.002).min(0.25_f64.max(diag / 400.0));
        let t_erode = std::time::Instant::now();

        // Exact O(log N) exponential bracketing + binary search on `self.inflate(-d)` from scratch:
        // every erosion is from the original region (zero accumulated rounding drift) while cutting
        // dense circular/annular ring offset counts by 20x-50x compared to a linear walk!
        let mut lo = 0.0_f64;
        let mut hi = base_step.min(max_d);
        let mut best_erode: Option<Region> = None;

        // First shrink `hi` if the initial step already erased a thin annular band.
        let mut probe = hi;
        let mut found_nonzero = false;
        while probe > 0.002 {
            let e = self.inflate(-probe);
            if !e.is_empty() {
                lo = probe;
                best_erode = Some(e);
                found_nonzero = true;
                break;
            }
            hi = probe;
            probe = (probe * 0.5).max(0.002);
        }
        if !found_nonzero && probe > 0.0 {
            let e = self.inflate(-probe);
            if !e.is_empty() {
                lo = probe;
                best_erode = Some(e);
                found_nonzero = true;
            } else {
                hi = probe;
            }
        }

        // If `lo > 0` and we never saw an empty upper bound yet, double upward to bracket `d_max`.
        if found_nonzero && hi <= lo {
            let mut next = (lo * 2.0).min(max_d);
            while next > lo {
                let e = self.inflate(-next);
                if !e.is_empty() {
                    lo = next;
                    best_erode = Some(e);
                    if next >= max_d {
                        hi = max_d;
                        break;
                    }
                    next = (next * 2.0).min(max_d);
                } else {
                    hi = next;
                    break;
                }
            }
        }

        // Refine `[lo, hi]` to within `tol` so `best_erode` sits tight around the maximum inscribed radius.
        let tol = (lo * 0.02).clamp(0.001, base_step * 0.5);
        for _ in 0..28 {
            if hi - lo <= tol {
                break;
            }
            let mid = 0.5 * (lo + hi);
            let e = self.inflate(-mid);
            if !e.is_empty() {
                lo = mid;
                best_erode = Some(e);
            } else {
                hi = mid;
            }
        }

        // Collect candidates from the deepest surviving erosion (all vertices + loop centroids),
        // falling back to `self` centroids if the region is thinner than 0.002 mm.
        if let Some(ref erode) = best_erode {
            for l in erode.loops() {
                let stride = (l.len() / 64).max(1);
                for (i, p) in l.iter().enumerate() {
                    if i % stride == 0 {
                        candidates.push(*p);
                    }
                }
                candidates.push(crate::geom::polygon_centroid(l));
            }
        } else {
            for l in self.loops() {
                candidates.push(crate::geom::polygon_centroid(l));
                for (i, p) in l.iter().enumerate() {
                    if i % 2 == 0 {
                        candidates.push(*p);
                    }
                }
            }
        }
        let erode_ms = t_erode.elapsed().as_secs_f64() * 1000.0;
        let t_score = std::time::Instant::now();
        let n_cand = candidates.len();
        // **The old reading, behind the same A/B switch as the rasters.** Scoring every candidate
        // against the whole region (`contains` + `clearance`, each walking every vertex of every
        // loop) is what this function used to do; `SC_CAM_LEVEL_BRUTE=1` still does, so a plan that
        // moved with the pruned reading above can be attributed to it on the tree itself.
        if std::env::var_os("SC_CAM_INS_BRUTE").is_some() {
            return candidates
                .into_iter()
                .filter(|p| self.contains(*p))
                .map(|p| (p, self.clearance(p)))
                .fold(None, |best: Option<(P2, f64)>, cand| match best {
                    Some(b) if b.1 >= cand.1 => Some(b),
                    _ => Some(cand),
                });
        }
        // **Only the loops that can matter are walked, per candidate.** The fold this replaces
        // asked `contains` and `clearance` of the whole region for every candidate, and both walk
        // every vertex of every loop: on a level clear of nine hundred rings that is the widest-place
        // read spending minutes on arithmetic no result depends on. A loop whose bounding box misses
        // the candidate cannot contain it, and a loop whose box is farther away than the best
        // clearance found so far cannot lower it — so the same maximum is found from the same
        // candidates at a cost that follows the region's area and its rings, not their vertex total.
        let boxes: Vec<Option<Bounds>> = self.loops.iter().map(|l| Bounds::from_points(l)).collect();
        // Lower bound on the distance from `p` to any edge of a loop inside `b`.
        fn box_distance(b: Bounds, p: P2) -> f64 {
            let dx = (b.min.x - p.x).max(p.x - b.max.x).max(0.0);
            let dy = (b.min.y - p.y).max(p.y - b.max.y).max(0.0);
            dx.hypot(dy)
        }
        let mut best: Option<(P2, f64)> = None;
        for p in candidates {
            let mut inside = false;
            for (l, b) in self.loops.iter().zip(&boxes) {
                let Some(b) = b else { continue };
                if b.contains(p) && point_in_polygon(p, l) == InOut::Inside {
                    inside = !inside;
                }
            }
            if !inside {
                continue;
            }
            // The clearance of this candidate is read exactly, over the loops whose boxes can still
            // lower it: a loop whose box is farther than the closest edge already found cannot lower
            // that minimum, and the box is a lower bound on every point of the loop. The reading is
            // seeded from infinity, not from the best figure so far — seeding it would let a skipped
            // loop hide the very edge that decides the candidate, and report a wider circle than the
            // region holds. Once the exact figure is read, a candidate that cannot beat the best is
            // dropped, which is where the saving on a ring-heavy level comes from.
            let mut clear = f64::INFINITY;
            for (l, b) in self.loops.iter().zip(&boxes) {
                let Some(b) = b else { continue };
                if box_distance(*b, p) >= clear {
                    continue;
                }
                for i in 0..l.len() {
                    let a = l[i];
                    let c = l[(i + 1) % l.len()];
                    clear = clear.min(point_segment_distance(p, a, c));
                    if clear <= 0.0 {
                        break;
                    }
                }
                if clear <= 0.0 {
                    break;
                }
            }
            if let Some(b) = best {
                if clear <= b.1 {
                    continue;
                }
            }
            best = Some((p, clear));
        }
        if std::env::var_os("SC_CAM_INS_DEBUG").is_some() {
            eprintln!(
                "max-inscribed: {} rings, erosion loop {erode_ms:.0} ms, {n_cand} candidate(s) scored in {:.0} ms",
                self.loops.len(),
                t_score.elapsed().as_secs_f64() * 1000.0
            );
        }
        best
    }

    /// Region with all loops simplified to `tol`.
    pub fn simplified(&self, tol: f64) -> Self {
        if self.is_empty() {
            return Region::empty();
        }
        let out = simplify(to_paths(&self.loops), tol, false);
        Region::new(from_paths(out))
    }

    /// Rectangle helper, CCW.
    pub fn rect(b: Bounds) -> Self {
        Region::new(vec![b.rect_points()])
    }

    /// Loops ordered by nearest-neighbour from `from`, as indices into [`Region::loops`].
    pub fn loop_order_from(&self, from: Option<P2>) -> Vec<usize> {
        let starts: Vec<P2> = self
            .loops
            .iter()
            .map(|l| l.first().copied().unwrap_or(P2::ORIGIN))
            .collect();
        crate::order::nearest_neighbour_order(from, &starts)
    }

    /// Total length of all loops.
    pub fn total_length(&self) -> f64 {
        self.loops
            .iter()
            .map(|l| {
                let mut acc = 0.0;
                for i in 0..l.len() {
                    let a = l.get(i).copied().unwrap_or(P2::ORIGIN);
                    let b = l.get((i + 1) % l.len()).copied().unwrap_or(P2::ORIGIN);
                    acc += a.dist(b);
                }
                acc
            })
            .sum()
    }

    /// Discretise to tol and return as contours (one per loop).
    pub fn to_contours(&self) -> Vec<Contour> {
        self.loops.iter().map(|l| Contour::from_points(l)).collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InOut {
    Inside,
    Outside,
    Boundary,
}

/// Winding-number point-in-polygon with an explicit boundary result.
pub fn point_in_polygon(p: P2, poly: &[P2]) -> InOut {
    if poly.len() < 3 {
        return InOut::Outside;
    }
    let mut inside = false;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        if (p.y < a.y - 1e-8 && p.y < b.y - 1e-8) || (p.y > a.y + 1e-8 && p.y > b.y + 1e-8) {
            continue;
        }
        if p.x >= a.x.min(b.x) - 1e-8
            && p.x <= a.x.max(b.x) + 1e-8
            && p.y >= a.y.min(b.y) - 1e-8
            && p.y <= a.y.max(b.y) + 1e-8
            && point_segment_distance(p, a, b) <= 1e-9
        {
            return InOut::Boundary;
        }
        let crosses = (a.y > p.y) != (b.y > p.y);
        if crosses {
            let x_at_y = a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x);
            if x_at_y > p.x {
                inside = !inside;
            }
        }
    }
    if inside {
        InOut::Inside
    } else {
        InOut::Outside
    }
}

/// Axis-aligned box of one loop as `[min_x, min_y, max_x, max_y]`; empty loops get a box they can
/// never satisfy, so nothing is skipped that should have been tested.
fn loop_box(loop_: &[P2]) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in loop_ {
        if !p.x.is_finite() || !p.y.is_finite() {
            continue;
        }
        b[0] = b[0].min(p.x);
        b[1] = b[1].min(p.y);
        b[2] = b[2].max(p.x);
        b[3] = b[3].max(p.y);
    }
    b
}

/// R34-P0-01: Exact nesting test (`inner` strictly enclosed by `outer`) for non-intersecting
/// polygon loops at ANY wall thickness (including thin micron-scale annuli where an inward
/// `probe_inside` offset of `0.01 mm` would overshoot the wall and land inside a nested hole!).
fn loop_enclosed_by(
    inner: &[P2],
    inner_box: [f64; 4],
    inner_abs_area: f64,
    inner_probe: P2,
    outer: &[P2],
    outer_box: [f64; 4],
    outer_abs_area: f64,
) -> bool {
    if outer_abs_area <= inner_abs_area + 1e-12 {
        return false;
    }
    if outer_box[0] > inner_box[0] + 1e-9
        || outer_box[1] > inner_box[1] + 1e-9
        || outer_box[2] < inner_box[2] - 1e-9
        || outer_box[3] < inner_box[3] - 1e-9
    {
        return false;
    }
    for &p in inner {
        match point_in_polygon(p, outer) {
            InOut::Inside => return true,
            InOut::Outside => return false,
            InOut::Boundary => {}
        }
    }
    let n = inner.len();
    for k in 0..n {
        let mid = inner[k].lerp(inner[(k + 1) % n], 0.5);
        match point_in_polygon(mid, outer) {
            InOut::Inside => return true,
            InOut::Outside => return false,
            InOut::Boundary => {}
        }
    }
    point_in_polygon(inner_probe, outer) == InOut::Inside
}

/// Fix loop orientation: depth even (0, 2, ...) becomes CCW, odd becomes CW.
fn normalize(loops: Vec<Vec<P2>>) -> (Vec<Vec<P2>>, Vec<usize>, Vec<P2>) {
    let mut kept: Vec<Vec<P2>> = loops
        .into_iter()
        .filter(|l| l.len() >= 3 && crate::geom::polygon_signed_area(l).abs() > 1e-9)
        .collect();

    let boxes: Vec<[f64; 4]> = kept.iter().map(|l| loop_box(l)).collect();
    let abs_areas: Vec<f64> = kept
        .iter()
        .map(|l| crate::geom::polygon_signed_area(l).abs())
        .collect();
    let probes: Vec<P2> = kept
        .iter()
        .map(|l| probe_inside(l).unwrap_or(P2::ORIGIN))
        .collect();

    let depths: Vec<usize> = (0..kept.len())
        .map(|i| {
            (0..kept.len())
                .filter(|&j| j != i)
                .filter(|&j| {
                    loop_enclosed_by(
                        &kept[i],
                        boxes[i],
                        abs_areas[i],
                        probes[i],
                        &kept[j],
                        boxes[j],
                        abs_areas[j],
                    )
                })
                .count()
        })
        .collect();

    for (i, loop_pts) in kept.iter_mut().enumerate() {
        let depth = depths.get(i).copied().unwrap_or(0);
        let ccw = crate::geom::polygon_signed_area(loop_pts) > 0.0;
        let want_ccw = depth % 2 == 0;
        if ccw != want_ccw {
            loop_pts.reverse();
        }
    }
    (kept, depths, probes)
}

/// A point inside `poly`, taken just in from the midpoint of its longest edge.
///
/// Nudging in from the boundary rather than using the centroid is what makes nesting
/// depths correct. Two tries in opposite directions cover either winding order.
///
/// `pub(crate)` because `select` builds the same canonical picture of a face's loops (which loop
/// is inside which) from the same probes, so the two cannot disagree about nesting.
pub(crate) fn probe_inside(poly: &[P2]) -> Option<P2> {
    let n = poly.len();
    if n < 3 {
        return None;
    }
    let mut best: Option<(f64, P2, P2)> = None;
    for i in 0..n {
        let a = poly.get(i).copied()?;
        let b = poly.get((i + 1) % n).copied()?;
        let len = a.dist(b);
        if best.is_none_or(|(bl, _, _)| len > bl) {
            best = Some((len, a, b));
        }
    }
    let (len, a, b) = best?;
    let mid = a.lerp(b, 0.5);
    let normal = (b - a).unit().perp();
    // Small enough to stay outside any loop nested inside this one, large enough that
    // rounding in the point-in-polygon test cannot land it back on the edge.
    let step = (len * 1e-3).clamp(1e-4, 1e-2);
    for sign in [1.0, -1.0] {
        let cand = mid + normal * (step * sign);
        if point_in_polygon(cand, poly) == InOut::Inside {
            return Some(cand);
        }
    }
    let c = crate::geom::polygon_centroid(poly);
    if point_in_polygon(c, poly) == InOut::Inside {
        return Some(c);
    }
    None
}
fn to_paths(loops: &[Vec<P2>]) -> Paths<Milli> {
    let paths: Vec<Path<Milli>> = loops
        .iter()
        .map(|l| {
            Path::new(
                l.iter()
                    .map(|p| Point::<Milli>::new(p.x, p.y))
                    .collect::<Vec<_>>(),
            )
        })
        .collect();
    Paths::new(paths)
}

fn from_paths(paths: Paths<Milli>) -> Vec<Vec<P2>> {
    let raw: Vec<Vec<(f64, f64)>> = paths.into();
    raw.into_iter()
        .map(|l| l.into_iter().map(P2::from).collect())
        .collect()
}

impl From<Bounds> for Region {
    fn from(b: Bounds) -> Self {
        Region::rect(b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(size: f64) -> Region {
        Region::rect(Bounds::new(
            P2::new(-size / 2.0, -size / 2.0),
            P2::new(size / 2.0, size / 2.0),
        ))
    }

    #[test]
    fn wave16_cutter_offsets_match_fresh_regions_and_deltas() {
        for size in [40.0, 41.0, 40.0] {
            let pocket = square(size);
            for d in [-3.0, -3.0, -2.5, -3.0, -25.0] {
                assert!(pocket.cutter_offset(d).same_bits(&pocket.inflate(d)));
            }
        }
    }

    #[test]
    fn erosion_of_a_square_by_the_tool_radius_is_sharp_cornered() {
        // A 40 x 40 pocket with a 6 mm cutter: the centre line may live inside a 34 x 34
        // square, and its corners are sharp (the *cutter* is round, not the path).
        let pocket = square(40.0);
        let allowed = pocket.inflate(-3.0);
        assert_eq!(allowed.loops().len(), 1);
        let b = allowed.bounds().expect("bounds");
        assert!((b.width() - 34.0).abs() < 1e-6, "width {}", b.width());
        assert!((b.height() - 34.0).abs() < 1e-6, "height {}", b.height());
        assert_eq!(allowed.loops()[0].len(), 4, "sharp corners");
        assert!((allowed.area() - 34.0 * 34.0).abs() < 1e-6);
    }

    #[test]
    fn growing_a_square_has_round_corners_of_the_tool_radius() {
        let part = square(40.0);
        let outside = part.inflate(3.0);
        let b = outside.bounds().expect("bounds");
        assert!((b.width() - 46.0).abs() < 1e-6);
        // The corner is rounded: no point sits in the far corner of the square envelope.
        let corner = P2::new(23.0, 23.0);
        assert!(!outside.contains(corner));
        // ... but the yes-man corner at radius 3 from (20,20) is on the boundary.
        let on_arc = P2::new(20.0 + 3.0 * 0.7071, 20.0 + 3.0 * 0.7071);
        assert!((outside.clearance(on_arc) - 0.0).abs() < 0.01);
        // Area is the square plus a band plus four quarter discs.
        let expected = 46.0_f64.powi(2) - 4.0 * (9.0 - std::f64::consts::PI * 9.0 / 4.0);
        assert!(
            (outside.area() - expected).abs() < 0.5,
            "area {} vs {}",
            outside.area(),
            expected
        );
    }

    #[test]
    fn erode_to_nothing_is_empty_not_an_error() {
        let pocket = square(40.0);
        assert!(pocket.inflate(-25.0).is_empty());
    }

    #[test]
    fn eroding_a_ring_grows_the_hole() {
        // 40 x 40 outside, 10 x 10 island. After 3 mm of erosion the centre line may run
        // anywhere inside 34 x 34 *excluding* 16 x 16.
        let outer = Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0));
        let island = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0));
        let region = Region::new(vec![outer.rect_points(), island.rect_points()]);
        let eroded = region.inflate(-3.0);
        assert_eq!(eroded.loops().len(), 2);
        // 34 x 34 of material with a 16 x 16 void in it, but the void's corners are
        // *rounded*: eroding the material grows the hole by a disc of the erosion radius,
        // so each corner gains 9 - pi*9/4 mm^2. Exact to within the chord tolerance.
        let corner = 9.0 - std::f64::consts::PI * 9.0 / 4.0;
        let expected = 34.0 * 34.0 - (16.0 * 16.0 - 4.0 * corner);
        assert!(
            (eroded.area() - expected).abs() < 0.1,
            "area {} vs {}",
            eroded.area(),
            expected
        );
        assert!(!eroded.contains(P2::new(7.0, 0.0)), "7 mm is inside the grown hole");
        assert!(eroded.contains(P2::new(9.0, 0.0)), "9 mm is still in the material band");
    }

    #[test]
    fn holes_are_nested_and_oriented() {
        let outer = Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0));
        let inner = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0));
        let region = Region::new(vec![outer.rect_points(), inner.rect_points()]);
        assert_eq!(region.loops().len(), 2);
        // Depth 0 -> CCW, depth 1 -> CW, whatever order they arrived in.
        assert!(crate::geom::polygon_signed_area(&region.loops()[0]) > 0.0);
        assert!(crate::geom::polygon_signed_area(&region.loops()[1]) < 0.0);
        assert!(region.is_hole(1));
        assert!(!region.is_hole(0));
        // Area is the ring only.
        assert!((region.area() - (1600.0 - 100.0)).abs() < 1e-6);
        // A point in the hole is outside the region.
        assert!(!region.contains(P2::ORIGIN));
        assert!(region.contains(P2::new(15.0, 0.0)));
        // Clearance from the middle of the ring is 5 mm (to the hole wall).
        assert!((region.clearance(P2::new(10.0, 0.0)) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn max_inscribed_point_of_a_square_is_its_centre() {
        let (p, clearance) = square(40.0).max_inscribed_point().expect("point");
        assert!(p.dist(P2::ORIGIN) < 0.5, "{p:?}");
        assert!((clearance - 20.0).abs() < 0.5, "{clearance}");
    }

    #[test]
    fn segment_inside_rejects_crossing_moves() {
        let r = square(40.0);
        assert!(r.segment_inside(P2::new(-10.0, 0.0), P2::new(10.0, 0.0), 0.5));
        assert!(!r.segment_inside(P2::new(0.0, 0.0), P2::new(25.0, 0.0), 0.5));
    }

    #[test]
    fn difference_carves_an_island() {
        let pocket = square(40.0).inflate(-3.0);
        let island = Region::rect(Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)));
        let carved = pocket.difference(&island).expect("difference");
        assert_eq!(carved.loops().len(), 2);
        assert!(carved.is_hole(1));
        assert!(carved.contains(P2::new(10.0, 0.0)));
        assert!(!carved.contains(P2::ORIGIN));
    }

    #[test]
    fn point_in_polygon_boundary_is_reported() {
        let l = Bounds::new(P2::new(0.0, 0.0), P2::new(10.0, 10.0)).rect_points();
        assert_eq!(point_in_polygon(P2::new(5.0, 5.0), &l), InOut::Inside);
        assert_eq!(point_in_polygon(P2::new(15.0, 5.0), &l), InOut::Outside);
        assert_eq!(point_in_polygon(P2::new(10.0, 5.0), &l), InOut::Boundary);
    }

    #[test]
    fn max_inscribed_point_finds_centerline_of_thin_annular_ring() {
        // Ø104 mm O-ring groove with 0.70 mm radial width (R = 52.0..52.7 mm):
        // initial erosion step exceeds 0.35 mm, so halving step must still find reach ~0.35 mm.
        let circle = |r: f64, ccw: bool| -> Vec<P2> {
            let n = 128;
            (0..n)
                .map(|i| {
                    let k = if ccw { i } else { n - 1 - i };
                    let a = std::f64::consts::TAU * (k as f64) / (n as f64);
                    P2::new(r * a.cos(), r * a.sin())
                })
                .collect()
        };
        let ring = Region::new(vec![circle(52.7, true), circle(52.0, false)]);
        let (_, reach) = ring.max_inscribed_point().expect("annulus has an inscribed circle");
        assert!(
            reach > 0.28 && reach <= 0.36,
            "thin Ø104 x 0.70 mm annular ring must report ~0.35 mm half-width, got {reach}"
        );
    }

    #[test]
    fn r35_thin_5um_annulus_normalization_difference_and_try_inflate() {
        let outer = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0)).rect_points();
        let mut inner = Bounds::new(P2::new(-4.995, -4.995), P2::new(4.995, 4.995)).rect_points();
        inner.reverse();
        let annulus = Region::new(vec![outer, inner]);
        let expected_area = 10.0 * 10.0 - 9.99 * 9.99; // 0.1999 mm^2
        assert!(
            (annulus.area() - expected_area).abs() < 1e-6,
            "5 um annulus area must be {expected_area}, got {}",
            annulus.area()
        );
        assert!(
            !annulus.contains(P2::new(0.0, 0.0)),
            "center of 5 um annulus MUST remain a hole!"
        );
        assert!(
            annulus.contains(P2::new(4.9975, 0.0)),
            "wall midpoint of 5 um annulus MUST be inside!"
        );
        // Subtracting a small clip inside the hole must leave the 5 um annulus intact (NOT fill the hole!).
        let hole_clip = Region::rect(Bounds::new(P2::new(-1.0, -1.0), P2::new(1.0, 1.0)));
        let diff = annulus
            .difference_many_unsimplified(&[hole_clip])
            .expect("difference_many_unsimplified");
        assert!(
            (diff.area() - expected_area).abs() < 1e-4,
            "difference_many_unsimplified must preserve 5 um annulus area ~{expected_area}, got {}",
            diff.area()
        );
        assert!(!diff.contains(P2::new(0.0, 0.0)), "hole must not fill after difference");

        // Inflating the 5 um annulus by +0.003 mm must grow its wall to 0.011 mm (NOT drop both loops!).
        let grown = annulus.try_inflate(0.003).expect("try_inflate(+0.003)");
        let expected_grown = 10.006 * 10.006 - 9.984 * 9.984; // ~0.4398 mm^2 (rounded corners slightly less)
        assert!(
            grown.area() > 0.40 && grown.area() <= expected_grown + 0.01,
            "try_inflate(+0.003) on 5 um annulus must preserve ring, got area={}",
            grown.area()
        );
        assert!(!grown.contains(P2::new(0.0, 0.0)), "inflated 5 um annulus must keep its central hole");

        // Eroding a 5 um wall by 3 um from each side must vanish cleanly.
        let eroded = annulus.try_inflate(-0.003).expect("try_inflate(-0.003)");
        assert!(eroded.is_empty(), "5 um annulus eroded by 3 um must vanish, got area={}", eroded.area());

        // Non-finite delta must fail closed in `try_inflate`.
        assert!(annulus.try_inflate(f64::NAN).is_err(), "try_inflate(NaN) must return Err");
    }
}
