//! Planar geometry: points, arcs, closed contours and the polyline walker that the
//! toolpath planners use for tab placement, clearance queries and linking.
//!
//! Contours keep their true primitives (lines and arcs) so that a DXF arc is still an
//! arc all the way to the post-processor. Anything that has to be discretised (offsetting,
//! clearance queries) goes through [`Contour::to_polyline`], which bounds the deviation
//! from the true curve by an explicit chord tolerance.

use std::f64::consts::{PI, TAU};
use std::ops::{Add, Div, Mul, Neg, Sub};

/// Distances below this are treated as zero when comparing points.
pub const POINT_EPS: f64 = 1e-6;

/// Default chord tolerance for discretising arcs, in mm. 5 µm is well under the
/// positioning error of a hobby-class mill and keeps the vertex counts sane.
pub const CHORD_TOL: f64 = 0.005;

// ---------------------------------------------------------------------------
// Points
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct P2 {
    pub x: f64,
    pub y: f64,
}

impl P2 {
    pub const ORIGIN: P2 = P2 { x: 0.0, y: 0.0 };

    pub const fn new(x: f64, y: f64) -> Self {
        P2 { x, y }
    }

    pub fn polar(r: f64, angle: f64) -> Self {
        P2::new(r * angle.cos(), r * angle.sin())
    }

    pub fn dot(self, o: P2) -> f64 {
        self.x * o.x + self.y * o.y
    }

    /// 2D cross product: positive when `o` is counter-clockwise from `self`.
    pub fn cross(self, o: P2) -> f64 {
        self.x * o.y - self.y * o.x
    }

    pub fn norm(self) -> f64 {
        self.x.hypot(self.y) 
    }

    pub fn dist(self, o: P2) -> f64 {
        (self.x - o.x).hypot(self.y - o.y)
    }

    /// True when the two points are within [`POINT_EPS`].
    pub fn approx(self, o: P2) -> bool {
        self.dist(o) <= POINT_EPS
    }

    pub fn lerp(self, o: P2, t: f64) -> P2 {
        P2::new(self.x + (o.x - self.x) * t, self.y + (o.y - self.y) * t)
    }

    /// Unit vector, or the zero vector for a degenerate point.
    pub fn unit(self) -> P2 {
        let n = self.norm();
        if n <= f64::EPSILON {
            P2::ORIGIN
        } else {
            P2::new(self.x / n, self.y / n)
        }
    }

    /// Rotated 90° counter-clockwise.
    pub fn perp(self) -> P2 {
        P2::new(-self.y, self.x)
    }

    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }

    /// Angle wrapped into `[0, 2π)`.
    pub fn angle_positive(self) -> f64 {
        let a = self.angle();
        if a < 0.0 {
            a + TAU
        } else {
            a
        }
    }

    pub fn to_array(self) -> [f64; 2] {
        [self.x, self.y]
    }

    pub fn centroid(points: &[P2]) -> P2 {
        if points.is_empty() {
            return P2::ORIGIN;
        }
        let mut sx = 0.0;
        let mut sy = 0.0;
        for p in points {
            sx += p.x;
            sy += p.y;
        }
        #[allow(clippy::cast_precision_loss)]
        let n = points.len() as f64;
        P2::new(sx / n, sy / n)
    }
}

impl From<(f64, f64)> for P2 {
    fn from(t: (f64, f64)) -> Self {
        P2::new(t.0, t.1)
    }
}

impl From<P2> for (f64, f64) {
    fn from(p: P2) -> Self {
        (p.x, p.y)
    }
}

impl Add for P2 {
    type Output = P2;
    fn add(self, o: P2) -> P2 {
        P2::new(self.x + o.x, self.y + o.y)
    }
}

impl Sub for P2 {
    type Output = P2;
    fn sub(self, o: P2) -> P2 {
        P2::new(self.x - o.x, self.y - o.y)
    }
}

impl Mul<f64> for P2 {
    type Output = P2;
    fn mul(self, s: f64) -> P2 {
        P2::new(self.x * s, self.y * s)
    }
}

impl Div<f64> for P2 {
    type Output = P2;
    fn div(self, s: f64) -> P2 {
        P2::new(self.x / s, self.y / s)
    }
}

impl Neg for P2 {
    type Output = P2;
    fn neg(self) -> P2 {
        P2::new(-self.x, -self.y)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct P3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl P3 {
    pub const ORIGIN: P3 = P3 { x: 0.0, y: 0.0, z: 0.0 };

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        P3 { x, y, z }
    }

    pub fn at(p: P2, z: f64) -> Self {
        P3::new(p.x, p.y, z)
    }

    pub fn xy(self) -> P2 {
        P2::new(self.x, self.y)
    }

    pub fn with_z(self, z: f64) -> Self {
        P3::new(self.x, self.y, z)
    }

    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    pub fn from_array(a: [f64; 3]) -> Self {
        P3::new(a[0], a[1], a[2])
    }

    pub fn dist_xy(self, o: P3) -> f64 {
        self.xy().dist(o.xy())
    }
}

// ---------------------------------------------------------------------------
// Arcs
// ---------------------------------------------------------------------------

/// A circular arc. `sweep` is signed: positive is counter-clockwise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc {
    pub c: P2,
    pub r: f64,
    /// Start angle in radians.
    pub a0: f64,
    /// Signed sweep in radians; `|sweep| <= 2π`.
    pub sweep: f64,
}

impl Arc {
    pub fn new(c: P2, r: f64, a0: f64, sweep: f64) -> Self {
        Arc { c, r, a0, sweep }
    }

    /// DXF-style construction: angles in degrees, always counter-clockwise from start
    /// to end, wrapping through 360°.
    pub fn from_degrees(c: P2, r: f64, start_deg: f64, end_deg: f64) -> Self {
        let a0 = start_deg.to_radians();
        let mut sweep = end_deg.to_radians() - a0;
        while sweep <= 0.0 {
            sweep += TAU;
        }
        Arc::new(c, r, a0, sweep)
    }

    /// Full circle starting at `a0`.
    pub fn circle(c: P2, r: f64) -> Self {
        Arc::new(c, r, 0.0, TAU)
    }

    /// The arc through three points, or `None` when they are collinear.
    pub fn through(a: P2, b: P2, c: P2) -> Option<Arc> {
        let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
        if d.abs() < 1e-12 {
            return None;
        }
        let (ax, ay) = (a.x, a.y);
        let (bx, by) = (b.x, b.y);
        let (cx, cy) = (c.x, c.y);
        let ux = ((ax * ax + ay * ay) * (by - cy)
            + (bx * bx + by * by) * (cy - ay)
            + (cx * cx + cy * cy) * (ay - by))
            / d;
        let uy = ((ax * ax + ay * ay) * (cx - bx)
            + (bx * bx + by * by) * (ax - cx)
            + (cx * cx + cy * cy) * (bx - ax))
            / d;
        let centre = P2::new(ux, uy);
        let r = centre.dist(a);
        let a0 = (a - centre).angle();
        // Sweep from `a0` through `b` to `c`, taking the short way round through b.
        let ab = wrap_positive((b - centre).angle() - a0);
        let ac = wrap_positive((c - centre).angle() - a0);
        let sweep = if ab <= ac { ac } else { ac - TAU };
        Some(Arc::new(centre, r, a0, sweep))
    }

    pub fn start(&self) -> P2 {
        self.c + P2::polar(self.r, self.a0)
    }

    pub fn end(&self) -> P2 {
        self.c + P2::polar(self.r, self.a0 + self.sweep)
    }

    pub fn length(&self) -> f64 {
        self.r * self.sweep.abs()
    }

    /// Point at parameter `t` in `[0, 1]` along the sweep.
    pub fn point_at(&self, t: f64) -> P2 {
        self.c + P2::polar(self.r, self.a0 + self.sweep * t)
    }

    /// Tangent direction at `t`, in the direction of travel.
    pub fn tangent_at(&self, t: f64) -> P2 {
        let a = self.a0 + self.sweep * t;
        if self.sweep >= 0.0 {
            P2::new(-a.sin(), a.cos())
        } else {
            P2::new(a.sin(), -a.cos())
        }
    }

    /// Number of chords needed to stay within `tol` of the true arc.
    pub fn segments_for(&self, tol: f64) -> usize {
        if self.r <= f64::EPSILON {
            return 1;
        }
        let ratio = (1.0 - (tol / self.r)).clamp(-1.0, 1.0);
        let step = 2.0 * ratio.acos();
        if step <= 1e-9 {
            return 1;
        }
        let n = (self.sweep.abs() / step).ceil();
        if n.is_finite() && n >= 1.0 {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let n = n as usize;
            n.max(1)
        } else {
            1
        }
    }

    /// Sampled points including both ends.
    pub fn sample(&self, tol: f64) -> Vec<P2> {
        let n = self.segments_for(tol);
        (0..=n)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let t = i as f64 / n as f64;
                self.point_at(t)
            })
            .collect()
    }

    /// Radius check for a point, used by arc fitting.
    pub fn radial_error(&self, p: P2) -> f64 {
        (self.c.dist(p) - self.r).abs()
    }
}

/// Wrap an angle into `[0, 2π)`.
pub fn wrap_positive(a: f64) -> f64 {
    let mut a = a % TAU;
    if a < 0.0 {
        a += TAU;
    }
    a
}

/// Shortest signed difference `b - a` in `(-π, π]`.
pub fn angle_delta(a: f64, b: f64) -> f64 {
    let mut d = (b - a) % TAU;
    if d > PI {
        d -= TAU;
    }
    if d <= -PI {
        d += TAU;
    }
    d
}

// ---------------------------------------------------------------------------
// Primitives and contours
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Prim {
    Line { a: P2, b: P2 },
    Arc(Arc),
}

impl Prim {
    pub fn line(a: P2, b: P2) -> Self {
        Prim::Line { a, b }
    }

    pub fn start(&self) -> P2 {
        match self {
            Prim::Line { a, .. } => *a,
            Prim::Arc(arc) => arc.start(),
        }
    }

    pub fn end(&self) -> P2 {
        match self {
            Prim::Line { b, .. } => *b,
            Prim::Arc(arc) => arc.end(),
        }
    }

    pub fn length(&self) -> f64 {
        match self {
            Prim::Line { a, b } => a.dist(*b),
            Prim::Arc(arc) => arc.length(),
        }
    }

    pub fn is_degenerate(&self) -> bool {
        self.length() <= POINT_EPS
    }

    pub fn reverse(&self) -> Prim {
        match *self {
            Prim::Line { a, b } => Prim::Line { a: b, b: a },
            Prim::Arc(arc) => Prim::Arc(Arc::new(
                arc.c,
                arc.r,
                arc.a0 + arc.sweep,
                -arc.sweep,
            )),
        }
    }

    /// Point at `t` in `[0, 1]` along this primitive.
    pub fn point_at(&self, t: f64) -> P2 {
        match self {
            Prim::Line { a, b } => a.lerp(*b, t),
            Prim::Arc(arc) => arc.point_at(t),
        }
    }

    pub fn tangent_at(&self, t: f64) -> P2 {
        match self {
            Prim::Line { a, b } => (*b - *a).unit(),
            Prim::Arc(arc) => arc.tangent_at(t),
        }
    }

    /// Sampled points including both ends.
    pub fn sample(&self, tol: f64) -> Vec<P2> {
        match self {
            Prim::Line { a, b } => vec![*a, *b],
            Prim::Arc(arc) => arc.sample(tol),
        }
    }

    /// Split into `[t0, t1]` sub-primitive.
    pub fn sub(&self, t0: f64, t1: f64) -> Prim {
        match *self {
            Prim::Line { a, b } => Prim::Line {
                a: a.lerp(b, t0),
                b: a.lerp(b, t1),
            },
            Prim::Arc(arc) => Prim::Arc(Arc::new(
                arc.c,
                arc.r,
                arc.a0 + arc.sweep * t0,
                arc.sweep * (t1 - t0),
            )),
        }
    }
}

/// A closed loop of primitives. `closed` is a claim the importer has already checked:
/// every primitive's end meets the next one's start and the last meets the first.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Contour {
    pub prims: Vec<Prim>,
    pub closed: bool,
}

impl Contour {
    pub fn new(prims: Vec<Prim>) -> Self {
        let closed = contour_is_closed(&prims, 1e-3);
        Contour { prims, closed }
    }

    /// Closed contour from a point list; a duplicated last point is dropped.
    pub fn from_points(points: &[P2]) -> Self {
        let mut pts = points.to_vec();
        let repeats = matches!((pts.first(), pts.last()), (Some(a), Some(b)) if a.approx(*b));
        if pts.len() >= 2 && repeats {
            pts.pop();
        }
        let prims: Vec<Prim> = pts
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let b = pts.get((i + 1) % pts.len()).copied().unwrap_or(*a);
                Prim::Line { a: *a, b }
            })
            .collect();
        Contour { prims, closed: true }
    }

    pub fn is_empty(&self) -> bool {
        self.prims.is_empty()
    }

    pub fn start(&self) -> Option<P2> {
        self.prims.first().map(Prim::start)
    }

    pub fn end(&self) -> Option<P2> {
        self.prims.last().map(Prim::end)
    }

    pub fn length(&self) -> f64 {
        self.prims.iter().map(Prim::length).sum()
    }

    pub fn bounds(&self) -> Option<Bounds> {
        let mut b: Option<Bounds> = None;
        for p in self.to_polyline(CHORD_TOL) {
            b = Some(match b {
                None => Bounds { min: p, max: p },
                Some(b) => b.include(p),
            });
        }
        b
    }

    /// Discretised outline. For a closed contour the first point is not repeated.
    pub fn to_polyline(&self, tol: f64) -> Vec<P2> {
        let mut pts: Vec<P2> = Vec::new();
        for prim in &self.prims {
            let mut s = prim.sample(tol);
            if !pts.is_empty() {
                s.remove(0);
            }
            pts.extend(s);
        }
        let repeats = matches!((pts.first(), pts.last()), (Some(a), Some(b)) if a.approx(*b));
        if self.closed && pts.len() >= 2 && repeats {
            pts.pop();
        }
        pts
    }

    /// Shoelace area on the discretised outline. Positive is counter-clockwise.
    pub fn signed_area(&self) -> f64 {
        polygon_signed_area(&self.to_polyline(1e-3))
    }

    pub fn area(&self) -> f64 {
        self.signed_area().abs()
    }

    pub fn is_ccw(&self) -> bool {
        self.signed_area() > 0.0
    }

    pub fn reverse(&mut self) {
        self.prims = self.prims.iter().rev().map(Prim::reverse).collect();
    }

    /// Best-effort centroid of the enclosed area; falls back to the vertex mean for a
    /// degenerate (zero-area) loop.
    pub fn centroid(&self) -> P2 {
        polygon_centroid(&self.to_polyline(1e-3))
    }
}

pub fn contour_is_closed(prims: &[Prim], tol: f64) -> bool {
    if prims.len() < 2 {
            return prims
                .first()
                .is_some_and(|p| p.start().dist(p.end()) <= tol);
        }
    for w in prims.windows(2) {
        let [a, b] = w else {
            return false;
        };
        let gap = a.end().dist(b.start());
        if gap > tol {
            return false;
        }
    }
    prims
        .first()
        .zip(prims.last())
        .is_some_and(|(f, l)| f.start().dist(l.end()) <= tol)
}

pub fn polygon_signed_area(pts: &[P2]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut acc = 0.0;
    for (i, a) in pts.iter().enumerate() {
        let Some(b) = pts.get((i + 1) % pts.len().max(1)) else {
            continue;
        };
        acc += a.x * b.y - b.x * a.y;
    }
    acc / 2.0
}

pub fn polygon_centroid(pts: &[P2]) -> P2 {
    let area = polygon_signed_area(pts);
    if area.abs() < 1e-12 {
        return P2::centroid(pts);
    }
    let mut cx = 0.0;
    let mut cy = 0.0;
    for (i, a) in pts.iter().enumerate() {
        let Some(b) = pts.get((i + 1) % pts.len().max(1)) else {
            continue;
        };
        let f = a.x * b.y - b.x * a.y;
        cx += (a.x + b.x) * f;
        cy += (a.y + b.y) * f;
    }
    P2::new(cx / (6.0 * area), cy / (6.0 * area))
}

// ---------------------------------------------------------------------------
// Bounds
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub min: P2,
    pub max: P2,
}

impl Bounds {
    pub fn new(min: P2, max: P2) -> Self {
        Bounds { min, max }
    }

    pub fn from_points(pts: &[P2]) -> Option<Bounds> {
        let mut it = pts.iter();
        let first = *it.next()?;
        let mut b = Bounds { min: first, max: first };
        for p in it {
            b = b.include(*p);
        }
        Some(b)
    }

    pub fn include(self, p: P2) -> Self {
        Bounds {
            min: P2::new(self.min.x.min(p.x), self.min.y.min(p.y)),
            max: P2::new(self.max.x.max(p.x), self.max.y.max(p.y)),
        }
    }

    pub fn union(self, o: Bounds) -> Self {
        Bounds {
            min: P2::new(self.min.x.min(o.min.x), self.min.y.min(o.min.y)),
            max: P2::new(self.max.x.max(o.max.x), self.max.y.max(o.max.y)),
        }
    }

    pub fn width(&self) -> f64 {
        self.max.x - self.min.x
    }

    pub fn height(&self) -> f64 {
        self.max.y - self.min.y
    }

    pub fn center(&self) -> P2 {
        P2::new(self.min.x.midpoint(self.max.x), self.min.y.midpoint(self.max.y))
    }

    /// Expanded by `d` on every side (negative shrinks).
    pub fn inflate(&self, d: f64) -> Bounds {
        Bounds {
            min: P2::new(self.min.x - d, self.min.y - d),
            max: P2::new(self.max.x + d, self.max.y + d),
        }
    }

    pub fn rect_points(&self) -> Vec<P2> {
        vec![
            self.min,
            P2::new(self.max.x, self.min.y),
            self.max,
            P2::new(self.min.x, self.max.y),
        ]
    }

    pub fn contains(&self, p: P2) -> bool {
        p.x >= self.min.x && p.x <= self.max.x && p.y >= self.min.y && p.y <= self.max.y
    }
}

// ---------------------------------------------------------------------------
// Polyline walker
// ---------------------------------------------------------------------------

/// A polyline with cumulative lengths, used to place tabs by distance, to ask for the
/// clearance from a point, and to link between loops.
#[derive(Clone, Debug)]
pub struct Walk {
    pts: Vec<P2>,
    /// `cum[i]` is the distance from the start to `pts[i]`; `cum.len() == pts.len()/`+1
    /// for closed walks (the closing segment is included).
    cum: Vec<f64>,
    closed: bool,
    total: f64,
}

impl Walk {
    /// `pts` must not repeat its first point at the end; pass `closed` instead.
    pub fn new(pts: Vec<P2>, closed: bool) -> Self {
        let mut clean: Vec<P2> = Vec::with_capacity(pts.len());
        for p in pts {
            if clean.last().is_none_or(|l: &P2| l.dist(p) > POINT_EPS) {
                clean.push(p);
            }
        }
        let repeats = matches!((clean.first(), clean.last()), (Some(a), Some(b)) if a.approx(*b));
        if closed && clean.len() >= 2 && repeats {
            clean.pop();
        }
        let mut cum = Vec::with_capacity(clean.len() + 1);
        let mut acc = 0.0;
        cum.push(0.0);
        for w in clean.windows(2) {
            let [a, b] = w else {
                continue;
            };
            acc += a.dist(*b);
            cum.push(acc);
        }
        if let (true, true) = (closed, clean.len() >= 2) {
            if let (Some(first), Some(last)) = (clean.first(), clean.last()) {
                acc += last.dist(*first);
                cum.push(acc);
            }
        }
        let total = acc;
        Walk { pts: clean, cum, closed, total }
    }

    pub fn points(&self) -> &[P2] {
        &self.pts
    }

    pub fn is_closed(&self) -> bool {
        self.closed
    }

    pub fn total_length(&self) -> f64 {
        self.total
    }

    pub fn len(&self) -> usize {
        self.pts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    fn segments(&self) -> usize {
        if self.closed {
            self.pts.len()
        } else {
            self.pts.len().saturating_sub(1)
        }
    }

    fn seg_points(&self, i: usize) -> Option<(P2, P2)> {
        if i >= self.segments() {
            return None;
        }
        let a = *self.pts.get(i)?;
        let b = if i + 1 < self.pts.len() {
            *self.pts.get(i + 1)?
        } else {
            *self.pts.first()?
        };
        Some((a, b))
    }

    /// Point at arc length `d`, wrapping when closed. Also returns the direction of travel.
    pub fn point_at(&self, d: f64) -> Option<(P2, P2)> {
        if self.total <= 0.0 || self.pts.is_empty() {
            return self.pts.first().map(|p| (*p, P2::new(1.0, 0.0)));
        }
        let d = if self.closed {
            d.rem_euclid(self.total)
        } else {
            d.clamp(0.0, self.total)
        };
        for i in 0..self.segments() {
            let (start, end) = self.seg_points(i)?;
            let s0 = *self.cum.get(i)?;
            let s1 = *self.cum.get(i + 1)?;
            if d <= s1 || i + 1 == self.segments() {
                let span = s1 - s0;
                let t = if span > POINT_EPS {
                    ((d - s0) / span).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return Some((start.lerp(end, t), (end - start).unit()));
            }
        }
        self.pts.first().map(|p| (*p, P2::new(1.0, 0.0)))
    }

    /// The points of the walk between two arc lengths, inclusive of both ends, in
    /// travelling order. Wraps when closed.
    pub fn sub(&self, d0: f64, d1: f64) -> Option<Vec<P2>> {
        if self.total <= POINT_EPS {
            return None;
        }
        let d1 = if self.closed && d1 <= d0 { d1 + self.total } else { d1 };
        let (p0, _) = self.point_at(d0)?;
        let (p1, _) = self.point_at(d1)?;
        let mut out = vec![p0];
        // Vertices strictly between the two ends, in travelling order. A closed walk that
        // runs past its start unrolls the tail of the loop ahead of the head, so the
        // candidates have to be sorted by their unrolled distance rather than emitted in
        // the order they appear in `pts`.
        let mut mid: Vec<(f64, P2)> = Vec::new();
        for (i, vertex) in self.pts.iter().enumerate() {
            let Some(base) = self.cum.get(i).copied() else {
                continue;
            };
            let mut cand = base;
            if self.closed {
                while cand <= d0 {
                    cand += self.total;
                }
            }
            if cand > d0 + 1e-9 && cand < d1 - 1e-9 {
                mid.push((cand, *vertex));
            }
        }
        mid.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        out.extend(mid.into_iter().map(|(_, p)| p));
        if out.last().is_none_or(|l| l.dist(p1) > POINT_EPS) {
            out.push(p1);
        }
        Some(out)
    }

    /// Shortest distance from `p` to the polyline.
    pub fn nearest_dist(&self, p: P2) -> f64 {
        let mut best = f64::INFINITY;
        for i in 0..self.segments() {
            if let Some((a, b)) = self.seg_points(i) {
                best = best.min(point_segment_distance(p, a, b));
            }
        }
        if best.is_finite() {
            best
        } else {
            self.pts.first().map_or(f64::INFINITY, |a| a.dist(p))
        }
    }
}

/// Distance from `p` to segment `a`-`b`.
pub fn point_segment_distance(p: P2, a: P2, b: P2) -> f64 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    if len2 <= f64::EPSILON {
        return p.dist(a);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    p.dist(a + ab * t)
}

// ---------------------------------------------------------------------------
// Arc fitting
// ---------------------------------------------------------------------------

/// One move of a fitted path: the start is the previous piece's end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Piece {
    Line { to: P2 },
    Arc { to: P2, centre: P2, clockwise: bool },
}

/// Recover circular arcs from a densified polyline.
///
/// The polylines this crate cuts come from offsetting, which turns every convex corner
/// into a run of chords on a circle. Emitting those as `G2`/`G3` keeps the file short and
/// the motion smooth, but only if the fit is exact: every point of a fitted run must lie
/// within `tol` of the circle, the turning direction must never flip, and the sweep must
/// stay under one turn. Anything that fails those tests stays a line.
///
/// The returned arc endpoints are projected onto the fitted circle, so the emitted path
/// deviates from the input polyline by at most `tol` but is *exactly* circular.
pub fn fit_arcs(pts: &[P2], tol: f64) -> Vec<Piece> {
    let tol = tol.max(1e-6);
    let mut out: Vec<Piece> = Vec::new();
    if pts.len() < 2 {
        return out;
    }
    let mut i = 0usize;
    while i + 1 < pts.len() {
        if let Some((arc, j)) = try_arc_run(pts, i, tol) {
            // The piece ends where the **sampled path** says it ends, but only when it closes the
            // loop it started from. `point_at(1.0)` lands within the fit tolerance of that point
            // rather than on it, so a run that closes a ring stops a few nanometres short of where
            // it began: a gap the file cannot state, which made the post linearise the closing
            // ring as four chords of nothing instead of the full turn it is (t_2437b5b6). Every
            // other piece keeps the circle's own end, so a plan whose arcs already read back is
            // unchanged, byte for byte.
            let mut end = arc.point_at(1.0);
            if let Some(close) = pts.get(j) {
                if end.dist(pts[i]) <= tol {
                    end = *close;
                }
            }
            out.push(Piece::Arc {
                to: end,
                centre: arc.c,
                clockwise: arc.sweep < 0.0,
            });
            i = j;
            continue;
        }
        if let Some(p) = pts.get(i + 1) {
            out.push(Piece::Line { to: *p });
        }
        i += 1;
    }
    out
}

/// Smallest run of points worth calling an arc: 4 points == 3 chords.
const MIN_ARC_POINTS: usize = 4;
/// A shorter sweep than this is better left as lines.
const MIN_ARC_SWEEP: f64 = 10.0_f64.to_radians();

fn try_arc_run(pts: &[P2], start: usize, tol: f64) -> Option<(Arc, usize)> {
    let a = *pts.get(start)?;
    let b = *pts.get(start + 1)?;
    let c = *pts.get(start + 2)?;
    let arc = Arc::through(a, b, c)?;
    if !arc.r.is_finite() || arc.r > 1e5 || arc.r < 1e-4 {
        return None;
    }
    // A straight run has an enormous radius; require real curvature before fitting.
    let chord = a.dist(c);
    if chord <= POINT_EPS {
        return None;
    }
    let sagitta = arc.r - (arc.r * arc.r - (chord / 2.0).powi(2)).max(0.0).sqrt();
    if sagitta < 2.0 * tol {
        return None;
    }

    // A polygon that happens to be concyclic — a square ring, most obviously — passes every
    // radius check, because all four corners lie on one circle. What separates it from a
    // sampled arc is the sampling: an arc arrives as many short chords, a polygon as a few
    // long ones. A chord subtending more than 30 degrees of the circle is a corner, not a
    // sample, so no run may contain one.
    //
    // A single long straight wall sandwiched between two tiny corner-fillet chords also puts
    // four points within `tol` of a huge circle while the straight chord itself bows well
    // outside the polyline (0.30 mm on a 9.75 mm isogrid triangle wall). Cap every chord by
    // the maximum sagitta a real sampled arc chord can have, and reject any run where a
    // single chord carries more than 60 % of the entire arc sweep.
    let max_sag = tol.max(0.015);
    let max_chord_sag = if arc.r > max_sag {
        2.0 * (2.0 * arc.r * max_sag - max_sag * max_sag).max(0.0).sqrt()
    } else {
        2.0 * arc.r
    };
    let max_chord = (2.0 * arc.r * 15.0_f64.to_radians().sin()).min(max_chord_sag);
    if a.dist(b) > max_chord || b.dist(c) > max_chord {
        return None;
    }

    let dir = arc.sweep.signum();
    let step_ab = swept_angle(a, b, arc.c).abs();
    let step_bc = swept_angle(b, c, arc.c).abs();
    let mut max_step = step_ab.max(step_bc);
    let mut sweep = arc.sweep;
    let mut j = start + 2;
    // `sweep` already runs from `a` to `c`, so the next angle must be measured from `c`.
    // Measuring from `b` double counts the middle chord and overshoots the run.
    let mut last = c;
    while let Some(&next) = pts.get(j + 1) {
        if last.dist(next) > max_chord {
            break;
        }
        if arc.radial_error(next) > tol {
            break;
        }
        // Turning direction must stay consistent and must not exceed one turn.
        let step = swept_angle(last, next, arc.c);
        if step.abs() < 1e-12 || step.signum() != dir {
            break;
        }
        sweep += step.abs() * dir;
        if sweep.abs() > TAU - 1e-3 {
            break;
        }
        max_step = max_step.max(step.abs());
        last = next;
        j += 1;
    }
    let count = j + 1 - start;
    if count < MIN_ARC_POINTS || sweep.abs() < MIN_ARC_SWEEP || max_step > 0.60 * sweep.abs() {
        return None;
    }
    Some((Arc::new(arc.c, arc.r, arc.a0, sweep), j))
}

/// Signed angle from `a` to `b` as seen from `centre`.
fn swept_angle(a: P2, b: P2, centre: P2) -> f64 {
    let va = a - centre;
    let vb = b - centre;
    va.cross(vb).atan2(va.dot(vb))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn square_area_and_orientation() {
        let sq = Contour::from_points(&[
            P2::new(0.0, 0.0),
            P2::new(10.0, 0.0),
            P2::new(10.0, 10.0),
            P2::new(0.0, 10.0),
        ]);
        assert!(approx(sq.area(), 100.0, 1e-9));
        assert!(sq.is_ccw());
        let mut rev = sq.clone();
        rev.reverse();
        assert!(!rev.is_ccw());
        assert!(approx(rev.area(), 100.0, 1e-9));
        assert!((sq.centroid() - P2::new(5.0, 5.0)).norm() < 1e-9);
    }

    #[test]
    fn arc_through_points_is_ccw_and_correct_radius() {
        let arc = Arc::through(
            P2::new(1.0, 0.0),
            P2::new(0.0, 1.0),
            P2::new(-1.0, 0.0),
        )
        .expect("not collinear");
        assert!(approx(arc.r, 1.0, 1e-9));
        assert!(approx(arc.c.norm(), 0.0, 1e-9));
        assert!(approx(arc.sweep, PI, 1e-9));
        assert!((arc.end() - P2::new(-1.0, 0.0)).norm() < 1e-9);
    }

    #[test]
    fn dxf_arc_wraps_through_zero() {
        // 315° -> 45° is a 90° arc through the +X axis, not a 270° one.
        let arc = Arc::from_degrees(P2::ORIGIN, 10.0, 315.0, 45.0);
        assert!(approx(arc.sweep, PI / 2.0, 1e-9));
        assert!(approx(arc.start().x, 10.0 * (315.0_f64).to_radians().cos(), 1e-9));
    }

    #[test]
    fn arc_sampling_respects_chord_tolerance() {
        let arc = Arc::new(P2::ORIGIN, 50.0, 0.0, TAU);
        let pts = arc.sample(0.01);
        for p in &pts {
            assert!(arc.radial_error(*p) < 1e-9);
        }
        // Every chord must sag less than the tolerance from the true circle.
        for w in pts.windows(2) {
            let mid = w[0].lerp(w[1], 0.5);
            assert!((arc.c.dist(mid) - arc.r).abs() <= 0.01 + 1e-9);
        }
    }

    #[test]
    fn walk_sub_returns_points_in_order() {
        let w = Walk::new(
            vec![
                P2::new(0.0, 0.0),
                P2::new(10.0, 0.0),
                P2::new(10.0, 10.0),
                P2::new(0.0, 10.0),
            ],
            true,
        );
        assert!(approx(w.total_length(), 40.0, 1e-9));
        let sub = w.sub(5.0, 15.0).expect("span");
        assert!(approx(sub[0].x, 5.0, 1e-9));
        assert!(sub.iter().any(|p| p.approx(P2::new(10.0, 0.0))));
        assert!(approx(sub.last().copied().unwrap_or_default().y, 5.0, 1e-9));
        assert!(approx(w.nearest_dist(P2::new(5.0, -3.0)), 3.0, 1e-9));
    }

    #[test]
    fn walk_wraps_at_the_start_point() {
        let w = Walk::new(
            vec![
                P2::new(0.0, 0.0),
                P2::new(10.0, 0.0),
                P2::new(10.0, 10.0),
                P2::new(0.0, 10.0),
            ],
            true,
        );
        let sub = w.sub(35.0, 45.0).expect("span across the seam");
        // 35 -> 45 crosses (0,0) at 40.
        assert!(sub.iter().any(|p| p.approx(P2::ORIGIN)));
        assert!(approx(sub[0].y, 5.0, 1e-9));
        assert!(approx(sub.last().copied().unwrap_or_default().x, 5.0, 1e-9));
    }

    #[test]
    fn fit_arcs_recovers_a_half_circle_ccw() {
        let arc = Arc::new(P2::ORIGIN, 5.0, -PI / 2.0, PI);
        let pts = arc.sample(0.01);
        let pieces = fit_arcs(&pts, 1e-3);
        assert_eq!(pieces.len(), 1, "expected one arc, got {pieces:?}");
        match pieces[0] {
            Piece::Arc { to, centre, clockwise } => {
                assert!(!clockwise, "a CCW half circle must not be clockwise");
                assert!(centre.norm() < 1e-6);
                assert!((to - P2::new(0.0, 5.0)).norm() < 1e-6);
            }
            Piece::Line { .. } => panic!("expected an arc"),
        }
    }

    #[test]
    fn fit_arcs_recovers_a_half_circle_cw() {
        let arc = Arc::new(P2::ORIGIN, 5.0, PI / 2.0, -PI);
        let pts = arc.sample(0.01);
        let pieces = fit_arcs(&pts, 1e-3);
        assert_eq!(pieces.len(), 1, "expected one arc, got {pieces:?}");
        match pieces[0] {
            Piece::Arc { clockwise, to, .. } => {
                assert!(clockwise);
                assert!((to - P2::new(0.0, -5.0)).norm() < 1e-6);
            }
            Piece::Line { .. } => panic!("expected an arc"),
        }
    }

    #[test]
    fn fit_arcs_leaves_straight_lines_alone() {
        let pts: Vec<P2> = (0..20).map(|i| P2::new(f64::from(i), 0.0)).collect();
        let pieces = fit_arcs(&pts, 1e-3);
        assert!(pieces.iter().all(|p| matches!(p, Piece::Line { .. })));
        assert_eq!(pieces.len(), 19);
    }

    /// **A ring closes on the point it began at.**
    ///
    /// A bore's ring arrives as a dense sampled circle whose last point is its first. The piece
    /// that closes it has to end **on** that point: an arc that ends on the circle's own
    /// parameterisation instead stops a few nanometres short, and the plan then carries a full
    /// turn the file cannot state — the post linearised it as four chords of nothing and the
    /// read-back refused the program (t_2437b5b6).
    #[test]
    fn a_ring_fits_to_pieces_that_close_it() {
        let r = 1.191;
        let pts: Vec<P2> = (0..=72)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let a = TAU * f64::from(i) / 72.0;
                P2::new(r * a.cos(), r * a.sin())
            })
            .collect();
        let pieces = fit_arcs(&pts, 5e-4);
        assert!(pieces.len() >= 2, "a full ring is more than one piece: {pieces:?}");
        let mut at = pts[0];
        for piece in &pieces {
            at = match piece {
                Piece::Line { to } | Piece::Arc { to, .. } => *to,
            };
        }
        assert!(
            (at - pts[0]).norm() < 1e-12,
            "the ring closes on the point it began at: it ends at {at:?}, and began at {:?}",
            pts[0]
        );
    }

    #[test]
    fn fit_arcs_does_not_bow_across_straight_wall_between_corner_fillets() {
        // Reproduces Main Lid Side B isogrid triangle wall: two tiny corner-fillet chords at the
        // ends of a 9.75 mm straight wall must never be fitted into one giant outward-bulging arc.
        let pts = vec![
            P2::new(120.210, -116.569),
            P2::new(120.194, -116.509),
            P2::new(115.325, -108.066),
            P2::new(115.277, -108.015),
        ];
        let pieces = fit_arcs(&pts, 5e-4);
        assert!(
            pieces.iter().all(|p| matches!(p, Piece::Line { .. })),
            "a 9.75 mm straight wall between two tiny fillet chords must stay a line, got {pieces:?}"
        );
    }
}