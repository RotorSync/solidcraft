//! **Splitting a closed loop where it crosses a step in the part's own surface.**
//!
//! A contour takes one depth for the whole loop it is given, and on a part that steps under the
//! loop that is one depth too many: part of the loop runs over air (or over the blank's own floor,
//! where there is nothing to stop it) and part of it runs over material the part keeps. The
//! planner used to refuse that loop outright, in a sentence naming the offending step and sending
//! the operator to a second setup — and the operator's answer was to pull the path out of a
//! temporary contour and hand it back as several traces (t_e0c65216).
//!
//! The geometrically correct answer is the one he arrived at by hand: **cut the loop in pieces at
//! the points where it crosses the step, and give each piece the depth that is right for it.** That
//! is what this module computes and what [`Split::words`] says out loud, so the plan, the program
//! and the setup sheet can all name the joins.
//!
//! ## What "the depth that is right for it" is
//!
//! The surface is read from the same raster `cam.verify` judges the program against
//! ([`cam_verify::Target`]), so a piece is cut to what the check will measure under it:
//!
//! * over the part — the piece stops **on** the part's own surface there. Cutting any deeper is the
//!   gouge the refusal existed to prevent;
//! * over nothing — the piece runs to the depth the caller asked for, because there is no part
//!   under it to protect and stopping short would leave the part held by an uncut sliver.
//!
//! Readings are grouped by [`BAND_MM`]: a raster's cell at the bottom of a wall wanders by a
//! fraction of a cell, and two readings a hundredth of a millimetre apart are the same surface,
//! not a step two pieces wide.
//!
//! ## When it is refused
//!
//! A split that cannot be made is *said*, with the intersections that defeated it — never a bare
//! refusal and never a silent cut at one depth. The three ways it fails are named in
//! [`Reading::Defeated`]: a loop that crosses the surface more times than a cutter can be entered
//! ([`MAX_JOINS`]), a crossing pair with less than [`MIN_PIECE_MM`] of loop between them (there is
//! nothing there to cut, and a cutter that plunged it would leave a gouge the size of the tool), and
//! a crossing the bisection cannot place — a surface that changes twice inside one sampling step.

use cam_core::geom::P2;

use crate::cmd::cam_verify;

/// Two readings of the part's surface this close are the same surface, mm: a fraction of the
/// raster's cell, well under the smallest step a design puts in a part and comfortably over the
/// wander of a cell at the foot of a wall.
const BAND_MM: f64 = 0.065;

/// The shortest piece this will hand to a cutter, mm. Below it there is no cut, only a stab.
const MIN_PIECE_MM: f64 = 1.0;

/// The most joins one loop is split into: a loop that crosses a surface more often than this is not
/// a step but a staircase the raster cannot resolve, and the refusal says so.
const MAX_JOINS: usize = 8;

/// The most samples a loop is read at, so a very long loop cannot cost unbounded work.
const MAX_SAMPLES: usize = 40_000;

/// One piece of a split loop: a stretch between two crossings, and the floor it is cut at.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Piece {
    /// The stretch, in the stock frame, in the order it is cut: it begins at the crossing that
    /// starts it and ends at the crossing that ends it.
    pub pts: Vec<P2>,
    /// The cut's floor, **z in the stock frame** (negative below the blank's top).
    pub floor_z: f64,
    /// The part's own surface under this piece, z — `None` where nothing under it is the part.
    pub surface_z: Option<f64>,
}

impl Piece {
    /// The depth the piece is cut to, mm below the top of the stock — the positive number the
    /// commands and the document speak in.
    pub(crate) fn depth_mm(&self) -> f64 {
        -self.floor_z
    }

    /// How long the stretch is, mm.
    pub(crate) fn length_mm(&self) -> f64 {
        self.pts.windows(2).map(|w| w[0].dist(w[1])).sum()
    }
}

/// A loop read as the several pieces it has to be cut in, and the joins between them.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Split {
    pub pieces: Vec<Piece>,
    /// Where the loop crosses the part's surface, in the order the pieces meet them: the end of one
    /// piece is the start of the next, so `joins.len() == pieces.len()` round the closed loop.
    pub joins: Vec<P2>,
}

impl Split {
    /// **What was split and where it rejoins**, in the sentence the row carries: the setup sheet
    /// prints it beside the operation, and an operator can walk the joins with a rule.
    pub(crate) fn words(&self) -> String {
        let joins = self
            .joins
            .iter()
            .map(|p| format!("({:.2}, {:.2})", p.x, p.y))
            .collect::<Vec<_>>()
            .join(", ");
        let mut parts: Vec<String> = Vec::new();
        for (i, piece) in self.pieces.iter().enumerate() {
            parts.push(match piece.surface_z {
                Some(z) => format!(
                    "segment {} · {:.1} mm long at {:.2} mm deep, stopping on the part's own surface at z = {z:.2} mm",
                    i + 1,
                    piece.length_mm(),
                    piece.depth_mm()
                ),
                None => format!(
                    "segment {} · {:.1} mm long at {:.2} mm deep, down the blank (nothing under it is the part)",
                    i + 1,
                    piece.length_mm(),
                    piece.depth_mm()
                ),
            });
        }
        format!(
            "the loop crosses a step in the part's own surface, so it is cut as {} segments rather than refused — {} — with its joins at {joins}; each starts and ends at the join the segment before it ends at, so the wall is cut continuously across the step",
            self.pieces.len(),
            parts.join("; ")
        )
    }
}

/// What a loop reads as.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Reading {
    /// One depth is right on the whole loop: cut it as it was given.
    OneLevel,
    /// The loop has to be cut in pieces; each carries its own floor.
    Split(Split),
    /// Splitting was attempted and could not be done — the sentence names what defeated it.
    Defeated(String),
}

/// **Split `ring` wherever the part's own surface under it steps.**
///
/// `requested_z` is the floor the caller asked for as a **z** in the stock frame (negative), which
/// is what a piece over air is cut to; `cell_mm` is the resolution the surface is read at, which is
/// also the finest a crossing can be placed.
pub(crate) fn split(ring: &[P2], part: &cam_verify::Target, requested_z: f64, cell_mm: f64) -> Reading {
    let ring = clean(ring);
    if ring.len() < 3 || !requested_z.is_finite() {
        return Reading::OneLevel;
    }
    let cell = cell_mm.max(1e-3);
    let pts = resample(&ring, (0.5 * cell).max(0.02));
    if pts.len() < 8 {
        return Reading::OneLevel;
    }
    // What the part's own surface is under each sample: `None` is "nothing there is the part".
    let raw: Vec<Option<f64>> = pts.iter().map(|p| surface_under(part, *p, cell, requested_z)).collect();
    let bands = bands_of(&raw);
    if bands.is_empty() {
        // No finite reading anywhere: the loop is over air the whole way round, which is one depth
        // by construction — a parting cut, and no step to split at.
        return Reading::OneLevel;
    }
    let labs: Vec<Option<usize>> = raw
        .iter()
        .map(|z| z.and_then(|z| bands.iter().enumerate().min_by(|a, b| (z - a.1).abs().total_cmp(&(z - b.1).abs())).map(|(i, _)| i)))
        .collect();
    let runs = runs_of(&labs);
    if runs.len() < 2 {
        return Reading::OneLevel;
    }
    if runs.len() > MAX_JOINS {
        let at = runs
            .iter()
            .map(|r| format!("({:.2}, {:.2})", pts[r.start].x, pts[r.start].y))
            .collect::<Vec<_>>()
            .join(", ");
        return Reading::Defeated(format!(
            "the loop crosses the part's own surface {} times, at {at}: it is not a step under the loop but a surface the raster cannot settle on, so no piece of it can be given one depth",
            runs.len()
        ));
    }
    // The crossing between each pair of neighbouring runs, placed by bisection to well inside a
    // micron — the mask cannot put it closer than a cell, but the reading can.
    let mut joins: Vec<P2> = Vec::with_capacity(runs.len());
    for k in 0..runs.len() {
        let a = &runs[k];
        let b = &runs[(k + 1) % runs.len()];
        let (pa, pb) = (pts[a.end], pts[b.start]);
        match crossing(part, pa, pb, cell, requested_z, a.label.and_then(|b| bands.get(b).copied())) {
            Some(p) => joins.push(p),
            None => {
                return Reading::Defeated(format!(
                    "the surface under the loop changes twice within one sampling step between ({:.2}, {:.2}) and ({:.2}, {:.2}) mm, so the join between those two segments cannot be placed",
                    pa.x, pa.y, pb.x, pb.y
                ));
            }
        }
    }
    // A piece is one run plus the two joins that bound it, so the pieces meet exactly.
    let mut pieces: Vec<Piece> = Vec::with_capacity(runs.len());
    for k in 0..runs.len() {
        let run = &runs[k];
        let before = joins[(k + runs.len() - 1) % runs.len()];
        let after = joins[k];
        let mut piece: Vec<P2> = Vec::new();
        piece.push(before);
        let mut i = run.start;
        loop {
            piece.push(pts[i]);
            if i == run.end {
                break;
            }
            i = (i + 1) % pts.len();
        }
        if piece.last().is_none_or(|p| p.dist(after) > 1e-9) {
            piece.push(after);
        }
        let piece = clean(&piece);
        let surface_z = run.label.map(|b| bands[b]);
        let floor_z = surface_z.map_or(requested_z, |z| z.max(requested_z));
        let p = Piece { pts: piece, floor_z, surface_z };
        if p.length_mm() < MIN_PIECE_MM {
            return Reading::Defeated(format!(
                "the loop crosses the part's own surface twice within {:.2} mm — at ({:.2}, {:.2}) mm and again at ({:.2}, {:.2}) mm — so the piece between them is shorter than any cutter can be entered into ({MIN_PIECE_MM:.1} mm)",
                p.length_mm(),
                before.x,
                before.y,
                after.x,
                after.y
            ));
        }
        pieces.push(p);
    }
    Reading::Split(Split { pieces, joins })
}

/// One maximal stretch of samples that read the same.
struct Run {
    label: Option<usize>,
    start: usize,
    end: usize,
}

/// The part's own surface under `p`, or `None` where nothing there is the part — or where the only
/// material there stands below the floor being asked for, which the cut cannot enter either.
fn surface_under(part: &cam_verify::Target, p: P2, cell: f64, requested_z: f64) -> Option<f64> {
    // The **highest** surface within a cell of the point: the cutter is a disc, and the shallowest
    // reading in its own footprint is the one a one-depth cut has to stop at.
    let mut hi = f64::NEG_INFINITY;
    for dx in [-cell, 0.0, cell] {
        for dy in [-cell, 0.0, cell] {
            let z = part.at(p.x + dx, p.y + dy);
            if z.is_finite() && z > hi {
                hi = z;
            }
        }
    }
    (hi.is_finite() && hi > requested_z + 1e-9).then_some(hi)
}

/// Group the readings into the surfaces under the loop, each named by its shallowest cell.
fn bands_of(raw: &[Option<f64>]) -> Vec<f64> {
    let mut zs: Vec<f64> = raw.iter().filter_map(|z| *z).collect();
    if zs.is_empty() {
        return Vec::new();
    }
    zs.sort_by(f64::total_cmp);
    let mut bands: Vec<f64> = Vec::new();
    for z in zs {
        match bands.last_mut() {
            // The group's representative is its highest reading: a piece stops on the shallowest
            // cell of the surface it crosses, never on the deepest.
            Some(last) if z - *last <= BAND_MM => *last = last.max(z),
            _ => bands.push(z),
        }
    }
    bands
}

/// The maximal cyclic stretches of equal label.
fn runs_of(labs: &[Option<usize>]) -> Vec<Run> {
    let n = labs.len();
    if n == 0 {
        return Vec::new();
    }
    // Break the cycle at the first place the label changes, so the walk can be linear.
    let mut start_of_walk = 0;
    for i in 0..n {
        if labs[i] != labs[(i + 1) % n] {
            start_of_walk = (i + 1) % n;
            break;
        }
    }
    let mut runs: Vec<Run> = Vec::new();
    let mut i = 0;
    while i < n {
        let at = (start_of_walk + i) % n;
        let label = labs[at];
        let mut len = 1;
        while len < n && labs[(start_of_walk + i + len) % n] == label {
            len += 1;
        }
        runs.push(Run {
            label,
            start: at,
            end: (at + len - 1) % n,
        });
        i += len;
    }
    runs
}

/// Place the crossing between `a` and `b` by bisection on the same reading.
///
/// `inside_z` is the surface the run ending at `a` was grouped on; a reading within half a band of
/// it is still on that run's side of the crossing.
fn crossing(part: &cam_verify::Target, a: P2, b: P2, cell: f64, requested_z: f64, inside_z: Option<f64>) -> Option<P2> {
    let d = b.dist(a);
    if d <= 1e-12 {
        return None;
    }
    let at = |t: f64| P2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    let same = |t: f64| match (inside_z, surface_under(part, at(t), cell, requested_z)) {
        (None, None) => true,
        (None, Some(_)) | (Some(_), None) => false,
        (Some(want), Some(z)) => (z - want).abs() <= 0.5 * BAND_MM,
    };
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    if !same(0.0) {
        // The reading at `a` does not even reproduce itself: the sampler is too coarse to place
        // this crossing, and the caller says so.
        return None;
    }
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if same(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    // Confirmed: the far end must read differently, or there was no crossing to place.
    if same(1.0) {
        return None;
    }
    let t = 0.5 * (lo + hi);
    if d * (hi - lo) > 0.01 {
        return None;
    }
    Some(at(t))
}

/// Resample a closed ring at roughly `step` spacing, keeping every original corner. A stair-step
/// trace has far more points than the spacing needs, and a coarse polygon far fewer.
fn resample(ring: &[P2], step: f64) -> Vec<P2> {
    let n = ring.len();
    let mut out: Vec<P2> = Vec::with_capacity(n * 2);
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        out.push(a);
        let d = a.dist(b);
        if d > step {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
            let count = (d / step).floor() as usize;
            for k in 1..count {
                #[allow(clippy::cast_precision_loss)]
                let t = k as f64 / count as f64;
                out.push(P2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t));
            }
        }
        if out.len() > MAX_SAMPLES {
            break;
        }
    }
    out.truncate(MAX_SAMPLES);
    clean(&out)
}

fn clean(ring: &[P2]) -> Vec<P2> {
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

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat surface over a rectangle of the blank, as the two up-facing triangles a raster needs.
    fn slab(tris: &mut Vec<[[f64; 3]; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z: f64) {
        let q = [[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]];
        tris.push([q[0], q[1], q[2]]);
        tris.push([q[0], q[2], q[3]]);
    }

    fn target(size: [f64; 3], tris: &[[[f64; 3]; 3]]) -> cam_verify::Target {
        cam_verify::Target::build(tris, size, 0.2).expect("a raster of the fixture").0
    }

    /// A loop round most of a 20 × 20 blank, so it crosses the middle of the fixture.
    fn ring(r: f64) -> Vec<P2> {
        (0..240)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let a = i as f64 / 240.0 * std::f64::consts::TAU;
                P2::new(r * a.cos(), r * a.sin())
            })
            .collect()
    }

    /// **Two levels under one loop**: the loop is cut in two pieces, each stopping on the surface
    /// it crosses, and the joins are where the surface changes.
    #[test]
    fn a_loop_over_two_levels_is_split_where_the_surface_steps() {
        let mut tris = Vec::new();
        slab(&mut tris, -10.0, 0.0, -10.0, 10.0, -2.0);
        slab(&mut tris, 0.0, 10.0, -10.0, 10.0, -6.0);
        let target = target([20.0, 20.0, 10.0], &tris);
        let reading = split(&ring(8.0), &target, -9.0, target.cell_mm);
        let split = match reading {
            Reading::Split(s) => s,
            other => panic!("the loop crosses a step and has to split: {other:?}"),
        };
        assert_eq!(split.pieces.len(), 2, "two levels, two pieces: {split:?}");
        assert_eq!(split.joins.len(), 2);
        for join in &split.joins {
            assert!(join.x.abs() <= 0.5, "both joins sit on the step at x = 0, within the raster's own cell: {join:?}");
        }
        let mut depths: Vec<f64> = split.pieces.iter().map(Piece::depth_mm).collect();
        depths.sort_by(f64::total_cmp);
        assert!((depths[0] - 2.0).abs() < 0.1 && (depths[1] - 6.0).abs() < 0.1, "each piece stops on its own surface: {depths:?}");
        // And the sentence names the segments and the joins, because it is what the sheet prints.
        let words = split.words();
        assert!(words.contains("2 segments"), "{words}");
        assert!(words.contains("stops on the part's own surface") || words.contains("stopping on the part's own surface"), "{words}");
    }

    /// **Nothing under one side of the loop**: that piece runs to the floor that was asked for —
    /// there is no part there to protect and stopping short would leave the part held by a sliver.
    #[test]
    fn the_piece_over_air_runs_to_the_floor_that_was_asked_for() {
        let mut tris = Vec::new();
        slab(&mut tris, -10.0, 0.0, -10.0, 10.0, -2.0);
        let target = target([20.0, 20.0, 10.0], &tris);
        let split = match split(&ring(8.0), &target, -9.0, target.cell_mm) {
            Reading::Split(s) => s,
            other => panic!("half the loop is over air and half over material: {other:?}"),
        };
        assert_eq!(split.pieces.len(), 2, "{split:?}");
        let air = split.pieces.iter().find(|p| p.surface_z.is_none()).expect("one piece is over air");
        let part = split.pieces.iter().find(|p| p.surface_z.is_some()).expect("one piece is over the part");
        assert!((air.depth_mm() - 9.0).abs() < 1e-9, "the air piece runs to the floor asked for: {}", air.depth_mm());
        assert!((part.depth_mm() - 2.0).abs() < 0.1, "the part piece stops on the surface: {}", part.depth_mm());
    }

    /// **One level under the whole loop** is cut as it was given — no pieces, no joins, and the
    /// caller's own plan stands.
    #[test]
    fn a_loop_over_one_flat_surface_is_not_split_at_all() {
        let mut tris = Vec::new();
        slab(&mut tris, -10.0, 10.0, -10.0, 10.0, -2.0);
        let target = target([20.0, 20.0, 10.0], &tris);
        assert_eq!(split(&ring(8.0), &target, -2.0, target.cell_mm), Reading::OneLevel);
    }

    /// **A surface the loop crosses more times than a cutter can be entered is refused, and the
    /// refusal says how many crossings and where.** Never a silent cut at one depth.
    #[test]
    fn a_surface_that_crosses_the_loop_too_often_is_refused_by_its_crossings() {
        let mut tris = Vec::new();
        // A washboard: 1 mm stripes, alternating 3 mm deep and 1 mm deep, right across the blank.
        let mut k = 0;
        let mut x = -10.0_f64;
        while x < 10.0 {
            let nx = (x + 1.0).min(10.0);
            let z = if k % 2 == 0 { -4.0 } else { -2.0 };
            slab(&mut tris, x, nx, -10.0, 10.0, z);
            x = nx;
            k += 1;
        }
        let target = target([20.0, 20.0, 10.0], &tris);
        match split(&ring(8.0), &target, -6.0, target.cell_mm) {
            Reading::Defeated(why) => {
                assert!(why.contains("crosses the part's own surface"), "{why}");
                assert!(why.contains("times"), "{why}");
            }
            other => panic!("a washboard cannot be cut in one depth or in a few pieces: {other:?}"),
        }
    }
}
