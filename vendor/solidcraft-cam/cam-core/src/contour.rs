//! Chaining loose DXF primitives into closed contours.

use crate::geom::{Prim, P2, POINT_EPS};

/// Default tolerance for "these endpoints meet", mm.
pub const JOIN_TOL: f64 = 1e-3;

/// Loose primitives that could not be closed are snapped shut if the gap is smaller than
/// this; anything wider is reported and dropped.
pub const CLOSE_TOL: f64 = 0.05;

use crate::geom::Contour;

pub struct Chained {
    pub contours: Vec<Contour>,
    pub warnings: Vec<String>,
}

/// Chain primitives end-to-start into closed contours.
///
/// DXF entities arrive in no particular order and with no particular direction: a
/// rectangle can be four lines emitted in the order 3, 1, 4, 2 with two of them reversed.
/// This walks them into loops. Open chains are reported rather than silently ignored,
/// because a "closed" contour that is not closed is the difference between a part and a
/// scrapped block.
pub fn chain(prims: Vec<Prim>, tol: f64) -> Chained {
    let mut warnings = Vec::new();
    let prims: Vec<Prim> = prims.into_iter().filter(|p| !p.is_degenerate()).collect();
    let mut used = vec![false; prims.len()];
    let mut contours = Vec::new();

    for seed in 0..prims.len() {
        if used.get(seed).copied().unwrap_or(true) {
            continue;
        }
        let Some(seed_prim) = prims.get(seed).copied() else {
            continue;
        };
        let mut chain: Vec<Prim> = vec![seed_prim];
        if let Some(slot) = used.get_mut(seed) {
            *slot = true;
        }

        // Extend forwards from the chain's end, then backwards from its start.
        while let Some(end) = chain.last().map(Prim::end) {
            match take_match(&prims, &mut used, end, tol) {
                Some(prim) => chain.push(prim),
                None => break,
            }
        }
        while let Some(start) = chain.first().map(Prim::start) {
            match take_match(&prims, &mut used, start, tol) {
                Some(prim) => chain.insert(0, prim.reverse()),
                None => break,
            }
        }

        let start = chain.first().map_or(P2::ORIGIN, Prim::start);
        let end = chain.last().map_or(P2::ORIGIN, Prim::end);
        let gap = start.dist(end);
        if gap <= tol {
            contours.push(Contour {
                prims: chain,
                closed: true,
            });
        } else if gap <= CLOSE_TOL {
            let mut chain = chain;
            chain.push(Prim::line(end, start));
            warnings.push(format!("closed a {gap:.4} mm gap to make a contour closed"));
            contours.push(Contour {
                prims: chain,
                closed: true,
            });
        } else {
            // Try the other end: the chain may have been walked in the wrong direction
            // from a seed in the middle of a loop, which is fine, so this is only reachable
            // for genuinely open geometry.
            warnings.push(format!(
                "dropped an open chain of {} entities, gap {:.3} mm at the ends",
                chain.len(),
                gap
            ));
        }
    }

    Chained { contours, warnings }
}

/// Find and consume an unused primitive whose start or end coincides with `target`,
/// reversed as needed so that it *starts* at `target`.
fn take_match(prims: &[Prim], used: &mut [bool], target: P2, tol: f64) -> Option<Prim> {
    let tol = tol.max(POINT_EPS);
    for (i, prim) in prims.iter().enumerate() {
        if used.get(i).copied().unwrap_or(true) {
            continue;
        }
        if prim.start().dist(target) <= tol {
            if let Some(u) = used.get_mut(i) {
                *u = true;
            }
            return Some(*prim);
        }
    }
    for (i, prim) in prims.iter().enumerate() {
        if used.get(i).copied().unwrap_or(true) {
            continue;
        }
        if prim.end().dist(target) <= tol {
            if let Some(u) = used.get_mut(i) {
                *u = true;
            }
            return Some(prim.reverse());
        }
    }
    None
}

/// Arc from a polyline segment with a DXF `bulge` (`tan(Δ/4)`, positive = CCW).
pub fn bulge_prim(a: P2, b: P2, bulge: f64) -> Prim {
    let chord = b - a;
    let d = chord.norm();
    if bulge.abs() < 1e-12 || d < POINT_EPS {
        return Prim::line(a, b);
    }
    // A positive bulge bulges to the right of a -> b, which is the -90° normal.
    let normal = P2::new(chord.y, -chord.x).unit();
    let mid = a.lerp(b, 0.5);
    let through = mid + normal * (bulge * d / 2.0);
    match crate::geom::Arc::through(a, through, b) {
        Some(arc) if arc.r.is_finite() => Prim::Arc(arc),
        _ => Prim::line(a, b),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{polygon_signed_area, Arc};

    #[test]
    fn four_lines_in_arbitrary_order_and_direction_chain_into_a_square() {
        let pts = [
            P2::new(0.0, 0.0),
            P2::new(10.0, 0.0),
            P2::new(10.0, 10.0),
            P2::new(0.0, 10.0),
        ];
        let prims = vec![
            Prim::line(pts[2], pts[1]), // reversed
            Prim::line(pts[0], pts[1]),
            Prim::line(pts[3], pts[0]),
            Prim::line(pts[2], pts[3]),
        ];
        let out = chain(prims, JOIN_TOL);
        assert_eq!(out.contours.len(), 1, "warnings: {:?}", out.warnings);
        let c = &out.contours[0];
        assert!(c.closed);
        assert!((c.area() - 100.0).abs() < 1e-9);
        // Every primitive runs head to tail.
        for w in c.prims.windows(2) {
            assert!(w[0].end().approx(w[1].start()));
        }
    }

    #[test]
    fn a_small_gap_is_closed_and_a_large_one_is_reported() {
        let prims = vec![
            Prim::line(P2::new(0.0, 0.0), P2::new(10.0, 0.0)),
            Prim::line(P2::new(10.0, 0.0), P2::new(10.0, 10.0)),
            // A 0.01 mm gap: too big for JOIN_TOL, small enough to be snapped shut.
            Prim::line(P2::new(10.0, 10.0), P2::new(0.0, 10.01)),
            Prim::line(P2::new(0.0, 10.0), P2::new(0.0, 0.0)),
        ];
        let out = chain(prims, JOIN_TOL);
        assert_eq!(out.contours.len(), 1);
        assert!(out.contours[0].closed);
        assert!(out.warnings.iter().any(|w| w.contains("gap")));

        let open = vec![
            Prim::line(P2::new(0.0, 0.0), P2::new(10.0, 0.0)),
            Prim::line(P2::new(10.0, 0.0), P2::new(10.0, 10.0)),
        ];
        let out = chain(open, JOIN_TOL);
        assert!(out.contours.is_empty());
        assert!(out.warnings.iter().any(|w| w.contains("open chain")));
    }

    #[test]
    fn arc_and_lines_mix_in_one_loop() {
        // Half-disc: a straight diameter plus a 180° arc.
        let a = P2::new(-5.0, 0.0);
        let b = P2::new(5.0, 0.0);
        let arc = Arc::from_degrees(P2::ORIGIN, 5.0, 0.0, 180.0);
        let prims = vec![
            Prim::Arc(arc),
            Prim::line(a, b),
        ];
        let out = chain(prims, JOIN_TOL);
        assert_eq!(out.contours.len(), 1, "{:?}", out.warnings);
        let area = out.contours[0].area();
        assert!(
            // The contour area is measured on a chorded arc, so it sits a hair inside the
            // true half-disc; the gap is the chord tolerance, not an error.
            (area - std::f64::consts::PI * 12.5).abs() < 0.1,
            "area {area}"
        );
    }

    #[test]
    fn bulge_predicates_match_the_dxf_spec() {
        // bulge 1 == a half circle, counter-clockwise, for a left-to-right chord.
        let a = P2::new(0.0, 0.0);
        let b = P2::new(10.0, 0.0);
        let Prim::Arc(arc) = bulge_prim(a, b, 1.0) else {
            panic!("expected an arc");
        };
        assert!((arc.r - 5.0).abs() < 1e-9);
        assert!((arc.sweep - std::f64::consts::PI).abs() < 1e-9);
        assert!((arc.c - P2::new(5.0, 0.0)).norm() < 1e-9);

        // The mirrored bulge is the clockwise half circle.
        let Prim::Arc(arc2) = bulge_prim(a, b, -1.0) else {
            panic!("expected an arc");
        };
        assert!((arc2.sweep + std::f64::consts::PI).abs() < 1e-9);

        // A zero bulge is a line.
        assert!(matches!(bulge_prim(a, b, 0.0), Prim::Line { .. }));
    }

    #[test]
    fn orientation_survives_chaining() {
        let pts = [
            P2::new(0.0, 0.0),
            P2::new(4.0, 0.0),
            P2::new(4.0, 3.0),
            P2::new(0.0, 3.0),
        ];
        let prims: Vec<Prim> = (0..4)
            .map(|i| Prim::line(pts[i], pts[(i + 1) % 4]))
            .collect();
        let out = chain(prims, JOIN_TOL);
        assert!(polygon_signed_area(&out.contours[0].to_polyline(0.01)) > 0.0);
    }
}