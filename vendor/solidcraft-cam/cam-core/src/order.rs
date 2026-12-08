//! Ordering features so the machine spends its air moves on chips, not travel.
//!
//! Greedy nearest-neighbour from the current position. Not optimal — a real TSP solver
//! would shave a few percent off a job with hundreds of holes — but it is O(n²), exact
//! for the common cases (3-30 features), and never worse than input order.

use crate::geom::P2;

/// Visit order over `points`, starting from `start` (or the first point when `None`).
///
/// Ties break towards the lower index, so the output is deterministic.
pub fn nearest_neighbour_order(start: Option<P2>, points: &[P2]) -> Vec<usize> {
    let mut remaining: Vec<usize> = (0..points.len()).collect();
    let mut out = Vec::with_capacity(points.len());
    let mut cur = start;
    while !remaining.is_empty() {
        let Some(first) = remaining.first().copied() else {
            break;
        };
        let (best_pos, best_idx) = match cur {
            None => (0usize, first),
            Some(c) => {
                let mut best = (0usize, first);
                let mut best_d = f64::INFINITY;
                for (pos, idx) in remaining.iter().enumerate() {
                    let d = points.get(*idx).map_or(f64::INFINITY, |p| p.dist(c));
                    if d < best_d {
                        best_d = d;
                        best = (pos, *idx);
                    }
                }
                best
            }
        };
        remaining.remove(best_pos);
        out.push(best_idx);
        cur = points.get(best_idx).copied();
    }
    out
}

/// Reorder `items` by nearest-neighbour over `key`.
pub fn order_by<T, F>(start: Option<P2>, items: Vec<T>, key: F) -> Vec<T>
where
    F: Fn(&T) -> P2,
{
    let pts: Vec<P2> = items.iter().map(&key).collect();
    let order = nearest_neighbour_order(start, &pts);
    let mut slots: Vec<Option<T>> = items.into_iter().map(Some).collect();
    let mut out = Vec::with_capacity(slots.len());
    for i in order {
        if let Some(slot) = slots.get_mut(i) {
            if let Some(item) = slot.take() {
                out.push(item);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn visits_the_closest_point_first() {
        let pts = vec![
            P2::new(100.0, 0.0),
            P2::new(10.0, 0.0),
            P2::new(20.0, 0.0),
        ];
        let order = nearest_neighbour_order(Some(P2::ORIGIN), &pts);
        assert_eq!(order, vec![1, 2, 0]);
    }

    #[test]
    fn starts_at_index_zero_without_a_start_point() {
        let pts = vec![P2::new(5.0, 5.0), P2::new(1.0, 1.0)];
        assert_eq!(nearest_neighbour_order(None, &pts), vec![0, 1]);
    }

    #[test]
    fn empty_input_is_fine() {
        assert!(nearest_neighbour_order(Some(P2::ORIGIN), &[]).is_empty());
    }

    #[test]
    fn reorders_owned_items() {
        let items = vec!["far", "near", "mid"];
        let pts = [P2::new(100.0, 0.0), P2::new(1.0, 0.0), P2::new(10.0, 0.0)];
        let out = order_by(Some(P2::ORIGIN), items, |s: &&str| {
            match *s {
                "far" => pts[0],
                "near" => pts[1],
                _ => pts[2],
            }
        });
        assert_eq!(out, vec!["near", "mid", "far"]);
    }
}