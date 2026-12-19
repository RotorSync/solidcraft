//! A periodic, piecewise-constant schedule in cutter-centre arc length.
//! Keep the loop intact until its signed turns have been classified.
use crate::geom::P2;

/// Tangent pre-cut across a material-wrapping turn. The loop returns to
/// the first tangency so the original wall is still finished exactly once.
pub(super) fn peel(pts: &[P2], side: f64, r: f64) -> Option<(P2, P2, P2)> {
    let &[a, p, b, ..] = pts else { return None };
    let u = (p - a).unit();
    let mut w = (b - p).unit();
    if -side * u.cross(w) < 1e-5 {
        return None;
    }
    // Recover the virtual apex of a sampled fillet from its two
    // tangents. A sharp vertex is the same construction with p == q.
    let mut q = p;
    let mut out = p.dist(b);
    for pair in pts[2..].windows(2) {
        let next = (pair[1] - pair[0]).unit();
        if -side * w.cross(next) < 1e-5 || p.dist(pair[0]) > 2.8 * r
            || out > r || u.dot(next) < -0.85 || -side * u.cross(next) <= 0.0
        {
            break;
        }
        q = pair[0];
        w = next;
        out = q.dist(pair[1]);
    }
    let sin = -side * u.cross(w);
    let cos = u.dot(w);
    if sin < 0.15 || cos < -0.85 {
        return None;
    }
    let k = sin / (1.0 + cos);
    let before = (q - p).cross(w) / u.cross(w);
    let after = u.cross(q - p) / u.cross(w);
    let path_radius = before.max(after) / k;
    if path_radius > 1.4 * r || before.min(after) < -1e-6
        || (p == q && cos > 0.7 && a.dist(b) > 2.0 * sin * 1.4 * r)
    {
        return None;
    }
    let trim = ((path_radius + 0.4 * r) * k).min(before + 0.45 * p.dist(a)).min(after + 0.45 * out);
    let radius = trim / k;
    if radius < 0.1 || trim - before.max(after) < 0.05
        || (radius - path_radius) * ((1.0 + k * k).sqrt() - 1.0) < 0.005
    {
        return None;
    }
    let start = p - u * (trim - before);
    Some((start, q + w * (trim - after), start - u.perp() * (side * radius)))
}

#[derive(Default)]
pub(super) struct Schedule {
    total: f64,
    changes: Vec<(f64, f64)>,
}

impl Schedule {
    /// A missing minimum disables modulation. Rates are based on this ring's active feed.
    pub fn new(pts: &[P2], left: bool, r: f64, base: f64, minimum: Option<f64>) -> Self {
        let Some(minimum) = minimum.filter(|m| m.is_finite() && *m < base) else {
            return Self::default();
        };
        if pts.len() < 3 || r <= 0.0 || !r.is_finite() {
            return Self::default();
        }
        let mut vertices = Vec::new();
        let mut total = 0.0;
        for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
            let len = a.dist(*b);
            if len > 1e-9 {
                vertices.push((total, *a, *b, len));
                total += len;
            }
        }
        if vertices.len() < 3 || !total.is_finite() {
            return Self::default();
        }
        let at = |s: f64| {
            let d = s.rem_euclid(total);
            let i = vertices.partition_point(|v| v.0 <= d).saturating_sub(1);
            let (start, a, b, len) = vertices[i];
            a.lerp(b, (d - start) / len)
        };
        let side = if left { 1.0 } else { -1.0 };
        let h = (0.5 * r).min(total / 6.0);
        let mut events = Vec::new();
        let turns = vertices.iter().enumerate().map(|(i, &(s, p, next, _))| {
            let previous = vertices[(i + vertices.len() - 1) % vertices.len()].1;
            (s, p, (p - previous).unit().cross((next - p).unit()) * side)
        });
        // A short land can end at a convex nose before the slowdown expires.
        // Bound both the curvature probe and the rate change at that turn.
        let convex: Vec<_> = turns.clone().filter(|v| v.2 > 1e-9).map(|v| v.0).collect();
        for (s, p, turn) in turns {
            if turn >= -1e-9 {
                continue;
            }
            let mut before = r.min(total * 0.5);
            let mut after = (0.5 * r).min(total * 0.5);
            if !convex.is_empty() {
                let i = convex.partition_point(|&d| d < s);
                let prev = convex[(i + convex.len() - 1) % convex.len()];
                let next = convex[i % convex.len()];
                before = before.min((s - prev).rem_euclid(total));
                after = after.min((next - s).rem_euclid(total));
            }
            let probe = h.min(before).min(after);
            let a = p - at(s - probe);
            let b = at(s + probe) - p;
            let sine = -side * a.unit().cross(b.unit());
            if sine <= 1e-6 {
                continue;
            }
            let radius = (a + b).norm() / (2.0 * sine);
            let bucket = ((radius / (radius + r) * 20.0).round() as usize).clamp(7, 20);
            if bucket == 20 {
                continue;
            }
            // Unroll neighbours across the seam, then sweep by distance. The
            // slowest overlapping interval wins, independent of vertex order.
            for d in [s - total, s, s + total] {
                let lo = (d - before).max(0.0);
                let hi = (d + after).min(total);
                if hi > lo {
                    events.push((lo, bucket, 1i32));
                    events.push((hi, bucket, -1));
                }
            }
        }
        events.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut counts = [0i32; 20];
        let mut changes = vec![(0.0, base)];
        let mut iter = events.into_iter().peekable();
        while let Some((s, k, delta)) = iter.next() {
            counts[k] += delta;
            if iter.peek().is_some_and(|e| e.0 - s < 1e-8) {
                continue;
            }
            let bucket = counts.iter().position(|&n| n > 0).unwrap_or(20);
            let rate = if bucket == 20 {
                base
            } else {
                (base * bucket as f64 / 20.0).max(minimum)
            };
            if s < 1e-8 {
                changes[0].1 = rate;
            } else if s < total - 1e-8 && changes.last().is_some_and(|v| v.1 != rate) {
                changes.push((s, rate));
            }
        }
        if changes.len() == 1 && changes[0].1 == base {
            return Self::default();
        }
        // Treat a nominal gap shorter than one tool radius as part of the
        // same corner. Work cyclically so moving the seam cannot split it.
        Self { total, changes: bridge_short_runs(&changes, total, r, base) }
    }

    pub fn active(&self) -> bool {
        !self.changes.is_empty()
    }

    /// Split at rate transitions only. A caller supplies a single lap or less.
    pub fn spans(&self, start: f64, end: f64, base: f64) -> Vec<(f64, f64, f64)> {
        if !self.active() {
            return vec![(start, end, base)];
        }
        let mut out = Vec::new();
        let offset = start - start.rem_euclid(self.total);
        let mut last = start;
        let mut rate = base;
        for lap in [offset, offset + self.total, offset + 2.0 * self.total] {
            for &(s, f) in &self.changes {
                let d = lap + s;
                if d >= end - 1e-8 {
                    break;
                }
                if d > last + 1e-8 && rate != f {
                    out.push((last, d, rate));
                    last = d;
                }
                rate = f;
            }
        }
        out.push((last, end, rate));
        out
    }
}

/// Merge immersion changes on an open, continuous cutting path. Unlike
/// periodic corners, the far end may be on a different level entirely.
pub fn transition_zones(events: &[f64], length: f64, radius: f64) -> Vec<(f64, f64)> {
    let mut zones: Vec<(f64, f64)> = Vec::new();
    for &at in events {
        let lo = (at - radius).max(0.);
        let hi = (at + 0.5 * radius).min(length);
        if let Some(last) = zones.last_mut().filter(|last| lo - last.1 < radius) {
            last.1 = last.1.max(hi);
        } else if lo < hi {
            zones.push((lo, hi));
        }
    }
    zones
}

#[test]
fn wave14_transition_hysteresis_is_local() {
    assert_eq!(transition_zones(&[3., 3.1, 5., 12.], 15., 1.), [(2., 5.5), (11., 12.5)]);
}

fn bridge_short_runs(changes: &[(f64, f64)], total: f64, radius: f64, base: f64) -> Vec<(f64, f64)> {
    let mut zones: Vec<(f64, f64, f64)> = Vec::new();
    for (i, &(lo, rate)) in changes.iter().enumerate() {
        if rate >= base {
            continue;
        }
        let hi = changes.get(i + 1).map_or(total, |c| c.0);
        if let Some(last) = zones.last_mut().filter(|last| lo - last.1 < radius) {
            last.1 = hi;
            last.2 = last.2.min(rate);
        } else {
            zones.push((lo, hi, rate));
        }
    }
    if let Some((first, last)) = zones.first().zip(zones.last()).filter(|(first, last)| total - last.1 + first.0 < radius) {
        let slow = first.2.min(last.2);
        if let Some(head) = zones.first_mut() {
            *head = (0.0, head.1, slow);
        }
        if let Some(tail) = zones.last_mut() {
            *tail = (tail.0, total, slow);
        }
    }
    // Leave at least half a radius between changes. Every remaining
    // nominal gap is at least one radius, so extending a short zone cannot
    // erase the next slow span. Count a split seam as one physical span.
    let seam = zones.first().zip(zones.last()).filter(|(a, b)| a.0 == 0.0 && b.1 == total).map_or(0.0, |(_, b)| total - b.0);
    let mut wrap = None;
    for (lo, hi, rate) in &mut zones {
        if *hi == total && seam > 0.0 {
            continue;
        }
        let start = if *lo == 0.0 { -seam } else { *lo };
        *hi = hi.max(start + 0.5 * radius);
        if *hi > total {
            wrap = Some((*hi - total, *rate));
            *hi = total;
        }
    }
    let mut out = vec![(0.0, base)];
    if let Some((end, rate)) = wrap {
        out[0].1 = rate;
        out.push((end, base));
    }
    for (lo, hi, rate) in zones {
        if lo == 0.0 {
            out[0].1 = rate;
        } else {
            out.push((lo, rate));
        }
        if hi < total {
            out.push((hi, base));
        }
    }
    out
}

/// Length of restricted wall travel per lap, local width in cutter diameters
/// and the slowest unconstrained feed factor. Probe both sides of the offset
/// path so a wide basin cannot hide a connecting slot. Length is a screening
/// estimate, never a clearance certificate.
pub fn pocket_exposure(region: &crate::region::Region, diameter: f64) -> Option<(f64, f64, f64)> {
    if !diameter.is_finite() || diameter <= 0.0 {
        return None;
    }
    let r = diameter / 2.0;
    let centres = region.try_inflate(-r).ok()?;
    let mut length = 0.0;
    let mut width = 2.0_f64;
    let mut factor = 1.0_f64;
    // Bound work on very complex imported boundaries.
    let mut remaining = 8192usize;
    for (i, ring) in centres.loops().iter().enumerate() {
        let ccw = crate::geom::polygon_signed_area(ring) > 0.0;
        let schedule = Schedule::new(ring, centres.is_hole(i) == ccw, r, 1.0, Some(0.0));
        for (_, f) in schedule.changes {
            factor = factor.min(f);
        }
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            let len = a.dist(b);
            if len <= 1e-8 {
                continue;
            }
            let count = (len / diameter).ceil() as usize;
            remaining = remaining.checked_sub(count)?;
            let normal = (b - a).unit().perp();
            for k in 0..count {
                let p = a.lerp(b, (k as f64 + 0.5) / count as f64);
                for w in [1.25, 1.5, 2.0] {
                    let across = normal * ((w - 0.5) * diameter + 1e-6);
                    if !region.contains(p + across) && !region.contains(p - across) {
                        length += len / count as f64;
                        width = width.min(w);
                        break;
                    }
                }
            }
        }
    }
    (length > 0.0).then_some((length, width, factor))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wave5_short_speed_recoveries_merge_across_the_seam() {
        let short = [(0., 800.), (9.8, 516.), (9.9, 800.)];
        let runs = bridge_short_runs(&short, 10., 2., 800.);
        assert_eq!(runs.len(), 3);
        assert_eq!(runs[0], (0., 516.));
        assert!((runs[1].0 - 0.8).abs() < 1e-8);
        let raw = [(0., 800.), (0.15, 516.), (0.3, 800.), (0.45, 490.), (1., 800.), (8., 516.), (9.9, 800.)];
        assert_eq!(bridge_short_runs(&raw, 10., 1.5, 800.), vec![(0., 490.), (1., 800.), (8., 490.)]);
    }

    #[test]
    fn adjacent_convex_turn_ends_the_slowdown() {
        let profile = [(0., 0.), (8., 0.), (8., 5.), (8.5, 5.), (8.5, 10.), (0., 10.)].map(|(x, y)| P2::new(x, y));
        let schedule = Schedule::new(&profile, true, 2., 100., Some(0.));
        assert_eq!(schedule.spans(12., 14., 100.), vec![(12., 13.5, 35.), (13.5, 14., 100.)]);
    }

    #[test]
    fn round_od_and_density_independent_long_walls() {
        for n in [64, 256, 1024] {
            let circle: Vec<_> = (0..n).map(|k| P2::polar(5.0, std::f64::consts::TAU * f64::from(k) / f64::from(n))).collect();
            assert!(!Schedule::new(&circle, true, 2.0, 100.0, Some(0.0)).active());
            let inner = Schedule::new(&circle, false, 2.0, 100.0, Some(0.0));
            assert_eq!(inner.changes, vec![(0.0, 70.0)]);
            let mut line: Vec<_> = (0..=n).map(|k| P2::new(100.0 * f64::from(k) / f64::from(n), 0.0)).collect();
            line.extend([P2::new(100.0, 100.0), P2::new(0.0, 100.0)]);
            let s = Schedule::new(&line, false, 2.0, 100.0, Some(40.0));
            assert_eq!(s.spans(10.0, 110.0, 100.0), vec![(10.0, 98.0, 100.0), (98.0, 101.0, 40.0), (101.0, 110.0, 100.0)]);
        }
    }
}

#[cfg(test)]
#[test]
fn wave9_local_neck_exposure_survives_a_wide_basin() {
    let outline = [(0.,0.), (20.,0.), (20.,8.), (40.,8.), (40.,12.), (20.,12.), (20.,20.), (0.,20.)];
    let region = crate::region::Region::new(vec![outline.iter().map(|&(x,y)| P2::new(x,y)).collect()]);
    let (length, width, factor) = pocket_exposure(&region, 3.).unwrap();
    assert!(length > 25. && width <= 1.5 && (0.35..1.).contains(&factor));
}
