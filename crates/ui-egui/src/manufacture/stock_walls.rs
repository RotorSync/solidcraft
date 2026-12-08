//! `manufacture` — the cut stock's walls: the contour the field's steps make, the strips that
//! fill it, and the lip line along the rim. Split out of `stock_surface.rs`.
//!
//! A wall is one continuous face, not a quad per step: the pass before this one drew each step
//! with half a cell of overlap at each end and the overlaps stacked into a comb of teeth along
//! every wall. The contour below is walked from the steps' shared edges, put on the cutter's rim
//! (`Surf::on_rim`), smoothed where it is only sampling, and extruded once.

use super::*;

/// What one frame's wall pass produced, ready to be painted in depth order with the floors.
pub(super) struct Walls {
    /// One (rim, floor, colour) per point of every strip.
    pub(super) pts: Vec<(Pos2, Pos2, Color32)>,
    /// Each strip's first point in `pts` and its length.
    pub(super) strips: Vec<(usize, usize)>,
    /// The paint order's key per face: (nearness, kind, id), kind 0 a floor cell and 1 a strip.
    pub(super) faces: Vec<(f32, u8, u32)>,
    /// The lip lines, one path per rim run.
    pub(super) lip: Vec<Vec<Pos2>>,
    /// Where `SOLIDCRAFT_DUMP_WALL` asked the record of the strips to be written.
    pub(super) dump_path: Option<String>,
    /// `SOLIDCRAFT_DUMP_WALL`'s record of the strips, empty unless that probe is on.
    pub(super) dump: Vec<String>,
}

impl Surf {
    // The boundary between material at one height and material at a lower one, taken as a
    // contour over the drawn field: every step between two cells contributes the edge they
    // share, and both ends of that edge are corners of the same grid, so the steps join end
    // to end into one polyline. Extruded along that polyline the wall is one continuous
    // face. The pass before this one drew each step as a quad of its own, half a cell
    // longer at each end to cover the seams between them; the overlaps stacked up along
    // every wall and along the part's outer profile into a comb of teeth, which is not what
    // a machined edge looks like.
    pub(super) fn chains(&self) -> Vec<Vec<(f32, f32, f32, f32)>> {
        let (cols, rows) = (self.cols, self.rows);
        let h = &self.h;
        let on_rim = |c: f32, r: f32| self.on_rim(c, r);
        const WALL_EPS: f32 = 0.05;
        let cols1 = cols + 1;
        let ncor = cols1 * (rows + 1);
        let corner = |c: usize, r: usize| r * cols1 + c;
        // Up to four wall steps meet at a corner; these are the steps seen from it.
        let mut slots = vec![u32::MAX; ncor * 4];
        let mut deg = vec![0u8; ncor];
        // Corner a, corner b, the depth of the deeper cell (the floor end), the depth of the
        // shallower one (the rim end). Depths are positive downward, so `hi` is the *bottom* of
        // the face and `lo` its top; the comment here said the opposite for a long time.
        let mut edges: Vec<(u32, u32, f32, f32)> = Vec::new();
        {
            let mut add = |a: usize, b: usize, hi: f32, lo: f32| {
                let (da, db) = (deg[a] as usize, deg[b] as usize);
                if da >= 4 || db >= 4 {
                    return;
                }
                let id = edges.len() as u32;
                slots[a * 4 + da] = id;
                slots[b * 4 + db] = id;
                deg[a] += 1;
                deg[b] += 1;
                edges.push((a as u32, b as u32, hi, lo));
            };
            for r in 0..rows {
                for c in 0..cols {
                    let hc = h[r * cols + c];
                    if c + 1 < cols {
                        let hn = h[r * cols + c + 1];
                        if (hc - hn).abs() >= WALL_EPS {
                            let (hi, lo) = if hc > hn { (hc, hn) } else { (hn, hc) };
                            add(corner(c + 1, r), corner(c + 1, r + 1), hi, lo);
                        }
                    }
                    if r + 1 < rows {
                        let hn = h[(r + 1) * cols + c];
                        if (hc - hn).abs() >= WALL_EPS {
                            let (hi, lo) = if hc > hn { (hc, hn) } else { (hn, hc) };
                            add(corner(c, r + 1), corner(c + 1, r + 1), hi, lo);
                        }
                    }
                }
            }
        }
        // Walk the steps into chains. A chain that starts in the middle of a wall is walked
        // both ways, so the wall is one face and one edge line rather than two halves.
        let mut used = vec![false; edges.len()];
        let mut chains: Vec<Vec<(f32, f32, f32, f32)>> = Vec::new();
        for e0 in 0..edges.len() {
            if used[e0] {
                continue;
            }
            used[e0] = true;
            let (a, b) = (edges[e0].0 as usize, edges[e0].1 as usize);
            let mut pts: Vec<(usize, f32, f32)> = vec![(a, edges[e0].2, edges[e0].3)];
            for (start, came_from) in [(b, a), (a, b)] {
                let forward = start == b;
                let (mut k, mut from, mut arrived) = (start, came_from, e0);
                while let Some(next) = wall_next(k, from, arrived, cols1, &edges, &slots, &used) {
                    used[next] = true;
                    let far = wall_far(k, next, &edges);
                    if forward {
                        pts.push((far, edges[next].2, edges[next].3));
                    } else {
                        pts.insert(0, (far, edges[next].2, edges[next].3));
                    }
                    from = k;
                    k = far;
                    arrived = next;
                }
            }
            let mut points: Vec<(f32, f32, f32, f32)> = Vec::with_capacity(pts.len());
            for (k, hi, lo) in pts {
                // The sub-cell contour: the corner the field's step joins is where the grid put
                // it, and the wall belongs on the rim the cutter left between the two cells.
                let (c, r) = on_rim((k % cols1) as f32, (k / cols1) as f32);
                let p = (c, r, hi, lo);
                if let Some(&last) = points.last()
                    && (last.0 - p.0).abs() < 1e-6
                    && (last.1 - p.1).abs() < 1e-6
                {
                    continue;
                }
                // A corner that only rests on the straight line between its neighbours is not a
                // corner: a straight wall is one segment, not one per cell. The depth has to be
                // flat across the whole merged span as well, at *both* ends of it: where a
                // shallow run meets a cliff the wall's lower edge steps down by six millimetres
                // at one grid point, and collapsing that point into a straight run turned the
                // cliff into a long diagonal ramp — the strip then covered only the top corner
                // of the step and the flat top showed through under it as a full-height pale
                // sliver. Keeping the point costs one vertex and keeps the wall on the step.
                if points.len() >= 2 {
                    let n = points.len();
                    let (ax, ay) = (points[n - 2].0, points[n - 2].1);
                    let (bx, by) = (points[n - 1].0, points[n - 1].1);
                    // How far this point stands off the line through the two before it, in cells:
                    // the points now sit on the rim rather than on the grid, so "straight" is a
                    // tolerance and not an exact cross product.
                    let ab = ((bx - ax) * (bx - ax) + (by - ay) * (by - ay)).sqrt().max(1e-6);
                    let straight = ((bx - ax) * (p.1 - ay) - (by - ay) * (p.0 - ax)).abs() / ab < 0.06;
                    let level = (points[n - 2].2 - hi).abs() < 1e-4
                        && (points[n - 2].3 - lo).abs() < 1e-4
                        && (points[n - 1].2 - hi).abs() < 1e-4
                        && (points[n - 1].3 - lo).abs() < 1e-4;
                    if straight && level {
                        points.pop();
                    }
                }
                points.push(p);
            }
            // A detour that comes back to the grid point it left is a slit one cell wide — the
            // width the field samples, which the cutter cannot leave — and extruded the pair of
            // sides is a hair hanging off the wall. Dropped whole.
            if points.len() >= 3 {
                let mut no_slit: Vec<(f32, f32, f32, f32)> = Vec::with_capacity(points.len());
                let mut s = 0;
                while s < points.len() {
                    if s + 2 < points.len() && (points[s].0 - points[s + 2].0).abs() < 0.2 && (points[s].1 - points[s + 2].1).abs() < 0.2 {
                        s += 2;
                        continue;
                    }
                    no_slit.push(points[s]);
                    s += 1;
                }
                points = no_slit;
            }
            // A wall that ends in a one-cell reversal is a lone deep cell beside the face — fur
            // off the height field, not a machined surface — and extruded it hangs off the wall
            // as a hair. A machined wall has no dead end, so the spur is dropped.
            if points.len() >= 3 {
                let mut keep: Vec<(f32, f32, f32, f32)> = Vec::with_capacity(points.len());
                for (i, &p) in points.iter().enumerate() {
                    if i == 0 || i + 1 == points.len() {
                        keep.push(p);
                        continue;
                    }
                    let (ax, ay) = (p.0 - points[i - 1].0, p.1 - points[i - 1].1);
                    let (bx, by) = (points[i + 1].0 - p.0, points[i + 1].1 - p.1);
                    let back = ax * bx + ay * by;
                    let legs = (ax * ax + ay * ay).sqrt() + (bx * bx + by * by).sqrt();
                    if back < 0.0 && legs < 2.5 {
                        continue;
                    }
                    keep.push(p);
                }
                points = keep;
            }
            // A chain no wider than a cell and a half is a lone sample of a grid a tenth of a
            // millimetre across, not a face a cutter can leave; drawn, it is the hair hanging
            // off the wall beside it. The tool is thirty times that wide.
            let (mut x0, mut x1, mut y0, mut y1) = (f32::MAX, f32::MIN, f32::MAX, f32::MIN);
            for &(c, r, _, _) in &points {
                x0 = x0.min(c);
                x1 = x1.max(c);
                y0 = y0.min(r);
                y1 = y1.max(r);
            }
            if points.len() < 2 || (x1 - x0).max(y1 - y0) < 1.5 {
                continue;
            }
            // The 25 % corner cut is gone. It turned the cell-snapped staircase into a diagonal,
            // and it was the thing that left a pale line down the wall: a chamfered corner pulls
            // the curtain a quarter of a cell inside the rim, and since the curtain is vertical
            // the wedge it opens is as tall as the wall — the stock top behind it showed through
            // as a one-pixel light column at every cell, the striping. The contour is on the
            // field's crossing now (`on_rim` above), so there is no tread left to chamfer, and a
            // corner where the depth itself steps is a real corner of a real face and stays.
            // A chain ends where the field steps again, and the chain on the other side of that
            // corner ends there too: two strips meeting at a single point leave a sliver of
            // whatever is behind them, which is the pale dashes hanging off a cut edge. A stride
            // past each open end, along the wall, overlaps the neighbour and seals it.
            let n = points.len();
            let open = (points[0].0 - points[n - 1].0).abs() > 1e-3 || (points[0].1 - points[n - 1].1).abs() > 1e-3;
            if open {
                let (hx, hy) = (points[1].0 - points[0].0, points[1].1 - points[0].1);
                let hl = (hx * hx + hy * hy).sqrt().max(1e-6);
                let (tx, ty) = (points[n - 1].0 - points[n - 2].0, points[n - 1].1 - points[n - 2].1);
                let tl = (tx * tx + ty * ty).sqrt().max(1e-6);
                let head = (points[0].0 - hx / hl * 0.7, points[0].1 - hy / hl * 0.7, points[0].2, points[0].3);
                let tail = (points[n - 1].0 + tx / tl * 0.7, points[n - 1].1 + ty / tl * 0.7, points[n - 1].2, points[n - 1].3);
                points.insert(0, head);
                points.push(tail);
            }
            chains.push(points);
        }
        // Bridge pass. The stride above only covers a counterpart that is a fraction of a cell
        // away; the field steps a whole cell at a time, so the measured contour leaves open ends
        // up to three cells from their counterpart (median 0.7, max 3.1 on the kerf job) and every
        // one of those gaps is a full-height slot of the flat top showing through the strip - the
        // pale sliver hanging off the rim. Meet the neighbour instead of striding past it: extend
        // each open end to the nearest point of a *different* chain when one is close enough that
        // the two are the same step edge. Anything farther is a real edge, not a seam, and is left
        // alone so the strip cannot smear across the floor.
        const BRIDGE: f32 = 4.0;
        let mut meet: Vec<(usize, u8, (f32, f32, f32, f32))> = Vec::new();
        for (ci, pts) in chains.iter().enumerate() {
            let n = pts.len();
            if n < 3 {
                continue;
            }
            let open = (pts[0].0 - pts[n - 1].0).abs() > 1e-3 || (pts[0].1 - pts[n - 1].1).abs() > 1e-3;
            if !open {
                continue;
            }
            for &(which, p) in &[(0u8, pts[0]), (1u8, pts[n - 1])] {
                let mut best = f32::MAX;
                let mut hit = None;
                for (cj, other) in chains.iter().enumerate() {
                    if cj == ci {
                        continue;
                    }
                    for q in other {
                        let d = ((q.0 - p.0) * (q.0 - p.0) + (q.1 - p.1) * (q.1 - p.1)).sqrt();
                        if d < best {
                            best = d;
                            hit = Some(*q);
                        }
                    }
                }
                if let Some(q) = hit.filter(|_| best <= BRIDGE) {
                    meet.push((ci, which, q));
                }
            }
        }
        for (ci, which, q) in meet {
            if which == 0 {
                chains[ci].insert(0, q);
            } else {
                chains[ci].push(q);
            }
        }
        // The strip: one quad per run of the contour, in runs short enough that the painter
        // keeps interleaving the floors it crosses, with the shade read at each contour point: a
        // straight wall is one tone from end to end instead of a cell's tone per cell, which was
        // the other half of the comb.
        //
        chains
    }

    // straight wall is one tone from end to end instead of a cell's tone per cell, which was
    // the other half of the comb.
    //
    pub(super) fn emit(&self, chains: Vec<Vec<(f32, f32, f32, f32)>>) -> Walls {
        let (cols, rows) = (self.cols, self.rows);
        let view = self.view;
        let tone = |depth: f32, s: f32| self.tone(depth, s);
        let point = |c: f32, r: f32, h: f32| self.point(c, r, h);
        let wall_tone = |c: f32, r: f32| self.wall_tone(c, r);
        let strip_depth = |c: f32, r: f32| self.strip_depth(c, r);
        let px_f = |c: f32| self.px_f(c);
        let py_f = |r: f32| self.py_f(r);
        // TEMP (t_3e3ddc35): dump what each strip is painted with, off unless SOLIDCRAFT_DUMP_WALL.
        let dump_wall = std::env::var("SOLIDCRAFT_DUMP_WALL").ok();
        let mut wall_dump: Vec<String> = Vec::new();
        //
        // There is no second pass alongside it. A "skin" of two strips a sixth of a cell either
        // side of the face was added to cover the wedge a chamfered corner leaves; measured on a
        // real job it made the artefact it was meant to hide worse — each extra strip carries a
        // key of its own and a colour taken at its own step's mid depth, so a near-flat step was
        // painted at the stock-top tone *after* the deep wall and read as a pale dash on the wall
        // face. The chamfered corners are sealed by the stride past each open end above.
        const CHUNK: usize = 4;
        let mut faces: Vec<(f32, u8, u32)> = Vec::with_capacity(cols * rows + 64);
        let mut strips: Vec<(usize, usize)> = Vec::new();
        let mut wall_pts: Vec<(Pos2, Pos2, Color32)> = Vec::new();
        let mut lip: Vec<Vec<Pos2>> = Vec::new();
        // The shade along one wall must not step, whatever the field says where the wall turns:
        // a 45 % step confined to one strip is a 1–3 px bright column, which is this card's
        // artefact arriving from the other side. Averaging along the *contour* follows the wall
        // around a corner instead of cutting across it, which is what smoothing on the grid does.
        const SHADE_ARC: usize = 8;
        let wall_s: Vec<Vec<f32>> = chains
            .iter()
            .map(|pts| {
                let raw: Vec<f32> = pts.iter().map(|&(c, r, _, _)| wall_tone(c, r)).collect();
                (0..raw.len())
                    .map(|k| {
                        let lo = k.saturating_sub(SHADE_ARC);
                        let hi = (k + SHADE_ARC).min(raw.len() - 1);
                        let mut sum = 0.0_f32;
                        for v in &raw[lo..=hi] {
                            sum += *v;
                        }
                        sum / (hi - lo + 1) as f32
                    })
                    .collect()
            })
            .collect();
        for (chi_d, points) in chains.iter().enumerate() {
            let mut i = 0;
            while i + 1 < points.len() {
                let end = (i + CHUNK).min(points.len() - 1);
                // A step of a tenth of a millimetre is the tread the sampling left on a ramp,
                // not a face a cutter left: drawn, it is a hairline ripple across a floor.
                let (mut hh, mut ll) = (f32::MIN, f32::MAX);
                for &(_, _, hi, lo) in &points[i..=end] {
                    hh = hh.max(hi);
                    ll = ll.min(lo);
                }
                // A chunk whose whole depth span is a hundredth of a millimetre is a hairline of wall and
                // was dropped outright - which left a slot two to four cells wide with no strip in
                // it, and the flat top showed through as a pale sliver the full height of the wall.
                // 1467 of these fire on the kerf job (5745 cells). Emit it instead: the quad is
                // invisible at any zoom, and it keeps the strip continuous. Only a degenerate chunk
                // with no depth at all is skipped.
                if hh - ll <= 1e-6 {
                    i = end;
                    continue;
                }
                let mid = points[(i + end) / 2];
                // Keyed where the top of the face is, so a wall that stands in front of a floor
                // is painted after it — and so a shallow chunk of fringe along a deep wall, which
                // shares the deep wall's rim, cannot sort in front of it on the strength of a
                // floor it does not have. Depths run downward, so the rim is `lo`; the old key
                // took `hi`, the floor end, and added half a millimetre of nothing on top.
                let near = view.nearness(px_f(mid.0), py_f(mid.1), -f64::from(mid.3));
                let first = wall_pts.len();
                // One shade for the strip, taken from its own two ends, and graded along it only
                // where the strip itself spans more than ten degrees of turn. The points of a
                // strip are a third of a cell apart, so asking the field at each of them was
                // asking the sampling and not the wall, and every fragment answered differently
                // — the 1–2 px columns. A ten-degree turn moves the shade by
                // 0.42 * (1 - cos 10 deg) = 0.006, so a wider span than that is a real corner and
                // is left graded rather than flattened.
                const STRIP_TURN: f32 = 0.0063;
                let s0 = wall_s[chi_d][i];
                let s1 = wall_s[chi_d][end];
                let graded = (s1 - s0).abs() > STRIP_TURN;
                let span = (end - i) as f32;
                let d = strip_depth(mid.0, mid.1);
                let msp = point(mid.0, mid.1, mid.3);
                if dump_wall.is_some() {
                    let t0 = tone(d, 0.5 * (s0 + s1));
                    let p0 = points[i];
                    let p1 = points[end];
                    wall_dump.push(format!(
                        concat!(
                            "chain={chi_d} i={i} end={end} x={x:.1} y={y:.1} d={d:.3} ",
                            "s0={s0:.4} s1={s1:.4} graded={g} c0={c0:.2} r0={r0:.2} ",
                            "c1={c1:.2} r1={r1:.2} hi0={hi0:.3} lo0={lo0:.3} rgb={rr},{gg},{bb}"
                        ),
                        x = msp.x,
                        y = msp.y,
                        g = graded,
                        c0 = p0.0,
                        r0 = p0.1,
                        c1 = p1.0,
                        r1 = p1.1,
                        hi0 = p0.2,
                        lo0 = p0.3,
                        rr = t0.r(),
                        gg = t0.g(),
                        bb = t0.b(),
                        chi_d = chi_d,
                        i = i,
                        end = end,
                        d = d,
                        s0 = s0,
                        s1 = s1
                    ));
                }
                for (k, &(c, r, hi, lo)) in points[i..=end].iter().enumerate() {
                    // The strip is the colour of the surface it stands on - its bottom, `hi` -
                    // not of the midpoint of its own step. A near-flat step (WALL_EPS admits
                    // 0.05 mm) taken at its midpoint is the stock-top tone, and painted next to
                    // 6 mm of wall it read as a pale dash on the face.
                    let s = if graded { s0 + (s1 - s0) * (k as f32 / span) } else { 0.5 * (s0 + s1) };
                    wall_pts.push((point(c, r, hi), point(c, r, lo), tone(d, s)));
                }
                strips.push((first, end - i + 1));
                faces.push((near, 1, (strips.len() - 1) as u32));
                i = end;
            }
            if points.len() >= 2 {
                // The lip sits on the rim — `lo` — and not on the floor edge `hi`, which is what
                // this line drew before: the stroke was under the part, 6 mm down the wall.
                //
                // Stroked in runs, and a run ends where `lo` jumps. A contour that carries on
                // from the rim of a pocket down to its floor has no rim between those two
                // points, and one path stroked across that jump draws a straight segment through
                // it — a dark 1 px column the whole height of the face in `LIP`, which is what
                // made the right wall read as light columns either side of a dark one. Split,
                // that column is gone and the right wall measures 0.41 % of wall pixels instead
                // of 3.83 % (t_1d5189fb). It could only be split once the pale gap under the
                // stroke was closed, which is what the same-face preference in `wall_next` does:
                // the stroke had been covering a strip that was not drawn.
                let mut run: Vec<Pos2> = Vec::with_capacity(points.len());
                let mut prev_lo = points[0].3;
                for &(c, r, _, lo) in points.iter() {
                    if !run.is_empty() && (prev_lo - lo).abs() > 0.3 {
                        if run.len() >= 2 {
                            lip.push(std::mem::take(&mut run));
                        } else {
                            run.clear();
                        }
                    }
                    run.push(point(c, r, lo));
                    prev_lo = lo;
                }
                if run.len() >= 2 {
                    lip.push(run);
                }
            }
        }
        Walls { pts: wall_pts, strips, faces, lip, dump_path: dump_wall.clone(), dump: wall_dump }
    }

    // 0 is a cell's flat top, 1 is a piece of wall; both are painted back to front so the
    // part stays solid however it is turned.
    //
    // Uncut cells are not emitted. They lie in the stock's top plane, where the flat top quad
    // (drawn before the mesh, in the same tone) already covers them, so skipping them changes
    // nothing except that they stop being the last thing painted over any wall standing on
    // their edge — their key is the largest at their (x, y), so they were the one face in the
    // mesh that always painted last.
    pub(super) fn paint(&self, painter: &egui::Painter, walls: Walls) {
        let Walls { pts: wall_pts, strips, mut faces, lip, dump_path: dump_wall, dump: wall_dump } = walls;
        let (cols, rows) = (self.cols, self.rows);
        let view = self.view;
        let h = &self.h;
        let at = |c: usize, r: usize| -> f32 { h[r.min(rows - 1) * cols + c.min(cols - 1)] };
        let px = |c: usize| self.px(c);
        let py = |r: usize| self.py(r);
        let tone = |depth: f32, s: f32| self.tone(depth, s);
        let point = |c: f32, r: f32, h: f32| self.point(c, r, h);
        let shade = &self.shade;
        for r in 0..rows {
            for c in 0..cols {
                if at(c, r) <= 1e-6 {
                    continue;
                }
                faces.push((view.nearness(px(c), py(r), -f64::from(at(c, r))), 0, (r * cols + c) as u32));
            }
        }
        // Stable on purpose: strips of one contour run are keyed at the same rim point and differ
        // only in hundredths of a millimetre of depth, so an unstable sort reorders them between
        // frames and leaves vertical bands where two strips of a run beat each other. Equal keys
        // must keep the order they were emitted in, which is the order along the contour.
        faces.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut surface = egui::Mesh::default();
        // PROBE (t_3e3ddc35): paint the floor cells magenta and the uncut top black, so a column
        // of the wall band can be attributed to the element that painted it. Off by default.
        let probe_floor = std::env::var("SOLIDCRAFT_PROBE_FLOOR").is_ok();
        for (_, kind, id) in faces {
            let base = surface.vertices.len() as u32;
            if kind == 0 {
                let (c, r) = (id as usize % cols, id as usize / cols);
                let hc = at(c, r);
                let fill = if probe_floor { crate::manufacture::scene_palette::SCENE.probe_floor } else { tone(hc, shade[r * cols + c]) };
                for (cc, rr) in [(c, r), (c + 1, r), (c + 1, r + 1), (c, r + 1)] {
                    surface.colored_vertex(point(cc as f32, rr as f32, hc), fill);
                }
                surface.add_triangle(base, base + 1, base + 2);
                surface.add_triangle(base, base + 2, base + 3);
            } else {
                let (first, count) = strips[id as usize];
                for k in 0..count {
                    let (hi, lo, fill) = wall_pts[first + k];
                    surface.colored_vertex(hi, fill);
                    surface.colored_vertex(lo, fill);
                }
                for k in 0..count.saturating_sub(1) {
                    let i = base + (k as u32) * 2;
                    surface.add_triangle(i, i + 1, i + 3);
                    surface.add_triangle(i, i + 3, i + 2);
                }
            }
        }
        painter.add(egui::Shape::mesh(surface));
        if let Some(path) = dump_wall {
            use std::io::Write as _;
            if let Ok(mut f) = std::fs::File::create(&path) {
                for line in &wall_dump {
                    let _ = writeln!(f, "{line}");
                }
            }
        }
        // One pass of lines over the mesh, one continuous path per chain: the machined edge of
        // a wall is one line, and a lip line per cell was half of what made the walls comb. The
        // count is capped like the per-cell pass was: a whole-sheet profile has tens of
        // thousands of these, and the edge is worth having at every zoom a person uses.
        let total: usize = lip.iter().map(Vec::len).sum();
        if total <= 24_000 {
            let stroke = egui::Stroke::new(1.0, LIP);
            for path in lip {
                painter.add(egui::Shape::line(path, stroke));
            }
        }
    }
}
