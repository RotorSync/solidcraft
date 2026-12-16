//! **Whether the part is still held, after every row.**
//!
//! Releasing a part is a sequence of cuts that each take away some of the material joining it to
//! the blank, and a plan that never asks the question leaves the operator to find out with a
//! ruined part: the E13g lid was held by a finger of wood under a millimetre wide for fifty
//! minutes, cut free with a pocket still to run, and nothing in the plan said so.
//!
//! The reading here is taken off the same [`StockModel`] the planner measures its rows against,
//! after every row, so it describes the material the program will really have left at that point —
//! tabs, skin, a pocket that crossed a tab and the rest of it, whatever kind of row made it.
//!
//! ## What "joined" means
//!
//! Each cell of the planner's grid holds a **band** of material: it has been cut down to `top` mm
//! below the blank's top, and there is material from there to `end` mm below it
//! ([`StockModel::band`]). Two neighbouring cells are joined when their bands **overlap**: there is
//! a height at which both carry material, so the blank is continuous across that edge. A kerf cut
//! through to `end` leaves an empty band and joins nothing — that is a release. A kerf that stops
//! short leaves a band under the cut, and it joins the part to the blank exactly as the skin does
//! in the shop, because it *is* that skin. A tab is a band that starts `height` higher across the
//! kerf, so it joins across it.
//!
//! This is a plane reading on purpose. It is not a claim about how a part behaves under wind-up
//! torque; it is the geometry the operator can check by looking at the block, at the resolution of
//! the planner's own grid.
//!
//! ## What is measured
//!
//! Two numbers, both of which the operator can state a floor for ([`Limits`]):
//!
//! * **the bridge**, mm — the widest disc that will pass from the part to the blank's edge through
//!   the surviving material (a max-min path, [`Reading::width_mm`]). A part held by a 0.4 mm
//!   finger reads 0.4, however long that finger is;
//! * **the ligament**, mm² — the material of that same connection that is not the part itself
//!   ([`Reading::area_mm2`]).
//!
//! A part is **held** when it is joined at all, its widest bridge is at least the width the job
//! asks for, and its ligament is at least the area the job asks for. When it is not, the plan says
//! so beside the row that did it.

use crate::cmd::cam_stock::StockModel;

/// How much two cells' bands must overlap before the material between them counts as continuous,
/// mm.
///
/// A tolerance, not a policy: it is the planner's own grid resolution read as a height, and it
/// exists so that two cells cut to the arithmetic same floor are joined rather than parted by
/// floating-point noise.
pub const JOIN_MM: f64 = 0.02;

/// The smallest holding section a job may be cut with, unless the operator states his own.
///
/// Both are **configuration**, not physics: the plan reports what it measured and judges it against
/// these, and [`crate::schema::cam_plan::CamHoldParams`] is where a job states different numbers.
/// These two are the defaults, and the reason for each number is on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    /// The narrowest surviving substance of the hold, mm.
    ///
    /// The operator's own report is the argument for a millimetre-scale floor: a lid held by
    /// *under a millimetre* of wood let go mid-job, and a 0.2 mm skin left under a loop is no
    /// thicker for being three hundred millimetres long. The measurement takes the lesser of a
    /// cell's lateral room and the material standing under it, so this floor catches both kinds of
    /// whisker. 1.2 mm clears the 1.5 mm tabs this build leaves by default without clearing a skin.
    pub min_bridge_mm: f64,
    /// The least residual material — ligament — that may hold the part, mm² (default `0`, off).
    ///
    /// This is the material in the same joined body as the part that is *not* the part's own
    /// footprint. It is a poor gate on its own: while the part is still buried in the blank it reads
    /// as the whole offcut, and once the part **is** the blank's own footprint (a two-sided job on
    /// an 80 × 80 part in an 80 × 80 blank) it reads near zero for a part held on every side. Width
    /// is the number the safety argument rests on; this one is reported beside it, and a job may set
    /// a floor here when the part is being held by tabs alone and it wants a second opinion.
    pub min_area_mm2: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Limits { min_bridge_mm: 1.2, min_area_mm2: 0.0 }
    }
}

impl Limits {
    /// The limits in the operator's words, for the plan's own reply: `a hold no thinner than
    /// 1.20 mm anywhere`, and the ligament floor when the job states one.
    pub fn words(&self) -> String {
        if self.min_area_mm2 > 0.0 {
            format!(
                "a hold no thinner than {:.2} mm anywhere, with at least {:.1} mm² of ligament joining it",
                self.min_bridge_mm, self.min_area_mm2
            )
        } else {
            format!("a hold no thinner than {:.2} mm anywhere", self.min_bridge_mm)
        }
    }
}

/// What one row left the part held by.
#[derive(Clone, Debug, PartialEq)]
pub struct Reading {
    /// Whether any material still joins the part to the blank's own edge.
    pub connected: bool,
    /// The widest bridge through that material, mm. `0.0` when nothing joins the part at all.
    pub width_mm: f64,
    /// The material joining it that is not the part itself, mm².
    pub area_mm2: f64,
    /// The surfaces this row emptied, so the reading is attributable: how many cells it cut
    /// through, and how many of those were holding material before it.
    pub cut_through: usize,
    /// The sentence the plan prints beside the row.
    pub words: String,
}

impl Reading {
    /// Whether this reading meets the job's declared minimum.
    pub fn held(&self, limits: Limits) -> bool {
        self.connected
            && self.width_mm + 1e-9 >= limits.min_bridge_mm
            && self.area_mm2 + 1e-9 >= limits.min_area_mm2
    }
}

/// A part's own footprint, as the check's raster answers it: `true` where the part's material stands.
pub trait Footprint {
    fn over(&self, x: f64, y: f64) -> bool;
}

impl<F: Fn(f64, f64) -> bool> Footprint for F {
    fn over(&self, x: f64, y: f64) -> bool {
        self(x, y)
    }
}

/// **Read what holds the part to the blank**, off a stock model as some row leaves it.
///
/// `cell` is the grid resolution to read at, mm: the planner's own model is read coarser here,
/// because the question is a shape a hand can see and a whole-plan answer must not cost the panel
/// a frame per row.
pub fn read(stock: &StockModel, part: &dyn Footprint, cell: f64, limits: Limits) -> Reading {
    // **The model's own reading, resampled — never `field_on`.** `StockModel::field_on` answers the
    // *starting* field for a simulator (a blank is the pristine blank); the question here is what the
    // rows have cut so far, so the bands come off [`StockModel::band`] cell by cell.
    let (w, h) = stock.size_xy();
    let (snx, sny) = stock.grid();
    let src_cell = stock.cell_mm();
    let cell = cell.max(src_cell * 0.5).max(0.2);
    let nx = ((w / cell).ceil() as usize).max(1);
    let ny = ((h / cell).ceil() as usize).max(1);
    if nx < 3 || ny < 3 || snx == 0 || sny == 0 {
        return Reading {
            connected: false,
            width_mm: 0.0,
            area_mm2: 0.0,
            cut_through: 0,
            words: "the stock is too small to ask whether anything holds the part".to_string(),
        };
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let centre = |i: usize, j: usize| -> [f64; 2] {
        [(i as f64 + 0.5) * cell - w / 2.0, (j as f64 + 0.5) * cell - h / 2.0]
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let source = |x: f64, y: f64| -> usize {
        let si = (((x + w / 2.0) / src_cell).floor() as isize).clamp(0, snx as isize - 1) as usize;
        let sj = (((y + h / 2.0) / src_cell).floor() as isize).clamp(0, sny as isize - 1) as usize;
        sj * snx + si
    };
    let (cw, ch) = (cell, cell);
    let cell_mm = cw.max(ch);
    let stock_bottom = stock.stock_bottom();
    // The band each cell holds: cut down to `top`, material to `end`.
    let mut top = vec![0.0f64; nx * ny];
    let mut end = vec![0.0f64; nx * ny];
    let mut holds = vec![false; nx * ny];
    let mut cut_through = 0usize;
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            let [x, y] = centre(i, j);
            let (t, e) = stock.band(source(x, y));
            let t = t.clamp(0.0, stock_bottom);
            let e = e.clamp(0.0, stock_bottom);
            top[k] = t;
            end[k] = e;
            holds[k] = e - t > JOIN_MM;
            if !holds[k] && t >= stock_bottom - JOIN_MM {
                cut_through += 1;
            }
        }
    }
    let joined = |a: usize, b: usize| -> bool {
        if !holds[a] || !holds[b] {
            return false;
        }
        let lo = top[a].max(top[b]);
        let hi = end[a].min(end[b]);
        hi - lo > JOIN_MM
    };
    // Which cells are the part's own: the footprint, and only where there is material to be part of.
    let mut mine = vec![false; nx * ny];
    let mut any_part = false;
    for j in 0..ny {
        for i in 0..nx {
            let [x, y] = centre(i, j);
            if holds[j * nx + i] && part.over(x, y) {
                mine[j * nx + i] = true;
                any_part = true;
            }
        }
    }
    if !any_part {
        return Reading {
            connected: false,
            width_mm: 0.0,
            area_mm2: 0.0,
            cut_through,
            words: "no cell of the stock model is over the part: there is nothing to hold".to_string(),
        };
    }
    // Flood the material from the part's own cells: one component, and whether it reaches the
    // blank's edge.
    let mut seen = vec![false; nx * ny];
    let mut stack: Vec<usize> = Vec::new();
    for k in 0..nx * ny {
        if mine[k] && !seen[k] {
            seen[k] = true;
            stack.push(k);
        }
    }
    if stack.is_empty() {
        return Reading {
            connected: false,
            width_mm: 0.0,
            area_mm2: 0.0,
            cut_through,
            words: "every cell of the part has been cut away: nothing holds it".to_string(),
        };
    }
    let mut component: Vec<usize> = Vec::new();
    let mut reaches_edge = false;
    while let Some(k) = stack.pop() {
        component.push(k);
        let (i, j) = (k % nx, k / nx);
        if i == 0 || j == 0 || i + 1 == nx || j + 1 == ny {
            reaches_edge = true;
        }
        let visit = |n: usize, seen: &mut Vec<bool>, stack: &mut Vec<usize>| {
            if !seen[n] && joined(k, n) {
                seen[n] = true;
                stack.push(n);
            }
        };
        if i > 0 {
            visit(k - 1, &mut seen, &mut stack);
        }
        if i + 1 < nx {
            visit(k + 1, &mut seen, &mut stack);
        }
        if j > 0 {
            visit(k - nx, &mut seen, &mut stack);
        }
        if j + 1 < ny {
            visit(k + nx, &mut seen, &mut stack);
        }
    }
    let mut ligament = 0usize;
    for k in &component {
        if !mine[*k] {
            ligament += 1;
        }
    }
    let area_mm2 = ligament as f64 * (cw * ch);
    if !reaches_edge {
        if std::env::var_os("SC_HOLD_DEBUG").is_some() {
            let holds_n = holds.iter().filter(|h| **h).count();
            let mine_n = mine.iter().filter(|m| **m).count();
            eprintln!(
                "HOLD DEBUG (unconnected) grid {nx}x{ny} cell {cell_mm} holds {holds_n} mine {mine_n} component {} ligament {ligament}",
                component.len()
            );
        }
        return Reading {
            connected: false,
            width_mm: 0.0,
            area_mm2,
            cut_through,
            words: format!(
                "the part is attached to nothing: every row so far has left it standing free of the blank, held by {} of its own material and no ligament",
                if ligament == 0 { "none".to_string() } else { format!("{ligament} cells") }
            ),
        };
    }
    // **How wide the way through is.** The distance from each cell to the nearest cell that has
    // no material, then the widest path from the part to the blank's edge scored by the narrowest
    // point on it: that number is the widest disc the connection can pass, in mm.
    let mut dist = vec![0.0f64; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            if !holds[k] {
                dist[k] = 0.0;
                continue;
            }
            // One cell clear of the nearest cell that has no material. **The field's own edge is
            // not an obstruction**: a blank's material runs to the edge of the model, and capping
            // the distance there would measure the stock's size instead of the bridge's neck.
            let mut open = false;
            if i > 0 && !holds[k - 1] {
                open = true;
            }
            if i + 1 < nx && !holds[k + 1] {
                open = true;
            }
            if j > 0 && !holds[k - nx] {
                open = true;
            }
            if j + 1 < ny && !holds[k + nx] {
                open = true;
            }
            dist[k] = if open { 1.0 } else { f64::INFINITY };
        }
    }
    let relax = |k: usize, n: usize, w: f64, dist: &mut Vec<f64>| {
        if joined(k, n) && dist[n].is_finite() && dist[n] + w < dist[k] {
            dist[k] = dist[n] + w;
        }
    };
    // Two chamfer passes: down-right, then up-left; diagonals cost √2.
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            if !holds[k] {
                continue;
            }
            let mut candidates: Vec<(usize, f64)> = Vec::with_capacity(4);
            if i > 0 {
                candidates.push((k - 1, 1.0));
            }
            if j > 0 {
                candidates.push((k - nx, 1.0));
                if i > 0 {
                    candidates.push((k - nx - 1, 1.41));
                }
                if i + 1 < nx {
                    candidates.push((k - nx + 1, 1.41));
                }
            }
            for (n, w) in candidates {
                relax(k, n, w, &mut dist);
            }
        }
    }
    for j in (0..ny).rev() {
        for i in (0..nx).rev() {
            let k = j * nx + i;
            if !holds[k] {
                continue;
            }
            let mut candidates: Vec<(usize, f64)> = Vec::with_capacity(4);
            if i + 1 < nx {
                candidates.push((k + 1, 1.0));
            }
            if j + 1 < ny {
                candidates.push((k + nx, 1.0));
                if i > 0 {
                    candidates.push((k + nx - 1, 1.41));
                }
                if i + 1 < nx {
                    candidates.push((k + nx + 1, 1.41));
                }
            }
            for (n, w) in candidates {
                relax(k, n, w, &mut dist);
            }
        }
    }
    // A cell the chamfer never reached has no material boundary near it — the middle of a blank. It
    // is not a cap on the bridge: it reads as the field's own width.
    let unbounded = (nx + ny) as f64;
    for k in 0..nx * ny {
        if !dist[k].is_finite() {
            dist[k] = unbounded;
        }
    }
    // **The finest measure, in millimetres, of what holds the part at each cell.** Two things make
    // a hold weak and they trade against each other: lying narrow (a fingertip across a wide
    // remnant) and lying thin (a 0.2 mm skin left under a loop is a whisker however wide it is —
    // the operator's lid). So a cell's capacity is the lesser of how much room a disc has around it
    // and how much material stands under it; the flood below finds the path maximising that minimum,
    // which is the thinnest the hold ever gets on its way out to the blank.
    let mut capacity = vec![0.0f64; nx * ny];
    for k in 0..nx * ny {
        let lateral = (dist[k] * 2.0 * cell_mm - cell_mm).max(0.0);
        capacity[k] = lateral.min(end[k] - top[k]);
    }
    // The widest path: a max-min flood, best-first on the bottleneck. `best[k]` is the strongest
    // hold that reaches `k` from the part's own material. **The part itself is cargo, not an
    // obstruction**: every path starts inside it at the part's own thickness, so the number that
    // comes out is the narrowest substance *between the part and the blank* — the tab or the finger.
    let mut best = vec![0.0f64; nx * ny];
    let mut heap: std::collections::BinaryHeap<(u64, usize)> = std::collections::BinaryHeap::new();
    let score = |v: f64| (v.max(0.0) * 1e6) as u64;
    for k in 0..nx * ny {
        let seed = if mine[k] { capacity[k] } else { 0.0 };
        if seed > 0.0 {
            best[k] = seed;
            heap.push((score(seed), k));
        }
    }
    let mut width = 0.0f64;
    while let Some((_, k)) = heap.pop() {
        let b = best[k];
        let (i, j) = (k % nx, k / nx);
        if i == 0 || j == 0 || i + 1 == nx || j + 1 == ny {
            width = width.max(b);
        }
        let mut neighbours: Vec<usize> = Vec::with_capacity(4);
        if i > 0 {
            neighbours.push(k - 1);
        }
        if i + 1 < nx {
            neighbours.push(k + 1);
        }
        if j > 0 {
            neighbours.push(k - nx);
        }
        if j + 1 < ny {
            neighbours.push(k + nx);
        }
        for n in neighbours {
            if !joined(k, n) {
                continue;
            }
            let v = b.min(capacity[n]);
            if v > best[n] + 1e-12 {
                best[n] = v;
                heap.push((score(v), n));
            }
        }
    }
    let width_mm = width.max(0.0).min(w.min(h));
    if std::env::var_os("SC_HOLD_DEBUG").is_some() {
        let holds_n = holds.iter().filter(|h| **h).count();
        let mine_n = mine.iter().filter(|m| **m).count();
        eprintln!(
            "HOLD DEBUG grid {nx}x{ny} cell {cell_mm} holds {holds_n} mine {mine_n} unbounded {unbounded} width_cells {width:.3} width_mm {width_mm:.3} reaches_edge {reaches_edge}"
        );
    }
    let words = if width_mm + 1e-9 >= limits.min_bridge_mm && area_mm2 + 1e-9 >= limits.min_area_mm2 {
        format!(
            "the part is still attached: the thinnest material joining it to the blank is {width_mm:.2} mm, behind {area_mm2:.1} mm² of material that is not its own — the minimum this plan is held to is {}",
            limits.words()
        )
    } else {
        format!(
            "**the part is not held**: the thinnest material joining it to the blank is {width_mm:.2} mm through {area_mm2:.1} mm² of ligament, under the minimum this plan is held to — {} — so the next row that crosses it releases the part",
            limits.words()
        )
    };
    Reading { connected: true, width_mm, area_mm2, cut_through, words }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cmd::cam_stock::StockModel;
    use cam_core::geom::P2;

    /// A square ring of four sides, the way a release cut walks a rectangular part.
    fn ring(half: f64) -> Vec<P2> {
        vec![
            P2::new(-half, -half),
            P2::new(half, -half),
            P2::new(half, half),
            P2::new(-half, half),
        ]
    }

    fn square(x: f64, y: f64) -> bool {
        x.abs() <= 10.0 && y.abs() <= 10.0
    }

    #[test]
    fn a_blank_holds_the_part_by_everything_around_it() {
        let stock = StockModel::blank([60.0, 60.0, 20.0]);
        let limits = Limits::default();
        let reading = read(&stock, &square, 1.0, limits);
        assert!(reading.connected, "{}", reading.words);
        assert!(reading.width_mm >= 19.0, "the blank holds it as thick as itself: {:.2} mm — {}", reading.width_mm, reading.words);
        assert!(reading.held(limits), "{}", reading.words);
    }

    #[test]
    fn a_kerf_cut_right_through_leaves_the_part_free_and_the_reading_says_so() {
        let mut stock = StockModel::blank([60.0, 60.0, 20.0]);
        stock.cut_along(&ring(12.0), 1.5, 20.0);
        let reading = read(&stock, &square, 1.0, Limits::default());
        assert!(!reading.connected, "nothing joins the part to the blank: {}", reading.words);
        assert!(!reading.held(Limits::default()), "{}", reading.words);
    }

    #[test]
    fn a_kerf_that_stops_short_of_the_far_face_still_holds_the_part() {
        // The skin under a release cut: the cut never reaches the block's underside, so material
        // under it joins the part to the blank — exactly what half a millimetre of wood does.
        let mut stock = StockModel::blank([60.0, 60.0, 20.0]);
        stock.cut_along(&ring(12.0), 1.5, 15.0);
        let limits = Limits::default();
        let reading = read(&stock, &square, 1.0, limits);
        assert!(reading.connected, "material under the kerf still joins it: {}", reading.words);
        assert!(reading.held(limits), "{}", reading.words);
    }

    #[test]
    fn one_narrow_finger_is_measured_as_the_bridge_it_is() {
        // The operator's own failure: the kerf is cut right through except across one whisker of
        // wood, and the part hangs by that alone — under a millimetre, so far under the declared
        // minimum that the plan must refuse it.
        let mut stock = StockModel::blank([60.0, 60.0, 20.0]);
        stock.cut_along_kept(&ring(12.0), 1.5, 20.0, &[(10.0, 10.4)], 0.0);
        let limits = Limits::default();
        let reading = read(&stock, &square, 1.0, limits);
        assert!(
            !reading.held(limits),
            "a whisker of wood is not a hold: {:.2} mm — {}",
            reading.width_mm,
            reading.words
        );
        assert!(
            reading.width_mm < limits.min_bridge_mm,
            "the bridge reads as the whisker it is, not as the blank around it: {:.2} mm — {}",
            reading.width_mm,
            reading.words
        );
    }

    #[test]
    fn a_tab_survives_its_row_and_is_measured_against_the_jobs_own_minimum() {
        let mut stock = StockModel::blank([60.0, 60.0, 20.0]);
        // Four 6 mm tabs across a 20 mm deep kerf, left 1.5 mm proud of the cut's floor.
        let spans: Vec<(f64, f64)> = [12.0, 36.0, 60.0, 84.0].iter().map(|s| (*s, *s + 6.0)).collect();
        stock.cut_along_kept(&ring(12.0), 1.5, 20.0, &spans, 18.5);
        if std::env::var_os("SC_HOLD_DEBUG").is_some() {
            for (x, y) in [(0.0, 0.0), (3.0, -12.0), (20.0, -12.0), (3.0, 16.0), (-11.75, -12.0)] {
                eprintln!("HOLD DEBUG band at ({x},{y}) = {:?} depth {}", stock.band(stock.index_of(x, y)), stock.depth_at(x, y));
            }
        }
        let limits = Limits::default();
        let reading = read(&stock, &square, 1.0, limits);
        assert!(reading.connected, "the tabs hold it: {}", reading.words);
        assert!(reading.width_mm >= limits.min_bridge_mm, "a 6 mm tab is not a whisker: {:.2} mm — {}", reading.width_mm, reading.words);
        assert!(reading.held(limits), "{}", reading.words);
        // **A later row that crosses the tabs takes the hold away**, and the reading after it sees
        // that — the half of the defect that a check watching only outlines would miss.
        stock.cut_along(&ring(12.0), 1.6, 20.0);
        let after = read(&stock, &square, 1.0, limits);
        assert!(!after.connected, "the tab zone is gone, so nothing holds it: {}", after.words);
        assert!(
            !after.held(limits),
            "and the job's minimum is not met either: {} — {}",
            after.words,
            limits.words()
        );
    }

    #[test]
    fn a_turned_over_stock_keeps_the_tabs_its_kerf_was_bridged_over() {
        // The flip is a symmetry of the material: a part held on four 6 mm tabs 1.5 mm high, with
        // 0.2 mm of skin under the cut, reads the same width on either face of the same block. The
        // one asymmetry that ever existed was in the model, not the shop — a carry that cut the
        // whole kerf (t_826d6498) — so this pins the reading itself.
        let mut stock = StockModel::blank([60.0, 60.0, 20.0]);
        let spans: Vec<(f64, f64)> = [12.0, 36.0, 60.0, 84.0].iter().map(|s| (*s, *s + 6.0)).collect();
        stock.cut_along_kept(&ring(12.0), 1.5, 19.8, &spans, 18.3);
        let limits = Limits::default();
        let a = read(&stock, &square, 1.0, limits);
        let frame = crate::cmd::cam::StockFrame { centre: solidcore_record::Vec2::new(0.0, 0.0), top: 20.0 };
        let carried = StockModel::carried_from(&stock, &frame, 20.0, true, 1).expect("a flip");
        let b = read(&carried, &square, 1.0, limits);
        assert!(a.held(limits), "side a: {:.3} mm — {}", a.width_mm, a.words);
        assert!(b.held(limits), "side b: {:.3} mm — {}", b.width_mm, b.words);
        assert!(
            (a.width_mm - b.width_mm).abs() < 0.05,
            "the turned block reads what the first side left: {:.3} mm against {:.3} mm",
            b.width_mm,
            a.width_mm
        );
    }

    #[test]
    fn the_limits_are_the_jobs_to_state() {
        let mut stock = StockModel::blank([60.0, 60.0, 20.0]);
        let spans: Vec<(f64, f64)> = [12.0, 36.0, 60.0, 84.0].iter().map(|s| (*s, *s + 6.0)).collect();
        stock.cut_along_kept(&ring(12.0), 1.5, 20.0, &spans, 18.5);
        let tight = Limits { min_bridge_mm: 1.4, min_area_mm2: 8.0 };
        let absurd = Limits { min_bridge_mm: 40.0, min_area_mm2: 8.0 };
        let reading = read(&stock, &square, 1.0, tight);
        assert!(reading.held(tight), "{}", reading.words);
        assert!(!reading.held(absurd), "a job may ask for more than the profile gives: {} — {}", reading.words, absurd.words());
    }
}


/// Remaining YZ sections, measured from the negative-X jaw plane. Each interval
/// is a rectangle, including its own centroidal inertia (important on thin webs).
pub(crate) struct Sections {
    dx: f64,
    area: Vec<f64>,
    inertia: Vec<f64>,
    compliance: Vec<[f64; 3]>,
}

impl Sections {
    pub(crate) fn read(stock: &StockModel) -> Self {
        let field = stock.field();
        let [dx, dy] = field.cell_size();
        let (nx, ny) = stock.grid();
        let mut area = Vec::with_capacity(nx);
        let mut inertia = Vec::with_capacity(nx);
        let mut compliance = Vec::with_capacity(nx);
        let mut sums = [0.0; 3];
        for i in 0..nx {
            let (mut a, mut sy, mut sz, mut yy, mut zz, mut yz) = (0., 0., 0., 0., 0., 0.);
            for j in 0..ny {
                let y = field.cell_centre(i, j)[1];
                stock.for_each_cell_interval(j * nx + i, |lo, hi| {
                    let h = hi - lo;
                    let z = -0.5 * (lo + hi);
                    let da = dy * h;
                    a += da;
                    sy += da * y;
                    sz += da * z;
                    yy += da * (y * y + dy * dy / 12.);
                    zz += da * (z * z + h * h / 12.);
                    yz += da * y * z;
                });
            }
            let moment = if a > 0.0 {
                let iy = zz - sz * sz / a;
                let iz = yy - sy * sy / a;
                let iyz = yz - sy * sz / a;
                0.5 * (iy + iz - (iy - iz).hypot(2. * iyz))
            } else {
                0.0
            };
            area.push(a);
            inertia.push(moment);
            // Integrate 1, x and x² over each constant-section slice exactly.
            // Stop at a severed section. Attachment is judged independently.
            if moment > 1e-9 && compliance.len() == i {
                let x = (i as f64 + 0.5) * dx;
                let w = dx / moment;
                sums[0] += w;
                sums[1] += x * w;
                sums[2] += (x * x + dx * dx / 12.) * w;
                compliance.push(sums);
            }
        }
        Self { dx, area, inertia, compliance }
    }

    /// A localized loss of at least half the bending stiffness with a stiffer
    /// section beyond it. Uniform facing and a cut at the free end don't qualify.
    pub(crate) fn neck_after(&self, after: &Self) -> Option<usize> {
        let mut beyond: f64 = 0.;
        let mut neck = None;
        for (i, (&old, &new)) in self.inertia.iter().zip(&after.inertia).enumerate().rev() {
            if new > 0. && new <= old * 0.5 && new < beyond * 0.5 {
                neck = Some(i);
            }
            beyond = beyond.max(new);
        }
        neck
    }

    pub(crate) fn last_cut(&self, after: &Self) -> Option<usize> {
        self.area.iter().zip(&after.area).rposition(|(a, b)| a - b > 1e-8)
    }

    /// Force in N, E in N/mm². Evaluate at the outboard edge of the last engaged slice.
    pub(crate) fn flex(&self, index: usize, force: f64, e: f64) -> Option<(f64, f64)> {
        let [a, b, c] = *self.compliance.get(index)?;
        let l = (index + 1) as f64 * self.dx;
        let delta = force / e * (l * l * a - 2. * l * b + c);
        (delta.is_finite() && delta >= 0.).then_some((l, delta))
    }
}

#[cfg(test)]
mod rotary_beam_tests {
    use super::*;

    #[test]
    fn rectangular_beam_and_neck() {
        let mut stock = StockModel::blank([60., 12., 8.]);
        let before = Sections::read(&stock);
        let i = 12. * 8_f64.powi(3) / 12.;
        let (l, flex) = before.flex(stock.grid().0 - 1, 5., 3500.).unwrap();
        assert!((l - 60.).abs() < 1e-8);
        assert!((flex - 5. * l.powi(3) / (3. * 3500. * i)).abs() < 1e-9);
        stock.cut_disc(cam_core::geom::P2::new(-15., 0.), 7., 5.);
        let after = Sections::read(&stock);
        assert!(before.neck_after(&after).unwrap() < before.last_cut(&after).unwrap());
        assert!(after.flex(stock.grid().0 - 1, 5., 3500.).unwrap().1 > flex);
    }
}
