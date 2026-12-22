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
#[cfg(test)]
pub fn read(stock: &StockModel, part: &dyn Footprint, cell: f64, limits: Limits) -> Reading {
    read_anchored(stock, part, cell, limits, false, false)
}

pub(crate) fn read_for_job(job: &super::cam::CamJob, stock: &StockModel, part: &dyn Footprint, cell: f64, limits: Limits) -> Reading {
    read_anchored(stock, part, cell, limits, job.is_rotary(), job.setup.rotary.as_ref().is_some_and(|r| r.tailstock))
}

fn read_anchored(stock: &StockModel, part: &dyn Footprint, cell: f64, limits: Limits, rotary: bool, tailstock: bool) -> Reading {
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
    // The same physical anchors must terminate both connectivity and width searches.
    let anchor = |i: usize, j: usize| {
        i == 0 || ((!rotary || tailstock) && i + 1 == nx) || (!rotary && (j == 0 || j + 1 == ny))
    };
    let mut reaches_edge = false;
    while let Some(k) = stack.pop() {
        component.push(k);
        let (i, j) = (k % nx, k / nx);
        if anchor(i, j) {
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
        if anchor(i, j) {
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
    fn wave19_free_edges_cannot_anchor_a_rotary_part() {
        let mut stock = StockModel::blank([60., 60., 20.]);
        stock.cut_along(&[P2::new(-15., -31.), P2::new(-15., 31.)], 1.5, 20.);
        let read = |tailstock| read_anchored(&stock, &square, 1., Limits::default(), true, tailstock);
        assert!(!read(false).connected);
        assert!(read(true).connected);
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
        let [dx, _] = field.cell_size();
        let (nx, _) = stock.grid();
        let mut area = Vec::with_capacity(nx);
        let mut inertia = Vec::with_capacity(nx);
        let mut compliance = Vec::with_capacity(nx);
        let mut sums = [0.0; 3];
        for i in 0..nx {
            let slice = Moments::read(stock, i);
            let moment = slice.minimum();
            area.push(slice.area);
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

    fn test_mount(length: Option<f64>, core: f64, holder: f64) -> ResolvedToolFlex {
        let input = crate::schema::cam::CamFlexTool {
            tool: 1, stickout_mm: length, substrate: None, core_ratio: Some(core), holder_compliance_um_per_n: Some(holder),
        };
        ResolvedToolFlex::resolve(&input, None, None, 10., Some(30.)).unwrap()
    }

    #[test]
    fn wave15_core_ratio_analytic() {
        let beam = |core| test_mount(Some(22.), core, 0.).beam(2.5, 4., 10.).unwrap().compliance;
        let shank = 64. * (22_f64.powi(3) - 1000.) / (3. * 600000. * std::f64::consts::PI * 4_f64.powi(4));
        assert!(((beam(0.4) - shank) / (beam(0.8) - shank) - 16.).abs() < 1e-10);
    }

    #[test]
    fn wave15_holder_compliance_analytic() {
        let b = test_mount(None, 0.8, 0.5).beam(2.5, 4., 10.).unwrap();
        assert!((10. * (b.compliance - b.beam) * 1000. - 5.).abs() < 1e-10);
    }

    #[test]
    fn wave15_calibration_precedence() {
        let mut saved = crate::schema::cam::CamFlexTool {
            tool: 1, stickout_mm: Some(18.), substrate: Some("hss".into()), core_ratio: Some(0.7), holder_compliance_um_per_n: None,
        };
        let runtime = crate::schema::cam::CamFlexTool {
            tool: 1, stickout_mm: Some(22.), substrate: None, core_ratio: None, holder_compliance_um_per_n: None,
        };
        let resolve = |v: &crate::schema::cam::CamFlexTool| ResolvedToolFlex::resolve(v, Some(&runtime), Some(0.4), 10., None).unwrap();
        assert_eq!(resolve(&saved).holder, 0.4);
        saved.holder_compliance_um_per_n = Some(0.);
        let m = resolve(&saved);
        assert_eq!((m.length, m.hss, m.core, m.holder), (22., true, 0.7, 0.));
    }

    #[test]
    fn wave10_uniform_carbide() {
        let beam = test_mount(None, 0.8, 0.).beam(2.5, 2., 10.).unwrap();
        let inertia = std::f64::consts::PI * 2_f64.powi(4) / 64.;
        assert!((beam.compliance - 13_f64.powi(3) / (3. * 600000. * inertia)).abs() < 1e-12);
    }

    #[test]
    fn wave10_stepped_beam() {
        let beam = ResolvedToolFlex { hss: true, ..test_mount(Some(22.), 0.8, 0.) }.beam(2.5, 4., 10.).unwrap();
        let i = std::f64::consts::PI * 2_f64.powi(4) / 64.;
        let expected = (1000. / i + (22_f64.powi(3) - 1000.) / (16. * i)) / (3. * 210000.);
        assert!((beam.compliance - expected).abs() < 1e-12);
    }

    #[test]
    fn wave14_transverse_principal_axes_and_incremental_updates() {
        // A uniform circular section has equal moments about every diameter.
        let circle = Moments { area: std::f64::consts::PI, yy: std::f64::consts::FRAC_PI_4,
            zz: std::f64::consts::FRAC_PI_4, ..Moments::default() };
        let [a, b, c] = circle.inverse_bending();
        assert_eq!((a, b), (c, 0.));
        let stock = StockModel::blank([30., 12., 3.]);
        let mut beam = DynamicSections::new(&stock, stock.field(), true);
        let sample = |b: &DynamicSections, y, z| b.flex_vector_at_x(11.23, y, z, 3500.).unwrap();
        assert_eq!(sample(&beam, 0., 0.), [0., 0.]);
        let weak = sample(&beam, 0., 1.)[1];
        assert!((weak / sample(&beam, 1., 0.)[0] - 16.).abs() < 1e-8);
        assert!((beam.flex_at_x(11.23, 1., 3500.).unwrap() - weak).abs() < 1e-10);
        let mut cut = stock.clone();
        cut.cut_disc(cam_core::geom::P2::new(-5., 4.), 4., 2.);
        for (k, &d) in cut.field().depth.iter().enumerate().filter(|(_, d)| **d > 0.) {
            beam.remove(k, std::iter::once((0., d)));
        }
        beam.refresh();
        let full = DynamicSections::new(&cut, cut.field(), true);
        let coupled = sample(&beam, 1., 0.)[1];
        assert!(coupled.abs() > 1e-9);
        assert!((coupled - sample(&beam, 0., 1.)[0]).abs() < 1e-12);
        for (a, b) in sample(&beam, 2., -3.).into_iter().zip(sample(&full, 2., -3.)) {
            assert!((a - b).abs() < 1e-10);
        }
    }

    #[test]
    fn wave10_incremental_matches_full_section_scan() {
        let stock = StockModel::blank([60., 12., 8.]);
        let mut beam = DynamicSections::new(&stock, stock.field(), true);
        let mut cut = stock.clone();
        cut.cut_disc(cam_core::geom::P2::new(-15., 2.), 6., 5.);
        let (nx, _) = cut.grid();
        for (k, &depth) in cut.field().depth.iter().enumerate() {
            if depth > 0. {
                beam.remove(k, std::iter::once((0., depth)));
            }
        }
        beam.refresh();
        let after = Sections::read(&cut);
        for i in 0..nx {
            let (l, value) = after.flex(i, 5., 3500.).unwrap();
            assert!((beam.flex_at_x(l - 30., 5., 3500.).unwrap() - value).abs() < 1e-9);
        }
    }

    #[test]
    fn wave10_mid_cut_neck_and_severance() {
        let stock = StockModel::blank([60., 12., 8.]);
        // A deliberately different grid straddles the physical slice boundaries.
        let field = crate::cmd::cam_field::Field::at_cell([60., 12., 8.], 0.2);
        let mut beam = DynamicSections::new(&stock, &field, true);
        let neck = |beam: &mut DynamicSections, lo, hi| {
            let mut volume = 0.;
            for row in 0..field.ny {
                for column in 50..75 {
                    volume += beam.remove(row * field.nx + column, std::iter::once((lo, hi))).0;
                }
            }
            assert!((volume - 5. * 12. * (hi - lo)).abs() < 1e-8);
        };
        let load = |beam: &DynamicSections| beam.flex_at_x(19.123, 5., 3500.);
        let before = load(&beam).unwrap();
        assert!((before - 5. * 49.123_f64.powi(3) / (3. * 3500. * 512.)).abs() < 1e-9);
        neck(&mut beam, 0., 5.);
        beam.refresh();
        assert!(load(&beam).unwrap() > before);
        neck(&mut beam, 5., 8.);
        beam.refresh();
        assert!(load(&beam).is_none());
        assert!(beam.flex_vector_at_x(19.123, 5., 0., 3500.).is_none());
    }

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

pub(crate) const FLEX_LIMIT_MM: f64 = 0.030;

/// Mean transverse load proxy P/v. Kc in N/mm², feed in mm/min.
pub(crate) fn milling_load(kc: f64, ap: f64, ae: f64, feed: f64, diameter: f64, rpm: f64) -> Option<f64> {
    let f = kc * ap * ae * feed / (std::f64::consts::PI * diameter * rpm);
    (rpm > 0. && diameter > 0. && f.is_finite() && f > 0.).then_some(f)
}

/// Per mount, outside the sweep. Projection provenance is independent of the other defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ResolvedToolFlex {
    pub tool: i64,
    pub length: f64,
    pub measured: bool,
    pub hss: bool,
    pub core: f64,
    pub holder: f64,
}

impl ResolvedToolFlex {
    pub fn resolve(
        saved: &crate::schema::cam::CamFlexTool,
        runtime: Option<&crate::schema::cam::CamFlexTool>,
        machine_holder: Option<f64>,
        flute: f64,
        overall: Option<f64>,
    ) -> Result<Self, &'static str> {
        let projection = runtime.and_then(|v| v.stickout_mm).or(saved.stickout_mm);
        if projection.is_some_and(|x| !x.is_finite() || x <= 0. || x < flute || overall.is_some_and(|o| x > o)) {
            return Err("stickout_mm must be between the effective flute and overall lengths");
        }
        let substrate = runtime.and_then(|v| v.substrate.as_deref()).or(saved.substrate.as_deref()).unwrap_or("carbide");
        if !matches!(substrate, "carbide" | "hss") {
            return Err("substrate must be carbide or hss");
        }
        let core = runtime.and_then(|v| v.core_ratio).or(saved.core_ratio).unwrap_or(0.8);
        if !(0.40..=1.).contains(&core) {
            return Err("core_ratio must be between 0.40 and 1.0");
        }
        let holder = runtime.and_then(|v| v.holder_compliance_um_per_n)
            .or(saved.holder_compliance_um_per_n).or(machine_holder).unwrap_or(0.);
        if !holder.is_finite() || holder < 0. {
            return Err("holder_compliance_um_per_n must be finite and nonnegative");
        }
        Ok(Self {
            tool: saved.tool,
            length: projection.unwrap_or_else(|| (flute + 3.).min(overall.unwrap_or(f64::INFINITY))),
            measured: projection.is_some(), hss: substrate == "hss", core, holder,
        })
    }

    pub fn view(self) -> crate::schema::cam::CamMountView {
        crate::schema::cam::CamMountView {
            stickout_mm: self.length,
            basis: if self.measured { "measured" } else { "estimated" }.into(),
            substrate: if self.hss { "hss" } else { "carbide" }.into(),
            core_ratio: self.core,
            holder_compliance_um_per_n: self.holder,
        }
    }

    pub fn beam(self, d: f64, shank: f64, flute: f64) -> Option<ToolBeam> {
        let length = self.length;
        if !(d > 0. && shank > 0. && flute > 0. && length > 0.) {
            return None;
        }
        let fluted = flute.min(length).powi(3);
        let e = if self.hss { 210_000. } else { 600_000. };
        let beam = 64. / (3. * e * std::f64::consts::PI)
            * (fluted / (self.core * d).powi(4) + (length.powi(3) - fluted) / shank.powi(4));
        let compliance = beam + self.holder / 1000.;
        (compliance.is_finite() && compliance > 0.).then_some(ToolBeam { mount: self, compliance, beam })
    }
}

#[derive(Clone, Copy)]
pub(crate) struct ToolBeam {
    pub mount: ResolvedToolFlex,
    pub compliance: f64,
    pub beam: f64,
}

#[derive(Clone, Copy, Default)]
struct Moments {
    area: f64,
    sy: f64,
    sz: f64,
    yy: f64,
    zz: f64,
    yz: f64,
}

impl Moments {
    fn read(stock: &StockModel, i: usize) -> Self {
        let mut slice = Self::default();
        let dy = stock.field().cell_size()[1];
        let (nx, ny) = stock.grid();
        for j in 0..ny {
            let y = stock.field().cell_centre(i, j)[1];
            stock.for_each_cell_interval(j * nx + i, |lo, hi| slice.add(y, dy, lo, hi, 1.));
        }
        slice
    }

    fn add(&mut self, y: f64, dy: f64, lo: f64, hi: f64, weight: f64) {
        let h = hi - lo;
        let z = -0.5 * (lo + hi);
        let da = dy * h * weight;
        self.area += da;
        self.sy += da * y;
        self.sz += da * z;
        self.yy += da * (y * y + dy * dy / 12.);
        self.zz += da * (z * z + h * h / 12.);
        self.yz += da * y * z;
    }

    // Bending about Z resists displacement in Y. Use the centred Gram
    // matrix in displacement coordinates, including the signed product.
    fn inverse_bending(self) -> [f64; 3] {
        let iy = self.zz - self.sz * self.sz / self.area;
        let iz = self.yy - self.sy * self.sy / self.area;
        let iyz = self.yz - self.sy * self.sz / self.area;
        let det = iy * iz - iyz * iyz;
        [iy / det, -iyz / det, iz / det]
    }

    fn minimum(self) -> f64 {
        if self.area <= 1e-9 {
            return 0.;
        }
        let iy = self.zz - self.sz * self.sz / self.area;
        let iz = self.yy - self.sy * self.sy / self.area;
        let iyz = self.yz - self.sy * self.sz / self.area;
        0.5 * (iy + iz - (iy - iz).hypot(2. * iyz))
    }
}

/// Exact overlap of a verifier cell with a physical stock slice. The two grids
/// never move within an index. Map each axis once instead of dividing, rounding
/// and clipping again for every depth change, including tiny helical moves.
struct Overlap {
    index: usize,
    centre: f64,
    width: f64,
}

fn overlaps(count: usize, step: f64, source: usize, pitch: f64) -> Vec<Vec<Overlap>> {
    (0..count)
        .map(|k| {
            let low = k as f64 * step;
            let high = low + step;
            let first = (low / pitch) as usize;
            let end = source.min((high / pitch).ceil() as usize);
            let mut pieces = Vec::with_capacity(end.saturating_sub(first));
            for index in first..end {
                let left = index as f64 * pitch;
                let a = left.max(low);
                let b = (left + pitch).min(high);
                if b > a {
                    pieces.push(Overlap { index, centre: (a + b - source as f64 * pitch) * 0.5, width: b - a });
                }
            }
            pieces
        })
        .collect()
}

/// Fenwick sums integrate 1/I, x/I and x²/I from the negative-X jaw.
/// Stock can only disappear, so the first severed slice moves towards the jaw.
pub(crate) struct DynamicSections {
    x: Vec<Vec<Overlap>>,
    y: Vec<Vec<Overlap>>,
    // Physical bands flattened by column. A verifier delta visits these without
    // another split-band hash lookup or another scan of the source field.
    columns: usize,
    offsets: Vec<usize>,
    bands: Vec<(f64, f64)>,
    width: f64,
    slices: Vec<Moments>,
    inverse: Vec<f64>,
    tree: Vec<[f64; 3]>,
    transverse: Vec<[f64; 3]>,
    bending: Vec<[[f64; 3]; 3]>,
    dirty: Vec<bool>,
    touched: Vec<usize>,
    stop: usize,
    dx: f64,
}

impl DynamicSections {
    pub fn new(stock: &StockModel, field: &crate::cmd::cam_field::Field, bending: bool) -> Self {
        let [dx, dy] = stock.field().cell_size();
        let [cw, ch] = field.cell_size();
        let (n, rows) = stock.grid();
        // Clip-only indexes need no moment storage, updates or Fenwick sums.
        let count = if bending { n } else { 0 };
        let mut slices = vec![Moments::default(); count];
        let mut offsets = Vec::with_capacity(n * rows + 1);
        let mut bands = Vec::with_capacity(n * rows);
        offsets.push(0);
        for j in 0..rows {
            let y = stock.field().cell_centre(0, j)[1];
            for i in 0..n {
                stock.for_each_cell_interval(j * n + i, |lo, hi| {
                    if let Some(slice) = slices.get_mut(i) {
                        slice.add(y, dy, lo, hi, 1.);
                    }
                    bands.push((lo, hi));
                });
                offsets.push(bands.len());
            }
        }
        let mut beam = Self {
            x: overlaps(field.nx, cw, n, dx),
            y: overlaps(field.ny, ch, rows, dy),
            width: stock.field().width,
            offsets,
            bands,
            dx,
            columns: n,
            stop: count,
            slices,
            inverse: vec![0.; count],
            transverse: vec![[0.; 3]; count],
            bending: vec![[[0.; 3]; 3]; count + 1],
            tree: vec![[0.; 3]; count + 1],
            dirty: vec![true; count],
            touched: (0..count).collect(),
        };
        beam.refresh();
        beam
    }

    /// Clip each verifier delta against the original physical bands. The
    /// conservative collision field may include extra stock at cell boundaries.
    /// Return physical volume and maximum axial engagement (excluding voids).
    #[inline]
    pub fn remove(&mut self, cell: usize, removed: impl Iterator<Item = (f64, f64)> + Clone) -> (f64, f64) {
        let nx = self.x.len();
        let mut volume = 0.;
        let mut ap = 0_f64;
        for x in &self.x[cell % nx] {
            let i = x.index;
            let weight = -x.width / self.dx;
            for y in &self.y[cell / nx] {
                let k = y.index * self.columns + i;
                // Sum disjoint contact along Z, never across neighbouring XY columns.
                let mut cell_ap = 0.;
                for &(a, b) in &self.bands[self.offsets[k]..self.offsets[k + 1]] {
                    for (lo, hi) in removed.clone() {
                        let (l, r) = (a.max(lo), b.min(hi));
                        if l < r {
                            cell_ap += r - l;
                            if let Some(slice) = self.slices.get_mut(i) {
                                slice.add(y.centre, y.width, l, r, weight);
                            }
                        }
                    }
                }
                if cell_ap > 0. {
                    ap = ap.max(cell_ap);
                    volume += x.width * y.width * cell_ap;
                    if let Some(dirty) = self.dirty.get_mut(i) && !*dirty {
                        *dirty = true;
                        self.touched.push(i);
                    }
                }
            }
        }
        (volume, ap)
    }

    pub fn refresh(&mut self) {
        for i in self.touched.drain(..) {
            self.dirty[i] = false;
            let moment = self.slices[i].minimum();
            if moment <= 1e-9 {
                self.stop = self.stop.min(i);
                continue;
            }
            let tensor = self.slices[i].inverse_bending();
            let old = std::mem::replace(&mut self.transverse[i], tensor);
            let inv = moment.recip();
            let w = (inv - self.inverse[i]) * self.dx;
            self.inverse[i] = inv;
            let x = (i as f64 + 0.5) * self.dx;
            let mut k = i + 1;
            while k < self.tree.len() {
                for (j, row) in self.bending[k].iter_mut().enumerate() {
                    let dw = (tensor[j] - old[j]) * self.dx;
                    row[0] += dw;
                    row[1] += x * dw;
                    row[2] += (x * x + self.dx * self.dx / 12.) * dw;
                }
                let sums = &mut self.tree[k];
                sums[0] += w;
                sums[1] += x * w;
                sums[2] += (x * x + self.dx * self.dx / 12.) * w;
                k += k & k.wrapping_neg();
            }
        }
    }

    /// Setup-frame Y/Z displacement. The axial X component has no bending term.
    pub fn flex_vector_at_x(&self, x: f64, fy: f64, fz: f64, modulus: f64) -> Option<[f64; 2]> {
        let l = (x + self.width * 0.5).clamp(0., self.width);
        if self.stop == 0 || l > self.stop as f64 * self.dx + 1e-9 || modulus <= 0. {
            return None;
        }
        let mut k = self.stop.min((l / self.dx) as usize);
        let tail = (l - k as f64 * self.dx).powi(3) / 3.;
        let mut integral = self.transverse.get(k).copied().unwrap_or_default().map(|v| v * tail);
        while k != 0 {
            for (v, [a, b, c]) in integral.iter_mut().zip(self.bending[k]) {
                *v += l * l * a - 2. * l * b + c;
            }
            k &= k - 1;
        }
        let [yy, yz, zz] = integral;
        let delta = [(yy * fy + yz * fz) / modulus, (yz * fy + zz * fz) / modulus];
        delta.iter().all(|v| v.is_finite()).then_some(delta)
    }

    pub fn flex_at_x(&self, x: f64, force: f64, modulus: f64) -> Option<f64> {
        let width = self.width;
        let l = (x + width * 0.5).clamp(0., width);
        if l > self.stop as f64 * self.dx + 1e-9 || modulus <= 0. {
            return None;
        }
        let mut k = self.stop.min((l / self.dx) as usize);
        let rem = l - k as f64 * self.dx;
        let mut integral = self.inverse.get(k).copied().unwrap_or_default() * rem.powi(3) / 3.;
        while k != 0 {
            let [a, b, c] = self.tree[k];
            integral += l * l * a - 2. * l * b + c;
            k &= k - 1;
        }
        let delta = integral * force / modulus;
        (delta.is_finite() && delta >= 0.).then_some(delta)
    }
}
