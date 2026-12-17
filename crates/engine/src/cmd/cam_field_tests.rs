//! Tests for [`crate::cmd::cam_field`]: what a move takes off, when it takes it off, and what a
//! playback step costs.
//!
//! The simulation used to cut a move whole — the field at a time was the field of a cutter that
//! had already run the whole segment — so a plunge took nothing off until it had finished and the
//! next move started, and a long move made its material appear in one piece. Cutting the motion
//! in steps a quarter of the cutter's diameter long (`rezstep`, Kiri:Moto's rule) is what these
//! tests hold down.

use crate::cmd::cam_field::{Field, Move, Tip, advance, build, rezstep};
use crate::cmd::cam_mesh::CellRect;

/// A move over `[from, to]`, first at `t0` and last at `t1` seconds, cut by a 3.175 mm cutter.
fn mv(from: [f64; 3], to: [f64; 3], t0: f64, t1: f64) -> Move {
    Move { from, to, rapid: false, t0, t1, radius: 3.175 / 2.0, tip: Tip::Flat }
}

/// The same move, cut by a cutter of `radius` mm: the field sweeps per move, not per job.
fn mv_r(from: [f64; 3], to: [f64; 3], t0: f64, t1: f64, radius: f64) -> Move {
    Move { from, to, rapid: false, t0, t1, radius, tip: Tip::Flat }
}

fn field(size: [f64; 3], cell: f64) -> Field {
    Field::at_cell(size, cell)
}

/// How deep the field stands at `(x, y)`, mm below the top of the stock (0 = untouched).
fn depth_at(f: &Field, x: f64, y: f64) -> f64 {
    let [cw, ch] = f.cell_size();
    let i = (((x + f.width / 2.0) / cw).floor() as isize).clamp(0, f.nx as isize - 1) as usize;
    let j = (((y + f.height / 2.0) / ch).floor() as isize).clamp(0, f.ny as isize - 1) as usize;
    f.depth[j * f.nx + i]
}

/// Cells standing deeper than `eps`, mm.
fn cells_cut(f: &Field, eps: f64) -> usize {
    f.depth.iter().filter(|d| **d > eps).count()
}

/// The box of the cells that stand deeper than `eps` and shallower than everything else, as
/// `[i0, j0, i1, j1]`: where in the field the material came off.
fn cut_span(f: &Field) -> [usize; 4] {
    let (mut i0, mut j0, mut i1, mut j1) = (usize::MAX, usize::MAX, 0usize, 0usize);
    for j in 0..f.ny {
        for i in 0..f.nx {
            if f.depth[j * f.nx + i] > 1e-9 {
                i0 = i0.min(i);
                i1 = i1.max(i + 1);
                j0 = j0.min(j);
                j1 = j1.max(j + 1);
            }
        }
    }
    [i0, j0, i1, j1]
}

#[test]
fn the_step_is_a_quarter_of_the_diameter_and_never_more_than_a_quarter_millimetre() {
    // Kiri:Moto: `rezstep = min(tool.maxDiameter(), 1) / 4`. A 3.175 mm cutter is over the
    // millimetre cap, so its step is a quarter millimetre, not a quarter of its own diameter.
    assert!((rezstep(3.175 / 2.0) - 0.25).abs() < 1e-12, "a 3.175 mm cutter steps 0.25 mm");
    assert!((rezstep(0.4) - 0.2).abs() < 1e-12, "a 0.8 mm cutter steps a quarter of itself, 0.2 mm");
    assert!((rezstep(0.0) - 1e-3).abs() < 1e-12, "no cutter at all still steps a micron, never a division by zero");
}

#[test]
fn a_plunge_takes_its_material_off_as_it_goes_down() {
    // A 3 mm plunge that takes a second. At a quarter of the way down the pocket is a quarter
    // deep; cut whole, this move took nothing off at all until it ended (the disc sat at the
    // segment's start height, which is the top of the stock) and the material only went away
    // when the next move started travelling at depth.
    let base = field([20.0, 20.0, 8.0], 0.1);
    let moves = [mv([0.0, 0.0, 0.0], [0.0, 0.0, -3.0], 1.0, 2.0)];
    let mut deepest = Vec::new();
    for f in [0.25, 0.5, 0.75, 1.0] {
        let frame = build(&moves, &base, 1.0 + f);
        let cut = cells_cut(&frame.grid, 1e-9);
        eprintln!("plunge at {:.0} %: cut {cut} cells, deepest {:.3} mm", f * 100.0, -frame.min_z);
        assert!(cut > 0, "a plunge at {:.0} % has taken nothing off", f * 100.0);
        assert!(
            (frame.min_z + 3.0 * f).abs() < 0.05,
            "at {:.0} % down a 3 mm plunge the floor is {:.3} mm, not {:.3}",
            f * 100.0,
            frame.min_z,
            -3.0 * f
        );
        deepest.push(-frame.min_z);
    }
    assert!(deepest.windows(2).all(|w| w[1] > w[0]), "the plunge does not get deeper: {deepest:?}");
}

#[test]
fn a_long_move_takes_its_material_off_along_its_length_not_all_at_once() {
    // A 40 mm move at depth, two seconds long. The cut has to follow the cutter: a quarter of the
    // way through, the material is off a quarter of the way along.
    let base = field([60.0, 20.0, 8.0], 0.1);
    let moves = [mv([-20.0, 0.0, -1.0], [20.0, 0.0, -1.0], 10.0, 12.0)];
    let mut marks = Vec::new();
    for f in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let frame = build(&moves, &base, 10.0 + 2.0 * f);
        let [i0, _, i1, _] = cut_span(&frame.grid);
        let span_mm = if i1 > i0 { (i1 - i0) as f64 * 0.1 } else { 0.0 };
        eprintln!("move at {:.0} %: {span_mm:.1} mm of material off, {:.5} % of the stock", f * 100.0, frame.removed * 100.0);
        marks.push(span_mm);
    }
    // One diameter of slack at the start (the cutter's own width) and one at the end.
    let d = 3.175;
    assert!(marks[0] < d + 0.5, "at the start the cut is {} mm long, not just the cutter", marks[0]);
    for (k, m) in marks.iter().enumerate().skip(1) {
        let along = 40.0 * (k as f64 / 4.0);
        assert!(
            (*m - along).abs() < d + 1.0,
            "at {:.0} % the cut is {m:.1} mm long, not the {along:.1} mm the cutter has travelled",
            k as f64 * 25.0
        );
    }
}

#[test]
fn sweeping_a_level_move_is_exactly_cuting_it_whole() {
    // The step must not change what a level move leaves behind: the depth is the same along it,
    // so the union of the steps is the whole segment's cut, cell for cell and bit for bit.
    let radius = 3.175 / 2.0;
    let whole = {
        let mut f = field([40.0, 20.0, 6.0], 0.1);
        f.cut([-15.0, -3.0, -2.0], [15.0, 4.0, -2.0], radius, Tip::Flat);
        f
    };
    let stepped = {
        let mut f = field([40.0, 20.0, 6.0], 0.1);
        f.sweep([-15.0, -3.0, -2.0], [15.0, 4.0, -2.0], radius, Tip::Flat);
        f
    };
    assert_eq!(whole.checksum(), stepped.checksum(), "a level move cut in steps is the move cut whole");
    assert_eq!(whole.depth, stepped.depth);
}

#[test]
fn a_job_whose_tools_differ_sweeps_each_move_at_its_own_radius() {
    // Rough with a 6 mm cutter, finish with a 1 mm one, both cutting at the same depth. The wide
    // pass has to take off a wide strip and the narrow pass a thin one: one radius for the whole
    // field could only do one of the two, cutting the finish pass three times too wide or leaving
    // the roughing pass uncut.
    let base = field([40.0, 20.0, 6.0], 0.1);
    let moves = [
        mv_r([-15.0, 0.0, -2.0], [-14.9, 0.0, -2.0], 0.0, 0.5, 3.0),
        mv_r([15.0, 0.0, -2.0], [15.1, 0.0, -2.0], 0.5, 1.0, 0.5),
    ];
    let frame = build(&moves, &base, 1.0);
    assert!(depth_at(&frame.grid, -15.0, 2.5) > 1.5, "the 6 mm cutter reaches 2.5 mm off its line");
    assert_eq!(depth_at(&frame.grid, 15.0, 2.5), 0.0, "the 1 mm cutter cut 2.5 mm off its line");
    assert!(depth_at(&frame.grid, 15.0, 0.4) > 1.5, "the 1 mm cutter cuts under itself");
    assert!(depth_at(&frame.grid, -15.0, 1.0) > 1.5, "the 6 mm cutter cuts 1 mm off its line");
}

#[test]
fn a_move_across_ten_cells_costs_well_under_a_millisecond() {
    // The bound the viewport is designed around: a step of the cut that touches a ten by ten cell
    // patch has to cost a fraction of a frame, so playback can cut every frame at 60 Hz.
    let grid = [63.5, 63.5, 9.525];
    let mut f = field(grid, 0.1);
    // Warm the pages: the first touch of the field's 3 MB is the allocator's fault, not the cut's.
    let _ = f.depth.iter().fold(0.0_f64, |a, b| a + b);

    // A ten by ten cell patch: a 0.8 mm cutter moving 0.2 mm covers 1.0 x 0.8 mm of cells. Timed
    // over many sweeps: one clock reading costs more than one sweep here, and the machine is
    // shared, so a single reading upstairs is noise.
    let mut small = 0usize;
    let t0 = std::time::Instant::now();
    for k in 0..200 {
        #[allow(clippy::cast_precision_loss)]
        let z = -1.0 - k as f64 * 1e-4;
        let at = f.sweep([0.0, 0.0, z], [0.2, 0.0, z], 0.4, Tip::Flat);
        small = small.max(at.map_or(0, |r: CellRect| (r.i1 - r.i0) * (r.j1 - r.j0)));
    }
    let small_ms = t0.elapsed().as_secs_f64() * 1e3 / 200.0;

    // The pinned job's own numbers: its 3.175 mm cutter, one millimetre of travel — a patch of
    // 42 x 32 cells, which is what a frame of its playback actually cuts.
    let mut wide = 0usize;
    let t1 = std::time::Instant::now();
    for k in 0..200 {
        #[allow(clippy::cast_precision_loss)]
        let z = -2.0 - k as f64 * 1e-4;
        let at = f.sweep([-10.0, 0.0, z], [-9.0, 0.0, z], 3.175 / 2.0, Tip::Flat);
        wide = wide.max(at.map_or(0, |r: CellRect| (r.i1 - r.i0) * (r.j1 - r.j0)));
    }
    let wide_ms = t1.elapsed().as_secs_f64() * 1e3 / 200.0;
    eprintln!("cut on a 635 x 635 field: {small} cells in {small_ms:.4} ms; {wide} cells in {wide_ms:.4} ms");
    assert!(small_ms < 0.1, "a ten-by-ten cell move costs {small_ms:.4} ms, not a fraction of that");
    assert!(wide_ms < 0.5, "a move over {wide} cells costs {wide_ms:.4} ms, which is not well under a millisecond");
}

#[test]
fn a_step_over_a_long_move_costs_only_the_ground_it_crossed() {
    // A playback step has to be bounded by the clock, not by the move: a step over a 60 mm move
    // cuts the couple of millimetres the tool covered since the last frame, whatever fraction of
    // the move the cutter is standing in. Cutting the whole prefix again every frame is what made
    // a step cost grow with the move and the dirty box cover the whole slot.
    let mut f = field([63.5, 63.5, 9.525], 0.1);
    let moves = [mv([-30.0, 0.0, -1.5], [30.0, 0.0, -1.5], 0.0, 6.0)];
    let _ = f.depth.iter().fold(0.0_f64, |a, b| a + b);
    let mut widest = 0.0_f64;
    let t0 = std::time::Instant::now();
    let mut at = 0.0;
    for k in 1..=300 {
        #[allow(clippy::cast_precision_loss)]
        let t = 6.0 * k as f64 / 300.0;
        if let Some(r) = advance(&moves, &mut f, at, t) {
            let mm = (r.i1 - r.i0) as f64 * 0.1;
            widest = widest.max(mm);
        }
        at = t;
    }
    let ms = t0.elapsed().as_secs_f64() * 1e3 / 300.0;
    eprintln!("300 steps over a 60 mm move: widest step {widest:.1} mm of ground, {ms:.3} ms a step");
    // 20 mm a second over a 60 mm move: a 0.02 s step travels 0.4 mm, and the cutter is 3.175 wide.
    assert!(widest < 20.0, "a step reported {widest:.1} mm of ground on a 60 mm move");
    assert!(ms < 0.5, "a step over a long move costs {ms:.3} ms");
}

#[test]
fn advancing_step_by_step_is_the_same_field_as_one_build() {
    // A playback step advances the field it already has; a scrub rebuilds it from the motion. The
    // two have to agree, or the picture at a time would depend on how the clock got there. Every
    // move here is level or straight down — the pinned job's own kinds of move — where a step's
    // cut is exactly a piece of the move's cut.
    let base = field([40.0, 40.0, 8.0], 0.2);
    let moves = vec![
        mv([0.0, 0.0, 0.0], [0.0, 0.0, -2.0], 0.0, 0.5),
        mv([-12.0, -12.0, -2.0], [12.0, -12.0, -2.0], 0.5, 1.5),
        mv([12.0, -12.0, -2.0], [12.0, 12.0, -2.0], 1.5, 2.5),
        mv([12.0, 12.0, -2.0], [-6.0, 10.0, -2.0], 2.5, 3.4),
        mv([-6.0, 10.0, -2.0], [-6.0, 10.0, -4.0], 3.4, 4.2),
    ];
    let total = 4.2;
    let mut walked = base.clone();
    let mut at = 0.0;
    let mut touched: Option<CellRect> = None;
    for k in 1..=84 {
        let t = total * k as f64 / 84.0;
        if let Some(r) = advance(&moves, &mut walked, at, t) {
            touched = Some(match touched {
                Some(c) => c.union(r),
                None => r,
            });
        }
        at = t;
    }
    let fresh = build(&moves, &base, total);
    let touched = touched.expect("84 steps cut something");
    eprintln!(
        "84 steps: checksum {:016x} against {:016x}, {} cells touched",
        walked.checksum(),
        fresh.grid.checksum(),
        (touched.i1 - touched.i0) * (touched.j1 - touched.j0)
    );
    assert_eq!(walked.checksum(), fresh.grid.checksum(), "stepping to the end is not building the end");
    assert_eq!(walked.depth, fresh.grid.depth);
    // The box the steps reported is the box of everything that changed.
    let span = cut_span(&fresh.grid);
    assert!(touched.i0 <= span[0] && touched.j0 <= span[1] && touched.i1 >= span[2] && touched.j1 >= span[3]);
}

#[test]
fn a_step_that_cuts_nothing_reports_nothing() {
    // A rapid over the top of the stock cuts nothing, and a step that cuts nothing must say so:
    // the viewport rebuilds no geometry and uploads nothing for it.
    let base = field([30.0, 30.0, 6.0], 0.2);
    let mut f = base.clone();
    let moves = [mv([-10.0, -10.0, 5.0], [10.0, 10.0, 5.0], 0.0, 1.0)];
    assert_eq!(advance(&moves, &mut f, 0.0, 0.5), None, "a rapid above the stock cut something");
    assert_eq!(f.checksum(), base.checksum());
    // And a second pass at a depth already cut is no change either.
    let moves = [mv([-10.0, 0.0, -2.0], [10.0, 0.0, -2.0], 0.0, 1.0)];
    assert!(advance(&moves, &mut f, 0.0, 1.0).is_some());
    assert_eq!(advance(&moves, &mut f, 1.0, 1.0), None, "re-cutting the same slot changed the field");
}

// The far zoom draws the stock over a gathered field instead of the field itself (t_9719d538: the
// machine's framing draws a tenth of a millimetre as a fifth of a pixel, and the 814 k triangles
// that buys cost 8 ms a frame). What these hold down is that the gather is *safe* — a cut can be
// rounded out by one drawn cell, never rounded into material that the tool demonstrably removed —
// and that gathering step by step lands where gathering the whole field does.

#[test]
fn gathering_the_field_keeps_the_deepest_cell_of_each_block() {
    let mut f = field([40.0, 40.0, 6.0], 1.0);
    // One block's worth of cells: (5, 7) shallow, (6, 7) deep, both inside block (0, 0) at 8.
    f.depth[7 * f.nx + 5] = 1.2;
    f.depth[7 * f.nx + 6] = 3.4;
    let coarse = f.downsampled(8);
    assert_eq!([coarse.nx, coarse.ny], [5, 5], "40 cells at 8 a cell is 5 drawn cells");
    assert_eq!(coarse.depth[0], 3.4, "the block took the mean instead of the deepest cell");
    // And the drawn cell covers the same ground: the gather changes the grid, not the stock.
    assert_eq!((coarse.width, coarse.height), (f.width, f.height));
    assert!(coarse.depth.iter().skip(1).all(|d| *d == 0.0), "a block with no cut in it came out cut");
}

#[test]
fn a_cut_finer_than_a_drawn_cell_still_draws_cut() {
    // The reason the gather is a maximum and not a mean: an eighth of a millimetre is what a
    // spring pass leaves, and averaged over a 16-cell block it would be a sixteenth of that —
    // material standing where the tool went, drawn as a floor. The deepest cell is drawn, so the
    // cut never disappears; it can only grow by the width of one drawn cell.
    let mut f = field([40.0, 40.0, 6.0], 1.0);
    f.depth[9 * f.nx + 9] = 0.25;
    let coarse = f.downsampled(4);
    let block = coarse.depth[(9 / 4) * coarse.nx + (9 / 4)];
    assert_eq!(block, 0.25, "the cut was averaged away: {block} mm");
    let mean = 0.25 / 16.0;
    assert!(block > mean, "a mean would have drawn {mean} mm");
}

#[test]
fn gathering_a_step_at_a_time_is_the_same_as_gathering_whole() {
    // The banded mesher keeps its coarse copy in step with the cut, one dirty box at a time, so a
    // far view's picture keeps arriving instead of freezing at the first frame of the band. That
    // has to land exactly where a fresh gather of the whole field would.
    let mut f = field([30.0, 30.0, 6.0], 0.3);
    let mut coarse = f.downsampled(8);
    let cuts = [(3usize, 4usize, 11usize, 12usize, 0.4), (9, 5, 14, 9, 1.6), (0, 0, 1, 1, 2.5)];
    for (i0, j0, i1, j1, depth) in cuts {
        for j in j0..j1 {
            for i in i0..i1 {
                f.depth[j * f.nx + i] = f.depth[j * f.nx + i].max(depth);
            }
        }
        f.downsample_into(&mut coarse, 8, CellRect::new(i0, j0, i1, j1));
    }
    assert_eq!(coarse.depth, f.downsampled(8).depth, "a step's gather drifted from the whole gather");
}

#[test]
fn gathering_one_cell_a_cell_is_the_field_itself() {
    let mut f = field([20.0, 20.0, 4.0], 0.5);
    f.depth[3 * f.nx + 7] = 1.5;
    let same = f.downsampled(1);
    assert_eq!([same.nx, same.ny], [f.nx, f.ny]);
    assert_eq!(same.depth, f.depth);
}

#[test]
fn the_gathered_copy_carries_the_coverage_the_walls_are_lit_by() {
    // The painter lights the walls it finds from `cover` — 1 well inside the cutter's disc, a half
    // on the rim. A gathered copy that dropped it would light a far stock as if the cutter had run
    // over all of it.
    let mut f = field([40.0, 40.0, 6.0], 1.0);
    f.cover[7 * f.nx + 6] = 1.0;
    let coarse = f.downsampled(8);
    assert_eq!(coarse.cover[0], 1.0, "the drawn cell lost the cutter's coverage");
    assert!(coarse.cover[1] == 0.0, "coverage appeared in a block the cutter never entered");
}

fn float_bits(values: &[f64]) -> Vec<u64> {
    values.iter().map(|v| v.to_bits()).collect()
}

fn assert_same_cut(fast: &Field, reference: &Field) {
    assert_eq!(float_bits(&fast.depth), float_bits(&reference.depth));
    assert_eq!(float_bits(&fast.cover), float_bits(&reference.cover));
    assert_eq!(fast.end.as_deref().map(float_bits), reference.end.as_deref().map(float_bits));
    assert_eq!(fast.split_bands, reference.split_bands);
    let intervals = |f: &Field| {
        let mut bits: Vec<_> = f.non_disc_intervals.entries.iter().map(|(&cell, spans)| {
            let spans: Vec<_> = spans.iter().map(|&(lo, hi)| (lo.to_bits(), hi.to_bits())).collect();
            (cell, spans)
        }).collect();
        bits.sort_unstable_by_key(|entry| entry.0);
        bits
    };
    assert_eq!(intervals(fast), intervals(reference));
    for cell in 0..fast.depth.len() {
        assert_eq!(fast.non_disc_intervals.contains_key(&cell), fast.non_disc_intervals.entries.contains_key(&cell));
    }
}

fn sweep_cases() -> Vec<([f64; 3], [f64; 3], f64, Tip)> {
    use super::{Ball, Bull, Cone};
    vec![
        ([-3.0, 0.0, 1.0], [3.0, 0.0, 0.0], 1.5, Tip::Flat),
        ([-4.0, 0.0, -2.0], [4.0, 0.0, -2.0], 1.5, Tip::Flat),
        ([4.0, 0.0, -2.0], [-4.0, 0.0, -2.0], 1.5, Tip::Flat),
        ([-4.0, -2.1, 0.1], [4.0, 2.3, -3.75], 0.83, Tip::Flat),
        ([-3.1, 1.2, -3.8], [2.7, -1.7, -3.8], 1.25, Tip::Ball(Ball::new(1.25).unwrap())),
        ([0.0, -3.0, -4.0], [0.0, 3.0, -4.0], 1.25, Tip::Bull(Bull::new(1.25, 0.4).unwrap())),
        ([-3.0, -1.6, -4.2], [3.0, 0.7, -5.0], 1.25, Tip::Cone(Cone::new(0.15, 0.6, 1.25).unwrap())),
        ([0.0, 0.0, 1.0], [0.0, 0.0, -12.0], 0.85, Tip::Flat),
    ]
}

#[test]
fn fast_sweeps_match_four_corner_reference_after_every_move() {
    for split in [false, true] {
        let mut fast = field([10.0, 8.2, 8.0], 0.25);
        let mid = (fast.ny / 2) * fast.nx + fast.nx / 2;
        if split {
            let mut ends = vec![8.0; fast.depth.len()];
            ends[mid] = 1.0;
            fast = fast.with_ends(ends);
            fast.split_bands.insert(mid, vec![(0.0, 1.0), (3.0, 8.0)]);
        }
        let mut reference = fast.clone();
        for (a, b, radius, tip) in sweep_cases() {
            assert_eq!(fast.sweep(a, b, radius, tip), reference.sweep_reference(a, b, radius, tip));
            assert_same_cut(&fast, &reference);
        }
        assert!(!fast.has_split_bands());
    }
}

#[test]
fn a_single_ulp_at_the_rim_or_stock_threshold_uses_the_reference_decision() {
    let rim = 1.0_f64.to_bits();
    let surface = (-1e-9_f64).to_bits();
    for radius in [rim - 1, rim, rim + 1].map(f64::from_bits) {
        for z in [surface - 1, surface, surface + 1].map(f64::from_bits) {
            let mut fast = field([4.0, 4.0, 2.0], 0.5);
            let mut reference = fast.clone();
            let p = [0.25, 0.25, z];
            assert_eq!(fast.sweep(p, p, radius, Tip::Flat), reference.sweep_reference(p, p, radius, Tip::Flat));
            assert_same_cut(&fast, &reference);
            // Centre (1.25, 0.25) is exactly 1 mm from the axis.
            assert_eq!(fast.depth[4 * fast.nx + 6] > 0.0, radius >= 1.0 && z < -1e-9);
        }
    }
}

#[test]
fn padded_arc_and_exact_rim_match_reference_including_conservative_only_changes() {
    let mut fast = field([8.0, 8.0, 6.0], 0.5);
    let mut reference = fast.clone();
    let p = [0.25, 0.25, -6.0];
    for (r, pad, err) in [(1.0, 0.0, 0.0), (1.0, 0.4, 0.2), (1.5, 0.0, 0.16)] {
        let dirty = fast.cut_with_snapshot_padded_arc(p, p, r, pad, Tip::Flat, err, Field::snapshot_cell);
        assert_eq!(dirty, reference.cut_piece::<false, false>(fearless_simd::Level::fallback(), p, p, r, pad, Tip::Flat, err, Field::snapshot_cell));
        assert_same_cut(&fast, &reference);
    }
    assert!(!fast.non_disc_intervals.is_empty());
    for f in [&mut fast, &mut reference] {
        f.depth.fill(6.0);
        f.cover.fill(1.0);
    }
    let dirty = fast.cut(p, p, 2.0, Tip::Flat);
    assert!(dirty.is_some());
    assert_eq!(dirty, reference.cut_piece::<false, false>(fearless_simd::Level::fallback(), p, p, 2.0, 0.0, Tip::Flat, 0.0, Field::snapshot_cell));
    assert_same_cut(&fast, &reference);
    assert!(fast.non_disc_intervals.is_empty());
}

#[test]
fn depth_only_matches_reference_bitwise_and_leaves_auxiliary_channels_alone() {
    let mut fast = field([10.0, 8.2, 8.0], 0.25);
    let ends = (0..fast.depth.len()).map(|i| if i % 3 == 0 { 2.3 } else { 8.0 }).collect();
    fast = fast.with_ends(ends);
    let mid = fast.depth.len() / 2;
    fast.non_disc_intervals.insert(mid, vec![(0.0, 8.0)]);
    let mut reference = fast.clone();
    for (a, b, radius, tip) in sweep_cases() {
        fast.sweep_at_level::<true>(fearless_simd::Level::new(), a, b, radius, tip, 0.0, 1.0);
        reference.sweep_reference(a, b, radius, tip);
        assert_eq!(float_bits(&fast.depth), float_bits(&reference.depth));
        assert!(fast.cover.iter().all(|v| v.to_bits() == 0));
        assert_eq!(fast.non_disc_intervals.keys().count(), 1);
        assert_eq!(fast.non_disc_intervals.get(&mid).unwrap(), &[(0.0, 8.0)]);
    }
}

#[test]
fn wave8_native_chunks_match_scalar_at_word_boundaries_and_tails() {
    use fearless_simd::Level;
    let mut seed = Field::filled(67, 7, 10.0, 1.4, 8.0);
    for cell in [63, 64, 65] {
        seed.non_disc_intervals.insert(cell, vec![(0.0, 8.0)]);
    }
    assert_eq!(seed.non_disc_intervals.interval_presence_mask(62, 4), 0b1110);
    assert_eq!(seed.non_disc_intervals.interval_presence_mask(63, 2), 3);
    seed.non_disc_intervals.remove(&64);
    assert_eq!(seed.non_disc_intervals.interval_presence_mask(63, 4), 0b101);
    let mut ends = vec![8.0; seed.depth.len()];
    ends[64] = 1.0;
    seed = seed.with_ends(ends);
    seed.split_bands.insert(64, vec![(0.0, 1.0), (3.0, 8.0)]);
    for (a, b, r, tip) in sweep_cases() {
        for (pad, err) in [(0.0, 0.0), (0.28, 0.07)] {
            let mut scalar = seed.clone();
            let mut native = seed.clone();
            let mut reference = seed.clone();
            for _ in 0..2 {
                let run = |f: &mut Field, level| f.cut_piece::<false, true>(level, a, b, r, pad, tip, err, Field::snapshot_cell);
                let expected = reference.cut_piece::<false, false>(Level::fallback(), a, b, r, pad, tip, err, Field::snapshot_cell);
                assert_eq!(run(&mut scalar, Level::fallback()), expected);
                assert_eq!(run(&mut native, Level::new()), expected);
                assert_same_cut(&native, &scalar);
                assert_same_cut(&native, &reference);
            }
            scalar = seed.clone();
            scalar.split_bands.clear();
            native = scalar.clone();
            for (f, level) in [(&mut scalar, Level::fallback()), (&mut native, Level::new())] {
                f.cut_piece::<true, true>(level, a, b, r, pad, tip, err, Field::snapshot_cell);
            }
            assert_same_cut(&native, &scalar);
        }
    }
}

#[test]
fn wave8b_mixed_flat_chunks_preserve_snapshot_order_and_bounds() {
    use fearless_simd::Level;
    let mut seed = field([8.25, 1.25, 6.0], 0.25);
    // At y=0 the first pair is a rim cell followed by a fully covered
    // cell. Subsequent pairs mix ordinary and conservative cells.
    let row = 2 * seed.nx;
    for i in [13, 16, 19] {
        seed.non_disc_intervals.insert(row + i, vec![(0.0, 6.0)]);
    }
    let p = [0.0, 0.0, -2.0];
    let run = |level| {
        let mut f = seed.clone();
        let mut snapshots = Vec::new();
        let dirty = f.cut_piece::<false, true>(level, p, p, 1.31, 0.0, Tip::Flat, 0.0, |stock, cell| {
            snapshots.push((cell, float_bits(&stock.depth), float_bits(&stock.cover)));
            stock.snapshot_cell(cell)
        });
        (f, dirty, snapshots)
    };
    let (native, dirty, trace) = run(Level::new());
    let (scalar, expected, scalar_trace) = run(Level::fallback());
    assert!(trace.iter().any(|(cell, _, _)| *cell == row + 11));
    assert_eq!(trace, scalar_trace);
    assert_eq!(dirty, expected);
    assert_same_cut(&native, &scalar);
    assert_eq!(dirty, seed.sweep_reference(p, p, 1.31, Tip::Flat));
    assert_same_cut(&native, &seed);
    assert_eq!(native.non_disc_intervals.get(&(row + 16)).unwrap(), &[(2.0, 6.0)]);
}

fn wave8b_tips() -> [Tip; 4] {
    use super::{Ball, Bull, Cone};
    [
        Tip::Flat,
        Tip::Ball(Ball::new(1.25).unwrap()),
        Tip::Bull(Bull::new(1.25, 0.375).unwrap()),
        Tip::Cone(Cone::new(0.25, 0.6, 1.25).unwrap()),
    ]
}

#[test]
fn wave8b_finishing_preserves_hypot_bits_and_profile_transitions() {
    use fearless_simd::Level;
    for tip in wave8b_tips() {
        for x in [0.0, 0.25_f64.next_down(), 0.25, 0.25_f64.next_up(), 0.875, 1.25] {
            let mut seed = field([5.125, 3.125, 5.0], 0.125);
            seed.non_disc_intervals.insert(12 * seed.nx + 20, vec![(0.0, 5.0)]);
            let point = [x, 0.0, -2.25];
            for (a, b) in [(point, point), (point, [-0.93, 0.71, -3.375])] {
                let mut reference = seed.clone();
                let expected = reference.sweep_reference(a, b, 1.25, tip);
                for level in [Level::fallback(), Level::new()] {
                    let mut full = seed.clone();
                    assert_eq!(full.sweep_at_level::<false>(level, a, b, 1.25, tip, 0.0, 1.0), expected);
                    assert_same_cut(&full, &reference);
                    let mut depth = seed.clone();
                    depth.sweep_at_level::<true>(level, a, b, 1.25, tip, 0.0, 1.0);
                    assert_eq!(float_bits(&depth.depth), float_bits(&reference.depth));
                    assert_eq!(depth.non_disc_intervals.entries, seed.non_disc_intervals.entries);
                }
            }
        }
    }
}

#[test]
#[ignore = "timing only, run optimized with --ignored --nocapture"]
fn wave8b_microbench_simd_vs_fallback() {
    use fearless_simd::Level;
    use std::hint::black_box;
    use std::time::Instant;

    fn time<const DEPTH_ONLY: bool>(level: Level, tip: Tip) -> f64 {
        let mut f = field([22.0, 8.0, 6.0], 0.10);
        let start = Instant::now();
        for i in 0..40 {
            let z = -1.0 - f64::from(i) * 0.1;
            let y = f64::from(i % 7) * 0.5 - 1.5;
            black_box(f.sweep_at_level::<DEPTH_ONLY>(level, [-9.0, y, z], [9.0, y + 0.75, z], 1.25, tip, 0.0, 1.0));
            black_box(&f);
        }
        start.elapsed().as_secs_f64() * 1000.0
    }

    for tip in wave8b_tips() {
        for (mode, run) in [("depth", time::<true> as fn(Level, Tip) -> f64), ("full", time::<false>)] {
            let scalar = run(Level::fallback(), tip);
            let native = run(Level::new(), tip);
            eprintln!("{mode} {tip:?} scalar {scalar:.2} ms, native {native:.2} ms, {:.2}x", scalar / native);
        }
    }
}
