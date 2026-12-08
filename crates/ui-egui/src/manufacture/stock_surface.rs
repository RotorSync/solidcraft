//! `manufacture` — the painter's stock surface: the block, the height field's shading, and the
//! mesh the walls and the floors are painted into. Split out of `stock.rs`, which draws the
//! frame around it; the wall contour itself is in `stock_walls.rs`.
//!
//! The GPU path draws the same stock as geometry and never comes through here. This is the
//! no-GPU fallback and the reference every measurement of the painter was taken on.

use super::*;

/// The tone a wall takes where the field has no gradient to give it one.
///
/// Read by the strip pass that builds `shade_soft` and by [`Surf::wall_tone`], the pass that
/// interpolates it; one constant, so the flat case and the shaded field cannot drift apart.
const SHADE_BASE: f32 = 0.62;

/// The mesh the painter draws the cut stock with, and every field derived from it.
///
/// The pass is one computation with a lot of working state: the drawn grid's heights, the shade
/// each cell takes, the direction a wall faces (measured, then averaged twice), the deepest
/// material around each cell — a wall is painted at the depth it stands on — and the cutter's
/// rim as a signed distance, which is what puts a wall's contour on the rim instead of on the
/// grid. It is built once per frame, and `stock_walls` reads it back.
pub(super) struct Surf {
    pub(super) view: CamView,
    pub(super) half_w: f64,
    pub(super) half_h: f64,
    /// The deepest cut in the whole field, mm: the tone ramp's far end.
    pub(super) deepest: f64,
    pub(super) nx: usize,
    pub(super) ny: usize,
    pub(super) cw: f64,
    pub(super) ch: f64,
    /// The drawn grid's first field cell and its stride, in field cells.
    pub(super) i0: usize,
    pub(super) j0: usize,
    pub(super) stride: usize,
    pub(super) cols: usize,
    pub(super) rows: usize,
    /// One depth per drawn vertex, positive downward, mm.
    pub(super) h: Vec<f32>,
    /// The shade each drawn cell takes, from the field's gradient and the occlusion pass.
    pub(super) shade: Vec<f32>,
    /// The averaged wall shade per drawn cell, as (lit × weight, weight).
    pub(super) shade_soft: Vec<(f32, f32)>,
    /// The deepest material within the occlusion window of each drawn cell, mm.
    pub(super) deep_col: Vec<f32>,
    /// The cutter's rim as a signed distance in cells, negative inside the cut.
    pub(super) rim: Vec<f32>,
}

impl Surf {
    /// A drawn cell's own corner, mm, in the stock's frame.
    pub(super) fn px(&self, c: usize) -> f64 {
        -self.half_w + (self.i0 + c * self.stride) as f64 * self.cw
    }

    pub(super) fn py(&self, r: usize) -> f64 {
        -self.half_h + (self.j0 + r * self.stride) as f64 * self.ch
    }

    /// Point in the field's own column units, so a face can be drawn half a cell wider than the
    /// cell it belongs to and still land where the field says.
    pub(super) fn px_f(&self, c: f32) -> f64 {
        -self.half_w + (self.i0 as f64 + f64::from(c) * self.stride as f64) * self.cw
    }

    pub(super) fn py_f(&self, r: f32) -> f64 {
        -self.half_h + (self.j0 as f64 + f64::from(r) * self.stride as f64) * self.ch
    }

    pub(super) fn point(&self, c: f32, r: f32, h: f32) -> Pos2 {
        self.view.at(self.px_f(c), self.py_f(r), -f64::from(h))
    }

    // A floor looks like cut metal: the same alloy as the top of the stock, and lit by the
    // surface it is — a floor is horizontal, so it faces the light exactly as the stock top
    // does. It used to darken by a third of the way to black over the stock's thickness,
    // which is a cue no real surface gives: every pocket floor came out 25 per cent darker
    // than the top face for no geometric reason, and a dark horizontal patch inside a bright
    // one reads as tilted away, i.e. as a raised pad rather than a hole. What is left is a
    // tenth of the old ramp — enough that two floors at different depths are a shade apart,
    // not enough to argue with the light. The depth itself is carried by the walls and by the
    // contact shadow the occlusion pass puts on the floor beside them.
    pub(super) fn tone(&self, depth: f32, s: f32) -> Color32 {
        let deepest = self.deepest;
        let f = (depth / deepest.max(1e-6) as f32).clamp(0.0, 1.0);
        let sink = 1.0 - 0.12 * f.powf(0.45);
        super::palette::stock_shaded(sink * s)
    }

    /// The heights of the drawn mesh and every field derived from them: the shade each cell
    /// takes, the direction a wall faces (smoothed), the deepest material around each cell and
    /// the occlusion.
    fn build(&mut self, grid: &Field) {
        let (cols, rows) = (self.cols, self.rows);
        let (i0, j0, stride) = (self.i0, self.j0, self.stride);
        let (nx, ny) = (self.nx, self.ny);
        let cw = self.cw;
        let h: Vec<f32> = (0..rows)
            .flat_map(|r| (0..cols).map(move |c| (r, c)))
            .map(|(r, c)| {
                let j = (j0 + r * stride).min(ny - 1);
                let i = (i0 + c * stride).min(nx - 1);
                grid.depth[j * nx + i] as f32
            })
            .collect();
        // Every real step down to a lower neighbour gets a vertical face of its own, lit by the
        // way it faces: a flat endmill's wall is a cliff, and the only thing that should break
        // it up is the 0.15 mm staircase it is sampled on.
        let light = KEY_LIGHT;
        let at = |c: usize, r: usize| -> f32 { h[r.min(rows - 1) * cols + c.min(cols - 1)] };
        // Floors and tops keep the shading of the field's own gradient, so a ramp still reads
        // as a ramp; walls are lit by which way they face.
        let step = (cw * stride as f64).max(1e-3) as f32;
        let mut shade = vec![1.0_f32; cols * rows];
        // The field's gradient, kept: it is the direction a wall faces, so a wall can be lit the
        // way a cylinder is lit instead of taking one of four axis tones and ribbing the circle.
        // It is read three cells wide, because one cell of a staircase wall points wherever that
        // step happened to face and shades as a rib.
        let mut grad = vec![(0.0_f32, 0.0_f32); cols * rows];
        let wide = 8_usize;
        let wstep = 2.0 * step * wide as f32;
        for r in 0..rows {
            for c in 0..cols {
                let dx = (at(c + wide, r) - at(c.saturating_sub(wide), r)) / wstep;
                let dy = (at(c, r + wide) - at(c, r.saturating_sub(wide))) / wstep;
                grad[r * cols + c] = (dx, dy);
                let n = (-dx, -dy, 1.0_f32);
                let len = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt().max(1e-6);
                let lambert = ((n.0 * light[0] + n.1 * light[1] + n.2 * light[2]) / len).clamp(-1.0, 1.0);
                shade[r * cols + c] = (0.42 + 0.62 * lambert.max(0.0)).clamp(0.35, 1.25);
            }
        }
        // The direction a wall faces sawtooths by a cell as a staircase boundary creeps
        // diagonally, and read straight off the field that striping lands on the wall as bands
        // about the width of the stencil — corrugated iron instead of a milled cylinder. Two
        // box passes over the direction field keep the rotation and drop the tread.
        let mut flat = grad.clone();
        {
            let mut pass = vec![(0.0_f32, 0.0_f32); cols * rows];
            for r in 0..rows {
                for c in 0..cols {
                    let lo = c.saturating_sub(wide);
                    let hi_c = (c + wide).min(cols - 1);
                    let (mut sx, mut sy, mut n) = (0.0_f32, 0.0_f32, 0.0_f32);
                    for cc in lo..=hi_c {
                        let (gx, gy) = flat[r * cols + cc];
                        sx += gx;
                        sy += gy;
                        n += 1.0;
                    }
                    pass[r * cols + c] = (sx / n, sy / n);
                }
            }
            for c in 0..cols {
                for r in 0..rows {
                    let lo = r.saturating_sub(wide);
                    let hi_r = (r + wide).min(rows - 1);
                    let (mut sx, mut sy, mut n) = (0.0_f32, 0.0_f32, 0.0_f32);
                    for rr in lo..=hi_r {
                        let (gx, gy) = pass[rr * cols + c];
                        sx += gx;
                        sy += gy;
                        n += 1.0;
                    }
                    flat[r * cols + c] = (sx / n, sy / n);
                }
            }
        }
        // The shade a wall takes, averaged over the wall instead of read point by point.
        //
        // `flat` above is a *direction* field and the strip pass still reads it a cell at a
        // time: two contour points a third of a cell apart — which is what the fragments tiling
        // one face are — can read it half a turn apart, because the ±`wide` difference that made
        // the gradient straddles a cell-scale tread in one axis and not in the other. The face
        // is one surface; what the reader is seeing there is the sampling, and every fragment
        // then paints a 1–2 px column of its own down the wall.
        //
        // Averaging the directions does not cure it: the sum nearly cancels, and the
        // normalisation hands the answer to whichever outlier is left. Averaging the *shade
        // those directions produce* does, because an outlier two cells wide is then a minority
        // in a ±`SHADE_CELLS` window. It is weighted by gradient magnitude so the flats — where
        // a direction is not defined at all — cannot vote, and the field is a scalar, so no
        // window of it can come back with a direction nobody measured.
        // How much of the direction a wall faces survives into its tone, and the tone it survives
        // around. The full Lambert term (0.42) makes a wall facing the light 0.81 and one facing
        // away 0.43 — an 88 % range — and on this job the far wall is not one surface: two faces
        // about 25° apart overlap in the same screen columns, so whichever paints last wins and
        // the winner alternates column by column. Measured at the pinned camera, that is 1 109 of
        // the far wall's 1 211 striped pixels. A shade band narrower than the eye's 12 % step
        // removes the column however the painter orders them, and still leaves the wall graded.
        // The band is specified as a *fraction of the wall's tone*, not as an absolute amount,
        // because the metric that judges this frame — a column darker or lighter than its
        // neighbours by 12 % of the local median — is relative: the same absolute band is 21 %
        // peak to peak around 0.57 and 17 % around 0.70, so an absolute band smuggles the tone
        // into the measurement (measured: far wall 0.77 → 0.35 → 0.33 % for a base of 0.57 → 0.64
        // → 0.70 with everything else unchanged). `SHADE_TILT` is that fraction: a wall facing the
        // light is 12 % brighter than one facing away, which is at the eye's step, not over it.
        const SHADE_TILT: f32 = 0.12;
        const SHADE_CELLS: usize = 12;
        let mut shade_pt = vec![(0.0_f32, 0.0_f32); cols * rows];
        for i in 0..cols * rows {
            let (gx, gy) = flat[i];
            let len = (gx * gx + gy * gy).sqrt();
            if len <= 1e-6 {
                continue;
            }
            let lit = (SHADE_BASE * (1.0 + SHADE_TILT * ((-gx / len) * light[0] + (-gy / len) * light[1]))).clamp(0.3, 1.1);
            shade_pt[i] = (lit * len, len);
        }
        let mut shade_rows = vec![(0.0_f32, 0.0_f32); cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let (lo, hi_c) = (c.saturating_sub(SHADE_CELLS), (c + SHADE_CELLS).min(cols - 1));
                let (mut sl, mut sw) = (0.0_f32, 0.0_f32);
                for cc in lo..=hi_c {
                    sl += shade_pt[r * cols + cc].0;
                    sw += shade_pt[r * cols + cc].1;
                }
                shade_rows[r * cols + c] = (sl, sw);
            }
        }
        let mut shade_soft = vec![(0.0_f32, 0.0_f32); cols * rows];
        for c in 0..cols {
            for r in 0..rows {
                let (lo, hi_r) = (r.saturating_sub(SHADE_CELLS), (r + SHADE_CELLS).min(rows - 1));
                let (mut sl, mut sw) = (0.0_f32, 0.0_f32);
                for rr in lo..=hi_r {
                    sl += shade_rows[rr * cols + c].0;
                    sw += shade_rows[rr * cols + c].1;
                }
                shade_soft[r * cols + c] = (sl, sw);
            }
        }
        // Occlusion. A pocket floor sits below the material that stands around it, and a
        // height field drawn with one light and no shadow renders that as a flat sheet of grey
        // — which is what made the whole thing read as CG. The lift is the *lowest* cell inside
        // about a millimetre and a half, taken as two separable min passes so it costs a couple
        // of sweeps over the mesh rather than a neighbourhood search per cell.
        //
        // It is a min and not a max: `h` is a depth, positive downward, so the cell that is
        // shadowed is the one *below* its neighbour — the floor beside a wall — and the amount is
        // how far that neighbour stands above it (`h[i] - lowest`). Taking the maximum instead
        // put the shadow on the uncut rim outside the pocket, which is the one place a milled
        // surface is fully lit, and left every floor flat.
        const AO_CELLS: usize = 10;
        const AO_FULL: f32 = 3.0;
        let mut lift_row = vec![f32::MAX; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let lo = c.saturating_sub(AO_CELLS);
                let hi_c = (c + AO_CELLS).min(cols - 1);
                let mut m = f32::MAX;
                for cc in lo..=hi_c {
                    m = m.min(at(cc, r));
                }
                lift_row[r * cols + c] = m;
            }
        }
        let mut lift_col = vec![f32::MAX; cols * rows];
        for c in 0..cols {
            for r in 0..rows {
                let lo = r.saturating_sub(AO_CELLS);
                let hi_r = (r + AO_CELLS).min(rows - 1);
                let mut m = f32::MAX;
                for rr in lo..=hi_r {
                    m = m.min(lift_row[rr * cols + c]);
                }
                lift_col[r * cols + c] = m;
            }
        }
        for i in 0..shade.len() {
            let lift = (h[i] - lift_col[i]).max(0.0);
            let occ = (lift / AO_FULL).clamp(0.0, 1.0);
            shade[i] *= 1.0 - 0.5 * occ;
        }
        // The depth a face is *seen against*, as a field: the deepest material within the same
        // window. A strip takes `hi`, the deeper end of its own step, and that is right for a
        // wall that drops to a floor — but the field is sampled every tenth of a millimetre, so
        // a 6 mm wall is a staircase of 0.1 mm treads, and a tread lying *on* that wall is a step
        // of its own with `hi` a tenth of a millimetre down. Painted at the tone of its own
        // negligible depth, a tread comes out near the stock-top tone of the surface it is
        // standing on: a 1–2 px light column, full height, down a wall. Measured at the pinned
        // camera this is what is left of the striping once the shading itself is averaged.
        let mut deep_row = vec![0.0_f32; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let lo = c.saturating_sub(AO_CELLS);
                let hi_c = (c + AO_CELLS).min(cols - 1);
                let mut m = 0.0_f32;
                for cc in lo..=hi_c {
                    m = m.max(at(cc, r));
                }
                deep_row[r * cols + c] = m;
            }
        }
        let mut deep_col = vec![0.0_f32; cols * rows];
        for c in 0..cols {
            for r in 0..rows {
                let lo = r.saturating_sub(AO_CELLS);
                let hi_r = (r + AO_CELLS).min(rows - 1);
                let mut m = 0.0_f32;
                for rr in lo..=hi_r {
                    m = m.max(deep_row[rr * cols + c]);
                }
                deep_col[r * cols + c] = m;
            }
        }
        self.h = h;
        self.shade = shade;
        self.shade_soft = shade_soft;
        self.deep_col = deep_col;
    }

    // How deep inside the cutter's rim each drawn cell sits, in cells: the simulation keeps
    // it as it cuts (`Field::cover` — 1 well inside the disc, a half on the rim, 0 outside)
    // and until now no renderer read it. The simulator saturates it half a cell either side
    // of the rim, so the cells the rim crosses carry the distance and the rest is grown from
    // them: eight rings covers every cell any wall on this patch can reach, and this is the
    // only field in the renderer that knows where the cutter actually went.
    fn rim_field(&mut self, grid: &Field) {
        let (cols, rows) = (self.cols, self.rows);
        let (i0, j0, stride) = (self.i0, self.j0, self.stride);
        let (nx, ny) = (self.nx, self.ny);
        let mut rim: Vec<f32> = (0..rows)
            .flat_map(|rr| (0..cols).map(move |cc| (rr, cc)))
            .map(|(rr, cc)| {
                let j = (j0 + rr * stride).min(ny - 1);
                let i = (i0 + cc * stride).min(nx - 1);
                grid.cover[j * nx + i] as f32 - 0.5
            })
            .collect();
        let crossing: Vec<bool> = rim.iter().map(|u| u.abs() < 0.499).collect();
        for _ in 0..8 {
            for rr in 0..rows {
                for cc in 0..cols {
                    if crossing[rr * cols + cc] {
                        continue;
                    }
                    let here = rim[rr * cols + cc];
                    let sign = if here >= 0.0 { 1.0 } else { -1.0 };
                    let mut best = f32::MAX;
                    for (dc, dr, w) in [
                        (-1_i32, -1_i32, std::f32::consts::SQRT_2),
                        (0, -1, 1.0),
                        (1, -1, std::f32::consts::SQRT_2),
                        (-1, 0, 1.0),
                        (1, 0, 1.0),
                        (-1, 1, std::f32::consts::SQRT_2),
                        (0, 1, 1.0),
                        (1, 1, std::f32::consts::SQRT_2),
                    ] {
                        let (nnc, nnr) = (cc as i32 + dc, rr as i32 + dr);
                        if nnc < 0 || nnr < 0 || nnc >= cols as i32 || nnr >= rows as i32 {
                            continue;
                        }
                        let v = rim[nnr as usize * cols + nnc as usize];
                        if (v >= 0.0) != (sign > 0.0) {
                            continue;
                        }
                        best = best.min(v.abs() + w);
                    }
                    rim[rr * cols + cc] = sign * best;
                }
            }
        }
        self.rim = rim;
    }

    // That distance, bilinear between cell centres, asked at a point in the contour's own
    // units (an integer `c` is the boundary between cells c-1 and c, where the points are).
    pub(super) fn cut_u(&self, c: f32, r: f32) -> f32 {
        let (cols, rows) = (self.cols, self.rows);
        let rim = &self.rim;
        let x = (c - 0.5).clamp(0.0, (cols - 1).max(1) as f32);
        let y = (r - 0.5).clamp(0.0, (rows - 1).max(1) as f32);
        let (x0, y0) = (x.floor(), y.floor());
        let (fx, fy) = (x - x0, y - y0);
        let ci0 = (x0 as usize).min(cols - 1);
        let cj0 = (y0 as usize).min(rows - 1);
        let ci1 = (ci0 + 1).min(cols - 1);
        let cj1 = (cj0 + 1).min(rows - 1);
        let g = |i: usize, j: usize| rim[j * cols + i];
        let lo = g(ci0, cj0) + (g(ci1, cj0) - g(ci0, cj0)) * fx;
        let hi = g(ci0, cj1) + (g(ci1, cj1) - g(ci0, cj1)) * fx;
        lo + (hi - lo) * fy
    }

    // Where the cutter's rim crossed the cell edge a contour point sits on. A vertical wall
    // is a curtain, so a point left on the grid stands up to half a cell off the rim and the
    // stock top behind it shows through as a one-pixel line down the whole face, once per
    // cell — the striping. Two Newton steps on the distance field put the point on the rim,
    // which also takes the cell-snapped sawtooth out of the contour itself.
    pub(super) fn on_rim(&self, c: f32, r: f32) -> (f32, f32) {
        let (mut c, mut r) = (c, r);
        for _ in 0..2 {
            let u = self.cut_u(c, r);
            if !u.is_finite() || u.abs() < 1e-4 {
                break;
            }
            let e = 0.35_f32;
            let (gx, gy) = (self.cut_u(c + e, r) - self.cut_u(c - e, r), self.cut_u(c, r + e) - self.cut_u(c, r - e));
            let g2 = gx * gx + gy * gy;
            if g2 < 1e-6 {
                break;
            }
            let k = (u / g2).clamp(-0.75, 0.75);
            c -= k * gx;
            r -= k * gy;
        }
        (c, r)
    }

    // The way a wall faces gives its shade, but the shade is now read from the averaged
    // field above (`shade_soft`) rather than from `flat` at this one point, and the strip
    // pass asks it once per strip. See the notes where `shade_soft` is built.
    //
    // The direction a wall faces could also be read from the rim's own distance field (the
    // gradient of `cut_u` above) — measured on this job it took the far wall from 4.29 % to
    // 2.70 % of wall pixels, left the upper-left rim where it was and took the right wall
    // from 3.52 % to 3.75 %, i.e. it was a coin toss, because the fragments still read it
    // one cell at a time. t_1b34bcc1's report has those numbers.
    pub(super) fn wall_tone(&self, c: f32, r: f32) -> f32 {
        let (cols, rows) = (self.cols, self.rows);
        let shade_soft = &self.shade_soft;
        let x = c.clamp(0.0, (cols - 1) as f32);
        let y = r.clamp(0.0, (rows - 1) as f32);
        let (x0, y0) = (x.floor() as usize, y.floor() as usize);
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let (x1, y1) = ((x0 + 1).min(cols - 1), (y0 + 1).min(rows - 1));
        let mix = |a: (f32, f32), b: (f32, f32), t: f32| (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        let g = |i: usize, j: usize| shade_soft[j * cols + i];
        let row0 = mix(g(x0, y0), g(x1, y0), fx);
        let row1 = mix(g(x0, y1), g(x1, y1), fx);
        let (sl, sw) = mix(row0, row1, fy);
        // No gradient anywhere near: a flat, where any tone is right and none of it is drawn.
        if sw <= 1e-6 { SHADE_BASE } else { (sl / sw).clamp(0.3, 1.1) }
    }

    // The depth a strip is painted at: the deepest material it stands on (`deep_col`), not
    // the depth of its own step. A tread's own step is a tenth of a millimetre, and the tone
    // of a tenth of a millimetre is the tone of the stock top.
    pub(super) fn strip_depth(&self, c: f32, r: f32) -> f32 {
        let (cols, rows) = (self.cols, self.rows);
        let deep_col = &self.deep_col;
        let x = c.clamp(0.0, (cols - 1) as f32);
        let y = r.clamp(0.0, (rows - 1) as f32);
        let (x0, y0) = (x.floor() as usize, y.floor() as usize);
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let (x1, y1) = ((x0 + 1).min(cols - 1), (y0 + 1).min(rows - 1));
        let g = |i: usize, j: usize| deep_col[j * cols + i];
        let row0 = g(x0, y0) + (g(x1, y0) - g(x0, y0)) * fx;
        let row1 = g(x0, y1) + (g(x1, y1) - g(x0, y1)) * fx;
        row0 + (row1 - row0) * fy
    }
}

/// The blank's sides, its flat top, and the roundover that turns the top into the sides.
///
/// PALETTE (t_c69e484d). The block is the one thing in the frame that has to read as an object,
/// and on a dark viewport that means its *vertical* faces have to be lighter than the page:
/// before this pass the sides were L 44.66 against a canvas of L 51.59 — 0.87:1, a part darker
/// than the page it stood on — while the top face was 3.6x the page. A bright rhombus with a
/// dark edge on a dark field has no volume. Three terms, all geometry, no painted outline:
///
///  * each side face is lit by its own normal against the same key the field's walls use, so the
///    two sides a box shows carry different tones and the block has a light direction on it
///    (`separate_from_page` keeps both on the right side of the page);
///  * the edge where a side turns into the top is a *rolled* edge — stock leaves a mill with a
///    fraction of a millimetre of roundover — so the last `RIM_MM` of a side ramps from the
///    side's tone to the top's, which is what a curved surface does under a distant light, and
///    the top's brightness stops in a gradient instead of a step;
///  * the top face carries the same roundover as a specular band inside its outline, so the far
///    edges have a rim too (there the top meets the page directly).
///
/// The bands are in millimetres of the stock's own frame, so they survive zoom and orbit.
#[allow(clippy::too_many_arguments)]
fn block(painter: &egui::Painter, view: &CamView, size: [f64; 3], half_w: f64, half_h: f64, orbit: Orbit, t: &solidcraft_theme::Tokens) {
    let edge = |x: f64, y: f64| view.at(x, y, -size[2]);
    let rim_top = scaled(TOP_FACE, 1.0 + RIM_GAIN);
    let page = cam_page(t.viewport_top);
    // Which way into the screen the camera sits, in the CAM frame's axes — the same direction
    // `View3::nearness` measures along. `View3::raw` deliberately puts the eye on the **−y1**
    // side (its `-y1` is what makes the machine's +Y run away from the operator, see there),
    // so the eye is at −(sin yaw, cos yaw) in model xy. Getting this sign wrong draws the two
    // *far* faces instead: they project under the top-face quad and vanish behind it, leaving
    // only the wedges at the left and right corners — the block then reads as a flat plate
    // with no body at all, which is the defect this pass exists to remove.
    let (sy, cy) = orbit.yaw.sin_cos();
    let (sp, cp) = orbit.pitch.sin_cos();
    // `SOLIDCRAFT_STOCK_PALETTE=legacy` draws the pre-card painter: the page it was drawn on,
    // the dark flat side tone, and the far-face selection that made the block read as a plate.
    // One binary, two launches, one camera — the same A/B the GPU palette uses.
    let legacy = stock_palette_legacy();
    let (amb, dif) = if legacy { (0.36, 0.44) } else { (SIDE_AMBIENT, SIDE_DIFFUSE) };
    let cam = if legacy { [cp * sy, cp * cy, sp] } else { [-cp * sy, -cp * cy, sp] };
    // The 4th axis's index turns the faces with the block, so their normals turn too — otherwise a
    // bar at A90 is lit as if it were still standing on its A0 side.
    let spin = view.spin();
    let mut block = egui::Mesh::default();
    let rim_z = (-RIM_MM).max(-size[2] / 3.0);
    for (n, ax, ay, bx, by) in [
        ([0.0, -1.0, 0.0], -half_w, -half_h, half_w, -half_h),
        ([1.0, 0.0, 0.0], half_w, -half_h, half_w, half_h),
        ([0.0, 1.0, 0.0], half_w, half_h, -half_w, half_h),
        ([-1.0, 0.0, 0.0], -half_w, half_h, -half_w, -half_h),
    ] {
        let n = spin.dir(n);
        if n[0] * f64::from(cam[0]) + n[1] * f64::from(cam[1]) <= 0.0 {
            continue;
        }
        // A vertical face has the key's horizontal half only; the roundover above it reaches
        // the top face's own tone, which is what closes the step at the silhouette.
        let lam = (n[0] * f64::from(KEY_LIGHT[0]) + n[1] * f64::from(KEY_LIGHT[1]) + n[2] * f64::from(KEY_LIGHT[2])).max(0.0) as f32;
        let s = amb + dif * lam;
        let face = separate_from_page(
            super::palette::lit_stock(s),
            page,
        );
        let base = block.vertices.len() as u32;
        for (p, c) in [
            (view.at(ax, ay, 0.0), rim_top),
            (view.at(bx, by, 0.0), rim_top),
            (view.at(ax, ay, rim_z), face),
            (view.at(bx, by, rim_z), face),
            (edge(ax, ay), face),
            (edge(bx, by), face),
        ] {
            block.colored_vertex(p, c);
        }
        for k in [0_u32, 2] {
            block.add_triangle(base + k, base + k + 1, base + k + 3);
            block.add_triangle(base + k, base + k + 3, base + k + 2);
        }
    }
    painter.add(egui::Shape::mesh(block));
    // The sides of the block under the field, so it reads as a solid with thickness.
    painter.add(egui::Shape::convex_polygon(
        vec![view.at(-half_w, -half_h, 0.0), view.at(half_w, -half_h, 0.0), view.at(half_w, half_h, 0.0), view.at(-half_w, half_h, 0.0)],
        // The same tone the drawn surface gives an uncut cell (tone(0, shade of a flat cell)),
        // or the margin round the cut reads as a raised plateau with a straight edge 0.6 mm
        // outside the kerf. Measured as a 12/255 step on screen.
        // PROBE (t_1b34bcc1): magenta while the striping is chased. A light column that turns
        // magenta is the stock top showing through the wall; one that stays grey is painted.
        // PROBE (t_3e3ddc35): under SOLIDCRAFT_PROBE_FLOOR the top is green and the floors are
        // magenta, so a column can be attributed: green is the top showing through, magenta is a
        // floor cell painted over the wall, grey is the wall itself.
        if std::env::var("SOLIDCRAFT_PROBE_FLOOR").is_ok() { crate::manufacture::scene_palette::SCENE.probe_top } else { TOP_FACE },
        egui::Stroke::NONE,
    ));
    // The roundover inside the top face's outline: mitred at the corners, so the four strips
    // meet on the stock's own diagonals and leave neither a gap nor a double-painted overlap.
    let inset = RIM_MM.min(size[0] * 0.25).min(size[1] * 0.25);
    {
        let outer = [(-half_w, -half_h), (half_w, -half_h), (half_w, half_h), (-half_w, half_h)];
        let inner = [
            (-half_w + inset, -half_h + inset),
            (half_w - inset, -half_h + inset),
            (half_w - inset, half_h - inset),
            (-half_w + inset, half_h - inset),
        ];
        let mut ring = egui::Mesh::default();
        for i in 0..4 {
            let j = (i + 1) % 4;
            let b = ring.vertices.len() as u32;
            for (p, c) in [
                (view.at(outer[i].0, outer[i].1, 0.0), rim_top),
                (view.at(outer[j].0, outer[j].1, 0.0), rim_top),
                (view.at(inner[j].0, inner[j].1, 0.0), TOP_FACE),
                (view.at(inner[i].0, inner[i].1, 0.0), TOP_FACE),
            ] {
                ring.colored_vertex(p, c);
            }
            ring.add_triangle(b, b + 1, b + 2);
            ring.add_triangle(b, b + 2, b + 3);
        }
        painter.add(egui::Shape::mesh(ring));
    }
}

/// The painter's own surface: the block's sides, the flat top, and the cut cells painted in
/// depth order. The GPU path draws the same stock as geometry instead, so this is skipped rather
/// than deleted: it is the no-GPU fallback and the A/B reference.
///
/// Returns the deepest cut it found — the legend's ramp end, which the surface is the only pass
/// to read — and the layers it painted.
pub(super) fn paint_surface(app: &SolveApp, painter: &egui::Painter, frame: &Frame, t: &solidcraft_theme::Tokens) -> (f64, Vec<Paint>) {
    let size = frame.size;
    // The turned camera: the field is the blank's own, and the 4th axis's index is a property of
    // the *drawing* — which is what keeps the nearness key and the geometry on the same angle.
    let view = frame.turned;
    let (half_w, half_h) = (frame.half_w, frame.half_h);
    let lod = frame.lod;
    let mut order: Vec<Paint> = Vec::new();
    if app.manufacture.job.is_none() {
        return (0.0, order);
    }
    // The field to draw: the simulation's newest, or the stock as it came off the shelf.
    let flat;
    let grid = match app.manufacture.sim.shown.as_ref() {
        Some(g) if g.nx > 0 && g.ny > 0 => g,
        _ => {
            flat = Field::for_stock(size);
            &flat
        }
    };
    // One height per corner of a cell: the mean of the cells that touch it, so the surface is
    // continuous and the cells leave no seams.
    let (nx, ny) = (grid.nx.max(1), grid.ny.max(1));
    let [cw, ch] = [grid.width / nx as f64, grid.height / ny as f64];
    let deepest = grid.depth.iter().copied().fold(0.0_f64, f64::max).max(1e-6);
    // The painter's own surface: the block's sides, the flat top and the cut cells painted in
    // depth order. The GPU path draws the same stock as geometry instead (above), so this is
    // skipped rather than deleted: it is the no-GPU fallback and the A/B reference.
    if !frame.wide_gpu && app.manufacture.layers.stock {
        let (mut ci0, mut ci1, mut cj0, mut cj1) = (nx, 0usize, ny, 0usize);
        let mut any = false;
        for j in 0..ny {
            for i in 0..nx {
                if grid.depth[j * nx + i] > 1e-6 {
                    any = true;
                    ci0 = ci0.min(i);
                    ci1 = ci1.max(i + 1);
                    cj0 = cj0.min(j);
                    cj1 = cj1.max(j + 1);
                }
            }
        }
        block(painter, &view, size, half_w, half_h, frame.orbit, t);
        if any {
            // A cell of the drawn mesh covers several of the field's: the field is fine enough for
            // the cutter, the mesh only has to be fine enough to look smooth.
            let span = (ci1 - ci0 + 1) * (cj1 - cj0 + 1);
            // The stride is the mesh budget's, and never finer than the level of detail the view
            // asked for: a stock 200 px wide has no use for a vertex every tenth of a pixel, and
            // that is the same triangle count the far zoom was paying for.
            let stride = (((span as f64) / MESH_CELLS.max(1.0)).sqrt().ceil() as usize).max(lod).max(1);
            let pad = 2 * stride;
            let i0 = ci0.saturating_sub(pad);
            let i1 = (ci1 + pad).min(nx);
            let j0 = cj0.saturating_sub(pad);
            let j1 = (cj1 + pad).min(ny);
            let cols = (i1 - i0) / stride + 1;
            let rows = (j1 - j0) / stride + 1;
            // Each drawn cell takes the field's own depth and nothing else. Averaging the cells
            // that meet at a corner was meant to soften the steps and instead invented them: a
            // corner that clips a wall sits part way down, so the wall came out as terraces at
            // intermediate heights with a ragged fringe along every lip. A flat endmill leaves flat
            // floors and vertical walls, and the field already says where they are.
            let mut surf = Surf {
                view,
                half_w,
                half_h,
                deepest,
                nx,
                ny,
                cw,
                ch,
                i0,
                j0,
                stride,
                cols,
                rows,
                h: Vec::new(),
                shade: Vec::new(),
                shade_soft: Vec::new(),
                deep_col: Vec::new(),
                rim: Vec::new(),
            };
            surf.build(grid);
            surf.rim_field(grid);
            let chains = surf.chains();
            let walls = surf.emit(chains);
            surf.paint(painter, walls);
        }
        order.push(Paint::Stock);
    }
    (deepest, order)
}
