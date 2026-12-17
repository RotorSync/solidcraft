//! **What a setup's program spends its cutting on**: material, or ground an earlier operation in
//! the same setup — or the setup before it — already removed.
//!
//! The planner measures each row against a stock model, and every row is supposed to advance that
//! model. In practice three things did not reach it: an operation of the *current* setup that was
//! already accepted (so a plan made after the first few rows started again from the block as the
//! setup received it), a hand-added trace (whose material is its own motion, which no target
//! described), and a deeper clear that subsumes a shallower level's whole face. The operator felt
//! all three at the machine as air cutting.
//!
//! This module answers the question the operator asked — *how much of this program cuts nothing?*
//! — as a measurement over the motion, not a hope about the targets:
//!
//! * every cutting segment of every row is sampled on a fixed grid;
//! * at each sample the in-process stock says whether material was still standing at that depth;
//! * where it was not, the sample is **waste**, split in two:
//!   * **allowance engagement** — some cell under the cutter's disc still stands above the cut, so
//!     the flank is shaving a wall or a ledge the row was planned to take (a roughing pass's
//!     0.25 mm allowance on a wall is exactly this);
//!   * **void** — the whole disc is already at or below the cut: the pass is through air.
//!
//! Distance and time are kept together because a metre of travel is not a minute's work: the time
//! comes from each segment's own feed, which is what the program commands.
//!
//! The audit is deliberately *after the fact*: it advances the same [`StockModel`] the planner and
//! the carry use, row by row, by the motion each row will really post. It therefore cannot report
//! a row as cutting material the program does not take, and it cannot excuse a row the plan never
//! advanced the model for — which is the defect this file exists to make visible.

use crate::cmd::cam_field::{Tip, Move};
use crate::cmd::cam_stock::StockModel;
use cam_core::model::Segment;

/// Depth tolerance of "already removed", mm: the check's own (see `cam_verify::GOUGE_TOL_MM`).
pub const AIR_TOL_MM: f64 = 0.05;

/// One row as the audit needs it: what it is called, the motion it makes, the cutter that makes
/// it and the feed the program commands.
pub struct Row<'a> {
    pub id: &'a str,
    pub segments: &'a [Segment],
    pub radius: f64,
    pub tip: Tip,
    /// Cutting feed, mm/min: the row's own, which is what its `F` words command.
    pub feed: f64,
}

/// One row's reading. Lengths in mm, times in seconds.
#[derive(Clone, Debug, Default)]
#[cfg_attr(test, derive(PartialEq))]
pub struct RowWaste {
    pub id: String,
    /// Cutting travel (feed moves below the stock's top), mm.
    pub cutting_mm: f64,
    /// Programmed time for that travel at the row's feed, seconds.
    pub cutting_seconds: f64,
    /// Travel over material an earlier row (or the setup before this one) already removed.
    pub over_mm: f64,
    pub over_seconds: f64,
    /// Of [`RowWaste::over_mm`], travel whose cutter flank still meets standing material.
    pub allowance_mm: f64,
    pub allowance_seconds: f64,
    /// Of [`RowWaste::over_mm`], travel through nothing at all.
    pub void_mm: f64,
    pub void_seconds: f64,
    /// Of [`RowWaste::over_mm`], travel over material the setup started without — the previous
    /// setup took it, or the block arrived with it already gone, mm and seconds.
    pub inherited_mm: f64,
    pub inherited_seconds: f64,
    /// `false` for a row the plan priced from geometry: it has no path to measure until it is
    /// accepted, and calling it clean would be a lie.
    pub measured: bool,
}

impl RowWaste {
    pub fn waste_pct(&self) -> f64 {
        if self.cutting_mm > 1e-9 { self.over_mm / self.cutting_mm * 100.0 } else { 0.0 }
    }

    pub fn void_pct(&self) -> f64 {
        if self.over_mm > 1e-9 { self.void_mm / self.over_mm * 100.0 } else { 0.0 }
    }
}

/// One setup's reading: the rows in run order and the totals they add to.
#[derive(Clone, Debug, Default)]
#[cfg_attr(test, derive(PartialEq))]
pub struct Audit {
    pub rows: Vec<RowWaste>,
    /// Cutting feed moves below the stock's top across the whole program, mm and seconds.
    pub cutting_mm: f64,
    pub cutting_seconds: f64,
    pub over_mm: f64,
    pub over_seconds: f64,
    pub allowance_mm: f64,
    pub allowance_seconds: f64,
    pub void_mm: f64,
    pub void_seconds: f64,
    pub inherited_mm: f64,
    pub inherited_seconds: f64,
    /// Rows with no motion to measure (priced from geometry, not yet accepted).
    pub unmeasured: Vec<String>,
}

impl Audit {
    pub fn waste_pct(&self) -> f64 {
        if self.cutting_mm > 1e-9 { self.over_mm / self.cutting_mm * 100.0 } else { 0.0 }
    }

    /// **Travel through nothing at all**, as a percentage of the cutting: the figure a waste
    /// target is about, published beside [`Audit::waste_pct`] rather than instead of it.
    ///
    /// The two are not interchangeable. `waste_pct` counts every sample whose material was already
    /// gone under the cutter — including the samples where the flank still meets standing material,
    /// which is what a pass that follows the part's own wall does on every millimetre by geometry:
    /// the release contour beside the silhouette, the facing pass over a pocket's rim, a level
    /// clear running along the wall its own cutter is about to bring to size. Charging that to a
    /// ten-per-cent target makes the target unreachable for any correct program — the flank cannot
    /// both cut a wall and avoid it — so the target's numerator is the void, and the allowance is
    /// reported as the flank engagement it is.
    pub fn void_pct(&self) -> f64 {
        if self.cutting_mm > 1e-9 { self.void_mm / self.cutting_mm * 100.0 } else { 0.0 }
    }

    /// `1m 04s` — the sheet's own clock, so a waste figure and a row's time read the same way.
    pub fn clock(seconds: f64) -> String {
        let s = seconds.max(0.0).round() as u64;
        if s >= 3600 {
            format!("{}h {:02}m", s / 3600, (s % 3600) / 60)
        } else if s >= 60 {
            format!("{}m {:02}s", s / 60, s % 60)
        } else {
            format!("{s}s")
        }
    }

    /// The audit in one sentence, which is what the operator reads first.
    pub fn words(&self) -> String {
        format!(
            "{:.2} m of cutting ({}) — {:.2} m and {} of it over material an earlier operation had already removed \
             ({:.1} %): {:.2} m / {} shaving the allowance standing on a wall, {:.2} m / {} through nothing at all \
             ({:.1} % of the cutting — the figure a waste target is measured on)",
            self.cutting_mm / 1000.0,
            Self::clock(self.cutting_seconds),
            self.over_mm / 1000.0,
            Self::clock(self.over_seconds),
            self.waste_pct(),
            self.allowance_mm / 1000.0,
            Self::clock(self.allowance_seconds),
            self.void_mm / 1000.0,
            Self::clock(self.void_seconds),
            self.void_pct()
        )
    }
}

fn ring_offsets(radius: f64) -> Vec<[f64; 2]> {
    let mut offsets = Vec::with_capacity(16);
    for ring in [radius * 0.5, radius] {
        if ring.is_finite() && ring > 1e-9 {
            for a in 0..8 {
                let ang = std::f64::consts::TAU * f64::from(a) / 8.0;
                offsets.push([ring * ang.cos(), ring * ang.sin()]);
            }
        }
    }
    offsets
}

/// Sample spacing along a cutting chord, mm: fine enough not to skip a pass one cutter wide, coarse
/// enough that a 690 000-move program costs seconds rather than minutes.
fn step_of(radius: f64) -> f64 {
    (radius * 0.5).clamp(0.15, 0.5)
}

/// Walk one setup's program over the stock it starts from.
///
/// `start` is the block the setup received (the blank, or the previous setup's cut stock) and is
/// cloned rather than consumed, because the caller's own model is what it measured its rows with.
pub fn audit(start: &StockModel, rows: &[Row<'_>], inherit: &StockModel) -> Audit {
    // **Diagnostic, off unless asked for.** `SC_CAM_WASTE_OWNERS=1` has every wasted sample named
    // against the row that last lowered that cell, so a proposal's air can be attributed to the
    // operation that removed the material instead of guessed at. It costs a clone and a diff per
    // row, which is why it is not the default path.
    audit_rows(start, rows, inherit, std::env::var_os("SC_CAM_WASTE_OWNERS").is_some())
}

fn audit_rows(start: &StockModel, rows: &[Row<'_>], inherit: &StockModel, trace: bool) -> Audit {
    let mut stock = start.clone();
    let mut out = Audit::default();
    let last_measured = rows.iter().rposition(|row| !row.segments.is_empty());
    let (trace_nx, trace_ny, trace_w, trace_h, trace_cw, trace_ch) = {
        let f = stock.field();
        (f.nx, f.ny, f.width, f.height, f.cell_size()[0], f.cell_size()[1])
    };
    let owner_cells = if trace { stock.field().depth.len() } else { 0 };
    let mut owner: Vec<u32> = vec![u32::MAX; owner_cells];
    let mut owner_depth: Vec<f64> = vec![f64::NEG_INFINITY; owner.len()];
    let mut blame: std::collections::BTreeMap<(usize, usize), f64> = std::collections::BTreeMap::new();
    for (row_index, row) in rows.iter().enumerate() {
        if row.segments.is_empty() {
            out.unmeasured.push(row.id.to_string());
            out.rows.push(RowWaste { id: row.id.to_string(), measured: false, ..RowWaste::default() });
            continue;
        }
        let mut stat = RowWaste { id: row.id.to_string(), measured: true, ..RowWaste::default() };
        let step = step_of(row.radius);
        let offsets = ring_offsets(row.radius);
        let feed = if row.feed.is_finite() && row.feed > 1e-6 { row.feed } else { 1000.0 };
        let mut prev: Option<[f64; 3]> = None;
        for segment in row.segments {
            let to = segment.to();
            let Some(from) = prev else {
                prev = Some(to);
                continue;
            };
            prev = Some(to);
            if matches!(segment, Segment::Rapid { .. }) {
                continue;
            }
            // **An arc is walked along its arc.** The planner stores a circular move as its
            // endpoints plus a centre, so a chord would measure a scalloped pocket as a polygon
            // and under-report every curved pass — on the operator's file by seventeen per cent
            // over the whole program. The swept angle and the radius give the length the machine
            // really travels, and the samples are taken on the arc itself.
            let arc = match segment {
                Segment::Arc { arc, .. } => {
                    let (cx, cy) = (arc.center[0], arc.center[1]);
                    let r0 = (from[0] - cx).hypot(from[1] - cy);
                    let r1 = (to[0] - cx).hypot(to[1] - cy);
                    let a0 = (from[1] - cy).atan2(from[0] - cx);
                    let mut sweep = (to[1] - cy).atan2(to[0] - cx) - a0;
                    if arc.clockwise {
                        while sweep > 0.0 {
                            sweep -= std::f64::consts::TAU;
                        }
                    } else {
                        while sweep < 0.0 {
                            sweep += std::f64::consts::TAU;
                        }
                    }
                    let planar = f64::midpoint(r0, r1) * sweep.abs();
                    let rise = to[2] - from[2];
                    Some((planar.hypot(rise), a0, sweep, f64::midpoint(r0, r1), Some((cx, cy))))
                }
                _ => None,
            };
            let (len, a0, sweep, radius, centre) = match arc {
                Some(tuple) => tuple,
                None => ((to[0] - from[0]).hypot(to[1] - from[1]).hypot(to[2] - from[2]), 0.0, 0.0, 0.0, None),
            };
            if !len.is_finite() || len <= 1e-9 {
                continue;
            }
            if from[2] >= -1e-9 && to[2] >= -1e-9 {
                continue;
            }
            let n = ((len / step).ceil() as usize).clamp(1, 98304);
            let piece = len / n as f64;
            let piece_seconds = piece / feed * 60.0;
            for k in 0..n {
                let t = (k as f64 + 0.5) / n as f64;
                let (x, y) = match centre {
                    Some((cx, cy)) => {
                        let angle = a0 + sweep * t;
                        (cx + radius * angle.cos(), cy + radius * angle.sin())
                    }
                    None => (from[0] + (to[0] - from[0]) * t, from[1] + (to[1] - from[1]) * t),
                };
                let z = from[2] + (to[2] - from[2]) * t;
                if z >= -1e-9 {
                    continue;
                }
                stat.cutting_mm += piece;
                stat.cutting_seconds += piece_seconds;
                let depth = (-z).min(stock.field().stock);
                // The surface the sample meets, before this row cuts anything.
                let standing = -stock.depth_at(x, y);
                if standing <= -depth + AIR_TOL_MM {
                    stat.over_mm += piece;
                    stat.over_seconds += piece_seconds;
                    if trace && piece_seconds > 0.0 {
                        // Fractional cell coordinates, so a sample on a cell boundary is blamed
                        // consistently with the cell the cut wrote.
                        let i = ((x + trace_w / 2.0) / trace_cw).floor();
                        let j = ((y + trace_h / 2.0) / trace_ch).floor();
                        if i >= 0.0 && j >= 0.0 {
                            let (i, j) = (i as usize, j as usize);
                            if i < trace_nx && j < trace_ny {
                                let cell = j * trace_nx + i;
                                let o = owner[cell];
                                if o != u32::MAX && owner_depth[cell] >= depth - AIR_TOL_MM {
                                    *blame.entry((row_index, o as usize)).or_default() += piece_seconds;
                                }
                            }
                        }
                    }
                    if -inherit.depth_at(x, y) <= -depth + AIR_TOL_MM {
                        stat.inherited_mm += piece;
                        stat.inherited_seconds += piece_seconds;
                    }
                    // Is the flank still in material? One ring at the cutter's own radius, and a
                    // half-radius ring: any cell standing above this cut is a wall or a ledge the
                    // pass is shaving — the roughing pass's allowance is exactly this.
                    let engaged = offsets.iter().any(|&[dx, dy]| -stock.depth_at(x + dx, y + dy) > -depth + AIR_TOL_MM);
                    if engaged {
                        stat.allowance_mm += piece;
                        stat.allowance_seconds += piece_seconds;
                    } else {
                        stat.void_mm += piece;
                        stat.void_seconds += piece_seconds;
                    }
                }
            }
        }
        out.cutting_mm += stat.cutting_mm;
        out.cutting_seconds += stat.cutting_seconds;
        out.over_mm += stat.over_mm;
        out.over_seconds += stat.over_seconds;
        out.allowance_mm += stat.allowance_mm;
        out.allowance_seconds += stat.allowance_seconds;
        out.void_mm += stat.void_mm;
        out.void_seconds += stat.void_seconds;
        out.inherited_mm += stat.inherited_mm;
        out.inherited_seconds += stat.inherited_seconds;
        out.rows.push(stat);
        // Trailing unmeasured rows never read the stock. Only the owner diff
        // needs the final cut, and the caller never receives this private clone.
        if !trace && Some(row_index) == last_measured {
            continue;
        }
        // The row's own material comes off before the next row is read: one state, the same one
        // the simulator and the checker advance.
        let before = if trace { Some(stock.field().depth.clone()) } else { None };
        if row.radius.is_finite() && row.radius > 0.0 {
            stock.cut_operation(row.segments, row.radius, row.tip);
        }
        if let Some(before) = before {
            for (cell, (old, new)) in before.iter().zip(stock.field().depth.iter()).enumerate() {
                if *new > *old + 1e-9 {
                    owner[cell] = u32::try_from(row_index).unwrap_or(u32::MAX);
                    owner_depth[cell] = *new;
                }
            }
        }
    }
    if trace {
        let mut lines: Vec<(f64, String)> = blame
            .into_iter()
            .filter(|(_, s)| *s >= 1.0)
            .map(|((row, who), s)| {
                let row_id = rows.get(row).map_or("?", |r| r.id);
                let who_id = rows.get(who).map_or("?", |r| r.id);
                (s, format!("WASTE-OWNERS {row_id} <- {who_id}: {s:.1} s"))
            })
            .collect();
        lines.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, line) in lines {
            eprintln!("{line}");
        }
    }
    out
}

/// Where a program's cutting moves are `Move`s already (the simulator's timed list), answer the
/// same question for a single contiguous group: space them back into segments is not worth it —
/// this exists so a caller holding moves can measure their length without rebuilding a job.
pub fn cutting_length(moves: &[Move]) -> f64 {
    let mut out = 0.0;
    for m in moves {
        if m.rapid || (m.from[2] >= -1e-9 && m.to[2] >= -1e-9) {
            continue;
        }
        out += (m.to[0] - m.from[0]).hypot(m.to[1] - m.from[1]).hypot(m.to[2] - m.from[2]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wave8_ring_offsets_match_sample_order_and_bits() {
        for radius in [0.0, 1e-9, 1.5e-9, 3.175, f64::NAN, f64::INFINITY] {
            let mut expected = Vec::new();
            for ring in [radius * 0.5, radius] {
                if ring.is_finite() && ring > 1e-9 {
                    for a in 0..8 {
                        let angle = std::f64::consts::TAU * (a as f64) / 8.0;
                        expected.push([(ring * angle.cos()).to_bits(), (ring * angle.sin()).to_bits()]);
                    }
                }
            }
            assert_eq!(ring_offsets(radius).iter().map(|p| p.map(f64::to_bits)).collect::<Vec<_>>(), expected);
        }
    }

    #[test]
    fn untraced_audit_matches_all_cuts_with_empty_and_repeated_rows() {
        let blank = StockModel::blank([16.0, 8.0, 6.0]);
        let moves = [
            Segment::Rapid { to: [-6.0, 0.0, -2.0] },
            Segment::Feed { to: [6.0, 0.0, -2.0], feed: 900.0, air_reentry: false },
        ];
        let rows = [
            Row { id: "rough", segments: &moves, radius: 1.5, tip: Tip::Flat, feed: 900.0 },
            Row { id: "estimate", segments: &[], radius: 1.5, tip: Tip::Flat, feed: 900.0 },
            Row { id: "repeat", segments: &moves, radius: 1.0, tip: Tip::Flat, feed: 900.0 },
            Row { id: "later", segments: &[], radius: 1.0, tip: Tip::Flat, feed: 900.0 },
        ];
        for len in 0..=rows.len() {
            let prefix = &rows[..len];
            let reference = audit_rows(&blank, prefix, &blank, true);
            assert_eq!(audit_rows(&blank, prefix, &blank, false), reference);
            assert_eq!(audit(&blank, prefix, &blank), reference);
        }
        let result = audit_rows(&blank, &rows, &blank, false);
        assert_eq!(result.unmeasured, ["estimate", "later"]);
        assert_eq!(result.rows[0].over_mm, 0.0);
        assert!(result.rows[2].over_mm > 0.0);
        assert_eq!(result.rows[2].over_mm, result.rows[2].cutting_mm);
        assert_eq!(result.rows[2].inherited_mm, 0.0);
    }
}
