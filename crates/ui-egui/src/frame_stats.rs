//! How the frames of a run landed, kept in the window itself (#t_c2b54f61).
//!
//! A playback complaint is about *pacing*, and pacing cannot be measured by sampling the control
//! channel: a poll every 60 ms aliases a 60 Hz frame, and each request waits for a frame besides.
//! So the window keeps the last [`WINDOW`] frames of its frames' numbers, and `ui.inspect` reports
//! them:
//!
//! * **period** — frame start to frame start, which is the interval a viewer sees, and
//!   `1000 / period` is the frame rate. Quoting a rate from a pair of gaps is what makes an idle
//!   window read about 1000 ms: egui stops painting when nothing changes, so the gaps between the
//!   frames it does draw are not intervals at all. The rate here is `count / wall seconds`, and
//!   `perf.frames {reset: true}` empties the window before a run.
//! * **gap** — the wait between one frame's own work ending and the next one starting
//!   ([`SolveApp::frame_gap_ms`](crate::SolveApp)): everything the app did not do itself.
//! * **work** — the frame's own time ([`SolveApp::frame_ms`](crate::SolveApp)).
//!
//! The present path's wait is recorded with them ([`egui_wgpu::waits`]): a frame that did no work
//! and still took 40 ms is a present that missed a vsync, not a slow frame, and that is the
//! number which tells the two apart.

use std::collections::VecDeque;

use serde_json::{Value, json};

/// Frames the window keeps: about a minute at 60 Hz, and every frame of a 30 s run.
pub const WINDOW: usize = 4096;
/// Slowest frames kept with their detail, so a spike can be read without a second run.
pub const WORST: usize = 8;

/// A simulation step the frame drew, as the app reports it: what the step cost and what it touched.
#[derive(Clone, Copy, Default)]
pub struct Step {
    pub solve_ms: f32,
    pub encode_ms: f32,
    pub bands: u32,
    /// The program time the step advanced the field over, seconds, and the cells its mesh rewrite
    /// covered: a spike is a step that crossed a lot of path, or a dirty box that grew past it.
    pub span_s: f32,
    pub dirty_cells: u32,
}

/// One slow frame, with what the app was doing in it.
#[derive(Clone, Copy, Default)]
pub struct Slow {
    pub period_ms: f32,
    pub gap_ms: f32,
    pub work_ms: f32,
    /// The frame's mark on the app's clock, ms.
    pub at_ms: f64,
    pub step: Step,
    /// What the presenter spent uploading the stock's blocks for it, ms.
    pub upload_ms: f32,
    /// What the present path spent before this frame began: waiting for an image to draw into,
    /// and handing the finished one over.
    pub acquire_ms: f32,
    pub present_ms: f32,
}

/// The last frames' intervals, waits and work, and the slowest of them.
#[derive(Default)]
pub struct FrameStats {
    periods: VecDeque<f32>,
    gaps: VecDeque<f32>,
    works: VecDeque<f32>,
    acquires: VecDeque<f32>,
    presents: VecDeque<f32>,
    /// Frames recorded, and the first and last of their marks on the app's clock (ms).
    count: u64,
    first_ms: f64,
    last_ms: f64,
    /// Where each kept frame began, so the window's span is the kept frames' own span: the first
    /// frame's mark alone goes stale as soon as the ring starts evicting, and a span read from it
    /// makes `fps` a lifetime average rather than the run's.
    times: VecDeque<f64>,
    /// The frame in progress: its interval and wait until its own work has been timed.
    this_at: f64,
    this_period: f32,
    this_gap: f32,
    this_acquire: f32,
    this_present: f32,
    /// The slowest frames kept, longest first.
    worst: [Slow; WORST],
}

fn push(ring: &mut VecDeque<f32>, v: f32) {
    if ring.len() >= WINDOW {
        ring.pop_front();
    }
    ring.push_back(v);
}

/// The `p`th percentile (0..=100) of `v`, nearest rank: the smallest value at or above which `p`
/// per cent of the samples lie. `None` for an empty set.
fn pct(v: &[f32], p: f32) -> Option<f32> {
    if v.is_empty() {
        return None;
    }
    let mut s = v.to_vec();
    s.sort_by(f32::total_cmp);
    let rank = ((p / 100.0) * s.len() as f32).ceil().max(1.0) as usize;
    s.get(rank.min(s.len()) - 1).copied()
}

/// The mean of `v`, or `None` when it is empty.
fn mean(v: &[f32]) -> Option<f32> {
    (!v.is_empty()).then(|| v.iter().sum::<f32>() / v.len() as f32)
}

/// One ring as a JSON object of what a measurement needs: median, p95, the mean and the worst.
fn stats(ring: &VecDeque<f32>) -> Value {
    let v: Vec<f32> = ring.iter().copied().collect();
    json!({
        "n": v.len(),
        "median_ms": pct(&v, 50.0).map(f64::from),
        "mean_ms": mean(&v).map(f64::from),
        "p95_ms": pct(&v, 95.0).map(f64::from),
        "p99_ms": pct(&v, 99.0).map(f64::from),
        "max_ms": pct(&v, 100.0).map(f64::from),
        "over_16_7": v.iter().filter(|&&x| x > 16.7).count(),
        "over_25": v.iter().filter(|&&x| x > 25.0).count(),
        "over_33": v.iter().filter(|&&x| x > 33.4).count(),
    })
}

impl FrameStats {
    /// A frame began: its interval (start to start), the wait since the previous one ended, and
    /// what the present path spent before it could start.
    pub fn begin(&mut self, now_ms: f64, period_ms: f32, gap_ms: f32, present: [f32; 3]) {
        if self.count == 0 {
            self.first_ms = now_ms;
        }
        self.last_ms = now_ms;
        self.this_at = now_ms;
        self.this_period = period_ms.max(0.0);
        self.this_gap = gap_ms.max(0.0);
        // [acquire, submit, present]: the submit is the driver's, and small; the two that can
        // wait on the compositor are kept apart from it.
        self.this_acquire = present[0].max(0.0) + present[1].max(0.0);
        self.this_present = present[2].max(0.0);
    }

    /// That frame's own work ended.
    pub fn end(&mut self, work_ms: f32, step: Step, upload_ms: f32) {
        let period = self.this_period;
        let gap = self.this_gap;
        let work = work_ms.max(0.0);
        push(&mut self.periods, period);
        push(&mut self.gaps, gap);
        push(&mut self.works, work);
        push(&mut self.acquires, self.this_acquire);
        push(&mut self.presents, self.this_present);
        if self.times.len() >= WINDOW {
            self.times.pop_front();
        }
        self.times.push_back(self.this_at);
        self.count += 1;
        // The slowest frames, longest first: only the ones worth a look, so the ring stays small.
        let entry = Slow {
            period_ms: period,
            gap_ms: gap,
            work_ms: work,
            at_ms: self.last_ms,
            step,
            upload_ms,
            acquire_ms: self.this_acquire,
            present_ms: self.this_present,
        };
        let last = WORST - 1;
        if period > self.worst[last].period_ms {
            let mut at = last;
            while at > 0 && self.worst[at - 1].period_ms < period {
                self.worst[at] = self.worst[at - 1];
                at -= 1;
            }
            self.worst[at] = entry;
        }
    }

    /// Forget the window: the next run measures itself alone.
    pub fn reset(&mut self) {
        self.periods.clear();
        self.gaps.clear();
        self.works.clear();
        self.acquires.clear();
        self.presents.clear();
        self.times.clear();
        self.count = 0;
        self.first_ms = 0.0;
        self.last_ms = 0.0;
        self.this_period = 0.0;
        self.this_gap = 0.0;
        self.this_acquire = 0.0;
        self.this_present = 0.0;
        self.worst = [Slow::default(); WORST];
    }

    /// The window as the control channel reports it.
    pub fn summary(&self) -> Value {
        // The rate the window actually drew at: frames over the wall time they span. Never from a
        // gap between two of them — an idle window's gap is the operator hesitating, not a frame.
        let (first, last) = match (self.times.front(), self.times.back()) {
            (Some(f), Some(l)) => (*f, *l),
            _ => (self.first_ms, self.last_ms),
        };
        let span_s = if self.count > 1 { (last - first) / 1000.0 } else { 0.0 };
        let fps = (span_s > 1e-6).then(|| (self.count.saturating_sub(1)) as f64 / span_s);
        let worst: Vec<Value> = self
            .worst
            .iter()
            .filter(|w| w.period_ms > 0.0)
            .map(|w| {
                json!({
                    "at_ms": w.at_ms,
                    "period_ms": w.period_ms,
                    "gap_ms": w.gap_ms,
                    "work_ms": w.work_ms,
                    "solve_ms": w.step.solve_ms,
                    "encode_ms": w.step.encode_ms,
                    "bands_encoded": w.step.bands,
                    "step_span_s": w.step.span_s,
                    "dirty_cells": w.step.dirty_cells,
                    "upload_ms": w.upload_ms,
                    "acquire_ms": w.acquire_ms,
                    "present_ms": w.present_ms,
                })
            })
            .collect();
        json!({
            "frames": self.count,
            "span_s": span_s,
            "fps": fps,
            // The interval between frames — the thing a viewer feels and `fps` is the reciprocal
            // of. "gap" is the part of it the app spent waiting, "work" the part it spent drawing.
            "period": stats(&self.periods),
            "gap": stats(&self.gaps),
            "work": stats(&self.works),
            // The present path: an acquire that blocks is the compositor, not the frame.
            "acquire": stats(&self.acquires),
            "present": stats(&self.presents),
            "worst": worst,
        })
    }
}