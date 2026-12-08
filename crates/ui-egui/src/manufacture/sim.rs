//! `manufacture` — sim.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// What the transport is doing: the clock, the total it runs to, whether it is playing and the
/// speed it plays at.
#[derive(Clone, Copy)]
pub struct Transport {
    pub playing: bool,
    pub speed: f32,
    pub time: f64,
    pub total: f64,
}

impl Transport {
    pub fn json(self) -> Value {
        json!({
            "playing": self.playing,
            "speed": self.speed,
            "time": self.time,
            "total": self.total,
            "pct": if self.total > 0.0 { self.time / self.total * 100.0 } else { 0.0 },
        })
    }
}

/// Drive the simulator's transport — ▶, ⏮, the speed slider — from the control channel.
///
/// A headless client cannot press them itself: a synthetic click is a press and a release in two
/// frames and an idle window answers about one frame a second, so egui reads the press as a long
/// press and reports no click at all. `play` starts or stops the clock, `speed` multiplies it and
/// `at` seeks to a time in seconds; a play at the end starts the program again from the top, as
/// the button does.
pub fn transport(app: &mut SolveApp, play: Option<bool>, speed: Option<f32>, at: Option<f64>) -> Transport {
    let total = app.manufacture.path.as_ref().map_or(0.0, |p| p.seconds.max(1e-6));
    let sim = &mut app.manufacture.sim;
    if let Some(s) = speed {
        sim.speed = if s.is_finite() { s.clamp(1.0, 120.0) } else { sim.speed };
    }
    if let Some(t) = at
        && t.is_finite()
    {
        sim.time = t.clamp(0.0, total.max(0.0));
    }
    if let Some(on) = play {
        if on && total > 0.0 && sim.time >= total {
            sim.time = 0.0;
        }
        sim.playing = on && total > 0.0;
    }
    Transport { playing: sim.playing, speed: sim.speed, time: sim.time, total }
}

/// The planned motion of the whole job, in the CAM frame.
#[derive(Clone, Default)]
pub struct Path {
    pub moves: Vec<Move>,
    /// The ATC pocket of the tool that makes each move, in step with `moves`. Kept beside them
    /// for the same reason as `ops`: the move type is the engine's, and a rack job draws — and
    /// labels — a different cutter after each tool change.
    pub slots: Vec<i64>,
    /// Which runs of `moves` belong to which operation, in program order: `("pocket-1", 0..9412)`.
    /// Every move of one operation follows the last, so a run is a range and hiding an operation
    /// is one range to skip. Kept beside `moves` rather than in `Move` itself: the simulator's
    /// own moves come from the engine and know nothing of the overlay.
    pub ops: Vec<(String, std::ops::Range<usize>)>,
    pub seconds: f64,
    pub clock: String,
    pub radius: f64,
    pub cut_z: f64,
    /// Which job revision this is, so the simulator can start over when the path changes.
    pub revision: u64,
    /// The 4th-axis index each move runs at, degrees, in step with `moves`; empty on a flat job.
    /// A height field has one upward direction, so the stock the playback draws is rebuilt at
    /// every turn from the blank and cut with the moves of that index only — the face that is up,
    /// not four faces pressed into one.
    pub index: Vec<f64>,
}

/// The cutting end each of the job's pockets sweeps, as `(slot, tip)`.
///
/// The setup's own word for the shape — `flat`, `ball`, `drill`, `engraving`, `chamfer`,
/// `thread_mill` — with the two numbers a cone needs (the flat at its point and the included
/// angle) is the whole of it. A shape whose numbers are missing, or an angle that is not one,
/// sweeps a cylinder: the panel draws what the setup says and invents no flank.
pub(super) fn tips_of(job: Option<&Value>) -> Vec<(i64, solidcraft_engine::cmd::cam_field::Tip)> {
    job.and_then(|job| job["tools"].as_array())
        .map(|tools| tools.iter().filter_map(|tool| Some((tool["slot"].as_i64()?, tip_of(tool)))).collect())
        .unwrap_or_default()
}

/// One pocket's cutting end, from the setup's own entry for it.
///
/// A **cone** is the one shape whose numbers are not just its diameter: the flat at its point
/// (`tip_diameter`, 0 for a sharp V) and the included angle. A ball is its radius. Everything else
/// — a flat, a bull, a drill, a thread mill — has a square section at its end and sweeps as one.
fn tip_of(tool: &Value) -> solidcraft_engine::cmd::cam_field::Tip {
    use solidcraft_engine::cmd::cam_field::{Ball, Cone, Tip};
    let radius = tool["diameter"].as_f64().unwrap_or(0.0) / 2.0;
    match tool["shape"].as_str().unwrap_or_default() {
        "chamfer" | "engraving" => {
            let Some(angle) = tool["tip_angle"].as_f64().filter(|a| *a > 0.0 && *a < 180.0) else {
                return Tip::Flat;
            };
            let tip = tool["tip_diameter"].as_f64().unwrap_or(0.0).max(0.0) / 2.0;
            Cone::new(tip, (angle * 0.5).to_radians(), radius).map_or(Tip::Flat, Tip::Cone)
        }
        "ball" => Ball::new(radius).map_or(Tip::Flat, Tip::Ball),
        _ => Tip::Flat,
    }
}

impl Path {
    #[cfg(test)]
    pub(super) fn parse(v: &Value) -> Option<Self> {
        Self::parse_with(v, None)
    }

    /// The path as the page reads it: the reply plus the job it was planned from, whose rack says
    /// what shape each pocket's cutter has.
    pub(super) fn parse_with(v: &Value, job: Option<&Value>) -> Option<Self> {
        if v.get("error").is_some() {
            return None;
        }
        let radius = v.get("tool_radius")?.as_f64()?;
        let seconds = v.get("seconds")?.as_f64()?;
        // **The cutting end each move sweeps**, from the job's own rack. The reply names the pocket
        // and the radius of the cutter on every move, never its shape — a V-bit and the flat beside
        // it are both `Ø3.175` — so the shape is read off the setup the program was planned from.
        // Without this a deburr's bevel is swept by a cylinder and the picture shows a square notch
        // where the pass left a slope: the engine's own field sweeps the cone, and the panel's has
        // to be the same workpiece.
        let tips = tips_of(job);
        let mut moves = Vec::with_capacity(v.get("moves")?.as_array()?.len());
        let mut slots: Vec<i64> = Vec::with_capacity(moves.capacity());
        // The index each move runs at. `None` while the job has not said, so a path that is not
        // indexed (every flat job) ends with an empty list rather than a row of zeros.
        let mut indexes: Vec<Option<f64>> = Vec::with_capacity(moves.capacity());
        let mut runs: Vec<(String, std::ops::Range<usize>)> = Vec::new();
        let mut t = 0.0;
        for m in v.get("moves")?.as_array()? {
            let end: Vec<f64> = m.get("end")?.as_array()?.iter().filter_map(Value::as_f64).collect();
            if end.len() != 3 {
                continue;
            }
            let start: Vec<f64> = m.get("start").and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
            // The first move of a job has no start: the toolpath does not record where the
            // tool was before it, so the move is drawn from its own end.
            let from = if start.len() == 3 { [start[0], start[1], start[2]] } else { [end[0], end[1], end[2]] };
            let dt = m.get("seconds").and_then(Value::as_f64).unwrap_or(0.0);
            // Which operation planned it: the engine names it on every move, and the overlay's
            // per-operation checkbox is that name. A run is contiguous — the engine emits one
            // operation's moves after another — so the label costs one range, not one string
            // per move.
            let op = m.get("op").and_then(Value::as_str).unwrap_or_default();
            // The cutter that makes this move: its ATC pocket and its own radius. A rack job
            // changes tools mid-program, so the drawing and the field both have to follow the
            // move rather than the job's first tool.
            let slot = m.get("slot").and_then(Value::as_i64).unwrap_or(1);
            let move_radius = m.get("radius").and_then(Value::as_f64).filter(|r| r.is_finite() && *r > 0.0).unwrap_or(radius);
            slots.push(slot);
            indexes.push(m.get("a").and_then(Value::as_f64).filter(|a| a.is_finite()));
            let at = moves.len();
            match runs.last_mut() {
                Some((id, range)) if id == op => range.end = at + 1,
                _ => runs.push((op.to_string(), at..at + 1)),
            }
            moves.push(Move {
                from,
                to: [end[0], end[1], end[2]],
                rapid: m.get("kind").and_then(Value::as_str) == Some("rapid"),
                t0: t,
                t1: t + dt,
                // The cutter that makes this move: the field is swept per move, so a job that
                // changes tools mid-program cuts each pass with its own disc.
                radius: move_radius,
                // The cutter's shape, from the setup's own word for the pocket this move runs in:
                // a cone's flank or a ball's hemisphere is what the engine's field cuts with, and
                // this is the same field drawn.
                tip: tips.iter().find(|(pocket, _)| *pocket == slot).map_or(Tip::Flat, |(_, tip)| *tip),
            });
            t += dt;
        }
        Some(Path {
            moves,
            slots,
            ops: runs,
            seconds: if seconds > 0.0 { seconds } else { t },
            clock: v.get("clock").and_then(Value::as_str).unwrap_or_default().to_string(),
            radius,
            cut_z: v.get("cut_z").and_then(Value::as_f64).unwrap_or(0.0),
            revision: 0,
            // Every move tagged, or nothing: a path where only some moves say their index is not
            // one the playback can turn on, and drawing it flat is the honest fallback.
            index: if !indexes.is_empty() && indexes.iter().all(Option::is_some) { indexes.into_iter().flatten().collect() } else { Vec::new() },
        })
    }

    /// The 4th-axis index the playhead is inside at `t`, or `None` on a job that is not indexed.
    /// Before the first move it is the index of the move about to run: the axis has to be where
    /// the program says before the cutter goes anywhere.
    pub fn index_at(&self, t: f64) -> Option<f64> {
        if self.index.len() != self.moves.len() || self.moves.is_empty() {
            return None;
        }
        self.index.get(self.move_at(t)).copied()
    }

    /// Which operation planned move `i`, or an empty name when the job did not say.
    pub fn op_of(&self, i: usize) -> &str {
        self.ops.iter().find(|(_, r)| r.contains(&i)).map(|(id, _)| id.as_str()).unwrap_or_default()
    }

    /// The ATC pocket of the tool under the playhead at `t` — which cutter makes the move that is
    /// running then. On a rack job this is what makes the drawn shape change at a tool change.
    pub fn slot_at(&self, t: f64) -> i64 {
        if self.moves.is_empty() {
            return 1;
        }
        self.slots.get(self.move_at(t)).copied().unwrap_or(1)
    }

    /// The move running at `t`: the first whose end is not before it. A time before the whole
    /// program is its first move, and a time after it is the last.
    pub(super) fn move_at(&self, t: f64) -> usize {
        if self.moves.is_empty() {
            return 0;
        }
        let t = t.clamp(0.0, self.seconds);
        self.moves.iter().position(|m| t <= m.t1).unwrap_or(self.moves.len() - 1)
    }

    /// Where the tool is at `t`, interpolated along the move that is running then.
    pub fn at(&self, t: f64) -> Option<([f64; 3], bool)> {
        if self.moves.is_empty() {
            return None;
        }
        let t = t.clamp(0.0, self.seconds);
        let m = self.moves[self.move_at(t)];
        let span = (m.t1 - m.t0).max(FRAME_EPS);
        let f = ((t - m.t0) / span).clamp(0.0, 1.0);
        let at = [m.from[0] + (m.to[0] - m.from[0]) * f, m.from[1] + (m.to[1] - m.from[1]) * f, m.from[2] + (m.to[2] - m.from[2]) * f];
        Some((at, m.rapid))
    }
}

/// What the view asks the worker for: a time into the job, and — while playing — how much of the
/// program one step may advance the field over.
///
/// `base_s` is `None` for a scrub: the operator asked for one time, once, and nothing is drawing
/// frames meanwhile, so the whole span goes in one step. While playing it is what one frame of
/// this view normally advances (its period and the playback rate, plus a margin), and the worker
/// spreads anything longer over the frames that follow rather than paying for it all at once.
#[derive(Clone, Copy, Debug)]
pub(super) struct Want {
    pub(super) t: f64,
    pub(super) base_s: Option<f64>,
}

/// The margin over a frame's own period a step may advance: enough that a step keeps up with a
/// clock that gained a little on it, small enough that a hitch is still spread.
pub(super) const STEP_MARGIN: f64 = 1.2;
/// The longest frame period the cap will believe. A view that has been idle for a second is not
/// drawing 1 Hz frames, and a step must not be allowed to advance a second of program at once.
pub(super) const STEP_PERIOD_MAX_S: f64 = 0.25;

/// What one frame of a view drawing at `frame_s` normally advances, seconds of program time.
///
/// Floored at the 60 fps interval: the first frames of a run have no period yet, and a cap of
/// nothing would make playback crawl instead of merely smoothing it.
pub(super) fn step_base_s(frame_s: f64, speed: f32) -> f64 {
    let f = if frame_s.is_finite() && frame_s > 0.0 { frame_s } else { 1.0 / 60.0 };
    STEP_MARGIN * f.clamp(1.0 / 60.0, STEP_PERIOD_MAX_S) * f64::from(speed.max(0.05))
}

/// Where one worker step ends: `to`, or as far as the step cap allows.
///
/// A step costs what the cutter swept and what the stock's mesh has to re-encode, so a single
/// frame that advances 40 ms of program pays two and a half frames of work at once — and a frame
/// that pays it takes longer, which advances the clock further, which makes the next step bigger.
/// That feedback is the burst the owner feels. This breaks it: a normal frame's worth is one
/// step and the cap never binds, while anything longer — a stall, a lost present, a clock that
/// jumped — is repaid over the following frames at no more than three of them, and never slower
/// than one normal frame's worth (`base`) so fast playback (e.g. 60×) never falls behind.
pub(super) fn step_end(from: f64, to: f64, base_s: Option<f64>) -> f64 {
    let Some(base) = base_s.filter(|b| b.is_finite() && *b > 0.0) else { return to };
    let deficit = to - from;
    if deficit <= 0.0 {
        return to;
    }
    let cap = if deficit > 3.0 * base { (deficit / 3.0).max(base) } else { base };
    (from + cap).min(to)
}

/// What a step changed: nothing, a box of cells, or everything.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum Dirty {
    /// The mesh already drawn is the mesh for this step.
    #[default]
    Nothing,
    /// These cells' drawn height changed.
    Cells(CellRect),
    /// The mesh was built from nothing, so every cell has to be re-encoded.
    All,
}

impl Dirty {
    /// The cells `self` and `o` cover between them: everything stays everything.
    pub(super) fn union(self, o: Dirty) -> Dirty {
        match (self, o) {
            (Dirty::All, _) | (_, Dirty::All) => Dirty::All,
            (Dirty::Cells(a), Dirty::Cells(b)) => Dirty::Cells(a.union(b)),
            (Dirty::Cells(a), Dirty::Nothing) => Dirty::Cells(a),
            (Dirty::Nothing, other) => other,
        }
    }
}

/// What the worker hands the view: the field at a time, and the stock's geometry for it.
pub(super) struct Solved {
    pub(super) field: Field,
    /// When the worker took the time up and when it finished, on [`crate::control::clock_ms`]:
    /// the step's worker wall, as against `solve_ms` which is the same span measured inside it.
    pub(super) want_at: f64,
    pub(super) solved_at: f64,
    /// The time into the job this picture is at: what the worker was asked for when it built it.
    pub(super) at: f64,
    pub(super) removed: f64,
    pub(super) min_z: f64,
    /// The stock as the renderer takes it: one block per band of rows, and the mesh version they
    /// belong to — a version that comes back unchanged is not uploaded at all.
    pub(super) version: u64,
    pub(super) blocks: Arc<Vec<SceneBlock>>,
    /// The cells this step rewrote, and how long the mesh took, in milliseconds of the worker's
    /// own time.
    pub(super) cells: usize,
    pub(super) ms: f64,
    /// The level of detail the blocks in this frame were built at.
    pub(super) lod: usize,
    /// What this step changed, so the viewport re-encodes only the bands of the stock it touched.
    pub(super) dirty: Dirty,
    /// How long the field took to carry forward, milliseconds of the worker's own time.
    pub(super) field_ms: f64,
    /// How long the whole solve took in the worker — field, mesh and re-encode together: what a
    /// scrub step costs before the view can draw it.
    pub(super) solve_ms: f64,
    /// How long re-encoding the bands this step touched took, milliseconds of the worker's time.
    /// The mesh timer stops before this, so a step's cost is `field_ms + ms + encode_ms`.
    pub(super) encode_ms: f64,
    /// Bands this step re-encoded and the vertex bytes that cost, so a step's share of the stock
    /// can be read back from the log; and what all the stock's blocks hold together.
    pub(super) encoded: usize,
    pub(super) bytes: u64,
    pub(super) total: u64,
    /// Cells the step's mesh rewrite covered: the area of its dirty box (`Dirty::All` is the whole
    /// gathered grid). The box is a bounding box, so this is an over-estimate by construction —
    /// which is exactly what a burst is made of.
    pub(super) dirty_cells: usize,
}

/// The simulator's own state: how far the tool has run, the picture of the stock, and the stats
/// that go with it.
#[derive(Default)]
pub struct Sim {
    pub playing: bool,
    pub speed: f32,
    pub time: f64,
    /// The program times at which the axis turns to another index, s. Empty when the job is not
    /// indexed, which is every program that existed before a 4th axis did.
    pub(super) turns: Vec<f64>,
    /// The time the drawn picture is at: what the worker last finished and the view took. Equal
    /// to `time` once a step has been drawn, which is how a step's wall time is measured from
    /// outside (`ui.inspect`).
    pub shown_time: f64,
    pub removed: f64,
    pub min_z: f64,
    /// The field the worker last finished: what the view draws.
    pub shown: Option<Field>,
    /// The stock's blocks for `shown`, and which mesh they are, both arriving with the field from
    /// the same worker, so the geometry and the picture can never describe different moments.
    pub blocks: Arc<Vec<SceneBlock>>,
    pub mesh_version: u64,
    /// The cells one drawn cell of the stock holds: the level of detail [`stock_lod`] asks for
    /// from this view, and the one the drawn blocks were built at (`mesh_lod`). Equal except in
    /// the frames of a crossing, while the worker rebuilds — which is what `step` keeps repainting
    /// for, so the far picture does not wait for the operator's next mouse move.
    pub lod: usize,
    pub mesh_lod: usize,
    /// The same band, shared with the worker: it reads this at the head of every step and rebuilds
    /// the stock when it moves. One number, so a crossing is one rebuild and not one per frame.
    pub(super) band: LodBand,
    /// What the last step's mesh cost: how many cells it rewrote and how long it took, in the
    /// worker thread.
    pub mesh_cells: usize,
    pub mesh_ms: f64,
    /// What the last step's field cost, and the field's share of the step: carrying the cut
    /// forward from the last time is what a step is, rather than rebuilding the job.
    pub field_ms: f64,
    /// How long the worker's whole solve took for the step drawn: field, mesh and the bands'
    /// re-encode together, which is what a scrub step costs before a frame can show it.
    pub solve_ms: f64,
    /// How much of that was re-encoding the bands the step touched.
    pub encode_ms: f64,
    /// How many bands and how many vertex bytes the last step re-encoded, and the vertex bytes the
    /// whole stock's blocks hold.
    pub bands_encoded: usize,
    pub band_bytes: u64,
    pub block_bytes: u64,
    /// A step's marks on [`crate::control::clock_ms`], so its wall time can be attributed to the
    /// worker, the frame that hands the picture over and the frame that draws it: when the worker
    /// took the time up (`want_at`), finished it (`solved_at`) and when the view took it
    /// (`taken_at`). `want_at == 0.0` before the first step.
    pub want_at: f64,
    pub solved_at: f64,
    pub taken_at: f64,
    /// The program time the drawn step advanced the field over (s), and how many field cells its
    /// mesh rewrite covered: a step that costs ten times the last one did so because it crossed
    /// more of the path or because its dirty box grew past it (#t_c2b54f61).
    pub step_span_s: f64,
    pub step_dirty_cells: usize,
    /// ▶'s wall anchor: when playback last started and the clock it started from. The clock
    /// advances with the wall, not with the frames egui managed to draw, so a 305 s program
    /// takes 305 s of wall time whatever the frame rate did (#t_c2b54f61).
    pub(super) anchor: Option<Anchor>,
    /// The clock this view last wrote itself (`time`), so the next frame can tell a clock someone
    /// else moved — the slider, `cam.sim.run`, ⏮ — from one that merely ticked.
    pub(super) last_clock: f64,
    /// The view's recent frame period, s, smoothed: what one step may advance over at most.
    pub(super) frame_period_s: f64,
    pub(super) worker: Option<Worker>,
    pub(super) grid: Field,
    pub(super) moves: Vec<Move>,
    pub(super) radius: f64,
    pub(super) size: [f64; 3],
}

/// Where ▶'s wall clock started from: the wall time, the program time, and the rate it ran at.
#[derive(Clone, Copy)]
pub(super) struct Anchor {
    pub(super) wall_ms: f64,
    pub(super) time: f64,
    pub(super) speed: f32,
}

impl Sim {
    pub(super) fn reset(&mut self, path: Option<&Path>, seed: Option<Field>) {
        self.stop();
        self.time = 0.0;
        self.shown_time = 0.0;
        self.removed = 0.0;
        self.min_z = 0.0;
        self.speed = 1.0;
        self.blocks = Arc::new(Vec::new());
        self.mesh_version = 0;
        self.mesh_cells = 0;
        self.mesh_ms = 0.0;
        self.field_ms = 0.0;
        self.solve_ms = 0.0;
        self.encode_ms = 0.0;
        self.want_at = 0.0;
        self.solved_at = 0.0;
        self.taken_at = 0.0;
        self.step_span_s = 0.0;
        self.step_dirty_cells = 0;
        self.anchor = None;
        self.last_clock = 0.0;
        self.frame_period_s = 1.0 / 60.0;
        let Some(path) = path.filter(|p| !p.moves.is_empty()) else {
            self.moves.clear();
            self.turns.clear();
            self.grid = Field::default();
            self.shown = None;
            return;
        };
        self.moves.clone_from(&path.moves);
        // When the axis turns to another index: the playback rebuilds the field from the blank at
        // each of these, so what is drawn is the face that is up rather than four faces in one
        // map. A path that is not indexed has none, and a flat job's playback is unchanged.
        self.turns.clear();
        if path.index.len() == path.moves.len() {
            for i in 1..path.index.len() {
                if (path.index[i] - path.index[i - 1]).abs() > 1e-9 {
                    self.turns.push(self.moves[i].t0);
                }
            }
        }
        self.radius = path.radius;
        // Keep the stock: the field is reused across jobs of the same size, and rebuilt from
        // it here so a new path starts from untouched material — except on a later setup, whose
        // material is the block the previous setup left. `seed` is that block, read from the
        // engine's own carried stock: the picture the operator watches and the plan he is reading
        // are then one workpiece, which is the whole point of carrying it.
        if self.size[0] > 0.0 && self.size[1] > 0.0 {
            self.grid = match seed {
                Some(seed) => seed,
                None => Field::for_stock(self.size),
            };
        }
        self.shown = None;
    }

    /// The stock the field is over. Set from the job each time the job is read back.
    pub fn set_stock(&mut self, size: [f64; 3]) {
        if (self.size[0] - size[0]).abs() > 1e-6 || (self.size[1] - size[1]).abs() > 1e-6 {
            // The worker carries the field it was started with, so a new stock needs a new worker:
            // a field over the old size is not a field over this one, and the cut would land on
            // the wrong cells.
            self.stop();
            self.size = size;
            self.grid = Field::for_stock(size);
            self.blocks = Arc::new(Vec::new());
            self.mesh_version = 0;
            self.want(0.0);
        }
    }

    pub fn stop(&mut self) {
        self.playing = false;
        if let Some(mut w) = self.worker.take() {
            w.quit.store(true, Ordering::Relaxed);
            if let Some(h) = w.handle.take() {
                let _ = h.join();
            }
        }
    }

    /// Ask the worker for the stock as it is at `t` seconds into the job.
    pub(super) fn want(&mut self, t: f64) {
        if self.moves.is_empty() {
            return;
        }
        if self.worker.is_none() {
            self.worker = Some(spawn(self.moves.clone(), self.turns.clone(), self.grid.clone(), Mesher::of(self.size, self.band.clone())));
        }
        // While playing, one step may advance the field over at most `base_s` of program time:
        // what a frame of this view costs, not what a hitch made the clock jump. A scrub is a
        // single step the operator asked for and is never spread.
        let base_s = self.playing.then(|| step_base_s(self.frame_period_s, self.speed));
        if let Some(w) = &self.worker
            && let Ok(mut slot) = w.want.lock()
        {
            *slot = Some(Want { t, base_s });
        }
    }

    /// Advance the clock by a frame and draw the newest picture the worker finished.
    pub(super) fn step(&mut self, ctx: &egui::Context, total: f64) {
        self.tick(ctx, total);
        self.want(self.time);
        let Some(w) = &self.worker else { return };
        let Ok(mut slot) = w.got.lock() else { return };
        let Some(frame) = slot.take() else {
            // A solve is still in the worker. Ask for a frame in a sixtieth of a second: a step the
            // user made has to appear on its own, and egui, with no animation and no input, stops
            // repainting — the picture then waited for the next mouse move to be drawn at all. The
            // same goes for a band the view asked the stock to be rebuilt at: until the worker
            // finishes, what is drawn is the old detail level, and the far view must not sit there
            // waiting for a mouse move to fix itself.
            if (self.shown_time - self.time).abs() > 1e-9 || self.mesh_lod != self.lod {
                ctx.request_repaint_after(std::time::Duration::from_millis(16));
            }
            return;
        };
        self.removed = frame.removed;
        self.min_z = frame.min_z;
        // The step's marks: the worker's own span, and the moment this frame took the picture.
        // A step the view never took keeps the marks of the one it did, which is what the
        // control channel reports.
        self.want_at = frame.want_at;
        self.solved_at = frame.solved_at;
        self.taken_at = crate::control::clock_ms();
        self.mesh_cells = frame.cells;
        self.mesh_ms = frame.ms;
        self.field_ms = frame.field_ms;
        self.solve_ms = frame.solve_ms;
        self.encode_ms = frame.encode_ms;
        self.bands_encoded = frame.encoded;
        self.band_bytes = frame.bytes;
        self.block_bytes = frame.total;
        // What this step cost the field: how much of the path it crossed and how big a box the
        // mesh rewrite covered. Both are what make one step cost ten times another.
        self.step_span_s = (frame.at - self.shown_time).max(0.0);
        self.step_dirty_cells = frame.dirty_cells;
        // Whichever rebuild finished last is the one drawn: the rest are dropped, so a slow
        // rebuild costs lag and never a frame.
        self.shown_time = frame.at;
        self.shown = Some(frame.field);
        self.blocks = frame.blocks;
        self.mesh_version = frame.version;
        self.mesh_lod = frame.lod;
    }

    /// Move the clock to where the wall says it is, and keep the frame period the step cap reads.
    ///
    /// egui's `stable_dt` is smoothed for animation, so a frame that took 40 ms moves an animation
    /// by less than that: a playback driven by it runs slower than realtime and the error piles up
    /// over a 305 s program. This clock is anchored to the wall instead. A clock something else
    /// moved — the slider, `cam.sim.run {to}`, ⏮ — re-bases the anchor on where it was put, so the
    /// next frame does not drag it back to the wall clock's answer.
    pub(super) fn tick(&mut self, ctx: &egui::Context, total: f64) {
        let frame_s = ctx.input(|i| i.unstable_dt) as f64;
        if frame_s.is_finite() && frame_s > 0.0 {
            // What the view is really drawing at, smoothed — a single 40 ms frame must not raise
            // the cap for the rest of the run. It is what a step may advance over while playing.
            let f = frame_s.clamp(0.001, 0.5);
            self.frame_period_s = if self.frame_period_s > 0.0 { 0.85 * self.frame_period_s + 0.15 * f } else { f };
        }
        if !self.playing {
            self.anchor = None;
            self.last_clock = self.time;
            return;
        }
        let wall = crate::control::clock_ms();
        let rate = f64::from(self.speed.max(0.05));
        // A clock someone else moved is a time to start from, not one to correct.
        let seek = (self.time - self.last_clock).abs() > 1e-9;
        let anchor = match self.anchor {
            Some(a) if !seek && (a.speed - self.speed).abs() < 1e-6 => a,
            _ => Anchor { wall_ms: wall, time: self.time, speed: self.speed },
        };
        self.anchor = Some(anchor);
        if !seek {
            self.time = (anchor.time + (wall - anchor.wall_ms) / 1000.0 * rate).min(total);
        }
        if self.time >= total {
            self.playing = false;
            self.anchor = None;
        }
        self.last_clock = self.time;
        ctx.request_repaint();
    }

    /// Ask for the stock at the level of detail this view can actually draw: `lod` field cells a
    /// drawn cell, from [`stock_lod`]. The worker rebuilds once at a crossing and not at all in
    /// between, which is what keeps a wheel from hitching.
    pub fn set_lod(&mut self, lod: usize) {
        let lod = lod.clamp(1, STOCK_LOD_MAX);
        if lod != self.lod {
            self.lod = lod;
            self.band.set(lod);
        }
    }
}

impl Drop for Sim {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The controls column: the four panels and whatever the job makes available.
pub(super) fn controls(state: &mut State, ui: &mut egui::Ui) -> Vec<Action> {
    let mut actions = Vec::new();
    let t = solidcraft_theme::Tokens::get();
    ui.add_space(t.space_12);
    // The panel's one action lives in its header, where a form longer than the panel cannot push
    // it out of the window. A button at the end of the numbers is a button an operator has to go
    // looking for, and one whose reach nobody can see.
    ui.horizontal(|ui| {
        ui.add_space(t.space_12);
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture")).size(t.font_heading).strong());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.add_space(t.space_12);
            if state.panel == Panel::Setup {
                let create = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_create_job"), crate::ui_kit::Button::Normal);
                crate::scenario::publish_handle("manufacture:create_job", create.rect.center());
                if create.clicked() {
                    actions.push(Action::Create);
                }
                // The setup sheet is a read of the job, not an edit of it, so it sits beside the
                // job button where a long rack cannot push it out of the window.
                let sheet = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_sheet_write"), crate::ui_kit::Button::Normal);
                crate::scenario::publish_handle("manufacture:sheet", sheet.rect.center());
                if sheet.clicked() {
                    actions.push(Action::Sheet);
                }
            } else if state.panel == Panel::Toolpaths {
                let add = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_add"), crate::ui_kit::Button::Normal);
                crate::scenario::publish_handle("manufacture:add_toolpath", add.rect.center());
                if add.clicked() {
                    actions.push(Action::Add);
                }
            }
        });
    });
    ui.add_space(t.space_8);
    ui.horizontal(|ui| {
        ui.add_space(t.space_8);
        for panel in Panel::ALL {
            let on = state.panel == panel;
            let tab = ui.push_id(panel.id(), |ui| crate::ui_kit::choice_chip(ui, panel.id(), &solidcraft_ui_text::tr(panel.label()), on));
            crate::scenario::publish_handle(&format!("manufacture_tab:{}", panel.id()), tab.inner.rect.center());
            if tab.inner.clicked() {
                // Through the one switch, so the page remembers the column it took over.
                state.show(panel);
            }
        }
    });

    // **The path the sheet is written to, beside the button that writes it.** Same reason as the
    // button itself: the Setup form is longer than the panel, and a field at the end of it is a
    // field an operator has to scroll to find — in a script it was a field nothing could reach at
    // all (#t_d0d2103a). It lives above the scroll area, so it is always in the window. Empty
    // means `~/<job name>.html`.
    if state.panel == Panel::Setup {
        ui.horizontal(|ui| {
            ui.add_space(t.space_8);
            ui.label(
                egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sheet_group"))
                    .size(t.font_small)
                    .color(t.text_dim),
            );
            let hint = format!("~/<{}>.html", solidcraft_ui_text::tr("ui.manufacture_sheet_job_name"));
            let path = crate::ui_kit::cell_editor(ui, ui.make_persistent_id("manufacture:sheet_path"), &mut state.sheet_path, &hint, false);
            crate::scenario::publish_handle("manufacture:sheet_path", path.rect.center());
            ui.add_space(t.space_8);
        });
    }
    ui.add_space(t.space_8);
    ui.separator();
    // What the last action said, above the numbers: an error at the end of a long form is an
    // error the operator never scrolls to.
    if let Some(err) = &state.error {
        ui.label(egui::RichText::new(err).color(t.error).size(t.font_small));
    } else if let Some(note) = &state.status {
        ui.label(egui::RichText::new(note).color(t.text_dim).size(t.font_small));
    }
    // **"Create job" on a job that already holds toolpaths asks first.** `cam.job.create` plans a
    // new job; the operations, the work origin and the rack's flute lengths belong to the old one
    // and go with it. The operator is told what it costs, where the button they pressed is, and can
    // keep the job instead — the panel's stock and clearance fields edit it in place.
    if state.panel == Panel::Setup
        && let Some(count) = state.confirm_create
    {
        ui.label(
            egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_create_discards", &[("count", &count.to_string())]))
                .color(t.warning)
                .size(t.font_small),
        );
        ui.horizontal(|ui| {
            let anyway = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_create_anyway"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("manufacture:create_confirm", anyway.rect.center());
            if anyway.clicked() {
                actions.push(Action::CreateNow);
            }
            let keep = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_create_cancel"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("manufacture:create_cancel", keep.rect.center());
            if keep.clicked() {
                actions.push(Action::KeepJob);
            }
        });
    }
    // The panel's own rect, above the scroll area: the rack's library picker is a popup that must
    // stay off the panel's controls and inside the window, and the scrolled content's rect is
    // neither (#t_b6b2a775).
    let panel = ui.max_rect();
    // **The Simulate panel's verdict, outside the scroll area.** The places list is longer than
    // the panel, so a sentence drawn at the top of it scrolls away — and a verdict nobody sees is
    // the `Material removed N %` this replaced. It stays here, in the strip that is always in
    // view, for as long as the program it judged is the one on screen.
    if state.panel == Panel::Simulate
        && state.path.is_some()
        && let Some(job) = state.job.as_ref()
        && job["operations"].as_array().is_some_and(|a| !a.is_empty())
    {
        verdict_banner(state, ui);
    }
    egui::ScrollArea::vertical().id_salt("manufacture_controls").show(ui, |ui| {
        ui.add_space(t.space_8);
        match state.panel {
            Panel::Setup => setup(state, ui, &mut actions, panel),
            Panel::Toolpaths => toolpaths(state, ui, &mut actions),
            Panel::Simulate => simulate(state, ui, &mut actions),
            Panel::Post => post(state, ui, &mut actions),
            // The Machine & Tooling page draws itself instead of this column: `show` branches to
            // it before the controls are laid out, so this arm is only here for the match.
            Panel::Machine => {}
        }
        ui.add_space(t.space_8);
    });
    actions
}

pub(super) fn simulate(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    let Some(path) = state.path.clone() else {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_no_toolpath")).size(t.font_small).color(t.text_dim));
        return;
    };
    let total = path.seconds.max(1e-6);
    ui.horizontal(|ui| {
        // Media control marks: the play/pause pair are transport symbols, not disclosures.
        let icon = if state.sim.playing { "⏸" } else { "⏵" };
        let play = crate::ui_kit::button(ui, icon, crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:play", play.rect.center());
        if play.clicked() {
            state.sim.playing = !state.sim.playing;
            if state.sim.time >= total {
                state.sim.time = 0.0;
            }
        }
        let back = crate::ui_kit::button(ui, "⏮", crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:rewind", back.rect.center());
        if back.clicked() {
            state.sim.time = 0.0;
            state.sim.playing = false;
        }
        ui.label(format!("{} / {}", cam_clock(state.sim.time), path.clock));
    });
    let line = crate::ui_kit::slider(
        ui,
        &mut state.sim.time,
        0.0..=total,
        crate::ui_kit::Slider { show_value: false, ..Default::default() },
    );
    crate::scenario::publish_handle("manufacture:timeline", line.rect.center());
    // The ends of the two sliders get handles of their own: driving the program to its end is
    // something the scenario harness has to do on every run, and a click in the middle of a
    // track is not a click on its end.
    crate::scenario::publish_handle("manufacture:timeline_end", line.rect.right_center());
    ui.horizontal(|ui| {
        ui.label(solidcraft_ui_text::tr("ui.manufacture_speed"));
        let speed = crate::ui_kit::slider(
            ui,
            &mut state.sim.speed,
            1.0..=120.0,
            crate::ui_kit::Slider { format: |v| format!("{v:.0}×"), ..Default::default() },
        );
        crate::scenario::publish_handle("manufacture:speed_off", speed.rect.left_center());
        crate::scenario::publish_handle("manufacture:speed_max", speed.rect.right_center());
    });
    ui.separator();
    // **What the plan could not cut**, then the field's own places: the first is why those places
    // exist, and both are read against the stock above them. The verdict sentence itself is pinned
    // above the scroll area by `verdict_banner`.
    skips_card(state, ui);
    verdict_card(state, ui);
    ui.separator();
    let at = path.at(state.sim.time);
    let z = at.map_or(0.0, |(p, _)| p[2]);
    // Which face is up: a rotary job's playback turns with the program, and the row says where
    // the axis stands so the operator can read it off rather than infer it from the stock.
    if let Some(a) = path.index_at(state.sim.time) {
        detail(ui, "ui.manufacture_axis_index", &format!("A{a:.1}"));
    }
    detail(ui, "ui.manufacture_cut_depth", &format!("Z {z:.2} mm"));
    // What the simulation has actually taken off, not what the plan says it will.
    detail(ui, "ui.manufacture_lowest", &format!("{:.2} mm", state.sim.min_z.min(0.0)));
    detail(ui, "ui.manufacture_removed", &format!("{:.1} %", state.sim.removed * 100.0));
    ui.separator();
    // What the viewport draws over the stock, which is also what a capture contains. Every row
    // publishes a handle — `sim:toolpaths`, `sim:stock`, `sim:tool`, `sim:labels`, and one
    // `sim:op:<id>` per operation — so a script can tick them by name rather than guess at pixel
    // coordinates, and `cam.view {}` reports what they are set to.
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_view_title")).size(t.font_small).color(t.text_dim));
    layer_check(ui, Layer::Toolpaths, &mut state.layers.toolpaths, actions);
    layer_check(ui, Layer::Stock, &mut state.layers.stock, actions);
    layer_check(ui, Layer::Table, &mut state.layers.table, actions);
    layer_check(ui, Layer::Rotary, &mut state.layers.rotary, actions);
    layer_check(ui, Layer::Tool, &mut state.layers.tool, actions);
    // The clearance sweep, under the cutter it sweeps: a diagnostic drawn over the measured
    // spindle nose (the padded boxes `cam.verify` walks), off unless the operator asks.
    layer_check(ui, Layer::Envelope, &mut state.layers.envelope, actions);
    layer_check(ui, Layer::Labels, &mut state.layers.labels, actions);
    layer_check(ui, Layer::Region, &mut state.layers.region, actions);
    // One row per operation: the same flags, per toolpath, so a capture can show one cut at a
    // time. The id is the label — it is what `cam.view {ops: {…}}` takes.
    for id in state.job.as_ref().and_then(|j| j["operations"].as_array()).into_iter().flatten().filter_map(|op| op["id"].as_str()) {
        let mut on = state.layers.op_shown(id);
        let row = crate::ui_kit::checkbox(ui, id, &mut on);
        crate::scenario::publish_handle(&format!("sim:op:{id}"), row.rect.center());
        if row.clicked() {
            state.layers.ops.insert(id.to_string(), on);
            actions.push(Action::Op(id.to_string(), on));
        }
    }
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_note")).size(t.font_small).color(t.text_dim));
}

/// What the last verdict was about: the job, the setup and the cell it was judged at.
///
/// A verdict is a statement about **one program**. A job whose operations, stock, rack or plan
/// skips changed, another setup, or a different cell is a different question, and the old answer
/// is not an answer to it.
pub(super) fn verdict_key(state: &State) -> String {
    let job = state.job.as_ref().map(|j| format!("{}|{}", fingerprint(Some(j)), j.get("skipped").map(|s| s.to_string()).unwrap_or_default()));
    let [cw, ch] = state.sim.grid.cell_size();
    format!("{}|{}|{:.4}", job.unwrap_or_default(), state.setup, cw.max(ch))
}

/// Where the program stands: at its end — the playhead has reached it **and** the field on screen
/// has caught up with it. Both, because a verdict drawn over a picture that is still catching up
/// is a verdict about a different moment.
pub(super) fn at_program_end(state: &State, path: &Path) -> bool {
    let total = path.seconds;
    total > 0.0 && state.sim.time >= total - 1e-9 && state.sim.shown_time >= total - 1e-6
}

/// **Judge the played-out program against the part, once it has finished.**
///
/// The panel's only completion signal used to be `Material removed N %` — a fraction of the
/// blank, which says nothing about whether the stock is the part. When the picture reaches the end
/// of the program this asks `cam.sim.check`, which runs the same uncut check `cam.verify` refuses
/// a post with over the field the panel is drawing, and keeps the answer: the verdict, the places
/// the program never reached (drawn in the viewport), and the job's own skips.
///
/// Once per program, not once per frame: the key is the job, the setup and the cell, and a key
/// that has been judged is not asked again. Scrubbing back and replaying therefore re-uses the
/// answer, and a changed job asks afresh.
pub(super) fn check_played_out(app: &mut SolveApp) {
    if app.manufacture.panel != Panel::Simulate {
        return;
    }
    let Some(path) = app.manufacture.path.clone() else { return };
    if !at_program_end(&app.manufacture, &path) {
        return;
    }
    let key = verdict_key(&app.manufacture);
    if app.manufacture.verdict_of == key {
        return;
    }
    app.manufacture.verdict_of = key;
    // The cell the picture is drawn at, so the verdict is about the field on screen and not about
    // a coarser one this command happened to prefer.
    let [cw, ch] = app.manufacture.sim.grid.cell_size();
    let cell = cw.max(ch);
    let mut params = json!({ "setup": app.manufacture.setup });
    if cell > 0.0 {
        params["cell_mm"] = json!(cell);
    }
    match app.session.execute("cam.sim.check", &params) {
        Ok(v) => {
            app.manufacture.verdict = Some(v);
            app.manufacture.verdict_error = None;
        }
        Err(e) => {
            app.manufacture.verdict = None;
            app.manufacture.verdict_error = Some(e.to_string());
        }
    }
}

/// The verdict the panel is allowed to show: the one for the program in front of it.
pub(super) fn shown_verdict(state: &State) -> Option<&Value> {
    state.verdict.as_ref().filter(|_| state.verdict_of == verdict_key(state))
}

/// **The verdict, where it cannot be scrolled away.**
///
/// The panel's content is a scroll area, and the places list alone is longer than the panel: a
/// headline at the top of it is a headline the operator scrolls past once and never sees again —
/// which is exactly the `Material removed N %` this replaced, said in a different place. So the
/// sentence is drawn **above** the scroll area, in the one strip that is always in view, while the
/// places keep their detail below it.
///
/// It is not a modal and it cannot be dismissed: a stock that is not the part keeps saying so for
/// as long as the program it judged is the program on screen. Before the program has played out it
/// says the stock has not been judged, because an unjudged stock is not a complete one.
pub(super) fn verdict_banner(state: &State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    let verdict = shown_verdict(state);
    let word = verdict.and_then(|v| v["verdict"].as_str());
    // A warning strip is the warning colour behind the words, dark enough that the words stay
    // legible: the same rule the post gate uses for a program it refuses.
    let fill = match word {
        Some("incomplete") => t.error.gamma_multiply(0.16),
        Some("unknown") => t.warning.gamma_multiply(0.16),
        _ => t.panel_header,
    };
    egui::Frame::new().inner_margin(t.space_8).fill(fill).corner_radius(t.radius_sm).show(ui, |ui| {
        ui.set_width(ui.available_width());
        match verdict {
            // The command's own refusal, when the check could not run at all: a check that
            // silently did nothing is exactly the failure this strip exists to end.
            None if state.verdict_error.is_some() => {
                let why = state.verdict_error.clone().unwrap_or_default();
                let row = ui.label(
                    egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_sim_check_failed", &[("why", &why)]))
                        .size(t.font_body)
                        .strong()
                        .color(t.error),
                );
                crate::scenario::publish_handle("sim:verdict:error", row.rect.center());
            }
            None => {
                let row = ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_unjudged")).size(t.font_small).color(t.text_dim));
                crate::scenario::publish_handle("sim:verdict:unjudged", row.rect.center());
            }
            Some(v) => {
                let places = v["places"].as_array().map(Vec::as_slice).unwrap_or_default();
                let found = v["places_found"].as_u64().unwrap_or(places.len() as u64);
                match word.unwrap_or("unknown") {
                    "complete" => {
                        let row =
                            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_complete")).size(t.font_body).strong().color(t.accent));
                        crate::scenario::publish_handle("sim:verdict:complete", row.rect.center());
                    }
                    "incomplete" => {
                        // The count is the number of **places**, not of cells and not a
                        // percentage: what the operator has to go and fix, one by one.
                        let row = ui.label(
                            egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_sim_incomplete", &[("count", &found.to_string())]))
                                .size(t.font_body)
                                .strong()
                                .color(t.error),
                        );
                        crate::scenario::publish_handle("sim:verdict:incomplete", row.rect.center());
                        ui.add(
                            egui::Label::new(
                                egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_incomplete_what")).size(t.font_small).color(t.text_dim),
                            )
                            .wrap(),
                        );
                    }
                    _ => {
                        let row =
                            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_unknown")).size(t.font_body).strong().color(t.warning));
                        crate::scenario::publish_handle("sim:verdict:unknown", row.rect.center());
                    }
                }
            }
        }
    });
}

/// Whether the places the program never reached should be drawn: the playhead is at the end of the
/// program the verdict judges, and the verdict says the stock is not the part.
///
/// Drawn only at the end. Half way through a program the same material is standing for the good
/// reason that the cutter has not got there yet, and a warning about work not yet done is a
/// warning nobody reads.
pub(super) fn uncut_to_draw(app: &SolveApp) -> Option<&Value> {
    if app.manufacture.panel != Panel::Simulate {
        return None;
    }
    let path = app.manufacture.path.as_ref()?;
    if !at_program_end(&app.manufacture, path) {
        return None;
    }
    let verdict = shown_verdict(&app.manufacture)?;
    if verdict["verdict"].as_str() != Some("incomplete") {
        return None;
    }
    if verdict["places"].as_array().is_none_or(Vec::is_empty) {
        return None;
    }
    Some(verdict)
}

/// The detail under the verdict: the places the played-out field left standing, in the check's own
/// words, and the cell and program they were judged at.
///
/// The sentence itself — **complete**, or **not the part** — is [`verdict_banner`]'s, above the
/// scroll area: a headline at the top of a list longer than the panel is a headline that scrolls
/// away, and that is the `Material removed N %` this replaced said in another place.
pub(super) fn verdict_card(state: &mut State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    // The sentence itself is `verdict_banner`'s, above the scroll area: this card is the detail
    // under it, and a second headline here would be a headline that scrolls away.
    let Some(verdict) = shown_verdict(state).cloned() else {
        return;
    };
    let verdict_word = verdict["verdict"].as_str().unwrap_or("unknown");
    let places = verdict["places"].as_array().map(Vec::as_slice).unwrap_or_default();
    let found = verdict["places_found"].as_u64().unwrap_or(places.len() as u64);
    let cell = verdict["cell_mm"].as_f64().unwrap_or(0.0);
    let seconds = verdict["seconds"].as_f64().unwrap_or(0.0);
    match verdict_word {
        "complete" => {
            ui.add(
                egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_complete_what")).size(t.font_small).color(t.text_dim))
                    .wrap(),
            );
        }
        "incomplete" => {
            // The list under the banner: one line per place, named, and the check's own sentence
            // about what stands there. The `fix` text stays in `cam.sim.check`'s reply: twenty-five
            // copies of the same instruction is a wall, and the line that matters is the place.
            if !places.is_empty() {
                ui.add_space(t.space_4);
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_places")).size(t.font_small).strong().color(t.warning));
                for (i, place) in places.iter().enumerate() {
                    let feature = place["feature"].as_str().unwrap_or_default();
                    let row = ui.label(egui::RichText::new(format!("• {feature}")).size(t.font_small).strong().color(t.text));
                    crate::scenario::publish_handle(&format!("sim:uncut:{i}"), row.rect.center());
                    if let Some(why) = place["why"].as_str() {
                        ui.add(egui::Label::new(egui::RichText::new(why).size(t.font_small).color(t.text_dim)).wrap());
                    }
                }
                if found > places.len() as u64 {
                    ui.label(
                        egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_sim_more", &[("count", &(found - places.len() as u64).to_string())]))
                            .size(t.font_small)
                            .color(t.text_dim),
                    );
                }
            }
        }
        _ => {
            // The sentence is the banner's; the reasons it could not judge belong here, under it.
            for why in verdict["unknown"].as_array().into_iter().flatten().filter_map(Value::as_str) {
                ui.add(egui::Label::new(egui::RichText::new(format!("• {why}")).size(t.font_small).color(t.text_dim)).wrap());
            }
        }
    }
    // What the verdict is worth knowing about itself: the cell it judged and the program it ran.
    ui.label(
        egui::RichText::new(solidcraft_ui_text::format(
            "ui.manufacture_sim_judged_at",
            &[("cell", &format!("{cell:.2}")), ("seconds", &format!("{seconds:.0}"))],
        ))
        .size(t.font_small)
        .color(t.text_dim),
    );
}

/// **What the plan could not cut**, saved with the job — on the panel that judges the result.
///
/// The Toolpaths card prints the same list from the proposal; this one prints the job's own,
/// which outlives the proposal and the session. A feature nobody planned is a feature no program
/// reaches, so it belongs beside the finished stock rather than only beside the toolpaths.
pub(super) fn skips_card(state: &State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    let skipped: Vec<&Value> = state
        .job
        .as_ref()
        .and_then(|j| j["skipped"].as_array())
        .map(|all| all.iter().filter(|s| s["setup"].as_u64().unwrap_or(0) == u64::from(state.setup)).collect())
        .unwrap_or_default();
    ui.add_space(t.space_4);
    if skipped.is_empty() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_sim_skipped_none")).size(t.font_small).color(t.text_dim));
        return;
    }
    ui.label(
        egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_sim_skipped", &[("count", &skipped.len().to_string())]))
            .size(t.font_small)
            .strong()
            .color(t.warning),
    );
    // When many features are skipped (e.g. 24 narrow corners on a complex lid), group them into a
    // compact collapsible section so the Simulate sidebar stays readable at a glance while keeping
    // every feature's full explanation one click away.
    let render_skip = |ui: &mut egui::Ui, skip: &Value| {
        let feature = skip["feature"].as_str().unwrap_or_default();
        ui.add(egui::Label::new(egui::RichText::new(format!("• {feature}")).size(t.font_small).strong().color(t.text)).wrap());
        if let Some(why) = skip["why"].as_str() {
            ui.add(egui::Label::new(egui::RichText::new(why).size(t.font_small).color(t.text_dim)).wrap());
        }
    };
    if skipped.len() <= 3 {
        for skip in skipped {
            render_skip(ui, skip);
        }
    } else {
        // Group by coarse skip kind (`level`, `hole`, `pocket`, etc.) with counts, collapsed by default.
        let mut groups: std::collections::BTreeMap<&str, Vec<&Value>> = std::collections::BTreeMap::new();
        for skip in &skipped {
            let kind = skip["kind"].as_str().filter(|k| !k.is_empty()).unwrap_or("feature");
            groups.entry(kind).or_default().push(skip);
        }
        for (kind, items) in groups {
            let title = format!("{} {} ({})", items.len(), kind, if items.len() == 1 { "expand" } else { "expand to inspect" });
            egui::CollapsingHeader::new(egui::RichText::new(title).size(t.font_small).color(t.text))
                .id_salt(("manufacture_skips", state.setup, kind))
                .default_open(false)
                .show(ui, |ui| {
                    for skip in items {
                        render_skip(ui, skip);
                    }
                });
        }
    }
}
