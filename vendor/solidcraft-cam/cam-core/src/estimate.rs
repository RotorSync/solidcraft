//! Cycle time: how long the part will take to cut.
//!
//! A machinist sizing a job asks two things before it goes on the machine: is the
//! geometry right, and how long is it going to run. The first one is the simulator's
//! job. This is the second: it walks the finished `toolpath.json` and adds up the time
//! the spindle is in material, the time it spends in rapid, and the tool changes in
//! between — the same number every CAM package puts at the top of the setup sheet.
//!
//! **Length ÷ feed is not that time.** A controller does not step the cutter from one
//! move's rate to the next; it looks ahead, and at every joint it is held to the speed
//! the planner's junction rule allows. On the Carvera the rule is Smoothieware's
//! (`src/modules/robot/Planner.cpp`), and with the firmware's own numbers — 150 mm/s² of
//! acceleration and 0.01 mm of junction deviation, from `src/config2.default` — a 90°
//! corner may be entered at 1.9 mm/s against a 32.5 mm/s feed, and a move that turns
//! right round is a full stop. The difference is not small, and it falls hardest on the
//! operations with the most corners.
//!
//! So this module walks the moves twice. [`Estimate::at_feed_seconds`] is the old
//! arithmetic: every move at its own rate. [`Estimate::total_seconds`] is the model:
//! each joint capped by the planner's rule, then a trapezoidal speed profile per move
//! between the speeds either side of it. The estimate is the model, and the arithmetic
//! is reported beside it ([`Estimate::corner_seconds`]) so an operator can see how much
//! of the number is cornering.
//!
//! It is still a model, and it is honest about what it does not know: the machine's real
//! rapid rate, how long a tool change and any dwell actually take, and the controller's
//! own look-ahead window (this plans every joint, where a controller plans a few moves
//! ahead). Pass the first two in with [`estimate_with`], and the planner's numbers in a
//! [`PlannerLimits`]. The default rapid rate is deliberately conservative — an optimistic
//! cycle time is worse than a pessimistic one, because nobody plans around a job that
//! finishes early.

use serde::{Deserialize, Serialize};

use crate::model::{Segment, Toolpath};

/// A typical hobby and small-format VMC rapid rate, mm/min. Real machines range from
/// about 1 500 (a small router) to 60 000 (a production VMC); override it.
pub const DEFAULT_RAPID_MM_MIN: f64 = 3000.0;

/// Loading a tool, touching it off, and getting back to the job. Rough, and meant to be
/// over-estimated rather than under.
pub const DEFAULT_TOOL_CHANGE_SECONDS: f64 = 5.0;

/// The acceleration the model falls back to when the machine profile carries none, mm/s²:
/// the Carvera's own firmware configuration (`carvera-fw-community/src/config2.default`,
/// and `config.default` behind it, both say `acceleration 150`).
pub const DEFAULT_ACCELERATION_MM_S2: f64 = 150.0;

/// The junction deviation the model falls back to, mm: the same file's
/// `junction_deviation 0.01`.
pub const DEFAULT_JUNCTION_DEVIATION_MM: f64 = 0.01;

/// The two numbers a controller's look-ahead planner is configured with.
///
/// `acceleration_mm_s2` is how fast the machine changes speed; `junction_deviation_mm` is
/// how far it lets the tool stray from the programmed path at a corner, so a larger
/// deviation rounds the corner more and lets the machine run through it faster. Both are
/// properties of the machine, not of the job, and both belong in the machine profile —
/// `carvera_c1.json` carries the C1's own, read from the firmware's configuration file.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlannerLimits {
    /// X/Y/Z acceleration, mm/s².
    pub acceleration_mm_s2: f64,
    /// Junction deviation, mm.
    pub junction_deviation_mm: f64,
}

impl PlannerLimits {
    pub const fn new(acceleration_mm_s2: f64, junction_deviation_mm: f64) -> Self {
        Self { acceleration_mm_s2, junction_deviation_mm }
    }

    /// What the firmware ships when nobody has said otherwise: the Carvera's
    /// `acceleration 150` and `junction_deviation 0.01`.
    pub const fn firmware_default() -> Self {
        Self::new(DEFAULT_ACCELERATION_MM_S2, DEFAULT_JUNCTION_DEVIATION_MM)
    }

    /// A limit with a nonsensical number replaced by the firmware default, so a typo in a
    /// profile cannot turn the whole setup sheet into an infinity.
    fn usable(self) -> Self {
        let accel = if self.acceleration_mm_s2.is_finite() && self.acceleration_mm_s2 > 0.0 {
            self.acceleration_mm_s2
        } else {
            DEFAULT_ACCELERATION_MM_S2
        };
        let deviation = if self.junction_deviation_mm.is_finite() && self.junction_deviation_mm >= 0.0 {
            self.junction_deviation_mm
        } else {
            DEFAULT_JUNCTION_DEVIATION_MM
        };
        Self::new(accel, deviation)
    }
}

impl Default for PlannerLimits {
    fn default() -> Self {
        Self::firmware_default()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OperationEstimate {
    pub id: String,
    pub kind: String,
    pub tool: String,
    /// Cutting distance, mm.
    pub cut_mm: f64,
    /// Non-cutting distance travelled at the rapid rate, mm.
    pub rapid_mm: f64,
    /// Wall-clock seconds for this operation, tool changes excluded: the model, so the
    /// corners and ramps are in it.
    pub seconds: f64,
    /// The same operation as length ÷ rate, mm by mm.
    pub at_feed_seconds: f64,
    /// What the planner's joints add over the arithmetic: `seconds - at_feed_seconds`.
    pub corner_seconds: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Estimate {
    /// Everything: cutting, rapid, cornering and tool changes. The modelled number, and
    /// the one the setup sheet quotes.
    pub total_seconds: f64,
    /// Cutting, modelled.
    pub cut_seconds: f64,
    /// Rapid, modelled — rapids are still length ÷ rapid rate: this estimate does not
    /// know where the machine starts and stops between them.
    pub rapid_seconds: f64,
    pub tool_change_seconds: f64,
    pub tool_changes: u32,
    pub operations: Vec<OperationEstimate>,
    /// The same job measured as length ÷ rate at every move: the number this module
    /// returned before it modelled the planner, kept so the two can be compared.
    pub at_feed_seconds: f64,
    /// Cutting distance ÷ feed, summed.
    pub at_feed_cut_seconds: f64,
    /// What the corners, ramps and reversals cost: `total_seconds - at_feed_seconds`.
    /// Never negative, and zero for a program with no direction change in it.
    pub corner_seconds: f64,
    /// The planner numbers the model was run with.
    pub limits: PlannerLimits,
}

impl Estimate {
    pub fn minutes(&self) -> f64 {
        self.total_seconds / 60.0
    }

    /// `1h 04m`, `3m 12s`, `42s` — the way a shop quotes it.
    pub fn clock(&self) -> String {
        format_clock(self.total_seconds)
    }

    /// The same clock for the length ÷ rate arithmetic.
    pub fn at_feed_clock(&self) -> String {
        format_clock(self.at_feed_seconds)
    }
}

/// `1h 04m`, `3m 12s`, `42s`.
pub fn format_clock(seconds: f64) -> String {
    let s = if seconds.is_finite() && seconds > 0.0 {
        seconds
    } else {
        0.0
    };
    let total = s.round() as u64;
    let (h, m, sec) = (total / 3600, (total % 3600) / 60, total % 60);
    if h > 0 {
        format!("{h}h {m:02}m")
    } else if m > 0 {
        format!("{m}m {sec:02}s")
    } else {
        format!("{sec}s")
    }
}

/// Estimate with the default rapid rate, tool change time and planner limits.
pub fn estimate(job: &Toolpath) -> Estimate {
    estimate_with(job, DEFAULT_RAPID_MM_MIN, DEFAULT_TOOL_CHANGE_SECONDS, PlannerLimits::firmware_default())
}

/// The same estimate with the machine's own numbers: its rapid rate, its tool change time,
/// and the acceleration and junction deviation its planner is configured with.
pub fn estimate_with(
    job: &Toolpath,
    rapid_mm_min: f64,
    tool_change_seconds: f64,
    limits: PlannerLimits,
) -> Estimate {
    estimate_ops(job.operations.iter(), rapid_mm_min, tool_change_seconds, limits)
}

/// The same arithmetic as [`estimate_with`], over operations a caller already holds.
///
/// A caller that keeps the operations themselves — the app's job does — would otherwise have
/// to build a [`Toolpath`] holding a copy of every segment of every operation before it could
/// ask how long the job runs, and that copy is the whole cost of the answer on a job of ten
/// thousand operations. The order is the program's order; nothing else about the job is read.
pub fn estimate_ops<'a>(
    ops: impl IntoIterator<Item = &'a crate::model::Operation>,
    rapid_mm_min: f64,
    tool_change_seconds: f64,
    limits: PlannerLimits,
) -> Estimate {
    // A nonsensical rate would divide by zero or hand back infinity; fall back instead so
    // a typo does not turn the whole setup sheet into NaN.
    let rapid_rate = if rapid_mm_min.is_finite() && rapid_mm_min > 0.0 {
        rapid_mm_min
    } else {
        DEFAULT_RAPID_MM_MIN
    };
    let tool_change = if tool_change_seconds.is_finite() && tool_change_seconds >= 0.0 {
        tool_change_seconds
    } else {
        DEFAULT_TOOL_CHANGE_SECONDS
    };
    let limits = limits.usable();

    let ops: Vec<&crate::model::Operation> = ops.into_iter().collect();
    // Every move of the program in the order the program runs them, each tagged with the
    // operation it belongs to: the planner sees one stream, and so must the model.
    let mut moves: Vec<Move> = Vec::new();
    // The machine keeps its position between operations, so the first rapid of op N
    // starts where op N-1 finished. A job's first move starts from the work origin.
    let mut pos: Option<[f64; 3]> = Some([0.0, 0.0, 0.0]);
    for (index, op) in ops.iter().enumerate() {
        push_moves(&mut moves, index, op, &mut pos, rapid_rate / 60.0);
    }

    let count = ops.len();
    let mut cut_mm = vec![0.0_f64; count];
    let mut rapid_mm = vec![0.0_f64; count];
    let mut seconds = vec![0.0_f64; count];
    let mut at_feed = vec![0.0_f64; count];

    // Rapids: length ÷ the rapid rate, as they always were. They are not modelled further
    // because the estimate does not know where in a rapid the machine has room to reach
    // rate, and under-charging the fast moves is the error that matters least.
    let mut rapid_seconds = 0.0;
    let mut rapid_at_feed = 0.0;
    let mut cut_seconds = 0.0;
    let mut cut_at_feed = 0.0;
    let mut i = 0;
    while i < moves.len() {
        if !moves[i].cut {
            let s = at_feed_seconds(moves[i].len, moves[i].nominal);
            rapid_mm[moves[i].op] += moves[i].len;
            rapid_seconds += s;
            rapid_at_feed += s;
            seconds[moves[i].op] += s;
            at_feed[moves[i].op] += s;
            i += 1;
            continue;
        }
        let start = i;
        while i < moves.len() && moves[i].cut {
            i += 1;
        }
        // One run of cutting: from the moment the tool leaves rapid to the moment it goes
        // back to it. Its two ends are at the speed their own move asks for — the approach
        // and the retract are rapids, and a toolpath does not say how fast the machine is
        // going when it arrives — so a straight cut is exactly its length over its feed.
        let (times, naive) = plan_run(&moves[start..i], limits);
        for (k, t) in times.iter().enumerate() {
            let m = &moves[start + k];
            cut_mm[m.op] += m.len;
            seconds[m.op] += *t;
            at_feed[m.op] += at_feed_seconds(m.len, m.nominal);
        }
        cut_seconds += times.iter().sum::<f64>();
        cut_at_feed += naive;
    }

    let mut tool_changes = 0u32;
    let mut last_tool: Option<&str> = None;
    for op in &ops {
        if let Some(prev) = last_tool {
            if prev != op.tool {
                tool_changes += 1;
            }
        }
        last_tool = Some(op.tool.as_str());
    }

    let operations: Vec<OperationEstimate> = ops
        .iter()
        .enumerate()
        .map(|(index, op)| OperationEstimate {
            id: op.id.clone(),
            kind: op.kind.as_str().to_string(),
            tool: op.tool.clone(),
            cut_mm: cut_mm[index],
            rapid_mm: rapid_mm[index],
            seconds: seconds[index],
            at_feed_seconds: at_feed[index],
            corner_seconds: (seconds[index] - at_feed[index]).max(0.0),
        })
        .collect();

    let tool_change_seconds = tool_changes as f64 * tool_change;
    let total_seconds = cut_seconds + rapid_seconds + tool_change_seconds;
    let at_feed_total = cut_at_feed + rapid_at_feed + tool_change_seconds;
    Estimate {
        total_seconds,
        cut_seconds,
        rapid_seconds,
        tool_change_seconds,
        tool_changes,
        operations,
        at_feed_seconds: at_feed_total,
        at_feed_cut_seconds: cut_at_feed,
        corner_seconds: (total_seconds - at_feed_total).max(0.0),
        limits,
    }
}

/// One commanded move, as the model walks it: a straight line `len` mm long in `unit`
/// direction (unit length, or zero for a move that goes nowhere), asked for `nominal` mm/s,
/// cutting or not, belonging to operation `op`.
#[derive(Clone, Copy, Debug)]
struct Move {
    len: f64,
    unit: [f64; 3],
    nominal: f64,
    cut: bool,
    op: usize,
}

/// The moves an operation commands, appended to `out`.
fn push_moves(
    out: &mut Vec<Move>,
    op_index: usize,
    op: &crate::model::Operation,
    pos: &mut Option<[f64; 3]>,
    rapid_mm_s: f64,
) {
    for seg in &op.segments {
        let to = seg.to();
        match seg {
            Segment::Rapid { .. } => {
                if let Some(from) = *pos {
                    push_line(out, op_index, from, to, rapid_mm_s, false);
                }
            }
            Segment::Feed { feed, .. } => {
                // A feed of zero would be an infinite pause; treat it as the operation's
                // own rate.
                let rate = usable_rate(*feed).unwrap_or(op.settings.feed);
                if let Some(from) = *pos {
                    push_line(out, op_index, from, to, rate / 60.0, true);
                }
            }
            Segment::Arc { arc, feed, .. } => {
                let rate = feed.and_then(usable_rate).unwrap_or(op.settings.feed);
                if let Some(from) = *pos {
                    push_arc(out, op_index, from, to, arc, rate / 60.0);
                }
            }
        }
        *pos = Some(to);
    }
}

/// One straight move of `len` mm at `nominal` mm/s.
fn push_line(out: &mut Vec<Move>, op: usize, from: [f64; 3], to: [f64; 3], nominal: f64, cut: bool) {
    let len = dist3(from, to);
    if !(len > 0.0) || !len.is_finite() || !(nominal > 0.0) || !nominal.is_finite() {
        return;
    }
    out.push(Move { len, unit: unit3(from, to), nominal, cut, op });
}

/// How finely an arc is cut into chords for the model, in degrees.
///
/// The post writes arcs at a 0.003 mm chord tolerance, which is far finer than a planner
/// can tell apart: at 3° a joint's cap is above any feed this machine runs, so chording at
/// this step reproduces the controller's behaviour without pretending an arc has a corner
/// at each end of it. Coarser would invent cost; finer only costs time to analyse.
const ARC_CHORD_DEGREES: f64 = 3.0;

/// The arc as the chords the controller really moves along, appended to `out`.
///
/// A viewer may chord an arc at whatever tolerance it likes; a controller moves in short
/// straight lines too, which is why the model has to as well. An arc left whole would put
/// a corner the size of its whole sweep at each end of it, and a 90° arc would be charged
/// as a 90° corner twice over.
fn push_arc(
    out: &mut Vec<Move>,
    op: usize,
    from: [f64; 3],
    to: [f64; 3],
    arc: &crate::model::ArcSpec,
    nominal: f64,
) {
    let centre = arc.center;
    let r_from = ((from[0] - centre[0]).powi(2) + (from[1] - centre[1]).powi(2)).sqrt();
    let r_to = ((to[0] - centre[0]).powi(2) + (to[1] - centre[1]).powi(2)).sqrt();
    let r = (r_from + r_to) / 2.0;
    let a0 = (from[1] - centre[1]).atan2(from[0] - centre[0]);
    let a1 = (to[1] - centre[1]).atan2(to[0] - centre[0]);
    // The commanded way round: a clockwise arc sweeps negative, an anticlockwise positive.
    let mut sweep = a1 - a0;
    if arc.clockwise {
        if sweep > 0.0 {
            sweep -= std::f64::consts::TAU;
        }
    } else if sweep < 0.0 {
        sweep += std::f64::consts::TAU;
    }
    // A degenerate or absurd arc is cut as the straight line between its ends rather than
    // into a million chords.
    if !sweep.is_finite() || !(r > 1e-6) || !r.is_finite() || sweep.abs() < f64::EPSILON {
        push_line(out, op, from, to, nominal, true);
        return;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let n = ((sweep.abs().to_degrees() / ARC_CHORD_DEGREES).ceil() as usize).clamp(1, 4096);
    let mut prev = from;
    #[allow(clippy::cast_precision_loss)]
    for k in 1..=n {
        #[allow(clippy::cast_precision_loss)]
        let f = k as f64 / n as f64;
        let angle = a0 + sweep * f;
        let end = [centre[0] + r * angle.cos(), centre[1] + r * angle.sin(), from[2] + (to[2] - from[2]) * f];
        push_line(out, op, prev, end, nominal, true);
        prev = end;
    }
}

/// The speed the planner allows at the joint between two moves, mm/s.
///
/// This is `Planner::append_block`'s rule, with the angle in the sense the firmware
/// computes it: `cos_theta = −(previous_unit · current_unit)` is the cosine of the
/// *interior* angle, so a straight continuation gives `cos_theta = 1` and is capped only by
/// the two moves' own rates, while a move that turns right round gives `cos_theta = −1` and
/// stops. In between,
///
/// ```text
/// sin(θ/2)      = sqrt(0.5 · (1 − cos_θ))
/// vmax_junction = sqrt(accel · junction_deviation · sin(θ/2) / (1 − sin(θ/2)))
/// ```
///
/// which at 150 mm/s² and 0.01 mm is 1.90 mm/s at 90° and 39.7 mm/s at 5°.
fn junction_speed(prev: &Move, cur: &Move, limits: PlannerLimits) -> f64 {
    let nominal = prev.nominal.min(cur.nominal);
    let dot = prev.unit[0] * cur.unit[0] + prev.unit[1] * cur.unit[1] + prev.unit[2] * cur.unit[2];
    let cos_theta = -dot;
    if cos_theta <= -0.9999 {
        // A straight line: no corner, so nothing to cap but the rates themselves.
        return nominal;
    }
    if cos_theta >= 0.9999 {
        // A reversal: the planner brings the move to a stop before the next one.
        return 0.0;
    }
    let sin_theta_d2 = (0.5 * (1.0 - cos_theta)).max(0.0).sqrt();
    let denominator = 1.0 - sin_theta_d2;
    if denominator <= 1e-9 {
        return nominal;
    }
    let cap = (limits.acceleration_mm_s2 * limits.junction_deviation_mm * sin_theta_d2 / denominator).sqrt();
    if cap.is_finite() {
        cap.min(nominal)
    } else {
        nominal
    }
}

/// Seconds to cross `len` mm between `v0` and `v1`, never faster than `vmax`, at `a` mm/s².
///
/// The trapezoid the controller runs: accelerate to `vmax`, hold it, decelerate to `v1`.
/// When the move is too short to reach `vmax` the profile is triangular, peaking where the
/// distance left to accelerate equals the distance left to brake.
fn profile_seconds(len: f64, v0: f64, v1: f64, vmax: f64, a: f64) -> f64 {
    if !(len > 0.0) || !len.is_finite() || !(vmax > 0.0) || !vmax.is_finite() {
        return 0.0;
    }
    if !(a > 0.0) || !a.is_finite() {
        return len / vmax;
    }
    let start = if v0.is_finite() { v0.max(0.0).min(vmax) } else { 0.0 };
    let end = if v1.is_finite() { v1.max(0.0).min(vmax) } else { 0.0 };
    let up = (vmax * vmax - start * start).max(0.0) / (2.0 * a);
    let down = (vmax * vmax - end * end).max(0.0) / (2.0 * a);
    if up + down <= len {
        (vmax - start) / a + (vmax - end) / a + (len - up - down) / vmax
    } else {
        let peak = (a * len + (start * start + end * end) / 2.0).sqrt().min(vmax);
        ((peak - start).max(0.0) + (peak - end).max(0.0)) / a
    }
}

/// Plan one run of cutting moves: seconds per move, and the run's length ÷ feed total.
///
/// The run's first and last moves start and finish at the speed they ask for — a toolpath
/// does not say what the machine was doing when it arrived, and the approach and retract
/// either side are rapids, charged as rapids. Every joint inside the run is capped by
/// [`junction_speed`], then the planner's own backward and forward passes make sure the
/// caps can actually be reached and left within the moves' lengths.
fn plan_run(moves: &[Move], limits: PlannerLimits) -> (Vec<f64>, f64) {
    let n = moves.len();
    let mut times = vec![0.0_f64; n];
    let naive: f64 = moves.iter().map(|m| at_feed_seconds(m.len, m.nominal)).sum();
    if n == 0 {
        return (times, naive);
    }
    let a = limits.acceleration_mm_s2;
    // v[k] is the speed at the joint before move k; v[n] the speed when the run ends.
    let mut v = vec![0.0_f64; n + 1];
    v[0] = moves[0].nominal;
    v[n] = moves[n - 1].nominal;
    for k in 1..n {
        v[k] = junction_speed(&moves[k - 1], &moves[k], limits);
    }
    // Backward: a joint's speed has to be reachable from the one after it within the move
    // between them. Forward: and the one after has to be reachable from it.
    for k in (0..n).rev() {
        let reachable = (v[k + 1] * v[k + 1] + 2.0 * a * moves[k].len).max(0.0).sqrt();
        if reachable.is_finite() {
            v[k] = v[k].min(reachable);
        }
    }
    for k in 0..n {
        let reachable = (v[k] * v[k] + 2.0 * a * moves[k].len).max(0.0).sqrt();
        if reachable.is_finite() {
            v[k + 1] = v[k + 1].min(reachable);
        }
    }
    for k in 0..n {
        times[k] = profile_seconds(moves[k].len, v[k], v[k + 1], moves[k].nominal, a);
    }
    (times, naive)
}

/// Seconds to travel `mm` at `rate` mm/s — the arithmetic the model is measured against.
fn at_feed_seconds(mm: f64, rate: f64) -> f64 {
    if !mm.is_finite() || mm <= 0.0 || !rate.is_finite() || rate <= 0.0 {
        return 0.0;
    }
    mm / rate
}

fn usable_rate(feed: f64) -> Option<f64> {
    if feed.is_finite() && feed > 0.0 {
        Some(feed)
    } else {
        None
    }
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let (dx, dy, dz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn unit3(from: [f64; 3], to: [f64; 3]) -> [f64; 3] {
    let d = dist3(from, to);
    if d > 0.0 && d.is_finite() {
        [(to[0] - from[0]) / d, (to[1] - from[1]) / d, (to[2] - from[2]) / d]
    } else {
        [0.0, 0.0, 0.0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{ArcSpec, Operation, OpType, Stock};
    use crate::tool::{Settings, Tool};

    fn op(id: &str, tool: &str, segments: Vec<Segment>) -> Operation {
        Operation {
            id: id.to_string(),
            kind: OpType::Contour,
            tool: tool.to_string(),
            settings: Settings::default(),
            segments,
            direction: None,
            entries: Vec::new(),
        }
    }

    fn with_feed(mut o: Operation, feed: f64) -> Operation {
        o.settings.feed = feed;
        o
    }

    fn job(operations: Vec<Operation>) -> Toolpath {
        let stock = Stock {
            size: [100.0, 100.0, 12.0],
            origin: "top_center".to_string(),
            zero: None,
            zero_note: String::new(),
            anchors: Vec::new(),
            material: "aluminum_6061".to_string(),
        };
        let mut t = Toolpath::new(stock, vec![Tool::default_flat()]);
        t.operations = operations;
        t
    }

    /// A straight move in +X, for asking [`junction_speed`] what a given turn costs.
    fn along(direction_change_deg: f64) -> (Move, Move) {
        let a = direction_change_deg.to_radians();
        let prev = Move { len: 10.0, unit: [1.0, 0.0, 0.0], nominal: 32.5, cut: true, op: 0 };
        let cur = Move { len: 10.0, unit: [a.cos(), a.sin(), 0.0], nominal: 32.5, cut: true, op: 0 };
        (prev, cur)
    }

    #[test]
    fn a_straight_cut_takes_its_length_divided_by_the_feed() {
        let settings = Settings::default();
        let feed = settings.feed;
        // 100 mm of cutting at the default feed.
        let o = job(vec![op(
            "op1",
            "T1",
            vec![
                Segment::Rapid { to: [0.0, 0.0, 5.0] },
                Segment::Rapid { to: [0.0, 0.0, -1.0] },
                Segment::Feed { to: [100.0, 0.0, -1.0], feed, air_reentry: false },
            ],
        )]);
        let e = estimate(&o);
        let expected = 100.0 / feed * 60.0;
        assert!(
            (e.cut_seconds - expected).abs() < 1e-6,
            "cut {} vs {}",
            e.cut_seconds,
            expected
        );
        // Nothing turned, so the model adds nothing to the arithmetic.
        assert!((e.cut_seconds - e.at_feed_cut_seconds).abs() < 1e-9);
        assert_eq!(e.corner_seconds, 0.0);
    }

    #[test]
    fn a_straight_run_of_chords_is_still_length_over_feed() {
        // Ten collinear 10 mm moves are one straight 100 mm cut to the planner: no corner,
        // no ramp, nothing added.
        let settings = Settings::default();
        let feed = settings.feed;
        let mut segments = vec![
            Segment::Rapid { to: [0.0, 0.0, 5.0] },
            Segment::Rapid { to: [0.0, 0.0, -1.0] },
        ];
        for k in 1..=10 {
            segments.push(Segment::Feed { to: [f64::from(k) * 10.0, 0.0, -1.0], feed, air_reentry: false });
        }
        let e = estimate(&job(vec![op("op1", "T1", segments)]));
        let expected = 100.0 / feed * 60.0;
        assert!((e.cut_seconds - expected).abs() < 1e-6, "{} vs {expected}", e.cut_seconds);
        assert_eq!(e.corner_seconds, 0.0);
    }

    #[test]
    fn the_planner_s_junction_speeds_match_the_firmware_at_every_angle() {
        let limits = PlannerLimits::firmware_default();
        // The table a 150 mm/s² / 0.01 mm planner gives. At 100 mm/s no cap is hidden by
        // the moves' own rate.
        for (turn, expected) in [(5.0, 39.7), (30.0, 6.52), (90.0, 1.90), (135.0, 0.96)] {
            let (mut prev, mut cur) = along(turn);
            prev.nominal = 100.0;
            cur.nominal = 100.0;
            let v = junction_speed(&prev, &cur, limits);
            assert!(
                (v - expected).abs() < 0.01 * expected.max(0.05),
                "{turn}°: {v} mm/s, expected {expected}"
            );
        }
        // At a 1950 mm/min feed, 5° is above the feed and so not capped, while 90° is.
        let (prev, cur) = along(5.0);
        assert_eq!(junction_speed(&prev, &cur, limits), 32.5);
        let (prev, cur) = along(90.0);
        assert!(junction_speed(&prev, &cur, limits) < 2.0);
        // A reversal is a stop.
        let (prev, cur) = along(180.0);
        assert_eq!(junction_speed(&prev, &cur, limits), 0.0);
    }

    #[test]
    fn ninety_degree_corners_cost_the_ramp_the_planner_has_to_climb() {
        let settings = Settings::default();
        let feed = settings.feed;
        let v = feed / 60.0;
        let limits = PlannerLimits::firmware_default();
        let a = limits.acceleration_mm_s2;
        // Each 90° corner: brake from feed to the junction speed and climb back over the
        // same distance, against the time those two distances would have taken at feed.
        let (prev, cur) = along(90.0);
        let junction = junction_speed(&prev, &cur, limits);
        let ramp = (v * v - junction * junction) / (2.0 * a);
        let climb = (v - junction) / a;
        let per_corner = 2.0 * (climb - ramp / v);

        // A staircase: 10 mm moves, every other one turning 90°.
        let corners = 6;
        let mut segments = vec![
            Segment::Rapid { to: [0.0, 0.0, 5.0] },
            Segment::Rapid { to: [0.0, 0.0, -1.0] },
        ];
        let (mut x, mut y) = (0.0_f64, 0.0_f64);
        for k in 0..=corners {
            if k % 2 == 0 {
                x += 10.0;
            } else {
                y += 10.0;
            }
            segments.push(Segment::Feed { to: [x, y, -1.0], feed, air_reentry: false });
        }
        let e = estimate(&job(vec![op("op1", "T1", segments)]));
        let added = e.cut_seconds - e.at_feed_cut_seconds;
        let expected = f64::from(corners) * per_corner;
        assert!(
            (added - expected).abs() <= expected * 0.03,
            "{corners} corners added {added:.3} s, hand-computed {expected:.3} s"
        );
        assert!(e.corner_seconds > 0.0);
    }

    #[test]
    fn a_reversal_is_a_full_stop() {
        let settings = Settings::default();
        let feed = settings.feed;
        let v = feed / 60.0;
        let a = PlannerLimits::firmware_default().acceleration_mm_s2;
        // A raster of `passes` passes along one line, each turning right round at the end.
        //
        // **Two stops a pass, and one stop is shared.** Every pass has a reversal at each end, so
        // a pass in the middle of the raster has two stops to its name — one braking into its far
        // end, one climbing out of its near end. Neighbours share theirs: the brake out of pass k
        // and the climb into pass k+1 are the same joint, so `passes` passes make `passes - 1`
        // stops, not `2 * passes`. The raster's own first and last ends are where the run meets
        // its rapids, and those start and finish at the feed (a straight cut keeps its length ÷
        // feed, see above), so they are not charged.
        //
        // What one stop costs over the feed-time of the distance it covers is `v / a`: the brake
        // takes `v / a` seconds and would have taken `v / 2a` at feed, and the climb adds the
        // same again. That is 0.22 s of net loss at 1950 mm/min, against the 0.43 s of gross
        // stop-and-go (brake + climb) a machinist would time with a watch on the two ramps.
        let passes = 5;
        let mut segments = vec![
            Segment::Rapid { to: [0.0, 0.0, 5.0] },
            Segment::Rapid { to: [0.0, 0.0, -1.0] },
        ];
        for k in 0..passes {
            let x = if k % 2 == 0 { 40.0 } else { 0.0 };
            segments.push(Segment::Feed { to: [x, 0.0, -1.0], feed, air_reentry: false });
        }
        let e = estimate(&job(vec![op("op1", "T1", segments)]));
        let stops = f64::from(passes - 1);
        let per_stop = v / a;
        let added = e.cut_seconds - e.at_feed_cut_seconds;
        assert!(
            (added - stops * per_stop).abs() <= stops * per_stop * 0.03,
            "{passes} passes added {added:.3} s for {stops} stops, hand-computed {:.3} s",
            stops * per_stop
        );
        // The stop is a stop, not a slow-down: the planner's own cap at a reversal is zero, and
        // the gross time of brake plus climb is twice the loss, which is the number an operator
        // times on the machine — 0.43 s at the E13g feed, which is the card's own figure.
        let (prev, cur) = along(180.0);
        assert_eq!(junction_speed(&prev, &cur, PlannerLimits::firmware_default()), 0.0);
        let v_1950 = 1950.0 / 60.0;
        let gross = 2.0 * (v_1950 / a);
        assert!((gross - 0.433).abs() < 0.002, "{gross:.3} s of stop-and-go at 1950 mm/min");
    }

    #[test]
    fn a_straight_cut_next_to_a_rapid_is_not_charged_a_stop() {
        // The one place the model does *not* charge a stop: where a feed run meets a rapid. A
        // toolpath does not say what the machine was doing when it arrived, and the approach and
        // retract either side are rapids — so a run starts and finishes at its own feed, and a
        // straight cut keeps its length ÷ feed even when it begins the instant a rapid ends. This
        // is the regression the card pins: 100 mm at F is 100/F, cornering or not.
        let settings = Settings::default();
        let feed = settings.feed;
        let o = job(vec![op(
            "op1",
            "T1",
            vec![
                Segment::Rapid { to: [0.0, 0.0, 5.0] },
                Segment::Rapid { to: [0.0, 0.0, -1.0] },
                Segment::Feed { to: [0.0, 100.0, -1.0], feed, air_reentry: false },
                Segment::Rapid { to: [0.0, 100.0, 5.0] },
            ],
        )]);
        let e = estimate(&o);
        assert_eq!(e.corner_seconds, 0.0, "a rapid either side is not a corner");
        assert!((e.cut_seconds - e.at_feed_cut_seconds).abs() < 1e-12);
        let naive = 100.0 / feed * 60.0;
        assert!((e.cut_seconds - naive).abs() < 1e-9, "{} vs {naive}", e.cut_seconds);
    }

    #[test]
    fn rapids_are_charged_at_the_rapid_rate_not_the_feed_rate() {
        let o = job(vec![op(
            "op1",
            "T1",
            vec![Segment::Rapid { to: [1000.0, 0.0, 0.0] }],
        )]);
        let e = estimate_with(&o, 6000.0, 0.0, PlannerLimits::firmware_default());
        // 1000 mm at 6000 mm/min is 10 s.
        assert!((e.total_seconds - 10.0).abs() < 1e-6, "{}", e.total_seconds);
        assert_eq!(e.cut_seconds, 0.0);
    }

    #[test]
    fn tool_changes_are_counted_once_each() {
        let s = vec![Segment::Rapid { to: [0.0, 0.0, 5.0] }];
        let o = job(vec![
            op("op1", "T1", s.clone()),
            op("op2", "T1", s.clone()),
            op("op3", "T2", s.clone()),
        ]);
        let e = estimate(&o);
        assert_eq!(e.tool_changes, 1, "T1 -> T1 -> T2 is one change");
        assert!((e.tool_change_seconds - DEFAULT_TOOL_CHANGE_SECONDS).abs() < 1e-9);
    }

    #[test]
    fn an_arc_is_longer_than_its_chord_and_is_not_charged_a_corner() {
        // Half a circle of radius 10: 31.4 mm of cut, against a 20 mm chord.
        let from = [-10.0, 0.0, -1.0];
        let to = [10.0, 0.0, -1.0];
        let o = job(vec![op(
            "op1",
            "T1",
            vec![
                Segment::Rapid { to: from },
                Segment::Arc { to, arc: ArcSpec { center: [0.0, 0.0], clockwise: false, plane: "xy".to_string() }, feed: None },
            ],
        )]);
        let e = estimate(&o);
        let half_circle = std::f64::consts::PI * 10.0;
        // The model walks chords; their sum sits a hair inside the true arc.
        assert!(
            (e.operations[0].cut_mm - half_circle).abs() < 0.01,
            "arc cut {} vs {half_circle}",
            e.operations[0].cut_mm
        );
        assert!(e.operations[0].cut_mm > dist3(from, to));
        // Rounding a circle is not a corner: 3° chords are above any feed this machine
        // runs at, so the arc keeps its length ÷ feed time to within a fraction of a percent.
        let naive = e.at_feed_cut_seconds;
        assert!(
            (e.cut_seconds - naive).abs() <= naive * 0.01,
            "arc added {} s over {naive} s",
            e.cut_seconds - naive
        );
    }

    #[test]
    fn a_zero_feed_does_not_divide_by_zero() {
        // A feed of 0 falls back to the operation's rate instead of handing back infinity.
        let o = job(vec![op(
            "op1",
            "T1",
            vec![
                Segment::Rapid { to: [0.0, 0.0, 5.0] },
                Segment::Feed { to: [50.0, 0.0, 5.0], feed: 0.0, air_reentry: false },
            ],
        )]);
        let e = estimate(&o);
        assert!(e.total_seconds.is_finite(), "{}", e.total_seconds);
    }

    #[test]
    fn a_nonsensical_planner_limit_falls_back_to_the_firmware_s() {
        let o = job(vec![op(
            "op1",
            "T1",
            vec![Segment::Feed { to: [100.0, 0.0, 0.0], feed: 800.0, air_reentry: false }],
        )]);
        let bad = PlannerLimits::new(0.0, f64::NAN);
        let e = estimate_with(&o, DEFAULT_RAPID_MM_MIN, 0.0, bad);
        assert_eq!(e.limits, PlannerLimits::firmware_default());
        assert!(e.total_seconds.is_finite());
    }

    #[test]
    fn the_clock_reads_like_a_shop_quote() {
        assert_eq!(format_clock(42.0), "42s");
        assert_eq!(format_clock(192.0), "3m 12s");
        assert_eq!(format_clock(3840.0), "1h 04m");
        assert_eq!(format_clock(-5.0), "0s");
    }

    #[test]
    fn per_operation_totals_add_up_to_the_job_total() {
        let o = job(vec![
            with_feed(
                op(
                    "op1",
                    "T1",
                    vec![
                        Segment::Rapid { to: [0.0, 0.0, 5.0] },
                        Segment::Feed { to: [30.0, 0.0, -1.0], feed: 800.0, air_reentry: false },
                    ],
                ),
                800.0,
            ),
            with_feed(op("op2", "T2", vec![Segment::Feed { to: [90.0, 40.0, -1.0], feed: 400.0, air_reentry: false }]), 400.0),
        ]);
        let e = estimate(&o);
        let sum: f64 = e.operations.iter().map(|o| o.seconds).sum();
        assert!(
            (sum + e.tool_change_seconds - e.total_seconds).abs() < 1e-6,
            "sum {sum} + changes {} != {total}",
            e.tool_change_seconds,
            total = e.total_seconds
        );
        let naive: f64 = e.operations.iter().map(|o| o.at_feed_seconds).sum();
        assert!((naive + e.tool_change_seconds - e.at_feed_seconds).abs() < 1e-6);
        assert!(e.minutes() > 0.0);
        // The report says which planner the number came from.
        assert_eq!(e.limits.acceleration_mm_s2, 150.0);
        assert_eq!(e.limits.junction_deviation_mm, 0.01);
    }
}