//! The spindle program a post writes, as data.
//!
//! A posted file is more than its moves: between operations it says what the spindle is doing, and
//! the machine's guarantee that the cutter is turning when it meets the work rests on those words
//! and on the dwell after them. [`spindle_plan`] is that side of the program — `M3`/`M4`, the `S`
//! word, and the `G4` that follows — computed by **the same rules** [`program`](crate::program)
//! writes with, so a checker can hold a program to the spindle it declares without re-deriving them
//! from the text.
//!
//! It is a plan, not a second renderer: [`program`](crate::program) still writes the lines, and
//! [`spindle_plan`] describes what it will write. `tests/spindle.rs` compares the two on documents
//! this crate posts, which is what keeps them one answer.
//!
//! There are exactly three places a spindle word is written today:
//!
//! 1. **A tool change** — `M5` and its dwell, then `M6 T<n>`, then `M3 S<effective first operation rpm>` and its dwell.
//!    The `M5` is written before the *first* tool change too: the program starts with the spindle
//!    known-off rather than assumed-off, which is what the reference post does (`proof-28611.nc:9`).
//! 2. **A change from the last known speed**, including a return to the tool speed — `M3 S<op rpm>` and its dwell,
//!    after the tool change and before the operation's first move.
//! 3. **The end of the program** — `M5` and its dwell, before the final retract and `M2`.
//!
//! A tool that states no speed is written at the post's own default ([`crate::model::DEFAULT_RPM`]),
//! so the file always turns the spindle: the plan says the same number the file does.

/// One spindle word, and what it means for the cutter.
///
/// The words are in program order. A word takes effect *before* the first move of the operation it
/// names, which is where the post writes it: after the previous operation's retract and before
/// anything of this one's moves in X, Y or Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpindleWord {
    /// The operation whose first move this word precedes, as an index into the operations the plan
    /// was built from. `None` for the word written after the last move of the program.
    pub op: Option<usize>,
    /// `M3`/`M4` when true, `M5` when false.
    pub on: bool,
    /// True for clockwise (M3), false for counterclockwise (M4). Ignored on M5.
    pub clockwise: bool,
    /// The `S` word, rpm. `0.0` on an `M5`, which carries none.
    pub rpm: f64,
    /// The dwell the post writes after it, seconds (`G4 S3`), for the spindle to reach speed before
    /// the next move. `0.0` for a post that writes none.
    pub dwell_s: f64,
}

impl SpindleWord {
    /// The word as the file spells it: `M3 S15000`, `M4 S3000`, `M5`.
    #[must_use]
    pub fn line(&self) -> String {
        match (self.on, self.clockwise) {
            (false, _) => "M5".to_string(),
            (true, true) => format!("M3 S{}", crate::emit::feed(self.rpm)),
            (true, false) => format!("M4 S{}", crate::emit::feed(self.rpm)),
        }
    }

    /// Whether the spindle is actually turning at this word: `M3`/`M4` at a positive speed. An
    /// `M3 S0` is a word, not a turning spindle.
    #[must_use]
    pub fn turning(&self) -> bool {
        self.on && self.rpm.is_finite() && self.rpm > 0.0
    }
}

/// The spindle words [`program`](crate::program) writes, in program order.
///
/// The arguments are the two facts per operation the rule needs — the tool it runs, and the speed it
/// names for itself if it names one — and the same two per tool. Taking them rather than a
/// [`Toolpath`](crate::model::Toolpath) keeps this one rule usable by anything that plans a program:
/// the engine's own job model and the post's document both call it with their own fields, so there
/// is no second copy of the rule to drift.
///
/// `operations` is the program **in the order the post runs it**, so the index a word carries is the
/// index that caller walks. An operation naming a tool that is not in `tools` is skipped, because the
/// post refuses such a document outright rather than writing anything.
///
/// `dwell_s` is the post's spin-up / spin-down dwell ([`crate::carvera::DWELL_S`] for the Carvera,
/// and the same three seconds on the GRBL post).
#[must_use]
pub fn spindle_plan<'a, I, T>(operations: I, tools: T, dwell_s: f64) -> Vec<SpindleWord>
where
    I: IntoIterator<Item = (&'a str, Option<f64>)>,
    T: IntoIterator<Item = (&'a str, f64)>,
{
    planned_words(operations.into_iter().map(|(id, rpm)| (id, rpm, false)), tools, dwell_s, true)
}

/// True when a literal post-operation block invalidates the known spindle state.
pub fn invalidates_speed(line: &str) -> bool {
    crate::program::classify_spindle_words(line).1
}

pub(crate) fn needs_speed(last: Option<f64>, rpm: f64) -> bool {
    last.is_none_or(|prev| (rpm - prev).abs() > 1e-9)
}

/// Generated commands only. Each operation declares whether its trailing raw blocks
/// invalidate the speed cache. Raw commands remain subject to independent readback.
pub fn planned_words<'a>(
    operations: impl IntoIterator<Item = (&'a str, Option<f64>, bool)>,
    tools: impl IntoIterator<Item = (&'a str, f64)>,
    dwell_s: f64,
    clockwise: bool,
) -> Vec<SpindleWord> {
    let mut last_rpm = None;
    let tools: Vec<(&str, f64)> = tools.into_iter().collect();
    let mut words: Vec<SpindleWord> = Vec::new();
    let mut loaded: Option<&str> = None;
    for (k, (tool_id, op_rpm, invalidate)) in operations.into_iter().enumerate() {
        let Some(&(id, tool_rpm)) = tools.iter().find(|(id, _)| *id == tool_id) else { continue };
        let rpm = op_rpm.filter(|r| r.is_finite() && *r > 0.0).unwrap_or(tool_rpm);
        if loaded != Some(id) {
            // `tool_change`: lift, stop, dwell, change, start, dwell — the `M5` is written even
            // before the first tool, so the file never assumes a spindle state it did not set.
            words.push(SpindleWord { op: Some(k), on: false, clockwise: true, rpm: 0.0, dwell_s });
            words.push(SpindleWord { op: Some(k), on: true, clockwise, rpm, dwell_s });
            loaded = Some(id);
            last_rpm = Some(rpm);
        }
        if needs_speed(last_rpm, rpm) {
            words.push(SpindleWord { op: Some(k), on: true, clockwise, rpm, dwell_s });
            last_rpm = Some(rpm);
        }
        if invalidate {
            last_rpm = None;
        }
    }
    // Stop, dwell — the end of every program, before the final retract.
    words.push(SpindleWord { op: None, on: false, clockwise: true, rpm: 0.0, dwell_s });
    words
}
