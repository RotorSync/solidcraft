//! Post-processors for solidcraft-cam: `toolpath.json` -> G-code text.
//!
//! Two implementations, both of which consume the contract in `docs/BRIEF.md`:
//!
//! - [`GrblPost`] -- generic GRBL/grblHAL fallback: `G54`, `G2`/`G3` with `I`/`J`,
//!   `G4 P<seconds>`, `M30`.
//! - [`CarveraPost`] -- Austin's Makera Carvera dialect, derived from the machine-proven
//!   toolchain in `/home/austin/eda/kstudio` and
//!   `/home/austin/fab-order-2026-09-03/.../carvera/tools/post.py`. See
//!   `docs/carvera-dialect.md`, which cites the file:line every rule came from.
//!
//! Both are pure: give one a [`Toolpath`] and get a `String`. No filesystem, no machine.

pub mod calibration;
pub mod carvera;
pub mod emit;
pub mod grbl;
pub mod model;
pub(crate) mod program;
pub mod spindle;
pub mod zeroing;

pub use carvera::{CarveraPost, MachineStyle, ProbeConfig, ProbeStyle};
pub use emit::ArcMode;
pub use grbl::GrblPost;
pub use model::{Provenance, Role, Toolpath, Zeroing};

use std::fmt;

/// What every post has to provide.
pub trait PostProcessor {
    /// Short name for logs and headers, e.g. `"carvera"`.
    fn name(&self) -> &'static str;

    /// Render the whole program.
    fn render(&self, job: &Toolpath) -> Result<String, PostError>;

    /// Render the pre-run lines a caller sends before the program (probe cycles,
    /// mostly). Empty for a post that has nothing to say.
    fn prerun(&self, _job: &Toolpath) -> Result<Vec<String>, PostError> {
        Ok(Vec::new())
    }
}

/// The line an air-cut program carries as its first comment, and the setup sheet prints at its
/// top -- one function, so the sheet and the SD card cannot say different numbers.
///
/// The wording is the operator's: an air cut cuts nothing, and the only difference from the
/// cutting program beside it is the number after every `Z`.
pub fn air_cut_banner(lift_mm: f64) -> String {
    format!("(AIR CUT — nothing is cut, Z shifted +{} mm)", model::trim_num(lift_mm))
}

// `BadIndex(f64)` keeps this from being `Eq`: floats are only `PartialEq`, and deriving `Eq` on an
// enum holding one is a compile error rather than a stronger guarantee.
#[derive(Debug, Clone, PartialEq)]
pub enum PostError {
    /// `serde_json` could not read the document.
    Json(String),
    /// A schema other than `solidcraft-cam/toolpath/1`.
    UnsupportedSchema(String),
    /// Units other than `mm` (the dialect is metric throughout).
    UnsupportedUnits(String),
    /// `stock.origin` this post does not know how to map.
    UnsupportedOrigin(String),
    /// `stock.size` is not three positive numbers.
    BadStock(String),
    /// An operation names a tool that is not in `tools`.
    UnknownTool { operation: String, tool: String },
    /// A tool id that is not `T<digits>`.
    BadToolId(String),
    /// A segment kind that is not `rapid | feed | arc`.
    UnknownSegment { operation: String, kind: String },
    /// An `arc` segment with no `arc` object.
    ArcWithoutCentre { operation: String },
    /// An arc plane other than `xy`.
    UnsupportedPlane(String),
    /// An arc whose start the program has not commanded: the tool's position is unknown,
    /// so the `I`/`J` offsets cannot be computed and guessing would cut in the wrong place.
    ArcWithoutStart { operation: String },
    /// A work offset other than `G54` asked of the Carvera post. `G54`-`G59` exist in the
    /// firmware, but the post selects only the one every proven file leaves active.
    UnsupportedWorkOffset(String),
    /// No feed rate anywhere for a feed move.
    MissingFeed { operation: String },
    /// The document parsed but describes nothing to cut.
    NoOperations,
    /// An air cut was asked of a post that splices a probe block into the program: the block's
    /// Z words are its own and would not be lifted, so the file would not be the same program
    /// with every Z shifted.
    AirCutWithProbe,
    /// A zeroing routine whose numbers cannot be honest: a feed past the probe's own fast rate, a
    /// travel that is not a bound, a stand-off the bound cannot cover, a tip that does not fit the
    /// bore, an index that is not half a turn. The message carries the numbers.
    BadZeroing(String),
    /// An operation's 4th-axis index is not a finite number of degrees.
    BadIndex(f64),
    /// A `rotary` block that does not name one axis letter, or an operation with an index on a
    /// document that has no rotary block (which would be an `A` word with no idea what machine it
    /// is for).
    BadRotary(String),
    /// A zeroing routine asked of a post whose firmware cannot run one: GRBL's `G38.2` takes
    /// absolute targets and its probe registers are `#5061`, so the block this build writes —
    /// Carvera deltas, `#5021` captures, `M493.2 T0` — would be a different program and is not
    /// written by guesswork.
    ZeroingNeedsCarvera,
    /// `machine.spindle` that is neither `m3` nor `m4`. A program whose spindle word is guessed
    /// is a program cutting the wrong way round, so it is refused rather than defaulted.
    BadSpindle(String),
    /// A Carvera output safety guard tripped: interactive operator pause (`M0`/`M1`/`M25`/`PAUSE`)
    /// or a bare `A`/`B` axis token in a 3-axis program (which makes Carvera Controller classify
    /// the whole file as 4-AXIS).
    ForbiddenGcode(String),
}

impl fmt::Display for PostError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PostError::Json(e) => write!(f, "toolpath.json is not valid JSON: {e}"),
            PostError::UnsupportedSchema(s) => write!(
                f,
                "unsupported schema {s:?}: this crate only understands {:?}",
                model::SCHEMA
            ),
            PostError::UnsupportedUnits(u) => {
                write!(f, "unsupported units {u:?}: the Carvera dialect is metric (mm)")
            }
            PostError::UnsupportedOrigin(o) => write!(
                f,
                "unsupported stock.origin {o:?}: expected \"top_center\" or \"bottom_left\""
            ),
            PostError::BadStock(m) => write!(f, "bad stock.size: {m}"),
            PostError::UnknownTool { operation, tool } => write!(
                f,
                "operation {operation:?} uses tool {tool:?}, which is not declared in tools[]"
            ),
            PostError::BadToolId(t) => {
                write!(f, "tool id {t:?} is not of the form T<digits> (e.g. \"T1\")")
            }
            PostError::UnknownSegment { operation, kind } => write!(
                f,
                "operation {operation:?} has a segment of unknown kind {kind:?}: \
                 expected rapid, feed or arc"
            ),
            PostError::ArcWithoutCentre { operation } => write!(
                f,
                "operation {operation:?} has an arc segment with no arc.center"
            ),
            PostError::UnsupportedPlane(p) => {
                write!(f, "unsupported arc plane {p:?}: only \"xy\" is supported")
            }
            PostError::ArcWithoutStart { operation } => write!(
                f,
                "operation {operation:?} starts with an arc: the tool position is unknown, \
                 so its I/J offsets cannot be computed. Give the operation a leading rapid \
                 to a known point."
            ),
            PostError::MissingFeed { operation } => write!(
                f,
                "operation {operation:?} has a feed move with no rate: set segment.feed or \
                 settings.feed"
            ),
            PostError::UnsupportedWorkOffset(o) => write!(
                f,
                "unsupported work offset {o:?}: the Carvera post emits no work offset by \
                 default, and `G54` when asked -- never G55+ (an unset one machines at \
                 machine coordinates)"
            ),
            PostError::NoOperations => write!(f, "toolpath.json has no operations to cut"),
            PostError::AirCutWithProbe => write!(
                f,
                "an air cut was asked of a program with an in-file probe block: the probe's own Z \
                 words are not the program's and are not lifted, so this would not be the same \
                 program with every Z shifted. Post the air cut with the profile's probe style \
                 `off`, or probe as its own step"
            ),
            PostError::BadZeroing(why) => write!(f, "the zeroing routine is refused: {why}"),
            PostError::BadIndex(a) => write!(f, "a 4th-axis index must be a finite number of degrees, not {a}"),
            PostError::BadRotary(why) => write!(f, "the rotary block is refused: {why}"),
            PostError::ZeroingNeedsCarvera => write!(
                f,
                "a zeroing routine was asked of the GRBL post: this build writes the Carvera's \
                 probing block (`G38.2` with a delta, `#5021` captures, `M493.2 T0`, `G10 L2`), and \
                 GRBL's is a different program — absolute `G38.2` targets and `#5061` results — so \
                 it is refused rather than translated by guesswork. Post with `post: carvera`"
            ),
            PostError::BadSpindle(w) => write!(
                f,
                "machine.spindle {w} is not a rotation this post writes: it is m3 \
                 (clockwise seen from the spindle, the default) or m4 (counter-clockwise)"
            ),
            PostError::ForbiddenGcode(why) => write!(f, "forbidden Carvera G-code refused: {why}"),
        }
    }
}

impl std::error::Error for PostError {}

impl From<serde_json::Error> for PostError {
    fn from(e: serde_json::Error) -> Self {
        PostError::Json(e.to_string())
    }
}

/// Parse a `toolpath.json` document and check it against the contract.
pub fn load(json: &str) -> Result<Toolpath, PostError> {
    let job: Toolpath = serde_json::from_str(json)?;
    validate(&job)?;
    Ok(job)
}

/// Everything the posts rely on, checked once and reported by field name.
///
/// This deliberately does not check toolpath *geometry* — whether a path gouges the part
/// is the simulator's question, and answering it here would be a guess dressed as a gate.
pub fn validate(job: &Toolpath) -> Result<(), PostError> {
    if !job.schema.is_empty() && job.schema != model::SCHEMA {
        Err(PostError::UnsupportedSchema(job.schema.clone()))?;
    }
    if !job.units.is_empty() && job.units != "mm" {
        return Err(PostError::UnsupportedUnits(job.units.clone()));
    }
    if job.stock.size.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(PostError::BadStock(format!("{:?}", job.stock.size)));
    }
    // The spindle's direction is the one field a wrong guess cannot be caught by looking at the
    // file: `M4` where `M3` was meant cuts the mirror image of every pass. So an unknown word is
    // refused by name rather than defaulted.
    if let Some(word) = &job.machine.spindle {
        let word = word.trim().to_ascii_lowercase();
        if !matches!(word.as_str(), "" | "m3" | "m4") {
            return Err(PostError::BadSpindle(word));
        }
    }
    if job.operations.is_empty() {
        return Err(PostError::NoOperations);
    }
    // The 4th axis: one axis letter, and no operation may carry an index the document does not
    // describe. A rotary job's index is the only thing that can write an `A` word, so a document
    // that asks for one without saying which axis is refused rather than guessed at.
    if let Some(rotary) = &job.rotary {
        let axis = rotary.axis.trim();
        if axis.len() != 1 || !axis.chars().next().is_some_and(|c| matches!(c, 'A' | 'B' | 'C')) {
            return Err(PostError::BadRotary(format!("axis {:?} is not one of A, B or C", rotary.axis)));
        }
        if !rotary.safe_y.is_finite() || !rotary.clearance.is_finite() || !rotary.park_z.is_finite() {
            return Err(PostError::BadRotary("safe_y, clearance and park_z must be finite millimetres".to_string()));
        }
    }
    for op in &job.operations {
        if let Some(a) = op.a {
            if !a.is_finite() {
                return Err(PostError::BadIndex(a));
            }
            if job.rotary.is_none() {
                return Err(PostError::BadRotary(format!(
                    "operation {:?} carries an index of {} degrees, but the document has no rotary block: give it one (`rotary`) or drop the index",
                    op.id, a
                )));
            }
        }
        let tool = job
            .tools
            .iter()
            .find(|t| t.id == op.tool)
            .ok_or_else(|| PostError::UnknownTool {
                operation: op.id.clone(),
                tool: op.tool.clone(),
            })?;
        if tool.slot().is_none() {
            return Err(PostError::BadToolId(tool.id.clone()));
        }
        for seg in &op.segments {
            match seg.kind.as_str() {
                "rapid" | "feed" => {}
                "arc" => {
                    let arc = seg.arc.as_ref().ok_or_else(|| PostError::ArcWithoutCentre {
                        operation: op.id.clone(),
                    })?;
                    if let Some(plane) = &arc.plane {
                        if !plane.eq_ignore_ascii_case("xy") {
                            return Err(PostError::UnsupportedPlane(plane.clone()));
                        }
                    }
                }
                other => {
                    return Err(PostError::UnknownSegment {
                        operation: op.id.clone(),
                        kind: other.to_string(),
                    })
                }
            }
        }
    }
    Ok(())
}
