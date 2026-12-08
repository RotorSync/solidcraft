//! Generic GRBL / grblHAL post-processor — the fallback for anything that is not the
//! Carvera.
//!
//! Differences from the Carvera dialect, and why each one is a difference of *policy* or of
//! controller, never of some hardware the Carvera lacks:
//!
//! - `G54` **is** emitted. It is a real modal coordinate system on this controller family —
//!   the Carvera firmware implements `G54`-`G59` (`Robot.cpp:649-651`, Makera's
//!   `CarveraFirmware`) and Makera's own post emits `G54` — so a generic GRBL file that
//!   selects none cuts in whatever offset happens to be active. The Carvera post omits it
//!   by policy instead (see [`crate::carvera`]); both are choices, not capabilities.
//! - `G4 P<n>` for dwells. `P` is the seconds word in GRBL, and in the Carvera firmware's
//!   `grbl_mode` too (`Robot.cpp:539-556`); the Carvera post writes `G4 S<n>` because
//!   integer `S` cannot be misread if a build is ever switched to reprap mode. A
//!   **sub-second** dwell is `G4 P<n.nn>` on both posts, because `S` is integer-only.
//! - `M30` ends the program. On the Carvera family `M30` reaches the same end-of-program
//!   path as `M2` (`GcodeDispatch.cpp:254-266`); its *other* meaning — `M30 <name>` deletes
//!   `/sd/<name>` — needs a non-empty argument **and** `!grbl_mode`
//!   (`SimpleShell.cpp:221-223`), so it cannot fire on a grbl-mode build. Whether a generic
//!   grblHAL controller deletes an SD file on `M30` is **UNKNOWN** from the sources this
//!   crate was written against (no grblHAL source in the reference set); a job posted for a
//!   controller with an SD card should still keep `M30` bare.
//! - Arcs are real `G2`/`G3` with `I`/`J`, which the same firmware interpolates
//!   (`Robot.cpp:1163-1168`, `:1850`).

use crate::carvera::MachineStyle;
use crate::emit::{ArcMode, CHORD_TOLERANCE_MM};
use crate::model::{Provenance, Toolpath};
use crate::program::{program, Style};
use crate::{PostError, PostProcessor};

/// The work offset a GRBL post selects when the document does not name one.
pub const DEFAULT_WORK_OFFSET: &str = "G54";

#[derive(Debug, Clone, PartialEq)]
pub struct GrblPost {
    pub arc_mode: ArcMode,
    /// Used when the document's `machine.work_offset` is `x`. `G54` by default.
    pub work_offset: String,
    /// Where every lift to clear the work goes (tool change, park, first approach), mm above
    /// the stock top: 25 unless the job raises it to clear a clamp.
    pub clearance_z: f64,
    /// Air cut: every Z word the program writes is this much higher, mm, and the header says
    /// so. `None` (the default) posts the program that cuts.
    pub air_cut: Option<f64>,
    /// Lines the file itself must carry, written in its header after the air-cut banner and before
    /// the provenance. Empty (the default) writes nothing.
    pub notes: Vec<String>,
    /// Who wrote the file and what it is for ([`Provenance`]); `None` writes no identity block.
    pub provenance: Option<Provenance>,
}

impl Default for GrblPost {
    fn default() -> Self {
        GrblPost {
            arc_mode: ArcMode::G2G3,
            work_offset: DEFAULT_WORK_OFFSET.to_string(),
            clearance_z: 25.0,
            air_cut: None,
            notes: Vec::new(),
            provenance: None,
        }
    }
}

impl GrblPost {
    pub fn new() -> Self {
        Self::default()
    }

    /// Same post, clearing the work at `z` mm above the stock top instead of 25.
    pub fn with_clearance_z(mut self, z: f64) -> Self {
        if z.is_finite() {
            self.clearance_z = z.max(25.0);
        }
        self
    }

    /// Same post, linearising arcs instead of using `G2`/`G3` — for controllers whose arc
    /// support is dodgy.
    pub fn with_chords(mut self) -> Self {
        self.arc_mode = ArcMode::Chord;
        self
    }

    /// Same post, posting the program as an **air cut**: every Z word the program writes is
    /// `lift_mm` higher, and the header says `(AIR CUT — nothing is cut, Z shifted +N mm)`.
    pub fn with_air_cut(mut self, lift_mm: f64) -> Self {
        self.air_cut = lift_mm.is_finite().then_some(lift_mm);
        self
    }

    /// Same post, with `notes` written in the program's header: lines the file itself has to say.
    pub fn with_notes(mut self, notes: &[String]) -> Self {
        self.notes = notes.to_vec();
        self
    }

    /// Same post, writing the file's identity block ([`Provenance`]).
    pub fn with_provenance(mut self, provenance: Provenance) -> Self {
        self.provenance = Some(provenance);
        self
    }

    fn style(&self) -> Style {
        Style {
            arc_mode: self.arc_mode,
            chord_tolerance: CHORD_TOLERANCE_MM,
            default_safe_z: 5.0,
            default_retract_z: 10.0,
            z_change: self.clearance_z,
            dwell_word: "P",
            dwell_s: 3.0,
            program_end: "M30",
            machine: MachineStyle::default(),
        }
    }
}

impl PostProcessor for GrblPost {
    fn name(&self) -> &'static str {
        "grbl"
    }

    fn render(&self, job: &Toolpath) -> Result<String, PostError> {
        // A zeroing routine is the Carvera's program, not GRBL's: the block this build writes
        // probes with deltas and reads the hit from `#5021`, and GRBL's `G38.2` takes an absolute
        // target while its result is `#5061`. Refused here, at the one place a GRBL file begins,
        // rather than translated into a program nobody has run.
        if job.zeroing.is_some() {
            return Err(PostError::ZeroingNeedsCarvera);
        }
        let offset = job
            .machine
            .work_offset
            .clone()
            .filter(|o| !o.trim().is_empty())
            .unwrap_or_else(|| self.work_offset.clone());
        program(job, &self.style(), self.name(), &[], Some(offset.as_str()), self.air_cut, &self.notes, self.provenance.as_ref())
    }
}