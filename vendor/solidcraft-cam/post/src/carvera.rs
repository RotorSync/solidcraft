//! The Makera Carvera dialect: `M2` at the end, `G4 S<n>` dwells (with `G4 P<n.nn>` for a
//! sub-second one), no work offset unless `G54` is asked for by name, `M6 T<n>` with the tool
//! on the same line, and arcs linearised to chords unless `G2`/`G3` output is switched on.
//!
//! Every rule here cites `docs/carvera-dialect.md`, which in turn cites the machine-proven
//! kstudio source line each one came from; a rule that is about what the *controller* does
//! cites Makera's own firmware by file and line, checked in both `CarveraFirmware` and the
//! Community fork (the line numbers below are the stock/Makera ones, with the community
//! equivalent after a colon where they differ). Section references are to that document.
//!
//! Three of these rules are **policy, not hardware limitations**, and each is written with
//! its firmware evidence so nobody reads the policy as a fact about the machine:
//!
//! - **`M2`, never `M30`.** In `grbl_mode` -- which is how these machines run -- the
//!   firmware routes `M30` straight to `M2` (`GcodeDispatch.cpp:254-266`, community
//!   `:259-271`), and `M2` issues `M5` and `M9`, i.e. spindle and air off. So a bare `M30`
//!   deletes nothing; the reason to keep `M2` is `M30`'s other meaning on a reprap-mode
//!   build, where `M30 <name>` deletes `/sd/<name>` (`SimpleShell.cpp:221-223`, community
//!   `:240-242`, which requires **both** a non-empty argument and `!grbl_mode`). `M30` must
//!   therefore never be followed by a filename-like token.
//! - **No `G54`.** The firmware implements `G54`-`G59` (`Robot.cpp:649-651`, community
//!   `:752-754`) and Makera's own post emits `G54`. Omitting it is policy: the work offset
//!   is set out of band (`G10 L2 P0`), so a program must run in the offset the operator
//!   set rather than select a coordinate system of its own.
//!   [`CarveraPost::with_work_offset`] can emit `G54` once after the mode line; `G55`+ is
//!   refused, because selecting an unset WCS machines at machine coordinates.
//! - **`G4 S<n>` for whole seconds.** Both operands are legal (`Robot.cpp:539-556`,
//!   community `:615-631`); `S` is integer-only seconds, `P` is decimal seconds in
//!   `grbl_mode` and **milliseconds** otherwise. `S` cannot be misread, so it stays the
//!   default; `P` is used only for a dwell under a second, which `S` cannot express at all.
//!
//! **Arcs** are a real `G2`/`G3` on this firmware, not a chord approximation: `I`/`J`/`K`
//! are read as millimetre offsets from the arc start (`Robot.cpp:1163-1168`, community
//! `:1292-1297`), and `Robot::append_arc` (`:1850`, community `:2087`) interpolates the
//! sweep, a helical `Z` (`linear_per_segment`, `:1920`) and a start-equal-end full circle
//! (`:1871-1877`, community `:2123-2129`). The 1.0.3 release fixed the tiny-arc bug that
//! turned an arc shorter than 0.00025 mm into a full circle (`version.txt:43`, `[1.0.3]`) --
//! which matters because the build actually on the machine is not known from here. Chord
//! linearisation therefore stays the **default** ([`ArcMode::Chord`]) until the machine has
//! run one arc-enabled program; [`CarveraPost::with_arcs`] turns it off. What that default
//! costs, measured on this crate's own jobs (§6.1 of `docs/carvera-dialect.md`): chords are
//! 3.7-4.05x the arc form on arc-dense work, ~1.3x on a straight-line pocket clearing whose
//! arcs are short corners.

use crate::emit::{comment, feed, probe_num, ArcMode, CHORD_TOLERANCE_MM, Frame};
use crate::model::{Provenance, Segment, Toolpath};
use crate::program::{program, Style};
use crate::{PostError, PostProcessor};

/// Clearance before a tool change and at the end of the program (`post.py:183,195`).
pub const Z_CHANGE: f64 = 25.0;
/// Where a cut flies between passes unless the operation says otherwise.
pub const DEFAULT_SAFE_Z: f64 = 5.0;
/// Where a cut retreats at the end of an operation unless the operation says otherwise.
pub const DEFAULT_RETRACT_Z: f64 = 10.0;
/// The spin-up / spin-down dwell (§2.5), seconds. Whole: emitted as `G4 S3`.
pub const DWELL_S: f64 = 3.0;
/// `M2` ends the program -- it is the path that issues `M5` + `M9`, spindle and air off
/// (`GcodeDispatch.cpp:254-266`). `M30` reaches the same path while `grbl_mode` is on, but
/// means "delete this file from `/sd`" on a reprap-mode build (§2.8), so it is not emitted.
pub const PROGRAM_END: &str = "M2";

/// Where the wireless-probe sequence lives, if anywhere (§4.3: the post defaults to
/// neither).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ProbeStyle {
    /// A plain 3-axis program, no probing at all.
    #[default]
    None,
    /// The hardware-proven lines for `machine_link.run_file(prerun=…)` (§4.1, §8.2).
    Prerun,
    /// The self-contained block spliced after the mode line (§4.2, §8.3). Note this makes
    /// the controller classify the job as 4-axis, so it is opt-in only.
    InFile,
}

/// What turns a probe sequence on, and how it is spelled.
#[derive(Debug, Clone, PartialEq)]
pub struct ProbeConfig {
    pub style: ProbeStyle,
    /// `I` `J` — probe grid counts. `[5, 5]` is what kstudio sends.
    pub grid: [u32; 2],
    /// `H` — probe clearance height, mm.
    pub clearance: f64,
    /// `O` `F` — the Z-probe's X/Y offset from the spindle.
    pub offset: [f64; 2],
    /// `$H` — home first (`InFile` only).
    pub home: bool,
    /// `$X` — clear any alarm (`InFile` only).
    pub unlock: bool,
    /// `M6 T-1` — drop the probe at the end of the block (`InFile` only).
    pub drop_tool: bool,
    /// Prefix each pre-run line with the firmware's `buffer` verb (§4.1). Only meaningful
    /// for [`ProbeStyle::Prerun`]; the in-file block never carries it.
    pub buffer: bool,
}

impl Default for ProbeConfig {
    fn default() -> Self {
        ProbeConfig {
            style: ProbeStyle::None,
            grid: [5, 5],
            clearance: 2.0,
            offset: [0.0, 0.0],
            home: true,
            unlock: true,
            drop_tool: true,
            buffer: false,
        }
    }
}

/// What the firmware behind this post accepts on `M6`, and the collets it can change to.
///
/// The default is a machine that writes no collet operand at all — stock Carvera firmware
/// ignores `S` (`ATCHandler.cpp`) — so a post built without a machine writes the bare
/// `M6 T<n>` line every machine-proven file contains.
///
/// Community firmware 2.2.0c understands `M6 T<n> S<k>`: the spindle goes to the manual-change
/// position and the operator fits collet `Sk`. It clamps `S` to 1..=5, so an `S6` (the 8 mm
/// collet) is dropped without a word — which is why the table and the ceiling are separate
/// fields, and why [`MachineStyle::collet_for`] refuses an index above the ceiling rather than
/// writing a change the machine would ignore.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MachineStyle {
    /// The machine's collets, `(S index, bore mm)`: `(2, 3.175)` is S2, the 1/8 in collet.
    pub collets: Vec<(u32, f64)>,
    /// The highest `S` index the firmware acts on; `0` means it has no `S` operand.
    pub collet_change_max: u32,
}

impl MachineStyle {
    /// The `S` index for a shank, mm, when this firmware would act on that index.
    ///
    /// A collet grips its own bore and nothing else, and an index above
    /// [`MachineStyle::collet_change_max`] is one the firmware drops, so both are `None`.
    pub fn collet_for(&self, shank_mm: f64) -> Option<u32> {
        if self.collet_change_max == 0 || !shank_mm.is_finite() {
            return None;
        }
        self.collets
            .iter()
            .find(|(index, dia)| *index >= 1 && *index <= self.collet_change_max && (dia - shank_mm).abs() <= 1e-6)
            .map(|(index, _)| *index)
    }
}

/// The Carvera post-processor.
#[derive(Debug, Clone, PartialEq)]
pub struct CarveraPost {
    /// Arcs: [`ArcMode::Chord`] by default — the proven path, not a firmware limit (§6,
    /// and the module docs for the evidence). Switch with [`CarveraPost::with_arcs`].
    pub arc_mode: ArcMode,
    /// The work offset to select, if any. `None` (the default) emits none at all, which is
    /// what every machine-proven Carvera file does; `Some("G54")` emits that one line after
    /// the mode line. Anything but `G54` is refused (§3).
    ///
    /// The document's own `machine.work_offset` is **deliberately not** consulted: see
    /// [`CarveraPost::render`].
    pub work_offset: Option<String>,
    /// The machine's collet table and the `S` indices its firmware acts on. Empty (the
    /// default) writes no collet operand.
    pub machine: MachineStyle,
    /// Community register assignments and arithmetic in zeroing blocks.
    /// A post without a confirmed firmware profile must not emit these.
    pub register_zeroing: bool,
    pub probe: ProbeConfig,
    /// Where every lift to clear the work goes: a tool change, the park before the program
    /// ends, and the program's own first approach. [`Z_CHANGE`] unless the job raises it to
    /// clear a clamp.
    pub clearance_z: f64,
    /// Air cut: every Z word the program writes is this much higher, mm, and the header says
    /// so. `None` (the default) posts the program that cuts.
    pub air_cut: Option<f64>,
    /// Lines the file itself must carry, written in its header after the air-cut banner and before
    /// the provenance. The engine puts a forced post's failures here, so the program says what it
    /// was written over. Empty (the default) writes nothing and changes no byte of any other file.
    pub notes: Vec<String>,
    /// Who wrote the file, which job it is, when, and what it is for ([`Provenance`]). `None` (the
    /// default) writes no identity block at all, which keeps every program rendered without one
    /// byte-identical.
    pub provenance: Option<Provenance>,
}

impl Default for CarveraPost {
    fn default() -> Self {
        CarveraPost {
            arc_mode: ArcMode::Chord,
            work_offset: None,
            machine: MachineStyle::default(),
            register_zeroing: false,
            probe: ProbeConfig::default(),
            clearance_z: Z_CHANGE,
            air_cut: None,
            notes: Vec::new(),
            provenance: None,
        }
    }
}

impl CarveraPost {
    pub fn new() -> Self {
        Self::default()
    }

    /// Enable register-based zeroing on confirmed Community firmware.
    pub fn with_register_zeroing(mut self) -> Self {
        self.register_zeroing = true;
        self
    }

    /// Same post, emitting real `G2`/`G3` blocks instead of chords.
    ///
    /// The firmware interpolates them (`Robot.cpp:1163-1168`, `:1850`) and fixed the
    /// tiny-arc-as-full-circle bug in 1.0.3 (`version.txt:43`), but nothing on this machine
    /// has run an arc yet, so it stays opt-in. It removes a linearising comment and every
    /// chord of every arc: 3.7-4.05x smaller on an arc-dense job, ~1.3x on a pocket whose
    /// arcs are short corners (measured, §6.1 of `docs/carvera-dialect.md`).
    pub fn with_arcs(mut self) -> Self {
        self.arc_mode = ArcMode::G2G3;
        self
    }

    /// Same post, writing the collet change its firmware understands: `M6 T<n> S<k>` when a
    /// tool's shank needs a different collet from the one the previous tool was held by.
    ///
    /// Built from a machine profile, so the table and the ceiling are the machine's own numbers
    /// and not a guess here. A machine with no `S` operand leaves this at its default, which
    /// writes the bare `M6 T<n>` every machine-proofed file contains.
    pub fn with_machine(mut self, machine: MachineStyle) -> Self {
        self.machine = machine;
        self
    }

    /// Same post, selecting `G54` once after the mode line.
    ///
    /// Only `G54` is accepted. `G55`-`G59` exist in the firmware (`Robot.cpp:649-651`) but
    /// an unset one machines at machine coordinates, so a post has no business selecting
    /// one on the operator's behalf.
    pub fn with_work_offset(mut self, offset: impl Into<String>) -> Self {
        self.work_offset = Some(offset.into());
        self
    }

    /// Same post, with the probe sequence switched on.
    pub fn with_probe(mut self, style: ProbeStyle, probe: ProbeConfig) -> Self {
        self.probe = ProbeConfig { style, ..probe };
        self
    }

    /// Same post, clearing the work at `z` mm above the stock top instead of [`Z_CHANGE`].
    ///
    /// This is the clamp case: a vise jaw or a clamp standing 30 mm proud of the blank is hit by
    /// a lift to 25. A value below [`Z_CHANGE`] is raised to it — the park height is the proven
    /// one, and nothing asks for *less* room than the programs that have run already had.
    pub fn with_clearance_z(mut self, z: f64) -> Self {
        if z.is_finite() {
            self.clearance_z = z.max(Z_CHANGE);
        }
        self
    }

    /// Same post, posting the program as an **air cut**: every Z word the program writes is
    /// `lift_mm` higher, and the header says `(AIR CUT — nothing is cut, Z shifted +N mm)`.
    ///
    /// Nothing else changes — the same tool loop, the same modal decisions, the same X/Y words,
    /// the same feeds — because the lift is applied where the Z word is written and not to the
    /// document. A machine can therefore be proved with the file that proves this post, with the
    /// cutter in the air.
    pub fn with_air_cut(mut self, lift_mm: f64) -> Self {
        self.air_cut = lift_mm.is_finite().then_some(lift_mm);
        self
    }

    /// Same post, with `notes` written in the program's header: lines the file itself has to say.
    ///
    /// The engine uses this for a post made over a failed `cam.verify` — the override and its
    /// findings — so the program carries the fact to the machine. Nothing else about the render
    /// changes, and an empty list writes nothing.
    pub fn with_notes(mut self, notes: &[String]) -> Self {
        self.notes = notes.to_vec();
        self
    }

    /// Same post, writing the file's identity block: the app version, the build, the job and its
    /// revision, the export time and the file's role ([`Provenance`]).
    pub fn with_provenance(mut self, provenance: Provenance) -> Self {
        self.provenance = Some(provenance);
        self
    }

    /// The offset line to write, or an error naming the request when it is not `G54`.
    fn work_offset_line(&self) -> Result<Option<&'static str>, PostError> {
        match &self.work_offset {
            None => Ok(None),
            Some(asked) if asked.trim().eq_ignore_ascii_case("G54") => Ok(Some("G54")),
            Some(asked) => Err(PostError::UnsupportedWorkOffset(asked.clone())),
        }
    }

    fn style(&self) -> Style {
        Style {
            arc_mode: self.arc_mode,
            chord_tolerance: CHORD_TOLERANCE_MM,
            default_safe_z: DEFAULT_SAFE_Z,
            default_retract_z: DEFAULT_RETRACT_Z,
            z_change: self.clearance_z,
            dwell_word: "S",
            dwell_s: DWELL_S,
            program_end: PROGRAM_END,
            machine: self.machine.clone(),
        }
    }

    /// The rectangle the job actually cuts, in **work** coordinates: the bounding box over
    /// moves at or below Z0 (§4.2 — the file's overall bbox would include the final park
    /// rapid and trace the whole blank instead of the job).
    ///
    /// `None` when nothing cuts below Z0, in which case the post emits probe-only output
    /// rather than a zero-area trace.
    pub fn cut_box(&self, job: &Toolpath) -> Result<Option<[f64; 4]>, PostError> {
        let frame = Frame::for_stock(&job.stock)?;
        let mut bbox: Option<[f64; 4]> = None;
        for op in &job.operations {
            for seg in &op.segments {
                if !cuts(seg) {
                    continue;
                }
                let (x, y) = frame.xy(seg.to);
                bbox = Some(match bbox {
                    None => [x, y, x, y],
                    Some(b) => [b[0].min(x), b[1].min(y), b[2].max(x), b[3].max(y)],
                });
            }
        }
        Ok(bbox)
    }

    /// The pre-run lines of §4.1 / §8.2: outline trace, warm-up touch, then the probe with
    /// auto-levelling. Each is a separate command — folding the trace into the probe line
    /// is the exact bug that silently disabled levelling for weeks (§4.1).
    pub fn render_prerun(&self, job: &Toolpath) -> Result<Vec<String>, PostError> {
        let Some(b) = self.cut_box(job)? else {
            return Ok(Vec::new());
        };
        let (x0, y0, x1, y1) = (b[0], b[1], b[2], b[3]);
        let (ox, oy) = (probe_num(self.probe.offset[0]), probe_num(self.probe.offset[1]));
        let [gi, gj] = self.probe.grid;
        let h = feed(self.probe.clearance);
        let (x, y) = (probe_num(x0), probe_num(y0));
        let prefix = if self.probe.buffer { "buffer " } else { "" };

        Ok(vec![
            format!("{prefix}M5"),
            format!("{prefix}G4 S{DWELL_S}"),
            format!(
                "{prefix}M495 X{x} Y{y} C{} D{}",
                probe_num(x1),
                probe_num(y1)
            ),
            format!("{prefix}M495 X{x} Y{y} O{ox} F{oy}"),
            format!(
                "{prefix}M495 X{x} Y{y} O{ox} F{oy} A{} B{} I{gi} J{gj} H{h} P1",
                probe_num(x1 - x0),
                probe_num(y1 - y0)
            ),
        ])
    }

    /// The self-contained block of §4.2 / §8.3, spliced after the mode line and before the
    /// first `M6`.
    pub fn render_in_file_preamble(&self, job: &Toolpath) -> Result<Vec<String>, PostError> {
        let Some(b) = self.cut_box(job)? else {
            return Ok(Vec::new());
        };
        let (x0, y0, x1, y1) = (b[0], b[1], b[2], b[3]);
        let [gi, gj] = self.probe.grid;
        let h = feed(self.probe.clearance);
        let (x, y) = (probe_num(x0), probe_num(y0));

        let mut out = vec![comment("kstudio :: wireless-probe auto bed-leveling")];
        if self.probe.home {
            out.push("$H".to_string());
        }
        if self.probe.unlock {
            out.push("$X".to_string());
        }
        out.push(comment(
            "Place the WIRELESS probe (magnet/quick-release) at the spindle by hand now.",
        ));
        // `M493.2 T0` registers the hand-placed probe's tool NUMBER with no ATC movement.
        // `M6 T0` is the wired path and must never be used here (§9 rule 1).
        out.push("M493.2 T0".to_string());
        out.push(format!(
            "M495 X{x} Y{y} C{} D{}",
            probe_num(x1),
            probe_num(y1)
        ));
        out.push(format!(
            "M495 X{x} Y{y} A{} B{} I{gi} J{gj} H{h} P1",
            probe_num(x1 - x0),
            probe_num(y1 - y0)
        ));
        if self.probe.drop_tool {
            out.push("M6 T-1".to_string());
        }
        Ok(out)
    }
}

/// True when a segment is a cutting move at or below the stock top.
fn cuts(seg: &Segment) -> bool {
    matches!(seg.kind.as_str(), "feed" | "arc") && seg.to[2] <= 1e-9
}

impl PostProcessor for CarveraPost {
    fn name(&self) -> &'static str {
        "carvera"
    }

    fn render(&self, job: &Toolpath) -> Result<String, PostError> {
        if job.zeroing.is_some() && !self.register_zeroing {
            return Err(PostError::BadZeroing("register arithmetic in zeroing requires Community firmware".into()));
        }
        let preamble = match self.probe.style {
            ProbeStyle::InFile => self.render_in_file_preamble(job)?,
            ProbeStyle::None | ProbeStyle::Prerun => Vec::new(),
        };
        // No work offset by default: the dialect's files select none and the controller's
        // active offset is set out of band with `G10 L2` (§3). `G54` is available by name
        // because the firmware implements it and Makera's own post emits it -- but the
        // document's `machine.work_offset` is *deliberately* ignored, so a document cannot
        // quietly change which coordinate system a proven program cuts in. Ask for it with
        // `with_work_offset`, and it is refused unless it is `G54`.
        let offset = self.work_offset_line()?;
        program(job, &self.style(), self.name(), &preamble, offset, self.air_cut, &self.notes, self.provenance.as_ref())
    }

    fn prerun(&self, job: &Toolpath) -> Result<Vec<String>, PostError> {
        if self.probe.style == ProbeStyle::Prerun {
            self.render_prerun(job)
        } else {
            Ok(Vec::new())
        }
    }
}