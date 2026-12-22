//! Program assembly shared by both dialects.
//!
//! [`GrblPost`](crate::GrblPost) and [`CarveraPost`](crate::CarveraPost) differ only in
//! literal spellings: the dwell word, the program-end code, whether a work offset is
//! written, and how arcs are spelled. Everything structural -- the header block, the
//! tool loop, plunge rates, retracts -- lives here once, so the two files cannot drift
//! apart in shape while pretending to be different machines.

use crate::carvera::MachineStyle;
use crate::emit::{arc_chords, comment, coord, signed, ArcMode, Emitter, Frame};
use crate::model::{resume_prefix, trim_num, Operation, Provenance, Segment, Settings, Tool, Toolpath};
use crate::PostError;

/// The single mode line, present byte-identically in every machine-proven Carvera file
/// (`docs/carvera-dialect.md` §2.2). Millimetres, absolute, feed-per-minute, XY plane.
pub const MODE_LINE: &str = "G21 G90 G94 G17";

/// The per-dialect spellings. One of these per post, built from its config.
#[derive(Debug, Clone)]
pub(crate) struct Style {
    /// How arcs are written ([`ArcMode::G2G3`] or [`ArcMode::Chord`]).
    pub arc_mode: ArcMode,
    /// Chord deviation limit, used only by [`ArcMode::Chord`].
    pub chord_tolerance: f64,
    /// Where an operation that carries no `settings.safe_z` flies between cuts.
    pub default_safe_z: f64,
    /// Where an operation that carries no `settings.retract_z` retreats to.
    pub default_retract_z: f64,
    /// Tool-change and program-end clearance.
    pub z_change: f64,
    /// The dwell word: `S` on the Carvera, `P` for GRBL. Only the whole-second dwell uses
    /// it — [`dwell`](crate::emit::dwell) spells a sub-second dwell `P`, which is the only
    /// form that can express it.
    pub dwell_word: &'static str,
    /// Seconds for every dwell. Whole seconds are written with the dialect's word; a
    /// fractional one as `G4 P<decimal>`.
    pub dwell_s: f64,
    /// `M2` on the Carvera, `M30` for GRBL.
    pub program_end: &'static str,
    /// The machine behind the post: its collet table and the `S` indices its firmware acts
    /// on. Empty on GRBL and on any post built without a machine profile.
    pub machine: MachineStyle,
}

/// Render a whole program.
///
/// `probe_preamble` is spliced immediately after the mode line (and the work-offset
/// line, when the dialect has one) and before the first tool change, which is where
/// `cam.py:506-539` puts the in-file levelling block. Pass an empty slice for none.
///
/// `air_cut` is the lift, in mm, an air-cut program writes every Z word at: `None` renders the
/// cutting program, `Some(lift)` the same program with the header saying so and `lift` added to
/// every Z word. It is a parameter of this one function rather than a second renderer, because
/// the point of an air cut is that the file proves *this* post: the same emitter, the same modal
/// decisions, the same tool loop, the same X/Y words — one number added to each Z.
///
/// The probe preamble is spliced text this function does not write, so an air cut with a probe
/// block would carry unshifted Z words inside it: the posts refuse that combination rather than
/// produce a file that is not the same program with every Z lifted.
pub(crate) fn program(
    job: &Toolpath,
    style: &Style,
    post_name: &str,
    probe_preamble: &[String],
    work_offset: Option<&str>,
    air_cut: Option<f64>,
    notes: &[String],
    provenance: Option<&Provenance>,
) -> Result<String, PostError> {
    crate::validate(job)?;
    if post_name == "carvera" {
        for tool in &job.tools {
            if tool.slot().is_some_and(|n| n == 0 || n == 9999 || n >= 999990) {
                return Err(PostError::BadToolId(tool.id.clone()));
            }
        }
    }
    if air_cut.is_some() && !probe_preamble.is_empty() {
        return Err(PostError::AirCutWithProbe);
    }
    let frame = Frame::for_stock(&job.stock)?;
    let mut em = Emitter::new(frame, style.default_safe_z);
    // The rotation is the document's, and it is read once: every `M3`/`M4` this program writes —
    // the first one after the tool change and every change after it — is the same word.
    em.set_clockwise(job.machine.spindle_word() == "M3");
    if let Some(lift) = air_cut {
        em.set_z_lift(lift);
    }

    for line in header(job, post_name, air_cut, notes, provenance) {
        em.push(line);
    }
    em.push(MODE_LINE);
    if let Some(offset) = work_offset {
        em.push(offset);
    }
    // The zeroing block goes here — after the mode line, before the probe preamble and before any
    // tool — because it *is* the zero the rest of the file is in: the levelling probe and every
    // cutting move after it are in the frame this block writes with `G10 L2`. It is refused with an
    // air cut for the same reason the levelling block is: its Z words are the routine's own and are
    // not lifted, so the file would stop being "the same program with every Z shifted".
    if let Some(z) = &job.zeroing {
        if air_cut.is_some() {
            return Err(PostError::AirCutWithProbe);
        }
        z.check()?;
        z.check_stock(job.stock.size)?;
        let park = job.rotary.clone().unwrap_or_default();
        let lines = crate::zeroing::render_with_park(z, &frame, &park)?;
        let n = lines.len();
        for line in lines {
            em.push(line);
        }
        // The block moved the machine itself; the emitter knows nothing of where it stopped, and
        // guessing would make the first rapid omit an axis.
        em.push(comment(&format!(
            "probe :: {n} lines, one G10 L2; cutting moves below are in the zero it wrote"
        )));
        em.forget_position();
    }
    if !probe_preamble.is_empty() && job.zeroing.is_none() {
        em.spindle_off(style.dwell_word, style.dwell_s);
    }
    for line in probe_preamble {
        em.push(line.clone());
    }

    // The 4th axis: the program's index starts at the first operation's and turns between later
    // ones. A job with no rotary writes nothing here at all, so every program posted before a
    // rotary existed is byte-identical.
    let mut index: Option<f64> = None;
    if let Some(rotary) = &job.rotary {
        let first = job.operations.iter().find_map(|o| o.a).unwrap_or(0.0);
        index_rotation(&mut em, style, rotary, first)?;
        index = Some(first);
    }

    let mut loaded: Option<&str> = None;
    // Track the spindle speed actually commanded on the machine so returning from an overridden
    // speed back to the tool's nominal RPM on the same tool re-emits `M3 S<nominal>`.
    let mut last_rpm: Option<f64> = None;
    // The collet the spindle holds, once a tool has told us: `(S index)`. `None` is "not
    // known", and an unknown collet never produces an `S` operand — the post does not guess.
    let mut loaded_collet: Option<u32> = None;
    for op in &job.operations {
        let tool = job
            .tools
            .iter()
            .find(|t| t.id == op.tool)
            .ok_or_else(|| PostError::UnknownTool {
                operation: op.id.clone(),
                tool: op.tool.clone(),
            })?;

        if loaded != Some(op.tool.as_str()) {
            // A hand-loaded tool relies on being fitted and zeroed before
            // the run. In-file probing replaces it, and this dialect forbids
            // an operator pause to refit it, even if the probe is dropped.
            if tool.hand_loaded && (job.zeroing.is_some() || !probe_preamble.is_empty()) {
                return Err(PostError::BadToolId(format!(
                    "{} is hand-loaded and cannot follow in-file probing. Probe separately before fitting and zeroing the cutter",
                    tool.id
                )));
            }
            if tool.hand_loaded && loaded.is_some() {
                return Err(PostError::BadToolId(format!(
                    "{} is hand-loaded (emits no M6) and cannot run after {}",
                    tool.id,
                    loaded.unwrap_or("")
                )));
            }
            tool_change(&mut em, style, tool, &mut loaded_collet, job.rotary.is_some())?;
            loaded = Some(op.tool.as_str());
            // Preserve nominal startup placement. An override starts once,
            // immediately after the operation banner, before any motion.
            last_rpm = if crate::spindle::needs_speed(Some(tool.rpm()), op.spindle_rpm(tool)) {
                None
            } else {
                em.spindle_on(tool.rpm(), style.dwell_word, style.dwell_s);
                Some(tool.rpm())
            };
        }
        // The line an operator `goto`s to resume this operation mid-cut: pause, jog Z up, MDI
        // `goto N`, resume. It is written for **every** operation — not only where a tool changes —
        // because the recovery procedure is a lookup on the line number and a file whose second
        // operation has no line to look up is a file that cannot be resumed there. Written after
        // the tool change, so the line is only reached with the right cutter in the spindle and the
        // spindle either running or about to start at the operation's speed.
        em.comment(&format!(
            "{} {}",
            resume_prefix(&op.id, &op.kind, &op.tool),
            tool.describe_at(op.spindle_rpm(tool))
        ));
        // A speed of its own: compare against `last_rpm` (what the spindle is actually turning at),
        // not `tool.rpm()`, so `nominal -> override -> nominal` on the same tool restores nominal RPM.
        let rpm = op.spindle_rpm(tool);
        if crate::spindle::needs_speed(last_rpm, rpm) {
            em.comment(&format!("{} spindle {} rpm", op.id, trim_num(rpm)));
            em.spindle_on(rpm, style.dwell_word, style.dwell_s);
            last_rpm = Some(rpm);
        }

        // The 4th axis turns here, between two setups: the reference post's safe moves, not a bare
        // `A` in the middle of a cut.
        if let (Some(rotary), Some(a)) = (&job.rotary, op.a) {
            if index.is_none_or(|i| (i - a).abs() > 1e-9) {
                index_rotation(&mut em, style, rotary, a)?;
                index = Some(a);
            }
        }

        // Air, vacuum or the external port: the code the machine's own documentation gives,
        // written after the spindle is running and before this operation's first move, and turned
        // off again at the end of the same operation. Never left running into the next one: an
        // operation that asked for nothing must not inherit an air blast from the one before it,
        // and the operator who reads "off" on the sheet has to find it off.
        if let Some(on) = op.coolant.on() {
            em.push(on);
        }
        // **The operator's own blocks.** Written where the operation says, after the spindle is
        // running and before the first move (or after the last one), and never followed by a
        // forgotten position: a block may not carry motion, which is what `cam.toolpath.add`
        // settled before the operation joined the job.
        for line in &op.before {
            let (stops, changes) = classify_spindle_words(line);
            if stops || changes {
                let reason = if stops {
                    "spindle-stop"
                } else {
                    "spindle-state override (M3/M4/S)"
                };
                return Err(PostError::ForbiddenGcode(format!(
                    "operation `{}` has a {reason} (`{line}`) in its `before` block immediately ahead of cutting motion — \
                     set the operation's `rpm` instead of overriding spindle state in raw `before` G-code",
                    op.id
                )));
            }
            em.push(line.clone());
        }
        emit_operation(&mut em, frame, op, style)?;
        for line in &op.after {
            let (_, changes) = classify_spindle_words(line);
            if changes {
                last_rpm = None;
            }
            em.push(line.clone());
        }
        if let Some(off) = op.coolant.off() {
            em.push(off);
        }
    }

    // Stop, dwell, clear, end. `M2` and `M30` share one end-of-program path in the
    // firmware, and that path issues `M5` and `M9` -- spindle and coolant (air) off --
    // before either returns (`GcodeDispatch.cpp:254-266`). The Carvera still ends on `M2`
    // because `M30` has a second meaning on a reprap-mode build: with a filename argument it
    // deletes that file from `/sd` (`SimpleShell.cpp:221-223`), which needs both the argument
    // and `!grbl_mode`. That is why `program_end` is a dialect field and not a constant.
    em.spindle_off(style.dwell_word, style.dwell_s);
    em.rapid_z(style.z_change);
    if post_name == "carvera" {
        // Present the finished part: Carvera Goto Clearance raises Z to top (-3) and parks head
        // back-right (X-75 Y-3), leaving the bed/rotary wide open at the front door without
        // inflating Carvera Controller 3D bounding boxes or adding extra rotary index blocks.
        em.push("M496.1");
    }
    em.push(style.program_end);
    let rendered = em.finish();
    if post_name == "carvera" {
        let is_rotary = job.rotary.is_some()
            || job
                .zeroing
                .as_ref()
                .is_some_and(|z| z.kind.trim().eq_ignore_ascii_case("rotary"));
        validate_carvera_output(&rendered, is_rotary)?;
    }
    Ok(rendered)
}

/// Final Carvera output safety gate:
/// 1. Never emit interactive operator pauses (`M0`, `M00`, `M1`, `M01`, `M25`, `PAUSE`) — only
///    automatic `M112` guards are allowed.
/// 2. On a 3-axis job (`!is_rotary`), never emit any token starting with `A` or `B` (case-sensitive)
///    outside comments or `M118` message payloads, because `Gcode::has_letter` reclassifies the
///    entire file as 4-AXIS (`carvera-dialect.md` §9.2).
pub(crate) fn validate_carvera_output(gcode: &str, is_rotary: bool) -> Result<(), PostError> {
    for (idx, raw) in gcode.lines().enumerate() {
        let mut code = String::with_capacity(raw.len());
        let mut depth = 0usize;
        for ch in raw.chars() {
            match ch {
                '(' => depth += 1,
                ')' => depth = depth.saturating_sub(1),
                ';' if depth == 0 => break,
                _ if depth == 0 => code.push(ch),
                _ => {}
            }
        }
        let trimmed = code.trim();
        let is_m118 = trimmed.eq_ignore_ascii_case("M118")
            || trimmed.get(..5).is_some_and(|p| p.eq_ignore_ascii_case("M118 "));
        if trimmed.is_empty() || is_m118 {
            continue;
        }
        if !is_rotary && trimmed.bytes().any(|b| matches!(b, b'A' | b'a' | b'B' | b'b')) {
            return Err(PostError::ForbiddenGcode(format!(
                "line {} contains rotary axis letter A/B (`{raw}`) in a 3-axis Carvera program: any A/B word \
                 outside comments or M118 makes Carvera Controller classify the entire file as 4-AXIS \
                 (use ProbeStyle::Prerun for bed levelling instead of in-file M495)",
                idx + 1
            )));
        }
        if trimmed.split_whitespace().any(|t| t.eq_ignore_ascii_case("PAUSE")) {
            return Err(PostError::ForbiddenGcode(format!(
                "line {} contains interactive operator pause `PAUSE` (`{raw}`): Carvera programs \
                 must not emit M0/M1/M25/PAUSE (use automatic M112 guards only)",
                idx + 1
            )));
        }
        for (letter, num_str, num_val) in parse_gcode_words(trimmed) {
            if letter == b'M' {
                if let Some(m) = num_val {
                    if (m - 0.0).abs() < 1e-9 || (m - 1.0).abs() < 1e-9 || (m - 25.0).abs() < 1e-9 {
                        return Err(PostError::ForbiddenGcode(format!(
                            "line {} contains interactive operator pause `M{num_str}` (`{raw}`): Carvera programs \
                             must not emit M0/M1/M25/PAUSE (use automatic M112 guards only)",
                            idx + 1
                        )));
                    }
                }
            }
        }
    }
    Ok(())
}

/// Strip `(...)` and `;...` comments and tokenize G-code words `(UPPER_LETTER, raw_num, Option<f64>)`,
/// handling compact blocks (`N10M5`, `N10M0`, `M4S6000`), optional whitespace (`M 5`), and decimals (`M5.0`).
fn parse_gcode_words(raw: &str) -> Vec<(u8, String, Option<f64>)> {
    let mut depth = 0usize;
    let mut code = String::with_capacity(raw.len());
    for ch in raw.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            ';' if depth == 0 => break,
            _ if depth == 0 => code.push(ch),
            _ => {}
        }
    }
    let bytes = code.as_bytes();
    let mut out = Vec::new();
    let mut i = 0usize;
    while i < bytes.len() {
        let b = bytes[i].to_ascii_uppercase();
        if b.is_ascii_alphabetic() {
            i += 1;
            while i < bytes.len() && bytes[i].is_ascii_whitespace() {
                i += 1;
            }
            let start = i;
            while i < bytes.len()
                && (bytes[i].is_ascii_digit() || bytes[i] == b'.' || bytes[i] == b'-' || bytes[i] == b'+')
            {
                i += 1;
            }
            let num_str = code[start..i].to_string();
            let val = if num_str.is_empty() { None } else { num_str.parse::<f64>().ok() };
            out.push((b, num_str, val));
        } else {
            i += 1;
        }
    }
    out
}

/// Returns `(stops_spindle, changes_spindle_state)` for one raw G-code line.
pub(crate) fn classify_spindle_words(raw: &str) -> (bool, bool) {
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("M118")
        || trimmed.get(..5).is_some_and(|p| p.eq_ignore_ascii_case("M118 "))
    {
        return (false, false);
    }
    let mut stops = false;
    let mut changes = false;
    for (letter, _s, val) in parse_gcode_words(raw) {
        if letter == b'M' {
            if let Some(m) = val {
                if (m - 5.0).abs() < 1e-9 {
                    stops = true;
                    changes = true;
                } else if (m - 3.0).abs() < 1e-9 || (m - 4.0).abs() < 1e-9 {
                    changes = true;
                }
            }
        } else if letter == b'S' && val.is_some() {
            changes = true;
            if val.is_some_and(|s| s <= 0.0) {
                stops = true;
            }
        }
    }
    (stops, changes)
}

/// Turn the 4th axis to `a` degrees, with the reference post's safe moves.
///
/// Makera's own post spells the safe rotation `G53 G0 Y<safe> Z-3` in **machine** coordinates
/// (`Carvera.cps:1838-1840`, from `yAxisSafePosition`): the Y move clears the chuck rather than
/// the part, and `G53` is what makes it the machine's own travel rather than the work offset's.
/// The Z retract first is the program's own clearance, so the cutter is out of the work before the
/// part turns. After the rotation the emitter forgets where it is, because the machine-coordinate
/// move told it nothing about the work frame: the next approach names X, Y and Z.
///
/// **The park is two blocks, not one.** `G53 G0 Y… Z…` is a *coordinated* rapid: the tool would
/// descend from the retract plane to the travel top while traversing to `safe_y`, and whether that
/// diagonal clears the bar depends on the work-zero Y offset, which no document states. The
/// firmware's own clearance move does it in two (`ATCHandler::fill_change_scripts`,
/// `ATCHandler.cpp:130-131` then `:134-135`), and so does this: lift to the park height at the XY
/// the retract left, then traverse Y at that height. The Z leg is a rise, because the park is the
/// top of travel and the retract plane is a work-frame height above the stock.
fn index_rotation(em: &mut Emitter, style: &Style, rotary: &crate::model::Rotary, a: f64) -> Result<(), PostError> {
    if !a.is_finite() {
        return Err(PostError::BadIndex(a));
    }
    // Retract above the stock (work frame) only if below clearance (never plunge down from
    // `z_change` right after a tool change), then park in machine coordinates clear of the chuck.
    em.rapid_z_up(rotary.clearance.max(style.default_retract_z));
    em.comment(&format!("4th axis :: index {} to A{}", rotary.axis, trim_num(a)));
    em.push(format!("G53 G0 Z{}", coord(rotary.park_z)));
    em.push(format!("G53 G0 Y{}", coord(rotary.safe_y)));
    em.push(format!("G0 {}{}", rotary.axis, coord(a)));
    em.forget_xy_at_park();
    Ok(())
}

/// The comment block at the head of every file.
///
/// Job provenance, stock, and one line per operation naming its tool -- the same facts
/// `post.py:105-110` prints, because they are what an operator reads before clamping
/// anything. An air-cut program says so on its first line, before the provenance, because a
/// file whose Z words are all lifted must not be mistaken for the one that cuts: see
/// [`crate::air_cut_banner`].
///
/// `notes` are lines the caller needs the file itself to carry — a post written over a failed
/// check says so here, with the findings, because the program travels to the machine without
/// whoever posted it. They are written after the air-cut banner, the identity block and the setup
/// line, and before the provenance: the first thing an operator reads is the most dangerous thing
/// about the file; an empty slice writes nothing and leaves every other program byte-identical.
///
/// `provenance` is the file's identity ([`crate::Provenance`]): the app version, the build, the
/// job and its revision, the export time and the role. `None` writes no block and every program
/// rendered without one stays byte-identical.
fn push_comment_wrapped(out: &mut Vec<String>, text: &str, max_bytes: usize) {
    let single = comment(text);
    if single.len() <= max_bytes {
        out.push(single);
        return;
    }
    let budget = max_bytes.saturating_sub(4).max(16);
    let mut cur = String::new();
    for word in text.split_whitespace() {
        let sep = usize::from(!cur.is_empty());
        if cur.len() + sep + word.len() <= budget {
            if !cur.is_empty() {
                cur.push(' ');
            }
            cur.push_str(word);
        } else {
            if !cur.is_empty() {
                out.push(comment(&cur));
                cur.clear();
            }
            if word.len() <= budget {
                cur.push_str(word);
            } else {
                for ch in word.chars() {
                    if cur.len() + ch.len_utf8() > budget && !cur.is_empty() {
                        out.push(comment(&cur));
                        cur.clear();
                    }
                    cur.push(ch);
                }
            }
        }
    }
    if !cur.is_empty() {
        out.push(comment(&cur));
    }
}

fn header(job: &Toolpath, post_name: &str, air_cut: Option<f64>, notes: &[String], provenance: Option<&Provenance>) -> Vec<String> {
    let stock = &job.stock;
    let schema = if job.schema.is_empty() {
        crate::model::SCHEMA
    } else {
        job.schema.as_str()
    };
    let units = if job.units.is_empty() {
        "mm"
    } else {
        job.units.as_str()
    };
    let mut out = Vec::new();
    if let Some(lift) = air_cut {
        out.push(crate::air_cut_banner(lift));
    }
    // **Who wrote this file, for which job, when, and what it is.** Straight after the air-cut
    // banner and ahead of everything about the part: the same block appears in a preview, so the
    // operator reads on the card what the file will say. One comment per idea, so `grep` finds
    // the version, the build, the job's revision or the role without parsing prose.
    if let Some(provenance) = provenance {
        for line in provenance.lines() {
            out.push(comment(&line));
        }
    }
    // Which setup this file is, on the first page: two-sided work is two programs, and a file an
    // operator picks up after a flip has to say which half of the job it runs. Absent on a
    // one-setup job, so every program posted before a job could hold two is byte-identical.
    if let Some(setup) = &job.setup {
        out.push(comment(setup));
    }
    for note in notes {
        out.push(comment(note));
    }
    out.push(comment(&format!("solidcraft-cam :: post {post_name}")));
    out.push(comment(&format!("schema {schema}, units {units}")));
    let dims = format!(
        "{} x {} x {} mm",
        coord(stock.size[0]),
        coord(stock.size[1]),
        coord(stock.size[2])
    );
    out.push(comment(&if stock.material.is_empty() {
        format!("stock {dims}, origin {}", stock.origin)
    } else {
        format!("stock {dims}, origin {}, {}", stock.origin, stock.material)
    }));
    // A counter-clockwise program says so on its first page, because every direction decision in
    // it is the mirror of the usual one: an operator who reads "climb" on the sheet and then finds
    // `M4` in the file should not have to work out which of the two is wrong. An `M3` program
    // writes nothing extra, so every file posted before a rotation existed is byte-identical.
    if job.machine.spindle_word() == "M4" {
        out.push(comment(
            "spindle M4, counter-clockwise seen from the spindle: every pass is mirrored from an M3 program",
        ));
    }
    // A rotary program declares itself on its first page. Any `A` word anywhere makes the
    // Carvera's preview draw the whole job as 4-AXIS (`Gcode::has_letter`, case-sensitive, so
    // there is no lowercase spelling that avoids it), and the operator deserves to read why the
    // picture came up turned rather than guess at it. Only a document with a rotary block gets
    // this line, so every 3-axis program is byte-identical to what it was.
    if let Some(rotary) = &job.rotary {
        let mut indexes: Vec<f64> = Vec::new();
        for a in job.operations.iter().filter_map(|op| op.a) {
            if !indexes.iter().any(|seen| (seen - a).abs() <= 1e-9) {
                indexes.push(a);
            }
        }
        // Keep every header comment <= 120 bytes so Carvera's 128-byte G-code line buffer never truncates it.
        let listed = indexes.iter().map(|a| format!("{}{}", rotary.axis, trim_num(*a))).collect::<Vec<_>>().join(" ");
        let line1 = format!(
            "4th axis :: {} about X, {} index(es) [{}], safe Y {}; {} words turn part -- 4-AXIS",
            rotary.axis,
            indexes.len(),
            listed,
            coord(rotary.safe_y),
            rotary.axis
        );
        if comment(&line1).len() <= 120 {
            out.push(comment(&line1));
        } else {
            out.push(comment(&format!(
                "4th axis :: {} about X, {} index(es), safe Y {}; {} words turn part -- 4-AXIS",
                rotary.axis,
                indexes.len(),
                coord(rotary.safe_y),
                rotary.axis
            )));
            let mut chunk = String::new();
            for tok in listed.split_whitespace() {
                let candidate = if chunk.is_empty() {
                    format!("4th axis indexes :: [{tok}]")
                } else {
                    format!("4th axis indexes :: [{chunk} {tok}]")
                };
                if comment(&candidate).len() > 120 && !chunk.is_empty() {
                    out.push(comment(&format!("4th axis indexes :: [{chunk}]")));
                    chunk = tok.to_string();
                } else {
                    if !chunk.is_empty() {
                        chunk.push(' ');
                    }
                    chunk.push_str(tok);
                }
            }
            if !chunk.is_empty() {
                out.push(comment(&format!("4th axis indexes :: [{chunk}]")));
            }
        }
        // The program turns the axis but never switches the module on; emit this on its own
        // <= 120-byte comment line so it stays intact inside the controller line buffer.
        if let (Some(check), Some(enable)) = (&rotary.check, &rotary.enable) {
            let macro_line = format!(
                "4th axis :: does not switch the module on -- run {check}, then {enable}, at console first"
            );
            if comment(&macro_line).len() <= 120 {
                out.push(comment(&macro_line));
            } else {
                out.push(comment("4th axis :: does not switch the module on -- run macros at console first"));
                let both = format!("4th axis :: run {check}, then {enable}");
                if comment(&both).len() <= 120 {
                    out.push(comment(&both));
                } else {
                    for (label, name) in [("check", check.as_str()), ("enable", enable.as_str())] {
                        let line = format!("4th axis :: {label} macro: {name}");
                        if comment(&line).len() <= 120 {
                            out.push(comment(&line));
                        } else {
                            let prefix = format!("4th axis :: {label}: ");
                            let budget = 116usize.saturating_sub(prefix.len()).max(8);
                            let mut cur = String::new();
                            for ch in name.chars() {
                                if cur.len() + ch.len_utf8() > budget && !cur.is_empty() {
                                    out.push(comment(&format!("{prefix}{cur}")));
                                    cur.clear();
                                }
                                cur.push(ch);
                            }
                            if !cur.is_empty() {
                                out.push(comment(&format!("{prefix}{cur}")));
                            }
                        }
                    }
                }
            }
        }
    }
    // Where zero is, in the operator's words, whenever the job picked it: a program whose X0 Y0 Z0
    // is a hole's axis or a face has to say so on its own first page, because there is no `G54`
    // in this dialect to read it back from. A job that leaves the zero where it always was prints
    // nothing extra -- the `origin top_center` on the line above is its complete statement, and
    // every program posted before an origin could be picked stays byte-identical.
    if !stock.zero_note.is_empty() {
        out.push(comment(&format!("zero {}, X0 Y0 Z0", stock.zero_note)));
    }
    // The zero as a number the operator types, not only as an offset this post subtracted: the
    // Carvera's zero entry is "X/Y distance from anchor 1 or 2", and Makera's own post prints
    // `X Offset` / `Y Offset` for that box. A 4th-axis rotary program writes none: rotary zero is
    // the chuck end of the centreline (X-only), so there is no X/Y anchor pair (`carvera-dialect.md` §2.3).
    if job.rotary.is_none() {
        for a in &stock.anchors {
            let mut line = format!("anchor {}", a.id);
            if !a.corner.is_empty() {
                // Brackets, not parentheses: a parenthesised comment cannot hold another `(`, and
                // `sanitise_comment` rewrites them before the line reaches the file. Writing the
                // bracket here means this source shows the line the operator reads.
                line.push_str(&format!(" [{}]", a.corner));
            }
            line.push_str(&format!(
                ": X Offset {}  Y Offset {} mm — the number the controller adds to anchor {}",
                signed(a.x),
                signed(a.y),
                a.id
            ));
            out.push(comment(&line));
        }
        if !stock.anchors.is_empty() {
            out.push(comment(
                "type the X/Y Offset above in the controller's zero entry for the anchor you clamped \
                 against; the coordinates below are already in that zero",
            ));
        }
    }
    for op in &job.operations {
        // Each line states the speed **that operation commands**, not the rack entry's nominal
        // one: the manifest is what an operator scans before loading the file, and a 15 000 here
        // over an `M3 S12000` in the body is the one lie a header must not tell.
        let described = job
            .tools
            .iter()
            .find(|t| t.id == op.tool)
            .map_or_else(String::new, |t| t.describe_at(op.spindle_rpm(t)));
        out.push(comment(&format!(
            "{} {} :: tool {}, {}",
            op.id, op.kind, op.tool, described
        )));
    }
    // **The cutter in the operator's hand**, on the first page. A file grepped for `M6` shows what
    // is fetched; what is *not* fetched has to be said somewhere the operator reads before he presses
    // start, and the consequence is the part that matters: with no `M6` there is no setter, no
    // `G43`, and no measured length — his own Z zero is the cutter's length. A document with no
    // hand-loaded tool adds no line and stays byte-identical.
    for t in job.tools.iter().filter(|t| t.hand_loaded) {
        let slot = t.slot().map_or_else(|| t.id.clone(), |n| format!("T{n}"));
        push_comment_wrapped(
            &mut out,
            &format!(
                "hand-loaded {slot}: fitted by hand before the run, no M6 and no tool-length measurement -- the Z zero you set is this cutter's length, so set it with this tool in the spindle"
            ),
            120,
        );
    }
    for t in job.tools.iter().filter(|t| t.manual_change && !t.hand_loaded) {
        let slot = t.slot().map_or_else(|| t.id.clone(), |n| format!("T{n}"));
        push_comment_wrapped(
            &mut out,
            &format!(
                "manual change {slot} ({}): outside the ATC rack -- the program stops at its M6 for you to fit this cutter by hand, not a pocket fetch",
                t.rack()
            ),
            120,
        );
    }
    // Ensure every emitted header comment respects the 120-byte Carvera line budget while keeping
    // any comment already <= 120 bytes byte-identical.
    let mut bounded: Vec<String> = Vec::with_capacity(out.len());
    for line in out {
        if line.len() <= 120 {
            bounded.push(line);
        } else if let Some(inner) = line.strip_prefix("( ").and_then(|s| s.strip_suffix(" )")) {
            push_comment_wrapped(&mut bounded, inner, 120);
        } else {
            bounded.push(line);
        }
    }
    bounded
}

/// Lift, stop and change. The caller starts at the first cut speed. `post.py:130-144`, and note `M6 T<n>` on one line: the
/// firmware's ATC handler rejects a bare `T<n>` (`docs/carvera-dialect.md` §2.4).
///
/// The collet operand (`S<k>`) is written only when the machine's firmware has it, the tool
/// says which shank it sits in, that shank has a collet the firmware acts on, and the tool in the
/// spindle before it was held by a *different* one. That last condition is Makera's own
/// `issueColletChangeOnShankSizeChange`: `S` stops the machine for a manual collet swap, so it is
/// not written for the first tool of a program (the operator fits that collet when they load the
/// rack) nor for a run of tools on one shank.
fn tool_change(em: &mut Emitter, style: &Style, tool: &Tool, loaded_collet: &mut Option<u32>, is_rotary: bool) -> Result<(), PostError> {
    let slot = tool.slot().ok_or_else(|| PostError::BadToolId(tool.id.clone()))?;
    em.rapid_z(style.z_change);
    em.spindle_off(style.dwell_word, style.dwell_s);
    // **A hand-loaded cutter is not changed.** It was fitted and zeroed before the run, so the
    // change block keeps its lift, its stop and its start and loses the fetch: no `M6`, no collet
    // operand, and a comment that says the one thing this file cannot do for the operator. There is
    // no `G43` in this dialect — the `M6` is what drives the fixed setter — so a tool the program
    // never fetches is a tool whose length the machine never learns. The words are here, at the
    // point in the file where an operator would look for the change, and again in the header.
    if tool.hand_loaded {
        let label = tool.rack();
        em.comment(&format!("hand-loaded T{slot} {label}: no change, no length measurement"));
        // The spindle holds this tool's collet: the operator fitted it by hand. Recording it means
        // a later ATC change writes an `S` only when the shank really differs from the one held.
        *loaded_collet = tool.shank.and_then(|shank| style.machine.collet_for(shank));
        return Ok(());
    }
    // The rack's own label, not a diameter and a shape word: this comment is read at the changer,
    // where two entries sharing `Ø3.175 flat` are two different cutters ([`Tool::rack`]). The slot
    // stays first and the arrow keeps its spelling — the operator, the recovery procedure and the
    // tests all find the line as `( tool change -> T<n>`.
    em.comment(&format!("tool change -> T{slot} {}", tool.rack()));
    let wanted = tool.shank.and_then(|shank| style.machine.collet_for(shank));
    // **Outside the rack is a hand change, not a fetch.** The number is one the firmware stops on:
    // the `M6` below is still the word that halts the machine and runs the setter, but no pocket
    // comes out of the changer. Say what to fit and where, at the line the operator is looking at —
    // and write no `S` operand, because the collet swap is his too, at the same stop.
    if tool.manual_change {
        let grip = match (tool.shank, wanted) {
            (Some(shank), Some(index)) => format!(" — {} mm shank in the S{index} collet", trim_num(shank)),
            (Some(shank), None) => format!(" — {} mm shank", trim_num(shank)),
            (None, _) => String::new(),
        };
        em.comment(&format!(
            "manual change: T{slot} is outside the ATC rack, so no pocket fetches {} — this M6 stops the program; fit it by hand{grip}, then start",
            tool.rack()
        ));
        *loaded_collet = wanted;
        em.push(format!("M6 T{slot}"));
        if is_rotary { em.forget_xy_at_park(); } else { em.forget_xy(); }
        return Ok(());
    }
    let operand = match (*loaded_collet, wanted) {
        (Some(held), Some(index)) if held != index => format!(" S{index}"),
        _ => String::new(),
    };
    em.push(format!("M6 T{slot}{operand}"));
    if is_rotary { em.forget_xy_at_park(); } else { em.forget_xy(); }
    // The spindle holds this tool's collet once the change has run; a tool whose shank is
    // unknown leaves the collet unknown, so the next change cannot claim it already matches.
    *loaded_collet = wanted;
    Ok(())
}

/// One operation's segments, then its retract.
fn emit_operation(
    em: &mut Emitter,
    frame: Frame,
    op: &Operation,
    style: &Style,
) -> Result<(), PostError> {
    let settings = &op.settings;
    em.set_safe_z(settings.safe_z.unwrap_or(style.default_safe_z));

    for seg in &op.segments {
        match seg.kind.as_str() {
            "rapid" => em.rapid_to(seg.to),
            "feed" => {
                // Every straight-down (pure `-Z`) move is a plunge and MUST be clamped to the
                // operation's `plunge` rate (`G1 Z-1.000 F200`, `docs/carvera-dialect.md` §5),
                // even when `seg.feed` is populated (all `cam-core` `Segment::Feed` carry a feed).
                // ONLY a move explicitly marked `air_reentry: true` by a planner that has proven
                // the vertical column is already cleared air may keep its faster cutting feed.
                let nominal = resolved_feed(seg, settings, &op.id)?;
                let rate = if !seg.air_reentry {
                    if let Some(p) = settings.plunge.filter(|p| p.is_finite() && *p > 0.0) {
                        if is_plunge(em, frame, seg) {
                            p.min(nominal)
                        } else if let Some(cur) = em.position() {
                            let end_xy = frame.xy(seg.to);
                            let end_z = frame.z(seg.to[2]);
                            let dz = end_z - cur[2];
                            if dz < -1e-6 {
                                let dxy = (end_xy.0 - cur[0]).hypot(end_xy.1 - cur[1]);
                                let d3 = dxy.hypot(dz);
                                (p * d3 / (-dz)).min(nominal)
                            } else {
                                nominal
                            }
                        } else {
                            nominal
                        }
                    } else {
                        nominal
                    }
                } else {
                    nominal
                };
                em.feed_to(seg.to, rate);
            }
            "arc" => emit_arc(em, frame, seg, settings, op, style)?,
            other => {
                return Err(PostError::UnknownSegment {
                    operation: op.id.clone(),
                    kind: other.to_string(),
                })
            }
        }
    }

    em.rapid_z(settings.retract_z.unwrap_or(style.default_retract_z));
    Ok(())
}

fn emit_arc(
    em: &mut Emitter,
    frame: Frame,
    seg: &Segment,
    settings: &Settings,
    op: &Operation,
    style: &Style,
) -> Result<(), PostError> {
    let arc = seg.arc.as_ref().ok_or_else(|| PostError::ArcWithoutCentre {
        operation: op.id.clone(),
    })?;
    let rate = resolved_feed(seg, settings, &op.id)?;
    let start = em.position().ok_or_else(|| PostError::ArcWithoutStart {
        operation: op.id.clone(),
    })?;

    match style.arc_mode {
        ArcMode::G2G3 if em.arc_to(seg.to, arc.center, arc.clockwise, rate) => {}
        // Native preflight failed before emitting anything, so fallback
        // starts at the original position, even for a split helix.
        ArcMode::G2G3 | ArcMode::Chord => {
            let end = frame.xy(seg.to);
            let centre = frame.xy([arc.center[0], arc.center[1], 0.0]);
            if style.arc_mode == ArcMode::G2G3 {
                let r = (start[0] - centre.0).hypot(start[1] - centre.1);
                let span = (end.0 - start[0]).hypot(end.1 - start[1]);
                let cross = (start[0] - centre.0) * (end.1 - centre.1)
                    - (start[1] - centre.1) * (end.0 - centre.0);
                // Never shorten a nearly complete turn just because its endpoints coincide.
                if r <= style.chord_tolerance
                    || ((1e-9..=0.0016).contains(&span) && cross != 0.0 && (cross < 0.0) == arc.clockwise)
                {
                    em.chord_to_work(frame.point(seg.to), rate, settings.plunge, true);
                    return Ok(());
                }
            }
            let chords = arc_chords(
                (start[0], start[1]),
                end,
                centre,
                arc.clockwise,
                style.chord_tolerance,
            );
            em.comment(&format!(
                "arc {} linearised, {} chords",
                if arc.clockwise { "G2" } else { "G3" },
                chords.len()
            ));
            let n = chords.len();
            // The arc's start is a **work-frame** position (`Emitter::position`), so the endpoint
            // height is mapped into the same frame before interpolating: mixing a work-frame start
            // with a stock-frame end put every chord of a helical arc `dz` off its helix.
            let z_end = frame.z(seg.to[2]);
            for (k, (x, y)) in chords.iter().enumerate() {
                // Z rides linearly along the arc, so a helical arc stays a helix.
                let t = (k + 1) as f64 / n as f64;
                let z = start[2] + (z_end - start[2]) * t;
                em.chord_to_work([*x, *y, z], rate, settings.plunge, false);
            }
        }
    }
    Ok(())
}

/// A feed or arc segment's own rate, else the operation's.
///
/// The brief is explicit that a feed move always carries a rate; a document that breaks
/// that is refused rather than cut at whatever speed the machine had last.
fn resolved_feed(seg: &Segment, settings: &Settings, operation: &str) -> Result<f64, PostError> {
    seg.feed
        .or(settings.feed)
        .filter(|f| f.is_finite() && *f > 0.0)
        .ok_or_else(|| PostError::MissingFeed {
            operation: operation.to_string(),
        })
}

/// True when the segment moves in Z alone -- and downwards.
fn is_plunge(em: &Emitter, frame: Frame, seg: &Segment) -> bool {
    let Some(cur) = em.position() else {
        return false;
    };
    let (tx, ty) = frame.xy(seg.to);
    frame.z(seg.to[2]) < cur[2] - 1e-6
        && (tx - cur[0]).abs() <= 1e-6
        && (ty - cur[1]).abs() <= 1e-6
}