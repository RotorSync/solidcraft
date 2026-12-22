//! The program read back off its own text: the check that gates on the file, not the plan.
//!
//! `cam.verify` walks the toolpath IR. The post then renders that IR to G-code, and until this
//! module nothing re-read the text: every decision between the two — which axes a block names,
//! where a rapid was split, what the work zero subtracted, whether an arc came out as `G2` or as
//! a chain of chords, which `M6` loaded which tool, which `M3` set what speed — was unverified, so
//! the check everything else stands on was inspecting the wrong artifact.
//!
//! This module closes that gap in the three steps the analysis calls for
//! (`solidcraft-refs/research/open-source-cam.md` G1):
//!
//! 1. [`read`] parses our own posted text into the same kind of thing the plan is: absolute motion
//!    in the post's work frame, one entry per motion block, with the file line it came from. It is
//!    a reader for the dialect this build writes, not a G-code interpreter: a word or a block it
//!    cannot read is said out loud ([`Readback::unreadable`]) rather than skipped.
//! 2. [`round_trip`] holds the text to the document the post was given — every planned segment
//!    carried by a move at the same place, every move in the file either a planned segment's or one
//!    of the post's own declared scaffolds (a lift to the safe plane, the traverse at it, the
//!    retract, the tool-change park). A mismatch names the file line, the block and the planned
//!    move.
//! 3. [`program_of`] rebuilds a [`Program`] from the text, so the existing verify pass runs on the
//!    file: a gouge, a collision, a rapid through standing material, a cut past the table or a
//!    spindle stopped in a cut is then found in the program that will be sent, not in the plan it
//!    was meant to become.
//!
//! What this does **not** do, said plainly because the difference matters: it does not re-derive
//! the post's decisions. It checks the ones that change what the machine does — where the tool
//! goes, how fast, with which cutter, and whether an arc stayed an arc — and it accepts exactly the
//! scaffolding the post documents itself as adding (`post::program`), no more. A checker that
//! reproduced the post would agree with it by construction, which is the bug this module exists to
//! make impossible.
//!
//! # The frame
//!
//! The document is in the **stock** frame (X/Y centred on the blank, Z = 0 at its top, cutting
//! negative); the file is in the **work** frame (`work = stock − zero`, and every Z lifted by an air
//! cut's millimetres). [`Frame`] is the subtraction, and it is a field of the post rather than a
//! fact about a machine, so every file position is read back through it. A bug in the post's offset
//! subtraction therefore shows up as a move that is not where the plan put it — the class of error
//! that used to reach the machine unremarked.
//!
//! # Arcs
//!
//! The IR carries real arcs and the post writes them two ways, chosen by the machine profile:
//! `G2`/`G3` with `I`/`J` (real interpolation) or a chain of `G1` chords at the profile's tolerance.
//! Both are checked here against the planned arc's own centre, radius and sweep, and **neither is
//! turned into the other**: a `G2` whose centre or direction is wrong is a fault, and a chord chain
//! that leaves the arc by more than the tolerance is a fault too. [`program_of`] chords an arc only
//! because the simulator walks straight runs — that chain is the simulator's rendering of a circle
//! the file has already been proved to carry, and the file's own `G2`/`G3` stays what it is.

use cam_post::emit::{ArcMode, CHORD_TOLERANCE_MM, Frame};
use cam_post::model::{Settings, Toolpath, trim_num};
use cam_post::spindle::SpindleWord;

use crate::cmd::cam_verify::{Program, SpindleAt, VerifyMove};

/// How far, mm, a re-parsed position may sit from the planned one and still be the same position.
///
/// The program writes every coordinate at three decimals (`post::emit::coord`) and an arc's `I`/`J`
/// the same way, so a position read back can be half a micron from the one that was planned; the
/// work zero is subtracted before that rounding, so its own error is in the same half micron. 1.6 µm
/// is that half micron three times over, and two orders of magnitude under the 0.05 mm the machine
/// repeats to: a post error worth failing on is far larger.
pub const POS_TOL_MM: f64 = 0.0016;

/// How far, mm/min a feed rate may differ from the planned one. `post::emit::feed` writes whole
/// rates as integers and the rest to three decimals, so a rate is exact to 1e-3 mm/min.
pub const RATE_TOL_MM_MIN: f64 = 1e-3;

/// Where an operation that names no `safe_z` flies between cuts: the post's own default
/// (`post::carvera::DEFAULT_SAFE_Z`).
pub const DEFAULT_SAFE_Z: f64 = 5.0;

/// Where an operation that names no `retract_z` retreats to: the post's own default
/// (`post::carvera::DEFAULT_RETRACT_Z`).
pub const DEFAULT_RETRACT_Z: f64 = 10.0;

/// What a motion block does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    /// `G0`.
    Rapid,
    /// `G1`.
    Feed,
    /// `G2` (clockwise) or `G3`, with its centre in the work frame's XY.
    Arc { centre: [f64; 2], clockwise: bool },
}

/// One motion block of the file: where it starts and ends, how, at what rate, with which cutter.
#[derive(Clone, Debug)]
pub struct Move {
    /// The line the block is on, 1-based: what a finding names.
    pub line: usize,
    /// Where it starts, or `None` for the first move of the program and the first after a block
    /// that moved the machine in coordinates this reader does not follow: the program does not
    /// record where the tool was before it, exactly as the plan's first move does not.
    pub from: Option<[f64; 3]>,
    /// Where it ends, in the work frame.
    pub to: [f64; 3],
    pub kind: Kind,
    /// The rate the move runs at, mm/min: the `F` on the block, or the one in force. `None` on a
    /// rapid, which never carries one, and on a feed before any rate was set.
    pub feed: Option<f64>,
    /// The ATC slot in the spindle when the move runs: the `T` word of the last `M6`.
    pub slot: i64,
}

/// One `A`/`B`/`C` word: the 4th axis's index.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IndexWord {
    pub line: usize,
    pub letter: char,
    pub value: f64,
    /// True when the word follows the machine-coordinate park the post writes before turning the
    /// part (`G53 G0 Y… Z…`), which is the only place a program may write one.
    pub after_park: bool,
}

/// A line, and what is wrong with it, in the operator's words.
#[derive(Clone, Debug, PartialEq)]
pub struct Said {
    pub line: usize,
    pub what: String,
}

impl Said {
    /// `line 2147: …`, the form every fault uses.
    #[must_use]
    pub fn line_text(&self) -> String {
        format!("line {}: {}", self.line, self.what)
    }
}

/// The program as the file states it.
#[derive(Clone, Debug, Default)]
pub struct Readback {
    /// Every motion block that ends where all three axes are known, in file order.
    pub moves: Vec<Move>,
    /// Lines the file has.
    pub lines: usize,
    /// `G2`/`G3` blocks.
    pub arcs: usize,
    /// The slots the file loaded, in the order it loaded them.
    pub slots: Vec<i64>,
    /// The lines that changed tool, with the slot each loaded.
    pub tool_changes: Vec<Said>,
    // (motion boundary, number of prior spindle words, slot) for each completed M6.
    changes: Vec<(usize, usize, i64)>,
    // An in-file probe invalidates the assumption of a pre-fitted cutter.
    probe_preamble: bool,
    /// Every 4th-axis word.
    pub indexes: Vec<IndexWord>,
    /// The spindle words, at the move index each takes effect before.
    pub spindle: Vec<SpindleAt>,
    /// `G43`, `G49`, `G41`, `G42`: length and cutter compensation, which this machine does not
    /// implement in the program. A `G43 H…` is either ignored — the tool then drives to the wrong
    /// height — or halts; either way the file is not the program that was planned.
    pub forbidden: Vec<Said>,
    /// Blocks that move the machine in coordinates this reader does not follow: `G53` (machine
    /// coordinates), `G38.2` (a probe), `G91` (relative), and the parameter lines of a zeroing
    /// routine. They are counted, never judged — the plan has no move in them either.
    pub machine_blocks: usize,
    /// Lines this build cannot read. A reader that skips what it does not understand cannot say a
    /// file is the program that was planned.
    pub unreadable: Vec<Said>,
}

impl Readback {
    /// The faults the text carries on its own, before any comparison with the plan.
    ///
    /// These are the assertions the card holds the *emitted text* to: no `G43`/`G49`/`G41`/`G42`,
    /// and no 4th-axis word outside the park that precedes an index. The stray-word rule is the
    /// same one the post's own `validate` enforces on the document (an `A` word can only come from
    /// a declared rotary), applied to the bytes — so the two agree by construction, and a post that
    /// started writing one without the park is caught here.
    #[must_use]
    pub fn faults(&self) -> Vec<Said> {
        let mut out = self.forbidden.clone();
        out.extend(self.unreadable.iter().cloned());
        for w in &self.indexes {
            if !w.after_park {
                out.push(Said {
                    line: w.line,
                    what: format!(
                        "`{}{}` is a 4th-axis word outside an index block: the post writes one only after the \
                         machine-coordinate park that clears the chuck, so this one would turn the part mid-cut",
                        w.letter,
                        trim_num(w.value)
                    ),
                });
            }
        }
        out
    }
}

/// The document a file was posted from, and the post's own settings, as the comparison needs them.
#[derive(Clone, Copy, Debug)]
pub struct Posted<'a> {
    pub doc: &'a Toolpath,
    pub frame: Frame,
    pub arcs: ArcMode,
    /// The height a tool change and the end of the program park at, mm above the stock top
    /// (`post::carvera::Z_CHANGE`, raised to the job's own clearance).
    pub z_change: f64,
    /// The air cut's lift, mm. 0 for the program that cuts.
    pub lift: f64,
}

impl Posted<'_> {
    /// A work-frame position as the document states it: the zero added back and the air cut's lift
    /// taken off.
    fn stock(&self, p: [f64; 3]) -> [f64; 3] {
        [p[0] - self.frame.dx, p[1] - self.frame.dy, p[2] - self.frame.dz - self.lift]
    }

    /// A stock-frame height as the file writes it.
    fn work_z(&self, z: f64) -> f64 {
        self.frame.z(z) + self.lift
    }
}

/// What the comparison found: which file move carries each planned segment, which operation each
/// file move belongs to, and every place the two disagree.
#[derive(Clone, Debug, Default)]
pub struct Trip {
    /// One entry per segment of the document, in program order: the index of the file move that
    /// carries it. `None` for a segment that moves nowhere (the emitter writes no block for it).
    pub carried: Vec<Option<usize>>,
    /// The operation each file move belongs to, as an index into [`Toolpath::operations`]. A
    /// scaffold move belongs to the operation it stands in.
    pub op_of: Vec<usize>,
    /// Where the file and the plan disagree, each naming the line and the move.
    pub faults: Vec<String>,
    /// Planned segments, for the reply's own count.
    pub segments: usize,
}

impl Trip {
    /// True when every planned move is in the file and the file moves nothing the plan did not.
    #[must_use]
    pub fn ok(&self) -> bool {
        self.faults.is_empty()
    }
}

// ---------------------------------------------------------------------------------------------
// Reading
// ---------------------------------------------------------------------------------------------

/// Read the file: every motion block, the words that decide what the machine does, and every line
/// this build could not read.
#[must_use]
#[cfg(test)]
pub fn read(text: &str) -> Readback {
    read_for_post(text, "carvera")
}

/// The export can override the machine's default post. Use the actual renderer.
pub fn read_for_post(text: &str, post: &str) -> Readback {
    let grbl = post.eq_ignore_ascii_case("grbl");
    let mut rb = Readback::default();
    let mut pos = Pos::default();
    let mut rate: Option<f64> = None;
    let mut slot = 0_i64;
    let mut needs_cutter = false;
    let mut probe_stopped = false;
    let mut parked = false;
    let mut z_parked = false;
    let mut last_word: Option<usize> = None;
    for (i, raw) in text.lines().enumerate() {
        rb.lines += 1;
        let line = i + 1;
        let code = code_of(raw);
        if code.trim().is_empty() {
            continue;
        }
        let preceding = last_word.take();
        // A controller parameter, a dollar verb or an expression: the lines a zeroing routine and
        // the in-file probe block are made of. They are the machine's own words, not this
        // dialect's, and this reader does not follow the machine through them — a register holds a
        // probe hit the file does not contain — so they are counted as what they are, and the
        // work-frame position is forgotten rather than guessed. The expression is not only at the
        // head of the block: the zero itself is written `G10 L2 P0 X[[#101+#102]/2] Y[…]/2`, and
        // the post writes no arithmetic anywhere but here.
        if code.contains(['[', '#', '$']) {
            // No supported expression needs an M word. Never let arithmetic
            // mask a spindle command, or credit an ambiguous M5 as a stop.
            // Only G10 may occur on an expression line.
            let compact: String = code.chars().filter(|c| !c.is_ascii_whitespace())
                .map(|c| c.to_ascii_uppercase()).collect();
            let rest = compact.strip_prefix("G10L2P").unwrap_or(&compact);
            if compact.contains('M') || rest.contains('G') {
                // Retain the spindle timeline for diagnostics, even on a
                // refused line. Never assume an expression-valued RPM.
                for suffix in compact.split('M').skip(1) {
                    let end = suffix.bytes().take_while(|c| c.is_ascii_digit() || matches!(c, b'.' | b'+' | b'-')).count();
                    let Ok(m) = suffix[..end].parse::<f64>() else { continue };
                    if matches!(m, 3.0 | 4.0 | 5.0) {
                        let word = SpindleWord { op: None, on: m != 5., clockwise: m != 4., rpm: 0., dwell_s: 0. };
                        rb.spindle.push(SpindleAt { at_move: rb.moves.len(), word });
                    }
                }
                rb.forbidden.push(Said { line, what: "machine or motion command mixed with an expression".into() });
                probe_stopped = false;
                needs_cutter = true;
            }
            rb.machine_blocks += 1;
            pos = Pos::default();
            continue;
        }
        let words = match lex(&code) {
            Ok(w) => w,
            Err(why) => {
                // A line with a controller variable, an expression or a dollar verb: the zeroing
                // routine and the in-file probe block are made of these, and this reader does not
                // follow the machine through them. Say where, and forget the position: what the
                // machine's own block did is not a work-frame move.
                rb.unreadable.push(Said { line, what: why });
                rb.machine_blocks += 1;
                pos = Pos::default();
                continue;
            }
        };
        let mut motions: Vec<f64> = Vec::new();
        let mut machine_coords = false;
        let mut touch = false;
        let mut offset_write = false;
        let mut relative = false;
        let mut dwell = false;
        let mut p_word = None;
        let mut clockwise = true;
        let mut change = false;
        let mut tool = None;
        let mut spindle_on = false;
        let mut spindle_off = false;
        let mut end = false;
        let mut i_word: Option<f64> = None;
        let mut j_word: Option<f64> = None;
        let mut index_word: Option<(char, f64)> = None;
        let mut axe = [None, None, None];
        let mut f_word: Option<f64> = None;
        let mut s_word: Option<f64> = None;
        for w in &words {
            match w.letter {
                'G' => {
                    let g = w.num;
                    if near(g, 0.0) || near(g, 1.0) || near(g, 2.0) || near(g, 3.0) {
                        motions.push(g);
                    } else if near(g, 43.0) || near(g, 49.0) || near(g, 41.0) || near(g, 42.0) {
                        rb.forbidden.push(Said {
                            line,
                            what: format!(
                                "`G{}` is not this machine's G-code: length and cutter compensation are firmware-side \
                                 here (`M6`/`M491`), so a program that selects one is ignored at best — the tool \
                                 drives to the wrong height — and a halt at worst",
                                trim_num(g)
                            ),
                        });
                    } else if near(g, 38.2) {
                        touch = true;
                    } else if near(g, 10.0) {
                        offset_write = true;
                    } else if near(g, 53.0) {
                        machine_coords = true;
                    } else if near(g, 91.0) {
                        relative = true;
                    } else if near(g, 4.0) {
                        dwell = true;
                    } else if near(g, 17.0) || near(g, 21.0) || near(g, 54.0) || near(g, 90.0) || near(g, 94.0) {
                        // Modal setup, and the only ones a program of ours writes.
                    } else {
                        rb.unreadable.push(Said { line, what: format!("`G{}` is a code this build does not read", trim_num(g)) });
                    }
                }
                'M' => {
                    if near(w.num, 6.0) {
                        change = true;
                    } else if near(w.num, 3.0) || near(w.num, 4.0) {
                        spindle_on = true;
                        clockwise = near(w.num, 3.0);
                    } else if near(w.num, 5.0) {
                        spindle_off = true;
                    } else if near(w.num, 2.0) || near(w.num, 30.0) {
                        end = true;
                    }
                    // Every other M word is a machine command this check has nothing to say about
                    // (the in-file probe's `M493.2`), or one the post never writes.
                }
                'T' => tool = Some(w.num),
                'X' => axe[0] = Some(w.num),
                'Y' => axe[1] = Some(w.num),
                'Z' => axe[2] = Some(w.num),
                'A' | 'B' | 'C' => index_word = Some((w.letter, w.num)),
                'I' => i_word = Some(w.num),
                'J' => j_word = Some(w.num),
                'F' => f_word = Some(w.num),
                'S' => s_word = Some(w.num),
                'P' => p_word = Some(w.num),
                // `K`, `L`, `R` and the rest are operands of blocks this check does not act
                // on (a dwell, a work-offset write). Ignored on purpose.
                _ => {}
            }
        }
        // Both posts require M6 and T together. A bare T only selects.
        if change && (tool.is_none() || spindle_on || spindle_off) {
            rb.unreadable.push(Said { line, what: "expected a separate M6 T block".into() });
        }
        // A dedicated probe stop precedes the cutter timeline. Consume it only
        // on a probe declaration, after checking the actual dwell.
        let declaration = words.iter().any(|w| w.letter == 'M' && near(w.num, 493.2));
        let reserved = words.iter().any(|w| w.letter == 'T' && (w.num <= 0. || w.num == 9999. || w.num >= 999990.));
        if change && words.iter().filter(|w| w.letter == 'T').count() != 1 {
            rb.unreadable.push(Said { line, what: "a tool change needs exactly one T word".into() });
        }
        let probe_load = !grbl && (declaration || change && reserved);
        if probe_load {
            if probe_stopped && rb.moves.is_empty() && rb.spindle.len() == 1
                && rb.spindle.last().is_some_and(|p| !p.word.on && p.word.dwell_s >= cam_post::carvera::DWELL_S) {
                rb.spindle.pop();
            }
            if !probe_stopped && tool != Some(-1.) {
                rb.forbidden.push(Said { line, what: "probe requires initial M5 and stop dwell".into() });
            }
            needs_cutter = true;
        }
        let preamble = !grbl && rb.spindle.is_empty() && rb.moves.is_empty();
        rb.probe_preamble |= preamble && probe_load;
        if change && let Some(t) = tool && !(preamble && probe_load) {
            if t > 0.0 && t.fract() == 0.0 && !spindle_on && !probe_load && words.iter().filter(|w| w.letter == 'T').count() == 1 {
                needs_cutter = false;
            }
            let n = slot_number(t);
            if !rb.slots.contains(&n) {
                rb.slots.push(n);
            }
            slot = n;
            rb.changes.push((rb.moves.len(), rb.spindle.len(), slot));
            rb.tool_changes.push(Said { line, what: format!("`M6 T{}` loads the slot", trim_num(t)) });
        }
        // Record the event before handling motion, including a stop on the same
        // line as a move. A bare speed word changes a running spindle in place.
        // G4 and M-code parameters (probe settings, etc.) are not speeds.
        // A dwell on the tool-change block cannot settle a preceding spindle stop.
        if dwell && !change && let Some(prev) = preceding.and_then(|k| rb.spindle.get_mut(k)) {
            prev.word.dwell_s = match (s_word, p_word) {
                (Some(s), None) if !grbl && words.iter().all(|w| w.letter != 'S' || w.integer) => s,
                (None, Some(p)) if grbl => p,
                (None, Some(p)) => p / 1000.0,
                _ => 0.0,
            };
            probe_stopped |= !prev.word.on && prev.word.dwell_s >= cam_post::carvera::DWELL_S;
        }
        if !dwell && s_word.is_some() && !words.iter().any(|w| w.letter == 'M')
            && let Some(prev) = rb.spindle.last().filter(|p| p.word.on)
        {
            spindle_on = true;
            clockwise = prev.word.clockwise;
        }
        if spindle_on || spindle_off { probe_stopped = false; }
        // A touch ends at an unknown contact position with a probe fitted,
        // even if no tool declaration preceded it. Neither interlock carries over.
        if touch {
            parked = false;
            z_parked = false;
            needs_cutter = true;
        }
        let probing = touch || (!grbl && words.iter().any(|w| w.letter == 'M' && (495.0..496.0).contains(&w.num)));
        if probing && (!probe_stopped || dwell) {
            rb.forbidden.push(Said { line, what: "probing requires a preceding M5 and stop dwell".into() });
        }
        if spindle_on && spindle_off {
            rb.forbidden.push(Said { line, what: "conflicting spindle words".into() });
        }
        if spindle_on && needs_cutter {
            rb.forbidden.push(Said { line, what: "spindle start after probing requires a cutter load (M6 T…)".into() });
        }
        if spindle_on || spindle_off {
            let word = SpindleWord {
                op: None,
                on: spindle_on && !spindle_off,
                clockwise,
                rpm: s_word.unwrap_or(0.0),
                dwell_s: 0.0,
            };
            rb.spindle.push(SpindleAt { at_move: rb.moves.len(), word });
            last_word = Some(rb.spindle.len() - 1);
        }
        if end {
            // `M2`/`M30`: the program ends here.
            continue;
        }
        // On standalone M495 probe blocks A/B/C describe the probing rectangle.
        let probe_box = !grbl && probe_stopped && motions.is_empty() && words.first().is_some_and(|w| w.letter == 'M' && near(w.num, 495.0));
        if let Some((letter, value)) = index_word && !probe_box {
            rb.indexes.push(IndexWord { line, letter, value, after_park: parked });
        }
        if machine_coords || relative || touch || offset_write {
            // The machine moved in its own coordinates (a park, a probe, a relative nudge): the
            // work-frame position is not known after it, and the post says so by forgetting it
            // (`Emitter::forget_position`).
            rb.machine_blocks += 1;
            pos = Pos::default();
            let g53_rapid = machine_coords && !relative && !touch && !offset_write
                && motions.as_slice() == [0.];
            if g53_rapid {
                if let Some(z) = axe[2] {
                    z_parked = z >= -10.0;
                }
                parked = z_parked && axe[1].is_some();
            } else {
                z_parked = false;
                parked = false;
            }
            continue;
        }
        z_parked = false;
        parked = false;
        let motion = motions.last().copied();
        if let Some(f) = f_word {
            if motion == Some(0.0) {
                rb.unreadable.push(Said { line, what: "a `G0` block carries an `F` word: a rapid never carries a feed rate".to_string() });
            } else {
                rate = Some(f);
            }
        }
        let Some(motion) = motion else { continue };
        if axe.iter().all(Option::is_none) {
            // A motion code with **no axis word**. `G1 F800` is the dialect's own way of writing a
            // speed change with the tool standing still, and it moves nothing: reading it as a move
            // to the position it already holds gives the simulator a blot — a zero-length cut at
            // the depth the tool happens to be at — which the check rightly calls a gouge the plan
            // has no move for. The rate is set above, which is the whole content of the block.
            //
            if near(motion, 0.0) || near(motion, 1.0) {
                continue;
            }
        }
        if (near(motion, 2.0) || near(motion, 3.0)) && axe[0].is_none() && axe[1].is_none() {
            rb.unreadable.push(Said { line, what: "a native arc needs an explicit X or Y endpoint".into() });
        }
        let before = pos.all();
        let after = pos.applied(axe);
        let Some(to) = after.all() else {
            // The block named only some axes and the rest were never commanded: the head of the
            // program is exactly this (`G0 Z25` before the first tool change, and the first rapid
            // after a machine-coordinate block), and it is the position the next block completes.
            // It is not a move — there is no place to hold it to — but it is not a fault either:
            // the emitter writes it on purpose so the first real move can omit the axes it knows.
            pos = after;
            continue;
        };
        let kind = match motion {
            g if near(g, 0.0) => Kind::Rapid,
            g if near(g, 1.0) => Kind::Feed,
            _ => {
                let (Some(start), Some(iw), Some(jw)) = (before, i_word, j_word) else {
                    rb.unreadable.push(Said { line, what: "an arc with no `I`/`J` (or with no known start): its centre cannot be read".to_string() });
                    pos = after;
                    continue;
                };
                rb.arcs += 1;
                Kind::Arc { centre: [start[0] + iw, start[1] + jw], clockwise: near(motion, 2.0) }
            }
        };
        let feed = if matches!(kind, Kind::Rapid) { None } else { rate };
        if !matches!(kind, Kind::Rapid) && feed.is_none() {
            rb.unreadable.push(Said { line, what: "cut before any modal feed was established".to_string() });
        }
        rb.moves.push(Move { line, from: before, to, kind, feed, slot });
        pos = Pos::from(to);
    }
    rb
}

/// Three axes, each known only once the program has commanded it — the post's own modal model
/// (`post::emit::Pos`), because a program that has said `Z25` but not X or Y has said where the
/// tool is in one axis and nowhere in the other two.
#[derive(Clone, Copy, Debug, Default)]
struct Pos {
    x: Option<f64>,
    y: Option<f64>,
    z: Option<f64>,
}

impl Pos {
    fn from(p: [f64; 3]) -> Self {
        Pos { x: Some(p[0]), y: Some(p[1]), z: Some(p[2]) }
    }

    fn all(self) -> Option<[f64; 3]> {
        Some([self.x?, self.y?, self.z?])
    }

    fn applied(self, axe: [Option<f64>; 3]) -> Self {
        Pos { x: axe[0].or(self.x), y: axe[1].or(self.y), z: axe[2].or(self.z) }
    }
}

/// A block's code: both comment styles removed. `( … )` is the dialect's own and `;` the other
/// spelling the card names; a `;` inside a parenthesised comment is comment text, not a second
/// comment.
fn code_of(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut in_paren = false;
    for c in line.chars() {
        match c {
            '(' if !in_paren => in_paren = true,
            ')' if in_paren => in_paren = false,
            ';' if !in_paren => break,
            c if !in_paren => out.push(c),
            _ => {}
        }
    }
    out
}

/// One word: a letter and the number after it.
struct Tok {
    letter: char,
    num: f64,
    integer: bool,
}

/// Split a block into words, refusing what this reader cannot honestly read.
fn lex(code: &str) -> Result<Vec<Tok>, String> {
    let bytes = code.as_bytes();
    let mut i = 0;
    let mut out = Vec::new();
    while i < bytes.len() {
        let c = bytes[i] as char;
        if c.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if c == '#' || c == '[' || c == '$' {
            return Err(format!("this line is not G-code this build reads: `{code_trim}`", code_trim = code.trim()));
        }
        if !c.is_ascii_alphabetic() {
            return Err(format!("`{c}` begins neither a word nor a comment in `{}`", code.trim()));
        }
        let letter = c.to_ascii_uppercase();
        i += 1;
        let start = i;
        if i < bytes.len() && (bytes[i] == b'-' || bytes[i] == b'+') {
            i += 1;
        }
        let mut digits = false;
        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
            digits = true;
            i += 1;
        }
        if !digits {
            return Err(format!("`{letter}` carries no number in `{}`", code.trim()));
        }
        let text = &code[start..i];
        let Ok(num) = text.parse::<f64>() else {
            return Err(format!("`{text}` is not a number in `{}`", code.trim()));
        };
        if !num.is_finite() {
            return Err(format!("`{text}` is not a finite number in `{}`", code.trim()));
        }
        out.push(Tok { letter, num, integer: !text.contains('.') });
    }
    Ok(out)
}

fn slot_number(t: f64) -> i64 {
    #[allow(clippy::cast_possible_truncation)]
    let n = t.round() as i64;
    n
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9
}

/// The same position within [`POS_TOL_MM`]: what the file's three decimals leave.
fn near1(a: f64, b: f64) -> bool {
    (a - b).abs() <= POS_TOL_MM
}

fn near2(a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
    (a[0] - b[0]).abs() <= tol && (a[1] - b[1]).abs() <= tol
}

fn near3(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    (a[0] - b[0]).abs() <= tol && (a[1] - b[1]).abs() <= tol && (a[2] - b[2]).abs() <= tol
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}
// ---------------------------------------------------------------------------------------------
// The round trip
// ---------------------------------------------------------------------------------------------

/// Hold the file to the document it was posted from.
///
/// The walk is in program order, and it knows exactly three things the post may add by itself:
///
/// * **a split rapid** — when a rapid has to move in X or Y below the safe plane, the emitter lifts
///   first, traverses at the plane, and descends (`Emitter::rapid_to`). At most two blocks are
///   therefore allowed between a planned rapid's start and its end, each of a shape that cannot
///   cut: a lift straight up to at or above the safe plane, or a straight run in X/Y at it;
/// * **the retract** at the end of every operation, to the operation's own `retract_z`;
/// * **the park** before a tool change and at the end of the program, to the clearance height.
///
/// Everything else must be a planned segment, at its planned place, at its planned rate, under its
/// planned tool. A file move that is none of those, or a planned move the file does not have, is a
/// fault with the line and the move in it.
#[must_use]
pub fn round_trip(post: &Posted, rb: &Readback) -> Trip {
    let mut trip = Trip::default();
    let mut starts = Vec::new();
    for m in &rb.moves {
        if !matches!(m.kind, Kind::Rapid) && m.feed.is_none() {
            trip.faults.push(format!("line {} has no modal feed", m.line));
        }
    }
    let mut op_of = vec![0usize; rb.moves.len()];
    let mut at = 0usize;
    let mut course: Option<[f64; 3]> = None;
    let mut loaded: Option<&str> = None;
    // The 4th-axis index the previous operation ran at. A turn between two operations is a park
    // in machine coordinates the check cannot follow — and a fresh start for the operation after
    // it: the emitter has forgotten where the tool is, so the first rapid of that operation is
    // written as a lift, a traverse and a descent.
    let mut index: Option<f64> = None;
    for (oi, op) in post.doc.operations.iter().enumerate() {
        let settings = &op.settings;
        let safe = settings.safe_z.filter(|z| z.is_finite()).unwrap_or(DEFAULT_SAFE_Z);
        let retract = settings.retract_z.filter(|z| z.is_finite()).unwrap_or(DEFAULT_RETRACT_Z);
        let slot = slot_of(&op.tool);
        // **A hand-fitted cutter is not observable in the text.** Its change block carries no `M6`
        // (the post removes the fetch), so the file's `T` word never names it and the check would
        // read the spindle as `T0` and charge every move with the wrong cutter. The cutter is in
        // the spindle because the operator fitted it before the run, and the document says so —
        // `tool.hand_loaded` is the only statement about it the check can have, so it asks for no
        // load it cannot see and says nothing it cannot prove.
        let slot = match post.doc.tools.iter().find(|t| t.id == op.tool) {
            Some(t) if t.hand_loaded => {
                if oi == 0 && rb.probe_preamble {
                    trip.faults.push("in-file probing displaced the hand-loaded first cutter".into());
                }
                None
            }
            _ => slot,
        };
        // A tool change lifts to the clearance before it changes anything, and says so with `M6`.
        if loaded != Some(op.tool.as_str()) {
            boundary(post, rb, &mut at, &mut op_of, oi, post.z_change, "tool-change park", &mut trip);
            course = parked_at(post, rb, at);
            loaded = Some(op.tool.as_str());
        }
        starts.push(at);
        // A turn of the 4th axis: the program parks the machine clear of the chuck, writes the
        // `A` word, and then the next operation's approach is in a frame whose position the
        // emitter could not know. The check holds the turn to what it must be — the park and a
        // single index word after it, between the two operations — and rejoins the plan at the
        // first planned point (see the `rapid if fresh` arm below).
        let mut fresh = false;
        if let (Some(rotary), Some(a)) = (&post.doc.rotary, op.a)
            && index.is_some_and(|i| (i - a).abs() > 1e-9)
        {
            let axis = rotary.axis.trim().chars().next();
            let last = if at == 0 { 0 } else { rb.moves[at - 1].line };
            let next = rb.moves.get(at).map_or(usize::MAX, |m| m.line);
            let turned =
                rb.indexes.iter().find(|w| Some(w.letter) == axis && (w.value - a).abs() <= 1e-9 && w.after_park && w.line > last && w.line < next);
            if turned.is_none() {
                trip.faults.push(format!(
                    "the plan turns the 4th axis to {}{} before `{}`, and the file has no parked index word there: the turn is `G53 G0 Y<safe> Z-3`, then `G0 {}{}`",
                    rotary.axis,
                    trim_num(a),
                    op.id,
                    rotary.axis,
                    trim_num(a)
                ));
            }
            course = None;
            fresh = true;
        }
        if let Some(a) = op.a {
            index = Some(a);
        }
        for (si, seg) in op.segments.iter().enumerate() {
            trip.segments += 1;
            let target = seg.to;
            // The move after this one, in the plan's own order: what the endpoint pairing below
            // compares against when the file is one block ahead of the plan.
            let next = op.segments.get(si + 1).map(|s| s.to);
            // A move that changes no axis by more than the emitter's own tolerance writes **no
            // block**: the post omits an unchanged axis word, and a move with nothing to say is
            // nothing. The readback must not look for one — exact equality saw a planned move with
            // no block and refused a correct program (the E13g contour closes each level with two
            // knots a rounding apart). It is the emitter's rule, not a tolerance of the check's
            // own, so this uses the emitter's own number — **in the emitter's own frame**: the post
            // compares work-frame words, and a step of one micron in the stock frame is not the
            // same number once the work zero is added to it (1.0000000010 µm became 0.9999999975 µm
            // and the emitter wrote no block where the check demanded one — t_2437b5b6).
            let stale = course.is_some_and(|p| {
                near3(post.frame.point(p), post.frame.point(target), cam_post::emit::AXIS_EPS)
            });
            // Only the operation's **first** move starts from the position the turn forgot; after
            // that the plan and the file are back on the same rails.
            let first = std::mem::take(&mut fresh);
            match seg.kind.as_str() {
                "rapid" if first => {
                    // The operation after an index turn: the post parked in machine coordinates and
                    // turned the part, so it does not know where the tool is and writes the first
                    // rapid as a lift, a traverse and a descent rather than one block. The check
                    // rejoins the plan at the planned point, and holds the blocks in between to the
                    // one thing they must not do — reach below the level this move cuts at.
                    let floor = safe.min(target[2]) - POS_TOL_MM;
                    let mut hit = None;
                    let mut dove = false;
                    for _ in 0..3 {
                        let Some(m) = rb.moves.get(at) else { break };
                        if !matches!(m.kind, Kind::Rapid) {
                            break;
                        }
                        let here = post.stock(m.to);
                        if near3(here, target, POS_TOL_MM) {
                            tool_held(m, slot.as_ref(), &op.id, &mut trip);
                            op_of[at] = oi;
                            hit = Some(at);
                            at += 1;
                            break;
                        }
                        if here[2] < floor {
                            trip.faults.push(format!(
                                "line {}: straight after the 4th axis turned, this rapid reaches Z{:.3} mm — below the \
                                 Z{:.3} mm the plan's next move cuts at: the approach between two indexes may lift, \
                                 traverse and descend, never dive",
                                m.line, here[2], target[2]
                            ));
                            dove = true;
                            break;
                        }
                        op_of[at] = oi;
                        at += 1;
                    }
                    if hit.is_none() && !dove {
                        trip.faults.push(missing(&rb.moves, at, trip.segments, target, &op.id));
                    }
                    trip.carried.push(hit);
                }
                "rapid" if stale => trip.carried.push(None),
                "rapid" => {
                    let mut hit = None;
                    let mut extras = 0usize;
                    while let Some(m) = rb.moves.get(at) {
                        if !matches!(m.kind, Kind::Rapid) {
                            break;
                        }
                        let here = post.stock(m.to);
                        let before = m.from.map(|p| post.stock(p));
                        op_of[at] = oi;
                        at += 1;
                        if near3(here, target, POS_TOL_MM) {
                            hit = Some(at - 1);
                            tool_held(m, slot.as_ref(), &op.id, &mut trip);
                            break;
                        }
                        extras += 1;
                        let ok = match before {
                            Some(b) => split_ok(b, here, target, safe),
                            // A block with no known start is the first of the program, and the
                            // emitter split it because it did not know where the tool was either.
                            None => here[2] >= safe - POS_TOL_MM,
                        };
                        if !ok || extras > 2 {
                            trip.faults.push(format!(
                                "line {}: this rapid to X{:.3} Y{:.3} Z{:.3} is not a move of the plan and not one of \
                                 the post's own lifts: it stands between planned move {} (X{:.3} Y{:.3} Z{:.3}) and \
                                 its start, at {:.3} mm below the safe plane or off the way there",
                                m.line,
                                here[0],
                                here[1],
                                here[2],
                                trip.segments,
                                target[0],
                                target[1],
                                target[2],
                                safe - here[2]
                            ));
                            break;
                        }
                    }
                    if hit.is_none() {
                        trip.faults.push(missing(&rb.moves, at, trip.segments, target, &op.id));
                    }
                    trip.carried.push(hit);
                }
                "feed" if stale => trip.carried.push(None),
                "feed" => {
                    let mut want = expected_rate(seg, settings);
                    if !seg.air_reentry
                        && let Some(start) = course
                        && let Some(p) = settings.plunge.filter(|p| p.is_finite() && *p > 0.0)
                    {
                        let a = post.frame.point(start);
                        let b = post.frame.point(target);
                        if let Some(limit) = descent_limit(a, b, p) {
                            want = Some(want.map_or(limit, |n| n.min(limit)));
                        }
                    }
                    // Pair by endpoint before comparing: the cursor may be a block ahead of the
                    // plan (see [`pair_by_endpoint`]). `true` means this move wrote no block at
                    // all, which is a fault and is already said.
                    if pair_by_endpoint(post, rb, &mut at, &mut op_of, oi, target, next, trip.segments, &op.id, &mut trip) {
                        trip.carried.push(None);
                        course = Some(target);
                        continue;
                    }
                    let Some(m) = rb.moves.get(at) else {
                        trip.faults.push(missing(&rb.moves, at, trip.segments, target, &op.id));
                        trip.carried.push(None);
                        course = Some(target);
                        continue;
                    };
                    let here = post.stock(m.to);
                    let mut bad = Vec::new();
                    if !matches!(m.kind, Kind::Feed) {
                        bad.push(format!("the plan's move {n} is a `G1`", n = trip.segments));
                    } else if !near3(here, target, POS_TOL_MM) {
                        bad.push(format!("the plan's move {} ends at X{:.3} Y{:.3} Z{:.3}", trip.segments, target[0], target[1], target[2]));
                    } else if let (Some(want), Some(got)) = (want, m.feed)
                        && (want - got).abs() > RATE_TOL_MM_MIN
                    {
                        bad.push(format!("the plan's move {} runs at F{} mm/min", trip.segments, trim_num(want)));
                    }
                    if bad.is_empty() {
                        tool_held(m, slot.as_ref(), &op.id, &mut trip);
                        op_of[at] = oi;
                        trip.carried.push(Some(at));
                        at += 1;
                    } else {
                        trip.faults.push(format!("line {}: {} — {}", m.line, describe(m, post), bad.join(", ")));
                        trip.carried.push(None);
                    }
                }
                "arc" => {
                    let Some(arc) = seg.arc.as_ref() else {
                        trip.faults.push(format!("the plan's move {} is an arc with no centre", trip.segments));
                        trip.carried.push(None);
                        course = Some(target);
                        continue;
                    };
                    let start = course.unwrap_or([0.0; 3]);
                    let rate = expected_rate(seg, settings);
                    let first = at;
                    let result = if post.arcs == ArcMode::G2G3 && rb.moves.get(at).is_some_and(|m| matches!(m.kind, Kind::Arc { .. })) {
                        // A turn occupies two blocks. Pair against the antipode first:
                        // endpoint lookahead would skip that block as an extra move.
                        native_arc(post, rb, at, start, target, arc.center, arc.clockwise, rate).map(|last| {
                            op_of[at..=last].fill(oi);
                            at = last + 1;
                            Some(last)
                        })
                    } else {
                        // A native post may linearise a turn that fails at file precision.
                        chord_chain(post, rb, &mut at, &mut op_of, oi, start, target, arc.center, arc.clockwise, rate)
                    };
                    match result {
                        Ok(last) => {
                            for m in &rb.moves[first..at] {
                                tool_held(m, slot.as_ref(), &op.id, &mut trip);
                            }
                            trip.carried.push(last);
                        }
                        Err(why) => {
                            let line = rb.moves.get(first).map_or(0, |m| m.line);
                            let detail = if post.arcs == ArcMode::G2G3 && rb.moves.get(first).is_some_and(|m| matches!(m.kind, Kind::Feed)) {
                                "an arc that came out as a straight move: "
                            } else {
                                ""
                            };
                            trip.faults.push(format!("line {line}: the plan's move {}: {detail}{why}", trip.segments));
                            trip.carried.push(None);
                        }
                    }
                }
                other => trip.faults.push(format!("the plan has a segment of kind `{other}`, which no post writes")),
            }
            course = Some(target);
        }
        // Every operation retreats before the next one is loaded.
        boundary(post, rb, &mut at, &mut op_of, oi, retract, "retract", &mut trip);
        course = parked_at(post, rb, at);
    }
    // Compare the generated timeline independently of the material sweep (also on
    // rotary jobs). A dwell or speed change moved into the cut is a different program.
    let expected = cam_post::spindle::planned_words(
        post.doc.operations.iter().map(|o| (o.tool.as_str(), o.settings.rpm,
            o.after.iter().any(|line| cam_post::spindle::invalidates_speed(line)))),
        post.doc.tools.iter().map(|t| (t.id.as_str(), t.rpm())),
        cam_post::carvera::DWELL_S,
        post.doc.machine.spindle_word() == "M3",
    );
    if expected.len() != rb.spindle.len() {
        trip.faults.push(format!("spindle timeline has {} words, expected {}", rb.spindle.len(), expected.len()));
    }
    // A tool change sits between the stop and restart, often with no
    // intervening motion. Compare spindle order as well as move number.
    let mut changes = Vec::new();
    for (i, (want, got)) in expected.iter().zip(&rb.spindle).enumerate() {
        let boundary = want.op.and_then(|i| starts.get(i)).copied().unwrap_or(at);
        if !want.on && let Some(op) = want.op.and_then(|k| post.doc.operations.get(k))
            && let Some(tool) = post.doc.tools.iter().find(|t| t.id == op.tool)
            && !tool.hand_loaded && let Some(slot) = slot_of(&op.tool)
        {
            changes.push((boundary, i + 1, slot));
        }
        if want.line() != got.word.line() || want.dwell_s != got.word.dwell_s || got.at_move != boundary {
            trip.faults.push(format!(
                "spindle timeline expected {} with {} s dwell before move {}, found {} with {} s before move {}",
                want.line(), want.dwell_s, boundary, got.word.line(), got.word.dwell_s, got.at_move
            ));
        }
    }
    if changes != rb.changes {
        trip.faults.push("tool change timeline differs: expected M6 T after the stop dwell and before spindle restart".into());
    }
    // Stop, clear, end: the program parks at the clearance height before `M2`.
    boundary(post, rb, &mut at, &mut op_of, 0, post.z_change, "end-of-program park", &mut trip);
    if let Some(m) = rb.moves.get(at) {
        trip.faults.push(format!(
            "line {}: {} is a move the plan has no segment for: the file moves past the end of the program",
            m.line,
            describe(m, post)
        ));
    }
    trip.op_of = op_of;
    trip
}

/// `X1.000 Y2.000` for a block, in the document's frame, so a fault reads as the move it is.
fn describe(m: &Move, post: &Posted) -> String {
    let p = post.stock(m.to);
    let how = match m.kind {
        Kind::Rapid => "a rapid".to_string(),
        Kind::Feed => "a cut".to_string(),
        Kind::Arc { centre, clockwise } => {
            let c = post.stock([centre[0], centre[1], 0.0]);
            format!("an {} about X{:.3} Y{:.3}", if clockwise { "arc (G2)" } else { "arc (G3)" }, c[0], c[1])
        }
    };
    format!("{how} to X{:.3} Y{:.3} Z{:.3}", p[0], p[1], p[2])
}

fn missing(moves: &[Move], at: usize, n: usize, target: [f64; 3], op: &str) -> String {
    let next = moves.get(at).map_or_else(|| "the file ends here".to_string(), |m| format!("the file's next block is at line {}", m.line));
    format!("planned move {n} of `{op}` (X{:.3} Y{:.3} Z{:.3}) has no block in the file, and {next}", target[0], target[1], target[2])
}

/// How many file blocks the check looks past the cursor for the move it is holding.
///
/// The post adds no block of its own in front of a cut, so one is enough to resynchronise; two
/// leaves room for a split rapid's descent to be counted as part of the approach.
const LOOKAHEAD_BLOCKS: usize = 2;

/// Re-point the cursor at the file block that carries this planned move, pairing **by endpoint**
/// rather than by ordinal.
///
/// The plan and the text it becomes can disagree by one block in either direction — a planned move
/// the post wrote no block for, or a file block the plan has no segment for. Pairing by ordinal
/// turns either of those into a mismatch at *every* move after it, and the first mismatch it
/// reports is then a move that is in fact correct: measured on a tabbed contour whose plan carried
/// a 1 nm move the file had no block for, the check refused the program with "line 215: a cut to
/// X15.042 Y11.838 Z-9.263 — the plan's move 205 ends at X16.495 Y11.838 Z-10.025" (t_2437b5b6) —
/// the bridge it blamed was exactly where the plan and the file agreed.
///
/// Returns `true` when this move wrote no block at all: the caller records it as uncarried and
/// moves on to the next one, which is already at the cursor. Both cases are said in the fault list,
/// naming the line and the move, so a genuinely broken post is still caught.
#[allow(clippy::too_many_arguments)]
fn pair_by_endpoint(
    post: &Posted,
    rb: &Readback,
    at: &mut usize,
    op_of: &mut [usize],
    op: usize,
    target: [f64; 3],
    next: Option<[f64; 3]>,
    n: usize,
    op_id: &str,
    trip: &mut Trip,
) -> bool {
    let Some(m) = rb.moves.get(*at) else {
        return false;
    };
    let here = post.stock(m.to);
    if near3(here, target, POS_TOL_MM) {
        return false;
    }
    // This move wrote no block: the file's block at the cursor is already the one after it.
    if let Some(next) = next
        && near3(here, next, POS_TOL_MM)
    {
        trip.faults.push(format!(
            "the plan's move {n} of `{op_id}` (X{:.3} Y{:.3} Z{:.3}) has no block in the file: line {} already ends at the move \
             after it, which the plan puts at X{:.3} Y{:.3} Z{:.3}",
            target[0], target[1], target[2], m.line, next[0], next[1], next[2]
        ));
        return true;
    }
    // The file has moved where the plan has no segment: say so once for each block it went
    // through, then take the block that carries this move, so the rest of the program is compared
    // from the right place instead of a block out of step.
    for k in 1..=LOOKAHEAD_BLOCKS {
        let Some(later) = rb.moves.get(*at + k) else {
            break;
        };
        if !near3(post.stock(later.to), target, POS_TOL_MM) {
            continue;
        }
        for j in *at..*at + k {
            let skipped = &rb.moves[j];
            trip.faults.push(format!(
                "line {}: {} is a move the plan has no segment for (the plan's move {n} of `{op_id}` ends at X{:.3} Y{:.3} \
                 Z{:.3})",
                skipped.line,
                describe(skipped, post),
                target[0],
                target[1],
                target[2]
            ));
            op_of[j] = op;
        }
        *at += k;
        return false;
    }
    false
}

/// `n` is the planned move's ordinal, and `op` its operation: a fault names both.
#[allow(clippy::needless_pass_by_value)]
fn tool_held(m: &Move, slot: Option<&i64>, op: &str, trip: &mut Trip) {
    if let Some(want) = slot
        && *want != m.slot
    {
        trip.faults.push(format!(
            "line {}: this move of `{op}` runs under T{} and the operation's tool is T{want}: the tool change before \
             it loaded the wrong cutter",
            m.line, m.slot
        ));
    }
}

/// The retract or the park: a straight-up move to a height, only when the file is not already
/// there.
#[allow(clippy::too_many_arguments)]
fn boundary(post: &Posted, rb: &Readback, at: &mut usize, op_of: &mut [usize], op: usize, stock_z: f64, label: &str, trip: &mut Trip) {
    if *at == 0 {
        // Nothing placed yet: the park before the first tool is the bare `G0 Z25`, which names no
        // X or Y and so is not a move this check can hold to a position.
        return;
    }
    let here = rb.moves[*at - 1].to;
    let want = post.work_z(stock_z);
    if near1(here[2], want) {
        return;
    }
    let Some(m) = rb.moves.get(*at) else {
        trip.faults.push(format!("the file ends before the {label} to Z{} mm that follows it", trim_num(stock_z)));
        return;
    };
    let ok = matches!(m.kind, Kind::Rapid) && near1(m.to[0], here[0]) && near1(m.to[1], here[1]) && near1(m.to[2], want);
    if !ok {
        trip.faults.push(format!(
            "line {}: the {label} to Z{} mm had to come next, straight up, and the file moves to {} instead",
            m.line,
            trim_num(stock_z),
            describe(m, post)
        ));
        return;
    }
    op_of[*at] = op;
    *at += 1;
}

/// Where the file stands after a boundary block, in the plan's frame — the position the next
/// operation's first rapid is measured from.
///
/// A tool-change park or a retract lifts the tool to a height **no planned move ends at**, so the
/// last planned target is not where the file is any more. Carrying that stale target forward made
/// the check believe the next operation's approach had written no block (its target was the last
/// target of the operation before), left the file one block ahead, and refused a correct program:
/// the chamfer-then-bore pair on a countersunk plate failed with "line 36: this rapid to X0.000
/// Y0.000 Z10.000 is not a move of the plan" (t_6f95ac44). The emitter writes that approach block
/// — it must, because the tool-change block lifted away from it — so the check now reads where the
/// file actually is.
fn parked_at(post: &Posted, rb: &Readback, at: usize) -> Option<[f64; 3]> {
    if at == 0 {
        None
    } else {
        Some(post.stock(rb.moves[at - 1].to))
    }
}

/// A block the post may add between a planned rapid's start and its end: a lift straight up to at
/// or above the safe plane, or a straight run in X/Y at it. Nothing else, because nothing else is a
/// move the post documents as its own.
fn split_ok(before: [f64; 3], here: [f64; 3], target: [f64; 3], safe: f64) -> bool {
    let lifted = near2([before[0], before[1]], [here[0], here[1]], POS_TOL_MM) && here[2] > before[2] && here[2] >= safe - POS_TOL_MM;
    let across = near(here[2], before[2]) && before[2] >= safe - POS_TOL_MM && near2([here[0], here[1]], [target[0], target[1]], POS_TOL_MM);
    lifted || across
}

/// The post limits the Z component of a G1, including the slope off a
/// holding tab. The plan verifier and the independent text check both need
/// the resulting path feed. Arcs and certified air re-entry are exempt.
pub(super) fn descent_limit(a: [f64; 3], b: [f64; 3], plunge: f64) -> Option<f64> {
    let dz = b[2] - a[2];
    if dz >= -1e-6 || !plunge.is_finite() || plunge <= 0.0 {
        return None;
    }
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    Some(if dx.abs() <= 1e-6 && dy.abs() <= 1e-6 {
        plunge
    } else {
        plunge * dx.hypot(dy).hypot(dz) / (-dz)
    })
}

/// The nominal feed rate a feed or arc segment runs at: its own, else the operation's.
/// Descending feeds additionally clamp their vertical component to `settings.plunge`
/// (`post::program::emit_operation`).
fn expected_rate(seg: &cam_post::model::Segment, settings: &Settings) -> Option<f64> {
    seg.feed.or(settings.feed)
}

fn slot_of(tool: &str) -> Option<i64> {
    tool.strip_prefix('T').and_then(|n| n.parse::<i64>().ok())
}

/// Match native blocks independently of the post. A whole turn must pass its
/// antipode at half depth, and each block must carry the correct sweep. The
/// sweep check catches a rounded short arc turned into almost a full circle.
#[allow(clippy::too_many_arguments)]
fn native_arc(
    post: &Posted,
    rb: &Readback,
    at: usize,
    start: [f64; 3],
    target: [f64; 3],
    centre: [f64; 2],
    clockwise: bool,
    rate: Option<f64>,
) -> Result<usize, String> {
    let full = dist2([target[0], target[1]], [start[0], start[1]]) < 1e-9;
    let antipode = [2.0 * centre[0] - start[0], 2.0 * centre[1] - start[1], (target[2] + start[2]) / 2.0];
    let mut expected_start = start;
    let mut k = at;
    for expected_end in full.then_some(antipode).into_iter().chain([target]) {
        let Some(m) = rb.moves.get(k) else {
            return Err("missing native arc block".into());
        };
        let (Kind::Arc { centre: c, clockwise: cw }, Some(from)) = (m.kind, m.from) else {
            return Err(format!("line {}: expected a native arc with a known start", m.line));
        };
        let c = [c[0] - post.frame.dx, c[1] - post.frame.dy];
        let a = post.stock(from);
        let b = post.stock(m.to);
        let r0 = dist2([a[0], a[1]], c);
        let r1 = dist2([b[0], b[1]], c);
        let sweep = |p: [f64; 3], q: [f64; 3], o: [f64; 2]| {
            let d = (q[1] - o[1]).atan2(q[0] - o[0]) - (p[1] - o[1]).atan2(p[0] - o[0]);
            (if clockwise { -d } else { d }).rem_euclid(std::f64::consts::TAU)
        };
        let error = (sweep(expected_start, expected_end, centre) - sweep(a, b, c)).abs();
        // The centre and endpoint are each rounded once to the nearest micron.
        const HALF_WORD: f64 = 0.000501;
        if !near3(a, expected_start, POS_TOL_MM)
            || !near3(b, expected_end, HALF_WORD)
            || !near2(c, centre, HALF_WORD)
            || cw != clockwise
            || (from[0] == m.to[0] && from[1] == m.to[1])
            || r0 == 0.0 || r1 == 0.0 || (r0 - r1).abs() > POS_TOL_MM
            || error > 2.0 * (POS_TOL_MM / r0.min(r1)).min(1.0).asin()
            || rate.is_some_and(|want| m.feed.is_none_or(|got| (want - got).abs() > RATE_TOL_MM_MIN))
        {
            return Err(format!("line {}: native arc geometry, direction or feed differs from the plan", m.line));
        }
        expected_start = expected_end;
        k += 1;
    }
    Ok(k - 1)
}

/// A chord-mode arc: the chain of `G1` blocks on the planned circle, in the planned direction,
/// ending at the planned point. Returns the index of the last block, or `None` when the arc is a
/// single point (which has no chain to consume).
#[allow(clippy::too_many_arguments)]
fn chord_chain(
    post: &Posted,
    rb: &Readback,
    at: &mut usize,
    op_of: &mut [usize],
    op: usize,
    start: [f64; 3],
    target: [f64; 3],
    centre: [f64; 2],
    clockwise: bool,
    rate: Option<f64>,
) -> Result<Option<usize>, String> {
    // A linearized arc is subject to the same vertical feed limit as any
    // other G1. Derive the limit independently from each parsed block.
    let plunge = post.doc.operations.get(op).and_then(|row| row.settings.plunge);
    let chord_rate = |m: &Move| {
        let limit = m.from.zip(plunge).and_then(|(a, p)| descent_limit(a, m.to, p));
        rate.map(|nominal| limit.map_or(nominal, |max| nominal.min(max)))
    };
    let radius = dist2([start[0], start[1]], centre);
    if !radius.is_finite() || radius <= CHORD_TOLERANCE_MM {
        // A degenerate arc: the post writes it as one straight move to the end.
        if let Some(m) = rb.moves.get(*at)
            && matches!(m.kind, Kind::Feed)
            && near3(post.stock(m.to), target, POS_TOL_MM)
            && chord_rate(m).is_none_or(|want| m.feed.is_some_and(|got| (want - got).abs() <= RATE_TOL_MM_MIN))
        {
            op_of[*at] = op;
            *at += 1;
            return Ok(Some(*at - 1));
        }
        return Err("the degenerate arc has no matching move at its planned feed".to_string());
    }
    let mut prev = start;
    let mut last = None;
    let mut chords = 0usize;
    let angle = |p: [f64; 3]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
    let sign = if clockwise { -1.0 } else { 1.0 };
    let mut sweep = (sign * (angle(target) - angle(start))).rem_euclid(std::f64::consts::TAU);
    if sweep == 0.0 || dist2([target[0], target[1]], [start[0], start[1]]) < 1e-9 {
        sweep = std::f64::consts::TAU;
    }
    let mut progress = 0.0;
    let dz = target[2] - start[2];
    // XY rounding at the file's precision translates to angular uncertainty.
    let angle_tol = (POS_TOL_MM / radius).min(1.0).asin();
    // On steep helices XY rounding can hide most of a turn's progress.
    // Use the post's equal-angle subdivision count in that case, checking
    // XY and Z separately instead of amplifying XY uncertainty into Z.
    let z_uncertainty = dz.abs() * angle_tol / sweep;
    let steep = z_uncertainty > POS_TOL_MM;
    let z_tol = POS_TOL_MM + z_uncertainty.min(POS_TOL_MM);
    let span = dist2([target[0], target[1]], [start[0], start[1]]);
    let count = if post.arcs == ArcMode::G2G3 && (1e-9..=POS_TOL_MM).contains(&span) && sweep < std::f64::consts::PI {
        1.0
    } else {
        let step = 2.0 * (1.0 - CHORD_TOLERANCE_MM / radius).acos();
        (sweep / step).ceil().max(4.0)
    };
    // The chain is walked on a cursor and only committed when it reaches the arc's end: a post may
    // linearise this arc (a helix) or not, and a probe that fails must leave the file where it was.
    let mut k = *at;
    let mut seen: Vec<usize> = Vec::new();
    while let Some(m) = rb.moves.get(k) {
        if !matches!(m.kind, Kind::Feed) {
            break;
        }
        let here = post.stock(m.to);
        let dr = (dist2([here[0], here[1]], centre) - radius).abs();
        if dr > CHORD_TOLERANCE_MM + POS_TOL_MM {
            break;
        }
        if let Some(want) = chord_rate(m)
            && m.feed.is_none_or(|got| (want - got).abs() > RATE_TOL_MM_MIN)
        {
            return Err(format!("line {}: a chord of the arc must run at F{} mm/min", m.line, trim_num(want)));
        }
        // Direction: the chord must turn the way the plan's arc does.
        let cross = (prev[0] - centre[0]) * (here[1] - centre[1]) - (prev[1] - centre[1]) * (here[0] - centre[0]);
        if (clockwise && cross > 1e-9) || (!clockwise && cross < -1e-9) {
            break;
        }
        // And it must not bulge off the circle by more than the tolerance the post linearises at:
        // a chord that leaves the arc is the polygon approximation this check exists to refuse.
        let mid = [(prev[0] + here[0]) / 2.0, (prev[1] + here[1]) / 2.0];
        if radius - dist2(mid, centre) > CHORD_TOLERANCE_MM + POS_TOL_MM {
            return Err(format!(
                "line {}: a chord of the linearised arc bulges {:.4} mm off its circle, past the {} mm the post \
                 linearises at",
                m.line,
                radius - dist2(mid, centre),
                trim_num(CHORD_TOLERANCE_MM)
            ));
        }
        let dot = (prev[0] - centre[0]) * (here[0] - centre[0]) + (prev[1] - centre[1]) * (here[1] - centre[1]);
        progress += sign * cross.atan2(dot);
        let fraction = if steep { (chords + 1) as f64 / count } else { (progress / sweep).clamp(0.0, 1.0) };
        let want_z = start[2] + dz * fraction;
        let prior_z = m.from.map_or(prev[2], |p| post.stock(p)[2]);
        if fraction > 1.0 || (progress - sweep * fraction).abs() > angle_tol
            || (here[2] - want_z).abs() > z_tol
            || (dz != 0.0 && (here[2] - prior_z) * dz.signum() < -1e-9)
        {
            return Err(format!("line {}: arc progress disagrees with the planned helix, expected Z{want_z:.4}", m.line));
        }
        seen.push(k);
        k += 1;
        chords += 1;
        prev = here;
        if (!steep || fraction == 1.0) && near3(here, target, POS_TOL_MM) && (progress - sweep).abs() <= angle_tol {
            last = Some(k - 1);
            break;
        }
    }
    match last {
        Some(end) => {
            for &i in &seen {
                op_of[i] = op;
            }
            *at = k;
            Ok(Some(end))
        }
        None => Err(format!(
            "the arc is not in the file as a chain of chords on its circle: {chords} block(s) followed it and none \
             reached its end (X{:.3} Y{:.3} Z{:.3})",
            target[0], target[1], target[2]
        )),
    }
}

// ---------------------------------------------------------------------------------------------
// The program the file states
// ---------------------------------------------------------------------------------------------

/// Rebuild a [`Program`] from the text, so the existing verify pass can walk the file.
///
/// The operations and tools come from `plan` — they are the setup's own facts (a stepdown, a
/// flute length, a preset) and the file states none of them; only the **moves** come from the
/// text, which is the half that used to be unverified. Each move carries the cutter of the slot the
/// file had loaded at that line, so a wrong `M6` shows up as a cut with the wrong radius.
///
/// The walk is **segment-aligned**: the document's segments are walked in order and each one takes
/// the file move (or chain of chord blocks) the round trip found carrying it, with any scaffolding
/// block the post wrote between two segments kept in place. A segment the emitter wrote no block
/// for — a move that goes nowhere, which `round_trip` records as `carried = None` — is carried here
/// as the degenerate move the plan states, because that is what the file's silence means: the tool
/// is already there. Without it the file's program would be one move shorter than the plan's, and
/// two checks of the same part would disagree about a move that cuts nothing.
///
/// An arc is chorded here at `chord`, the same tolerance and the same sweep convention the
/// simulator's own path uses (`cam::push_moves`), because `verify_on` walks straight runs: the
/// chord chain is the simulator's rendering of a circle the round trip has already proved the file
/// carries. The file's own `G2`/`G3` is untouched.
#[must_use]
pub fn program_of(plan: &Program, rb: &Readback, trip: &Trip, post: &Posted, chord: f64) -> Program {
    let mut moves: Vec<VerifyMove> = Vec::with_capacity(rb.moves.len());
    // Where each block of the file landed in the program being built. They are the same list but
    // for the placeholders a documented no-op adds, so an index into one is not an index into the
    // other — and the spindle words are written as "before block k of the file".
    let mut at: Vec<usize> = vec![0; rb.moves.len() + 1];
    let mut prev: Option<[f64; 3]> = None;
    let mut next = 0usize;
    let mut seg_index = 0usize;
    for (oi, op) in post.doc.operations.iter().enumerate() {
        let slot = slot_of(&op.tool).and_then(|n| plan.tools.iter().position(|t| t.number == n)).unwrap_or(0);
        let radius = plan.tools.get(slot).map_or(0.0, |t| t.radius);
        for seg in &op.segments {
            match trip.carried.get(seg_index).copied().flatten() {
                Some(k) => {
                    if seg.kind == "arc" && post.arcs == ArcMode::Chord {
                        // The default chord profile retains its matched raster. Native
                        // arcs and their fallback lines take the parsed-block path below.
                        if let Some(arc) = seg.arc.as_ref() {
                            // Same rule as `push_file_move`: the operation the round trip placed
                            // this block in is the authority on the cutter, because a hand-fitted
                            // bit writes no `M6` for the text to name (t_bc4e91a7).
                            let op = trip.op_of.get(k).copied().unwrap_or(0).min(plan.ops.len().saturating_sub(1));
                            let slot_i = plan.ops.get(op).map_or_else(
                                || {
                                    let carried = rb.moves.get(k).map_or(0, |m| m.slot);
                                    plan.tools.iter().position(|t| t.number == carried).unwrap_or(0)
                                },
                                |o| o.tool.min(plan.tools.len().saturating_sub(1)),
                            );
                            let radius = plan.tools.get(slot_i).map_or(0.0, |t| t.radius);
                            let start = prev.unwrap_or(seg.to);
                            let begins = moves.len();
                            for j in next..=k.min(rb.moves.len()) {
                                at[j] = begins;
                            }
                            for end in arc_points(start, seg.to, arc.center, arc.clockwise, chord) {
                                let from = prev.unwrap_or(end);
                                moves.push(VerifyMove {
                                    arc_pad: super::cam_verify::arc_padding(from, end, arc.center),
                                    feed: rb.moves.get(k).and_then(|m| m.feed),
                                    from,
                                    to: end,
                                    rapid: false,
                                    radius,
                                    slot: slot_i,
                                    op,
                                    index: moves.len(),
                                    line: u32::try_from(rb.moves.get(k).map_or(0, |m| m.line)).unwrap_or(0),
                                });
                                prev = Some(end);
                            }
                        }
                        next = k + 1;
                    } else {
                        // Every block up to and including the one that carries this segment: the
                        // post's scaffolding between the last segment and this one comes first.
                        while next <= k {
                            if let Some(m) = rb.moves.get(next) {
                                // The block that *carries* the segment ends where the plan says: the
                                // file writes three decimals, so its own end is the planned one rounded,
                                // and a micron of that is a raster cell of difference to the check that
                                // follows. The round trip has already held the block to that point
                                // within `POS_TOL_MM`, so taking the plan's value here hides nothing a
                                // fault would not have caught; it stops the two reports disagreeing
                                // about a cell.
                                let snap = (next == k && seg.kind != "arc").then_some(seg.to);
                                at[next] = moves.len();
                                push_file_move(&mut moves, &mut prev, m, next, plan, trip, post, chord, snap);
                            }
                            next += 1;
                        }
                    }
                }
                None => {
                    // A planned move the emitter wrote no block for: the file is already there, so
                    // the move is the plan's own point, not a fault (a *missing* move that goes
                    // somewhere is a `round_trip` fault, and the post is refused for it). The start
                    // is that same point rather than the previous block's rounded end: the emitter
                    // only omits a block when the tool is *already* at the target, and a one-micron
                    // segment invented from the rounding would sweep a cell the plan never did.
                    let to = seg.to;
                    moves.push(VerifyMove {
                        arc_pad: 0.0,
                        feed: None,
                        from: to,
                        to,
                        rapid: seg.kind == "rapid",
                        radius,
                        slot,
                        op: oi.min(plan.ops.len().saturating_sub(1)),
                        index: moves.len(),
                        // A planned move the emitter wrote no block for: there is no line of its
                        // own, and the block before it is the wrong line to blame.
                        line: 0,
                    });
                    prev = Some(to);
                }
            }
            seg_index += 1;
        }
    }
    // The program's own tail: the park before `M2`, and nothing else.
    while next < rb.moves.len() {
        if let Some(m) = rb.moves.get(next) {
            at[next] = moves.len();
            push_file_move(&mut moves, &mut prev, m, next, plan, trip, post, chord, None);
        }
        next += 1;
    }
    at[rb.moves.len()] = moves.len();
    // The spindle words are written against the file's own blocks ("before block k"), and the
    // program has a placeholder where a documented no-op was: shift each word to the block it
    // actually precedes, or `M5` would land in front of a move that has no block at all.
    let spindle: Vec<SpindleAt> =
        rb.spindle.iter().map(|s| SpindleAt { at_move: at.get(s.at_move).copied().unwrap_or(moves.len()), word: s.word.clone() }).collect();
    Program { moves, ops: plan.ops.clone(), tools: plan.tools.clone(), spindle: Some(spindle) }
}

/// One block of the file as the simulator's move (or the chord chain its arc is walked as), with
/// the cutter the file had loaded and the operation the round trip placed it in.
#[allow(clippy::too_many_arguments)]
fn push_file_move(
    moves: &mut Vec<VerifyMove>,
    prev: &mut Option<[f64; 3]>,
    m: &Move,
    i: usize,
    plan: &Program,
    trip: &Trip,
    post: &Posted,
    chord: f64,
    snap: Option<[f64; 3]>,
) {
    // **The cutter is the plan's own, not the word the file happens to carry.** The round trip
    // above has already proved every block belongs to its operation, and that a load the file does
    // write names that operation's own tool — so the operation is the authority, and the text is
    // the claim. What the text cannot say at all is the cutter of a hand-fitted bit: it posts no
    // `M6` (the operator fitted it before the run), so `m.slot` names nothing and every such move
    // used to run as whatever slot 0 is. On a countersink that is a biting surface left standing
    // over the mouth's wall, charged to the bore — the readback's own fault, and the reason
    // `missed_material` began to fire on a hand-loaded chamfer row's post (t_bc4e91a7).
    let op = trip.op_of.get(i).copied().unwrap_or(0).min(plan.ops.len().saturating_sub(1));
    let slot = plan.ops.get(op).map_or_else(
        || plan.tools.iter().position(|t| t.number == m.slot).unwrap_or(0),
        |o| o.tool.min(plan.tools.len().saturating_sub(1)),
    );
    let radius = plan.tools.get(slot).map_or(0.0, |t| t.radius);
    let to = snap.unwrap_or_else(|| post.stock(m.to));
    match m.kind {
        Kind::Arc { centre, clockwise } => {
            // Use the rounded modal start even if the preceding linear move
            // was snapped for raster alignment. Every half has its own line.
            let start = m.from.map_or(to, |p| post.stock(p));
            let c = [centre[0] - post.frame.dx, centre[1] - post.frame.dy];
            *prev = Some(start);
            for end in arc_points(start, to, c, clockwise, chord) {
                let from = prev.unwrap_or(start);
                moves.push(VerifyMove { arc_pad: super::cam_verify::arc_padding(from, end, c), feed: m.feed, from, to: end, rapid: false, radius, slot, op, index: moves.len(), line: u32::try_from(m.line).unwrap_or(0) });
                *prev = Some(end);
            }
        }
        Kind::Rapid | Kind::Feed => {
            let from = prev.unwrap_or(to);
            moves.push(VerifyMove { arc_pad: 0.0, feed: m.feed, from, to, rapid: matches!(m.kind, Kind::Rapid), radius, slot, op, index: moves.len(), line: u32::try_from(m.line).unwrap_or(0) });
            *prev = Some(to);
        }
    }
}

/// The endpoints of an arc walked in chords, mirroring `cam::push_moves` **exactly** — same sweep,
/// same step count, and the same linear Z interpolation (`start_z + (to_z − start_z) · f`), which is
/// what a helix in the plan's own program uses. The simulator must see the points the plan was
/// walked with, or the two reports would differ about a cell rather than about the program.
fn arc_points(start: [f64; 3], end: [f64; 3], centre: [f64; 2], clockwise: bool, chord: f64) -> Vec<[f64; 3]> {
    let radius = dist2([start[0], start[1]], centre);
    if radius <= 1e-9 {
        return vec![end];
    }
    let a0 = (start[1] - centre[1]).atan2(start[0] - centre[0]);
    let a1 = (end[1] - centre[1]).atan2(end[0] - centre[0]);
    let tau = std::f64::consts::TAU;
    let mut sweep = if clockwise { a0 - a1 } else { a1 - a0 };
    while sweep <= 0.0 {
        sweep += tau;
    }
    if (start[0] - end[0]).abs() < 1e-9 && (start[1] - end[1]).abs() < 1e-9 {
        sweep = tau;
    }
    let sweep = if clockwise { -sweep } else { sweep };
    let step = if radius > chord { 2.0 * (1.0 - (chord / radius).min(1.0)).acos() } else { std::f64::consts::FRAC_PI_2 };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let n = ((sweep.abs() / step.max(1e-3)).ceil() as u32).clamp(1, 128);
    let mut out = Vec::with_capacity(n as usize);
    for k in 1..=n {
        #[allow(clippy::cast_precision_loss)]
        let f = f64::from(k) / f64::from(n);
        let a = a0 + sweep * f;
        let p = [centre[0] + radius * a.cos(), centre[1] + radius * a.sin(), start[2] + (end[2] - start[2]) * f];
        out.push(if k == n { end } else { p });
    }
    out
}

#[cfg(test)]
#[path = "cam_readback_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
/// Strict calibration grammar, independent of the renderer and of the
/// permissive cutting-file reader. Consume every word, including after M2.
pub(crate) fn validate_calibration(
    text: &str,
    m: &cam_post::calibration::CalibrationManifest,
    profile: &crate::machine::MachineProfile,
) -> Result<(), String> {
    use cam_post::calibration::{Axis, Dialect, Mode};
    let grbl = m.dialect == Dialect::Grbl;
    let stock = m.dialect == Dialect::CarveraStock;
    if (!grbl && (stock != (profile.id == "carvera_c1_stock")))
        || !m.corridors_confirmed
        || !(1..=128).contains(&m.contacts.len())
        || !(m.uncertainty > 0.
            && m.stopping > 0.
            && m.overtravel > 0.
            && m.gap > m.uncertainty + m.stopping
            && m.travel > m.gap + m.uncertainty
            && m.travel <= 25.
            && m.travel - m.gap + m.uncertainty + m.stopping <= m.overtravel
            && m.radius > 0.
            && m.clearance >= m.top_z + m.radius + m.uncertainty + 1.
            && m.clearance <= m.max[2]
            && m.precision_feed > 0.
            && m.precision_feed < m.search_feed
            && m.search_feed <= 300.
            && m.search_feed <= profile.feeds.max_feed_xy
            && (m.search_feed / 60.).powi(2)
                <= 2. * m.stopping * profile.feeds.acceleration_xyz.unwrap_or(0.))
    {
        return Err("unsafe calibration limits".into());
    }
    for (i, span) in [profile.travel.x, profile.travel.y, profile.travel.z]
        .into_iter()
        .enumerate()
    {
        if !(m.max[i] > m.min[i] && m.max[i] - m.min[i] <= span) {
            return Err("invalid travel window".into());
        }
    }
    if grbl && m.slot.is_some()
        || !grbl
            && !m.slot.is_some_and(|t| {
                t == 0
                    || t > 0
                        && t <= profile.atc.max_tool_number
                        && (profile.atc.probe_tool_numbers.contains(&t)
                            || profile.atc.probe_tool_numbers_from.is_some_and(|f| t >= f))
            })
        || stock && (m.slot != Some(0) || m.stock_g38_confirmed != Some(true))
    {
        return Err("undeclared probe capability".into());
    }
    if m.mode == Mode::DryRun {
        return if text == "(dry run - no motion)\n" {
            Ok(())
        } else {
            Err("nonempty dry run".into())
        };
    }
    let mut lines = text.lines().enumerate();
    let mut block = |want: &[(char, f64)]| -> Result<(), String> {
        let (i, raw) = lines.next().ok_or("missing calibration block")?;
        if want.is_empty() {
            return if raw == "(manual 3D probe)" {
                Ok(())
            } else {
                Err("missing manual declaration".into())
            };
        }
        let code = if want == [('M', 0.)] {
            raw.strip_suffix(" (confirm probe released before resume)")
                .ok_or("release check missing")?
        } else {
            raw
        };
        let got = lex(code)?;
        // Controller integer fields are discrete. Reject fractional spellings
        // even when conversion to f64 would round them to the same integer.
        if got.len() != want.len()
            || got.iter().zip(want).any(|(w, (l, n))| {
                w.letter != *l || match l {
                    'S' | 'T' => !w.integer || w.num != *n,
                    'G' | 'M' => w.num != *n,
                    _ => !near(w.num, *n),
                }
            })
        {
            return Err(format!(
                "unexpected calibration instruction at line {}",
                i + 1
            ));
        }
        Ok(())
    };
    block(&[('M', 5.)])?;
    block(&[('G', 4.), (if grbl { 'P' } else { 'S' }, 3.)])?;
    block(&[('G', 21.), ('G', 90.), ('G', 94.), ('G', 54.)])?;
    if let Some(t) = m.slot {
        block(&[('M', 493.2), ('T', t as f64)])?
    } else {
        block(&[])?
    }
    let clear = [('G', 0.), ('Z', m.clearance)];
    block(&clear)?;
    let rotary = m.contacts.iter().any(|h| h.a.is_some());
    let park = if rotary {
        let r = profile.rotary.as_ref().ok_or("no A axis")?;
        if stock || grbl {
            return Err("unsupported rotary".into());
        }
        Some((
            r.park_z,
            r.safe_y,
            r.chuck.as_ref().ok_or("missing jaws")?.jaws.proud,
        ))
    } else {
        None
    };
    for h in &m.contacts {
        let (i, axis) = match h.axis {
            Axis::X => (0, 'X'),
            Axis::Y => (1, 'Y'),
            Axis::Z => (2, 'Z'),
        };
        if !matches!(h.direction, 1 | -1)
            || i == 2 && h.direction != -1
            || i != 2 && m.slot == Some(0)
        {
            return Err("invalid direction or lateral T0".into());
        }
        let sign = f64::from(h.direction);
        let mut from = h.at;
        from[i] -= sign * m.gap;
        let mut far = from;
        far[i] += sign * (m.travel + m.stopping);
        if !(from[2] <= m.clearance && h.at[2] <= m.top_z + m.radius)
            || (0..3).any(|j| {
                ![from[j], far[j]]
                    .iter()
                    .all(|v| (m.min[j]..=m.max[j]).contains(v))
            })
        {
            return Err("outside approach envelope".into());
        }
        if let Some((z, y, jaw)) = park {
            let angle = h.a.ok_or("missing index")?;
            let body = m.assembly_radius.ok_or("missing probe envelope")?;
            if ![0., 90., 180., 270.].contains(&angle)
                || !(body >= m.radius
                    && from[0].min(far[0]) > m.chuck_face_x.ok_or("missing face")? + jaw + body)
            {
                return Err("unsafe index".into());
            }
            block(&[('G', 53.), ('G', 0.), ('Z', z)])?;
            block(&[('G', 53.), ('G', 0.), ('Y', y)])?;
            block(&[('G', 0.), ('A', angle)])?;
            block(&clear)?;
        }
        block(&[('G', 0.), ('X', from[0]), ('Y', from[1])])?;
        block(&[('G', 1.), ('Z', from[2]), ('F', m.search_feed)])?;
        for feed in [m.search_feed, m.precision_feed] {
            if feed == m.precision_feed {
                if grbl {
                    block(&[('M', 0.)])?
                } else {
                    block(&[('G', 4.), ('S', 1.)])?
                }
            }
            if grbl {
                block(&[('G', 91.)])?
            }
            block(&[('G', 38.2), (axis, sign * m.travel), ('F', feed)])?;
            if grbl {
                block(&[('G', 90.)])?
            }
            block(&[('G', 1.), (axis, from[i]), ('F', m.search_feed)])?;
        }
        block(&clear)?;
    }
    if let Some((z, y, _)) = park {
        block(&[('G', 53.), ('G', 0.), ('Z', z)])?;
        block(&[('G', 53.), ('G', 0.), ('Y', y)])?;
    }
    block(&[('G', 90.)])?;
    block(&[('M', 2.)])?;
    if lines.next().is_some() {
        return Err("trailing instructions".into());
    }
    Ok(())
}
