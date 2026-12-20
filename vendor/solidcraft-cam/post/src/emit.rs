//! Formatting, comment sanitising, the modal emitter, and arc geometry.
//!
//! Both dialects share this layer. Nothing in this module knows what machine it is
//! writing for: the per-dialect facts (dwell word, program-end code, comment style) live
//! in [`crate::program::Style`].
//!
//! The two invariants the emitter owns are the ones a hand-written post keeps getting
//! wrong:
//!
//! - **a rapid never carries a feed rate**, and a feed always establishes one before
//!   the first cutting move;
//! - **a rapid never drags a cutter sideways below the safe height** -- such a move is
//!   split into lift, traverse, descend.

use std::fmt::Write as _;

use crate::model::Stock;
use crate::PostError;

/// Deviation limit used by [`ArcMode::Chord`], in mm.
///
/// `post.py:49` uses exactly this value (`chord_tol=0.003`): a chord that departs from
/// the true arc by at most 3 µm, which is under the machine's own positioning error.
pub const CHORD_TOLERANCE_MM: f64 = 0.003;

/// Two positions closer than this (1 µm) are the same position, so the axis word is
/// omitted -- the "unchanged axes are omitted" idiom of every machine-proven file.
///
/// `pub` because the readback holds a planned move to the file it was written into, and this is the
/// rule that decides a move is written down at all: every axis within this of where the tool
/// already is means no word, and so no block. Two copies of the number would let the post drop a
/// block the check insists on.
pub const AXIS_EPS: f64 = 1e-6;

/// Feed rates closer than this are the same rate, so no `F` word is repeated.
const RATE_EPS: f64 = 1e-9;

/// How arcs leave a post.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ArcMode {
    /// `G2`/`G3` with `I`/`J` offsets from the arc start — real interpolation, which the
    /// Carvera firmware implements (`Robot.cpp:1163-1168` reads `I`/`J`/`K` as millimetre
    /// offsets from the arc milestone; `Robot.cpp:1850` interpolates the sweep, a helical
    /// `Z`, and a start-equal-end full circle). The Carvera post leaves this off until the
    /// machine has run one arc; every other post uses it.
    #[default]
    G2G3,
    /// `G1` chord linearisation at a given tolerance. This is the Carvera's default
    /// because every machine-proven Carvera file linearises (`docs/carvera-dialect.md` §6)
    /// — a statement about what has been run, not about what the firmware can do. See
    /// [`arc_chords`].
    Chord,
}

/// Stock-frame -> work-frame shift: the work zero, subtracted from every coordinate.
///
/// The dialect is "XY0 = the stock origin, Z0 = the top of the stock"
/// (`docs/carvera-dialect.md` §3); the toolpath is in the stock frame with Z negative
/// downwards. The shift used to be XY-only, because the zero could only be a corner of the
/// blank; a job may now put zero on a face, a hole's axis, an edge or a bed hole, so Z moves
/// with it — the operator's touch-off defines all three axes.
///
/// There is no work offset to lean on in this dialect, so this subtraction *is* the origin:
/// `work = stock − zero`, with the zero expressed in the stock frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub dx: f64,
    pub dy: f64,
    /// Z shift, mm. Zero for the corner origins (and for every document posted before an origin
    /// could be picked), so those programs are byte-identical to what they always were.
    pub dz: f64,
}

impl Frame {
    /// Build the shift for a stock, refusing an origin it cannot honestly map.
    pub fn for_stock(stock: &Stock) -> Result<Self, PostError> {
        let Some(zero) = stock.zero_in_frame() else {
            return Err(PostError::UnsupportedOrigin(stock.origin.clone()));
        };
        if zero.iter().any(|v| !v.is_finite()) {
            return Err(PostError::BadStock(format!("stock.zero {zero:?} is not finite")));
        }
        Ok(Frame { dx: -zero[0], dy: -zero[1], dz: -zero[2] })
    }

    /// Map a stock-frame XY to work XY.
    pub fn xy(&self, p: [f64; 3]) -> (f64, f64) {
        (p[0] + self.dx, p[1] + self.dy)
    }

    /// Map a stock-frame height (Z) to the work frame.
    ///
    /// Every absolute height the post inserts on its own — the tool-change clearance, the safe
    /// plane, the retract — is a height **above the top of the blank**, because that is the
    /// physical thing it has to clear. It is mapped here like any other Z, so an origin at the
    /// bottom of the blank does not drag the clearance down inside the stock with it.
    pub fn z(&self, z: f64) -> f64 {
        z + self.dz
    }

    /// Map a whole stock-frame position to the work frame.
    pub fn point(&self, p: [f64; 3]) -> [f64; 3] {
        let (x, y) = self.xy(p);
        [x, y, self.z(p[2])]
    }
}

/// Three decimals: one micron, and fixed width so files diff cleanly.
pub fn coord(v: f64) -> String {
    let s = format!("{v:.3}");
    // `-0.000` reads as a different number to a human; it is not.
    if s == "-0.000" {
        "0.000".to_string()
    } else {
        s
    }
}

/// A number with its sign written out: `+26.500`, `-63.500`, `0.000`.
///
/// An anchor offset is a distance *from* the anchor, so its direction is half the information: a
/// bare `63.500` beside `+63.500` reads as the same number in a photograph of the sheet, and the
/// operator would type the part into the wrong quadrant. Zero has no sign of its own.
pub fn signed(v: f64) -> String {
    let s = coord(v);
    if s.starts_with('-') || s == "0.000" {
        s
    } else {
        format!("+{s}")
    }
}

/// Feed and spindle rates as the machine-proven files write them: `F800`, `F120.5`.
pub fn feed(v: f64) -> String {
    if (v - v.round()).abs() < 1e-9 {
        format!("{v:.0}")
    } else {
        format!("{v:.3}")
            .trim_end_matches('0')
            .trim_end_matches('.')
            .to_string()
    }
}

/// Probe operands are fixed at two decimals, matching `cam.py:459-462` and
/// `jobgroup.js:177-179` -- "so it stays comparable against notes".
pub fn probe_num(v: f64) -> String {
    let s = format!("{v:.2}");
    if s == "-0.00" {
        "0.00".to_string()
    } else {
        s
    }
}

/// Comment text the Carvera parser will accept.
///
/// `post.py:44-46` replaces parentheses inside a parenthesised comment and turns `;` into `,`;
/// the same rule is applied before the text reaches the file.
///
/// **A line break inside a comment is not a formatting problem, it is code injection.** The
/// comment is written as one line of the program, so a `\n` in the text ends it — and whatever
/// follows is parsed by the controller as a *command*. An operation id of `pocket\nG0 Z-999` posts
/// as:
///
/// ```text
/// ( pocket
/// G0 Z-999 contour :: tool T1 ... )
/// ```
///
/// and the second line is a rapid 999 mm down. Every character that can end a line, or that a
/// parser might treat as a separator, becomes a space instead.
pub fn sanitise_comment(text: &str) -> String {
    text.chars()
        .map(|c| match c {
            '(' => '[',
            ')' => ']',
            ';' => ',',
            // Control characters cover \n, \r, \t, NUL and DEL; the two Unicode line separators
            // are not `is_control` but some readers still break lines on them.
            c if c.is_control() || c == '\u{2028}' || c == '\u{2029}' => ' ',
            c => c,
        })
        .collect()
}

/// `( text )`
pub fn comment(text: &str) -> String {
    format!("( {} )", sanitise_comment(text))
}

/// `G4 S<n>` for a dwell, and `G4 P<n.nn>` only when the dwell is shorter than a second.
///
/// Both operand letters are legal on this controller. From `Robot.cpp:539-556` (Makera's
/// `CarveraFirmware`; `:615-631` in the community fork):
///
/// - `S` is **always seconds**, but it is read with `get_int('S')`, so it is **integer
///   only** -- `G4 S0.5` is a zero-second dwell;
/// - `P` is decimal **seconds** while `grbl_mode` is on, and **milliseconds** when it is
///   off, so its meaning depends on a kernel flag this program cannot see.
///
/// So a whole-second dwell goes out in the dialect's own word (`S` on the Carvera; `P` on
/// GRBL, where it is seconds), and a **sub-second** dwell -- which `S` cannot express at
/// all -- goes out as `G4 P<decimal>`. That is the only case where `P` is used, and that is
/// the reason: at a second or more `S` is immune to `grbl_mode`; below a second `P` is the
/// only spelling that works. A caller on a build that might be reprap-mode must not ask for
/// a sub-second dwell at all.
pub fn dwell(word: &str, seconds: f64) -> String {
    let whole = seconds.is_finite() && (seconds - seconds.round()).abs() < 1e-9;
    if whole {
        format!("G4 {word}{}", seconds.round() as i64)
    } else {
        format!("G4 P{}", feed(seconds))
    }
}

/// Linearise an XY arc into chord endpoints.
///
/// A port of `post.py:49-79` (`arc_to_lines`) including its two edge cases: a full
/// circle (`end == start`) gets a full 2π sweep rather than a zero-length move, and the
/// sweep direction is forced consistent with `clockwise`.
///
/// One deliberate difference: the last chord is snapped to `end` exactly. The angle at
/// `end` only equals it up to floating point, and a machine whose modal position drifts
/// off the commanded endpoint after every arc cuts a discontinuous profile.
pub fn arc_chords(
    start: (f64, f64),
    end: (f64, f64),
    center: (f64, f64),
    clockwise: bool,
    tolerance: f64,
) -> Vec<(f64, f64)> {
    let r = ((start.0 - center.0).powi(2) + (start.1 - center.1).powi(2)).sqrt();
    if !r.is_finite() || r <= tolerance {
        return vec![end];
    }
    let a0 = (start.1 - center.1).atan2(start.0 - center.0);
    let a1 = (end.1 - center.1).atan2(end.0 - center.0);
    let mut sweep = a1 - a0;
    let is_full_circle = ((end.0 - start.0).powi(2) + (end.1 - start.1).powi(2)).sqrt() < 1e-9;
    if is_full_circle {
        sweep = if clockwise {
            -2.0 * std::f64::consts::PI
        } else {
            2.0 * std::f64::consts::PI
        };
    } else if clockwise && sweep >= -1e-9 {
        sweep -= 2.0 * std::f64::consts::PI;
    } else if !clockwise && sweep <= 1e-9 {
        sweep += 2.0 * std::f64::consts::PI;
    }
    let step = 2.0 * (1.0 - tolerance / r).max(0.0).acos();
    let step = if step > 1e-9 {
        step
    } else {
        std::f64::consts::FRAC_PI_2
    };
    let n = ((sweep.abs() / step).max(1.0).ceil() as usize).max(4);
    let mut pts: Vec<(f64, f64)> = (1..=n)
        .map(|i| {
            let a = a0 + sweep * (i as f64) / (n as f64);
            (center.0 + r * a.cos(), center.1 + r * a.sin())
        })
        .collect();
    if let Some(last) = pts.last_mut() {
        *last = end;
    }
    pts
}

/// Modal position. Each axis is known only once the program has commanded it, which is
/// why these are `Option`: a bare `G0 Z25` at the head of a file tells us the height but
/// says nothing about where the table is, and pretending otherwise would silently omit an
/// `X`/`Y` word from the first real move.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Pos {
    x: Option<f64>,
    y: Option<f64>,
    z: Option<f64>,
}

impl Pos {
    fn complete(self) -> Option<[f64; 3]> {
        Some([self.x?, self.y?, self.z?])
    }
}

/// Accumulates blocks and tracks modal state, so unchanged axis words are omitted --
/// `G0 X.. Y..` then `G1 Z..`, the idiom in every machine-proven file.
#[derive(Debug)]
pub struct Emitter {
    out: Vec<String>,
    frame: Frame,
    cur: Option<Pos>,
    // Last XY values actually written, before formatting. A sub-epsilon move
    // updates cur but may omit an axis even across a rounding boundary.
    written_xy: [f64; 2],
    written_z: f64,
    rate: Option<f64>,
    safe_z: f64,
    /// Air cut: every **Z word written** is this much higher than the document commands, mm.
    /// Zero for a cutting program. The modal position below stays the document's, so the
    /// decisions this emitter makes (which axes to name, where a rapid has to split, whether a
    /// move is a plunge) are the cutting program's own: only the number after `Z` moves.
    z_lift: f64,
    /// Which way the spindle turns when it is switched on: `M3` (clockwise) unless the document
    /// says `M4`. It is the document's fact, not the dialect's, so it lives on the one emitter
    /// both dialects share.
    clockwise: bool,
    /// True immediately after a machine-coordinate park (`G53 G0 Z-3`) or an ATC `M6` tool change,
    /// where the spindle is already at the top of machine travel while XY in the work frame is
    /// unknown. The next `rapid_to` must traverse XY first (always naming both X and Y) before
    /// descending Z, rather than dropping Z to `safe_z` at the park/tool-rack XY.
    parked_high: bool,
}

impl Emitter {
    pub fn new(frame: Frame, safe_z: f64) -> Self {
        Emitter {
            out: Vec::new(),
            frame,
            cur: None,
            written_xy: [0.0; 2],
            written_z: 0.0,
            rate: None,
            // `safe_z` arrives as a height above the top of the blank, the way every clearance
            // number in a job is stated; the emitter compares it with the work-frame Z words it
            // writes, so it is mapped once, here, like any other Z.
            safe_z: frame.z(safe_z),
            z_lift: 0.0,
            clockwise: true,
            parked_high: false,
        }
    }

    /// Which way the spindle turns. `true` (the default) is `M3`, clockwise seen from the
    /// spindle; `false` is `M4`. Every program posted before a rotation existed is `M3`, so the
    /// default leaves those files byte-identical.
    pub fn set_clockwise(&mut self, on: bool) {
        self.clockwise = on;
    }

    /// Air cut: lift every Z word this emitter writes by `mm`, and nothing else.
    ///
    /// Set on the one emitter both dialects use, so an air-cut program is rendered by the same
    /// code as the cutting one and differs in the number after every `Z` and in nothing else.
    /// A lift that is not a finite number leaves the program unmoved rather than writing a
    /// `ZNaN` the controller would reject mid-cut.
    pub fn set_z_lift(&mut self, mm: f64) {
        self.z_lift = if mm.is_finite() { mm } else { 0.0 };
    }

    /// The lift this emitter writes Z words with, mm.
    pub fn z_lift(&self) -> f64 {
        self.z_lift
    }

    pub fn push(&mut self, line: impl Into<String>) {
        self.out.push(line.into());
    }

    pub fn comment(&mut self, text: &str) {
        self.out.push(comment(text));
    }

    /// Where the tool is, in **work** coordinates, if all three axes are known.
    pub fn position(&self) -> Option<[f64; 3]> {
        self.cur.and_then(Pos::complete)
    }

    /// Forget where the tool is.
    ///
    /// Used after a block this emitter did not write — a zeroing routine moves the machine with
    /// its own `G38.2`/`G0` lines — so the next rapid names every axis instead of omitting one
    /// the emitter believes is already right.
    pub fn forget_position(&mut self) {
        self.cur = None;
        self.rate = None;
        self.parked_high = false;
    }

    /// Forget XY/Z after a machine-coordinate Z-park (`G53 G0 Z-3`) or an ATC `M6` cycle that
    /// leaves the spindle at the top of machine travel. The next `rapid_to` will traverse XY first
    /// (always emitting both X and Y) while staying at machine park Z, and descend Z only after XY
    /// is over the target.
    /// Forget modal XY (and feed rate) after a tool change while keeping modal Z intact so
    /// 3-axis programs keep their single-block approach while never omitting an X or Y word that
    /// happened to match the previous operation's final coordinate before `M6`.
    pub fn forget_xy(&mut self) {
        if let Some(p) = &mut self.cur {
            p.x = None;
            p.y = None;
        }
        self.rate = None;
        self.parked_high = false;
    }

    pub fn forget_xy_at_park(&mut self) {
        self.cur = None;
        self.rate = None;
        self.parked_high = true;
    }

    /// The modal Z, in work coordinates, if the program has commanded one.
    pub fn z(&self) -> Option<f64> {
        self.cur.and_then(|p| p.z)
    }

    /// The modal feed rate, if one has been commanded.
    pub fn rate(&self) -> Option<f64> {
        self.rate
    }

    pub fn set_safe_z(&mut self, z: f64) {
        self.safe_z = self.frame.z(z);
    }

    /// The number an air cut writes where the cutting program writes a `Z` word for `v`: the
    /// number the cutting program itself states, plus the lift.
    ///
    /// The value is quantised to the micron the file writes *before* the lift is added, so the two
    /// files differ by exactly the lift in their own words. Adding first and rounding once can land
    /// on the far side of a half-micron and print a word a micron away from "the cutting program's
    /// word plus the lift", which is the one property an air cut must not lose.
    fn air_cut_z(&self, v: f64) -> f64 {
        if self.z_lift == 0.0 {
            return v;
        }
        format!("{v:.3}").parse::<f64>().unwrap_or(v) + self.z_lift
    }

    /// `X`/`Y`/`Z` words, only where the value is unknown or actually changes.
    ///
    /// The Z word is the only one an air cut moves: `z_lift` is added to the number written and
    /// to nothing else, so a lifted program keeps every `X`/`Y` word and every modal decision of
    /// the cutting one.
    fn axis_words(&self, x: Option<f64>, y: Option<f64>, z: Option<f64>) -> String {
        let cur = self.cur;
        let mut s = String::new();
        for (letter, new, old, lift) in [
            ("X", x, cur.and_then(|p| p.x), 0.0),
            ("Y", y, cur.and_then(|p| p.y), 0.0),
            ("Z", z, cur.and_then(|p| p.z), self.z_lift),
        ] {
            let Some(v) = new else { continue };
            if old.is_none_or(|o| (o - v).abs() > AXIS_EPS) {
                let word = if lift == 0.0 { v } else { self.air_cut_z(v) };
                let _ = write!(s, " {letter}{}", coord(word));
            }
        }
        s
    }

    fn set_pos(&mut self, x: Option<f64>, y: Option<f64>, z: Option<f64>) {
        let mut p = self.cur.unwrap_or_default();
        if let Some(v) = x {
            if p.x.is_none_or(|o| (o - v).abs() > AXIS_EPS) {
                self.written_xy[0] = v;
            }
            p.x = Some(v);
        }
        if let Some(v) = y {
            if p.y.is_none_or(|o| (o - v).abs() > AXIS_EPS) {
                self.written_xy[1] = v;
            }
            p.y = Some(v);
        }
        if let Some(v) = z {
            if p.z.is_none_or(|o| (o - v).abs() > AXIS_EPS) {
                self.written_z = v;
            }
            p.z = Some(v);
        }
        self.cur = Some(p);
    }

    /// A rapid to an absolute **stock-frame** position.
    ///
    /// If XY changes while the tool is below the safe height -- or while its height is
    /// unknown -- the move is split: lift to `safe_z`, traverse, then descend.
    pub fn rapid_to(&mut self, to: [f64; 3]) {
        let t = self.frame.point(to);
        if self.parked_high {
            self.parked_high = false;
            let across = self.axis_words(Some(t[0]), Some(t[1]), None);
            if !across.is_empty() {
                self.push(format!("G0{across}"));
                self.set_pos(Some(t[0]), Some(t[1]), None);
            }
            let down = self.axis_words(None, None, Some(t[2]));
            if !down.is_empty() {
                self.push(format!("G0{down}"));
                self.set_pos(None, None, Some(t[2]));
            }
            return;
        }
        let cur = self.cur;
        let xy_changed = match (cur.and_then(|p| p.x), cur.and_then(|p| p.y)) {
            (Some(px), Some(py)) => (px - t[0]).abs() > AXIS_EPS || (py - t[1]).abs() > AXIS_EPS,
            _ => true,
        };
        let altitude = cur.and_then(|p| p.z).unwrap_or(f64::NEG_INFINITY);

        if xy_changed && altitude < self.safe_z - AXIS_EPS {
            let lift = self.axis_words(None, None, Some(self.safe_z));
            if !lift.is_empty() {
                self.push(format!("G0{lift}"));
                self.set_pos(None, None, Some(self.safe_z));
            }
            let across = self.axis_words(Some(t[0]), Some(t[1]), None);
            if !across.is_empty() {
                self.push(format!("G0{across}"));
                self.set_pos(Some(t[0]), Some(t[1]), None);
            }
            let down = self.axis_words(None, None, Some(t[2]));
            if !down.is_empty() {
                self.push(format!("G0{down}"));
                self.set_pos(None, None, Some(t[2]));
            }
            return;
        }

        let words = self.axis_words(Some(t[0]), Some(t[1]), Some(t[2]));
        self.set_pos(Some(t[0]), Some(t[1]), Some(t[2]));
        if !words.is_empty() {
            self.push(format!("G0{words}"));
        }
    }

    /// A linear feed move to an absolute **stock-frame** position.
    pub fn feed_to(&mut self, to: [f64; 3], rate: f64) {
        self.feed_to_work(self.frame.point(to), rate);
    }

    /// A linear feed move already in the **work** frame.
    pub fn feed_to_work(&mut self, p: [f64; 3], rate: f64) {
        self.parked_high = false;
        let words = self.axis_words(Some(p[0]), Some(p[1]), Some(p[2]));
        let f = if self.rate.is_none_or(|r| (r - rate).abs() > RATE_EPS) {
            Some(feed(rate))
        } else {
            None
        };
        self.set_pos(Some(p[0]), Some(p[1]), Some(p[2]));
        self.rate = Some(rate);
        match (words.is_empty(), f) {
            // A speed change with no motion is `G1 F<rate>`, the files' own idiom.
            (true, Some(r)) => self.push(format!("G1 F{r}")),
            // A move that changes nothing and costs nothing: emit nothing.
            (true, None) => {}
            (false, Some(r)) => self.push(format!("G1{words} F{r}")),
            (false, None) => self.push(format!("G1{words}")),
        }
    }

    /// Once an arc is linearised, each chord is a G1. Limit its vertical
    /// component using the actual rounded words, including omitted axes.
    pub(crate) fn chord_to_work(
        &mut self,
        to: [f64; 3],
        nominal: f64,
        plunge: Option<f64>,
        explicit_xy: bool,
    ) {
        let mut rate = nominal;
        if let (Some(from), Some(limit)) = (self.position(), plunge.filter(|p| p.is_finite() && *p > 0.0)) {
            if to[2] < from[2] - AXIS_EPS {
                let round = |v| coord(v).parse::<f64>().unwrap_or(v);
                let drop = round(self.written_z) - round(to[2]);
                if drop > 0.0 {
                    let delta = |i: usize| {
                        if explicit_xy || (from[i] - to[i]).abs() > AXIS_EPS {
                            round(to[i]) - round(self.written_xy[i])
                        } else {
                            0.0
                        }
                    };
                    rate = nominal.min(limit * delta(0).hypot(delta(1)).hypot(drop) / drop);
                }
            }
        }
        // Preserve an explicit endpoint even for a collapsed single chord.
        if explicit_xy {
            if let Some(p) = &mut self.cur {
                p.x = None;
                p.y = None;
            }
        }
        self.feed_to_work(to, rate);
    }

    /// A real `G2`/`G3` with `I`/`J` offsets measured from the arc's start.
    ///
    /// `center` is a **stock-frame** XY, like every other coordinate in the document.
    /// Preflight the entire turn before writing either half. Returns false
    /// without advancing modal state if a native block cannot represent it.
    pub fn arc_to(&mut self, to: [f64; 3], center: [f64; 2], clockwise: bool, rate: f64) -> bool {
        let Some(start) = self.position() else {
            return false;
        };
        let end = self.frame.point(to);
        let (cx, cy) = self.frame.xy([center[0], center[1], 0.0]);
        let full = (end[0] - start[0]).hypot(end[1] - start[1]) < 1e-9;
        let opposite = [2.0 * cx - start[0], 2.0 * cy - start[1], (start[2] + end[2]) * 0.5];
        let endpoints = [opposite, end];
        let parts = &endpoints[usize::from(!full)..];
        let round = |x| coord(x).parse::<f64>().unwrap_or(f64::NAN);
        let (x, y) = (round(cx), round(cy));
        let [mut sx, mut sy] = self.written_xy.map(round);
        let mut from = start;
        let mut offsets = [[0.0; 2]; 2];
        for (t, ij) in parts.iter().zip(&mut offsets) {
            let tx = if (t[0] - from[0]).abs() > AXIS_EPS { round(t[0]) } else { sx };
            let ty = if (t[1] - from[1]).abs() > AXIS_EPS { round(t[1]) } else { sy };
            let r0 = (sx - x).hypot(sy - y);
            let r1 = (tx - x).hypot(ty - y);
            // The controller sees rounded endpoints and offsets. Keep both radii
            // within readback precision and never let a short sweep wrap around.
            let cross = (from[0] - cx) * (t[1] - cy) - (from[1] - cy) * (t[0] - cx);
            let posted = (sx - x) * (ty - y) - (sy - y) * (tx - x);
            let dot = (sx - x) * (tx - x) + (sy - y) * (ty - y);
            if (sx == tx && sy == ty)
                || !r0.is_finite() || !r1.is_finite() || r0 == 0.0 || r1 == 0.0
                || (r0 - r1).abs() > 0.0016
                || (dot > 0.0 && cross * posted <= 0.0)
            {
                return false;
            }
            *ij = [x - sx, y - sy];
            (sx, sy) = (tx, ty);
            from = *t;
        }
        for (t, [i, j]) in parts.iter().zip(offsets) {
            let words = self.axis_words(Some(t[0]), Some(t[1]), Some(t[2]));
            let g = if clockwise { "G2" } else { "G3" };
            let mut block = format!("{g}{words} I{} J{}", coord(i), coord(j));
            if self.rate.is_none_or(|r| (r - rate).abs() > RATE_EPS) {
                let _ = write!(block, " F{}", feed(rate));
            }
            self.set_pos(Some(t[0]), Some(t[1]), Some(t[2]));
            self.rate = Some(rate);
            self.push(block);
        }
        true
    }

    /// `M3 S<rpm>` then the spin-up dwell.
    pub fn spindle_on(&mut self, rpm: f64, dwell_word: &str, dwell_s: f64) {
        let word = if self.clockwise { "M3" } else { "M4" };
        self.push(format!("{word} S{}", feed(rpm)));
        self.push(dwell(dwell_word, dwell_s));
    }

    /// `M5` then the spin-down dwell.
    pub fn spindle_off(&mut self, dwell_word: &str, dwell_s: f64) {
        self.push("M5".to_string());
        self.push(dwell(dwell_word, dwell_s));
    }

    /// A bare Z rapid to a **stock-frame** height, for clearance heights the planner does not own.
    pub fn rapid_z(&mut self, z: f64) {
        self.parked_high = false;
        let z = self.frame.z(z);
        if self.z().is_none_or(|p| (p - z).abs() > AXIS_EPS) {
            self.push(format!("G0 Z{}", coord(self.air_cut_z(z))));
            self.set_pos(None, None, Some(z));
        }
    }

    /// Lift Z to at least `z` (stock-frame) if Z is unknown or currently below `z`.
    /// Never descends from a higher clearance (such as `z_change` after a tool change)
    /// right before a machine-coordinate park.
    pub fn rapid_z_up(&mut self, z: f64) {
        if self.parked_high {
            return;
        }
        let z = self.frame.z(z);
        if self.z().is_none_or(|p| p < z - AXIS_EPS) {
            self.push(format!("G0 Z{}", coord(self.air_cut_z(z))));
            self.set_pos(None, None, Some(z));
        }
    }

    /// The program text: lines joined with `\n`, trailing newline, no blank tail.
    pub fn finish(mut self) -> String {
        while self.out.last().is_some_and(|l| l.is_empty()) {
            self.out.pop();
        }
        let mut text = self.out.join("\n");
        text.push('\n');
        text
    }
}