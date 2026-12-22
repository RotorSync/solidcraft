//! The zeroing routine: the probing block at the head of a program that measures the work
//! zero and writes it into the controller with `G10 L2`.
//!
//! A job's zero is a point on the part — a corner, a face, a bore's axis, the 4th axis's
//! centreline — and until now the operator found it by eye and typed it into the controller.
//! This module writes the moves that find it with the wireless probe instead, and ends with the
//! one line that makes the machine agree: `G10 L2 P0 …`.
//!
//! ## What the controller actually does (verified in the firmware, not assumed)
//!
//! Every rule below cites Makera's own source. Both firmware trees are in
//! `~/solidcraft-refs/carvera/_raw/`; Austin's machine runs **Community 2.2.0c**
//! (`CARVERA_SPEC.md` §2), and where stock and Community differ the difference is called out
//! because it decided the code.
//!
//! * **`G38.2 X/Y/Z` words are deltas, not targets.** `ZProbe::probe_XYZ`
//!   (`Carvera_Community_Firmware/src/modules/tools/zprobe/ZProbe.cpp:590-640`) hands the
//!   letters straight to `Robot::delta_move` (`src/modules/robot/Robot.cpp:1950-1981`), which
//!   *adds* them to the current machine position. LinuxCNC's `G38.2 X10` means "probe to X=10";
//!   here it means "probe 10 mm further in X". So every probe move is a signed distance in
//!   machine space, and the number after the axis **is** the maximum travel — the bound the
//!   card asked for. `G53` cannot be used with `G38.2` either: `GcodeDispatch.cpp:193-217`
//!   accepts only `G0`/`G1` after it and prints `ok - Invalid G53` otherwise.
//! * **A hit reports and stores the position.** On contact the move stops,
//!   `reset_position_from_current_actuator_position()` runs, `[PRB:x,y,z:1]` is printed and
//!   `Robot::last_probe_position` is set. A move that reaches its full travel *without* contact
//!   prints `[PRB:…:0]` and then **`ALARM: Probe fail` and halts the machine** (subcodes 2 and
//!   4). A probe that is already triggered before a move aborts and halts
//!   (`Error:ZProbe triggered before move`). That is the error path the bound buys: a routine
//!   that would have run off the end of the stock stops the machine instead.
//! * **The hit is read back as a machine position.** There is no `#5061` register: the
//!   position lives in `last_probe_position` (no G-code accessor). But right after the move the
//!   machine position *is* the contact point, and Community firmware exposes
//!   `#5021`/`#5022`/`#5023` = machine X/Y/Z (`Gcode.cpp:230-300`). So each hit is captured with
//!   `#101=#5021` and friends.
//! * **G-code variables and arithmetic exist on 2.2.0c, and not on stock.** Community
//!   `Gcode::evaluate_expression` (`Gcode.cpp:170-620`) implements `[ ]`, `#n`, `+ - * / mod ^`,
//!   comparisons and `and/or/xor/nor`; the stock `Gcode.h` has no variable API at all. That is
//!   what lets the centres be computed in the program: `G10 L2 P0 X[[#101+#102]/2]`. On a stock
//!   machine the same routine would have to print the hits and let the operator type the centre,
//!   which is the interactive v1 the card allows.
//! * **`G10 L2 P<n>` is the absolute form**: the words are the machine coordinates at which work
//!   zero sits (`Robot.cpp:644-751`). `G10 L20` is the touch-off form ("this point is <val>")
//!   and is what the firmware's own `M495.3` emits (`ATCHandler.cpp:1621`). This module writes
//!   **`L2`**, because the arithmetic that produces a centre already has the machine coordinate
//!   and because 2.2.0c refuses `L20 … Z` while a probe is uncalibrated — the same halt a
//!   `M495 X Y` raises ("Probe not calibrated") — which would make the Z routine impossible to
//!   run at all.
//! * **`Z` carries the tool length, not the position.** `mcs2wcs` subtracts `tool_offset`
//!   (`Robot.cpp:525-529`), and `#2000` is the stored TLO (`Gcode.cpp:212`), so a Z zero written
//!   from a probe hit is `#5023 - #2000` — exactly what `Robot::set_current_wcs_by_mpos` does
//!   for the firmware's own centre routines (`Robot.cpp:560-590`).
//! * **`M493.2 T0` declares a hand-loaded probe with no motion**; `M6 T0` fetches it from rack
//!   position 0 and calibrates it like any other tool (`ATCHandler.cpp:2119-2146`,
//!   `CARVERA_SPEC.md` §5a). The probe must be calibrated for a Z zero to mean anything, which
//!   is what `M6 T0` — or `M491` after hand-loading — provides.
//!
//! ## What the block looks like
//!
//! All four routines are the same three parts, so an operator reads one and knows the rest:
//!
//! 1. **stand clear** of the face the model expects, by [`Zeroing::gap`] mm — and no more than
//!    [`Zeroing::travel`] mm of motion is ever commanded, so a face that is further away than
//!    `travel - gap` stops the machine instead of the probe;
//! 2. **probe**, at [`Zeroing::feed`] (the firmware's own probing feed is 60 mm/min,
//!    `ATCHandler.cpp:1761`), then **retract**;
//! 3. **write the zero** with one `G10 L2`, which is the only line an operator has to trust.
//!
//! The routine runs before the first tool change, so the spindle never turns while the probe is
//! in the collet.

use crate::emit::{comment, coord, feed as feed_word, Frame};
use crate::model::{trim_num, Zeroing};
use crate::PostError;

/// Show the operator what the block will do, in the terms a bound is argued in.
fn head(z: &Zeroing) -> Vec<String> {
    vec![
        comment(&format!("probe :: zeroing {}", z.title())),
        comment(&format!(
            "probe :: feed {} mm/min, at most {} mm of travel a hit, {} mm clear of the expected face",
            feed_word(z.feed),
            coord(z.travel),
            coord(z.gap)
        )),
        comment(
            "probe :: the spindle does not turn in this block; keep hands out of the machine until it \
             reaches the first tool change",
        ),
    ]
}

/// Render a zeroing routine, in **work** coordinates: `frame` maps the routine's stock-frame
/// points through the job's own zero, so the numbers the block writes are the numbers the
/// cutting moves after it are in.
///
/// Refuses (rather than emits) a routine whose bounds do not hold: a feed past
/// [`MAX_PROBE_FEED_MM_MIN`], a travel past [`MAX_PROBE_TRAVEL_MM`], a gap the travel cannot
/// cover, a probe tip that does not fit the bore, a rotary index that is not half a turn.
pub fn render(z: &Zeroing, frame: &Frame) -> Result<Vec<String>, PostError> {
    render_with_park(z, frame, &crate::model::Rotary::default())
}

pub(crate) fn render_with_park(z: &Zeroing, frame: &Frame, park: &crate::model::Rotary) -> Result<Vec<String>, PostError> {
    z.check()?;
    let kind = z.kind.trim().to_ascii_lowercase();
    let mut out = head(z);
    out.extend(["M5".into(), "G4 S3".into()]);
    // `M493.2 T<slot>` is the hand-loaded declaration: no axis motion, no probing, no ATC cycle.
    // `M6 T<slot>` is the alternative that fetches the probe from the rack (and measures it);
    // never the other way round, because an ATC cycle on a machine whose probe is already in the
    // collet is a crash, and a declaration on a machine that expects the rack is a lie.
    if z.declare.trim().eq_ignore_ascii_case("atc") {
        out.push(format!("M6 T{}", z.slot));
        out.push(comment(&format!(
            "probe :: T{} fetched from the rack; it is measured on the setter, so its length is known",
            z.slot
        )));
    } else {
        out.push(format!("M493.2 T{}", z.slot));
        out.push(comment(&format!(
            "probe :: M493.2 T{} declares the hand-loaded probe: no motion, no probing. \
             If its length was never measured, run M491 first — a Z zero from an unmeasured probe is \
             the length of the error",
            z.slot
        )));
    }
    match kind.as_str() {
        "corner" => corner(z, frame, &mut out),
        "face" => face(z, frame, &mut out),
        "bore" => centre(z, frame, &mut out, false),
        "boss" => centre(z, frame, &mut out, true),
        "rotary" => rotary(z, frame, park, &mut out),
        other => Err(PostError::BadZeroing(format!(
            "`{other}` is not a zeroing routine this post writes: corner, face, bore, boss or rotary"
        ))),
    }?;
    Ok(out)
}

/// How far one axis's stand-off point is from the zero, and which way the probe travels.
///
/// `side` is the direction the *stand-off* is on: `-1` for a face the probe approaches from the
/// low side (the blank's bottom-left), `+1` for the high side.
fn stand_off(zero: f64, side: f64, reach: f64, gap: f64) -> f64 {
    zero + side * (reach + gap)
}

/// `#<reg><sign><value>` — the machine coordinate of the zero, given the hit at `reg` and the
/// distance from the tip's centre to the zero.
fn offset_expr(reg: &str, delta: f64) -> String {
    if delta < 0.0 {
        format!("#{reg}{}", coord(delta))
    } else {
        format!("#{reg}+{}", coord(delta))
    }
}

/// The relative move `G91 G0 <axis><mm>`.
fn jog(axis: &str, mm: f64) -> String {
    format!("G91 G0 {axis}{}", coord(mm))
}

/// One `G38.2` at the routine's feed: `<axis><signed travel>`.
fn probe_line(axis: &str, mm: f64, feed: f64) -> String {
    format!("G38.2 {axis}{} F{}", coord(mm), feed_word(feed))
}

/// Capture a machine coordinate into a register: `#101=#5021`.
fn capture(reg: &str, system: u32) -> String {
    format!("#{reg}=#{system}")
}

/// **corner** — the two faces that meet at the corner, X and Y.
///
/// The probe stands off the corner by the tip radius plus the gap, travels along each face's
/// normal, then corrects each hit by the ball radius and subtracts the face's programmed
/// work coordinate. This preserves the cutting origin even at the opposite corner.
fn corner(z: &Zeroing, frame: &Frame, out: &mut Vec<String>) -> Result<(), PostError> {
    let r = z.tip / 2.0;
    let (sx, sy) = z.corner_sides();
    let at = frame.point(z.at);
    // The commanded coordinate tracks the ball centre. Keep the full
    // requested clearance below the ball on both approaches and the exit.
    let clear = coord(at[2] + r + z.clearance);
    let (x0, y0) = (stand_off(at[0], sx, r, z.gap), stand_off(at[1], sy, r, z.gap));

    out.push(comment(&format!(
        "probe :: corner {} — the {} and {} faces, one hit each",
        z.corner, if sx < 0.0 { "-X" } else { "+X" }, if sy < 0.0 { "-Y" } else { "+Y" }
    )));
    out.push(format!("G90 G0 Z{clear}"));
    out.push(format!("G0 X{} Y{}", coord(x0), coord(at[1] - sy * (r + z.gap))));
    out.push(format!("G0 Z{}", coord(at[2] + z.work_z)));
    // X: travel toward the face (`-sx`), capture, retract away from it (`+sx`).
    out.push(probe_line("X", -sx * z.travel, z.feed));
    out.push(capture("101", 5021));
    out.push(jog("X", sx * z.retract));
    // Cross the corner above stock, then descend outside Y with X inset.
    out.push(format!("G90 G0 Z{clear}"));
    out.push(format!("G0 X{} Y{}", coord(at[0] - sx * (r + z.gap)), coord(y0)));
    out.push(format!("G0 Z{}", coord(at[2] + z.work_z)));
    out.push(probe_line("Y", -sy * z.travel, z.feed));
    out.push(capture("102", 5022));
    out.push(jog("Y", sy * z.retract));
    out.push(format!("G90 G0 Z{clear}"));
    // Both zeroes in one write, so the WCS does not move under a move that is still to come.
    out.push(format!(
        "G10 L2 P{} X[{}] Y[{}]",
        z.wcs,
        offset_expr("101", -sx * r - at[0]),
        offset_expr("102", -sy * r - at[1])
    ));
    out.push(comment("probe :: the measured faces locate the job origin; Z is left as it was"));
    Ok(())
}

/// **face** — Z only, at a stated XY: the touch-off every job needs after a clamp change.
fn face(z: &Zeroing, frame: &Frame, out: &mut Vec<String>) -> Result<(), PostError> {
    let r = z.tip / 2.0;
    let at = frame.point(z.at);
    out.push(comment(&format!(
        "probe :: face — Z at X{} Y{}, one hit",
        coord(at[0]),
        coord(at[1])
    )));
    out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
    out.push(format!("G0 X{} Y{}", coord(at[0]), coord(at[1])));
    out.push(format!("G0 Z{}", coord(at[2] + z.gap)));
    out.push(probe_line("Z", -z.travel, z.feed));
    out.push(capture("101", 5023));
    out.push(jog("Z", z.retract));
    out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
    // `#2000` is the stored tool length: `mcs2wcs` subtracts it, so the zero does too.
    out.push(format!("G10 L2 P{} Z[#101{}-#2000]", z.wcs, offset_expr_terms(-r)));
    out.push(comment("probe :: Z0 is the probed face; X and Y are left as they were"));
    Ok(())
}

/// **bore** / **boss** — four hits, opposed pairs, the centre is their midpoint.
///
/// A bore is probed from inside, moving out; a boss from outside, moving in. Either way the two
/// hits of a pair straddle the centre by the same amount, so the midpoint is the axis and the
/// tip radius cancels exactly — which is why the block writes no radius into the centre.
fn centre(z: &Zeroing, frame: &Frame, out: &mut Vec<String>, boss: bool) -> Result<(), PostError> {
    let r = z.tip / 2.0;
    let radius = z.diameter / 2.0;
    let at = frame.point(z.at);
    let pz = at[2] + z.work_z;
    // Inside a bore the tip starts `gap` short of the wall; outside a boss it starts `gap` clear
    // of the surface. Both then travel `gap` to the touch.
    let stand = if boss { radius + r + z.gap } else { radius - r - z.gap };
    // Which way the first hit of each pair travels. A bore is probed from inside, so the tip moves
    // *out* toward the wall (`+travel`); a boss from outside, so it moves *in* (`-travel`). Getting
    // this backwards on a boss drives the probe away from the part and alarms on every hit.
    let out_dir = if boss { -1.0 } else { 1.0 };
    out.push(comment(&format!(
        "probe :: {} — Ø{} {} mm from the centre, four hits, centre is the midpoint of each opposed pair",
        if boss { "boss" } else { "bore" },
        trim_num(z.diameter),
        trim_num(radius)
    )));
    out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
    if boss {
        // A boss has material at its centre: the descent happens at the first stand-off, never
        // over the middle of the part.
        out.push(format!("G0 X{} Y{}", coord(at[0] + stand), coord(at[1])));
        out.push(format!("G0 Z{}", coord(pz)));
    } else {
        out.push(format!("G0 X{} Y{}", coord(at[0]), coord(at[1])));
        out.push(format!("G0 Z{}", coord(pz)));
        out.push(format!("G0 X{}", coord(at[0] + stand)));
    }

    // +X pair: probe toward the wall, capture; retract away from it.
    out.push(probe_line("X", out_dir * z.travel, z.feed));
    out.push(capture("101", 5021));
    out.push(jog("X", -out_dir * z.retract));
    // -X: cross the bore at depth (it is air) or lift over the boss (it is not).
    if boss {
        out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
        out.push(format!("G0 X{}", coord(at[0] - stand)));
        out.push(format!("G0 Z{}", coord(pz)));
    } else {
        out.push(format!("G90 G0 X{}", coord(at[0] - stand)));
    }
    out.push(probe_line("X", -out_dir * z.travel, z.feed));
    out.push(capture("102", 5021));
    out.push(jog("X", out_dir * z.retract));

    // +Y pair, the same shape.
    if boss {
        out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
        out.push(format!("G0 X{} Y{}", coord(at[0]), coord(at[1] + stand)));
        out.push(format!("G0 Z{}", coord(pz)));
    } else {
        out.push(format!("G90 G0 X{} Y{}", coord(at[0]), coord(at[1] + stand)));
    }
    out.push(probe_line("Y", out_dir * z.travel, z.feed));
    out.push(capture("103", 5022));
    out.push(jog("Y", -out_dir * z.retract));
    if boss {
        out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
        out.push(format!("G0 Y{}", coord(at[1] - stand)));
        out.push(format!("G0 Z{}", coord(pz)));
    } else {
        out.push(format!("G90 G0 Y{}", coord(at[1] - stand)));
    }
    out.push(probe_line("Y", -out_dir * z.travel, z.feed));
    out.push(capture("104", 5022));
    out.push(jog("Y", out_dir * z.retract));
    out.push(format!("G90 G0 Z{}", coord(at[2] + z.clearance)));
    out.push(format!(
        "G10 L2 P{} X[[#101+#102]/2] Y[[#103+#104]/2]",
        z.wcs
    ));
    out.push(comment(
        "probe :: X0 Y0 are the midpoint of the two hits in each axis; the tip radius cancels",
    ));
    Ok(())
}

/// Measure +Z and +Y at opposite indices. Park in machine coordinates
/// before every rotation, including the initial orientation and return.
fn rotary(z: &Zeroing, frame: &Frame, park: &crate::model::Rotary, out: &mut Vec<String>) -> Result<(), PostError> {
    let r = z.tip / 2.0;
    let (ry, rz) = (z.radius[0], z.radius[1]);
    let [x, y, depth] = frame.point(z.at);
    let axis = &z.axis;
    let clear = format!("G0 Z{}", coord(depth + z.clearance));
    let index = |out: &mut Vec<String>, a: f64| {
        out.push("G90".into());
        out.push(format!("G53 G0 Z{}", coord(park.park_z)));
        out.push(format!("G53 G0 Y{}", coord(park.safe_y)));
        out.push(format!("G0 {axis}{}", trim_num(a)));
    };
    for (a, top, side) in [(0., "101", "102"), (z.index_deg, "103", "104")] {
        index(out, a);
        out.push(format!("G0 X{} Y{}", coord(x), coord(y)));
        out.push(format!("G0 Z{}", coord(depth + rz + r + z.gap)));
        out.push(probe_line("Z", -z.travel, z.feed));
        out.push(capture(top, 5023));
        out.push(jog("Z", z.retract));
        out.push("G90".into());
        out.push(clear.clone());
        out.push(format!("G0 Y{}", coord(y + ry + r + z.gap)));
        out.push(format!("G0 Z{}", coord(depth)));
        out.push(probe_line("Y", -z.travel, z.feed));
        out.push(capture(side, 5022));
        out.push(jog("Y", z.retract));
    }
    index(out, 0.);
    // `#<a0>+#<a180>` over two, less the blank radius and the tip radius; `#2000` for Z.
    out.push(format!(
        "G10 L2 P{} Y[[#102+#104]/2{}] Z[[#101+#103]/2{}-#2000]",
        z.wcs,
        offset_expr_terms(-(ry + r)),
        offset_expr_terms(-(rz + r))
    ));
    out.push(comment(&format!(
        "probe :: Y0 Z0 are the axis centreline: midpoint less the {} mm blank radius and the {} mm \
         tip radius; {axis} is back at 0",
        trim_num(ry),
        trim_num(r)
    )));
    Ok(())
}

/// A trailing `+1.588` / `-1.588` for an expression that has already been opened with `[`.
fn offset_expr_terms(delta: f64) -> String {
    if delta < 0.0 {
        format!("{}", coord(delta))
    } else {
        format!("+{}", coord(delta))
    }
}

/// The most a probe may be fed, mm/min.
///
/// The firmware's own probing feed is 60 mm/min (`ATCHandler.cpp:1761`, `atc.probe.slow_rate`)
/// and its fast probe rate 300 (`zprobe.fast_feedrate 5` mm/s). Anything at or above the fast
/// rate is a move that stops late: the probe is a spring stylus and the overshoot is the part.
pub const MAX_PROBE_FEED_MM_MIN: f64 = 300.0;

/// The furthest a single probe hit may travel, mm.
///
/// The firmware's own 3-axis routine bounds X and Y at 35 mm (`ATCHandler.cpp:1629`), which is
/// long enough to reach into a vise jaw. This post is stricter: a zeroing routine probes near a
/// feature the model already knows about, so a hit that needs more than 25 mm means the blank is
/// not where the job says it is and the machine should stop rather than find out.
pub const MAX_PROBE_TRAVEL_MM: f64 = 25.0;

impl Zeroing {
    /// The sides of the corner, as `(x, y)`: `-1` where the stand-off is on the low side.
    pub fn corner_sides(&self) -> (f64, f64) {
        let key: String = self.corner.to_ascii_lowercase().chars().filter(char::is_ascii_alphanumeric).collect();
        match key.as_str() {
            "frontright" | "bottomright" => (1.0, -1.0),
            "backleft" | "topleft" => (-1.0, 1.0),
            "backright" | "topright" => (1.0, 1.0),
            _ => (-1.0, -1.0),
        }
    }

    /// Which axes the routine writes a zero for.
    ///
    /// This is what the `G10 L2` line names, and nothing else: a corner writes X and Y and leaves
    /// Z where the operator put it; a face writes Z alone; a centre writes both of its plane's
    /// axes; the rotary writes Y and Z (the axis centreline, X being along the axis).
    pub fn want_axes(&self) -> &'static [&'static str] {
        match self.kind.trim().to_ascii_lowercase().as_str() {
            "face" => &["z"],
            "rotary" => &["y", "z"],
            "bore" | "boss" => &["x", "y"],
            _ => &["x", "y"],
        }
    }

    /// The one-line description: what the block finds, in the operator's words.
    pub fn title(&self) -> String {
        match self.kind.trim().to_ascii_lowercase().as_str() {
            "corner" => format!("corner {}", self.corner),
            "face" => "face (Z only)".to_string(),
            "bore" => format!("bore centre Ø{}", trim_num(self.diameter)),
            "boss" => format!("boss centre Ø{}", trim_num(self.diameter)),
            "rotary" => format!("rotary centre at A{}", trim_num(self.index_deg)),
            other => other.to_string(),
        }
    }

    /// Check against the current blank at export too, including restored jobs.
    pub fn check_stock(&self, size: [f64; 3]) -> Result<(), PostError> {
        self.check_corner_stock(size)?;
        // These dimensions also enter G10. Inflating a radius for clearance
        // would move the measured centreline by the same amount.
        if self.kind.trim().eq_ignore_ascii_case("rotary") {
            for (radius, span) in self.radius.iter().zip(&size[1..]) {
                if !span.is_finite() || !radius.is_finite() || (radius - span / 2.).abs() > 1e-6 {
                    return Err(PostError::BadZeroing("rotary radii must match half the physical blank width and height".into()));
                }
            }
        }
        Ok(())
    }

    pub fn check_corner_stock(&self, size: [f64; 3]) -> Result<(), PostError> {
        if self.kind.trim().eq_ignore_ascii_case("corner") {
            let (sx, sy) = self.corner_sides();
            let inset = self.tip / 2. + self.gap;
            if !self.at.iter().all(|v| v.is_finite()) || (self.at[0] - sx * size[0] / 2.).abs() > 1e-6
                || (self.at[1] - sy * size[1] / 2.).abs() > 1e-6
                || self.at[2].abs() > 1e-6 || self.work_z <= -size[2] || self.work_z >= 0.
                || size[0].min(size[1]) <= inset + 0.001 || self.wcs != 0
            {
                return Err(PostError::BadZeroing("corner must match the stock, touch inside both edges and update the active WCS".into()));
            }
        }
        Ok(())
    }

    /// Refuse a routine whose numbers cannot be honest.
    ///
    /// These are the acceptance criteria of the card, in code: the slow feed, the maximum travel
    /// that errors rather than crashes, the retract after each hit, and a stand-off the bound can
    /// actually cover.
    pub fn check(&self) -> Result<(), PostError> {
        let bad = |why: String| Err(PostError::BadZeroing(why));
        if !self.feed.is_finite() || self.feed <= 0.0 || self.feed > MAX_PROBE_FEED_MM_MIN {
            return bad(format!(
                "a probe fed at {:.1} mm/min is not a probe: the firmware's own probing feed is 60, \
                 and this post writes at most {MAX_PROBE_FEED_MM_MIN:.0} — a faster hit stops too \
                 late and the overshoot is the part",
                self.feed
            ));
        }
        if !self.travel.is_finite() || self.travel <= 0.0 || self.travel > MAX_PROBE_TRAVEL_MM {
            return bad(format!(
                "a probe hit of {:.3} mm is not bounded: this post writes at most \
                 {MAX_PROBE_TRAVEL_MM:.0} mm of travel per hit, so a face that is not there stops \
                 the machine (ALARM: Probe fail) instead of the probe",
                self.travel
            ));
        }
        if !self.gap.is_finite() || self.gap <= 0.0 || self.gap >= self.travel {
            return bad(format!(
                "the probe stands {:.3} mm clear and travels at most {:.3} mm: the gap has to be \
                 shorter than the travel, or every hit reaches its bound and the machine alarms \
                 before the face is touched. The travel beyond the gap is how far the job's zero \
                 may be wrong",
                self.gap, self.travel
            ));
        }
        if !self.retract.is_finite() || self.retract <= 0.0 || self.retract > self.travel {
            return bad(format!(
                "the retract after a hit is {:.3} mm: it has to be more than nothing and no more \
                 than the travel it undoes ({:.3} mm)",
                self.retract, self.travel
            ));
        }
        if !self.tip.is_finite() || self.tip <= 0.0 || self.tip > 10.0 {
            return bad(format!(
                "the probe tip is {:.3} mm across: a wireless probe's stylus is 1-6 mm and the card \
                 it writes is read at the tip radius, so this is refused rather than guessed",
                self.tip
            ));
        }
        if !self.clearance.is_finite() || self.clearance <= self.gap + 1.0 {
            return bad(format!(
                "the clearance {:.3} mm above the zero is not clear of the {:.3} mm stand-off: the \
                 probe could not start the routine above the part",
                self.clearance, self.gap
            ));
        }
        if !self.work_z.is_finite() || self.work_z <= -10.0 || self.work_z >= 10.0 {
            return bad(format!(
                "the probing height {:+.3} mm is outside the 10 mm below the zero a side face may be \
                 probed at: deeper is the shank, not the tip",
                self.work_z
            ));
        }
        let kind = self.kind.trim().to_ascii_lowercase();
        if kind == "corner" && self.clearance <= self.tip / 2. + 0.001 {
            return bad("corner clearance must exceed the stylus radius, including coordinate rounding".into());
        }
        if kind == "bore" || kind == "boss" {
            if !self.diameter.is_finite() || self.diameter <= 0.0 {
                return bad(format!(
                    "a {kind} needs the diameter it is: {:.3} mm is not one",
                    self.diameter
                ));
            }
            let reach = self.diameter / 2.0 - self.tip / 2.0;
            if kind == "bore" && reach <= self.gap {
                return bad(format!(
                    "a Ø{} bore with a Ø{} tip leaves {:.3} mm between the bore wall and the tip's \
                     edge, which the {:.3} mm stand-off alone spends: the probe would start against \
                     the wall. Reduce the gap or probe a bigger hole",
                    trim_num(self.diameter),
                    trim_num(self.tip),
                    reach,
                    self.gap
                ));
            }
            if kind == "boss" && self.travel < self.gap + 0.001 {
                return bad(format!(
                    "a boss hit travels at most {:.3} mm from {:.3} mm clear, so it would reach the \
                     surface and stop: raise the travel",
                    self.travel, self.gap
                ));
            }
        }
        if kind == "rotary" {
            if !matches!(self.axis.as_str(), "A" | "B" | "C") {
                return bad("rotary axis must be exactly A, B or C".into());
            }
            if self.index_deg.abs() != 180.0 {
                return bad(format!(
                    "the rotary routine indexes {:.3}°: only half a turn puts the opposite face where \
                     the first one was, which is what makes the midpoint the axis",
                    self.index_deg
                ));
            }
            if !self.radius[0].is_finite() || self.radius[0] <= 0.0 || !self.radius[1].is_finite() || self.radius[1] <= 0.0 {
                return bad(format!(
                    "the blank's half-size about the axis is {:?} mm in Y and Z: both have to be more \
                     than nothing for the stand-off to sit outside the part",
                    self.radius
                ));
            }
            // The first move of a rotary routine descends onto the top face from above the part, so
            // the clearance has to clear the part, not only the stand-off.
            if self.clearance <= self.radius[1] + self.tip / 2.0 + self.gap + 1.0 {
                return bad(format!(
                    "the clearance {:.3} mm above the axis is not above the part, whose top is \
                     {:.3} mm up and whose probe stands {:.3} mm clear of it: a lift that starts \
                     inside the part is a rapid into it",
                    self.clearance,
                    self.radius[1],
                    self.gap
                ));
            }
            if self.gap <= 0.001 || self.travel - self.gap <= 0.001 {
                return bad("rotary stand-off and search must clear the blank after coordinate rounding".into());
            }
        }
        if !matches!(
            kind.as_str(),
            "corner" | "face" | "bore" | "boss" | "rotary"
        ) {
            return bad(format!(
                "`{kind}` is not a zeroing routine this post writes: corner, face, bore, boss or rotary"
            ));
        }
        // The Carvera wireless probe (slot T0) is Z-only: lateral X/Y probing snaps the probe.
        // Only Z-face probing is allowed with T0; XY routines require the wired 3D probe (e.g. T999990).
        if self.slot != 0 && !crate::calibration::wired(self.slot) {
            return Err(PostError::BadZeroing("expected T0 or a reserved Community 3D probe number".into()));
        }
        if self.slot == 0 && kind != "face" {
            return bad(format!(
                "the Carvera wireless probe (T0) is Z-only and cannot run `{kind}` X/Y probing; \
                 use `kind: \"face\"` for Z zeroing, or mount the wired 3D probe (`slot: 999990`) for lateral probing"
            ));
        }
        Ok(())
    }
}