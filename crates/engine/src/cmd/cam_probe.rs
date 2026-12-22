//! The probing routine a job runs before its first cut: what the wireless probe finds, how the
//! program says so, and what the operator does about it.
//!
//! One command, `cam.probe`, and one answer shared by three readers: the job (`cam.job`), the
//! program (`cam.gcode.export`) and the setup sheet (`cam.sheet`). The routine's *arithmetic* is
//! written in exactly one place — the post crate's [`zeroing`](cam_post::zeroing::render) — so the
//! `G10 L2` an operator reads in the file is the `G10 L2` this module reports, character for
//! character, and the sheet cannot describe a routine the program does not run.
//!
//! The verified firmware facts behind every number here are in the post crate's `zeroing` module
//! documentation: `G38.2`'s letters are deltas, a hit that reaches its bound prints
//! `ALARM: Probe fail` and halts, `#5021`-`#5023` are the machine position the hit left,
//! `#2000` is the stored tool length, and `G10 L2` is the absolute form that survives an
//! uncalibrated probe where `G10 L20 … Z` would halt.

use serde_json::Value;
use solidcraft_doc::cam::CamProbe;

use crate::cmd::cam::CamJob;
use crate::cmd::CommandSpec;
use crate::params::bad;
use crate::schema::cam::{CamProbeParams, CamProbeView};
use crate::schema::output_schema_for;
use crate::{EngineError, Result, Session};

/// The default probe tip, mm: the wireless probe's own stylus, and what the firmware's `M495.3`
/// assumes when it is not told (`ATCHandler.cpp:1610`, `tool_dia = 3.175`).
pub const DEFAULT_TIP_MM: f64 = 3.175;

/// The rack position the wireless probe lives at: T0, beside T1..T6.
pub const PROBE_SLOT: i64 = 0;

/// What the job asks the probe to find, resolved from the plain numbers the document stores.
///
/// This is the document's own record — the routine's parameters, not its result — and it is what
/// the post is handed. `None` is a job with no routine, whose program carries no probe block.
pub fn block(job: &CamJob) -> Option<cam_post::Zeroing> {
    let p = &job.setup.probe;
    if p.is_default() {
        return None;
    }
    let at_stock = at_in_stock(job, p);
    Some(cam_post::Zeroing {
        kind: p.kind.trim().to_ascii_lowercase(),
        corner: corner_name(p),
        at: at_stock,
        diameter: p.diameter,
        radius: p.radius,
        work_z: p.work_z,
        gap: p.gap,
        travel: p.travel,
        feed: p.feed,
        retract: p.retract,
        clearance: p.clearance,
        tip: p.tip,
        declare: p.declare.clone(),
        slot: p.slot,
        index_deg: p.index_deg,
        axis: p.axis.clone(),
        wcs: p.wcs,
    })
}

/// Apply the same gates to new routines and restored ones, including at export.
pub(crate) fn checked_block(job: &CamJob) -> std::result::Result<Option<cam_post::Zeroing>, String> {
    let Some(b) = block(job) else { return Ok(None) };
    // Even a T0 face touch captures #5023 and writes Z[#101-#2000].
    if job.machine.firmware != crate::machine::Firmware::Community {
        return Err("register arithmetic in zeroing requires Community firmware. Clear the routine and use stock-safe Z probing.".into());
    }
    b.check().and_then(|()| b.check_stock(job.stock.size)).map_err(|e| e.to_string())?;
    if b.kind == "rotary" {
        let axis = [job.rotary_axis_y(), job.rotary_axis_z()];
        if !b.at.iter().all(|v| v.is_finite()) || b.at[0].abs() >= job.stock.size[0] / 2.
            || (b.at[1] - axis[0]).abs() > 1e-6 || (b.at[2] - axis[1]).abs() > 1e-6
        {
            return Err("rotary probing must start on the nominal axis within the blank length".into());
        }
        if let Some(blank) = job.blank_section() {
            // An off-axis cylinder gives chords, not diameters. A bar still
            // presents flat faces, provided both hits are reachable at both indexes.
            if !blank.is_bar() {
                if blank.centre != [0., 0.] {
                    return Err("centre the round blank before rotary zeroing".into());
                }
                if (job.stock.size[1] - job.stock.size[2]).abs() > 1e-6
                    || (blank.width - blank.height).abs() > 1e-6
                {
                    return Err("round rotary stock must have equal Y and Z dimensions".into());
                }
            }
            for angle in [0., b.index_deg] {
                let section = blank.at(angle);
                for ([lo, hi], radius) in [section.y, section.z].into_iter().zip(b.radius) {
                    let distance = radius + b.gap - hi;
                    if lo >= -0.001 || hi <= 0.001 || distance <= 0.001 || distance >= b.travel - 0.001 {
                        return Err(format!("rotary approach or search is unsafe for the physical blank at {angle} degrees"));
                    }
                }
            }
        }
    }
    Ok(Some(b))
}

/// The zeroing block's point, in the stock frame the program's coordinates are in.
fn at_in_stock(job: &CamJob, p: &CamProbe) -> [f64; 3] {
    let at = p.at.unwrap_or_else(|| default_point(job, p));
    [at[0] - job.frame.centre.x, at[1] - job.frame.centre.y, at[2] - job.frame.top]
}

/// The corner the routine probes, defaulted, in the one canonical spelling (`front_left`).
fn corner_name(p: &CamProbe) -> String {
    solidcraft_doc::cam::CamCorner::parse(&p.corner)
        .unwrap_or(solidcraft_doc::cam::CamCorner::FrontLeft)
        .token()
        .to_string()
}

/// Where the routine walks out from when the operator named no point: the job's own zero (which is
/// the point the routine is there to confirm), else the part's centre.
fn default_point(job: &CamJob, p: &CamProbe) -> [f64; 3] {
    let kind = p.kind.trim().to_ascii_lowercase();
    let zero = job.origin.at;
    match kind.as_str() {
        // A corner is a blank corner, whose own point is the job's zero when the origin is one.
        "corner" => zero,
        // A face's Z at the stated XY, or the centre of the face the origin names.
        "face" => [zero[0], zero[1], zero[2]],
        "rotary" => rotary_point(job),
        _ => zero,
    }
}

// Probe midway along the stock, away from the chuck-end origin. The
// expected centreline is independent of the selected work zero.
fn rotary_point(job: &CamJob) -> [f64; 3] {
    [job.frame.centre.x, job.frame.centre.y + job.rotary_axis_y(), job.frame.top + job.rotary_axis_z()]
}

/// The one line of the routine that sets the zero, as the program writes it — `""` for a job with
/// no routine.
///
/// Read out of the rendered block rather than rebuilt, so the sheet, the view and the SD card
/// cannot disagree about the arithmetic.
fn zero_line(job: &CamJob, setup: u8, block: &cam_post::Zeroing) -> String {
    let [x, y, z] = job.setup_zero(setup).zero;
    let frame = cam_post::emit::Frame { dx: -x, dy: -y, dz: -z };
    cam_post::zeroing::render(block, &frame)
        .ok()
        .and_then(|lines| lines.into_iter().find(|l| l.starts_with("G10 L2")))
        .unwrap_or_default()
}

/// The job's probing routine, as `cam.job` and the sheet report it.
pub fn view(job: &CamJob) -> CamProbeView {
    view_for_setup(job, 0)
}

pub(crate) fn view_for_setup(job: &CamJob, setup: u8) -> CamProbeView {
    let p = &job.setup.probe;
    let block = checked_block(job);
    let at = p.at.unwrap_or_else(|| default_point(job, p));
    let (kind, label, axes) = match block.as_ref() {
        Ok(None) => ("none".to_string(), "no probing — the zero is set by hand".to_string(), Vec::new()),
        Err(reason) => (p.kind.clone(), format!("Zeroing refused. {reason}"), Vec::new()),
        Ok(Some(b)) => (
            b.kind.clone(),
            b.title(),
            b.want_axes().iter().map(|a| a.to_string()).collect(),
        ),
    };
    let zero_line = block.ok().flatten().map(|b| zero_line(job, setup, &b)).unwrap_or_default();
    CamProbeView {
        kind,
        label,
        corner: corner_name(p),
        at,
        in_stock: at_in_stock(job, p),
        diameter: p.diameter,
        radius: p.radius,
        feed: p.feed,
        travel: p.travel,
        gap: p.gap,
        tip: p.tip,
        declare: if p.declare.trim().is_empty() { "hand".to_string() } else { p.declare.clone() },
        slot: p.slot,
        index_deg: p.index_deg,
        axes,
        steps: steps(job, setup, p, &zero_line),
        if_it_fails: if zero_line.is_empty() { Vec::new() } else { if_it_fails(job, setup) },
        zero_line,
    }
}

/// The routine in the operator's language, one step per line: the same sequence the program runs,
/// so a routine whose automated run is skipped can be driven by hand from this list.
fn steps(job: &CamJob, setup: u8, p: &CamProbe, zero_line: &str) -> Vec<String> {
    if zero_line.is_empty() {
        return Vec::new();
    }
    let kind = p.kind.trim().to_ascii_lowercase();
    let mut out = Vec::new();
    out.push(match p.declare.trim().to_ascii_lowercase().as_str() {
        "atc" => format!(
            "Fit the wireless probe: `M6 T{}` fetches it from rack position {} (the machine measures it on the setter, so its length is known).",
            p.slot, p.slot
        ),
        _ => format!(
            "Fit the {} in the collet by hand. The program's `M493.2 T{}` only tells the controller that tool T{} is in the spindle — it moves nothing. If its length has never been measured, probe the setter (`M491`) before this routine, or every Z below is out by that length.",
            if p.slot == 0 { "wireless probe" } else { "wired 3D probe" },
            p.slot,
            p.slot
        ),
    });
    out.push(format!(
        "Home the machine (`G28.2`) and check the probe is alive (`M492.3`). The program's probing move is a delta from wherever the spindle is, so an unhomed machine has no origin to count from."
    ));
    out.push(format!(
        "Probe feed {} mm/min, and no single hit travels more than {} mm: the probe stands {} mm clear of the face the model expects, so this routine tolerates the zero being up to {:.3} mm out before the machine stops with `ALARM: Probe fail`.",
        num(p.feed),
        num(p.travel),
        num(p.gap),
        (p.travel - p.gap).max(0.0)
    ));
    match kind.as_str() {
        "corner" => {
            let (sx, sy) = corner_sides(&corner_name(p));
            out.push(format!(
                "Two hits: one toward the {} face, one toward the {} face, both {} mm below the blank's top. The post compensates the tip radius ({} mm) and the corner displacement from the cutting origin.",
                if sx < 0.0 { "-X" } else { "+X" },
                if sy < 0.0 { "-Y" } else { "+Y" },
                num(-p.work_z),
                num(p.tip / 2.0)
            ));
        }
        "face" => {
            let at = at_in_stock(job, p);
            let zero = job.setup_zero(setup).zero;
            out.push(format!(
                "One hit straight down onto the face at X{} Y{}. The machine prints `[PRB:…:1]` when it touches. That surface is `Z0`.",
                num(at[0] - zero[0]),
                num(at[1] - zero[1])
            ));
        }
        "bore" => out.push(format!(
            "Four hits inside a Ø{} hole, {} mm below the surface: out along +X, then -X, then +Y, then -Y. The centre is the midpoint of each opposed pair, so the tip's radius cancels exactly.",
            num(p.diameter),
            num(-p.work_z)
        )),
        "boss" => out.push(format!(
            "Four hits outside a Ø{} boss, {} mm below the surface: in along -X, then +X, then -Y, then +Y, lifting clear between hits so the probe never crosses the boss at depth. The centre is the midpoint of each opposed pair.",
            num(p.diameter),
            num(-p.work_z)
        )),
        "rotary" => out.push(format!(
            "The 4th axis turns to A0, probes the top face and the +Y face, turns to A{} with the probe lifted clear in Z and Y (the `R` approach), and probes the same two directions again. The axis centre is the midpoint of the two top hits and of the two +Y hits, less the blank's {} mm half-height and the {} mm tip radius.",
            num(p.index_deg),
            num(p.radius[1]),
            num(p.tip / 2.0)
        )),
        _ => {}
    }
    out.push(format!(
        "The program's last line of the block writes the zero: `{}`. The cutting moves after it are in that zero — there is nothing to type into the controller.",
        zero_line
    ));
    if !job.origin.default && kind != "corner" {
        out.push(format!(
            "Check the programmed zero for this setup. {}.",
            job.setup_zero_sentence(setup)
        ));
    }
    out.push(
        "A good hit prints `[PRB:<axis>:1]`; the routine captures the machine position it stopped at from the probe registers (`#5021` X, `#5022` Y, `#5023` Z). No print, no contact — let the move finish and read the line after it.".to_string(),
    );
    out
}

/// What stops the routine, in the words the controller prints, and what to do about it.
fn if_it_fails(job: &CamJob, setup: u8) -> Vec<String> {
    vec![
        "`ALARM: Probe fail` — a hit reached its full travel without touching anything. The face is not where the model says it is, or the part has moved. Nothing is broken: the machine stopped. Jog to the part, check the measurement (the setup places zero ".to_string()
            + &job.zero_note(setup)
            + "), re-zero the job if the part really is elsewhere, and run again. Do not increase `travel` to make it reach.",
        "`Error:ZProbe triggered before move` — the probe was already touching when the move began. The spindle is sitting on the part, or the probe is shorted. Lift Z clear by hand, then run again.".to_string(),
        "`ERROR: Probe not calibrated` — the firmware refused a Z zero because the probe's length was never measured on the setter. This build's `G10 L2` path does not raise it, but `M495` and `M495.3` do: calibrate the probe (`M491` with the probe in the collet, or `M6 T0` on an ATC machine) before running a routine that sets Z.".to_string(),
        "`ERROR: Machine has not been homed` — every probing routine in this firmware refuses an unhomed machine, because a delta from an unknown position is a move into the fixture. Home, then run again.".to_string(),
        "Nothing printed and no motion — the machine is paused or in an alarm. Clear it (`M999`), home, and run again.".to_string(),
    ]
}

/// `-X`/`-Y` (`-1`) or `+X`/`+Y` (`+1`) for a corner's two stand-off sides — read from the one
/// corner type the sheet, the job file and every command parameter share.
fn corner_sides(corner: &str) -> (f64, f64) {
    let signs = solidcraft_doc::cam::CamCorner::parse(corner)
        .unwrap_or(solidcraft_doc::cam::CamCorner::FrontLeft)
        .signs();
    (signs[0], signs[1])
}

/// A number with its trailing zeros off, for prose and program alike.
fn num(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".to_string() } else { s.to_string() }
}

/// `cam.probe`: what the wireless probe is sent to find before the first cut.
fn set_probe(s: &mut Session, v: &Value) -> Result<Value> {
    const CMD: &str = "cam.probe";
    let q: CamProbeParams =
        serde_json::from_value(v.clone()).map_err(|e| EngineError::BadParams { cmd: CMD.to_string(), msg: e.to_string() })?;
    crate::cmd::cam::ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other(
            "there is no CAM job to give a probing routine to: run `cam.job.create` first".to_string(),
        ));
    };
    let mut setup = job.setup.clone();
    setup.machine.clone_from(&job.machine.id);
    if q.clear || q.kind.as_deref().map(str::trim).is_some_and(|k| k.eq_ignore_ascii_case("none")) {
        setup.probe = CamProbe::default();
        let job = crate::cmd::cam::plan_setup(s, &setup, Some(job.machine.clone()), CMD)?;
        s.cam = Some(job);
        crate::cmd::cam::job_changed(s);
        crate::cmd::cam::write_setup(s);
        return crate::cmd::cam::job_value(s);
    }
    // The routine's numbers, taken from the job when the caller names none: the defaults are the
    // post's own, and a caller that names one number does not restate the rest.
    let base = cam_post::Zeroing::default();
    let kind = q
        .kind
        .as_deref()
        .map(str::trim)
        .filter(|k| !k.is_empty())
        .ok_or_else(|| bad(CMD, "nothing to probe: name what to find — `corner`, `face`, `bore`, `boss` or `rotary` — or `clear: true` to remove the routine".to_string()))?
        .to_ascii_lowercase();
    if !matches!(kind.as_str(), "corner" | "face" | "bore" | "boss" | "rotary") {
        return Err(bad(
            CMD,
            format!("`{kind}` is not something this probe routine finds: corner, face, bore, boss or rotary (or `clear: true` to remove it)"),
        ));
    }
    // A corner probes a blank corner, so the job's origin has to be one — otherwise the routine
    // would measure a point the program does not call zero, which is the failure mode the card
    // names: the probe finds one thing and the cut is in another.
    if kind == "corner" && job.origin.kind != "stock_corner" {
        return Err(bad(
            CMD,
            format!(
                "a corner routine measures the blank's corner, but this job's zero is {}: give the job a corner origin (`cam.job.origin {{kind: \"stock_corner\"}}`) or probe what the zero actually is",
                job.origin.label
            ),
        ));
    }
    let at = q.at.unwrap_or(match kind.as_str() {
        "corner" => corner_point(job, q.corner.as_deref().unwrap_or("front_left")),
        "rotary" => rotary_point(job),
        _ => job.origin.at,
    });
    // A bore's or a boss's diameter: the operator's number, else the picked hole's own.
    let diameter = match (kind.as_str(), q.diameter) {
        ("bore" | "boss", Some(d)) => d,
        ("bore" | "boss", None) => hole_diameter(job).ok_or_else(|| {
            bad(
                CMD,
                "a bore or boss routine needs the diameter it is measuring: give `diameter`, or make the job's origin a hole (`cam.job.origin {hole: …}`) so it can be read off the model".to_string(),
            )
        })?,
        _ => 0.0,
    };
    // At 0 and 180 degrees the physical spans are the blank's Y and Z
    // dimensions, even for a bar whose tallest indexed face is at 90 degrees.
    let radius = q.radius.unwrap_or_else(|| {
        if kind == "rotary" {
            [job.stock.size[1] / 2., job.stock.size[2] / 2.]
        } else {
            [job.part_size[1] / 2., job.part_size[2] / 2.]
        }
    });
    if q.corner.as_deref().is_some_and(|name| !name.trim().is_empty() && solidcraft_doc::cam::CamCorner::parse(name).is_none()) {
        return Err(bad(CMD, "unknown stock corner"));
    }
    if q.axis.as_deref().is_some_and(|a| !matches!(a, "A" | "B" | "C")) {
        return Err(bad(CMD, "rotary axis must be exactly A, B or C"));
    }
    let probe = CamProbe {
        kind: kind.clone(),
        corner: {
            let c = q.corner.as_deref().unwrap_or("").trim();
            solidcraft_doc::cam::CamCorner::parse(c).unwrap_or(solidcraft_doc::cam::CamCorner::FrontLeft).token().to_string()
        },
        at: Some(at),
        diameter,
        radius,
        work_z: q.work_z.unwrap_or(base.work_z),
        gap: q.gap.unwrap_or(base.gap),
        travel: q.travel.unwrap_or(base.travel),
        feed: q.feed.unwrap_or(base.feed),
        retract: q.retract.unwrap_or(base.retract),
        // The rotary lift is measured from the axis, independent of the work zero.
        clearance: q.clearance.unwrap_or_else(|| {
            let datum = if kind == "rotary" { job.rotary_axis_z() } else { job.origin.zero[2] };
            job.settings.safe_z - datum
        }),
        tip: q.tip.unwrap_or_else(|| rack_probe_tip(job)),
        declare: q.declare.clone().unwrap_or_else(|| "hand".to_string()).to_ascii_lowercase(),
        slot: q.slot.unwrap_or(PROBE_SLOT),
        index_deg: q.index_deg.unwrap_or(base.index_deg),
        axis: q.axis.clone().unwrap_or_else(|| base.axis.clone()),
        wcs: q.wcs.unwrap_or(base.wcs),
    };
    if probe.slot != 0 && (job.machine.id != crate::machine::DEFAULT_PROFILE || !cam_post::calibration::wired(probe.slot)) {
        return Err(bad(
            CMD,
            format!("probe slot {} is invalid: use 0 for the wireless Z probe or 999990 for the wired 3D probe", probe.slot),
        ));
    }
    if probe.declare != "hand" && probe.declare != "atc" {
        return Err(bad(
            CMD,
            format!(
                "`{}` is not a way to get the probe into the collet: `hand` writes `M493.2 T0` (declare it, no motion) and `atc` writes `M6 T0` (fetch it from the rack)",
                probe.declare
            ),
        ));
    }
    setup.probe = probe;
    // Planned before anything is written: a routine the post would refuse leaves the job alone.
    let job = crate::cmd::cam::plan_setup(s, &setup, Some(job.machine.clone()), CMD)?;
    checked_block(&job).map_err(|e| bad(CMD, format!("the routine is refused: {e}")))?;
    s.cam = Some(job);
    crate::cmd::cam::job_changed(s);
    crate::cmd::cam::write_setup(s);
    crate::cmd::cam::job_value(s)
}

/// The blank corner the routine stands off, in the model, mm.
fn corner_point(job: &CamJob, corner: &str) -> [f64; 3] {
    let (sx, sy) = corner_sides(&corner.trim().to_ascii_lowercase());
    let size = job.stock.size;
    let f = &job.frame;
    [f.centre.x + sx * size[0] / 2.0, f.centre.y + sy * size[1] / 2.0, f.top]
}

/// The picked hole's diameter, from the face's loops, mm — the number a bore routine stands off by.
fn hole_diameter(job: &CamJob) -> Option<f64> {
    let hole = job.setup.origin.hole?;
    let index = usize::try_from(hole.checked_sub(1)?).ok()?;
    let area = job.loops.area(index);
    (area > 0.0).then(|| 2.0 * (area / std::f64::consts::PI).sqrt())
}

/// The tip diameter of the probe in the rack's T0 position, mm, when the rack models one.
fn rack_probe_tip(job: &CamJob) -> f64 {
    job.tools
        .iter()
        .find(|t| t.number == PROBE_SLOT)
        .map_or(job.machine.probe.tip_mm, |t| t.tool.diameter)
}

mod calibration;

pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.probe.plan", "Plan Probe Calibration", crate::checked!("cam.probe.plan", calibration::plan))
        .contract(&crate::schema::TypedContract::<crate::schema::cam::ProbePlanParams>::new())
        .output(output_schema_for::<crate::schema::cam::ProbePlanReply>)
        .noundo(),
    CommandSpec::new("cam.probe.solve", "Solve Probe Calibration", crate::checked!("cam.probe.solve", calibration::solve))
        .contract(&crate::schema::TypedContract::<crate::schema::cam::ProbeSolveParams>::new())
        .output(output_schema_for::<crate::schema::cam::ProbeSolveReply>)
        .noundo(),
    CommandSpec::new("cam.probe", "Probe Work Zero", crate::checked!("cam.probe", set_probe))
    .at("MANUFACTURE", "SETUP")
    .icon("measure")
    .contract(&PROBE_CONTRACT)
    .output(output_schema_for::<crate::schema::cam::CamJobResult>)
    .params(
        "Community firmware required for register zeroing. kind?: corner | face | bore | boss | rotary | none — a corner's two faces, Z at a \
         stated XY, a bore's or boss's centre from four hits, the 4th axis's centreline from a face at A0 and its opposite \
         at A180, or `none` to remove the routine; corner?: front_left | front_right | back_left | back_right (the \
         same words the sheet prints; `bottom_*`/`top_*` are read as aliases); at?: the \
         point in the model (a face's XY, a bore's nominal centre, a rotary's nominal centreline; default: the job's own \
         zero); diameter?: a bore's or boss's nominal diameter (default: the picked hole's); radius?: must match the rotary blank's \
         half-size about the axis, [y, z]; work_z?: how far below the zero the side faces are probed; gap?: how far clear of \
         the expected face the probe stands; travel?: the most one hit may travel — the bound that stops the machine \
         instead of the probe; feed?: probing feed mm/min (default 60, the firmware's own); retract?: mm after each hit; \
         clearance?: lift above the datum, measured below the ball for corners; tip?: the probe tip's diameter (default: the rack's T0 \
         probe); declare?: hand | atc — `M493.2 T0` (no motion) or `M6 T0` (fetch from the rack); index_deg?: the rotary \
         index (default 180); axis?: the rotary axis letter; wcs?: the work coordinate system to write (0 = current); \
         clear?: true removes the routine → sets the routine, re-plans the job, and returns the job with the routine's \
         label, its one `G10 L2` line, the operator's steps and what each controller error means; refuses a feed past the \
         probe's own fast rate, a travel past 25 mm, a stand-off the travel cannot cover, a tip that does not fit the bore, \
         a corner routine on a job whose zero is not a corner",
    )];

const PROBE_CONTRACT: crate::schema::TypedContract<CamProbeParams> = crate::schema::TypedContract::new();

#[cfg(test)]
#[path = "cam_probe_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests;