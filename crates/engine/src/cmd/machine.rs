//! The machine-profile commands: which machine a CAM job is planned for, and what that machine
//! allows.
//!
//! A profile ([`crate::machine`]) is data — one JSON file per machine — so the commands here
//! choose between profiles and report them; they do not carry machine knowledge of their own.
//! `machine.set` is the only one that changes anything, and it changes it for the session: a
//! job created afterwards is planned for that machine, checked against its envelope, spindle,
//! ATC and feed clamp, and posted with its firmware's dialect.
//!
//! The job a session already holds is re-checked before the switch instead of being dropped
//! silently: a job the new machine cannot run — a tool number its ATC does not have, a depth
//! past its envelope — makes `machine.set` refuse and say which profile field it broke, rather
//! than throw away work because the operator looked at another machine.

use serde::Serialize;
use serde_json::Value;

use crate::cmd::cam as cam_cmd;
use crate::cmd::CommandSpec;
use crate::machine::{self, MachineProfile};
use crate::params::bad;
use crate::schema::machine::{
    MachineGetParams, MachineGetResult, MachineListResult, MachineNoParams, MachineSetParams, MachineSetResult, MachineSummary,
};
use crate::schema::{output_schema_for, TypedContract};
use crate::{EngineError, Result, Session};

const LIST_CONTRACT: TypedContract<MachineNoParams> = TypedContract::new();
const GET_CONTRACT: TypedContract<MachineGetParams> = TypedContract::new();
const SET_CONTRACT: TypedContract<MachineSetParams> = TypedContract::new();

/// The commands of the machine profile.
pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machine.list", "Machines", crate::checked!("machine.list", list))
        .at("MANUFACTURE", "SETUP")
        .icon("list")
        .noundo()
        .contract(&LIST_CONTRACT)
        .output(output_schema_for::<MachineListResult>)
        .params(
            "no parameters → every machine profile this build has, each with its envelope, spindle range, largest \
             shank, rack pockets and feed clamp, and which one is active",
        ),
    CommandSpec::new("machine.get", "Machine Profile", crate::checked!("machine.get", get))
        .at("MANUFACTURE", "SETUP")
        .icon("inspect")
        .noundo()
        .contract(&GET_CONTRACT)
        .output(output_schema_for::<MachineGetResult>)
        .params(
            "profile?: the id to read (default: the active one) → the whole profile: envelope and the Z travel the \
             firmware permits, spindle range and collets, feed clamp and what is explicitly unknown, the ATC and its \
             firmware (tool ceiling, `M6` operands, which collet change the firmware drops), tool-length and probing \
             conventions and the G-code dialect; an id this build does not have is refused, naming the ones it does",
        ),
    CommandSpec::new("machine.set", "Set Machine", crate::checked!("machine.set", set))
        .at("MANUFACTURE", "SETUP")
        .icon("settings")
        .noundo()
        .contract(&SET_CONTRACT)
        .output(output_schema_for::<MachineSetResult>)
        .params(
            "profile: the id to plan the session's jobs for → makes it the active machine and re-points the job in \
             this session at it; refused when that job could not run on the machine, naming the profile field it \
             breaks (a tool no collet holds, a tool number the ATC does not have, a depth past the envelope, a feed \
             past the clamp), so the switch never strands work",
        ),
];

fn parse<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value) -> Result<T> {
    serde_json::from_value(p.clone()).map_err(|e| EngineError::BadParams { cmd: cmd.to_string(), msg: e.to_string() })
}

fn to_value<T: Serialize>(v: T) -> Result<Value> {
    serde_json::to_value(v).map_err(|e| EngineError::Other(format!("could not describe the machine profile: {e}")))
}

/// The profile this session plans its next job for: the job's own when it has one (they are
/// kept in step by [`set`]), else the one `machine.set` chose, else the build's default.
pub fn active(s: &Session) -> Result<MachineProfile> {
    if let Some(job) = &s.cam {
        return Ok(job.machine.clone());
    }
    if let Some(p) = &s.cam_machine {
        return Ok(p.clone());
    }
    machine::profile(machine::DEFAULT_PROFILE).map_err(EngineError::Other)
}

fn summary(p: &MachineProfile, active: &str) -> MachineSummary {
    MachineSummary {
        id: p.id.clone(),
        name: p.name.clone(),
        model: p.model.clone(),
        firmware: p.firmware.as_str().to_string(),
        envelope: [p.envelope.x, p.envelope.y, p.envelope.z],
        z_check: p.envelope.z_check,
        spindle_rpm: [p.spindle.min_rpm, p.spindle.max_rpm],
        max_shank_dia: p.spindle.max_shank_dia,
        atc_slots: p.atc.slots,
        max_feed_xy: p.feeds.max_feed_xy,
        active: p.id == active,
    }
}

fn list(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "machine.list";
    let _: MachineNoParams = parse(CMD, p)?;
    let active = active(s)?;
    let all = machine::catalogue().map_err(EngineError::Other)?;
    let machines = all.iter().map(|m| summary(m, &active.id)).collect();
    to_value(MachineListResult { machines, active: active.id })
}

fn get(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "machine.get";
    let q: MachineGetParams = parse(CMD, p)?;
    let active = active(s)?;
    let wanted = match &q.profile {
        Some(id) => machine::profile(id).map_err(|e| bad(CMD, e))?,
        None => active.clone(),
    };
    let is_active = wanted.id == active.id;
    to_value(MachineGetResult { machine: wanted, active: is_active })
}

fn set(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "machine.set";
    let q: MachineSetParams = parse(CMD, p)?;
    let wanted = machine::profile(&q.profile).map_err(|e| bad(CMD, e))?;
    // The job this session holds must still be runnable on the machine being chosen: a switch
    // that would strand it is refused here rather than at the first toolpath or at export.
    if let Some(job) = &s.cam {
        cam_cmd::check_job(&wanted, job).map_err(|v| bad(CMD, format!("the CAM job in this session cannot run on `{}`: {v}", wanted.id)))?;
    }
    let before = active(s)?;
    let changed = before.id != wanted.id;
    s.cam_machine = Some(wanted.clone());
    let job_kept = if let Some(job) = &mut s.cam {
        job.machine.clone_from(&wanted);
        job.setup.machine.clone_from(&wanted.id);
        true
    } else {
        false
    };
    to_value(MachineSetResult { machine: wanted, changed, job_kept })
}

#[cfg(test)]
#[path = "machine_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests;
