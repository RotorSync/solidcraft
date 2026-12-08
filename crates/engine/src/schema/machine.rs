//! Contracts for the machine-profile commands in `cmd/machine.rs`.
//!
//! A machine is data ([`crate::machine::MachineProfile`]), one JSON file per machine, and these
//! are the three ways to read and choose it: `machine.list` shows what this build has,
//! `machine.get` returns one whole, and `machine.set` makes one the profile the session's jobs
//! are planned for. Every `cam.job` reply also carries the active profile, so a caller — the
//! Manufacture workspace, an MCP client, a script — reads the machine the job will run on from
//! the job itself rather than assuming one.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::machine::MachineProfile;

/// `machine.list` takes no parameters: it lists the profiles this build has.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MachineNoParams {}

/// The parameters of `machine.get`: which profile to return.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MachineGetParams {
    /// The profile's id, as `machine.list` gives it. Omitted, the active profile is returned.
    #[serde(default)]
    pub profile: Option<String>,
}

/// The parameters of `machine.set`.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MachineSetParams {
    /// The profile's id, as `machine.list` gives it.
    pub profile: String,
}

/// One machine in the list: enough to choose between them without reading each one whole.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MachineSummary {
    /// The id `machine.set` takes.
    pub id: String,
    /// The name a person reads.
    pub name: String,
    pub model: String,
    /// `community` or `stock`.
    pub firmware: String,
    /// The marketed work area, `[x, y, z]` mm.
    pub envelope: [f64; 3],
    /// What a job is checked against in Z, mm (the firmware soft limit).
    pub z_check: f64,
    /// The spindle's range, `[min, max]` rpm.
    pub spindle_rpm: [f64; 2],
    /// The largest shank a collet holds, mm.
    pub max_shank_dia: f64,
    /// Rack pockets, T1..T{n}.
    pub atc_slots: u32,
    /// The cutting feed clamp, mm/min.
    pub max_feed_xy: f64,
    /// Whether the session's next job is planned for this profile.
    pub active: bool,
}

/// What `machine.list` returns.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MachineListResult {
    pub machines: Vec<MachineSummary>,
    /// The id of the active profile, so a caller need not scan for `active`.
    pub active: String,
}

/// What `machine.get` returns: the whole profile, and whether it is the active one.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MachineGetResult {
    pub machine: MachineProfile,
    pub active: bool,
}

/// What `machine.set` returns.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MachineSetResult {
    pub machine: MachineProfile,
    /// Whether the session moved to a different profile (false when it was already on this one).
    pub changed: bool,
    /// Whether a CAM job was kept and re-pointed at this profile. A profile switch never discards
    /// the job: it either re-points it or refuses and leaves the job where it was.
    pub job_kept: bool,
}
