//! Machine profiles: the machine a CAM job is planned for, as data.
//!
//! A "machine" used to be one post name. Nothing knew the Carvera's envelope, spindle, ATC or
//! firmware, so nothing could refuse a shank no collet holds, a cut deeper than the firmware's
//! Z soft limit, or a feed Makera's own post clamps. A profile is one JSON file per machine
//! ([`catalogue`]), embedded from `crates/engine/machines/`, selected per job
//! ([`crate::cmd::machine`]) and then read by
//!
//! 1. this module's own checks, which refuse work before a toolpath is planned,
//! 2. `cam.gcode.export`, which configures the post from it — the arc spelling the profile
//!    posts, and the probing block it asks for,
//! 3. `cam.job`, whose reply carries the active profile so the Manufacture workspace draws the
//!    machine the job will actually run on instead of assuming one.
//!
//! Every number comes from `/home/austin/solidcraft-refs/carvera/CARVERA_SPEC.md`, which cites
//! Makera's own Fusion post, the controller firmware and the community firmware for each one.
//! Nothing is guessed: a quantity the spec calls UNKNOWN is `None` here and named in
//! [`MachineProfile::unknowns`], because a plausible invention (the Carvera Air's acceleration,
//! say) is exactly the kind of number a CAM job must not silently run on.
//!
//! The firmware differences that change what a job may contain are fields, not prose:
//! [`Atc::slots`] with [`Atc::max_tool_number`] (stock firmware ALARMs above T6, Community
//! turns T7 upwards into manual changes), [`AtcOperands`] (whether `M6` understands
//! `S`/`R`/`H`/`C` at all) and [`Atc::collet_change_max_index`] (2.2.0c drops an `S6` change
//! silently, so no profile may claim to change to the 8 mm collet).

use std::collections::BTreeMap;
use std::fmt;
use std::sync::OnceLock;

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// The profile a job uses when nothing names one: Austin's own machine, a Carvera C1 on the
/// Community firmware.
pub const DEFAULT_PROFILE: &str = "carvera_c1";

/// How far a number may sit from a limit and still be that limit, mm: JSON carries 3.175
/// exactly, but a caller computing a shank from inches must not be refused for its last bit.
const TOL: f64 = 1e-6;

/// The profile files this build ships, by file name, embedded so a wasm build has them too.
const PROFILE_FILES: [(&str, &str); 2] =
    [("carvera_c1.json", include_str!("../machines/carvera_c1.json")), ("carvera_c1_stock.json", include_str!("../machines/carvera_c1_stock.json"))];

/// The firmware build a profile describes. The two differ in what a job may ask for, not only
/// in how it is spelled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Firmware {
    /// The Carvera-Community fork (Austin runs 2.2.0c with the `carvcomMtc` post mode).
    Community,
    /// `MakeraInc/CarveraFirmware` as shipped.
    Stock,
}

impl Firmware {
    pub fn as_str(self) -> &'static str {
        match self {
            Firmware::Community => "community",
            Firmware::Stock => "stock",
        }
    }
}

/// One machine, as the engine, the post and the UI read it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MachineProfile {
    /// The id `machine.set` and `cam.job.create` take, e.g. `carvera_c1`.
    pub id: String,
    /// What the profile list shows a person.
    pub name: String,
    /// The machine model the numbers belong to. A profile never covers two models: the Air's
    /// 300 × 200 × 130 mm envelope and its own rates must not be applied to a C1.
    pub model: String,
    /// Which firmware build the controller runs.
    pub firmware: Firmware,
    /// The post this profile is posted with: `carvera` or `grbl`.
    pub post: String,
    /// Where the numbers came from, for the person reading the profile.
    pub source: String,
    pub envelope: Envelope,
    /// Axis travel in machine coordinates: home is 0 and the work volume lies in
    /// `[-x, 0] × [-y, 0] × [-z, 0]`.
    pub travel: Travel,
    pub bed: Bed,
    /// Distance between the spindle and the gantry, mm: the highest safe-Z plane that fits.
    pub gantry_clearance: f64,
    pub spindle: Spindle,
    pub feeds: Feeds,
    pub atc: Atc,
    pub tool_length: ToolLength,
    pub probe: Probe,
    /// The 4th axis, when this machine has one. `None` — a 3-axis machine, and every profile
    /// written before a rotary existed — refuses a rotary job by name rather than inventing a
    /// centre for it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary: Option<Rotary>,
    pub dialect: Dialect,
    /// The quantities no source publishes, by their dotted field name, with why. A `None` field
    /// is named here; it is never replaced by a plausible-looking number.
    #[serde(default)]
    pub unknowns: BTreeMap<String, String>,
}

/// The work area a job must fit in, mm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Envelope {
    /// The marketed work area, mm (Carvera C1: 360).
    pub x: f64,
    /// The marketed work area, mm (240).
    pub y: f64,
    /// The marketed work area, mm (140). Makera's own number; the firmware permits less.
    pub z: f64,
    /// What a job is checked against, mm: the firmware soft limit, 135 on a C1 even though
    /// Makera markets 140. A cut past it trips a soft limit mid-job, with the tool in the stock.
    pub z_check: f64,
}

/// Firmware soft limits, mm, as distances from home (0): the volume is negative.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Travel {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// The mounting plate, mm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Bed {
    pub x: f64,
    pub y: f64,
    /// The plate's tapped holes, as Makera lays them out.
    ///
    /// Empty for a machine whose plate nobody has measured: a drawing then shows a plate with no
    /// holes rather than hole positions invented from the pitch of a grid.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<BedHole>,
    /// The two L-bracket anchors the controller's zero entry is written against.
    ///
    /// `None` on a machine whose plate has no published anchor positions: the post and the sheet
    /// then print no anchor offsets at all rather than a plausible-looking number the operator
    /// would type into the controller. See [`Anchors`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub anchors: Option<Anchors>,
}

/// Makera's two L-bracket anchor positions on the plate, mm in the plate's own frame (X right, Y
/// away from the operator, origin at the plate's front-left corner).
///
/// These are the datum the Carvera's task dialog calls "anchor 1" and "anchor 2": the machine
/// stores their **machine** coordinates (`coordinate.anchor1_x/y`, `coordinate.anchor2_offset_x/y`)
/// and the operator's zero entry is the X/Y distance **from** one of them. The controller adds that
/// offset to the anchor it holds, so the number the operator needs is a distance in plate
/// coordinates — which is what this carries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Anchors {
    /// Where the numbers came from, printed nowhere: the profile's own record.
    pub source: String,
    /// The anchors, in the controller's own numbering (1 then 2).
    pub points: Vec<AnchorPoint>,
}

/// One anchor: Makera's number for it, which corner of the plate it is, and its inside corner in
/// plate coordinates, mm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AnchorPoint {
    /// The controller's number: 1 is the front-left bracket, 2 the middle one.
    pub id: u32,
    /// Which corner of the plate, in the sheet's words: `front-left`, `middle`.
    pub corner: String,
    /// The bracket's inside corner, mm from the plate's front-left corner: the point the work
    /// stock is pushed against.
    pub x: f64,
    pub y: f64,
}

/// One tapped hole in the plate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BedHole {
    /// The hole's label on the plate, e.g. `P3`.
    pub id: String,
    /// Centre, mm from the plate's front-left corner: X to the right, Y away from the operator.
    pub x: f64,
    pub y: f64,
    /// Bore diameter, mm.
    pub d: f64,
    /// Makera's own marking of the hole: `grid`, `anchor1` or `anchor2`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub t: String,
    /// A hole a two-sided job may pin into: the flip turns the blank about the line through two of
    /// them, so both sides of the part are cut against one machine frame.
    #[serde(default)]
    pub dowel: bool,
}

/// The spindle, and what it can hold.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Spindle {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_compliance_um_per_n: Option<f64>,
    /// The lowest speed worth commanding, rpm. The firmware raises anything below the
    /// configured `spindle.min_rpm` silently, which changes the chipload a job was planned for,
    /// so a job below this is refused rather than quietly raised.
    pub min_rpm: f64,
    /// The highest speed, rpm. Above it the firmware clamps silently, for the same reason.
    pub max_rpm: f64,
    /// Motor input power, W. **The check's ceiling is a share of this**: `cam.verify` prices each
    /// operation's cut (`ap × ae × vf × kc / 60 000`) against `cam_verify::POWER_SHAFT_SHARE` of it
    /// — 0.8, because the drive and motor lose
    /// their share between the wall and the flutes — and refuses a pass at 100 % of that, warns at
    /// 80 %. It is a **continuous** limit and not a torque curve: no torque-vs-rpm curve, continuous
    /// rating or load limit is published for the C1 (`unknowns.spindle.torque_curve`), so the watts
    /// bound what a pass averages and say nothing about a second of peak.
    pub power_w: f64,
    /// Whether the spindle reports its speed back (the C1 does; the Air does not).
    pub closed_loop: bool,
    /// The holder family: `makera_quick_change`, never `er11`.
    pub tool_holder: String,
    /// The largest shank any collet holds, mm (8.0).
    pub max_shank_dia: f64,
    /// The spindle's own temperature alarm, °C.
    pub max_temp_c: f64,
    /// The collets the machine has, by their `S` index.
    pub collets: Vec<Collet>,
    /// The nose and holder above the tool's exit, mm, when the machine has been measured.
    ///
    /// A collision check that knows only the widest collet models the holder as a peg of that
    /// diameter — a Ø8 mm peg on a C1 — where the machine has a Ø16.6 mm collet collar and a
    /// 41.6 × 41.8 mm cartridge boss behind it. On a 4th-axis job that is the geometry most
    /// likely to meet the part, so the profile carries what the machine's own model measures.
    /// `None` on a machine nobody has measured: the check then falls back to the collet bore and
    /// says so in its `limits`, rather than inventing a nose.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder: Option<Holder>,
}

/// The spindle's nose and the holder behind it, measured above the tool's exit, mm.
///
/// The tool exits the spindle at a bore; everything above that point is machine, not tool. The
/// sections are listed bottom to top from that exit, so a section's `from` is how far above the
/// tool's own end it stands — the check adds the tool's overall length to place it.
///
/// Two kinds of section, because one radius cannot describe this machine: a **disc** for a body
/// of revolution about the tool axis (the nose chamfer and the collet collar), and a **rectangle**
/// centred on or off that axis (the square cartridge boss, the head block). A disc drawn round
/// the axis at the widest corner of the boss would claim a Ø59 mm exclusion zone where the machine
/// has flats, and one round the head's far corner a Ø197 mm one — a check that flags every job and
/// is then forced past.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Holder {
    /// Where the numbers came from: the model they were sliced from, in the words of whoever
    /// measured them.
    pub source: String,
    /// The sections above the tool exit, bottom to top, mm.
    pub sections: Vec<HolderSection>,
    /// The bore the tool passes through at the nose, mm, when the model shows one. Carried as a
    /// fact about the machine, never used to bound the collision path: the tool is inside it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit_bore_dia: Option<f64>,
    /// What no source settles about these numbers, in the same voice as [`MachineProfile::unknowns`].
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unknowns: Vec<String>,
}

/// One section of the holder above the tool exit, mm: a disc about the tool axis or a rectangle.
///
/// Exactly one of `radius` and `half` is set — [`MachineProfile::problem`] refuses a profile that
/// says both or neither, because a section that is two shapes is a section no check can sweep.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HolderSection {
    /// How far above the tool's exit the section starts, mm.
    pub from: f64,
    /// Where it ends, mm.
    pub to: f64,
    /// Its radius, mm, when it is a body of revolution about the tool axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius: Option<f64>,
    /// Its half-sizes in X and Y, mm, when it is a rectangle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub half: Option<[f64; 2]>,
    /// The rectangle's centre, mm from the tool axis in X and Y; omitted when it is on the axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centre: Option<[f64; 2]>,
    /// What it is, in the words a finding uses: `the Ø16.6 mm collet collar`.
    pub word: String,
    /// The body's **own** measured size, mm, where the source gives one inside the conservative
    /// envelope `radius`/`half` carries: the STEP body's block, not the box the sweep pads it to.
    ///
    /// The two are different quantities on purpose. `cam.verify` sweeps the envelope, which may
    /// only ever over-report a collision (the C1's head is 84.84 × 130 mm on an axis that sits
    /// off its centre, so the box that cannot be wrong about orientation is 106 × 166 mm). The
    /// viewport draws *this*: the picture is of the machine an operator has, and a 106 mm head
    /// beside a 41.6 mm cartridge reads as a different machine. A drawn body that pokes outside
    /// its own envelope is refused by [`Holder::problem`] — the picture may be smaller than the
    /// sweep, never larger.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drawn: Option<HolderDrawn>,
}

/// The STEP body's own size inside a section's conservative envelope, mm: what the viewport
/// draws, in the same disc-or-rectangle vocabulary as the section it sits in.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HolderDrawn {
    /// Half-sizes in X and Y of the body's own block, mm.
    pub half: [f64; 2],
    /// Its centre, mm from the tool axis in X and Y; omitted when it is on the axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centre: Option<[f64; 2]>,
    /// What it is in the words the drawing names it by: `the 84.84 × 130 mm head block`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub word: Option<String>,
}

impl HolderDrawn {
    /// The half-extents this body reaches from the tool axis, `[x, y]` mm: its own half-sizes
    /// plus its own offset. What the envelope has to contain.
    #[must_use]
    pub fn reach(&self) -> [f64; 2] {
        let c = self.centre.unwrap_or([0.0, 0.0]);
        [c[0].abs() + self.half[0], c[1].abs() + self.half[1]]
    }
}

impl HolderSection {
    /// The section as the shape a check sweeps: a disc of `radius` about the axis, or a rectangle
    /// `2·half[0] × 2·half[1]` centred `centre` mm from it.
    pub fn shape(&self) -> crate::cmd::cam_keepout::SectionShape {
        match (self.radius, self.half) {
            (Some(radius), _) => crate::cmd::cam_keepout::SectionShape::Disc { radius },
            (None, Some(half)) => {
                crate::cmd::cam_keepout::SectionShape::Rect { half, centre: self.centre.unwrap_or([0.0, 0.0]) }
            }
            // Refused by [`MachineProfile::problem`]; a bare disc is the safe reading of a section
            // that says nothing, because it is the smallest thing any collet could be.
            (None, None) => crate::cmd::cam_keepout::SectionShape::Disc { radius: 0.0 },
        }
    }
}

impl Holder {
    /// A field this holder contradicts itself on, if any — a section that is both a disc and a
    /// rectangle, a profile that does not start at the tool's exit, a nose narrower than the
    /// collet it holds. `shank_radius` is the widest collet's radius, mm.
    pub fn problem(&self, shank_radius: f64) -> Option<String> {
        if self.sections.is_empty() {
            return Some("spindle.holder has no sections".to_string());
        }
        let first = &self.sections[0];
        if first.from.abs() > TOL {
            return Some(format!(
                "spindle.holder starts {} mm above the tool's exit: the profile has to begin where the tool leaves the spindle",
                first.from
            ));
        }
        let mut widest = 0.0_f64;
        let mut previous = f64::NEG_INFINITY;
        for (i, s) in self.sections.iter().enumerate() {
            if !(s.from.is_finite() && s.to.is_finite()) || s.to <= s.from + TOL {
                return Some(format!("spindle.holder section {i} does not span a height ({} to {})", s.from, s.to));
            }
            if s.from < previous - TOL {
                return Some(format!("spindle.holder section {i} starts at {} mm, below the section before it", s.from));
            }
            previous = s.to;
            match (&s.radius, &s.half) {
                (Some(r), None) => {
                    if !(r.is_finite() && *r > 0.0) {
                        return Some(format!("spindle.holder section {i} is not a radius"));
                    }
                    widest = widest.max(*r);
                }
                (None, Some(half)) => {
                    if !(half[0].is_finite() && half[1].is_finite()) || half[0] <= 0.0 || half[1] <= 0.0 {
                        return Some(format!("spindle.holder section {i} is not a rectangle"));
                    }
                    if let Some(c) = s.centre
                        && !(c[0].is_finite() && c[1].is_finite())
                    {
                        return Some(format!("spindle.holder section {i} has no centre"));
                    }
                    // The reach this rectangle claims about the tool axis: the corner farthest
                    // from it, which is the number the check's own reach is built on.
                    let c = s.centre.unwrap_or([0.0, 0.0]);
                    widest = widest.max((c[0].abs() + half[0]).hypot(c[1].abs() + half[1]));
                }
                _ => {
                    return Some(format!(
                        "spindle.holder section {i} is {} shape: it needs exactly one of `radius` and `half`",
                        if s.radius.is_some() { "both a disc's and a rectangle's" } else { "no" }
                    ));
                }
            }
            // What the picture draws has to sit inside what the check sweeps: a body drawn
            // outside its own envelope would show an operator a machine no collision pass ever
            // cleared. Smaller is the point (the section's `half` is padded so it cannot be
            // wrong about orientation); larger is a contradiction.
            if let Some(d) = &s.drawn {
                if !(d.half[0].is_finite() && d.half[1].is_finite()) || d.half[0] <= 0.0 || d.half[1] <= 0.0 {
                    return Some(format!("spindle.holder section {i} is drawn as a body with no size"));
                }
                if let Some(c) = d.centre
                    && !(c[0].is_finite() && c[1].is_finite())
                {
                    return Some(format!("spindle.holder section {i} has a drawn body with no centre"));
                }
                // GENUINELY UNREACHABLE, SAID HERE ONCE: the shape match above refuses a section
                // with neither. `clippy::unreachable` is denied crate-wide (lib.rs), and a denied
                // lint is a compile error for every `cargo clippy` in this tree, so the one arm
                // that needs the macro states the allow on the statement that holds it.
                #[allow(clippy::unreachable, reason = "the shape match above refuses a section with neither")]
                let envelope = match (&s.radius, s.half) {
                    (Some(r), _) => [*r, *r],
                    (None, Some(half)) => {
                        let c = s.centre.unwrap_or([0.0, 0.0]);
                        [c[0].abs() + half[0], c[1].abs() + half[1]]
                    }
                    (None, None) => unreachable!("the shape match above refuses a section with neither"),
                };
                let reach = d.reach();
                if reach[0] > envelope[0] + TOL || reach[1] > envelope[1] + TOL {
                    return Some(format!(
                        "spindle.holder section {i} is drawn {:.2} × {:.2} mm about the tool axis and its envelope is \
                         {:.2} × {:.2} mm: the picture cannot be bigger than the sweep",
                        reach[0] * 2.0,
                        reach[1] * 2.0,
                        envelope[0] * 2.0,
                        envelope[1] * 2.0
                    ));
                }
            }
        }
        if widest + TOL < shank_radius {
            return Some(format!(
                "spindle.holder is {:.2} mm across at its widest and the widest collet is {:.2} mm: a nose cannot be slimmer than the collet it holds",
                widest * 2.0,
                shank_radius * 2.0
            ));
        }
        None
    }

    /// The whole nose in the words a setup sheet or a limits list prints: `Ø16.6 mm collet collar
    /// (1.00–22.64 mm above the exit), 41.6 × 41.8 mm cartridge boss (…)`. Empty wording on a
    /// section is replaced by its own shape, so a profile that names nothing still reads.
    pub fn words(&self) -> String {
        self.sections
            .iter()
            .map(|s| {
                let what = if s.word.trim().is_empty() { s.shape_words() } else { s.word.clone() };
                format!("{what} ({:.2}–{:.2} mm above the exit)", s.from, s.to)
            })
            .collect::<Vec<_>>()
            .join(", ")
    }
}

impl HolderSection {
    /// The section's own shape in words, for a profile that did not name it.
    pub fn shape_words(&self) -> String {
        match (self.radius, self.half) {
            (Some(r), _) => format!("Ø{:.2} mm section", r * 2.0),
            (None, Some(h)) => format!("{:.2} × {:.2} mm section", h[0] * 2.0, h[1] * 2.0),
            (None, None) => "section of no stated shape".to_string(),
        }
    }
}

/// One collet: the `M6` `S` operand's index, and the one shank diameter it holds.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Collet {
    /// The `S` index (1..6).
    pub index: u32,
    /// The bore, mm. A collet holds its own diameter and nothing else: 3.175 is 1/8 in.
    pub dia: f64,
    /// What the machine's docs call it (`1/8 in`).
    pub label: String,
}

/// Feed limits, mm/min.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Feeds {
    /// The cutting feed clamp: Makera's own post clamps `highFeedrate` to 3 000, and the C1's
    /// per-axis rate is unpublished, so 3 000 is the only defensible number for X and Y.
    pub max_feed_xy: f64,
    /// The Z rate, mm/min, when a source publishes one. `None` on a C1: the only config dump
    /// found is a Carvera Air file. A job's plunge is then held to [`Feeds::max_feed_xy`].
    pub max_feed_z: Option<f64>,
    /// The rapid rate, mm/min (`G0` / `default_seek_rate`).
    pub max_rapid: f64,
    /// What a `G1` with no `F` uses, mm/min, when published.
    pub default_feed: Option<f64>,
    /// What a `G0` with no `F` uses, mm/min, when published. The firmware does **not** carry
    /// the last `G1` feed onto a `G0`, so a post must not assume it.
    pub default_rapid: Option<f64>,
    /// X/Y/Z acceleration, mm/s², when published. `None` on a profile that says nothing
    /// about it; the estimate then models with the firmware's own default and says so.
    pub acceleration_xyz: Option<f64>,
    /// The planner's junction deviation, mm: how far the machine may let the tool stray
    /// from the programmed path at a corner, which is what sets the speed it can carry
    /// through one. `None` when no source publishes it.
    #[serde(default)]
    pub junction_deviation_mm: Option<f64>,
    /// A-axis acceleration, deg/s², when published.
    pub acceleration_a: Option<f64>,
    /// Where the two planner numbers above came from, in the words of the file they were
    /// read from — a machine profile carries its own provenance, because `acceleration 150`
    /// means nothing without knowing which firmware's config said it.
    #[serde(default)]
    pub planner_source: String,
}

/// The automatic tool changer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Atc {
    /// Whether the machine has a rack at all (the C1 does; the Air and Z1 do not).
    pub present: bool,
    /// Rack pockets, T1..T{n} (6 on a C1).
    pub slots: u32,
    /// The pocket the wireless probe docks in (T0).
    pub probe_slot: i64,
    /// The tool number meaning "empty spindle" (T−1).
    pub empty_slot: i64,
    /// The highest tool number the firmware accepts before it ALARMs: 6 on stock firmware,
    /// 1 000 000 on Community (numbers above the rack become manual changes there).
    pub max_tool_number: i64,
    /// Which of `M6`'s operands the firmware understands.
    pub operands: AtcOperands,
    /// The highest collet index the firmware acts on. Community 2.2.0c clamps `S` to 1..5 on
    /// the `M6` path, so an `S6` (8 mm) collet change is silently dropped; 0 means the operand
    /// is not understood at all.
    pub collet_change_max_index: u32,
    /// The code that defines or lists rack slots, when the firmware has one (`M890`).
    pub slot_planning: Option<String>,
    /// The tool numbers the firmware treats as a 3D probe rather than a cutter (T9999).
    #[serde(default)]
    pub probe_tool_numbers: Vec<i64>,
    /// The lowest tool number the firmware treats as a 3D probe (999 990 on Community).
    #[serde(default)]
    pub probe_tool_numbers_from: Option<i64>,
}

/// `M6`'s operands, which stock firmware ignores and Community acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AtcOperands {
    /// `S<n>`: go to the manual-change position first, so the collet can be swapped.
    pub s: bool,
    /// `R<n>`: how many times to repeat the TLO measurement (face mills).
    pub r: bool,
    /// `H<v>`: an explicit tool length, rewritten to `M493.3 Z`. It halts the machine if a
    /// reference tool length is already stored.
    pub h: bool,
    /// `C1`/`C0`: calibrate or do not. `C0` does **not** suppress calibration for a rack tool —
    /// only the manual path consults it.
    pub c: bool,
}

/// How the machine learns a tool's length.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolLength {
    /// `probe` — the tool is measured on the fixed setter. There is no `G43` anywhere in the
    /// firmware, and a post that emits one gets silence, not an error, so the tool would run at
    /// the wrong Z by the length difference.
    pub mode: String,
    /// Whether `G43` exists. It does not.
    pub g43: bool,
    /// The `M6` operand that asks for calibration (`C1`), when the firmware has the operand.
    pub calibrate: Option<String>,
    /// Whether a rack tool is always calibrated after a change, whatever `C0`/`H` say.
    pub rack_always_calibrates: bool,
    /// Whether `H` halts the machine when a reference tool length is already stored.
    pub h_halts_with_reference: bool,
}

/// The probe, and the commands that drive it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Probe {
    /// `off` posts a plain 3-axis program; `prerun` and `in_file` splice the levelling block.
    pub style: String,
    /// The tool number the wireless probe is declared as (T0).
    pub tool_number: i64,
    /// How to declare it without moving anything: `M493.2 T0`.
    pub declare: String,
    /// The `M493` subcodes the firmware implements.
    pub subcodes: Vec<String>,
    /// The work-origin routine's operand spelling.
    pub m495_origin: String,
    /// The margin-scan spelling.
    pub margin: String,
    /// The Z-probe offset spelling. `O` without `F` is an absolute 4th-axis probe.
    pub zprobe_offset: String,
    /// The auto-levelling grid spelling.
    pub level_grid: String,
    /// Whether the routine takes `P1` (go to the clearance position as part of it).
    pub clearance_flag: bool,
    /// Levelling grid, points in X and Y.
    pub grid: [u32; 2],
    /// Probe clearance height above the surface, mm.
    pub clearance: f64,
    /// The Z-probe's X/Y offset from the spindle, mm.
    pub offset: [f64; 2],
    /// The wireless probe's **tip** diameter, mm — the stylus ball, which is what a zeroing routine
    /// compensates by. It is a property of the rack position the probe lives at (T0), which is why it
    /// is here and not on the job: the job may choose to probe, but the probe is the machine's.
    ///
    /// 3.175 mm is the C1's own stylus and what the firmware's `M495.3` assumes when it is not told
    /// (`ATCHandler.cpp:1610`). Defaulted, so a profile written before a zeroing routine existed
    /// still loads.
    #[serde(default = "default_probe_tip")]
    pub tip_mm: f64,
}

/// The 4th axis: the machine's own rotary geometry, not a job's guess.
///
/// The numbers come from Makera's machine definitions (`MACHINE_DEFINITIONS.md` §3.2–3.7) and the
/// published 4-axis work area (`anatomy-of-a-carvera.md`): the axis is **A**, it turns about **X**,
/// and the pivot sits at a different X on each machine variant — 46.0000 mm on the C1 4-axis,
/// 11.0000 mm with the harmonic drive, 13.5000 mm on the Air 4-axis, 14.0000 mm on the Z1 4-axis.
/// The tailstock is what bounds the part's length, and `safe_y` is Makera's own post property
/// (`yAxisSafePosition`, −100 mm) for the machine-Y move that clears the chuck before a rotation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Rotary {
    /// The axis letter the post writes (`A`).
    pub axis: String,
    /// The axis it turns about: `x` on every Carvera variant.
    pub about: String,
    /// The pivot's X on the machine, mm (`axis_of_rotation.point[0]`).
    pub centre_x: f64,
    /// The longest part the tailstock carries, measured from the rotary centre, mm.
    pub max_length: f64,
    /// The largest diameter the 4th axis swings, mm (92 on a C1: Ø9.2 cm published).
    pub max_diameter: f64,
    /// The A axis's normal speed, deg/min (`max_normal_speed`: 4000 on a C1).
    pub max_deg_min: f64,
    /// The machine-Y the reference post parks at before a rotation, mm (`G53`, −100).
    pub safe_y: f64,
    /// **The machine-Z the park goes to, mm** — `G53 G0 Z<park_z>`, in the machine's own
    /// coordinates. −3 on a C1 is the firmware's `coordinate.z_clearance` setting
    /// (`ATCHandler.cpp:1532`): 3 mm *below* the top of the 135 mm Z travel, which is where
    /// `check_4th` and the enclosure expect the tool while the part comes round.
    ///
    /// It belongs on the profile for the same reason `safe_y` does: it is a machine fact, not a
    /// program fact, and an operator who changes the firmware's clearance moves the park with it.
    /// A post that remembered −3 would keep parking lower than the top of travel the day someone
    /// edited that setting — and the top of travel is the whole reason the turn is safe.
    #[serde(default = "default_park_z")]
    pub park_z: f64,
    /// The macro that enables the module (`enable_4th`). The post does **not** write it: switching
    /// hardware on behind the operator's back is the one thing a program must not do. It is a step
    /// on the setup sheet.
    pub enable: String,
    /// The macro that disables it (`disable_4th`).
    pub disable: String,
    /// The macro that checks the module's rotation limits (`check_4th`), also a sheet step.
    pub check: String,
    /// The chuck the blank is held in, when the profile knows its geometry.
    ///
    /// `None` on a profile written before the chuck was measured: the viewport then draws no
    /// chuck at all rather than a plausible-looking one, exactly as it draws no plate holes for a
    /// machine that publishes none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck: Option<Chuck>,
}

/// The 4th axis's chuck, as the machine actually has it: the body, the jaws, and where the
/// numbers were measured.
///
/// The geometry is **measured off Makera's own STEP**, not drawn from a photograph: see
/// [`Chuck::source`]. It lives on the profile so the viewport draws the machine it is modelling —
/// the same reason the plate's holes do — and so a different 4th axis states its own jaws instead
/// of inheriting the C1's.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Chuck {
    /// Where every number below came from, printed in the panel's legend and nowhere else.
    pub source: String,
    pub body: ChuckBody,
    pub jaws: ChuckJaws,
}

/// The chuck's body: a surface of revolution about the axis. Its face is the datum the jaws are
/// measured from — axial zero — and everything else runs back from there.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChuckBody {
    /// Outside diameter, mm (Ø63 on a C1's standard 4th axis).
    pub diameter: f64,
    /// How deep the body runs behind its face, mm (33.2 on a C1).
    pub depth: f64,
}

/// The jaws: `count` identical blocks every `360/count` degrees, each sliding radially in the body.
///
/// Their *axial* run is measured from the jaw's front (the end nearest the tailstock): `length`
/// back from it, and `proud` of them standing in front of the body's face. The radial profile is a
/// staircase of [`ChuckStep`]s measured from the jaw's own back, with the grip face — the one that
/// touches the work — nearest the axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChuckJaws {
    /// How many jaws (4 on a C1).
    pub count: u32,
    /// A jaw's width across the axis, mm — the arc it covers, drawn as one straight block
    /// (9.95 mm on a C1's jaws, whose block is 25.5 axial × 25.5 radial × 9.95 wide).
    pub width: f64,
    /// How far a jaw reaches along the axis, mm.
    pub length: f64,
    /// How far the jaw's front stands in front of the body's face, mm.
    pub proud: f64,
    /// The radii the grip face is measured at, mm: `modelled` is where the STEP draws it — the
    /// opening the jaws are set to out of the box — and `inner` is where the STEP's own assembly
    /// has them closed, on a Ø20.5 workpiece.
    ///
    /// A blank narrower than `modelled` gets its grip faces pulled onto its own half-width. That
    /// can take them inside `inner`: the assembly shows the jaws closed on a workpiece, not at the
    /// end of their travel, and a 9.5 mm plate between jaws parked at Ø20.5 is drawn with a 5.5 mm
    /// gap on two sides. The limit the drawing honours is the jaws' own meeting radius
    /// (`width / 2`), where one jaw's face would pass through the jaw beside it.
    pub grip: ChuckGrip,
    /// The jaw's radial staircase, from its back toward its front, mm. Together they span
    /// `inner … inner + length` of radius on the measured jaw, and are drawn relative to the grip
    /// face so the staircase keeps its shape when the jaws close on a smaller blank.
    pub steps: Vec<ChuckStep>,
}

/// Where the jaws sit when the chuck is open, mm of radius: as modelled, and as far as they close.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChuckGrip {
    /// The grip face's radius as the STEP draws the jaws: the opening a blank is expected to be.
    pub modelled: f64,
    /// The grip face's radius in the STEP's own assembly, mm: the chuck closed on a Ø20.5
    /// workpiece, and the datum the jaw's staircase is measured from. It is where the model has
    /// the jaws, not the end of their travel — see [`ChuckJaws::grip`] for what the drawing does
    /// with it.
    ///
    /// The shipped profile spells this `closed` in some dumps and `inner` in others, so both names
    /// read. (Card t_e1795b3a hit the profile mid-rename: the JSON said `closed` and this struct
    /// still demanded `inner`, which made every `cam.job.create` answer "the built-in machine
    /// profile does not read".)
    #[serde(alias = "closed")]
    pub inner: f64,
    /// What the numbers above mean, in the profile's own words: a profile keeps its derivation
    /// beside the values it explains, and `grip` carries one sentence on where `inner` comes from.
    /// Nothing reads it; it is here so the data can explain itself.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// One step of a jaw's staircase: a radial face at `radius`, running from `from_back` to
/// `to_back` millimetres in front of the jaw's back end.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChuckStep {
    /// Radius of this step's outer face, mm from the axis.
    pub radius: f64,
    /// Where the step starts, mm in front of the jaw's back.
    pub from_back: f64,
    /// Where it ends, mm in front of the jaw's back.
    pub to_back: f64,
}

impl Rotary {
    /// The chuck this axis holds, when the profile states one.
    pub fn chuck(&self) -> Option<&Chuck> {
        self.chuck.as_ref()
    }
}

/// The tip a profile that says nothing about its probe is assumed to have, mm.
fn default_probe_tip() -> f64 {
    3.175
}

/// A profile written before the park height was a field: the C1 firmware's own
/// `coordinate.z_clearance`, −3 mm (3 mm below the top of travel). Every program keeps posting the
/// bytes it always did.
fn default_park_z() -> f64 {
    -3.0
}

/// The G-code dialect: the controller facts a post branches on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Dialect {
    /// `mm` only: `G20` halts Community firmware.
    pub units: String,
    /// The work offset to use, `G54` (or nothing at all). Never G55+.
    pub wcs: String,
    /// The dwell spelling: `G4 S<n>` (integer seconds).
    pub dwell: String,
    /// The sub-second dwell, which `S` cannot express.
    pub dwell_sub_second: String,
    /// How a program ends: `M2`. A bare `M30` is a no-op here, and `M30 <file>` deletes the
    /// file from the SD card when `grbl_mode` is off.
    pub program_end: String,
    /// How arcs are written in this job's programs: `chords` (what every machine-proven file
    /// this post descends from contains) or `ij_arcs` (what the firmware can draw).
    pub arc_mode: String,
    /// Every arc spelling the firmware accepts.
    pub arc_modes: Vec<String>,
    /// `parentheses`: `( … )`, never `;`.
    pub comment_style: String,
    /// Decimal places for X/Y/Z (3, so a 0.01 mm step survives).
    pub decimals: u32,
    /// The file extension the controller plays (`.cnc`).
    pub file_extension: String,
    /// The homing cycle (`G28.2`).
    pub home: String,
    /// What `G28` actually does — the clearance position, not homing.
    pub clearance_position: String,
    /// A move in machine coordinates (`G53`, first word on the line only).
    pub machine_coords: String,
    /// A subprogram call (`M98 P<n>` → `/macros/<n>.cnc`).
    pub subprogram: String,
    /// The spindle-on direction (`M3`; `M4` is documented but not wired).
    pub spindle_direction: String,
    /// Coolant by mode: what the machine actually has behind each one.
    pub coolant: BTreeMap<String, String>,
    /// Whether the machine extracts dust itself.
    pub dust: bool,
    /// Whether a job refuses to start unhomed.
    pub requires_homing: bool,
    /// Whether the machine's soft limits are on (a job must bound itself to them).
    pub soft_limits: bool,
    /// Whether a rapid then a feed is the way into material.
    pub rapid_before_plunge: bool,
    /// Whether the machine has a laser mode (`M321`/`M322`), never used by a milling job.
    pub laser: bool,
    /// The longest block the controller takes, in words, when documented.
    pub max_line_words: Option<u32>,
}

/// Where a blank sits on the plate: its box against the plate's own outline, mm.
///
/// The coordinates are the plate's own — the frame the profile's [`BedHole`]s are published in:
/// the front-left corner is the origin, X runs to the right and Y away from the operator. A blank
/// drawn on the bed and a hole the operator pins it to therefore share one frame, and "past the
/// edge" means the same thing to the drawing, the setup sheet and a two-sided plan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlankPlacement {
    /// The blank's centre, mm from the plate's front-left corner.
    pub centre: [f64; 2],
    /// How much of the blank is past each edge of the plate, mm, in the order −X, −Y, +X, +Y.
    /// Zero on a side that is on the plate.
    pub past: [f64; 4],
}

impl BlankPlacement {
    /// How much of the blank is past the plate per axis, mm: both sides added, so a blank wider
    /// than the plate it is centred on reports the width the plate does not cover.
    pub fn over(&self) -> [f64; 2] {
        [self.past[0] + self.past[2], self.past[1] + self.past[3]]
    }

    /// How much of the blank is past the plate, in words: `10.0 mm past each X edge and 5.0 mm
    /// past +Y`. Empty on a blank that sits on the plate.
    ///
    /// One wording for the engine's own warning, the setup sheet and the viewport's banner, so a
    /// picture and a printed page cannot describe the same overhang two ways.
    pub fn overhang_words(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        for (axis, minus, plus) in [("X", self.past[0], self.past[2]), ("Y", self.past[1], self.past[3])] {
            if minus > 0.0 && plus > 0.0 {
                // Square on the plate but too big for it: the same amount off both edges.
                if (minus - plus).abs() < 5e-4 {
                    parts.push(format!("{minus:.1} mm past each {axis} edge"));
                } else {
                    parts.push(format!("{minus:.1} mm past −{axis} and {plus:.1} mm past +{axis}"));
                }
            } else if minus > 0.0 {
                parts.push(format!("{minus:.1} mm past −{axis}"));
            } else if plus > 0.0 {
                parts.push(format!("{plus:.1} mm past +{axis}"));
            }
        }
        parts.join(" and ")
    }

    /// Whether the whole blank is on the plate: no side past an edge.
    pub fn fits(&self) -> bool {
        self.past.iter().all(|p| *p == 0.0)
    }
}

/// A job's value on one profile field, refused.
///
/// The `field` is the profile's own dotted path (`spindle.max_shank_dia`, `envelope.z_check`),
/// so a refusal says not only that the job cannot run but which of the machine's numbers it
/// broke — which is the number the caller has to change.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Violation {
    /// The profile field violated, dotted.
    pub field: String,
    /// What the job asked for, and what the profile allows.
    pub message: String,
}

impl Violation {
    pub fn new(field: impl Into<String>, message: impl Into<String>) -> Self {
        Violation { field: field.into(), message: message.into() }
    }
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.field, self.message)
    }
}

/// A check's outcome: nothing to say, or the field the job broke.
pub type Checked = std::result::Result<(), Violation>;

/// What a tool number means on this machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ToolSlot {
    /// A rack pocket, T1..T{slots}: changed automatically.
    Rack(i64),
    /// A number outside the rack that Community firmware accepts as a manual change.
    Manual(i64),
    /// The wireless probe's dock.
    Probe,
    /// The empty spindle.
    Empty,
}

/// Every profile this build ships, parsed once.
static CATALOGUE: OnceLock<std::result::Result<Vec<MachineProfile>, String>> = OnceLock::new();

/// The profiles this build has, in file order.
pub(crate) fn catalogue() -> std::result::Result<Vec<MachineProfile>, String> {
    CATALOGUE.get_or_init(read_profiles).clone()
}

fn read_profiles() -> std::result::Result<Vec<MachineProfile>, String> {
    let mut out = Vec::with_capacity(PROFILE_FILES.len());
    for (file, text) in PROFILE_FILES {
        let profile: MachineProfile = serde_json::from_str(text).map_err(|e| format!("the built-in machine profile `{file}` does not read: {e}"))?;
        if let Some(problem) = profile.problem() {
            return Err(format!("the built-in machine profile `{file}` is not usable: {problem}"));
        }
        out.push(profile);
    }
    Ok(out)
}

/// One profile by id.
pub(crate) fn profile(id: &str) -> std::result::Result<MachineProfile, String> {
    let wanted = id.trim();
    let all = catalogue()?;
    all.iter().find(|p| p.id == wanted).cloned().ok_or_else(|| {
        let have = all.iter().map(|p| format!("`{}` ({})", p.id, p.name)).collect::<Vec<_>>().join(", ");
        format!("`{wanted}` is not a machine profile this build has: {have}")
    })
}

impl MachineProfile {
    /// A field this profile contradicts itself on, if any: the machine's own numbers must agree
    /// (the 8 mm shank is a collet's bore, the feed clamp is a number, the rack has a slot).
    pub fn problem(&self) -> Option<String> {
        if self.id == DEFAULT_PROFILE && (self.atc.probe_slot != 0 || self.atc.empty_slot != -1
            || !self.atc.probe_tool_numbers.contains(&9999) || self.atc.probe_tool_numbers_from != Some(999990)) {
            return Some("Community probe and empty spindle reservations are missing".into());
        }
        if self.id.trim().is_empty() {
            return Some("no id".to_string());
        }
        if self.spindle.holder_compliance_um_per_n.is_some_and(|c| !c.is_finite() || c < 0.) {
            return Some("spindle.holder_compliance_um_per_n must be finite and nonnegative".into());
        }
        if !(self.spindle.min_rpm.is_finite() && self.spindle.max_rpm.is_finite()) || self.spindle.min_rpm >= self.spindle.max_rpm {
            return Some(format!("spindle.min_rpm {} is not below spindle.max_rpm {}", self.spindle.min_rpm, self.spindle.max_rpm));
        }
        if !(self.feeds.max_feed_xy.is_finite() && self.feeds.max_feed_xy > 0.0) {
            return Some("feeds.max_feed_xy is not a positive rate".to_string());
        }
        if self.envelope.z_check > self.envelope.z {
            return Some(format!("envelope.z_check {} is above the marketed envelope.z {}", self.envelope.z_check, self.envelope.z));
        }
        if let Some(accel) = self.feeds.acceleration_xyz {
            if !(accel.is_finite() && accel > 0.0) {
                return Some("feeds.acceleration_xyz is not a positive acceleration".to_string());
            }
        }
        if let Some(deviation) = self.feeds.junction_deviation_mm {
            if !(deviation.is_finite() && deviation >= 0.0) {
                return Some("feeds.junction_deviation_mm is not a junction deviation".to_string());
            }
        }
        if self.atc.present && self.atc.slots == 0 {
            return Some("atc.slots is 0 on a machine with an ATC".to_string());
        }
        let widest = self.spindle.collets.iter().map(|c| c.dia).fold(0.0_f64, f64::max);
        if self.spindle.collets.is_empty() || (widest - self.spindle.max_shank_dia).abs() > 1e-3 {
            return Some(format!("spindle.max_shank_dia {} is not the widest collet ({widest})", self.spindle.max_shank_dia));
        }
        for (i, c) in self.spindle.collets.iter().enumerate() {
            if !(c.dia.is_finite() && c.dia > 0.0) || c.index == 0 {
                return Some(format!("collet {i} is not a bore and an index"));
            }
            if self.spindle.collets[..i].iter().any(|o| o.index == c.index || (o.dia - c.dia).abs() <= TOL) {
                return Some(format!("collet S{} {:.3} mm is listed twice", c.index, c.dia));
            }
        }
        if self.tool_length.g43 {
            return Some("tool_length.g43 is set, and the Carvera has no G43 handler".to_string());
        }
        if self.tool_length.calibrate.is_some() && !self.atc.operands.c {
            return Some("tool_length.calibrate names an M6 operand the firmware does not have".to_string());
        }
        if self.atc.collet_change_max_index > 0 && !self.atc.operands.s {
            return Some("atc.collet_change_max_index is set but the M6 S operand is not".to_string());
        }
        if let Some(holder) = &self.spindle.holder
            && let Some(problem) = holder.problem(self.spindle.max_shank_dia / 2.0)
        {
            return Some(problem);
        }
        None
    }

    /// The two numbers the cycle-time model needs before it can say how the controller will
    /// run the program: the acceleration it can change speed at and the junction deviation it
    /// lets the tool stray by at a corner, mm/s² and mm.
    ///
    /// A profile that publishes neither still gets a model — the firmware's own defaults,
    /// [`cam_core::estimate::PlannerLimits::firmware_default`] — because a number that says
    /// which planner it assumed is more use to a machinist than no number at all.
    /// [`MachineProfile::planner_basis`] says which it is, in words.
    pub fn planner_limits(&self) -> cam_core::estimate::PlannerLimits {
        let fallback = cam_core::estimate::PlannerLimits::firmware_default();
        cam_core::estimate::PlannerLimits::new(
            self.feeds.acceleration_xyz.unwrap_or(fallback.acceleration_mm_s2),
            self.feeds.junction_deviation_mm.unwrap_or(fallback.junction_deviation_mm),
        )
    }

    /// The planner the estimate ran with, in the profile's own words, short enough for a
    /// setup sheet's footer: `150 mm/s², 0.01 mm junction deviation (config2.default)`.
    ///
    /// The profile's `planner_source` is a paragraph — where the numbers came from, what they
    /// do and do not cover — and a sheet footer is not the place for a paragraph. Its first
    /// clause names the document the two numbers are read from, which is what a footer owes
    /// the operator: `…(the firmware's own default configuration, config2.default)`.
    pub fn planner_basis(&self) -> String {
        let limits = self.planner_limits();
        let source = self.feeds.planner_source.trim();
        let published = self.feeds.acceleration_xyz.is_some() || self.feeds.junction_deviation_mm.is_some();
        let from = if !source.is_empty() {
            // Up to the first colon: the document, not the argument about it.
            let head = source.split(": ").next().unwrap_or(source).trim().trim_end_matches(',');
            if head.is_empty() { source.to_string() } else { head.to_string() }
        } else if published {
            "the machine profile".to_string()
        } else {
            "the firmware's default configuration".to_string()
        };
        format!(
            "{:.0} mm/s² acceleration, {:.2} mm junction deviation ({from})",
            limits.acceleration_mm_s2, limits.junction_deviation_mm
        )
    }

    /// The collet that holds a shank, mm: a collet grips its own bore and nothing else.
    pub fn collet_for(&self, shank_mm: f64) -> Option<&Collet> {
        self.spindle.collets.iter().find(|c| (c.dia - shank_mm).abs() <= TOL)
    }

    /// The `S` index for a shank, when the firmware will act on that index: 2.2.0c drops an
    /// `S6` (8 mm) change without a word, so a profile that cannot express it says so here.
    pub fn collet_index_for(&self, shank_mm: f64) -> Option<u32> {
        if !self.atc.operands.s {
            return None;
        }
        let collet = self.collet_for(shank_mm)?;
        (collet.index <= self.atc.collet_change_max_index).then_some(collet.index)
    }

    /// Every bore this machine holds, `S2 3.175 mm (1/8 in)`, for an error that says what fits.
    pub fn collet_list(&self) -> String {
        self.spindle.collets.iter().map(|c| format!("S{} {:.3} mm ({})", c.index, c.dia, c.label)).collect::<Vec<_>>().join(", ")
    }

    /// What a tool number is on this machine, or the field it breaks.
    pub fn slot_of(&self, number: i64) -> std::result::Result<ToolSlot, Violation> {
        if number == self.atc.empty_slot {
            return Ok(ToolSlot::Empty);
        }
        if number < 0 {
            return Err(Violation::new(
                "atc.empty_slot",
                format!(
                    "T{number} does not exist: T{} is the empty spindle, T{} is the probe dock and T1..T{} are the rack",
                    self.atc.empty_slot, self.atc.probe_slot, self.atc.slots
                ),
            ));
        }
        if number == self.atc.probe_slot {
            return Ok(ToolSlot::Probe);
        }
        if self.atc.probe_tool_numbers.contains(&number) || self.atc.probe_tool_numbers_from.is_some_and(|from| number >= from) {
            return Err(Violation::new(
                "atc.probe_tool_numbers",
                format!("T{number} is a 3D probe on this firmware, not a cutter: it is measured with the spindle stopped"),
            ));
        }
        if number >= 1 && number <= i64::from(self.atc.slots) {
            return Ok(ToolSlot::Rack(number));
        }
        if self.firmware == Firmware::Community && number <= self.atc.max_tool_number {
            return Ok(ToolSlot::Manual(number));
        }
        Err(Violation::new(
            "atc.slots",
            format!(
                "T{number} is outside the T1..T{} rack, and {} firmware refuses any number above {}: the machine would ALARM `Invalid tool: T{number}` and halt",
                self.atc.slots,
                self.firmware.as_str(),
                self.atc.max_tool_number
            ),
        ))
    }

    /// The tool a job cuts with: a shank a collet holds, in a pocket the changer can reach, and
    /// every caveat the machine will not say out loud.
    ///
    /// The warnings are the machine's own holes, not the job's: a number outside the rack is a
    /// manual change the operator has to make, and a collet index the firmware clamps away means
    /// the change the post asks for will not happen. Both are things a job may run with, so they
    /// are reported rather than refused.
    pub fn check_cutter(&self, number: i64, shank_mm: f64) -> std::result::Result<Vec<String>, Violation> {
        if !shank_mm.is_finite() || shank_mm <= 0.0 {
            return Err(Violation::new("spindle.max_shank_dia", format!("a {shank_mm} mm shank is not a size")));
        }
        if shank_mm > self.spindle.max_shank_dia + TOL {
            return Err(Violation::new(
                "spindle.max_shank_dia",
                format!(
                    "a {shank_mm:.3} mm shank is larger than the {:.1} mm this machine's {} holder takes",
                    self.spindle.max_shank_dia, self.spindle.tool_holder
                ),
            ));
        }
        let Some(collet) = self.collet_for(shank_mm) else {
            return Err(Violation::new(
                "spindle.collets",
                format!("no collet holds a {shank_mm:.3} mm shank: this machine has {}", self.collet_list()),
            ));
        };
        let mut notes = Vec::new();
        if self.atc.operands.s && collet.index > self.atc.collet_change_max_index {
            notes.push(format!(
                "S{} ({:.3} mm) is outside the S1..S{} the {} firmware acts on: an `M6 … S{}` change is dropped",
                collet.index,
                collet.dia,
                self.atc.collet_change_max_index,
                self.firmware.as_str(),
                collet.index
            ));
        }
        match self.slot_of(number)? {
            ToolSlot::Rack(_) => {}
            ToolSlot::Manual(n) => notes.push(format!(
                "T{n} is outside the T1..T{} rack: the {} firmware picks it up as a manual change, so the job will stop for it",
                self.atc.slots,
                self.firmware.as_str()
            )),
            ToolSlot::Probe => {
                return Err(Violation::new(
                    "atc.probe_slot",
                    format!("T{number} is the wireless probe's dock: a job cannot cut with the probe in the spindle, it would spin it"),
                ));
            }
            ToolSlot::Empty => {
                return Err(Violation::new("atc.empty_slot", format!("T{number} is the empty spindle: name the tool the job cuts with")));
            }
        }
        Ok(notes)
    }

    /// The stock must fit the work area, and its height the Z travel the firmware permits.
    pub fn check_stock(&self, size_mm: [f64; 3]) -> Checked {
        if size_mm[0] > self.envelope.x + TOL {
            return Err(Violation::new(
                "envelope.x",
                format!("a {:.3} mm stock is wider than the {:.1} mm {} work area", size_mm[0], self.envelope.x, self.model),
            ));
        }
        if size_mm[1] > self.envelope.y + TOL {
            return Err(Violation::new(
                "envelope.y",
                format!("a {:.3} mm stock is deeper than the {:.1} mm {} work area", size_mm[1], self.envelope.y, self.model),
            ));
        }
        if size_mm[2] > self.envelope.z_check + TOL {
            return Err(Violation::new(
                "envelope.z_check",
                format!(
                    "a {:.3} mm stock is taller than the {:.1} mm Z travel the firmware permits (Makera markets {:.0} mm, but the soft limit is {:.0})",
                    size_mm[2], self.envelope.z_check, self.envelope.z, self.travel.z
                ),
            ));
        }
        Ok(())
    }

    /// Where a blank of `size_xy` sits when its centre is at `centre_xy` mm from the plate's
    /// front-left corner, and how much of it hangs past each edge.
    ///
    /// The arithmetic lives here, once, because three callers ask the same question: the drawing
    /// (does the blank fit, and by how much is it past), the setup sheet, and the two-sided plan
    /// that pins a blank to two dowel holes.
    ///
    /// A blank that **hangs past** the plate is not refused: that is a setup a picture has to be
    /// able to show, and refusing it at creation is exactly what made the overhang warning
    /// unreachable before. A blank that is **off the plate altogether** is refused — every point
    /// of it is in the air, nothing can be clamped there, and the refusal names the plate field
    /// (`bed.x` / `bed.y`) whose number it broke.
    pub fn place_stock(&self, size_xy: [f64; 2], centre_xy: [f64; 2]) -> Result<BlankPlacement, Violation> {
        if size_xy.iter().chain(centre_xy.iter()).any(|v| !v.is_finite()) {
            return Err(Violation::new(
                "blank_xy",
                "a blank placement is two numbers of millimetres, the blank's centre from the plate's front-left corner",
            ));
        }
        let [w, h] = size_xy;
        let [cx, cy] = centre_xy;
        let plate = self.plate();
        let [fx, fy] = self.plate_fields();
        // The blank's own box on the plate, mm.
        let (x0, x1) = (cx - w / 2.0, cx + w / 2.0);
        let (y0, y1) = (cy - h / 2.0, cy + h / 2.0);
        // Wholly past one edge is not a placement on this machine, whatever the other axis says.
        for (axis, lo, hi, bed, field) in [("X", x0, x1, plate[0], fx), ("Y", y0, y1, plate[1], fy)] {
            if hi <= 0.0 || lo >= bed {
                return Err(Violation::new(
                    field,
                    format!(
                        "a blank placed at {cx:.2} × {cy:.2} mm on the plate covers {lo:.2}..{hi:.2} mm on {axis}, and the plate is only 0.00..{bed:.2} mm on {axis}: it is off the plate, not on it"
                    ),
                ));
            }
        }
        Ok(BlankPlacement {
            centre: [cx, cy],
            past: [(-x0).max(0.0), (-y0).max(0.0), (x1 - plate[0]).max(0.0), (y1 - plate[1]).max(0.0)],
        })
    }

    /// The plate's own outline, mm: the profile's `bed` when it measured one, else the work area
    /// (`envelope.x` × `envelope.y`), which is the same rectangle on a Carvera.
    pub fn plate(&self) -> [f64; 2] {
        if self.bed.x > 0.0 && self.bed.y > 0.0 {
            [self.bed.x, self.bed.y]
        } else {
            [self.envelope.x, self.envelope.y]
        }
    }

    /// The profile fields [`Self::plate`] read, for a refusal that names the number it broke.
    pub fn plate_fields(&self) -> [&'static str; 2] {
        if self.bed.x > 0.0 && self.bed.y > 0.0 {
            ["bed.x", "bed.y"]
        } else {
            ["envelope.x", "envelope.y"]
        }
    }

    /// The cutting feed against the machine's clamp, mm/min.
    pub fn check_feed(&self, feed_mm_min: f64) -> Checked {
        if !feed_mm_min.is_finite() || feed_mm_min <= 0.0 {
            return Err(Violation::new("feeds.max_feed_xy", format!("a feed of {feed_mm_min} mm/min is not a rate")));
        }
        if feed_mm_min > self.feeds.max_feed_xy + TOL {
            return Err(Violation::new(
                "feeds.max_feed_xy",
                format!(
                    "a {feed_mm_min:.1} mm/min feed is above the {:.0} mm/min this machine clamps to; the axis would clip it and the chipload the job was planned for is not the one that cuts",
                    self.feeds.max_feed_xy
                ),
            ));
        }
        Ok(())
    }

    /// The plunge against the Z rate, or the feed clamp when no source publishes one.
    pub fn check_plunge(&self, plunge_mm_min: f64) -> Checked {
        let (field, limit) = match self.feeds.max_feed_z {
            Some(z) => ("feeds.max_feed_z", z),
            None => ("feeds.max_feed_xy", self.feeds.max_feed_xy),
        };
        if !plunge_mm_min.is_finite() || plunge_mm_min <= 0.0 {
            return Err(Violation::new(field, format!("a plunge of {plunge_mm_min} mm/min is not a rate")));
        }
        if plunge_mm_min > limit + TOL {
            return Err(Violation::new(
                field,
                format!("a {plunge_mm_min:.1} mm/min plunge is above the {limit:.0} mm/min this machine's Z axis is held to"),
            ));
        }
        Ok(())
    }

    /// The spindle speed: below the floor the firmware raises it silently, above the ceiling it
    /// clamps it, and either way the chipload changes under the job.
    pub fn check_rpm(&self, rpm: f64) -> Checked {
        if !rpm.is_finite() || rpm <= 0.0 {
            return Err(Violation::new("spindle.min_rpm", format!("an {rpm} rpm spindle speed is not a speed")));
        }
        if rpm < self.spindle.min_rpm - TOL {
            return Err(Violation::new(
                "spindle.min_rpm",
                format!(
                    "{rpm:.0} rpm is below the {:.0} rpm the spindle can hold: the firmware would raise it without saying so",
                    self.spindle.min_rpm
                ),
            ));
        }
        if rpm > self.spindle.max_rpm + TOL {
            return Err(Violation::new(
                "spindle.max_rpm",
                format!(
                    "{rpm:.0} rpm is above the {:.0} rpm this spindle runs to ({} W): the firmware would clamp it without saying so",
                    self.spindle.max_rpm, self.spindle.power_w
                ),
            ));
        }
        Ok(())
    }

    /// A cut floor, mm below the top of the stock, against the Z travel and the stock's own
    /// thickness. The envelope is checked first: a job too deep for the machine is a machine
    /// problem, not a stock problem.
    pub fn check_depth(&self, depth_mm: f64, stock_z_mm: f64) -> Checked {
        if depth_mm > self.envelope.z_check + TOL {
            return Err(Violation::new(
                "envelope.z_check",
                format!(
                    "the cut floor is {depth_mm:.3} mm below the top of the stock, deeper than the {:.1} mm the Z axis travels (soft limit {:.0} mm; Makera markets {:.0} mm)",
                    self.envelope.z_check, self.travel.z, self.envelope.z
                ),
            ));
        }
        if depth_mm > stock_z_mm + TOL {
            return Err(Violation::new(
                "stock.size[2]",
                format!("the cut floor is {depth_mm:.3} mm below the top of the stock, which is only {stock_z_mm:.3} mm thick: the cut would run past the bottom of the stock"),
            ));
        }
        Ok(())
    }

    /// A planned operation's deepest point, mm in the stock frame (negative), against the
    /// same limits: the plan is what runs, not the depth it was asked for.
    pub fn check_plan(&self, min_z_mm: f64, stock_z_mm: f64) -> Checked {
        self.check_depth((-min_z_mm).max(0.0), stock_z_mm)
    }

    /// A clearance plane above the stock top, mm, against the gantry.
    pub fn check_clearance(&self, above_stock_mm: f64) -> Checked {
        if above_stock_mm > self.gantry_clearance + TOL {
            return Err(Violation::new(
                "gantry_clearance",
                format!("a {above_stock_mm:.1} mm clearance plane is above the {:.0} mm the spindle has to the gantry", self.gantry_clearance),
            ));
        }
        Ok(())
    }
}
