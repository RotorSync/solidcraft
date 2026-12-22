//! Contracts for the Manufacture (CAM) commands in `cmd/cam.rs`.
//!
//! A CAM job is built from the design's own geometry: one horizontal face of a body gives
//! the area to machine, and the stock is that body's box, grown by the margin. The
//! toolpaths come from the vendored `cam-core` planners and the G-code from `cam-post`,
//! so every number these results carry was computed by the engine, never by the caller.
//!
//! The frame of every Z in these results is the CAM frame of `cam-core`: X and Y centred on
//! the stock, Z = 0 at the **top of the stock**, cutting is negative. The design's own
//! coordinates never appear here, so a result can be read without knowing where the body
//! sits in the model.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::machine::MachineProfile;

/// `cam.job` takes no parameters: it describes the session's own job.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamNoParams {}

/// A face, as the selection names it: the body and the face's index in that body's own face
/// order (the order `model.faces` lists). Whether the face can be machined is checked by
/// the handler, which has the design.
///
/// Every command that takes a face takes it this way **or** as the bare index `model.faces`
/// prints: one face, one identity, no translation. A bare index carries no body; `cam.job.create`
/// reads it against the selected body (or the design's only body), and every other command
/// against the job's own body, which is the only body it machines.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamFaceParam {
    /// The body's name, as the browser shows it. Omitted with a bare index: the selection's body,
    /// or the job's own.
    #[serde(default)]
    pub body: String,
    /// The face's index in the body's face order.
    pub index: u64,
}

/// The parameters of `cam.job.create`: which face to machine, and the stock and tool to
/// machine it with. Every field is optional: with no `face` the selection decides, and the
/// rest default to a stock around the body and one flat end mill.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamJobParams {
    pub flex_fail_um: Option<f64>,
    /// The face to machine. Defaults to the selected face. Named either way `model.faces` prints
    /// it — the bare `index`, or the pair `{body, index}` — so a face read off the topology tool
    /// is the request, unmodified.
    #[serde(default, deserialize_with = "face_param")]
    pub face: Option<CamFaceParam>,
    /// The stock, `[x, y, z]` in mm. Defaults to the body's box plus twice the margin.
    #[serde(default)]
    pub stock: Option<[f64; 3]>,
    /// Where the part sits in the stock, `[x, y, z]` in mm, measured from the stock: X and Y are
    /// the part's box centre from the stock's centre, Z is the part's bottom above the stock's
    /// bottom. Omitted is `[0, 0, 0]` — centred, standing on the stock's floor — which is what
    /// every job did before a placement existed; the UI shows that default.
    #[serde(default)]
    pub part_offset: Option<[f64; 3]>,
    /// How the part is aligned in the blank: `centre` (the default every job had) or `front_left`,
    /// the part's front-left corner `margin` millimetres in from the blank's front-left corner.
    ///
    /// Naming it replaces `part_offset` with the one
    /// [`solidcraft_doc::cam::part_offset_from_alignment`] derives — the panel's picker sends this
    /// rather than three hand-typed numbers. A job that names neither keeps the offset it was
    /// given and its placement is never re-derived.
    #[serde(default)]
    pub align: Option<String>,
    /// The margin between the part and the blank's front and left edges, mm. With `align:
    /// "front_left"` it is the gap the placement is derived at, and with no `stock` it is also the
    /// gap the blank is fitted with; omitted, [`solidcraft_doc::cam::DEFAULT_EDGE_MARGIN`] (5 mm)
    /// is used. With no alignment named it keeps its historical meaning — the margin a *derived*
    /// blank is fitted with.
    #[serde(default)]
    pub margin: Option<f64>,
    /// Where the blank sits on the machine's bed, `[x, y]` mm: its centre measured from the
    /// plate's front-left corner. Omitted is the blank centred on the plate (the machine
    /// profile's `bed.x / 2`, `bed.y / 2`), which is where every job before a placement put it.
    ///
    /// This moves no toolpath — the program's X0 Y0 is the blank's bottom-left corner — it says
    /// where to clamp the blank. A blank that hangs past the plate is accepted and reported in
    /// `stock.past_edges`, so the viewport can draw it in the warning colour; one that is off the
    /// plate altogether is refused by `bed.x` / `bed.y`.
    #[serde(default)]
    pub blank_xy: Option<[f64; 2]>,
    /// Material name, which picks the plunge policy: `aluminum_6061` (the default), `brass`,
    /// `hardwood`, `pvc_foam` or anything else `cam-core` recognises.
    #[serde(default)]
    pub material: Option<String>,
    /// How every operation of the new job gets down into the material, unless the operation states
    /// its own: `auto` (the planner's choice, the default), `helix`, `ramp` or `plunge`.
    ///
    /// It is a **preference**: the planner honours it where the geometry and the cutter allow,
    /// refuses it by name on the row where they do not, and prints the reason (and the tool limit
    /// that forced it) whenever a straight plunge is what the cutter ends up taking.
    #[serde(default)]
    pub entry: Option<String>,
    /// Material above the part's top face, so a facing pass has something to take off, mm.
    #[serde(default)]
    pub face_allowance: Option<f64>,
    /// Cutter diameter, mm.
    #[serde(default)]
    pub tool_diameter: Option<f64>,
    /// Flute count, for the feed advisor.
    #[serde(default)]
    pub flutes: Option<u32>,
    /// Usable flute length, mm — how deep this cutter can go. Omitted, the job has no number and
    /// the simulator draws no fluted body rather than inventing a length.
    #[serde(default)]
    pub flute_length: Option<f64>,
    /// Overall length, mm — tip to the end of the shank. Omitted, the simulator draws no shank.
    #[serde(default)]
    pub overall_length: Option<f64>,
    pub stickout_mm: Option<f64>,
    pub substrate: Option<String>,
    pub core_ratio: Option<f64>,
    pub holder_compliance_um_per_n: Option<f64>,
    /// Full included tip angle of a pointed cutter, degrees.
    #[serde(default)]
    pub tip_angle: Option<f64>,
    /// Corner radius of a flat cut's bottom edge, mm.
    #[serde(default)]
    pub corner_radius: Option<f64>,
    /// The flat at the point of a V-bit, mm.
    #[serde(default)]
    pub tip_diameter: Option<f64>,
    /// The cutter's shape: `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill`
    /// (default `flat`). The single-tool form of `tools[].kind`.
    #[serde(default)]
    pub kind: Option<String>,
    /// Spindle speed, rpm.
    #[serde(default)]
    pub rpm: Option<f64>,
    /// Cutting feed, mm/min.
    #[serde(default)]
    pub feed: Option<f64>,
    /// Plunge feed, mm/min.
    #[serde(default)]
    pub plunge: Option<f64>,
    /// Axial depth of cut per pass, mm.
    #[serde(default)]
    pub stepdown: Option<f64>,
    /// Radial engagement between passes, mm.
    #[serde(default)]
    pub stepover: Option<f64>,
    /// Height above the top of the stock the cutter flies at between cuts, mm (default 5). Raise
    /// it above anything clamped to the table: the post parks no lower than its proven 25 mm, so
    /// a clamp is cleared by asking for more than its height here.
    #[serde(default)]
    pub safe_z: Option<f64>,
    /// Height above the top of the stock the cutter retreats to at the end of an operation, mm
    /// (default: the larger of 10 and `safe_z`). Never below `safe_z`.
    #[serde(default)]
    pub retract_z: Option<f64>,
    /// The machine to plan the job for, as `machine.list` names it (default: the session's
    /// active profile). What it allows — envelope, shank, feed clamp, tool numbers — is checked
    /// when the job is created, and what it is is reported back on the job.
    #[serde(default)]
    pub machine: Option<String>,
    /// Which way the spindle turns: `m3` (clockwise seen from the spindle, the default) or `m4`.
    ///
    /// It is not decoration. Every direction decision the planner makes — which way an outside
    /// profile is walked, which way a pocket ring is walked, whether a pass is climb or
    /// conventional — is made against the cutter's rotation, and the post writes the same word.
    /// Omitted is `M3`, which is every job built before the field existed and the direction a
    /// right-hand cutter in a vertical mill runs at.
    #[serde(default)]
    pub spindle: Option<String>,
    /// The tool number the job cuts with, in the machine's ATC (default 1). T1..T6 are the
    /// Carvera's rack; Community firmware takes a number above the rack as a manual change and
    /// stock firmware refuses it, which is why the profile decides.
    ///
    /// The slot is named either way the rack is read: `10`, or the program's own word `T10`
    /// (`t10` too) — the one reader every pocket-shaped field shares ([`atc_slot`]). Reading it
    /// wider does not widen what a slot may *be*: `check_tool_slots`, in `cam.job.create`'s own
    /// handler, owns the rack rule, and its sentence is the one that comes back. A word that is
    /// neither form is refused with the sentence naming both, never with serde's
    /// `invalid type: string …`.
    ///
    /// **This is `cam.job.create`'s field, and a job already made is not re-tooled here.**
    /// `cam.job.set` edits the blank, the part's place in it and the clearances; it never touches
    /// the rack. The rack's own command is the route: `cam.tools.set` posts every tool, so one row
    /// whose `number` is the slot wanted renames the job's cutter in place. What a rack edit may
    /// not do is move a toolpath silently — a rack that would leave an operation on another cutter
    /// is refused by name, and that sentence says to move the operation first (with
    /// `cam.toolpath.set`).
    #[serde(default, deserialize_with = "atc_slot")]
    pub tool_number: Option<i64>,
    /// The single-cutter form says its cutter is **fitted by hand** (default false). The
    /// multi-tool form says it per row, with `tools[].hand_loaded`; this is the same statement for
    /// the job that names one cutter. True, the program posts no `M6` for it and measures no tool
    /// length — see [`CamToolParam::hand_loaded`].
    #[serde(default)]
    pub hand_loaded: bool,
    /// The tool's shank diameter, mm (default: the cutter's diameter). This is the number the
    /// collet holds, so a 1 mm cutter on a 1/8 in shank is `tool_diameter: 1, shank: 3.175`.
    #[serde(default)]
    pub shank: Option<f64>,
    /// The job's name, as the setup sheet prints it. Omitted, the sheet names the setup by the
    /// body and face it machines.
    #[serde(default)]
    pub name: Option<String>,
    /// The volumes the program must not enter: clamps, fixtures, the chuck. Empty is a job with
    /// nothing on the table but the blank, and it posts the program it posted before.
    ///
    /// Each is a box, a cylinder, a prism or a design body, in the job's own frame (X and Y centred
    /// on the blank, Z = 0 at its top), with the operator's own name and the margin it is held to.
    /// The planner routes an area-clearing operation around one and retracts over one, and
    /// `cam.verify` refuses a program that enters one.
    #[serde(default)]
    pub keepouts: Vec<CamKeepOutSpec>,
    /// The **fixtures** the setup declares: the vise jaws, the parallels and the clamp straps that
    /// really stand on the table, as solids. Empty is a job whose only solid in the envelope is
    /// the blank, and it checks and posts byte for byte what it did before.
    ///
    /// A separate list from `keepouts` because it answers a different question. A keep-out is a
    /// volume the *planner* routes around; a fixture is what the **check** sweeps the whole tool
    /// stack against — tip, flutes, shank, collet and holder — and a move into one is a `fixture`
    /// failure naming the fixture, the part of the tool and the line of the program.
    #[serde(default)]
    pub fixtures: Vec<CamKeepOutSpec>,
    /// The job's tools, one per ATC pocket, each with its own slot. This is the multi-tool form:
    /// when it is given it replaces the single-cutter fields above, and every operation names the
    /// tool it runs with (`cam.toolpath.add {tool: <slot>}`). Omitted, the job has the one cutter
    /// the fields above describe, in slot `tool_number` — which is what every job did before a
    /// library existed, and what keeps a single-tool program byte-identical.
    ///
    /// A tool may name a `library` entry (`tool.library` lists them) and a `material` preset, and
    /// then its diameter, shank, flutes, spindle speed and cutting numbers come from the library;
    /// any field given here overrides the library's. The machine's own limits still decide what
    /// is refused: a slot outside its rack, a shank no collet holds, a feed past the clamp.
    #[serde(default)]
    pub tools: Option<Vec<CamToolParam>>,
    /// **The cutters this machine may actually be loaded with**, by library id
    /// (`["drill-bits/1-6-12mm-drill"]`, as `tool.library` spells them). This is the operator's
    /// own drawer: `cam.plan`'s `auto_load` may only propose mounting a cutter named here.
    ///
    /// The rack (`tools`) is what the ATC really carries, so anything else in the library is a
    /// cutter that has to be chucked by hand — proposing it as a "loading" would ask the operator
    /// to accept an `M6` to a pocket holding nothing, which is exactly what a phantom Makera drill
    /// in slot 4 did on the board bracket. Omitted is **no spares**: the plan proposes nothing and
    /// `needs_loading` is empty, which is the mounted-rack planner. A library id the catalogue does
    /// not hold is refused by name rather than kept as a wish that can never be granted.
    ///
    /// `cam.tools.set` does not touch it: mounting a cutter is not a statement about the drawer.
    #[serde(default)]
    pub loadable: Vec<String>,
    /// Where the blank sits for each setup of the job, in the plate's own frame: the entry at 0 is
    /// side A, the entry at 1 is side B with the blank turned over.
    ///
    /// Omitted (or empty) is the one-setup job every job has been: side A only, the blank at
    /// `blank_xy`. Two entries whose second one has `flip: true` make the job two-sided, and then
    /// every operation names the setup it belongs to (`cam.toolpath.add {setup: 1}`).
    #[serde(default)]
    pub placements: Option<Vec<CamSetupPlacementParam>>,
    /// Hold the blank in the 4th axis instead of clamping it to the table.
    ///
    /// Omitted — every job before a rotary existed — is a flat blank. Present, `shape` is
    /// `cylinder` (default) or `square`, `diameter` is the blank's diameter or side, and `length`
    /// is how far it reaches from the chuck. Every entry in `placements` is then an index
    /// (`a_deg`), and the program turns **A** between them. The rotary centre comes from the
    /// machine profile (`centre_x`, 46.0 mm on a C1 with the standard 4th axis); give `centre_x`
    /// only when the probe has measured a real mounting that differs from nominal.
    #[serde(default)]
    pub rotary: Option<CamRotaryParam>,
    /// **Plan on this body even though its own triangulation is degenerate** (default false).
    ///
    /// `cam.job.create` and `cam.plan` read the body the way `cam.machinability` does — one
    /// tessellation, zero-area faces and vanishing triangles — and refuse a body carrying either,
    /// quoting the measurement, because every floor, level and height a plan reads comes off that
    /// surface: the height map's parity reads a pair of no-area triangles as a wall and a hole at
    /// once, so a plan made from such a body can disagree with `cam.verify` about what the part is
    /// (the E13g cover lid's six countersunk mouths were planned as pockets that way).
    ///
    /// The remedy is to re-export the part, not this. It exists for the operator who has looked at
    /// the finding on this very body and decided to go ahead anyway: set it only then, and expect
    /// `cam.verify` to be the only statement about the program that can be trusted.
    #[serde(default)]
    pub allow_degenerate: Option<bool>,
}

/// A rotary job's blank, as `cam.job.create` takes it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamRotaryParam {
    /// `cylinder` (default), `square` or `rect`.
    pub shape: Option<String>,
    /// The blank's diameter (cylinder), or its side (square — `side` says it too), mm.
    pub diameter: Option<f64>,
    /// A square bar's side, mm. The same number `diameter` has always meant for a square.
    pub side: Option<f64>,
    /// A rectangular bar's width along Y at A0, mm (`rect`).
    pub width: Option<f64>,
    /// A rectangular bar's height along Z at A0, mm (`rect`). A bar whose width and height differ
    /// stands differently at each index — 50 × 20 faced at A0 is 50 wide and 20 tall, and 20 wide
    /// and 50 tall a quarter turn later.
    pub height: Option<f64>,
    /// How far the blank reaches from the chuck, mm.
    pub length: Option<f64>,
    /// Optional safe clearance from the chuck face (`X = 0`) along the blank, mm.
    /// When set, automatically adds a `"chuck"` keep-out volume covering the chuck jaws
    /// and stub (`X <= chuck_clearance`) so facing, pocketing, and `cam.verify` keep the
    /// cutter, shank, and collet out of the steel chuck across every index.
    pub chuck_clearance: Option<f64>,
    /// The measured rotary centre along X, mm. Omitted is the machine profile's nominal.
    pub centre_x: Option<f64>,
    /// Where the blank's cross-section centre sits from the rotary axis, mm along Y. Omitted is
    /// zero: a blank hung on the axis, which is what every blank before an off-centre one could be
    /// described was.
    pub centre_y: Option<f64>,
    /// Where the blank's cross-section centre sits from the rotary axis, mm along Z. Omitted is
    /// zero.
    pub centre_z: Option<f64>,
    /// Whether the free (`+X`) end of the blank is independently supported by a live tailstock.
    /// Omitted / `false` means chuck-only workholding (attachment requires connectivity to `X = 0`).
    #[serde(default)]
    pub tailstock: Option<bool>,
}

/// One position on the plate a flip is registered on, mm from its front-left corner.
///
/// Taken as `{"x": 98, "y": 76}` or as `[98, 76]`: the object is the schema's own shape, and the
/// pair is there because an operator measuring a hole thinks in coordinates, not in keys.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamFlipPinPos {
    /// Millimetres to the right of the plate's front-left corner.
    pub x: f64,
    /// Millimetres away from the operator, from the plate's front edge.
    pub y: f64,
}

impl<'de> Deserialize<'de> for CamFlipPinPos {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Repr {
            Pos {
                x: f64,
                y: f64,
            },
            Pair([f64; 2]),
        }
        Ok(match Repr::deserialize(d)? {
            Repr::Pos { x, y } => CamFlipPinPos { x, y },
            Repr::Pair([x, y]) => CamFlipPinPos { x, y },
        })
    }
}

/// The two pins a flip is registered on: two plate holes by id, or two positions the operator
/// defines himself — the holes he drilled into a carrier, a sub-plate or a spoilboard.
///
/// A pair of plate holes is spelled by its ids (`["Q3", "C9"]`, what every job that could already
/// be pinned has), and a pair of defined positions by its coordinates in the plate's frame
/// (`[{"x": 98, "y": 76}, {"x": 262, "y": 164}]`, or `[[98, 76], [262, 164]]`). Both are two
/// points on the plate, and the flip is the same reflection about the line through them.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum CamFlipPinsParam {
    /// Two holes of the machine's plate, by id.
    Plate([String; 2]),
    /// Two positions in the plate's frame, in millimetres, defined by the operator.
    Defined([CamFlipPinPos; 2]),
}

impl CamFlipPinsParam {
    /// The ids, when this names holes of the plate.
    pub fn plate(&self) -> Option<&[String; 2]> {
        match self {
            CamFlipPinsParam::Plate(ids) => Some(ids),
            CamFlipPinsParam::Defined(_) => None,
        }
    }

    /// The two positions, when the operator defined them.
    pub fn defined(&self) -> Option<[[f64; 2]; 2]> {
        match self {
            CamFlipPinsParam::Plate(_) => None,
            CamFlipPinsParam::Defined(points) => Some([[points[0].x, points[0].y], [points[1].x, points[1].y]]),
        }
    }
}

impl From<&CamFlipPinsParam> for solidcraft_doc::cam::SetupPins {
    fn from(p: &CamFlipPinsParam) -> Self {
        match p {
            CamFlipPinsParam::Plate(ids) => solidcraft_doc::cam::SetupPins::Plate(ids.clone()),
            CamFlipPinsParam::Defined(points) => solidcraft_doc::cam::SetupPins::Defined([
                solidcraft_doc::cam::FlipPinPoint { x: points[0].x, y: points[0].y },
                solidcraft_doc::cam::FlipPinPoint { x: points[1].x, y: points[1].y },
            ]),
        }
    }
}

/// One setup's blank, as `cam.job.create` takes it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamSetupPlacementParam {
    /// The blank's centre, mm from the plate's front-left corner. Omitted is the plate's centre.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blank_xy: Option<[f64; 2]>,
    /// The two pins a pin in each holds the blank on: plate holes by id (`["P3", "C9"]`), or
    /// positions the operator defines in the plate's frame (`[{"x": 98, "y": 76}, …]`) — the holes
    /// he drilled into a carrier, a sub-plate or a spoilboard. Omitted is clamps and a hand re-zero
    /// after the flip — the route that needs no hardware and always works.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pins: Option<CamFlipPinsParam>,
    /// Whether this setup is the blank turned over (`true`) or side A (`false`).
    #[serde(default)]
    pub flip: bool,
    /// Which of the blank's mid-lines it turns about: `x` (default, front-to-back, Y mirrors) or
    /// `y` (left-to-right, X mirrors).
    #[serde(default)]
    pub flip_axis: Option<String>,
    /// **The corner of the blank, as it lies for this setup, that the program's X0 Y0 sits on:**
    /// `front_left`, `front_right`, `back_left` or `back_right` — the same words the setup sheet
    /// prints. Omitted is the job origin's corner carried through this side's flip (the same
    /// physical corner of the block), which is what every two-sided job did before a side could
    /// pick one. Naming it is the re-zero for a blank whose second side cannot be registered on
    /// the corner the first one used, and it is realised in the posted program — every coordinate,
    /// not a note on the page.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero_corner: Option<String>,
    /// Where the 4th axis is turned for this setup, degrees (default 0). Read only on a rotary
    /// job, where each setup is one index of the same blank and the post writes the `A` word
    /// between them.
    #[serde(default)]
    pub a_deg: Option<f64>,
}

/// One cutter of a multi-tool job, as `cam.job.create` takes it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamToolParam {
    /// The tool's slot in the machine's ATC, `1..=atc.slots` — the number the program's `M6 T<n>`
    /// changes to. This is the job's own numbering, not the library's: the library's
    /// `library_number` is a family label, and 85 of its tools carry the same one.
    ///
    /// Named either way a pocket is read: `10`, or the program's word `T10` (`t10` too) — the
    /// same reader as [`CamJobParams::tool_number`], and so also the one `cam.tools.set` reads a
    /// rack row's slot with. A word that is neither form is refused with the sentence naming both.
    #[serde(deserialize_with = "atc_slot_required")]
    pub number: i64,
    /// A tool of the built-in library, as `tool.library` names it
    /// (`ball-endmills/makera-metal-1-3mm`). Its geometry and its material preset come from there.
    #[serde(default)]
    pub library: Option<String>,
    /// The material preset to take the cutting numbers from (`Aluminum`, `Hardwood`, …). Omitted,
    /// the tool's own first preset is used, and the reply and the setup sheet say which.
    #[serde(default)]
    pub material: Option<String>,
    /// Cutting diameter, mm (default: the library tool's).
    #[serde(default)]
    pub diameter: Option<f64>,
    /// The shank the collet grips, mm (default: the library tool's shaft, else the diameter).
    #[serde(default)]
    pub shank: Option<f64>,
    /// Flute count (default: the library tool's).
    #[serde(default)]
    pub flutes: Option<u32>,
    /// Usable flute length, mm (default: the library tool's). This is what bounds how deep an
    /// operation may cut: deeper than the flute length and the shank rubs the wall.
    #[serde(default)]
    pub flute_length: Option<f64>,
    /// Overall length, mm: tip to the end of the shank (default: the library tool's). The
    /// simulation draws the cutter to this length.
    #[serde(default)]
    pub overall_length: Option<f64>,
    pub stickout_mm: Option<f64>,
    pub substrate: Option<String>,
    pub core_ratio: Option<f64>,
    pub holder_compliance_um_per_n: Option<f64>,
    /// Full included angle of a pointed tip, degrees (default: the library tool's). A drill with
    /// none is drawn at the ISO 118° point; an engraving or chamfer bit with none is not drawn as
    /// a cone at all, because its angle is what a cone is.
    #[serde(default)]
    pub tip_angle: Option<f64>,
    /// Corner radius of a flat cutter, mm (default: the library tool's).
    #[serde(default)]
    pub corner_radius: Option<f64>,
    /// The flat at the point of a V-bit, mm (default: the library tool's).
    #[serde(default)]
    pub tip_diameter: Option<f64>,
    /// Spindle speed, rpm (default: the preset's).
    #[serde(default)]
    pub rpm: Option<f64>,
    /// Cutting feed, mm/min (default: the preset's; a drill preset has none, and the drilling feed
    /// is derived from its spindle speed — see `cam.toolpath.add`'s `drill`).
    #[serde(default)]
    pub feed: Option<f64>,
    /// Feed per revolution, mm/rev: the chipload the tool takes per turn of the spindle.
    ///
    /// A drill is set up this way — a chipload, not a feed rate — and the engine converts it with
    /// the formula rather than a pre-converted number:
    /// `feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]`. A drill's only cutting motion is
    /// its plunge, so its plunge rate is derived the same way; without a chipload (the Makera
    /// pack publishes none for any of its 240 drill presets) a drill feeds at its published plunge
    /// rate and the tool's `notes` say so.
    #[serde(default)]
    pub feed_per_rev: Option<f64>,
    /// Plunge feed, mm/min (default: the preset's).
    #[serde(default)]
    pub plunge: Option<f64>,
    /// Axial depth of cut per pass, mm (default: the preset's, else the job's).
    #[serde(default)]
    pub stepdown: Option<f64>,
    /// Radial engagement between passes, mm (default: the preset's, else the job's).
    #[serde(default)]
    pub stepover: Option<f64>,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill` (default: the library
    /// tool's kind, else `flat`). A `drill` is a cutter the `drill` operation requires.
    #[serde(default)]
    pub kind: Option<String>,
    /// The name the setup sheet prints (default: the library tool's name, else `T<slot>`).
    #[serde(default)]
    pub name: Option<String>,
    /// This cutter is fitted **by hand**, not fetched from the ATC (default false).
    ///
    /// True, the program posts no `M6` for it at all: the operator chucks it and zeroes Z before
    /// the run, and the change block is written with the fetch removed. The consequence is on the
    /// job as a note and on `cam.verify` as a limit — there is no `G43` in this dialect and the
    /// `M6` is what drives the fixed setter, so **no length is measured** and the operator's own Z
    /// zero is the only one the machine has. One hand-loaded cutter per program, and it has to be
    /// the one the program runs first: a second, or a mid-program swap, is refused.
    #[serde(default)]
    pub hand_loaded: bool,
}

/// The parameters of `cam.job.set`: the job's own numbers, edited **in place**.
///
/// A blank is a fact about the block clamped to the table, not about the program cut into it, so
/// changing one must not cost a job. `cam.job.create` starts a new job — it plans a fresh setup
/// and the previous job's operations are gone with it — and before this command existed that was
/// the only way the panel's stock fields could reach the engine, which is what an operator met the
/// moment they corrected a blank size: every toolpath, the origin and the rack's flute lengths
/// went with it.
///
/// Every field is optional and only what is given moves; everything not named — the operations,
/// their order and depths, the origin, the rack, the keep-outs, the fixtures, the machine — is
/// carried across untouched, and every operation is planned again on the stock as it now is.
/// A stock that cannot contain the part is **refused** rather than silently rebuilt: the setup is
/// planned before anything is written, so a refusal leaves the job exactly as it was.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamJobSetParams {
    pub flex_fail_um: Option<f64>,
    /// The blank, `[x, y, z]` mm. Every side has to be a positive number.
    #[serde(default)]
    pub stock: Option<[f64; 3]>,
    /// Where the part sits in the blank, `[x, y, z]` mm: X and Y are the part's box centre from
    /// the blank's centre, Z is the part's bottom above the blank's floor. Refused when the part
    /// no longer fits where it is put.
    #[serde(default)]
    pub part_offset: Option<[f64; 3]>,
    /// How the part is aligned in the blank: `centre` or `front_left`. Naming it re-derives
    /// `part_offset` from the blank the job has now, the part's own footprint and `margin` — the
    /// command the panel's alignment picker sends. It is the one thing that moves a stored offset
    /// besides `part_offset` itself, and it only does so because it was asked for.
    #[serde(default)]
    pub align: Option<String>,
    /// The margin between the part and the blank's front and left edges, mm, when `align` is
    /// `front_left`. Omitted with an alignment named, [`solidcraft_doc::cam::DEFAULT_EDGE_MARGIN`]
    /// (5 mm) is used. It is also the margin a job created with `align` and no `stock` is fitted
    /// with. A margin on its own moves nothing: it is the number an alignment is derived with.
    #[serde(default)]
    pub margin: Option<f64>,
    #[serde(default)]
    pub blank_xy: Option<[f64; 2]>,
    /// Where the blank sits for **each setup** of the job, in the plate's own frame: entry 0 is
    /// side A as the part is modelled, entry 1 is side B with the blank turned over.
    ///
    /// This is the command that turns a job that already has its toolpaths into a two-sided one.
    /// `cam.job.create` can start a job with `placements`, but it starts with no operations —
    /// so before this field existed the only way to give a job a second setup was to throw away
    /// every operation it had. The list is set whole, exactly as the rack and the keep-outs are,
    /// and every operation is planned again for the setup it names.
    ///
    /// A list with more entries than the operations can name is refused rather than trimmed: an
    /// operation whose `setup` is past the end of this list would be one no program posts.
    #[serde(default)]
    pub placements: Option<Vec<CamSetupPlacementParam>>,
    /// Height above the blank's top the cutter flies at between cuts, mm.
    #[serde(default)]
    pub safe_z: Option<f64>,
    /// Height above the blank's top the cutter retreats to at the end of an operation, mm. Refused
    /// below `safe_z`: a park under the height the rapids fly at is a collision waiting for a
    /// clamp.
    #[serde(default)]
    pub retract_z: Option<f64>,
    /// The blank's material: what the planner's plunge policy is chosen from, and what the header
    /// and the spreadsheet print. The rack keeps its own numbers — they are facts about the
    /// cutters and the rate they were resolved for — so `cam.tools.set` is the command that
    /// re-prices them for a new material.
    #[serde(default)]
    pub material: Option<String>,
    /// **How every operation of this job gets down into the material**, unless the operation says
    /// otherwise: `auto` (the planner's choice), `helix`, `ramp` or `plunge`. Setting it replans
    /// every operation that does not carry its own word, so a job whose holes were plunged can be
    /// asked to helix from one place. A turn the geometry or the cutter cannot make is refused on
    /// that operation's row, with the numbers that ruled it out.
    #[serde(default)]
    pub entry: Option<String>,
    /// **The cutters this machine may be loaded with**, by library id — the job's `loadable` list,
    /// set whole, exactly as `cam.job.create` takes it. This is the drawer the operator maintains:
    /// `cam.plan`'s `auto_load` proposes mounting only these, because the rack is what the ATC
    /// really carries and a library cutter outside it is an `M6` to an empty pocket (t_5bcc74fd).
    ///
    /// An empty list is a statement — "no spares" — not "leave it alone": it is how the operator
    /// withdraws a cutter he no longer wants proposed. Omitted leaves the list as it is.
    #[serde(default)]
    pub loadable: Option<Vec<String>>,
}

/// The parameters of `cam.tools.set`: the job's rack, whole.
///
/// This is what the Manufacture panel posts when a tool row is edited, because the alternative —
/// `cam.job.create` with the single-cutter fields — would drop the job's operations, and a job
/// that lost its toolpaths is a worse thing than a job with a stale number. The rack is set as
/// one list, so adding a pocket, removing one and changing a tool's speed are the same edit: the
/// operations keep the slots they name, and every one of them is planned again against the tools
/// that are now in those pockets.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamToolsSetParams {
    /// Every tool the job holds, one per ATC pocket, exactly as `cam.job.create` takes them. A
    /// tool may name a `library` entry and a `material` preset, and any field given overrides it.
    pub tools: Vec<CamToolParam>,
}

/// One no-go volume a job declares: a clamp, a fixture plate, the chuck, a part already bolted to
/// the table — a volume the program must not enter.
///
/// The coordinates are in the **job's own frame**: X and Y centred on the blank, Z = 0 at its top
/// and cutting negative. `kind` picks the shape — `box` (`min`, `max`), `cylinder` (`centre`,
/// `diameter`, `z`) or `body` (a body of the design that *is* the fixture, named by `body`, whose
/// own box becomes the volume). `margin` is the clearance held around it, mm.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamKeepOutSpec {
    /// The operator's own name for it: `rear clamp`, `fixture plate`, `chuck`. It is what a
    /// finding, the setup sheet and the viewport print.
    pub name: String,
    /// `box` (default), `cylinder`, `prism` or `body`.
    #[serde(default)]
    pub kind: String,
    /// `box`: the lower corner, `[x, y, z]` mm in the job's frame.
    #[serde(default)]
    pub min: Option<[f64; 3]>,
    /// `box`: the upper corner, `[x, y, z]` mm.
    #[serde(default)]
    pub max: Option<[f64; 3]>,
    /// `cylinder`: the axis in X and Y, mm.
    #[serde(default)]
    pub centre: Option<[f64; 2]>,
    /// `cylinder`: the outside diameter, mm.
    #[serde(default)]
    pub diameter: Option<f64>,
    /// `cylinder`: its bottom and top, mm.
    #[serde(default)]
    pub z: Option<[f64; 2]>,
    /// `body`: the design body that is the fixture.
    #[serde(default)]
    pub body: Option<String>,
    /// The plate hole this volume is bolted into, by the id printed beside it (`Q6`).
    ///
    /// A clamp stands in a tapped hole, so naming the hole is how the operator says where the
    /// clamp is without retyping a measurement: the axis comes from the machine profile's own
    /// `bed.holes`, and `diameter` and `z` say how wide and how tall the clamp's body is. The same
    /// id is what `cam.verify` reads to stop asking whether that hole holds a clamp — a hole a
    /// keep-out names is occupied, and the tool's clearance to it is then checked exactly, as a
    /// failure (`obstacle`), rather than guessed at as a warning.
    #[serde(default)]
    pub plate_hole: Option<String>,
    /// The clearance held around the volume, mm. A fixture measured with a rule is not modelled to
    /// a tenth, so this is stated rather than assumed; it defaults to
    /// `solidcraft_doc::cam::KEEPOUT_MARGIN_MM` (1 mm).
    #[serde(default = "one_mm")]
    pub margin: f64,
    /// `prism`: the closed profile, in the plane square to `axis`, mm — `[[x, z], …]` for a `y`
    /// prism, `[[x, y], …]` for a `z` one, `[[y, z], …]` for an `x` one.
    ///
    /// This is what lets a **vise jaw** be declared as the L it is rather than as the box around
    /// it: the step, the relief and the chamfer of a real jaw are all in the profile, and a tool
    /// that passes over the low half and into the high half is a crash the box could not have
    /// said anything about.
    #[serde(default)]
    pub profile: Option<Vec<[f64; 2]>>,
    /// `prism`: which way the profile is extruded — `y` (the default: a jaw runs front to back),
    /// `x` or `z`.
    #[serde(default)]
    pub axis: Option<String>,
    /// `prism`: the prism's extent along `axis`, mm.
    #[serde(default)]
    pub span: Option<[f64; 2]>,
}

fn one_mm() -> f64 {
    solidcraft_doc::cam::KEEPOUT_MARGIN_MM
}

/// The parameters of `cam.keepout.set`: the job's whole keep-out list.
///
/// The list is set in one go, the way the rack is: adding a clamp, moving one and removing one are
/// the same edit, and every operation is planned again against the volumes that now stand on the
/// table. An empty list clears them — a job with no keep-outs posts the program it posted before.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamKeepOutSetParams {
    #[serde(default)]
    pub keepouts: Vec<CamKeepOutSpec>,
}

/// The parameters of `cam.fixture.set`: the job's whole fixture list.
///
/// A fixture is a solid that really stands on the table — a vise jaw, a parallel, a clamp strap —
/// and the list is set whole, exactly as the keep-outs are. The difference is who reads it: a
/// keep-out is a volume the *planner* routes around, a fixture is a solid the **check** sweeps the
/// whole tool against. An empty list clears them, and a job with no fixtures checks and posts byte
/// for byte what it did before.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamFixtureSetParams {
    #[serde(default)]
    pub fixtures: Vec<CamKeepOutSpec>,
}

/// One keep-out as the job holds it, resolved into the job's frame: what the viewport draws and
/// what the sheet and a caller read.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamKeepOutView {
    /// The operator's own name for it.
    pub name: String,
    /// `box` or `cylinder` — a design body was resolved to its own box.
    pub kind: String,
    /// The volume's corners, `[x, y, z]` mm in the job's frame, margin **excluded**.
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// The axis, for a cylinder, mm.
    pub centre: [f64; 2],
    /// The outside diameter, for a cylinder, mm.
    pub diameter: f64,
    /// The bottom and top, for a cylinder, mm.
    pub z: [f64; 2],
    /// The plate hole it is bolted into (`Q6`), or empty when the operator did not name one.
    pub plate_hole: String,
    /// The clearance held around it, mm.
    pub margin: f64,
    /// The volume in one sentence, as a finding and the sheet print it.
    pub words: String,
    /// For a prism, the axis it is extruded along (`x`, `y` or `z`); empty for every other shape.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub axis: String,
    /// For a prism, its profile in the plane square to `axis` — what the viewport draws. Empty for
    /// every other shape.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub profile: Vec<[f64; 2]>,
    /// For a prism, its extent along `axis`, mm. `[0, 0]` for every other shape.
    #[serde(skip_serializing_if = "span_view_unset")]
    pub span: [f64; 2],
}

/// Whether a view's prism span is unset, so a box or a cylinder writes no `span`.
pub(crate) fn span_view_unset(s: &[f64; 2]) -> bool {
    s[0] == 0.0 && s[1] == 0.0
}

/// The parameters of `cam.toolpath.set`: which operation to change, the ATC slot it runs in, and
/// the part of its face it cuts.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamToolpathSetParams {
    /// The operation's id, as `cam.toolpath.add` returned it.
    #[serde(default)]
    pub id: Option<String>,
    /// The operation's position in the list, counting from 0.
    #[serde(default)]
    pub index: Option<u64>,
    /// The ATC slot of the job tool this operation runs with (`cam.job`'s `tools[].slot`). A slot
    /// the job does not hold is refused with the ones it does, and a `drill` cannot be given an
    /// operation that cuts sideways.
    #[serde(default)]
    pub tool: Option<i64>,
    /// **The face this operation is planned on**, moving it to another horizontal face of the
    /// job's own body (`cam.job`'s `face` prints the number this takes, and `cam.model.faces`
    /// lists them). Omitted leaves the face it has.
    ///
    /// Moving an operation to another surface re-reads everything about it that was measured on
    /// the old one: its `region` loops are ordinals of the old face and its depth is below the
    /// top of the stock for a cut on the old surface. So a face move must say what the operation
    /// cuts again — `region` or `clear_region` — and is refused when it says neither, rather than
    /// carrying numbers that meant something else.
    #[serde(default, deserialize_with = "face_param")]
    pub face: Option<CamFaceParam>,
    /// The part of its face the operation cuts, replacing a region it already had. Omitted leaves
    /// the region as it is.
    #[serde(default)]
    pub region: Option<CamRegionParam>,
    /// Cut the whole face again, dropping any region the operation had. Refused together with
    /// `region`, which says to pick one.
    #[serde(default)]
    pub clear_region: bool,
    /// The hole diameter a `drill` or a `bore` filters its holes by, mm, replacing one it had.
    /// Omitted leaves it as it is; `clear_hole_diameter` drops it.
    #[serde(default)]
    pub hole_diameter: Option<f64>,
    /// Take every round hole of the face again, dropping the operation's hole filter.
    #[serde(default)]
    pub clear_hole_diameter: bool,
    /// The plate holes a `drill` cuts, replacing the ones it had, by id on the table (`P3`) — a
    /// bare id or `{id, depth}`. Omitted leaves the selection as it is; `clear_bed_holes` empties
    /// it, and the operation goes back to drilling the face's own holes.
    #[serde(default)]
    pub bed_holes: Option<Vec<CamBedHoleParam>>,
    /// Drill the face's own holes again, dropping the operation's plate-hole selection.
    #[serde(default)]
    pub clear_bed_holes: bool,
    /// What keeps this operation cool, replacing what it had: `air` (`M7` … `M9`), `vacuum`
    /// (`M801 S100` … `M802`), `auto_vacuum` (`M331` … `M332`), `external` (`M851 S100` …
    /// `M852`), or `off` to turn it off again. Omitted leaves the operation's choice as it is.
    ///
    /// The codes are the machine's documented ones and they bracket this operation on its own:
    /// the air is on for its cuts and off at its end, so an operation after it never inherits it.
    #[serde(default)]
    pub coolant: Option<String>,
    /// The path a `trace` follows, replacing the one it had (see `cam.toolpath.add`'s `path`).
    #[serde(default)]
    pub path: Option<Vec<CamPathParam>>,
    /// How the cutter gets down: `auto`, `helix`, `ramp` or `plunge`, replacing the word it had.
    #[serde(default)]
    pub entry: Option<String>,
    /// The lead the cutter enters the cut along, replacing the one it had; `clear_lead_in` drops it
    /// and goes back to entering on the geometry.
    #[serde(default)]
    pub lead_in: Option<CamLeadParam>,
    #[serde(default)]
    pub clear_lead_in: bool,
    /// The lead it leaves along, replacing the one it had; `clear_lead_out` drops it.
    #[serde(default)]
    pub lead_out: Option<CamLeadParam>,
    #[serde(default)]
    pub clear_lead_out: bool,
    /// How far past the seam of a closed trace or contour to keep cutting, mm.
    #[serde(default)]
    pub overlap: Option<f64>,
    /// Reduce feed at concave wall turns unless the feed is pinned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_feed: Option<bool>,
    /// Peel tight concave profile turns and roll tangentially around sharp convex vertices.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_relief: Option<bool>,
    /// Schedule contour feed from changes in remaining stock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transition_feed: Option<bool>,
    /// Parallel only. one_way_climb or compensated_bidirectional. Empty restores legacy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallel_mode: Option<String>,
    /// Maximum vertical spacing of intermediate rough3d rest shelves, mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_up_mm: Option<f64>,
    /// Restrict rough3d to the material left by earlier operations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_3d: Option<bool>,
    /// Ignore 3D stock excess at or below this height in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub residual_tolerance_mm: Option<f64>,
    /// Prefer a straight outer wall away from tab transitions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smart_seam: Option<bool>,
    /// Try clearance-checked tangential leads on a pre-roughed outer finish.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_leads: Option<bool>,
    /// The angle a ramp entry descends at, degrees.
    #[serde(default)]
    pub ramp_angle: Option<f64>,
    /// Pocket clearing strategy (auto, offset, raster or adaptive).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strategy: Option<String>,
    /// The literal blocks spliced into this operation's program, replacing the ones it had;
    /// `clear_blocks` drops every one of them.
    #[serde(default)]
    pub blocks: Option<Vec<CamBlockParam>>,
    #[serde(default)]
    pub clear_blocks: bool,
    /// **The holding tabs this contour leaves standing**, replacing the ones it had: how many, how
    /// wide along the wall, how tall above the cut floor and where the first one starts. Omitted
    /// leaves them as they are; `clear_tabs` drops every one, so the pass frees the part outright.
    ///
    /// Only a `contour` cuts a profile, and only a profile is held by tabs, so any other operation
    /// is refused by name. The pass is planned again with them, at the depth it already has, so a
    /// count that does not fit round the profile it really follows is refused with the profile's
    /// own perimeter — which is how "3 tabs of 4 mm do not fit around a 15.71 mm profile" is told
    /// from a wrong region rather than presented as a programme that posts.
    #[serde(default)]
    pub tabs: Option<CamTabsParam>,
    /// Drop the operation's holding tabs, so the cut releases the part itself.
    #[serde(default)]
    pub clear_tabs: bool,
    /// **The numbers this operation runs at**, replacing the ones it states: the same six
    /// `cam.job` prints in an operation's `cut` (`feed`, `plunge`, `rpm`, `stepdown`, `stepover`,
    /// `stock_to_leave`). Any field absent from the object keeps the number the operation has.
    ///
    /// A number given here is a number the operator decided, so a later `refresh_cut` leaves it
    /// alone — the same rule `cam.toolpath.add` follows. `stock_to_leave` is the allowance a
    /// roughing pass leaves on a wall for the finishing pass behind it, mm.
    #[serde(default)]
    pub cut: Option<CamCutParam>,
    /// **Re-derive this operation's numbers from its cutter's material preset.**
    ///
    /// An operation carries the numbers it was added with, which is right for a number an operator
    /// typed and wrong for one nobody did: a job that learns its material — or whose cutter's
    /// preset is corrected — otherwise keeps the snapshot it took at creation for ever. A number
    /// the request *stated* (`CamOperation::cut_typed`) is a decision and is kept and reported; a
    /// number it did not is let go, so the operation follows the preset from then on. The reply's
    /// `cut_refresh` lists every number that moved, from → to.
    ///
    /// Refused when **every** number the operation states was typed: there is nothing a refresh
    /// may touch, and answering "nothing to do" would read as the command having failed.
    ///
    /// **With no `id` or `index`, the refresh is the whole set-up's**: every operation is
    /// re-derived from its own cutter's preset, the reply's `cut_refresh` carries
    /// `{"whole": true, "count", "ops": […]}` with one note per operation that moved, and the rows
    /// whose every number was typed are listed under `untouched` instead of stopping the rest. That
    /// is the shape a document written before a number had a provenance needs — it can hold
    /// hundreds of operations, and each one carries the number the job had when it was added.
    /// Nothing else may be given with a whole-job refresh: it sets numbers, not geometry.
    #[serde(default)]
    pub refresh_cut: bool,
}

/// A part of a face to machine: the ordinals of its boundary loops, or a boundary of the caller's
/// own. See `solidcraft_doc::cam::CamRegion`, which is what the setup keeps.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamRegionParam {
    /// The face's loop ordinals, counting from 1 (`cam.job` → `loops[].ordinal`). Loop 1 is the
    /// face's outline; a loop inside it bounds a pocket's mouth or a hole. Everything nested inside
    /// a chosen loop comes with it, as an island the cutter is kept clear of.
    #[serde(default)]
    pub loops: Vec<u64>,
    /// An explicit boundary, `[[x, y], …]`, mm in the job's stock frame (X and Y from the blank's
    /// centre). It must enclose an area, not cross itself, and lie on the face's material.
    #[serde(default)]
    pub polygon: Vec<[f64; 2]>,
    /// **The same boundary, in the spelling `cam.job` prints it in**: the view states a region's
    /// corners as `points` (`CamOpRegionView::points`), and that object is meant to be handed back
    /// whole. Nothing here but the corners: given with `polygon` it is the same boundary twice and
    /// the two must be one shape, so `polygon` wins and `points` is the report; given on its own it
    /// **is** the boundary.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub points: Vec<[f64; 2]>,
    /// The feature id of a sketch whose closed profiles this operation follows: the way to
    /// machine lettering, because `sketch.text` builds the letterforms as sketch geometry and
    /// this is what points the cutter at them. Each closed profile becomes the loop(s) it bounds,
    /// in the job's stock frame, resolved again every time the job is planned — so editing the
    /// text moves the cut. The sketch must lie in a plane parallel to the face.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sketch: Option<u64>,
    /// **The reading `cam.job` prints for this region**, echoed back: `kind` is the word the view
    /// gives it (`face`, `loops`, `polygon`, `sketch` or `silhouette`), and it is accepted so that
    /// an operation's own `region` object can be handed to `cam.toolpath.add` whole. `face` with
    /// nothing named beside it is **the whole face** ([`Self::whole_face`]) — the spelling the view
    /// prints for an operation that narrows nothing — and it is read for that; the other words are
    /// the view's name for one of the three forms below, which are what the selection uses.
    ///
    /// `silhouette` is the one word that names something no field below can: **the part's own
    /// release ring**, traced from the height field at every plan ([`Self::silhouette`]). It is
    /// how a `contour` is aimed at the part's outline when the machined face's own outer loop lies
    /// inside the part.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    /// The area (`area`) and the extent (`bounds`, `[x₀, y₀, x₁, y₁]` mm) the view measured for
    /// that region, echoed for the same reason and read by nothing: the plan measures them again
    /// from the geometry, which is what makes them a report rather than a parameter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounds: Option<[f64; 4]>,
    /// **Stock standing in a hole of the part**, rather than a patch of the face's own material:
    /// the boundary names the mouth of an opening that goes right through the part, and the column
    /// of blank standing in it is what this operation clears (see
    /// `solidcraft_doc::cam::CamRegion::column`).
    ///
    /// The plan writes this word when it has read the mouth off the part's own faces and found
    /// nothing standing in it, and until it was accepted here an operation with a column for a
    /// region could not be copied out of its own view: the word was dropped and the boundary then
    /// read as a patch of the face, which a mouth over air fails by construction. `cam.toolpath.add`
    /// and `cam.toolpath.set` therefore take it — but **the claim is checked, not believed**: the
    /// planner's own reading of the part is taken again on the boundary, and an operation whose
    /// ring has part material anywhere in it is refused. The word buys no exemption from the
    /// on-face test; it selects the one reading under which a boundary over a void is a cut.
    #[serde(default)]
    pub column: bool,
}

impl CamRegionParam {
    /// How many of the ways of naming a region this one uses, `kind: "silhouette"` counting as
    /// one: 1 is a region and 0 is the whole face.
    pub fn given(&self) -> usize {
        self.named_forms() + usize::from(self.kind.as_deref() == Some("silhouette"))
    }

    /// The three geometric ways of naming a region: loops, a boundary drawn (or printed), or a
    /// sketch. A boundary given both ways is one boundary — see [`Self::points`].
    fn named_forms(&self) -> usize {
        usize::from(!self.loops.is_empty())
            + usize::from(!self.polygon.is_empty() || !self.points.is_empty())
            + usize::from(self.sketch.is_some())
    }

    /// Whether this is **the part's own release ring**: `kind: "silhouette"` and nothing else
    /// named.
    ///
    /// A release cut follows the part's silhouette whenever the machined face's outer loop lies
    /// inside the part — on a part whose face is a boss or a pad, loop 1 is that boss's edge and a
    /// contour round it cuts through the part. The ring is traced from the same height field
    /// `cam.verify` judges a program against, so no loop ordinal names it and it is far too long
    /// to spell out as a polygon; this word asks for the traced ring itself, re-traced every time
    /// the job is planned. Only a `contour` takes it, and only cutting **outside** it
    /// (`side: "outside"`, which is what an omitted `side` means here) clears the part instead of
    /// running through it.
    pub fn silhouette(&self) -> bool {
        self.kind.as_deref() == Some("silhouette") && self.named_forms() == 0
    }

    /// Whether this is `cam.job`'s own spelling of **the whole face**: `kind: "face"` and nothing
    /// else named.
    ///
    /// The view prints a whole-face operation's region as `{"kind": "face", "area": …, "bounds":
    /// […], "loops": []}` — there are no loops to list, so the word is the whole of what it says.
    /// Reading that word here is what makes an operation's view the request that adds it: without
    /// it, the view's own spelling of "the whole face" would be the one form `cam.toolpath.add`
    /// refused, and every operation whose region is its whole face could not be copied at all.
    /// `area` and `bounds` are the view's measurements and stay unread.
    pub fn whole_face(&self) -> bool {
        self.kind.as_deref() == Some("face") && self.given() == 0
    }
}

/// The region an operation keeps, from the region the caller gave: `None` is the whole face.
///
/// **A sketch is the definition, so the loops beside it are dropped.** A region read back from
/// `cam.job` lists the loops a sketch resolved to at this plan beside the sketch itself: those are
/// the view's report of an area, not face loop ordinals, and a setup that saved them as its region
/// would cut whichever loops happen to carry those numbers after the drawing was edited. Storing
/// the sketch alone means the operation is always resolved from the drawing, exactly as it was
/// first added — and handing the printed region straight back is what makes that possible.
///
/// **The whole face is stored as no region at all**, which is how every operation cut before a
/// region existed and what `cam.job` prints as `kind: "face"` with no loops. A region that names
/// none of the three forms in any other words still names nothing, and is refused by the planner.
pub(crate) fn region_of(r: &CamRegionParam) -> Option<solidcraft_doc::cam::CamRegion> {
    if r.whole_face() {
        return None;
    }
    Some(solidcraft_doc::cam::CamRegion {
        loops: if r.sketch.is_some() { Vec::new() } else { r.loops.clone() },
        // A boundary is the same boundary in either spelling: `polygon` is the request's, and
        // `points` is how `cam.job` prints it, so an operation's own region object is added back
        // whole without the caller having to rename the field.
        polygon: if r.polygon.is_empty() { r.points.clone() } else { r.polygon.clone() },
        sketch: r.sketch,
        // **A boundary an operator draws is held to the face's own material; a column is a claim
        // about the part and is proved, not believed.** The word is accepted here so an operation
        // copied out of its own view can be added back as the cut it is — and the caller's claim is
        // re-read off the part where the operation is planned (`cam::ops::certify_column`), so a
        // ring with any material standing in it is refused rather than excused.
        column: r.column,
        // The part's own release ring, traced again at every plan — the one region a document
        // states by name rather than as geometry (see `CamRegion::silhouette`).
        silhouette: r.silhouette(),
    })
}

/// One bed hole an operation drills, in the caller's own words: its id on the plate, and its own
/// floor when it is not the operation's `depth`.
///
/// Given as a bare id (`"P3"`) or as an object (`{"id": "P3", "depth": 6}`), because the common case
/// — every hole at one depth — should not need a key typed for each of them.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamBedHoleParam {
    /// The hole's label on the plate (`P3`, `C9`), matched against the machine profile without
    /// case.
    pub id: String,
    /// This hole's floor, mm below the stock top, when it is not the operation's `depth`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth: Option<f64>,
}

/// **A hole an operation cuts where the face draws no loop of it**: a centre and a diameter, mm in
/// the job's stock frame.
///
/// The countersink's neck is the case that asked for it — the design's bore under the wall is a
/// cylinder face, not a loop, so `hole_diameter` has nothing on the face to pick and the column
/// stands in the blank. See `CamOperation::holes`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default)]
pub struct CamHoleParam {
    /// The centre, mm in the job's stock frame (X and Y centred on the blank) — the same frame a
    /// `region`'s `polygon` is drawn in and a `trace`'s `path` lies in.
    pub at: [f64; 2],
    /// The hole's diameter, mm.
    pub diameter: f64,
}

impl<'de> Deserialize<'de> for CamBedHoleParam {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Repr {
            Id(String),
            Hole {
                id: String,
                #[serde(default)]
                depth: Option<f64>,
            },
        }
        Ok(match Repr::deserialize(d)? {
            Repr::Id(id) => CamBedHoleParam { id, depth: None },
            Repr::Hole { id, depth } => CamBedHoleParam { id, depth },
        })
    }
}

/// The parameters of `cam.toolpath.add`: which operation to plan, on which face's area, how far
/// down to cut, and what to leave standing.
///
/// One request adds one operation — or a list of them, with `ops`. A list is planned whole before
/// any of it is put in the job, so a batch that fails at its fiftieth operation leaves the job
/// exactly as it was.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamAddParams {
    /// The operation: `face`, `pocket`, `adaptive` or `contour`. Left out when `ops` names a list.
    #[serde(default)]
    pub op: String,
    /// Several operations in one request, each an object of this same shape: `ops: [{op: "pocket",
    /// depth: 3, id: "rough"}, {op: "contour", depth: 3, id: "finish"}]`.
    ///
    /// **The fields beside `ops` are the settings every entry shares.** `{setup: "b", depth: 3,
    /// tool: "T2", cut: {feed: 800}, ops: [{op: "pocket", id: "rough"}, {op: "contour", id:
    /// "finish", face: 9}]}` is one request for two operations in setup B, both running T2 at 800
    /// mm/min, each 3 mm deep except where it states its own. An entry's own value wins; the fields
    /// that identify one operation (`id`, `index`, `path`, `region`, `tabs`, `edges`, `bed_holes`,
    /// `blocks`) are the entry's alone and are never inherited. Planned together, and added only if
    /// every one of them plans. For a list too large to send through an invocation, the CLI's
    /// `exec --in FILE` (or stdin) carries it without a command-line limit.
    #[serde(default)]
    pub ops: Vec<serde_json::Value>,
    /// The floor of the cut, mm below the top of the stock (positive). Defaults to the
    /// machined face; when that face is the top of the stock there is no face below it to cut
    /// down to, the call is refused and says so, because the depth is a machining decision,
    /// not a guess.
    #[serde(default)]
    pub depth: Option<f64>,
    /// **The cell the part's surface is read at**, mm, for a `waterline`, `parallel`, `pencil` or
    /// `rough3d` pass — the accuracy the pass is bought at, and the resolution the report's cusp and
    /// unreachable numbers mean anything beside.
    ///
    /// Defaults to the check's own cell (`DEFAULT_CELL_MM`, 0.15 mm), which is every surface pass
    /// planned before the control existed. A finer cell is a truer pass and a longer plan; a cell
    /// the stock cannot hold is refused with the range it can. Every other operation refuses it by
    /// name, because no planar pass reads a cell.
    #[serde(default)]
    pub cell: Option<f64>,
    /// How much to take off the top for the `face` operation, mm (positive, default 0.5).
    #[serde(default)]
    pub skim: Option<f64>,
    /// Which side of the boundary a `contour` cuts: `outside` (the default for a face at the
    /// top of the part) or `inside` (the default for a face below it).
    ///
    /// The default is not the same answer for every cut, and a parting cut is where it bites: a
    /// contour round the **outside** of the part at the part's own outline is `inside` by default
    /// when the job's face is below the stock's top, which puts the cutter on the part and leaves
    /// the offcut standing. Say `side: "outside"` to cut the other side of the line — the parting
    /// pass round a blank is `outside`, and its `tabs` then hold the part in the stock. Both
    /// readings are checked: this build reports the gouges and the material left standing either
    /// way, so the wrong one shows up in `cam.verify` rather than in the finished part.
    #[serde(default)]
    pub side: Option<String>,
    /// Holding tabs to leave across a `contour`'s profile. Only a contour cuts a profile, so
    /// any other operation is refused when this is given.
    #[serde(default)]
    pub tabs: Option<CamTabsParam>,
    /// The face to plan this operation on, when it is not the job's own: another horizontal
    /// face of the same body, resolved in the job's stock frame, which does not change.
    /// Defaults to the face `cam.job.create` was given.
    ///
    /// Named either way a job is read: the pair `{body, index}` this command has always taken, or
    /// the bare `index` `cam.job` prints for an operation's own `face` — read against the body
    /// this job machines, which is the only body an operation can be planned on anyway. So an
    /// operation copied out of a view is added back with the number the view printed, no
    /// translation.
    #[serde(default, deserialize_with = "face_param")]
    pub face: Option<CamFaceParam>,
    /// **Copy an operation this job already holds**, by its id: every field of the saved
    /// operation — the face it is planned on, the part of that face it cuts, its depth, its
    /// entry, its numbers, its tabs, its literal blocks — joins the job as a second operation,
    /// planned again against the material the program leaves at the copy's place in the run
    /// order. Nothing about the cut is retyped, so nothing can be left out of it.
    ///
    /// **A copy states nothing else.** `id` names the copy and `index` places it; any other field
    /// beside `copy` is refused by name, because a copy that also stated `depth` or `face` would
    /// be a different operation wearing the source's name — the silent difference this command
    /// exists to remove. Change the copy afterwards with `cam.toolpath.set`, or describe the
    /// operation by hand without `copy`.
    #[serde(default)]
    pub copy: Option<String>,
    /// Which setup of the job this operation runs in: 0 (default) is side A, the part as it is
    /// modelled; 1 is side B, the blank turned over.
    ///
    /// Named either way the job is read: `1` by its index, or `b` as the letter `cam.job` reports
    /// the operation's own `setup` — `a` / `0` is side A, `b` / `1` side B, and a rotary job's
    /// setups carry on `c`, `d`, … So an operation copied out of a view is added back with the
    /// word the view printed for it, no translation.
    ///
    /// A side-B operation is planned against the geometry as it stands after the flip: the face
    /// that pointed down now points up, so `face` names it in the body's own face order and the
    /// planner mirrors the body before reading it. That is what lets a pocket on the underside be
    /// cut at all, and its depth is the depth that face has once it is on top.
    #[serde(default, deserialize_with = "setup_param")]
    pub setup: Option<u8>,
    /// The part of that face this operation cuts — `{"loops": [2]}` or `{"polygon": [[x, y], …]}` —
    /// or `{"kind": "face"}` for the whole face, which is how `cam.job` prints an operation that
    /// narrows nothing, so an operation's own `region` object is the request that adds it again.
    /// Omitted cuts the whole face, which is what every operation did before a region existed.
    /// `cam.job` reports each loop's ordinal, area and boundary, so a caller can pick one without
    /// guessing, and the Manufacture viewport binds the loop you click to the operation you are
    /// editing. A `face` operation skims the whole blank, so it takes no region; a `drill` and a
    /// `bore` cut the holes the region (or the face) holds.
    #[serde(default)]
    pub region: Option<CamRegionParam>,
    /// The diameter of the holes a `drill` or a `bore` takes, mm. Omitted takes every round hole of
    /// the face (or of the region). A face carrying two hole sizes is otherwise not drillable at
    /// all: one bit cannot cut both, and each operation names the size it is for, so a Ø2.5 hole
    /// and a Ø3.4 hole are two operations by two bits.
    #[serde(default)]
    pub hole_diameter: Option<f64>,
    /// **The holes the face draws no loop of**, cut by a `drill` or a `bore`: `[{at: [x, y],
    /// diameter: d}, …]`, mm in the job's stock frame, in the order they are cut.
    ///
    /// A countersink's Ø2.2 neck is the case this exists for. Its mouth is a loop of the face and
    /// its bore is a cylinder face below the wall, so `hole_diameter` — which picks among the face's
    /// loops — can name neither: the column stands in the blank and `cam.verify` charges it as
    /// `missed_material`. Stating the hole is what makes that row expressible, and it is the object
    /// `cam.plan` proposes for a countersink's neck (t_be097478).
    ///
    /// A `drill` takes each hole's diameter as the bit it needs, within 0.05 mm as always; a `bore`
    /// takes any mounted cutter smaller than the hole. The row cuts exactly these holes, so a
    /// `region` or a `bed_holes` list beside them is refused.
    #[serde(default)]
    pub holes: Vec<CamHoleParam>,
    /// The holes of the machine's **plate** a `drill` cuts, by the id on the table (`P3`) — the
    /// mounting-hole job that needs no CAM plan at all. Each entry is a bare id or `{id, depth}`;
    /// the operation's `depth` is the floor for every hole that names none, and a hole's own
    /// `depth` overrides it. The coordinates are the bed's own, read from the machine profile when
    /// the operation is planned (never retyped), and the drill's diameter is the picked tool's.
    /// A selected hole outside the blank's footprint is accepted here — the toolpath shows where it
    /// would cut — and refused by `cam.gcode.export`, by the hole's name.
    #[serde(default)]
    pub bed_holes: Vec<CamBedHoleParam>,
    /// The operation's id. Defaults to `op-<n>`.
    #[serde(default)]
    pub id: Option<String>,
    /// The tool of a multi-tool job this operation runs with, by its ATC slot
    /// (`cam.job.create {tools: [{number: 2, …}]}`). Defaults to the job's first tool. A `drill`
    /// needs a `drill`-kind tool, and `bore` a cutter smaller than the hole.
    ///
    /// The slot is named either way the job is read: `2`, or `T2` as `cam.job` reports the
    /// operation's own `tool` — the same word its program changes to (`M6 T2`).
    #[serde(default, deserialize_with = "atc_slot")]
    pub tool: Option<i64>,
    /// The same slot in the other spelling `cam.job` prints it in: an operation's view states
    /// `tool: "T1"` and `slot: 1` side by side, and either one is what this command takes. Giving
    /// both is giving one number twice; two that disagree are refused by both values rather than
    /// guessed at, the same rule the `cut` object follows.
    #[serde(default, deserialize_with = "atc_slot")]
    pub slot: Option<i64>,
    /// Peck depth for a `drill`, mm (default: the rule the job's own stated material selects — one
    /// drill diameter in aluminium, three in plastic, capped at half the flute; `docs/mcp.md`,
    /// "The peck is the material's, capped by the flute"). A peck backs the drill out to break the
    /// chip and feeds back down; only a drill takes it.
    #[serde(default)]
    pub peck: Option<f64>,
    /// Cutting feed for this operation, mm/min (default: the job's).
    #[serde(default)]
    pub feed: Option<f64>,
    /// Plunge feed for this operation, mm/min (default: the job's).
    #[serde(default)]
    pub plunge: Option<f64>,
    /// Spindle speed for this operation, rpm (default: the tool's). The post writes an `M3` of
    /// its own before the operation when it differs.
    #[serde(default)]
    pub rpm: Option<f64>,
    /// Axial depth of cut per pass for this operation, mm (default: the job's).
    #[serde(default)]
    pub stepdown: Option<f64>,
    /// Radial engagement between passes for this operation, mm (default: the job's).
    #[serde(default)]
    pub stepover: Option<f64>,
    /// Material left standing on the wall for a finishing pass, mm (default 0). A `face`
    /// operation cuts no wall, so it is refused there.
    #[serde(default)]
    pub stock_to_leave: Option<f64>,
    /// **The numbers this operation runs at, as one object** — the same six `cam.job` reports in
    /// an operation's `cut`: `{"cut": {"feed": 800.0, "plunge": 200.0, "rpm": 12000.0,
    /// "stepdown": 1.0, "stepover": 0.6350, "stock_to_leave": 0.0}}`.
    ///
    /// It is the same six numbers as the fields beside `op`, given the way they are read back, so
    /// an operation the job already holds can be described again from its own view instead of
    /// being retyped from memory. Any field may be left out or `null` — the job's number stands in
    /// — and a number given here **and** beside `op` is refused unless the two agree, because it
    /// is one number with two spellings.
    #[serde(default)]
    pub cut: Option<CamCutParam>,
    /// Which way this operation's passes travel against the cutter's rotation: `climb` (the
    /// default, and what a finishing pass wants) or `conventional` (some machines, some materials,
    /// and every operator who says so).
    ///
    /// It is applied against the cutter's **real** rotation — the job's `spindle`, `M3` or `M4` —
    /// so `climb` means climb on either machine, which is why the same word can be honest here at
    /// all. A pass the geometry forces the other way (material within one cutter radius on both
    /// sides of it) is reported as `mixed` on the setup sheet, by name and by span, never silently.
    #[serde(default)]
    pub direction: Option<String>,
    /// What keeps this operation cool: `air`, `vacuum`, `auto_vacuum`, `external`, or `off`.
    ///
    /// It is the operation's own choice, turned on after its spindle is running and off again at
    /// the end of it, so the next operation starts with whatever it asked for — nothing inherits.
    /// `off` writes no code at all and is what every operation that never set one is.
    #[serde(default)]
    pub coolant: Option<String>,
    /// Where to put the operation in the run order, counting from 0 (default: after the last).
    /// The order is the program's order, and it is what `cam.toolpath.move` changes later.
    #[serde(default)]
    pub index: Option<u64>,
    /// The path a `trace` cuts, in the order the cutter runs it, mm in the job's stock frame:
    /// `[{"kind": "line", "from": [x0, y0], "to": [x1, y1]}, {"kind": "arc", "centre": [cx, cy],
    /// "radius": r, "start_deg": a0, "sweep_deg": sweep}, …]`.
    ///
    /// Pieces must meet end to start (a trace is one path, so a gap would be a rapid through the
    /// part), and the last piece may end where the first began, which makes the path closed. This
    /// is the operation that follows a line the operator drew — a slot's centreline, an arc from a
    /// sketch, the edge of a body — rather than the boundary of an area.
    #[serde(default)]
    pub path: Vec<CamPathParam>,
    /// How the cutter gets down into the material: `auto` (the planner's choice, the default),
    /// `helix`, `ramp` or `plunge`. A pocket or an adaptive pass takes any of the four; a contour
    /// and a trace take `ramp` and `plunge` — there is no area in either to spiral down in, and a
    /// helix is refused there by name. `off` is not a word: an entry is how the operation starts
    /// cutting, and every operation has one.
    #[serde(default)]
    pub entry: Option<String>,
    /// The arc or line the cutter enters the cut along: `{"kind": "arc", "size": 1.5, "side":
    /// "left"}`. `size` is the arc's radius or the line's length, mm, and `side` is the side of
    /// the direction of travel it leaves to (`left` by default). Written before the operation's
    /// first cut, at depth, so the wall is entered along the lead instead of being plunged into.
    #[serde(default)]
    pub lead_in: Option<CamLeadParam>,
    /// The same, leaving the cut at its end.
    #[serde(default)]
    pub lead_out: Option<CamLeadParam>,
    /// How far past the seam of a **closed** path to keep cutting, mm (default 0): the blend that
    /// takes the witness mark of the entry out of the wall. Refused on a path that does not close,
    /// and for traces refused together with `lead_out`, because the lead has already taken the cutter off the
    /// line rather than round the seam.
    #[serde(default)]
    pub overlap: Option<f64>,
    /// Reduce feed at concave wall turns unless the feed is pinned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_feed: Option<bool>,
    /// Peel tight concave profile turns and roll tangentially around sharp convex vertices.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_relief: Option<bool>,
    /// Schedule contour feed from changes in remaining stock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transition_feed: Option<bool>,
    /// Parallel only. one_way_climb or compensated_bidirectional. Empty restores legacy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallel_mode: Option<String>,
    /// Maximum vertical spacing of intermediate rough3d rest shelves, mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_up_mm: Option<f64>,
    /// Restrict rough3d to the material left by earlier operations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_3d: Option<bool>,
    /// Ignore 3D stock excess at or below this height in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub residual_tolerance_mm: Option<f64>,
    /// Prefer a straight outer wall away from tab transitions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smart_seam: Option<bool>,
    /// Try clearance-checked tangential leads on a pre-roughed outer finish.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_leads: Option<bool>,
    /// The angle a ramp entry descends at, degrees (default 2° on aluminium). A shallower angle
    /// needs a longer run of path to get down in, and the planner clips the ramp to the path it
    /// has rather than refusing a short one.
    #[serde(default)]
    pub ramp_angle: Option<f64>,
    /// Pocket clearing strategy (auto, offset, raster or adaptive).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strategy: Option<String>,
    /// Literal blocks spliced into the program at this operation: `[{"when": "start", "lines":
    /// ["M491", "(probe the setter)", "G4 P1"]}]`.
    ///
    /// `when` is `start` (after the spindle is running, before the first move) or `end` (after the
    /// last move, before the coolant goes off). This is the escape hatch for a code this build has
    /// no field for — a `M491`, a dwell, a comment — and it is held to the same rule the rest of
    /// the program is: a block may carry **no motion, no tool change and no canned cycle**, so
    /// nothing in it can move the machine to a place the check has not judged. A line that would is
    /// refused with its line number, never posted.
    #[serde(default)]
    pub blocks: Vec<CamBlockParam>,
    /// The groove width an `engrave` cuts at the surface, mm: the number a drawing of lettering
    /// states, from which the depth follows as `(width/2 − tip_radius) / tan(α/2)`.
    ///
    /// An engraving is given `width` **or** `depth`, never both: at a given tip angle they are one
    /// number with two spellings. Every other operation refuses it.
    #[serde(default)]
    pub width: Option<f64>,
    /// The deepest a `vcarve` may cut below the surface, mm — the flat left at the bottom of a
    /// region wider than the bit's point can reach.
    ///
    /// A V-carve's depth is derived from the channel width, not commanded, so leaving this out is
    /// the operation at its own word: as deep as the widest part of the region asks for.
    #[serde(default)]
    pub flat_depth: Option<f64>,
    /// **Which of the cut edges a `deburr` breaks**, by the ids `cam.edges` reports (`e1`, `e2`, …).
    ///
    /// Empty is the default the card asks for: every reachable rim whose upper face is the
    /// machined face — the top of every pocket, hole and the outline. Naming ids narrows it, and an
    /// id that is not a cut edge of this job is refused by name rather than silently breaking
    /// nothing. The rims themselves are read from the stock the operations ahead leave, so an edge
    /// that a reorder removes is an edge the pass no longer cuts.
    #[serde(default)]
    pub edges: Option<Vec<String>>,
    /// **The cutter whose work a `rest` pass finishes**, by ATC slot. Omitted reads the operation
    /// immediately before this one in the run order.
    ///
    /// A rest pass cuts the material this cutter could not reach: its diameter is the radius the
    /// reach arithmetic opens the source region by, so naming the wrong one is a wrong program —
    /// the row prints which cutter it read.
    #[serde(default)]
    pub reference_tool: Option<i64>,
    /// Where a `rest` pass reads its leftover from: `previous` (the default — the operation before
    /// it, which is the one whose corners this pass is finishing) or `stock` (the whole in-process
    /// stock over the face, judged against `reference_tool`'s reach).
    #[serde(default)]
    pub rest_source: Option<String>,
    /// **`Ignore stock less than`**, mm: the thinnest leftover a `rest` pass will chase. Leftover
    /// standing less than this above the floor is left alone, and so is a feather narrower than it —
    /// both are reported by area in the row's note, because a program that silently drops a corner is
    /// indistinguishable from one that missed it. Refused on any operation that is not a rest pass.
    #[serde(default)]
    pub ignore_below: Option<f64>,
}



/// **The one setup reader.** Every command that takes a setup (`cam.toolpath.add`, `cam.verify`,
/// `cam.verify.accept`, `cam.gcode.export`, `cam.setup_sheet`, `cam.edges`, `cam.path`,
/// `cam.sim.reset` / `run` / `check`, `cam.origin.set`) accepts the same two spellings and resolves
/// them to the same index: a letter (an index, `a` = 0, `b` = 1, and a rotary job's setups carry on
/// `c`, `d`, …) with an optional `side_` prefix, or the index itself (`0`, `1`, …).
///
/// Being generous on the reading is not a second vocabulary: what a word *means* is decided here
/// once, and the letter is the canonical name every reply, refusal, log and setup sheet prints —
/// `cam.job` states an operation's `setup` as `"b"`, the sheet heads the page `B`, and a refusal
/// says `setup B (1)`. The index beside it exists because a job stores an index and a rotary job's
/// setups have no traditional name.
pub fn setup_number(word: &str) -> Option<u8> {
    let word = word.trim().to_ascii_lowercase();
    let side = word.strip_prefix("side_").unwrap_or(&word);
    if side.len() == 1 {
        if let Some(c) = side.chars().next().filter(|c| c.is_ascii_lowercase()) {
            return Some(c as u8 - b'a');
        }
    }
    side.parse::<u8>().ok()
}

/// What a setup selector may say, in the one sentence every refusal quotes.
pub const SETUP_SPELLINGS: &str =
    "a setup is named `a` or `b` (`side_a` / `side_b`, any case) or by its index (`0`, `1`, …); a rotary job's setups carry on `c`, `d`, …";

fn setup_param<'de, D>(d: D) -> std::result::Result<Option<u8>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;
    match Option::<serde_json::Value>::deserialize(d)? {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(serde_json::Value::Number(n)) => match n.as_u64().and_then(|i| u8::try_from(i).ok()) {
            Some(i) => Ok(Some(i)),
            None => Err(D::Error::custom(format!("{SETUP_SPELLINGS}, not {n}"))),
        },
        Some(serde_json::Value::String(s)) => match setup_number(&s) {
            Some(i) => Ok(Some(i)),
            None => Err(D::Error::custom(format!("{SETUP_SPELLINGS}, not `{s}`"))),
        },
        Some(other) => Err(D::Error::custom(format!("{SETUP_SPELLINGS}, not {other}"))),
    }
}

/// The face an operation is planned on, named the way the caller has it: the pair `{body, index}`
/// this command has always taken, or the bare `index` `cam.job` reports the operation's `face` as.
///
/// Widened here and nowhere else, like `setup` and `tool` above: the field stays the pair, because
/// that is what the planning reads and what the refusal about a foreign body counts in. A bare
/// index carries no body, and the only body an operation can be planned on is the job's own — so
/// the pair's body check is simply not asked when there is no body to ask about.
fn face_param<'de, D>(d: D) -> std::result::Result<Option<CamFaceParam>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;
    match Option::<serde_json::Value>::deserialize(d)? {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(serde_json::Value::Number(n)) => match n.as_u64() {
            Some(index) => Ok(Some(CamFaceParam { body: String::new(), index })),
            None => Err(D::Error::custom(format!(
                "a face is the index `cam.job` prints (`0`), or the pair `{{\"body\": …, \"index\": …}}`, not {n}"
            ))),
        },
        Some(value @ serde_json::Value::Object(_)) => serde_json::from_value::<CamFaceParam>(value)
            .map(Some)
            .map_err(|e| D::Error::custom(format!("a face is the index `cam.job` prints, or the pair `{{\"body\": …, \"index\": …}}`: {e}"))),
        Some(other) => Err(D::Error::custom(format!(
            "a face is the index `cam.job` prints (`0`), or the pair `{{\"body\": …, \"index\": …}}`, not {other}"
        ))),
    }
}

/// One pocket-shaped value, read in every spelling the engine reports it in: `10` (the slot the
/// rack counts in) or `T10` / `t10` (the word the program changes to, `M6 T10`).
///
/// **This is the one reader behind every field that names a pocket** — an operation's `tool`
/// (`cam.toolpath.add`), the job's `tool_number` and a rack row's `number` (`cam.job.create`,
/// `cam.tools.set`) — so the `T` word means the same slot wherever a pocket is typed, and a word
/// that is neither form is refused in one sentence instead of dying in serde.
///
/// Only the reading is widened. What a slot *may be* is the machine's rack rule, owned by
/// `check_tool_slots` where the rack is judged, and that sentence is the one an operator gets:
/// `T10` outside a six-pocket rack is a manual change (or a refusal with more than one tool), not
/// a different number.
fn slot_word(v: &serde_json::Value) -> std::result::Result<i64, String> {
    use serde_json::Value;
    let both = "a tool is a slot number (`10`) or its program word (`T10`)";
    match v {
        Value::Number(n) => n.as_i64().ok_or_else(|| format!("{both}, not {n}")),
        Value::String(s) => {
            let word = s.trim().trim_start_matches(['T', 't']);
            match word.parse::<i64>() {
                Ok(i) => Ok(i),
                Err(_) => Err(format!("{both}, not `{s}`")),
            }
        }
        other => Err(format!("{both}, not {other}")),
    }
}

/// A pocket that may be left out: absent or `null` stays `None` (the job's own default), and
/// anything else is read by [`slot_word`].
fn atc_slot<'de, D>(d: D) -> std::result::Result<Option<i64>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;
    match Option::<serde_json::Value>::deserialize(d)? {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(v) => slot_word(&v).map(Some).map_err(D::Error::custom),
    }
}

/// A pocket a row must name (`tools[].number`): the same reading, with no absent form. Left
/// required rather than defaulted, so a row that forgets its slot is refused as the missing field
/// it is instead of arriving as slot 0.
fn atc_slot_required<'de, D>(d: D) -> std::result::Result<i64, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;
    slot_word(&serde_json::Value::deserialize(d)?).map_err(D::Error::custom)
}

/// **The numbers one operation runs at, given as the object `cam.job` reports.**
///
/// An operation's `cut` in a job view is `{feed, plunge, rpm, stepdown, stepover,
/// stock_to_leave}` — the numbers the planner used, resolved from the operation's own and the
/// job's. Taking that object back is how an operation is copied or re-described without a number
/// being retyped from memory, so this type reads exactly those six keys and nothing else.
///
/// Every key is optional and `null` is the same as leaving it out: a view that states an unset
/// `stepover` as `null` round-trips. A key this build does not know is refused by name, with the
/// six it does know, rather than dropped — a silently ignored `in_feed` would be a feed nobody
/// set. Values are held to being numbers for the same reason.
#[derive(Clone, Debug, Default, PartialEq, JsonSchema)]
pub struct CamCutParam {
    /// Cutting feed, mm/min. `null` (or absent) is the job's.
    pub feed: Option<f64>,
    /// Plunge feed, mm/min. `null` (or absent) is the job's.
    pub plunge: Option<f64>,
    /// Spindle speed, rpm. `null` (or absent) is the tool's.
    pub rpm: Option<f64>,
    /// Axial depth of cut per pass, mm. `null` (or absent) is the job's.
    pub stepdown: Option<f64>,
    /// Radial engagement between passes, mm. `null` (or absent) is the job's.
    pub stepover: Option<f64>,
    /// Material left standing on the wall for a finishing pass, mm. `null` (or absent) is none.
    pub stock_to_leave: Option<f64>,
}

/// The six words, and what each one's number is in: what a refusal quotes.
const CUT_WORDS: [(&str, &str); 6] = [
    ("feed", "mm/min of cutting feed"),
    ("plunge", "mm/min of plunge feed"),
    ("rpm", "rpm of spindle speed"),
    ("stepdown", "mm of axial depth per pass"),
    ("stepover", "mm of radial engagement"),
    ("stock_to_leave", "mm of material left on the wall"),
];

fn cut_words() -> String {
    CUT_WORDS.iter().map(|(word, unit)| format!("`{word}` ({unit})")).collect::<Vec<_>>().join(", ")
}

impl<'de> Deserialize<'de> for CamCutParam {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        struct CutVisitor;

        impl<'de> serde::de::Visitor<'de> for CutVisitor {
            type Value = CamCutParam;

            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                // Every word this build reads, in the order an operation reports them.
                write!(f, "an object holding any of {}", cut_words())
            }

            fn visit_map<A: serde::de::MapAccess<'de>>(self, mut map: A) -> std::result::Result<CamCutParam, A::Error> {
                use serde::de::Error as _;
                let mut out = CamCutParam::default();
                while let Some(key) = map.next_key::<String>()? {
                    let (slot, unit): (&mut Option<f64>, &str) = match key.as_str() {
                        "feed" => (&mut out.feed, "mm/min"),
                        "plunge" => (&mut out.plunge, "mm/min"),
                        "rpm" => (&mut out.rpm, "rpm"),
                        "stepdown" => (&mut out.stepdown, "mm"),
                        "stepover" => (&mut out.stepover, "mm"),
                        "stock_to_leave" => (&mut out.stock_to_leave, "mm"),
                        other => {
                            return Err(A::Error::custom(format!(
                                "`cut.{other}` is not one of the numbers an operation runs at: `cut` holds \
                                 {}{} — a word it does not know is refused rather than dropped, because a \
                                 number nobody set is a cut nobody asked for",
                                cut_words(),
                                if other.trim().eq_ignore_ascii_case("stock") { "; the allowance on the wall is `stock_to_leave`" } else { "" }
                            )));
                        }
                    };
                    let raw: serde_json::Value = map.next_value()?;
                    *slot = match raw {
                        serde_json::Value::Null => None,
                        serde_json::Value::Number(ref n) => match n.as_f64() {
                            Some(v) if v.is_finite() => Some(v),
                            _ => {
                                return Err(A::Error::custom(format!(
                                    "`cut.{key}` is {raw}, which is not a number of {unit}: give the number the \
                                     operation runs at, or `null` to leave it at the job's"
                                )));
                            }
                        },
                        other => {
                            return Err(A::Error::custom(format!(
                                "`cut.{key}` is {other}, and it is a number of {unit}: give the number the \
                                 operation runs at, or `null` to leave it at the job's"
                            )));
                        }
                    };
                }
                Ok(out)
            }
        }

        d.deserialize_map(CutVisitor)
    }
}

/// One piece of a hand-authored `trace` path, in the job's stock frame.
///
/// `kind` is `line` (`from`, `to`), `arc` (`centre`, `radius`, `start_deg`, `sweep_deg`, degrees
/// counter-clockwise positive), or `sketch` (`sketch`, and optionally `curves`), which reads the
/// pieces off a drawing. A field the named kind does not use is refused rather than ignored, so a
/// typo cannot silently become a straight cut.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamPathParam {
    /// `line`, `arc` or `sketch`.
    pub kind: String,
    /// The line's start, `[x, y]` mm.
    #[serde(default)]
    pub from: Option<[f64; 2]>,
    /// The line's end, `[x, y]` mm.
    #[serde(default)]
    pub to: Option<[f64; 2]>,
    /// The arc's centre, `[x, y]` mm.
    #[serde(default)]
    pub centre: Option<[f64; 2]>,
    /// The arc's radius, mm.
    #[serde(default)]
    pub radius: Option<f64>,
    /// The arc's start angle, degrees counter-clockwise from +X.
    #[serde(default)]
    pub start_deg: Option<f64>,
    /// The arc's sweep, degrees; negative is clockwise.
    #[serde(default)]
    pub sweep_deg: Option<f64>,
    /// The feature id of the sketch whose curves this piece follows (`kind: "sketch"`). The curves
    /// are read when the operation is added and stored as the pieces they are, so the cut follows
    /// the drawing as it stood then — an operation is a decision about the part, and one that
    /// silently follows a later edit is not the decision that was made.
    #[serde(default)]
    pub sketch: Option<u64>,
    /// Which of that sketch's curves to cut, and in what order: an ordinal counting from 1, or the
    /// id the sketch commands answer with (`l1`, `a2`). Empty is every curve, in the sketch's own
    /// order. A curve whose end meets the previous piece's start is turned round to do so.
    #[serde(default)]
    pub curves: Vec<String>,
}

/// A lead-in or lead-out, as `cam.toolpath.add` takes it.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamLeadParam {
    /// `arc` (a quarter circle tangent to the path) or `line` (a straight run along it).
    #[serde(default = "default_lead_kind")]
    pub kind: String,
    /// Radius of an arc lead, or length of a line lead, mm. Positive.
    pub size: f64,
    /// `left` or `right` of the direction of travel; omitted is left.
    #[serde(default)]
    pub side: Option<String>,
}

fn default_lead_kind() -> String {
    "arc".to_string()
}

/// One literal block an operation splices into the program.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamBlockParam {
    /// `start` (default) or `end`.
    #[serde(default)]
    pub when: Option<String>,
    /// The lines, exactly as they are to appear in the file.
    pub lines: Vec<String>,
}

/// The holding tabs a `contour` leaves standing: bridges of uncut material across the profile,
/// so the part cannot move when the cut completes. They sit in the same place at every depth,
/// so each tab is a vertical wall and not a staircase — and in the same place on the part for
/// every operation that crosses that wall, so a roughing pass and the finishing pass after it
/// bridge identically: the centres are measured round the part's own boundary, not round each
/// pass's offset path, which is longer by the stock the pass leaves.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamTabsParam {
    /// How many tabs, evenly spaced around the loop.
    pub count: u64,
    /// Tab width along the part's boundary, mm. The four tabs of the Carvera program that cut
    /// `end_cap_r7` measure 5.538 mm here.
    pub width: f64,
    /// Tab height above the floor of the cut, mm, so the cutter lifts to `depth - height`
    /// across each tab. Must be less than the depth, which is the plan's own check: a tab as
    /// tall as the cut would hold nothing. `end_cap_r7`'s are 0.762 mm.
    pub height: f64,
    /// Path distance of the first tab, in degrees around the loop (default 0).
    #[serde(default)]
    pub start_deg: Option<f64>,
    /// **Where the view measured the tabs standing**, mm in the stock frame — `cam.job` prints an
    /// operation's `tabs` as `{count, width, height, start_deg, top_z}`, and `top_z` is accepted so
    /// that object can be handed to `cam.toolpath.add` whole. Read by nothing: the plan puts each
    /// tab's ceiling at `depth - height` off the floor it cuts, which is what makes this a report
    /// of the plan rather than one of its parameters.
    #[serde(default)]
    pub top_z: Option<f64>,
}

/// The parameters of `cam.toolpath.remove`: the operation to drop, by id or by position.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamRemoveParams {
    /// The operation's id, as `cam.toolpath.add` returned it.
    #[serde(default)]
    pub id: Option<String>,
    /// The operation's position in the list, counting from 0.
    #[serde(default)]
    pub index: Option<u64>,
}

/// The parameters of `cam.toolpath.move`: which operation to move, and where to put it. The
/// order is the order the program runs the operations in, so this is how a roughing pass is put
/// before the finishing one, or a face pass before everything.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamMoveParams {
    /// The operation's id, as `cam.toolpath.add` returned it.
    #[serde(default)]
    pub id: Option<String>,
    /// The operation's current position in the list, counting from 0.
    #[serde(default)]
    pub index: Option<u64>,
    /// Where it goes: its new position, counting from 0. `0` runs it first, and a value at or
    /// past the last position runs it last.
    pub to: u64,
}

/// The parameters of `cam.job.origin`: what the machine calls zero for this job.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamOriginParams {
    /// `stock_corner | face | hole | edge | feature | default`. Omitted, the kind is the one what
    /// was named implies (`bed_hole` is a hole, `corner` a stock corner, and so on).
    #[serde(default)]
    pub kind: Option<String>,
    /// A `stock_corner`: `front_left` (the default), `front_right`, `back_left` or `back_right` —
    /// the same words the setup sheet prints and the job file stores. The older
    /// `bottom_left`/`bottom_right`/`top_left`/`top_right` spelling is read as an alias.
    #[serde(default)]
    pub corner: Option<String>,
    /// A `stock_corner`: `top` (the default) or `bottom` — which face of the blank Z0 is on.
    #[serde(default)]
    pub side: Option<String>,
    /// Which side of a two-sided job this zero is for: `a`/`b` (also `0`/`1`). Omitted, the pick
    /// is the whole job's origin, as it always was; named, a corner pick sets **that side's own**
    /// zero corner (`placements[].zero_corner`) and leaves the other side's alone — the re-zero an
    /// operator needs when the blank cannot be registered on the same physical corner twice.
    #[serde(default, deserialize_with = "setup_side_text")]
    pub setup: Option<String>,
    /// The body a face, hole, edge or feature is on. Omitted, the job's own.
    #[serde(default)]
    pub body: Option<String>,
    /// The face's index in that body's face order.
    #[serde(default)]
    pub face: Option<u64>,
    /// A `hole`: the ordinal of the hole's loop on `face`, counting from 1 as `loops[].ordinal` does.
    #[serde(default)]
    pub hole: Option<u64>,
    /// A `hole` of the machine's own plate: its id in the profile's `bed.holes` (`P3`).
    #[serde(default)]
    pub bed_hole: Option<String>,
    /// An `edge`: the edge's index in the body's edge order.
    #[serde(default)]
    pub edge: Option<u64>,
    /// A `feature`: the id of the feature that cut the point — the origin an operator re-picks
    /// after a flip.
    #[serde(default)]
    pub feature: Option<u64>,
    /// Read the pick from the selection, the way a click in the viewport makes it, instead of
    /// naming it here.
    #[serde(default)]
    pub from_selection: bool,
}

/// Where the job's zero is: the one answer the post, the viewport and the setup sheet share.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamOriginView {
    /// `stock_corner`, `face`, `hole`, `edge` or `feature`.
    pub kind: String,
    /// Whether it is the zero every job had before an origin could be picked.
    pub default: bool,
    /// A `stock_corner`: which corner — `bottom_left`, `bottom_right`, `top_left`, `top_right`.
    pub corner: String,
    /// A `stock_corner`: which face of the blank Z0 is on — `top` or `bottom`.
    pub side: String,
    /// Where zero sits in the stock frame every other number of the job is in, mm.
    pub zero: [f64; 3],
    /// The same point in the model, mm, where the viewport draws the marker.
    pub at: [f64; 3],
    /// Where zero is, in the words the program's header and the sheet print: `at hole Ø3.400 on
    /// face 26`.
    pub label: String,
}

/// The parameters of `cam.probe`: what the wireless probe is sent to find before the first cut.
///
/// Every number is optional and comes from the job's own policy when it is omitted, so the call an
/// operator makes is the call an agent makes: `cam.probe {"kind": "corner"}`. `kind: "none"` (or
/// `clear: true`) removes the routine and posts the program without it.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamProbeParams {
    /// Register-based work zeroing requires Community firmware.
    /// `corner | face | bore | boss | rotary | none`.
    ///
    /// * `corner` — the two faces that meet at a blank corner: `M495.3`'s own job, done with two
    ///   bounded `G38.2` hits and one `G10 L2`.
    /// * `face` — Z only, at a stated XY: the touch-off after a clamp change.
    /// * `bore` — four hits, opposed pairs, from inside a hole: the centre is the midpoint.
    /// * `boss` — the same four from outside a solid round feature.
    /// * `rotary` — a face at A0 and its opposite at A180: the axis centre is the midpoint, and its
    ///   Z is the second unknown.
    pub kind: Option<String>,
    /// `corner`: `bottom_left` (default), `bottom_right`, `top_left` or `top_right`.
    pub corner: Option<String>,
    /// Where the feature is, in the model, mm: a `face`'s XY, a `bore`/`boss` nominal centre, a
    /// `rotary` nominal centreline. Omitted, it is the job's own: the blank's corner, the face's
    /// centre, or the part's centre.
    pub at: Option<[f64; 3]>,
    /// `bore` / `boss`: the feature's nominal diameter, mm.
    pub diameter: Option<f64>,
    /// For rotary probing, half the physical blank width and height in mm. Explicit values must match.
    pub radius: Option<[f64; 2]>,
    /// `corner` / `bore` / `boss`: how deep below the zero the side faces are probed, mm (default 2,
    /// negative is below).
    pub work_z: Option<f64>,
    /// How far clear of the expected face the probe stands, mm (default 2).
    pub gap: Option<f64>,
    /// The most one hit may travel, mm (default 6). `travel - gap` is how far the job's zero may be
    /// wrong before the machine stops with `ALARM: Probe fail` instead of the probe running on.
    pub travel: Option<f64>,
    /// Probing feed, mm/min (default 60 — the firmware's own slow probe rate).
    pub feed: Option<f64>,
    /// Retract after each hit, mm (default 2).
    pub retract: Option<f64>,
    /// Lift above the datum in mm. For corners this is the space below the ball and must exceed the stylus radius.
    pub clearance: Option<f64>,
    /// The probe tip's diameter, mm (default: the rack's T0 probe, else 3.175).
    pub tip: Option<f64>,
    /// `hand` (default) writes `M493.2 T0` — declare a probe already in the collet, no motion;
    /// `atc` writes `M6 T0`, which fetches it from the rack and measures it.
    pub declare: Option<String>,
    /// Tool slot of the probe (default `0`: the Carvera wireless probe, which is Z-only and only
    /// permits `kind: "face"`). Pass `999990` for the wired 3D probe required by lateral X/Y
    /// routines (`corner`, `bore`, `boss`, `rotary`).
    pub slot: Option<i64>,
    /// `rotary`: the index between the two faces, degrees (default 180).
    pub index_deg: Option<f64>,
    /// `rotary`: the axis letter (default `A`).
    pub axis: Option<String>,
    /// The work coordinate system the zero is written to (default 0: the current one).
    pub wcs: Option<u32>,
    /// Remove the routine instead of setting one.
    pub clear: bool,
}

/// The probing routine a job carries: what it finds and the numbers that bound it.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamProbeView {
    /// `corner`, `face`, `bore`, `boss`, `rotary`, or `none`.
    pub kind: String,
    /// What the routine finds, in the operator's words: `corner bottom_left`, `bore centre Ø12`.
    pub label: String,
    /// `corner`: which corner.
    pub corner: String,
    /// The point the routine walks out from, in the model, mm.
    pub at: [f64; 3],
    /// The same point in the stock frame, mm — the frame the program's coordinates are in.
    pub in_stock: [f64; 3],
    /// `bore` / `boss`: the nominal diameter, mm.
    pub diameter: f64,
    /// For rotary probing, half the physical blank width and height in mm.
    pub radius: [f64; 2],
    /// The probing feed, mm/min.
    pub feed: f64,
    /// The most one hit may travel, mm.
    pub travel: f64,
    /// How far clear of the face the probe stands, mm. `travel - gap` is the positioning error the
    /// routine tolerates before it stops the machine.
    pub gap: f64,
    /// The probe tip's diameter, mm.
    pub tip: f64,
    /// `hand` or `atc`: how the probe is put in the collet.
    pub declare: String,
    /// The rack position the probe lives at.
    pub slot: i64,
    /// `rotary`: the index between the two faces, degrees.
    pub index_deg: f64,
    /// Which axes the routine writes a zero for: `["x","y"]`, `["z"]`, or `["y","z"]`.
    pub axes: Vec<String>,
    /// The one line that sets the zero, as the program writes it (`G10 L2 P0 X[#101-1.588]`), so a
    /// caller reads the arithmetic instead of trusting it.
    pub zero_line: String,
    /// The operator's steps, one per line: the same sequence the program runs, in words.
    pub steps: Vec<String>,
    /// What stops the routine and what to do about it — the error the controller prints, in the
    /// operator's language.
    pub if_it_fails: Vec<String>,
}

/// The parameters of `cam.gcode.export`.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
pub struct CamExportParams {
    /// Where to write the program. The file is written through the session's allowed folders.
    pub path: String,
    /// Which setup's program to post: `a` or `b`.
    ///
    /// A two-sided job is two programs, because it is two fixtures: side A with the blank the way
    /// it was clamped, side B after it has been turned over and zeroed again. Each is posted on
    /// its own, in blank coordinates, from the operations that name its setup. On a two-sided job
    /// the side is therefore required — a post that named none would write side A and read like the
    /// whole job — while a one-setup job posts its only program without it, exactly as it always
    /// has.
    #[serde(default, deserialize_with = "setup_side_text")]
    pub setup: Option<String>,
    /// The dialect: `carvera` (the default) or `grbl`.
    #[serde(default)]
    pub post: Option<String>,
    /// Accepted for callers written before the check became part of posting. `true` asks for what
    /// already happens — every post is checked — and `false` is refused with the way past a
    /// failure spelled out, because a caller cannot switch the check off: a check that can be
    /// skipped silently is a check nobody runs.
    #[serde(default)]
    pub verify: Option<bool>,
    /// Post the program **even though `cam.verify` found a failure**, because the operator is the
    /// authority on their own machine: a gouge the check sees and the operator knows is clear of
    /// the finished part is their call to make. It is never silent — the finding count and the
    /// failures themselves are written into the program's header comment and onto the setup sheet,
    /// so the file on the card says it was posted over a failed check. Absent or `false` (the
    /// default), a failure stops the post and nothing is written.
    #[serde(default)]
    pub force: Option<bool>,
    /// Post the program as an **air cut**: the same program with every Z word lifted clear of the
    /// stock, so the first run on the machine walks the whole path and cuts nothing. `true` lifts
    /// by the job's own clearance height (the height it parks at); `false` posts the program that
    /// cuts, as no `air_cut` at all does. Every X/Y word, feed, tool change and line is the
    /// cutting program's own — only the number after each `Z` moves — so the air cut proves this
    /// post and not a second code path. Refused when the lift would not put the program's deepest
    /// point clear of the stock top by the tool's own cutting length.
    #[serde(default)]
    pub air_cut: Option<bool>,
    /// The air cut's lift, mm, for an operator who wants a specific height instead of the job's
    /// own clearance. Give `air_cut` or `air_cut_mm`, not both: one number, so the file cannot be
    /// lifted twice. Refused with the number that failed when the lift still leaves the tool in
    /// the stock.
    #[serde(default)]
    pub air_cut_mm: Option<f64>,
    /// **Write the dry-run twin of the program beside it, and leave the program alone.** The file
    /// is the same program as the one `path` names — every X/Y word, feed, tool change and line —
    /// with every Z word lifted by `air_cut_mm` (or by the job's clearance when no lift is given),
    /// and it is written to a sibling whose name ends `_dryrun` before its extension:
    /// `program.nc` → `program_dryrun.nc`. The cutting file at `path` is not opened, checked or
    /// touched, so an operator can rehearse the motions on the machine with the program they mean
    /// to cut still on the card. Refused with the minimum lift when the lift would leave flute in
    /// the stock.
    #[serde(default)]
    pub dry_run: Option<bool>,
    /// **Build the program and write nothing.** The whole post — the check, the text, the
    /// read-back, the counts — is computed exactly as `preview: false` computes it, and the file
    /// is left alone: no `write`, no `cam_air`, no posted-over-a-failure marker. The reply is a
    /// [`CamExportResult`] with `written: false`, so a panel can put what the file *would* be in
    /// front of the button instead of exporting to find out.
    ///
    /// A preview is not a softer check: a program the check refuses is refused here in the same
    /// words, because a preflight that passed a file the post would not write would be worse than
    /// none. The destination is still inspected (`check`, and its folder) so "nowhere to write it"
    /// is a reason the preview can name.
    #[serde(default)]
    pub preview: Option<bool>,
}

/// What a job looks like from outside: everything the Manufacture workspace draws, and
/// nothing it would have to compute for itself.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamJobView {
    pub flex_fail_um: Option<f64>,
    /// The body being machined.
    pub body: String,
    /// The setups the job holds, in order: `a` always, `b` when the part is cut on both sides.
    ///
    /// Each says where its blank sits on the plate, the four corners of that blank in plate
    /// coordinates, the pins holding it (if any), whether it is the turned-over blank, and what
    /// stands in the way of the setup (`problems`, empty when nothing does).
    pub setups: Vec<CamSetupView>,
    /// What the machine calls zero for this job: its kind, the point in the stock frame, the same
    /// point in the model, and the words the header and the sheet print.
    pub origin: CamOriginView,
    /// The probing routine the program starts with, if the job has one. `kind: "none"` is a job
    /// zeroed by hand, and its program carries no probe block at all.
    pub probe: CamProbeView,
    /// The volumes the program must not enter, resolved into the job's frame: the clamps, fixtures
    /// and chucks the check refuses a move for and the planner routes around. Empty is a job with
    /// nothing on the table but the blank.
    pub keepouts: Vec<CamKeepOutView>,
    /// The **fixtures** the setup declares — the vise jaws, the parallels, the clamp straps — as
    /// real solids. Empty is a job whose only solid in the envelope is the blank.
    ///
    /// A separate list from `keepouts` on purpose: the planner routes around a keep-out, and the
    /// check sweeps the whole tool stack against a fixture. Both are drawn from the same view, so
    /// the viewport and the sheet cannot show one thing and check another.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub fixtures: Vec<CamKeepOutView>,
    /// The face whose area is machined, in the body's face order.
    pub face: u64,
    /// That face's height in the stock frame, mm (negative: below the stock top).
    pub face_z: f64,
    /// Loops the face's boundary came out as (1 = no holes, 2 = one hole, …).
    pub face_loops: u64,
    /// The area of that face, mm².
    pub face_area: f64,
    /// How far below the stock top the face is, mm. 0 means the face is the stock's top.
    pub depth_available: f64,
    /// Whether the caller has to give a cut depth: true when the face is the stock's top, so
    /// there is no face below it to cut down to.
    pub needs_depth: bool,
    /// The blank's material, as the job holds it: the name the cutting numbers were looked up by
    /// (see `cam.job.create`'s `material`), and the word the program's header prints. It is also
    /// on `stock` — here because it is the one number a caller checks a job's setup by, and
    /// reading it off the blank rather than the job is the sort of indirection that leaves a job
    /// looking like it never heard the material at all.
    pub material: String,
    pub stock: CamStockView,
    /// The 4th axis, when the job is held in one: the axis letter, the centre the part turns
    /// about, and the tailstock's length and swing limits. `None` is a flat blank.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotary: Option<CamRotaryView>,
    /// The job's name, as the setup sheet prints it.
    pub name: String,
    /// The cutter the job was set up with first: `tools[0]`, kept as its own field because every
    /// single-tool job and every viewport reads it.
    pub tool: CamToolView,
    /// Every tool the job holds, one per ATC slot, in the order they first cut. A single-tool job
    /// has one entry, and it is `tool`.
    pub tools: Vec<CamToolView>,
    /// **The cutters this machine may be loaded with**, as `cam.job.create` / `cam.job.set
    /// {loadable}` declared them. `cam.plan`'s `auto_load` proposes mounting only these; empty is no
    /// spares, and the plan is then exactly the mounted rack (t_5bcc74fd).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub loadable: Vec<String>,
    /// The height the cutter clears the work at, mm above the stock top.
    pub clearance: CamClearanceView,
    /// **How every operation of this job gets down into the material unless it says otherwise**:
    /// `auto`, `helix`, `ramp` or `plunge` — the setup-wide preference `cam.job.create` /
    /// `cam.job.set {entry}` sets, as the operations' rows read it. Empty is `auto`.
    #[serde(default)]
    pub entry: String,
    pub region: CamRegionView,
    /// The face's boundary loops, in the ordinals a region names them by: loop 1 is the outline,
    /// and every other loop bounds a void of the face (a pocket's mouth, a hole). This is what a
    /// caller asserts a picked region against, and what the viewport draws.
    pub loops: Vec<CamLoopView>,
    pub operations: Vec<CamOpView>,
    pub totals: CamTotalsView,
    /// The features the plan that built this job **could not cut**, each with its reason — the
    /// list `cam.plan` reported under `skipped` when the proposal was made, saved with the job so
    /// it is still there after the design is closed and reopened.
    ///
    /// A feature here is not always one no operation touches: a level the plan partly cleared is
    /// listed too, because the passage its row's cutter cannot enter stays standing and an operator
    /// has to know that before he posts. Its entry says so in its own words ("… which keeps X mm²
    /// standing"), and its depth is the level's floor.
    ///
    /// This is the job's own statement that the program is a fragment, and it is what the
    /// Simulate panel reads: a finished field is not a finished part, and the difference is
    /// exactly these entries. Empty is a plan that named nothing uncut — and a job whose plan was
    /// never accepted, or one that an edit to its operations or rack has outrun (the list is
    /// cleared then, because a skip for a program that has changed is a claim about neither).
    pub skipped: Vec<crate::schema::cam_plan::CamPlanSkipView>,
    /// What the planning found worth saying: an empty region, a face at the top of the stock
    /// and so on. The engine's own words, in the engine's own language.
    pub warnings: Vec<String>,
}

/// One setup of a job: where its blank sits, what holds it, and how it is turned.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSetupView {
    /// `a` (side A, the part as modelled) or `b` (side B, the blank turned over), or the index
    /// letter of a rotary setup (`a`, `b`, `c`, `d`…).
    pub setup: String,
    /// Where the 4th axis is turned for this setup, degrees. 0 on a job with no rotary.
    pub a_deg: f64,
    /// Whether this setup is the blank turned over.
    pub flip: bool,
    /// The blank's centre on the plate, `[x, y]` mm from the plate's front-left corner.
    pub blank_xy: [f64; 2],
    /// The blank's four corners on the plate, mm, starting at its bottom-left corner and going
    /// anticlockwise as seen from above: `[[x, y]; 4]`.
    pub corners: [[f64; 2]; 4],
    /// **Where this setup's program puts X0 Y0 on the plate**, `[x, y]` mm from the plate's
    /// front-left corner — the point the controller's zero entry is set to, and the point the
    /// posted file was written through.
    pub zero: [f64; 2],
    /// The corner of the blank that point is, in the sheet's words and the job file's vocabulary:
    /// `front_left`, `front_right`, `back_left` or `back_right`, or empty when the zero is not a
    /// corner of the blank at all (a face, a hole's axis, an edge).
    pub zero_corner: String,
    /// The one sentence the page, the program's header and this view all print about that zero: the
    /// physical corner, the sign convention of each axis, the span of numbers, and which face Z0 is
    /// on.
    pub zero_note: String,
    /// The pins holding it in the plate, by their name on the plate or by coordinates: a hole's id
    /// (`P3`) or a defined position (`(98.0, 238.0)`), or empty for a blank held by clamps.
    pub pins: Vec<String>,
    /// Where those pins stand on the plate, `[x, y]` mm, in the same order as `pins` — the same
    /// numbers for both spellings, so a reader that has to feed them back to `cam.flip.plan` does
    /// not have to care whether they were ids or positions. Empty for a blank held by clamps.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pin_points: Vec<[f64; 2]>,
    /// What stands in the way of the setup, in the engine's own words. Empty is a setup that
    /// nothing is wrong with.
    pub problems: Vec<String>,
    /// What to say to it, when something is only a caution: a thin pin wall, a blank that hangs
    /// past the plate.
    pub warnings: Vec<String>,
    /// What the operator does for this setup, in order — the same sentences the setup sheet's
    /// side-B page prints, so a panel and a printed page cannot disagree.
    pub instructions: Vec<String>,
    /// **The leftover material this setup's program has had accepted**, with the reason given for
    /// each: the record the exporter reads, as the job carries it. Empty — and omitted — for a
    /// setup nobody has accepted anything on, so a job written before this existed answers as it
    /// always did.
    ///
    /// The records travel with the design rather than with a session: a reopened job posts on
    /// them, and this is where a panel shows them without having to run the check first. `line`
    /// here is the record's own place (`missed_material in 'plan-17-pocket' at (…, …)`); the
    /// finding's fuller sentence comes back from `cam.verify` when the program is checked again.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub accepted: Vec<CamAcceptedView>,
}

/// The 4th axis a job is held in, as the viewport and the setup sheet read it.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamRotaryView {
    /// The axis letter (`A`).
    pub axis: String,
    /// The axis's centre line along X, mm, in the machine's own coordinates.
    pub centre_x: f64,
    /// Where the **axis itself** sits in the *stock* frame, mm: `[y, z]`.
    ///
    /// This is the line the blank turns about, which is what a viewer rotating the stock has to
    /// turn it about — the stock frame centres Y on the axis and puts Z = 0 at the highest the
    /// blank ever reaches, so `z` is negative and is *not* generally `-size[2] / 2` (a bar on a
    /// four-index job reaches higher than its own height). Reported rather than left for a viewer
    /// to re-derive: the engine resolved it once, when the job was planned.
    pub axis_at: [f64; 2],
    /// Where the blank's cross-section sits from the rotary axis, mm along Y and Z. `[0, 0]` — a
    /// blank hung on the axis — is omitted, so a view of a centred blank carries the keys it always
    /// did.
    #[serde(default, skip_serializing_if = "is_centred_pair")]
    pub centre: [f64; 2],
    /// The safe machine-Y the program parks at before an index, mm.
    pub safe_y: f64,
    /// The longest part the tailstock carries, mm from the rotary centre.
    pub max_length: f64,
    /// The largest diameter the 4th axis swings, mm.
    pub max_diameter: f64,
    /// The macros the operator runs at the machine, in order: enable, check.
    pub macros: Vec<String>,
}

/// The stock a job machines: X and Y centred on it, Z = 0 at its top.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamStockView {
    /// `[x, y, z]`, mm.
    pub size: [f64; 3],
    /// `box`, `cylinder`, `square` or `rect`. Omitted for a box — the blank every job had — so a
    /// flat job's view carries the same keys it always did.
    #[serde(default = "box_shape", skip_serializing_if = "is_box_shape")]
    pub shape: String,
    pub material: String,
    /// Where the part sits in the stock, mm: X and Y are the part's box centre from the stock's
    /// centre, Z is the part's bottom above the stock's bottom. `[0, 0, 0]` is the centred blank
    /// every job had before a placement existed.
    pub part_offset: [f64; 3],
    /// How that placement was chosen: `centre`, `front_left`, or empty for a job that never named
    /// one. Beside [`Self::margin`], it is what the panel's picker shows; `part_offset` is still
    /// the placement every toolpath and the post read.
    #[serde(default)]
    pub align: String,
    /// The margin the placement was derived with, mm, when the job names one.
    pub margin: Option<f64>,
    /// The margin the part actually has on each blank edge, mm, in `[-X, -Y, +X, +Y]` order:
    /// `part_size` and `part_offset` measured against `size`. This is the number the header states
    /// and the number to check when the operator asks whether the part is where he thinks.
    pub edge_margins: [f64; 4],
    /// The part's own box, `[x, y, z]` mm, as it stands in the stock: the face's body box.
    /// `part_offset` shifts it within `size`, so a viewport can draw both.
    pub part_size: [f64; 3],
    /// Where the blank's centre sits on the machine's bed, `[x, y]` mm from the plate's
    /// front-left corner. The default — a blank nobody placed — is the plate's own centre.
    pub blank_xy: [f64; 2],
    /// How much of the blank hangs past each edge of the plate, mm, in `[-X, -Y, +X, +Y]` order.
    /// All four zero is a blank that sits on the plate. This is the machine's own verdict, so the
    /// drawing and the `warnings` line below cannot disagree about it.
    pub past_edges: [f64; 4],
}

/// The height the cutter clears the work at.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamClearanceView {
    /// Between cuts, mm above the stock top.
    pub safe_z: f64,
    /// At the end of an operation, mm above the stock top.
    pub retract_z: f64,
    /// Where the program parks before it ends, mm above the stock top — the post's own number
    /// raised to `safe_z` when the job asks for more room than the proven 25 mm.
    pub park_z: f64,
}

/// The cutter a job uses.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamToolView {
    pub flex: CamMountView,
    pub id: String,
    /// The tool's name, as the setup sheet prints it: the library tool's own, or `T<slot>`.
    pub name: String,
    /// The library tool this cutter is, when it came from the library.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub library: Option<String>,
    /// The library's material preset the numbers came from, when they came from one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    pub diameter: f64,
    /// The tool number in the machine's ATC: the `T` word the post writes.
    pub number: i64,
    /// The slot it sits in, which for a job planned for this machine is the same as `number`.
    pub slot: i64,
    /// The shank the collet holds, mm (the cutter's own diameter unless the job named another).
    pub shank: f64,
    /// The collet the machine changes to for this shank, `S2` → 2, or `null` when the machine
    /// has no collet change for it (stock firmware has none at all).
    pub collet: Option<u64>,
    /// The collet's bore, mm — the shank it grips, kept beside the index so a caller does not have to
    /// look the table up; `null` when there is no collet.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collet_dia: Option<f64>,
    pub flutes: u64,
    /// Usable flute length, mm — how much of the cutter cuts. `None` when the job has no number,
    /// which the simulator draws as a cutter with no fluted body rather than a guessed one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flute_length: Option<f64>,
    /// Overall length, mm, tip to the end of the shank — what the simulator draws the tool to.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub overall_length: Option<f64>,
    pub stickout_mm: Option<f64>,
    pub substrate: Option<String>,
    pub core_ratio: Option<f64>,
    pub holder_compliance_um_per_n: Option<f64>,
    /// Full included tip angle, degrees, when the cutter has a point.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip_angle: Option<f64>,
    /// Corner radius of a flat cutter's bottom edge, mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub corner_radius: Option<f64>,
    /// The flat at the point of a V-bit, mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip_diameter: Option<f64>,
    pub rpm: f64,
    pub type_name: String,
    /// The cutter's shape as the setup states it: `flat`, `ball`, `drill`, `engraving`,
    /// `chamfer` or `thread_mill`. `type_name` is `cam-core`'s planning type, which is `flat`
    /// for a V-bit — this is the shape the simulation draws.
    pub shape: String,
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// Plunge feed, mm/min.
    pub plunge: f64,
    /// Axial depth of cut per pass, mm.
    pub stepdown: f64,
    /// Radial engagement between passes, mm.
    pub stepover: f64,
    /// What the machine says about this tool but does not refuse: a manual change, a collet index
    /// the firmware drops. The setup sheet prints them next to the tool.
    pub notes: Vec<String>,
    /// This cutter is fitted by hand, not fetched from the ATC: the program posts no `M6` for it
    /// and measures no tool length for it (see `CamTool::hand_loaded`).
    pub hand_loaded: bool,
    /// This cutter's number is outside the machine's ATC rack, so the firmware takes its `M6` as a
    /// **manual change**: the program stops, the operator fits the bit by hand, and it carries on.
    /// Distinct from `hand_loaded` above, which is fitted before the run and never changed at all.
    pub manual_change: bool,
}

/// The area being machined, in the stock frame.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamRegionView {
    /// mm².
    pub area: f64,
    /// Closed loops: the boundary and any hole inside it.
    pub loops: u64,
    /// The length of the outer loop, mm.
    pub outline_length: f64,
    /// `[min x, min y, max x, max y]`, mm.
    pub bounds: [f64; 4],
}

/// One boundary loop of the machined face, as a region names it.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamLoopView {
    /// The ordinal a `region: {loops: [...]}` names, counting from 1.
    pub ordinal: u64,
    /// How many other loops of the face enclose this one. 0 is the outline; 1 is a pocket's mouth
    /// or a hole straight through the face; 2 is an island standing inside a pocket.
    pub depth: u64,
    /// Whether the area inside this loop is a void of the face (a pocket's mouth, a hole) rather
    /// than material.
    pub hole: bool,
    /// The area the loop encloses, mm².
    pub area: f64,
    /// `[min x, min y, max x, max y]`, mm in the stock frame.
    pub bounds: [f64; 4],
    /// Where a click on this loop is drawn from, and where a label would sit, mm.
    pub centroid: [f64; 2],
    /// The boundary, closed, as `[[x, y], …]` mm in the stock frame — the loop itself, so the
    /// viewport draws what the engine selected and not a second reading of the model.
    pub points: Vec<[f64; 2]>,
}

/// **What a `rest` pass decided**, as `cam.job` reports it: the numbers behind the region it
/// derived, so the row, the panel and a test read the same decision.
///
/// Appears only on a rest pass. Everything else in `CamOpView.region` is the *site* the planner was
/// given — the leftover grown by this cutter's radius so a ring fits — and that is not the area it
/// cuts; these numbers are.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamRestView {
    /// `previous` (the operation before this one) or `stock` (the whole in-process stock over the
    /// face): where the leftover was read from.
    pub source: String,
    /// The cutter whose work this pass finishes, in the row's words: `T3 (6.00 mm)`.
    pub reference: String,
    /// The floor it cuts to, mm below the stock's top.
    pub floor: f64,
    /// The `ignore_below` threshold, mm: the thinnest leftover this pass will chase.
    pub threshold: f64,
    /// Material standing above the floor anywhere in the region the reference was clearing, mm²:
    /// the area to remove.
    pub remove_area: f64,
    /// Of that, what the reference cutter's own disc could reach, mm² — its stepover or its depth,
    /// not rest.
    pub reach_area: f64,
    /// What this pass will cut, mm², and how many separate leftovers that is.
    pub cut_area: f64,
    pub places: u64,
    /// Of the cut, what lies where this cutter can stand (mm²) and what lies in corners narrower
    /// than it — material no round tool of this size can square, and so what the simulation will
    /// still show standing (mm²).
    pub square_area: f64,
    pub corner_area: f64,
    /// Left alone under the threshold: thinner than it above the floor, and narrower than it, mm².
    pub ignored_thin_area: f64,
    pub ignored_narrow_area: f64,
    /// Of the pass's own feeding: how much runs with the cutter in material, how much with it clear
    /// of every point of material, and how much rapid runs below the stock's top — mm.
    ///
    /// "Clear" is judged by the cutter's **disc**, not by the floor under its centre: a Ø3.175
    /// squaring a corner a Ø6 could not enter must stand 1.59 mm out from the wall, over floor the
    /// Ø6 already opened, with its flank in the leftover. A rest pass that only cuts what was left
    /// has `air_mm` near zero and `rapid_at_depth_mm` at zero.
    pub feed_mm: f64,
    pub cut_mm: f64,
    pub air_mm: f64,
    pub rapid_at_depth_mm: f64,
    /// **The shape the pass was planned in** — `rings`, `pencil` or `pencil-and-rings` — and the
    /// strokes it feeds along: how many, and how long they are in total (mm).
    ///
    /// A leftover thinner than this pass's own cutter cannot hold a ring, and the stroke is what
    /// finishes it: the stretch of the pocket's wall offset the cutter's flank follows, which cuts
    /// the corner along its length instead of descending into it.
    pub plan: String,
    pub strokes: u64,
    pub stroke_mm: f64,
    /// **The descents the program makes**, and the material they take on the way down (mm³): the
    /// count an operator needs before pressing start. A pass that cuts its corners along has one
    /// descent per corner, landing on floor an earlier cut opened — `descent_mm3` near zero. A pass
    /// that finishes them by plunging reports the column as volume.
    ///
    /// `descent_mm` is how far those descents travel: an operation's own `cutting` total counts
    /// every feed move it makes, so this is the part of it that takes nothing.
    pub descents: u64,
    pub descent_mm: f64,
    pub descent_mm3: f64,
}

/// One planned operation.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamOpView {
    pub id: String,
    /// `face`, `pocket`, `adaptive`, `contour`, `trace`, `engrave`, `vcarve`, `deburr`, `rest`,
    /// `waterline`, `parallel`, `pencil`, `rough3d` or `bore`.
    pub op: String,
    /// **The cell a surface pass was bought at**, mm: the operation's own height-map resolution
    /// (`CamOperation::cell`), when it states one. Absent on every planar operation — no cell is
    /// read there — and on a surface pass planned before the control existed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cell: Option<f64>,
    /// Which setup of the job the operation runs in: `a` (side A, the part as modelled) or `b`
    /// (side B, the blank turned over). Every operation of a one-setup job is `a`; a rotary job's
    /// setups are `a`, `b`, `c`, … by index.
    pub setup: String,
    /// The 4th-axis index this operation runs at, degrees. 0 on a job with no rotary.
    pub a_deg: f64,
    pub tool: String,
    /// The ATC slot the operation runs in: the number the post changes to.
    ///
    /// The same number `cam.toolpath.add` takes as `tool`, where `tool` above is `T<n>` — the view
    /// states both spellings so an operation can be copied with either.
    pub slot: i64,
    /// The round holes it cuts, when it cuts any: `4 × Ø3.175 mm`, the face's own holes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub holes: Option<String>,
    /// The machine's plate holes this operation drills, in the order it cuts them: the id the
    /// operator reads off the table and the position the bed gives it, mm in the job's stock frame.
    /// Empty for every operation that drills the part instead of the bed.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bed_holes: Vec<CamBedHoleView>,
    /// The numbers this operation runs at: its own where it set any, the job's otherwise, and
    /// the tool's speed where neither names one.
    pub cut: CamOpCutView,
    /// Actual executed cutting feed posted to G-code after engagement-based scaling, mm/min.
    /// Matches `cut.feed` when no engagement scaling was applied, and reflects the posted rate
    /// (e.g. 70% full-width slotting derating or chip-thinning compensation) when scaled.
    pub effective_feed: f64,
    /// The face this operation was planned on, in the body's face order. The job's own face
    /// unless `cam.toolpath.add` was given another one.
    pub face: u64,
    /// That face's height in the stock frame, mm (never positive).
    pub face_z: f64,
    /// Where on the face this operation cuts. `kind` is `face` for the whole face (what every
    /// operation did before a region existed), `loops` for a choice of the face's loops, or
    /// `polygon` for a boundary the caller drew.
    pub region: CamOpRegionView,
    /// **The floor the operation was added to cut to**, mm below the top of the stock, positive —
    /// the `depth` `cam.toolpath.add` took for it, and what the panel's depth field shows.
    ///
    /// Absent when the request named none: the machined face stood in, and there is no number of
    /// the operation's own to read back. `min_z` is the other half of this: where the motion it
    /// planned actually goes, tabs and skim included, which is nearly but not always `-depth`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub depth: Option<f64>,
    /// Which side of its boundary a `contour` cuts, as it was added: `outside` or `inside`.
    ///
    /// The side is the request's word, not a reading of the motion, and it is the `side`
    /// `cam.toolpath.add` takes — the planner's default for the face is already resolved *into*
    /// the motion, so it is this field that says whether the cut was asked for or defaulted.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub side: Option<String>,
    /// The groove width an `engrave` was asked for, mm at the surface, when it was given one.
    /// The depth it cut is derived from it, so a reopened design shows the number the drawing
    /// stated rather than the depth that followed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    /// The floor a `vcarve` was capped at, mm below the surface, when it was given one. Absent is
    /// "as deep as the region's own width asks for".
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flat_depth: Option<f64>,
    /// The hole diameter a `drill` or a `bore` filtered the face's holes by, mm, when it did.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hole_diameter: Option<f64>,
    /// The holding tabs it leaves standing, or `null` when it leaves none.
    pub tabs: Option<CamTabsView>,
    /// Motion segments the plan came out as.
    pub segments: u64,
    /// Cutting distance, mm.
    pub cut_mm: f64,
    /// Non-cutting distance, mm.
    pub rapid_mm: f64,
    /// The lowest Z the operation reaches, mm in the stock frame.
    pub min_z: f64,
    /// The highest Z it reaches.
    pub max_z: f64,
    /// Wall-clock seconds, tool changes excluded.
    pub seconds: f64,
    /// The same time as `1h 04m`, `3m 12s` or `42s`.
    pub clock: String,
    /// The same operation as **length ÷ rate**, mm by mm.
    pub at_feed_seconds: f64,
    /// The same as `1m 04s`.
    pub at_feed_clock: String,
    /// What this operation's corners, ramps and reversals add over that arithmetic.
    pub corner_seconds: f64,
    /// Why this operation is in the program, in the sentence `cam.plan` proposed it with. Absent
    /// for an operation built by hand: nobody gave a reason for it, so none is printed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// What the operation has to say about the cut it planned, one sentence per thing the caller
    /// needs to know: the groove width and depth an `engrave` measured, the depth range a `vcarve`
    /// varies between, a region narrower than the bit's point (naming the width and the bit).
    ///
    /// Empty for an operation with nothing to report, and absent from the reply then — which is
    /// every operation whose plan is exactly what it asked for.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
    /// **What a `rest` pass decided**: where it read the leftover, what stands there, what it cuts,
    /// what it squares and what no cutter of its size can, and how its own moves measure against
    /// the stock it read. Absent on every operation that is not a rest pass.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rest: Option<CamRestView>,
    /// What this operation's passes actually are, against the cutter's rotation: `climb`,
    /// `conventional`, or `mixed (forced at …)` where the geometry overrules the request.
    ///
    /// Absent for an operation that cuts no wall (`drill`), which has no direction to have. This is
    /// the same string the setup sheet prints, from the same report, so what the operator reads at
    /// the machine and what the API returns cannot disagree.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub direction: Option<String>,
    /// The `M` word the program turns the spindle with for this operation: `M3` or `M4`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spindle: Option<String>,
    /// What keeps this operation cool — `air`, `vacuum`, `auto_vacuum`, `external` or `off` —
    /// and therefore whether the compressor has to be running for it. Always present: `off` is a
    /// fact the panel and the sheet print, not an absence.
    pub coolant: String,
    /// The codes the choice writes, in the same words the setup sheet prints:
    /// `compressed air · M7 … M9`. Absent for `off`, which writes nothing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coolant_codes: Option<String>,
    /// Where geometry forced something other than what was asked, one sentence per span — the
    /// numbers that force it and which pass it is.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub direction_forced: Vec<String>,
    /// How this operation gets down into the material: `auto` when the planner chose, else the word
    /// the operator gave (`helix`, `ramp` or `plunge`).
    pub entry: String,
    /// The line a `trace` follows, when it follows one: how many pieces, how long, whether it
    /// closes, and which side of it the cutter runs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path: Option<CamOpPathView>,
    /// The leads this operation enters and leaves along, in the words of the sheet —
    /// `in arc r1.50 left, out line 2.00 mm`. Absent when it enters on the geometry.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub leads: Option<String>,
    /// The lead it enters along, as it was given, so the panel can offer to change or clear it
    /// without parsing the sentence above.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lead_in: Option<CamLeadView>,
    /// The lead it leaves along, as it was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lead_out: Option<CamLeadView>,
    /// How far past the seam of a closed path it keeps cutting, mm. Absent when it stops where
    /// its path ends.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub overlap: Option<f64>,
    /// Reduce feed at concave wall turns unless the feed is pinned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_feed: Option<bool>,
    /// Peel tight concave profile turns and roll tangentially around sharp convex vertices.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_relief: Option<bool>,
    /// Schedule contour feed from changes in remaining stock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transition_feed: Option<bool>,
    /// Parallel only. one_way_climb or compensated_bidirectional. Empty restores legacy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallel_mode: Option<String>,
    /// Maximum vertical spacing of intermediate rough3d rest shelves, mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_up_mm: Option<f64>,
    /// Restrict rough3d to the material left by earlier operations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_3d: Option<bool>,
    /// Ignore 3D stock excess at or below this height in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub residual_tolerance_mm: Option<f64>,
    /// Prefer a straight outer wall away from tab transitions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smart_seam: Option<bool>,
    /// Try clearance-checked tangential leads on a pre-roughed outer finish.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_leads: Option<bool>,
    /// The angle a ramp entry descends at, degrees. Absent when the engine's own angle is used.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ramp_angle: Option<f64>,
    /// Pocket clearing strategy (auto, offset, raster or adaptive).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strategy: Option<String>,
    /// The literal blocks this operation splices into the program, in the order it writes them.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub blocks: Vec<String>,
    /// The same blocks with where each one goes, so a reopened design can be edited from the
    /// panel: the flat list above is the sheet's, this is the form's.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub block_groups: Vec<CamBlockView>,
}

/// One lead of an operation, as `cam.job` reports the choice the operator made.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamLeadView {
    /// `arc` (a quarter circle tangent to the path) or `line` (a straight run along it).
    pub kind: String,
    /// The arc's radius or the line's length, mm.
    pub size: f64,
    /// `left` or `right` of the direction of travel. Always a word: an operation that never
    /// chose one is `left`, which is what the engine runs.
    pub side: String,
}

/// The literal blocks of one operation, by where they go — the shape `cam.toolpath.set` takes.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamBlockView {
    /// `start` (after the spindle is running, before the first move) or `end`.
    pub when: String,
    /// The lines, in the order the program writes them.
    pub lines: Vec<String>,
}

/// A traced path, as the view reports it: enough to see that the line is the one that was drawn
/// without listing every coordinate a second time.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamOpPathView {
    /// How many pieces the path is cut in.
    pub pieces: u64,
    /// Their total length, mm.
    pub length_mm: f64,
    /// Whether the last piece ends where the first began.
    pub closed: bool,
    /// Where the cutter's centre runs: `on` the line, or offset `left`/`right` of travel.
    pub side: String,
}
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamBedHoleView {
    /// The hole's label on the plate, exactly as the profile prints it (`P3`).
    pub id: String,
    /// Its centre, mm in the job's stock frame (X and Y from the blank's centre).
    pub at: [f64; 2],
    /// The floor of this hole, mm below the stock top (positive).
    pub depth: f64,
    /// The bore the plate's own drawing gives it, mm — what the hole is, not what the drill is.
    pub bore: f64,
}

/// Where on its face one operation cuts.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamOpRegionView {
    /// `face` (the whole face), `loops` (a choice of the face's loops), `polygon` (a boundary the
    /// caller drew), `sketch` (a drawing whose closed profiles the operation follows) or
    /// `silhouette` (the part's own release ring, which the planner traced).
    pub kind: String,
    /// The loops the operation names, counting from 1 (empty for a whole-face operation; the
    /// polygon's own loops for a polygon, as the face numbers them).
    pub loops: Vec<u64>,
    /// **The boundary the operation cuts, point by point**, for a region that has one: a polygon,
    /// and the release ring the planner traced (whose `kind` is `polygon`). Empty for loops, a
    /// sketch, the whole face and a `silhouette` — that one is re-traced from the part at every
    /// plan, so there is nothing to hand back but its own word.
    ///
    /// A traced ring is not any of the model's loops, so this is the only way a caller can hand one
    /// back: everything here is inside the `region` object `cam.toolpath.add` and
    /// `cam.toolpath.set` accept, so `region: op.region` re-adds the same cut. A few hundred
    /// points is normal — the ring follows cell centres and is snapped back onto the boundary.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub points: Vec<[f64; 2]>,
    /// **The sketch the operation was defined from**, when it was — the `region.sketch`
    /// `cam.toolpath.add` takes, so an engraving of lettering can be copied from its own view.
    ///
    /// `loops` above are then the loops that sketch resolved to at this plan, which is what the
    /// viewport highlights; they are **not** face loop ordinals, so an operation copied out of this
    /// view is added back with `{"sketch": <this id>}`, not with those loops. The sketch is the
    /// definition, which is what moves the cut when the drawing is edited.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sketch: Option<u64>,
    /// **The stock in a hole of the part, not a patch of the face.** `true` on the one reading
    /// under which a boundary over a void is a cut: the opening's mouth, and the column of blank
    /// standing in it, which this operation clears from this side. It is part of the `region`
    /// object `cam.toolpath.add` and `cam.toolpath.set` accept, so the printed object adds the cut
    /// back as the operation it describes — including this word.
    #[serde(default, skip_serializing_if = "is_false")]
    pub column: bool,
    /// The area the operation actually clears, mm² — the selected loops with what is nested in
    /// them, or the polygon with the voids it encloses. For `kind: "face"` it is the face's area.
    pub area: f64,
    /// `[min x, min y, max x, max y]`, mm in the stock frame.
    pub bounds: [f64; 4],
}

/// The numbers one operation runs at, resolved: its own where it set any, the job's otherwise.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamOpCutView {
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// Plunge feed, mm/min.
    pub plunge: f64,
    /// Spindle speed, rpm.
    pub rpm: f64,
    /// Axial depth of cut per pass, mm.
    pub stepdown: f64,
    /// Radial engagement between passes, mm.
    pub stepover: f64,
    /// Material left standing on the wall for a finishing pass, mm.
    pub stock_to_leave: f64,
}

/// The holding tabs one contour leaves standing, as the plan was given them.
///
/// The whole object is what `cam.toolpath.add` takes back as `tabs`: `count`, `width`, `height`
/// and `start_deg` are the request's, and `top_z` is the plan's measurement of where they stand
/// beside them — accepted and ignored, the same way the region's `area` and `bounds` are.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamTabsView {
    /// How many tabs, evenly spaced around the loop.
    pub count: u64,
    /// Tab width along the cut path, mm.
    pub width: f64,
    /// Tab height above the floor of the cut, mm.
    pub height: f64,
    /// Path distance of the first tab, in degrees around the loop.
    pub start_deg: f64,
    /// The Z the cutter lifts to across each tab, mm in the stock frame: the cut floor plus
    /// the tab height.
    pub top_z: f64,
}

/// The job's whole estimate: every operation, plus tool changes.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamTotalsView {
    /// Cutting distance over every operation, mm.
    pub cut_mm: f64,
    /// Non-cutting distance, mm.
    pub rapid_mm: f64,
    /// Wall-clock seconds, everything included.
    pub seconds: f64,
    /// The same time as `3m 12s`.
    pub clock: String,
    /// The same program as **length ÷ rate** at every move: the arithmetic this app quoted
    /// before it modelled the machine's planner. Never lower than `seconds`.
    pub at_feed_seconds: f64,
    /// The same as `1h 04m`.
    pub at_feed_clock: String,
    /// What the corners, ramps and reversals cost: `seconds - at_feed_seconds`. Zero for a
    /// program with no direction change in it.
    pub corner_seconds: f64,
    /// The same as `45s`, and **empty when the corners cost less than half a second** — a
    /// straight cut has no cornering to report, and a row reading `0s` would say it had.
    pub corner_clock: String,
    /// The planner `seconds` was modelled with, in the machine's own words — and the fact
    /// that it is a model of how the planner will run the program, not a measurement.
    pub estimate_basis: String,
    /// The lowest Z any operation reaches.
    pub min_z: f64,
    /// The highest Z any operation reaches.
    pub max_z: f64,
    /// **How many times the machine has to change tool** to run this program.
    ///
    /// Counted per program: a tool change is a row whose cutter is not the cutter of the row before
    /// it, and a two-setup job's two programs are counted separately — setup B is a different
    /// clamping of the machine, not a continuation of side A. This is the number the ordering pass
    /// exists to bring down, and the number the Toolpaths panel shows, because every ATC call is a
    /// chance to seat the wrong tool, run a stale length offset, drop a pull-stud or trip the
    /// carousel.
    pub tool_changes: u32,
}

/// What `cam.job`, `cam.job.create` and `cam.toolpath.*` return: the job, or `null` when
/// there is none, and the machine profile the session's jobs are planned for.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamJobResult {
    pub job: Option<CamJobView>,
    /// The active machine profile, whole: the job's own when it has one. A caller reads the
    /// envelope, spindle, ATC and feed clamp the job was checked against here, so a reply can
    /// never be mistaken for one planned for some other machine.
    pub machine: MachineProfile,
    /// Why the design's saved setup could not be planned again against the design as it now
    /// stands (a body renamed, a face gone, a stock that no longer holds the part), or `null`.
    /// The setup stays in the document; this says why no job came back from it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub restore_error: Option<String>,
}

/// What `cam.gcode.export` returns besides writing the file.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamExportResult {
    /// Where the program went.
    pub path: String,
    /// True when this reply is the **dry-run twin**: the same program with every Z word lifted,
    /// written beside the cutting program rather than in its place. The file's own header names
    /// the lift too; this field is how a caller distinguishes the two without parsing it.
    pub dry_run: bool,
    /// The program this dry run was made from: the `path` the caller asked for, which was left
    /// untouched. Present only on a dry run.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// True when the program was written. `false` is a `preview`: the bytes below were counted,
    /// checked and read back exactly as a post counts them, and the file was not touched.
    pub written: bool,
    /// Bytes written.
    pub bytes: u64,
    /// Lines the program has.
    pub lines: u64,
    /// The dialect it was posted for: `carvera` or `grbl`.
    pub post: String,
    /// The first few lines, so a caller can see it is a program and not a warning.
    pub preview: Vec<String>,
    /// The zero's X/Y distance from each L-bracket anchor the machine has, for the setup this
    /// program posts: the two numbers the controller's zero entry asks for. Empty on a machine
    /// whose profile publishes no anchors — the same rule, and the same subtraction, the setup
    /// sheet prints from (`cam.setup.sheet`), so the card before the machine and the page carried
    /// to it cannot disagree.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub anchors: Vec<CamSheetAnchorView>,
    /// What was posted: the cutting program, or an air cut and the numbers its lift was held to.
    /// Always present, so a caller asserts the shift instead of trusting it — a program posted
    /// without asking for an air cut says `enabled: false` and a lift of 0.
    pub air_cut: CamAirCutView,
    /// What `cam.verify` said about this program. Always present, because the check runs in front
    /// of every post: a clean or advisory-only job says so here and posts without anything to
    /// click through, and a forced post carries the failures it was written over.
    pub check: CamPostCheckView,
    /// What reading the **file** back found: the same motion re-parsed out of the text it was
    /// written as, held to the plan it was posted from, and checked again. Always present, because
    /// the check runs in front of every post.
    pub readback: CamReadbackView,
    /// The program this reply is about, as the plan estimates **it alone** — the numbers a card can
    /// put in front of the button before the file exists.
    ///
    /// The job's own `totals` are its two programs added together, which is the right number for
    /// the workspace and the wrong one for a card that posts one file: a two-sided job's side B
    /// clock shown over side A's program is a time nobody will spend at the machine. So the
    /// estimate is made over this setup's operations with the machine's own planner numbers, the
    /// same call and the same constants `cam.job` estimates with.
    pub program: CamProgramView,
    /// Who wrote this program, which job it is, when, and what it is for: the same fields the
    /// file's header carries, as data, so the POST card shows the identity the file will state
    /// rather than describing it in different words.
    pub identity: CamIdentityView,
}

/// A posted program's identity, field by field: the header block as data.
///
/// The file carries one comment per field (the view's `header`, verbatim inside the parentheses).
/// The card prints the view's `summary`, which is composed from the same values — the screen and
/// the file cannot disagree about which build wrote a program, which revision of the job it came
/// from, when it was exported, or whether it is the cut, a dry run or a preview.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamIdentityView {
    /// The application version that posted it (`CARGO_PKG_VERSION`).
    pub version: String,
    /// The identity of the binary: a `git describe`, or a loud `unrecorded`.
    pub build: String,
    /// The job's own id: the design's name, and the CAM job's name when it has one.
    pub job: String,
    /// The open document's id (`document.revision`'s `document_id`).
    pub document: String,
    /// The document revision the program was posted from.
    pub revision: u64,
    /// When the document was last saved, ISO 8601 with its zone; `never saved` when it has none.
    pub updated: String,
    /// When this program was written, ISO 8601 with its zone.
    pub exported: String,
    /// What the file is: `cut`, `dry run` (with its lift) or `preview`.
    pub role: String,
    /// The same identity in one line, for the card.
    pub summary: String,
    /// The header's own lines, verbatim inside their parentheses, in the order the file carries
    /// them: one field per idea, so a `grep` finds the version or the role.
    pub header: Vec<String>,
}

/// One posted program's own numbers, from the plan it was posted from.
///
/// This is `cam.job`'s `totals` narrowed to the file: an estimate over the operations in **this**
/// setup, the Z range they cut, and the tool changes between them in run order. It exists because
/// the POST card has to show a program before it is written, and a second estimate in the window —
/// or a card adding up rows itself — would be a second answer to "how long is this file".
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamProgramView {
    /// Wall-clock seconds the program is estimated to run, tool changes included.
    pub seconds: f64,
    /// The same time as `3m 12s`.
    pub clock: String,
    /// Cutting distance over the program's operations, mm.
    pub cut_mm: f64,
    /// The lowest Z the program reaches, mm in the stock frame (negative: below the stock top).
    pub min_z: f64,
    /// The highest Z it reaches, mm. The approach and the clearance plane are above the blank.
    pub max_z: f64,
    /// How many times the machine has to change tool to run this program.
    pub tool_changes: u32,
    /// The ATC slots the program runs, in run order — one entry per operation, so a program that
    /// uses one cutter twice before changing is `[1, 1, 2]`. The file's own `M6` order is
    /// `readback.slots`; this is the plan's, and it is what a card shows when the file happens to
    /// load no tool at all.
    pub slots: Vec<i64>,
    /// Holding tabs the program leaves standing, over its operations.
    pub tabs: u64,
}

/// What reading a posted program back found, as the post reports it.
///
/// `cam.verify` checks the plan; this is the file. The two questions are different, and until this
/// existed only the first was asked: a post that subtracted an offset twice, dropped a move, chorded
/// an arc or loaded the wrong tool wrote a program nothing had ever read, and the gate passed it
/// because the gate was looking at the plan.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamReadbackView {
    /// Lines the program has.
    pub lines: u64,
    /// Motion blocks this build read out of the text.
    pub moves: u64,
    /// Moves the plan states, for the count to be read against.
    pub planned: u64,
    /// `G2`/`G3` blocks in the file.
    pub arcs: u64,
    /// Segments the plan states as arcs.
    pub planned_arcs: u64,
    /// True when every planned move is in the file at its planned place and rate, under its
    /// planned tool, and the file moves nothing the post does not document as its own.
    pub round_trip: bool,
    /// True when `cam.verify` run on the **re-parsed** program found exactly what it found on the
    /// plan — the same findings, at the same places, with the same depths.
    pub same_findings: bool,
    /// Everything that did not line up, each naming its line and the move: a planned move the file
    /// does not have, a block the plan has no move for, a wrong rate, a wrong tool, a `G43`, a
    /// 4th-axis word outside an index, an arc that came out as chords or with the wrong centre.
    pub faults: Vec<String>,
    /// What was not compared, and why: a rotary program's per-index field, an air cut's lifted Z
    /// words. Stated rather than passed over.
    pub notes: Vec<String>,
    /// Blocks that move the machine in coordinates this reader does not follow: the park before a
    /// 4th-axis turn, a probe, a zeroing routine. Counted, never judged — the plan has none.
    pub machine_blocks: u64,
    /// The slots the file loaded, in the order it loaded them.
    pub slots: Vec<i64>,
}

/// What the check said about a program, as the post reports it.
///
/// `forced` is the fact that matters to whoever picks up the file: `false` is a program the check
/// passed (possibly with warnings an operator may want to read), and `true` is one posted over a
/// failure by explicit `force`, with those failures listed in `findings` and written into the
/// program's own header comment and the setup sheet.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamPostCheckView {
    /// `cam.verify`'s verdict: the worst failure upper-cased (`GOUGE`, `MISSED_MATERIAL`,
    /// `COLLISION`, `RAPID_INTO_MATERIAL`, `BELOW_TABLE`, `THROUGH`, `EXCEEDS_FLUTE`, `SPINDLE`,
    /// `SPINDLE_SPEED`, `FEED_CEILING`), or `OK` / `UNKNOWN`
    /// when nothing failed.
    pub verdict: String,
    /// **The lift the program was judged at, mm.** `0.0` is the program that cuts; the air cut's
    /// own lift is what makes this verdict a statement about the file written rather than about
    /// the cutting program it was planned from. An air cut is judged on the moves the file
    /// contains (`Z + lift`), so a gouge, a collision, a rapid into material, a cut below the
    /// table or through the stock — every finding that is a statement about `Z` — is absent,
    /// while a clamp standing at those heights, or a machine limit, is still found and still
    /// stops the post. Read this before reading `forced`: a forced air cut was forced over
    /// findings that survived the lift.
    pub lift_mm: f64,
    /// True when the program was written over a failure with `force: true`. A forced post is
    /// never silent: this flag, the failures below and their count are in the file's header.
    ///
    /// **False does not mean nothing was found.** A finding the job has *accepted* — see
    /// [`CamPostCheckView::accepted`] — does not stop a post and does not make one forced; it is a
    /// decision already recorded in the job, and the file and the sheet still carry it.
    pub forced: bool,
    /// **The leftover findings this job has accepted**, one per place, in the same words the file's
    /// header and the setup sheet print: the finding, then the operator's reason.
    ///
    /// These are failures `cam.verify` still reports; they are absent from `failures` because an
    /// acceptance is the operator's decision that the material stands deliberately. A post that
    /// carried them is not forced, and `forced` stays `false`: nothing was overridden, something
    /// was considered. Empty for a job with no accepted leftovers, and omitted from the reply, so
    /// every job written before an acknowledgement existed answers byte for byte as it did.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub accepted: Vec<CamAcceptedView>,
    /// **What the swept-envelope allowance forgave on this program**, in the operator's words: the
    /// material that stood inside the ground a pass's own disc entered once the cell the check
    /// reads at is taken at its own size — the floor of what a height map can accuse a path of
    /// (`cam_verify::uncut_scan`, `t_e18f9e45`). `None` when it forgave nothing, and omitted from
    /// the reply then, so a file written before the allowance existed answers byte for byte as it
    /// did. The posted file carries it as a header line whenever it is present — heading the file
    /// is what an *override* does, and this is not one: it is what the check measured.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub swept: Option<String>,
    /// One line per **failure** — the ones that stop a post unless it is forced — in the same
    /// words the refusal and the setup sheet use: `kind · operation · move · depth and direction ·
    /// at (x, y, z) · what and what to do`.
    pub failures: Vec<String>,
    /// One line per **warning**. Warnings are listed, printed on the sheet, and never block a
    /// post: a heavy cut is the operator's judgement, not a crash.
    pub warnings: Vec<String>,
    /// Findings found and not listed because the check's own limit capped them, so a count is
    /// never quietly short. 0 for every ordinary program.
    pub more: u64,
    /// **How many of this program's failures were past the check's list**, i.e. failures nobody was
    /// shown and nobody could have accepted. It is not `more`: that counts the overflow of *every*
    /// severity, and a warning never stops a post. Kept apart so a count can add the two kinds of
    /// failure — listed and unread — without ever adding warnings to the total.
    pub unlisted_failures: u64,
}

impl CamPostCheckView {
    /// How many failures the check found that this post has not had accepted: the ones named below
    /// plus the ones the list could not carry. **Not** `findings.len() + more`, which counted
    /// warnings as failures and told the operator about 298 failures on a program with two.
    #[must_use]
    pub fn failure_count(&self) -> u64 {
        u64::try_from(self.failures.len()).unwrap_or(u64::MAX).saturating_add(self.unlisted_failures)
    }

    /// True when this gate has something to say about the file beyond "it passed": a post over a
    /// failure, or a program carrying accepted leftovers. Either one belongs on the sheet and in
    /// the file's header — an acceptance that is written nowhere is a decision nobody can review.
    #[must_use]
    pub fn heads_the_file(&self) -> bool {
        self.forced || !self.accepted.is_empty()
    }
}

/// One accepted leftover, as a reply, a file header and a setup sheet print it.
///
/// `line` is the finding in the same words as `cam.verify`'s `findings[]` and the file's header —
/// the whole sentence, so the page and the program cannot describe one place two ways. `reason` is
/// the operator's own, printed after it: what makes this a decision rather than a dismissal.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamAcceptedView {
    /// The kind accepted: `missed_material` or `unfinished_allowance`.
    pub kind: String,
    /// The operation that leaves it, by id.
    pub op: String,
    /// Where, `[x, y, z]` mm in the stock frame.
    pub at: [f64; 3],
    /// How deep the material stands there, mm above the part's own surface.
    pub into_mm: f64,
    /// Why it is accepted, in the operator's words.
    pub reason: String,
    /// The finding in one line, exactly as the check's own `findings[]` list words it.
    pub line: String,
}

impl CamAcceptedView {
    /// The two lines a file header and a page carry for this acceptance: the finding with its line
    /// number, then the reason indented under it.
    #[must_use]
    pub fn header_lines(&self) -> [String; 2] {
        [self.line.clone(), format!("    accepted: {}", self.reason)]
    }
}

/// The narrowest box `cam.verify.accept` may be given around `at`, mm: **the radius a recorded
/// acceptance is matched back at**, and so the finest a place can be addressed.
///
/// One number read at two seams on purpose. `cam.verify` names a place with the check's own
/// coordinates, an acceptance records them, and the post matches a record back to a finding at
/// [`solidcraft_doc::cam::AT_TOL_MM`]. A request may never narrow below the radius its own record is
/// read at, or a place would be addressable in a way its record could not be found again — the
/// asymmetry that left the cover lid's side-B pair with no coordinate that recorded one cell and not
/// the other (`t_879a7b3f`).
pub const ACCEPT_AT_MIN_MM: f64 = solidcraft_doc::cam::AT_TOL_MM;

/// The parameters of `cam.verify.accept`: **the place the operator is accepting, and why.**
///
/// The finding is named by where it is, not by a category. `kind` and `op` narrow the search when
/// the caller knows them, and a place that matches more than one finding is refused with the
/// candidates rather than accepted wholesale — the whole point is that one acceptance is one place.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamAcceptParams {
    /// The place the finding named, `[x, y]` mm in the stock frame — the numbers on the setup
    /// sheet's `at (x, y, z)` and in `cam.verify`'s finding. Matched within 0.50 mm, so an operator
    /// may type the two decimals the page prints. Omitted when `accept` names a list.
    #[serde(default)]
    pub at: Option<[f64; 2]>,
    /// `missed_material` or `unfinished_allowance`, when the caller wants to be certain which of
    /// the two it is accepting. Omitted, the place alone decides.
    #[serde(default)]
    pub kind: Option<String>,
    /// The operation the finding is in, when the caller wants to be certain. Omitted, the place
    /// alone decides.
    #[serde(default)]
    pub op: Option<String>,
    /// **How tightly `at` has to land**, mm: the box around the place, from
    /// [`ACCEPT_AT_MIN_MM`] up to the page's own half millimetre, which is the default and what a
    /// coordinate typed off the sheet needs. Lower it when two places sit closer than that box: the
    /// cover lid's side B leaves two cells of one narrow channel nearer than the page can round
    /// apart, and at the record's own radius each is a decision of its own (`t_5c6b1ea7`,
    /// `t_d879b50b`). A box below that radius is refused, because a place must not be addressable
    /// in a way the record it writes cannot be found at again — that asymmetry is exactly what left
    /// the pair unrecordable. A move index cannot do this work at all: the check that runs at accept
    /// time walks its own program, so `findings[].move` is not stable between checks (and on the
    /// reported pair both cells sat nearest one move), while the position is geometry and does not
    /// move.
    #[serde(default, alias = "atTolMm")]
    pub at_tol_mm: Option<f64>,
    /// **Why it is accepted**, in the operator's words: `3.00 mm of flute is the rack's longest
    /// that fits, take the rest from the second setup`, `this level is a shoulder by design`.
    /// Required, and a bare `ok` is refused: an acceptance with nothing to say is the checkbox this
    /// mechanism exists to replace. Omitted when `accept` carries a reason per place.
    #[serde(default)]
    pub reason: Option<String>,
    /// **Several places in one request**, each with its own reason: `[{at: [x, y], kind?, op?,
    /// reason}, …]`. One call runs one check, which matters because the check is the expensive
    /// half; each entry is still a decision about one place.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub accept: Vec<CamAcceptEntry>,
    /// Which setup's check to judge: `a` / `b` on a two-sided job (default: the only setup).
    #[serde(default, deserialize_with = "setup_side_text")]
    pub setup: Option<String>,
    /// Withdraw an acceptance instead of recording one: the record at `at` is removed and the
    /// finding stops the next post again.
    #[serde(default)]
    pub withdraw: Option<bool>,
}

/// One place of a multi-place `cam.verify.accept`: the place, an optional narrowing, and the
/// reason. The same fields the single-place form takes, without a nesting level of their own.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamAcceptEntry {
    /// The place the finding named, `[x, y]` mm in the stock frame.
    pub at: [f64; 2],
    /// `missed_material` or `unfinished_allowance`, when two findings sit at one place.
    #[serde(default)]
    pub kind: Option<String>,
    /// The operation, when two findings sit at one place in different operations.
    #[serde(default)]
    pub op: Option<String>,
    /// How tightly `at` has to land, mm ([`ACCEPT_AT_MIN_MM`] to the page's half millimetre),
    /// when two places sit closer than the page's own box.
    #[serde(default, alias = "atTolMm")]
    pub at_tol_mm: Option<f64>,
    /// Why this place is accepted, in the operator's words.
    pub reason: String,
}

/// What `cam.verify.accept` answers: the acceptances, and **what is still in the way**.
///
/// The reply runs the same check the post runs, so `blocking` is not a guess: after these
/// acceptances, these are the failures that will still refuse a post, in the words the refusal
/// will use. A nil `blocking` is a job that posts without a force flag.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamAcceptResult {
    /// The places this call accepted (`None`-free: empty for a withdrawal).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub accepted: Vec<CamAcceptedView>,
    /// True when the call withdrew an acceptance instead of recording one.
    pub withdrawn: bool,
    /// Every acceptance the job now records for this setup, in the order it was made.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub acceptances: Vec<CamAcceptedView>,
    /// **The failures that still stop a post**: the leftover findings no acceptance names, and
    /// every failure that is not leftover material at all (a gouge, a collision, a machine limit —
    /// these can never be accepted). One line each, in the refusal's own words.
    pub blocking: Vec<String>,
    /// How many there are, which is `blocking.len()`: a count a panel can print without counting.
    pub blocking_count: u64,
    /// `cam.verify`'s verdict for the program as the check found it.
    pub verdict: String,
}

/// How a posted program stands to Z0 of the stock: whether it cuts, and if it does not, how far
/// every Z word was lifted and what that did to the program's deepest point.
///
/// `min_z_before` is the job's own deepest point (mm in the stock frame: negative below the stock
/// top) and `min_z_after` is where the file's lowest move now sits — the two numbers an operator
/// uses to check the lift is the lift they asked for.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct CamAirCutView {
    /// True when the file written is an air cut: nothing is cut.
    pub enabled: bool,
    /// The lift added to every Z word, mm. 0 for a cutting program.
    pub lift_mm: f64,
    /// The program's deepest point before the lift, mm (negative: below the stock top).
    pub min_z_before: f64,
    /// The program's lowest move after the lift, mm. At or above the stock top (0) for a legal
    /// air cut.
    pub min_z_after: f64,
    /// The program's highest move after the lift, mm: the clearance plane the file retreats to,
    /// lifted with everything else. `None` on a cutting program, whose range the program view
    /// already states.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_z_after: Option<f64>,
    /// The smallest lift that would leave the longest flute entirely above the stock top, mm: the
    /// number a too-small lift is refused with, and the default a dry run with no number uses.
    pub minimum_lift_mm: f64,
}
/// Effective values. Only the projection determines measured versus estimated basis.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamMountView {
    pub stickout_mm: f64,
    pub basis: String,
    pub substrate: String,
    pub core_ratio: f64,
    pub holder_compliance_um_per_n: f64,
}

/// Runtime measurements, keyed by mounted tool number. Never persisted in a design.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamFlexTool {
    pub core_ratio: Option<f64>,
    pub holder_compliance_um_per_n: Option<f64>,
    pub tool: i64,
    pub stickout_mm: Option<f64>,
    pub substrate: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamFlexPeak {
    pub op: String,
    /// Zero-based operation and move indices in the checked program.
    pub op_index: usize,
    pub setup: u8,
    pub r#move: usize,
    pub at: [f64; 3],
    pub tool: i64,
    pub stickout_mm: f64,
    pub measured_stickout: bool,
    pub basis: String,
    pub core_ratio: f64,
    pub holder_compliance_um_per_n: f64,
    pub beam_um: f64,
    pub holder_um: f64,
    pub substrate: String,
    pub force_n: f64,
    pub ap_mm: f64,
    pub ae_mm: f64,
    pub feed_per_tooth_mm: f64,
    pub tool_um: f64,
    /// Unavailable for a severed or unresolved unsupported workpiece.
    pub part_um: Option<f64>,
    pub total_um: f64,
    /// Signed relative wall displacement under a feed-directed workpiece load
    /// of the estimated mean force. Positive leaves stock. Sensitivity only.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radial_wall_error_um: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub directional: Option<CamWallSensitivity>,
}

#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamWallSensitivity {
    pub at: [f64; 3],
    pub r#move: usize,
    pub force_n: f64,
    pub normal_xy: [f64; 2],
    /// Separate outward cutter reaction scenario at the same force.
    pub outward_um: f64,
    /// Effective transverse principal stiffness (weak, strong).
    pub stiffness_n_mm: [f64; 2],
    /// Weak axis in the active setup, from +Y toward +Z, modulo 180 degrees.
    pub weak_axis_deg: Option<f64>,
    pub assumption: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamFlex {
    /// Largest absolute signed feed-load sensitivity, retaining its sign.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radial_wall_error_um: Option<f64>,
    pub target_um: f64,
    pub max_um: f64,
    pub operations: Vec<CamFlexPeak>,
}

/// The parameters of `cam.verify`: the grid the program is judged on.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamVerifyParams {
    pub flex_fail_um: Option<f64>,
    /// Optional tip-to-collet distances and substrates ("carbide" or "hss").
    #[serde(default)]
    pub flex_tools: Vec<CamFlexTool>,
    /// The cell size of the height field the check sweeps, mm (default 0.15, the simulator's own
    /// default). A finer cell resolves a gouge nearer a wall and costs cells.
    pub cell_mm: Option<f64>,
    /// The stock the field is over, `[x, y, z]` mm (default: the job's own stock).
    pub stock: Option<[f64; 3]>,
    /// The most findings the reply lists (default 24, at most 200). `more` says how many were
    /// found and not listed; the findings it does list are the worst of each kind.
    pub limit: Option<u64>,
    /// Which setup's program to check: `a` or `b`
    ///
    /// A two-sided job is two programs on one job, and they are cut in two frames: side A in the
    /// blank as it was clamped, side B after it has been turned over. Checking the whole job at
    /// once judges side B's cuts against side A's map, so a perfectly good second program reads
    /// as a gouge — and `cam.gcode.export {"setup": "b"}` then needs `force` to post a program
    /// that is in fact clean. Naming the setup checks that program alone, against the part as
    /// that setup sees it (the body flipped, for side B).
    ///
    /// Omitted, the whole job is checked as one program, which is what every one-setup job has
    /// always done and is still the right answer for it.
    #[serde(default, deserialize_with = "setup_side_text")]
    pub setup: Option<String>,
}

/// `cam.edges`: the rims a job's cuts leave standing, as the stock holds them.
///
/// The list is read from the in-process stock — the material the operations of one setup leave, in
/// program order — because an edge is not a feature of the drawing: the drawing has arrises
/// wherever two faces meet, and the ones a deburr can break are the ones a cut *created*. Each
/// entry carries the two surfaces it joins, the dihedral angle at the arris, which side the
/// material is on, whether a cutter can reach it from above, and which operation made it.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamEdgesParams {
    /// Which setup's program to read (default 0, the part as it is clamped) — the one selector
    /// every CAM command takes: `a`/`b` (also `side_a`/`side_b`) or `0`/`1`.
    #[serde(default, deserialize_with = "setup_param")]
    pub setup: Option<u8>,
    /// How close a cutter has to get to a rim from above for it to count as reachable, mm
    /// (default: the radius of the smallest cutter in the job's rack). A rim whose upper face has
    /// material standing higher than it within this distance is one a pass cannot descend to
    /// without cutting that material first, and it is reported `reachable: false`.
    #[serde(default)]
    pub reach_mm: Option<f64>,
}

/// `cam.edges`'s reply: the cut edges of one setup, in the order the stock's own walk found them.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamEdgesResult {
    /// How many there are.
    pub count: usize,
    /// The stock they were read from, in the words the setup sheet prints.
    pub stock: String,
    /// The cell size the height field was walked at, mm. A rim is placed to this grid unless it was
    /// snapped onto the drawing's own loop, which `exact` on each edge says.
    pub cell_mm: f64,
    /// The edges.
    pub edges: Vec<CamCutEdge>,
    /// What the walk could not see, in words — a through hole's lower rim is under the stock's own
    /// floor and no height field holds it.
    pub limits: Vec<String>,
}

/// One cut edge, as `cam.edges` reports it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamCutEdge {
    /// A stable name (`e1`, `e2`, …), ordered by position so two reads of one stock agree.
    pub id: String,
    /// What it bounds: `pocket` (a floor inside material), `through` (a rim whose floor is the
    /// stock's own bottom — a hole, or the outline of a parted-off part), `island` (material
    /// standing inside a cleared area) or `step` (a rim between two cleared levels).
    pub kind: String,
    /// The Z of the upper face the rim meets, mm in the stock frame (0 at the blank's top).
    pub above: f64,
    /// The Z of the floor the wall stands on, mm.
    pub below: f64,
    /// The angle between the upper face and the wall, **measured through the material**, degrees:
    /// 90 for a square corner, 135 for a 45° draft or ramp.
    pub dihedral_deg: f64,
    /// Which side of the rim the material above it is on: `outside` (a pocket, a hole, the cut
    /// round a part) or `inside` (an island left standing).
    pub material: String,
    /// Whether a cutter of the reach asked for can descend to the rim without cutting material
    /// standing over it.
    pub reachable: bool,
    /// Whether the rim is the drawing's own line (`true`, snapped onto the loop the cut was made
    /// on) or the height field's reading of it (`false`, a staircase one cell at a time).
    pub exact: bool,
    /// The rim's own length, mm.
    pub length: f64,
    /// How tall the wall under the rim is, mm.
    pub wall_mm: f64,
    /// The centre of the rim, `[x, y]` mm in the stock frame.
    pub centre: [f64; 2],
    /// The operation that made the rim, when the sequence says — `null` for a rim the stock this
    /// setup starts on already had.
    pub created_by: Option<String>,
}

/// One thing `cam.verify` found, at one move.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamFinding {
    /// What was found, one of fourteen kinds:
    ///
    /// * `obstacle` — the tool enters a keep-out volume the job declared: a clamp, a fixture, the
    ///   chuck. Named by `obstacle`, and a **failure**: a tool holder meeting a steel clamp at
    ///   1800 mm/min is the class of crash that breaks the fixture and the machine.
    /// * `fixture` — the tool enters a **declared fixture**: a vise jaw, a parallel, a clamp strap,
    ///   declared as the solid it is (`cam.fixture.set`). Named by `fixture`, with the part of the
    ///   tool that hit it (`part`) and the line of the program (`line`), and a **failure**. The
    ///   sweep is of the whole stack — tip, flutes, shank, collet and holder — because a program
    ///   whose cutter clears the vise can still walk its holder through the jaw.
    /// * `gouge` — the cutter is below the part's own surface.
    /// * `missed_material` — the complement of a gouge: material the design says must come off is
    ///   still standing when the program ends. Derived by rasterising `(stock − part)` on the
    ///   simulation's own grid and diffing it against what the simulation cut, so a forgotten
    ///   region, an island offset that stopped short and a stepover too coarse to clean the floor
    ///   all appear as a place with its location, the depth still standing, and the fraction of
    ///   the region left untouched. A **failure**: the part is not the part. The one exception is
    ///   the fillet a round cutter leaves in an internal corner — a place that never gets deeper
    ///   into its region than the cutter's own radius and whose nearest pass stopped within
    ///   `r(√2 − 1)` of it. That is reported as a **warning**: no path with that cutter could
    ///   have taken it, and the fix is a smaller cutter or a relieved corner, not another pass.
    /// * `collision` — the tool, its shank, its collet or its holder meets the work: the shank or
    ///   the holder is inside material, or a holding tab is cut.
    /// * `rapid_into_material` — a `G0` passes through stock standing at that point in the program.
    /// * `below_table` — a move reaches below the work table's surface, where the machine has
    ///   nothing to give.
    /// * `through` — a cut goes through a floor the design leaves standing.
    /// * `exceeds_flute` — an operation takes a deeper pass than the cutter has flute.
    /// * `spindle` — a move removes material while the spindle is stopped, or a spindle word is
    ///   written with the cutter still in the work: `M5`, or an `S` change, in the middle of a cut.
    ///   A **failure**. The `why` names the operation, the move, and the word that left the spindle
    ///   in that state.
    /// * `spindle_speed` — the spindle turns at a speed other than the one the operation declares,
    ///   or above the machine's own maximum, so the chip load and the surface speed are not the
    ///   ones the operation was planned with. A **failure**, with the commanded speed, the actual
    ///   one and where.
    /// * `feed_ceiling` — the feed is past a ceiling that does not depend on the material: the
    ///   machine profile's own `feeds.max_feed_xy` / `max_feed_z` clamp, or
    ///   `rpm × flutes × the tool's own max chipload`. A **failure**, with the computed ceiling in
    ///   mm/min. Not the same number as `chipload`: that one is the material's advice and never
    ///   blocks, this one is the machine's and the cutter's limit.
    /// * `power` — the cut draws more power at the cutter than the spindle's **continuous rating**
    ///   allows (`spindle.power_w`, treated as motor *input*: the cutter is credited with 80 % of
    ///   it). A **warning** past 80 % of that usable power and a **failure** at 100 %, where the
    ///   motor stalls or the work burns; `into_mm` carries the watts over the limit. The `why` has
    ///   the arithmetic — depth × width × feed × the material's specific cutting force — the watts,
    ///   the rating, and which of the feed clamp and the chip-load band conflicts with the fix.
    /// * `clamp` — a move below the blank's top is within the tool's own reach of a tapped hole in
    ///   the plate, which is a hole a clamp can bolt into (a **warning**: the check cannot see
    ///   which holes hold clamps, so it names the hole and leaves the bench to the operator).
    /// * `load` — the cut is heavier than the material preset's own numbers (a **warning**).
    /// * `chipload` — the feed, rpm, diameter and flute count put the chip load outside the band
    ///   this build uses for the blank's material (a **warning**).
    /// * `chipload_under` — the feed puts the chip load **below what the material's own presets
    ///   cut at** for this cutter, on a material that is damaged by cutting too light (a
    ///   **warning**). A thermoplastic smears, heats and strings under a chip that thin where a
    ///   metal merely polishes, so the band above — whose floor covers every cutter the library
    ///   publishes — is not what catches it.
    /// * `plunge_under` — a straight entry whose Z rate takes fewer millimetres per tooth than a
    ///   third of what the material's own chip allows (a **warning**). The centre of a plunging
    ///   cutter has no surface speed, so a plunge of a few hundredths of a millimetre per tooth
    ///   polishes the floor rather than cutting into it.
    /// * `undercut` — material of the part that sits **under a void**: a sideways groove, a
    ///   T-slot, an opening whose mouth is on the side of the part. A height field holds one top
    ///   per column, so no pass of a 2.5-D drop-cutter program is planned to remove it, and before
    ///   this kind existed it was neither simulated nor named. Found by scanning the part's own
    ///   tessellation, in one pass: the columns whose ray crossings show more than one band of
    ///   material, flooded into connected runs; and, on the same rasterisation, the **re-entrant
    ///   faces** a column scan cannot reach — a shelf, a ledge, a dovetail in profile, an undercut
    ///   whose mouth faces sideways under no roof — whose own surface points down over open air with
    ///   the part's material above it, flooded the same way. The `why` carries the run's **name**
    ///   (`undercut-1`, numbered on from the banded places for the silhouette class), its **area**
    ///   (mm²), the depth of its roof — or of that face — below the stock top and, for a banded run,
    ///   the thickness of the band it hides; `at` is the run's centre, and `into_mm` the band's
    ///   thickness (0 for a silhouette run, which hides nothing). A **warning**,
    ///   not a refusal: no 3-axis program can take this material off, so refusing a post over it
    ///   would only refuse jobs whose groove is cut later by hand or on the fourth axis. What the
    ///   check will not do is stay silent — see `docs/cam-undercuts.md` for the measurements and
    ///   the decision behind the warning.
    pub kind: String,
    /// `failure` — the program must not be posted as it stands — or `warning`, which is listed and
    /// counted but never blocks a post.
    pub severity: String,
    /// The operation it happens in, by id.
    pub op: String,
    /// Its index in the program's move list, 0 first — the order `cam.path` reports.
    pub r#move: u64,
    /// Where the cutter is at the closest point of that move, `[x, y, z]` mm in the stock frame.
    /// For a `gouge` this is the tool tip, for a `collision` the top of the flutes or the holder.
    pub at: [f64; 3],
    /// How far the error goes, mm: the cutter below the part's surface for a `gouge`, the material
    /// above the flutes for a shank collision, the tool below the standing surface for a
    /// `rapid_into_material`, how far a tab's top was cut for a tab collision, how deep past the
    /// table for a `below_table`, how much deeper a pass is than the flute for an `exceeds_flute`,
    /// how far the stock still stands above the part's own surface for a `missed_material`,
    /// and — for a `chipload` warning — how far outside its band the chip load is, in mm per tooth.
    /// `0` for a `load` finding.
    pub into_mm: f64,
    /// The keep-out the move entered, by the operator's own name, for an `obstacle` finding.
    /// `None` for every other kind: the part, the table and the stock have no name to give.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub obstacle: Option<String>,
    /// The fixture the move hit, by the operator's own name, for a `fixture` finding: `vise jaw`,
    /// `fixed jaw`, `parallel`. `None` for every other kind.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fixture: Option<String>,
    /// Which part of the tool met it — `flute`, `shank`, `collet & holder` or `tool body` — for a
    /// `fixture` or `obstacle` finding. `None` for every other kind.
    ///
    /// This is the field that answers "how did a 3 mm cutter hit the vise?": the flutes clear it
    /// and the collet nut, 8 mm across, does not. A finding that says only "obstacle" leaves the
    /// operator shortening the cut to a depth where it still hits.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    /// The **line of the posted program** this move is written on, when the check could work it
    /// out: `2147`. What makes a finding something to open the file and jump to rather than a
    /// category to search for.
    ///
    /// `Some` for every finding when the program could be rendered as it will be posted; `None`
    /// when it could not (a job whose post refuses it outright). On a post made over a failed
    /// check (`force`) the number counts the override comment the file's header gains, so it is
    /// the line in the file on the card, not the line of the program that would have been.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub line: Option<u64>,
    /// The same in words, with the numbers that make it checkable by hand.
    pub why: String,
    /// What to change, in one sentence.
    pub fix: String,
}

impl CamFinding {
    /// Which way this finding goes, in the operator's own words: the three directions a bad move
    /// can take — into the part, into the table, through the blank — and, for the two that are
    /// about the cut rather than the place, what they are. A refusal that says only "0.40 mm"
    /// leaves the operator to work out what it went into; this is that answer, and it is the same
    /// phrase in the refused post's message, in the post's reply and on the setup sheet.
    #[must_use]
    pub fn direction(&self) -> &'static str {
        match self.kind.as_str() {
            "obstacle" => "into a keep-out",
            "fixture" => "into a fixture",
            "gouge" => "into the part",
            "missed_material" => "left standing above the part",
            "below_table" => "into the table",
            "through" => "through the blank",
            "rapid_into_material" => "into material still standing",
            "collision" => "into the work",
            "exceeds_flute" => "deeper than the flutes",
            "spindle" => "with the spindle stopped",
            "spindle_speed" => "at the wrong spindle speed",
            "feed_ceiling" => "past the feed ceiling",
            "power" => "past the spindle's power",
            "load" => "harder than the cutter's preset",
            "clamp" => "beside a clamp hole",
            "chipload" => "outside the chip-load band",
            "chipload_under" => "thinner than the material's own chip",
            "plunge_under" => "a plunge too light to cut",
            // Material under a void: the part is whole and the program is honest about what it
            // can reach — this is the one finding whose direction is about where the cut *cannot*
            // go, which is why it says "under the surface" rather than one of the three ways in.
            "undercut" => "under a void, where no pass can reach",
            // A deburr's bevel that did not reach the corner. The finding's `into_mm` is the length
            // of rim still standing, so the line reads "12.40 mm still a square corner" — the part
            // is whole, the pass is not finished.
            "edge_left" => "still a square corner",
            _ => "",
        }
    }

    /// The finding in one line: kind, operation, move, how deep and which way, where, and what to
    /// do about it. One formatter for every place a finding is shown — the refused post's message,
    /// the post's reply and the setup sheet — so the three cannot drift apart.
    ///
    /// A finding about a solid reads as the sentence the operator acts on: `line 2147, collet &
    /// holder vs. vise jaw at Z −3.20 · pocket-1 · move 4121 · 2.10 mm into a fixture · …`. The
    /// line is the line of the file on the card — the thing they open — and the part of the tool
    /// is what tells them whether the cut is too deep or the fixture is in the way.
    #[must_use]
    pub fn line(&self) -> String {
        let how = if self.into_mm.abs() > 1e-9 { format!("{:.2} mm {}", self.into_mm, self.direction()) } else { self.direction().to_string() };
        let head = Self::head(self.kind.as_str(), self.fixture.as_deref(), self.obstacle.as_deref(), self.part.as_deref(), self.line, self.at[2]);
        // **A finding may name no operation.** A `missed_material` place no row of the program
        // crosses is reported as the plan's own refusal: `op` is the skip's label, or empty when
        // the plan never named the region. An empty `op` prints no segment rather than a gap —
        // `missed_material ·  · move 4416` reads as a word that went missing.
        let op = if self.op.is_empty() { String::new() } else { format!("{} · ", self.op) };
        format!(
            "{head} · {op}move {} · {} · at ({:.2}, {:.2}, {:.2}) · {} — {}",
            self.r#move, how, self.at[0], self.at[1], self.at[2], self.why, self.fix
        )
    }

    /// Where this finding is, in two numbers, for a sentence that has to name a place without
    /// reprinting the whole finding: `` `plan-17-pocket` at (−3.83, −33.68) ``.
    #[must_use]
    pub fn place(&self) -> String {
        if self.op.is_empty() {
            format!("the leftover at ({:.2}, {:.2})", self.at[0], self.at[1])
        } else {
            format!("`{}` at ({:.2}, {:.2})", self.op, self.at[0], self.at[1])
        }
    }

    /// The head of [`CamFinding::line`]: what was hit, by which part of the tool, where in the
    /// file. A keep-out and a fixture are the two findings that enter something with a name of its
    /// own, so the name goes in the head; every other kind is its own name.
    fn head(kind: &str, fixture: Option<&str>, obstacle: Option<&str>, part: Option<&str>, line: Option<u64>, z: f64) -> String {
        match (fixture, obstacle, part) {
            (Some(name), _, Some(part)) => match line {
                Some(n) => format!("line {n}, {part} vs. {name} at Z {z:.2}"),
                None => format!("{part} vs. {name} at Z {z:.2}"),
            },
            (Some(name), _, None) => match line {
                Some(n) => format!("line {n}, {kind} {name}"),
                None => format!("{kind} {name}"),
            },
            (None, Some(name), Some(part)) => match line {
                Some(n) => format!("line {n}, {part} into the keep-out {name}"),
                None => format!("{part} into the keep-out {name}"),
            },
            (None, Some(name), None) => match line {
                Some(n) => format!("line {n}, {kind} {name}"),
                None => format!("{kind} {name}"),
            },
            (None, None, _) => match line {
                Some(n) => format!("line {n}, {kind}"),
                None => kind.to_string(),
            },
        }
    }
}

/// What `cam.verify` walked, as numbers.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamVerifyCounts {
    /// The moves examined.
    pub moves: u64,
    /// The rapids examined.
    pub rapid_moves: u64,
    /// The height field's cells.
    pub cells: u64,
    /// One cell's size in the checked field, mm.
    pub cell_mm: f64,
    /// One cell of the part's own height map, mm: as fine as `cell_mm` unless the part's
    /// triangulation was too heavy to rasterise at it.
    pub target_cell_mm: f64,
    /// The part's triangles the check compares against: the up-facing surface and the down-facing
    /// undersides.
    pub triangles: u64,
    /// Moves that cut below the part's surface.
    pub gouge_moves: u64,
    /// Cells that end up below the part's surface.
    pub gouge_cells: u64,
    /// Moves that reached below the part's own underside: clear of it, the way a through cut frees
    /// the part. These are counted, not findings.
    pub clearance_moves: u64,
    /// Cells a cut passed below the part's underside over.
    pub clearance_cells: u64,
    /// Moves that reached below the work table: the nonsense the table check catches, counted
    /// even when `limit` means it is not listed.
    pub below_table_moves: u64,
    /// Moves that entered a keep-out volume the job declared: a clamp, a fixture, the chuck.
    pub obstacle_moves: u64,
    /// Moves that entered a **declared fixture** — a vise jaw, a parallel, a clamp strap, the
    /// solids `cam.fixture.set` puts on the table — counted separately from the keep-outs.
    pub fixture_moves: u64,
    /// Cells the finished stock still stands above the part's own surface over, once the whole
    /// program has run: material the design says must come off and the simulation says is still
    /// there. Counted over the whole part, even when the places it falls in are more than the
    /// reply lists.
    pub missed_material_cells: u64,
    /// How many separate **places** those cells fall in — a forgotten region, a ridge between
    /// passes, a hole left closed — each reported as one `missed_material` finding.
    pub missed_material_places: u64,
    /// How long the check took, milliseconds.
    pub ms: f64,
}

/// What `cam.verify` returns: the program's verdict and what it found.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamVerifyResult {
    #[serde(flatten)]
    pub access: super::cam_plan::AccessReport,
    /// Estimated lateral bending at the worst engaged window per operation, independent of limit.
    pub flex: CamFlex,
    /// The worst **failure**, upper-cased: `GOUGE`, `MISSED_MATERIAL`, `COLLISION`,
    /// `RAPID_INTO_MATERIAL`, `BELOW_TABLE`, `THROUGH`, `EXCEEDS_FLUTE`, `SPINDLE`,
    /// `SPINDLE_SPEED`, `FEED_CEILING` — or
    /// `OK` when nothing failed, or `UNKNOWN` when
    /// nothing failed and something could not be judged. A pass is never claimed over a gap.
    /// Warnings (`load`, `chipload`, `clamp`) never appear here: they are listed in `findings` with
    /// `severity: warning`, counted in `warnings`, and do not stop a post.
    pub verdict: String,
    /// What it found, failures first and worst first.
    pub findings: Vec<CamFinding>,
    /// How many findings the reply does not list because of `limit`.
    pub more: u64,
    /// How many findings are warnings rather than failures.
    pub warnings: u64,
    /// **How many findings are failures, over everything found — listed or not.**
    ///
    /// This is the number a post's refusal quotes back to the operator ("N failing findings nobody
    /// has accepted"), and it is a count of failures, not of the list's overflow: a check that
    /// leaves hundreds of `clamp` warnings past `limit` still reports its real two or four failures
    /// here. `findings` holds the first `limit` of them and `more` says how many findings of *every*
    /// severity were left out; neither alone can tell an operator how many failures there are.
    pub failures: u64,
    pub checked: CamVerifyCounts,
    /// What each tool's **assembly** — tip, flutes, shank, collet and holder — cleared, one line
    /// per tool, in millimetres: the least gap the shank kept from the material over the whole
    /// program and the least its collet and holder kept, each with the height the material stood
    /// at. A clean pass is told what it cleared, because a check that says nothing when it finds
    /// nothing cannot be told from one that never looked at the holder at all. A tool whose setup
    /// never stated a flute or overall length says which part was not measured.
    pub clearance: Vec<String>,
    /// **What the swept-envelope allowance credited to the passes**, one sentence in the
    /// operator's words, or `None` when it credited nothing: material standing inside the ground a
    /// pass's own disc entered once the cell the check reads at is taken at its own size
    /// (`cam_verify::uncut_scan`, `t_e18f9e45`). The post carries it into the file's header and the
    /// setup sheet, so a program that left a rim standing says so instead of a check that quietly
    /// stopped seeing it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub swept: Option<String>,
    /// What the check does not model, always said out loud: the fixture, a tool whose flute
    /// length the setup never stated, a gouge thinner than a cell.
    pub limits: Vec<String>,
    /// Why the verdict cannot be trusted as a clean pass, when it cannot: the part could not be
    /// triangulated, the design changed since the job was planned, the tool is smaller than the
    /// field's cell. Empty means every check this build has actually ran.
    pub unknown: Vec<String>,
}

/// A parameter of `cam.path`: nothing to name, only how finely arcs are walked.
#[derive(Clone, Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamPathParams {
    /// Chord tolerance for arcs, mm (default 0.05). Only the viewer chords an arc; the post
    /// emits the real `G2`/`G3`.
    pub chord: Option<f64>,
    /// Which setup's paths to draw: the setup's letter or its index (`a`/`0`, `b`/`1` — the one
    /// selector every CAM command takes; default 0). A path planned at A90 is in that index's frame,
    /// so drawing it over the A0 picture would show the part's other
    /// face in the wrong place; the viewer asks for the index it is showing.
    #[serde(default, skip_serializing_if = "Option::is_none", deserialize_with = "setup_param")]
    pub setup: Option<u8>,
    /// Every index, in program order, instead of one setup (default false). A rotary job's
    /// playback needs the whole program — the moves carry `a`, the index each runs at, so a viewer
    /// can step through the faces and rebuild the stock at every turn. `setup` still wins when it
    /// names one, so a caller that asked for a single face is answered as before.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub all: Option<bool>,
}

/// One straight run of the tool between two points, already timed.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamMoveView {
    /// Where the move starts, or `null` for the first move of the job: the toolpath does not
    /// record where the tool was before it.
    pub start: Option<[f64; 3]>,
    /// Where it ends, in the CAM frame: X and Y centred on the stock, Z = 0 at its top.
    pub end: [f64; 3],
    /// `rapid`, `feed` or `arc` — the engine's own segment kind.
    pub kind: String,
    /// The rate the engine gave the move, mm/min (the job's rapid rate when it has none).
    pub feed: f64,
    /// How long the move takes at that rate, seconds.
    pub seconds: f64,
    /// The operation the move belongs to.
    pub op: String,
    /// The ATC slot of the tool that makes this move: what the simulator draws at the playhead
    /// and what `M6 T<n>` changed to before the move.
    pub slot: i64,
    /// The radius of the cutter that makes this move, mm. A job whose roughing pass and
    /// finishing pass use different tools sweeps a different disc for each.
    pub radius: f64,
    /// The 4th-axis index the move runs at, degrees. Absent on a flat job — every program and
    /// every reply written before an index existed says nothing here — and present on every move
    /// of a rotary job, so a viewer can draw the face the playhead is on and rebuild the stock
    /// when the axis turns rather than cutting four faces into one height map.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a: Option<f64>,
}

/// What `cam.path` returns: the planned motion, timed, for the simulator.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamPathResult {
    pub moves: Vec<CamMoveView>,
    /// How long the planned motion runs, seconds, at the rates the engine set. A tool change
    /// between operations is not counted, so this is a little shorter than the job's estimate.
    pub seconds: f64,
    /// The same as `4m 02s`.
    pub clock: String,
    /// The radius the simulator cuts with, mm.
    pub tool_radius: f64,
    /// Where the tool first reaches material, mm below the top of the stock (never positive).
    pub cut_z: f64,
}

/// The parameters of `cam.sim.reset`: the field to build over the job's stock.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamSimResetParams {
    /// Which setup's program to simulate (default 0, side A). A two-setup job is one block cut on
    /// its two sides: each program runs in its own frame, and side B is planned and simulated on
    /// the stock side A left, turned over — never on a second blank. A setup the job does not have
    /// is refused, naming the ones it does.
    #[serde(default, deserialize_with = "setup_param")]
    pub setup: Option<u8>,
    /// The field's cell size, mm (default 0.15). A finer cell resolves a wall better and costs
    /// cells: the whole field may hold 1 500 000 of them, and a cell too fine for the stock is
    /// refused with the coarsest size that fits.
    pub cell_mm: Option<f64>,
    /// The stock the field is over, `[x, y, z]` mm. Defaults to the job's own stock; it is
    /// centred on the same CAM frame whatever it is given.
    pub stock: Option<[f64; 3]>,
}

/// The parameters of `cam.sim.run`: how far to play the motion.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamSimRunParams {
    /// Where to stop: seconds into the motion, or `{fraction: 0..1}` of it. Omitted, the motion
    /// is played to the end. A time past the end is clamped to it and says so.
    pub to: Option<CamSimTo>,
    /// Also count the program's **cuts in air**: the cutting moves that remove nothing, measured
    /// against the stock this setup starts from. A second walk of the whole program, so it is
    /// asked for rather than always done — and on a later setup it is the one number that says
    /// whether the rows were measured against the block the machine will hold.
    pub air: Option<bool>,
}

/// A point in the motion: seconds, or a fraction of the whole.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum CamSimTo {
    Seconds(f64),
    Fraction {
        /// How much of the motion to play, 0..1 (1 is the end).
        fraction: f64,
    },
}

/// The parameters of `cam.sim.field`: how much of the field to carry back.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamSimFieldParams {
    /// Sample every `stride` cells in X and Y (default: no samples, only the checksum and the
    /// rows). Raised to the smallest stride that fits 4096 samples, and the reply says so.
    pub stride: Option<u64>,
    /// Only sample a cell whose cut depth is at least this, mm below the top of the stock.
    pub z_min: Option<f64>,
    /// Only sample a cell whose cut depth is at most this, mm below the top of the stock.
    pub z_max: Option<f64>,
}

/// The simulated stock at one moment: what `cam.sim.reset` and `cam.sim.run` return.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimState {
    /// How far into the motion the clock is, seconds.
    pub time: f64,
    /// How long the whole planned motion runs, seconds.
    pub seconds: f64,
    /// Cells across the stock's X.
    pub nx: u64,
    /// Cells across the stock's Y.
    pub ny: u64,
    /// One cell's size, `[x, y]` mm.
    pub cell: [f64; 2],
    /// The stock the field is over, `[x, y, z]` mm.
    pub stock: [f64; 3],
    /// The share of the stock's own thickness that has come off so far, percent.
    pub removed_pct: f64,
    /// The deepest cut, mm in the stock frame (negative: below the top of the stock).
    pub min_z: f64,
    /// A fingerprint of the field: the same field has the same checksum, in this reply and in
    /// `cam.sim.field`.
    pub checksum: String,
    /// Timed moves the motion holds.
    pub moves: u64,
    /// Moves played up to `time`.
    pub played: u64,
    /// Moves that reached the material, of the ones played.
    pub cut_moves: u64,
    /// **Cutting moves that removed nothing**, of the whole program, measured against the stock
    /// this setup starts from — the block a previous setup left, on a later setup. A pass over an
    /// opening that already exists is air: it costs time, it rubs the wall the previous setup
    /// finished, and it is invisible in `cut_moves`, which counts a move by its Z alone.
    ///
    /// Present only when the caller asked (`cam.sim.run {air: true}`), because the count is a
    /// second walk of the program over a copy of the starting field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub air_moves: Option<u64>,
    /// The cutting moves that did remove material, the rest of the pair above. Present with
    /// `air_moves` or not at all.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engaged_moves: Option<u64>,
    /// Where the 4th axis stands at this moment of the playback, degrees — the index of the
    /// operation the clock is inside. `None` on a job that is not indexed, so a flat job's reply
    /// is the reply it always was.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a_deg: Option<f64>,
    /// Whether the time asked for was past the end of the motion and was clamped to it.
    pub clamped: bool,
    /// Which setup's program the field is of: `0` is side A, `1` the blank turned over.
    pub setup: u64,
    /// **The stock this simulation starts from, in the operator's words.** Setup A starts from the
    /// job's blank; a later setup starts from the block the setup before it left, turned over — the
    /// same sentence `cam.plan` and the setup sheet print. It is in the reply because a field that
    /// starts from a different block looks the same in a checksum: the sentence is what says which
    /// block the numbers describe.
    pub stock_from: String,
}

/// The extent of what has been cut, in the stock frame.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimCut {
    /// The cells with material taken off them.
    pub cells: u64,
    /// The centre of the first cut cell, `[x, y]` mm.
    pub min: [f64; 2],
    /// The centre of the last cut cell, `[x, y]` mm.
    pub max: [f64; 2],
}

/// One row of the field, summarised.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimRow {
    /// The row's index in Y, 0 at the stock's -Y edge.
    pub j: u64,
    /// The Y of the row's cell centres, mm.
    pub y: f64,
    /// A fingerprint of the row's cut depths, 8 hex digits.
    pub digest: String,
    /// The deepest cut in the row, mm below the top of the stock.
    pub deepest: f64,
}

/// One sampled cell of the field.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimSample {
    /// The cell's column, 0 at the stock's -X edge.
    pub i: u64,
    /// The cell's row, 0 at the stock's -Y edge.
    pub j: u64,
    /// The cell's centre, `[x, y]` mm in the stock frame.
    pub at: [f64; 2],
    /// How far the cell's material has been cut down, mm below the top of the stock: 0 is
    /// untouched, the stock's thickness is cut through.
    pub depth: f64,
    /// Where the cell's material ends, mm below the top of the stock: the stock's thickness for a
    /// blank whose material reaches its own floor, and **less** for a carried stock — the block the
    /// previous setup cut, turned over, whose columns hang from `depth` down to this and are open
    /// below. A column of a carried field reads `depth` 0 (the turned face is solid) while `end`
    /// says how much material survived the other side's cut, which is what makes the remnant's
    /// place readable: `end` a little under the stock is a column the other setup nearly freed,
    /// `end` at the stock is one it never touched.
    pub end: f64,
}

/// What `cam.sim.field` returns: the field, bounded to what a reply can carry.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimFieldResult {
    /// How far into the motion the clock is, seconds.
    pub time: f64,
    /// How long the whole planned motion runs, seconds.
    pub seconds: f64,
    pub nx: u64,
    pub ny: u64,
    /// One cell's size, `[x, y]` mm.
    pub cell: [f64; 2],
    pub stock: [f64; 3],
    /// The share of the stock's own thickness that has come off so far, percent.
    pub removed_pct: f64,
    pub min_z: f64,
    /// The field's fingerprint, as `cam.sim.reset` and `cam.sim.run` report it.
    pub checksum: String,
    /// Every cell of the field.
    pub cells: u64,
    /// Cells with material taken off them.
    pub cut_cells: u64,
    /// The deepest cut, mm below the top of the stock.
    pub deepest: f64,
    /// What has been cut, in the stock frame, or `null` when nothing has.
    pub cut: Option<CamSimCut>,
    /// One digest per row, every `row_stride` rows.
    pub rows: Vec<CamSimRow>,
    /// How many rows the reply skips between its digests.
    pub row_stride: u64,
    /// The sampled cells, every `sample_stride` cells in X and Y.
    pub samples: Vec<CamSimSample>,
    /// How many cells the reply skips between its samples.
    pub sample_stride: u64,
    /// Whether the reply carries less than was asked for: a wider stride than requested, or
    /// fewer rows than the field has.
    pub capped: bool,
    /// What was capped, in the engine's own words, or `null` when nothing was.
    pub note: Option<String>,
}

/// The parameters of `cam.sim.check`: how finely to judge the played-out field.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamSimCheckParams {
    /// The cell the field is swept and judged at, mm (default 0.15). Coarsened — and said so — to
    /// the finest size the field cap allows for the job's stock.
    pub cell_mm: Option<f64>,
    /// Which setup's program to judge (default 0, side A). A two-setup job is judged one setup at
    /// a time: a height field holds the face that is up, so only that setup's operations are
    /// swept, and `limits` says the verdict is about that program alone.
    #[serde(default, deserialize_with = "setup_param")]
    pub setup: Option<u8>,
    /// The most places the reply lists (default 24, at most 200). `places_found` says how many
    /// the check found.
    pub limit: Option<u64>,
}

/// One place the program never reached: material the design wants void, still standing where the
/// played-out field left it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimUncutPlace {
    /// The place in one line, for a list a person reads: `material still standing at (43.09,
    /// 55.85), 2.10 mm above the part`.
    pub feature: String,
    /// The worst cell of the place, `[x, y, z]` mm in the stock frame: `z` is the surface the
    /// simulation left standing there (the top of the material that should not be).
    pub at: [f64; 3],
    /// How far the stock stands above the part's own surface at that cell, mm.
    pub into_mm: f64,
    /// The cells of the field in this place.
    pub cells: u64,
    /// The area they cover, mm²: `cells` × one cell.
    pub area_mm2: f64,
    /// The place's footprint, `[min x, min y, max x, max y]` mm in the stock frame — what a
    /// viewport draws, in the warning colour the keep-outs use.
    pub bounds: [f64; 4],
    /// `failure` — material a program meant to cut — or `warning`, the fillet a round cutter's own
    /// radius leaves in an internal corner and no pass with that cutter could take.
    pub severity: String,
    /// The operation whose own path comes nearest, by id.
    pub op: String,
    /// The line of the posted program that move is written on, 0 when it is not known.
    pub line: u64,
    /// What stands there and where from, in the check's own words.
    pub why: String,
    /// What to change, in one sentence.
    pub fix: String,
}

/// What `cam.sim.check` returns: whether the played-out stock is the part, and where it is not.
///
/// The verdict is a statement, not a fraction of the blank: `complete` — every cell of the part's
/// own footprint that the design wants void has been cut away — or `incomplete` — material is
/// still standing, listed under `places` — or `unknown`, when the part or the program could not be
/// judged and `unknown` says why. `removed_pct` is not a substitute: a program that took 40 % of
/// the blank off and stopped is 40 % and not the part.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSimCheckResult {
    /// `complete`, `incomplete` or `unknown`.
    pub verdict: String,
    /// The places material is still standing in, worst first, `limit` at most.
    pub places: Vec<CamSimUncutPlace>,
    /// How many places the check found, listed or not.
    pub places_found: u64,
    /// How many cells of the field are still standing above the part's own surface, over the
    /// whole part footprint.
    pub cells: u64,
    /// One cell of the judged field, mm.
    pub cell_mm: f64,
    /// The stock the field was over, `[x, y, z]` mm.
    pub stock: [f64; 3],
    /// How long the played-out program is, seconds: what the check ran to the end of.
    pub seconds: f64,
    /// The field's fingerprint, as `cam.sim.reset` and `cam.sim.run` report it — the same field
    /// has the same checksum, so a panel can prove it judged the picture it draws.
    pub checksum: String,
    /// The features the job's own plan named as ones it could not cut, from the saved setup. They
    /// are why a field can be complete and the part still not be: a feature nobody planned is a
    /// feature no program will reach.
    pub skipped: Vec<crate::schema::cam_plan::CamPlanSkipView>,
    /// What the check does not model, said out loud.
    pub limits: Vec<String>,
    /// Why the verdict cannot be trusted, when it cannot. Empty means every check ran.
    pub unknown: Vec<String>,
    /// How long the check took, milliseconds.
    pub ms: f64,
}

/// The parameters of `cam.view.set`: how the Manufacture viewport is turned.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamViewSetParams {
    /// The turn round the vertical, degrees (the default view is 45).
    pub yaw: Option<f64>,
    /// How far up off the table the view looks, degrees (the default view is 30; the viewport
    /// stops just above the table, at 5.2).
    pub pitch: Option<f64>,
    /// How much the whole stock is magnified, on top of the fit (default 1, from 0.2 to 12).
    pub zoom: Option<f64>,
    /// How far the view is slid, in points, `[x, y]`.
    pub pan: Option<Vec<f64>>,
}

/// The parameters of `cam.render`: which way the Manufacture viewport draws the simulated stock.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamRenderParams {
    /// `gpu` draws the simulated stock as lit, depth-buffered geometry through the GPU renderer
    /// (the default) and `painter` draws it as flat quads in a hand-written order (the escape
    /// hatch for a machine whose device cannot draw the stock, and the reference every
    /// measurement was taken on). Without it the call reports the path in use and changes
    /// nothing.
    pub mode: Option<String>,
}

/// What `cam.render` returns: the render path the Manufacture viewport is drawing with.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, JsonSchema)]
pub struct CamRenderResult {
    /// `gpu` or `painter`.
    pub mode: String,
    /// Whether this reply changed the path (false when it was already that one, or when no
    /// `mode` was given).
    pub changed: bool,
}

/// The parameters of `cam.view`: which parts of the Manufacture viewport are drawn over the
/// stock. Every field is optional; a call that names none reports the state and changes nothing.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamViewParams {
    /// Draw the planned motion over the stock (the toolpath overlay). Default on.
    pub toolpaths: Option<bool>,
    /// Draw the simulated stock itself. Default on: a frame with it off shows the canvas and
    /// nothing else.
    pub stock: Option<bool>,
    /// Draw the machine under the stock: the Carvera's 360 × 240 mm work table, the work origin
    /// with its X, Y and Z arrows, and the firmware travel envelope (360 × 240, Z 135 mm — the
    /// soft limit, not the marketed 140). Default on. Off, the frame is exactly the frame this
    /// workspace drew before the machine existed, which is what makes a stock-only capture
    /// comparable with one taken then.
    pub table: Option<bool>,
    /// Draw the cutter at the simulator's clock. Default on.
    pub tool: Option<bool>,
    /// Draw the overlay labels: the legend panel, the chip naming each operation's cut, and the
    /// text the viewport prints over the canvas. Default on.
    pub labels: Option<bool>,
    /// Draw the face's region: the loops an operation can be narrowed to. Each loop is strictly
    /// triangulated from its vertices and filled with a faint tint (the outline in its own colour),
    /// and the region the current operation targets is highlighted on top. Default on. Off, the
    /// frame shows the face and nothing about where an operation could cut, which is the frame this
    /// workspace drew before regions existed.
    pub region: Option<bool>,
    /// Draw the 4th axis's chuck on a job held in one: the body, and the four jaws gripping the
    /// blank at its chuck end. Default on. Off, a rotary job's blank floats where it always did,
    /// and this is the layer a capture turns off to compare the stock against a frame taken
    /// before the chuck was drawn.
    pub rotary: Option<bool>,
    /// Draw the clearance sweep — the padded envelopes `cam.verify` walks round the machine's
    /// spindle nose — as their boxes over the measured bodies. Default **off**: it is the
    /// collision check's volume, not the machine (on the C1, 106 × 166 mm round an 84.84 × 130 mm
    /// head block), and a fence that size over the work competes with the part.
    pub envelope: Option<bool>,
    /// Per-operation toolpath visibility, `{"pocket-1": false}`: a hidden operation's moves are
    /// not drawn, the rest are. An id the job does not hold is refused, naming the ones it has.
    pub ops: Option<std::collections::BTreeMap<String, bool>>,
}

/// What `cam.view` returns: the state the viewport draws with, so a caller can assert the frame
/// it captured. `ops` is every operation the job holds with its effective visibility, whether it
/// was set by this call or an earlier one.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, JsonSchema)]
pub struct CamViewResult {
    pub toolpaths: bool,
    pub stock: bool,
    /// The machine drawn under the stock: table, work origin and travel envelope.
    pub table: bool,
    pub tool: bool,
    pub labels: bool,
    /// The face's region drawn: its loops, and the one the current operation targets.
    pub region: bool,
    /// The 4th axis's chuck drawn: its body and the jaws holding the blank.
    pub rotary: bool,
    /// The clearance sweep drawn: the padded envelopes `cam.verify` walks round the nose.
    pub envelope: bool,
    pub ops: std::collections::BTreeMap<String, bool>,
    /// Whether this call changed any of them.
    pub changed: bool,
}

/// What `cam.view.set` returns: the view asked for, with whatever the viewport's own limits
/// changed about it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamViewSetResult {
    /// The turn round the vertical now asked for, degrees, when the call named one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub yaw: Option<f64>,
    /// How far up off the table now asked for, degrees, when the call named one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pitch: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub zoom: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pan: Option<[f64; 2]>,
    /// Whether one of the values was outside the viewport's range and was clamped to it.
    pub clamped: bool,
}

/// The parameters of `cam.setup_sheet`: the printable page an operator stands at the machine
/// with.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamSetupSheetParams {
    /// Where to write the sheet. Omitted, the sheet is returned in the reply only. A path ending
    /// in `.html` writes the printable page; any other extension writes plain text.
    #[serde(default)]
    pub path: Option<String>,
    /// `html` (a printable A4 page) or `text` (a fixed-width page for a terminal or a text file).
    /// Omitted, it follows the path's extension, and is `text` when there is no path.
    #[serde(default)]
    pub format: Option<String>,
    /// Print what `cam.verify` finds, when it is asked for: the failures that stop a post and the
    /// warnings that do not, each with its operation, its move and what to do about it. Off by
    /// default, so a sheet printed without asking reads exactly as it always did.
    ///
    /// Naming a setup checks **that setup's program**, which is the program the page describes —
    /// the same `setup` selector `cam.verify` takes.
    #[serde(default)]
    pub verify: Option<bool>,
    /// Which setup's page to print: `a` or `b` (also `side_a` / `side_b`, or `0` / `1`), the same
    /// selector `cam.gcode.export` and `cam.verify` take.
    ///
    /// A two-sided job is two programs in two fixtures, and the sheet prints them as two pages of
    /// one sheet. That is still what an omitted `setup` does — one sheet covering both pages, for
    /// the operator who wants the whole job on one sheet of paper. Naming a side prints **that
    /// side's page alone**: the page an operator carries to the machine for one program, with the
    /// other program's operations, anchors and resume lines nowhere on it — a B page filed behind
    /// an A page is a page that gets read at the wrong fixture.
    ///
    /// A job with one setup has no side B, and asking for one is refused rather than printing an
    /// empty page.
    #[serde(default, deserialize_with = "setup_side_text")]
    pub setup: Option<String>,
}

/// The same selector [`setup_param`] reads, kept as text because that is what these commands have
/// always stored and what their replies echo (`cam.job` prints an operation's `setup` as `"b"`).
///
/// One vocabulary, widened in the reading only: `{"setup": 1}`, `{"setup": "b"}`, `{"setup":
/// "side_b"}` and `{"setup": "B"}` are the same side. `all` is read here and interpreted by the
/// one command it means anything to (`cam.gcode.export`, a rotary job's every index); everything
/// else that is not a letter or an index is refused in one sentence, before the command runs.
fn setup_side_text<'de, D>(d: D) -> std::result::Result<Option<String>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;
    match Option::<serde_json::Value>::deserialize(d)? {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(serde_json::Value::String(s)) => {
            let word = s.trim().to_ascii_lowercase();
            if word.is_empty() || word == "all" || setup_number(&word).is_some() {
                Ok(Some(word))
            } else {
                Err(D::Error::custom(format!("{SETUP_SPELLINGS}, not `{s}`")))
            }
        }
        Some(serde_json::Value::Number(n)) if n.as_u64().is_some_and(|i| i < 256) => Ok(Some(n.to_string())),
        Some(other) => Err(D::Error::custom(format!("{SETUP_SPELLINGS}, not {other}"))),
    }
}

/// What the program's own check found, as the setup sheet prints it: failures to fix before the
/// file goes to the machine, and warnings to read and decide about.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSheetCheckView {
    /// `cam.verify`'s verdict: the worst failure, or `OK` / `UNKNOWN`.
    pub verdict: String,
    /// **The lift the program was judged at, mm.** `0.0` is the program that cuts; a non-zero
    /// number is the air cut the page describes — the check was made of the moves the posted file
    /// contains, not of the cutting program it was planned from. A reader must never take a clean
    /// verdict here for a verdict on the program that cuts.
    #[serde(default)]
    pub lift_mm: f64,
    /// One line per **failure**: `kind · operation · move · at (x, y, z) · what and what to do`.
    pub failures: Vec<String>,
    /// One line per **warning**, in the same shape. These do not stop a post.
    pub warnings: Vec<String>,
}

/// What `cam.setup_sheet` returns: the sheet, its tables, and the text it printed.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSetupSheetResult {
    /// The job's name, as the sheet's title.
    pub name: String,
    /// `html` or `text`.
    pub format: String,
    /// Where the sheet was written, or `null` for a reply-only render.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
    /// Bytes written (0 for a reply-only render).
    pub bytes: u64,
    /// The sheet's content, the same numbers the page prints.
    pub sheet: CamSetupSheetView,
    /// The sheet as plain text, every line of it: what the operator reads and what an agent can
    /// assert against without parsing the page.
    pub text: Vec<String>,
}

/// The setup sheet's probing page: the routine the program runs before its first cut, in the
/// operator's language, so the job can be zeroed by hand if the automated routine is skipped.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamProbeSheetView {
    /// What the routine finds: `corner bottom_left`, `bore centre Ø12`, `rotary centre at A180`.
    pub label: String,
    /// Where the probe lives and how it gets into the collet: `T0 · hand-loaded · Ø3.175 tip`.
    pub probe: String,
    /// The probing feed, mm/min.
    pub feed: f64,
    /// The most one hit travels, mm.
    pub travel: f64,
    /// How far clear of the expected face the probe stands, mm.
    pub gap: f64,
    /// How wrong the current zero may be before the machine stops, mm: `travel - gap`.
    pub tolerance: f64,
    /// The one line that sets the zero, as the program writes it.
    pub zero_line: String,
    /// The steps, in order: the same sequence the program runs.
    pub steps: Vec<String>,
    /// What stops the routine and what to do about it.
    pub if_it_fails: Vec<String>,
}

/// The setup sheet's content: everything an operator has to know to run the job.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSetupSheetView {
    /// The job's name.
    pub job: String,
    /// What to do before the program runs, in order: the mounting, the macros to run at the
    /// console, the zero, and every index the program turns to. Empty for a job with nothing to
    /// say beyond the numbers below, which is every sheet that had no rotary and no probing.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub steps: Vec<String>,
    /// The machine's profile id and its descriptive name.
    pub machine: String,
    pub machine_name: String,
    /// The firmware the job was checked against (`community` or `stock`).
    pub firmware: String,
    /// The blank's material, as the planner names it.
    pub material: String,
    /// The blank, `[x, y, z]` mm.
    pub stock: [f64; 3],
    /// Where the part sits in the blank, mm (see [`CamStockView::part_offset`]).
    pub part_offset: [f64; 3],
    /// The part's own box, `[x, y, z]` mm.
    pub part_size: [f64; 3],
    /// The bed's own outline, `[x, y]` mm: the plate the blank is clamped to.
    pub bed: [f64; 2],
    /// Where the blank's centre sits on the bed, `[x, y]` mm from the plate's front-left corner.
    pub blank_xy: [f64; 2],
    /// How much of the blank hangs past each edge of the plate, mm, in `[-X, -Y, +X, +Y]` order.
    pub past_edges: [f64; 4],
    /// Material above the part a facing pass takes off, mm.
    pub allowance: f64,
    /// Where the work origin is, in words that match the program's coordinates.
    pub origin: String,
    /// The probing routine the program starts with, when the job has one: what the wireless probe
    /// finds, the steps in operator language, the one line that sets the zero, and what each
    /// controller error means. `None` is a job zeroed by hand, whose sheet reads as it always did.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub probe: Option<CamProbeSheetView>,
    /// The volumes the program is kept out of, with their names and extents: the operator has to
    /// put the real clamp somewhere near where the sheet says it is, and the numbers are in the
    /// blank's own frame — X and Y from its bottom-left corner, Z from its top face — so they can
    /// be measured with a rule. Empty for a job with nothing but the blank on the table.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub keepouts: Vec<CamSheetKeepOutView>,
    /// The **fixtures** the setup declares, in the blank's own frame: the vise jaws, parallels and
    /// clamp straps the check sweeps the whole tool stack against. Empty is a job that declares
    /// none. Printed beside the keep-outs because the operator measures both with the same rule.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub fixtures: Vec<CamSheetKeepOutView>,
    /// The cutters the pending plan proposes loading, in slot order — the list the operator takes
    /// to the rack. Empty for a job whose operations all fit the tools it already holds, and for
    /// any sheet printed without a plan on the table.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub loading: Vec<CamSheetLoadingView>,
    /// Which kind of thing zero is on: `stock_corner`, `face`, `hole`, `edge` or `feature`.
    pub origin_kind: String,
    /// The zero in the blank's own frame, mm: X and Y from its bottom-left corner, Z from its top
    /// face (negative into the blank) — the numbers an operator measures with a rule.
    pub origin_zero: [f64; 3],
    /// The drawing that goes with it: the machined face and its holes, and the zero with its axes.
    pub drawing: CamSheetDrawing,
    /// The clearance plane, mm above the blank's top.
    pub safe_z: f64,
    /// The retract plane at the end of an operation, mm above the blank's top.
    pub retract_z: f64,
    /// Where the program parks, mm above the blank's top.
    pub park_z: f64,
    /// The tool table, one row per ATC slot.
    pub tools: Vec<CamSheetToolView>,
    /// The operations, in the order the program runs them.
    pub operations: Vec<CamSheetOpView>,
    /// The zero's X/Y distance from each L-bracket anchor the machine has, in millimetres — the
    /// number the Carvera's own zero entry asks the operator to type, and which corner of the
    /// plate anchor 1 is for this setup. Empty on a machine whose profile publishes no anchor
    /// positions, and then the sheet says nothing about anchors rather than inventing them.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub anchors: Vec<CamSheetAnchorView>,
    /// The program's resume points: the file line to `goto` for each operation, read off the
    /// posted text. Empty only when the program could not be rendered at all, which the sheet
    /// says in words instead of printing an empty table.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub resume: Vec<CamSheetResumeView>,
    /// Why the resume table is empty, when it is: the post refused the job, or the job has no
    /// operation in this setup.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub resume_note: String,
    /// The lowest Z any operation reaches, mm.
    pub min_z: f64,
    /// The whole power-on estimate, as `1h 04m`.
    pub clock: Option<String>,
    /// What that clock is, in the machine's words: the acceleration and junction deviation
    /// the time was modelled with, where those came from, and what length ÷ feed would have
    /// said instead. A model of the planner, never a measurement.
    pub estimate_basis: Option<String>,
    /// What the planning and the machine said worth printing on the sheet.
    pub warnings: Vec<String>,
    /// **What this program leaves standing**: the job's own `skipped` list ([`CamJobView::skipped`]),
    /// for the side(s) this sheet prints, exactly as `cam.job` words it — the feature as an operator
    /// points at it, the planner's reason under it, the level's depth when the entry is about a
    /// level. Printed in a block of its own, per page, so a sheet carried to the machine cannot read
    /// as a program that cuts the whole part while the panels beside it say otherwise.
    ///
    /// **On by default, not behind a flag.** `verify` is a second opinion about the file that costs
    /// a check to obtain; this is a fact the job already carries, and a sheet is what the operator
    /// carries to the machine while the panel is what he leaves behind. A sheet that stayed quiet
    /// about a level the plan only partly cleared would be the one page in the shop that overstated
    /// the program. So there is no `skipped:` parameter to ask for it.
    ///
    /// Empty is a program whose plan named nothing it cannot cut — and then the page prints exactly
    /// as it did before this block existed, with no heading over an empty list.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skipped: Vec<crate::schema::cam_plan::CamPlanSkipView>,
    /// **What this program's own rows were measured to leave**, beside the promise they make.
    ///
    /// The audit `cam.plan` ran while proposing the row: the region it claimed, what its path swept
    /// and, in millimetres, the tallest material it left. The page prints the promise (`no ridge
    /// taller than 0.05 mm`) and, next to it, the count and ids of the rows that break it — because a
    /// page that states a promise and omits the breach teaches the operator to distrust both.
    ///
    /// Absent for a setup no plan has measured, and `rows_leaking` is 0 for a program whose rows all
    /// kept theirs: either way the page says only what it knows.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub residual: Option<CamSheetResidualView>,
    /// **The holding tabs this program leaves standing**, every one of them, with what removes it.
    ///
    /// A tab is a piece of the programme the operator has to act on *after* the machine stops, and
    /// a page that only said "4 tabs" left him counting them himself. Omitted when the job leaves
    /// none, so a sheet for a job with no release cut prints exactly as it used to.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tabs: Vec<CamSheetTabView>,
    /// **Which program lets the part go, and which carries the tabs until then** — one statement
    /// per sheet, computed from the job's own operations (see [`CamSheetReleaseView`]).
    ///
    /// Absent for a job whose programs cut no silhouette, which is every job that faces or pockets
    /// without parting anything off: such a page says nothing it does not know.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub release: Option<CamSheetReleaseView>,
    /// Set when the program posted from this job was an **air cut**: the sheet then says so at
    /// its top, in the same words as the program's own header, because the sheet and the SD card
    /// travel together and a lifted program must not be read as the one that cuts.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub air_cut: Option<CamAirCutView>,
    /// Set when the program posted from this job was written **over a failed check** with
    /// `force: true`: the verdict, how many failures were posted over, and the findings
    /// themselves. Present regardless of `verify`, because this is not a description of the
    /// check — it is a fact about the file the operator is holding, and it is the same fact the
    /// program's own header comment carries.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub post_override: Option<CamPostCheckView>,
    /// What `cam.verify` found, when the sheet was asked to print it. Present only then, so a
    /// sheet printed without asking reads exactly as it always did.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub check: Option<CamSheetCheckView>,
    /// Which setup the operations above belong to: `A` on a job with one setup, `A` of `B` when
    /// the job is cut on both sides, and the index letter on a rotary job. The page names it so a
    /// sheet lying beside a second sheet cannot be mistaken for the other one.
    pub setup: String,
    /// How many setups the job has. 1 for a one-sided job, 2 for a flip; on a rotary job, one per
    /// index.
    pub setup_count: u64,
    /// **What each program's cutting spends on material an earlier operation already removed**,
    /// measured from the job's own motion — one entry per setup, empty for a job with no program.
    /// Printed on the page as `WASTE`, because a number that only appears on request is a number
    /// nobody reads before he cuts.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub waste: Vec<crate::schema::cam_plan::CamPlanWasteView>,
    /// Side B's page, when the job is cut on both sides: which way to turn the blank, where to
    /// zero, and what the second program cuts.
    ///
    /// This page *is* the registration for the clamp route: the operator re-zeros X0 Y0 on the
    /// blank's new front-left corner as it now lies and Z on the new top face, and the sentence
    /// that says so is the only thing standing between the job and a second side cut in the air.
    /// A programmed probe routine carries its own expression for this setup.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub second: Option<CamSheetSideView>,
}

/// The setup sheet's second page: the blank turned over, and what the operator does about it.
///
/// Everything on this page is what a person standing at the machine needs: which way to turn the
/// blank, where the blank's corner is so X0 Y0 can be touched off it, which face Z0 is now on, and
/// what the second program cuts. Nothing on it needs pin hardware — the clamp route re-zeros and
/// the grid is right — and a job that *is* pinned says so and gives the pin ids instead.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetSideView {
    /// The second program's probing instructions in its own work frame.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub probe: Option<CamProbeSheetView>,
    /// `b`.
    pub setup: String,
    /// The blank's centre on the plate for this setup, `[x, y]` mm.
    pub blank_xy: [f64; 2],
    /// The blank's four corners on the plate, mm: where to set it down, and which corner is now
    /// the bottom-left one the program's X0 Y0 sits on.
    pub corners: [[f64; 2]; 4],
    /// The corner the program's X0 Y0 is on, in plate coordinates, mm.
    pub zero_corner: [f64; 2],
    /// The plate holes the blank is pinned on, by id. Empty on the clamp route.
    pub pins: Vec<String>,
    /// **The stock this side starts from, in the operator's words**: setup A's cut stock turned
    /// over by the flip, with its dimensions — the block the depths of this program were measured
    /// from, so a plate in the operator's hand can be checked against the page before the program
    /// runs. The same sentence `cam.plan` reports for this setup.
    pub stock: String,
    /// How the blank is turned over, in the plane's own words: `fold about the line through D3 and
    /// E3 — vertical on the plate, 90.0° from +X: the blank lands mirrored left-to-right, X mirrors
    /// and Y stays`. Derived from the **line** the placement turns about (the pins', when it names
    /// them; the blank's mid-line otherwise), never from `flip_axis` alone.
    pub flip: String,
    /// Where to touch off, in the operator's words.
    pub zero: String,
    /// What happens to Z, and what to do about it.
    pub z_note: String,
    /// The operations this program runs, in order.
    pub operations: Vec<CamSheetOpView>,
    /// The lowest Z the second program reaches, mm below the blank's top.
    pub deepest_z: f64,
    /// The second program's estimate, as `3m 12s`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clock: Option<String>,
    /// What the setup needs said: a thin pin wall, a blank that hangs past the plate.
    pub warnings: Vec<String>,
    /// The steps, in order, in the engine's own words.
    pub instructions: Vec<String>,
    /// The zero's distance from each anchor for **this** setup, mm: after the flip the operator
    /// re-zeroes by hand, and these are the numbers they type.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub anchors: Vec<CamSheetAnchorView>,
    /// The second program's resume points: line number → operation → tool, read off the posted
    /// text of side B's own program.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub resume: Vec<CamSheetResumeView>,
}

/// One L-bracket anchor, as the sheet prints it: where its corner is on the plate, which corner
/// that is, and the X/Y the controller's zero entry takes.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetAnchorView {
    /// The controller's number: 1 or 2.
    pub id: u32,
    /// Which corner of the plate it is, in words: `front-left`, `middle`.
    pub corner: String,
    /// The bracket's inside corner on the plate, mm from the plate's front-left corner.
    pub on_plate: [f64; 2],
    /// The number to type, mm: the work zero minus the anchor corner. Positive X is toward the
    /// plate's right edge, positive Y away from the operator — the controller adds it to the
    /// anchor position it holds.
    pub offset: [f64; 2],
    /// The whole row in one sentence, as the text page prints it.
    pub words: String,
}

/// **The rows of one program that leave material standing, and by how much.**
///
/// The residual audit's own numbers, gathered per page: how many rows were measured, how many kept
/// the promise they made, the tallest material anything left, and the leaking rows by id with their
/// heights. Printed beside the RESIDUAL sentence, so a sheet cannot state a promise that four of its
/// own rows break without saying so on the same page.
#[derive(Clone, Debug, Default, Serialize, JsonSchema)]
pub struct CamSheetResidualView {
    /// The height every row promises, mm — the audit's `residual_tolerance_mm`.
    pub tolerance_mm: f64,
    /// How many rows of this program were measured against the region each claims.
    pub rows_measured: u64,
    /// How many of those broke the promise somewhere inside their claim.
    pub rows_leaking: u64,
    /// The tallest material any measured row left inside its claim, mm above that row's floor.
    pub worst_mm: f64,
    /// The leaking rows, worst first: the ids an operator can find in `cam.plan`'s operations and
    /// the height each leaves.
    pub leaking: Vec<CamSheetResidualRowView>,
    /// The cell the rows were judged at, mm: the plan map's own pitch.
    pub map_cell_mm: f64,
    /// The finer cell the same rows were also read at, mm — `0` when the two pitches were the same.
    pub fine_cell_mm: f64,
    /// How many rows the finer read would fail although they keep their claim at the map's cell.
    pub rows_failing_the_finer_read: u64,
    /// Places thinner than the map's own cell over the whole program: how many, and how much ground.
    pub subcell_places: u64,
    pub subcell_mm2: f64,
    /// The thickest of them, mm past the cutter's own edge: a mark on the part, not a column.
    pub subcell_past_edge_mm: f64,
}

/// One row of a program that leaves material standing inside the region it claims.
#[derive(Clone, Debug, Default, Serialize, JsonSchema)]
pub struct CamSheetResidualRowView {
    /// The operation's id, as the plan and the toolpaths table word it.
    pub id: String,
    /// The tallest material this row's own path left standing, mm above its floor.
    pub worst_mm: f64,
    /// The tallest material no pass of this row's cutter could take, mm — a corner or a passage,
    /// named on the row with its width and the tool that would enter it.
    pub limitation_mm: f64,
}

/// **One holding tab, as the setup sheet lists it**: where it is, how big, and what removes it.
///
/// The page is what goes to the machine. A release cut leaves bridges of material standing, and
/// the only thing that takes them off is the operator — so each one is listed with its own numbers
/// and with the sentence that says what it is waiting for.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetTabView {
    /// Which setup's program leaves it: `A`, `B`, …
    pub setup: String,
    /// The operation that leaves it standing (`plan-4-contour`).
    pub operation: String,
    /// How many tabs that operation leaves, and this tab's place among them, counting from 1.
    pub number: u64,
    pub count: u64,
    /// Where its middle sits round the wall, as a bearing: `90° round the profile from the loop's
    /// first point`.
    pub degree: f64,
    /// Width along the wall, mm.
    pub width: f64,
    /// Thickness left above the cut floor, mm.
    pub height: f64,
    /// The Z the cutter lifts to across the tab, mm in the stock frame: the row's floor plus the
    /// tab's height.
    pub top_z: f64,
    /// **What removes it**, in one sentence: the operator, after this program, or the operation of
    /// a later setup that takes it off deliberately.
    pub removes: String,
}

/// **Which program lets the part go**, and which one carries the tabs that hold it until then.
///
/// A two-setup job is two programs on one block, and the fact an operator cannot infer from either
/// page alone is which of them frees the part. A page that listed side A's tabs and left side B's
/// cut unmentioned reads as two independent programs; in the shop they are one sequence, and the
/// block may only be turned over once the side carrying the tabs has run. This is that statement,
/// computed from the job's own operations, so the page and the programs cannot disagree.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetReleaseView {
    /// The side whose program makes the cut that lets the part go: `a`, `b`, …. Empty when this
    /// job's programs cut no silhouette at all and nothing is released.
    pub setup: String,
    /// The operation of that program (`b-plan-12-contour`).
    pub operation: String,
    /// How many holding tabs that last cut leaves, if any: nonzero means the part is still attached
    /// after it and is cut free by hand, not by the machine.
    pub tabs: u64,
    /// Every side that cuts the part's profile, in the order the job runs them, one line each:
    /// `side a · `plan-8-contour` · leaves 4 × 6.0 mm tabs 1.50 mm high`.
    pub sides: Vec<String>,
    /// The statement, in the operator's words: which program releases the part, which carries the
    /// tabs while it is still held, and in which order they run.
    pub words: String,
}

/// One row of the resume table: the line an operator's `goto` lands on, and what runs from there.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetResumeView {
    /// The line number as a text editor counts it, from 1 at the file's first line. `0` when the
    /// posted program carries no marker for this operation, which the row says in words.
    pub line: u64,
    /// The operation that starts there.
    pub op: String,
    /// The cutter's ATC slot (`T3`), or `-` when the operation names no tool.
    pub tool: String,
    /// The whole row in one sentence.
    pub words: String,
}

/// One keep-out as the setup sheet prints it: its name, its shape, and the extents an operator
/// measures the real clamp against.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetKeepOutView {
    /// The operator's own name for it.
    pub name: String,
    /// What it is in a phrase: `box`, `Ø8.00 mm cylinder`, `body (resolved to its box)`.
    pub shape: String,
    /// The lower corner in the blank's own frame, mm: X and Y from its bottom-left corner, Z from
    /// its top face (negative into the blank).
    pub from: [f64; 3],
    /// The upper corner in the same frame, mm.
    pub to: [f64; 3],
    /// The clearance held around it, mm.
    pub margin: f64,
    /// The whole row in one sentence, as the text page prints it.
    pub words: String,
}

/// One cutter the pending plan proposes **loading** into the rack, as the setup sheet prints it:
/// the pocket to put it in, what to take out of the library, which operations would run on it, and
/// what loading it buys.
///
/// The sheet carries this list because the program is only honest if the rack matches it: an
/// operation planned on a cutter the machine does not hold is a program that stops at the first
/// `T` word. Empty for a job whose operations all fit the tools it already has, and for a sheet
/// printed with no plan on the table.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamSheetLoadingView {
    /// The ATC pocket to put it in: a free one, never one a mounted cutter already holds.
    pub slot: i64,
    /// The library tool's id, as the operator finds it in the library
    /// (`o-flute-bits/spiral-o-6-22mm-bright`).
    pub library_id: String,
    /// The library tool's name, as the sheet prints it.
    pub name: String,
    /// Cutting diameter, mm.
    pub diameter: f64,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill`.
    pub kind: String,
    /// The ids of the proposed operations that would run on it (`cam.plan` → `ops[].id`).
    pub cuts: Vec<String>,
    /// What loading it buys, in one sentence.
    pub why: String,
}

/// One row of the setup sheet's tool table.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetToolView {
    pub flex: CamMountView,
    /// The ATC pocket, `T1`..`T6`.
    pub slot: i64,
    /// The tool's name (the library's, or `T<slot>`).
    pub name: String,
    /// `flat`, `ball`, `drill`, …
    pub kind: String,
    /// Cutting diameter, mm.
    pub diameter: f64,
    /// Flute count, as the job states it.
    pub flutes: u64,
    /// The shank's diameter the collet grips, mm.
    pub shank: f64,
    /// The quick-change collet, `S2` → 2, or `null` when this machine does not change collets.
    pub collet: Option<u64>,
    /// The collet's bore, mm.
    pub collet_dia: Option<f64>,
    pub rpm: f64,
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// Plunge feed, mm/min.
    pub plunge: f64,
    pub stepdown: f64,
    pub stepover: f64,
    /// The library tool it is, when it came from the library.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub library: Option<String>,
    /// The material preset its numbers came from.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// **What the program commands for this tool**, read off the operations that run it, and
    /// present only where that differs from the preset row above.
    ///
    /// The row is the rack's preset: the library's numbers for the material, which is what the
    /// cutter is rated for — not necessarily what this job dials. Where an operation states its
    /// own, the program's `M3 S` and `F` words carry that instead, and a sheet that printed only
    /// the preset sends the operator to the spindle-override switch. The renderings headline the
    /// figures below and name the preset under them.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub program: Option<CamSheetToolProgramView>,
    /// What the machine says about it (a manual change, a dropped collet index).
    pub notes: Vec<String>,
    /// This cutter is fitted by hand, not fetched from the ATC: the program posts no `M6` for it
    /// and measures no tool length for it.
    pub hand_loaded: bool,
    /// This cutter is outside the ATC rack: the program's `M6` stops the machine and the operator
    /// fits it by hand there. The rack never fetches it, but it is measured at that stop.
    pub manual_change: bool,
}

/// The numbers the **program** commands for one tool, read off the operations that run it.
///
/// This is the tool block's answer to "what do I dial?": the preset row above it is the rack's
/// recommendation for the material, and this is what the `M3 S` and `F` words in the file on the
/// card actually say. Every figure is a string because a tool run by two operations at two speeds
/// has no single number: it is `688–714`, lowest to highest, which is what a reader can compare
/// against the row's preset at a glance.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetToolProgramView {
    /// Spindle speed, `688` or `688–714` where the operations disagree.
    pub rpm: String,
    /// Cutting feed, mm/min, in the same shape.
    pub feed: String,
    /// Plunge feed, mm/min, in the same shape.
    pub plunge: String,
    /// How many of the job's operations run this tool.
    pub operations: u64,
    /// The sentence printed under the row, naming both sets of figures so neither can be read as
    /// the other: `T1 — the rack's preset is rpm 5892, feed 637, plunge 516; this program commands
    /// 688–714 rpm, feed 547–551, plunge 673–675 over 2 operations`.
    pub words: String,
}

/// The drawing on the sheet: the face the job machines, its holes, and where zero is on it.
///
/// Every number is in the blank's own frame (X from its left edge, Y from its front edge), which
/// is the frame the rest of the page prints, so the picture and the sentences cannot disagree.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetDrawing {
    /// The blank, `[x, y]` mm: the drawing's sheet.
    pub size: [f64; 2],
    /// The machined face's boundary loops, closed, each `[[x, y], …]` mm. Loop 1 is the outline;
    /// the others are the openings inside it, so a hole is drawn as a hole.
    pub loops: Vec<Vec<[f64; 2]>>,
    /// Where zero is, `[x, y]` mm in the same frame.
    pub zero: [f64; 2],
    /// Where zero is, in the words printed under the drawing.
    pub label: String,
    /// Whether zero is a point of the part (a face, hole, edge or feature) rather than a corner of
    /// the blank — which is what the drawing's marker distinguishes.
    pub on_the_part: bool,
}

/// One row of the setup sheet's operation list.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamSheetOpView {
    /// Its place in the run order, counting from 1.
    pub order: u64,
    pub id: String,
    /// `face`, `pocket`, `adaptive`, `contour`, `drill` or `bore`.
    pub op: String,
    /// The ATC slot it runs in.
    pub slot: i64,
    /// The face of the body it is planned on.
    pub face: u64,
    /// How far below the blank's top it cuts, mm (positive).
    pub depth: f64,
    pub rpm: f64,
    pub feed: f64,
    pub plunge: f64,
    pub stepdown: f64,
    pub stepover: f64,
    /// Material left on the wall for a finishing pass, mm.
    pub stock_to_leave: f64,
    /// Holes a `drill` or `bore` cuts, when it cuts any: `4 × Ø3.175 mm`, off the face's own holes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub holes: Option<String>,
    /// The plate holes this operation drills, by the id printed on the machine's table — the same
    /// ids the operator reads off the bed, so a mounting hole can be found on the plate and in the
    /// program by one name. Empty for an operation that drills the part.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bed_holes: Vec<CamBedHoleView>,
    /// Why the operation is in the program, in the words `cam.plan` proposed it with. Absent when
    /// nobody gave a reason (a hand-built operation), never invented here.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// The estimated time, as `1m 04s`.
    pub clock: String,
    /// What the operation's passes are, against the cutter's rotation: `climb`, `conventional`,
    /// or `mixed (forced at pass 3, 12.4–18.0 mm)` where the geometry overrules what was asked.
    ///
    /// Absent for `drill`, which cuts no wall. This is the line the operator reads at the machine:
    /// on a part with an outside profile and an inside pocket it is the only place the two can be
    /// told apart, and on a part where one span had to go the other way it is where that is said.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub direction: Option<String>,
    /// The `M` word this operation turns at (`M3`/`M4`), so the sheet can be read against the
    /// machine's spindle-override switch and the program's own `M` line.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spindle: Option<String>,
    /// What keeps this operation cool: `air`, `vacuum`, `auto_vacuum` or `external`. Absent for an
    /// operation that asked for nothing and runs dry — which is what every operation did before
    /// this field existed, and what most of them still do.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coolant: Option<String>,
    /// Where geometry forced a span to go the other way, one sentence each, with the number that
    /// forces it. Empty unless something was forced.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub direction_forced: Vec<String>,
    /// **What the operation has to say about the cut it planned**, one sentence each: the same
    /// notes `cam.job` carries for the row, printed here because the sheet is what goes to the
    /// machine and a cut that was changed to make it postable must not say so only in an API reply.
    ///
    /// The case this exists for is a loop split at a step in the part's surface: the row cuts
    /// several segments at several depths, and their joins are in this list, by coordinate, with
    /// the length and depth of the segment each one bounds. Empty — and absent from the reply —
    /// for an operation with nothing to report, which is every operation whose plan is exactly
    /// what it asked for.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

// ---------------------------------------------------------------------------------------------
// `cam.flip.plan`: can this blank be turned over, and where does each side cut?
// ---------------------------------------------------------------------------------------------

/// The parameters of `cam.flip.plan`.
///
/// Every number has a default taken from the job, so the call an operator makes is the call an
/// agent makes: `cam.flip.plan {}` on a 160 mm two-sided job plans both sides on the plate it
/// is actually clamped to.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamFlipPlanParams {
    /// The two pins to register the blank on: plate holes by id (`["P1", "F5"]`), or two positions
    /// the operator defines in the plate's frame (`[{"x": 98, "y": 76}, {"x": 262, "y": 164}]`).
    /// Omitted sweeps every pair of holes the plate has, and reports each one with why it was
    /// accepted or refused.
    pub pins: Option<CamFlipPinsParam>,
    /// The blank's X and Y size, mm (default: the job's stock).
    pub blank: Option<[f64; 2]>,
    /// The part's own cut radius, mm — the distance from the blank's centre a pin has to clear
    /// (default: half the part's larger side, from the job).
    pub part_radius: Option<f64>,
    /// The radius of the cutter that will run around the part, mm (default: the widest job tool).
    pub tool_radius: Option<f64>,
    /// The pin's diameter, mm (default: the plate holes' own bore, 5.5 on a Carvera).
    pub pin_diameter: Option<f64>,
    /// Consider only the plate's `dowel` holes, which is the sweep an operator drilling
    /// nothing would run. Off by default: the pair that works for a big blank is usually two
    /// ordinary tapped holes.
    pub dowels_only: bool,
    /// Treat the pin wall (`pin_d/2 + 4` mm from every blank edge) as a refusal rather than a
    /// warning. Off by default, because a thin wall is a hole an operator can still drill, and
    /// the number he needs is the warning's.
    pub strict: bool,
    /// How many candidate pairs to list (default 200; 0 lists every one). The reply's
    /// `pairs_considered` always counts every pair looked at, so a short list is never a silent
    /// "no".
    pub limit: Option<u64>,
    /// Which of the blank's own mid-lines the manual flip turns it about: `x` (default,
    /// front-to-back, Y mirrors) or `y`.
    pub flip_axis: Option<String>,
    /// How much of the blank must stay on the plate, mm (default 0).
    pub margin: Option<f64>,
    /// The shortest pin span that still makes a stable axis, mm (default 40).
    pub min_span: Option<f64>,
    /// The radial play each pin's hole gives the blank, mm (default 0.05 — a drilled and reamed
    /// dowel fit). It is what the registration's residual error is priced from, so a job that
    /// needs a finer second side can state the fit it actually has.
    pub pin_clearance: Option<f64>,
}

/// What `cam.flip.plan` answers: where the blank sits for each side, and every candidate pair
/// with the reason it was accepted or refused.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipPlanResult {
    /// The plate, `[x, y]` mm: the frame every coordinate in the reply is in.
    pub plate: [f64; 2],
    /// The blank, `[x, y]` mm.
    pub blank: [f64; 2],
    /// The blank's thickness, mm — how far the turned-over blank's top face is from the plate.
    pub thickness: f64,
    /// The part's cut radius used, mm.
    pub part_radius: f64,
    /// The cutter radius used, mm.
    pub tool_radius: f64,
    /// The distance a pin has to keep from the blank's centre: `part_radius + tool_radius`.
    pub clearance: f64,
    /// The pin diameter used, mm.
    pub pin_diameter: f64,
    /// The two setups, A then B: where each blank is, its corners, its pins, its transform.
    pub setups: Vec<CamFlipSetupView>,
    /// Every pair of holes the sweep looked at, in the order it looked at them, each with its
    /// verdict. A refusal is never silent: `why` says what stopped it, with the numbers.
    pub pairs: Vec<CamFlipPairView>,
    /// How many pairs were considered (not how many are listed).
    pub pairs_considered: u64,
    /// How many of them can flip this blank.
    pub pairs_accepted: u64,
    /// The refusals, grouped: the sentence and how many pairs it covered. This is what makes a
    /// sweep of two thousand pairs readable.
    pub refusals: Vec<CamFlipReasonView>,
    /// **A registration the operator can define himself**, when no pair of the plate's holes is
    /// one: two positions in the blank's frame, on the plate, that a pair of pins in a fixture
    /// holds the blank on. It is a full verdict like a plate pair's — accepted or refused with its
    /// reasons, its pin wall, and what the registration is worth — because a position nobody can
    /// drill is no better than a hole nobody can reach. Absent when the plate already has a pair,
    /// or when the caller named the pins himself.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub defined: Option<CamFlipPairView>,
    /// What the operator should do, in order, in the engine's own words.
    pub advice: Vec<String>,
    /// What stops there being a plan at all (no plate holes, a blank bigger than the plate).
    pub problems: Vec<String>,
}

/// One setup of a flip plan.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipSetupView {
    /// `a` or `b`.
    pub setup: String,
    /// Whether this is the turned-over blank.
    pub flip: bool,
    /// The blank's centre on the plate, `[x, y]` mm.
    pub blank_xy: [f64; 2],
    /// The blank's four corners on the plate, mm, from its bottom-left corner anticlockwise as
    /// seen from above.
    pub corners: [[f64; 2]; 4],
    /// The pins, in plate coordinates and in the blank's own.
    pub pins: Vec<CamFlipPinView>,
    /// What this registration is worth, when the setup is pinned: the span, the fit's clearance and
    /// the worst error a point on the part can land with. Absent on the clamp route, where there is
    /// no registration to price — the origin is touched by hand and nothing measures it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub registration: Option<CamFlipRegistrationView>,
    /// The transform that takes side A's plate geometry to side B's.
    pub transform: CamFlipTransformView,
    /// The lowest Z the job's operations for this side reach, mm in the blank frame. Absent when
    /// the job has no operation on this side yet — not zero, which would read as a cut.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub deepest_z: Option<f64>,
    /// The operations that run in this setup, by id.
    pub operations: Vec<String>,
    /// What stops this setup: a pin outside the blank, a blank off the plate, a pin in the cut.
    pub problems: Vec<String>,
    /// What is worth saying but does not stop it: a thin pin wall, a blank that overhangs.
    pub warnings: Vec<String>,
    /// What the operator does at the machine, in order.
    pub instructions: Vec<String>,
}

/// One pin of a setup.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipPinView {
    /// The plate hole's id (`P1`).
    pub id: String,
    /// Where it is on the plate, `[x, y]` mm.
    pub at: [f64; 2],
    /// Where it is in the blank's own frame, `[x, y]` mm from the blank's bottom-left corner:
    /// the registration hole an operation drills in side A.
    pub in_blank: [f64; 2],
}

/// The transform between the two sides, as numbers and as words.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipTransformView {
    /// `reflection` (the blank is turned about the line through two pins) or `rotation` (about
    /// the blank's own mid-line, for a blank held by clamps and re-zeroed by hand).
    pub kind: String,
    /// A point on the axis, `[x, y]` mm on the plate.
    pub axis_from: [f64; 2],
    /// A second point on the axis, `[x, y]` mm on the plate.
    pub axis_to: [f64; 2],
    /// The axis's angle, degrees anticlockwise from +X.
    pub angle_deg: f64,
    /// The 2D affine transform, row-major: `x' = m[0][0]·x + m[0][1]·y + m[0][2]`, and the same
    /// for y in row 1. Applying it twice is the identity.
    pub matrix: [[f64; 3]; 3],
    /// What happens to Z, in words: the blank is inverted, its top face is the old bottom face.
    pub z: String,
}

/// One candidate pin pair, and what became of it.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipPairView {
    /// The two pins: a plate hole's id (`P3`), or, for a registration the operator defines, the
    /// position itself as `(98.0, 238.0)`.
    pub pins: [String; 2],
    /// Where the pins come from: `plate` (two holes of the machine's own plate) or `defined` (two
    /// positions in the plate's frame — the operator's fixture, a sub-plate or a spoilboard).
    pub kind: String,
    /// How far apart they are, mm.
    pub span: f64,
    /// The line's angle, degrees anticlockwise from +X.
    pub angle_deg: f64,
    /// Whether both holes are flagged `dowel` on the plate.
    pub dowels: bool,
    /// Whether this pair can flip the blank.
    pub accepted: bool,
    /// The blank's centre for side A, `[x, y]` mm, when the pair is accepted — the pair's legal
    /// placement that leaves the thickest pin wall, which is the same centre `wall_xy` names and
    /// the one `setups[0].blank_xy`, the advice's corner and `pins[].in_blank` are all read at.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blank_xy: Option<[f64; 2]>,
    /// The blank's centre after the flip, `[x, y]` mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flipped_xy: Option<[f64; 2]>,
    /// How many legal blank centres the sweep found for this pair.
    pub placements: u64,
    /// The thickest pin wall this pair's **legal placements** can give, mm: the smaller of the two
    /// pins' `in_blank` distances to the blank's edge, maximised over every centre the sweep
    /// accepted. It is the number the registration verdict is reached from, and it is the wall at
    /// `blank_xy` — the placement the plan reports. Below `pin_diameter/2 + 4 mm` the pair is not a
    /// registration even though the blank fits.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wall_mm: Option<f64>,
    /// The blank centre that achieves `wall_mm`, `[x, y]` mm — where to place the blank if this
    /// pair is the one being used. The same centre `blank_xy` reports.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wall_xy: Option<[f64; 2]>,
    /// One line saying what the verdict was and why, with the arithmetic in it.
    pub why: String,
    /// Every constraint the pair breaks, each with its numbers.
    pub problems: Vec<String>,
    /// What the pair does that is legal but worth knowing: a thin pin wall, a tight margin.
    pub warnings: Vec<String>,
    /// What the registration is worth when the pair is accepted: its span, the fit's play and the
    /// worst error a point on the part can land with. Absent on a refused pair, which registers
    /// nothing to price.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub registration: Option<CamFlipRegistrationView>,
}

/// One group of refusals, and how many pairs it covers.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipReasonView {
    /// The sentence every pair in the group was refused with.
    pub why: String,
    /// How many pairs it covered.
    pub pairs: u64,
}

/// **What a registration is worth**: how far a point on the part can be from where side A cut it,
/// once the blank is dropped back onto its two pins.
///
/// The flip is exact only if the pins are. Each pin stands in a hole with `pin_clearance` mm of
/// radial play, so the blank can slide by that much and — because the two holes are a lever arm
/// `span` apart — turn about them by about `2·clearance / span` radians. A point `reach` mm from
/// the pins' midpoint therefore lands up to `clearance + reach · 2·clearance / span` mm away from
/// its side-A position. Every term is printed, so a job whose tolerance this misses can be fixed by
/// a longer span or a tighter hole rather than by guessing.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamFlipRegistrationView {
    /// The distance between the two pins, mm.
    pub span: f64,
    /// The radial play each pin's hole gives the blank, mm — the fit's own number, stated by the
    /// caller or defaulted.
    pub pin_clearance: f64,
    /// The angle the blank can turn about the pins, degrees: `2·clearance / span`.
    pub angular_deg: f64,
    /// The distance from the pins' midpoint to the furthest material the part springs from it, mm
    /// — the blank's centre's distance plus the part's own cut radius.
    pub reach: f64,
    /// The worst error any point on the part can land with, mm.
    pub across_part_mm: f64,
    /// The arithmetic in one sentence, for the page and the reply.
    pub sentence: String,
}

/// A blank that was never given a shape is the flat box every job had.
fn box_shape() -> String {
    "box".to_string()
}

/// Whether the blank is the historic flat box, so the view writes no shape field at all.
fn is_box_shape(v: &str) -> bool {
    v == "box"
}

/// Whether a rotary view's blank is hung on the axis, so it writes no `centre`.
fn is_centred_pair(v: &[f64; 2]) -> bool {
    v[0] == 0.0 && v[1] == 0.0
}

// ── Machinability ──────────────────────────────────────────────────────────────

/// The parameters of `cam.machinability`: the resolution the surface checks read the part at,
/// and the wall thickness below which a wall is worth telling the operator about.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamMachinabilityParams {
    /// The cell the part is sampled at for the checks that scan its surface, mm (default
    /// 0.20). Coarser is faster and blunter: a feature is measured to about a cell.
    pub cell_mm: Option<f64>,
    /// Walls thinner than this are reported, mm (default 0.80). The number used is printed in
    /// the reply, so a finding never quotes a threshold it did not apply.
    pub wall_mm: Option<f64>,
    /// The deepest a pocket or hole may be before its depth is measured against the rack's
    /// flute lengths, mm (default 0.50). Shallower excavations are a facing skim, not a pocket.
    pub min_depth_mm: Option<f64>,
}

/// What `cam.machinability` answers: every finding, the checks that produced them (including
/// the ones that were skipped and why), and the rack the rules were applied against.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamMachinabilityResult {
    /// The verdict in one sentence, for the block at the top of the Manufacture panel: `ready`
    /// when nothing was found, otherwise `the rack cannot cut this part` with the count.
    pub verdict: String,
    /// `ready`, `attention` or `cannot_cut`.
    pub status: String,
    /// The findings, worst first: each names the measurement, the rule, the cutter that would
    /// do it and what to change.
    pub findings: Vec<CamMachFinding>,
    /// Every check that ran, and every check that did not with the reason.
    pub checks: Vec<CamMachCheck>,
    /// The rack the checks were held against, as the job's own pockets describe it.
    pub rack: Vec<CamMachRack>,
    /// The numbers the checks were run with, as applied (not as asked for).
    pub cell_mm: f64,
    pub wall_mm: f64,
    pub min_depth_mm: f64,
    /// How long the whole command took, ms — the cost of asking on open.
    pub elapsed_ms: f64,
}

/// One thing the part needs that the rack cannot give it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamMachFinding {
    /// What kind of requirement: `corner`, `reach`, `narrow`, `wall`, `stock`, `degenerate`,
    /// `undercut`.
    pub kind: String,
    /// `failure` when the rack cannot cut the part as drawn, `warning` when it can but the
    /// operator should know what it costs.
    pub severity: String,
    /// Where, **in the part's own coordinates**, mm: the model frame the design is drawn in.
    #[serde(rename = "where")]
    pub at: Vec<f64>,
    /// The measurement this finding is: `a 2.00 mm wide floor, 15.08 mm below the stock top`.
    pub measured: String,
    /// The rule it was held to, in words, with the rack's own numbers.
    pub rule: String,
    /// The cutter that would satisfy it, when a cutter is what it takes.
    pub cutter_that_would_do_it: Option<String>,
    /// What to change or buy, in one sentence.
    pub suggestion: String,
}

/// One check: whether it ran, and what it found or why it could not.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamMachCheck {
    /// The check's name: `corner`, `reach`, `narrow`, `wall`, `stock`, `degenerate`, `undercut`.
    pub check: String,
    /// How many findings it produced.
    pub findings: usize,
    /// What it looked at, in one line: `4 pocket floors and 3 islands`.
    pub looked_at: String,
    /// Why it did not run, when it did not. A skipped check says so rather than answering zero.
    pub skipped: Option<String>,
}

/// Whether this flag is `false`, so serde leaves it out of a reply it does not have to print.
fn is_false(v: &bool) -> bool {
    !*v
}

/// One cutter of the rack, as the checks read it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamMachRack {
    /// The ATC pocket.
    pub number: i64,
    /// What the rack calls it.
    pub name: String,
    /// Cutting diameter, mm.
    pub diameter: f64,
    /// Usable flute length, mm, as the rack states it (`None` when nobody did).
    pub flute_mm: Option<f64>,
    /// Overall length, tip to the end of the shank, mm, as the rack states it.
    pub overall_mm: Option<f64>,
    /// The radius at the cutter's corner, mm: 0 for a square corner, the radius for a ball nose.
    pub corner_mm: f64,
    /// The narrowest internal corner this cutter can leave, mm: its own radius, raised to its
    /// corner radius for a bull or ball nose.
    pub corner_reach_mm: f64,
}

// Transient calibration and fixture contracts. Never part of the design format.

#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ProbeSolveParams {
    pub kind: String,
    pub tip: f64,
    pub tolerance: f64,
    pub corner: Option<String>,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub z: Option<f64>,
    pub bottom: Option<f64>,
    pub nominal: Option<f64>,
    pub hits: Option<[f64; 4]>,
    pub search: Option<[f64; 4]>,
    pub points: Option<[[f64; 2]; 4]>,
    pub edge: Option<Vec<[f64; 2]>>,
    pub rotary: Option<Vec<[f64; 3]>>,
    pub half_size: Option<[f64; 2]>,
    pub reference: Option<[f64; 2]>,
    pub dialect: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ProbeContact {
    pub at: [f64; 3],
    pub axis: String,
    pub direction: i8,
    pub a: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ProbePlanParams {
    pub dialect: String,
    pub mode: String,
    pub slot: Option<i64>,
    pub contacts: Vec<ProbeContact>,
    pub clearance: f64,
    pub top_z: f64,
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub gap: f64,
    pub travel: f64,
    pub uncertainty: f64,
    pub overtravel: f64,
    pub stopping: f64,
    pub search_feed: f64,
    pub precision_feed: f64,
    pub radius: f64,
    pub corridors_confirmed: bool,
    pub stock_g38_confirmed: Option<bool>,
    pub chuck_face_x: Option<f64>,
    pub assembly_radius: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FixtureSuggestParams {
    /// free, existing, plate_holes or t_slots.
    pub source: Option<String>,
    /// current or all.
    pub scope: Option<String>,
    pub setup: Option<u8>,
    /// Explicit T-slot mounting positions in stock coordinates.
    pub t_slots: Option<Vec<[f64; 2]>>,
    /// Clamp footprint X, Y and height above stock, mm.
    pub size: Option<[f64; 3]>,
    pub margin: Option<f64>,
    /// Outside contour operation to optimise.
    pub id: Option<String>,
    pub tabs: Option<CamTabsParam>,
    /// Additional forbidden boundary intervals in mm.
    pub forbidden: Option<Vec<[f64; 2]>>,
    /// keep through all setups or release on last setup.
    pub retention: Option<String>,
}

#[derive(Serialize, JsonSchema)]
pub struct ProbePlanReply {
    pub mode: String,
    pub manifest: serde_json::Value,
    pub gcode: String,
    pub readback: String,
}

#[derive(Serialize, JsonSchema)]
pub struct ProbeSolveReply {
    pub status: String,
    pub result: Option<serde_json::Value>,
    pub reason: Option<String>,
    pub max_error: Option<f64>,
    pub adjustment: Option<String>,
}

#[derive(Serialize, JsonSchema)]
pub struct FixtureSuggestReply {
    pub candidates: Vec<serde_json::Value>,
    pub tabs: Vec<serde_json::Value>,
    pub setups: Vec<u8>,
}
