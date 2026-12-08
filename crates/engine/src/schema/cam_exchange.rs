//! Contracts for the CAM exchange commands in `cmd/cam_exchange.rs`.
//!
//! The exchange is the app's side of the file boundary with the CAM toolchain: the app
//! writes a standard file (DXF today), an independent program reads it, and the toolpath it
//! writes back is read as JSON. Nothing here names a SolidCraft type, and nothing on the CAM
//! side is linked in: `cam.exchange.plan` starts a program and `cam.exchange.watch` writes a
//! page that plays what it produced.
//!
//! Every path in these results is an absolute path on this machine (or a virtual one in the
//! browser, where the toolchain cannot run at all). A result carries no geometry in the
//! design's coordinates: the drawing is the contract, and the toolpath is in the CAM frame
//! of `toolpath.json` (X and Y centred on the stock, Z = 0 at its top, cutting negative).

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// A face, as the selection names it: the body and the face's index in that body's own face
/// order. Whether the face can be machined is checked by the handler, which has the design.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ExchangeFace {
    /// The body's name, as the browser shows it.
    pub body: String,
    /// The face's index in the body's face order.
    pub index: u64,
}

/// The parameters of `cam.exchange.export`: which body to write, and where.
///
/// Every field is optional, so the command runs from a ribbon button with no dialog: with no
/// `body` the selection decides, and the drawing lands in the exchange folder under the
/// body's own name.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ExchangeExportParams {
    /// The body to write. Defaults to the selected body, or the only body in the design.
    #[serde(default)]
    pub body: Option<String>,
    /// The face to write the boundary of, instead of the body's highest up-facing face.
    #[serde(default)]
    pub face: Option<ExchangeFace>,
    /// Where to write the `.dxf`. Defaults to the exchange folder for this body.
    #[serde(default)]
    pub path: Option<String>,
    /// Chord tolerance for curves that are not circles or lines, mm.
    #[serde(default)]
    pub tolerance: Option<f64>,
}

/// What `cam.exchange.export` wrote.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ExchangeExportResult {
    /// The `.dxf` that now holds the drawing.
    pub path: String,
    /// The body it was written from.
    pub body: String,
    /// The face's index in that body's face order.
    pub face: u64,
    /// The height of the face above the world origin, mm: the plane a 2.5D job cuts down from.
    pub plane_z: f64,
    /// Closed loops in the drawing: one outline and its holes.
    pub loops: u64,
    /// How many of those loops are holes (everything but the outer one).
    pub holes: u64,
    /// DXF entities written: one bulged `LWPOLYLINE` per boundary loop, which is how the tag's
    /// writer draws a loop (the campaign's split it into a `LINE`/`ARC` per piece). Equal to
    /// [`loops`](Self::loops) unless a loop could not be drawn as one polyline.
    pub entities: u64,
    /// The size of the file, bytes.
    pub bytes: u64,
    /// The drawing's extents in world millimetres, `[min x, min y, max x, max y]`.
    pub bounds: [f64; 4],
    /// Boundary chains of the face that did not close, and so are not in the drawing.
    pub open_chains: u64,
}

/// The parameters of `cam.exchange.plan`: run the CAM toolchain on a drawing.
///
/// With no `dxf` the body named by `body` (or the selection) is exported first, so one call
/// goes from a selected body to a toolpath and a program. Everything the toolchain needs
/// that is not in the drawing — material, cutter, stock — is optional and left to the
/// toolchain's own defaults when it is not given.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ExchangePlanParams {
    /// The drawing to plan. Defaults to exporting the selected body first.
    #[serde(default)]
    pub dxf: Option<String>,
    /// The body to export when there is no `dxf`.
    #[serde(default)]
    pub body: Option<String>,
    /// The folder the job is written in. Defaults to the exchange folder for the drawing's name.
    #[serde(default)]
    pub out_dir: Option<String>,
    /// Material key the toolchain's advisor knows: `pvc_rigid`, `pvc_foam`, `hardwood`,
    /// `aluminium_6061`, …. Left out, the job's blank own material is used; when that names none
    /// either, the advisor's conservative default row is used and the reply says it was assumed.
    #[serde(default)]
    pub material: Option<String>,
    /// Stock, `[x, y, z]` mm. Defaults to the drawing's bounds plus the cutter and a millimetre, which the toolchain works out itself.
    #[serde(default)]
    pub stock: Option<[f64; 3]>,
    /// Stock thickness when the stock is derived, mm.
    #[serde(default)]
    pub thickness: Option<f64>,
    /// How deep to cut from the top of the stock, mm.
    #[serde(default)]
    pub depth: Option<f64>,
    /// Cutter diameter, mm.
    #[serde(default)]
    pub tool_diameter: Option<f64>,
    /// Flute count for the cutter.
    #[serde(default)]
    pub flutes: Option<u32>,
    /// Holding tabs as the toolchain writes them, `count:width:height` in mm, e.g. `4:6:1.5`.
    #[serde(default)]
    pub tabs: Option<String>,
    /// Let the tooling advisor fill in the tool, speeds and stepdowns (default `true`).
    #[serde(default)]
    pub advise: Option<bool>,
    /// Post a program as well as the toolpath (default `true`).
    #[serde(default)]
    pub program: Option<bool>,
}

/// What `cam.exchange.plan` got back from the toolchain.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ExchangePlanResult {
    /// The drawing the job was planned from.
    pub dxf: String,
    /// The `toolpath.json` the toolchain wrote: the contract the simulator and the post read.
    pub toolpath: String,
    /// The G-code program, when one was posted.
    pub program: Option<String>,
    /// The contract string the toolpath declares, e.g. `solidcraft-cam/toolpath/1`.
    pub toolpath_schema: String,
    /// Operations in the job.
    pub operations: u64,
    /// Motion segments across every operation.
    pub segments: u64,
    /// Tools the job declares.
    pub tools: u64,
    /// The stock the toolchain planned on, `[x, y, z]` mm.
    pub stock: [f64; 3],
    /// The material key the advisor was asked to plan for: the caller's `material` when one was
    /// given, else the job's blank own material, else the advisor's conservative `_default` row.
    pub material: String,
    /// Who named that material: `call` (the caller did), `blank` (the job's blank did, `material`
    /// having been left out) or `assumed` (nobody did — the numbers are the conservative default
    /// at low confidence, and `messages` says so).
    pub material_from: String,
    /// Warnings the toolchain attached to the job: things it degraded rather than refused.
    pub warnings: Vec<String>,
    /// What the program said on its way, one line per message: the choices it made, e.g. the stock it derived.
    pub messages: Vec<String>,
    /// The program that produced the job, as it was named to the app.
    pub cli: String,
    /// How long the toolchain took, milliseconds.
    pub millis: u64,
}

/// The parameters of `cam.exchange.watch`: the page that plays a planned job.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ExchangeWatchParams {
    /// The `toolpath.json` to play. Defaults to the last job planned in the exchange folder.
    #[serde(default)]
    pub job: Option<String>,
    /// Where to write the page. Defaults to `cam-sim.html` beside the job.
    #[serde(default)]
    pub path: Option<String>,
}

/// What `cam.exchange.watch` wrote: a single page with the job inside it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ExchangeWatchResult {
    /// The page, opened from `file://` with no server and no network.
    pub path: String,
    /// The same path as a `file://` URL, which is what a browser opens.
    pub url: String,
    /// The job the page plays.
    pub job: String,
    /// Operations in that job.
    pub operations: u64,
    /// Motion segments in it.
    pub segments: u64,
    /// The size of the page, bytes.
    pub bytes: u64,
}