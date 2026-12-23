//! The Manufacture workspace: a 2.5D CAM job built from the design's own geometry.
//!
//! A job is built from **one horizontal face** of a body. The face's boundary edges are
//! projected into its own plane, chained into closed loops, and handed to the vendored
//! [`cam_core`] crate, which does the planning (face, pocket, adaptive, contour) and owns
//! every number this module reports. [`cam_post`] turns the planned job into G-code. Nothing
//! here decides a cutter position: a path is either what `cam_core` planned or an error.
//!
//! ## Frame
//!
//! The design is in model millimetres; the CAM frame is the contract's (see
//! `cam_core::job`): X and Y centred on the stock, Z = 0 at the top of the stock, cutting
//! negative. The stock is the body's box grown by the margin, sitting on the body's bottom,
//! with `face_allowance` of extra material above the part's highest point. A face at the top
//! of the part is therefore at `-face_allowance` in this frame, which is what
//! `depth_available` reports.
//!
//! ## Why a face and not a body
//!
//! A 2.5D toolpath clears an area at a depth. Here that area is exactly the picked face's
//! own boundary, with its holes, so what gets cut is what was picked. A body with no
//! upward-facing planar face has no such area, and the commands say so rather than guessing
//! an outline from a silhouette.

use std::collections::BTreeMap;

pub(crate) use crate::cmd::cam_stock::StockModel;
use cam_core::estimate::DEFAULT_RAPID_MM_MIN;
use cam_core::geom::{Arc, CHORD_TOL, P2, Prim};
use cam_core::model::{Operation, Segment, Stock, Toolpath};
use cam_core::ops::Reach;
use cam_core::ops::adaptive::AdaptiveRequest;
use cam_core::ops::bore::{BoreRequest, Hole};
use cam_core::ops::contour::{ContourRequest, Side, Tabs};
use cam_core::ops::drill::DrillRequest;
use cam_core::ops::engrave::EngraveRequest;
use cam_core::ops::face::FaceRequest;
use cam_core::ops::pocket::PocketRequest;
use cam_core::ops::trace::{TraceRequest, TraceSide};
use cam_core::ops::vcarve::VCarveRequest;
use cam_core::region::Region;
// Where the part sits in the blank, **as one setup sees it** — the same placement `cam.sim.check`
// builds its target from, so a row's estimate and the check's target cannot disagree about it.
pub(crate) use self::checks::{part_offset_of, part_target, part_triangles, push_moves};
/// The sequence readers `cam_plan` shares: how a row's material comes off the model, and the area
/// a face names. One reading, so a plan and a carry cannot disagree.
pub(crate) use self::plan::{operation_area, take_material};
use cam_core::{Contour, Settings, Tool};
use cam_post::PostProcessor;
use serde::Serialize;
use serde::de::DeserializeOwned;
use serde_json::Value;
use solidcraft_doc::ModelBody;
use solidcraft_doc::cam::CamCorner;
use solidcraft_geom::prelude::*;
use solidcore_record::{Vec2, Vec3};

use self::section::{BlankSection, SectionAt};
use crate::cmd::CommandSpec;
use crate::cmd::cam_assembly::{self, Geometry, ToolAssembly};
use crate::cmd::cam_field::{self, DEFAULT_CELL_MM, Field, MAX_CELLS, Move, Tip};
use crate::cmd::cam_keepout::{self, KeepOut};
use crate::cmd::{cam_verify, cam_verify::DEFAULT_LIMIT, cam_verify::MAX_LIMIT};
use crate::machine::{self, BlankPlacement, MachineProfile};
use crate::params::bad;
use crate::schema::cam::{
    CamAddParams, CamAcceptParams, CamAcceptResult, CamAcceptedView, CamAirCutView, CamClearanceView, CamCutEdge, CamEdgesParams, CamEdgesResult, CamExportParams, CamExportResult, CamFinding,
    CamIdentityView, CamJobParams, CamJobResult, CamJobSetParams, CamJobView, CamLoopView, CamMachinabilityParams, CamMachinabilityResult,
    CamMoveParams, CamMoveView, CamNoParams, CamOpCutView,
    CamOpRegionView, CamOpView, CamPathParams, CamPathResult, CamPostCheckView, CamProgramView, CamReadbackView, CamRegionParam, CamRegionView, CamRemoveParams,
    CamRenderParams, CamRenderResult, CamSimCheckParams, CamSimCheckResult, CamSimCut, CamSimFieldParams, CamSimFieldResult, CamSimResetParams,
    CamSimRow, CamSimRunParams, CamSimSample, CamSimState, CamSimTo, CamSimUncutPlace, CamStockView, CamTabsView, CamToolParam, CamToolView,
    CamToolpathSetParams, CamToolsSetParams, CamTotalsView, CamVerifyCounts, CamVerifyParams, CamVerifyResult, CamViewParams, CamViewResult,
    CamViewSetParams, CamViewSetResult,
};
use crate::schema::cam_plan::{CamOrderParams, CamOrderResult, CamPlanOrderView, CamPlanRefusalView};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Sel, Session};

/// Material a fresh job leaves above the highest point of the part, mm: enough for a facing
/// skim to take a real cut and still leave the part at its finished height.
const DEFAULT_ALLOWANCE: f64 = 0.5;
/// The cutter the stock is grown for when the caller names none, mm: a 1/8" single flute,
/// the tool a desktop mill like the Carvera's class runs most of its work with.
const DEFAULT_TOOL_MM: f64 = 3.175;
/// Spindle speed a fresh job starts at, rpm.
const DEFAULT_RPM: f64 = 12_000.0;
/// Extra material around the part beyond the cutter, mm, so the cutter clears it whole.
const DEFAULT_CLEARANCE: f64 = 1.0;
/// A face this close to the top of the stock is *at* the top, mm.
pub(crate) const TOP_EPS: f64 = 0.02;
/// The smallest cut this build plans, mm: a floor below the top of the stock, a pass down, a
/// step over, all of them in millimetres, and none of them smaller than this.
///
/// The number a caller sends is the cut that runs, so a magnitude that is not a cut is refused
/// rather than planned or replaced. A thousandth of a millimetre is a tenth of the finest cell
/// `cam.verify` judges at its default resolution and a thousandth of the subnormal a float can
/// still call positive: under it a "depth" is a rounding error, and a pocket planned to one is
/// thousands of moves that meet no material (a 5e-324 mm floor on the E13g pocket planned 18 031
/// moves at z -0.000000, and the add cost 5 to 15 s of the command queue).
pub(crate) const MIN_CUT_MM: f64 = 1e-3;
/// The fewest cells a field may be across, one each way: the coarsest end of the same rule
/// [`MAX_CELLS`] is the finest end of. A stock four cells across can show where the cutter went;
/// a stock in two cells cannot (a 1e12 mm cell over a 160 mm blank is a 2 x 2 field).
pub(crate) const MIN_CELLS_PER_SIDE: usize = 4;
/// Default facing skim, mm, used when the job has no allowance left to take off.
/// How finely an arc is broken into straight moves, mm, for `cam.path` and the simulator: the
/// field is swept along the same chords the viewer is shown, so what an agent checks is what it
/// watched. The G-code is still the post's, which emits the real arc.
pub(crate) const PATH_CHORD: f64 = 0.05;
/// How much of a drill's flute one peck may fill, as a fraction of
/// [`cam_core::Tool::flute_length`].
///
/// This is the **ceiling** every peck rule is held to — the chip still has to fit in the flutes —
/// and it is the whole rule for a job that states no material: **a hole deeper than half the
/// drill's flute is pecked**, at a depth that reaches the floor in as few pecks as that allows. A
/// 12 mm flute drilling 8 mm therefore pecks twice (4 mm each), and a 6 mm hole does not peck at
/// all. A caller's own `peck` overrides it. Pecking exists to clear the chip: a drill that goes
/// deeper than its flutes can carry packs the swarf into the hole, and no canned cycle on this
/// controller would do it for us (`G81`/`G83` are inert — see `plan_operation`).
const PECK_FLUTE_FRACTION: f64 = 0.5;

/// The deepest bite a **plastic** hole takes before the drill is drawn out of it, as a multiple of
/// the drill's own diameter.
///
/// Curbell Plastics, *Plastic Drilling Machining Guidelines*
/// (curbellplastics.com/services-capabilities/fabrication-machined-parts/plastic-machining-guidelines/plastic-drilling-machining-guidelines/;
/// read on 2025-10-06 through the Internet Archive's copy of that page, the live one being behind a
/// bot wall — same words either way):
/// "Deep hole drilling requires 'peck drilling' for proper chip clearance and heat dissipation. The
/// drilling depth should not be allowed to exceed 3-4 times the drill diameter before withdrawal."
/// Three is the cautious end of that band.
///
/// The reason the number is the material's and not the tool's: a plastic chip does not break, it
/// softens, and a softened chip left in the hole welds back onto the wall (and onto the drill) for
/// the next bite. What clears it is a **full** retract, every peck, which is
/// [`cam_core::ops::PeckMode::FullRetract`] and is asserted in `cam_tests` on both the planned
/// program and the program read back off its own text.
const PECK_PLASTIC_DIAMETERS: f64 = 3.0;

/// The deepest bite an **aluminium** hole takes before the drill is drawn out of it, as a multiple
/// of the drill's diameter.
///
/// Ultraprec, *G83 Peck Drilling Aluminum: Peck Depth and Chip Control* (ultraprec.com, /blogs/g83-peck-drilling-aluminum/):
/// "In 6061 aluminum, start
/// with a peck increment (Q) of 0.5D to 1.0D for holes up to 3D deep. Reduce Q toward 0.25D to 0.5D
/// when chips pack between 3D and 5D." One diameter is the top of that published band, and the same
/// page warns against shortening the bite for its own sake: "Do not reduce Q indefinitely; shallow
/// pecks add heat and cycle time without fixing coolant or tool geometry." An operator whose chips
/// do pack can say so with a `peck` of their own; a `cam.path` row that names the rule it chose is
/// what tells them the planner did not.
///
/// Aluminium is where the bite is short: its chips are long and continuous, they curl up the flute
/// and pack solid rather than breaking, so it wants shorter bites than a plastic takes *and* a full
/// clear between them.
const PECK_ALUMINIUM_DIAMETERS: f64 = 1.0;

/// How finely a sketch's curves are turned into the loops a cutter follows, mm.
///
/// A sketch is exact geometry (lines, arcs, splines); a toolpath is a polyline through the ones
/// that exist. A hundredth of a millimetre is below the resolution of any cutter this build
/// drives and of the simulation's finest honest cell, so the letters the machine cuts are the
/// letters that were drawn.
const SKETCH_POLYLINE_MM: f64 = 0.01;
/// The lowest pitch the Manufacture viewport keeps, degrees: it stops just above the table, where
/// the stock is seen from the side.
const VIEW_MIN_PITCH_DEG: f64 = 5.16;
/// The zoom the Manufacture viewport keeps, on top of the fit.
const VIEW_ZOOM: [f64; 2] = [0.2, 12.0];

/// One CAM job: the area, the stock, the tool and the operations planned on them.
///
/// Everything geometric is already in the CAM frame, so an operation keeps its numbers
/// whatever happens to the model afterwards. `cam.job.create` rebuilds the frame and drops
/// the plan, which its own description says.
#[derive(Clone, Debug)]
pub struct CamJob {
    /// The body the face belongs to.
    pub body: String,
    /// The job's name, as the setup sheet prints it (empty: named by its body and face).
    pub name: String,
    /// The face's index in that body's face order.
    pub face: usize,
    /// The face's height in the stock frame, mm (never positive).
    pub face_z: f64,
    /// Where the stock sits in the model, so a face named by a later operation can be resolved
    /// into this same frame instead of a frame of its own.
    pub frame: StockFrame,
    /// The area to machine, in the stock frame.
    pub region: Region,
    /// The same boundary without its holes: what a contour profiles.
    pub outer: Region,
    /// The loops the face chained into, as the stock frame sees them, in the ordinals a region
    /// face's loops are named by (`cam.job` reports each one). The count of boundary chains that
    /// did not close is kept beside them, so the view can say so.
    pub loops: cam_core::select::Loops,
    pub stock: Stock,
    /// The blank's cross-section and axis, when the blank is held in the 4th axis. `None` on a
    /// flat job, which is every job that never named a `rotary` block.
    pub rotary_blank: Option<RotaryBlank>,
    /// The cutter the job was set up with first: `tools[0]`, kept because every single-tool job,
    /// every viewport and every estimate reads it.
    pub tool: Tool,
    /// The tool's number in the machine's ATC, which is what the post writes after `T`.
    pub tool_number: i64,
    /// The tool's shank diameter, mm: what the collet holds, which is not always the cutter's
    /// own diameter (a 1 mm cutter on a 1/8 in shank).
    pub shank: f64,
    /// Every tool the job holds, one per ATC slot, in the order they are set up. A single-tool job
    /// has one entry, and it is `tool`/`tool_number`/`shank` above.
    pub tools: Vec<JobTool>,
    /// The machine the job was planned for and checked against. Carried on the job, not read
    /// from the session, so a job keeps the machine it was built for.
    pub machine: MachineProfile,
    /// Where the blank sits on that machine's plate: its centre in the plate's own frame, and how
    /// much of it hangs past each edge. Resolved when the job is planned, so the drawing, the
    /// setup sheet and the warning line all read one answer.
    pub blank: BlankPlacement,
    /// The part's own box, `[x, y, z]` mm, as it stands on the model.
    pub part_size: [f64; 3],
    pub settings: Settings,
    pub material: String,
    /// What a `face` operation takes off the stock's top by default, mm.
    pub allowance: f64,
    /// The setup this job was planned from, exactly as the document keeps it: the cutter, the
    /// blank and the part's place in it, the cutting numbers, the clearance, and every operation
    /// with its own numbers and its place in the run order. A job is this and the motion planned
    /// from it, so a design that has it can plan the same job again (`ensure_cam`).
    pub setup: solidcraft_doc::cam::CamSetup,
    /// What the machine calls zero for this job, resolved: the point in the stock frame the post
    /// subtracts into every coordinate, the same point in the model, and the words the header and
    /// the setup sheet print.
    pub origin: crate::cmd::cam_origin::ResolvedOrigin,
    /// The volumes the program must not enter, resolved into the job's frame from the setup's
    /// declarations: a clamp, a fixture, the chuck. Empty is a job with nothing on the table but
    /// the blank, which is every job that never declared one and posts exactly what it posted
    /// before.
    pub keepouts: Vec<KeepOut>,
    /// The **fixtures** the setup declares, resolved into the job's frame: the vise jaws, the
    /// parallels, the clamp straps — the real solids the check sweeps the whole tool stack
    /// against. Kept in a list of their own rather than merged into `keepouts` because the two are
    /// read by different consumers: the planner routes around a keep-out, and the check sweeps a
    /// fixture. Empty is every job that never declared one, and it checks and posts exactly what it
    /// checked and posted before.
    pub fixtures: Vec<KeepOut>,
    /// The loops each **sketch-named** region cuts, by sketch feature id, read from the model when
    /// the job was planned and in the job's stock frame.
    ///
    /// This is the bridge from a drawing to a cutter: `sketch.text` builds letterforms as sketch
    /// geometry, an `engrave` or a `vcarve` names the sketch, and what the planner follows is
    /// these loops. Empty on every job whose operations name a face or a polygon, which is every
    /// job that never pointed an operation at a sketch.
    pub sketch_regions: BTreeMap<u64, Region>,
    pub operations: Vec<Operation>,
    /// Which way the spindle turns, `M3` or `M4`, as the setup commands it.
    ///
    /// Every pass this job plans is walked against it: a ring that is climb on an `M3` machine is
    /// the mirror image on an `M4` one. `M3` is what every job built before a rotation could be
    /// chosen is, and what a right-hand cutter in a vertical mill runs at.
    pub rotation: cam_core::direction::SpindleRotation,
    /// Where each operation was planned and what it was told to leave standing, by operation
    /// id: the plan itself carries only motion.
    pub placement: BTreeMap<String, OpPlacement>,
    /// **The rows this rebuild left out of the program**, by their own names, with the material
    /// they would have cut and why they were dropped.
    ///
    /// A saved job keeps ten fields per operation and no motion, so the program that posts is the
    /// one this session planned from those fields (`ensure_cam` → `plan_setup_over`). A level row
    /// the rebuild plans through the design's own material — a wall inside the cutter's disc, a roof
    /// under its column — is not posted: it is dropped here instead (see
    /// `job::rebuilt_row_declined`), and the material it would have cleared stands.
    ///
    /// It lives on the job and **not** in the document's `CamSetup::skipped` on purpose:
    /// `ensure_cam` decides whether the in-memory job still matches the document by comparing the
    /// setup, so writing a row into it here would make every command replan the whole setup. These
    /// entries are read the moment they are made — `cam.verify` prices them, `cam.job` reports them
    /// and the simulator plays them as standing — and the next plan from the document writes the
    /// real list.
    pub rebuild_declines: Vec<solidcraft_doc::cam::CamSkip>,
    /// Typed set of derived-level operation IDs declined during settlement, independent of
    /// operator-facing skip diagnostics so `skips_spent` never erases active exclusions.
    pub declined_ids: std::collections::BTreeSet<String>,
    /// Identity of this resolved program (including motion and placements).
    /// Clones share it until a rebuild or an in-place edit calls job_changed.
    pub(crate) program_revision: std::sync::Arc<()>,
    /// Per-session cache of `run_verify` results keyed by document state, operation signatures,
    /// setup, cell size, stock envelope, limit, and air-cut lift. Avoids repeating multi-minute
    /// heightfield verifications when `cam.verify`, `cam.setup.sheet`, and `cam.gcode.export` run
    /// back-to-back on an unchanged job.
    pub(in crate::cmd::cam) verify_cache: std::sync::Arc<std::sync::Mutex<Vec<(checks::VerifyCacheKey, CamVerifyResult)>>>,
    pub warnings: Vec<String>,
    next_id: usize,
}

/// Which program one setup of a two-sided job is, in the one line its file's header carries.
///
/// It names the setup, what the flip does to the blank, and — because nothing writes or checks
/// it — the origin the operator has to touch off by hand before the program runs. The words are
/// the setup sheet's, so a file and the page printed with it cannot say different things.
pub(crate) fn setup_note(job: &CamJob, setup: u8) -> String {
    let count = job.setup.setup_count();
    let index = usize::from(setup);
    let name = setup_name(job, index);
    if index == 0 {
        format!(
            "setup {name} of {count} — side A, the part as it is clamped; this program comes first, and the blank is turned over for setup {}",
            setup_name(job, 1)
        )
    } else {
        // **The re-zero the file itself has to state**, generated from the same resolution the
        // coordinates were written with. This line used to say "the new front-left corner" whatever
        // the fold, while the sheet and the anchors beside it said back-left: one of the two sent
        // the operator a blank-length off, and the program was the one that was wrong about what
        // it had been posted for.
        let zero = job.zero_on_plate(setup);
        format!(
            "setup {name} of {count} — side B, the blank turned over; {}. X0 Y0 is touched off BY HAND on that corner at X {:.2} Y {:.2} mm on the plate — nothing on the machine writes or checks it — then this program runs",
            job.setup_zero_sentence(setup),
            zero[0],
            zero[1]
        )
    }
}

/// Where the stock sits in the model: what turns any face's own coordinates into the one stock
/// frame the whole job is planned in.
#[derive(Clone, Copy, Debug)]
pub struct StockFrame {
    /// The model X and Y the frame's origin (the stock's centre) sits on, mm.
    pub centre: Vec2,
    /// The model Z of the top of the stock, mm.
    pub top: f64,
}

impl StockFrame {
    /// A model Z in this frame, mm: 0 at the top of the stock, negative below it.
    pub fn z_of(&self, model_z: f64) -> f64 {
        model_z - self.top
    }
}

/// **The one setup resolver.** Every command that takes a setup turns its selector into an index
/// here, against this job's own count — `cam.toolpath.add`, `cam.verify`, `cam.verify.accept`,
/// `cam.gcode.export`, `cam.setup_sheet`, `cam.edges`, `cam.path`, `cam.sim.reset` / `run` /
/// `check` and `cam.origin.set`. Commands used to accept one half of the vocabulary each
/// (`cam.sim.check` only an index, `cam.verify` only a letter); the words mean the same setup
/// everywhere now, because this is the only place they are read.
///
/// `None` means "not named", and what that defaults to is the command's own business (side A, the
/// only setup, or the whole job).
pub(crate) fn setup_choice(given: Option<&str>, count: usize, cmd: &'static str) -> Result<Option<u8>> {
    let Some(raw) = given.map(str::trim).filter(|s| !s.is_empty()) else {
        return Ok(None);
    };
    let Some(index) = crate::schema::cam::setup_number(raw) else {
        return Err(bad(
            cmd,
            format!("`{raw}` is not a setup: {} — this job has {}", crate::schema::cam::SETUP_SPELLINGS, setup_choices(count)),
        ));
    };
    if usize::from(index) >= count {
        if index == 1 && count <= 1 {
            return Err(bad(
                cmd,
                format!(
                    "there is no side B: this job has {}. A second side is the blank turned over — `cam.job.set {{placements: [{{}}, {{\"flip\": true}}]}}` (or `cam.job.create` with the same placements)",
                    setup_choices(count)
                ),
            ));
        }
        return Err(bad(
            cmd,
            format!("setup {} does not exist: this job has {}", setup_label(index), setup_choices(count)),
        ));
    }
    Ok(Some(index))
}

/// What a setup is called in a refusal, reply or log: **the canonical letter with its index**
/// (`A (0)`, `B (1)`, and a rotary job's `C (2)`). The letter is what the sheet prints and what
/// `cam.job` reports an operation's `setup` as; the index is what the job stores.
pub fn setup_label(index: u8) -> String {
    format!("{} ({index})", char::from(b'A' + index.min(25)))
}

/// The setups a job has, in the one sentence a refusal lists them with: `` `A` (0) and `B` (1) ``.
pub(crate) fn setup_choices(count: usize) -> String {
    match count {
        0 => "no setups".to_string(),
        1 => "1 setup, `A` (0)".to_string(),
        n => format!(
            "{n} setups: {}",
            (0..n).map(|i| format!("`{}` ({i})", char::from(b'A' + u8::try_from(i).unwrap_or(25).min(25)))).collect::<Vec<_>>().join(", ")
        ),
    }
}

/// **The part's own surface as planning reads it, kept between rows and between calls.**
///
/// Reading it costs a tessellation of the whole part at half the map's cell plus a raster over the
/// whole blank, and `part_under` was asked for it **once per row** that names its own face: on the
/// operator's two-sided job every one of the 62 proposed rows tessellated the same part again, and
/// the whole plan was that repetition. A row costs milliseconds; the reading costs seconds.
///
/// The key is the design state the reading was taken from ([`Session::world_state`]'s own body set
/// summed with the design's revision, the body, the setup, the cell and the parts of the job
/// `part_target` reads), so a design that changed — an edit, an undo, a reload — is a different key
/// and is read again, while an edit that changes nothing the part is measured from (a rack row, a
/// feed) hits. **Nothing a row plans is cached**: the stock model each row is measured against is
/// rebuilt from the sequence on every plan, as before; only the part's own geometry is kept, and
/// geometry is not a plan.
///
/// Shared with scratch copies ([`Session::scratch`]), so a plan computed beside the window warms
/// the window's own cache rather than paying for the same reading again.
#[derive(Debug, Default)]
pub struct PartTargets {
    /// Least recently used first.
    entries: Vec<(String, std::sync::Arc<cam_verify::Target>)>,
    /// Readings this session paid for, and readings it was spared: the numbers a test and a
    /// measurement both read.
    pub built: u64,
    pub reused: u64,
}

impl PartTargets {
    /// How many readings are kept: one per setup the page is planning (side A, side B) plus the
    /// check's own cell. A reading is tens of megabytes of height field, so this is small on
    /// purpose — the rows of one pass, and the retool that follows it, need one or two.
    const KEPT: usize = 3;

    /// The reading for `key`, if it is here. Counts the reuse.
    pub(crate) fn get(&mut self, key: &str) -> Option<std::sync::Arc<cam_verify::Target>> {
        let at = self.entries.iter().position(|(k, _)| k == key)?;
        let (key, target) = self.entries.remove(at);
        let target = target.clone();
        self.entries.push((key, target.clone()));
        self.reused += 1;
        Some(target)
    }

    /// Keep the reading for `key`, forgetting the oldest beyond [`PartTargets::KEPT`].
    pub(crate) fn put(&mut self, key: String, target: std::sync::Arc<cam_verify::Target>) {
        self.entries.retain(|(k, _)| k != &key);
        self.entries.push((key, target));
        if self.entries.len() > Self::KEPT {
            self.entries.remove(0);
        }
        self.built += 1;
    }
}

/// What a plan that was stopped before it finished answers with — one sentence, because a stopped
/// plan proposes nothing and edits nothing: the job is exactly as it was, and saying so is the whole
/// of what the operator needs from it. Shared by `cam.plan` and by the restore of a saved job
/// (`plan_setup`), which walks the same operations and has to stop at the same word.
pub const STOPPED: &str =
    "the plan was stopped while it was computing: nothing was proposed, and the job is exactly as it was";

/// **How far a plan has got**, for the window to say while it is computed beside it.
///
/// A plan of the operator's two-sided job takes minutes, and until this existed the only thing the
/// panel could show was nothing at all — the window was blocked for the whole of it. What travels
/// is a stage (which part of the planner is running), how many rows it has written, and a stop
/// flag the operator's Cancel sets: the planner reads it between stages and between rows, so a
/// stopped plan returns an error and **nothing of it is applied**.
#[derive(Debug, Default)]
pub struct PlanProgress {
    stage: std::sync::Mutex<String>,
    rows: std::sync::atomic::AtomicUsize,
    stopped: std::sync::atomic::AtomicBool,
}

impl PlanProgress {
    /// Say what is running now, with the rows written so far.
    pub fn at(&self, stage: &str, rows: usize) {
        if let Ok(mut now) = self.stage.lock() {
            now.clear();
            now.push_str(stage);
        }
        self.rows.store(rows, std::sync::atomic::Ordering::Relaxed);
    }

    /// What is running now.
    pub fn stage(&self) -> String {
        self.stage.lock().map(|s| s.clone()).unwrap_or_default()
    }

    /// How many rows are written.
    pub fn rows(&self) -> usize {
        self.rows.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Ask the plan to stop. It does at its next stage.
    pub fn stop(&self) {
        self.stopped.store(true, std::sync::atomic::Ordering::SeqCst);
    }

    /// Whether the plan was asked to stop.
    pub fn stopped(&self) -> bool {
        self.stopped.load(std::sync::atomic::Ordering::SeqCst)
    }
}

/// One operation's place in the job: the face it was planned on, the part of it it cuts, and the
/// tabs it was told to leave standing.
#[derive(Clone, Debug, PartialEq)]
pub struct OpPlacement {
    /// The face's index in the body's face order.
    pub face: usize,
    /// That face's height in the stock frame, mm.
    pub face_z: f64,
    /// Where on that face the operation cuts.
    pub region: PlacedRegion,
    /// **The area itself**, in the stock frame: the region the operation clears, as the planner
    /// resolved it.
    ///
    /// [`OpPlacement::region`] is what the sheet and the viewport print; this is the geometry a
    /// later row reads. A `rest` pass is the consumer that needs it: its source is the region the
    /// previous operation was asked to clear, and re-deriving that from the placed box would claim
    /// more than the cut takes. Empty where the operation cleared no area (a trace, a drill).
    pub area: Region,
    /// **The region this row's path was actually planned over**, in the stock frame.
    ///
    /// Not the same thing as [`OpPlacement::area`], which is the region the row is *credited* with
    /// for the stock model: a level row is credited the whole cleared level (hole mouths included)
    /// while its path is planned over the level minus the ground standing above the floor and minus
    /// whatever was clipped away. Measuring the path against the credited region charges it for
    /// ground it was never asked to cut — hole mouths and aprons — and reports as a standing column
    /// what is simply another row's material. The coverage audit reads this field, so a row is
    /// judged against the ground it was given.
    pub planned: Region,
    /// **The floor this operation was planned to reach**, mm below the top of the stock: the depth
    /// its own plan resolved to, which is not always the document's (`depth` is absent on a rest
    /// pass, whose floor comes from the row it finishes, and on a cone, whose floor follows its
    /// width).
    pub depth: f64,
    /// The holding tabs the operation leaves standing, for a contour that was given any.
    pub tabs: Option<Tabs>,
    /// Exact physical holding-tab bridges left by this contour operation, derived directly from
    /// the boundary geometry (`contour::tab_keepouts_for`). Consumed by downstream `deburr` ops
    /// and `cam.verify`'s tab-protection check.
    pub tab_keepouts: Vec<cam_core::ops::deburr::TabKeepout>,
    /// R15-P0-06: Authoritative resolved compensation side (`Inside` or `Outside`) for a `contour`
    /// operation so coverage checks and analytic stock replay never guess an omitted `side`.
    pub contour_side: Option<cam_core::ops::contour::Side>,
    /// **What a `rest` pass decided**, when this operation is one: where it read the leftover, what
    /// stands there, what it cuts, what it ignores and why, and how its own moves measure against
    /// the stock it read. `None` on every other operation, and on a rest pass planned before the
    /// derivation existed.
    pub rest: Option<crate::cmd::cam_rest::RestNumbers>,
    /// Material left standing on the wall, mm (0 for a pass that takes the wall to size).
    pub stock_to_leave: f64,
    /// The ATC slot of the tool it runs with.
    pub tool: i64,
    /// The round holes it cuts, for a `drill` or a `bore` (empty for every other operation).
    pub holes: Vec<Hole>,
    /// The machine's plate holes it drills, placed in the job's frame, for a mounting-hole job
    /// (empty for every operation that drills the part instead of the bed).
    pub bed_holes: Vec<PlacedBedHole>,
    /// What the operation has to say about the cut it planned: the groove an `engrave` cuts, the
    /// depth range a `vcarve` varies over, and anything the geometry could not reach (a region
    /// too narrow for the bit's point). Empty for every operation that has nothing to report.
    pub notes: Vec<String>,
    /// **The cut edges a `deburr` breaks**, as the plan found them: the rim it follows, the two
    /// surfaces it joins and the dihedral angle at the arris.
    ///
    /// Kept beside the motion because the check needs the *line* the pass was asked to break, not
    /// a reconstruction of it from the moves: `cam.verify` measures the bevel in the simulated
    /// stock along this rim and reports the length of it that is still a square corner. Empty for
    /// every operation that is not a deburr.
    pub edges: Vec<super::cam_edges::CutEdge>,
    /// Open bevel contact paths keyed by the original closed rim. Absent for full rims.
    pub deburr_coverage: std::collections::BTreeMap<String, super::cam_edges::DeburrCoverage>,
    /// The nominal (pre-engagement-scaling) feed rate configured for this operation, mm/min.
    ///
    /// `Operation::settings.feed` carries the engagement-adjusted cutting feed (e.g. slowed for
    /// full-width slotting) so the post and cycle-time estimator use the real cutting rate, while
    /// the job view reports `nominal_feed` so round-tripping an operation's `cut` object back into
    /// `cam.toolpath.add` reproduces the identical operation without compounding the derating.
    pub nominal_feed: f64,
}

/// One hole of the machine's plate as the plan resolved it: the id on the table, where the bed
/// says it is, and how deep this operation goes in it.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedBedHole {
    /// The label printed beside the hole on the plate (`P3`).
    pub id: String,
    /// The hole's centre, mm in the job's stock frame (X and Y from the blank's centre).
    pub at: [f64; 2],
    /// The floor of the hole, mm below the stock top (positive).
    pub depth: f64,
    /// The bore the profile gives the hole, mm.
    pub bore: f64,
}

/// Where on its face one operation cuts, resolved against the face's own loops.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedRegion {
    /// `face`, `loops` or `polygon`.
    pub kind: &'static str,
    /// The face's loop ordinals the operation names, counting from 1.
    pub loops: Vec<u64>,
    /// The area the operation clears, mm².
    pub area: f64,
    /// `[min x, min y, max x, max y]` of that area, mm in the stock frame.
    pub bounds: [f64; 4],
}

impl PlacedRegion {
    /// The whole of a face, which is what an operation that names no region cuts.
    fn of_face(region: &Region) -> Self {
        let bounds = region.bounds();
        PlacedRegion {
            kind: "face",
            loops: Vec::new(),
            area: region.area().abs(),
            bounds: bounds.map_or([0.0; 4], |b| [b.min.x, b.min.y, b.max.x, b.max.y]),
        }
    }
}

/// One tool of a job, resolved against the machine it will run on: the cutter the planners use,
/// the numbers it runs at, and what the machine said about it.
#[derive(Clone, Debug, PartialEq)]
pub struct JobTool {
    pub calibration: crate::schema::cam::CamFlexTool,
    pub(crate) flex: crate::cmd::cam_hold::ResolvedToolFlex,
    /// The cutter, as `cam-core` sees it. Its id is `T<number>`, which is the post's `T` word.
    pub tool: Tool,
    /// The ATC slot, `T1`..`T6` on the Carvera.
    pub number: i64,
    /// The shank the collet grips, mm.
    pub shank: f64,
    /// The numbers this tool runs at (the preset's, the caller's overrides applied).
    pub settings: Settings,
    /// Positive provenance from the rack, excluding overrides on the setup.
    pub auto_rates: bool,
    /// The collet the firmware changes to for this shank, when it will act on that index.
    pub collet: Option<u32>,
    /// The collet's bore, mm.
    pub collet_dia: Option<f64>,
    /// The tool's name, as the setup sheet prints it.
    pub name: String,
    /// The name the rack gives this cutter, in its own words, `None` when the entry carries none.
    ///
    /// [`JobTool::name`] above falls back to the slot (`T1`) so the sheet always has a word to
    /// print; the program's banner is quoted from *this*, because `tool T1, "T1"` says the same
    /// thing twice and a reader learns nothing from it.
    pub rack_name: Option<String>,
    /// The library tool it is, when it came from the library.
    pub library: Option<String>,
    /// The library material preset its numbers came from.
    pub material: Option<String>,
    /// What the machine says about it but does not refuse (a manual change, a dropped collet
    /// index). These are the machine's own holes reported rather than swallowed.
    pub notes: Vec<String>,
    /// The cutter's shape as the *setup* states it: `flat`, `ball`, `drill`, `engraving`,
    /// `chamfer` or `thread_mill`. Not `cam-core`'s planning type — a V-bit is planned as a flat
    /// cutter, conservatively, but the simulation draws the cone it is.
    pub shape: String,
    /// The same word, but only when the setup actually wrote one: `None` is an entry that never
    /// said what the cutter is.
    ///
    /// [`JobTool::shape`] always answers something — `flat` when the setup is silent, because
    /// that is the shape a job cuts with and the plan needs an answer. A program's banner is a
    /// different kind of statement: it is read at the machine as a description of the cutter in
    /// the spindle, so it quotes this one. A cutter nobody described prints no shape word rather
    /// than a `flat` nobody wrote down, exactly as it prints no name and no flute length.
    pub stated_shape: Option<String>,
    /// Usable flute length, mm: what the setup states, else what the library entry it names
    /// publishes. `None` when neither states one — the planner then uses its own 12 mm default,
    /// which is a planning number and not a drawing one. The check is handed that same default
    /// (`cam_verify::ToolDims`), so the stack it sweeps is the cutter the plan was made with, and
    /// the reply's `limits` says the default was used.
    pub flute_length: Option<f64>,
    /// The cutter's shape as the setup states it, for the simulation, which draws the job's tool
    /// and not a plausible one: overall length (tip to the end of the shank), tip angle, corner
    /// radius and the flat at a V-bit's point. `None` is a field neither the setup nor the library
    /// describes, and the drawing says so instead of inventing a proportion.
    pub overall_length: Option<f64>,
    pub tip_angle: Option<f64>,
    pub corner_radius: Option<f64>,
    pub tip_diameter: Option<f64>,
    /// This cutter is fitted by hand, not fetched from the ATC: the post writes its change block
    /// with the fetch removed, so the program carries no `M6` for it.
    pub hand_loaded: bool,
}

impl JobTool {
    /// Only an actual projection can supersede legacy assembly placement.
    pub(crate) fn holder_start(&self) -> Option<f64> {
        self.calibration.stickout_mm.or(self.overall_length)
    }

    /// Derived rates are a single prescription. Any override retires the entire tuple.
    pub(crate) fn allows_thermal_rates(&self, op: &solidcraft_doc::cam::CamOperation) -> bool {
        self.auto_rates && !self.settings.pin_feed && self.settings.rpm.is_none()
            && (op.cut.feed.is_none() || op.cut.feed == op.power_feed) && op.cut.plunge.is_none() && op.cut.rpm.is_none()
            && !op.cut_typed.iter().any(|name| matches!(name.as_str(), "feed" | "plunge" | "rpm"))
    }

    /// The `S` word of a collet change, or `None` when this machine does not change collets for
    /// this shank.
    pub fn collet_word(&self) -> Option<String> {
        self.collet.map(|i| format!("S{i}"))
    }

    /// **The cutter's own limit on a ramped or helical entry**, as a sentence, or `None` when the
    /// job states both numbers such an entry rests on.
    ///
    /// cam-core's defaults for an unstated cutting length and an unstated flute count are 12 mm and
    /// two teeth — planning numbers, not a description of anybody's stock. Rather than wind a bit
    /// nobody described down a helix, the bore planner plans a straight plunge for it and prints
    /// this sentence as the reason, so the plan can say *the tool forced it* and not merely *it
    /// chose to*. A library row that names a gap in its own `unknown` list is held to that gap even
    /// when the job copied a value for it: the operator's word that a number is unknown outranks a
    /// default.
    pub fn entry_limit(&self) -> Option<String> {
        if let Some(id) = self.library.as_deref().map(str::trim).filter(|s| !s.is_empty())
            && let Ok(library) = crate::tool_library::library()
            && let Some(row) = library.tool(id)
            && let crate::tool_library::Engagement::Unknown { why, .. } = row.engagement()
        {
            return Some(format!("T{} cannot be ramped: {why}", self.number));
        }
        let mut missing: Vec<&str> = Vec::new();
        if self.flute_length.is_none_or(|f| !f.is_finite() || f <= 0.0) {
            missing.push("cutting length");
        }
        if missing.is_empty() {
            return None;
        }
        Some(format!(
            "T{} ({}) states no {}, so a helical or ramped descent is not assumed for it",
            self.number,
            self.name,
            missing.join(" and ")
        ))
    }
}

/// The blank's cross-section, when it is held in the 4th axis: what it really is at an index,
/// rather than one number standing for both Y and Z.
///
/// Resolved once when the job is planned, and read by everything that has to know where the
/// material stands: the face planner (what is above a face at this index), the fit check (does the
/// part fit the section, does the corner fit the machine's swing), and the stock model (where the
/// grid starts). A flat job has none and every consumer of this keeps its old behaviour.
#[derive(Clone, Copy, Debug)]
pub struct RotaryBlank {
    /// Where the axis is in the stock frame, mm: Y and Z.
    pub axis: [f64; 2],
    /// The section at A0, about the axis.
    pub section: BlankSection,
}

/// One setup's work zero, resolved: which corner of the blank the operator touches, the point in
/// the stock frame every coordinate is measured from, and whether that is the implicit default.
///
/// Produced by [`CamJob::setup_zero`] and read by everything that has to agree about it — the
/// post's coordinate shift, the program's header, the setup sheet's `Zero` line and anchor offsets,
/// and `cam.flip.plan`'s advice. One answer, so none of them can drift.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SetupZero {
    /// The corner the program zeroes on, when the zero is a corner of the blank at all. `None` is a
    /// face, hole, edge or bed-hole origin, which is a point rather than a corner.
    pub corner: Option<CamCorner>,
    /// The zero in the stock frame, mm: `work = stock − zero` is the post's whole transform.
    pub zero: [f64; 3],
    /// Whether the operator picked this side's corner in the job (`placements[].zero_corner`) rather
    /// than it falling out of the job's origin carried through the fold.
    pub chosen: bool,
    /// Whether this is the program's historic implicit zero (front-left, top face), which
    /// `stock.origin: top_center` already says and which therefore writes no extra field.
    pub plain: bool,
}

impl CamJob {
    /// How far below the top of the stock the machined face is, mm: the depth of cut that
    /// reaches it, and the depth a pocket on a face below the top wants.
    pub fn depth_available(&self) -> f64 {
        (-self.face_z).max(0.0)
    }

    /// Whether the caller has to give a depth: a face at the top of the stock has nothing
    /// below it to cut down to.
    pub fn needs_depth(&self) -> bool {
        self.depth_available() <= TOP_EPS
    }

    /// **What one setup's program zero is**, resolved once: the corner of the blank the operator
    /// touches, the point in the stock frame every coordinate is measured from, and whether that
    /// is the historic default.
    ///
    /// This is the single source of truth the card this exists for demanded. Before it there were
    /// two: the post translated by `self.origin.zero` (which never moves for a flipped side) while
    /// the setup sheet, the anchor offsets and `cam.flip.plan`'s advice reflected that same point
    /// across the fold (`cam_flip::zero_corner`). On a two-sided job the two disagreed by the
    /// blank's own length — 174.6 mm on the operator's lid — and the page named a corner the file
    /// did not use. Now the post, the page, the header and the anchors all read this.
    ///
    /// The corner is chosen per side (`SetupPlacement::zero_corner`) and read **as the blank lies
    /// for that setup**: `back_left` on the turned-over side is the corner nearest the operator's
    /// left and furthest from him, which is a corner he can put a finger on. A side that names
    /// none inherits the job's origin corner carried through its own fold — the same physical
    /// corner of the block — which is the behaviour every two-sided job had before a side could
    /// pick, so an existing job posts the program it posted (now with the sheet agreeing, which is
    /// the fix).
    pub fn setup_zero(&self, setup: u8) -> SetupZero {
        // A 4th-axis job's zero is the chuck end of the centreline, which is a point of the machine
        // and not a corner of the block: it is whatever the origin resolved to, carried unchanged
        // through every index.
        if self.is_rotary() {
            return SetupZero { corner: None, zero: self.origin.zero, chosen: false, plain: self.origin.default };
        }
        let size = self.stock.size;
        let index = usize::from(setup);
        let placement = self.setup.placement(index);
        let z = self.origin.zero[2];
        let corner = if self.setup.origin.kind_name() == "stock_corner" {
            CamCorner::parse(&self.setup.origin.corner).or(Some(CamCorner::FrontLeft))
        } else {
            // A face, hole, edge or bed-hole origin is a point, not a corner: it tracks the
            // feature through the fold instead of picking a corner of the block.
            None
        };
        match corner {
            Some(base) => {
                let chosen = (!self.is_rotary()).then(|| placement.chosen_corner()).flatten();
                let corner = match chosen {
                    Some(chosen) => chosen,
                    None if placement.flip && !self.is_rotary() => {
                        // The same physical corner of the block, carried through the fold.
                        let s = base.signs();
                        if placement.mirrors_y() {
                            CamCorner::of_signs(s[0] < 0.0, s[1] > 0.0)
                        } else {
                            CamCorner::of_signs(s[0] > 0.0, s[1] < 0.0)
                        }
                    }
                    None => base,
                };
                let signs = corner.signs();
                SetupZero {
                    corner: Some(corner),
                    zero: [signs[0] * size[0] / 2.0, signs[1] * size[1] / 2.0, z],
                    chosen: chosen.is_some(),
                    plain: corner == CamCorner::FrontLeft && z.abs() < 1e-9,
                }
            }
            None => {
                let zero = if placement.flip && !self.is_rotary() {
                    if placement.mirrors_y() {
                        [self.origin.zero[0], -self.origin.zero[1], self.origin.zero[2]]
                    } else {
                        [-self.origin.zero[0], self.origin.zero[1], self.origin.zero[2]]
                    }
                } else {
                    self.origin.zero
                };
                SetupZero { corner: None, zero, chosen: false, plain: self.origin.default }
            }
        }
    }

    /// **The zero sentence for one side**, machine-written: the physical corner, the sign
    /// convention each axis runs in, and the span of numbers the program therefore carries.
    ///
    /// This is what replaces the paragraph an operator typed onto side B's sheet by hand ("X0 Y0 =
    /// the blank's BACK-LEFT corner … every Y in the program is negative … subtract 174.625 from
    /// Y"). It is generated from the same [`CamJob::setup_zero`] the post shifts every coordinate
    /// with, so it cannot describe a file other than the one beside it.
    pub fn setup_zero_sentence(&self, setup: u8) -> String {
        let zero = self.setup_zero(setup);
        let Some(corner) = zero.corner else {
            // A point of the part, the machine or the rotate axis: named by its own label, and the
            // numbers that go with it in the blank's frame so the operator can measure it.
            let p = [zero.zero[0] + self.stock.size[0] / 2.0, zero.zero[1] + self.stock.size[1] / 2.0, zero.zero[2]];
            return format!(
                "{} — zero at X {:.2} Y {:.2} Z {:.2} mm in the blank's frame",
                self.origin.label, p[0], p[1], p[2]
            );
        };
        let z_face = if zero.zero[2].abs() < 1e-9 { "top" } else { "bottom" };
        format!(
            "X0 Y0 = the blank's {} corner as it lies for this setup{}, {}; Z0 = the blank's {z_face} face and every Z is measured from it",
            corner.words(),
            if zero.chosen { " (this side's own zero, chosen for it)" } else { "" },
            self.zero_sign_clause(corner)
        )
    }

    /// The sign convention and the numeric span of each axis a program through `corner` carries —
    /// the half of the zero sentence that an operator corrects a posted file by hand for.
    fn zero_sign_clause(&self, corner: CamCorner) -> String {
        let size = self.stock.size;
        let signs = corner.signs();
        let span = [-signs[0] * size[0], -signs[1] * size[1]];
        let dir_x = if span[0] < 0.0 { "LEFT" } else { "RIGHT" };
        let dir_y = if span[1] < 0.0 { "FRONT" } else { "BACK" };
        format!(
            "X increases toward the {dir_x} and every X word is {:+} … 0.00 mm, Y increases toward the {dir_y} and every Y word is {:+} … 0.00 mm",
            span[0], span[1]
        )
    }

    /// The sentence a program's own header prints about its zero, sized for a comment line: the
    /// corner, the face Z0 is on, and the sign convention every coordinate follows.
    pub fn zero_note(&self, setup: u8) -> String {
        let zero = self.setup_zero(setup);
        match zero.corner {
            Some(corner) => format!(
                "at the blank's {} corner on its {} face — {}",
                corner.words(),
                if zero.zero[2].abs() < 1e-9 { "top" } else { "bottom" },
                self.zero_sign_clause(corner)
            ),
            None => self.origin.label.clone(),
        }
    }

    /// Whether a setup's zero is the implicit one — front-left corner, top face — that every
    /// program posted before an origin could be picked had, and whose `stock.origin: top_center`
    /// line already says where it is.
    ///
    /// Only a **one-program** job may leave it implicit: on a two-sided job the same words describe
    /// two programs written from different corners of the block, and a reader of either file has to
    /// be able to tell which corner its numbers are measured from — so both sides state it.
    pub fn zero_is_plain(&self, setup: u8) -> bool {
        self.setup.setup_count() <= 1 && self.setup_zero(setup).plain && self.origin.note().is_none()
    }

    /// The job as the `toolpath.json` contract the post processes, for one setup.
    ///
    /// A two-sided job is two programs — side A on the blank as it is clamped, side B after it has
    /// been turned over — so the operations are filtered to the setup being posted. A one-setup
    /// job (every operation on setup 0) comes out of here exactly as it always did.
    fn toolpath_of(&self, setup: u8) -> Toolpath {
        // Every tool the job holds, not only the first: the post's tool-change loop loads a tool
        // whenever an operation names a different one, so a three-tool job is three `M6` lines
        // from this one call.
        let mut tp = Toolpath::new(self.stock.clone(), self.tools.iter().map(|t| t.tool.clone()).collect());
        // The machine block the document carries is the profile's, so a toolpath.json read by
        // anything else says which machine it was planned for and which offset to select.
        tp.machine.post.clone_from(&self.machine.post);
        tp.machine.work_offset.clone_from(&self.machine.dialect.wcs);
        // The work zero, read from the one resolution the sheet and the anchors read too.
        //
        // **This is where side B's program used to disagree with its own setup sheet.** The post
        // translated by `self.origin.zero`, which never moves for a flipped side, while the page,
        // the anchors and the advice reflected that point across the fold: the file was written
        // for the old corner and the page named the new one, and following the page cut the part a
        // blank-length off. A job that left zero on the blank's front-left corner writes nothing
        // extra here — `stock.origin` already says `top_center`, and every program posted before
        // an origin could be picked stays byte-identical. Every other setup states its corner and
        // the point, and the post subtracts exactly that into every coordinate.
        if !self.zero_is_plain(setup) {
            let zero = self.setup_zero(setup);
            tp.stock.origin = if zero.corner.is_some() { "corner".to_string() } else { self.origin.token.clone() };
            tp.stock.zero = Some(zero.zero);
            tp.stock.zero_note = self.zero_note(setup);
        }
        // The spindle word the post writes. An `M3` job writes nothing here, so every program
        // posted before a rotation could be chosen is byte-identical; an `M4` job says so, and the
        // post writes the word the planner walked the passes for.
        if self.rotation == cam_core::direction::SpindleRotation::CounterClockwise {
            tp.machine.spindle = Some("m4".to_string());
        }
        // The anchor offsets the controller's zero entry takes, mm from each L-bracket: the number
        // an operator types instead of deriving it on the keypad. A machine whose plate has no
        // published anchor positions writes none, and its programs are byte-identical.
        tp.stock.anchors = self.anchor_offsets(setup);
        tp.operations = self.operations.iter().filter(|o| self.setup_of(&o.id) == setup).cloned().collect();
        for w in &self.warnings {
            tp.warn(w.clone());
        }
        tp
    }

    /// The job as the `toolpath.json` contract: the program side A runs, which is the whole
    /// program of a one-setup job.
    ///
    /// Kept for the callers that only ever post one side; `toolpath_of(0)` is the same thing and
    /// is what a two-setup job's poster uses, one call per side.
    #[allow(dead_code)]
    fn toolpath(&self) -> Toolpath {
        self.toolpath_of(0)
    }

    /// The whole program of a rotary job: every setup's operations, in the order the setups
    /// turn, as one `toolpath.json` document. A job with one setup comes out exactly as
    /// [`CamJob::toolpath_of`] does; a four-index job is four groups of operations the post turns
    /// A between.
    fn toolpath_program(&self) -> Toolpath {
        if !self.is_rotary() || self.setup.setup_count() <= 1 {
            return self.toolpath_of(0);
        }
        let mut tp = self.toolpath_of(0);
        tp.operations.clear();
        for s in 0..self.setup.setup_count() {
            let i = u8::try_from(s).unwrap_or(u8::MAX);
            tp.operations.extend(self.operations_of(i).cloned());
        }
        tp
    }

    /// Which setup an operation runs in: the one the document's operation names. An operation
    /// the document does not know — nothing plans one — is side A.
    pub fn setup_of(&self, id: &str) -> u8 {
        self.setup.operations.iter().find(|s| s.id == id).map_or(0, |s| s.setup)
    }

    /// Whether the blank is held in the 4th axis.
    pub fn is_rotary(&self) -> bool {
        self.setup.rotary.is_some()
    }

    /// Where the rotary axis is in the stock frame, Y mm: 0 unless the job states a measured
    /// centre for a blank that is not hung on the axis.
    pub fn rotary_axis_y(&self) -> f64 {
        self.rotary_blank.as_ref().map_or(0.0, |r| r.axis[0])
    }

    /// Where the rotary axis is in the stock frame, Z mm.
    ///
    /// The axis is *not* derived from the stock's height any more: a rectangular bar's top is
    /// where its wide side stands at A0 and its narrow side at A90, and the frame's Z = 0 is the
    /// highest the blank ever reaches (so a cut depth is never positive). The axis is resolved
    /// once, when the job is planned, and every consumer reads it from here.
    pub fn rotary_axis_z(&self) -> f64 {
        self.rotary_blank.as_ref().map_or(-self.stock.size[2] / 2.0, |r| r.axis[1])
    }

    /// The blank's cross-section, when it is held in the 4th axis.
    pub fn blank_section(&self) -> Option<&BlankSection> {
        self.rotary_blank.as_ref().map(|r| &r.section)
    }

    /// Whether the blank is a **bar that is not square** — the one section whose top is not the
    /// top of the box drawn round it, and so the one whose standing material is measured from the
    /// section. Round stock and a square bar stand to the same height at every index the shop
    /// names, so their face passes keep their numbers exactly.
    pub fn is_rotary_bar(&self) -> bool {
        self.blank_section().is_some_and(|s| s.is_bar() && (s.width - s.height).abs() > 1e-9)
    }

    /// Where the material reaches at one index, about the axis, mm: how wide and how tall the
    /// blank stands with the machine turned to `a_deg`. `None` on a flat job.
    pub fn section_at(&self, a_deg: f64) -> Option<SectionAt> {
        self.blank_section().map(|s| s.at(a_deg))
    }

    /// The Z of the top of the **material** at one index, in the stock frame, mm — not the top of
    /// the box the blank is drawn in.
    ///
    /// A 50 × 20 bar in a frame whose datum is the highest the bar reaches (25 mm above the axis)
    /// has its top at −15 when it lies on its wide side and at 0 when it stands on its narrow one.
    /// This is the surface a face pass starts on, and the reason one does not cut 15 mm of air.
    pub fn blank_top_at(&self, a_deg: f64) -> f64 {
        // Both terms are in the **stock** frame: `rotary_axis_z` is the axis's height below the
        // frame's top and `top_at` is measured from the axis, so the frame's model Z (`frame.top`)
        // must not be subtracted a second time — that is what turned round stock's face into a
        // positive depth.
        match self.blank_section() {
            Some(s) => self.rotary_axis_z() + s.top_at(a_deg),
            None => 0.0,
        }
    }

    /// The X/Y footprint the material has at one index, mm in the stock frame: the rectangle a
    /// face pass rasters over and the grid the stock model is read on. A flat job's blank is its
    /// own box, whatever the index says.
    pub fn blank_bounds_at(&self, a_deg: f64) -> cam_core::geom::Bounds {
        match self.blank_section() {
            Some(s) => s.bounds_at(self.stock.size[0], a_deg),
            None => self.stock.xy_bounds(),
        }
    }

    /// The box a height map has to cover to hold the blank at **every** index: the blank's length,
    /// and the widest and tallest the section stands over the indexes this job turns to.
    ///
    /// Round stock and a square bar measure the same at every index, so their envelope is their own
    /// `stock.size` and every field built for one is the field it always was. A 55 × 25 bar indexed
    /// to A0 and A90 is 55 wide standing on its narrow side, so its grid is 55 wide and 55 deep —
    /// a 25-wide grid would clip the material the machine swings to.
    pub fn stock_envelope(&self) -> [f64; 3] {
        let Some(s) = self.blank_section() else { return self.stock.size };
        // The field's Z is the span from the datum (the highest the material ever reaches) down to
        // the lowest point the material ever stands at, so a bar is 25 + 25 = 50 deep where it is
        // 20 thick: the frame's Z = 0 is the top of the *swing*, and the bar hangs below it. A
        // cylinder and a square both measure `reach - low = diameter`, which is `stock.size[2]`,
        // so their envelope is their own stock and every field built for one is unchanged.
        let (mut half_y, mut low, mut reach) = (0.0_f64, f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..self.setup.setup_count() {
            let at = s.at(self.setup.index_of(i));
            half_y = half_y.max(at.y[0].abs()).max(at.y[1].abs());
            low = low.min(at.z[0]);
            reach = reach.max(at.z[1]);
        }
        if !low.is_finite() || !reach.is_finite() {
            return self.stock.size;
        }
        let thickness = (reach - low).max(1e-3);
        [self.stock.size[0], (2.0 * half_y).max(1e-3), thickness]
    }

    /// Where the program's work zero sits on the plate for one setup, mm from the plate's
    /// front-left corner — the frame the machine profile's anchors and holes are in.
    ///
    /// One derivation, [`CamJob::setup_zero`], which the post also reads: the sheet's `Zero` line
    /// and anchors, the program's header and its actual coordinate shift, and `cam.flip.plan`'s
    /// advice all come from it, so a page cannot name a corner the file did not use.
    pub fn zero_on_plate(&self, setup: u8) -> [f64; 2] {
        // Side B is the blank turned over on the plate: the placement decides where its centre
        // lands, and a pinned flip lands it reflected. `setup_views` is the one computation of
        // that, so the sheet, the drawing and this number cannot disagree — side A included.
        let centre = crate::cmd::cam_flip::setup_views(self).get(usize::from(setup)).map_or(self.blank.centre, |s| s.blank_xy);
        let zero = self.setup_zero(setup).zero;
        [centre[0] + zero[0], centre[1] + zero[1]]
    }

    /// The work zero's X/Y distance from each of the machine's L-bracket anchors, mm, for one
    /// setup — the two numbers the Carvera's zero entry asks the operator to type.
    ///
    /// Empty when the machine's profile publishes no anchor positions: an invented number here is
    /// worse than none, because the operator would type it into the controller and cut the part
    /// off its clamp.
    pub fn anchor_offsets(&self, setup: u8) -> Vec<cam_core::model::Anchor> {
        // A 4th-axis job's zero is the chuck end of the centreline, not a corner on the plate: the
        // controller's anchor entry is an X/Y distance for a flat job and an **X-only** one for
        // 4-axis work (`makera-ecosystem.md` §2, the controller's task-config table: "work origin =
        // X/Y distance from anchor 1 or 2 (4-axis: X only)"), and a Y offset calculated against a
        // zero that is not in play is a number an operator would type into the machine. A rotary
        // program therefore carries none, and stays byte-identical to what it was.
        if self.is_rotary() {
            return Vec::new();
        }
        let Some(anchors) = self.machine.bed.anchors.as_ref() else {
            return Vec::new();
        };
        let zero = self.zero_on_plate(setup);
        anchors.points.iter().map(|a| cam_core::model::Anchor { id: a.id, x: zero[0] - a.x, y: zero[1] - a.y, corner: a.corner.clone() }).collect()
    }

    /// The index an operation is turned to, degrees: the setup it names. 0 on a flat job.
    pub fn a_of_op(&self, id: &str) -> f64 {
        self.setup.index_of(usize::from(self.setup_of(id)))
    }

    /// How many setups the program has, as the number the post turns through.
    pub fn setup_count(&self) -> usize {
        self.setup.setup_count()
    }

    /// What a setup is called on the sheet and in the program's header: `A`, `B`, and a rotary
    /// job's `a at A90`. One spelling for both, so a file and the page beside it agree.
    pub fn setup_label(&self, index: usize) -> String {
        setup_name(self, index)
    }

    /// The job's operations for one setup, in the order the program runs them.
    pub fn operations_of(&self, setup: u8) -> impl Iterator<Item = &Operation> {
        self.operations.iter().filter(move |o| self.setup_of(&o.id) == setup)
    }

    /// The features a plan for `setup` named as ones it could not cut, replacing whatever that
    /// setup's list said before.
    ///
    /// The other setup's list is untouched: a skip is a statement about **one program**, and a
    /// two-sided job planning side B must not erase what side A's program still cannot cut.
    #[allow(dead_code)]
    pub(crate) fn set_skips(&mut self, setup: u8, list: Vec<solidcraft_doc::cam::CamSkip>) {
        self.setup.skipped.retain(|s| s.setup != setup);
        self.setup.skipped.extend(list);
        // A plan that names this setup's leftovers replaces what a **rebuild** of the setup found
        // unpublishable: those rows are in the new plan's hands now, and a list that still carried
        // them would name material twice — once as dropped and once as cut or declined anew.
        self.rebuild_declines.retain(|s| s.setup != setup);
    }

    /// R10-P1-04: Replace only the proposal's own `setup.skipped` entries for `setup` AFTER
    /// post-accept settlement, preserving freshly generated `self.rebuild_declines` records.
    pub(crate) fn set_plan_skips(&mut self, setup: u8, list: Vec<solidcraft_doc::cam::CamSkip>) {
        self.setup.skipped.retain(|s| s.setup != setup);
        self.setup.skipped.extend(list);
    }

    /// The features a plan named as ones it could not cut for one setup's program, in the order
    /// the planner named them — the plan's own list first, then whatever this session's rebuild of
    /// the same program had to leave out (see [`CamJob::rebuild_declines`]).
    pub fn skips_of(&self, setup: u8) -> impl Iterator<Item = &solidcraft_doc::cam::CamSkip> {
        self.setup
            .skipped
            .iter()
            .chain(self.rebuild_declines.iter())
            .filter(move |s| s.setup == setup)
    }

    /// Replace what the plan for `setup` measured each of its rows to leave. The other setup's
    /// readings are untouched, for the same reason its skips are: a residual is a statement about
    /// one program, and planning side B must not erase side A's numbers.
    pub(crate) fn set_residuals(&mut self, setup: u8, list: Vec<solidcraft_doc::cam::CamResidual>) {
        self.setup.residual.retain(|r| r.setup != setup);
        self.setup.residual.extend(list);
    }

    /// What each row of one setup's program was measured to leave standing, as the plan reported it.
    pub fn residuals_of(&self, setup: u8) -> impl Iterator<Item = &solidcraft_doc::cam::CamResidual> {
        self.setup.residual.iter().filter(move |r| r.setup == setup)
    }

    /// The lowest Z any planned operation reaches, mm in the stock frame, or 0 when there is
    /// none.
    pub fn deepest(&self) -> f64 {
        self.operations.iter().map(cam_core::model::Operation::min_z).fold(0.0_f64, f64::min)
    }

    /// **The finest cell any pass in this program reads the part's own surface at**, mm.
    ///
    /// A surface pass (`waterline`, `parallel`, `pencil`, `rough3d`) is planned on a height map of
    /// the part at the cell its operation states, and every statement its report makes — the cusp,
    /// the corner it cannot reach — is true of *that* map. `cam.verify` builds its own target of
    /// the part at the cell it is asked for, and a target coarser than a pass's own map is a
    /// different surface: on a dome faceted to the check's own tolerance the two disagree by more
    /// than the gouge tolerance at every crest, and the check then reports the plan's own correct
    /// move as a gouge. So the default cell of a check is the finest map the program was planned
    /// on, and an operator who asks for a coarser one is still obeyed.
    ///
    /// `None` is a program with no surface pass, which is every 2.5D job: those are judged at the
    /// check's own default, as they always were.
    pub(crate) fn finest_surface_cell(&self) -> Option<f64> {
        self.setup
            .operations
            .iter()
            .filter(|op| {
                ["waterline", "parallel", "pencil", "rough3d"]
                    .iter()
                    .any(|kind| op.op.trim().eq_ignore_ascii_case(kind))
            })
            .filter_map(|op| op.cell)
            .chain(self.micro_cell())
            .filter(|cell| cell.is_finite() && *cell > 0.0)
            .reduce(f64::min)
    }

    fn micro_cell(&self) -> Option<f64> {
        self.tools.iter().filter(|t| t.tool.kind == cam_core::ToolType::Flat && t.tool.diameter <= DEFAULT_CELL_MM)
            .map(|t| t.tool.radius()).filter(|r| *r > 0.).reduce(f64::min)
    }

    /// The tool an operation runs with: the one in `number`'s slot, or the job's first when the
    /// operation names none.
    pub fn tool_for(&self, number: Option<i64>) -> Option<&JobTool> {
        match number {
            None => self.tools.first(),
            Some(n) => self.tools.iter().find(|t| t.number == n),
        }
    }

    /// The cutter each operation runs with, by ATC slot: what the simulator needs to sweep each
    /// move at the radius of the tool that cut it.
    pub(crate) fn radius_of_slot(&self, number: i64) -> f64 {
        self.tool_for(Some(number)).map_or_else(|| self.tool.radius(), |t| t.tool.radius())
    }
}

/// The Manufacture workspace's simulated stock: the job's timed motion, the clock, and what makes
/// a later call the same simulation rather than a different one.
///
/// The field is kept as a cache and carried between calls ([`CamSim::frame`]): a step forward cuts
/// only the moves the clock crossed, which is what a scrub step costs, and the grid that leaves is
/// the grid a rebuild leaves — so the motion, not the cache, still decides what the reply says.
/// View state as far as the document is concerned, like the job: the `cam.*` commands change it,
/// and it is never saved.
#[derive(Clone, Debug)]
pub struct CamSim {
    /// Every move of the job's plan, in the order it runs, timed.
    pub moves: Vec<Move>,
    /// The 4th-axis index each move runs at, degrees — one per move in `moves`. Empty on a job
    /// whose ops carry no index, so a flat job's sim carries nothing new.
    pub index: Vec<f64>,
    /// The times, seconds from the start, at which the 4th axis turns to a new index. The field is
    /// cut from the blank again at each one: a height field is a picture taken from one direction,
    /// and a face that has come round is a different picture. Empty on a flat job.
    pub boundaries: Vec<f64>,
    /// Which of those segments the field carried in `carried` belongs to.
    seg: usize,
    /// The cutter's radius, mm.
    pub radius: f64,
    /// How long the motion runs, seconds.
    pub seconds: f64,
    /// The cell size the caller asked for, mm.
    pub cell_mm: f64,
    /// The stock the field is over, `[x, y, z]` mm.
    pub stock: [f64; 3],
    /// The blank's section and axis, when the job is held in the 4th axis; `None` on a flat job.
    /// The field at each index is built from **it**, so a bar's own shape is the material the
    /// simulation starts with rather than the box drawn round it.
    ///
    /// `rotary.axis` is already in the stock frame (`z = 0` at the highest the blank ever reaches),
    /// which is the frame the moves and the field are in: nothing here has to subtract the frame's
    /// top again. A second subtraction is exactly the bug that made a bar's face sit at twice its
    /// real depth and cut nothing.
    pub rotary: Option<RotaryBlank>,
    /// How far into the motion the clock is, seconds.
    pub time: f64,
    /// What the job looked like when the field was built: a run against a job that has changed
    /// since would report a field of a job that no longer exists.
    pub fingerprint: String,
    /// **The stock this setup starts from**, as a field at the simulator's own cell size: `Some`
    /// for a later setup, whose block is the previous setup's cut stock turned over, and `None` for
    /// setup A, which starts from the blank. The field every segment is rebuilt from — see
    /// [`CamSim::frame`].
    start: Option<Field>,
    /// Which setup's program this is: `0` is side A, `1` the blank turned over.
    pub setup: usize,
    /// What `start` is, in words (see [`StockModel::words`]): the sentence the reply carries, so a
    /// field can never be reported without saying which block it is of.
    pub stock_from: String,
    /// The field the clock stands at, and the time it is for.
    ///
    /// A step *forward* cuts only what the cutter swept since that time ([`cam_field::advance`]),
    /// which is what a scrub step costs; replaying every move of the program for every step is
    /// what it used to cost, and it is the whole of `cam.sim.run`'s time on a fine field. A step
    /// *back*, or a run after a `cam.sim.run` that moved the clock, rebuilds from the untouched
    /// stock: material does not go back on, so there is nothing to carry. The field is kept out of
    /// [`CamSim`]'s own equality and of every reply: it is a cache, and the reply is built from it.
    carried: Option<(f64, Field)>,
}

impl Session {
    /// **The stock a setup is cut out of**, as a height field at `setup`'s own top — the block the
    /// Manufacture viewport's simulation must start on.
    ///
    /// Setup A is the blank. A later setup is the block the setup before it left, turned over: the
    /// same field `cam.sim.reset {setup}` builds its own simulation on. The window keeps its own
    /// finer field for the playback, and asking the engine for the starting field is what makes the
    /// picture and the arithmetic one stock — a window that drew a blank for side B while the engine
    /// planned the turned block would show the operator a plate that is not on the machine.
    ///
    /// Refuses where the plan refuses: a flip that cannot be resolved has no stock to start on, and
    /// the answer to that is a sentence, never a blank.
    pub fn cam_setup_stock(&self, setup: u8, cell: f64) -> Result<Field> {
        let job = self.cam.as_ref().ok_or_else(|| bad("cam.sim.reset", "there is no CAM job yet: create one with `cam.job.create`"))?;
        if usize::from(setup) >= job.setup_count() {
            return Err(bad(
                "cam.sim.reset",
                format!("setup {} does not exist: this job has {}", setup_label(setup), setup_choices(job.setup_count())),
            ));
        }
        start_stock(self, job, setup, "cam.sim.reset").map(|m| m.field_on(cell))
    }
}

impl CamSim {
    /// The pristine blank of this job at one index, as the field is built: the box the height map
    /// covers, with the material standing where the blank's section really is at that index.
    ///
    /// A flat job, round stock and a square bar all come back as [`Field::at_cell`] of the stock —
    /// the field they have always been. A bar that is not square stands at a different height at
    /// each index, and its face is not the top of the box the frame is measured in; the cells
    /// beside it hold nothing.
    pub fn blank_at(&self, a_deg: f64) -> Field {
        let Some(rb) = &self.rotary else { return Field::at_cell(self.stock, self.cell_mm) };
        let s = &rb.section;
        if (s.width - s.height).abs() <= 1e-9 {
            return Field::at_cell(self.stock, self.cell_mm);
        }
        let at = s.at(a_deg);
        // Where the bar's face stands below the field's datum, mm: the axis's own height in the
        // stock frame (`rb.axis[1]`, negative — the frame's Z = 0 is the highest the blank ever
        // reaches) plus how far the material stands above the axis at this index. Both terms are
        // already in the stock frame, so `frame_top` must not come into it a second time.
        let top = -(rb.axis[1] + s.top_at(a_deg));
        let (y0, y1) = (at.y[0], at.y[1]);
        Field::on_section(self.stock, self.cell_mm, top, at.z_span(), |_, y| y >= y0 && y <= y1)
    }

    /// The stock as it stands at the clock, and the numbers that describe it.
    ///
    /// The field is carried between calls: a run to a later time cuts the moves the clock crossed,
    /// and only those. The grid this leaves is the one a rebuild leaves — [`cam_field::advance`]
    /// anchors a move's pieces to the move's own start, so cutting a move in steps cuts it as one
    /// call does — which is what keeps every published number (the checksum, `removed_pct`,
    /// `min_z`) the same as before the cache existed.
    fn frame(&mut self) -> cam_field::Frame {
        let t = self.time;
        let seg = self.boundaries.iter().filter(|b| **b <= t + 1e-12).count();
        let from = if seg == 0 { 0.0 } else { self.boundaries[seg - 1] };
        let grid = match self.carried.take() {
            // Forward: the field already holds everything up to `at`, so only the crossing is cut.
            Some((at, mut grid)) if self.seg == seg && t > at + 1e-12 => {
                cam_field::advance(&self.moves, &mut grid, at, t);
                grid
            }
            // The same moment: the field is the answer.
            Some((at, grid)) if self.seg == seg && (t - at).abs() <= 1e-12 => grid,
            // Backwards, a new index, or nothing carried yet: cut the stock from the start of the
            // segment this time belongs to. A turn of the 4th axis shows the next face from the
            // blank it is cut out of, not the face that was facing up before.
            _ => {
                // Which index this stretch of the program runs at: the first move that has not
                // finished at `from`. A bar's own face is where the field starts, at that index.
                let at = self.moves.iter().position(|m| m.t1 > from + 1e-12).unwrap_or(0);
                let a = self.index.get(at).copied().unwrap_or(0.0);
                // A carried setup's stock is the block the previous setup left, not the blank: the
                // field starts with those cuts already in it. Everything else is rebuilt as it was.
                let mut grid = match &self.start {
                    Some(start) => start.clone(),
                    None => self.blank_at(a),
                };
                cam_field::advance(&self.moves, &mut grid, from, t);
                grid
            }
        };
        self.seg = seg;
        // Moves played up to `t`, and the ones among them that reached the material: counted the
        // way [`cam_field::build`] counts them, so a carried step reports the same pair a rebuild
        // does. Nineteen thousand moves are nothing next to the cut itself.
        let (mut played, mut cut_moves) = (0usize, 0usize);
        for m in &self.moves {
            if m.t0 >= t {
                break;
            }
            played += 1;
            let span = m.t1 - m.t0;
            let f = if span <= 1e-9 { 1.0 } else { ((t - m.t0) / span).clamp(1e-9, 1.0) };
            let to_z = m.from[2] + (m.to[2] - m.from[2]) * f;
            if to_z < -1e-9 || m.from[2] < -1e-9 {
                cut_moves += 1;
            }
        }
        let removed = grid.removed_fraction();
        let deepest = grid.deepest();
        // Nothing cut is 0, not -0: the reply is read by an agent, and "-0.0 mm" reads as a cut.
        let min_z = if deepest > 0.0 { -deepest } else { 0.0 };
        self.carried = Some((t, grid.clone()));
        cam_field::Frame { grid, removed, min_z, time: t, cut_moves, played }
    }

    /// The field the clock is at, for the viewport to draw.
    pub fn field(&mut self) -> cam_field::Field {
        self.frame().grid
    }

    /// **How much of this setup's program cuts air**, on the stock it starts from.
    ///
    /// A rebuilt walk of the whole program on a copy of the starting field: every cutting move is
    /// swept in order and counted by whether anything came off. This is the check a second setup
    /// needs — its block is the first setup's result, so a row planned as though the material were
    /// still there is a pass through an opening that already exists, and no per-operation figure
    /// can see it.
    pub fn air(&self) -> cam_field::Air {
        let base = match &self.start {
            Some(start) => start.clone(),
            None => self.blank_at(self.index.first().copied().unwrap_or(0.0)),
        };
        cam_field::air_moves(&self.moves, &base)
    }
}

/// What makes one job different from the next for the simulator: its stock, its cutter and what
/// each operation plans. A job that differs anywhere in that is not the job the field was built
/// from, however small the change.
fn job_fingerprint(job: &CamJob) -> String {
    // The frame is in it: a part placed elsewhere in its blank is a different cut on the same
    // stock, and two jobs whose segments happen to come out the same length are not the same job.
    let mut s = format!(
        "{:.6}x{:.6}x{:.6}/{:.6}@{:.6},{:.6},{:.6}",
        job.stock.size[0], job.stock.size[1], job.stock.size[2], job.tool.diameter, job.frame.centre.x, job.frame.centre.y, job.frame.top
    );
    // Every cutter is in it: two jobs that differ only by which tool cuts a pass are not the same
    // job, and a field built for one must not be reused for the other.
    for t in &job.tools {
        s.push_str(&format!("|{}:{:.6}", t.tool.id, t.tool.diameter));
    }
    for op in &job.operations {
        s.push_str(&format!("|{}:{}:{}:{:.6}", op.id, op.kind.as_str(), op.segments.len(), op.min_z()));
    }
    s
}

const JOB_CONTRACT: TypedContract<CamNoParams> = TypedContract::new();
const JOB_CREATE_CONTRACT: TypedContract<CamJobParams> = TypedContract::new();
const JOB_SET_CONTRACT: TypedContract<CamJobSetParams> = TypedContract::new();
const TOOLS_SET_CONTRACT: TypedContract<CamToolsSetParams> = TypedContract::new();
const TOOLPATH_SET_CONTRACT: TypedContract<CamToolpathSetParams> = TypedContract::new();
const ADD_CONTRACT: TypedContract<CamAddParams> = TypedContract::new();
const REMOVE_CONTRACT: TypedContract<CamRemoveParams> = TypedContract::new();
const MOVE_CONTRACT: TypedContract<CamMoveParams> = TypedContract::new();
const EXPORT_CONTRACT: TypedContract<CamExportParams> = TypedContract::new();
const VERIFY_CONTRACT: TypedContract<CamVerifyParams> = TypedContract::new();
const ACCEPT_CONTRACT: TypedContract<CamAcceptParams> = TypedContract::new();
const MACHINABILITY_CONTRACT: TypedContract<CamMachinabilityParams> = TypedContract::new();
const PATH_CONTRACT: TypedContract<CamPathParams> = TypedContract::new();
const SIM_RESET_CONTRACT: TypedContract<CamSimResetParams> = TypedContract::new();
const SIM_RUN_CONTRACT: TypedContract<CamSimRunParams> = TypedContract::new();
const SIM_FIELD_CONTRACT: TypedContract<CamSimFieldParams> = TypedContract::new();
const SIM_CHECK_CONTRACT: TypedContract<CamSimCheckParams> = TypedContract::new();
const VIEW_SET_CONTRACT: TypedContract<CamViewSetParams> = TypedContract::new();
const VIEW_CONTRACT: TypedContract<CamViewParams> = TypedContract::new();
const RENDER_CONTRACT: TypedContract<CamRenderParams> = TypedContract::new();

/// How the Manufacture viewport draws the simulated stock.
///
/// `gpu` submits the stock's geometry ([`crate::cmd::cam_mesh`]) to the GPU renderer as one
/// scene, so a depth buffer decides what covers what and the stock is lit like the model in the
/// design viewport; `painter` is the path the workspace shipped with, flat quads through egui in
/// a hand-written sort order.
///
/// `gpu` is the default: it is the faster and better-looking path at the pinned 402f frame
/// (~4 ms a frame against the painter's ~105 ms, and only it draws the pocket as recessed
/// geometry). Two things had to be true before it could be the default, and both are:
/// an upload the device refuses keeps the block that fitted and the scene that was drawn,
/// reports the bytes and does not advance the scene's key (`crates/gpu/src/view.rs`), and the
/// stock's material carries the depth ramp that keeps a floor below the top's tone. A step that
/// cuts nothing re-encodes nothing, and the renderer skips a scene whose key it already holds,
/// so scrubbing pays for the bands the cutter actually moved.
///
/// It remains only a request: a window with no GPU draws the painter whatever this says, which
/// is why the painter is never removed. [`StockRender::Painter`] stays a working escape hatch
/// (`cam.render {mode: "painter"}`), the contact point for a machine whose device cannot draw
/// the stock and the A/B reference every measurement of this project was taken on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StockRender {
    /// Flat quads painted through egui, in a hand-written sort order (the fallback, the
    /// reference every measurement of this project was taken on, and what `cam.render` reaches
    /// for on a machine with no usable device).
    Painter,
    /// The stock's own geometry through the GPU renderer, depth-buffered and lit (the default).
    Gpu,
}

impl Default for StockRender {
    fn default() -> StockRender {
        StockRender::Gpu
    }
}

impl StockRender {
    /// The name `cam.render` uses for it.
    pub fn as_str(self) -> &'static str {
        match self {
            StockRender::Painter => "painter",
            StockRender::Gpu => "gpu",
        }
    }

    /// The path a name asks for, or `None` when it names neither.
    pub fn parse(name: &str) -> Option<StockRender> {
        match name.trim() {
            "painter" => Some(StockRender::Painter),
            "gpu" => Some(StockRender::Gpu),
            _ => None,
        }
    }
}

/// Which parts of the Manufacture viewport are drawn over the stock.
///
/// The whole of it is view state — the picture, not the part — but it is kept here, beside
/// [`StockRender`], for the same reason: the window has one place to read it from, and a
/// headless run can be told which frame to describe. A capture that has to show what a cut
/// looks like cannot be judged with a thousand blue lines and a legend on top of it, so every
/// piece of the overlay can be turned off without touching the stock's own appearance.
///
/// Named for the flags rather than "the view": the viewport has its own `CamView` (the camera
/// the picture is projected with), and the two are different things.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct CamViewFlags {
    /// The planned motion, drawn over the stock.
    pub toolpaths: bool,
    /// The stock itself.
    pub stock: bool,
    /// The machine under the stock: the work table, the work origin with its arrows, and the
    /// firmware travel envelope.
    pub table: bool,
    /// The cutter at the simulator's clock.
    pub tool: bool,
    /// The overlay labels: the legend, the per-operation chips and the text on the canvas.
    pub labels: bool,
    /// The face's region: its loops, and the one the current operation targets.
    pub region: bool,
    /// The 4th axis's chuck — its body and the jaws holding the blank — on a job held in one.
    /// Nothing on a flat job, which has no chuck to stand the blank in.
    pub rotary: bool,
    /// The clearance sweep: the padded envelopes `cam.verify` walks round the machine's own
    /// spindle nose, drawn as their boxes. Diagnostic, and **off** by default: on the C1 the
    /// head's envelope is 106 × 166 mm round an 84.84 × 130 mm block, and a fence that size over
    /// the work is not a picture of the machine. The viewport always draws the measured bodies;
    /// this says whether to show what the collision check assumes around them.
    pub envelope: bool,
    /// Per-operation toolpath visibility. An operation not named here is shown; the map only
    /// holds the ones that were turned off (or back on) by name.
    pub ops: BTreeMap<String, bool>,
}

impl Default for CamViewFlags {
    fn default() -> CamViewFlags {
        CamViewFlags {
            toolpaths: true,
            stock: true,
            table: true,
            tool: true,
            labels: true,
            region: true,
            rotary: true,
            envelope: false,
            ops: BTreeMap::new(),
        }
    }
}

impl CamViewFlags {
    /// Whether an operation's toolpath is drawn: shown unless it was turned off by name.
    pub fn op_shown(&self, id: &str) -> bool {
        self.ops.get(id).copied().unwrap_or(true)
    }
}

/// The commands of the Manufacture workspace.
pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.job", "CAM Job", crate::checked!("cam.job", job_state))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("cam")
        .noundo()
        .contract(&JOB_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "no parameters → the Manufacture job as it stands: its stock, tool, the area it machines, every operation \
             with its own numbers, and the whole estimate; `job` is null when there is none",
        ),
    CommandSpec::new("cam.edges", "Cut Edges", crate::checked!("cam.edges", job::edges_state))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("edge_continuity")
        .noundo()
        .output(output_schema_for::<CamEdgesResult>)
        .params(
            "no parameters → the **cut edges** the setup's program leaves standing, read off the in-process stock \
             after every operation has run: each rim's two surfaces, the dihedral angle at the arris measured \
             through the material (90 for a square corner, more for a draft or a ramp), which side the material \
             above it is on, whether a cutter reaches it from above, how tall its wall is and which operation \
             made it — the edge set a `deburr` breaks, and a job whose cuts leave no floor meeting a wall answers \
             with an empty list; setup?: which setup's program to read (default 0); reach_mm?: how close a cutter \
             has to get from above for a rim to count as reachable (default: the smallest cutter in the rack)",
        ),
    CommandSpec::new("cam.job.create", "Create CAM Job", crate::checked!("cam.job.create", job_create))
        .at("MANUFACTURE", "SETUP")
        .icon("cam_job_create")
        .contract(&JOB_CREATE_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "face?: {body, index} of a horizontal face — or the bare `index` `model.faces` / `body_topology` prints, read \
             against the selected body (default: the selected face, else the top face of the selected \
             body); stock?: [x, y, z] mm (default: the body's box plus twice the margin); part_offset?: [x, y, z] mm the \
             part's place in the stock (default [0, 0, 0] = centred, standing on its floor); blank_xy?: [x, y] mm the \
             blank's place on the bed, its centre from the plate's front-left corner (default: the plate's centre; a \
             blank that hangs past the plate is accepted and reported, one off it is refused by `bed.x`/`bed.y`); \
             material?; margin?: mm; \
             face_allowance?: mm above the part a facing pass takes off (default 0.5); tool_diameter?: mm \
             (default 3.175); flutes?; rpm?; feed? mm/min; plunge? mm/min; stepdown? mm; stepover? mm; safe_z?: mm \
             above the stock top to fly at, to clear a clamp (default 5); retract_z?: mm at the end of an operation \
             (default 10, never below safe_z); machine?; tool_number?; shank?; keepouts?: [{name, kind?: box | cylinder | \
             body, min/max? (box), centre/diameter/z? (cylinder), body? (a design body that is the fixture), margin?}] the \
             volumes the program must not enter — a clamp, a fixture plate, the chuck — in the job's own frame (X and Y \
             centred on the blank, Z = 0 at its top), each held to its own margin; an operation is routed around one, a \
             rapid over it, and a cut that has to enter one is refused naming it; tools?: [{number, library?, material?, \
             diameter?, shank?, flutes?, flute_length?, overall_length?, stickout_mm?, substrate?, core_ratio?, holder_compliance_um_per_n?, rpm?, feed?, plunge?, stepdown?, stepover?, \
             kind?, name?}] the job's rack, whole, one cutter per ATC pocket — omitted, the rack the job before this one \
             held is kept, so the flute count and the two lengths an operator set with `cam.tools.set` stay in the \
             pockets when a job is built again; a job that names a cutter of its own (`tool_diameter`, `flutes`, \
             `shank`, `tool_number`, `rpm`, `kind`, a tip or a corner radius) builds that one cutter instead \
             → plans a job for that face, dropping the \
             previous job's operations; the whole setup is saved in the design, so reopening it plans the same job; \
             fails when the face is not horizontal, is not planar, is a mesh body's, encloses no area, or the part \
             does not fit its stock, naming which",
        ),
    CommandSpec::new("cam.job.set", "Set CAM Job", crate::checked!("cam.job.set", job_set))
        .at("MANUFACTURE", "SETUP")
        .icon("settings")
        .contract(&JOB_SET_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "stock?: [x, y, z] mm; part_offset?: [x, y, z] mm the part's place in the blank (X and Y its box centre \
             from the blank's centre, Z its bottom above the blank's floor); blank_xy?: [x, y] mm the blank's centre \
             from the plate's front-left corner; safe_z?: mm above the blank's top the cutter flies at between cuts; \
             retract_z?: mm it retreats to at the end of an operation (refused below `safe_z`); material? → edits the \
             job **in place**: only the numbers named move, and the operations, their order and depths, the work \
             origin, the rack and every keep-out are carried across as they stand, every operation planned again on \
             the blank as it now is. A blank that cannot contain the part — or a `part_offset` that puts it outside \
             one — is refused with the reason, and the job, its toolpaths included, is left exactly as it was. This \
             is the command to change a job's blank with; `cam.job.create` starts a new job and drops the old one's \
             operations",
        ),
    CommandSpec::new("cam.toolpath.add", "Add Toolpath", crate::checked!("cam.toolpath.add", toolpath_add))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("cam_toolpath_add")
        .contract(&ADD_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "op: face | pocket | adaptive | contour | drill | bore | trace | engrave | vcarve; depth?: the floor of the cut, mm below the top of the stock \
             (default: the machined face; required when that face is at the top of the stock; on an `engrave` it is the \
             groove's depth, and on a `vcarve` it is not taken at all — a carve's depth is derived from the region's \
             width); width?: the groove an `engrave` cuts at the surface, mm — the depth follows as (width/2 − \
             tip_radius) / tan(α/2), and a V-bit cuts it with sloped walls (refused on every other operation, and \
             refused together with `depth`, because at a given tip angle they are one number); flat_depth?: the \
             deepest a `vcarve` may cut, mm — the flat left at the bottom of a region wider than the bit's point can \
             reach (default: as deep as the region asks, capped by the bit's flute); skim?: mm the `face` \
             operation takes off the top; side?: outside | inside for a contour (default: outside for a face at the \
             top of the stock, inside for one below it — a parting cut round a blank is `outside`, because `inside` \
             puts the cutter on the part and leaves the offcut standing, and that is the pass whose `tabs` hold the \
             part in the stock), or on | left | right for a `trace` (default: on the line); \
             path?: the line a `trace` follows, in the order it is cut, mm in the job's stock frame \
             ([{\"kind\": \"line\", \"from\": [x0, y0], \"to\": [x1, y1]}, {\"kind\": \"arc\", \"centre\": [cx, cy], \"radius\": r, \
             \"start_deg\": a0, \"sweep_deg\": sweep}, …]) — the pieces have to meet end to start, and the last may end \
             where the first began to close the path; this is the operation that cuts along a line you drew (a slot's \
             centreline, an arc from a sketch, the edge of a body) instead of the boundary of an area, and it takes no \
             `region`; entry?: auto | helix | ramp | plunge — how the cutter gets down (default: `auto`, which ramps in a \
             material that will not take a plunge and plunges in one that will; helix is refused on a contour or a trace, \
             which have no area to spiral down in); lead_in? / lead_out?: {kind: arc | line, size: mm (the arc's radius or \
             the line's length), side?: left | right} — how it gets onto and off the line, at depth, so the wall is entered \
             along a lead instead of being plunged into (contour and trace only); corner_feed?, corner_relief?, transition_feed?, smart_seam?, finish_leads? (opt-in booleans), parallel_mode? (one_way_climb or compensated_bidirectional), overlap?: mm to keep cutting past the seam \
             of a closed contour or trace (default 0, refused on an open path or a trace together with `lead_out`); ramp_angle?: the angle a \
             ramp descends at, degrees (default 2); blocks?: [{when: start | end, lines: [\"M491\", \"(note)\", \"G4 P1\"]}] — literal \
             lines spliced into the program, held to the rule that a block may carry no motion, no tool change and no \
             canned cycle, so a line that would move the machine is refused with its line number and never joins the job; \
             tabs?: {count, width: mm along the path, height: mm above the \
             cut floor, start_deg?} holding bridges for a contour only (the Carvera program that cut end_cap_r7 \
             ran 4 x 5.538 mm x 0.762 mm); face?: {body, index} of another horizontal face of the same body, \
             planned in the job's stock frame (default: the job's own face); copy?: the id of an operation this job already \
             holds → adds that operation again, whole: its face, its region, its depth, its entry, its leads, its tabs, its \
             numbers and its blocks all come with it, planned against the material the program leaves at `index`; give \
             `id` and `index` with it and nothing else, because a copy that also stated `depth` or `face` would be a \
             different operation wearing the saved row's name (the faithful replacement for retyping a saved row's fields, \
             `face` included); bed_holes?: the machine's plate holes a \
             `drill` cuts, by the id printed on the table ([\"P3\", \"C9\"], or [{id, depth}] for a hole with its own \
             floor) — the coordinates are the profile's bed data and the bore the tool's, so no CAM plan is needed; \
             id?: the operation's label — 1 to 64 printable characters with no control character or \
             line break, unique in the job; a name the job already holds is refused by that name \
             (default: the job names it `<op>-<n>`, stepping over a number a hand-named operation \
             already holds); feed?: mm/min; plunge?: mm/min; \
             rpm?: this operation's spindle speed (the post writes an M3 of its own when it differs); stepdown?: mm; \
             stepover?: mm; stock_to_leave?: mm left on the wall for a finishing pass (pocket, adaptive, contour, trace); \
             cut?: {feed, plunge, rpm, stepdown, stepover, stock_to_leave} those same six numbers as the one object \
             `cam.job` reports for an operation's `cut`, so an operation the job already holds can be described again \
             from its own view — any of the six may be left out or null, and a number given here and beside `op` is \
             refused unless the two agree; \
             index?: where in the run order (default: last) → plans the operation with the CAM engine and puts it at \
             that position, returning the job with the face it was planned on, its tabs, its path, its numbers, segment \
             count, cutting length, Z range and estimate; `ops: [{…}, …]` is a list of these objects instead — the \n             fields beside `ops` are the settings they all share (an entry's own value wins; `id`, `index`, `path`, \n             `region`, `tabs`, `edges`, `bed_holes` and `blocks` are each entry's own), planned whole \
             and added only if every one plans, so a batch never leaves half of itself in the job. One request per \
             operation returns the whole job each time, so a hundred operations are a hundred copies of it: a list is \
             how a program of many operations is built, and `solidcraft-cli exec --in FILE|-` carries one too large for \
             a command line",
        ),
    CommandSpec::new("cam.tools.set", "Set Job Tools", crate::checked!("cam.tools.set", tools_set))
        .at("MANUFACTURE", "SETUP")
        .icon("settings")
        .contract(&TOOLS_SET_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "tools: [{number: the ATC slot 1..atc.slots, library?: a `tool.library` id, material?: a preset name, \
             diameter? mm, shank? mm, flutes?, rpm?, feed? mm/min, plunge? mm/min, stepdown? mm, stepover? mm, \
             kind?: flat | ball | drill | engraving | chamfer | thread_mill, name?}, …] → replaces the job's whole \
             rack, keeping its operations on the slots they name and replanning every one of them against the new \
             cutters; refuses a seventh pocketed tool (atc.slots), two tools in one pocket, a number the profile \
             cannot take, a shank no collet holds, and an operation left in a slot the rack does not hold, naming \
             the field; a number above the rack (T7…) is accepted as a manual change the program stops for, and \
             an 8 mm shank is accepted with a warning when the firmware drops its collet",
        ),
    CommandSpec::new("cam.toolpath.set", "Re-tool Toolpath", crate::checked!("cam.toolpath.set", toolpath_set))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("settings")
        .contract(&TOOLPATH_SET_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "id?: the operation's id; index?: its position, 0 first; face?: the horizontal face it is planned on (a `{body, index}` pair, or the number `cam.job` prints for the operation) — a move to another face must also state what it cuts there (`region` or `clear_region`), because the loops are numbered on the face it left; tool: the ATC slot of the job tool it runs with \
             (`cam.job`'s `tools[].slot`) → plans the operation again on that cutter, keeping its depth, its face and \
             its own numbers; region?: {loops|polygon|sketch}, or {kind: face} for the whole face, or {points, column: true} for the stock standing in a hole of the part (the ring a plan row prints), or clear_region; path?: the pieces a `trace` follows, \
             replacing the ones it had (the shape `cam.toolpath.add` takes); entry?: auto | helix | ramp | plunge, \
             replacing the word it had; lead_in? / lead_out?: {kind: arc | line, size: mm, side?: left | right}, or \
             clear_lead_in / clear_lead_out to go back to entering on the geometry; corner_feed?, corner_relief?, transition_feed?, smart_seam?, finish_leads? (opt-in booleans), parallel_mode? (one_way_climb or compensated_bidirectional), overlap?: mm kept cutting past \
             the seam of a closed contour or trace; ramp_angle?: degrees; blocks?: [{when: start | end, lines: […]}] or \
             clear_blocks — literal lines, held to the same rule as on `add` (no motion, no tool change, no canned \
             cycle, refused with its line number); hole_diameter?: or clear_hole_diameter; \
             bed_holes?: the plate holes a `drill` cuts ([\"P3\"], or [{id, depth}]), or clear_bed_holes — the tool the \
             operation runs with is the drill whose diameter the hole is; refuses a slot the job does not hold \
             (naming the ones it does) and a drill given a cut that is not a plunge",
        ),
    CommandSpec::new("cam.toolpath.remove", "Remove Toolpath", crate::checked!("cam.toolpath.remove", toolpath_remove))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("delete")
        .contract(&REMOVE_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params("id?: the operation's id; index?: its position, 0 first → drops that operation and returns the job"),
    CommandSpec::new("cam.toolpath.move", "Reorder Toolpath", crate::checked!("cam.toolpath.move", toolpath_move))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("reorder")
        .contract(&MOVE_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "id?: the operation's id; index?: its position now, 0 first; to: its new position, 0 first (past the end \
             is the end) → moves the operation in the run order, which is the order the program runs them in; the \
             order is part of the setup saved in the design, so it survives a save and a re-render",
        ),
    CommandSpec::new("cam.order", "Order Toolpaths by Cutter", crate::checked!("cam.order", order::order))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("reorder")
        .output(output_schema_for::<CamOrderResult>)
        .params(
            "setup?: which program to order — 0 (default, side A) or a later setup's index; apply?: false (default) \
             reports what the pass would do and touches nothing, true writes the order into the job; advice?: true \
             also reports what grouping would cost on a job whose order the operator set by hand; force?: true \
             overrides a hand-set order → reorders the operations of one setup into one block per cutter, with the \
             same cutter, depth, region and numbers on every row, and reports the order before and after with the \
             tool changes each way. **A tool change is a reliability cost, not a cycle-time one**: the pass exists to \
             spend fewer ATC calls, and every reorder is proved safe first — each row must meet the same material it \
             was planned to meet, cell by cell, against the stock the rows ahead of it leave. A grouping that would \
             bury a row under material another row has not removed, or open material a row was planned to cut solid, \
             is refused by name with the place and the surface, and the order is left exactly as it was. An order the \
             operator set with `cam.toolpath.move` is never rearranged unless `force: true` asks for it",
        ),
    CommandSpec::new("cam.gcode.export", "Export G-code", crate::checked!("cam.gcode.export", gcode_export))
        .at("MANUFACTURE", "POST")
        .icon("cam_gcode")
        .noundo()
        .contract(&EXPORT_CONTRACT)
        .output(output_schema_for::<CamExportResult>)
        .params(
            "path: the file to write (inside the session's allowed folders); post?: carvera (default) | grbl; force?: \
             post the program even though `cam.verify` found a failure — the operator's own call on their own machine, \
             and never silent: the failure count and the findings are written into the program's header comment and \
             onto the setup sheet; preview?: true builds and checks the program exactly as a post does and writes \
             nothing — the reply is the same numbers with `written: false`, which is what the POST card's preflight \
             reads; air_cut?: true posts the same program with every Z word lifted to the job's clearance; air_cut_mm?: \
             a specific lift instead; dry_run?: true writes the **air-cut twin** beside the program — the same moves \
             with every Z word lifted, named `…_dryrun.nc`, with the lift and its source file in the header — and \
             leaves the cutting file at `path` untouched; a dry run with no `air_cut_mm` lifts by the least that \
             clears. Any lift that would still leave flute in the stock is refused with the smallest lift that would \
             work, nothing written → checks the program with `cam.verify` first and writes it through cam-post. A \
             failure — `stock`, `obstacle`, `gouge`, `missed_material`, `collision`, `rapid_into_material`, `below_table`, `through`, \
             `exceeds_flute` — stops \
             the post, and the reply is the findings, naming the operation, the move, how deep and which way, with no \
             file written; `force: true` posts over it. A warning (`load`, `chipload`) never stops a post: it is in the \
             reply's `check` and on the sheet. Fails when the job has no operation, or the post refuses the document, \
             saying why",
        ),
    CommandSpec::new("cam.machinability", "Machinability", crate::checked!("cam.machinability", machinability_state))
        .at("MANUFACTURE", "SETUP")
        .icon("material")
        .noundo()
        .contract(&MACHINABILITY_CONTRACT)
        .output(output_schema_for::<CamMachinabilityResult>)
        .params(
            "cell_mm?: the cell the surface checks read the part at, mm (default 0.20; coarser is faster and \
             blunter, and the cell actually used is printed in the reply); wall_mm?: walls thinner than this are \
             reported, mm (default 0.80, and the number used is printed); min_depth_mm?: the shallowest excavation \
             worth a depth rule, mm (default 0.50) → **what this part needs that the rack cannot give it**, measured \
             before the first toolpath exists. Seven checks, each answering with the measurement it made, the rule \
             it applied and the cutter that would satisfy it: `corner` (the smallest internal corner radius on a \
             machinable face against the narrowest corner the rack's cutters can leave), `narrow` (the widest \
             circle that fits each machinable floor against the narrowest cutter), `reach` (each floor's depth \
             below the stock top against the longest flute of any cutter that fits it, citing the rack's stated \
             flute and overall length), `wall` (thinner than `wall_mm`: a floor or web, or a fin standing proud), \
             `stock` (smaller than the part's own bounds, or not containing it), `degenerate` (zero-area faces and \
             vanishing triangles — the lens-face class that poisons every measurement downstream) and `undercut` \
             (material under a void, which the height map every surface pass reads cannot represent). A finding \
             names `kind`, `severity` (`failure` stops the part being cut as drawn, `warning` is a cost), `where` in \
             **the part's own coordinates**, `measured`, `rule`, `cutter_that_would_do_it` and `suggestion`; the \
             reply also carries the checks that ran and any that were **skipped and why**, so \"nothing found\" is \
             never confused with \"could not look\". Costs one tessellation and one rasterisation: a few hundred \
             milliseconds on a typical body, which is why the Manufacture panel asks on open and the Post \
             preflight repeats the verdict before a program is written"
        ),
    CommandSpec::new("cam.verify", "Verify Program", crate::checked!("cam.verify", verify_state))
        .at("MANUFACTURE", "POST")
        .icon("inspect")
        .noundo()
        .contract(&VERIFY_CONTRACT)
        .output(output_schema_for::<CamVerifyResult>)
        .params(
            "cell_mm?: the height field's cell size in mm (default 0.15, the simulator's); stock?: [x, y, z] mm the \
             field is over (default: the job's own); limit?: the most findings to list (default 24, at most 200); setup?: \
             a | b — which setup's program to check on a two-sided job (default: the whole job, which is every one-setup \
             job and judges side B against side A's map, so name `b` to check the turned-over program on its own) → \
             checks the planned program before it is posted, and every finding names its operation, its move index, \
             its position in the stock frame and its kind. The failures are: `gouge` (the cutter is \
             below the part's own surface), `missed_material` (the complement: material the design says must come off is still standing when the program ends — the part subtracted from the stock and diffed against the simulated field, reported as a place, with the depth still standing and the fraction of its region left), `obstacle` (a move enters a keep-out volume the job declared — a \
             clamp, a fixture, the tailstock — and the finding names it), `collision` (the tool, its shank, its \
             collet or its holder meets the work — material above the flutes or above the whole tool, or a \
             holding tab cut by a later move), `rapid_into_material` (a G0 passes through stock \
             still standing at that point in the program), `below_table` (a Z past the work table's surface, or past \
             the machine's Z travel, where the head has nothing to give), `through` (a cut goes through a floor the \
             design leaves), `exceeds_flute` (an operation takes a deeper pass than the cutter has flute), `spindle` \
             (a move removes material while the spindle is stopped, or a spindle word — M5 or an S change — is \
             written with the cutter still in the work; an air cut that touches nothing needs no spindle and stays \
             clean), `spindle_speed` (the spindle turns at a speed other than the one the operation declares, or above \
             the machine's spindle.max_rpm, with the commanded and actual speeds) and `feed_ceiling` (the feed is past \
             the machine profile's own feeds.max_feed_xy / max_feed_z clamp, or past rpm × flutes × the tool's own \
             maximum chipload — a limit that does not depend on the material); and \
             four warnings that never block a post — `clamp` (a move below the blank's top within the tool's reach \
             of a tapped hole a clamp can bolt into, which names the hole: the check cannot see the bench), `undercut` \
             (material of the part that sits under a void — a sideways groove, a T-slot — or a face that hangs \
             over open air with the part's own material above it — a shelf, a ledge, a dovetail in profile — neither of \
             which a height field can hold and no pass of this program is planned to take off: named `undercut-N` and \
             numbered on, with its area, the depth of its roof or face and, for a banded run, the thickness of the band; \
             the reply's `limits` state the scan's cell, its columns and what \
             it cost in milliseconds, so the warning's price is on the receipt), `load` \
             (heavier than the cutter's material preset) and `chipload` \
             (feed, rpm, diameter and flutes put the chip load outside the band this build uses for the blank's \
             material, which the finding names). Returns the verdict — the worst failure upper-cased (GOUGE, MISSED_MATERIAL, OBSTACLE, \
             COLLISION, RAPID_INTO_MATERIAL, BELOW_TABLE, THROUGH, EXCEEDS_FLUTE, SPINDLE, SPINDLE_SPEED, \
             FEED_CEILING), OK when nothing failed, UNKNOWN \
             when something could not be judged — the failures first with their move index, coordinates, depth and \
             what to change, a `warnings` count beside them, what was walked, and what this check does not model; \
             `cam.gcode.export` runs this check in front of every post and refuses a program with a failure, \
             warnings",
        ),
    CommandSpec::new("cam.verify.accept", "Accept Leftover", crate::checked!("cam.verify.accept", accept::accept))
        .at("MANUFACTURE", "POST")
        .icon("inspect")
        .contract(&ACCEPT_CONTRACT)
        .output(output_schema_for::<CamAcceptResult>)
        .params(
            "at: the place the finding named, [x, y] mm in the stock frame (matched within 0.50 mm, so the sheet's two \
             decimals may be typed as they print); kind?: missed_material | unfinished_allowance, to say which of two \
             findings at one place is meant; op?: the operation, likewise; at_tol_mm?: the box around `at`, from the radius a record is matched back at up to the \
             page's half millimetre (the default) — lower it when two places sit closer together than \
             half a millimetre, so each cell of one narrow channel is a decision of its own; two \
             places standing inside the record's own radius cannot be accepted at all, and are \
             refused with the plan named as the cure; reason: **why** the material is accepted, in \
             the operator's own words (twelve characters and two words at least — a bare `ok` is the checkbox this \
             command replaces); setup?: a | b, required on a two-sided job because an acceptance is about one setup's \
             program and one block; withdraw?: true removes the record again → **records one leftover place as \
             accepted, with the reason, in the job**, so `cam.gcode.export` stops refusing a program whose leftover \
             material somebody has considered and prints the acceptance, with its reason, in the posted file's header \
             and on the setup sheet. One acceptance is one place in one operation of one setup: it does not accept \
             another place beside it, and it cannot accept a gouge, a collision, a cut through the part or a machine \
             limit at all — those are faults, not unfinished work. The reply runs the same check the post runs and \
             answers with every failure that still stops a post, so an empty `blocking` is a job that posts without a \
             force flag. Withdrawing takes the decision back and the finding blocks again",
        ),
    CommandSpec::new("cam.path", "CAM Path", crate::checked!("cam.path", path_state))
        .at("MANUFACTURE", "SIMULATE")
        .icon("trace")
        .noundo()
        .contract(&PATH_CONTRACT)
        .output(output_schema_for::<CamPathResult>)
        .params(
            "chord?: mm an arc is broken into for a viewer (default 0.05); setup?: a rotary job's index to draw \
             (default 0); all?: every index in program order (default false), each move carrying the `a` it runs at \
             → the planned motion of every operation, each move with its start, end, kind, rate and time, which is \
             what the simulator plays; the G-code is still the post's, never these chords",
        ),
    CommandSpec::new("cam.sim.reset", "Reset Simulation", crate::checked!("cam.sim.reset", sim_reset))
        .at("MANUFACTURE", "SIMULATE")
        .icon("rollback")
        .noundo()
        .contract(&SIM_RESET_CONTRACT)
        .output(output_schema_for::<CamSimState>)
        .params(
            "cell_mm?: the field's cell size in mm (default 0.15: a third of the default cutter, so a wall is \
             resolved); stock?: [x, y, z] mm the field is over (default: the job's own stock) → builds the height \
             field over the job's planned motion at that resolution, nothing cut yet, and returns the grid, the share \
             removed (0), `min_z` and the checksum every later `cam.sim.*` reply repeats; fails when there is no job, \
             when the job has no toolpath, or when a cell that fine would need more than 1 500 000 cells, naming which \
             and the coarsest cell size that fits",
        ),
    CommandSpec::new("cam.sim.run", "Run Simulation", crate::checked!("cam.sim.run", sim_run))
        .at("MANUFACTURE", "SIMULATE")
        .icon("play")
        .noundo()
        .contract(&SIM_RUN_CONTRACT)
        .output(output_schema_for::<CamSimState>)
        .params(
            "to?: seconds into the motion, or {fraction: 0..1} of it (default: the end) → sweeps the cutter along \
             every move up to that time and returns the clock, how long the whole motion runs, the share of the stock \
             removed as a percentage, `min_z` and the field's checksum; a time past the end is clamped to it and \
             `clamped` says so; fails when nothing has been reset yet, or when the job has changed since \
             `cam.sim.reset`, naming what changed",
        ),
    CommandSpec::new("cam.sim.check", "Check Simulated Part", crate::checked!("cam.sim.check", sim_check))
        .at("MANUFACTURE", "SIMULATE")
        .icon("compare")
        .noundo()
        .contract(&SIM_CHECK_CONTRACT)
        .output(output_schema_for::<CamSimCheckResult>)
        .params(
            "cell_mm?: the cell the field is swept and judged at, mm (default 0.15: the simulator's own) → sweeps \
             the setup's whole program from the blank to its end and judges the finished field against the part with \
             the **uncut check** `cam.verify` uses (material the design wants void that the program never took), and \
             returns a verdict: `complete` — the stock is the part, no place left standing and no feature the plan \
             named as one it could not cut — `incomplete`, with one entry per place (its footprint in the stock frame \
             for a viewport to draw, how far the stock stands above the part, how many cells, the operation and line \
             of the nearest pass, and what to change) and the job's saved `skipped` list — or `unknown`, saying why \
             the part could not be judged (a rotary job, a body that is not in the design, a part too heavy to \
             rasterise). `places_found` counts the places, `limit?` the most listed (default 24, at most 200). This \
             is not `removed_pct`: a program that took 40 % of the blank off and stopped is 40 %, not the part",
        ),
    CommandSpec::new("cam.sim.field", "Simulated Field", crate::checked!("cam.sim.field", sim_field))
        .at("MANUFACTURE", "SIMULATE")
        .icon("measure")
        .noundo()
        .contract(&SIM_FIELD_CONTRACT)
        .output(output_schema_for::<CamSimFieldResult>)
        .params(
            "stride?: sample every this many cells in X and Y (default: no samples); z_min?: only cells cut at least \
             this deep, mm; z_max?: only cells cut at most this deep, mm → the field at the clock: its checksum, one \
             digest and the deepest cut of each row, the extents of what has been cut, and with `stride` the sampled \
             cell centres and depths, so geometry is checked by numbers and not by eye; a reply carries at most 4096 \
             samples and 512 rows, and `capped` with `note` says when the stride was widened to fit; fails when \
             nothing has been reset yet",
        ),
    CommandSpec::new("cam.render", "CAM Render Path", crate::checked!("cam.render", render_set))
        .at("MANUFACTURE", "SIMULATE")
        .icon("render_image")
        .noundo()
        .contract(&RENDER_CONTRACT)
        .output(output_schema_for::<CamRenderResult>)
        .params(
            "mode?: gpu | painter — `gpu` (the default) draws the simulated stock as its own geometry through the \
             GPU renderer, so one depth buffer decides what covers what and the stock is lit like the model; \
             `painter` draws it as flat quads in a hand-written order, the escape hatch for a machine whose \
             device cannot draw the stock. A window with no GPU draws the painter whatever the session says. \
             Without `mode` it reports which path is in use and changes nothing; any other value fails, naming \
             the two it takes",
        ),
    CommandSpec::new("cam.view", "CAM View Overlay", crate::checked!("cam.view", view))
        .at("MANUFACTURE", "SIMULATE")
        .icon("camera")
        .noundo()
        .doc_only()
        .contract(&VIEW_CONTRACT)
        .output(output_schema_for::<CamViewResult>)
        .params(
            "toolpaths?: draw the planned motion over the stock; stock?: draw the stock itself; table?: draw the \
             machine under it — the 360 × 240 mm work table, the work origin with its X, Y, Z arrows and the \
             firmware travel envelope (Z 135 mm, the soft limit); tool?: draw the \
             cutter at the simulator's clock; labels?: draw the overlay labels (the legend, each operation's chip \
             and the text on the canvas); rotary?: draw the 4th axis's chuck — its body and the jaws holding the \
             blank — on a job held in one; envelope?: draw the clearance sweep's padded boxes round the machine's \
             measured spindle nose (diagnostic, off by default: they are what `cam.verify` walks, not the machine); \
             ops?: {\"pocket-1\": false} per-operation toolpath visibility → the state \
             the Manufacture viewport draws with, every flag and every operation in the job, so a capture can \
             record the frame it was taken in. Without parameters it reports the state and changes nothing; an \
             operation id the job does not hold is refused, naming the ones it has. Nothing here changes the \
             stock's appearance, the palette or the job: it only decides what is drawn over it",
        ),
    CommandSpec::new("cam.view.set", "Aim Manufacture View", crate::checked!("cam.view.set", view_set))
        .at("MANUFACTURE", "SIMULATE")
        .icon("fit")
        .noundo()
        .doc_only()
        .contract(&VIEW_SET_CONTRACT)
        .output(output_schema_for::<CamViewSetResult>)
        .params(
            "yaw?: degrees round the vertical (default view: 45); pitch?: degrees up off the table (the viewport keeps \
             5.16 to 90; default view: 30); zoom?: magnification on top of the fit (0.2 to 12; default 1); pan?: \
             [x, y] points the view is slid by (default 0) → aims the Manufacture viewport, which the window applies, \
             so a capture is the same frame every time; needs at least one of the four; a value outside the \
             viewport's own range is clamped to it and `clamped` says so",
        ),
];

mod checks;
pub(crate) mod accept;
mod face;
pub(crate) mod job;
mod machinability;
mod ops;
pub(crate) mod order;
pub(crate) mod plan;
pub(crate) mod post;
mod section;
pub(crate) mod sequence;
mod sim;
mod util;
mod view;

// Re-export every moved item at its old path so `crate::cmd::cam::X` keeps meaning what it
// meant, and so a child module can reach a sibling's item through `super::*`. A module whose
// items are all `pub(super)` needs no re-export (they are already visible in `cmd`): ops, sim
// and view are imported, not re-exported, and nothing outside `cam` names them.
pub(super) use face::*;
pub(super) use util::*;
use machinability::machinability_state;
// The gate `cam.job.create` and `cam.plan` both pass before trusting a body's tessellation: one
// item, so the refusal cannot say one thing to a creator and another to a planner.
pub(crate) use machinability::refuse_degenerate_body;
// The planner is a sibling module of `cam`, not a child: it reaches these two through the
// crate rather than through `super`, so they are re-exported one step wider.
pub(crate) use checks::ResumePoint;
pub(super) use checks::*;
pub(crate) use face::{face_refusal_reason, machinable_faces, operation_face};
pub(crate) use job::{settle_rebuilt, start_stock};
pub(super) use job::*;
use ops::*;
pub(super) use plan::*;
pub(super) use post::*;
use sim::*;
use view::*;

#[cfg(test)]
#[path = "../cam_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
// Wider than the module's own tests need: `cmd::cam_origin`'s and `cmd::cam_probe`'s tests hold
// two posts to each other too, and they use this module's `program_body` to do it.
pub(crate) mod tests;

#[cfg(test)]
#[path = "../cam_rotary_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod rotary_tests;

#[cfg(test)]
#[path = "../cam_lettering_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod lettering_tests;

#[cfg(test)]
#[path = "../cam_finish_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod finish_tests;

#[cfg(test)]
#[path = "../cam_rough3d_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod rough3d_tests;

#[cfg(test)]
#[path = "../cam_job_set_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod job_set_tests;

#[cfg(test)]
#[path = "../cam_deburr_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod deburr_tests;

pub(crate) trait TryState {
    fn try_state(&self) -> crate::Result<std::sync::Arc<solidcraft_doc::ModelState>>;
}

impl TryState for Session {
    fn try_state(&self) -> crate::Result<std::sync::Arc<solidcraft_doc::ModelState>> {
        self.world_state()
    }
}

#[cfg(test)]
#[path = "../cam_countersink_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod countersink_tests;

#[cfg(test)]
#[path = "../cam_chamfer_pathway_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod chamfer_pathway_tests;

#[cfg(test)]
#[path = "../cam_machinability_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod machinability_tests;
