//! `cam.plan`: the operations a part needs, proposed with a reason each, before anything is cut.
//!
//! The workspace has always planned an operation the caller chose. This module chooses them: it
//! looks at the face the job machines, its boundary loops, the part's own surfaces under each of
//! them, and the rack the operator has mounted, and answers with **operations** — each with the
//! tool it would run with, the numbers that follow from that tool, the time it costs, and a
//! sentence an operator can argue with.
//!
//! ## What it plans, and in what order
//!
//! 1. **A facing pass**, when the blank stands above the machined face: the widest flat cutter in
//!    the rack skims off the material over the part. Facing first is what gives the rest a top.
//! 2. **Drilling**, one operation per (bit, hole size, hole depth) group: every round hole of the
//!    face is matched to a bit by the drill card's own rule (`DRILL_MATCH_MM`, 0.05 mm). A hole
//!    with no bit of its size is still cut with what is mounted: wider than twice the widest mill
//!    it becomes a pocket on its own loop, and narrower than that it is bored by the widest mill
//!    that fits inside it — by a helix where one fits, and by a ramp or a plunge with one step-out
//!    ring where the cutter is too snug to helix, which the row says in as many words.
//!    Neither is dropped for being "too big" — the work a feature costs (rings, path, time) is
//!    what the plan bounds, and a feature over that budget is priced and proposed, not refused.
//!    Holes before pockets, because a pocket that clears round an already-open hole has one less
//!    wall to rub.
//! 3. **Pockets**, one operation per closed loop that is not a round hole, narrowed to that loop's
//!    region — this is why the plan needs regions: "this pocket" is a loop, not a face.
//! 4. **The part's outline**, a contour that releases the part with a 0.2 mm skin and four holding
//!    tabs. Releasing the part is the one operation every job needs: a planner that only names it
//!    never finishes a part.
//!
//! ## Where the numbers come from
//!
//! Nothing here invents a cutting number. The tool is one of the rack's own (its diameter, shape,
//! flute length and material preset already resolved by `cam.job.create` / `cam.tools.set`); the
//! feed, plunge, stepdown and stepover are that tool's preset; the depth is the part's own
//! geometry, read by casting rays down the feature through the body's triangulation. Every
//! operation is then planned by `plan_proposed` — the same function `cam.toolpath.add` calls — so a
//! proposal and a hand-built operation cannot differ, and the program is byte-identical.
//!
//! ## What it refuses to guess
//!
//! * **Material.** A plan that has to create the job refuses without `material`: every feed and
//!   stepdown follows from it, and defaulting to aluminium is how pine gets cut at aluminium's
//!   numbers.
//! * **A feature it cannot reach.** Every loop of the face is accounted for: it is either an
//!   operation or an entry in `skipped` with why. A hole nobody notices is not in the program, so
//!   silence is the one answer this module does not give. A feature with no cutter that can enter
//!   it is refused with the **exact** cutter that would, never with "load a bigger mill".
//!
//! ## Advice is not a refusal
//!
//! An operation's `advisory` says what it costs and what would do it better — the rings and path a
//! Ø26.6 opening takes on a Ø3.175 mill, the Ø6 that would clear it in a fifth of the path, the
//! skin and tabs the outline leaves. It sits *beside* a proposed operation and never replaces one:
//! `skipped` is only for features that no mounted cutter can reach. This is the operator's rule —
//! *"It should advise it, not demand it"* — and it is why the plan names the rack on the bench
//! before it names the rack in the drawer.
//!
//! ## The work budget
//!
//! A plan is a panel that polls; it cannot spend a minute generating a toolpath nobody has asked
//! to cut. So a feature's work is worked out *before* its path is: rings, depth levels, path
//! length and time, from the stepover and the depth ([`Work`]). Inside the budget the operation is
//! measured for real and its row carries the numbers its own toolpath resolves to. Over it — a
//! Ø114 opening on a Ø6 cutter is 29 rings at each of 10 levels, 51 m of path — the row is still
//! **proposed**, priced from the same arithmetic, with the coarsest stepover that brings the rings
//! closest to the budget, and its path is generated when the operator accepts it. Nothing is
//! dropped for being large; the row says which budget it broke and what accepting it costs.
//!
//! # The rack it proposes, not just the rack it finds
//!
//! Planning only with what is mounted makes the software rack the operator's homework: a feature
//! no pocket holds is a refusal, and the answer is to go and edit a tool table by hand. The other
//! way round is both easier and safer — the planner **names the cutters the part wants**, the
//! operator loads them, and the program was already correct.
//!
//! So a plan is built twice when it has to be. The first pass is exactly the mounted-rack planner;
//! it records a [`Want`] for every feature nothing mounted can cut and for every pocket a much
//! wider library mill would clear far sooner. [`choose_loads`] turns those into library tools — an
//! exact drill bit for a hole, the widest mill that fits the opening — never a pocket a mounted
//! cutter already holds, and never more than the machine's own ATC slots. The second pass is the
//! same planner on the rack with those cutters added, so the operations it reports use them, and
//! the time they save is measured by the same `estimate` the rest of the workspace uses, not
//! asserted. `cam.plan.accept` then **mounts** them: accepting the proposal does by itself what
//! the operator would otherwise do at the tool table.
//!
//! **Only a cutter the operator declared can be proposed** (t_5bcc74fd). The library is a
//! catalogue of cutters that exist, not of cutters this machine holds: naming one out of it and
//! calling it a "loading" asks the operator to accept an `M6` to a pocket with nothing in it, and
//! on the board bracket the plan offered a phantom Makera Ø1.6 drill "saving 8s" in slot 4 of a
//! rack that has never carried it. So the permit is the job's own `loadable` list
//! ([`CamSetup::loadable`](solidcraft_doc::cam::CamSetup::loadable)) — his drawer, by library id —
//! and a cutter outside it is never a candidate, however much faster it would be. Empty, which is
//! every job whose operator declared no spares, makes `auto_load` the mounted-rack planner.
//!
//! Two things keep this from being a plan that quietly re-tools the machine:
//!
//! * an operator's pin (`cam.plan.set`, `tool_source: "operator"`) is never replaced — the second
//!   pass honours it exactly as the first does, and a cutter no operation ends up running is not
//!   proposed at all;
//! * `auto_load: false`, or a plan whose every operation is pinned, is the mounted-rack planner
//!   byte for byte — the behaviour every program cut before this existed was planned with.

use std::sync::{Arc, Weak};
use crate::cmd::cam::plan::{PlanContext, PocketPlan, StagedInputs};

use cam_core::geom::P2;
use cam_core::model::Operation;
use cam_core::ops::bore::Hole;
use cam_core::Settings;
use serde_json::{json, Value};
use solidcraft_doc::cam::{CamOperation, CamRegion, CamSkipFootprint};
use solidcraft_doc::ModelBody;
use cam_core::region::Region;
use solidcore_record::Vec3;

use crate::cmd::cam::{
    bit_matches, body_for_setup, circle_of, cleared_elsewhere, contour_step_ceiling, dia_text, ensure_cam, face_refusal_reason, job_changed, job_create,
    refuse_degenerate_body,
    level_room_on, LevelRoom, StandingAbove, library_cutter, machinable_faces,
    nearest_drills, operation_area_on, operation_face, operation_face_with, plan_proposed, plan_proposed_on_face, resolve_cutter, start_stock,
    top_face, write_setup, CamJob, setup_choices, setup_label,
    standing_above,
    FaceArea, JobTool, OpPlacement, StepCeiling, StockFrame, DRILL_MATCH_MM, MIN_CUT_MM, TOP_EPS,
};
use crate::cmd::cam_stock::StockModel;
use crate::cmd::cam::sequence;
use crate::cmd::{cam_snap, cam_verify, cam::part_under};
use crate::cmd::CommandSpec;
use crate::schema::cam::CamJobView;
use crate::schema::cam_plan::{
    CamPlanAcceptParams, CamPlanAcceptResult, CamPlanAltView, CamPlanLoadingView, CamPlanOpView, CamPlanOrderView, CamPlanParams, CamPlanRegionView,
    CamPlanResult, CamPlanSetParams, CamPlanSkipView, CamPlanToolView,
};
use crate::schema::{output_schema_for, TypedContract};
use crate::tool_library::{library, LibraryTool, ToolKind};
use crate::{EngineError, Result, Session};

mod plate;

const PLAN_CONTRACT: TypedContract<CamPlanParams> = TypedContract::new();
const SET_CONTRACT: TypedContract<CamPlanSetParams> = TypedContract::new();
const ACCEPT_CONTRACT: TypedContract<CamPlanAcceptParams> = TypedContract::new();

/// How far past the material a **through** feature is cut, mm, so it breaks out rather than leaving
/// a skin the thickness of the triangulation's own tolerance.
const BREAKTHROUGH: f64 = 0.2;

/// The floor a through feature is cut to, mm below the top of the stock: the part's own floor plus
/// [`BREAKTHROUGH`], so the cutter breaks out rather than leaving a skin the thickness of the
/// triangulation's own tolerance — but **never past the bottom of the stock**, which is the table.
///
/// A blank the part's own height has nothing under it to break into: the hole is cut to the stock's
/// underside and no deeper, which is the hole through the part. Cutting the 0.2 mm past it instead
/// is the depth every "cut past the bottom of the stock" refusal comes from, and it refuses a job
/// that is not wrong — a through hole in a blank that is the part.
fn through_depth(stock_top_to_bottom: f64, depth: f64, through: bool) -> f64 {
    if through { (depth + BREAKTHROUGH).min(stock_top_to_bottom) } else { depth }
}

/// The work one feature may be **measured** with inside a `cam.plan` call: the clearing rings per
/// depth level, the path they make, and the boundary the planner has to offset.
///
/// These bound work, not a cutter-to-feature ratio, because the planner's own cost is work. The
/// numbers come from measuring the engine on this machine (one `cam.toolpath.add` of a round
/// pocket, CPU time):
///
/// | opening | cutter | stepover | rings/level × levels | path | CPU |
/// |---|---|---|---|---|---|
/// | Ø26.6 | Ø3.175 | 1.905 | 9 × 9 | 2.6 m | 4.1 s |
/// | Ø30 | Ø6 | 2.4 | 7 × 5 | 1.6 m | 6.0 s |
/// | Ø35 | Ø6 | 2.4 | 9 × 5 | 2.0 m | 9.2 s |
/// | Ø114 | Ø6 | 4.8 | 14 × 10 | 22.7 m | 37 s |
///
/// A feature inside the budget is planned for real. One outside it is still **proposed** — priced
/// from its own geometry, with the rings, the path and the time on the row — but its path is made
/// when the operator accepts it, so a plan never hangs a panel for half a minute over a feature
/// nobody has asked to cut yet.
const MEASURE_RINGS: u64 = 14;
const MEASURE_TOTAL_RINGS: u64 = 96;
const MEASURE_PATH_MM: f64 = 6_000.0;
const MEASURE_RADIUS_MM: f64 = 15.0;

/// The coarsest stepover the plan will take to bring a feature inside the budget, as a fraction of
/// the cutter. Beyond this the cut is slotting, and the operator is told the budget is broken
/// rather than handed a program that would break the cutter.
const COARSEST_STEPOVER: f64 = 0.8;

/// Material left under a released part, mm: enough to hold it while the tabs are cut, thin enough
/// to trim with a knife or a second pass.
const OUTLINE_SKIN_MM: f64 = 0.2;

/// Holding tabs on the outline: four bridges, this wide along the path and this tall above the cut
/// floor. The Carvera program that cut `end_cap_r7` ran four tabs, so four is the shape an operator
/// here already knows.
const OUTLINE_TABS: (u64, f64, f64) = (4, 6.0, 1.5);

/// The wall a roughing pass leaves for a finishing pass when the tool library states no allowance
/// for the material, mm — the material **class** rule, never a single constant for every material.
///
/// The library's own presets answer first ([`finish_allowance`]): every PVC, CPVC and ABS preset it
/// carries states 0.25 mm, and that number is what a plastic job finishes at. Aluminium, brass,
/// hardwood and softwood presets state none, so the class rule is what is left — and it is the
/// rule, not a number picked per feature: metal is held to a couple of hundredths of a millimetre
/// because a light finish pass is what a metal wall wants, wood takes a heavier one because the
/// grain tears at a cut that is too light to lift a chip.
const ALLOWANCE_METAL_MM: f64 = 0.15;
const ALLOWANCE_WOOD_MM: f64 = 0.30;
const ALLOWANCE_PLASTIC_MM: f64 = 0.25;

/// The finishing pass's radial engagement as a share of the finishing cutter's own diameter: a
/// light bite that sweeps the floor the rough stepped over wide, with its outermost ring on the wall
/// the rough left the allowance on. 40% of the diameter is the finishing rule of thumb — under the
/// engagement the rougher takes, and small enough that the floor it leaves is the model's — and it
/// is never more than the tool's **material preset** states for that cutter: a plastic whose preset
/// says 0.45 mm finishes at 0.45, not at the geometric 1.27 a Ø3.175 would get in aluminium.
const FINISH_STEPOVER: f64 = 0.4;

/// **How far a carried setup's cut reaches past the material the previous setup left, mm.**
///
/// A two-sided job is one block cut twice, and the two cuts meet somewhere in the middle. Where
/// they meet, "start where the other side stopped" leaves a feather, a witness ring or a sliver:
/// the far side's floor is a height-map cell, not a surface, and the near side's floor is a
/// number, so a cut that stops exactly at the material A left can leave a step thinner than the
/// machine can hold. So a row planned against a carried stock goes this much **past** the
/// material that stands — a millimetre, one cleanup pass of a small cutter and well under the
/// stepovers these jobs run — so the two floors overlap and the join is a cut, not a guess.
///
/// It is stated on every row that uses it, with the surface it started from: the operator can
/// argue with both numbers, which is the point of a number rather than a small fudge.
const CLEANUP_MM: f64 = 1.0;

/// **Where the material a carried setup has to cut ends, mm below the top of the blank**, from the
/// surface the rows ahead leave — `surface_z`, in the stock frame, zero at the blank's top and
/// negative below it — and the thickness of material standing under it. The row's own depth is this
/// plus [`CLEANUP_MM`].
///
/// [`StockModel::most_material_in`] and [`StockModel::most_material_under`] answer a **thickness**:
/// how much material stands between the highest surface in the region and the lowest floor under
/// it. That is not a depth below the blank's top unless nothing has been cut there yet, and on a
/// carried setup something always has. Adding it to the blank's top instead of to the surface it
/// stands on commands a cut *above* the material: the E13g lid's Ø42.20 opening (loop 2 of the
/// turned-over body) stands from −22.55 mm with 9.00 mm under it, and the pass was commanded 9.00 +
/// 1.00 = 10.00 mm — 12.55 mm above that material, so it cut air and left the column standing
/// (t_b4be9a31).
///
/// One function, so the three places that read a carried stock cannot disagree about which frame
/// the number is in, and so the arithmetic can be tested as arithmetic.
pub(crate) fn carried_bottom(surface_z: f64, thickness: f64) -> f64 {
    (-surface_z).max(0.0) + thickness.max(0.0)
}

/// The commands of automatic planning.
pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.plan", "Plan Operations", crate::checked!("cam.plan", plan_state))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("cam")
        // Undoable, and only pushes a step when the document changed: a proposal alone writes
        // nothing, while a plan that had to create the job writes its setup and must be undoable.
        .contract(&PLAN_CONTRACT)
        .output(output_schema_for::<CamPlanResult>)
        .params(
            "face?: {body, index} the face to plan (default: the job's own face, or the selected one); setup?: which setup to plan \
             — 0 (default) is side A, 1 is the blank turned over on a two-sided job, and a rotary job's 1, 2, … are \
             its indexes; the plan is made against the part as that setup leaves it and every row it proposes belongs \
             to that setup, so `cam.plan.accept` puts side B's release cut in side B's program; body?: the body \
             whose top face to plan when a job has to be created; stock? / part_offset? / tool_diameter? / margin? / \
             face_allowance? / machine? / tools?: what a job created here is built from (cam.job.create's own \
             fields); material?: required when a job has to be created — every feed and stepdown follows from it; \
             depth?: the floor the pockets cut to, mm below the top of the stock (default: each feature's own floor, \
             read from the part's own geometry); alternatives?: work out what the rack's other cutters would cost \
             (default true); order?: `group` (the default) or `feature` — a tool change is a reliability cost, not a \
             cycle-time one, so rows are grouped one block per cutter unless asked otherwise, and every reorder is \
             held to the material its row was planned to meet against the in-process stock: a grouping that would \
             bury a row or open what it planned to cut solid is refused, the feature order is kept and the row and \
             the surface are named under `order.refused` → the operations this part needs, each with the tool it runs \
             with, the depth, the passes, the time, a reason an operator can argue with, and the alternatives with \
             their own cost; the run order before and after with the tool changes each way; the \
             features it cannot plan, with why; and nothing cut: no operation joins the job until cam.plan.accept",
        ),
    CommandSpec::new("cam.plan.set", "Re-tool a Planned Operation", crate::checked!("cam.plan.set", plan_set))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("settings")
        .noundo()
        .contract(&SET_CONTRACT)
        .output(output_schema_for::<CamPlanResult>)
        .params(
            "id: the proposal operation's id (cam.plan → ops[].id); tool?: the ATC slot of the job tool it should run \
             with → replans that one operation on that cutter — its rpm, feed, plunge, stepdown and stepover follow \
             from the tool's material preset — and leaves every other operation of the proposal alone; the choice is \
             marked tool_source: \"operator\" and a later cam.plan keeps it; refuses a slot the job does not hold, and \
             a cutter that cannot cut the operation names the widest in the rack that can; allowance?: the material \
             this pass leaves standing on the wall, mm → replans the roughing pass and the finishing pass behind it: \
             a nonzero number plans or replans that finish on another cutter, 0 takes the wall to size and drops the \
             pass that would have had nothing to cut (with a warning); refuses an allowance on a finishing pass, which \
             takes one off rather than leaving one, and refuses a pass that cuts no wall",
        ),
    CommandSpec::new("cam.plan.accept", "Accept Planned Operations", crate::checked!("cam.plan.accept", plan_accept))
        .at("MANUFACTURE", "TOOLPATHS")
        .icon("activate")
        // Undoable: accepting writes the operations into the saved setup, so Ctrl+Z has to take
        // them out of it again.
        .contract(&ACCEPT_CONTRACT)
        .output(output_schema_for::<CamPlanAcceptResult>)
        .params(
            "ids?: the proposal ids to take (cam.plan → ops[].id), in any order — they join the job in the proposal's \
             own run order (default: every operation the plan proposes); an id the job already holds as an operation \
             is refused by name → plans each accepted operation through cam.toolpath.add's own path and puts it in \
             the job and the design's setup, keeping the reason it was proposed for; returns the job with the \
             toolpaths on it",
        ),
];

/// One operation of a proposal, and everything that decided it.
#[derive(Clone, Debug)]
pub struct PlanOp {
    winner: Option<Arc<PocketPlan>>,
    /// The operation as it will join the job. Its id is `plan-<n>-<kind>`: a plan's ids can never
    /// collide with the `<op>-<n>` ids `cam.toolpath.add` gives its own operations.
    pub spec: CamOperation,
    /// What it is, in the terms its reason is written in, so a retool re-writes the tool sentence
    /// rather than inventing a second reason.
    pub target: Target,
    /// **The surface this row starts from**, mm in the stock frame: `0.0` is the blank's top, and a
    /// negative number is what the operations ahead of it leave. A row whose cut begins below the
    /// top quotes this and the depth below it in its reason, so the operator can check the
    /// arithmetic against the program in front of him — "26.00 mm below the top of the blank" and
    /// "17.20 mm below the surface at z = −8.80 mm the rows ahead leave" are different claims, and
    /// only the second one is about the cut this row actually makes.
    pub surface: f64,
    /// `plan` or `operator`.
    pub tool_source: &'static str,
    pub tool_name: String,
    pub tool_diameter: f64,
    pub rpm: f64,
    pub feed: f64,
    pub plunge: f64,
    pub stepdown: f64,
    pub stepover: f64,
    pub est_seconds: f64,
    /// Depth passes the row's path makes: how many Z levels it cuts at. **A level count, never a
    /// ring or ramp-step count** — the wider-mill advice scales a path by this number.
    pub passes: u64,
    /// The holes it cuts, as `Ø2.500 @ (44.81, 19.35)`.
    pub holes: Vec<String>,
    /// The area it clears, mm².
    pub area: f64,
    /// `proposed` or `present`.
    pub state: &'static str,
    pub alternatives: Vec<Alt>,
    /// What the row costs beyond its own numbers, when the plan owes the operator a price or a
    /// suggestion: the rings and path a feature takes, the cutter that would clear it sooner, the
    /// skin and tabs an outline leaves behind.
    ///
    /// Advice is kept apart from [`PlanSkip`] on purpose: a skip is a refusal — the feature is not
    /// in the program — while this is a sentence about a feature that *is*. A suggestion must
    /// never replace a proposal.
    pub advisory: Option<String>,
    /// `true` when the row's toolpath was **not** generated inside the plan: the feature is over
    /// the planning budget, so its rings, path and time are worked out from the geometry and the
    /// path itself is made when the operator accepts it. False for every row that was measured.
    pub estimated: bool,
    /// What this pass is in the sequence: `rough`, `finish` or `single` (see
    /// [`CamPlanOpView::stage`](crate::schema::cam_plan::CamPlanOpView)).
    pub stage: &'static str,
    /// Material this pass leaves standing on the wall, mm. The roughing pass's allowance; `0` for a
    /// finishing pass, which takes the wall to size, and for every single-pass operation.
    pub leave: f64,
    /// The id of the roughing operation this finishing pass takes the allowance off, when it
    /// follows one.
    pub finishes: Option<String>,
    /// **What this row's own path leaves standing inside the region it claims**, measured from the
    /// path it will post (`cam_coverage`): area, and the height that matters, in millimetres. `None`
    /// for a row priced from geometry, whose path does not exist until it is accepted.
    pub coverage: Option<crate::cmd::cam_coverage::Audit>,
    /// **The motion this row will make**, as the planner built it, in the job's stock frame: the
    /// same segment list `cam.path` and the post read. Empty for a row priced from geometry, which
    /// has no path until it is accepted — the waste audit names those rows unmeasured rather than
    /// pretending they cut nothing.
    pub motion: Vec<cam_core::model::Segment>,
}

impl PlanOp {
    /// One row, from the operation the planner measured.
    #[allow(dead_code)]
    fn row(mut self, measured: &Measured) -> Self {
        self.winner = measured.winner.clone();
        self.motion = measured.motion.clone();
        self
    }
}

/// A release contour's one depth, held to a step in the part's own surface — the acceptance path's
/// own reading, carried on the row so its reason and its advisory say *why* the cut stops there
/// (and never claim the depth is the shallowest the underside goes: on the pinned E13g face 26 that
/// number is the deepest one).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineStep {
    /// Where the binding step is on the loop, mm in the job's stock frame.
    pub at: [f64; 2],
    /// The part's own surface there, z in the stock frame: the deepest this cut may reach.
    pub surface: f64,
    /// That surface's height below the machined face, mm (positive).
    pub below_face: f64,
}

/// What one proposed operation cuts, in the terms its reason is written in.
#[derive(Clone, Debug)]
pub enum Target {
    /// The blank's top, across the whole blank footprint.
    Face { skim: f64, floor: f64, area: f64 },
    /// The face's round holes of one size and one floor.
    Drill { loops: Vec<u64>, holes: Vec<Hole>, depth: f64, through: bool },
    /// One closed pocket of the face, by loop ordinal.
    Pocket { loops: Vec<u64>, area: f64, depth: f64, through: bool },
    /// **A modelled groove, engraved from the face's own loop.**
    ///
    /// A part number cut into a face is geometry: the face carries hole loops narrower than any
    /// mill in the rack can stand in, and each is the edge of a groove the drawing states. Pocket
    /// arithmetic has no answer for one — a disc of any mounted radius is wider than the groove —
    /// so these loops used to come back declined. A cone follows the line itself instead: the loop
    /// is the groove's own width (`width`, at the surface) and the depth follows from the bit's
    /// point, so `depth` is the number the row's path really reaches, not one it was given.
    Engrave { loops: Vec<u64>, area: f64, width: f64, depth: f64 },
    /// A pocket's wall, taken to size by a finishing cutter after a roughing pass left it
    /// standing: this pass removes the allowance, and nothing else.
    Finish { loops: Vec<u64>, area: f64, depth: f64, through: bool, leave: f64 },
    /// A round opening with no bit of its size, cut by a mill that fits inside it. `helix` says
    /// how it gets in: `true` when the cutter has room to wind down the middle on a spiral,
    /// `false` when it is too tight for that and the bore enters by ramp or plunge, its step-out
    /// ring taking the annulus between the cutter and the wall.
    Bore { loops: Vec<u64>, holes: Vec<Hole>, depth: f64, through: bool, helix: bool },
    /// The part's outline, released from the blank with a skin and holding tabs. `step` is the
    /// step that capped the cut's one depth — the acceptance path's own reading — when the loop
    /// crosses one: the row then says what the floor allows instead of claiming a skin.
    ///
    /// **`loop_ordinal` is `0` when the loop is not a face loop at all.** `loop 1` is the outer
    /// boundary of the face this plan machines, and on a part whose machined face is its widest
    /// section that boundary *is* the part's outline. It is not on every part: the E13g lid turned
    /// over for setup B stands on a 52 mm pad, so the turned face's outer loop is the pad's edge
    /// and lies 18 mm inside the part. A release cut walks one loop at one depth, so a loop with
    /// part material outside it can only cut through the part (200 gouges, all of that row,
    /// t_c0d77203). When the face loop is not the part's outline the row follows the part's
    /// **silhouette** instead — every cell the part stands in, traced ([`part_silhouette`]) — and
    /// `silhouette` carries that ring, because a ring the model's loop set does not have cannot be
    /// named by an ordinal.
    Outline {
        loop_ordinal: u64,
        area: f64,
        depth: f64,
        skin: f64,
        /// The holding tabs this row leaves standing, exactly as the job declares them: how many,
        /// how wide along the wall, how thick above the cut floor, and where the first one starts.
        /// `None` is a release cut with no tabs — a cut that frees the part by construction, which
        /// the holding pass reports rather than hides.
        tabs: Option<solidcraft_doc::cam::CamTabs>,
        step: Option<OutlineStep>,
        silhouette: Option<Vec<P2>>,
        /// **What a traced ring is and how closely it lands on the boundary it describes** — the
        /// snapping's own account, stated on the row so the operator reads the number the cut was
        /// held to ([`cam_snap::Truth`]). `None` on a face loop: that ring is the model's own
        /// curve, so there is nothing to reconstruct and nothing to apologise for.
        truth: Option<cam_snap::Truth>,
    },
    /// A whole level of the part the machined face does not reach: a shelf or a rim standing
    /// below the blank's top and outside the face's own boundary, cleared across its own face.
    Level { face: u64, area: f64, depth: f64, loops: Vec<u64>, planned: Region, estimate: Option<Region> },
    /// **A hole right through the part, cut from this side even though this setup's machined face
    /// does not carry its mouth.**
    ///
    /// A through-opening is the one feature both programs owe. `cam.verify` checks each setup from
    /// the blank — `cam/checks.rs` starts side A's check at `None`, the whole blank — so a column of
    /// stock left standing in an opening is charged to *both* sides, and no earlier row of this
    /// setup can excuse it. On the E13g lid the Ø42.20 bore's mouth is on the turned-over face: side
    /// B planned it, side A had no loop, no level and no row over it, and 25.00 mm of blank stood in
    /// the hole inside the part, in `plan-1-face`'s own footprint (t_b4be9a31).
    ///
    /// `ring` is the mouth's own loop, carried the way [`Target::Outline`] carries its silhouette —
    /// the machined face's loop set cannot name a loop it does not have. `floor` is the part's own
    /// underside below the blank's top, mm: the row cuts past it (plus the breakthrough) so the
    /// column is gone and the seat under the part is left alone.
    Through { ring: Vec<P2>, centre: P2, diameter: f64, area: f64, floor: f64, mouth: f64 },
    /// A surface-following rest pass. Only its measured sweep removes stock.
    Surface,
    /// **Automatic edge-break / deburr pass**, proposed when the operator enables `cam.plan { deburr: ... }`.
    Deburr {
        edges: Vec<String>,
        targets: Vec<solidcraft_doc::cam::CamEdgeTarget>,
        all_levels: bool,
        width: f64,
        depth: f64,
        surface: f64,
        levels: usize,
        dihedral_min: f64,
        dihedral_max: f64,
        tool_slot: i64,
    },
}

/// The region a set of loop ordinals of `loops` encloses: what an area-clearing row actually takes.
fn region_of_loops(loops: &cam_core::select::Loops, ordinals: &[u64]) -> Option<Region> {
    let rings: Vec<Vec<P2>> = ordinals
        .iter()
        .filter_map(|o| usize::try_from(*o).ok().and_then(|i| i.checked_sub(1)).and_then(|i| loops.loop_at(i)).map(<[P2]>::to_vec))
        .collect();
    (!rings.is_empty()).then(|| Region::new(rings))
}

/// **The part's own silhouette in XY**, mm in the stock frame: every cell the part's material
/// stands in, traced into rings a cutter can be offset from.
///
/// This is the loop a release cut has to follow. `loop 1` is the outer boundary of the *face* the
/// plan machines, and that boundary is the part's outline only while the machined face is the
/// part's own widest section. On a stepped part the machined face can be a boss or a pad standing
/// well inside the silhouette: the E13g lid turned over for setup B stands on a 52 mm pad, so the
/// turned face's outer loop is that pad's edge, 18 mm inside the part, and a contour following it
/// at any depth that reaches the part's body cuts straight through the part.
///
/// The silhouette is read from the same raster `cam.verify` judges a program against
/// ([`cam_verify::Target`]), at that target's own cell, so the loop a plan walks and the surface
/// the check measures it on are one reading of one part rather than two opinions about it.
#[allow(clippy::cast_precision_loss)]
fn part_silhouette(job: &CamJob, part: &cam_verify::Target) -> Option<Region> {
    let field = crate::cmd::cam_field::Field::at_cell(job.stock.size, part.cell_mm.max(1e-3));
    let [cw, ch] = field.cell_size();
    let (w, h) = (field.width, field.height);
    let (nx, ny) = (field.nx, field.ny);
    let mut mask = vec![false; nx * ny];
    let mut any = false;
    for j in 0..ny {
        let y = -h / 2.0 + (j as f64 + 0.5) * ch;
        for i in 0..nx {
            let x = -w / 2.0 + (i as f64 + 0.5) * cw;
            if part.at(x, y).is_finite() {
                mask[j * nx + i] = true;
                any = true;
            }
        }
    }
    any.then(|| Region::new(crate::cmd::cam_rest::outline(&mask, &field)))
}

/// The outermost ring of a region: the largest boundary that is not a hole. A silhouette's own
/// holes are through-openings in the part, and a release cut walks the outside of the part — so
/// **the loop a release cut walks is this ring, and here is how far outside the part it is drawn.**
///
/// The ring is the part's silhouette traced round the cells the part stands in. That trace follows
/// cell **centres**, so it is a half-cell reading of the wall at best and a staircase everywhere
/// — and it used to be opened out by a whole cell on top of that, on the argument that a parting
/// cut belongs outside the material. The operator measured what that costs: about 0.14 mm outside
/// the true edge on the outside diameter, i.e. a fin standing on the part's own surface once the
/// blank came off (t_e0c65216).
///
/// So the traced ring is **snapped back onto the boundary it was traced from**
/// ([`cam_snap::snap`]) before it is cut, and the row carries what that snapping had to say: where
/// the boundary is a curve the trace can be fitted to, the curve is reconstructed and the ring is
/// emitted on it; where it is not, the cell path stays and is drawn four fifths of a cell
/// **inside** its own trace, so its outermost excursion lands inside the surface rather than a
/// fraction outside it.
/// The tolerance is stated on the row, from the same reading that cut the ring.
fn outermost_ring(region: &Region) -> Option<Vec<P2>> {
    let loops = region.loops();
    let mut best: Option<(f64, Vec<P2>)> = None;
    for (i, ring) in loops.iter().enumerate() {
        if region.is_hole(i) || ring.len() < 3 {
            continue;
        }
        let area = Region::new(vec![ring.to_vec()]).area().abs();
        if best.as_ref().is_none_or(|(a, _)| area > *a) {
            best = Some((area, ring.to_vec()));
        }
    }
    best.map(|(_, ring)| ring)
}

/// **The part's own release ring in XY**, mm in the stock frame: the silhouette traced round every
/// cell the part stands in, and only its outermost ring.
///
/// This is the ring [`release_loop`] walks when the machined face's own loop does not hold the
/// part, exposed so a `contour` the operator aims at
/// `region: {"kind": "silhouette"}` gets the very same ring. The caller snaps it onto the boundary
/// it was traced from ([`cam_snap::snap`]) before cutting it, exactly as the planner's own release
/// row does.
pub(crate) fn part_outline_ring(job: &CamJob, part: &cam_verify::Target) -> Option<Vec<P2>> {
    let silhouette = part_silhouette(job, part)?;
    let ring = outermost_ring(&silhouette)?;
    (ring.len() >= 3).then_some(ring)
}

/// The loop a release cut walks, and what it is: a face loop by ordinal, or the part's silhouette.
struct ReleaseLoop {
    /// The face's loop ordinal this row follows, or `0` when the row follows the part's silhouette
    /// (a ring no ordinal names).
    ordinal: u64,
    /// The ring the cutter is offset from, mm in the stock frame.
    ring: Vec<P2>,
    /// The area it encloses, mm².
    area: f64,
    /// **What the ring is and how closely it lands on the boundary it describes** — carried for a
    /// ring traced off the part's own raster only; a face loop is the model's curve already and
    /// needs neither the snapping nor the note (`None`).
    truth: Option<cam_snap::Truth>,
}

/// **Which loop releases the part**: the machined face's outer loop when that loop holds the
/// whole part, the part's own silhouette when it does not.
///
/// The face's outer loop is the plan's first choice because it is the model's own boundary — the
/// curve the operator can see and bind — and on every part whose machined face is its widest
/// section it is exactly the part's outline, so this changes nothing there (byte for byte: the
/// ring, the ordinal and the area are the ones the row always had). It is not the outline when the
/// part's material stands outside it, and then following it is not a planning preference but a
/// cut through the part: `slack` is the raster's own resolution (two cells of the map the
/// silhouette was traced at), so a loop that misses the part's bounds by that much is the same
/// loop. When the silhouette is the answer, the row says so: `ordinal: 0`.
fn release_loop(
    loops: &cam_core::select::Loops,
    face: Option<usize>,
    silhouette: Option<&Region>,
    slack: f64,
    cell: f64,
) -> Option<ReleaseLoop> {
    let face_loop = face.map(|i| ReleaseLoop {
        ordinal: i as u64 + 1,
        ring: loops.loop_at(i).map(<[P2]>::to_vec).unwrap_or_default(),
        area: loops.area(i),
        truth: None,
    });
    let Some(sil) = silhouette else { return face_loop.filter(|l| !l.ring.is_empty()) };
    let Some(sil_bounds) = sil.bounds() else { return face_loop.filter(|l| !l.ring.is_empty()) };
    let holds_the_part = face_loop.as_ref().is_some_and(|l| {
        let (mut lo, mut hi) = (P2::new(f64::INFINITY, f64::INFINITY), P2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for p in &l.ring {
            lo = P2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = P2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        // `slack` on every side: the loop is the model's curve, the silhouette is the raster's
        // reading of the same wall, and a cell either way is the map agreeing with the model.
        lo.x <= sil_bounds.min.x + slack
            && lo.y <= sil_bounds.min.y + slack
            && hi.x >= sil_bounds.max.x - slack
            && hi.y >= sil_bounds.max.y - slack
    });
    if holds_the_part {
        return face_loop.filter(|l| !l.ring.is_empty());
    }
    let ring = outermost_ring(sil)?;
    // **Snapped back onto the boundary it was traced from, never opened out from it.** The trace
    // follows cell centres, so a ring left on it is a half-cell apology for the wall and a
    // staircase on every diagonal; opened out by a cell as well — what this did — it is a cut
    // *outside* the part, which leaves a fin on the surface the operator then has to file
    // (t_e0c65216). See [`cam_snap`] for what is done instead and why four fifths of a cell is the
    // number the compensated mode carries.
    let snapped = cam_snap::snap(&ring, cell);
    let ring = snapped.ring;
    if ring.len() < 3 {
        return None;
    }
    if std::env::var_os("SC_CAM_RING_DEBUG").is_some() {
        let mut buf = String::with_capacity(ring.len() * 18);
        for p in &ring {
            buf.push_str(&format!("{:.3},{:.3};", p.x, p.y));
        }
        eprintln!("ringpoly {} pts {buf}", ring.len());
    }
    let area = Region::new(vec![ring.clone()]).area().abs();
    Some(ReleaseLoop { ordinal: 0, ring, area, truth: Some(snapped.truth) })
}

/// **Credit a row's material as the ground its own cutter swept** — the one place the plan path and
/// the rebuilt job agree on what an area-clearing row takes.
///
/// The alternative claim is the row's *region*, which is a statement about where the cut was
/// intended to go: a level's region can hold bands narrower than every mill in the rack, and a
/// pocket's region can hold ground the raster never entered. Crediting those as cleared hides them
/// from every derived row above — the level re-derives a region that no longer holds the strip, no
/// row descends into it, and the post refuses the program for material no row claims. A sweep
/// cannot claim what the cutter did not touch by construction, which is the property a test can
/// hold it to.
///
/// Returns `false` when there is nothing to sweep — no path (a row priced from geometry before it
/// is accepted) or no usable radius — and the caller falls back to the region claim it always made.
///
/// The tip is [`Tip::Flat`] rather than the row's own cone or ball: the claim is bounded by the same
/// radius the post's moves sweep either way, and a pointed bit's cusp is the coverage audit's
/// question ([`crate::cmd::cam_coverage`]), not the height map's.
pub(crate) fn take_swept(
    stock: &mut StockModel,
    motion: &[cam_core::model::Segment],
    tool_diameter: f64,
    tip: crate::cmd::cam_field::Tip,
    region: Option<&Region>,
) -> bool {
    // R17-P0-04: Keep the half-cell fringe allowance strictly on the approximate raster `depth`
    // channel (`raster_pad`) while recording conservative `non_disc_intervals` and analytical
    // `SweptCut` obstacles with the TRUE physical `phys_radius` and TRUE cutter `tip`!
    let phys_radius = tool_diameter / 2.0;
    let raster_pad = stock.cell_mm() / 2.0;
    if motion.is_empty() || !phys_radius.is_finite() || phys_radius <= 0.0 {
        return false;
    }
    if !motion.iter().any(|s| matches!(s, cam_core::model::Segment::Feed { .. } | cam_core::model::Segment::Arc { .. })) {
        return false;
    }
    match region {
        Some(region) => stock.cut_operation_in_padded(region, motion, phys_radius, raster_pad, tip),
        None => stock.cut_operation_padded(motion, phys_radius, raster_pad, tip),
    }
    if std::env::var_os("SC_CAM_TAKE_DEBUG").is_some() {
        let feeds = motion.iter().filter(|s| matches!(s, cam_core::model::Segment::Feed { .. } | cam_core::model::Segment::Arc { .. })).count();
        eprintln!("take_swept: {} segs ({feeds} cutting) r={phys_radius:.3} pad={raster_pad:.3}", motion.len());
    }
    true
}

/// **Take one planned row's material off the model the rest of the plan is measured against.**
///
/// This is the sequence made concrete: a row is planned against the stock as it stands, and then
/// the material it cuts is gone for every row after it. What is taken is what the row's own target
/// says it clears — a pocket's region at its floor, a hole at its diameter, a level's face at its
/// depth, the outline's kerf — so the next row's flute reach and shank clearance read the surface
/// the program will really have there when that row runs.
///
/// A measured level carries the exact usable region its path was built on.
///
/// **An area-clearing row is credited with the ground its own path sweeps, not the region it was
/// drawn in** ([`take_swept`]). The region is an intention; the path is what the machine does. A
/// level's region routinely holds bands narrower than every mill in the rack, and a pocket's
/// region is a rectangle round work the raster stops short of — banking those as cleared makes the
/// ground invisible to every row after it: no later row descends into it, and the post then refuses
/// the program for material no row claims (the E13g lid's side-A fault, t_88d6adb5). Taking the
/// sweep says the truth, so the level above re-derives its region with the strip still standing and
/// cuts it on its own pass.
///
/// `motion` is the row's own path, as the plan built it ([`PlanOp::motion`]). A row priced from
/// geometry has none yet. For a level we wait for a real path before taking material.
fn take_target(
    stock: &mut StockModel,
    job: &CamJob,
    _body: Option<&solidcraft_doc::ModelBody>,
    target: &Target,
    motion: &[cam_core::model::Segment],
    tool_diameter: f64,
    tool_slot: Option<i64>,
) {
    let tool_tip = job
        .tool_for(tool_slot)
        .map_or(crate::cmd::cam_field::Tip::Flat, |t| crate::cmd::cam_field::Tip::of(&t.tool));
    match target {
        // A facing pass skims the **whole blank**, not the machined face's boundary: the holes in
        // the face are holes in the part, and the pass goes straight over them.
        Target::Face { floor, .. } => {
            let non_flat = !matches!(tool_tip, crate::cmd::cam_field::Tip::Flat);
            if !motion.is_empty() && (non_flat || job.is_rotary() || !job.setup.keepouts.is_empty()) && tool_diameter > 0.0 {
                stock.cut_operation(motion, tool_diameter / 2.0, tool_tip);
            } else {
                stock.cut_region(&Region::rect(job.stock.xy_bounds()), floor.abs());
            }
        }
        Target::Drill { holes, depth, .. } => {
            if matches!(tool_tip, crate::cmd::cam_field::Tip::Cone(_)) {
                if !motion.is_empty() && tool_diameter.is_finite() && tool_diameter > 0.0 {
                    stock.cut_operation(motion, tool_diameter / 2.0, tool_tip);
                }
            } else {
                for hole in holes {
                    stock.cut_disc(hole.centre, hole.diameter / 2.0, *depth);
                }
            }
        }
        Target::Bore { holes, depth, .. } => {
            if !motion.is_empty() && tool_diameter > 0.0 {
                stock.cut_operation(motion, tool_diameter / 2.0, tool_tip);
            } else {
                for hole in holes {
                    stock.cut_disc(hole.centre, hole.diameter / 2.0, *depth);
                }
            }
        }
        Target::Pocket { loops, depth, .. } | Target::Finish { loops, depth, .. } => {
            let region = region_of_loops(&job.loops, loops);
            if let Some(region) = region.as_ref() {
                if take_swept(stock, motion, tool_diameter, tool_tip, Some(region)) {
                    return;
                }
                stock.cut_region(region, *depth);
            }
        }
        // **A groove is the loop's own band, taken to the depth its cone reaches.** The region is
        // the mouth the drawing states, so the material the rows after this one measure against is
        // that mouth at that depth — the same reading `cam.verify` takes of the row's own groove.
        Target::Engrave { loops, depth, .. } => {
            if !motion.is_empty() {
                stock.cut_operation(motion, tool_diameter / 2., tool_tip);
            } else if let Some(region) = region_of_loops(&job.loops, loops) {
                stock.cut_region(&region, *depth);
            }
        }
        Target::Surface => stock.cut_operation(motion, tool_diameter / 2., tool_tip),
        Target::Deburr { tool_slot, .. } => {
            if !motion.is_empty() {
                if let Some(tool) = job.tool_for(Some(*tool_slot)) {
                    let radius = tool.tool.radius();
                    if radius.is_finite() && radius > 0.0 {
                        stock.cut_operation(motion, radius, crate::cmd::cam_field::Tip::of(&tool.tool));
                    }
                }
            }
        }
        Target::Level { planned, depth, estimate, .. } => {
            // Only a priced proposal has an opening. Acceptance and saved jobs
            // always advance from the path they actually built.
            if motion.is_empty() {
                if let Some(open) = estimate {
                    stock.cut_region(open, *depth);
                }
            } else {
                take_swept(stock, motion, tool_diameter, tool_tip, Some(planned));
            }
        }
        Target::Through { ring, floor, .. } => {
            // The mouth's own area to the part's own underside: the whole column, which is what the
            // row commands and what the rows after it have to measure their material against. Taken
            // on the ring rather than on a disc, because a mouth is the model's own curve.
            stock.cut_region(&Region::new(vec![ring.clone()]), *floor);
        }
        Target::Outline { loop_ordinal, depth, silhouette, tabs, .. } => {
            // R2-P0-03: Whenever actual contour motion is available, credit the exact swept cutter
            // path (honouring outside compensation and actual variable-Z holding-tab lifts) so
            // proposal, acceptance, and rebuild stock models agree identically.
            if !motion.is_empty() && tool_diameter > 0.0 {
                stock.cut_operation(motion, tool_diameter / 2.0, tool_tip);
                return;
            }
            let ring: Option<&[P2]> = match silhouette {
                Some(ring) => Some(ring),
                None => usize::try_from(*loop_ordinal)
                    .ok()
                    .and_then(|o| o.checked_sub(1))
                    .and_then(|i| job.loops.loop_at(i)),
            };
            let Some(ring) = ring else { return };
            // **The tabs this row leaves standing**, on the boundary's own ruler: the same spans
            // the program bridges on. Cutting the whole kerf here would tell the rest of the plan
            // the part has floated away the instant the release runs, and every row after it would
            // be measured against a block that is not there.
            let kept = tabs.as_ref().map_or_else(Vec::new, |t| {
                cam_core::ops::contour::boundary_tab_spans(
                    cam_core::ops::contour::Tabs { count: t.count as usize, width: t.width, height: t.height, start_deg: t.start_deg },
                    ring,
                )
            });
            let ceiling = |t: &solidcraft_doc::cam::CamTabs| (*depth - t.height).max(0.0);
            match tabs.as_ref() {
                Some(t) if !kept.is_empty() => stock.cut_along_kept(ring, tool_diameter / 2.0, *depth, &kept, ceiling(t)),
                _ => stock.cut_along(ring, tool_diameter / 2.0, *depth),
            }
        }
    }
}

/// **Whether a row of this plan reaches `at`**, mm in the stock frame: the region its cut covers.
///
/// Used for one sentence only — naming *which* row of this setup emptied a spot the plan then
/// finds nothing to cut — so it answers about the geometry the row commands, not about the cutter
/// that runs it. `Outline` is false: a release cut walks a loop and clears no interior.
fn target_reaches(job: &CamJob, _body: Option<&solidcraft_doc::ModelBody>, target: &Target, at: P2) -> bool {
    match target {
        Target::Face { .. } => Region::rect(job.stock.xy_bounds()).contains(at),
        Target::Drill { holes, .. } | Target::Bore { holes, .. } => holes.iter().any(|h| h.centre.dist(at) <= h.diameter / 2.0),
        Target::Pocket { loops, .. } | Target::Finish { loops, .. } => region_of_loops(&job.loops, loops).is_some_and(|r| r.contains(at)),
        Target::Engrave { loops, .. } => region_of_loops(&job.loops, loops).is_some_and(|r| r.contains(at)),
        Target::Level { planned, .. } => planned.contains(at),
        Target::Through { ring, .. } => Region::new(vec![ring.clone()]).contains(at),
        Target::Outline { .. } | Target::Deburr { .. } | Target::Surface => false,
    }
}

/// **Which of the two things emptied this spot**, in the sentence the skip carries.
///
/// `left_at_start` is the material the previous setup left over `at`, `left` is what stands there
/// now. A feature with none left is not cut again either way, but "setup a opened it through" and
/// "the level row ahead of this one cleared it on its way past" send the operator to different
/// places: the first is a fact about the plate he is holding, the second a fact about this
/// program. The row that reaches it is named by its id, so the claim can be checked against the
/// plan in front of him.
fn emptied_words(
    job: &CamJob,
    body: Option<&solidcraft_doc::ModelBody>,
    ops: &[PlanOp],
    before: char,
    left_at_start: f64,
    left: f64,
    at: P2,
    feature: &str,
    gone: &str,
) -> String {
    if left_at_start <= crate::cmd::cam_stock::GONE_MM {
        return format!(
            "setup {before} already opened it through: the block turned over for this setup has no material over it, so there is nothing to cut — \
             {feature} is setup {before}'s work, and cutting it again would be a full pass in air followed by a re-entry on the wall setup {before} finished"
        );
    }
    let opener = ops
        .iter()
        .rev()
        .find(|o| target_reaches(job, body, &o.target, at))
        .map(|o| format!("`{}`", o.spec.id));
    match opener {
        Some(id) => format!(
            "the rows ahead of this one already clear it: the material over {feature} was {left_at_start:.2} mm when this setup started and is {left:.2} mm now — {id} reaches this spot on its way past, so there is nothing left to cut here and the feature is not cut a second time"
        ),
        None => format!(
            "the rows ahead of this one already clear it: the material over {feature} was {left_at_start:.2} mm when this setup started and is {left:.2} mm now, so there is nothing left to cut here{gone}"
        ),
    }
}

/// **Say where the planner has got to, and honour a stop** — for a plan computed beside the window
/// ([`crate::cmd::cam::PlanProgress`]).
///
/// A stage is a section of [`attempt`] (the facing pass, the levels, the features, the holes, the
/// outline) and the rows are the ones written so far; a stop is answered with an error, so the
/// proposal is never built from half a plan — nothing is applied unless the whole pass finished.
fn plan_stage(s: &Session, cmd: &'static str, stage: &str, rows: usize) -> Result<()> {
    // **Instrumented where it matters**: with `SC_CAM_PLAN_STAGE` set, every stage boundary prints,
    // with the seconds since the first one. That is the measurement the responsiveness card asks
    // for — which phase of a plan the minutes go to — and it costs one environment read per stage.
    static SINCE: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    if std::env::var_os("SC_CAM_PLAN_STAGE").is_some() {
        let since = SINCE.get_or_init(std::time::Instant::now);
        eprintln!("cam.plan stage · {stage} · {rows} rows · {:.2} s", since.elapsed().as_secs_f64());
    }
    let Some(progress) = s.cam_progress.as_ref() else { return Ok(()) };
    progress.at(stage, rows);
    if progress.stopped() {
        return Err(bad(cmd, super::cam::STOPPED));
    }
    Ok(())
}

/// Require a continuous slope through the sample on at least one axis.
/// A single jump next to a planar wall is not a fillet or a ramp.
pub(crate) fn sloped_residual(
    part: &cam_verify::Target, stock: &StockModel, x: f64, y: f64, depth: f64, tolerance: f64,
) -> bool {
    let z = part.at(x, y);
    if !z.is_finite() || z < -depth || stock.surface_at(x, y) <= z + tolerance {
        return false;
    }
    let h = part.cell_mm;
    [(h, 0.), (0., h)].into_iter().any(|(dx, dy)| {
        let a = (z - part.at(x - dx, y - dy)) / h;
        let b = (part.at(x + dx, y + dy) - z) / h;
        a * b > 0. && a.abs().min(b.abs()) > 0.005 && a.abs().max(b.abs()) < 12.
    })
}

fn surface_rest(
    s: &Session,
    job: &CamJob,
    part: &cam_verify::Target,
    stock: &mut StockModel,
    ops: &mut Vec<PlanOp>,
    warnings: &mut Vec<String>,
    body: Option<&solidcraft_doc::ModelBody>,
    cmd: &'static str,
) {
    use cam_core::ToolType;
    let Some(ball) = job.tools.iter().filter(|t| t.tool.kind == ToolType::Ball).min_by(|a, b| a.tool.diameter.total_cmp(&b.tool.diameter))
    else {
        return;
    };
    let tolerance = crate::cmd::cam_coverage::RESIDUAL_TOL_MM;
    let h = part.cell_mm;
    if !h.is_finite() || h <= 0. || job.stock.size[0] * job.stock.size[1] / (h * h) > cam_core::surface::HeightMap::MAX_CELLS as f64 {
        return;
    }
    let map = part.height_map();
    let (nx, ny) = map.size();
    let mut count = 0;
    let mut deep = 0;
    let mut steep = 0;
    let mut depth = 0.0_f64;
    for j in 0..ny {
        for i in 0..nx {
            let p = map.cell_centre(i, j);
            let z = part.at(p.x, p.y);
            if sloped_residual(part, stock, p.x, p.y, job.stock.size[2], tolerance) {
                count += 1;
                depth = depth.max(-z);
                deep += usize::from(stock.surface_at(p.x, p.y) - z > ball.tool.diameter);
                steep +=
                    usize::from(stock.surface_at(p.x, p.y) - z > ball.tool.radius() && map.slope_at(p.x, p.y).is_some_and(|g| g > 1.19));
            }
        }
    }
    let area = f64::from(count) * h * h;
    if area < 8. * ball.tool.diameter.powi(2) || depth < MIN_CUT_MM {
        return;
    }
    let broad = deep as f64 * h * h > 16. * ball.tool.diameter.powi(2);
    let mut passes = Vec::new();
    if broad {
        let mut flats: Vec<_> = job.tools.iter().filter(|t| t.tool.kind == ToolType::Flat).collect();
        flats.sort_by(|a, b| b.tool.diameter.total_cmp(&a.tool.diameter));
        flats.dedup_by(|a, b| a.tool.diameter == b.tool.diameter && a.tool.flute_length == b.tool.flute_length);
        passes.extend(flats.into_iter().map(|t| ("rough3d", t)));
    }
    // A narrow rim on a shallow bevel belongs to edge finishing. A
    // waterline needs a wall, not the handful of steep pixels where
    // a planar countersink meets its bore.
    let wall_area = steep as f64 * h * h;
    if wall_area > ball.tool.diameter.powi(2) && (broad || wall_area > 8. * ball.tool.diameter.powi(2) && wall_area > 0.25 * area) {
        passes.push(("waterline", ball));
    }
    passes.push(("parallel", ball));
    if broad {
        passes.push(("pencil", ball));
    }
    // A rejected cutter must not use up either roughing slot.
    let mut roughers = 0;
    for (kind, tool) in passes {
        if broad && kind != "rough3d" && roughers == 0 {
            warnings.push(format!(
                "3D finishing withheld for T{}: deep residual stock requires rough3d, but no rougher produced a usable cut",
                ball.number
            ));
            break;
        }
        if kind == "rough3d" && roughers >= 2 {
            continue;
        }
        let mut spec = CamOperation {
            id: format!("plan-{}-{kind}", ops.len() + 1),
            tool: Some(tool.number),
            after: ops.last().map(|prev| prev.spec.id.clone()),
            depth: Some(depth),
            rest_3d: true,
            residual_tolerance_mm: Some(tolerance),
            parallel_mode: (kind == "parallel").then(|| if broad { "compensated_bidirectional" } else { "one_way_climb" }.into()),
            ..planned_op(kind)
        };
        if kind == "waterline" {
            // Bound the vertical cusp on an 80 degree wall. The normal
            // scallop is multiplied by 1/cos(theta) when measured in Z.
            let angle = 80_f64.to_radians();
            let cusp = (0.04 * angle.cos()).min(tool.tool.radius());
            let pitch = 2. * angle.sin() * (cusp * (tool.tool.diameter - cusp)).sqrt();
            spec.cut.stepdown = Some(tool.settings.stepdown.min(tool.settings.stepover).min(pitch));
        }
        if kind == "rough3d" {
            spec.raster = true;
            spec.cut.stepdown = Some(tool.settings.stepdown);
            spec.cut.stepover = Some(tool.settings.stepover);
            spec.cut.stock_to_leave = Some(0.1);
            spec.step_up_mm = Some(tool.settings.stepdown * 0.5);
        }
        if kind == "pencil" {
            let mut residual = 0;
            for j in 1..ny - 1 {
                for i in 1..nx - 1 {
                    let p = map.cell_centre(i, j);
                    let (i, j) = (i as isize, j as isize);
                    let z = map.cell_top(i, j);
                    if z.is_finite()
                        && stock.surface_at(p.x, p.y) > z + tolerance
                        && map.cell_top(i - 1, j) + map.cell_top(i + 1, j) + map.cell_top(i, j - 1) + map.cell_top(i, j + 1) - 4. * z
                            > tolerance
                        && map.slope_at(p.x, p.y).is_some_and(|g| g < 1.19)
                    {
                        residual += 1;
                    }
                }
            }
            if f64::from(residual) * h * h < tool.tool.diameter.powi(2) {
                continue;
            }
            spec.ignore_below = Some(tolerance);
        }
        let measured = measure_on(s, job, &spec, Some(stock), 0, cmd);
        if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
            eprintln!(
                "surface rest {kind}: {area:.2} mm2 depth {depth:.3} result {:?}",
                measured.as_ref().map(|m| (m.motion.len(), m.seconds))
            );
        }
        let m = match measured {
            Ok(m) => m,
            Err(err) => {
                warnings.push(format!("{} refused for T{}: {err}", spec.id, tool.number));
                continue;
            }
        };
        if m.motion.is_empty() || state_of(job, &spec) != "proposed" {
            continue;
        }
        if kind == "rough3d" {
            roughers += 1;
        }
        let row = PlanOp {
            spec,
            target: Target::Surface,
            alternatives: Vec::new(),
            state: "proposed",
            surface: 0.,
            tool_source: "plan",
            tool_name: tool.name.clone(),
            tool_diameter: tool.tool.diameter,
            rpm: m.settings.rpm.unwrap_or_default(),
            feed: m.settings.feed,
            plunge: m.settings.plunge,
            stepdown: m.settings.stepdown,
            stepover: m.settings.stepover,
            est_seconds: m.seconds,
            passes: m.levels,
            holes: Vec::new(),
            area,
            advisory: Some(format!("{area:.1} mm² of remaining sloped surface")),
            estimated: false,
            stage: "single",
            leave: 0.,
            finishes: None,
            coverage: None,
            winner: None,
            motion: m.motion,
        };
        push_op(ops, stock, job, body, row);
    }
}

/// Add one row to the plan and take its material off the stock model, in that order: the row was
/// planned against the stock as it stood, and everything after it is planned against what it
/// leaves.
fn push_op(ops: &mut Vec<PlanOp>, stock: &mut StockModel, job: &CamJob, body: Option<&solidcraft_doc::ModelBody>, op: PlanOp) {
    if op.state != "present" {
        take_target(stock, job, body, &op.target, &op.motion, op.tool_diameter, op.spec.tool);
    }
    if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
        let bounds = match &op.target {
            Target::Pocket { loops, .. } => region_of_loops(&job.loops, loops).map(|r| r.bounds()),
            Target::Outline { loop_ordinal, .. } => region_of_loops(&job.loops, &[*loop_ordinal]).map(|r| r.bounds()),
            _ => None,
        };
        eprintln!(
            "after {:?} bounds={bounds:?}: surface(0,0)={:.2} ring(16.87,0.70)={:.2} hole(62.90,-32.06)={:.2}",
            op.spec.id,
            stock.surface_at(0.0, 0.0),
            stock.surface_at(16.87, 0.70),
            stock.surface_at(62.90, -32.06)
        );
    }
    ops.push(op);
}

/// How far a row must be cut back to obey the spindle's rating, and at what feed: the plan's own
/// arithmetic, kept separate from the row bookkeeping so it can be checked on its own.
///
/// Depth first, because depth is the lever that costs time and changes nothing about where the cut
/// goes; the feed only when even the lightest pass a planner may propose still overdraws the
/// spindle, since a thinner chip is exactly what a thermoplastic must not be given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PowerHold {
    /// The stepdown the row is held to, mm.
    pub pass: f64,
    /// The feed the row is held to, mm/min: unchanged unless depth alone cannot get under the
    /// ceiling.
    pub feed: f64,
}

/// The floor a pass may be cut back to, mm: below this a pass rubs rather than cuts, and the answer
/// to an over-powered feature has to be a slower feed instead.
pub(crate) const PASS_FLOOR_MM: f64 = 0.05;

/// The stepdown and feed that put an over-powered cut inside the spindle's continuous rating.
pub(crate) fn power_hold(cut: &cam_verify::PowerCut, feed: f64) -> PowerHold {
    // Down to a hundredth: the stepdown is printed on the row and dialled on the machine, and a
    // plan that quoted a pass it had rounded **up** would be over the limit it just obeyed.
    let mut pass = (cut.deepest_pass() * 100.0).floor() / 100.0;
    let mut held = feed;
    if pass < PASS_FLOOR_MM {
        pass = PASS_FLOOR_MM;
        // Re-price at the floor: the feed is the only other lever a plan may move without changing
        // the part, and it is taken down to a tenth so the row prints a number a person dials.
        let watts_at = |ap: f64, feed: f64| cam_verify::cut_power(ap, cut.ae, feed, cut.constant.kc);
        if watts_at(pass, feed) > cut.ceiling {
            // `P ∝ feed`, so the feed that fits is the current one scaled by the ratio, floored to
            // the tenth a machine is dialled at.
            let ratio = cut.ceiling / watts_at(pass, feed);
            held = (feed * ratio * 10.0).floor() / 10.0;
        }
    }
    PowerHold { pass, feed: held }
}

/// **Hold every row to the spindle's power limit, and say what the debt is when one is cut back.**
///
/// The planner's cutting numbers are the cutter's own material preset (see the module docs): a
/// stepdown a router-bit vendor published for that cutter, measured on no particular machine.
/// `cam.verify` now prices that cut against `spindle.power_w` and *refuses* the pass when it asks
/// for more power than the motor has — so a plan that proposed the row unaltered would be a
/// proposal whose first `cam.post` fails, which is the one thing a proposal must not be.
///
/// This holds the row to the same model before it is offered. It **reduces the stepdown**, never the
/// depth the feature needs, writes the reduction into the row's own `cut` (so `cam.plan.accept` cuts
/// the number the row printed, and the operation carries no surprise), re-prices the passes and the
/// clock at the new pass, and says — in the row's advisory *and* in the plan's warnings — what it
/// took away and what it based that on.
///
/// **Advice, not a refusal.** A part that has to be cut in more passes is a rack that takes longer,
/// not a part that cannot be made: the row stays, with the passes it now costs. Only a row whose
/// *lightest* plane still overdraws the spindle has its feed trimmed as well, and even then the row
/// stands with the conflict named rather than being dropped.
fn hold_power(job: &CamJob, ops: &mut [PlanOp], warnings: &mut Vec<String>) {
    let nameplate = job.machine.spindle.power_w;
    if !(nameplate.is_finite() && nameplate > 0.0) {
        return;
    }
    for op in ops.iter_mut() {
        let opening = adapt_pocket(job, op);
        let kind = op.spec.op.as_str();
        let width = opening.unwrap_or(op.stepover);
        let Some(cut) = cam_verify::power_of(&job.material, kind, op.tool_diameter, op.stepdown, width, op.feed, Some(nameplate)) else {
            continue;
        };
        if !cut.fails() {
            // A warning is advice the operator is free to take; it is not a cut this plan may not
            // propose. Only the failure is held.
            continue;
        }
        let before = op.stepdown;
        let before_feed = op.feed;
        let held = power_hold(&cut, before_feed);
        let (mut pass, mut feed) = (held.pass, held.feed);
        // Equality fails verification too. Move one dial tick inside the ceiling.
        if opening.is_some() && cam_verify::cut_power(pass, width, feed, cut.constant.kc) >= cut.ceiling {
            if pass > PASS_FLOOR_MM {
                pass -= 0.01;
            } else {
                feed -= 0.1;
            }
        }
        if pass >= before - 1e-9 && (feed - before_feed).abs() < 1e-9 {
            // Nothing to take: the row is already the lightest this model allows.
            continue;
        }
        if feed < before_feed && (op.spec.cut_typed.iter().any(|name| name == "feed")
            || op.spec.cut.feed.is_some() && op.spec.cut.feed != op.spec.power_feed)
        {
            warnings.push(format!("{} exceeds spindle power at the pinned feed. Reduce engagement or change the tool.", op.spec.id));
            continue;
        }
        op.spec.cut.stepdown = Some(pass);
        if (feed - before_feed).abs() > 1e-9 {
            op.spec.cut.feed = Some(feed);
            op.spec.power_feed = Some(feed);
        }
        op.stepdown = pass;
        op.feed = feed;
        // The passes and the clock the row now costs, from the depth the feature needs: a raster
        // pass is as long as the area over its stepover, so the time follows the level count.
        let depth = op.spec.depth.filter(|d| d.is_finite() && *d > 0.0);
        let old_passes = op.passes.max(1) as f64;
        if let Some(depth) = depth {
            let passes = (depth / pass).ceil().max(1.0);
            op.passes = passes as u64;
            op.est_seconds *= passes / old_passes;
        }
        let mat = op_material(job);
        let mut said = format!(
            "`{}` was cut back from a {before:.2} mm stepdown to {pass:.2} mm: at {ae:.2} mm wide and {before_feed:.0} mm/min in {mat}, \
             the preset's pass draws {watts:.0} W at the cutter ({ap:.2} × {ae:.2} mm × {before_feed:.0} mm/min × {kc:.0} N/mm² ÷ 60 000) \
             against the {ceiling:.0} W a {nameplate:.0} W spindle has there (80 % of its input rating, `spindle.power_w`)",
            op.spec.id,
            watts = cut.watts,
            ap = cut.ap,
            ae = cut.ae,
            kc = cut.constant.kc,
            ceiling = cut.ceiling,
            nameplate = cut.nameplate,
        );
        // **What kind of number the limit rests on**, in the plan's own words: "published" only
        // when the source published the material's own figure, "derived" when a measurement was
        // scaled by a factor this build chose, "assumption" when there is no figure at all. A plan
        // that reduced a stepdown is telling the operator the basis of the limit it obeyed.
        match cut.constant.basis {
            cam_verify::Basis::Published => {}
            cam_verify::Basis::Derived => said.push_str(&format!(
                "; the {kc:.1} N/mm² is derived rather than measured for {mat} — {}",
                cut.constant.cite,
                kc = cut.constant.kc
            )),
            cam_verify::Basis::Assumed => said.push_str(&format!(
                "; the {kc:.1} N/mm² is an assumption — this build holds no published figure for {mat} — and it is the number the check used ({})",
                cut.constant.cite,
                kc = cut.constant.kc
            )),
        }
        if let Some(depth) = depth {
            said.push_str(&format!(
                ". The row now takes {passes} passes over {depth:.2} mm instead of {old}",
                passes = op.passes,
                old = old_passes.round()
            ));
        }
        if (feed - before_feed).abs() > 1e-9 {
            said.push_str(&format!(". Its feed is held at {feed:.0} mm/min for the same reason"));
        }
        // **Which limit bound**, in the plan's own words: the machine's clamp, or the chip-load band
        // a slower feed would fall out of. That pairing is the operator's actual decision, so the
        // plan names it rather than quietly proposing the one number that fits the watts.
        if job.machine.feeds.max_feed_xy.is_finite()
            && job.machine.feeds.max_feed_xy > 0.0
            && before_feed >= job.machine.feeds.max_feed_xy - 1e-6
        {
            said.push_str(&format!(
                ". The feed was already at this machine's {:.0} mm/min clamp (`feeds.max_feed_xy`), so depth was the only lever available: \
                 a coarser stepover or a wider cutter is what would let the row run at the preset's own pass",
                job.machine.feeds.max_feed_xy
            ));
        }
        if let Some(band) = cam_verify::band_for(&job.material) {
            let flutes = job.tool_for(Some(op.spec.tool.unwrap_or_default())).map_or(0, |t| t.tool.flutes);
            if flutes > 0 && op.rpm > 0.0 {
                let chip_now = op.feed / (op.rpm * f64::from(flutes));
                let chip_before = before_feed / (op.rpm * f64::from(flutes));
                if chip_now < chip_before && chip_now < band.lo {
                    said.push_str(&format!(
                        ". Its tooth load falls with it, from {chip_before:.4} to {chip_now:.4} mm, and that is under the {lo:.3} mm floor of the {} band \
                         the operator's own report judges the cut by: if the teeth rub at these numbers, lower the rpm (which buys the chip back at the \
                         same feed) or take the row in a narrower stepover",
                        band.name,
                        lo = band.lo
                    ));
                }
            }
        }
        said.push('.');
        op.advisory = Some(match op.advisory.take() {
            Some(a) => format!("{a} {said}"),
            None => said.clone(),
        });
        if !warnings.contains(&said) {
            warnings.push(said);
        }
    }
}

/// Classify the opening before solving. An infeasible speed pair does
/// not change the full-slot engagement of a confined first ring.
fn confined_pocket(tool: &JobTool, spec: &CamOperation, region: &Region, height: f64) -> Option<(bool, f64)> {
    if spec.op != "pocket" || !spec.corner_feed || !tool.tool.is_flat() || !tool.allows_thermal_rates(spec) {
        return None;
    }
    let d = tool.tool.diameter;
    let base = tool.settings.feed;
    let ae = spec.cut.stepover.unwrap_or(tool.settings.stepover).min(d);
    if ![height, d, base, ae].iter().all(|v| v.is_finite() && *v > 0.) || height < 2. * d {
        return None;
    }
    let (length, width, corner) = cam_core::ops::pocket_exposure(region, d)?;
    if length * 60. / base < 1.0 {
        return None;
    }
    let severe = height / d >= 3. || width <= 1.5 || ae / d >= 0.9 || corner <= 0.5;
    Some((severe, corner))
}

/// One spindle command per pocket. Price the opening lap as a full slot.
/// No motor torque curve is assumed.
fn thermal_rates(job: &CamJob, tool: &JobTool, spec: &CamOperation, (severe, corner): (bool, f64)) -> Option<[f64; 3]> {
    let material = &job.material;
    let band = cam_verify::band_for(material)?;
    let d = tool.tool.diameter;
    let teeth = f64::from(tool.tool.flutes);
    let rpm = tool.tool.rpm;
    let base = tool.settings.feed;
    let entry = tool.settings.plunge;
    let ap = spec.cut.stepdown.unwrap_or(tool.settings.stepdown);
    let ae = spec.cut.stepover.unwrap_or(tool.settings.stepover).min(d);
    if ![teeth, rpm, entry, ap].iter().all(|v| v.is_finite() && *v > 0.) {
        return None;
    }
    let machine = &job.machine;
    let ceiling = rpm.min(machine.spindle.max_rpm) * if severe { 0.8 } else { 0.9 };
    let preset = if cam_verify::rubs_when_thin(material) {
        cam_verify::material_chipload(material, d)?.0
    } else {
        band.lo
    };
    let low = band.lo.max(preset * cam_verify::CHIP_RUB_SHARE);
    let mut high = band.hi;
    if let Some(id) = tool.library.as_deref() {
        high = high.min(crate::tool_library::library().ok()?.tool(id)?.max_chipload()?);
    }
    let power = cam_verify::power_of(material, "pocket", d, ap, d, base, Some(machine.spindle.power_w))?;
    // The verifier refuses equality at the cutting ceiling. Leave one feed tick.
    let feed_limit = (power.fastest_feed() - 0.1).min(machine.feeds.max_feed_xy);
    let z_limit = machine.feeds.max_feed_z.unwrap_or(machine.feeds.max_feed_xy);
    let top = (ceiling / 500.).floor() * 500.;
    for i in 0..32 {
        let n = top - f64::from(i) * 500.;
        if n < machine.spindle.min_rpm || n <= 0. { break; }
        let t = n * teeth;
        // Keep strictly inside both boundaries after quantisation. A power hold
        // must never increase the tooth load, even when lowering the speed.
        let cap = (high * t - 0.1).min(feed_limit);
        let feed = ((base * n / rpm).min(cap) * 10.).floor() / 10.;
        // The helix uses the plunge feed for a flat cleanup turn too. Protect
        // that lateral chip without exceeding either the preset entry speed
        // or the material's entry prescription when lifting a thin chip.
        let mut plunge = entry * n / rpm;
        if cam_verify::rubs_when_thin(material) {
            let cleanup = ((low * t * 10.).floor() + 1.) / 10.;
            plunge = plunge.max(cleanup.min(preset * cam_verify::PLUNGE_SHARE * t));
        }
        let plunge = (plunge.min(entry).min(cap).min(z_limit).min(feed) * 10.).floor() / 10.;
        let slot = cam_core::ops::engagement_feed(feed, 1., material);
        let ring = cam_core::ops::engagement_feed(feed, ae / d, material).min(feed);
        let slow = slot.min(ring);
        let corner_floor = (low * t).floor() + 1.;
        let actual_min = (slow * corner).max(corner_floor).min(slow);
        if feed > 0. && actual_min > low * t && slot <= cap && ring <= cap
            && plunge > low * t
            && cam_verify::cut_power(ap, d, feed.max(slot), power.constant.kc) < power.ceiling
        {
            return Some([n, feed, plunge]);
        }
    }
    None
}

fn adapt_pocket(job: &CamJob, op: &mut PlanOp) -> Option<f64> {
    if op.state != "proposed" || op.spec.op != "pocket" || op.stage == "finish" {
        return None;
    }
    let tool = job.tool_for(op.spec.tool)?;
    let owned;
    let (region, depth) = match &op.target {
        Target::Level { planned, depth, .. } => (planned, *depth),
        Target::Through { ring, floor, .. } => {
            owned = Region::new(vec![ring.clone()]);
            (&owned, *floor)
        }
        Target::Pocket { loops, depth, .. } => {
            owned = region_of_loops(&job.loops, loops)?;
            (&owned, *depth)
        }
        _ => return None,
    };
    let exposure = confined_pocket(tool, &op.spec, region, depth + op.surface.min(0.))?;
    if let Some([rpm, feed, plunge]) = thermal_rates(job, tool, &op.spec, exposure) {
        op.spec.thermal_cut = Some([rpm, feed, plunge]);
        op.rpm = rpm;
        op.est_seconds *= op.feed / feed;
        op.feed = feed;
        op.plunge = plunge;
    }
    Some(tool.tool.diameter)
}

/// Use the same chord walk and entry limit as verification. A sustained rate
/// survives at least a quarter second of cutting, even across tiny helix chords.
fn cutting_rates(op: &cam_core::model::Operation, stock: &StockModel, d: f64, spring: bool) -> (f64, f64) {
    let mut field = stock.field().clone();
    let (mut moves, mut segments) = (Vec::new(), Vec::new());
    super::cam::push_moves(op, 0, d / 2., &mut None, super::cam::PATH_CHORD, &mut moves, &mut segments);
    let (mut low, mut high) = (f64::INFINITY, 0.0_f64);
    let (mut rate, mut seconds) = (0.0_f64, 0.);
    for (m, i) in moves.iter().zip(segments) {
        let Some(p) = m.start else { continue };
        if m.kind == "rapid" {
            seconds = 0.;
            continue;
        }
        if matches!(op.segments.get(i as usize), Some(cam_core::model::Segment::Feed { air_reentry: true, .. })) {
            continue;
        }
        let q = m.end;
        let xy = (p[0] - q[0]).hypot(p[1] - q[1]);
        let cutting = field.sweep(p, q, d / 2., crate::cmd::cam_field::Tip::Flat).is_some();
        if !cutting && !spring {
            continue;
        }
        let f = super::cam_readback::descent_limit(p, q, op.settings.plunge).map_or(m.feed, |cap| m.feed.min(cap));
        if f <= 0. {
            continue;
        }
        high = high.max(f);
        // Axial thrust has a separate prescription. A descending helix is lateral.
        let effective = if xy <= 1e-6 { f / cam_verify::PLUNGE_SHARE } else { f };
        if (effective - rate).abs() > 0.05 {
            rate = effective;
            seconds = 0.;
        }
        seconds += xy.hypot(p[2] - q[2]) * 60. / f;
        if seconds >= 0.25 {
            low = low.min(rate);
        }
    }
    (low, high)
}

fn coupled_rates(job: &CamJob, tool: &JobTool, spec: &CamOperation, target: f64, slow: f64, fast: f64, base: [f64; 3]) -> Option<[f64; 3]> {
    if !tool.allows_thermal_rates(spec) {
        return None;
    }
    let [rpm, feed, plunge] = base;
    let teeth = f64::from(tool.tool.flutes);
    let machine = &job.machine;
    let max_chip = cam_verify::band_for(&job.material)?.hi.min(cam_verify::max_chipload_of(tool).unwrap_or(f64::INFINITY));
    let top = rpm.min(tool.tool.rpm).min(machine.spindle.max_rpm).min(slow / (target * teeth));
    if !top.is_finite() || teeth <= 0. || target <= 0. {
        return None;
    }
    for i in 0..64 {
        let n = ((top / 500. + 1e-9).floor() - f64::from(i)) * 500.;
        if n < machine.spindle.min_rpm || n <= 0. {
            break;
        }
        let cap = (max_chip * teeth * n - 0.1).min(machine.feeds.max_feed_xy);
        // Preserve the slow segment. Cap faster programmed laps when the
        // new tooth load would exceed the cutter's published ceiling.
        let lateral = feed.min((cap * 10.).floor() / 10.);
        let peak = if fast > feed { fast } else { fast.min(lateral) };
        let entry = plunge.min(lateral).min(machine.feeds.max_feed_z.unwrap_or(machine.feeds.max_feed_xy));
        if peak <= cap && lateral >= target * teeth * n && entry >= target * teeth * n * cam_verify::PLUNGE_SHARE {
            return Some([n, lateral, entry]);
        }
    }
    None
}

/// Capping nominal feed can also slow adaptive lanes. Test the regenerated
/// path before accepting any RPM change, including a proportionally lower one.
fn meets_thermal_target(sustained: f64, rpm: f64, teeth: f64, target: f64) -> bool {
    sustained + 1e-6 >= target * rpm * teeth
}

/// Final pricing runs after strategy selection, power and spring mitigation.
/// Replay the resolved predecessor so a repeated finish remains a spring.
fn price_thermoplastics(
    s: &Session,
    job: &CamJob,
    body: Option<&solidcraft_doc::ModelBody>,
    ops: &mut [PlanOp],
    held: &StockModel,
    warnings: &mut Vec<String>,
    cmd: &'static str,
) {
    let Some(resin) = cam_core::ops::thermal::resin(&job.material) else { return };
    let eligible = |row: &PlanOp| {
        row.state == "proposed"
            && matches!(row.spec.op.as_str(), "pocket" | "adaptive" | "bore" | "rest" | "contour")
            && job.tool_for(row.spec.tool).is_some_and(|tool| tool.tool.is_flat() && tool.allows_thermal_rates(&row.spec))
    };
    let Some(end) = ops.iter().rposition(eligible) else { return };
    let mut preview = job.clone();
    let mut live = held.clone();
    for row in ops[..=end].iter_mut().filter(|o| o.state == "proposed") {
        // A generated spring must repeat the finish with the same axial
        // setting even if thermal pricing lightened that finish.
        let mut chosen = row.spec.clone();
        if eligible(row) && row.spec.op == "contour" && row.spec.cut_typed.is_empty()
            && let Some(parent) = row.spec.after.as_ref()
            && let Some(prior) = preview.setup.operations.last()
            && prior.id == *parent && prior.after.is_some() && prior.cut.stock_to_leave == Some(0.)
            && prior.thermal_cut.is_some()
        {
            chosen.cut.stepdown = prior.cut.stepdown;
        }
        let spec = &chosen;
        // Bore ordering uses the previous operation's final XY, even when
        // that operation (for example a facing pass) needs no repricing.
        let built = plan_proposed_on_face(s, &preview, spec, Some(&live), cmd);
        if !eligible(row) {
            if let Ok((op, place)) = built {
                preview.placement.insert(spec.id.clone(), place);
                preview.operations.push(op);
            }
        } else if let Some(tool) = job.tool_for(spec.tool)
            && let Ok((mut op, mut place)) = built
        {
            let d = tool.tool.diameter;
            let spring = spec.op == "contour"
                && spec.after.as_ref().is_some_and(|id| {
                    preview.setup.operations.iter().any(|prior| &prior.id == id && prior.after.is_some() && prior.cut.stock_to_leave == Some(0.))
                });
            // A spring's 90% reduction is applied by the contour planner during
            // replay. Persist its input feed, never the already reduced result.
            let base =
                spec.thermal_cut.unwrap_or([tool.tool.rpm, if spring { tool.settings.feed } else { op.settings.feed }, op.settings.plunge]);
            let target = cam_verify::material_chipload(&job.material, d).map(|(chip, _)| resin.target(chip));
            let (slow, fast) = cutting_rates(&op, &live, d, spring);
            let hot = target.is_some_and(|chip| slow < chip * base[0] * f64::from(tool.tool.flutes));
            let clear = d <= 2.5 && spec.op != "contour" && -op.min_z() >= d;
            if hot || clear {
                let rates = target.and_then(|chip| coupled_rates(job, tool, spec, chip, slow, fast, base));
                let mut trial = spec.clone();
                trial.thermal_cut = rates.or_else(|| clear.then_some(base));
                // The flex-limited outline was certified at ap * feed / RPM.
                // Keep that load budget when a slower spindle takes a thicker chip.
                if let Some([n,feed,_]) = rates
                    && spec.op == "contour" && !spring && n < base[0]
                    && let Some(ap) = spec.cut.stepdown
                    && !spec.cut_typed.iter().chain(&job.setup.cut_typed).any(|k| k == "stepdown")
                {
                    let saved = job.setup.tools.iter().find(|t| t.number == tool.number).unwrap_or(&job.setup.tool);
                    let pinned = saved.step_pins.as_ref().map_or(saved.cut.is_some(), |pins| pins.iter().any(|k| k == "stepdown"));
                    let limit = (ap * (base[1]/feed) * (n/base[0]) * 1000.).floor() / 1000.;
                    if limit < ap {
                        if pinned || limit < PASS_FLOOR_MM {
                            trial.thermal_cut = None;
                            warnings.push(format!("{} — retained RPM to respect the axial load limit.", spec.id));
                        } else {
                            trial.cut.stepdown = Some(limit);
                        }
                    }
                }
                if hot && rates.is_none() {
                    warnings.push(format!("{} — no feasible anti-melt RPM. Open the slot or reduce engagement.", spec.id));
                }
                // Require full clearance links around evacuation operations.
                // Wave 9 proposals retained efficient links on their rate tuples.
                if clear {
                    trial.efficient_links = false;
                }
                // A rejected speed change must not also discard the clearing
                // lifts. Rebuild those at the original rates under the same checks.
                let fallback = (clear && rates.is_some()).then(|| CamOperation {
                    thermal_cut: Some(base), efficient_links: false, ..spec.clone()
                });
                for (trial, check_target) in std::iter::once((trial, rates.is_some())).chain(fallback.map(|op| (op, false))) {
                    if trial.thermal_cut.is_none() || trial == *spec {
                        break;
                    }
                    if let Ok((candidate, placement)) = plan_proposed_on_face(s, &preview, &trial, Some(&live), cmd) {
                        let n = candidate.settings.rpm.unwrap_or(tool.tool.rpm);
                        let (lo, hi) = cutting_rates(&candidate, &live, d, spring);
                        let limit = cam_verify::max_chipload_of(tool)
                            .unwrap_or(f64::INFINITY)
                            .min(cam_verify::band_for(&job.material).map_or(f64::INFINITY, |b| b.hi));
                        let teeth = f64::from(tool.tool.flutes);
                        if check_target && target.is_some_and(|chip| !meets_thermal_target(lo, n, teeth, chip)) {
                            warnings.push(format!("{} — retained original rates. Open the slot or reduce engagement to meet the anti-melt target.", spec.id));
                        } else if hi <= limit * n * teeth
                            && !cam_verify::power_of(
                                &job.material,
                                &spec.op,
                                d,
                                candidate.settings.stepdown,
                                candidate.settings.stepover,
                                hi,
                                Some(job.machine.spindle.power_w),
                            )
                            .is_some_and(|p| p.fails())
                        {
                            chosen = trial;
                            op = candidate;
                            place = placement;
                            break;
                        } else {
                            warnings.push(format!("{} — thermal adjustment exceeds the tool or power limit.", spec.id));
                        }
                    } else {
                        warnings.push(format!("{} — could not certify thermal adjustment.", spec.id));
                    }
                }
            }
            // Also replay the baseline when pricing was infeasible or a no-op.
            if chosen != row.spec || row.motion != op.segments {
                let measured = numbers_of(&preview, &op, &place, Some(tool), map_cell_of(Some(&live)));
                install_measurement(row, chosen, measured);
            }
            preview.placement.insert(row.spec.id.clone(), place);
            preview.operations.push(op);
        }
        take_target(&mut live, job, body, &row.target, &row.motion, row.tool_diameter, row.spec.tool);
        preview.setup.operations.push(row.spec.clone());
    }

    // Joining at acceptance drops a duplicate approach rapid on flat jobs.
    // Keep the same endpoints on the rows used for the final stock replay.
    let (full, safe) = (job.settings.retract_z, job.settings.safe_z);
    if safe >= 1. && full > safe && !job.is_rotary() && job.keepouts.is_empty() && job.fixtures.is_empty() && job.setup.setup_count() == 1 {
        use super::cam::job::{allows_flat_link, join_flat_motion};
        // A reused predecessor may already have a shortened exit. Restore it
        // before joining to the regenerated approach, just as acceptance does.
        let mut rows = ops.iter_mut().filter(|r| r.state == "proposed");
        let Some(mut prev) = rows.next() else { return };
        for next in rows {
            if let Some(cam_core::model::Segment::Rapid { to }) = prev.motion.last_mut()
                && to[2] == safe
            {
                to[2] = full;
            }
            if prev.spec.tool == next.spec.tool && allows_flat_link(&prev.spec) && allows_flat_link(&next.spec) {
                join_flat_motion(&mut prev.motion, &mut next.motion, full, safe);
            }
            prev = next;
        }
    }
}

/// Defaults belong only to newly proposed operations.
fn planned_op(kind: &str) -> CamOperation {
    CamOperation {
        op: kind.to_owned(),
        efficient_links: true,
        corner_feed: matches!(kind, "contour" | "pocket" | "rest"),
        corner_relief: kind == "contour",
        transition_feed: kind == "contour",
        smart_seam: kind == "contour",
        ..CamOperation::default()
    }
}

// A level with room to run off its edge is open. Through holes and closed recesses
// bounded by standing walls keep their slotting preset.
fn open_ground(ground: &Region, part: Option<&cam_verify::Target>, floor: f64) -> bool {
    let Some(part) = part else { return false };
    ground.loops().iter().enumerate().any(|(i, ring)| {
        !ground.is_hole(i)
            && ring.iter().zip(ring.iter().cycle().skip(1)).any(|(&a, &b)| {
                let d = b - a;
                let length = a.dist(b);
                if length < 0.5 {
                    return false;
                }
                let mid = (a + b) * 0.5;
                let offset = P2::new(-d.y, d.x) * (0.25 / length);
                [mid + offset, mid - offset].iter().any(|&pt| {
                    let top = part.at(pt.x, pt.y);
                    !ground.contains(pt) && (!top.is_finite() || top <= floor + TOP_EPS)
                })
            })
    })
}

fn plastic_steps(material: &str) -> Option<(f64, f64, f64)> {
    use cam_core::ops::thermal::{resin, Resin};
    Some(match resin(material)? {
        Resin::Cpvc => (0.60, 0.30, 0.45),
        Resin::Pvc => (0.60, 0.35, 0.50),
        Resin::Acetal | Resin::Hdpe => (0.65, 0.40, 0.50),
        Resin::Acrylic => (0.55, 0.25, 0.40),
        _ => return None,
    })
}

fn plastic_roughing_defaults(job: &CamJob, tool: &JobTool, facing: bool) -> solidcraft_doc::cam::CamOverrides {
    let mut cut = solidcraft_doc::cam::CamOverrides::default();
    let Some((width, depth, pocket)) = plastic_steps(&job.material) else { return cut };
    if !tool.tool.is_flat() || !matches!(crate::cmd::cam_field::Tip::of(&tool.tool), crate::cmd::cam_field::Tip::Flat) {
        return cut;
    }
    let setup = &job.setup;
    let rack = setup.tools.iter().find(|t| t.number == tool.number).unwrap_or(&setup.tool);
    let pinned = |field: &str| rack.step_pins.as_ref().map_or(rack.cut.is_some(), |pins| pins.iter().any(|k| k == field));
    let d = tool.tool.diameter;
    if !pinned("stepover") {
        cut.stepover =
            Some(if setup.cut_typed.iter().any(|k| k == "stepover") { setup.cut.stepover } else { d * if facing { width } else { pocket } });
    }
    if facing && !pinned("stepdown") {
        cut.stepdown = Some(if setup.cut_typed.iter().any(|k| k == "stepdown") {
            setup.cut.stepdown
        } else {
            (depth * d).min(job.stock.size[2]).min(tool.tool.flute_length)
        });
    }
    cut
}

fn op_material(job: &CamJob) -> String {
    let m = job.material.trim();
    if m.is_empty() { "the blank".to_string() } else { m.replace('_', " ") }
}

/// **The hole whose depth the order of the program made, not the part.**
///
/// A hole that opens on a level 8.80 mm below the blank's top is 17.20 mm deep from that level and
/// 26.00 mm from the top. If the stock model still stands at the top over the hole, then no
/// operation *ahead of this row* cleared the level: the row cannot reach its floor, and the depth
/// it refuses is a depth this program never asks it to cut. Naming the flute length there would be
/// honest arithmetic about the wrong workpiece — the operator's problem is the order, and the
/// sentence has to say so: which surface the hole opens on, where the stock still stands, and that
/// clearing the level first is what makes the row reachable.
///
/// `None` when the stock is already at or below the part's surface there: then the row is measured
/// against the material it actually meets, and any refusal is about the cutter.
fn clearing_order_note(part: Option<&cam_verify::Target>, stock: &StockModel, hole: &Hole, depth: f64) -> Option<String> {
    let part = part?;
    // A hole's centre is the hole, not the part — the surface it opens on is the rim just outside
    // the mouth, on all four sides, and the highest of them is the one the cutter enters.
    let r = (hole.diameter / 2.0).max(0.05);
    let mut opens_on = f64::NEG_INFINITY;
    for (dx, dy) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        let at = part.at(hole.centre.x + dx * r * 1.05, hole.centre.y + dy * r * 1.05);
        if at.is_finite() {
            opens_on = opens_on.max(at);
        }
    }
    if !opens_on.is_finite() {
        return None;
    }
    let stands_at = stock.surface_at(hole.centre.x, hole.centre.y);
    if stands_at <= opens_on + 1e-6 {
        return None;
    }
    let reachable = (depth + opens_on).max(0.0);
    Some(format!(
        "the hole opens on the part's surface at z = {opens_on:.2} mm, but the stock over it still stands at z = {stands_at:.2} mm: no operation ahead of this row cleared that surface, so it is measured as {depth:.2} mm deep from the blank's top instead of {reachable:.2} mm from the surface it opens on — clear that level before this hole (the level's pocket has to run first), and the cut is {reachable:.2} mm"
    ))
}

/// **The same ordering question for a hole in a level**, whose surface the plan knows exactly:
/// the level's own face.
///
/// A hole in a level can only be measured from that level if the level was cleared first. When the
/// level's pocket was refused — a slot too narrow for the rack, a cut deeper than the cutter's flute
/// — the stock over the hole is still the blank, the hole is measured from the blank's top, and
/// that is a depth no cutter in this rack can reach. Say so, with both numbers, instead of handing
/// the operator a 40.50 mm refusal for a 17.00 mm cut.
fn level_order_note(stock: &StockModel, centre: P2, face_z: f64, depth: f64) -> Option<String> {
    let stands_at = stock.surface_at(centre.x, centre.y);
    if stands_at <= face_z + 1e-6 {
        return None;
    }
    let reachable = (depth + face_z).max(0.0);
    Some(format!(
        "the hole opens on the part's surface at z = {face_z:.2} mm, but the stock over it still stands at z = {stands_at:.2} mm: no operation ahead of this row cleared that surface, so it is measured as {depth:.2} mm deep from the blank's top instead of {reachable:.2} mm from the surface it opens on — clear that level before this hole (the level's pocket has to run first), and the cut is {reachable:.2} mm"
    ))
}

/// What one other cutter in the rack would cost on one operation.
#[derive(Clone, Debug)]
pub struct Alt {
    pub tool: i64,
    pub name: String,
    pub fits: bool,
    pub why: Option<String>,
    pub est_seconds: Option<f64>,
    pub passes: Option<u64>,
}

/// A feature the plan could not cut, and why.
#[derive(Clone, Debug)]
pub struct PlanSkip {
    pub feature: String,
    pub why: String,
    /// How far below the top of the blank the level this skip is about sits, when the skip is
    /// about a level — written for a level no mounted cutter can clear **and** for a level the plan
    /// cleared while keeping material no rack cutter can enter (a passage narrower than its row's
    /// cutter, with no narrower mill mounted).
    ///
    /// It is the level's **floor**, the one depth the plan knows it by. `cam.verify` joins a place
    /// to a skip within 0.30 mm of the place's own ground depth, and the material standing in a
    /// passage can sit well above the floor (0.44 mm on the E13g lid) — so this is not a promise
    /// that every place the skip is about lands in the join, and the check does not need one: it
    /// reads the passage's own width against the narrowest cutter mounted, and this list supplies
    /// the plan's words when the depths do line up. For a **mouth refused as a tapered wall** it is
    /// the foot that mouth's own ground bottoms out at, and `opens_to_mm` carries the bore's end
    /// under it (t_d206004d).
    pub depth_mm: Option<f64>,
    /// **What kind of refusal this is**, in the one vocabulary the whole list uses: `level` — a
    /// level of the part the plan enumerated and could not clear; `face` — a face the reader could
    /// not interpret at all, which no operation of any kind can be planned over; `feature` —
    /// everything else (a hole with no bit, an outline, a hole set split across two floors), which is
    /// what every skip written before this field existed is; `void` — a place the design leaves open
    /// right through the part that no row claimed and nothing mounted fits, which the reconciliation
    /// pass names rather than cutting into the wall round it (t_8c6a7260). `CamSkip::kind` carries
    /// the same word into the saved job and the printed sheet.
    pub kind: &'static str,
    /// The face this refusal is about, in the body's own face order — `None` for a refusal that is
    /// not about one face.
    pub face: Option<u64>,
    /// **The area the refusal leaves standing**, mm², when the plan could measure it.
    pub area_mm2: Option<f64>,
    /// **Where the opening under a refused mouth carries on to** (t_d206004d), mm below the top of
    /// the blank: on a loop refused as a tapered wall, `depth_mm` is where the wall's own ground
    /// bottoms out at its foot, and this is the end of the void the mouth's centre opens into —
    /// the bore's own bottom under a countersink. The two are different places, and the refusal
    /// stands for both: no pass here is planned, neither the mouth down to its foot nor the column
    /// beneath it. `cam.verify` joins a place to a skip by depth, and the material standing in a
    /// countersunk mouth is priced against the design's own underside, so this is what keeps that
    /// finding the plan's refusal instead of a row's omission.
    pub opens_to_mm: Option<f64>,
    /// **Where the refused loop lies in plan view**, when the refusal is about one loop: its centre
    /// and half-extents, mm in the job's stock frame (t_c271aceb). `cam.verify` joins a place to a
    /// skip by depth, and six countersink mouths refused at one depth would all quote the first row
    /// — this is what lets the check quote the loop the place actually sits in.
    pub footprint: Option<CamSkipFootprint>,
    /// **The widest disc that fits anywhere in the ground this refusal leaves standing**, mm, when
    /// the plan measured it. See `solidcraft_doc::cam::CamSkip::width_mm`: `cam.verify` cannot
    /// resolve fit finer than one grid cell, and a passage narrower than the mill by less than that
    /// reads as admitted when it is not. Written only where that measurement is narrower than the
    /// narrowest mill mounted, so a wide level's refusal never silences the check's own reading.
    pub width_mm: Option<f64>,
}

impl PlanSkip {
    /// The fields every skip carries beyond its words and its depth: no kind of its own, no face, no
    /// area. A literal that has nothing more to say ends with `..PlanSkip::plain()`.
    ///
    /// `feature` is the kind a skip with no vocabulary falls to, and it is what an entry written
    /// before the kinds existed means: it names one feature the program has no row for and says
    /// nothing about which family of refusal it belongs to.
    fn plain() -> Self {
        PlanSkip {
            feature: String::new(),
            why: String::new(),
            depth_mm: None,
            kind: "feature",
            face: None,
            area_mm2: None,
            opens_to_mm: None,
            footprint: None,
            width_mm: None,
        }
    }

    /// A **level** the plan enumerated and did not clear: the face it is, the area it stands over,
    /// and the height it sits at when the plan knows it.
    fn level(face: usize, area_mm2: f64) -> Self {
        PlanSkip {
            kind: "level",
            face: Some(face as u64),
            area_mm2: Some(area_mm2),
            ..PlanSkip::plain()
        }
    }

    /// A **face the reader could not interpret**: named by the body's own face index, with the area
    /// it stands over. This is the refusal that used to be silence.
    fn unreadable_face(face: usize, area_mm2: f64) -> Self {
        PlanSkip {
            kind: "face",
            face: Some(face as u64),
            area_mm2: Some(area_mm2),
            ..PlanSkip::plain()
        }
    }
}

/// **One level of the part the planner detected, and what became of it.**
///
/// The plan already enumerated every up-facing level of the body below the stock's top
/// ([`blank_levels`]); what it did with each one was legible only from the operations and refusals
/// it produced, and a level it walked past — a face the reader could not interpret, a moment's
/// `continue` — left nothing behind at all. That silence is what this list removes: one row per
/// detected level, whichever way it ended, so the operator can enumerate the part's levels and read
/// the planner's answer for each without running a second diagnostic.
///
/// The states are the whole vocabulary:
///
/// * `planned` — a row in this plan clears it, named by `operation`;
/// * `present` — the job already holds an operation on it (an operator's own, added by hand or by
///   an earlier acceptance), so this plan proposes no second row for it: visible, not duplicated;
/// * `covered` — its ground lies inside the machined face's own boundary, so the planner treats it
///   as part of that face rather than a level of its own: it is cleared by the row planned over the
///   loop that bounds it, when the face's loop set carries one, and `cam.verify` is what says
///   whether it was. The entry exists so the level is named either way;
/// * `declined` — **the refusal this card is about**: either the reader could not interpret the face
///   (`state: "declined"` with the `face` kind in `skipped`) or no cutter/row covers it, and the
///   entry in `skipped` carries the reason, the area and the height;
/// * `empty` — a level of no measurable area (two coincident faces), which leaves nothing standing.
#[derive(Clone, Debug)]
pub struct PlanLevel {
    /// The face's index in the body's own face order — the number every CAM command hands out.
    pub face: usize,
    /// That face's height in the stock frame, mm (negative below the blank's top).
    pub z: f64,
    /// The face's own area, mm², read from the body — the material this level is.
    pub area_mm2: f64,
    /// `planned`, `present`, `covered`, `declined` or `empty`.
    pub state: &'static str,
    /// The operation that cuts it, when one does (`planned` or `present`).
    pub operation: Option<String>,
    /// The planner's own sentence for a level it did not clear — the same words the matching
    /// `skipped` entry carries, so the ledger and the refusal list cannot describe one level two
    /// ways.
    pub why: Option<String>,
}

/// **A face the reader could not interpret, as the three things the plan owes for it**: the refusal
/// it saves and prints, the ledger entry that says the level was enumerated, and the warning the
/// reply carries so a reader who only skims `warnings` still sees it.
///
/// Kept as one function, and out of the loop, so the sentence is testable without geometry that
/// reproduces an unreadable boundary: `reason` is the face reader's own sentence verbatim
/// ([`face_refusal_reason`]), which is the part that must never be paraphrased — an operator greps
/// for their body's complaint, not for ours.
pub(crate) fn unreadable_face_refusal(face: usize, z: f64, area_mm2: f64, reason: &str) -> (PlanSkip, PlanLevel, String) {
    let depth = -z;
    let why = format!(
        "{reason}. No operation can be planned over a boundary the reader cannot read, so this face's {area_mm2:.2} mm² stands at \
         z = {z:.2} mm — {depth:.2} mm below the top of the blank — and no row of this program takes it down: repairing the body's \
         boundary (or planning the level on a body this workspace can read) is the only cure"
    );
    let warning = format!("face {face}, {area_mm2:.2} mm² at z = {z:.2} mm, is not planned: {reason}");
    let skip = PlanSkip {
        depth_mm: Some(depth),
        feature: format!("face {face}, a level of the part {depth:.2} mm below the top of the blank ({area_mm2:.2} mm²), which the face reader cannot interpret"),
        why: why.clone(),
        ..PlanSkip::unreadable_face(face, area_mm2)
    };
    let entry = PlanLevel {
        face,
        z,
        area_mm2,
        state: "declined",
        operation: None,
        why: Some(why),
    };
    (skip, entry, warning)
}

/// A detected level that a row of this plan cuts: the planner's answer for it is the operation it
/// proposed, either a new row (`planned`) or one the job already holds (`present`).
///
/// `state` is the **operation's** state as [`state_of`] speaks it (`present` or `proposed`); the
/// ledger has its own two words for the same fact. Translating here rather than at the two call
/// sites is deliberate: the ledger's vocabulary is documented as five states and a `proposed` row
/// leaking into it is exactly the kind of unlisted value an operator's script would trip over.
fn level_row(face: usize, z: f64, area_mm2: f64, state: &'static str, operation: String) -> PlanLevel {
    PlanLevel {
        face,
        z,
        area_mm2,
        state: if state == "present" { "present" } else { "planned" },
        operation: Some(operation),
        why: None,
    }
}

/// One cutter the plan proposes **loading**, as the planner resolved it.
///
/// The operator-facing half is [`CamPlanLoadingView`]; this carries the resolved job tool too, so
/// `cam.plan.accept` mounts exactly the cutter the plan priced and no second resolution can pick a
/// different one.
#[derive(Clone, Debug)]
pub struct Loading {
    /// The ATC pocket to put it in: a free one, never one a mounted cutter already holds.
    pub(crate) slot: i64,
    pub(crate) library_id: String,
    pub(crate) name: String,
    pub(crate) diameter: f64,
    pub(crate) kind: String,
    /// The operations that end up running on it, by id. Empty until the second pass is planned.
    pub(crate) cuts: Vec<String>,
    /// What loading it buys, in one sentence.
    pub(crate) why: String,
    /// The time it saves against the best mounted cutter, seconds; `0` when the rack cannot cut
    /// the feature at all.
    pub(crate) saves_seconds: f64,
    /// The row the setup sheet prints, in the operator's own words.
    pub(crate) words: String,
    /// The features it is proposed for, each with what the mounted rack costs on it today.
    pub(crate) parts: Vec<Part>,
    /// The cutter as the job holds it once accepted, resolved through `cam.job.create`'s own path.
    pub(crate) tool: solidcraft_doc::cam::CamTool,
    /// The same cutter, resolved against the machine: what the trial planning pass measures with.
    pub(crate) job_tool: JobTool,
}

impl Loading {
    fn view(&self) -> CamPlanLoadingView {
        CamPlanLoadingView {
            slot: self.slot,
            library_id: self.library_id.clone(),
            name: self.name.clone(),
            diameter: self.diameter,
            kind: self.kind.clone(),
            cuts: self.cuts.clone(),
            why: self.why.clone(),
            saves_seconds: self.saves_seconds,
            clock: if self.saves_seconds > 0.5 {
                format!("saves {}", cam_core::estimate::format_clock(self.saves_seconds))
            } else {
                "turns a feature the rack cannot cut into one it can".to_string()
            },
            words: self.words.clone(),
        }
    }

    /// The sheet's row: the same words, with the operations it runs.
    pub(crate) fn sheet_view(&self) -> crate::schema::cam::CamSheetLoadingView {
        crate::schema::cam::CamSheetLoadingView {
            slot: self.slot,
            library_id: self.library_id.clone(),
            name: self.name.clone(),
            diameter: self.diameter,
            kind: self.kind.clone(),
            cuts: self.cuts.clone(),
            why: self.words.clone(),
        }
    }
}

/// One feature a loading proposal answers: what it is, and what the mounted rack costs on it.
#[derive(Clone, Debug)]
pub(crate) struct Part {
    /// What it is, in the operator's words: `the Ø26.6 opening`.
    pub(crate) feature: String,
    /// The face loop it is, counting from 1: how the second pass's operation is found again.
    pub(crate) loop_ordinal: u64,
    /// What the mounted rack costs on it today, seconds, and the cutter that cost it. `None` when
    /// the rack cannot cut the feature at all.
    pub(crate) baseline: Option<f64>,
    pub(crate) baseline_diameter: Option<f64>,
    /// What the proposed cutter costs, seconds. Filled by the second pass.
    pub(crate) seconds: f64,
    /// Centre of a `Target::Through` opening when this want is a through-opening not matched by a
    /// face loop ordinal.
    pub(crate) through_centre: Option<P2>,
}

/// A feature the mounted rack cannot cut, or cuts far slower than a library cutter would.
///
/// Recorded by the first planning pass and answered by [`choose_loads`]. It is deliberately not a
/// second operation: it is the *same* feature without a tool, so the second pass re-plans it
/// through the same planner rather than a cheaper imitation of it.
#[derive(Clone, Debug)]
struct Want {
    /// The operation that would cut it, with no tool named.
    spec: CamOperation,
    /// What it is, in the operator's words.
    feature: String,
    /// `drill` or `pocket`.
    kind: &'static str,
    /// The finished diameter a drill must match, mm; `0` for a pocket.
    hole: f64,
    /// How much room the feature gives a cutter, mm: a mill wider than about twice this cannot go
    /// in. For a round opening it is the radius; for a loop, its furthest point from the centroid.
    radius: f64,
    /// What the mounted rack costs on it today, seconds. `None` when nothing mounted cuts it.
    baseline: Option<f64>,
    /// The cutter that baseline was measured on.
    baseline_diameter: Option<f64>,
    /// The face loop the feature is, counting from 1 (`0` for a `Target::Through` matched by centre).
    loop_ordinal: u64,
    /// Centre of a `Target::Through` opening, used by `keep_mounted` and `settle`.
    through_centre: Option<P2>,
}

/// Stock has to be gone across the entire bore. The tolerance used to
/// identify coplanar faces would hide a final shallow cut.
fn bore_disc_cleared(stock: &StockModel, hole: &Hole, depth: f64) -> bool {
    stock.highest_surface_along(&[hole.centre], (hole.diameter * 0.5).max(0.05))
        <= -depth + crate::cmd::cam_stock::GONE_MM
}

/// One planning pass over one rack: the operations it yields, and what a library cutter could
/// still do for the features it could not cut.
#[derive(Clone)]
struct Attempt {
    ops: Vec<PlanOp>,
    skipped: Vec<PlanSkip>,
    /// Every level of the part the pass detected, and what became of it — one row per level,
    /// whichever way it ended. See [`PlanLevel`].
    levels: Vec<PlanLevel>,
    wants: Vec<Want>,
    warnings: Vec<String>,
    /// The stock the pass was measured against: its size, and the sentence that says which block
    /// it is (see [`StockModel::words`]).
    stock_size: [f64; 3],
    stock_from: String,
    /// **The block this setup received**, before its own accepted rows were replayed into it. The
    /// waste audit starts from exactly this, so "already removed" can be split between the setup
    /// before this one and a row of this setup.
    base_stock: StockModel,
    /// R26-P1-02: The setup-local stock AFTER `replay_held_rows` (all active committed ops on this
    /// setup replayed), carried into `stamped()` so live-stock face coverage survives stamping!
    held_stock: StockModel,
}

/// One pocket of the rack the plan was worked out against.
#[derive(Clone, Debug)]
pub struct RackTool {
    pub slot: i64,
    pub name: String,
    pub shape: String,
    pub diameter: f64,
    pub library: Option<String>,
    pub cuts: bool,
}

/// A proposal: the plan for one job as it stood when it was made.
#[derive(Clone, Debug)]
pub struct Plan {
    pub access: crate::schema::cam_plan::AccessReport,
    coordinated: Option<Box<CamJob>>,
    /// The plan's own fingerprint (the parameters it was asked for, and the job it was worked out
    /// against). A panel polls `cam.plan` every frame; a plan whose fingerprint still matches is
    /// the answer, not a reason to plan again.
    pub key: String,
    /// The job's own fingerprint: what makes a plan stale when the job changes under it.
    pub job: String,
    pub body: String,
    /// Which setup of the job the proposal is for: 0 is side A, 1 the blank turned over.
    pub setup: usize,
    pub face: usize,
    pub face_z: f64,
    pub face_area: f64,
    pub material: String,
    pub machine: String,
    /// **The stock this proposal was measured against**, `[x, y, z]` mm: the job's blank for a
    /// first setup, and for a later one the block the setup before it leaves, turned over.
    pub stock_size: [f64; 3],
    /// Which stock that is, in words — the blank, or "setup a's cut stock, 160.00 × 160.00 ×
    /// 26.00 mm, turned over front-to-back …". The operator checks the plate in his hand against
    /// this sentence, and the sheet prints the same one.
    pub stock_from: String,
    /// The model X and Y the job's frame is centred on, mm: what turns a job-frame point back into
    /// the part's own coordinates, which is where an operator can find the feature. The reasons
    /// quote the part's numbers, because a hole is checked against the drawing, not the program.
    pub frame_centre: [f64; 2],
    pub created_job: bool,
    pub ops: Vec<PlanOp>,
    pub skipped: Vec<PlanSkip>,
    /// **Every level of the part the plan detected, and what it did with it** — `planned`,
    /// `present`, `covered`, `declined` or `empty`, one row each. The refusal half is also in
    /// `skipped`, which is what the sheet prints; this list is what makes the enumeration itself
    /// answerable ("were all the levels accounted for?"), including the ones no operation names.
    pub levels: Vec<PlanLevel>,
    pub warnings: Vec<String>,
    pub rack: Vec<RackTool>,
    /// The cutters this plan proposes loading, in slot order, each with what it buys.
    pub loading: Vec<Loading>,
    /// Whether the plan was allowed to add cutters to the rack at all.
    pub auto_load: bool,
    /// The run order: the rows as the features were found, the order they will run in, and the
    /// tool changes each way. See [`CamPlanOrderView`].
    pub order: CamPlanOrderView,
    /// Whether this proposal was asked to run one block per cutter (the default) or in the order
    /// the features were found. A re-tool replans the order on this, so the count it reports is the
    /// count the new cutter costs.
    pub order_by_cutter: bool,
    /// **What held the part after every row** — the holding pass, in the run order it will cut in.
    /// **What held the part after every row**, and whether that was enough.
    pub hold: crate::schema::cam_plan::CamPlanHoldView,
    /// **How much of the program's cutting runs over material an earlier operation already took
    /// off**, row by row, split into allowance engagement and true void. Measured from the motion
    /// the program will post, not from the targets that proposed it.
    pub waste: crate::schema::cam_plan::CamPlanWasteView,
    /// Base stock entering this setup, retained so `cam.plan.set` and `cam.plan.accept`
    /// recompute `waste` transactionally instead of serving stale cached air metrics (R22-P1-03).
    pub(crate) base_stock: StockModel,
    // Shared by plan snapshots. Only a successful, still-held prefix can be resumed.
    prefix: Option<Arc<StagedPrefix>>,
}

/// A floor read under a feature, and whether it is the end of the part or a surface to leave.
#[derive(Clone, Copy, Debug)]
struct Floor {
    /// How far below the top of the stock the cut has to reach, mm.
    depth: f64,
    /// Whether the feature opens out of the part (a through hole or a slot) rather than stopping at
    /// a floor of its own.
    through: bool,
}

/// One operation planned, as the numbers a proposal reports.
struct Measured {
    winner: Option<Arc<PocketPlan>>,
    partial_deburr: Vec<String>,
    seconds: f64,
    /// Depth passes the path makes: the Z levels it cuts at. **A level count, never a ring or
    /// ramp-step count** — `wider_mill_advice` scales a path by it, and a 3 mm level entered by
    /// ten 0.3 mm helix steps is still one level (t_6b1c8c5a).
    levels: u64,
    holes: Vec<String>,
    area: f64,
    /// **The region the row really clears**, as the planner resolved it — for a level clear, the
    /// face with the ground that stands above its floor cut out.
    ///
    /// A proposal's second row over the same level is decided from this: the leftover is read off
    /// the area the first row's own plan will cut, so the two rows cannot disagree about what the
    /// rough left.
    region: Region,
    /// **What this row's own path leaves standing inside [`Measured::region`]**, measured at the
    /// cutter's radius with `cam_coverage` — the height in millimetres, not only the area. `None`
    /// for an operation whose geometry this build cannot measure.
    coverage: Option<crate::cmd::cam_coverage::Audit>,
    /// The cut numbers the toolpath was actually built with — not the cutter's stored defaults.
    ///
    /// These are what a row must show, because they are what the program will do. Re-tooling a face
    /// pass from Ø6 to Ø3.175 and leaving "2.0 mm stepover" on the row would be a lie the operator
    /// has no way to see: the 3.175 cutter takes a much narrower step, and the time it costs follows
    /// from that, not from the number on the row.
    settings: Settings,
    /// The motion the plan built for this row, in the stock frame (empty for a priced row's
    /// absence, which never reaches here — priced rows are never measured).
    motion: Vec<cam_core::model::Segment>,
}

fn parse<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value) -> Result<T> {
    serde_json::from_value(p.clone()).map_err(|e| EngineError::BadParams { cmd: cmd.to_string(), msg: e.to_string() })
}

fn to_value<T: serde::Serialize>(v: T) -> Result<Value> {
    serde_json::to_value(v).map_err(|e| EngineError::Other(format!("could not describe the CAM plan: {e}")))
}

fn bad(cmd: &'static str, msg: impl Into<String>) -> EngineError {
    crate::params::bad(cmd, msg)
}

/// `cam.plan`: the proposal for the part as it stands, or the one already worked out for it.
fn plan_state(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.plan";
    let q: CamPlanParams = parse(CMD, p)?;
    if !matches!(q.strategy.as_deref(), None | Some("auto" | "offset" | "raster" | "adaptive")) {
        return Err(bad(CMD, "strategy must be auto, offset, raster or adaptive"));
    }
    crate::cmd::cam::entry_word(CMD, q.entry.as_deref())?;
    if q.ramp_angle.is_some_and(|v| !v.is_finite() || v <= 0. || v >= 90.) {
        return Err(bad(CMD, "ramp_angle must be between zero and 90 degrees"));
    }
    ensure_cam(s)?;
    // **A body whose own tessellation is broken is not planned on**, and refusing before the cache
    // is consulted means a proposal computed yesterday is never served under today's verdict: every
    // level, floor and depth a plan reads comes off this triangulation. `cam.job.create` refuses
    // the same body in the same words, so whichever command a worker reaches for first tells it to
    // re-export rather than to find out in `cam.verify`.
    if q.allow_degenerate != Some(true)
        && let Some(job) = s.cam.clone()
    {
        let body = body_for_setup(s, &job, q.setup.unwrap_or(0), CMD)?;
        refuse_degenerate_body(&body, CMD)?;
    }
    let key = plan_key(&q);
    // A cached proposal answers only when it was made for this request **and** this job: an accept
    // moves the job under it (and refreshes its fingerprint), a re-created job moves it back.
    let fresh = s.cam_plan.as_ref().is_some_and(|plan| plan.key == key && plan.job == job_fingerprint(s));
    if let Some(plan) = s.cam_plan.as_ref().filter(|_| fresh) {
        let view = plan.view();
        return to_value(view);
    }
    let plan = match q.scope.as_deref().unwrap_or("setup") {
        "part" => coordinated(s, &q, CMD)?,
        "setup" if q.flip.is_none() => build(s, &q, CMD)?,
        _ => return Err(bad(CMD, "scope must be setup or part; flip options require scope part")),
    };
    let view = plan.view();
    s.cam_plan = Some(plan);
    to_value(view)
}

/// The fingerprint of a request: the parameters that change the answer.
///
/// The job is **not** part of it. `cam.plan.accept` refreshes a cached proposal's [`Plan::job`] so
/// the rows the operator did not take stay takeable, and a key that also carried the job would then
/// disagree with it — the plan would be served as "this request" while describing a different job,
/// which is how a `cam.plan.set` refused a plan it had just been handed. The job is checked where it
/// belongs: [`plan_state`] serves the cache only when both match.
fn plan_key(q: &CamPlanParams) -> String {
    serde_json::to_string(q).unwrap_or_default()
}

/// The job's own fingerprint: what makes a cached plan stale.
pub(crate) fn job_fingerprint(s: &Session) -> String {
    s.cam.as_ref().map(|j| {
        let base = serde_json::to_string(&(&j.setup, j.machine.spindle.holder_compliance_um_per_n)).unwrap_or_default();
        if !j.is_rotary() { return base; }
        use std::hash::{Hash, Hasher};
        let mut hash = std::collections::hash_map::DefaultHasher::new();
        for op in &j.operations {
            op.id.hash(&mut hash);
            for segment in &op.segments {
                format!("{segment:?}").hash(&mut hash);
            }
        }
        format!("{base}:{}:{}:{}", s.revision, s.doc_writes, hash.finish())
    }).unwrap_or_default()
}

/// **Why this row cannot carry an allowance**, in the operator's own terms.
///
/// The refusal is right: `stock_to_leave` is material a roughing pass leaves standing on a **wall**
/// for the pass behind it to take off, and a row that clears a whole level — or follows the part's
/// outline round the profile in one continuous ramp — has no such wall to stand it on. What the
/// sentence used to say was "`plan-1-pocket` is a `pocket` pass and cuts no wall, so it has no
/// allowance to leave: `stock_to_leave` is for pocket, adaptive and contour", which names the row's
/// own op as unwelcome beside itself. This says what the row really does, and the command that does
/// let the operator leave stock on that wall.
fn no_standing_wall(id: &str, op: &str, target: &Target) -> String {
    match target {
        Target::Face { .. } => format!(
            "`{id}` is a `face` pass: it skims the blank's top and leaves nothing standing beside it, so there is no wall \
             for an allowance to stand on"
        ),
        // **The commonest one, and the one the old sentence got wrong.** A level clear takes a whole
        // level of the part down to its floor in one pass, with rings that go round the level's own
        // boundary — the wall beside it stands *above* the floor it cuts, so the row is not shaping
        // it at all.
        Target::Level { face, depth, .. } => format!(
            "`{id}` clears a level of the part: it takes face {face}'s ground down to its floor ({depth:.2} mm below the \
             top of the blank) in one pass, so it shapes no standing wall and has no allowance to leave on one. The wall \
             beside that level is cut by the row that clears it, at its own floor"
        ),
        // **The release cut.** One continuous ramp down the whole profile: the profile is what the
        // part *is*, so an allowance here is a part left over size, not a wall finished later.
        Target::Outline { loop_ordinal, depth, .. } => format!(
            "`{id}` releases the part: it follows {} round the whole profile in one continuous ramp to {depth:.2} mm below \
             the top of the blank, so there is no standing wall beside it for an allowance to stand on — stock left here \
             is a part left over size. To rough that ring and finish it, cut it with a `contour` of your own and leave the \
             allowance on the rough: `cam.toolpath.add {{op: \"contour\", region: {{\"kind\": \"silhouette\"}}, cut: \
             {{\"stock_to_leave\": <mm>}}, …}}`, then a second one at `0`",
            if *loop_ordinal == 0 {
                "the part's own silhouette".to_string()
            } else {
                format!("loop {loop_ordinal}")
            }
        ),
        Target::Drill { .. } | Target::Bore { .. } => format!(
            "`{id}` is a `{op}` pass: it plunges holes, and a hole has no wall standing beside it for an allowance to stand on"
        ),
        Target::Through { diameter, .. } => format!(
            "`{id}` cuts a Ø{diameter:.2} column of stock through the part, which no wall surrounds, so it has no allowance \
             to leave"
        ),
        Target::Pocket { .. } | Target::Finish { .. } => format!(
            "`{id}` is a `{op}` pass that traces a feature this plan could not measure as a wall: give it a region of its \
             own (`cam.toolpath.add {{op: \"pocket\", region: …}}`) and the allowance stands on that"
        ),
        Target::Engrave { .. } => format!(
            "`{id}` is an `engrave` pass: the cone follows a groove's own line and the groove's walls are its own slope, so \
             there is no standing wall beside it for an allowance to stand on — an `engrave` takes `width`, and the depth follows"
        ),
        Target::Surface => format!("`{id}` follows the remaining sloped stock without a planar wall allowance"),
        Target::Deburr { .. } => format!(
            "`{id}` is a `deburr` pass: the chamfer cutter breaks the cut edges to a target bevel `width` and leaves no wall allowance"
        ),
    }
}

/// `cam.plan.set`: one operation of the proposal, re-tooled, with the rest of it left alone.
fn plan_set(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.plan.set";
    let q: CamPlanSetParams = parse(CMD, p)?;
    if s.cam_plan.as_ref().is_some_and(|p| p.coordinated.is_some()) {
        return Err(bad(CMD, "replan both sides after changing tools, or edit one setup at a time"));
    }
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(CMD, "there is no CAM job: run `cam.plan` first, or `cam.job.create` and then `cam.plan`"));
    };
    let Some(plan) = s.cam_plan.as_ref() else {
        return Err(bad(
            CMD,
            "there is no plan to re-tool: run `cam.plan` first — the operation ids it answers with are the ones this command names",
        ));
    };
    if plan.job != job_fingerprint(s) {
        return Err(bad(CMD, "the job has changed since the plan was made: run `cam.plan` again"));
    }
    // A row of a later setup is re-planned against the part **as that setup leaves it**: the same
    // view of the job the plan was worked out through, so a retool changes the cutter and nothing
    // else. Re-planning it on the body the world holds would measure a side-B pocket against the
    // face that is now underneath, and the row would name the right tool at the wrong depth.
    let site = u8::try_from(plan.setup).unwrap_or(0);
    let (view, setup_body) = plan_view_of(s, job, site, Some(plan.face as u64), CMD)?;
    let job = &view;
    let Some(position) = plan.ops.iter().position(|o| o.spec.id == q.id) else {
        let ids: Vec<&str> = plan.ops.iter().map(|o| o.spec.id.as_str()).collect();
        return Err(bad(
            CMD,
            format!(
                "no operation of this plan is `{}`: it proposes {}",
                q.id,
                if ids.is_empty() { "nothing".to_string() } else { ids.join(", ") }
            ),
        ));
    };
    // A retool has to name a cutter: the plan's own row may be a proposal without one (a feature
    // the rack cannot reach yet), and "put it on nothing" is not a swap. An allowance alone is a
    // change in its own right, so the two are checked together rather than one standing in for the
    // other.
    if q.tool.is_none() && q.allowance.is_none() {
        return Err(bad(
            CMD,
            format!(
                "`{}` was named with nothing to change: give it a `tool` to re-tool it, an `allowance` to change the material it leaves standing for a finishing pass, or both",
                q.id
            ),
        ));
    }
    let Some(current) = plan.ops.get(position) else {
        return Err(bad(CMD, "the plan changed while it was being read"));
    };
    // R13-P0-02: Never mutate an already accepted/present row in the cached proposal without
    // changing the live job — committed operations must be edited via `cam.toolpath.set`!
    if current.state != "proposed" {
        return Err(bad(
            CMD,
            format!(
                "`{}` is already `{}` in the job, not a proposed row: edit committed operations with `cam.toolpath.set` and re-run `cam.plan`",
                q.id, current.state
            ),
        ));
    }
    let current_spec = current.spec.clone();
    // **The stock the rows ahead of this one leave.** A re-tooled row is measured against the same
    // material the plan measured it against — the surface a previous pass left, and the room its
    // shank has beside the wall — so a cutter that reaches this floor from that surface is not
    // refused for a depth the program never cuts. Rows after it are not applied: measuring this row
    // against material a later row removes would be the permissive direction.
    let mut stock = plan_start_stock(s, job, current_spec.setup, CMD)?;
    let mut set_replay_notes: Vec<String> = Vec::new();
    replay_held_rows(s, job, current_spec.setup, &mut stock, &mut set_replay_notes, CMD);
    let held_stock = (job.is_rotary() || cam_verify::rubs_when_thin(&job.material)).then(|| stock.clone());
    for row in plan.ops.iter().take(position) {
        if row.state == "proposed" {
            take_target(&mut stock, job, setup_body.as_ref(), &row.target, &row.motion, row.tool_diameter, row.spec.tool);
        }
    }
    let current_stage = current.stage;
    let current_finishes = current.finishes.clone();
    let tool_source0 = current.tool_source;
    let own = current_spec.tool.unwrap_or_default();
    // The pocket this row cuts, when it cuts one: a finishing pass is planned from its geometry.
    let (loops, depth, through) = match &current.target {
        Target::Pocket { loops, depth, through, .. } | Target::Finish { loops, depth, through, .. } => (loops.clone(), *depth, *through),
        _ => (Vec::new(), 0.0, false),
    };
    // **The allowance is the roughing pass's number.** It is refused on the pass that takes it off,
    // and on a pass that cuts no wall at all, rather than quietly stored where nothing reads it.
    if let Some(mm) = q.allowance {
        if !mm.is_finite() || mm < 0.0 {
            return Err(bad(CMD, "`allowance` is material left standing on the wall in mm, so it cannot be negative"));
        }
        if current_stage == "finish" {
            return Err(bad(
                CMD,
                format!(
                    "`{}` is the finishing pass: it takes an allowance off, so it leaves none. Set the allowance on the roughing pass it finishes{}",
                    q.id,
                    current_finishes.as_ref().map_or_else(String::new, |r| format!(" (`{r}`)"))
                ),
            ));
        }
        if loops.is_empty() {
            return Err(bad(CMD, no_standing_wall(&q.id, current_spec.op.trim(), &current.target)));
        }
    }
    let mut spec = current_spec.clone();
    if q.tool.is_some() {
        spec.thermal_cut = None;
    }
    let mut tool_source = tool_source0;
    let recheck_power = q.tool.is_some()
        && current_stage != "finish"
        && matches!(spec.op.as_str(), "face" | "pocket")
        && plastic_steps(&job.material).is_some();
    if let Some(tool_slot) = q.tool {
        if !job.tools.iter().any(|t| t.number == tool_slot) {
            let slots: Vec<String> = job.tools.iter().map(|t| format!("T{} ({})", t.number, t.name)).collect();
            return Err(bad(
                CMD,
                format!(
                    "T{} is not in this job's rack: it holds {}. A plan retools onto a pocket the operator has loaded; to add a cutter, change the rack with `cam.tools.set`",
                    tool_slot,
                    slots.join(", ")
                ),
            ));
        }
        // **Never finish with the roughing tool.** A finishing pass retooled onto the cutter that
        // roughed the wall would be the one pass this card exists to stop.
        if current_stage == "finish"
            && let Some(rough) = current_finishes.as_ref().and_then(|r| plan.ops.iter().find(|o| &o.spec.id == r))
            && rough.spec.tool == Some(tool_slot)
        {
            return Err(bad(
                CMD,
                format!(
                    "T{tool_slot} is `{}`'s roughing cutter, and a finishing pass never runs on the rougher: name another pocket, or set the allowance on `{}` and let the plan choose the finisher",
                    rough.spec.id, rough.spec.id
                ),
            ));
        }
        if recheck_power && let Some(tool) = job.tool_for(Some(tool_slot)) {
            // A derived power limit belongs to the old cutter. Keep operator pins.
            let pinned = |field: &str| spec.cut_typed.iter().any(|k| k == field);
            if spec.power_feed.take().is_some_and(|feed| spec.cut.feed == Some(feed)) && !pinned("feed") {
                spec.cut.feed = None;
            }
            let facing = matches!(current.target, Target::Face { .. });
            let defaults = plastic_roughing_defaults(job, tool, facing);
            if !pinned("stepdown") {
                spec.cut.stepdown = defaults.stepdown;
            }
            let open = matches!(&current.target, Target::Level { planned, depth, .. }
                if open_ground(planned, part_under(s, job, spec.setup, None, CMD).as_ref(), -*depth));
            if (facing || open) && !pinned("stepover") {
                spec.cut.stepover = defaults.stepover;
            }
        }
        spec.tool = Some(tool_slot);
        tool_source = "operator";
    }
    let mut stage = current_stage;
    let mut leave = current.leave;
    if let Some(mm) = q.allowance {
        spec.cut.stock_to_leave = Some(mm);
        leave = mm;
        stage = if mm > 1e-9 { "rough" } else { "single" };
    }
    // --- everything downstream of this row, decided as ONE mutually exclusive action ---------
    //
    // R12-P0-01 & R12-P1-01: Never schedule conflicting finish mutations or mutate `s.cam_plan`
    // before all downstream measurements succeed! Resolve zero allowance FIRST, then compute a
    // single mutually exclusive `FinishAction`, stage everything on a cloned plan, apply finish
    // mutations by validated operation ID, and publish `s.cam_plan` ONLY on full success.
    enum FinishAction {
        Keep,
        Remove(String),
        Replace { id: String, row: PlanOp },
        Insert(PlanOp),
        Remeasure(String),
    }
    let behind_info: Option<(String, Option<i64>, &'static str)> = plan
        .ops
        .iter()
        .find(|o| o.finishes.as_deref() == Some(q.id.as_str()))
        .map(|o| (o.spec.id.clone(), o.spec.tool, o.state));
    if let Some((ref bid, _, bstate)) = behind_info
        && bstate != "proposed"
    {
        return Err(bad(
            CMD,
            format!(
                "`{}`'s finishing pass `{bid}` is already `{bstate}` in the job: edit committed operations with `cam.toolpath.set` instead of `cam.plan.set`",
                q.id
            ),
        ));
    }
    let mut over_warning: Option<String> = None;
    // The loop's own half-width, which is the room a finishing cutter has to fit in.
    let inner = {
        let idx = loops.first().copied().unwrap_or(1).saturating_sub(1);
        let idx = usize::try_from(idx).unwrap_or(0);
        job.loops.loop_at(idx).and_then(|pts| job.loops.centroid(idx).map(|c| inner_radius(pts, c))).unwrap_or(0.0)
    };
    let finish_action = if q.allowance.is_some() && leave <= 1e-9 {
        // `0` takes the wall to size: drop any existing finishing pass unconditionally (even if
        // `tool` was also supplied in the same request!).
        match behind_info {
            Some((bid, _, _)) => FinishAction::Remove(bid),
            None => FinishAction::Keep,
        }
    } else if let Some((bid, behind_tool, _)) = behind_info {
        if let Some(tool_slot) = q.tool
            && behind_tool == Some(tool_slot)
        {
            // The finishing pass now names the rougher's cutter. Replan it on another pocket, or —
            // when the rack holds nothing else — refuse if positive allowance was explicitly
            // requested (R13-P1-06), else cut the wall in one pass at 0 allowance.
            let Some(rough) = job.tool_for(spec.tool).cloned() else {
                return Err(bad(CMD, "the row's cutter is not in the job's rack"));
            };
            match plan_finish(job, &spec, loops.first().copied().unwrap_or(1), depth, through, inner, &rough, leave.max(0.0), true, Some(&stock), CMD, &q.id) {
                Ok(row) => FinishAction::Replace { id: bid, row },
                Err(why) => {
                    if q.allowance.is_some() && leave > 1e-9 {
                        return Err(bad(
                            CMD,
                            format!(
                                "an allowance of {leave:.2} mm on `{}` needs a finishing pass on another cutter besides T{tool_slot}, and nothing else in the rack can cut that wall: {why}",
                                q.id
                            ),
                        ));
                    }
                    spec.cut.stock_to_leave = Some(0.0);
                    leave = 0.0;
                    stage = "single";
                    over_warning = Some(format!(
                        "`{}` now runs on T{tool_slot} and nothing else in the rack can finish the wall it roughed, so the plan cuts it in one pass instead: {why}",
                        q.id
                    ));
                    FinishAction::Remove(bid)
                }
            }
        } else if q.allowance.is_some() || q.tool.is_some() {
            FinishAction::Remeasure(bid)
        } else {
            FinishAction::Keep
        }
    } else if q.allowance.is_some() && leave > 1e-9 {
        // An allowance with no pass behind it is a part over size: one is planned, on another
        // cutter, inheriting the rougher's setup/face/region, and refused by name when the rack
        // holds none.
        let Some(rough) = job.tool_for(spec.tool).cloned() else {
            return Err(bad(CMD, "the row's cutter is not in the job's rack"));
        };
        let row = plan_finish(job, &spec, loops.first().copied().unwrap_or(1), depth, through, inner, &rough, leave, true, Some(&stock), CMD, &q.id)
            .map_err(|why| {
                bad(
                    CMD,
                    format!(
                        "an allowance of {leave:.2} mm on `{}` needs a finishing pass to take it off, and nothing else in the rack can cut that wall: {why}",
                        q.id
                    ),
                )
            })?;
        FinishAction::Insert(row)
    } else {
        FinishAction::Keep
    };
    // --- the row itself ----------------------------------------------------------------------
    plan_stage(s, CMD, &format!("re-measuring `{}` on its new cutter", q.id), 0)?;
    let stepped_rest = if !spec.member_faces.is_empty() && spec.op == "rest" {
        if !plan.ops.iter().take(position).any(|o| o.state == "proposed" && crate::cmd::cam_rest::is_level_reference(&spec, &o.spec)) {
            crate::cmd::cam_rest::check_level_reference(job, &spec).map_err(|why| bad(CMD, why))?;
        }
        let (face, clear) = crate::cmd::cam::plan::resolve_floor_members(&mut None, s, job, &spec, CMD)?;
        Some((face, clear, part_under(s, job, spec.setup, spec.cell, CMD)))
    } else {
        None
    };
    let remeasure = |probe: &CamOperation| match &stepped_rest {
        Some((face, clear, part)) => measure_level(job, probe, &stock, face, &clear.region, part.as_ref(), CMD),
        None => measure_on(s, job, probe, Some(&stock), probe.setup, CMD),
    };
    let mut m = match remeasure(&spec) {
        Ok(m) => m,
        Err(e) => {
            // Refused by name, with the widest cutter in the rack that does fit: a swap that cannot
            // cut is a question, and the answer has to name the cutter that can.
            let mut fits: Vec<(f64, i64)> = Vec::new();
            for other in &job.tools {
                if Some(other.number) == q.tool {
                    continue;
                }
                let mut probe = current_spec.clone();
                probe.tool = Some(other.number);
                if remeasure(&probe).is_ok() {
                    fits.push((other.tool.diameter, other.number));
                }
            }
            fits.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
            let advice = match fits.first() {
                Some((d, slot)) => format!("the widest cutter in the rack that does cut it is T{slot} ({})", dia_text(*d)),
                None => "no other cutter in the rack cuts it either".to_string(),
            };
            return Err(bad(CMD, format!("T{} will not cut `{}`: {e}. {advice}; the plan's own choice is T{own}", spec.tool.unwrap_or_default(), current_spec.id)));
        }
    };
    // R12-P1-01: Stage every edit on a cloned plan so `s.cam_plan` stays completely untouched on
    // any downstream re-measurement or validation error!
    let Some(mut staged_plan) = s.cam_plan.clone() else {
        return Err(bad(CMD, "the plan went away while it was being re-tooled"));
    };
    let slot = spec.tool.unwrap_or_default();
    let (name, diameter) = job.tool_for(Some(slot)).map_or_else(|| (String::new(), 0.0), |t| (t.name.clone(), t.tool.diameter));
    let numbers = m.settings;
    let Some(rough_pos) = staged_plan.ops.iter().position(|o| o.spec.id == q.id) else {
        return Err(bad(CMD, "the plan changed while it was being re-tooled"));
    };
    if let Some(op) = staged_plan.ops.get_mut(rough_pos) {
        op.est_seconds = m.seconds;
        op.passes = m.levels;
        op.tool_source = tool_source;
        op.tool_name = name;
        op.tool_diameter = diameter;
        op.rpm = numbers.rpm.unwrap_or(0.0);
        op.feed = numbers.feed;
        op.plunge = numbers.plunge;
        op.stepdown = numbers.stepdown;
        op.stepover = numbers.stepover;
        op.spec = spec;
        if recheck_power {
            // Replace only this row's old power note, including for setup-prefixed IDs.
            staged_plan.warnings.retain(|warning| {
                if warning.contains(" was cut back from a ")
                    && let Some(prefix) = op.advisory.as_deref().and_then(|a| a.strip_suffix(warning.as_str()))
                {
                    op.advisory = Some(prefix.trim_end().to_owned()).filter(|s| !s.is_empty());
                    return false;
                }
                true
            });
            hold_power(job, std::slice::from_mut(op), &mut staged_plan.warnings);
            if op.stepdown != numbers.stepdown || op.feed != numbers.feed || op.spec.thermal_cut.is_some() {
                // The finish, hold and waste passes must see the limited motion.
                m = remeasure(&op.spec)?;
                op.est_seconds = m.seconds;
                op.passes = m.levels;
            }
        }
        op.holes = m.holes;
        op.area = m.area;
        op.alternatives = alternatives(job, &op.spec, Some(&stock));
        op.stage = stage;
        op.leave = leave;
        if let Target::Level { planned, estimate, .. } = &mut op.target {
            *estimate = None;
            op.surface = stock.highest_surface_in(&m.region);
            *planned = m.region;
        }
        op.winner = m.winner.clone();
        op.motion = m.motion;
        op.coverage = m.coverage;
    }
    let mut stock_for_finish = stock.clone();
    if let Some(updated_rough) = staged_plan.ops.get(rough_pos) {
        take_target(
            &mut stock_for_finish,
            job,
            setup_body.as_ref(),
            &updated_rough.target,
            &updated_rough.motion,
            updated_rough.tool_diameter,
            updated_rough.spec.tool,
        );
    }
    // Apply the single mutually exclusive finish action by validated operation ID.
    let remeasure_id: Option<String> = match finish_action {
        FinishAction::Keep => None,
        FinishAction::Remove(removed) => {
            if let Some(at) = staged_plan.ops.iter().position(|o| o.spec.id == removed) {
                staged_plan.ops.remove(at);
                staged_plan.warnings.push(format!(
                    "`{removed}` is gone: `{}` now takes the wall to size, so the finishing pass behind it had nothing left to cut",
                    q.id
                ));
            }
            None
        }
        FinishAction::Replace { id, mut row } => {
            // R25-P1-01: Reserve all committed/declined job IDs and other staged plan IDs before
            // assigning the replaced finisher's ID (preserving its prior allocated ID when safe!).
            let mut reserved = reserved_job_ids(job);
            for other in &staged_plan.ops {
                if other.spec.id != id {
                    reserved.insert(other.spec.id.clone());
                }
            }
            let preferred = if !id.is_empty() && !reserved.contains(&id) {
                id.clone()
            } else {
                allocate_unique_id(&row.spec.id, &mut reserved)
            };
            row.spec.id = preferred.clone();
            let new_id = row.spec.id.clone();
            if let Some(at) = staged_plan.ops.iter().position(|o| o.spec.id == id) {
                staged_plan.ops[at] = row;
            } else {
                staged_plan.ops.insert(rough_pos + 1, row);
            }
            Some(new_id)
        }
        FinishAction::Insert(mut row) => {
            // R25-P1-01: Allocate a non-colliding ID against committed, declined, and existing plan IDs!
            let mut reserved = reserved_job_ids(job);
            for other in &staged_plan.ops {
                reserved.insert(other.spec.id.clone());
            }
            let new_id = allocate_unique_id(&row.spec.id, &mut reserved);
            row.spec.id = new_id.clone();
            staged_plan.ops.insert(rough_pos + 1, row);
            Some(new_id)
        }
        FinishAction::Remeasure(id) => Some(id),
    };
    if let Some(warning) = over_warning {
        staged_plan.warnings.push(warning);
    }
    if let Some(fid) = remeasure_id
        && let Some(at) = staged_plan.ops.iter().position(|o| o.spec.id == fid)
        && let Some(fspec) = staged_plan.ops.get(at).map(|o| o.spec.clone())
    {
        let fm = measure_on(s, job, &fspec, Some(&stock_for_finish), fspec.setup, CMD).map_err(|e| {
            bad(
                CMD,
                format!("re-measuring downstream finishing pass `{}` failed after editing `{}`: {e}", fspec.id, q.id),
            )
        })?;
        if let Some(op) = staged_plan.ops.get_mut(at) {
            op.est_seconds = fm.seconds;
            op.passes = fm.levels;
            op.area = fm.area;
            op.winner = fm.winner.clone();
            op.motion = fm.motion;
            op.coverage = fm.coverage;
            if let Target::Finish { leave: told, .. } = &mut op.target {
                *told = leave;
            }
        }
    }
    // **A row that changed cutter changes what the program costs** — and may change whether the
    // grouped order is still safe, because the pass holds every row to the material it was planned
    // to meet. So the order is proved again on the new cutter rather than reported from the old
    // one: a count that said "2 tool changes" after a re-tool that made it 3 would be a claim
    // nobody could check.
    if staged_plan.order_by_cutter && !staged_plan.order.pinned {
        let order = plan_order(job, setup_body.as_ref(), &mut staged_plan.ops, false, held_stock.as_ref().unwrap_or(&stock));
        staged_plan.order = order;
    }
    if let Some(held) = held_stock.as_ref() {
        price_thermoplastics(s, job, setup_body.as_ref(), &mut staged_plan.ops, held, &mut staged_plan.warnings, CMD);
    }
    // R8-P1-01: Refresh `plan.hold` after re-tooling/re-ordering (when hold checks are enabled)
    // so `plan_accept` never reads a stale hold!
    if staged_plan.hold.status != "unchecked" {
        let site_u8 = u8::try_from(staged_plan.setup).unwrap_or(0);
        let hold_limits = crate::cmd::cam_hold::Limits {
            min_bridge_mm: staged_plan.hold.min_bridge_mm,
            min_area_mm2: staged_plan.hold.min_area_mm2,
        };
        let hold_target = part_under(s, job, site_u8, None, CMD);
        if let Some(refreshed_hold) = hold_pass(
            s, job, setup_body.as_ref(), hold_target.as_ref(), site_u8, &staged_plan.ops, hold_limits, &mut staged_plan.warnings, CMD,
        ) {
            staged_plan.hold = refreshed_hold;
        }
    }
    // R22-P1-03: Recompute `waste` transactionally after editing tools, feeds, or allowance!
    let site_u8 = u8::try_from(staged_plan.setup).unwrap_or(0);
    staged_plan.waste = waste_view(job, site_u8, &staged_plan.ops, &staged_plan.base_stock);
    staged_plan.prefix = None;
    let view = staged_plan.view();
    s.cam_plan = Some(staged_plan);
    to_value(view)
}

// Only these parts of a row affect staging. In particular a level rest can
// retire, and auto-deburr remaps its target descriptors against the live stock.
#[derive(Debug, PartialEq)]
struct StageInput {
    spec: CamOperation,
    state: &'static str,
    tool_source: &'static str,
    level: bool,
    deburr: Option<(u64, Vec<solidcraft_doc::cam::CamEdgeTarget>)>,
}

impl StageInput {
    fn of(row: &PlanOp) -> Self {
        Self {
            spec: row.spec.clone(),
            state: row.state,
            tool_source: row.tool_source,
            level: matches!(row.target, Target::Level { .. }),
            deburr: match &row.target {
                Target::Deburr { width, targets, .. } => Some((width.to_bits(), targets.clone())),
                _ => None,
            },
        }
    }
}

#[derive(Debug)]
struct StagedPrefix {
    revision: u64,
    doc_writes: u64,
    doc: Weak<solidcraft_doc::Document>,
    world: Weak<solidcraft_doc::ModelState>,
    program: Weak<()>,
    setup: solidcraft_doc::cam::CamSetup,
    request: String,
    // machine.set can change the live profile without writing a new setup.
    machine: crate::machine::MachineProfile,
    stock: [u64; 3],
    sketches: Vec<u64>,
    site: u8,
    mount: Vec<solidcraft_doc::cam::CamTool>,
    rows: Vec<StageInput>,
    // Counts input rows, including present rows and rests retired during staging.
    end: usize,
    staged: StagedRows,
}

impl StagedPrefix {
    fn matches(&self, s: &Session, job: &CamJob, plan: &Plan, wanted: &[String], mount: &[Loading]) -> bool {
        usize::from(self.site) == plan.setup
            && self.revision == s.revision
            && self.doc_writes == s.doc_writes
            && self.doc.ptr_eq(&Arc::downgrade(&s.doc))
            && s.cached_world_state().is_some_and(|world| self.world.ptr_eq(&Arc::downgrade(&world)))
            && self.program.ptr_eq(&Arc::downgrade(&job.program_revision))
            && self.setup == job.setup
            && self.request == plan.key
            && self.machine == job.machine
            && self.stock == job.stock.size.map(f64::to_bits)
            && self.sketches.iter().eq(job.sketch_regions.keys())
            && self.mount.iter().eq(mount.iter().map(|l| &l.tool))
            && plan.ops.iter().filter(|op| op.state == "proposed").map(|op| &op.spec.id).eq(wanted)
            && self.rows.len() == plan.ops.len()
            && self.rows.iter().zip(&plan.ops).all(|(saved, row)| *saved == StageInput::of(row))
    }
}

#[cfg(test)]
std::thread_local! {
    static STAGE_WORK: std::cell::Cell<(usize, usize)> = const { std::cell::Cell::new((0, 0)) };
}

#[derive(Clone, Debug)]
struct StagedRows {
    inputs: Option<StagedInputs>,
    job: CamJob,
    stock: StockModel,
    // The job already owns the motion and placement. Keep only the plan indices
    // of the specs appended to setup.operations, in append order.
    built: Vec<usize>,
    active_contours: Vec<(CamOperation, Operation)>,
    notes: Vec<String>,
    released: Option<String>,
}

/// Materialize the original single cutter before the explicit rack takes precedence.
fn setup_with_loads(job: &CamJob, loads: &[Loading]) -> solidcraft_doc::cam::CamSetup {
    let mut setup = job.setup.clone();
    if setup.tools.is_empty() {
        setup.tools.push(setup.tool.clone());
    }
    setup.tools.extend(loads.iter().map(|l| l.tool.clone()));
    setup
}

fn start_staging(
    s: &Session,
    job: &CamJob,
    site: u8,
    mount: &[Loading],
    held: Option<StockModel>,
    cmd: &'static str,
) -> Result<StagedRows> {
    #[cfg(test)]
    STAGE_WORK.with(|work| work.set((work.get().0 + 1, work.get().1)));
    // P1-F: Keep any widened rack strictly local inside `staged` until ALL acceptance checks,
    // edge remapping, release-barrier checks, and hand-loaded checks succeed — so a failed accept
    // never mutates `s.cam` or the tool rack!
    let staged = if !mount.is_empty() {
        let setup = setup_with_loads(job, mount);
        crate::cmd::cam::job::plan_setup_over(s, &setup, Some(job), 0, Some(job.machine.clone()), cmd).map_err(|e| {
            EngineError::Other(format!(
                "the cutters this plan would mount could not be added to the job, so nothing was accepted: {e}"
            ))
        })?
    } else {
        job.clone()
    };

    let blank_z = staged.stock_envelope()[2];
    let replay = held.is_none();
    let mut stock = match held {
        Some(stock) => stock,
        None => plan_start_stock(s, &staged, site, cmd)?,
    };
    let mut replay_notes: Vec<String> = Vec::new();
    let mut active_contours: Vec<(CamOperation, Operation)> = Vec::new();
    // R7-P0-01 & R7-P0-04: Check existing operations strictly up through `site` in execution order
    // (including non-contour ops that sever an earlier holding contour's last tab).
    if staged.is_rotary() {
        let (_, detached) = crate::cmd::cam::job::replay_rotary_prefix_checked(
            s,
            &staged,
            &staged.setup.operations,
            site,
            true,
            true,
            cmd,
        );
        if let Some(rel_id) = detached {
            return Err(bad(
                cmd,
                format!(
                    "cannot accept additional operations on setup {} because {rel_id}",
                    setup_label(site),
                ),
            ));
        }
    }
    if replay {
        replay_held_rows(s, &staged, site, &mut stock, &mut replay_notes, cmd);
    }
    for existing_op in &staged.operations {
        if let Some(es) = staged.setup.operations.iter().find(|o| o.id == existing_op.id && o.setup == site)
            && crate::cmd::cam::job::is_outside_contour_in_job(&staged, es, staged.placement.get(&existing_op.id))
        {
            active_contours.push((es.clone(), existing_op.clone()));
        }
    }
    if !staged.is_rotary()
        && let Some(rel) = crate::cmd::cam::job::any_active_contour_detached(&active_contours, &stock, blank_z, staged.face_z, staged.is_rotary())
    {
        return Err(bad(
            cmd,
            format!(
                "cannot accept additional operations on setup {}: `{rel}` already detached the part, so nothing may be machined after it",
                setup_label(site),
            ),
        ));
    }
    let inputs = (!staged.is_rotary() && site == 0 && staged.setup.setup_count() == 1).then(|| StagedInputs {
        world: s.cached_world_state().map(|world| Arc::downgrade(&world)).unwrap_or_default(),
        initial: Arc::new(stock.clone()),
        rows: Vec::new(),
    });
    Ok(StagedRows {
        inputs,
        job: staged,
        stock,
        built: Vec::new(),
        active_contours,
        notes: replay_notes,
        released: None,
    })
}

fn stage_rows(
    s: &Session,
    start: StagedRows,
    site: u8,
    rows: &[PlanOp],
    from: usize,
    cmd: &'static str,
    select: impl Fn(&PlanOp) -> Option<String>,
) -> Result<StagedRows> {
    debug_assert!(start.released.is_none());
    if from == rows.len() {
        return Ok(start);
    }
    let StagedRows { mut inputs, job: mut staged, mut stock, mut built, mut active_contours, notes: mut replay_notes, .. } = start;
    let blank_z = staged.stock_envelope()[2];
    let first_spec = staged.setup.operations.len() - built.len();
    let mut floor_cache = None;
    let mut accepted_tabless_release: Option<String> = None;
    let pre_batch_stock = stock.clone();
    let pre_batch_contours = active_contours.len();
    // A resumed prefix already passed the release check. If the suffix
    // detaches, replay only its events from this exact stock and contour set.
    // The appended operations own their motion even on the slow replay path.
    let batch_start = staged.operations.len();
    let mut batch_events: Vec<(CamOperation, OpPlacement, Option<FaceArea>, bool)> = Vec::new();

    for (index, op) in rows.iter().enumerate().skip(from) {
        let Some(reason) = select(op) else {
            continue;
        };
        plan_stage(s, cmd, &format!("taking `{}` into the job", op.spec.id), built.len())?;
        #[cfg(test)]
        STAGE_WORK.with(|work| work.set((work.get().0, work.get().1 + 1)));
        let mut spec = op.spec.clone();
        if spec.setup != site {
            return Err(bad(
                cmd,
                format!(
                    "`{}` belongs to setup {} instead of planned setup {}: refusing to accept an operation into the wrong setup",
                    spec.id,
                    setup_label(spec.setup),
                    setup_label(site),
                ),
            ));
        }
        spec.reason = reason;
        spec.tool_source = if op.tool_source == "operator" { "operator".to_string() } else { String::new() };

        // R2-P0-02 & R2-P0-05: Strict 1-to-1 geometric + material-side + area/perimeter + local
        // floor-Z + narrow-neck verification when remapping auto-deburr edges during accept.
        if let Target::Deburr {
            targets,
            all_levels,
            width,
            ..
        } = &op.target
            && !targets.is_empty()
        {
            let tool = staged
                .tool_for(spec.tool)
                .ok_or_else(|| bad(cmd, format!("deburr tool T{} is not mounted in the rack", spec.tool.unwrap_or(0))))?;
            let field = stock.near_surface_field();
            let cell = field.cell_size()[0].max(1e-6);
            let clear = tool.tool.radius().max(cell);
            let elsewhere = crate::cmd::cam::plan::face_area_of(s, &staged, &spec, cmd)?;
            let live_edges = crate::cmd::cam::plan::auto_deburr_edges(&staged, spec.setup, elsewhere.as_ref(), &field, clear);
            let matched = crate::cmd::cam::plan::match_edge_targets(
                &live_edges,
                targets,
                &tool.tool,
                *width,
                cell,
                &spec.id,
                cmd,
            )?;
            let _ = all_levels;
            spec.edges = matched.iter().map(|e| e.id.clone()).collect();
            spec.edge_targets = targets.clone();
        }

        // A roughing estimate leaves the unreachable corners in stock. Real
        // motion can sweep them on the way past. Retire a generated finish
        // only on a positive empty-stock reading after its actual reference.
        let automatic_rest = matches!(op.target, Target::Level { .. })
            && spec.op == "rest"
            && staged.setup.operations[first_spec..].iter().any(|prior| crate::cmd::cam_rest::is_level_reference(&spec, prior));
        let mut context = PlanContext { winner: op.winner.as_deref(), staged: inputs.as_mut(), ..Default::default() };
        let (operation, placement, resolved_face) = if spec.member_faces.is_empty() && !automatic_rest {
            let (op, place) = super::cam::plan::proposed_with(s, &staged, &spec, Some(&stock), cmd, &mut context)?;
            (op, place, None)
        } else {
            use crate::cmd::cam::plan::{self, Planned};
            let (face, clear) = if spec.member_faces.is_empty() {
                (plan::face_area_of(s, &staged, &spec, cmd)?, None)
            } else {
                let (face, clear) = plan::resolve_stepped(&mut floor_cache, s, &staged, &spec, cmd)?;
                (Some(face), Some(clear))
            };
            let part = part_under(s, &staged, site, spec.cell, cmd);
            match plan::plan_or_empty_rest(&staged, &spec, face.as_ref(), clear.as_ref(), part.as_ref(), Some(&stock), None, cmd, &mut context)? {
                Planned::Cut(op, place) => (op, place, face),
                Planned::Cleared(why) if automatic_rest => {
                    if let Some(inputs) = &mut inputs {
                        inputs.rows.pop();
                    }
                    replay_notes.push(why);
                    continue;
                }
                Planned::Cleared(why) => return Err(bad(cmd, why)),
            }
        };
        staged.placement.insert(operation.id.clone(), placement.clone());
        staged.operations.push(operation);
        staged.setup.operations.push(spec.clone());
        built.push(index);
        // R2-P0-03: Advance acceptance stock via `take_material` with the actual built motion &
        // placement so proposal, acceptance, and rebuild stock models stay identical!
        let area = if resolved_face.is_some() { resolved_face } else if spec.face.is_some() {
            body_for_setup(s, &staged, spec.setup, cmd)
                .ok()
                .and_then(|b| operation_area_on(&b, &staged, spec.face, cmd).ok())
        } else {
            None
        };
        // Keep the inductive stock proof only when replay uses the same
        // resolved face as planning. A missed lookup must force a rebuild.
        if let Some(row) = inputs.as_mut().and_then(|i| i.rows.last_mut())
            && row.area != area && matches!(spec.op.as_str(), "pocket" | "adaptive" | "contour")
        {
            row.fallback = true;
        }
        if let Some(last_op) = staged.operations.last() {
            crate::cmd::cam::take_material(&mut stock, &staged, &spec, &placement, area.as_ref(), &last_op.segments);
            let is_outer = crate::cmd::cam::job::is_outside_contour_in_job(&staged, &spec, Some(&placement));
            if is_outer {
                active_contours.push((spec.clone(), last_op.clone()));
            }
            batch_events.push((spec, placement, area, is_outer));
        }
    }

    // Exact material-removal monotonicity fast-path: cutting only shrinks stock
    // (`S_0 ⊇ S_1 ⊇ ... ⊇ S_K`) and grows `active_contours`. If the final batch stock `S_K`
    // has no detached outside contour, NO intermediate step in the batch can be detached —
    // avoiding O(N) 3D stock graph rebuilds on large multi-op plans (e.g. main-lid's 53 ops).
    if !active_contours.is_empty()
        && !batch_events.is_empty()
        && crate::cmd::cam::job::any_active_contour_detached(
            &active_contours,
            &stock,
            blank_z,
            staged.face_z,
            staged.is_rotary(),
        )
        .is_some()
    {
        let first_outer = if pre_batch_contours != 0 {
            Some(0usize)
        } else {
            batch_events.iter().position(|e| e.3)
        };
        if first_outer == Some(batch_events.len() - 1) {
            // Only the very last op in the batch is an outside contour, so nothing followed it.
            accepted_tabless_release = Some(batch_events[batch_events.len() - 1].0.id.clone());
        } else {
            // Replay the batch sequentially to pinpoint the first detaching op and refuse any op after it!
            let mut r_stock = pre_batch_stock;
            let mut r_contours = active_contours[..pre_batch_contours].to_vec();
            for ((b_spec, b_place, b_area, b_outer), b_op) in batch_events.iter().zip(&staged.operations[batch_start..]) {
                if let Some(ref rel_id) = accepted_tabless_release {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{}` cannot be accepted after tabless release cut `{rel_id}`: the part is already detached from the blank",
                            b_spec.id
                        ),
                    ));
                }
                crate::cmd::cam::take_material(&mut r_stock, &staged, b_spec, b_place, b_area.as_ref(), &b_op.segments);
                if *b_outer {
                    r_contours.push((b_spec.clone(), b_op.clone()));
                }
                if !r_contours.is_empty()
                    && crate::cmd::cam::job::any_active_contour_detached(
                        &r_contours,
                        &r_stock,
                        blank_z,
                        staged.face_z,
                        staged.is_rotary(),
                    )
                    .is_some()
                {
                    accepted_tabless_release = Some(b_spec.id.clone());
                }
            }
        }
    }

    Ok(StagedRows {
        inputs,
        job: staged,
        stock,
        built,
        active_contours,
        notes: replay_notes,
        released: accepted_tabless_release,
    })
}

/// `cam.plan.accept`: the ids the operator took join the job, through `cam.toolpath.add`'s path.
fn plan_accept(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.plan.accept";
    let q: CamPlanAcceptParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(plan) = s.cam_plan.clone() else {
        return Err(bad(CMD, "there is no plan to accept: run `cam.plan` first"));
    };
    if plan.job != job_fingerprint(s) {
        return Err(bad(
            CMD,
            "the job has changed since the plan was made: run `cam.plan` again — accepting this one would post operations for a job that is no longer the one on screen",
        ));
    }
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(
            CMD,
            "there is no CAM job to take operations into: run `cam.plan`, which creates one when it is given a face and a material",
        ));
    };
    if let Some(staged) = plan.coordinated {
        if q.ids.as_ref().is_some_and(|ids| !ids.is_empty()) {
            return Err(bad(CMD, if staged.is_rotary() { "accept all indices together or plan with scope setup" } else { "accept both sides together or plan with scope setup" }));
        }
        let accepted = plan.ops.iter().filter(|o| o.state == "proposed").map(|o| o.spec.id.clone()).collect();
        let machine = crate::cmd::machine::active(s)?;
        s.cam = Some(*staged);
        s.cam_plan = None;
        job_changed(s);
        write_setup(s);
        return to_value(CamPlanAcceptResult {
            job: s.cam.as_ref().map(CamJobView::of),
            machine,
            restore_error: s.cam_restore_error.clone(),
            accepted,
            remaining: Vec::new(),
            notes: plan.access.flip_instructions.into_iter().collect(),
        });
    }
    let wanted: Vec<String> = match &q.ids {
        Some(list) if !list.is_empty() => list.iter().map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect(),
        _ => plan.ops.iter().filter(|o| o.state == "proposed").map(|o| o.spec.id.clone()).collect(),
    };
    if wanted.is_empty() {
        return Err(bad(CMD, "there is nothing to accept: every operation of this plan is already in the job"));
    }
    {
        let mut seen_plan_ids = std::collections::HashSet::with_capacity(plan.ops.len());
        for op in &plan.ops {
            if !seen_plan_ids.insert(op.spec.id.as_str()) {
                return Err(bad(
                    CMD,
                    format!("cached plan contains duplicate operation id `{}`: re-run `cam.plan`", op.spec.id),
                ));
            }
        }
    }
    for id in &wanted {
        let Some(op) = plan.ops.iter().find(|o| &o.spec.id == id) else {
            let ids: Vec<&str> = plan.ops.iter().map(|o| o.spec.id.as_str()).collect();
            return Err(bad(CMD, format!("no operation of this plan is `{id}`: it proposes {}", ids.join(", "))));
        };
        if op.state == "present" {
            return Err(bad(
                CMD,
                format!(
                    "`{id}` is already in the job (it is the same feature as an operation the job holds): accepting it would cut it twice. Leave it out, or drop the job's own operation first with `cam.toolpath.remove`"
                ),
            ));
        }
        if job.setup.operations.iter().any(|o| &o.id == id) {
            return Err(bad(
                CMD,
                format!(
                    "the job already holds an operation called `{id}`: the plan's ids are free, so this is a hand-built operation by that name — drop it, or plan again and take the operation it proposes"
                ),
            ));
        }
    }
    // Acceptance runs in plan order, regardless of the order of ids in the
    // request. A partial batch may continue a chain from the live job, but
    // never reprice an orphaned spring as a full-depth contour.
    let mut previous = job.operations.last().map(|op| op.id.as_str());
    for row in plan.ops.iter().filter(|row| wanted.contains(&row.spec.id)) {
        if matches!(row.target, Target::Outline { .. })
            && let Some(parent) = row.finishes.as_deref()
            && previous != Some(parent)
        {
            return Err(bad(CMD, format!("Outline pass {} requires {} immediately before it. Accept the linked passes together.", row.spec.id, parent)));
        }
        previous = Some(&row.spec.id);
    }
    // **A row that lets the part go is not taken into the job, by name.** The plan has always said
    // so — `hold.first_unheld` names the row and `hold.words` says every row after it cuts a part
    // that is no longer attached to the blank — and then `cam.plan.accept` took all of them anyway,
    // which put a part nothing holds into the program the operator posts. A warning an operator can
    // click past is not a safety check: this refuses the accepting call instead, with the numbers
    // the plan measured, before anything of the plan has joined the job or the rack.
    if plan.hold.status == "cannot hold"
        && let Some(at) = plan.hold.rows.iter().position(|r| !r.held)
        && let Some(releasing) = plan.hold.rows.get(at)
    {
        // The row that releases the part, and every row after it, cuts a part that is already free:
        // the sequence is what is wrong, not only that one row.
        let after: Vec<&str> = plan
            .hold
            .rows
            .iter()
            .skip(at)
            .map(|r| r.operation.as_str())
            .filter(|id| wanted.iter().any(|w| w == id))
            .collect();
        if !after.is_empty() {
            let rule = if plan.hold.min_area_mm2 > 0.0 {
                format!(
                    "a hold no thinner than {:.2} mm anywhere, with at least {:.1} mm² of ligament joining it",
                    plan.hold.min_bridge_mm, plan.hold.min_area_mm2
                )
            } else {
                format!("a hold no thinner than {:.2} mm anywhere", plan.hold.min_bridge_mm)
            };
            return Err(bad(
                CMD,
                format!(
                    "`{}` is the row that lets the part go, and this accepts it: after it the widest surviving bridge is {:.2} mm \
                     through {:.1} mm² of ligament, under the hold this plan is held to — {rule} — so {} every one cuts a part that is no \
                     longer attached to the blank. Nothing was accepted and nothing was loaded. Fix the hold before taking these rows: \
                     widen or add the tabs on the program that carries them (`cam.plan {{… \"outline\": {{\"tabs\": {{\"count\": 6, \"width\": 8}}}}}}`), \
                     or plan the side so its own contour is the cut that releases the part; taking only the rows before `{}` is the other \
                     honest way forward (`cam.plan.accept {{ids: […]}}`)",
                    releasing.operation,
                    releasing.bridge_mm,
                    releasing.ligament_mm2,
                    if after.len() == 1 {
                        format!("`{}` cuts it:", releasing.operation)
                    } else {
                        format!(
                            "this plan's rows from here on — {} —",
                            after.iter().map(|id| format!("`{id}`")).collect::<Vec<_>>().join(", ")
                        )
                    },
                    releasing.operation
                ),
            ));
        }
    }
    // **Accepting the plan mounts the cutters it proposed.** This is the whole point of the list:
    // the operator reads `needs_loading`, puts those tools in those pockets, and accepting writes
    // them into the job's rack as part of taking the operations — so the program and the machine
    // agree without him editing a tool table by hand. Only the cutters an accepted operation
    // actually runs on are mounted: taking one row does not load a tool another row wanted.
    let mount: Vec<Loading> = plan
        .loading
        .iter()
        .filter(|l| l.cuts.iter().any(|c| wanted.contains(c)))
        .cloned()
        .collect();
    let site = u8::try_from(plan.setup).unwrap_or(0);
    let (start, from) = if let Some(prefix) = plan.prefix.as_ref().filter(|p| p.matches(s, job, &plan, &wanted, &mount)) {
        plan_stage(s, CMD, "taking the staged operations into the job", prefix.staged.built.len())?;
        let mut start = prefix.staged.clone();
        // Preview stages without prose. Install the same reasons as a fresh accept
        // before planning the suffix and before derived-level gouge settlement.
        let first = start.job.setup.operations.len() - start.built.len();
        for (&index, spec) in start.built.iter().zip(&mut start.job.setup.operations[first..]) {
            spec.reason = plan.ops[index].reason(&plan);
            if let Some(inputs) = &mut start.inputs
                && let Some(row) = inputs.rows.iter_mut().find(|r| r.spec.id == spec.id)
            {
                row.spec.reason.clone_from(&spec.reason);
            }
        }
        (start, prefix.end)
    } else {
        (start_staging(s, job, site, &mount, None, CMD)?, 0)
    };
    let StagedRows { inputs, job: staged, built, mut notes, .. } = stage_rows(s, start, site, &plan.ops, from, CMD, |op| {
        wanted.contains(&op.spec.id).then(|| op.reason(&plan))
    })?;
    // R8-P0-02B: Route EVERY acceptance batch (including final-index rotary and flat-flip batches)
    // through canonical setup-grouped `plan_setup_over` so cross-setup holding boundaries,
    // physical connectivity, downstream carried stock, and hand-loaded order are ALWAYS enforced
    // identically with full atomic rollback on error!
    let resume_at = if mount.is_empty() { job.setup.operations.len() } else { 0 };
    let mut rebuilt = crate::cmd::cam::job::plan_setup_staged(
        s,
        &staged.setup,
        Some(job),
        resume_at,
        Some(staged.machine.clone()),
        CMD,
        inputs.as_ref().map(|inputs| (&staged, inputs)),
    )?;
    // R9-P1-03: Accepting operations changes the program on `site` and every later setup, so
    // invalidate obsolete skips, per-place acceptances, and residual readings from `site` onward.
    crate::cmd::cam::job::invalidate_from_setup(&mut rebuilt, site);
    for spec in &staged.setup.operations[staged.setup.operations.len() - built.len()..] {
        notes.push(format!(
            "{} {} · T{} · {:.2} mm deep · {}",
            spec.id,
            spec.op,
            spec.tool.unwrap_or_default(),
            spec.depth.unwrap_or(0.0),
            spec.reason
        ));
    }
    if release_policy(&rebuilt, site) == ReleasePolicy::RetainForNextSetup {
        // Check the complete, rebuilt sweep including manual rows, regardless
        // of cutter type or which subset the caller accepted.
        let carried = start_stock(s, &rebuilt, site + 1, CMD)?;
        let attachment = crate::cmd::cam::job::job_stock_attachment(s, &rebuilt, site + 1, &carried);
        if attachment.blocks_followup() {
            return Err(bad(CMD, format!("cannot retain this part for Side B: {attachment:?}")));
        }
    }
    drop(staged);
    let prev_cam_for_rollback = s.cam.replace(rebuilt);
    job_changed(s);
    // Settle any derived level row whose rebuilt path `cam.verify` charges with a gouge right away,
    // BEFORE persisting skips, residuals, or the document, rolling back the session on error.
    if let Err(e) = super::cam::settle_rebuilt(s) {
        s.cam = prev_cam_for_rollback;
        job_changed(s);
        return Err(e);
    }
    // R8-P1-02 & R9-P1-05: Compute settled live IDs first so only live executable rows are
    // persisted to `setup.residual` and reported in `accepted`.
    let wanted_set: std::collections::BTreeSet<&str> = wanted.iter().map(String::as_str).collect();
    let live_ordered: Vec<String> = s
        .cam
        .as_ref()
        .map(|j| j.operations.iter().map(|o| o.id.clone()).collect())
        .unwrap_or_default();
    let live_ids: std::collections::BTreeSet<&str> = live_ordered.iter().map(String::as_str).collect();
    if let Some(job) = s.cam.as_mut() {
        let planned_setup = u8::try_from(plan.setup).unwrap_or(0);
        let list: Vec<solidcraft_doc::cam::CamSkip> = plan
            .skipped
            .iter()
            .map(|s| solidcraft_doc::cam::CamSkip {
                setup: planned_setup,
                feature: s.feature.clone(),
                why: s.why.clone(),
                depth_mm: s.depth_mm,
                kind: s.kind.to_string(),
                face: s.face,
                area_mm2: s.area_mm2,
                opens_to_mm: s.opens_to_mm,
                footprint: s.footprint,
                width_mm: s.width_mm,
            })
            .collect();
        job.set_plan_skips(planned_setup, list);
        let readings: Vec<solidcraft_doc::cam::CamResidual> = plan
            .ops
            .iter()
            .filter(|o| o.spec.setup == planned_setup && live_ids.contains(o.spec.id.as_str()))
            .filter_map(|o| {
                let a = o.coverage.as_ref()?;
                Some(solidcraft_doc::cam::CamResidual {
                    setup: planned_setup,
                    id: o.spec.id.clone(),
                    worst_mm: a.worst_mm(),
                    limitation_mm: a.limitation_mm,
                    tolerance_mm: a.tolerance_mm,
                    keeps_claim: a.keeps_its_claim(),
                    map_cell_mm: a.cell_mm,
                    fine_cell_mm: a.fine_cell_mm,
                    fine_keeps_claim: a.fine_keeps_claim,
                    subcell_places: a.subcell_places as u64,
                    subcell_mm2: a.subcell_mm2,
                    subcell_past_edge_mm: a.subcell_past_edge_mm,
                })
            })
            .collect();
        job.set_residuals(planned_setup, readings);
    }
    write_setup(s);
    let accepted: Vec<String> = live_ordered
        .iter()
        .filter(|id| wanted_set.contains(id.as_str()))
        .cloned()
        .collect();
    let mut settled_declined: Vec<String> = Vec::new();
    for id in &wanted {
        if !live_ids.contains(id.as_str()) && !settled_declined.contains(id) {
            settled_declined.push(id.clone());
        }
    }
    if !settled_declined.is_empty() {
        notes.retain(|n| !settled_declined.iter().any(|d| n.starts_with(&format!("{d} "))));
        for d in &settled_declined {
            notes.push(format!("{d} · declined during post-accept gouge settlement"));
        }
    }
    let remaining: Vec<String> = plan
        .ops
        .iter()
        .filter(|o| o.state == "proposed" && !accepted.contains(&o.spec.id) && !settled_declined.contains(&o.spec.id))
        .map(|o| o.spec.id.clone())
        .collect();
    // What is still on the table stays takeable: the accepted operations become `present` in the
    // proposal, settled declines become `declined` (never re-offered as retryable duplicates), and
    // the proposal's fingerprint of the job is refreshed so a second accept is not refused as stale.
    if let Some(cached) = s.cam_plan.as_mut() {
        cached.prefix = None;
        for op in cached.ops.iter_mut() {
            if accepted.contains(&op.spec.id) {
                op.state = "present";
            } else if settled_declined.contains(&op.spec.id) {
                op.state = "declined";
            }
        }
        for level in cached.levels.iter_mut() {
            if level.operation.as_ref().is_some_and(|id| accepted.contains(id)) {
                level.state = "present";
            } else if level.operation.as_ref().is_some_and(|id| settled_declined.contains(id)) {
                level.state = "declined";
            }
        }
        cached.loading.retain(|l| !l.cuts.iter().any(|c| accepted.contains(c) || settled_declined.contains(c)));
    }
    let refreshed = job_fingerprint(s);
    if let Some(cached) = s.cam_plan.as_mut() {
        cached.job = refreshed;
    }
    // R22-P1-03: Recompute `waste` transactionally after acceptance/decline settlement!
    if let (Some(live_job), Some(cached)) = (s.cam.as_ref(), s.cam_plan.as_mut()) {
        let setup_u8 = u8::try_from(cached.setup).unwrap_or(0);
        cached.waste = waste_view(live_job, setup_u8, &cached.ops, &cached.base_stock);
    }
    if let (Some(live_job), Some(cached_snap)) = (s.cam.clone(), s.cam_plan.clone())
        && cached_snap.hold.status != "unchecked"
    {
        let setup_u8 = u8::try_from(cached_snap.setup).unwrap_or(0);
        let setup_body = crate::cmd::cam::body_for_setup(s, &live_job, setup_u8, CMD).ok();
        let hold_limits = crate::cmd::cam_hold::Limits {
            min_bridge_mm: cached_snap.hold.min_bridge_mm,
            min_area_mm2: cached_snap.hold.min_area_mm2,
        };
        let hold_target = part_under(s, &live_job, setup_u8, None, CMD);
        let mut warnings = cached_snap.warnings;
        if let Some(refreshed_hold) = hold_pass(
            s,
            &live_job,
            setup_body.as_ref(),
            hold_target.as_ref(),
            setup_u8,
            &cached_snap.ops,
            hold_limits,
            &mut warnings,
            CMD,
        ) && let Some(cached) = s.cam_plan.as_mut()
        {
            cached.hold = refreshed_hold;
            cached.warnings = warnings;
        }
    }
    let machine = crate::cmd::machine::active(s)?;
    to_value(CamPlanAcceptResult {
        job: s.cam.as_ref().map(CamJobView::of),
        machine,
        restore_error: s.cam_restore_error.clone(),
        accepted,
        remaining,
        notes,
    })
}

/// **Read the proposal's own program for air**, row by row and split.
///
/// The rows are the job's operations of this setup **in the order the job runs them**, then every
/// row of the proposal the job does not hold yet, in the proposal's order. A row present in both is
/// read once, from the job's motion: that is the program the machine will actually run, and it is
/// the one an operator compares against the meter on his spindle.
///
/// `base` is the block the setup received. A sample over material that was already gone there is
/// attributed to the setup before this one; a sample over material a row of this setup took is this
/// setup's own sequencing.
pub(crate) fn waste_view(job: &CamJob, site: u8, plan_ops: &[PlanOp], base: &StockModel) -> crate::schema::cam_plan::CamPlanWasteView {
    use crate::cmd::cam_field::Tip;
    use crate::cmd::cam_waste::{Row, RowWaste};
    use std::collections::BTreeSet;
    let mut rows: Vec<crate::cmd::cam_waste::Row<'_>> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    for op in &job.operations {
        if usize::from(job.setup_of(&op.id)) != usize::from(site) {
            continue;
        }
        let slot = job.placement.get(op.id.as_str()).map_or(job.tool_number, |p| p.tool);
        let (radius, tip, feed) = match job.tool_for(Some(slot)) {
            Some(t) => (
                t.tool.radius(),
                Tip::of(&t.tool),
                if op.settings.feed.is_finite() && op.settings.feed > 0.0 { op.settings.feed } else { t.settings.feed },
            ),
            None => (0.0, Tip::Flat, op.settings.feed),
        };
        seen.insert(op.id.clone());
        rows.push(Row { id: op.id.as_str(), segments: &op.segments, radius, tip, feed });
    }
    for op in plan_ops {
        if op.state != "proposed" || seen.contains(&op.spec.id) {
            continue;
        }
        let tip = job
            .tool_for(op.spec.tool)
            .map_or(Tip::Flat, |t| Tip::of(&t.tool));
        rows.push(Row {
            id: op.spec.id.as_str(),
            segments: &op.motion,
            radius: op.tool_diameter / 2.0,
            tip,
            feed: op.feed,
        });
    }
    let audit = crate::cmd::cam_waste::audit(base, &rows, base);
    let view = |r: &RowWaste| crate::schema::cam_plan::CamPlanWasteRowView {
        id: r.id.clone(),
        measured: r.measured,
        cutting_mm: r.cutting_mm,
        cutting_seconds: r.cutting_seconds,
        cutting_clock: crate::cmd::cam_waste::Audit::clock(r.cutting_seconds),
        waste_mm: r.over_mm,
        waste_seconds: r.over_seconds,
        waste_clock: crate::cmd::cam_waste::Audit::clock(r.over_seconds),
        waste_pct: r.waste_pct(),
        allowance_mm: r.allowance_mm,
        allowance_seconds: r.allowance_seconds,
        void_mm: r.void_mm,
        void_seconds: r.void_seconds,
        inherited_mm: r.inherited_mm,
        inherited_seconds: r.inherited_seconds,
        words: if r.measured {
            format!(
                "{}: {:.2} m of cutting in {}, {:.2} m and {} over material already removed ({:.1} %) — {:.2} m allowance engagement, {:.2} m void",
                r.id,
                r.cutting_mm,
                crate::cmd::cam_waste::Audit::clock(r.cutting_seconds),
                r.over_mm,
                crate::cmd::cam_waste::Audit::clock(r.over_seconds),
                r.waste_pct(),
                r.allowance_mm,
                r.void_mm
            )
        } else {
            format!("{}: priced from geometry, so it has no path to audit until it is accepted", r.id)
        },
    };
    crate::schema::cam_plan::CamPlanWasteView {
        setup: u64::from(site),
        stock_from: base.words(),
        cell_mm: base.cell_mm(),
        cutting_mm: audit.cutting_mm,
        cutting_seconds: audit.cutting_seconds,
        cutting_clock: crate::cmd::cam_waste::Audit::clock(audit.cutting_seconds),
        waste_mm: audit.over_mm,
        waste_seconds: audit.over_seconds,
        waste_clock: crate::cmd::cam_waste::Audit::clock(audit.over_seconds),
        waste_pct: audit.waste_pct(),
        void_pct: audit.void_pct(),
        allowance_mm: audit.allowance_mm,
        allowance_seconds: audit.allowance_seconds,
        void_mm: audit.void_mm,
        void_seconds: audit.void_seconds,
        inherited_mm: audit.inherited_mm,
        inherited_seconds: audit.inherited_seconds,
        rows: audit.rows.iter().map(view).collect(),
        unmeasured: audit.unmeasured.clone(),
        words: audit.words(),
    }
}

/// The whole planner: read the job, its loops and its part, and write the proposal.
fn build(s: &mut Session, q: &CamPlanParams, cmd: &'static str) -> Result<Plan> {
    let mut warnings: Vec<String> = Vec::new();
    // --- the job, created if there is none ---------------------------------
    let created_job = s.cam.is_none();
    if created_job {
        let Some(material) = q.material.as_deref().map(str::trim).filter(|m| !m.is_empty()) else {
            return Err(bad(
                cmd,
                "`material` is required to plan a part: feeds, stepdowns and chiploads all come from it, and guessing aluminium because the demo job used it is how pine gets cut at aluminium's numbers. Give `material` (\"Aluminum\", \"Hardwood\", …) and, if the blank is not the part's own box, `stock`",
            ));
        };
        let mut p = json!({ "material": material });
        match &q.face {
            Some(f) => {
                p["face"] = json!({ "body": f.body, "index": f.index });
            }
            None => {
                if let Some(name) = q.body.as_deref().map(str::trim).filter(|b| !b.is_empty()) {
                    let state = s.world_state()?;
                    let body = state
                        .bodies
                        .iter()
                        .find(|b| b.name == name)
                        .cloned()
                        .ok_or_else(|| bad(cmd, format!("there is no body named `{name}` to plan")))?;
                    let index = top_face(&body, cmd)?;
                    p["face"] = json!({ "body": name, "index": index });
                }
            }
        }
        for (key, value) in [
            ("stock", q.stock.map(|v| json!(v))),
            ("part_offset", q.part_offset.map(|v| json!(v))),
            ("machine", q.machine.as_ref().map(|m| json!(m))),
            ("tool_diameter", q.tool_diameter.map(|v| json!(v))),
            ("margin", q.margin.map(|v| json!(v))),
            ("face_allowance", q.face_allowance.map(|v| json!(v))),
            ("allow_degenerate", q.allow_degenerate.map(|v| json!(v))),
        ] {
            if let Some(v) = value {
                p[key] = v;
            }
        }
        if let Some(tools) = &q.tools {
            p["tools"] =
                serde_json::to_value(tools).map_err(|e| EngineError::Other(format!("the rack does not describe: {e}")))?;
        }
        job_create(s, &p)?;
    }
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(
            cmd,
            "there is no CAM job to plan, and nothing to build one from: give `face: {body, index}` and `material`, or run `cam.job.create` first",
        ));
    };
    if job.material.eq_ignore_ascii_case("aluminum_6061") && q.material.is_none() {
        warnings.push(
            "this job's material is `aluminum_6061` because `cam.job.create` was never told one: every feed and stepdown above follows from that, so a part in pine is planned at aluminium's numbers"
                .to_string(),
        );
    }
    let rack: Vec<RackTool> = job
        .tools
        .iter()
        .map(|t| RackTool {
            slot: t.number,
            name: t.name.clone(),
            shape: t.shape.clone(),
            diameter: t.tool.diameter,
            library: t.library.clone(),
            cuts: t.tool.kind != cam_core::ToolType::Drill,
        })
        .collect();
    if rack.len() <= 1 {
        warnings.push(format!(
            "the rack holds one cutter (T{} {}), so every operation above runs with it: a pocket, a face pass and a drill all want different cutters, and only one is mounted",
            rack.first().map_or(0, |t| t.slot),
            rack.first().map_or(String::new(), |t| t.name.clone())
        ));
    }

    // --- which setup -------------------------------------------------------
    //
    // A two-sided job is one part and two programs. Planning side B is the same planner over the
    // part **as the flip leaves it**: the face that pointed down is the one on top, so the features
    // are the ones the second program has to cut and their coordinates are that program's own.
    // Everything below reads the job's face through `plan`, a copy of the job whose face, loops and
    // region are the setup's — one planner, two setups, and no second set of geometry rules.
    let site = q.setup.unwrap_or(0);
    if usize::from(site) >= job.setup.setup_count() {
        return Err(bad(
            cmd,
            format!(
                "setup {} does not exist: this job has {}. {}",
                setup_label(site),
                setup_choices(job.setup.setup_count()),
                if job.setup.setup_count() <= 1 {
                    "It is side A only — give it a second one with `cam.job.create {placements: [{}, {flip: true}]}`".to_string()
                } else {
                    "Name one of the setups that exist".to_string()
                }
            ),
        ));
    }
    let (plan, setup_body) = plan_view_of(s, job, site, q.face.as_ref().map(|f| f.index), cmd)?;
    let job_id = job;
    let job = &plan;
    let face = job.face;
    let body = job.body.clone();
    let face_z = job.face_z;
    let face_area = job.region.area().abs();
    let material = job.material.clone();
    let machine = job.machine.id.clone();
    let auto_load = q.auto_load.unwrap_or(true);

    plan_stage(s, cmd, "the proposal on the rack the pockets hold", 0)?;
    // --- the proposal, on the rack the pockets hold -------------------------
    //
    // The first pass is the planner this workspace had before a plan could propose a cutter: it
    // names no tool the rack does not hold. What it adds is `wants` — the features the mounted
    // cutters cannot cut, or cut far slower than a cutter the library holds.
    let mut widened_rack = None;
    let first_unstamped = attempt(s, q, job, setup_body.as_ref(), site, cmd)?;
    let mut pass = stamped(first_unstamped.clone(), site, job);
    warnings.append(&mut pass.warnings);
    let mut loading: Vec<Loading> = Vec::new();
    // The second pass is the same planner on the same job, one tool list longer, so an operation
    // it reports is the operation `cam.plan.accept` will build. When it cannot be built the
    // mounted rack's plan stands and the warnings say why: a proposal never becomes a refusal
    // because the library let it down.
    if auto_load && !pass.wants.is_empty() {
        let wants = pass.wants.clone();
        plan_stage(s, cmd, "a second pass on the cutters the library holds", pass.ops.len())?;
        let (loads, notes) = choose_loads(job, &wants, cmd);
        warnings.extend(notes);
        if !loads.is_empty() {
            let setup = setup_with_loads(job, &loads);
            match crate::cmd::cam::job::plan_setup_over(s, &setup, Some(job), 0, Some(job.machine.clone()), cmd) {
                Ok(widened) => {
                    // The widened job is the same part with one more pocket: its face geometry is
                    // the setup's, so the second pass reads the same loops as the first.
                    let widened = widened_job(&widened, job, site);
                    match attempt(s, q, &widened, setup_body.as_ref(), site, cmd) {
                        Ok(second) => {
                            // R14-P1-01: Match `keep_mounted` against `first_unstamped` so both
                            // passes carry identical `setup: site` and unstamped IDs before
                            // stamping once!
                            let second = stamped(keep_mounted(&first_unstamped, second, &wants), site, job);
                            loading = settle(loads, &second, &mut warnings);
                            widened_rack = Some(widened);
                            pass = second;
                        }
                        Err(e) => warnings.push(format!(
                            "the plan could not be worked out on the cutters it proposes loading, so it is the mounted rack's plan: {e}"
                        )),
                    }
                }
                Err(e) => warnings.push(format!(
                    "the cutters this plan would load could not be added to the job, so it is the mounted rack's plan: {e}"
                )),
            }
        }
    }
    // From here the job is the one in the session again: the rack, the time and the view are the
    // job's, and the setup's geometry is what the proposal already carries.
    let job = job_id;
    {
        let mut seen_ids = std::collections::HashSet::with_capacity(pass.ops.len());
        for op in &pass.ops {
            if !seen_ids.insert(op.spec.id.as_str()) {
                return Err(bad(
                    cmd,
                    format!("planner produced duplicate operation id `{}`", op.spec.id),
                ));
            }
        }
    }
    plan_stage(s, cmd, "the run order, one block per cutter", pass.ops.len())?;
    // --- the run order: one block per cutter, proved safe ------------------
    //
    // **A tool change is a reliability cost, not a cycle-time one.** Every ATC call is a chance to
    // seat the wrong tool, run a stale length offset, drop a pull-stud or trip the carousel, so the
    // rows are grouped by cutter before the program is proposed — and grouped *safely*: each row is
    // held to the material it was planned to meet, cell by cell, against the same in-process stock
    // model the planner measured it on. A grouping that would bury a row under material another row
    // has not removed yet is refused, the feature order is kept and the reply says which row and
    // where. `order: "feature"` is the order the features were found in, and an order the operator
    // set by hand is his: a plan that did not ask for grouping leaves it alone.
    let mode = q.order.as_deref().map(str::trim).unwrap_or("group").to_ascii_lowercase();
    let asked = q.order.is_some();
    let pinned = job.setup.order_pinned;
    // **Which rows carry which.** A finishing pass is planned from the rough's wall and runs straight
    // after it; the link is recorded on the row (`CamOperation::after`) so the job keeps it too, and
    // a reorder — this one or a later `cam.order` — carries the pair as one unit.
    link_pairs(&mut pass.ops);
    let mut order = if mode == "feature" {
        // The planner as it was: nothing moved, and the count is the count.
        let after: Vec<String> = pass.ops.iter().map(|o| o.spec.id.clone()).collect();
        let changes = sequence::tool_changes(pass.ops.iter().filter_map(|o| o.spec.tool));
        CamPlanOrderView {
            before: after.clone(),
            after,
            changes_before: changes,
            changes_after: changes,
            moved: false,
            refused: None,
            pinned,
            words: format!(
                "{} operations, {} tool change(s) — the feature order, as asked; grouping them by cutter is what `order: \"group\"` does",
                pass.ops.len(),
                changes
            ),
        }
    } else if pinned && !asked {
        let after: Vec<String> = pass.ops.iter().map(|o| o.spec.id.clone()).collect();
        let changes = sequence::tool_changes(pass.ops.iter().filter_map(|o| o.spec.tool));
        CamPlanOrderView {
            before: after.clone(),
            after,
            changes_before: changes,
            changes_after: changes,
            moved: false,
            refused: None,
            pinned,
            words: "the run order in the job was set by hand, so the proposal keeps it".to_string(),
        }
    } else {
        plan_order(&plan, setup_body.as_ref(), &mut pass.ops, pinned, &pass.held_stock)
    };
    if mode != "feature" && mode != "group" && !mode.is_empty() {
        return Err(bad(
            cmd,
            format!("`order: \"{mode}\"` is not a run order: it is `group` (one block per cutter, the default) or `feature` (the order the features were found in)"),
        ));
    }
    order.pinned = pinned;
    let planned_job = widened_rack.as_ref().unwrap_or(&plan);
    mitigate_finishes(s, planned_job, setup_body.as_ref(), &mut pass.ops, &pass.held_stock, &mut warnings, cmd);
    price_thermoplastics(s, planned_job, setup_body.as_ref(), &mut pass.ops, &pass.held_stock, &mut warnings, cmd);
    // Mitigation can expand a single outline into three rows on the
    // same cutter. Carry the new dependencies into the order and load sheet.
    if order.after.len() < pass.ops.len() {
        for child in &pass.ops {
            if order.after.contains(&child.spec.id) {
                continue;
            }
            if let Some(parent) = &child.spec.after {
                for ids in [&mut order.before, &mut order.after] {
                    if let Some(at) = ids.iter().position(|id| id == parent) {
                        ids.insert(at + 1, child.spec.id.clone());
                    }
                }
                for load in &mut loading {
                    if load.cuts.contains(parent) {
                        load.cuts.push(child.spec.id.clone());
                    }
                }
            }
        }
        order.words = format!("{} operations, {} tool change(s), including wall finish and spring pass", pass.ops.len(), order.changes_after);
    }
    let mut prefix = None;
    'deburr: {
        let Some(input) = &q.deburr else { break 'deburr };
        let Some(cfg) = input.resolve().map_err(|msg| bad(cmd, msg))? else { break 'deburr };
        let mut at = pass
            .ops
            .iter()
            .position(|op| {
                op.state == "proposed"
                    && match &op.target {
                        // A ball finish blends the sharp rim out of the stock.
                        // Break supported edges while the closed rim still exists.
                        Target::Surface => true,
                        Target::Outline { tabs: None, .. } => true,
                        Target::Outline { tabs: Some(t), .. } => t.count == 0 || t.width <= 0.0,
                        _ => false,
                    }
            })
            .unwrap_or(pass.ops.len());
        let mount_for_deburr: Vec<Loading> = loading
            .iter()
            .filter(|l| pass.ops.iter().any(|op| op.state == "proposed" && l.cuts.contains(&op.spec.id)))
            .cloned()
            .collect();
        // choose_loads already resolved each proposed cutter on its final slot.
        let rack = job.tools.iter().chain(mount_for_deburr.iter().map(|l| &l.job_tool));
        let tool = match pick_auto_deburr_tool(rack, &cfg) {
            Ok(tool) => tool,
            Err(why) => {
                pass.skipped.push(PlanSkip {
                    feature: format!("auto-deburr ({:.2} mm break)", cfg.width),
                    why,
                    ..PlanSkip::plain()
                });
                break 'deburr;
            }
        };
        // On flat A plan_view_of is just a clone. The first attempt already
        // ran plan_start_stock + replay_held_rows on exactly this mounted job.
        let held = (site == 0 && !job.is_rotary() && mount_for_deburr.is_empty()).then_some(first_unstamped.held_stock);
        let mut preview = start_staging(s, job, site, &mount_for_deburr, held, cmd).and_then(|start| {
            stage_rows(s, start, site, &pass.ops[..at], 0, cmd, |op| (op.state == "proposed").then(String::new))
        });
        // A proposed outline can destroy the last bridge even with nominal tabs.
        // Rebuild the earlier prefix from committed stock, never from a released blank.
        let mut blocked = preview.as_ref().ok().and_then(|staged| deburr_attachment(s, staged, site, cmd));
        // A tabbed profile can create the only supported outer rim. Try
        // that outline while the rim is still sharp. Only defer the ball
        // finish when the exact post-outline stock proves attachment.
        if blocked.is_none() && !pinned && mode != "feature" && !job.is_rotary()
            && let [surface, outline] = &pass.ops[at..]
            && matches!(surface.target, Target::Surface)
            && matches!(&outline.target, Target::Outline { tabs: Some(t), .. }
                if t.count > 0 && t.width > 0. && t.height > 0.)
            && outline.state == "proposed" && outline.spec.after.is_none()
            && let Ok(prefix) = &preview
        {
            pass.ops.swap(at, at + 1);
            let profiled = stage_rows(s, prefix.clone(), site, &pass.ops[..=at], at, cmd, |_| Some(String::new()));
            if let Ok(next) = profiled
                && next.released.is_none() && deburr_attachment(s, &next, site, cmd).is_none()
                && let Ok(finish) = measure_on(s, &next.job, &pass.ops[at + 1].spec, Some(&next.stock), site, cmd)
                && !finish.motion.is_empty()
            {
                let row = &mut pass.ops[at + 1];
                row.motion = finish.motion;
                row.est_seconds = finish.seconds;
                row.passes = finish.levels;
                at += 1;
                preview = Ok(next);
                order.after = pass.ops.iter().map(|op| op.spec.id.clone()).collect();
                order.changes_after = sequence::tool_changes(pass.ops.iter().filter_map(|op| op.spec.tool));
                order.moved = order.after != order.before;
                order.words = format!("{} operations, {} tool change(s), finishing the surface after the held outline",
                    pass.ops.len(), order.changes_after);
            } else {
                pass.ops.swap(at, at + 1);
            }
        }
        if blocked.is_some() && !job.is_rotary()
            && let Some(before) = pass.ops[..at].iter().position(|op| {
                op.state == "proposed" && matches!(op.target, Target::Outline { .. })
            })
        {
            let retry = start_staging(s, job, site, &mount_for_deburr, None, cmd)
                .and_then(|start| stage_rows(s, start, site, &pass.ops[..before], 0, cmd, |op| {
                    (op.state == "proposed").then(String::new)
                }));
            if let Ok(staged) = retry && deburr_attachment(s, &staged, site, cmd).is_none() {
                at = before;
                preview = Ok(staged);
                blocked = None;
            }
        }
        match preview {
            Ok(staged) if staged.released.is_none() => {
                let old_len = pass.ops.len();
                propose_auto_deburr(
                    s,
                    &staged.job,
                    site,
                    &cfg,
                    tool,
                    &staged.stock,
                    &mut pass.ops,
                    at,
                    &mut pass.skipped,
                    &mut warnings,
                    q.alternatives.unwrap_or(true),
                    blocked,
                    cmd,
                )?;
                if pass.ops.len() > old_len {
                    order.after = pass.ops.iter().map(|op| op.spec.id.clone()).collect();
                    if let Some(db) = pass.ops.get(at) {
                        let before_at = pass
                            .ops
                            .get(at + 1)
                            .and_then(|next| order.before.iter().position(|id| id == &next.spec.id))
                            .unwrap_or(order.before.len());
                        order.before.insert(before_at, db.spec.id.clone());
                    }
                    order.changes_before = sequence::tool_changes(
                        order
                            .before
                            .iter()
                            .filter_map(|id| pass.ops.iter().find(|op| &op.spec.id == id).and_then(|op| op.spec.tool)),
                    );
                    order.changes_after = sequence::tool_changes(pass.ops.iter().filter_map(|op| op.spec.tool));
                    order.words = format!(
                        "{} operations, {} tool change(s), including auto-deburr",
                        pass.ops.len(),
                        order.changes_after
                    );
                }
                // Even a prefix with no new cuts can carry an expensive
                // replay of already committed rows into a deburr-only accept.
                if let Some(world) = s.cached_world_state() {
                    prefix = Some(Arc::new(StagedPrefix {
                        revision: s.revision,
                        doc_writes: s.doc_writes,
                        doc: Arc::downgrade(&s.doc),
                        world: Arc::downgrade(&world),
                        program: Arc::downgrade(&job.program_revision),
                        setup: job.setup.clone(),
                        request: plan_key(q),
                        machine: job.machine.clone(),
                        stock: job.stock.size.map(f64::to_bits),
                        sketches: job.sketch_regions.keys().copied().collect(),
                        site,
                        mount: mount_for_deburr.iter().map(|l| l.tool.clone()).collect(),
                        rows: pass.ops.iter().map(StageInput::of).collect(),
                        end: at,
                        staged,
                    }));
                }
            }
            Ok(staged) => {
                pass.skipped.push(PlanSkip {
                    feature: "auto-deburr".to_string(),
                    why: format!(
                        "prior tabless release operation `{}` detached the part",
                        staged.released.as_deref().unwrap_or("unknown")
                    ),
                    ..PlanSkip::plain()
                });
            }
            Err(e) => {
                plan_stage(s, cmd, "checking auto-deburr", at)?;
                let msg = e.to_string();
                let why = if msg.contains("detached") || msg.contains("tabless release") {
                    format!("an existing tabless release cut leaves the part detached: {msg}")
                } else {
                    format!("cannot establish prior cutter sweeps: {msg}")
                };
                pass.skipped.push(PlanSkip { feature: "auto-deburr".to_string(), why, ..PlanSkip::plain() });
            }
        }
    }
    let access = super::cam_access::report(
        s,
        job_id,
        &job_id.setup.operations.iter().cloned().chain(pass.ops.iter().map(|op| op.spec.clone())).collect::<Vec<_>>(),
        false,
    );
    if access.flip_required && site == 0 {
        warnings.push("Side B is required. Keep the frame attached and registered until the reverse features are cut.".into());
    }
    if pass.ops.is_empty() && !(job.is_rotary() && q.scope.as_deref() == Some("part")) && !(access.flip_required && site == 0 && pass.skipped.is_empty()) {
        let why = if pass.skipped.is_empty() {
            "there is nothing on this face to cut".to_string()
        } else {
            format!(
                "{} feature(s) were found and none of them can be cut with this rack — {}",
                pass.skipped.len(),
                pass.skipped.first().map_or_else(String::new, |s| s.why.clone())
            )
        };
        return Err(bad(
            cmd,
            format!(
                "no operation can be planned for face {face} of `{body}`: {why}. Check the rack with `cam.job`, give the plan the cutters it needs with `cam.tools.set`, or declare the cutters you are willing to mount in `cam.job.create {{loadable: [...]}}` and plan again (`cam.plan` without `auto_load: false`)"
            ),
        ));
    }
    plan_stage(s, cmd, "whether the part is still held, row by row", pass.ops.len())?;
    // --- the hold: is the part still attached, after every row? --------------
    //
    // The last thing a plan does, and the one thing it must never leave unsaid: what the part hangs
    // by after each row, and whether that is enough to survive the rows after it. Run in the final
    // order, against the same model every row was measured on, with the release cut's tabs credited
    // where the program will leave them.
    let limits = hold_limits(q);
    let hold_target = part_under(s, job, site, None, cmd);
    let hold = hold_pass(s, planned_job, setup_body.as_ref(), hold_target.as_ref(), site, &pass.ops, limits, &mut warnings, cmd).unwrap_or_else(|| {
        crate::schema::cam_plan::CamPlanHoldView {
            min_bridge_mm: limits.min_bridge_mm,
            min_area_mm2: limits.min_area_mm2,
            status: "not modelled".to_string(),
            rows: Vec::new(),
            first_unheld: None,
            words: "this plan's part has no raster to measure a hold against, so nothing here says whether the part is attached: check the program by eye or re-plan from the body".to_string(),
        }
    });
    if release_policy(job, site) == ReleasePolicy::RetainForNextSetup && hold.first_unheld.is_some() {
        return Err(bad(cmd, format!("retain the blank for Side B: {}", hold.words)));
    }
    if hold.status == "cannot hold" {
        warnings.push(hold.words.clone());
    }
    // **The program as it will run, read for air.** Built after the run order, because the
    // question is about the sequence the machine executes, and from the block the setup received,
    // because "already removed" has to name which earlier operation removed it.
    let waste = waste_view(job, site, &pass.ops, &pass.base_stock);
    Ok(Plan {
        access,
        coordinated: None,
        key: plan_key(q),
        job: job_fingerprint(s),
        body,
        setup: usize::from(site),
        face,
        face_z,
        face_area,
        material,
        machine,
        stock_size: pass.stock_size,
        stock_from: pass.stock_from,
        frame_centre: [job.frame.centre.x, job.frame.centre.y],
        created_job,
        ops: pass.ops,
        skipped: pass.skipped,
        levels: pass.levels,
        warnings,
        rack,
        loading,
        auto_load,
        order,
        order_by_cutter: mode != "feature",
        hold,
        waste,
        base_stock: pass.base_stock,
        prefix,
    })
}

/// The grid the holding pass reads at, mm.
///
/// Coarser than the planner's own 0.5 mm on purpose: the question is the shape of the material
/// holding the part — a bridge a hand can see — and this pass runs after every row of a plan that
/// is rebuilt whenever a row changes. A millimetre still resolves a 2 mm bridge (the smallest the
/// default minimum allows) into two cells and a released part into none.
const HOLD_CELL_MM: f64 = 1.0;
use crate::cmd::cam_hold::FLEX_LIMIT_MM;

// Approximate room-temperature axial moduli in N/mm² for screening only.
// Prefer the matching document material card (Pa), assuming stock X is material X.
pub(crate) fn axial_modulus(s: &Session, material: &str) -> Option<f64> {
    if let Some(card) = s.doc.user_material(material.trim()).and_then(|m| m.physical_card.as_ref())
        && let Ok(value) = card.card().directional_modulus([1., 0., 0.])
    {
        return Some(value.young_modulus_pa / 1e6);
    }
    let m = material.to_ascii_lowercase();
    [
        ("cpvc", 3500.),
        ("pvc", 3000.),
        ("acetal", 3000.),
        ("delrin", 3000.),
        ("pom", 3000.),
        ("hdpe", 900.),
        ("acryl", 3100.),
        ("pmma", 3100.),
        ("alumin", 69000.),
        ("6061", 69000.),
        ("7075", 69000.),
    ]
    .into_iter()
    .find_map(|(key, e)| m.contains(key).then_some(e))
}

// Average tangential force P/v is a load proxy, not a peak cutting force.
// A helical bore can slot. Drilling thrust isn't represented by the milling model.
fn milling_force(job: &CamJob, op: &PlanOp) -> Option<f64> {
    if op.estimated || op.motion.is_empty() || op.tool_diameter <= 0. || op.spec.op == "drill" {
        return None;
    }
    let kc = cam_verify::power_for(&job.material)?.kc;
    let ae = if op.spec.op == "bore" { op.tool_diameter } else { cam_verify::engagement_of(&op.spec.op, op.tool_diameter, op.stepover) };
    let depth = match op.target {
        Target::Face { skim, .. } => skim,
        _ => op.spec.depth.map_or(op.stepdown, |d| d.abs() + op.surface),
    };

    // An omitted operation RPM inherits the mounted cutter's speed.
    let rpm = if op.rpm > 0. { op.rpm } else { job.tool_for(op.spec.tool)?.tool.rpm };
    crate::cmd::cam_hold::milling_load(kc, op.stepdown.min(depth), ae, op.feed, op.tool_diameter, rpm)
}

fn tool_beam(tool: &JobTool) -> Option<crate::cmd::cam_hold::ToolBeam> {
    tool.flex.beam(tool.tool.diameter, tool.shank, tool.tool.flute_length)
}

/// Only change a fresh, unpinned finish. Run after ordering and before deburr staging
/// so attachment, edge certification and acceptance all consume the measured path.
fn mitigate_finishes(
    s: &Session,
    job: &CamJob,
    body: Option<&solidcraft_doc::ModelBody>,
    ops: &mut Vec<PlanOp>,
    held: &StockModel,
    warnings: &mut Vec<String>,
    cmd: &'static str,
) {
    use crate::cmd::cam_hold::Sections;
    let modulus = cantilever_job(job).then(|| axial_modulus(s, &job.material)).flatten();
    let estimate = |op: &PlanOp| {
        if op.state != "proposed"
            || op.estimated
            || op.tool_source == "operator"
            || op.leave > 0.
            || !(op.stage == "finish" || is_finish_spec(&op.spec) || matches!(op.target, Target::Outline { .. }))
            || op.spec.cut.stepdown.is_some()
            || op.spec.cut.feed.is_some()
            || op.spec.cut_typed.iter().chain(&job.setup.cut_typed).any(|k| matches!(k.as_str(), "stepdown" | "feed"))
        {
            return None;
        }
        let tool = job.tool_for(op.spec.tool)?;
        let rack = job.setup.tools.iter().find(|t| t.number == tool.number).unwrap_or(&job.setup.tool);
        if !tool.auto_rates || tool.settings.pin_feed || rack.step_pins.as_ref().map_or(rack.cut.is_some(), |p| p.iter().any(|k| k == "stepdown")) {
            return None;
        }
        let force = milling_force(job, op)?;
        Some((force, force * tool_beam(tool)?.compliance))
    };
    let Some(end) = ops.iter().rposition(|op| estimate(op).is_some_and(|(_, d)| modulus.is_some() || d > FLEX_LIMIT_MM)) else { return };
    let mut stock = held.clone();
    let mut reserved: std::collections::HashSet<_> = ops.iter().map(|o| o.spec.id.clone())
        .chain(job.setup.operations.iter().map(|o| o.id.clone())).collect();
    let mut extras = Vec::new();
    let only_outline = ops.iter().filter(|op| matches!(op.target, Target::Outline { .. })).count() == 1;
    for (index, op) in ops[..=end].iter_mut().enumerate() {
        if op.state != "proposed" {
            continue;
        }
        let apply = |stock: &mut StockModel, row: &PlanOp| {
            take_target(stock, job, body, &row.target, &row.motion, row.tool_diameter, row.spec.tool);
        };
        if let Some((force, tool)) = estimate(op) {
            let mut outward = None;
            let part = modulus
                .and_then(|e| {
                    let before = Sections::read(&stock);
                    let mut trial = stock.clone();
                    apply(&mut trial, op);
                    // The neck left by this contour may be weaker than the
                    // incoming blank. Keep the original scalar screen as well.
                    if op.spec.op == "contour" && op.spec.side.as_deref() == Some("outside") {
                        outward = trial.wall_sensitivity(&op.motion, force, e);
                    }
                    let i = before.last_cut(&Sections::read(&trial))?;
                    Some(before.flex(i, force, e)?.1)
                })
                .unwrap_or_default();
            let flex = tool + part.max(outward.unwrap_or_default());
            if flex > FLEX_LIMIT_MM {
                if let Some(radial) = outward.filter(|v| *v + tool > FLEX_LIMIT_MM) {
                    warnings.push(format!("{} — outward wall sensitivity {:.1} µm at mean load on the remaining support.", op.spec.id, (radial + tool) * 1000.));
                }
                let mut candidate = op.clone();
                let mut notes = Vec::new();
                let depth = op.spec.depth.map_or(op.stepdown, |d| d.abs() + op.surface);
                // Round down to a micron so the displayed limit is also safe to re-enter.
                let limit = op.stepdown.min(depth) * FLEX_LIMIT_MM / flex;
                candidate.stepdown = ((limit * 1000.).floor() / 1000.).max(0.05).min(op.stepdown);
                candidate.spec.cut.stepdown = Some(candidate.stepdown);
                hold_power(job, std::slice::from_mut(&mut candidate), &mut notes);
                if candidate.stepdown < op.stepdown
                    && candidate.feed == op.feed
                    && let Ok(m) = measure_on(s, job, &candidate.spec, Some(&stock), candidate.spec.setup, cmd)
                    && !m.motion.is_empty()
                    && m.settings.stepdown < op.stepdown
                    && m.settings.feed == op.feed
                {
                    candidate.stepdown = m.settings.stepdown;
                    candidate.est_seconds = m.seconds;
                    candidate.passes = m.levels;
                    candidate.winner = m.winner.clone();
                    candidate.motion = m.motion;
                    candidate.coverage = m.coverage;
                    candidate.area = m.area;
                    warnings.extend(notes);
                    warnings.push(format!(
                        "{} — estimated finish flex {:.1} µm, reduced stepdown from {:.3} to {:.3} mm at unchanged feed.",
                        op.spec.id,
                        flex * 1000.,
                        op.stepdown,
                        candidate.stepdown
                    ));
                    *op = candidate;
                }
                if only_outline && can_spring(job, op) {
                    let Some([rough, finish, spring]) = spring_sequence(s, job, body, op, &stock, &mut reserved, cmd) else {
                        warnings.push(format!("{} — kept one outline because the additional finish and spring cuts could not be certified.", op.spec.id));
                        apply(&mut stock, op);
                        continue;
                    };
                    warnings.push(format!("{} — {:.1} µm predicted flex. Leave 0.15 mm, finish the wall and repeat at zero offset with the same tabs.", op.spec.id, flex * 1000.));
                    *op = rough;
                    for row in [&*op, &finish, &spring] {
                        apply(&mut stock, row);
                    }
                    extras.push((index + 1, [finish, spring]));
                    continue;
                }
            }
        }
        apply(&mut stock, op);
    }
    for (at, rows) in extras.into_iter().rev() {
        ops.splice(at..at, rows);
    }
}

fn can_spring(job: &CamJob, op: &PlanOp) -> bool {
    let spec = &op.spec;
    matches!(op.target, Target::Outline { tabs: Some(_), .. })
        && matches!(release_policy(job, spec.setup), ReleasePolicy::Final | ReleasePolicy::RotaryTabbedRelease)
        && spec.side.as_deref() == Some("outside")
        && spec.corner_relief && spec.smart_seam && spec.corner_feed
        && spec.cut.stock_to_leave.is_none() && spec.after.is_none()
        && spec.cut_typed.is_empty() && job.setup.cut_typed.is_empty()
        && job.tool_for(spec.tool).is_some_and(|t| t.tool.is_flat() && t.auto_rates && !t.settings.pin_feed)
        && !job.setup.operations.iter().any(|o| o.setup == spec.setup && o.op == "contour" && o.side.as_deref() != Some("inside"))
}

/// Price the complete chain on its actual predecessor. Keep the original
/// mitigated outline if any cut cannot be built or exceeds the power limit.
fn spring_sequence(
    s: &Session, job: &CamJob, body: Option<&solidcraft_doc::ModelBody>, op: &PlanOp, stock: &StockModel,
    reserved: &mut std::collections::HashSet<String>, cmd: &'static str,
) -> Option<[PlanOp; 3]> {
    let mut live = stock.clone();
    let mut preview = job.clone();
    let mut rows = [op.clone(), op.clone(), op.clone()];
    let mut parent = None;
    for (i, row) in rows.iter_mut().enumerate() {
        let mut spec = row.spec.clone();
        row.leave = if i == 0 { 0.15 } else { 0. };
        spec.cut.stock_to_leave = Some(row.leave);
        row.stage = if i == 0 { "rough" } else { "finish" };
        if i > 0 {
            let suffix = if i == 1 { "finish" } else { "spring" };
            spec.id = allocate_unique_id(&format!("{}-{suffix}", op.spec.id), reserved);
            spec.after = parent.clone();
            row.finishes = parent.clone();
            row.advisory = Some(if i == 1 {
                "Remove the 0.15 mm radial allowance with the roughing tabs intact."
            } else {
                "Repeat the finished wall once at zero offset to remove springback. Keep the tabs intact."
            }.into());
            row.alternatives.clear();
        }
        let (operation, placement) = plan_proposed_on_face(s, &preview, &spec, Some(&live), cmd).ok()?;
        if operation.segments.is_empty() {
            return None;
        }
        let m = numbers_of(&preview, &operation, &placement, preview.tool_for(spec.tool), map_cell_of(Some(&live)));
        row.area = m.area;
        install_measurement(row, spec, m);
        if cam_verify::power_of(&job.material, "contour", row.tool_diameter, row.stepdown, row.stepover,
            row.feed, Some(job.machine.spindle.power_w)).is_some_and(|p| p.fails())
        {
            return None;
        }
        take_target(&mut live, job, body, &row.target, &row.motion, row.tool_diameter, row.spec.tool);
        // A final release can be the last cut even when attachment is
        // indeterminate. It cannot become the penultimate cut on that basis.
        if i < 2 && crate::cmd::cam::job::job_stock_attachment(s, &preview, row.spec.setup, &live).blocks_followup() {
            return None;
        }
        if i == 2 {
            // Matching the finish must actually have selected the light
            // repeat. Do not propose another full contour if provenance failed.
            let previous = preview.operations.last()?;
            if row.feed >= previous.settings.feed || operation.segments.len() > previous.segments.len() {
                return None;
            }
            // The separate flat at the top of a tab isn't another depth pass.
            row.passes = 1;
        }
        parent = Some(row.spec.id.clone());
        preview.placement.insert(row.spec.id.clone(), placement);
        preview.operations.push(operation);
        preview.setup.operations.push(row.spec.clone());
    }
    Some(rows)
}

fn cantilever_job(job: &CamJob) -> bool {
    job.setup.rotary.as_ref().is_some_and(|r| !r.tailstock)
}

fn rotary_advice(warnings: &mut Vec<String>, cross: bool, worst: Option<(&str, f64, f64)>) {
    warnings.retain(|w| !w.starts_with("Rotary neck:") && !w.starts_with("Rotary flex:"));
    if cross {
        warnings.push(
            "Rotary neck: an earlier index thins the support before later bulk cuts. Revisit that angle for profiling after bulk removal.".into(),
        );
    }
    if let Some((id, length, delta)) = worst
        && delta > FLEX_LIMIT_MM
    {
        warnings.push(format!(
            "Rotary flex: `{id}` at {length:.1} mm stickout, estimated {delta:.3} mm. Cut bulk first, leave 0.15 mm radial for a light outer finish, then repeat at zero offset (spring pass)."
        ));
    }
}

/// **Walk the program's own rows and ask, after each, what still holds the part to the blank.**
///
/// The model is turned exactly as the plan turns it — [`take_target`] per row, on the block this
/// setup starts from — so the answer is about the material the program will really leave standing:
/// the skin under a release cut, the tabs across it, and any row anywhere that crossed either. That
/// last case is the one that ruined the operator's lid: a pocket that happens to run through a tab
/// zone releases the part as thoroughly as a profiled outline, and a check that only watches
/// outlines is worthless.
///
/// `None` when the pass cannot say — no part raster, no stock, or a plan with no rows.
fn hold_pass(
    s: &Session,
    job: &CamJob,
    setup_body: Option<&solidcraft_doc::ModelBody>,
    part: Option<&cam_verify::Target>,
    site: u8,
    ops: &[PlanOp],
    limits: crate::cmd::cam_hold::Limits,
    warnings: &mut Vec<String>,
    cmd: &'static str,
) -> Option<crate::schema::cam_plan::CamPlanHoldView> {
    let Some(part) = part else { return None };
    if ops.is_empty() {
        return None;
    }
    let mut stock = plan_start_stock(s, job, site, cmd).ok()?;
    use crate::cmd::cam_hold::Sections;
    let cantilever = cantilever_job(job);
    let modulus = cantilever.then(|| axial_modulus(s, &job.material)).flatten();
    let prior_neck = if cantilever && site > 0 {
        let blank = StockModel::blank_of(job, job.setup.index_of(usize::from(site)));
        Sections::read(&blank).neck_after(&Sections::read(&stock))
    } else {
        None
    };
    let mut cross = false;
    let mut worst_flex: Option<(&str, f64, f64)> = None;
    let mut hold_replay_notes: Vec<String> = Vec::new();
    replay_held_rows(s, job, site, &mut stock, &mut hold_replay_notes, cmd);
    let mut sections = cantilever.then(|| Sections::read(&stock));
    let later_bulk = cantilever && job.setup.operations.iter().any(|spec| {
        spec.setup > site && matches!(spec.op.as_str(), "face" | "bore" | "drill" | "pocket" | "adaptive")
            && job.operations.iter().any(|o| o.id == spec.id)
    });
    let footprint = |x: f64, y: f64| part.at(x, y).is_finite();
    let mut rows: Vec<crate::schema::cam_plan::CamPlanHoldRowView> = Vec::with_capacity(ops.len());
    let mut first_unheld: Option<String> = None;
    let mut worst: Option<(f64, f64)> = None;
    for op in ops {
        if op.state != "proposed" {
            continue;
        }
        take_target(&mut stock, job, setup_body, &op.target, &op.motion, op.tool_diameter, op.spec.tool);
        let force = milling_force(job, op);
        let mut flex_um = force.and_then(|f| tool_beam(job.tool_for(op.spec.tool)?).map(|b| 1000.*f*b.compliance));
        if let Some(before) = sections.as_mut() {
            let after = Sections::read(&stock);
            if let Some(index) = before.last_cut(&after) {
                let neck = before.neck_after(&after);
                let bulk = matches!(op.spec.op.as_str(), "face" | "pocket" | "drill" | "bore" | "adaptive") && op.stage != "finish";
                cross |= (bulk && neck.is_none() && prior_neck.is_some_and(|i| i < index)) || (later_bulk && neck.is_some() && op.spec.op != "face");
                if let Some(e) = modulus
                    && let Some(force) = force
                    && let Some((l, delta)) = before.flex(index, force, e)
                {
                    flex_um = flex_um.map(|v| v + 1000.*delta);
                    if worst_flex.is_none_or(|(_, _, d)| delta > d) {
                        worst_flex = Some((&op.spec.id, l, delta));
                    }
                }
            }
            *before = after;
        }
        // Keep the native 0.5 mm columns across a rotary tab. Sampling
        // every other column can turn a two-sided bridge into a single
        // 1 mm pixel or miss a severing kerf between those samples.
        let pitch = if job.is_rotary() && release_policy(job, site) == ReleasePolicy::RotaryTabbedRelease {
            stock.cell_mm()
        } else { HOLD_CELL_MM };
        let reading = crate::cmd::cam_hold::read_for_job(job, &stock, &footprint, pitch, limits);
        if std::env::var_os("SC_HOLD_DEBUG").is_some() {
            let (nx, ny) = stock.grid();
            let cut = (0..nx * ny).filter(|k| stock.band(*k).1 - stock.band(*k).0 <= 0.02).count();
            eprintln!(
                "HOLD PASS row `{}` target {:#?} cut_cells {cut} bridge {:.2}",
                op.spec.id, op.target, reading.width_mm
            );
        }
        let held = reading.held(limits);
        worst = Some(match worst {
            Some((w, a)) => (w.min(reading.width_mm), a.min(reading.area_mm2)),
            None => (reading.width_mm, reading.area_mm2),
        });
        if !held && first_unheld.is_none() {
            first_unheld = Some(op.spec.id.clone());
        }
        rows.push(crate::schema::cam_plan::CamPlanHoldRowView {
            flex_um,
            operation: op.spec.id.clone(),
            connected: reading.connected,
            bridge_mm: reading.width_mm,
            ligament_mm2: reading.area_mm2,
            held,
            words: format!("after `{}`: {}", op.spec.id, reading.words),
        });
    }
    rotary_advice(warnings, cross, worst_flex);
    // R12-P1-02: Single shared intentional-release predicate across both accepted and proposed
    // branches: only a tabless `Target::Outline` parting cut that genuinely disconnects the part
    // qualifies for `"released at the end"`. A connected tabbed outline that fails the operator's
    // configured holding thresholds MUST report `"cannot hold"`!
    let is_intentional_release_op = |o: &PlanOp| -> bool {
        matches!(o.target, Target::Outline { .. }) && o.spec.tabs.as_ref().is_none_or(|t| t.count == 0)
    };
    // R10-P1-05: When every cached row is already `present` or `declined`, evaluate the actual
    // terminal stock instead of synthesizing an affirmative `"held"` verdict from an empty loop!
    if rows.is_empty() {
        let reading = crate::cmd::cam_hold::read_for_job(job, &stock, &footprint, HOLD_CELL_MM, limits);
        let held = reading.held(limits);
        let terminal_is_intentional_release = ops
            .iter()
            .rfind(|o| o.state == "present")
            .is_some_and(is_intentional_release_op);
        let (status, first_unheld, words) = if held {
            (
                "held".to_string(),
                None,
                format!(
                    "the accepted program leaves the part attached: widest bridge {:.2} mm through {:.1} mm² of ligament (held to {})",
                    reading.width_mm,
                    reading.area_mm2,
                    limits.words()
                ),
            )
        } else if terminal_is_intentional_release {
            let last_id = ops.iter().rfind(|o| o.state == "present").map(|o| o.spec.id.clone());
            (
                "released at the end".to_string(),
                last_id,
                format!(
                    "the accepted program ended with its release cut; widest surviving bridge is {:.2} mm through {:.1} mm² of ligament",
                    reading.width_mm, reading.area_mm2
                ),
            )
        } else {
            let last_id = ops.iter().rfind(|o| o.state == "present").map(|o| o.spec.id.clone());
            (
                "cannot hold".to_string(),
                last_id,
                format!(
                    "the accepted program leaves the part unheld (widest bridge {:.2} mm through {:.1} mm² of ligament, under {})",
                    reading.width_mm,
                    reading.area_mm2,
                    limits.words()
                ),
            )
        };
        return Some(crate::schema::cam_plan::CamPlanHoldView {
            min_bridge_mm: limits.min_bridge_mm,
            min_area_mm2: limits.min_area_mm2,
            status,
            rows,
            first_unheld,
            words,
        });
    }
    let (worst_width, worst_area) = worst.unwrap_or((0.0, 0.0));
    // **A release at the very end of the program is the program working, not a fault.** The row
    // that lets the part go is impossible to avoid — it is what frees the part from the block — and
    // the only question the sequence has to answer is whether anything is cut *after* it. So the
    // last row is allowed to leave the part unheld when it is the plan's own release cut; every
    // other unheld row, and any row after one, is the fault this pass exists to name. Without this
    // distinction every two-sided program would read `cannot hold` on its parting cut alone, which
    // is how a real check gets switched off (t_826d6498).
    let release_at_end = first_unheld.as_ref().is_some_and(|id| {
        ops.iter().rfind(|o| o.state == "proposed").is_some_and(|op| {
            &op.spec.id == id
                && is_intentional_release_op(op)
                && rows.last().is_some_and(|row| !row.held)
        })
    }) && rows.iter().rev().skip(1).all(|r| r.held);
    // What held the part before the parting cut, for the sentence: an empty head (a one-row program
    // whose only row is the release) is not a hold, so it reads zero rather than infinity.
    let head: Vec<&crate::schema::cam_plan::CamPlanHoldRowView> = rows.iter().rev().skip(1).collect();
    let head_bridge = if head.is_empty() { 0.0 } else { head.iter().map(|r| r.bridge_mm).fold(f64::INFINITY, f64::min) };
    let head_ligament = if head.is_empty() { 0.0 } else { head.iter().map(|r| r.ligament_mm2).fold(f64::INFINITY, f64::min) };
    let (status, words) = match &first_unheld {
        None => (
            "held".to_string(),
            format!(
                "every row leaves the part attached: the narrowest bridge it is ever down to is {worst_width:.2} mm through {worst_area:.1} mm² of ligament. This plan is held to {}",
                limits.words()
            ),
        ),
        Some(id) if release_at_end => (
            "released at the end".to_string(),
            format!(
                "every row but the last leaves the part attached; `{id}` is the program's own release cut and it lets the part go, which is what the last row of a program is for. The narrowest bridge before it is {head_bridge:.2} mm through {head_ligament:.1} mm² of ligament, against {} — nothing is cut after the release, so no operation runs on a free part",
                limits.words()
            ),
        ),
        Some(id) => (
            "cannot hold".to_string(),
            format!(
                "**`{id}` is the row that lets the part go.** After it the widest surviving bridge is {worst_width:.2} mm through {worst_area:.1} mm² of ligament; this plan is held to {} — every row after it cuts a part that is no longer attached to the blank. Add or widen the holding tabs (or declare the hold this job really has under `hold`) before cutting it",
                limits.words()
            ),
        ),
    };
    Some(crate::schema::cam_plan::CamPlanHoldView {
        min_bridge_mm: limits.min_bridge_mm,
        min_area_mm2: limits.min_area_mm2,
        status,
        rows,
        first_unheld,
        words,
    })
}

/// **Record which rough each finishing pass follows**, on the rows themselves.
///
/// The planner builds a finish as a second row over the same loops as the pocket it follows; the
/// target carries no back-pointer, so it is read from the rows here: a `Finish` row pairs with the
/// last `Pocket` row over the same loops ahead of it. Nothing is moved — the link only says the two
/// may not be separated, which the run-order pass then honours.
fn link_pairs(ops: &mut [PlanOp]) {
    for at in 0..ops.len() {
        if ops[at].spec.after.is_some() {
            continue;
        }
        let Target::Finish { loops, .. } = &ops[at].target else { continue };
        let loops = loops.clone();
        let anchor = ops[..at]
            .iter()
            .rposition(|o| matches!(&o.target, Target::Pocket { loops: l, .. } if *l == loops));
        if let Some(anchor) = anchor {
            let id = ops[anchor].spec.id.clone();
            ops[at].spec.after = Some(id);
        }
    }
}

/// **Group the proposal's rows one block per cutter**, and prove the order before taking it.
///
/// The rows that are still proposals may move among themselves; a row the job already holds keeps
/// its place in the program, so a proposal never jumps a row the operator can see. The proof is
/// [`sequence::sequence_with`]'s: every row must meet the same material it was planned to meet.
fn plan_order(
    job: &CamJob,
    body: Option<&ModelBody>,
    ops: &mut [PlanOp],
    pinned: bool,
    held_stock: &StockModel,
) -> CamPlanOrderView {
    let rows: Vec<sequence::Row> = ops
        .iter()
        .map(|o| sequence::Row {
            id: o.spec.id.clone(),
            tool: o.spec.tool.unwrap_or_default(),
            member_faces: o.spec.member_faces.clone(),
            after: o.spec.after.as_ref().and_then(|a| ops.iter().position(|p| &p.spec.id == a)),
            // The planner already knows which row releases the part — it is the feature it planned
            // as the outline — so the sequencer need not read the operation back to find it.
            release: matches!(o.target, Target::Outline { .. }),
            deburr: o.spec.op.trim().eq_ignore_ascii_case("deburr"),
        })
        .collect();
    let movable: Vec<bool> = ops.iter().map(|o| o.state == "proposed").collect();
    let advance = |stock: &mut StockModel, i: usize| {
        let op = &ops[i];
        if !job.is_rotary() || movable[i] {
            take_target(stock, job, body, &op.target, &op.motion, op.tool_diameter, op.spec.tool);
        }
    };
    let pass = if job.is_rotary() {
        let roles = ops.iter().map(|op| {
            sequence::rotary_role(&op.spec.op, crate::cmd::cam::job::is_outside_contour_in_job(job, &op.spec, None))
        }).collect();
        sequence::sequence_from(&rows, held_stock, advance, &movable, roles)
    } else {
        sequence::sequence_with(&rows, job.stock_envelope(), advance, &movable)
    };
    // Take the pass's order, by id: the permutation is a permutation, so every row is still here.
    if pass.moved {
        let mut taken: Vec<Option<PlanOp>> = ops.iter().map(|_| None).collect();
        for (position, id) in pass.after.iter().enumerate() {
            if let Some(at) = ops.iter().position(|o| &o.spec.id == id)
                && let Some(slot) = taken.get_mut(position)
                && let Some(op) = ops.get(at)
            {
                *slot = Some(op.clone());
            }
        }
        if taken.iter().all(Option::is_some) {
            for (slot, op) in ops.iter_mut().zip(taken) {
                if let Some(op) = op {
                    *slot = op;
                }
            }
        }
    }
    crate::cmd::cam::order::view_of(&pass, pinned, false, job.is_rotary())
}

/// The job as one setup sees it.
///
/// Side A is the job itself, untouched: a one-setup job plans through this function and gets the
/// same numbers it always did. A later setup is the same job with its face, its loops and its
/// region read off the part **as that setup leaves it** — for side B, the body turned over in the
/// job's own frame, so the face that was on the plate is now on top and the loops come back in the
/// second program's coordinates. The stock frame, rack, material and clearance are the job's: only
/// the face it is looking at changes.
fn plan_view_of(
    s: &Session,
    job: &CamJob,
    site: u8,
    face: Option<u64>,
    cmd: &'static str,
) -> Result<(CamJob, Option<solidcraft_doc::ModelBody>)> {
    if site == 0 && !job.is_rotary() {
        return Ok((job.clone(), None));
    }
    let body = body_for_setup(s, job, site, cmd)?;
    let area = operation_area_on(&body, job, face, cmd)?;
    let mut view = job.clone();
    view.face = area.index;
    view.face_z = area.z;
    view.region = area.region;
    view.outer = area.outer;
    view.loops = area.loops;
    Ok((view, Some(body)))
}

/// A job replanned with more tools, read through the setup whose face was already resolved: the
/// second pass is the same part with one more pocket, so its geometry is the first pass's.
fn widened_job(widened: &CamJob, view: &CamJob, site: u8) -> CamJob {
    let mut out = widened.clone();
    if site != 0 || widened.is_rotary() {
        out.face = view.face;
        out.face_z = view.face_z;
        out.region = view.region.clone();
        out.outer = view.outer.clone();
        out.loops = view.loops.clone();
    }
    out
}

/// The rows of a later setup, marked as its own.
///
/// Every operation belongs to one setup, and its id names it across the whole job: a plan of side
/// B that proposed `plan-1-face` while side A already holds that id would be refused at acceptance
/// ("the job already holds an operation called …"), and worse, a plan accepted into the wrong
/// program would cut side B's release in side A's frame. So the rows carry `setup` and an id
/// prefixed with the setup's letter, and side A's plan is left exactly as it was.
/// All operation IDs already claimed by committed or declined operations in `job`.
fn reserved_job_ids(job: &CamJob) -> std::collections::HashSet<String> {
    job.setup
        .operations
        .iter()
        .map(|o| o.id.clone())
        .chain(job.declined_ids.iter().cloned())
        .collect()
}

/// Allocate `base` if free in `reserved`, otherwise `base-2`, `base-3`, ... and insert it into `reserved`.
fn allocate_unique_id(base: &str, reserved: &mut std::collections::HashSet<String>) -> String {
    if !reserved.contains(base) {
        let out = base.to_string();
        reserved.insert(out.clone());
        return out;
    }
    let mut n = 2usize;
    loop {
        let cand = format!("{base}-{n}");
        if !reserved.contains(&cand) {
            reserved.insert(cand.clone());
            return cand;
        }
        n += 1;
    }
}

fn stamped(mut pass: Attempt, site: u8, job: &CamJob) -> Attempt {
    let mut reserved = reserved_job_ids(job);
    let letter = char::from(b'a' + site.min(25));
    let mut renamed: Vec<(String, String)> = Vec::new();
    let mut rename_map: std::collections::HashMap<String, String> = std::collections::HashMap::new();
    for op in &mut pass.ops {
        let old = op.spec.id.clone();
        let mut new_id = if site == 0 {
            old.clone()
        } else {
            op.spec.setup = site;
            format!("{letter}-{old}")
        };
        if site > 0 {
            op.spec.id = new_id.clone();
            // **The row's state is what it is once the setup is on it.** Re-read against the
            // setup-local `job` view and `pass.held_stock` so complementary committed cuts survive
            // stamping and Side B regions are NEVER double-mirrored (R26-P0-04 & R26-P1-02)!
            op.state = state_of_with_stock(job, &op.spec, Some(&pass.held_stock), true);
        }
        // R24-P1-04 & R25-P1-01: Never emit a `"proposed"` operation whose generated ID collides
        // with an existing committed, declined, or earlier proposed operation ID.
        if op.state == "proposed" {
            new_id = allocate_unique_id(&new_id, &mut reserved);
        }
        op.spec.id = new_id.clone();
        if new_id != old {
            rename_map.insert(old.clone(), new_id.clone());
            renamed.push((old, new_id));
        }
    }
    if rename_map.is_empty() {
        return pass;
    }
    // R12-P0-02: Remap finish-parent and sequencing back-references so stamped finishing rows
    // still point to their renamed roughing pass (`b-plan-1-pocket`, not `plan-1-pocket`).
    for op in &mut pass.ops {
        if let Some(ref mut parent) = op.finishes
            && let Some(new_parent) = rename_map.get(parent.as_str())
        {
            *parent = new_parent.clone();
        }
        if let Some(ref mut after) = op.spec.after
            && let Some(new_after) = rename_map.get(after.as_str())
        {
            *after = new_after.clone();
        }
    }
    // R15-P1-04: Remap level-ledger operation references (`pass.levels[*].operation`) so
    // `cam.plan.accept` matches setup-prefixed IDs (`b-plan-3-pocket`) while leaving pre-existing
    // committed operation references untouched.
    for level in &mut pass.levels {
        if let Some(ref mut op_id) = level.operation
            && let Some(new_id) = rename_map.get(op_id.as_str())
        {
            *op_id = new_id.clone();
        }
    }
    // **The rows a skip names are this setup's rows, so they carry this setup's ids.** A skip is
    // written while the pass is planned, before the letter goes on — so "the hole is cleared by
    // `plan-4-pocket`" would send the operator to side A's row of that name, which never touches
    // the spot. Rename the mentions with the rows they mean, longest first so `plan-4-pocket` does
    // not eat `plan-4-pocket-finish`.
    renamed.sort_by_key(|(old, _)| std::cmp::Reverse(old.len()));
    for skip in &mut pass.skipped {
        for (old, new) in &renamed {
            if skip.why.contains(old.as_str()) {
                skip.why = skip.why.replace(old.as_str(), new);
            }
            if skip.feature.contains(old.as_str()) {
                skip.feature = skip.feature.replace(old.as_str(), new);
            }
        }
    }
    pass
}

/// **A groove the plan engraved**, as the phases after this one read it: the loop it follows, the
/// region its cone covers, and the row that cuts it.
///
/// The level reader consults this list: the floor of a modelled groove is an up-facing face of the
/// part like any other shelf, and it used to be read as a level nothing in the rack could clear —
/// the same groove, declined twice in two vocabularies. A level whose ground lies inside an
/// engraved region is the bottom of a groove the program already cuts, and says so.
pub(crate) struct Engraved {
    /// The face loop the engraving follows, by ordinal (counting from 1).
    pub ordinal: u64,
    /// The groove's mouth — its band at the surface — in the stock frame.
    pub region: Region,
    /// The row that cuts it, so a level or a skip can name it.
    pub row: String,
}

/// **A modelled groove the engraving phase could not take**, with the words it was refused in.
///
/// Its floor is still an up-facing face the level reader finds, and the level reader must not
/// decline that floor a second time in the pocket pass's vocabulary ("nothing in the rack can
/// clear it: T1 is wider than the level's 0.00 mm half-width") when the plan already knows what
/// the feature is and what would cut it.
pub(crate) struct Refused {
    /// The face loop the groove is stated by, by ordinal.
    pub ordinal: u64,
    /// The groove's mouth, mm in the stock frame.
    pub region: Region,
    /// The engraving phase's own refusal, verbatim.
    pub why: String,
}

/// **A modelled countersink, read from the design's own cone.**
///
/// The operator's bracket carries two Ø4.0 mouths on its underside, each running down a 90° wall
/// to a Ø2.2 hole: `sol.craft eval` counts the walls as `cone` faces, so the geometry has always
/// been in the design. The planner read the mouth as a *round hole* — `circle_of` claims it, and
/// the Ø4.0 it measures is the mouth at the surface — and then planned a bore of that size through
/// the plate: a Ø4.0 cylinder cut through a 2 mm plate whose drawing says Ø2.2 below the
/// countersink. The countersink and the hole it belongs to were both destroyed by a row the check
/// passed, because a bored row is only ever judged at its own centre line.
///
/// What makes the mouth a countersink rather than a hole is in the design, and this is the record
/// of it: a **cone face**, coaxial with the mouth, standing on the machined face, whose radius at
/// that face is the loop's own. Everything a spot-drill row needs follows from it —
///
/// * the wall's **half angle**, which is the shape of cutter the drawing calls for;
/// * the **bore it runs into** (the same axis's cylinder below the wall), and so the wall's depth;
/// * the **plunge**: a cutter of the wall's own angle has its tip on the cone's apex, so the tool
///   travels `mouth_r / tan(half)` below the machined face — a number the geometry states, never
///   one the operator types.
///
/// The fields below are the record's whole derivation, printed by the row's words; some are read
/// only through the row's texts, so the struct keeps them even where the compiler sees no read.
#[allow(dead_code)]
pub(crate) struct Countersink {
    /// The face loop the mouth is drawn by, by ordinal (counting from 1).
    pub ordinal: u64,
    /// The design's face number for the wall, in the body this setup machines.
    pub face: u64,
    /// Centre of the mouth, mm in the stock frame.
    pub centre: P2,
    /// The mouth's radius at the machined face, mm.
    pub mouth_r: f64,
    /// The radius of the bore the wall runs into, mm.
    pub neck_r: f64,
    /// The wall's half angle from the hole's axis, degrees.
    pub half_deg: f64,
    /// How far the row drives the cutter's tip below the machined face, mm: the cone's apex
    /// (`mouth_r / tan(half)`) when the bit's waist spans the mouth in one plunge, and the bore's
    /// rim — the inner lap's depth — when the mouth is orbited.
    pub plunge_mm: f64,
    /// How deep the wall itself runs, face to bore, mm: `(mouth_r − neck_r) / tan(half)`.
    pub wall_mm: f64,
    /// The row that spots it, when a mounted cutter of the wall's angle could be planned.
    pub row: Option<String>,
}

/// How far a mounted cutter's half angle may be from the wall's, degrees. A countersink's wall and
/// its cutter are the same cone; half a degree is the most a spot drill's own manufacture is
/// specified to, and anything further cuts a step either at the mouth or at the bore.
const CSINK_ANGLE_TOL_DEG: f64 = 0.5;
/// How far a design cone's axis may stand from the mouth loop's centre, mm — a coaxial feature's
/// own tolerance, not the mesh's.
const CSINK_COAXIAL_MM: f64 = 0.05;

/// **The face's countersunk holes, spot-drilled from the design's own cone.**
///
/// Walks the machined face's round holes and asks the design, through [`Countersink`], whether the
/// loop is the mouth of a cone rather than the mouth of a hole. A loop that is a countersink is
/// answered here in every case — as a row when the rack holds a cutter of the wall's own angle
/// with the reach to make it, and as a refusal naming that cutter when it does not — so the round
/// pass below never sees it and cannot plan a Ø4.0 bore through a Ø2.2 hole.
///
/// The row is a `drill`: a spot drill's whole cut is one plunge on the hole's axis, its flank
/// standing on the wall the drawing states. The `depth` it carries is not a preference — it is the
/// cone's own apex depth, and `cam.verify` judges the plunge against the design's cone wall.
fn countersink_rows(
    job: &CamJob,
    body_of_setup: Option<&solidcraft_doc::ModelBody>,
    surface: Option<&PartSurface>,
    stock: &mut StockModel,
    ops: &mut Vec<PlanOp>,
    skipped: &mut Vec<PlanSkip>,
    site: u8,
    cmd: &'static str,
) -> Vec<Countersink> {
    let Some(body) = body_of_setup else { return Vec::new() };
    // **The mouth's own plane, in the body's coordinates** — the blank's top (`frame.top`, a model
    // z) plus the face's own height below it (`face_z`, negative in the stock frame, whose zero is
    // the blank's top). It is *not* the blank's top: a blank left proud of the part's face by a
    // facing allowance (the operator's lid carries 0.50 mm) puts the blank's top plane above the
    // face the mouth is drawn on, so a cone measured there is wider than the mouth by
    // `allowance · tan(half)` — on the lid 3.80 mm against a 3.30 mm loop — and every mouth fell
    // out of this branch with no row and no word ("no cone of this radius").
    let face_z = job.frame.top + job.face_z;
    let tol = (body.body.size() * 2e-3).max(1e-9);
    let Ok(faces) = body.body.faces(tol) else { return Vec::new() };
    // Diagnostic (`t_5fc2fb23`): with `SC_CSINK_PROBE` set, every cone face of the body and every
    // loop of the machined face is reported with its own measurements, so a mouth the plan
    // ignores can be read against the cone the design states instead of guessed at.
    if std::env::var_os("SC_CSINK_PROBE").is_some() {
        eprintln!(
            "CSINK frame: top {} face_z {} centre ({}, {})",
            job.frame.top, job.face_z, job.frame.centre.x, job.frame.centre.y
        );
        for f in &faces {
            if let Some(solidcraft_kernel::FaceSurface::Cone { apex, axis, half_angle }) =
                solidcraft_kernel::face_surface(&body.body, f.index)
            {
                eprintln!(
                    "CSINK cone: face {} apex ({}, {}, {}) axis_z {} half_deg {}",
                    f.index,
                    apex.x,
                    apex.y,
                    apex.z,
                    axis.vec().z,
                    half_angle.to_degrees()
                );
            }
        }
    }
    let mut found: Vec<Countersink> = Vec::new();
    let adjacency = body.body.edge_faces_and_points();
    for index in 0..job.loops.len() {
        let ordinal = index as u64 + 1;
        if std::env::var_os("SC_CSINK_PROBE").is_some() {
            let points = job.loops.loop_at(index);
            let circle = points.and_then(circle_of);
            let dia = circle.map_or(f64::NAN, |h| h.diameter);
            let cen = circle.map_or(P2::new(0.0, 0.0), |h| h.centre);
            eprintln!(
                "CSINK loop {} centre ({}, {}) dia {} is_hole {} depth {} area {} pts {}",
                ordinal,
                cen.x,
                cen.y,
                dia,
                job.loops.is_hole(index),
                job.loops.depth(index),
                job.loops.area(index),
                points.map_or(0, <[P2]>::len)
            );
        }
        if !job.loops.is_hole(index) {
            continue;
        }
        let Some(points) = job.loops.loop_at(index) else { continue };
        let Some(hole) = circle_of(points) else { continue };
        let centre = P2::new(hole.centre.x, hole.centre.y);
        let mouth_r = hole.diameter / 2.0;
        // The design's own cone, coaxial with this mouth and crossing this face at the mouth's
        // radius. Every other cone face on a part is a fillet or a rounded edge with a different
        // centre or a different radius where it meets this plane, and both tests are needed:
        // the bracket alone carries eighteen 45° cones.
        let mut cone: Option<(u64, f64)> = None;
        for f in &faces {
            let Some(surface) = solidcraft_kernel::face_surface(&body.body, f.index) else { continue };
            let solidcraft_kernel::FaceSurface::Cone { apex, axis, half_angle } = surface else { continue };
            if axis.vec().z.abs() < 0.999 {
                continue;
            }
            if ((apex.x - job.frame.centre.x - centre.x).powi(2) + (apex.y - job.frame.centre.y - centre.y).powi(2)).sqrt() > CSINK_COAXIAL_MM {
                continue;
            }
            let dist = apex.z - face_z;
            // The cone has to **descend into the material**: its apex stands below the machined
            // face, so walking away from the face widens it. A cone whose apex is above the face
            // is a boss standing out of the part, not a mouth cut into it.
            if dist >= -1e-6 {
                continue;
            }
            let r_at_face = dist.abs() * half_angle.tan();
            if (r_at_face - mouth_r).abs() > CSINK_COAXIAL_MM.max(mouth_r * 0.02) {
                continue;
            }
            cone = Some((f.index as u64, half_angle.to_degrees()));
            break;
        }
        let Some((face, half_deg)) = cone else { continue };
        let half = half_deg.to_radians();
        let tan = half.tan();
        if !(tan.is_finite() && tan > 1e-6) {
            continue;
        }
        // **The bore the wall runs into.** Same axis, cylindrical, narrower than the mouth: that is
        // the hole the countersink belongs to, and its radius is where the wall's own extent ends.
        let neck_r = faces
            .iter()
            .filter(|f| adjacency.iter().any(|(ids, _)| ids.contains(&(face as u32)) && ids.contains(&(f.index as u32))))
            .filter_map(|f| match solidcraft_kernel::face_surface(&body.body, f.index) {
                Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius }) => {
                    if axis.vec().z.abs() < 0.999 || radius >= mouth_r - 1e-9 {
                        return None;
                    }
                    let off = ((origin.x - job.frame.centre.x - centre.x).powi(2) + (origin.y - job.frame.centre.y - centre.y).powi(2)).sqrt();
                    (off <= CSINK_COAXIAL_MM).then_some(radius)
                }
                _ => None,
            })
            .fold(None::<f64>, |best, r| Some(best.map_or(r, |b: f64| b.max(r))));
        let Some(neck_r) = neck_r else {
            skipped.push(PlanSkip {
                depth_mm: None,
                feature: format!("the {} countersink on loop {ordinal}", dia_word(2.0 * mouth_r)),
                why: format!(
                    "the design carries a {half_deg:.1}° cone face standing on this mouth (face {face}), but no cylinder of its own axis below it: a countersink opens into the hole it is cut for, and without that wall there is nothing to measure the wall's depth from"
                ),
                ..PlanSkip::plain()
            });
            found.push(Countersink {
                ordinal,
                face,
                centre,
                mouth_r,
                neck_r: 0.0,
                half_deg,
                plunge_mm: 0.0,
                wall_mm: 0.0,
                row: None,
            });
            continue;
        };
        let wall_mm = (mouth_r - neck_r) / tan;
        // **The ground the design keeps under the cone** (t_1476cc81). The orbit's laps are priced
        // from the face's mouth ring, where the design's wall ends on the bore it was cut for. A
        // mouth that opens *inside a recess* — the board bracket's countersink sits on its Ø9.4
        // counterbore's mouth — has a second floor under the cone, and a lap priced only from the
        // mouth's ring drives its tip past it into ground the design keeps. Read once here, on a
        // ring just inside the neck, through the whole-mouth test the neck's own floor uses.
        let under = surface.and_then(|surf| ground_under_neck(surf, job, centre, neck_r));
        // **The plunge a cutter of this wall's angle makes.** A bit whose waist spans the mouth
        // drives its tip to the cone's apex, `mouth_r / tan` down. A bit narrower than the mouth
        // cannot open it in one plunge at all; it is **orbited**, and the deepest tip then stops
        // at the wall's own floor — the rim of the bore under it — rather than at the virtual apex,
        // `(mouth_r − neck_r) / tan` down. Both numbers are the geometry's, not the operator's.
        let plunge_mm = mouth_r / tan;
        if !(wall_mm > 1e-6) {
            continue;
        }
        // **The cutter the drawing calls for.** A countersink's wall and its cutter are the same
        // cone: the flank angle has to be the wall's, and the bit's reach has to take its tip to
        // the depth that lap or plunge needs. Candidate cutters are ranked with the ones that
        // plunge first (fewest moves), then the narrowest. A chamfer tool whose widest cutting
        // diameter nobody stated is not guessed at: it is named, because that number decides
        // whether a mouth is plunged or orbited.
        let mut unmeasured: Vec<String> = Vec::new();
        let mut floored: Vec<f64> = Vec::new();
        let mut candidates: Vec<(&JobTool, bool, f64)> = Vec::new();
        for t in &job.tools {
            if !(t.shape == "chamfer" && t.tool.is_cone()) {
                continue;
            }
            let Some(h) = t.tool.half_angle() else { continue };
            if (h.to_degrees() - half_deg).abs() > CSINK_ANGLE_TOL_DEG {
                continue;
            }
            if !t.tool.diameter.is_finite() || t.tool.diameter <= 0.0 {
                unmeasured.push(format!("T{} states no widest cutting diameter", t.number));
                continue;
            }
            let single = 2.0 * mouth_r <= t.tool.diameter + 1e-9;
            let deepest = if single {
                (mouth_r - t.tool.tip_radius()).max(0.0) / tan
            } else {
                match cam_core::ops::orbit::laps(&t.tool, 2.0 * mouth_r, Some(neck_r), t.settings.stepover) {
                    Ok(ladder) => ladder.deepest,
                    Err(_) => continue,
                }
            };
            if t.tool.flute_length + 1e-9 < deepest {
                continue;
            }
            // **The floor the design keeps under the cone** (t_1476cc81). A mouth that opens inside
            // a recess has two floors to respect: the face's mouth ring and the recess floor under
            // the cone. A cutter whose tip has to go below that floor to bring its flank out to the
            // mouth's rim is not a cutter for this mouth — orbited there it takes the recess's floor
            // away, and `cam.verify` charges every cell of it as a gouge. Remembered rather than
            // dropped silently: the refusal below owes the operator the number that bars it.
            if let Some(under) = under
                && deepest - job.face_z > under + 1e-6
            {
                floored.push(deepest - job.face_z);
                continue;
            }
            candidates.push((t, single, deepest));
        }
        candidates.sort_by(|a, b| match (a.1, b.1) {
            (true, false) => std::cmp::Ordering::Less,
            (false, true) => std::cmp::Ordering::Greater,
            _ => a.0.tool.diameter.total_cmp(&b.0.tool.diameter),
        });
        let spot = candidates.first().copied();
        let feature = format!(
            "the {:.0}° countersink at ({:.2}, {:.2}) — {} mouth down to {} at {:.2} mm deep",
            2.0 * half_deg,
            centre.x + job.frame.centre.x,
            centre.y + job.frame.centre.y,
            dia_word(2.0 * mouth_r),
            dia_word(2.0 * neck_r),
            wall_mm
        );
        let Some((tool, single, commanded)) = spot else {
            let engravers: Vec<String> = job
                .tools
                .iter()
                .filter(|t| t.tool.is_cone() && t.shape != "chamfer")
                .filter_map(|t| t.tool.half_angle().map(|h| format!("T{} is a {:.1}° {}", t.number, 2.0 * h.to_degrees(), t.shape)))
                .collect();
            let cutter_words = if engravers.is_empty() {
                String::new()
            } else {
                format!("; {}", engravers.join(", "))
            };
            let unmeasured_words = if unmeasured.is_empty() {
                String::new()
            } else {
                format!(" ({})", unmeasured.join("; "))
            };
            // **Why a mounted cutter of the wall's angle was turned away** (t_1476cc81): the mouth
            // opens inside a recess, and every one of them would have taken the recess's floor away
            // to bring its flank out to the mouth's rim. Said before the rest of the refusal so the
            // operator reads the floor first — the sentence below then names the cutter that fits.
            let angle_val = 2.0 * half_deg;
            let recess_words = match under {
                Some(under) if !floored.is_empty() => {
                    let blocked = floored.iter().copied().fold(f64::INFINITY, f64::min);
                    let excess = blocked - under;
                    let lip = mouth_r - neck_r;
                    format!(
                        "the mouth opens inside a recess, and the design's wall runs through the ground it stands over: a {angle_val:.0}° flank laid across the whole lip brings its tip {blocked:.2} mm below the machined face, and the floor the design keeps under it stands only {under:.2} mm down — {excess:.2} mm of ground, taken out from under the recess if it orbits there. A cutter narrow enough to stop on that floor would leave the cone's shoulder standing, because the lip is {lip:.2} mm wide and its flank has to span all of it. Widen the recess so its floor stands {blocked:.2} mm down, or model the lip as a chamfer cut from above. "
                    )
                }
                _ => String::new(),
            };
            // **The advice that follows the refusal.** On an open mouth it is the plunge/orbit
            // route that works, told in the operator's terms. On a mouth inside a recess that same
            // route *is* the gouge — a cutter wide enough to span the lip is spotted at the cone's
            // apex, and the apex is under the floor — so it must not be offered here (t_1476cc81).
            let advice = if recess_words.is_empty() {
                format!(
                    "It takes a cutter of the wall's own angle: mount a {angle_val:.0}° countersink or spot drill (`kind: \"chamfer\"`, `tip_angle: {angle_val:.0}`) at least {mouth} across with {flute:.2} mm of flute, and the plan spots this mouth in one plunge {plunge:.2} mm below the face — the tip runs on the cone's own apex. A narrower bit of the same angle is orbited round the mouth in laps instead, and its flute must reach the deepest lap of that ladder: half its widest diameter less its tip flat, which is the lap that grazes the rim, or {last:.2} mm where the last lap stops on the neck's own rim, whichever is deeper. Either way its widest cutting diameter must be stated before it is used",
                    mouth = dia_word(2.0 * mouth_r),
                    flute = plunge_mm,
                    plunge = plunge_mm,
                    last = wall_mm
                )
            } else {
                format!(
                    "No cutter of the wall's own angle opens it either: one wide enough to span the lip is spotted at the cone's apex, {plunge:.2} mm below the face and so below that floor, and one narrow enough to stop on the floor leaves the shoulder standing.",
                    plunge = plunge_mm
                )
            };
            skipped.push(PlanSkip {
                depth_mm: Some(wall_mm),
                feature: feature.clone(),
                why: format!(
                    "{recess_words}the loop is the mouth of a {angle_val:.0}° countersink the design models (face {face}: a cone from {mouth} at the machined face down to {neck} at {wall:.2} mm), and a flat pass cannot cut it — at every constant depth a mill's disc crosses the wall above it. {advice}{unmeasured_words}{cutter_words}",
                    mouth = dia_word(2.0 * mouth_r),
                    neck = dia_word(2.0 * neck_r),
                    wall = wall_mm,
                ),
                kind: "face",
                face: Some(face),
                area_mm2: Some(job.loops.area(index).abs()),
                ..PlanSkip::plain()
            });
            found.push(Countersink {
                ordinal,
                face,
                centre,
                mouth_r,
                neck_r,
                half_deg,
                plunge_mm,
                wall_mm,
                row: None,
            });
            continue;
        };
        let stock_depth = commanded - job.face_z;
        let id = format!("plan-{}-chamfer", ops.len() + 1);
        let spec = CamOperation {
            id: id.clone(),
            tool: Some(tool.number),
            // **The mouth this row owns, named by its loop.** `cam.plan.accept` plans the row
            // again through `cam.toolpath.add`'s arm, and that arm picks its holes by
            // `hole_diameter` across the whole face when the operation names no region: every
            // chamfer row then spotted every counter-sink on the face, so a part with two of them
            // got four plunges (two per row) in the posted program. Naming the loop narrows the
            // row to the mouth it was proposed for.
            region: Some(CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column: false, silhouette: false }),
            hole_diameter: Some((2.0 * mouth_r * 1000.0).round() / 1000.0),
            depth: Some(stock_depth),
            setup: site,
            ..planned_op("drill")
        };
        // **The laps, in the words the operator checks them by** — the mouth's own ladder, read
        // from the same function the arm that posts the row reads it from.
        let orbit_words = if single {
            String::new()
        } else {
            match cam_core::ops::orbit::laps(&tool.tool, 2.0 * mouth_r, Some(neck_r), tool.settings.stepover) {
                Ok(ladder) => format!(" — its mouth is wider than T{}'s waist, so it is orbited: {}", tool.number, cam_core::ops::orbit::words(&ladder)),
                Err(e) => format!(" — and it cannot be orbited: {e}"),
            }
        };
        let handed = if single {
            format!("T{} is driven {commanded:.2} mm below the machined face — its flank is the {:.0}° wall, its tip is on the cone's apex", tool.number, 2.0 * half_deg)
        } else {
            format!("T{} is orbited round the mouth: each lap's tip stops at the depth its flank stands on the {:.0}° wall, the outermost lap's widest circle grazes the mouth's rim at the face, and the last lap ends on the bore's own rim", tool.number, 2.0 * half_deg)
        };
        match measure(job, &spec, Some(&*stock), None, cmd) {
            Ok(m) => {
                let ring = region_of_loops(&job.loops, &[ordinal]);
                let surface_z = ring.as_ref().map_or(0.0, |r| stock.highest_surface_in(r));
                push_op(
                    ops,
                    stock,
                    job,
                    body_of_setup,
                    PlanOp {
                        alternatives: Vec::new(),
                        spec: spec.clone(),
                        target: Target::Drill {
                            loops: vec![ordinal],
                            holes: vec![Hole { centre, diameter: 2.0 * mouth_r }],
                            depth: stock_depth,
                            through: false,
                        },
                        surface: surface_z,
                        tool_source: "plan",
                        tool_name: tool.name.clone(),
                        tool_diameter: tool.tool.diameter,
                        rpm: m.settings.rpm.unwrap_or(0.0),
                        feed: m.settings.feed,
                        plunge: m.settings.plunge,
                        stepdown: m.settings.stepdown,
                        stepover: m.settings.stepover,
                        est_seconds: m.seconds,
                        passes: m.levels,
                        holes: vec![format!(
                            "{} @ ({:.2}, {:.2})",
                            dia_text(2.0 * mouth_r),
                            centre.x + job.frame.centre.x,
                            centre.y + job.frame.centre.y
                        )],
                        area: job.loops.area(index).abs(),
                        state: state_of(job, &spec),
                        advisory: Some(format!(
                            "{feature}: the design's own cone states the wall, and {handed}{orbit_words} — the depth is the geometry's, not a number the operator typed"
                        )),
                        estimated: false,
                        stage: "single",
                        leave: 0.0,
                        finishes: None,
                        coverage: m.coverage.clone(),
                        winner: m.winner.clone(),
                        motion: m.motion.clone(),
                    },
                );
                found.push(Countersink {
                    ordinal,
                    face,
                    centre,
                    mouth_r,
                    neck_r,
                    half_deg,
                    plunge_mm: commanded,
                    wall_mm,
                    row: Some(id),
                });
            }
            Err(e) => {
                skipped.push(PlanSkip {
                    depth_mm: Some(wall_mm),
                    feature: feature.clone(),
                    why: format!("the countersink is read from the design's own cone and the spot drill could not be planned: {e}"),
                    kind: "face",
                    face: Some(face),
                    area_mm2: Some(job.loops.area(index).abs()),
                    ..PlanSkip::plain()
                });
                found.push(Countersink {
                    ordinal,
                    face,
                    centre,
                    mouth_r,
                    neck_r,
                    half_deg,
                    plunge_mm,
                    wall_mm,
                    row: None,
                });
            }
        }
    }
    found
}

/// **The face's narrow grooves, engraved from the model's own loops.**
///
/// A part number cut into a face is geometry: the face carries hole loops narrower than any mill
/// in the rack can stand in — 0.12 to 0.52 mm across on the operator's bracket — and each is the
/// outer edge of a groove the drawing states. The pocket pass has no answer for one (a disc of any
/// mounted radius is wider than the groove, and it declined every glyph with "the widest, 3.175 mm,
/// refuses it"), and an engraving bit already in the rack was never eligible, because pocket
/// clearance is the only test that pass knows. So a cone follows the line itself: `engrave` cuts
/// the loop's own width, and the depth follows from the bit's point.
///
/// What makes a loop a groove, and not a feature the plan already has a row for:
///
/// * it is a hole loop of the machined face, not a boundary and not nested inside another;
/// * its own half-width is narrower than the **narrowest mill** in the rack can stand in — a loop
///   any mounted mill fits stays the pocket pass's, so this never takes a pocket away;
/// * it is not a circle (`circle_of`): a round opening is a drill's or a bore's, and the round
///   passes have already had it;
/// * the part puts a floor under it (`feature_floor`): a groove that opens out of the part is a
///   through opening, not a groove;
/// * a mounted **cone** has a point that fits inside the groove (`tip_radius < half-width`).
///
/// With no cone mounted the loop is left to the pocket pass's refusal, whose words name the tool
/// that would cut it — a plan that cannot engrave says so in the terms of the bit that can.
fn engrave_grooves(
    job: &CamJob,
    setup_body: Option<&solidcraft_doc::ModelBody>,
    surface: Option<&PartSurface>,
    part_map: Option<&cam_verify::Target>,
    stock: &mut StockModel,
    ops: &mut Vec<PlanOp>,
    skipped: &mut Vec<PlanSkip>,
    cmd: &'static str,
) -> (Vec<Engraved>, Vec<u64>, Vec<Refused>) {
    let loops = &job.loops;
    // The narrowest cutter in the rack that cuts sideways. A drill only plunges and a cone has no
    // waist to clear with, so neither is a mill: the question this answers is "could a clearing
    // pass ever stand in this loop?", and that is a question about mills alone.
    let narrowest = narrowest_mill(job);
    let cones: Vec<&JobTool> = job.tools.iter().filter(|t| t.tool.kind == cam_core::ToolType::Cone && t.tool.half_angle().is_some()).collect();
    let mut out: Vec<Engraved> = Vec::new();
    // The loops this phase answers for even when it could not engrave one: a groove whose cone
    // fails to plan is reported here, in the engraving's own words, rather than falling through to
    // the pocket pass and being called a pocket the rack is too wide for.
    let mut answered: Vec<u64> = Vec::new();
    // The grooves this phase refused, so a level reader finding their floors can say whose ground
    // it is instead of decline the same geometry in the pocket pass's words.
    let mut refused: Vec<Refused> = Vec::new();
    for index in 0..loops.len() {
        let ordinal = index as u64 + 1;
        if !loops.is_hole(index) || loops.depth(index) > 1 {
            continue;
        }
        let Some(points) = loops.loop_at(index) else { continue };
        let Some(centre) = loops.centroid(index) else { continue };
        let Some(region) = region_of_loops(&job.loops, &[ordinal]) else { continue };
        let inscribed = region.max_inscribed_point();
        let inner = inscribed.map_or(0., |(_, r)| r);
        if !(inner > 1e-9) || !(2.0 * inner < narrowest - 1e-9) {
            continue;
        }
        if circle_of(points).is_some() {
            continue;
        }
        let radius = points.iter().map(|p| p.dist(centre)).fold(0.0_f64, f64::max);
        // **The probe is a point inside the groove, not the loop's centroid.** An H or an S is not
        // convex: the area centroid of the band can fall outside the stroke, and a ray cast down
        // there reads the part's own underside (2.00 mm) instead of the groove's floor (0.10 mm) —
        // which then stated a groove 0.14 mm wide and 2 mm deep, and priced a cut four times the
        // model's depth. `max_inscribed_point` is inside the band by construction.
        let Some(probe_at) = inscribed.map(|(at, _)| at) else { continue };
        let Some(floor) = surface.and_then(|s| feature_floor(s, job, probe_at, radius)) else { continue };
        let blank_depth = floor.depth;
        // **The row cuts from the machined face, and the model states the floor from its own.** A
        // job that leaves a facing allowance puts the part's top 0.50 mm under the blank's top, so
        // `feature_floor`'s reading (depth from the blank, which is what a drill wants) is not this
        // groove's relief: subtracting the part's own highest point turns it into the millimetres
        // the cone actually travels below the face it cuts — 0.083 mm on the plate, where the blank
        // top reads 0.583 mm. Reading the allowance as groove depth made every shallow moulding look
        // like a channel six times deeper than the drawing states, and the cone was measured against
        // the wrong floor and refused.
        let root = surface.map_or(blank_depth, |s| {
            let relief = s.top() - (-blank_depth);
            if relief > 1e-6 { relief } else { blank_depth }
        });
        // **The bit whose point fills this groove, not merely one that fits inside it.** Any point
        // narrower than the groove can enter it, so "fits" alone is not a choice: a 60° point in a
        // 0.51 mm wide, 0.10 mm deep stroke reaches only 0.18 mm across at that floor and leaves
        // 0.17 mm of each wall standing, while a 132° point of the same tip reaches the wall. The
        // fit is measured where the model says the floor is, so a rack holding both takes the one
        // that cuts the drawing; the refusal below then speaks about the best of them.
        let Some(cone) = cones
            .iter()
            .filter(|t| t.tool.tip_radius() < inner - 1e-9)
            .min_by(|a, b| {
                let da = (a.tool.half_width_at(root).unwrap_or(f64::INFINITY) - inner).abs();
                let db = (b.tool.half_width_at(root).unwrap_or(f64::INFINITY) - inner).abs();
                da.total_cmp(&db).then(a.tool.tip_radius().total_cmp(&b.tool.tip_radius()))
            })
        else {
            // **A modelled groove with no cone to cut it is still a groove.** The pocket pass has
            // no answer for a loop no mill can stand in, and its words would offer a smaller mill
            // that cannot cut it either; so the refusal is written here, in the terms of the cutter
            // that would do it, and the groove's own floor is registered as answered-for — a level
            // reader that finds that floor then says whose ground it is rather than declining the
            // same geometry a second time, in a vocabulary that has no answer.
            let why = format!(
                "loop {ordinal} is a modelled groove {width:.3} mm across at its surface and no cutter in the rack can cut it: \
                 the narrowest mill is {narrowest}, wider than the groove, and the rack holds no engraving bit — mount one \
                 (`kind: \"engraving\"`, `tip_angle`, and a `tip_diameter` under {width:.3} mm), and the plan follows this loop \
                 with an `engrave` row",
                width = 2.0 * inner,
                narrowest = dia_word(narrowest),
            );
            skipped.push(PlanSkip {
                depth_mm: Some(root),
                feature: format!("loop {ordinal}, a modelled groove {:.3} mm across", 2.0 * inner),
                why: why.clone(),
                ..PlanSkip::plain()
            });
            refused.push(Refused { ordinal, region: region.clone(), why });
            answered.push(ordinal);
            continue;
        };
        // **A groove the cone cannot fill is not an engraving.** At the model's own floor the cone
        // is `tip_radius + depth·tan(α/2)` wide; a groove whose drawn half-width is not that (a
        // wide shallow channel with near-vertical walls, which a cone reaches only by cutting far
        // past the wall, or with a wafer of its floor left standing) needs a different cutter, and
        // the row says which. Within the residual tolerance the discrepancy *is* the V-wall the
        // model cannot state, and the cut meets the drawing at the surface and at the floor.
        let predicted = cone.tool.half_width_at(root).unwrap_or(0.0);
        if root > 1e-9 && (predicted - inner).abs() > crate::cmd::cam_coverage::RESIDUAL_TOL_MM {
            let what = if predicted < inner {
                format!(
                    "a cone of this point is only {:.3} mm across where it reaches that floor, leaving {:.3} mm of the groove's \
                     half-width standing each side down to it: it wants a mill of about {:.3} mm (the rack's narrowest is {}) \
                     with a flat bottom, or a point steep enough that the cone reaches the wall at the floor",
                    2.0 * predicted,
                    inner - predicted,
                    2.0 * inner,
                    dia_word(narrowest),
                )
            } else {
                format!(
                    "a cone of this point is {:.3} mm across where it reaches that floor — {:.3} mm wider than the groove's own \
                     half-width — so reaching the floor would cut away the wall above it: the groove needs a mill of about \
                     {:.3} mm with a flat bottom",
                    2.0 * predicted,
                    predicted - inner,
                    2.0 * inner,
                )
            };
            let why = format!("loop {ordinal} is a modelled groove {:.3} mm across and {root:.3} mm deep — narrower than any mill in the rack can stand in — and the rack's cone cannot fill it: {what}", 2.0 * inner);
            skipped.push(PlanSkip {
                depth_mm: Some(root),
                feature: format!("loop {ordinal}, a modelled groove {:.3} mm across", 2.0 * inner),
                why: why.clone(),
                ..PlanSkip::plain()
            });
            refused.push(Refused { ordinal, region: region.clone(), why });
            answered.push(ordinal);
            continue;
        }
        // **The model's own line is the width**, with a practical minimum engraving depth floor
        // (`MIN_ENGRAVE_DEPTH_MM = 0.08 mm`) when the modelled groove floor (`root`) is itself at
        // least that deep: when a font's thin stroke is barely wider than the V-bit's tip flat
        // (e.g. 0.139 mm stroke with a 0.1016 mm tip), pure width-derived depth drops to ~0.032 mm
        // — too shallow for real stock flatness / Z-zero variance, so thin letters cut air while
        // wider strokes cut normally. Never exceeds the model's own groove floor `root`.
        const MIN_ENGRAVE_DEPTH_MM: f64 = 0.08;
        let mut width = 2.0 * inner;
        let Some(raw_depth) = cone.tool.depth_for_width(width) else {
            continue;
        };
        if raw_depth < MIN_ENGRAVE_DEPTH_MM && root >= MIN_ENGRAVE_DEPTH_MM {
            if let Some(hw) = cone.tool.half_width_at(MIN_ENGRAVE_DEPTH_MM.min(root)) {
                let floored = 2.0 * hw;
                if floored <= cone.tool.diameter + 1e-9 && cone.tool.depth_for_width(floored).is_some() {
                    width = floored;
                }
            }
        }
        let id = format!("plan-{}-engrave", ops.len() + 1);
        let spec = CamOperation {
            id: id.clone(),
            tool: Some(cone.number),
            region: Some(CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column: false, silhouette: false }),
            width: Some(width),
            ..planned_op("engrave")
        };
        match measure(job, &spec, Some(&*stock), part_map, cmd) {
            Ok(m) => {
                let depth = cone.tool.depth_for_width(width).unwrap_or(0.0);
                let angle = cone.tool.tip_angle.map_or_else(|| "unstated".to_string(), |a| format!("{a:.1}°"));
                let modelled = if (root - depth).abs() <= f64::EPSILON.max(0.01) {
                    format!("the model's own groove floor is {root:.3} mm below it, and the cone reaches that floor")
                } else if root > depth {
                    format!(
                        "the model's own groove floor is {root:.3} mm below it and the cone reaches {depth:.3} mm, so the last {left:.3} mm of the groove's floor is left standing — inside the {tol:.2} mm every row is held to",
                        left = root - depth,
                        tol = crate::cmd::cam_coverage::RESIDUAL_TOL_MM
                    )
                } else {
                    format!(
                        "the cone reaches {depth:.3} mm at this width, past the model's own groove floor at {root:.3} mm — the groove's own floor is what the model states, and the cone stops where the loop's width says"
                    )
                };
                let surface_z = region_of_loops(&job.loops, &[ordinal]).map_or(0.0, |r| stock.highest_surface_in(&r));
                if std::env::var_os("SC_CAM_ENGRAVE_DEBUG").is_some() {
                    eprintln!(
                        "GROOVE loop {ordinal} area {:.3} inner {inner:.3} floor {root:.3} width {width:.3} depth {depth:.3} face_z {:.3} part_top {:.3} probe ({:.3},{:.3})",
                        loops.area(index),
                        job.face_z,
                        surface.map_or(0.0, |s| s.top()),
                        probe_at.x,
                        probe_at.y,
                    );
                }
                push_op(
                    ops,
                    stock,
                    job,
                    setup_body,
                    PlanOp {
                        alternatives: Vec::new(),
                        spec: spec.clone(),
                        target: Target::Engrave { loops: vec![ordinal], area: loops.area(index), width, depth },
                        surface: surface_z,
                        tool_source: "plan",
                        tool_name: cone.name.clone(),
                        tool_diameter: cone.tool.diameter,
                        rpm: m.settings.rpm.unwrap_or(0.0),
                        feed: m.settings.feed,
                        plunge: m.settings.plunge,
                        stepdown: m.settings.stepdown,
                        stepover: m.settings.stepover,
                        est_seconds: m.seconds,
                        passes: m.levels,
                        holes: Vec::new(),
                        area: loops.area(index),
                        state: state_of(job, &spec),
                        advisory: Some(format!(
                            "loop {ordinal} is a modelled groove {width:.3} mm across at the surface, narrower than any mill in the rack can stand in (the narrowest is Ø{narrowest:.3} mm), so a cone follows the line itself: T{} cuts {width:.3} mm at {depth:.3} mm deep, the depth being (width/2 − {:.3} mm tip radius)/tan(α/2) at {angle}; {modelled} — the loop the model draws is the line cut, so nothing here was retyped from a sketch",
                            cone.number,
                            cone.tool.tip_radius(),
                        )),
                        estimated: false,
                        stage: "single",
                        leave: 0.0,
                        finishes: None,
                        coverage: m.coverage.clone(),
                        winner: m.winner.clone(),
                        motion: m.motion.clone(),
                    },
                );
                out.push(Engraved { ordinal, region: region.clone(), row: id });
                answered.push(ordinal);
            }
            Err(e) => {
                let why = format!("the groove is an engraving — narrower than any mill in the rack can stand in — and the engraving could not be planned: {e}");
                skipped.push(PlanSkip {
                    depth_mm: Some(root),
                    feature: format!("loop {ordinal}, a groove {width:.3} mm across"),
                    why: why.clone(),
                    ..PlanSkip::plain()
                });
                refused.push(Refused { ordinal, region: region.clone(), why });
                answered.push(ordinal);
            }
        }
    }
    (out, answered, refused)
}

/// **The block a plan for setup `site` starts on, before a row of that setup is measured.**
///
/// Setup A plans against the blank; a later setup plans against the block the earlier one left,
/// turned over by the flip, read back from the earlier setup's accepted operations
/// ([`start_stock`]). This is one function because **two callers need the same answer**: `cam.plan`
/// measures its rows from it, and `cam.plan.accept` builds the rows they proposed from it. Until
/// this existed, accept started every setup from `StockModel::blank_of`, so a side-B row was
/// measured in the plan on the carried block and built in the program on a pristine blank: the
/// ground the plan read as already open (the rows ahead of it, the setup before it) read as solid
/// at accept, and the row accept wrote cleared a different region from the one the operator was
/// shown (t_67e2f95c).
pub(crate) fn plan_start_stock(s: &Session, job: &CamJob, site: u8, cmd: &'static str) -> Result<StockModel> {
    if job.is_rotary() {
        return start_stock(s, job, site, cmd);
    }
    if site == 0 {
        return Ok(StockModel::blank_of(job, job.setup.index_of(0)));
    }
    match s.cam.as_ref() {
        Some(real) => start_stock(s, real, site, cmd),
        None => Err(bad(cmd, format!("there is no CAM job to take setup {}'s stock from", char::from(b'a' + site.min(25))))),
    }
}

/// **The material this setup's own operations have already taken off**, replayed into `stock`.
///
/// A plan does not start on an untouched block: the job may already hold rows of this setup — the
/// operator's hand rows, or a side accepted earlier — and their material is gone before the first
/// row the plan proposes is measured. `cam.plan` replays them so its rows meet the block the
/// program really leaves; `cam.plan.accept` must replay the same ones, or the row it builds is
/// measured against material the program in front of it has already cut (t_67e2f95c).
fn replay_held_rows(
    s: &Session,
    job: &CamJob,
    site: u8,
    stock: &mut StockModel,
    warnings: &mut Vec<String>,
    cmd: &'static str,
) {
    let _ = warnings;
    for spec in &job.setup.operations {
        if usize::from(spec.setup) != usize::from(site) {
            continue;
        }
        let Some(place) = job.placement.get(spec.id.as_str()) else { continue };
        let Some(existing) = job.operations.iter().find(|o| o.id == spec.id) else { continue };
        let area = if spec.face.is_some() {
            crate::cmd::cam::operation_area(s, job, spec.face, cmd).ok().flatten()
        } else {
            None
        };
        crate::cmd::cam::take_material(stock, job, spec, place, area.as_ref(), existing.segments.as_slice());
    }
}

/// One planning pass over one rack: the operations it proposes, and what a library cutter could
/// still do for the features it could not cut.
///
/// This is the whole planner as it stood before a plan could propose a tool, and it is called
/// twice: once on the rack the pockets hold, and — when that pass wanted cutters — once on the
/// same rack with those cutters added. Nothing else about the job changes between the passes, so
/// the second pass's operations differ only in the tools they run with.
fn attempt(s: &Session, q: &CamPlanParams, job: &CamJob, setup_body: Option<&solidcraft_doc::ModelBody>, site: u8, cmd: &'static str) -> Result<Attempt> {
    let mut warnings: Vec<String> = Vec::new();
    let face = job.face;
    let body = job.body.clone();
    let face_area = job.region.area().abs();
    let surface = PartSurface::of(s, job, setup_body);
    if let Err(why) = &surface {
        warnings.push(format!("the part's own surfaces could not be read, so no feature's floor can be known: {why}"));
    }
    let surface = surface.ok();
    let with_alternatives = q.alternatives.unwrap_or(true);
    // The part as this pass reads it: a level's pocket is what makes the surface a later row is
    // measured from, and resolving that face needs the body the setup machines. `setup_body` is
    // that body for a later setup; side A plans against the world's own.
    let state = s.world_state().ok();
    let part_body: Option<&solidcraft_doc::ModelBody> =
        setup_body.or_else(|| state.as_ref().and_then(|st| st.bodies.iter().find(|b| b.name == job.body)));
    // The part's own surfaces, read **once** for this pass: a hole's material ends at the part's
    // underside, and the row is measured against that and not against the blank's floor.
    plan_stage(s, cmd, "reading the part's own surface", 0)?;
    let part_map = part_under(s, job, site, None, cmd);
    if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
        eprintln!(
            "part_map: {:?}",
            part_map.as_ref().map(|t| (t.cells_with_part(), t.footprint_cells()))
        );
    }

    let mut ops: Vec<PlanOp> = Vec::new();
    // **The stock the plan has left so far.** Every row is planned against the material as the rows
    // ahead of it leave it, and takes its own material off before the next row is measured. The
    // model is rebuilt from the sequence on every `cam.plan` — nothing is cached across an edit, so
    // a reordered or re-depthed row cannot be measured against a stock it no longer produces.
    //
    // **A later setup starts on the block the earlier one left.** Setup B is the same blank cut on
    // its other side, so its stock is setup A's result turned over by the flip — not a second
    // blank. Measured against a blank, every depth on B would be taken from material the plate no
    // longer holds: the rows would cut air where A went through and over-measure where it did not.
    // `start_stock` reads A's own accepted operations and turns them; a flip that cannot be
    // resolved refuses here, and never falls back to the blank.
    let mut stock = plan_start_stock(s, job, site, cmd)?;
    // What setup A took, as this pass has to read it: a row whose material is already gone is not
    // cut again, and a row that does cut is held to the material that stands.
    let carried = stock.carried();
    // **The block as this setup received it**, before a row of its own is planned. A feature the
    // row reaches with no material over it was emptied by one of two things — the previous setup,
    // or a row of this one — and those are different sentences an operator acts on differently.
    // The snapshot is what tells them apart; the live model cannot, because by then both look the
    // same.
    let carried_at_start = carried.then(|| stock.clone());
    // The block as this setup received it, kept for the waste audit: a cut over material that was
    // already gone here belongs to the setup before this one, not to a row of this one.
    let base_stock = stock.clone();
    // --- the rows this setup already holds --------------------------------
    //
    // **The material the setup's own accepted operations have already taken off is gone.** Until
    // this replay, only the *previous* setups reached the model (`start_stock`), so every row of a
    // plan was measured against the block as setup A/B received it — not as it stands after the
    // rows already in this setup's program. That is why an operator's hand-added operation was
    // invisible: `hand-b-rib-tops` cut the ribs off in 12 544 moves, nothing entered the state,
    // and `b-plan-2-pocket` was planned over the same footprint for twenty minutes of air.
    //
    // The replay reads every operation of this setup in the order the job runs them, through the
    // same `take_material` the carry and the edge reader use — a pocket's credited region, a
    // trace's own motion, a level's face with its mouths filled — so a hand row and a planner row
    // are the same kind of citizen in the state the next one meets. It is shared with
    // `cam.plan.accept` ([`replay_held_rows`]) so the block the plan measured on is the block the
    // program is built on.
    replay_held_rows(s, job, site, &mut stock, &mut warnings, cmd);
    let held_stock = stock.clone();
    // **Which block these numbers were taken from**, in the words the page prints. A plan on a
    // carried stock that does not say so is a depth no operator can check against the plate in his
    // hand: 9.70 mm below *this* face is 35.7 mm below the blank it was cut from.
    let stock_from = stock.words();
    let stock_size = [stock.field().width, stock.field().height, stock.field().stock];
    // The setup whose work this stock carries, for the rows that have to name it.
    let before = char::from(b'a' + site.saturating_sub(1).min(25));
    let mut skipped: Vec<PlanSkip> = Vec::new();
    // What a library cutter could still do for this pass: a feature nothing mounted cuts, or one
    // a much wider mill would clear several times sooner. Answered after the pass, never during
    // it — the mounted rack's plan is the plan, and this is the case for changing it.
    let mut wants: Vec<Want> = Vec::new();
    // **Every level this pass detects, and what it did with each.** Filled by `blank_levels` as it
    // walks the part's up-facing faces; the refusal half is also in `skipped`. See `PlanLevel`.
    let mut levels: Vec<PlanLevel> = Vec::new();

    if let Some(part) = part_body
        && let Some(rows) = plate::rows(s, job, site, part, &mut stock, q, cmd)?
    {
        return Ok(Attempt { ops: rows, skipped, levels, wants, warnings, stock_size, stock_from, base_stock, held_stock });
    }
    if q.scope.as_deref() == Some("part") && release_policy(job, site) == ReleasePolicy::RotaryTabbedRelease {
        // Re-entry on the original face is for release only. Its pockets
        // and bores belong to the earlier slots.
        return finish_attempt(s, q, job, site, cmd, part_body, surface, part_map, stock,
        Attempt { ops, skipped, levels, wants, warnings, stock_size, stock_from, base_stock, held_stock });
    }
    plan_stage(s, cmd, "the facing pass", ops.len())?;
    // --- 1. the facing pass -------------------------------------------------
    //
    // **How much stock stands over the part on the face this setup cuts.** A facing pass takes the
    // material over the part and no more. That quantity is geometry, not a preference: the blank's
    // thickness less the part's own height less the seat this setup leaves under the part —
    // `part_offset_of` reads the seat in *this* setup's frame, so a flipped block is measured with
    // the material the turn really leaves on top of it (E13g: 26.00 − 24.60 − 0.50 = 0.90 on side
    // B, while side A's seat is the 0.90 the sheet states and its skim is 0.50).
    //
    // Taking `face_allowance` as the skim used both directions wrong: on a job whose part stands
    // flush with the blank's top it cut 0.50 mm off the part itself (`a_finished_pocket_and_hole…`
    // reported 771561 gouge cells on 40 moves of `plan-1-face`), and on side B it left the 0.40 mm
    // skin the card measures. An allowance is stock left *on a wall* for a finishing pass to take
    // down; it is not a licence to cut below the face the setup is machining to.
    // On a rotary index, curved or cylindrical geometry (e.g. a round head or boss) can stand
    // higher than the highest planar face (`job.face_z`). A full-blank facing pass must NEVER cut
    // deeper than the part's actual highest point in this setup's rotated orientation; if the
    // facing pass stops above `job.face_z`, `blank_levels` pockets `job.face` around the taller
    // standing geometry instead.
    let rotary_part_top_z = if job.is_rotary() {
        part_body.and_then(|b| crate::cmd::cam::plan::rotary_part_top_z(b, job))
    } else {
        None
    };
    let safe_face_z = rotary_part_top_z.map_or(job.face_z, |top_z| job.face_z.max(top_z));
    let face_clamped_above_face = job.is_rotary() && job.face_z < safe_face_z - TOP_EPS;
    let bar_top = if job.is_rotary() {
        job.blank_top_at(job.setup.index_of(usize::from(site)))
    } else {
        0.0
    };
    // R27-P1-04 & R31-P0-05: Decline automatic rotary facing when highest part surface cannot be established!
    let facing_skim = {
        let seat = crate::cmd::cam::part_offset_of(job, site).get(2).copied().unwrap_or(0.0);
        let over = job.stock.size[2] - job.part_size[2] - seat;
        if job.is_rotary() {
            if rotary_part_top_z.is_none() {
                0.0
            } else {
                let need = (bar_top - safe_face_z).max(0.0);
                let already = (bar_top - stock.highest_surface_in(&job.region)).max(0.0);
                if need > already + FACE_RESIDUAL_TOL_MM { need } else { 0.0 }
            }
        } else if over > FACE_RESIDUAL_TOL_MM {
            over
        } else {
            0.0
        }
    };
    if facing_skim > FACE_RESIDUAL_TOL_MM {
        let skim = facing_skim;
        match widest_mill(job) {
            Some(tool) => {
                let id = format!("plan-{}-face", ops.len() + 1);
                let mut spec = CamOperation {
                    id,
                    tool: Some(tool.number),
                    skim: Some(skim),
                    setup: site,
                    ..planned_op("face")
                };
                let required_depth = (-bar_top + skim).abs();
                // `job` inside `attempt()` is ALREADY the setup-local view from `plan_view_of`!
                let face_req_region = required_face_region(job, site, true);
                let existing_face_at_depth = |slot_filter: Option<i64>| -> bool {
                    job.setup.operations.iter().any(|o| {
                        if o.setup != site
                            || job.declined_ids.contains(&o.id)
                            || !o.op.eq_ignore_ascii_case("face")
                        {
                            return false;
                        }
                        if let Some(sf) = slot_filter {
                            let used = job
                                .placement
                                .get(o.id.as_str())
                                .map(|pl| pl.tool)
                                .or(o.tool);
                            if used != Some(sf) {
                                return false;
                            }
                        }
                        let ed = job
                            .operations
                            .iter()
                            .find(|op| op.id == o.id)
                            .map(|op| -op.min_z())
                            .filter(|d| d.is_finite() && *d > 0.0)
                            .unwrap_or_else(|| {
                                let es = o.skim.or(o.depth).map(f64::abs).unwrap_or_else(|| job.allowance.abs());
                                (-bar_top + es).abs()
                            });
                        ed + 1e-4 >= required_depth
                    })
                };
                // R25-P1-02: Honour an operator's pinned tool UNLESS that pinned non-flat cutter
                // ALREADY ran at `>= required_depth` on this setup and still left scallops > 0.015 mm
                // AND a Flat mill is mounted to actually clear the remaining scallops!
                let mut pin_override_advisory: Option<String> = None;
                let source = match pinned(job, &spec) {
                    Some(slot) => {
                        let pin_non_flat = job.tool_for(Some(slot)).is_some_and(|t| {
                            !matches!(crate::cmd::cam_field::Tip::of(&t.tool), crate::cmd::cam_field::Tip::Flat)
                        });
                        let widest_is_flat = matches!(
                            crate::cmd::cam_field::Tip::of(&tool.tool),
                            crate::cmd::cam_field::Tip::Flat
                        );
                        if pin_non_flat
                            && existing_face_at_depth(Some(slot))
                            && state_of_with_stock(job, &spec, Some(&stock), true) == "proposed"
                            && widest_is_flat
                            && tool.number != slot
                        {
                            pin_override_advisory = Some(format!(
                                "committed facing pass on pinned non-flat T{slot} left residual floor scallops > 0.015 mm, so finishing skim switches to flat T{}",
                                tool.number
                            ));
                            "plan"
                        } else {
                            spec.tool = Some(slot);
                            "operator"
                        }
                    }
                    None => "plan",
                };
                spec.cut = plastic_roughing_defaults(job, job.tool_for(spec.tool).unwrap_or(tool), true);
                match measure(job, &spec, Some(&stock), part_map.as_ref(), cmd) {
                    Ok(m) => {
                        let numbers = &m.settings;
                        let mounted = job.tool_for(spec.tool).unwrap_or(tool);
                        let face_state = state_of_with_stock(job, &spec, Some(&stock), true);
                        let target = Target::Face { skim, floor: (-bar_top + skim).max(0.0), area: face_area };
                        // R25-P0-04, R25-P1-02 & R26-P1-01: If a committed facing pass ALREADY ran at
                        // `>= required_depth` yet left residual stock, measure PER-CELL excess reduction
                        // across `face_req_region`! A useful Flat skim that clears accessible Bull scallops
                        // is ALWAYS kept even if a persistent keep-out holds the global maximum at 0.00 mm;
                        // ONLY a genuinely zero-improvement duplicate pass is skipped!
                        let mut skip_no_improvement: Option<String> = None;
                        if face_state == "proposed" && existing_face_at_depth(None) {
                            let mut probe_after = stock.clone();
                            take_target(
                                &mut probe_after,
                                job,
                                part_body,
                                &target,
                                &m.motion,
                                mounted.tool.diameter,
                                spec.tool,
                            );
                            // R27-P1-03: Enumerate EVERY cell intersecting `face_req_region` (including
                            // boundary-only perimeter cells!) using the exact same `region_intersecting_cells`
                            // + `conservative_depth_at_cell` predicate as physical facing coverage!
                            let nx = stock.field().nx;
                            let mut max_cell_red = 0.0_f64;
                            let mut max_before_excess = 0.0_f64;
                            let mut checked_any = false;
                            stock.region_intersecting_cells(&face_req_region, |i, j| {
                                let k = j * nx + i;
                                checked_any = true;
                                let b_ex = (required_depth - stock.conservative_depth_at_cell(k)).max(0.0);
                                let a_ex = (required_depth - probe_after.conservative_depth_at_cell(k)).max(0.0);
                                max_before_excess = max_before_excess.max(b_ex);
                                max_cell_red = max_cell_red.max((b_ex - a_ex).max(0.0));
                            });
                            if !checked_any {
                                let b_high = stock.highest_surface_in(&face_req_region);
                                let a_high = probe_after.highest_surface_in(&face_req_region);
                                max_before_excess = (required_depth - (-b_high)).max(0.0);
                                max_cell_red = (b_high - a_high).max(0.0);
                            }
                            if max_cell_red < 0.005 {
                                skip_no_improvement = Some(format!(
                                    "existing facing pass left {:.3} mm of residual stock above the {:.2} mm target floor inside the required footprint, and re-running T{} cannot reduce it further (check active keep-outs or mount a flat facing cutter)",
                                    max_before_excess, required_depth, mounted.number
                                ));
                            }
                        }
                        if let Some(why) = skip_no_improvement {
                            skipped.push(PlanSkip {
                                depth_mm: Some(required_depth),
                                feature: format!("the facing pass over `{body}`'s face {face}"),
                                why,
                                ..PlanSkip::plain()
                            });
                        } else {
                            let alternatives = if with_alternatives { alternatives(job, &spec, Some(&stock)) } else { Vec::new() };
                            push_op(&mut ops, &mut stock, job, part_body, PlanOp {
                                alternatives,
                                spec: spec.clone(),
                                target,
                                surface: 0.0,
                                tool_source: source,
                                tool_name: mounted.name.clone(),
                                tool_diameter: mounted.tool.diameter,
                                rpm: numbers.rpm.unwrap_or(0.0),
                                feed: numbers.feed,
                                plunge: numbers.plunge,
                                stepdown: numbers.stepdown,
                                stepover: numbers.stepover,
                                est_seconds: m.seconds,
                                passes: m.levels,
                                holes: Vec::new(),
                                area: m.area,
                                state: face_state,
                                advisory: pin_override_advisory,
                                estimated: false,
                                stage: "single",
                                leave: 0.0,
                                finishes: None,
                                coverage: m.coverage.clone(),
                                winner: m.winner.clone(),
                                motion: m.motion.clone(),
                            });
                        }
                    }
                    Err(e) => skipped.push(PlanSkip {
                        depth_mm: None,
                        feature: format!("the facing pass over `{body}`'s face {face}"),
                        why: format!("the widest flat cutter in the rack cannot face the blank: {e}"),
                        ..PlanSkip::plain()
                    }),
                }
            }
            None => skipped.push(PlanSkip {
                depth_mm: None,
                feature: format!("the facing pass over `{body}`'s face {face}"),
                why: "the rack holds no flat cutter — every pocket in it is a drill, and a drill only plunges: load a flat end mill to face the blank".to_string(), ..PlanSkip::plain() }),
        }
    } else {
        warnings.push(
            "the machined face is the top of the blank, so there is no material over it to face off and no facing pass is proposed".to_string(),
        );
    }

    plan_stage(s, cmd, "the grooves the face's own loops state", ops.len())?;
    // --- 1b. the grooves the face's loops state ---------------------------------
    //
    // **Before the levels, because a groove's own floor is a level.** The lettering of a part
    // number is a set of up-facing floors 0.10 mm below the machined face, and the level reader
    // finds every one of them: declined, they said "nothing in the rack can clear it" about a
    // groove the engraving below is already cutting. Engraving first means the level reader can be
    // told, by region, which floors are already the programme's.
    let (engraved, engraved_loops, refused_grooves) = engrave_grooves(
        job,
        setup_body,
        surface.as_ref(),
        part_map.as_ref(),
        &mut stock,
        &mut ops,
        &mut skipped,
        cmd,
    );

    plan_stage(s, cmd, "the countersinks the design's own cones state", ops.len())?;
    // --- 1c. the countersinks the design's cones state ---------------------------
    //
    // **Before the round pass, because a countersink's mouth reads as a round hole.** `circle_of`
    // claims a Ø4.0 countersink mouth exactly as it claims a Ø4.0 drilled hole, and the bore that
    // follows cuts a cylinder of that diameter through the plate — through the Ø2.2 hole the
    // drawing states beneath it. The design carries the wall as a cone face, so the mouth is read
    // here first and answered as a spot-drill row (or the refusal naming the cutter that would
    // make it), and the round pass below is told to leave its loop alone.
    let countersinks = countersink_rows(job, part_body, surface.as_ref(), &mut stock, &mut ops, &mut skipped, site, cmd);

    let countersink_loops: Vec<u64> = countersinks.iter().map(|c| c.ordinal).collect();

    plan_stage(s, cmd, "the levels the machined face does not reach", ops.len())?;
    // --- the levels the machined face does not reach -------------------------
    //
    // **The mouths the levels carry are collected here too**, for the through-pass below: a hole
    // right through the part is owed by every setup, and the level machinery is the one place that
    // already reads every face of the part.
    let mut throughs: Vec<ThroughOpen> = Vec::new();
    // **Before the face's holes, not after.** A hole in a level opens on the surface the level's
    // pocket leaves, so the row that cuts it has to be measured from that surface. Planning the
    // holes first measured every one of them from the blank's top — 26.00 mm on E13g, against the
    // 8.77 mm of material actually there — and refused the lot. Clearing first is also the order
    // the part is cut in: clear the shelf, then put the holes through it.
    blank_levels(
        s,
        job,
        setup_body,
        surface.as_ref(),
        &mut ops,
        &mut skipped,
        &mut levels,
        &mut warnings,
        &mut stock,
        carried_at_start.as_ref(),
        &mut throughs,
        &engraved,
        &refused_grooves,
        before,
        site,
        face_clamped_above_face,
        q,
        cmd,
    );

    // **The machined face's own mouths.** `blank_levels` walks every face *except* the one this
    // setup machines, so a mouth that *is* a loop of that face entered no through list at all —
    // and on the E13g lid's carried side the Ø42.20 bore's mouth is exactly that. The side then
    // planned an ordinary pocket over it: `b-plan-50-pocket` on T1 plus its finishing pass on T2,
    // both reaching the part's underside, which `cam.plan.accept` refuses on T1's flutes and
    // which — let through — grinds the mouth's rim (t_ab3b255a). A hole right through the part is
    // owed by every setup that still has stock standing in it, wherever its mouth was drawn:
    // `ThroughOpen::of` is the reading that certifies one (nothing of the part anywhere in the
    // loop's plan view), so a mouth that is bridged, seated or floored is not collected here and
    // keeps the feature rows it has always had.
    //
    // Only an opening the plan would clear **as a pocket** is taken: a hole a mounted bit drills,
    // or a mill helixes out on a bore row, is that row's business, and handing it to the through
    // pass instead would ask a Ø12.7 to clear a Ø3.4 bore.
    if let Some(surface) = surface.as_ref() {
        for index in job.loops.holes() {
            let Some(points) = job.loops.loop_at(index) else { continue };
            // A countersink mouth is not a through opening to certify: the spot row above owns it.
            if countersink_loops.contains(&(index as u64 + 1)) {
                continue;
            }
            let (_, radius) = loop_circle(points);
            let diameter = 2.0 * radius;
            let Some(fits) = widest_mill_fitting(job, diameter) else { continue };
            if diameter < fits.tool.diameter * 2.0 {
                continue;
            }
            if let Some(open) = ThroughOpen::of(points, job.face_z, surface)
                && !seen_open(&throughs, &open)
            {
                throughs.push(open);
            }
        }
    }

    plan_stage(s, cmd, "the features the face's own loops are", ops.len())?;
    // --- 2 and 3: the features the face's own loops are ----------------------
    let loops = &job.loops;
    // TEMPORARY (t_6c9d71a7): the loops the face offers, so a bore proposed on the part's own
    // outline can be read against the loop it came from.
    if std::env::var_os("SC_CAM_PROBE").is_some() {
        for index in 0..loops.len() {
            let pts = loops.loop_at(index);
            let (circle_at, radius) = pts.map_or((P2::new(0.0, 0.0), 0.0), loop_circle);
            eprintln!(
                "LOOP {} is_hole={} depth={} area={:.3} centre=({:.3},{:.3}) dia={:.3} pts={}",
                index + 1,
                loops.is_hole(index),
                loops.depth(index),
                loops.area(index).abs(),
                circle_at.x,
                circle_at.y,
                2.0 * radius,
                pts.map_or(0, |p| p.len()),
            );
        }
    }
    let mut round: Vec<(Option<usize>, Hole)> = Vec::new();
    let mut shapes: Vec<(usize, f64, Option<String>)> = Vec::new();
    for index in 0..loops.len() {
        plan_stage(s, cmd, &format!("the feature on loop {}", index + 1), ops.len())?;
        if !loops.is_hole(index) {
            continue;
        }
        if loops.depth(index) > 1 {
            warnings.push(format!(
                "loop {} is nested inside loop {} — the pocket on the outer loop leaves the island between them standing, so this void is not reachable from this face",
                index + 1,
                loops.depth(index)
            ));
            continue;
        }
        let Some(points) = loops.loop_at(index) else { continue };
        // **A modelled groove is the engraving's row, not a pocket's.** The engraving phase has
        // already followed every loop narrower than the narrowest mill can stand in, and planned
        // the cone that cuts it: a pocket pass over the same loop could only decline it again.
        if engraved_loops.contains(&(index as u64 + 1)) {
            continue;
        }
        // **A countersink's mouth is the spot-drill phase's row.** It reads as a circle here, and
        // the round pass would plan a bore of its mouth's diameter straight through the hole the
        // design states beneath the wall.
        if countersink_loops.contains(&(index as u64 + 1)) {
            continue;
        }
        // **A mouth already certified as a hole right through the part is the through pass's row.**
        // It plans the entrance's own ring as a polygon marked `column`, and `cam.plan.accept`
        // prices it as the void it is. Planning a pocket over the same loop instead reads a buried
        // region at one depth below the top of the blank — a wall cut against the mouth's own
        // rim, which the check charges as a gouge (t_ab3b255a).
        if is_open_loop(&throughs, points) {
            continue;
        }
        if q.depth.is_none() && stepped_mouth(&ops, points) {
            continue;
        }
        match circle_of(points) {
            Some(hole) => round.push((Some(index), hole)),
            None => shapes.push((index, loops.area(index), None)),
        }
    }

    // **A countersink's bore, when nothing else opens it.**
    //
    // The countersink phase spots the mouth with the cutter the wall's own angle calls for and
    // withholds the mouth's loop from every pass below, on the understanding that the bore under
    // the wall is somebody's hole. On the operator's bracket it is side A's, tapped through from
    // the other side, and side B's carried stock arrives with it open. When *no* row opened it —
    // a part cut in one setup, which is the reproducer's 40 × 30 × 4 plate — the Ø2.2 column
    // stands in the blank, and `cam.verify` charges the plan for `missed_material` at the neck: it
    // proposed a mouth and left the hole under it in the material (t_be097478).
    //
    // So the neck is offered here as what it is — an ordinary round hole of the design's own bore
    // diameter — and every reading below treats it as one: a bit of its size drills it, a mill
    // that fits bores it where no bit does, a neck the carried stock already carries open is
    // reported rather than re-entered, and the row is measured before it is proposed. What it is
    // *not* is a pocket: the design draws the bore as a cylinder face and never as a loop, so
    // there is no mouth at the face for a clearing pass to read and no floor to price.
    //
    // A neck carries **no loop**, so it enters the pass with `None` in the loop slot, and the two
    // readings that need one fall back to the circle the bore already is (see `round`'s use of
    // `loops.area`/`loops.loop_at` below). A neck the face's own loop set already offers at this
    // centre and size is left alone, so a part whose bore is drawn as a loop is cut once.
    for sunk in &countersinks {
        if sunk.neck_r <= 1e-9 {
            // The design carries no cylinder under the wall; the countersink phase has already
            // refused that mouth in words and there is no bore here to cut.
            continue;
        }
        let neck = Hole { centre: sunk.centre, diameter: 2.0 * sunk.neck_r };
        if round.iter().any(|(_, h)| h.centre.dist(neck.centre) <= 1e-6 && (h.diameter - neck.diameter).abs() <= 1e-3) {
            continue;
        }
        round.push((None, neck));
    }

    // The floor under each round hole, and the bit that cuts it.
    struct Group {
        /// `drill` when a bit of the hole's size is mounted, `bore` when a smaller mill helixes it
        /// out because no bit is its size.
        op: &'static str,
        slot: i64,
        key: (i64, i64, i64, &'static str, bool),
        holes: Vec<Hole>,
        loops: Vec<u64>,
        /// Whether these holes are **stated by the row** rather than drawn by a loop of the face —
        /// a countersink's neck, which the design carries as a cylinder face. Such a row cannot
        /// find its holes by narrowing a face's loops, so it writes them down; a stated hole and a
        /// drawn one never share a group, or the row would owe two different answers at once.
        stated: bool,
        diameter: f64,
        depth: f64,
        through: bool,
        /// Whether the cutter has room to helix down the middle of these holes, or has to enter by
        /// ramp or plunge and step its one ring out to the wall.
        helix: bool,
        /// What the row costs or suggests, when the plan owes the operator a sentence about it.
        advice: Option<String>,
    }
    let mut groups: Vec<Group> = Vec::new();
    // Features that need a cutter no pocket holds: named here so a full rack says so once, in the
    // warnings, rather than leaving the operator to notice them one at a time under `skipped`.
    let mut unmounted: Vec<String> = Vec::new();
    round.sort_by(|a, b| b.1.diameter.total_cmp(&a.1.diameter).then_with(|| a.0.cmp(&b.0)));
    for (index, hole) in &round {
        let index = *index;
        // **A stated hole is a countersink's neck**, and the row owes the operator that sentence:
        // which axis it sits on, and why the face never named it.
        let neck_note = index.is_none().then(|| {
            format!(
                "the {} bore under the countersink at ({:.2}, {:.2}): the design draws it as a cylinder below the mouth's wall, so no loop of the machined face names it, and no other row of this plan opens it — this is the hole the countersink was cut for",
                dia_text(hole.diameter),
                hole.centre.x + job.frame.centre.x,
                hole.centre.y + job.frame.centre.y
            )
        });
        // The loop ordinals this hole is drawn by: one for a mouth of the face, none for a stated
        // hole (a neck is a cylinder face in the design, not a loop).
        let ordinals: Vec<u64> = index.map_or_else(Vec::new, |i| vec![i as u64 + 1]);
        // **A hole the levels already cut is not cut again.** The levels are planned first now, and
        // a hole that shows up both on the machined face and on a level under it is one hole: the
        // level's own row cut it at the level's surface, and planning it here too would cut it
        // twice or not at all.
        //
        // **Same centre is not the same hole.** A countersink's spot row plunges on this very
        // centre with the mouth's diameter on it, and the neck under the wall is a different hole
        // at the same axis: matching on the centre alone dropped the neck as "already cut"
        // (t_be097478). Equal size is what makes it a second cut of one hole.
        let centre = P2::new(hole.centre.x, hole.centre.y);
        if ops.iter().any(|o| match &o.target {
            Target::Drill { holes, .. } | Target::Bore { holes, .. } => holes
                .iter()
                .any(|h| h.centre.dist(centre) <= 1e-6 && (h.diameter - hole.diameter).abs() <= 5e-3),
            _ => false,
        }) {
            continue;
        }
        // **A hole setup A already opened is not cut again.** The carried stock knows how much
        // material stands over this mouth: nothing left means A took it through from the other
        // side, and a second drill down an open hole is air at best and a re-entry that rubs the
        // finished wall at worst. It is reported, naming the setup that took it, not silently
        // dropped — and it is not planned "just in case" either.
        if carried {
            let left = stock.most_material_under(std::iter::once((centre, hole.diameter / 2.0)));
            if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
                eprintln!(
                    "DBG bore d={:.2} at ({:.2}, {:.2}) material_left={:.3} depth_at={:.3} rows_ahead={:?}",
                    hole.diameter,
                    centre.x,
                    centre.y,
                    left,
                    stock.depth_at(centre.x, centre.y),
                    ops.iter().map(|o| o.spec.id.as_str()).collect::<Vec<_>>()
                );
            }
            if left <= crate::cmd::cam_stock::GONE_MM {
                // **Which of the two emptied it.** Taken through by the other side, or cleared by a
                // row of this one: the material the block arrived with says which, and the sentence
                // has to be the true one — see [`emptied_words`].
                let at_start = carried_at_start
                    .as_ref()
                    .map_or(0.0, |s| s.most_material_under(std::iter::once((centre, hole.diameter / 2.0))));
                let feature = format!(
                    "the {} opening at ({:.2}, {:.2}) on the part",
                    dia_text(hole.diameter),
                    hole.centre.x + job.frame.centre.x,
                    hole.centre.y + job.frame.centre.y
                );
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: feature.clone(),
                    why: emptied_words(
                        job,
                        part_body,
                        &ops,
                        before,
                        at_start,
                        left,
                        centre,
                        &feature,
                        "",
                    ), ..PlanSkip::plain() });
                continue;
            }
        }
        let floor = surface.as_ref().and_then(|s| feature_floor(s, job, P2::new(hole.centre.x, hole.centre.y), hole.diameter / 2.0));
        let Some(floor) = floor else {
            skipped.push(PlanSkip {
                depth_mm: None,
                feature: format!(
                    "the {} hole at ({:.2}, {:.2}) on the part",
                    dia_text(hole.diameter),
                    hole.centre.x + job.frame.centre.x,
                    hole.centre.y + job.frame.centre.y
                ),
                why: "the part's own surfaces give no floor under it, so no depth can be read: the feature is reported rather than drilled to a guessed depth — give the plan a `depth`, or cut it with `bore` by hand".to_string(), ..PlanSkip::plain() });
            continue;
        };
        // **A hole A only started is cut to the material that stands, plus the cleanup overlap.** A
        // bore that stopped inside the block leaves a skin from the other side; the row for this
        // setup must cut that skin, and it must come out at the opening's own floor rather than at
        // the skin the flip left — see below. Its depth is what stands over the mouth plus
        // [`CLEANUP_MM`], and it says both numbers.
        let mut hole_note: Option<String> = None;
        let floor = if carried {
            let left = stock.most_material_under(std::iter::once((centre, hole.diameter / 2.0)));
            let wanted = through_depth(job.stock_envelope()[2], floor.depth, floor.through);
            // **Never shallower than the opening's own floor.** The check reads a hole against the
            // part's underside at its rim — the layer of part material the opening has to come out
            // of — so a row that stops at the material the flip left reads short whenever part
            // material stands below it, and a row that *is* shorter would leave that material in the
            // hole. The plunge below the mouth runs in the hole setup A already cut.
            //
            // **And measured from where that material starts**, not from the blank's top:
            // `most_material_under` is a thickness under the mouth's own surface, which is only a
            // depth below the blank while nothing has been cut over it — see the same reading in the
            // pockets (§`the pockets, largest first`), where it cost the E13g Ø42.20 opening its
            // whole cut (t_b4be9a31).
            let surface = stock.surface_at(centre.x, centre.y);
            let bottom = carried_bottom(surface, left)
                .max(stock.deepest_surviving_depth_under(std::iter::once((centre, hole.diameter / 2.0))));
            let reach = (bottom + CLEANUP_MM).max(floor.depth).min(wanted);
            if wanted > reach + 1e-6 {
                hole_note = Some(format!(
                    "the material over this opening is {left:.2} mm — what setup {before} left when it cut it from the other side, standing from the surface at z = {:.2} mm — and the opening runs {:.2} mm down, so this row reaches {reach:.2} mm: through that material and out at the level the opening's mouth opens on, {:.2} mm past what the flip left",
                    surface,
                    floor.depth,
                    reach - bottom
                ));
                Floor { depth: reach, through: false }
            } else {
                hole_note = Some(format!(
                    "the material over this opening is {left:.2} mm, what setup {before} left standing on the other side from the surface at z = {:.2} mm, and this cut reaches {wanted:.2} mm into it",
                    surface
                ));
                floor
            }
        } else {
            floor
        };
        // **A stated neck's floor is adjudicated against its whole mouth too** (t_f2f84b35). A
        // neck carries no loop, so before this it took `feature_floor`'s readings on trust — and
        // the centre ray is the one reading a neck cannot supply. The operator's board bracket
        // has a Ø1.6 bore straight through the middle of its central counterbore, so a ray down
        // the mouth's centre finds air, `wall_underside` just outside the rim finds the blank's
        // own top, and a counterbore whose mouth carries a chamfer was planned as a Ø9.4 hole
        // clear through the blank: 2.50 mm deep in a 2.50 mm blank, 2.00 mm of it into the ground
        // the design keeps, and 62933 gouged cells for `cam.verify` to charge. The whole-mouth
        // reading the loop path already trusts decides it: where the part stands inside the
        // neck's own circle, that ground is the floor the cut stops on. On the bracket the neck
        // then bores 0.50 mm — the chamfer's own depth — instead of 2.50.
        //
        // A neck that really is open — t_be097478's Ø2.2 bore under a Ø4 countersink on a plate
        // with no floor under it — reads `Mouth::Clear` here and keeps `feature_floor`'s through
        // reading unchanged.
        let floor = if floor.through
            && let Some(surface) = surface.as_ref()
        {
            // Inset 4% inside the hole wall so the sample ring checks material inside the bore
            // (catching stepped counterbores over a smaller concentric through-hole) without
            // grazing the cylinder wall itself.
            let radius = (hole.diameter * 0.5) * if index.is_none() { 1.0 } else { 0.96 };
            const RING: usize = 240;
            let ring: Vec<P2> = (0..RING)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / RING as f64;
                    P2::new(hole.centre.x + radius * a.cos(), hole.centre.y + radius * a.sin())
                })
                .collect();
            match mouth_truth(surface, &ring, job.face_z) {
                Mouth::Floor(z) if -z > 1e-3 => Floor { depth: -z, through: false },
                _ => floor,
            }
        } else {
            floor
        };
        let bit = job
            .tools
            .iter()
            .filter(|t| t.tool.kind == cam_core::ToolType::Drill)
            .find(|t| bit_matches(t.tool.diameter, hole.diameter));
        let Some(bit) = bit else {
            // No bit of its size. An opening a mounted mill can be driven round is a pocket the
            // plan cuts with the cutter that is on the bench — not a feature to report. What
            // bounds it is the **work** (rings, path, time), never a ratio: this branch used to
            // drop anything wider than eight times the widest mill, which threw away the E13g
            // lid's Ø26.6 opening by 1.2 mm on a Ø3.175 rack although that opening is seven
            // clearing rings — a routine pocket, not the pathological case the cap was written
            // for.
            //
            // Below twice the mill a pocket has no room to orbit (the cutter would have to cut a
            // stem thinner than itself), so the hole is helixed out by `bore` — still one
            // operation, still with the mounted cutter, still priced.
            let Some(fits) = widest_mill_fitting(job, hole.diameter) else {
                // Nothing mounted is smaller than the opening, so nothing can enter it: a
                // genuine refusal, and it names the exact cutter that would do the job.
                unmounted.push(format!(
                    "the {} opening at ({:.2}, {:.2})",
                    dia_text(hole.diameter),
                    hole.centre.x + job.frame.centre.x,
                    hole.centre.y + job.frame.centre.y
                ));
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: format!(
                        "the {} opening at ({:.2}, {:.2}) on the part",
                        dia_text(hole.diameter),
                        hole.centre.x + job.frame.centre.x,
                        hole.centre.y + job.frame.centre.y
                    ),
                    why: no_bit_why(job, hole), ..PlanSkip::plain() });
                continue;
            };
            let depth = through_depth(job.stock_envelope()[2], floor.depth, floor.through);
            let centre = P2::new(hole.centre.x, hole.centre.y);
            // A stated hole — a countersink's neck — has **no loop to clear as a pocket**: the
            // design draws that bore as a cylinder face, so there is no mouth on this face for a
            // clearing pass to follow, whatever the width. It is bored instead, which is the
            // arithmetic below and the same wall the drawing asks for.
            if let Some(index) = index
                && hole.diameter >= fits.tool.diameter * 2.0
            {
                let area = loops.area(index);
                let inner = loops.loop_at(index).map(|p| inner_radius(p, centre)).unwrap_or(hole.diameter / 2.0);
                let work = pocket_work(area, inner, fits.tool.diameter, &fits.settings, depth);
                // The wider-mill advice is **the row's** sentence, written once where the row is
                // composed: it is priced against the cutter that actually runs and the levels its
                // own path cuts. Writing it here as well printed the same claim twice with two
                // prices (t_6b1c8c5a).
                let advice = format!(
                    "no bit of its size, so it is cleared as a pocket with T{} ({}): {}",
                    fits.number,
                    dia_text(fits.tool.diameter),
                    cost_words(&work, fits)
                );
                shapes.push((index, area, Some(advice)));
                continue;
            }
            // Too tight to pocket: it is bored. A mill that can be helixed down the middle comes
            // first — the entry wants a circle of 40 % of the cutter's radius inside the hole,
            // which is the bore this plan has always proposed. A hole only a hair over the widest
            // mill cannot be helixed at all: a Ø3.175 cutter in a Ø3.4 hole leaves 0.11 mm of
            // wall where the helix wants 0.63. That used to be the end of it, and the operator
            // was told to buy a bit — but the hole is still bored-able with the cutter on the
            // bench: cam-core falls back to a ramp, then to a plunge where the material allows
            // one, and the bore's step-out ring shaves the annulus to the drawing. So every mill
            // that fits inside the hole is tried, helix-capable ones first, and the first one the
            // planner accepts is the cutter the row names. The row says which entry it got,
            // because a plunge leaves a different wall from a helix, and nothing here guesses.
            let mut bored: Option<(&JobTool, Measured)> = None;
            let mut tried: Vec<String> = Vec::new();
            for mill in bore_candidates(job, hole.diameter) {
                // **The probe says the same thing the row will.** A stated hole (a countersink's
                // neck) is measured as a stated hole, or the planner would look for it among the
                // face's loops, find none of its size, and refuse a bore this cutter can do.
                let stated = index.is_none();
                let probe = CamOperation {
                    id: format!("plan-{}-bore", ops.len() + 1),
                    tool: Some(mill.number),
                    hole_diameter: if stated { None } else { Some((hole.diameter * 1000.0).round() / 1000.0) },
                    holes: if stated {
                        vec![solidcraft_doc::cam::CamHolePoint {
                            at: [hole.centre.x, hole.centre.y],
                            diameter: (hole.diameter * 1000.0).round() / 1000.0,
                        }]
                    } else {
                        Vec::new()
                    },
                    depth: Some(depth),
                    setup: site,
                    ..planned_op("bore")
                };
                match measure(job, &probe, Some(&stock), part_map.as_ref(), cmd) {
                    Ok(m) => {
                        bored = Some((mill, m));
                        break;
                    }
                    Err(e) => tried.push(format!("T{} ({}): {e}", mill.number, dia_text(mill.tool.diameter))),
                }
            }
            let Some((mill, _)) = bored else {
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: format!(
                        "the {} opening at ({:.2}, {:.2}) on the part",
                        dia_text(hole.diameter),
                        hole.centre.x + job.frame.centre.x,
                        hole.centre.y + job.frame.centre.y
                    ),
                    why: match clearing_order_note(part_map.as_ref(), &stock, hole, floor.depth) {
                        Some(note) => format!(
                            "{} — {note}",
                            bore_refusal(job, hole, floor.depth, stock.surface_at(hole.centre.x, hole.centre.y), &tried)
                        ),
                        None => bore_refusal(job, hole, floor.depth, stock.surface_at(hole.centre.x, hole.centre.y), &tried),
                    }, ..PlanSkip::plain() });
                continue;
            };
            // Too tight to pocket: bore it. Grouped with the other holes this cutter can bore, so
            // one operation covers a pattern of same-size holes.
            let bore_depth = through_depth(job.stock_envelope()[2], floor.depth, floor.through);
            let stated = index.is_none();
            let key = (mill.number, (bore_depth * 1000.0).round() as i64, (hole.diameter * 1000.0).round() as i64, "bore", stated);
            let advice = bore_advice(hole.diameter, mill);
            let advice = match hole_note.clone().or(neck_note.clone()) {
                Some(note) => format!("{note}; {advice}"),
                None => advice,
            };
            match groups.iter_mut().find(|g| g.key == key) {
                Some(g) => {
                    g.holes.push((*hole).clone());
                    g.loops.extend(ordinals.iter().copied());
                    g.through |= floor.through;
                    if let Some(first) = g.advice.as_mut() {
                        *first = advice;
                    }
                }
                None => groups.push(Group {
                    op: "bore",
                    slot: mill.number,
                    key,
                    holes: vec![(*hole).clone()],
                    loops: ordinals.clone(),
                    stated,
                    diameter: hole.diameter,
                    depth: bore_depth,
                    through: floor.through,
                    helix: can_bore(hole.diameter, mill.tool.diameter),
                    advice: Some(advice),
                }),
            }
            continue;
        };
        let depth = through_depth(job.stock_envelope()[2], floor.depth, floor.through);
        let stated = index.is_none();
        let key = (bit.number, (depth * 1000.0).round() as i64, (hole.diameter * 1000.0).round() as i64, "drill", stated);
        match groups.iter_mut().find(|g| g.key == key) {
            Some(g) => {
                g.holes.push(hole.clone());
                g.loops.extend(ordinals.iter().copied());
                g.through |= floor.through;
            }
            None => groups.push(Group {
                op: "drill",
                slot: bit.number,
                key,
                holes: vec![hole.clone()],
                loops: ordinals.clone(),
                stated,
                diameter: hole.diameter,
                depth,
                through: floor.through,
                helix: false,
                advice: hole_note.clone().or(neck_note.clone()),
            }),
        }
    }
    groups.sort_by(|a, b| b.diameter.total_cmp(&a.diameter).then_with(|| a.loops.first().cmp(&b.loops.first())));
    for group in groups {
        // If earlier operations in this setup (such as a level pocket on the exact same bore floor)
        // have already cleared the entire disc of every hole in this group down to `group.depth`,
        // emitting a duplicate bore/drill would cut 100% air.
        if !group.through && group.holes.iter().all(|h| bore_disc_cleared(&stock, h, group.depth)) {
            continue;
        }
        // The counterbore may share an axis with a much smaller pilot.
        // Skip only a proven full disc. Where the level already opened the
        // core, finish the remaining wall instead of helixing through air.
        if job.is_rotary() && !group.through && group.op == "bore"
            && let [hole] = group.holes.as_slice()
            && let [ordinal] = group.loops.as_slice()
        {
            let radius = hole.diameter / 2.0;
            let clear = crate::cmd::cam::job::swept_bore_radius(&stock, hole.centre, group.depth);
            if clear >= radius {
                continue;
            }
            let pilot = ops.iter().find(|row| match &row.target {
                Target::Bore { holes, depth, .. } | Target::Drill { holes, depth, .. } =>
                    *depth > group.depth && holes.iter().any(|h| {
                        h.centre.dist(hole.centre) <= 0.005 && h.diameter < hole.diameter
                    }),
                _ => false,
            });
            // Keep the finish clear of the nominal CAD boundary by less
            // than half the standard residual tolerance. Include this
            // allowance explicitly in both the spec and the operator note.
            let leave = 0.4 * crate::cmd::cam_coverage::RESIDUAL_TOL_MM;
            let depth = group.depth - leave;
            if let Some(pilot) = pilot
                && let Some(tool) = job.tool_for(Some(group.slot))
                && tool.tool.kind == cam_core::ToolType::Flat
                && depth > 0.0 && radius > tool.tool.radius() + leave
                && radius < tool.tool.diameter && clear > radius - tool.tool.radius()
            {
                let spec = CamOperation {
                    id: format!("plan-{}-contour", ops.len() + 1),
                    setup: site, tool: Some(tool.number), depth: Some(depth),
                    side: Some("inside".to_string()),
                    region: Some(CamRegion {
                        loops: vec![*ordinal], polygon: Vec::new(), sketch: None,
                        column: false, silhouette: false,
                    }),
                    cut: solidcraft_doc::cam::CamOverrides { stock_to_leave: Some(leave), ..Default::default() },
                    after: Some(pilot.spec.id.clone()),
                    ..planned_op("contour")
                };
                if let Ok(m) = measure(job, &spec, Some(&stock), part_map.as_ref(), cmd) {
                    let row = PlanOp {
                        alternatives: Vec::new(), state: state_of(job, &spec), spec,
                        surface: stock.highest_surface_along(&[hole.centre], radius),
                        tool_source: "plan", tool_name: tool.name.clone(), tool_diameter: tool.tool.diameter,
                        rpm: m.settings.rpm.unwrap_or(0.0), feed: m.settings.feed, plunge: m.settings.plunge,
                        stepdown: m.settings.stepdown, stepover: m.settings.stepover,
                        est_seconds: m.seconds, passes: m.levels, holes: m.holes, area: m.area,
                        advisory: Some(format!(
                            "The level and coaxial pilot `{}` have opened at least Ø{:.3} mm to {:.3} mm depth. Finish loop {ordinal} (Ø{:.3} mm) with an inside contour to {depth:.3} mm, leaving {leave:.3} mm on the wall and floor.",
                            pilot.spec.id, 2.0 * clear, group.depth, hole.diameter
                        )),
                        estimated: false, stage: "single", leave, finishes: None,
                        coverage: m.coverage, winner: m.winner, motion: m.motion,
                        target: Target::Finish { loops: group.loops.clone(), area: m.area, depth, through: false, leave },
                    };
                    push_op(&mut ops, &mut stock, job, part_body, row);
                    continue;
                }
            }
        }
        let id = format!("plan-{}-{}", ops.len() + 1, group.op);
        let mut spec = CamOperation {
            id: id.clone(),
            tool: Some(group.slot),
            // The size the operation filters by, to the micron: the hole is measured off a
            // triangulated arc and 2.4999999999999 in a proposal reads like a bug. A row that
            // **states** its holes carries their diameters already, and the two answers cannot both
            // stand (`cam.toolpath.add` refuses that pair by name): a stated row filters by nothing.
            hole_diameter: if group.stated { None } else { Some((group.diameter * 1000.0).round() / 1000.0) },
            depth: Some(group.depth),
            // **A row that states its holes writes them down.** A countersink's neck is a cylinder
            // face in the design, so no loop of the machined face draws it and the row cannot find
            // it by narrowing the face's loops: it says where the bore is, in the stock frame, as
            // `region.polygon` says where a boundary is. Measured from the same frame as the loops
            // it sits beside — the numbers beside a loop's are the ones an operator reads off the
            // check, `(x, y)` of the bore's axis.
            holes: if group.stated {
                group
                    .holes
                    .iter()
                    .map(|h| solidcraft_doc::cam::CamHolePoint {
                        at: [h.centre.x, h.centre.y],
                        diameter: (h.diameter * 1000.0).round() / 1000.0,
                    })
                    .collect()
            } else {
                Vec::new()
            },
            setup: site,
            ..planned_op(group.op)
        };
        let source = match pinned(job, &spec) {
            Some(slot) => {
                spec.tool = Some(slot);
                "operator"
            }
            None => "plan",
        };
        match measure(job, &spec, Some(&stock), part_map.as_ref(), cmd) {
            Ok(m) if m.holes.len() == group.holes.len() => {
                let numbers = &m.settings;
                let tool = job.tool_for(spec.tool);
                let alternatives = if with_alternatives { alternatives(job, &spec, Some(&stock)) } else { Vec::new() };
                // **The surface the holes open on, as the rows ahead leave it** — the same reading
                // the check above took, quoted on the row so the operator can check the depth.
                let surface = stock.highest_surface_under(group.holes.iter().map(|h| h.centre));
                push_op(&mut ops, &mut stock, job, part_body, PlanOp {
                    alternatives,
                    spec: spec.clone(),
                    target: if group.op == "bore" {
                        Target::Bore {
                            loops: group.loops.clone(),
                            holes: group.holes.clone(),
                            depth: group.depth,
                            through: group.through,
                            helix: group.helix,
                        }
                    } else {
                        Target::Drill {
                            loops: group.loops.clone(),
                            holes: group.holes.clone(),
                            depth: group.depth,
                            through: group.through,
                        }
                    },
                    surface,
                    tool_source: source,
                    tool_name: tool.map_or_else(String::new, |t| t.name.clone()),
                    tool_diameter: tool.map_or(group.diameter, |t| t.tool.diameter),
                    rpm: numbers.rpm.unwrap_or(0.0),
                    feed: numbers.feed,
                    plunge: numbers.plunge,
                    stepdown: numbers.stepdown,
                    stepover: numbers.stepover,
                    est_seconds: m.seconds,
                    passes: m.levels,
                    holes: m.holes,
                    area: m.area,
                    state: state_of(job, &spec),
                    advisory: group.advice.clone(),
                    estimated: false,
                    stage: "single",
                    leave: 0.0,
                    finishes: None,
                    coverage: m.coverage.clone(),
                            winner: m.winner.clone(),
                            motion: m.motion.clone(),
                });
            }
            Ok(m) => skipped.push(PlanSkip {
                depth_mm: None,
                feature: format!(
                    "the {} holes at {}",
                    dia_text(group.diameter),
                    group.loops.iter().map(|n| format!("loop {n}")).collect::<Vec<_>>().join(", ")
                ),
                why: format!(
                    "T{} would take {} holes rather than the {} these are: another size on this face is within {} mm of the same bit, and a `{}` filters by size alone — they need two operations, which this plan cannot express",
                    group.slot,
                    m.holes.len(),
                    group.holes.len(),
                    DRILL_MATCH_MM,
                    group.op
                ), ..PlanSkip::plain() }),
            Err(e) => skipped.push(PlanSkip {
                depth_mm: None,
                feature: format!("the {} holes at {} mm deep", dia_text(group.diameter), group.depth),
                why: match clearing_order_note(part_map.as_ref(), &stock, &group.holes[0], group.depth) {
                        Some(note) => format!("the {} operation could not be planned: {e} — {note}", group.op),
                        None => format!("the {} operation could not be planned: {e}", group.op),
                    }, ..PlanSkip::plain() }),
        }
    }

    // The rack is the input, not the library: a plan names no cutter the pockets do not hold. When
    // the rack is full and features still want a cutter it has no pocket for, the plan says so once
    // — the whole part needs more tools than the machine carries, and the answer is to swap a
    // pocket rather than to read a proposal that quietly leaves holes in the program.
    let slots = usize::try_from(job.machine.atc.slots).unwrap_or(job.tools.len());
    if !unmounted.is_empty() && job.tools.len() >= slots {
        warnings.push(format!(
            "the rack's {slots} pockets are all full and {} feature(s) need a cutter none of them holds ({}): the operations above run within the rack, and these are listed under `skipped` instead of being proposed — to cut them, swap a pocket with `cam.tools.set` and plan again",
            unmounted.len(),
            unmounted.join(", ")
        ));
    }

    // A hole with no bit in the rack but a bit in the **library** is the cheapest loading there
    // is: the exact cutter, one tool change, and the hole is drilled instead of bored or pocketed.
    // The drill card's own match (0.05 mm) is what decides, so a proposal cannot invent a size, and
    // a hole no library bit matches is bored with what is mounted — or, when nothing mounted fits
    // inside it, left to `no_bit_why`, which calls it a library gap.
    for (index, hole) in &round {
        // A stated hole — a countersink's neck — is drawn by no loop, and this card asks which row
        // covers *the loop*: there is nothing to ask, and the pass above has already settled the
        // neck's cutter (a bit if the rack holds one, a mill that fits if not).
        let Some(index) = index else { continue };
        let ordinal = *index as u64 + 1;
        if job.tools.iter().any(|t| t.tool.kind == cam_core::ToolType::Drill && bit_matches(t.tool.diameter, hole.diameter)) {
            continue;
        }
        if !library_has_bit(hole.diameter) {
            continue;
        }
        // What the rack manages on this hole today, and with which cutter: the pocket or bore the
        // plan just built on the same loop. `None` when nothing mounted can reach it at all.
        let covering = ops.iter().find(|o| has_loop(&o.target, ordinal) && matches!(o.target, Target::Bore { .. } | Target::Pocket { .. }));
        let (baseline, baseline_diameter) = match covering {
            Some(o) => (Some(o.est_seconds), Some(o.tool_diameter)),
            None => (None, None),
        };
        let Some(floor) = surface.as_ref().and_then(|s| feature_floor(s, job, P2::new(hole.centre.x, hole.centre.y), hole.diameter / 2.0)) else {
            continue;
        };
        // A hole the job already drills is spoken for: the same rule as a pocket, so accepting a
        // plan does not make the next plan ask for another bit for the same hole.
        let drill_spec = CamOperation {
            id: format!("plan-{}-drill", ops.len() + 1),
            hole_diameter: Some((hole.diameter * 1000.0).round() / 1000.0),
            depth: Some(through_depth(job.stock_envelope()[2], floor.depth, floor.through)),
            setup: site,
            ..planned_op("drill")
        };
        if state_of(job, &drill_spec) != "proposed" {
            continue;
        }
        wants.push(Want {
            spec: drill_spec,
            feature: format!(
                "the {} hole at ({:.2}, {:.2})",
                dia_text(hole.diameter),
                hole.centre.x + job.frame.centre.x,
                hole.centre.y + job.frame.centre.y
            ),
            kind: "drill",
            hole: hole.diameter,
            radius: hole.diameter / 2.0,
            baseline,
            baseline_diameter,
            loop_ordinal: ordinal,
            through_centre: None,
        });
    }

    // The pockets, largest first: the big clearing pass before the small ones keeps the blank
    // stiff for as long as possible.
    shapes.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    for (index, area, advice) in shapes {
        let ordinal = index as u64 + 1;
        let Some(points) = loops.loop_at(index) else { continue };
        let centre = loops.centroid(index).unwrap_or(P2::new(0.0, 0.0));
        let radius = points.iter().map(|p| p.dist(centre)).fold(0.0_f64, f64::max);
        let inner = inner_radius(points, centre);
        let floor = match q.depth {
            Some(d) if d.is_finite() && d > 0.0 => Floor { depth: d, through: false },
            _ => match surface.as_ref().and_then(|s| feature_floor(s, job, centre, radius)) {
                Some(f) => f,
                None => {
                    skipped.push(PlanSkip {
                depth_mm: None,
                        footprint: loop_footprint(&points),
                        feature: format!("loop {ordinal} ({area:.0} mm²)"),
                        why: "the part's own surfaces give no floor under it: the loop opens out of the part, so it is a through opening rather than a pocket — cut it with a `contour` on its wall, which this plan does not propose".to_string(), ..PlanSkip::plain() });
                    continue;
                }
            },
        };
        // **A through reading is adjudicated against the whole mouth, not its centre** (t_468871db).
        //
        // `feature_floor` casts down the loop's centre and just outside its rim. A mouth that spans
        // a step, or that has a bore through the middle of the floor it keeps, is empty under that
        // centre and holds part material everywhere round it: the row was priced at the part's
        // underside and every move of it cut into the ground the loop keeps. `mouth_truth` reads the
        // mouth's whole interior off the same triangles `ThroughOpen` certifies openings with, so
        // the row either stops on the ground that is really there or is marked for what it is.
        let mut floor = floor;
        let mut column = false;
        let mut mouth_note: Option<String> = None;
        if floor.through
            && q.depth.is_none()
            && let Some(surface) = surface.as_ref()
        {
            // **A loop drawn on a tapered wall is not a pocket** (t_6846cc37). `mouth_truth` prices
            // a mouth at the highest ground the part keeps inside it, and on a countersink that is a
            // point *on the wall*: the wall's own up-facing facets answer `floor_in` the way a seat
            // does. Priced there, the row is a pocket whose finishing pass — laid out one radius
            // inside the loop to take the wall the rough left — drives the cutter's disc across the
            // mouth's rim at a depth the rim does not have. On the E13g cover lid that is 829
            // moves `cam.verify` charges at 0.52 mm into the part, and it is not a depth that can be tuned:
            // at every constant z inside a 45° funnel the cutter's disc meets the cone somewhere
            // above it. The row is named and left alone; shaping the cone takes a cutter that fits
            // it (a V-bit of the wall's own angle) or a pass that follows the wall.
            if let Some(slope) = surface.tapered_wall_inside(points, job.face_z) {
                // **The number matches the words** (t_d206004d). `feature_floor` casts down the
                // loop's centre, finds the bore a countersink opens into and hands back that void's
                // own end — a place no pass of this plan reaches, since the mouth is refused
                // outright. The ground the wall itself walks down to is the mouth's own foot
                // (`mouth_bottom`'s lowest), and that is what the refusal quotes; the hole's end is
                // recorded beside it as what the opening carries on to, never as the mouth's depth.
                let (depth, why) = tapered_mouth_refusal(surface, points, job.face_z, slope, floor.depth);
                skipped.push(PlanSkip {
                    depth_mm: Some(depth),
                    opens_to_mm: Some(floor.depth),
                    footprint: loop_footprint(&points),
                    feature: format!("loop {ordinal} ({area:.0} mm²)"),
                    why,
                    ..PlanSkip::plain()
                });
                continue;
            }
            match mouth_truth(surface, points, job.face_z) {
                Mouth::Clear => column = true,
                // **Ground standing flush with the machined face is an island, not a pocket.**
                //
                // A hole loop on a face can bound an island of the part rather than a mouth: the
                // counter of an engraved letter, a web left between two openings. The part's own
                // ground inside it stands at the face's own height, so there is nothing above it to
                // remove — and the centre ray, finding no floor *below* the face, called it an
                // opening all the way through and priced a through pocket. On the board bracket's
                // engraved side that row (loop 5, 1.5 mm²) planned a 2 mm plunge through solid part
                // — the coverage audit charged 202 of its 203 cutting moves as below the part —
                // `cam.plan.accept` then refused the row it had proposed ("a 1 mm cutter does not
                // fit in this pocket"), and `cam.verify` without it was clean: the design keeps the
                // ground, so leaving it standing is the whole program. Named, not silently dropped.
                Mouth::Floor(z) if z >= job.face_z - TOP_EPS => {
                    skipped.push(PlanSkip {
                        depth_mm: Some(-z),
                        footprint: loop_footprint(&points),
                        feature: format!("loop {ordinal} ({area:.0} mm²)"),
                        why: format!(
                            "the loop encloses the part's own ground at z = {z:.2} mm, flush with the face being machined ({:.2} mm): it bounds an island in the face — not an opening — and there is nothing above that ground this row could cut. It is left standing",
                            job.face_z
                        ),
                        ..PlanSkip::plain()
                    });
                    continue;
                }
                Mouth::Floor(z) if -z > 1e-3 && -z < floor.depth - 1e-3 => {
                    mouth_note = Some(format!(
                        "the mouth is not open all the way through: the part keeps its own surface at z = {z:.2} mm inside the loop — the centre of the loop happens to stand over a hole, but the ground round it is the part — so this pass stops on that surface at {:.2} mm rather than cutting through to {:.2} mm; a single depth cannot also take the deeper void beside it without cutting into what the part keeps",
                        -z, floor.depth
                    ));
                    floor = Floor { depth: -z, through: false };
                }
                _ => {}
            }
        }

        // **A mouth whose own bottom is not one plane is not a pocket** (t_e860e321).
        //
        // The reading above prices a mouth at the highest ground the part keeps in it, which is the
        // whole story for a flat floor and none of it for a cone, a countersink or a moulded dish.
        // On the E13g cover lid's face 9 six Ø6.6 mm loops bound 45° countersinks: `feature_floor`
        // saw the Ø3.4 bore their centre opens into and called them openings, `floor_in` read the
        // wall at the height its facets reach (1.03 mm below the blank's top, 0.53 mm below the
        // machined face), the plan took that for a floor and laid a T1 rough and a T2 finish over
        // each — and `cam.verify` charged 1258 gouges to the six finishing rows, every one of them
        // "the part is at z = -0.51 mm and the tool is at z = -1.03 mm". No depth fixes that: at
        // every constant z inside a funnel the cutter's disc crosses the wall above it, and the flat
        // floor the row promises is a surface the design does not have.
        //
        // `mouth_bottom` reads the ground across the mouth's whole interior, on the same triangles
        // `cam.verify` builds its height map from. A floor answers one height (a step or a bore
        // under it keeps a plateau half the mouth wide, and a drafted wall climbs away from a seat
        // half the mouth wide); a taper or a dish answers a different height at every ray. The row
        // is named and left alone, with the design's own face number when the body's face list can
        // match one, so the operator can check the refusal against `model.faces` rather than take
        // the planner's word for the sampling.
        if q.depth.is_none()
            && !column
            && let Some(surface) = surface.as_ref()
            && let Some(bottom) = surface.mouth_bottom(points, job.face_z)
            && !bottom.is_one_floor()
        {
            let ring = Region::new(vec![points.to_vec()]);
            let closing = part_body.and_then(|b| non_planar_face_closing(b, &job.frame, &ring, area));
            let face_words = closing.map_or_else(String::new, |(index, face_area)| {
                format!(
                    "; the design says the same: face {index} of `{}`, {face_area:.2} mm², carries no plane normal in `model.faces` — it is the surface this loop bounds",
                    job.body
                )
            });
            let (kind, face, area_mm2) = closing.map_or(("feature", None, None), |(index, face_area)| ("face", Some(index as u64), Some(face_area)));
            skipped.push(PlanSkip {
                feature: format!("loop {ordinal} ({area:.0} mm²)"),
                footprint: loop_footprint(&points),
                why: format!(
                    "the loop's own bottom is not one plane: the part's ground inside it stands at {high:.2} mm at its highest and {low:.2} mm at its lowest (z in the stock frame), and only {top:.0} % of it is within {tol:.2} mm of the top, so no single depth is that surface. The loop is drawn on a cone or a dish — a countersink, a drilled point, a moulded hollow — and a 2.5D pass over it is priced in one depth while its finishing ring rides a cutter radius inside the rim: at every constant z the disc meets the wall above it, which is a run of gouges in `cam.verify` and no post at all. It is left alone: shaping it takes a cutter shaped like the wall (a V-bit or countersink bit of the wall's own angle) or a pass that follows it (`waterline` or `parallel` on a ball nose){face_words}",
                    high = bottom.highest,
                    low = bottom.lowest,
                    top = bottom.top_share * 100.0,
                    tol = MOUTH_FLAT_MM,
                ),
                depth_mm: Some(-bottom.lowest),
                kind,
                face,
                area_mm2,
                opens_to_mm: None,
                width_mm: None,
            });
            continue;
        }
        // **A row may not descend below the shallowest ground its own mouth keeps.**
        //
        // `feature_floor` casts down the loop's centre, so a mouth whose centre happens to stand
        // over a deeper void is priced at that void's floor for its whole area. The same reading
        // bites when the loop's rim itself straddles two floors: on the operator's E13g lid,
        // `b-plan-15-pocket` (side B) is a loop whose own ground stands at -12.95 mm under most of
        // its rim and at -21.05 mm under the rest, and the row was laid at 21.05 mm — so it takes
        // the part's own floor down to a shelf the design never asked for, and `cam.verify` says so:
        // "the part is at z = -12.95 mm and the tool is at -21.05 mm" at (26.67, -40.14) mm.
        // On the miniature this card was written against (a Ø40 bowl with a 0.60 mm slit five
        // millimetres under its floor, across its centre) the same row was five millimetres deep into
        // the part over thousands of moves.
        //
        // `mouth_bottom` walks the loop and tallies the ground under it: the shallowest ground it
        // finds is the floor this row may keep, and any deeper ground inside the mouth is somebody
        // else's row (a level of its own, or nothing this rack can reach). Taking the shallowest is
        // the honest depth in both cases; the note says which deeper ground was left and why a
        // single depth cannot also take it.
        if q.depth.is_none()
            && !column
            && mouth_note.is_none()
            && std::env::var_os("SC_NO_MOUTH_FLOOR").is_none()
            && let Some(surface) = surface.as_ref()
            && let Some(bottom) = surface.mouth_bottom(points, job.face_z)
            && bottom.highest.is_finite()
            && bottom.lowest.is_finite()
            && (floor.depth + bottom.highest).abs() > MOUTH_FLAT_MM
            && floor.depth > 1e-3
        {
            let level_of = bottom.highest;
            let share = bottom.top_share;
            let rests = bottom.floor_share;
            {
                mouth_note = Some(format!(
                    "the shallowest ground this loop's own rim stands on is z = {level_of:.2} mm ({share:.0} % of the rim), and the ground runs deeper than that — to z = {low:.2} mm under another {rests:.0} % of it: this pass stops on the shallowest floor at {depth:.2} mm below the top of the blank and leaves the deeper ground as the design draws it — a single depth cannot also take it without cutting into what the part keeps",
                    low = bottom.lowest,
                    depth = -level_of
                ));
                floor.depth = -level_of;
            }
        }
        // **What the flip left under this loop, and what the row may command.** A carried stock
        // is setup A's block, so the material in this region is what A did not take: a loop with
        // none left anywhere is already open and is not cut again, and a floor deeper than the
        // material that stands would be a pass through air the plate does not have.
        //
        // Where the cut does reach A's opening it goes [`CLEANUP_MM`] past it, so the two sides
        // meet in a clean step instead of leaving a feather where one floor stops and the other
        // starts. The row states the material, the overlap, and how much of the region was
        // already open — all three numbers the operator can check.
        // **A loop whose floor is already open removes nothing.** Earlier rows in this setup (such
        // as the facing pass reaching `floor.depth`, or a level pocket clearing the seat inside a
        // stepped bore) may already have cleared all cutter-reachable stock down to `floor.depth`.
        // Re-running a rough + finish pocket over that loop cuts 100% pure air (e.g. cover lid's
        // `b-plan-13-pocket-finish` at z = -1.95 after `b-plan-1-face` at -1.95, or main lid's
        // `b-plan-49-pocket` after `b-plan-48-pocket` + setup A's through-bore).
        if floor.depth > 1e-6
            && let Some(region) = region_of_loops(&job.loops, &[ordinal])
            && let Some(open) = stock_open_below(job.stock.size, &region, &stock, floor.depth)
        {
            let probe_check = CamOperation {
                id: format!("plan-{}-pocket", ops.len() + 1),
                region: Some(CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column, silhouette: false }),
                depth: Some(floor.depth),
                setup: site,
                ..planned_op("pocket")
            };
            let already_here = state_of(job, &probe_check) == "present";
            // R13-P2-01: When the job holds an active roughing pocket on this loop leaving a
            // positive wall allowance (`stock_to_leave > 0`) with no finishing pass yet, the
            // cleared interior does NOT mean the feature is finished — never skip the loop and
            // starve the required finishing pass!
            let has_unfinished_rough = !already_here
                && job.setup.operations.iter().any(|o| {
                    !job.declined_ids.contains(&o.id)
                        && op_key(o) == op_key(&probe_check)
                        && o.cut.stock_to_leave.unwrap_or(0.0) > 1e-4
                        && o.depth.is_none_or(|ed| ed + 0.05 >= floor.depth)
                });
            let rem = region.difference(&open).unwrap_or_else(|_| region.clone());
            let narrowest_r = narrowest_mill(job) / 2.0;
            // R19-P0-02: A cutter may ride inside already-cleared space of `region` while trimming
            // an adjacent residual perimeter wall, so feasible coverage is the swept reach of valid
            // cutter centers in `region` intersected with `rem` (never eroding `rem` alone!).
            let reachable_rem = if narrowest_r.is_finite() && narrowest_r > 0.0 {
                let swept_reach = region.inflate(-narrowest_r).inflate(narrowest_r);
                swept_reach
                    .intersection(&rem)
                    .map_or_else(|_| rem.area().abs(), |r| r.area().abs())
            } else {
                rem.area().abs()
            };
            if !already_here && !has_unfinished_rough && reachable_rem <= 1e-3 && area >= 1.0 {
                let stood = stock.depth_at(centre.x, centre.y);
                let feature = format!("loop {ordinal} ({area:.0} mm²)");
                skipped.push(PlanSkip {
                    depth_mm: Some(floor.depth),
                    feature,
                    why: format!(
                        "the rows ahead of this one already clear loop {ordinal} down to {depth:.2} mm (the stock stands at {stood:.2} mm below the top of the blank here), so cutting it again would remove nothing",
                        depth = floor.depth
                    ),
                    ..PlanSkip::plain()
                });
                continue;
            }
        }
        let mut carried_note: Option<String> = None;
        if carried && let Some(region) = region_of_loops(&job.loops, &[ordinal]) {
            let left = stock.most_material_in(&region);
            if left <= crate::cmd::cam_stock::GONE_MM {
                let (open, cells) = stock.open_share_in(&region);
                let at_start = carried_at_start.as_ref().map_or(0.0, |s| s.most_material_in(&region));
                let feature = format!("loop {ordinal} ({area:.0} mm²)");
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: feature.clone(),
                    why: emptied_words(
                        job,
                        part_body,
                        &ops,
                        before,
                        at_start,
                        left,
                        centre,
                        &feature,
                        &format!(" ({open} of {cells} cells of this loop stand open)"),
                    ), ..PlanSkip::plain() });
                continue;
            }
            let (open, cells) = stock.open_share_in(&region);
            // **How deep that material is, and where it starts.** `most_material_in` answers a
            // *thickness*, measured down from the highest surface standing in the region — not a
            // depth below the top of the blank. The two are the same number only while nothing has
            // been cut there: a region the rows ahead have already taken down stands from
            // `highest_surface_in`, and adding the thickness to the blank's top instead of to that
            // surface commands a depth *above* the material. On the E13g lid's Ø42.20 opening
            // (`loop 2` of the turned-over body) the surface the rows ahead leave is at −22.55 mm
            // and 9.00 mm of material stands under it, and the pass was commanded 9.00 + 1.00 =
            // 10.00 mm — 12.55 mm above that material, so it cut air and left 7.80 mm of the
            // column standing (t_b4be9a31).
            let surface = stock.highest_surface_in(&region);
            let bottom = carried_bottom(surface, left).max(stock.deepest_surviving_depth_in(&region));
            let reach = bottom + CLEANUP_MM;
            if floor.depth > reach + 1e-6 {
                carried_note = Some(format!(
                    "the part's floor is {:.2} mm down, but only {:.2} mm of material stands under this face, from the surface at z = {:.2} mm the rows ahead leave — setup {before} took the rest from the other side — so the pass stops at {:.2} mm, {:.2} mm past that material so the two cuts meet without a feather",
                    floor.depth, left, surface, reach, CLEANUP_MM
                ));
                floor.depth = reach;
            } else {
                carried_note = Some(format!(
                    "the material under this face is {:.2} mm deep, from the surface at z = {:.2} mm the rows ahead leave to {:.2} mm — what setup {before} left when it cut the other side{}{}",
                    left,
                    surface,
                    -bottom,
                    if open > 0 {
                        format!(" — and {open} of {cells} cells of this loop already stand open into setup {before}'s work")
                    } else {
                        String::new()
                    },
                    if floor.depth > bottom + 1e-6 {
                        format!(", so the floor at {:.2} mm breaks through into it and the last {:.2} mm is air", floor.depth, floor.depth - bottom)
                    } else {
                        format!(", and the part's floor at {:.2} mm leaves {:.2} mm of that material under the cut", floor.depth, bottom - floor.depth)
                    }
                ));
            }
        }
        // The widest cutter that clears it: the rack's flat cutters, widest first, each tried by
        // planning the operation — the planner itself is the authority on whether a cutter fits.
        // A cutter the operator pinned on this feature is tried first, and kept if it fits.
        let probe = CamOperation {
            id: format!("plan-{}-pocket", ops.len() + 1),
            // `column` is written only where the mouth is proven empty at every height
            // ([`mouth_truth`]): a row that cuts a void is priced and accepted as one.
            region: Some(CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column, silhouette: false }),
            depth: Some(floor.depth),
            setup: site,
            ..planned_op("pocket")
        };
        let pin = pinned_for_stage(job, &probe, PinStage::Rough);
        let mut candidates = mills_widest_first(job);
        if let Some(slot) = pin {
            candidates.sort_by_key(|t| if t.number == slot { 0 } else { 1 });
        }
        // The cutter that runs it, decided in two steps so a plan never measures more than it can
        // afford to measure:
        //
        // 1. **The work**, from the loop's own size and each cutter's numbers. Inside the budget
        //    the operation is planned for real — `measure` is still the authority on whether the
        //    cutter fits.
        // 2. **Over the budget**, the row is *priced* instead of generated: rings, path and time
        //    from the same arithmetic, the coarsest stepover that brings the rings closest to the
        //    budget, and the path itself made when the operator accepts it. The feature is still
        //    proposed — a plan that refuses to propose is the failure this card is about.
        //
        // A cutter the operator pinned is tried first and honoured either way.
        let mut chosen: Option<(JobTool, Measured)> = None;
        let mut priced: Option<(JobTool, Work)> = None;
        let mut refusals: Vec<(f64, String)> = Vec::new();
        for tool in candidates {
            if tool.tool.diameter > 2.0 * inner + 1e-9 {
                refusals.push((tool.tool.diameter, format!("T{} is wider than the loop's {inner:.2} mm half-width", tool.number)));
                continue;
            }
            let work = pocket_work(area, inner, tool.tool.diameter, &tool.settings, floor.depth);
            // **A row priced from geometry is never measured**, so the one refusal geometry
            // cannot settle — a cut deeper than the cutter's flute — has to be made here.
            // Without it the flip planner's own proposals came back at depths past the mill's
            // flutes and `cam.plan.accept`, which measures every row it takes, refused a plan the
            // panel had just offered ("depth … is deeper than tool … flute length"). A proposal
            // its own acceptance path will not take is not a proposal.
            let wall_top = region_of_loops(&job.loops, &[ordinal]).map_or(0.0, |region| {
                let halo = region.inflate(tool.shank.max(tool.tool.diameter) / 2.0 + cam_core::ops::SHANK_CLEARANCE_MM);
                stock.highest_surface_in(&halo)
            });
            let cut = (floor.depth + wall_top.min(0.0)).max(0.0);
            let flute = tool.tool.flute_length;
            if crate::cmd::cam::plan::wall_relief(tool) + 1e-9 < cam_core::ops::SHANK_CLEARANCE_MM && cut > flute + 1e-9 {
                refusals.push((
                    tool.tool.diameter,
                    format!(
                        "T{}: this cut reaches {cut:.2} mm below the surrounding wall, deeper than its {flute:.2} mm flute — the cutter body above the flutes would be in the wall at the floor",
                        tool.number
                    ),
                ));
                continue;
            }
            if !work.fits(inner) {
                priced = Some((tool.clone(), work));
                break;
            }
            let spec = CamOperation { tool: Some(tool.number), ..probe.clone() };
            match measure(job, &rough_probe(q, tool, &spec), Some(&stock), part_map.as_ref(), cmd) {
                Ok(m) => {
                    chosen = Some((tool.clone(), m));
                    break;
                }
                Err(e) => refusals.push((tool.tool.diameter, format!("T{}: {e}", tool.number))),
            }
        }
        if let Some((tool, work)) = priced {
            let coarser = work.within_budget_stepover(inner, tool.tool.diameter);
            let stepover = coarser.unwrap_or(work.stepover);
            let settled = pocket_work(
                area,
                inner,
                tool.tool.diameter,
                &Settings { stepover, ..tool.settings },
                floor.depth,
            );
            let id = format!("plan-{}-pocket", ops.len() + 1);
            let mut spec = CamOperation {
                id: id.clone(),
                tool: Some(tool.number),
                region: Some(CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column, silhouette: false }),
                depth: Some(floor.depth),
                cut: solidcraft_doc::cam::CamOverrides { stepover: coarser, ..Default::default() },
                setup: site,
                ..planned_op("pocket")
            };
            // The sequence is the same one a measured pocket gets: a priced row is still a rough,
            // and the allowance it leaves is still the finishing pass's number. Pricing the
            // finishing pass on one loop is a fraction of the work this row exists to avoid.
            let (stage, leave, finish, note) = sequence(job, &spec, ordinal, floor.depth, floor.through, inner, &tool, false, Some(&stock), cmd, &id);
            if leave > 1e-9 {
                spec.cut.stock_to_leave = Some(leave);
            }
            let rows = format!(
                "{}; at T{}'s own {:.2} mm stepover this feature is {}",
                budget_words(&work, inner),
                tool.number,
                work.stepover,
                cost_words(&work, &tool)
            );
            let take = match coarser {
                Some(s) => format!(
                    "the plan proposes a {s:.2} mm step ({:.0} % of the cutter) — {} — and generates the path when you accept the row",
                    s / tool.tool.diameter * 100.0,
                    cost_words(&settled, &tool)
                ),
                None => "the plan keeps the cutter's own stepover and generates the path when you accept the row".to_string(),
            };
            // The surface this pocket opens on, as the rows ahead leave it.
            let surface = region_of_loops(&job.loops, &[ordinal]).map_or(0.0, |r| stock.highest_surface_in(&r));
            push_op(&mut ops, &mut stock, job, part_body, PlanOp {
                alternatives: Vec::new(),
                spec: spec.clone(),
                target: Target::Pocket { loops: vec![ordinal], area, depth: floor.depth, through: floor.through },
                surface,
                tool_source: if pin == Some(tool.number) { "operator" } else { "plan" },
                tool_name: tool.name.clone(),
                tool_diameter: tool.tool.diameter,
                rpm: tool.settings.rpm.unwrap_or(0.0),
                feed: tool.settings.feed,
                plunge: tool.settings.plunge,
                stepdown: tool.settings.stepdown,
                stepover: settled.stepover,
                est_seconds: settled.seconds,
                passes: settled.levels,
                holes: Vec::new(),
                area,
                state: state_of(job, &spec),
                advisory: Some(format!(
                    "{rows}; {take}{}{}{}{}",
                    note.map_or_else(String::new, |n| format!("; {n}")),
                    carried_note.clone().map_or_else(String::new, |n| format!("; {n}")),
                    mouth_note.clone().map_or_else(String::new, |n| format!("; {n}")),
                    wider_mill_advice(inner, area, settled.levels, &tool).map_or_else(String::new, |a| format!("; {a}"))
                )),
                estimated: true,
                stage,
                leave,
                finishes: None,
                coverage: None,
                winner: None,
                motion: Vec::new(),
            });
            if let Some(finish) = finish {
                push_op(&mut ops, &mut stock, job, part_body, finish);
            }
            let hole_level_state = if state_of(job, &spec) == "present" { "present" } else { "planned" };
            for lvl in &mut levels {
                if lvl.state == "covered"
                    && lvl.operation.is_none()
                    && (lvl.z + floor.depth).abs() <= 0.15
                    && (lvl.area_mm2 - area).abs() <= area.max(lvl.area_mm2) * 0.10
                {
                    lvl.state = hole_level_state;
                    lvl.operation = Some(spec.id.clone());
                }
            }
            continue;
        }
        let Some((tool, m)) = chosen else {
            let widest = refusals.first().map_or(0.0, |(d, _)| *d);
            let why = refusals.first().map_or_else(|| "no flat cutter is mounted".to_string(), |(_, e)| e.clone());
            // **A groove no mill can stand in is not a pocket a library mill would rescue.** Every
            // cutter the pocket pass knows is a disc, and a disc wider than the groove is refused
            // whatever its maker; the op that cuts one is an `engrave`, following the loop with a
            // cone. So a loop narrower than the narrowest mill is answered in those words —
            // naming the bit that would do it — and is not offered to `needs_loading` as a
            // pocket, which would propose buying a mill that cannot cut it either.
            let narrowest = narrowest_mill(job);
            if 2.0 * inner < narrowest - 1e-9 {
                let cone_words = match job.tools.iter().find(|t| t.tool.kind == cam_core::ToolType::Cone) {
                    Some(t) => format!(
                        "T{} is the rack's engraving bit and its {} mm point is not under the groove's {inner:.3} mm half-width",
                        t.number,
                        dia_word(t.tool.tip_diameter)
                    ),
                    None => format!(
                        "the rack holds no engraving bit — mount one (`kind: \"engraving\"`, `tip_angle`, and a `tip_diameter` under {:.3} mm), and the plan follows this loop with an `engrave` row",
                        2.0 * inner
                    ),
                };
                let mills = if narrowest.is_finite() {
                    format!("the narrowest mill is {}, wider than the groove", dia_word(narrowest))
                } else {
                    "the rack holds no mill at all".to_string()
                };
                skipped.push(PlanSkip {
                    depth_mm: None,
                    feature: format!("loop {ordinal} ({area:.0} mm²)"),
                    why: format!(
                        "loop {ordinal} is a modelled groove {:.3} mm across at its surface and no cutter in the rack can cut \
                         it: {mills}, and {cone_words}. An engraving bit cuts it at its own width — the loop the model draws \
                         is the line — and `engraving-bits/single-flute-engraving-30-deg-1mm` is a library bit that would",
                        2.0 * inner,
                    ),
                    ..PlanSkip::plain()
                });
                continue;
            }
            // Nothing mounted clears it. A library mill that does is the whole answer; the want
            // carries the loop and the room it gives a cutter, so `choose_loads` can pick one.
            if pin.is_none() {
                wants.push(Want {
                    spec: probe.clone(),
                    feature: feature_words(area, radius, ordinal),
                    kind: "pocket",
                    hole: 0.0,
                    radius,
                    baseline: None,
                    baseline_diameter: refusals.first().map(|(d, _)| *d),
                    loop_ordinal: ordinal,
                    through_centre: None,
                });
            }
            skipped.push(PlanSkip {
                depth_mm: None,
                feature: format!("loop {ordinal} ({area:.0} mm²)"),
                why: format!("no cutter in the rack clears it: the widest, {:.3} mm, refuses it — {why}", widest), ..PlanSkip::plain() });
            continue;
        };
        let id = format!("plan-{}-pocket", ops.len() + 1);
        let mut spec = CamOperation {
            id: id.clone(),
            tool: Some(tool.number),
            region: Some(CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column, silhouette: false }),
            depth: Some(floor.depth),
            setup: site,
            ..planned_op("pocket")
        };
        // **Rough, then finish — with two cutters.** The row that clears this pocket leaves the
        // allowance its material's preset states, and the row after it takes exactly that off with
        // a different cutter. `sequence` is the rule; this only writes what it answers.
        let (stage, leave, finish, note) = sequence(job, &spec, ordinal, floor.depth, floor.through, inner, &tool, with_alternatives, Some(&stock), cmd, &id);
        if leave > 1e-9 {
            spec.cut.stock_to_leave = Some(leave);
        }
        // R13-P1-07: Re-measure the roughing pass with its positive allowance; if shrinking by
        // `leave` fails to fit, fall back cleanly to a consistent single-pass specification
        // (`stock_to_leave = None`, no finish row) instead of pairing positive allowance with
        // incompatible zero-allowance motion!
        let (stage, leave, finish, note, m) = if leave > 1e-9 {
            match measure(job, &rough_probe(q, &tool, &spec), Some(&stock), part_map.as_ref(), cmd) {
                Ok(rough_m) => (stage, leave, finish, note, rough_m),
                Err(why) => {
                    spec.cut.stock_to_leave = None;
                    (
                        "single",
                        0.0,
                        None,
                        Some(format!(
                            "this pass takes the wall to size in one pass because leaving {leave:.2} mm allowance did not fit: {why}"
                        )),
                        m,
                    )
                }
            }
        } else {
            (stage, leave, finish, note, m)
        };
        let numbers = &m.settings;
        let mut told: Vec<String> = Vec::new();
        told.extend(advice.clone());
        told.extend(note.clone());
        // What the flip left standing under this loop, and the overlap the row takes past it: a
        // carried setup's row states both numbers, so the join between the two sides is a number
        // the operator can check rather than where the last setup happened to stop.
        told.extend(carried_note.clone());
        // What the mouth keeps inside it, when the centre ray said "no floor of its own": the row's
        // depth is the ground the part really stands on, and it says so.
        told.extend(mouth_note.clone());
        // **The wider-mill advice is said here, once.** It used to be written into the opening's
        // shape advice as well, so the Ø26.6 row carried the same Ø6 twice: the shape copy priced
        // 2.1 m of T1 path (correct — six depth levels), and this row's copy priced 21.3 m because
        // it was handed `m.passes`, a count of the helix's ramp steps rather than levels. The row is
        // the only place it belongs: it knows the cutter that actually runs and the levels its own
        // path cuts (t_6b1c8c5a).
        told.extend(wider_mill_advice(inner, area, m.levels.max(1), &tool));
        let alternatives = if with_alternatives { alternatives(job, &spec, Some(&stock)) } else { Vec::new() };
        // The surface this pocket opens on, as the rows ahead leave it.
        let surface = region_of_loops(&job.loops, &[ordinal]).map_or(0.0, |r| stock.highest_surface_in(&r));
        push_op(&mut ops, &mut stock, job, part_body, PlanOp {
            alternatives,
            spec: spec.clone(),
            target: Target::Pocket { loops: vec![ordinal], area: m.area, depth: floor.depth, through: floor.through },
            surface,
            tool_source: if pin == Some(tool.number) { "operator" } else { "plan" },
            tool_name: tool.name.clone(),
            tool_diameter: tool.tool.diameter,
            rpm: numbers.rpm.unwrap_or(0.0),
            feed: numbers.feed,
            plunge: numbers.plunge,
            stepdown: numbers.stepdown,
            stepover: numbers.stepover,
            est_seconds: m.seconds,
            passes: m.levels,
            holes: Vec::new(),
            area: m.area,
            state: state_of(job, &spec),
            advisory: (!told.is_empty()).then(|| told.join("; ")),
            estimated: false,
            stage,
            leave,
            finishes: None,
            coverage: m.coverage.clone(),
                            winner: m.winner.clone(),
                            motion: m.motion.clone(),
        });
        if let Some(finish) = finish {
            push_op(&mut ops, &mut stock, job, part_body, finish);
        }
        let hole_level_state = if state_of(job, &spec) == "present" { "present" } else { "planned" };
        for lvl in &mut levels {
            if lvl.state == "covered"
                && lvl.operation.is_none()
                && (lvl.z + floor.depth).abs() <= 0.15
                && (lvl.area_mm2 - m.area).abs() <= m.area.max(lvl.area_mm2) * 0.10
            {
                lvl.state = hole_level_state;
                lvl.operation = Some(spec.id.clone());
            }
        }
        // Prefer what is mounted — but propose the wider mill when it would clear this pocket
        // several times sooner. Two rules meet here, and neither is optional:
        //
        // * the operator's rule for *this row*: it runs on the bench's cutter, with its price in
        //   `advisory`, and nothing about it is a refusal or a demand;
        // * `auto_load`'s rule for *the rack* (default on): the plan also names the cutter that
        //   would do it in a fraction of the time, in `needs_loading`, so accepting the plan
        //   mounts it and the program is already the one he wanted to cut. `auto_load: false`, or
        //   an operator's pin on this operation, is the mounted-rack planner exactly.
        //
        // The saving is measured, not guessed: `choose_loads` plans the wider cutter on this same
        // loop and only keeps it when it is materially faster.
        //
        // It is proposed for a genuinely **wide** pocket — the floor is more than twice the
        // mounted cutter across (`radius`, the loop's furthest point from its centre) — because
        // that is where a small cutter stops being a choice and starts being the whole cost: the
        // Ø26.6 opening on a Ø3.175 mill is seven clearing rings, and a Ø6 turns it into three.
        // A Ø6 in a 20 mm pocket is already the right cutter, and re-tooling it would spend a
        // pocket on minutes nobody is waiting for.
        // A pocket the job already holds an operation for is the operator's decision, not a gap to
        // fill: proposing a wider mill for it again would re-open the same question every time the
        // panel polls, and after an accepted proposal it would ask for the *next* size up forever.
        if pin.is_none() && m.area >= 150.0 && radius > tool.tool.diameter * 2.0 && state_of(job, &spec) == "proposed" {
            wants.push(Want {
                spec: probe.clone(),
                feature: feature_words(m.area, radius, ordinal),
                kind: "pocket",
                hole: 0.0,
                radius,
                baseline: Some(m.seconds),
                baseline_diameter: Some(tool.tool.diameter),
                loop_ordinal: ordinal,
                through_centre: None,
            });
        }
    }

    plan_stage(s, cmd, "the holes right through the part", ops.len())?;
    // --- 4: the holes right through the part, cut from this side too --------
    //
    // **A through-opening is the one feature both programs owe.** Every other feature belongs to the
    // side its mouth is on: this setup plans the loops of *its* face, the levels below it, and
    // nothing else. A hole through the part is not like that, because `cam.verify` checks each setup
    // from the blank on its own — `cam/checks.rs` starts side A's check at `None`, the whole plate —
    // so the column of stock standing in an opening is charged to whichever side the checker is
    // looking at, whichever side planned it. On the E13g lid the Ø42.20 bore's mouth is on the
    // turned-over face: side B had a row for it, side A had no loop, no level and no row over it at
    // all, and 46808 cells — 937 mm², 25.00 mm of blank — stood inside the part's own hole in
    // side A's check, under `plan-1-face`'s own footprint (t_b4be9a31).
    //
    // So each setup that still has material over an opening cuts its own side of the column, to the
    // part's own underside (plus [`BREAKTHROUGH`]) and no further: below that is the seat holding
    // the part, and the row says so. Which openings exist is not this setup's opinion — it is read
    // off the part's own faces ([`ThroughOpen`]), so a face whose loop set does not carry the mouth
    // still owes the row.
    if !job.is_rotary()
        && let Some(_surface) = surface.as_ref()
        && !throughs.is_empty()
    {
        // The part's own underside, mm below the top of the blank: the blank's thickness less the
        // seat this setup leaves *under* the part. `part_offset_of` reads that seat in this setup's
        // frame (it mirrors the offset for a turned block), so the number is the underside the
        // checker judges the program against, not a nominal one.
        let seat = crate::cmd::cam::part_offset_of(job, site).get(2).copied().unwrap_or(0.0);
        let global_floor = (job.stock.size[2] - seat).max(0.0);
        for open in &throughs {
            let region = Region::new(vec![open.ring.clone()]);
            // Measure this hole's own underside at its rim (matching `cam.verify`'s "its own
            // underside at the hole's rim"): a flange bolt hole whose flange ends at z = -8.90 mm
            // only needs to clear past -8.90 mm, not drill 16 mm into waste stock below the flange.
            let floor = part_map
                .as_ref()
                .and_then(|part| {
                    let rim = region.inflate(part.cell_mm.max(0.5) * 1.5);
                    let mut deepest_rim = f64::INFINITY;
                    for lp in rim.loops() {
                        let n = lp.len();
                        if n < 3 {
                            continue;
                        }
                        let stride = (n / 64).max(1);
                        for i in (0..n).step_by(stride) {
                            let pt = lp[i];
                            if part.present_at(pt.x, pt.y) {
                                let bot = part.floor_at(pt.x, pt.y);
                                if bot.is_finite() && bot < deepest_rim {
                                    deepest_rim = bot;
                                }
                            }
                        }
                    }
                    (deepest_rim.is_finite() && deepest_rim < 0.0)
                        .then_some((-deepest_rim).min(global_floor))
                })
                .unwrap_or(global_floor);
            let depth = through_depth(job.stock_envelope()[2], floor, true);
            let diameter = 2.0 * open.radius;
            let feature = format!(
                "the {} opening at ({:.2}, {:.2}) — a hole right through the part",
                dia_text(diameter),
                open.centre.x + job.frame.centre.x,
                open.centre.y + job.frame.centre.y
            );
            let id = format!("plan-{}-through", ops.len() + 1);
            let probe_spec = CamOperation {
                id: id.clone(),
                tool: None,
                region: Some(CamRegion {
                    loops: Vec::new(),
                    polygon: open.ring.iter().map(|p| [p.x, p.y]).collect(),
                    sketch: None,
                    column: true,
                    silhouette: false,
                }),
                depth: Some(depth),
                setup: site,
                ..planned_op("pocket")
            };
            let already_present = state_of(job, &probe_spec) == "present";
            // **Nothing standing means somebody already took it.** Probe the interior core (clear
            // of single grazing dexel cells on the circular wall) so an already-drilled Ø3.4 bore
            // is not re-planned due to one boundary pixel on the rim. Also skip when the interior
            // is already cleared down to this hole's own underside (`depth`).
            let inset_r = stock.cell_mm().min(open.radius * 0.45);
            let core = if inset_r > 1e-3 { region.inflate(-inset_r) } else { Region::empty() };
            let probe_reg = if core.is_empty() { &region } else { &core };
            let left = stock.most_material_in(probe_reg);
            let already_past_floor = stock.highest_surface_in(probe_reg) <= -(floor - crate::cmd::cam_waste::AIR_TOL_MM);
            if (left <= crate::cmd::cam_stock::GONE_MM || already_past_floor) && !already_present {
                let at_start = carried_at_start.as_ref().map_or(left, |s| s.most_material_in(probe_reg));
                skipped.push(PlanSkip {
                    depth_mm: Some(depth),
                    feature: feature.clone(),
                    why: emptied_words(job, part_body, &ops, before, at_start, if already_past_floor { 0.0 } else { left }, open.centre, &feature, ""),
                    ..PlanSkip::plain()
                });
                continue;
            }
            let inner = inner_radius(&open.ring, open.centre);
            // The surface this row starts on, as the rows ahead leave it: a carried block is not at
            // the blank's top over an opening the other side already cut into.
            let surface_z = stock.highest_surface_in(&region);
            let pin = pinned(job, &probe_spec);
            let mut candidates = flat_mills_widest_first(job);
            if let Some(slot) = pin {
                candidates.sort_by_key(|t| if t.number == slot { 0 } else { 1 });
            }
            let mut priced: Option<JobTool> = None;
            let mut refusals: Vec<String> = Vec::new();
            for tool in candidates {
                // A cutter must fit inside the mouth with room to orbit it: the same rule a pocket
                // is held to, and the reason a Ø42.20 opening runs on the Ø12.7 rather than the
                // Ø3.175 that would need a hundred and thirty rings.
                if tool.tool.diameter > 2.0 * inner + 1e-9 {
                    refusals.push(format!("T{} is wider than the mouth's {inner:.2} mm half-width", tool.number));
                    continue;
                }
                // **A priced row keeps the flute rule its acceptance keeps.** `cam.plan.accept`
                // measures every row it takes against the **blank's top**, and a cut that reaches
                // past the flutes with a wall against the shank is refused there — so it is refused
                // here, with that same ruler, or the panel offers a plan its own acceptance throws
                // back. Measuring this row's cut from the *local surface* instead (which is what the
                // row's own depth is added to) made a Ø3.4 hole with 0.70 mm of column left read as
                // a 0.70 mm cut when it is 25.30 mm below the blank's top, so the row was offered and
                // `cam.plan.accept` refused it on T1's 17 mm flute — 12 fixtures red (t_b4be9a31).
                let shank_r = tool.shank.max(tool.tool.diameter) / 2.0;
                let halo = region.inflate(shank_r + cam_core::ops::SHANK_CLEARANCE_MM);
                let wall_top = if halo.is_empty() { 0.0 } else { stock.highest_surface_in(&halo) };
                let cut = (depth + wall_top.min(0.0)).max(0.0);
                let room = crate::cmd::cam::plan::wall_relief(tool);
                let flute = tool.tool.flute_length;
                if flute.is_finite() && flute > 0.0 && cut > flute + 1e-9 && room + 1e-9 < cam_core::ops::SHANK_CLEARANCE_MM {
                    refusals.push(format!(
                        "T{}: the row cuts to {depth:.2} mm below the top of the blank ({cut:.2} mm below the surrounding wall at z = {wall_top:.2} mm, from the surface at z = {surface_z:.2} mm the rows ahead leave), deeper than its {flute:.2} mm flute, and the wall stands only {room:.2} mm from its shank",
                        tool.number,
                    ));
                    continue;
                }
                priced = Some(tool.clone());
                break;
            }
            let Some(tool) = priced else {
                let why = refusals.first().cloned().unwrap_or_else(|| "no flat cutter is mounted".to_string());
                skipped.push(PlanSkip {
                    depth_mm: Some(depth),
                    feature,
                    why: format!(
                        "no cutter in the rack can clear it through: {why}. A hole right through the part has to be cut from *this* side as well as the other — the column of stock in it is charged to this setup's own check — so without a cutter that reaches {depth:.2} mm it stays listed here rather than being cut into the part"
                    ), ..PlanSkip::plain() });
                continue;
            };
            let work = pocket_work(open.area, inner, tool.tool.diameter, &tool.settings, depth);
            let mut spec = probe_spec.clone();
            spec.tool = Some(tool.number);
            // What the flip left over this opening, when this block is the other setup's remainder.
            let carried_word = if stock.carried() {
                format!("this is what setup {before} left standing over it from the other side, and ")
            } else {
                String::new()
            };
            let wider_note = wider_mill_advice(inner, open.area, work.levels.max(1), &tool)
                .map_or_else(String::new, |a| format!("; {a}"));
            let advisory = format!(
                "{carried_word}the column of stock in it is {left:.2} mm deep, from the surface at z = {surface_z:.2} mm the rows ahead leave, and the row clears it to {depth:.2} mm — {:.2} mm past the part's own underside at z = -{floor:.2} mm — so the whole column goes and the seat under the part is not touched; at T{}'s own {:.2} mm stepover this opening is {}{wider_note}",
                depth - floor,
                tool.number,
                work.stepover,
                cost_words(&work, &tool)
            );
            let row_state = state_of(job, &spec);
            push_op(&mut ops, &mut stock, job, part_body, PlanOp {
                alternatives: Vec::new(),
                spec: spec.clone(),
                target: Target::Through {
                    ring: open.ring.clone(),
                    centre: open.centre,
                    diameter,
                    area: open.area,
                    floor,
                    mouth: open.mouth,
                },
                // The row starts on the material standing *in* the opening, which on a carried
                // block is below the surface the other setup left.
                surface: surface_z,
                tool_source: if pin == Some(tool.number) { "operator" } else { "plan" },
                tool_name: tool.name.clone(),
                tool_diameter: tool.tool.diameter,
                rpm: tool.settings.rpm.unwrap_or(0.0),
                feed: tool.settings.feed,
                plunge: tool.settings.plunge,
                stepdown: tool.settings.stepdown,
                stepover: work.stepover,
                est_seconds: work.seconds,
                passes: work.levels,
                holes: vec![format!("{} @ ({:.2}, {:.2})", dia_text(diameter), open.centre.x + job.frame.centre.x, open.centre.y + job.frame.centre.y)],
                area: open.area,
                state: row_state,
                advisory: Some(advisory),
                estimated: true,
                stage: "single",
                leave: 0.0,
                finishes: None,
                coverage: None,
                winner: None,
                motion: Vec::new(),
            });
            // Propose a wider loadable mill for wide through-openings too, using the exact same
            // rule as Step 3's pockets (skipped when pinned by the operator or already present).
            if pin.is_none()
                && open.area >= 150.0
                && inner > tool.tool.diameter * 2.0
                && row_state == "proposed"
            {
                wants.push(Want {
                    spec: probe_spec,
                    feature: format!(
                        "the {} opening at ({:.2}, {:.2})",
                        dia_text(diameter),
                        open.centre.x + job.frame.centre.x,
                        open.centre.y + job.frame.centre.y
                    ),
                    kind: "pocket",
                    hole: 0.0,
                    radius: inner,
                    baseline: Some(work.seconds),
                    baseline_diameter: Some(tool.tool.diameter),
                    loop_ordinal: 0,
                    through_centre: Some(open.centre),
                });
            }
        }
    }

    plan_stage(s, cmd, "the places the design opens through the part", ops.len())?;
    // --- 4b: the places the design leaves open that no row claims ------------
    //
    // The loop set does not always carry a mouth the part's own faces have: a void the reader never
    // drew, or a wall crossing the map diagonally. Then neither side owns the column, each side's
    // pocket stops on the floor it can see, and what stands between them is a wafer inside the
    // block that only the whole-job check can find — after the part is cut. This pass takes the
    // surplus where the design is void, or names the place it cannot take (t_8c6a7260).
    reconcile_open_columns(job, site, &mut stock, &mut ops, &mut skipped, &mut warnings, part_body, before);

    if site == 0
        && !job.is_rotary()
        && let Some(target) = part_map.as_ref()
    {
        surface_rest(s, job, target, &mut stock, &mut ops, &mut warnings, part_body, cmd);
    }

    finish_attempt(s, q, job, site, cmd, part_body, surface, part_map, stock,
        Attempt { ops, skipped, levels, wants, warnings, stock_size, stock_from, base_stock, held_stock })
}

fn hold_limits(q: &CamPlanParams) -> crate::cmd::cam_hold::Limits {
    let defaults = crate::cmd::cam_hold::Limits::default();
    crate::cmd::cam_hold::Limits {
        min_bridge_mm: q.hold.as_ref().and_then(|h| h.min_bridge_mm).filter(|v| v.is_finite() && *v > 0.0).unwrap_or(defaults.min_bridge_mm),
        min_area_mm2: q.hold.as_ref().and_then(|h| h.min_area_mm2).filter(|v| v.is_finite() && *v > 0.0).unwrap_or(defaults.min_area_mm2),
    }
}

/// Project the complete presented CAD body. A staircase from a height
/// field breaks the boundary-to-path correspondence at tab transitions.
fn rotary_profile(body: &solidcraft_doc::ModelBody, job: &CamJob, cmd: &'static str) -> Result<ReleaseLoop> {
    let mesh = body.body.mesh(&solidcraft_kernel::MeshTolerance::chord(0.001))?;
    let mut patches = Vec::new();
    for tri in &mesh.triangles {
        let [a,b,c] = mesh.tri(tri).ok_or_else(|| bad(cmd, "broken triangle in rotary profile"))?;
        if (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x) <= 1e-12 { continue; }
        let ring = [a,b,c].map(|p| P2::new(p.x-job.frame.centre.x, p.y-job.frame.centre.y));
        patches.push(Region::new(vec![ring.to_vec()]));
    }
    // Balanced union keeps the work local, including overhanging faces.
    while patches.len() > 1 {
        patches = patches.chunks(2).map(|pair| match pair {
            [a,b] => a.union_unsimplified(b).map_err(|e| bad(cmd, e.to_string())),
            [a] => Ok(a.clone()),
            _ => Err(bad(cmd, "empty rotary silhouette")),
        }).collect::<Result<Vec<_>>>()?;
    }
    let outline = patches.pop().ok_or_else(|| bad(cmd, "missing rotary silhouette"))?;
    let ring = outermost_ring(&outline).ok_or_else(|| bad(cmd, "cannot resolve rotary silhouette"))?;
    let area = Region::new(vec![ring.clone()]).area().abs();
    Ok(ReleaseLoop { ordinal: 0, ring, area, truth: None })
}

/// Position the default bridge by arc length at the chuck end, independent of the ring seam.
fn chuck_tab_start(ring: &[P2]) -> f64 {
    let mut best = f64::INFINITY;
    let (mut centre, mut arc) = (0., 0.);
    for (a,b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        let length = (b.x-a.x).hypot(b.y-a.y);
        let t = if (b.y-a.y).abs() > 1e-9 { (-a.y/(b.y-a.y)).clamp(0.,1.) } else { 0.5 };
        let score = a.x + t*(b.x-a.x) + 0.1*(a.y+t*(b.y-a.y)).abs();
        if score < best {
            best = score;
            centre = arc + t*length;
        }
        arc += length;
    }
    360. * centre / arc.max(1e-9)
}

#[allow(clippy::too_many_arguments)]
fn finish_attempt(
    s: &Session, q: &CamPlanParams, job: &CamJob, site: u8, cmd: &'static str,
    part_body: Option<&solidcraft_doc::ModelBody>, surface: Option<PartSurface>,
    part_map: Option<cam_verify::Target>, mut stock: StockModel, attempt: Attempt,
) -> Result<Attempt> {
    let Attempt { mut ops, mut skipped, levels, wants, mut warnings, stock_size, stock_from, base_stock, held_stock } = attempt;
    let loops = &job.loops;
    let carried = stock.carried();
    let before = char::from(b'a' + site.saturating_sub(1).min(25));
    let with_alternatives = q.alternatives.unwrap_or(true);
    let rotary_release = q.scope.as_deref() == Some("part") && release_policy(job, site) == ReleasePolicy::RotaryTabbedRelease;
    plan_stage(s, cmd, "the part's outline", ops.len())?;
    //
    // Releasing the part is the one operation every job needs, and a planner that only *names* it
    // never finishes a part. It is proposed with defaults the operator can edit — a 0.2 mm skin
    // and four holding tabs — because that is the conservative first cut, not a guess about their
    // setup: the tabs hold the part and the skin keeps it from shifting when the last tab goes.
    if faces_out_of_the_part(job) {
        let outline = (0..loops.len()).find(|i| !loops.is_hole(*i) && loops.depth(*i) == 0);
        // **Which loop releases the part.** "The part's own outline" is loop 1 only while the
        // machined face is the part's widest section. On the E13g lid turned over for setup B the
        // face is the 52 mm pad the part stands on, so loop 1 is that pad's edge — 18 mm inside the
        // part — and the release cut planned round it at 31.35 mm went through the part's body for
        // 200 gouges ([`release_loop`], t_c0d77203). The choices are the face's loop when it holds
        // the whole part and the part's silhouette when it does not; either way the row walks
        // `ring`, and `ordinal: 0` says the ring is not one of the model's loops.
        let release = if rotary_release {
            Some(rotary_profile(part_body.ok_or_else(|| bad(cmd, "missing rotary part"))?, job, cmd)?)
        } else {
            let silhouette = part_map.as_ref().and_then(|part| part_silhouette(job, part));
            let slack = part_map.as_ref().map_or(0.5, |p| 2.0 * p.cell_mm.max(1e-3) + 0.05);
            let cell = part_map.as_ref().map_or(0.0, |p| p.cell_mm.max(1e-3));
            release_loop(loops, outline, silhouette.as_ref(), slack, cell)
        };
        if let Some(release) = release {
            let ordinal = release.ordinal;
            let area = release.area;
            let ring = release.ring;
            let truth = release.truth;
            let stock_bottom = if rotary_release {
                let bounds = part_body.and_then(|body| body.body.exact_bounds().ok())
                    .ok_or_else(|| bad(cmd, "cannot establish the rotary profile depth"))?;
                (job.frame.top - bounds.min.z + 0.1).min(job.stock_envelope()[2])
            } else {
                (job.stock.size[2] - job.setup.stock.part_offset[2]).max(0.0)
            };
            // The floor this cut has to reach is the **shallowest part surface anywhere in the cutter's
            // swath**, not the blank's floor. On the E13g lid the part steps down just outside
            // loop 1: a cut to the blank's floor at 25.8 mm runs 16 mm below the part and
            // `cam.verify` calls every such move a gouge — rightly, the pass would be cutting
            // stock the part does not need. The 0.2 mm skin is left above that shallowest
            // surface; where the part steps deeper the pass leaves a step, and the row's
            // advisory says so instead of pretending the part comes free.
            //
            // That sampling is a floor to *start* from, not the rule — it reads 96 points of the
            // loop and can miss a narrow step entirely (24.90 mm against a floor at 4.15 mm on the
            // pinned E13g face 26). The rule is the acceptance path's own reader, applied per
            // cutter below: whatever `cam.plan.accept` would refuse is never offered.
            // **A silhouette is the one loop with no part under it.** Every cell outside it is
            // blank or air, at every depth, so the cut is a parting cut: it runs to the blank's
            // floor (less the skin that keeps the part from shifting) and no part surface can cap
            // it. Reading the part's surface here instead would ask "how deep is the part beside
            // me", which on the E13g lid answers 17.60 mm — a cut that does not reach the blank's
            // underside, so it releases nothing, and the row is refused for crossing a step that
            // is not under it at all.
            //
            // A *face* loop is the other case: it is 18 mm inside the part on the same lid, so
            // the floor it has to reach is the shallowest part surface in the cutter's swath, and
            // where the part steps deeper the pass leaves a step and the row's advisory says so.
            let floor_depth = if ordinal == 0 {
                stock_bottom
            } else {
                surface
                    .as_ref()
                    .and_then(|s| outline_floor(s, job, &ring))
                    .filter(|d| *d > 0.5)
                    .unwrap_or(stock_bottom)
            };
            // **The hold the release cut leaves: the job's own declaration, not a constant.**
            // Omitted, the plan proposes what it always proposed — a 0.2 mm skin and four 6 mm
            // tabs 1.5 mm high — and the row says those are the plan's numbers rather than the
            // operator's. Tabs are carried on the operation (`CamOperation::tabs`), so the job
            // keeps them when the row is accepted and the program posts them without hand-editing.
            let skin_mm = q.outline.as_ref().and_then(|o| o.skin_mm).unwrap_or(if rotary_release { 0. } else { OUTLINE_SKIN_MM });
            let (count, width, height) = match q.outline.as_ref().and_then(|o| o.tabs.as_ref()) {
                Some(t) => (t.count, t.width, t.height),
                None if rotary_release => {
                    let thickness = part_body.and_then(|b| b.body.exact_bounds().ok())
                        .map_or(0., |b| b.max.z - b.min.z);
                    (1, OUTLINE_TABS.1, (0.75 * thickness).min(floor_depth - skin_mm))
                }
                None => OUTLINE_TABS,
            };
            // A tab measured from the blank bottom can land entirely in
            // Side A's kerf. Keep the default ligament above that kerf.
            // Explicit dimensions remain the operator's, subject to the hold check.
            let height = if site == 1 && !job.is_rotary() && ordinal == 0 && q.outline.as_ref().and_then(|o| o.tabs.as_ref()).is_none() {
                let kerf = job.setup.operations.iter()
                    .filter(|o| o.setup == 0 && o.op == "contour" && o.region.as_ref().is_some_and(|r| r.silhouette))
                    .filter_map(|o| o.depth).fold(0.0, f64::max);
                height + (floor_depth - skin_mm + kerf - job.stock.size[2]).max(0.)
            } else {
                height
            };
            let tabs = (count > 0).then_some(solidcraft_doc::cam::CamTabs {
                count,
                width,
                height,
                start_deg: q.outline.as_ref().and_then(|o| o.tabs.as_ref()).and_then(|t| t.start_deg)
                    .unwrap_or_else(|| if rotary_release { chuck_tab_start(&ring) } else { 0. }),
            });
            let mut sampled = (floor_depth - skin_mm).max(0.0);
            // **On a non-final setup (a flip follows), never part the piece out or undercut the
            // next setup's outer flange.** When `site + 1 < job.placements.len()`, setup B will
            // turn the blank over and machine its own outer shelves and final release contour.
            // Cutting a full-depth parting kerf on setup A leaves holding tabs only at setup B's
            // top face, where setup B's outer-flange pocket chops them off and frees the part
            // mid-program. Cap setup A's silhouette contour at 2.0 mm above the shallowest
            // underside of the part along the silhouette perimeter so a full 360-degree solid web
            // (>= 1.20 mm hold rule) stays intact throughout setup B until setup B releases it.
            let has_later_setup = release_policy(job, site) == ReleasePolicy::RetainForNextSetup;
            if has_later_setup && let Some(part) = part_map.as_ref() {
                let inset = Region::new(vec![ring.clone()]).inflate(-1.0);
                let mut highest_underside = f64::NEG_INFINITY;
                for lp in inset.loops() {
                    let n = lp.len();
                    if n < 3 {
                        continue;
                    }
                    let stride = (n / 180).max(1);
                    for i in (0..n).step_by(stride) {
                        let pt = lp[i];
                        if part.present_at(pt.x, pt.y) {
                            let bot = part.floor_at(pt.x, pt.y);
                            if bot.is_finite() && bot > highest_underside {
                                highest_underside = bot;
                            }
                        }
                    }
                }
                if highest_underside.is_finite() {
                    let bridge_cap = (-highest_underside - 2.0).max(0.0);
                    if bridge_cap < sampled {
                        sampled = bridge_cap;
                    }
                }
            }
            // On a rotary job held in the 4th-axis chuck, a 360-degree silhouette parting contour
            // would sever the part from the chuck stub; furthermore, if earlier facing already
            // cleared down to `sampled`, cutting an outline contour at `sampled` is 100% pure air.
            let outline_top = stock.highest_surface_in(&Region::new(vec![ring.clone()]));
            let skip_outline = (job.is_rotary() && !rotary_release) || (has_later_setup && (ordinal != 0 || stock_bottom <= 2.0 + 1e-6)) || sampled <= (-outline_top) + MIN_CUT_MM;
            if !skip_outline {
            let probe = CamOperation {
                id: format!("plan-{}-contour", ops.len() + 1),
                side: Some("outside".to_string()),
                region: Some(CamRegion {
                    loops: if ordinal == 0 { Vec::new() } else { vec![ordinal] },
                        // A flat silhouette is retraced. The rotary polygon
                        // keeps the exact boundary used to position the tabs.
                        polygon: if rotary_release { ring.iter().map(|p| [p.x,p.y]).collect() } else { Vec::new() },
                        sketch: None,
                        column: false,
                        silhouette: ordinal == 0 && !rotary_release,
                }),
                depth: Some(sampled),
                tabs: tabs.clone(),
                setup: site,
                ..planned_op("contour")
            };
            let pin = pinned(job, &probe);
            let mut candidates = mills_widest_first(job);
            if let Some(slot) = pin {
                candidates.sort_by_key(|t| if t.number == slot { 0 } else { 1 });
            }
            let mut chosen: Option<(JobTool, Measured, f64, Option<OutlineStep>)> = None;
            let mut refusals: Vec<String> = Vec::new();
            for tool in candidates {
                // **The proposal's depth is the acceptance path's depth, not only the sampling's.**
                // `outline_floor` reads 96 points of the loop and five offsets out from it, so a
                // narrow step between samples is invisible to it: on the pinned E13g face 26 it
                // reads 24.90 mm where the part's floor under the loop stands at z = -4.15 mm.
                // `cam.plan.accept` measures the same loop on the part's rastered surface and
                // refused that row at 9.50, and 9.50 at 4.15 — a proposal its own acceptance path
                // will not take (t_08070cd5). So the refusal's reader is asked here first, per
                // cutter (a narrower mill reaches less of the step).
                //
                // **And its answer is asked until it settles.** The depth a loop admits depends on
                // the depth asked about — a cut deep enough passes *under* a floor (the refusal
                // names that floor's underside), while a cut at that underside then meets a
                // shallower step somewhere else — so one answer is not the answer. Each answer is
                // strictly shallower, so this settles on the deepest depth the loop admits, which
                // is the one `cam.plan.accept` takes. `MIN_CUT_MM` is the floor of both: below it
                // there is no depth to give, and the row is left to the measurement, which refuses
                // it in its own words.
                //
                // **The first ask is at a depth the cutter can reach.** The sampled floor comes from
                // the part's surface, not from the rack: on the pinned E13g job it reads 24.90 mm,
                // and the Ø6 in the four-tool rack has a 22 mm flute. Planning the contour there
                // fails on reach — a refusal that says nothing about the loop's step — so
                // `contour_step_ceiling` reads the failure as "no cap" and the caller then measures
                // at that same unreachable depth, skipping a row whose step-limited depth (4.15 mm)
                // sits well inside the mill (t_7d74471c). Clamping the ask to the deepest the cutter
                // can cut asks the step reader a question the tool can answer, and the loop descends
                // from there exactly as it does on a longer mill.
                //
                // Only the *ask* is clamped, never the proposed depth: when no step caps the loop,
                // `spec.depth` stays the sampled floor and the measurement refuses a cutter that
                // genuinely cannot reach it, in its own words.
                let mut spec = CamOperation { tool: Some(tool.number), ..probe.clone() };
                let sampled_here = spec.depth.unwrap_or(sampled);
                let flute = tool.tool.flute_length;
                let reachable = if flute.is_finite() && flute > 0.0 { sampled_here.min(flute) } else { sampled_here };
                let mut ask = CamOperation { depth: Some(reachable.min(stock_bottom)), ..spec.clone() };
                let mut cap: Option<StepCeiling> = None;
                // **A parting cut has no step to read.** `contour_step_ceiling` measures the
                // part's own surface under the loop, which is the right question for a loop drawn
                // on the part and the wrong one for a ring drawn around it: outside the silhouette
                // there is no part at any depth (see `names_a_release_ring`). Asking anyway is how
                // the E13g lid's side B was offered 17.60 mm where its blank's underside is 31.35:
                // the row descended to a depth that releases nothing.
                if ordinal != 0 {
                    for _ in 0..8 {
                        let Some(c) = contour_step_ceiling(s, job, &ask, cmd).filter(|c| c.allowed >= MIN_CUT_MM) else { break };
                        if c.allowed >= ask.depth.unwrap_or(0.0) - 1e-9 {
                            break;
                        }
                        ask.depth = Some(c.allowed);
                        cap = Some(c);
                    }
                }
                // A step was found from a depth the tool can reach, so the settled depth is the row's
                // depth. No step found: nothing to say about the loop, and the sampled floor stands.
                if cap.is_some() {
                    spec.depth = ask.depth;
                }
                // Measured **on the face, with the part in hand**, so a row that still crosses a
                // step at every depth there is is refused here and named under `skipped` rather
                // than offered and refused at acceptance time.
                match measure_on(s, job, &spec, Some(&stock), site, cmd) {
                    Ok(m) => {
                        if rotary_release {
                            let part = part_map.as_ref().ok_or_else(|| bad(cmd, "no rotary contact map"))?;
                            let mut after = stock.clone();
                            after.cut_operation(&m.motion, tool.tool.radius(), super::cam_field::Tip::of(&tool.tool));
                            let limits = hold_limits(q);
                            let hold = super::cam_hold::read_for_job(job, &after, &|x,y| part.at(x,y).is_finite(), after.cell_mm(), limits);
                            if !hold.held(limits) {
                                refusals.push(format!("T{}: {}", tool.number, hold.words));
                                continue;
                            }
                        }
                        let depth = spec.depth.unwrap_or(sampled);
                        let step = cap.map(|c| OutlineStep {
                            at: c.at,
                            surface: c.surface,
                            below_face: job.face_z - c.surface,
                        });
                        chosen = Some((tool.clone(), m, depth, step));
                        break;
                    }
                    Err(e) => refusals.push(format!("T{}: {e}", tool.number)),
                }
            }
            match chosen {
                Some((tool, m, depth, step)) => {
                    let numbers = &m.settings;
                    let spec = CamOperation { tool: Some(tool.number), depth: Some(depth), ..probe.clone() };
                    // A cut held to a step leaves no skin: the floor it stops on *is* the part's
                    // own surface, so the material that holds the part is the part itself, deeper
                    // along the loop — not a thickness this row could choose.
                    let skin = if step.is_some() { 0.0 } else { (floor_depth - depth).max(0.0) };
                    // **What the flip left on the face the release cut starts from.** The loop is the part's
                    // outline as this setup sees it, and the depth below is measured from the top
                    // face the flip leaves — not from the block setup a cut. The row says so,
                    // because a two-setup job's release cut is the row whose Z0 the operator
                    // re-touches by hand, and a number with no face under it is a number he cannot
                    // check. The *material* under this loop is this setup's own block (A's cuts are
                    // on the far side of it); the rows above already state what A left where it
                    // reaches this face.
                    let carried_note = if rotary_release { "; depth from the rotary swing datum".into() } else if carried {
                        format!(
                            "; every depth here is measured from the face the flip leaves on top (z = 0.00 mm, the face that lay on the plate), not from the block setup {before} cut on the other side"
                        )
                    } else {
                        String::new()
                    };
                    let outline_surface = 0.0;
                    let alternatives = if with_alternatives { alternatives(job, &spec, Some(&stock)) } else { Vec::new() };
                    push_op(&mut ops, &mut stock, job, part_body, PlanOp {
                        alternatives,
                        spec: spec.clone(),
                        target: Target::Outline {
                            loop_ordinal: ordinal,
                            area,
                            depth,
                            skin,
                            tabs: tabs.clone(),
                            step,
                            silhouette: (ordinal == 0).then(|| ring.clone()),
                            truth: truth.clone(),
                        },
                        surface: outline_surface,
                        tool_source: if pin == Some(tool.number) { "operator" } else { "plan" },
                        tool_name: tool.name.clone(),
                        tool_diameter: tool.tool.diameter,
                        rpm: numbers.rpm.unwrap_or(0.0),
                        feed: numbers.feed,
                        plunge: numbers.plunge,
                        stepdown: numbers.stepdown,
                        stepover: numbers.stepover,
                        est_seconds: m.seconds,
                        passes: m.levels,
                        holes: Vec::new(),
                        area: m.area,
                        state: state_of(job, &spec),
                        advisory: Some(format!("{}{carried_note}", match step {
                            Some(st) => format!(
                                "the loop crosses a step in the part's own surface: at ({x:.2}, {y:.2}) mm the floor under it stands at z = {surface:.2} mm ({below:.2} mm below the face), so the one depth that is right everywhere on the loop is {depth:.2} mm — the depth `cam.plan.accept` allows — with {count} × {width:.0} mm tabs {height:.1} mm high holding the part; the cut cannot release the part where its underside steps deeper: this build cuts a contour's whole loop at one depth, and it cannot split one loop between two depths, so finish that step on a second setup",
                                x = st.at[0],
                                y = st.at[1],
                                surface = st.surface,
                                below = st.below_face,
                            ),
                            None if ordinal == 0 => format!(
                                "a parting cut round the part's own silhouette: no cell under this cutter is the part at any depth, so the pass runs to the blank's own floor less {skin:.2} mm of skin, with {count} × {width:.0} mm tabs {height:.1} mm high holding the part while it goes — the skin and the tabs are the only things the part hangs by, and the offcut outside the ring comes away with the waste{}",
                                truth.as_ref().map_or_else(String::new, |t| format!(". The ring itself {}", t.words()))
                            ),
                            None if skin > 1e-9 => format!(
                                "holding the part: the cut follows the loop to the shallowest floor its swath samples, leaving {skin:.2} mm of skin under it and {count} × {width:.0} mm tabs {height:.1} mm high — where the underside steps deeper the part stays held, so finish that step on a second setup or edit the depth before accepting"
                            ),
                            None => format!(
                                "the part stands on the blank's floor, so the cut runs through and {count} × {width:.0} mm tabs {height:.1} mm high are the only hold — cut them by hand after the program"
                            ),
                        })),
                        estimated: false,
                        stage: "single",
                        leave: 0.0,
                        finishes: None,
                        coverage: m.coverage.clone(),
                            winner: m.winner.clone(),
                            motion: m.motion.clone(),
                    });
                }
                None => skipped.push(PlanSkip {
                depth_mm: None,
                    feature: if ordinal == 0 {
                        format!("the part's own silhouette ({area:.0} mm²)")
                    } else {
                        format!("the part's outline (loop {ordinal}, {area:.0} mm²)")
                    },
                    why: format!(
                        "the outline cannot be released by anything mounted at {sampled:.1} mm deep: {}",
                        if refusals.is_empty() { "no flat cutter is mounted".to_string() } else { refusals.join("; ") }
                    ), ..PlanSkip::plain() }),
            }
            }
        } else {
            warnings.push("the part stands in the blank but no loop encloses it: there is no outline to release".to_string());
        }
    } else {
        warnings.push(
            "the blank is the part's own box, so there is no outline to release: this plan cuts the face's features only".to_string(),
        );
    }

    // Auto-deburr runs after final tool selection, stamping, power clamping, and ordering
    // against staged real cutter sweeps so preview and `cam.plan.accept` certify identically.

    // Select the opening strategy before pricing the final feed and spindle speed.
    let strategy = q.strategy.as_deref().unwrap_or("auto");
    let explicit = strategy != "auto" || q.entry.is_some() || q.ramp_angle.is_some();
    let heavy = |op: &PlanOp| {
        !job.is_rotary()
            && op.tool_source != "operator"
            && job.tool_for(op.spec.tool).is_some_and(|t| !t.settings.pin_feed && t.auto_rates)
            && op.spec.cut_typed.is_empty()
            && op.passes >= 4
            && op.area >= 8. * op.tool_diameter.powi(2)
            && op.passes as f64 * op.stepdown >= 2. * op.tool_diameter
    };
    let candidate = |op: &PlanOp| {
        op.state == "proposed" && op.spec.op == "pocket" && (if op.stage == "finish" { op.spec.after.is_some() } else { explicit || heavy(op) })
    };
    if let Some(last) = ops.iter().rposition(candidate) {
        let mut live = held_stock.clone();
        let mut preview = job.clone();
        for op in &mut ops[..=last] {
            if op.state != "proposed" {
                continue;
            }
            if candidate(op) {
                let finish = op.stage == "finish";
                let mut trial = op.spec.clone();
                if !finish {
                    if let Some(entry) = &q.entry {
                        trial.entry = entry.trim().to_ascii_lowercase();
                    }
                    trial.ramp_angle = q.ramp_angle.or(trial.ramp_angle);
                    trial.raster = strategy == "raster";
                }
                // Price the conventional path from the same stock as the
                // adaptive trial, including typed entries and estimated rows.
                if finish || strategy != "adaptive" && (explicit || op.estimated) {
                    let m = measure_on_with(s, &preview, &trial, Some(&live), site, cmd, op.winner.as_deref())?;
                    install_measurement(op, trial.clone(), m);
                }
                if !finish && (strategy == "adaptive" || strategy == "auto" && heavy(op)) {
                    trial.op = "adaptive".into();
                    trial.corner_feed = true;
                    let d = op.tool_diameter;
                    let Some(tool) = job.tool_for(trial.tool) else { return Err(bad(cmd, "missing adaptive cutter")) };
                    let rack = job.setup.tools.iter().find(|t| t.number == tool.number).unwrap_or(&job.setup.tool);
                    let pinned = |field: &str| {
                        job.setup.cut_typed.iter().any(|k| k == field)
                            || rack.step_pins.as_ref().map_or(rack.cut.is_some(), |pins| pins.iter().any(|k| k == field))
                    };
                    let width = (d * cam_core::ops::adaptive::ENGAGEMENT_FRACTION).min(op.stepover).min(tool.settings.stepover);
                    trial.cut.stepover = Some(width);
                    // Use the verifier's power model at the compensated
                    // feed. A pinned, thermally limited or unpriced cut
                    // keeps its conventional material removal budget.
                    let feed = cam_core::ops::engagement_feed(op.feed, width / d, &job.material).max(op.feed);
                    let old_budget = op.stepdown * op.stepover * op.feed / (width * feed);
                    let mut cap = old_budget;
                    if heavy(op)
                        && let Some(power) = cam_verify::power_of(&job.material, "adaptive", d, op.stepdown, width, feed, Some(job.machine.spindle.power_w))
                    {
                        cap = power.deepest_pass() * cam_verify::POWER_WARN_SHARE;
                    }
                    // Only an unpinned preset can be repriced for a deeper adaptive pass.
                    let limit = if pinned("stepdown") {
                        op.stepdown.min(tool.settings.stepdown)
                    } else {
                        cam_core::ops::adaptive::AXIAL_DEPTH_FACTOR * d
                    };
                    trial.cut.stepdown = Some(trial.cut.stepdown.unwrap_or(limit).min(limit).min(cap).min(job.stock.size[2]));
                    match measure_on(s, &preview, &trial, Some(&live), site, cmd) {
                        Ok(m) => {
                            let good = m.coverage.as_ref().is_some_and(|a| a.keeps_its_claim() && a.fine_keeps_claim);
                            if strategy == "adaptive" || good && m.seconds < op.est_seconds {
                                install_measurement(op, trial, m);
                            }
                        }
                        Err(err) if strategy == "adaptive" => return Err(err),
                        Err(_) => {}
                    }
                }
            }
            take_target(&mut live, job, part_body, &op.target, &op.motion, op.tool_diameter, op.spec.tool);
            if op.leave > 0. {
                preview.setup.operations.push(CamOperation { setup: site, ..op.spec.clone() });
            }
        }
    }
    // A power hold can change the path before sequencing, even for tools
    // that are ineligible for final thermal pricing. Replay changed rows
    // against their actual incoming stock.
    let rates = |o: &PlanOp| (o.spec.cut.stepdown, o.spec.cut.feed, o.spec.thermal_cut);
    let before: Vec<_> = ops.iter().map(rates).collect();
    hold_power(job, &mut ops, &mut warnings);
    if let Some(last) = ops.iter().zip(&before).rposition(|(op, old)| rates(op) != *old) {
        let mut live = held_stock.clone();
        let mut preview = job.clone();
        for (op, old) in ops[..=last].iter_mut().zip(before) {
            if op.state != "proposed" {
                continue;
            }
            if rates(op) != old {
                let m = measure_on(s, &preview, &op.spec, Some(&live), site, cmd)?;
                install_measurement(op, op.spec.clone(), m);
            }
            take_target(&mut live, job, part_body, &op.target, &op.motion, op.tool_diameter, op.spec.tool);
            if op.leave > 0. {
                preview.setup.operations.push(CamOperation { setup: site, ..op.spec.clone() });
            }
        }
    }
    Ok(Attempt { ops, skipped, levels, wants, warnings, stock_size, stock_from, base_stock, held_stock })
}

/// Pick the best compatible mounted deburring cutter for `cfg`, or return a clear refusal reason.
fn pick_auto_deburr_tool<'a>(
    mut tools: impl Iterator<Item = &'a JobTool>,
    cfg: &crate::schema::cam_plan::ResolvedAutoDeburr,
) -> std::result::Result<&'a JobTool, String> {
    let check_tool = |t: &JobTool| -> std::result::Result<f64, String> {
        if t.hand_loaded {
            return Err(format!(
                "T{} ({}) is hand-loaded (emits no M6) and cannot be switched to mid-program for auto-deburr — mount it in an ATC pocket or configure it as `manual_change`",
                t.number, t.name
            ));
        }
        let is_cone = t.tool.is_cone();
        let is_ball = t.tool.kind == cam_core::ToolType::Ball;
        if !is_cone && !(cfg.allow_ball && is_ball) {
            return Err(format!(
                "T{} ({}) is a {} cutter — auto-deburr requires a chamfer/V-bit{}",
                t.number,
                t.name,
                t.shape,
                if cfg.allow_ball { " or ball nose" } else { " (set `deburr.allow_ball: true` to allow a ball nose)" }
            ));
        }
        let depth = t
            .tool
            .edge_break_depth(cfg.width)
            .ok_or_else(|| {
                format!(
                    "T{} ({}) cannot break a {:.3} mm edge (tip flat {:.3} mm or diameter {:.3} mm is incompatible)",
                    t.number,
                    t.name,
                    cfg.width,
                    t.tool.tip_radius() * 2.0,
                    t.tool.diameter
                )
            })?;
        if let Some(waist) = t.tool.cone_depth() {
            if depth > waist + 1e-6 {
                return Err(format!(
                    "T{} ({}) needs {:.3} mm of cone depth for a {:.3} mm break, exceeding its {:.3} mm cone waist",
                    t.number, t.name, depth, cfg.width, waist
                ));
            }
        }
        if t.tool.flute_length.is_finite() && t.tool.flute_length > 0.0 && depth > t.tool.flute_length + 1e-6 {
            return Err(format!(
                "T{} ({}) flute length {:.2} mm is shorter than the {:.3} mm break depth",
                t.number, t.name, t.tool.flute_length, depth
            ));
        }
        Ok(depth)
    };

    if let Some(slot) = cfg.tool {
        let Some(t) = tools.find(|t| t.number == slot) else {
            return Err(format!("requested deburr tool slot T{slot} is not mounted in the rack"));
        };
        check_tool(t)?;
        return Ok(t);
    }

    let mut cones: Vec<(&JobTool, f64)> = Vec::new();
    let mut balls: Vec<(&JobTool, f64)> = Vec::new();
    let mut notes: Vec<String> = Vec::new();
    for t in tools {
        if t.tool.is_cone() {
            match check_tool(t) {
                Ok(_) => {
                    let tip_angle_deg = t.tool.half_angle().map_or(90.0, |h| h.to_degrees() * 2.0);
                    let angle_err = (tip_angle_deg - 90.0).abs();
                    let waist = t.tool.cone_depth().unwrap_or(0.0);
                    // Prefer 90° chamfer/V-bits first, then larger waist capacity.
                    cones.push((t, angle_err * 10.0 - waist));
                }
                Err(why) => notes.push(why),
            }
        } else if cfg.allow_ball && t.tool.kind == cam_core::ToolType::Ball {
            match check_tool(t) {
                Ok(_) => balls.push((t, -t.tool.diameter)),
                Err(why) => notes.push(why),
            }
        }
    }
    cones.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.number.cmp(&b.0.number)));
    if let Some((best, _)) = cones.first() {
        return Ok(*best);
    }
    balls.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.number.cmp(&b.0.number)));
    if let Some((best, _)) = balls.first() {
        return Ok(*best);
    }
    if notes.is_empty() {
        Err(format!(
            "no chamfer or V-bit is mounted in the rack for auto-deburr{}",
            if cfg.allow_ball { " (and no compatible ball nose is mounted)" } else { " (mount a 90° chamfer/V-bit or pass `deburr: { allow_ball: true }`)" }
        ))
    } else {
        Err(format!("no mounted chamfer/V-bit fits a {:.3} mm break: {}", cfg.width, notes.join("; ")))
    }
}

fn deburr_attachment(
    s: &Session, staged: &StagedRows, site: u8, cmd: &'static str,
) -> Option<String> {
    let job = &staged.job;
    if let Some(id) = &staged.released {
        return Some(id.clone());
    }
    if job.is_rotary() {
        if staged.built.is_empty() {
            None
        } else {
            crate::cmd::cam::job::replay_rotary_prefix_checked(
                s,
                job,
                &job.setup.operations,
                site,
                true,
                true,
                cmd,
            )
            .1
        }
    } else {
        match crate::cmd::cam::job::check_flat_prefix_detached_with_final(s, job, site, Some(&staged.stock), cmd) {
            Ok(opt) => opt,
            Err(e) => Some(format!("attachment could not be verified ({e})")),
        }
    }
}

/// Inspect the post-machining stock edges, filter by angle/closure/reachability/clearance, and
/// propose an automatic edge-break (`deburr`) operation covering every safe sharp edge.
#[allow(clippy::too_many_arguments)]
fn propose_auto_deburr(
    s: &Session,
    job: &CamJob,
    site: u8,
    cfg: &crate::schema::cam_plan::ResolvedAutoDeburr,
    tool: &JobTool,
    work_stock: &StockModel,
    ops: &mut Vec<PlanOp>,
    at: usize,
    skipped: &mut Vec<PlanSkip>,
    warnings: &mut Vec<String>,
    with_alternatives: bool,
    detach_reason: Option<String>,
    cmd: &'static str,
) -> Result<()> {
    if let Some(reason) = detach_reason {
        skipped.push(PlanSkip {
            feature: format!("auto-deburr ({:.2} mm break)", cfg.width),
            why: if job.is_rotary() {
                format!("auto-deburr requires a held part, but {reason}")
            } else {
                format!("an existing tabless release cut (`{reason}`) leaves the part detached or unverified on this setup, so auto-deburr refuses to run on an unheld part")
            },
            ..PlanSkip::plain()
        });
        return Ok(());
    }

    if ops[at..].iter().any(|op| matches!(op.target, Target::Outline { .. })) {
        skipped.push(PlanSkip {
            feature: "auto-deburr outer perimeter".to_string(),
            why: "auto-deburr runs before the release cut and skips the outer perimeter because attachment after the outline is not assured".to_string(),
            ..PlanSkip::plain()
        });
    }

    // P0-04: Extract edges from the physical near-side surface field (`near_surface_field`),
    // sharing CAD/sweep closed-rim recovery identically across preview, accept, and rebuild.
    let lookup = CamOperation {
        setup: site,
        ..planned_op("deburr")
    };
    let elsewhere = crate::cmd::cam::plan::face_area_of(s, job, &lookup, cmd)?;
    let rims = super::cam::plan::DeburrContext::new(job, work_stock, site, elsewhere.as_ref(), &tool.tool);
    let near_cell = rims.cell();
    let found = &rims.found;
    if found.is_empty() {
        skipped.push(PlanSkip {
            feature: "auto-deburr".to_string(),
            why: "no cut edges were found in the post-machining stock for this setup".to_string(),
            ..PlanSkip::plain()
        });
        return Ok(());
    }

    let base_depth = tool.tool.edge_break_depth(cfg.width).unwrap_or(0.0);
    let top_leg = tool.tool.edge_break_legs(cfg.width).map_or(cfg.width * 0.5, |(top, _)| top);

    // Pass 1: filter by closure, reachability, dihedral angle window, floor clearance, and inner room.
    let mut candidates: Vec<crate::cmd::cam_edges::CutEdge> = Vec::new();
    for e in found.iter().cloned() {
        if plate::already_bevelled(job, site, &e) {
            skipped.push(PlanSkip { feature: format!("edge {}", e.id), why: "the CAD bevel already machines this rim".into(), ..PlanSkip::plain() });
            continue;
        }
        if !e.closed {
            skipped.push(PlanSkip {
                feature: format!("edge {} ({}, z={:.2} mm)", e.id, e.kind.as_str(), e.above),
                why: "open edge chain cannot be closed safely without bridging across stock".to_string(),
                ..PlanSkip::plain()
            });
            continue;
        }
        if !e.reachable {
            skipped.push(PlanSkip {
                feature: format!("edge {} ({}, z={:.2} mm)", e.id, e.kind.as_str(), e.above),
                why: format!(
                    "obstructed from above within T{}'s {:.2} mm cutter radius",
                    tool.number,
                    tool.tool.radius()
                ),
                ..PlanSkip::plain()
            });
            continue;
        }
        if e.dihedral_deg < cfg.min_angle_deg - 1e-6 || e.dihedral_deg > cfg.max_angle_deg + 1e-6 {
            skipped.push(PlanSkip {
                feature: format!("edge {} ({}, z={:.2} mm)", e.id, e.kind.as_str(), e.above),
                why: format!(
                    "dihedral angle {:.1}° is outside [{:.0}°..{:.0}°] (already chamfered/beveled or non-sharp)",
                    e.dihedral_deg, cfg.min_angle_deg, cfg.max_angle_deg
                ),
                ..PlanSkip::plain()
            });
            continue;
        }
        let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
        let prepared = cam_core::ops::deburr::offset_rims_for(&tool.tool, cfg.width, None, None, &e.rim, is_hole);
        let req_depth = prepared
            .iter()
            .map(|(_, d, _)| *d)
            .fold(base_depth, f64::max);
        // R2-P0-05: Gate on BOTH minimum local wall height AND absolute local floor Z
        // (`commanded_tip_z - clearance >= e.max_floor_z`) so variable-elevation rims never
        // penetrate a shallow floor anywhere along their perimeter.
        let wall_h = e.min_wall_mm.min((e.above - e.below).max(0.0));
        let tip_z = e.above - req_depth;
        if wall_h + 1e-6 < req_depth + cfg.min_wall_clearance_mm
            || tip_z - cfg.min_wall_clearance_mm < e.max_floor_z - 1e-6
        {
            skipped.push(PlanSkip {
                feature: format!("edge {} ({}, z={:.2} mm)", e.id, e.kind.as_str(), e.above),
                why: format!(
                    "minimum local wall height {:.2} mm / local floor z={:.2} mm is too shallow for a {:.2} mm break (tip z={:.2} mm + {:.2} mm floor clearance)",
                    wall_h, e.max_floor_z, cfg.width, tip_z, cfg.min_wall_clearance_mm
                ),
                ..PlanSkip::plain()
            });
            continue;
        }
        if is_hole {
            let reg = Region::new(vec![e.rim.clone()]);
            // R2-P0-05: Reject topology splits (a narrow neck splitting one opening into 2+ lobes)
            // AND tight absolute missing-area loss (never letting a 15% relative threshold hide a
            // collapsed narrow neck between large lobes).
            let min_clear_r = top_leg * 0.5 + 0.05;
            let eroded = reg.erode(min_clear_r);
            let neck_collapsed = eroded.loops().len() != 1 || {
                let re_expanded = eroded.inflate(min_clear_r + near_cell * 0.5);
                let orig_area = reg.area().abs().max(1e-9);
                let missed = reg.difference(&re_expanded).map_or(orig_area, |r| r.area().abs());
                missed > (min_clear_r * min_clear_r * 2.5).max(near_cell * near_cell * 4.0)
            };
            if neck_collapsed {
                skipped.push(PlanSkip {
                    feature: format!("edge {} ({}, z={:.2} mm)", e.id, e.kind.as_str(), e.above),
                    why: format!(
                        "internal opening (or a narrow neck inside it) is too narrow for T{} ({}) to cut a {:.2} mm break without hitting the opposite wall",
                        tool.number, tool.name, cfg.width
                    ),
                    ..PlanSkip::plain()
                });
                continue;
            }
        }
        candidates.push(e);
    }

    // Pass 2: if `levels == "top"`, retain only edges at the highest elevation band.
    if !cfg.all_levels && !candidates.is_empty() {
        let max_z = candidates.iter().map(|e| e.above).fold(f64::NEG_INFINITY, f64::max);
        let mut kept = Vec::with_capacity(candidates.len());
        for e in candidates {
            if (e.above - max_z).abs() <= 0.05 {
                kept.push(e);
            } else {
                skipped.push(PlanSkip {
                    feature: format!("edge {} ({}, z={:.2} mm)", e.id, e.kind.as_str(), e.above),
                    why: format!(
                        "lower elevation z = {:.2} mm skipped because `deburr.levels` is `top` (highest level is z = {:.2} mm)",
                        e.above, max_z
                    ),
                    ..PlanSkip::plain()
                });
            }
        }
        candidates = kept;
    }

    if candidates.is_empty() {
        return Ok(());
    }

    // Order highest elevation first, then stable edge id.
    candidates.sort_by(|a, b| {
        b.above
            .total_cmp(&a.above)
            .then_with(|| a.id.cmp(&b.id))
    });

    // Count distinct 0.05 mm Z elevation bands using the same integer bucketing as `cam-core::ops::deburr`.
    let mut bands: std::collections::BTreeSet<i64> = std::collections::BTreeSet::new();
    for e in &candidates {
        bands.insert((e.above / 0.05).round() as i64);
    }
    let targets: Vec<solidcraft_doc::cam::CamEdgeTarget> = candidates
        .iter()
        .map(|e| {
            let n = e.rim.len().max(1) as f64;
            let cx = e.rim.iter().map(|p| p.x).sum::<f64>() / n;
            let cy = e.rim.iter().map(|p| p.y).sum::<f64>() / n;
            let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
            let area = Region::new(vec![e.rim.clone()]).area().abs();
            let stride = (e.rim.len() / 48).max(1);
            let rim: Vec<[f64; 2]> = e.rim.iter().step_by(stride).map(|p| [p.x, p.y]).collect();
            solidcraft_doc::cam::CamEdgeTarget {
                id: e.id.clone(),
                above: e.above,
                dihedral_deg: e.dihedral_deg,
                centroid: [cx, cy],
                min_wall_mm: e.min_wall_mm,
                is_hole,
                area_mm2: area,
                perimeter_mm: e.length,
                rim,
                min_angle_deg: Some(cfg.min_angle_deg),
                max_angle_deg: Some(cfg.max_angle_deg),
                min_wall_clearance_mm: Some(cfg.min_wall_clearance_mm),
                top_level_only: !cfg.all_levels,
            }
        })
        .collect();
    let mut reserved = reserved_job_ids(job);
    reserved.extend(ops.iter().map(|o| o.spec.id.clone()));
    let base_id = format!("plan-{}-deburr", at + 1);
    let base_id = if site == 0 {
        base_id
    } else {
        let letter = char::from(b'a' + site.min(25));
        format!("{letter}-{base_id}")
    };
    let spec_id = allocate_unique_id(&base_id, &mut reserved);

    let mut spec = CamOperation {
        id: spec_id,
        tool: Some(tool.number),
        width: Some(cfg.width),
        setup: site,
        ..planned_op("deburr")
    };

    let measure_rims = |trial: &CamOperation| -> Result<Measured> {
        let mut context = PlanContext { rims: Some(&rims), ..Default::default() };
        let (path, place) = super::cam::plan::proposed_with(s, job, trial, Some(work_stock), cmd, &mut context)?;
        Ok(numbers_of(job, &path, &place, job.tool_for(trial.tool), work_stock.cell_mm()))
    };
    let mut supported = Vec::with_capacity(candidates.len());
    let mut last_single = None;
    for (edge, target) in candidates.into_iter().zip(targets) {
        plan_stage(s, cmd, "checking auto-deburr rims", supported.len())?;
        let single = CamOperation {
            edges: vec![edge.id.clone()],
            edge_targets: vec![target.clone()],
            ..spec.clone()
        };
        match measure_rims(&single) {
            Ok(m) => {
                last_single = Some(m);
                supported.push((edge, target));
            }
            Err(e) => {
                skipped.push(PlanSkip {
                    feature: format!("edge {} ({}, z={:.2} mm)", edge.id, edge.kind.as_str(), edge.above),
                    why: e.to_string(),
                    ..PlanSkip::plain()
                });
            }
        }
    }
    if supported.is_empty() {
        return Ok(());
    }

    let (mut candidates, mut targets): (
        Vec<crate::cmd::cam_edges::CutEdge>,
        Vec<solidcraft_doc::cam::CamEdgeTarget>,
    ) = supported.into_iter().unzip();
    spec.edges = candidates.iter().map(|e| e.id.clone()).collect();
    spec.edge_targets = targets.clone();

    let mut measured = if candidates.len() == 1 {
        last_single
    } else {
        measure_rims(&spec).ok()
    };
    if measured.is_none() {
        let mut kept = Vec::new();
        let mut kept_targets = Vec::new();
        spec.edges.clear();
        spec.edge_targets.clear();
        for (edge, target) in candidates.into_iter().zip(targets) {
            spec.edges.push(edge.id.clone());
            spec.edge_targets.push(target.clone());
            match measure_rims(&spec) {
                Ok(m) => {
                    measured = Some(m);
                    kept.push(edge);
                    kept_targets.push(target);
                }
                Err(e) => {
                    spec.edges.pop();
                    spec.edge_targets.pop();
                    skipped.push(PlanSkip {
                        feature: format!("edge {}", edge.id),
                        why: format!("incompatible with retained rims: {e}"),
                        ..PlanSkip::plain()
                    });
                }
            }
        }
        candidates = kept;
        targets = kept_targets;
    }
    if candidates.is_empty() {
        return Ok(());
    }

    let edge_ids = spec.edges.clone();
    let bands: std::collections::BTreeSet<i64> = candidates.iter().map(|e| (e.above / 0.05).round() as i64).collect();
    let max_surface = candidates.iter().map(|e| e.above).fold(f64::NEG_INFINITY, f64::max);
    let dihedral_min = candidates.iter().map(|e| e.dihedral_deg).fold(f64::INFINITY, f64::min);
    let dihedral_max = candidates.iter().map(|e| e.dihedral_deg).fold(f64::NEG_INFINITY, f64::max);

    match measured.ok_or("no retained auto-deburr measurement") {
        Ok(m) => {
            let numbers = &m.settings;
            let alt = if with_alternatives { alternatives(job, &spec, Some(work_stock)) } else { Vec::new() };
            let op_depth = if !m.partial_deburr.is_empty() && bands.len() == 1 {
                m.motion.iter().map(|seg| max_surface - seg.to()[2]).fold(base_depth, f64::max)
            } else {
                base_depth
            };
            let plan_op = PlanOp {
                alternatives: alt,
                spec: spec.clone(),
                target: Target::Deburr {
                    edges: edge_ids,
                    targets,
                    all_levels: cfg.all_levels,
                    width: cfg.width,
                    depth: op_depth,
                    surface: max_surface,
                    levels: bands.len(),
                    dihedral_min,
                    dihedral_max,
                    tool_slot: tool.number,
                },
                surface: max_surface,
                tool_source: if cfg.tool == Some(tool.number) { "operator" } else { "plan" },
                tool_name: tool.name.clone(),
                tool_diameter: tool.tool.diameter,
                rpm: numbers.rpm.unwrap_or(0.0),
                feed: numbers.feed,
                plunge: numbers.plunge,
                stepdown: numbers.stepdown,
                stepover: numbers.stepover,
                est_seconds: m.seconds,
                passes: m.levels,
                holes: Vec::new(),
                area: m.area,
                state: state_of(job, &spec),
                advisory: Some(if m.partial_deburr.is_empty() { format!(
                    "auto-deburr selected {} sharp edge{} across {} level{} (angle window {:.0}°..{:.0}°, min floor clearance {:.2} mm)",
                    candidates.len(),
                    if candidates.len() == 1 { "" } else { "s" },
                    bands.len(),
                    if bands.len() == 1 { "" } else { "s" },
                    cfg.min_angle_deg,
                    cfg.max_angle_deg,
                    cfg.min_wall_clearance_mm
                ) } else { m.partial_deburr.join(" / ") }),
                estimated: false,
                stage: "single",
                leave: 0.0,
                finishes: None,
                coverage: m.coverage.clone(),
                winner: m.winner.clone(),
                motion: m.motion.clone(),
            };
            ops.insert(at, plan_op);
        }
        Err(e) => {
            warnings.push(format!("auto-deburr could not be planned: {e}"));
            skipped.push(PlanSkip {
                feature: format!("auto-deburr ({} edges)", edge_ids.len()),
                why: e.to_string(),
                ..PlanSkip::plain()
            });
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The levels the machined face does not reach
// ---------------------------------------------------------------------------

/// **The least untouched area on a level that earns a second, narrower row**, mm².
///
/// A corner is not a miss: a square-ended cutter of radius `r` cannot reach the last `r(√2 − 1)` of
/// an internal corner, and that lens is about `0.22 r²`. Below half a square millimetre the leftover
/// is the height map's own reading rather than a row an operator wants in the program.
const LEVEL_SLIVER_MM2: f64 = 0.5;

/// The corner a round cutter's own radius leaves in an internal corner, in units of `r²` — the
/// check's own `FILLET_AREA`. A level's leftover is discounted by this, so a plan does not add a row
/// to chase material `cam.verify` itself reports as the cutter's radius rather than a miss.
const LEVEL_FILLET_AREA: f64 = 2.0;

/// How far past the cutter's edge a corner can be and still be that fillet, in units of `r` — the
/// check's own `FILLET_SHADOW`, `√2 − 1`. A level clear's own corner shadow is exactly this: the
/// part of the region no centre position of the cutter can reach, which is its radius and not a
/// row's fault.
const LEVEL_FILLET_SHADOW: f64 = std::f64::consts::SQRT_2 - 1.0;

/// **The part's own top at one point, straight off the triangles the map is built from.**
///
/// The height map is a raster: a cell reports one surface for everything inside it, and the map a
/// planner reads is clipped and pitched for a plan, not for a level's own ground. Where the question
/// is *is there part material over this exact spot* — a level's floor, a row's path — the triangles
/// answer it without a cell's rounding involved.
///
/// **A point on a triangle's edge belongs to that triangle.** The weights are floats: a point lying
/// on the seam between two triangles — which is every probe that lands on a grid line of the model,
/// and every chord that runs along one — can come back with a weight of `−2e-16` and be skipped by
/// both, leaving the surface above the probe invisible. That is how a door-column reading said the
/// design had nothing over a cutter that was 8.1 mm under it, and the same seam is why the test
/// admits a hair of slack rather than demanding `>= 0`.
const MESH_SEAM_EPS: f64 = 1e-9;

/// **The places the design leaves open through the part that no row claimed** — the reconciliation.
///
/// A through-opening is planned from the part's own loops ([`ThroughOpen`]). Where the loop set does
/// not carry a mouth — a void the design states and the reader never drew, a wall crossing the map
/// diagonally — no side owns the column: side A's pocket stops on the design's floor it can see,
/// side B's stops on its own, and the material between the two is a wafer inside the block. Neither
/// side's check can charge it, because each side's own map ends where its own cut stopped; the whole
/// job's check finds it, and by then the part is cut (t_8c6a7260).
///
/// The test here is the check's own reading: a column the part's map gives **no top and no floor**,
/// inside the part's footprint, is a column the design keeps void, so any stock standing in it is
/// surplus — and this plan cuts it to the part's own underside, exactly as the through pass does for
/// a hole the loop set did draw. Each surplus place is traced as a ring off the stock's own grid and
/// cut with the level's own outline; a place with an island in it keeps the island (the ring's inner
/// loops are carried too). Where nothing mounted fits — a place one or two cells across, a wall
/// crossing the map diagonally — it is **declined by name** with the reason on the sheet: chasing a
/// sliver of stock pressed against a wall buys a burr and a broken edge, not a part. No depth of any
/// neighbourhood row is widened to reach a place: what is taken is taken where the design is void.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
fn reconcile_open_columns(
    job: &CamJob,
    site: u8,
    stock: &mut StockModel,
    ops: &mut Vec<PlanOp>,
    skipped: &mut Vec<PlanSkip>,
    warnings: &mut Vec<String>,
    part_body: Option<&solidcraft_doc::ModelBody>,
    before: char,
) {
    /// The most rows this pass will add. A job that needs more than this is not a polish — it is a
    /// loop set that does not match the part, and the sheet should say so rather than carry forty
    /// surprise rows.
    const MOST_ROWS: usize = 24;
    if job.is_rotary() {
        return;
    }
    // A kill switch for a planner change that alters a job: the pass is new, and an operator (or a
    // test) must be able to plan the same scene the way the planner planned it before it existed.
    if std::env::var_os("SC_CAM_RECONCILE_OFF").is_some() {
        return;
    }
    let Some(body) = part_body else { return };
    let (nx, ny) = stock.grid();
    if nx == 0 || ny == 0 {
        return;
    }
    let [cw, ch] = stock.field().cell_size();
    let (w, h) = stock.size_xy();
    // **The map the whole-job check will judge this setup by**, built here by the check's own
    // builder: the body's up- and down-facing triangles at half a cell, in this setup's stock frame.
    // Not the machined face's own map — that one's `present` means "the face being planned has a
    // surface over this cell", and under it every recess of the design reads as absent, which is
    // exactly backwards for this question. Here `present` is the part's own footprint, so a column
    // the design keeps void is told apart from the air round the part (t_8c6a7260).
    let mut notes: Vec<String> = Vec::new();
    let Ok((map, _tris)) = crate::cmd::cam::part_target(body, job, cw, crate::cmd::cam::part_offset_of(job, site), &mut notes)
    else {
        if std::env::var_os("SC_CAM_RECONCILE_PROBE").is_some() {
            eprintln!(
                "RECONCILE: no part target for this setup, so nothing is reconciled: {}",
                notes.last().map_or("(no reason given)", String::as_str)
            );
        }
        return;
    };
    let map = &map;
    // **Asked about particular places**, in this setup's own stock frame: the places the operator's
    // sheet named. Each is tried reflected as well as given, because a two-setup job's second side
    // sees the blank turned and a caller cannot always know which side's frame it holds. Prints the
    // readings the mask is made of, so a place the pass cannot see is a measurement (t_8c6a7260).
    if let Some(list) = std::env::var_os("SC_CAM_RECONCILE_AT") {
        for pair in list.to_string_lossy().split(';').filter(|p| !p.trim().is_empty()) {
            let nums: Vec<f64> = pair.split(',').filter_map(|v| v.trim().parse().ok()).collect();
            if nums.len() != 2 {
                continue;
            }
            for (sx, sy) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
                let (x, y) = (nums[0] * sx, nums[1] * sy);
                let i = (((x + w / 2.0) / cw).floor().max(0.0) as usize).min(nx - 1);
                let j = (((y + h / 2.0) / ch).floor().max(0.0) as usize).min(ny - 1);
                let (cx, cy) = (-w / 2.0 + (i as f64 + 0.5) * cw, -h / 2.0 + (j as f64 + 0.5) * ch);
                let holds = stock.holds_material(j * nx + i);
                eprintln!(
                    "RECONCILE at ({cx:.2},{cy:.2}) sign({sx:.0},{sy:.0}): present={} top={} floor={} stock={}",
                    map.present_at(cx, cy),
                    if map.at(cx, cy).is_finite() { "surface" } else { "none" },
                    if map.floor_at(cx, cy).is_finite() { "floor" } else { "none" },
                    if holds { "standing" } else { "gone" },
                );
            }
        }
    }
    let mut open = vec![false; nx * ny];
    let mut any = false;
    let (mut stand_cells, mut empty_cells) = (0usize, 0usize);
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            let x = -w / 2.0 + (i as f64 + 0.5) * cw;
            let y = -h / 2.0 + (j as f64 + 0.5) * ch;
            let opened = map.present_at(x, y) && !map.at(x, y).is_finite() && !map.floor_at(x, y).is_finite();
            if opened {
                // **A column holds material until its band is spent** — the stock model's own
                // reading, not `top` alone: `top` is how far this side has cut, so a column a level
                // row has merely raised a floor in still holds the material underneath it, and that
                // is exactly the place a wafer is made of (t_8c6a7260, t_c149ac5e).
                if !stock.holds_material(k) {
                    empty_cells += 1; // nothing in the column at all: the seat, or the other side's cut
                    continue;
                }
                stand_cells += 1;
                open[k] = true;
                any = true;
            }
        }
    }
    if std::env::var_os("SC_CAM_RECONCILE_PROBE").is_some() {
        eprintln!(
            "RECONCILE census: {} open cell(s) read through the part, {} of them with stock already gone{}",
            open.iter().filter(|o| **o).count(),
            empty_cells,
            if any { "" } else { "; nothing to cut" }
        );
    }
    if !any {
        return;
    }
    // **The check's own rule about what a place is.** `through_wafers` counts a cell only with all
    // four neighbours open too (`interior`): a lone open sample on the rim of a slope is the height
    // map rounding a wall, not a column of air. The same rule here keeps a slope's rim from becoming
    // a row — and what it leaves behind, the open cells that do *not* have four open neighbours, is
    // exactly the knife-edge class the operator ruled on: named and declined, never chased.
    let mut core = vec![false; nx * ny];
    let mut sliver = vec![false; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            if !open[k] {
                continue;
            }
            if i > 0 && j > 0 && i + 1 < nx && j + 1 < ny && open[k - 1] && open[k + 1] && open[k - nx] && open[k + nx] {
                core[k] = true;
            } else {
                sliver[k] = true;
            }
        }
    }
    let probe = std::env::var_os("SC_CAM_RECONCILE_PROBE").is_some();
    if probe {
        eprintln!(
            "RECONCILE: {} cell(s) of {} open with four open neighbours (a place), {} on a rim (declined)",
            core.iter().filter(|c| **c).count(),
            open.iter().filter(|c| **c).count(),
            sliver.iter().filter(|c| **c).count()
        );
    }
    let rings = trace_mask_rings(&core, nx, ny, cw, ch, w, h);
    let slips = trace_mask_rings(&sliver, nx, ny, cw, ch, w, h);
    if rings.is_empty() && slips.is_empty() {
        return;
    }
    // The part's own underside in this setup's frame — the same seat the through pass reads.
    let seat = crate::cmd::cam::part_offset_of(job, site).get(2).copied().unwrap_or(0.0);
    let floor = (job.stock.size[2] - seat).max(0.0);
    let depth = through_depth(job.stock_envelope()[2], floor, true);
    // Outer boundaries and the islands inside them: a surplus place with material standing in the
    // middle of it is a ring, and the island is part, not surplus.
    let mut outer: Vec<(Vec<P2>, f64, bool)> = Vec::new();
    let mut inner: Vec<Vec<P2>> = Vec::new();
    let mut holes = 0usize;
    for (set, forced) in [(rings, false), (slips, true)] {
        for ring in set {
            let signed = ring_area(&ring);
            if signed < 0.0 {
                inner.push(ring);
                holes += 1;
            } else {
                outer.push((ring, signed, forced));
            }
        }
    }
    if probe {
        eprintln!("RECONCILE: {} place(s), {} island loop(s), {stand_cells} cell(s) open with stock standing, {empty_cells} open but already emptied", outer.len(), holes);
    }
    if outer.len() > 64 {
        warnings.push(format!(
            "{} places on the part read as open through it, far more than a loop set that matches the part would leave: no \
             place is reconciled, because a plan that adds {} rows is guessing at the design rather than cutting it — read the \
             part's loop set against its faces",
            outer.len(),
            outer.len()
        ));
        return;
    }
    outer.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut added = 0usize;
    for (ordinal, (ring, area, forced)) in outer.into_iter().enumerate() {
        let mut loops = vec![ring.clone()];
        for island in &inner {
            if point_in_ring(island[0], &ring) {
                loops.push(island.clone());
            }
        }
        let loop_count = loops.len();
        let region = Region::new(loops);
        let (centre, inscribed) = region.max_inscribed_point().unwrap_or((P2::new(0.0, 0.0), 0.0));
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &ring {
            x0 = x0.min(p.x);
            y0 = y0.min(p.y);
            x1 = x1.max(p.x);
            y1 = y1.max(p.y);
        }
        let (bw, bh) = ((x1 - x0).max(cw), (y1 - y0).max(ch));
        let cells = (area / (cw * ch)).round().max(1.0) as usize;
        let (ox, oy) = (centre.x + job.frame.centre.x, centre.y + job.frame.centre.y);
        let feature = format!(
            "the open place at ({ox:.2}, {oy:.2}) — a void the design leaves through the part, {bw:.2} × {bh:.2} mm ({cells} cell(s) of the map)"
        );
        if probe {
            eprintln!(
                "RECONCILE place {ordinal}: at ({ox:.3}, {oy:.3}) {bw:.3} × {bh:.3} mm, {cells} cells, inscribed {inscribed:.3} mm, loops {}",
                ring.len() + loop_count.saturating_sub(1)
            );
        }
        let left = stock.most_material_in(&region);
        if probe {
            eprintln!("RECONCILE place {ordinal}: {left:.3} mm of material stands in it");
        }
        if left <= crate::cmd::cam_stock::GONE_MM {
            continue; // a row above already emptied it
        }
        if added >= MOST_ROWS {
            skipped.push(PlanSkip {
                depth_mm: Some(depth),
                feature,
                why: format!(
                    "the design leaves this place open through the part and no row claimed it, but the plan has already added \
                     {MOST_ROWS} reconciled rows — more than a plan polishing its own gaps would need — so this place is named here \
                     instead of cut: the loop set on this face does not match the part, and that is the thing to read first"
                ),
                kind: "void",
                area_mm2: Some(area),
                footprint: Some(CamSkipFootprint { centre: [centre.x, centre.y], half: [bw / 2.0, bh / 2.0] }),
                ..PlanSkip::plain()
            });
            continue;
        }
        let surface_z = stock.highest_surface_in(&region);
        let mut priced: Option<JobTool> = None;
        let mut refusals: Vec<String> = Vec::new();
        for tool in mills_widest_first(job) {
            if forced {
                break; // a rim place is declined, not chased: the operator's ruling, in the plan
            }
            if tool.tool.diameter > 2.0 * inscribed + 1e-9 {
                refusals.push(format!("T{} is wider than the place's {inscribed:.3} mm half-width", tool.number));
                continue;
            }
            let halo = region.inflate(tool.shank.max(tool.tool.diameter) / 2.0 + cam_core::ops::SHANK_CLEARANCE_MM);
            let cut = (depth + stock.highest_surface_in(&halo).min(0.0)).max(0.0);
            let room = crate::cmd::cam::plan::wall_relief(tool);
            let flute = tool.tool.flute_length;
            if flute.is_finite() && flute > 0.0 && cut > flute + 1e-9 && room + 1e-9 < cam_core::ops::SHANK_CLEARANCE_MM {
                refusals.push(format!(
                    "T{}: the row cuts to {cut:.2} mm below the surrounding wall, deeper than its {flute:.2} mm flute, and the wall stands only {room:.2} mm from its shank",
                    tool.number
                ));
                continue;
            }
            priced = Some(tool.clone());
            break;
        }
        let Some(tool) = priced else {
            let mounted = mills_widest_first(job);
            let narrowest = mounted.last().copied();
            let saw = narrowest.map_or("nothing is mounted".to_string(), |t| {
                format!("the narrowest mill in the rack is T{} (Ø{:.3} mm)", t.number, t.tool.diameter)
            });
            skipped.push(PlanSkip {
                depth_mm: Some(depth),
                feature,
                why: format!(
                    "the design leaves this place open through the part and no row of either face claims it, so stock stands in it \
                     — but nothing mounted can cut it cleanly: {saw}, and the place's own half-width is {inscribed:.3} mm (it is \
                     {bw:.2} × {bh:.2} mm, {cells} cell(s) of the map). A place one or two cells across where a wall crosses the map \
                     diagonally is not a slot a mounted cutter can take without dragging the wall's edge into the part, so it is \
                     declined here, by name, and left standing — mount a mill that fits it and re-plan, or open the place in the design \
                     to at least the cutter's diameter, and the row will be planned"
                ),
                kind: "void",
                area_mm2: Some(area),
                footprint: Some(CamSkipFootprint { centre: [centre.x, centre.y], half: [bw / 2.0, bh / 2.0] }),
                ..PlanSkip::plain()
            });
            if probe {
                eprintln!("RECONCILE place {ordinal}: declined, nothing mounted fits");
            }
            continue;
        };
        let work = pocket_work(area, inscribed, tool.tool.diameter, &tool.settings, depth);
        let id = format!("plan-{}-void", ops.len() + 1);
        let spec = CamOperation {
            id: id.clone(),
            tool: Some(tool.number),
            region: Some(CamRegion {
                loops: Vec::new(),
                polygon: ring.iter().map(|p| [p.x, p.y]).collect(),
                sketch: None,
                column: true,
                silhouette: false,
            }),
            depth: Some(depth),
            ..planned_op("pocket")
        };
        let carried_word = if stock.carried() {
            format!("this is the material setup {before} left standing in it from the other side, and ")
        } else {
            String::new()
        };
        let advisory = format!(
            "{carried_word}the design leaves this place open through the part and no row of either face claimed it, so the stock in \
             it was never anybody's cut: {left:.2} mm stands in it from the surface at z = {surface_z:.2} mm the rows ahead leave, and \
             this row clears it to {depth:.2} mm — {:.2} mm past the part's own underside at z = -{floor:.2} mm — so the whole column \
             goes and the seat under the part is not touched; at T{}'s own {:.2} mm stepover this place is {}",
            depth - floor,
            tool.number,
            work.stepover,
            cost_words(&work, &tool)
        );
        push_op(ops, stock, job, part_body, PlanOp {
            alternatives: Vec::new(),
            spec: spec.clone(),
            target: Target::Through { ring: ring.clone(), centre, diameter: 2.0 * inscribed, area, floor, mouth: job.face_z },
            surface: surface_z,
            tool_source: "plan",
            tool_name: tool.name.clone(),
            tool_diameter: tool.tool.diameter,
            rpm: tool.settings.rpm.unwrap_or(0.0),
            feed: tool.settings.feed,
            plunge: tool.settings.plunge,
            stepdown: tool.settings.stepdown,
            stepover: work.stepover,
            est_seconds: work.seconds,
            passes: work.levels,
            holes: vec![format!("open place @ ({:.2}, {:.2})", ox, oy)],
            area,
            state: state_of(job, &spec),
            advisory: Some(advisory),
            estimated: true,
            stage: "single",
            leave: 0.0,
            finishes: None,
            coverage: None,
            winner: None,
            motion: Vec::new(),
        });
        if probe {
            eprintln!("RECONCILE place {ordinal}: planned `{id}` with T{} to depth {depth:.3} mm", tool.number);
        }
        added += 1;
    }
}

/// **A cell mask as the closed rings round its set cells**, mm in the stock frame, on the lattice the
/// mask's own grid gives: one ring per boundary, wound counter-clockwise for a boundary round filled
/// cells and clockwise for an island of unfilled cells inside one.
///
/// Traced on cell **corners**, not cell centres: the mask knows which cells are in, so the honest
/// boundary between a kept cell and a dropped one is the edge they share, and a corner chain is
/// exact there (a marched contour through centres puts the boundary half a cell inside the set).
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
fn trace_mask_rings(mask: &[bool], nx: usize, ny: usize, cw: f64, ch: f64, w: f64, h: f64) -> Vec<Vec<P2>> {
    let at = |i: isize, j: isize| -> bool {
        i >= 0 && j >= 0 && (i as usize) < nx && (j as usize) < ny && mask[(j as usize) * nx + (i as usize)]
    };
    let mut edges: Vec<(usize, usize)> = Vec::new();
    let corner_of = |c: (isize, isize)| (c.1 as usize) * (nx + 1) + (c.0 as usize);
    let mut edge_ends: Vec<((isize, isize), (isize, isize))> = Vec::new();
    for j in 0..ny as isize {
        for i in 0..nx as isize {
            if !at(i, j) {
                continue;
            }
            let mut add = |a: (isize, isize), b: (isize, isize)| {
                edges.push((corner_of(a), corner_of(b)));
                edge_ends.push((a, b));
            };
            if !at(i, j - 1) {
                add((i, j), (i + 1, j));
            }
            if !at(i + 1, j) {
                add((i + 1, j), (i + 1, j + 1));
            }
            if !at(i, j + 1) {
                add((i + 1, j + 1), (i, j + 1));
            }
            if !at(i - 1, j) {
                add((i, j + 1), (i, j));
            }
        }
    }
    use std::collections::HashMap;
    let mut starts: HashMap<usize, Vec<usize>> = HashMap::new();
    for (k, e) in edges.iter().enumerate() {
        starts.entry(e.0).or_default().push(k);
    }
    let mut used = vec![false; edges.len()];
    let corner = |c: (isize, isize)| P2::new(-w / 2.0 + c.0 as f64 * cw, -h / 2.0 + c.1 as f64 * ch);
    let mut rings: Vec<Vec<P2>> = Vec::new();
    for first in 0..edges.len() {
        if used[first] {
            continue;
        }
        let start = edges[first].0;
        let mut chain: Vec<(isize, isize)> = vec![edge_ends[first].0];
        let mut k = first;
        loop {
            used[k] = true;
            let end = edge_ends[k].1;
            chain.push(end);
            if edges[k].1 == start {
                break;
            }
            let Some(list) = starts.get_mut(&edges[k].1) else { break };
            let Some(next) = list.iter().copied().find(|n| !used[*n]) else { break };
            k = next;
        }
        if chain.len() < 4 {
            continue;
        }
        let mut pts: Vec<P2> = chain.iter().map(|c| corner(*c)).collect();
        if pts.len() > 1 && (pts[pts.len() - 1].x - pts[0].x).abs() < 1e-12 && (pts[pts.len() - 1].y - pts[0].y).abs() < 1e-12 {
            pts.pop();
        }
        // Straight runs are one vertex: a ring off a cell mask is thousands of unit steps otherwise.
        let mut simp: Vec<P2> = Vec::with_capacity(pts.len());
        for p in pts {
            while simp.len() >= 2 {
                let a = simp[simp.len() - 2];
                let b = simp[simp.len() - 1];
                let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
                if cross.abs() < 1e-12 {
                    simp.pop();
                } else {
                    break;
                }
            }
            simp.push(p);
        }
        if simp.len() >= 3 {
            rings.push(simp);
        }
    }
    rings
}

/// The signed area a ring encloses, mm²: positive wound counter-clockwise round filled cells,
/// negative for the loop round an island.
fn ring_area(ring: &[P2]) -> f64 {
    let mut sum = 0.0;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        sum += a.x * b.y - b.x * a.y;
    }
    sum / 2.0
}

/// Whether a point lies inside a ring (even-odd), for pairing an island with the place round it.
fn point_in_ring(p: P2, ring: &[P2]) -> bool {
    let mut inside = false;
    let n = ring.len();
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        if (a.y > p.y) != (b.y > p.y) {
            let t = (p.y - a.y) / (b.y - a.y);
            if p.x < a.x + t * (b.x - a.x) {
                inside = !inside;
            }
        }
    }
    inside
}

/// A single index for all levels and candidate tools. Keep the source slice for
/// the separate solid-crossing test and for meshes unsuitable for a uniform grid.
struct PartMesh<'a> {
    tris: &'a [[[f64; 3]; 3]],
    bins: Option<MeshBins<'a>>,
}

impl<'a> PartMesh<'a> {
    fn new(tris: &'a [[[f64; 3]; 3]]) -> Self {
        Self { tris, bins: MeshBins::for_top(tris) }
    }

    fn top(&self, x: f64, y: f64) -> Option<f64> {
        if let Some(bins) = &self.bins
            && x.is_finite() && y.is_finite()
        {
            return mesh_top(bins.at(x, y).iter().copied(), x, y);
        }
        mesh_top(self.tris, x, y)
    }
}

pub(crate) fn mesh_top<'a>(tris: impl IntoIterator<Item = &'a [[f64; 3]; 3]>, x: f64, y: f64) -> Option<f64> {
    let mut top: Option<f64> = None;
    for t in tris {
        let ([ax, ay, az], [bx, by, bz], [cx, cy, cz]) = (t[0], t[1], t[2]);
        let det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if det.abs() < 1e-12 {
            continue;
        }
        let wa = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / det;
        let wb = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / det;
        let wc = 1.0 - wa - wb;
        if wa < -MESH_SEAM_EPS || wb < -MESH_SEAM_EPS || wc < -MESH_SEAM_EPS {
            continue;
        }
        let z = wa * az + wb * bz + wc * cz;
        if top.is_none_or(|held| z > held) {
            top = Some(z);
        }
    }
    top
}

/// **How much of a level's ground has the part's own material standing over it**, measured on the
/// triangles rather than on a raster of them: the area of the region whose column reaches above
/// `floor` by more than the check's gouge tolerance, the highest such surface, and where it is.
///
/// The sample step is a quarter of a millimetre — finer than any map the planner reads a level at,
/// and coarse enough that a level of a few tens of square millimetres costs a few hundred lookups.
fn mesh_standing_over(mesh: &PartMesh<'_>, region: &Region, floor: f64) -> Option<(f64, f64, [f64; 2])> {
    /// The sample pitch, mm.
    const STEP_MM: f64 = 0.25;
    let b = region.bounds()?;
    let nx = (((b.max.x - b.min.x) / STEP_MM).ceil() as usize).max(1);
    let ny = (((b.max.y - b.min.y) / STEP_MM).ceil() as usize).max(1);
    let (dx, dy) = ((b.max.x - b.min.x) / nx as f64, (b.max.y - b.min.y) / ny as f64);
    let cell_area = dx * dy;
    let mut covered = 0.0;
    let mut over: Option<(f64, [f64; 2])> = None;
    for j in 0..ny {
        let y = b.min.y + (j as f64 + 0.5) * dy;
        for i in 0..nx {
            let x = b.min.x + (i as f64 + 0.5) * dx;
            if !region.contains(P2::new(x, y)) {
                continue;
            }
            let Some(top) = mesh.top(x, y) else { continue };
            if top > floor + cam_verify::GOUGE_TOL_MM {
                covered += cell_area;
                if over.is_none_or(|(held, _)| top > held) {
                    over = Some((top, [x, y]));
                }
            }
        }
    }
    over.map(|(z, at)| (covered, z, at))
}

/// **Does a row's own path cut through material the drawing keeps?**
///
/// The same question `cam.verify` asks of a posted program — "the cutter is *n* mm below the part's
/// own surface here" — asked of the path this row would post, on the check's own map and at the
/// check's own tolerance ([`cam_verify::GOUGE_TOL_MM`]). A level's ground can look free from this
/// face and still be sealed: the height map the planner reads is optimistic wherever the stock
/// model believes a row ahead of this one opened the way down, and a pocket planned through a roof
/// plunges into material the design keeps at its first step-down.
///
/// Only **cutting** moves are read (a rapid above the part is not a gouge), and only a column read
/// under the surface through several step-downs counts: one move under it is a cell the map placed
/// across a wall, which is what [`cam_verify`]'s own disc-shrinking rule exists for, whereas the
/// operator's `b-plan-15-pocket` feeds at the same column step-down after step-down. Returns the
/// deepest such move — where it is, the surface over it, how far under that surface it feeds, and
/// how many cutting moves of the row are below the part at all.
fn row_cuts_the_part(
    mesh: &PartMesh<'_>,
    motion: &[cam_core::model::Segment],
) -> Option<([f64; 3], f64, f64, usize)> {
    let mut columns: std::collections::HashMap<(i64, i64), (usize, f64)> = std::collections::HashMap::new();
    let mut below = 0usize;
    let mut worst: Option<([f64; 3], f64, f64, usize)> = None;
    for seg in motion {
        // **A rapid under the part is read like a feed.** A row positions itself to its next
        // step-down with a rapid as often as with a feed, and a rapid through material is the worst
        // case of the same fault: on the operator's E13g lid the offending moves of
        // `b-plan-15-pocket` are a rapid into the roof and the feed that follows it at the same
        // column. A rapid above the part is not a gouge and cannot be mistaken for one: the
        // tolerance below is the check's own.
        let to = seg.to();
        let Some(surface) = mesh.top(to[0], to[1]) else { continue };
        let back = surface - to[2];
        if back <= cam_verify::GOUGE_TOL_MM {
            continue;
        }
        below += 1;
        let key = ((to[0] / PLUNGE_COLUMN_MM).round() as i64, (to[1] / PLUNGE_COLUMN_MM).round() as i64);
        let seen = columns.entry(key).or_insert((0, to[2]));
        if (seen.1 - to[2]).abs() > PLUNGE_COLUMN_MM {
            seen.0 += 1;
            seen.1 = seen.1.min(to[2]);
        }
        if seen.0 >= PLUNGE_STEPS && worst.as_ref().is_none_or(|held| back > held.2) {
            worst = Some((to, surface, back, below));
        }
    }
    worst
}

/// How many distinct step-downs one column must feed below the part's surface before the row is
/// diving into the part rather than passing its own wall.
const PLUNGE_STEPS: usize = 2;

/// The column a move is grouped into when deciding whether it is a plunge, mm: a quarter of a
/// millimetre, the pitch the mesh is sampled at, so two step-downs at one column are one column.
const PLUNGE_COLUMN_MM: f64 = 0.25;

/// **The part's triangles binned in plan view**, so a row's whole cutter can be walked over the
/// design without a scan of the mesh at every probe.
///
/// [`mesh_top`] answers one column at the price of every triangle in the part. Asking that question
/// at every point of a cutter's disc along every move of a row multiplies that price by thousands,
/// which a plan of fifty rows cannot pay. The bins are a couple of millimetres square — larger than
/// any triangle of a machined design and far smaller than a row — and each triangle is filed under
/// every bin its plan-view box touches, so one bin lookup returns a superset of the triangles over
/// a probe.
struct MeshBins<'a> {
    /// Bin edge, mm.
    cell: f64,
    bins: std::collections::HashMap<(i32, i32), Vec<&'a [[f64; 3]; 3]>>,
}

impl<'a> MeshBins<'a> {
    /// The solid-crossing test keeps its original, unexpanded row footprint.
    fn over(tris: &'a [[[f64; 3]; 3]], min: [f64; 2], max: [f64; 2]) -> Self {
        let mut grid = Self::empty();
        for t in tris {
            let [x0, x1, y0, y1] = Self::bounds(t);
            if x1 < min[0] || x0 > max[0] || y1 < min[1] || y0 > max[1] {
                continue;
            }
            grid.insert(t, [x0, x1, y0, y1]);
        }
        grid
    }

    fn empty() -> Self {
        Self { cell: 2.0, bins: std::collections::HashMap::new() }
    }

    fn bounds(t: &[[f64; 3]; 3]) -> [f64; 4] {
        let (x0, x1) = (t[0][0].min(t[1][0]).min(t[2][0]), t[0][0].max(t[1][0]).max(t[2][0]));
        let (y0, y1) = (t[0][1].min(t[1][1]).min(t[2][1]), t[0][1].max(t[1][1]).max(t[2][1]));
        [x0, x1, y0, y1]
    }

    // Append in source order. A query visits exactly one bin, even at a seam.
    fn insert(&mut self, t: &'a [[f64; 3]; 3], [x0, x1, y0, y1]: [f64; 4]) {
        let i0 = (x0 / self.cell).floor() as i32;
        let i1 = (x1 / self.cell).floor() as i32;
        let j0 = (y0 / self.cell).floor() as i32;
        let j1 = (y1 / self.cell).floor() as i32;
        for i in i0..=i1 {
            for j in j0..=j1 {
                self.bins.entry((i, j)).or_default().push(t);
            }
        }
    }

    fn for_top(tris: &'a [[[f64; 3]; 3]]) -> Option<Self> {
        let mut grid = Self::empty();
        // Bound the cost of very large or heavily overlapping faces. On overflow
        // discard the entire index so the fallback still sees every triangle in order.
        let mut budget = 2_000_000.0;
        for t in tris {
            let ([ax, ay, _], [bx, by, _], [cx, cy, _]) = (t[0], t[1], t[2]);
            let det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
            if det.abs() < 1e-12 {
                continue;
            }
            let [x0, x1, y0, y1] = Self::bounds(t);
            let (w, h) = (x1 - x0, y1 - y0);
            // Two weights can be negative by MESH_SEAM_EPS simultaneously.
            // Convert that slack to millimetres on each axis. Allow extra slack
            // for cancellation in skinny projections, falling back if ill-conditioned.
            let error = 64.0 * f64::EPSILON * w * h / det.abs();
            if !error.is_finite() || error > 0.01 {
                return None;
            }
            let margin = 2.0 * MESH_SEAM_EPS + error;
            let pad_x = w * margin + 8.0 * f64::EPSILON * x0.abs().max(x1.abs());
            let pad_y = h * margin + 8.0 * f64::EPSILON * y0.abs().max(y1.abs());
            let (x0, x1, y0, y1) = (x0 - pad_x, x1 + pad_x, y0 - pad_y, y1 + pad_y);
            let cols = (x1 / grid.cell).floor() - (x0 / grid.cell).floor() + 1.0;
            let rows = (y1 / grid.cell).floor() - (y0 / grid.cell).floor() + 1.0;
            budget -= cols * rows;
            if !budget.is_finite() || budget < 0.0 {
                return None;
            }
            grid.insert(t, [x0, x1, y0, y1]);
        }
        Some(grid)
    }

    fn at(&self, x: f64, y: f64) -> &[&'a [[f64; 3]; 3]] {
        self.bins
            .get(&((x / self.cell).floor() as i32, (y / self.cell).floor() as i32))
            .map_or(&[], Vec::as_slice)
    }
}

/// **The part's own top at one point and whether its material stands at `z` there**, read off the
/// triangles: the highest crossing of the vertical line through `(x, y)`, and whether `z` falls
/// inside one of the solid stretches between crossings.
///
/// A top above the cutter is not by itself a gouge: a shelf over the row's path with open air under
/// it is a cut the cutter may take from the side, and the level clear of a part with a T-slot is
/// full of them. What the cutter cannot survive is being *inside* material, so the solid stretch the
/// top belongs to is what decides it.
fn mesh_top_and_solid(cands: &[&[[f64; 3]; 3]], x: f64, y: f64, z: f64) -> (Option<f64>, bool) {
    let mut crossings: Vec<f64> = Vec::new();
    for t in cands {
        let ([ax, ay, az], [bx, by, bz], [cx, cy, cz]) = (t[0], t[1], t[2]);
        let det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if det.abs() < 1e-12 {
            continue;
        }
        let wa = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / det;
        let wb = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / det;
        let wc = 1.0 - wa - wb;
        if wa < -MESH_SEAM_EPS || wb < -MESH_SEAM_EPS || wc < -MESH_SEAM_EPS {
            continue;
        }
        crossings.push(wa * az + wb * bz + wc * cz);
    }
    if crossings.is_empty() {
        return (None, false);
    }
    crossings.sort_by(f64::total_cmp);
    let top = *crossings.last().expect("checked non-empty");
    // Outside the solid below the first crossing; material alternates inside/outside.
    let mut inside = false;
    let mut i = 0;
    while i + 1 < crossings.len() {
        if z >= crossings[i] - cam_verify::GOUGE_TOL_MM && z <= crossings[i + 1] + cam_verify::GOUGE_TOL_MM {
            inside = true;
            break;
        }
        i += 2;
    }
    (Some(top), inside)
}

/// **How far inside the cutter's own circle the part stands over a row's path**, mm — the deepest
/// intrusion found, where it is, the part's surface there and how far above the pass it stands.
///
/// [`row_cuts_the_part`] reads the row at its own columns, which is the right question for a plunge
/// through a roof and the wrong one for a wall *beside* the path: the cutter is a disc, not a line,
/// and a shoulder standing inside its circle is cut away by the flank whatever the axis reads over.
/// The operator's E13g lid is that case — `b-plan-15-pocket` runs Ø3.175 mm of cutter along a level
/// floor with a shelf of the part 0.59 mm to one side, standing 8.10 mm over the floor, and the
/// axis column is open all the way down.
///
/// So every move is walked at a hill-climb's own pitch and each station probes the disc at half and
/// at 95 % of its radius (the rim sample pulled in by 5 % so a cutter tracing a wall it was planned
/// against does not read as an intrusion — that tangential contact is the fillet `cam.verify` itself
/// forgives). A probe counts only when the part's material is solid at the pass's own Z there, so a
/// shelf with air under it stays cuttable from the side.
fn row_disc_cuts_part(
    tris: &[[[f64; 3]; 3]],
    motion: &[cam_core::model::Segment],
    radius: f64,
) -> Option<([f64; 3], f64, f64, f64)> {
    if !(radius > 0.0) || motion.is_empty() {
        return None;
    }
    // The row's own footprint, grown by the cutter: triangles outside it cannot be touched.
    // Include arc sweep extents so MeshBins never misses a wall touched by an arc midpoint.
    let (mut min, mut max) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for seg in motion {
        let to = seg.to();
        min[0] = min[0].min(to[0]);
        min[1] = min[1].min(to[1]);
        max[0] = max[0].max(to[0]);
        max[1] = max[1].max(to[1]);
        if let cam_core::model::Segment::Arc { arc, .. } = seg {
            let r_arc = (to[0] - arc.center[0]).hypot(to[1] - arc.center[1]);
            if r_arc.is_finite() {
                min[0] = min[0].min(arc.center[0] - r_arc);
                min[1] = min[1].min(arc.center[1] - r_arc);
                max[0] = max[0].max(arc.center[0] + r_arc);
                max[1] = max[1].max(arc.center[1] + r_arc);
            }
        }
    }
    let bins = MeshBins::over(
        tris,
        [min[0] - radius - 1.0, min[1] - radius - 1.0],
        [max[0] + radius + 1.0, max[1] + radius + 1.0],
    );
    // Stations along a move, mm: fine enough that a shoulder narrower than the cutter is met.
    let step = (radius * 0.5).clamp(0.15, 0.6);
    // How often the disc is probed round its rim.
    const ROUND: usize = 12;
    let mut prev: Option<[f64; 3]> = None;
    let mut highest_above: f64 = f64::NEG_INFINITY;
    let mut highest_at = [0.0; 3];
    for seg in motion {
        let to = seg.to();
        let Some(from) = prev else {
            prev = Some(to);
            continue;
        };
        prev = Some(to);
        // Walk circular arcs along their true curve (not a straight chord between endpoints,
        // which dips inside circular bosses and falsely rejects valid wider roughing cutters).
        let arc_params = match seg {
            cam_core::model::Segment::Arc { arc, .. } => {
                let (cx, cy) = (arc.center[0], arc.center[1]);
                let r0 = (from[0] - cx).hypot(from[1] - cy);
                let r1 = (to[0] - cx).hypot(to[1] - cy);
                let a0 = (from[1] - cy).atan2(from[0] - cx);
                let mut sweep = (to[1] - cy).atan2(to[0] - cx) - a0;
                if arc.clockwise {
                    while sweep > 0.0 {
                        sweep -= std::f64::consts::TAU;
                    }
                    if sweep.abs() < 1e-9 && (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-6 && r0 > 1e-6 {
                        sweep = -std::f64::consts::TAU;
                    }
                } else {
                    while sweep < 0.0 {
                        sweep += std::f64::consts::TAU;
                    }
                    if sweep.abs() < 1e-9 && (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-6 && r0 > 1e-6 {
                        sweep = std::f64::consts::TAU;
                    }
                }
                let r_mid = f64::midpoint(r0, r1);
                let len = (r_mid * sweep.abs()).hypot(to[2] - from[2]);
                Some((cx, cy, r0, r1, a0, sweep, len))
            }
            _ => None,
        };
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let len = arc_params.map_or_else(|| (dx * dx + dy * dy + dz * dz).sqrt(), |p| p.6);
        let n = ((len / step).ceil() as usize).clamp(1, 4096);
        for i in 0..=n {
            let f = i as f64 / n as f64;
            let at = match arc_params {
                Some((cx, cy, r0, r1, a0, sweep, _)) => {
                    let ang = a0 + sweep * f;
                    let r_here = r0 + (r1 - r0) * f;
                    [cx + r_here * ang.cos(), cy + r_here * ang.sin(), from[2] + dz * f]
                }
                None => [from[0] + dx * f, from[1] + dy * f, from[2] + dz * f],
            };
            let mut probes: Vec<(f64, f64, f64)> = vec![(at[0], at[1], 0.0)];
            // **The rim sample stops where the check's own lens does** (t_f2f84b35). `cam.verify`
            // judges a cell of the disc only when the disc covers it clear of its rim — a cell
            // within the radius less half a cell — so a shoulder that reaches less than half a
            // cell into the circle is material the check itself forgives, and refusing a row over
            // it costs the operator the whole row. A flat fraction of the radius was too crude for
            // what a traced wall really does: on the operator's board bracket the level over the
            // counterbore's floor is a narrow ring whose path runs one cutter radius from both
            // walls, the disc met the ring's own wall by less than half a cell, and the level was
            // refused — leaving that floor with no row at all.
            let rim = (radius - crate::cmd::cam_field::DEFAULT_CELL_MM / 2.0).max(0.75 * radius);
            for ring in [0.5 * radius, rim] {
                for k in 0..ROUND {
                    let a = std::f64::consts::TAU * k as f64 / ROUND as f64;
                    probes.push((at[0] + ring * a.cos(), at[1] + ring * a.sin(), ring));
                }
            }
            for (px, py, dist) in probes {
                let (top, solid) = mesh_top_and_solid(bins.at(px, py), px, py, at[2]);
                let Some(surface) = top else { continue };
                if solid && surface - at[2] > highest_above {
                    highest_above = surface - at[2];
                    highest_at = at;
                }
                if !solid || surface <= at[2] + cam_verify::GOUGE_TOL_MM {
                    continue;
                }
                if std::env::var_os("SC_CAM_DISC_DEBUG").is_some() {
                    eprintln!("DISC hit motion {} radius {radius:.4} at {at:?} surface {surface:.3} dist {dist:.3}", motion.len());
                }
                return Some((at, surface, surface - at[2], dist));
            }
        }
    }
    if std::env::var_os("SC_CAM_DISC_DEBUG").is_some() {
        eprintln!(
            "DISC none motion {} radius {radius:.4} tris {} highest_above {highest_above:.3} at {highest_at:?}",
            motion.len(),
            bins.bins.values().map(Vec::len).sum::<usize>()
        );
    }
    None
}


/// **Whether a second pass over a level is worth its path**: it must take at least half of the
/// material the wider cutter left standing.
///
/// The absolute test this replaced — the leftover against the narrower cutter's own corner fillet —
/// asks a second row to leave almost nothing, and no row on a *terraced rim* can: the material the
/// wider cutter cannot enter there is the rim under its own radius, and the narrower mill takes that
/// away and leaves only its own corner. On the E13g lid's −14.55 mm level that test read 7.72 mm²
/// of leftover against a 1.656 mm² allowance and declined the pass, while the rim it was declining
/// stood 8.00 mm proud of the part's own surface. What makes a second pass worth its path is that it
/// takes a real share of what stood there: less than half is a row buying a corner, not material.
pub(crate) fn second_pass_earns_its_path(left: f64, after: f64) -> bool {
    left > 0.0 && after <= 0.5 * left + 1e-9
}

/// **Whether a narrower mill's second row is worth its path over THIS leftover**: it must either
/// halve the standing material ([`second_pass_earns_its_path`]) or take it down to the mill's own
/// corner allowance.
///
/// Halving is the rule a big level needs — a pass over hundreds of mm² is minutes of program, and
/// material it would still miss is not a finish. It is the wrong rule for the case this predicate
/// exists for: a **whisker** the row's cutter cannot enter, a few tenths of a square millimetre
/// standing the level's whole depth in a corner. Half of a whisker is another whisker, so the ratio
/// can never be met, the level is declared uncuttable, and — on the E13g lid's face 32 — the plan
/// named it `skipped` while a mounted Ø2.0 clears that corner (the plan with only the Ø2.0 mounted
/// plans the level at all). The cost of that second path is bounded by the leftover's own size, and
/// what it buys is a full-height column out of a finished pocket, which `cam.verify` calls a miss.
///
/// So a leftover the follower leaves no more than its own corner shadow of —
/// {@link LEVEL_FILLET_AREA}·r², the same allowance the check excuses — is a leftover finished, and
/// a small one is cheap at any ratio.
pub(crate) fn second_pass_clears_its_corner(left: f64, after: f64, radius: f64) -> bool {
    left > 0.0
        && (second_pass_earns_its_path(left, after) || after <= LEVEL_FILLET_AREA * radius * radius + 1e-9)
}


/// **A region's footprint in plan view**, for a skip that must say where it refused material
/// (`t_44c24d0d`). `cam.verify` joins a place to a skip by depth, and a part whose levels share a
/// floor writes several skips at one depth; the skip that records *where* its refused material lies
/// is the one the check can quote by name instead of saying it cannot tell them apart.
fn region_box(region: &Region) -> Option<CamSkipFootprint> {
    let b = region.bounds()?;
    let (w, h) = (b.max.x - b.min.x, b.max.y - b.min.y);
    if !(w > 1e-9) || !(h > 1e-9) {
        return None;
    }
    Some(CamSkipFootprint {
        centre: [(b.min.x + b.max.x) / 2.0, (b.min.y + b.max.y) / 2.0],
        half: [w / 2.0, h / 2.0],
    })
}

/// **The footprint of the material a level keeps standing**, when a box can honestly stand for it.
///
/// A level's leftover is often a scatter of slivers along a wall, and its bounding rectangle can
/// hold many times the material itself; pointing a place at such a box would blame a level that
/// never touches it. So the box is offered only while it is at most a small multiple of the area it
/// stands for.
fn refused_box(remaining: &Region) -> Option<CamSkipFootprint> {
    if remaining.is_empty() {
        return None;
    }
    let boxed = region_box(remaining)?;
    let area = remaining.area().abs();
    let boxed_area = 4.0 * boxed.half[0] * boxed.half[1];
    if !(area > 1e-9) || boxed_area > area * 3.0 {
        return None;
    }
    Some(boxed)
}

/// **What a round cutter of `radius` cannot reach of `area`**, mm²: the region less its own opening
/// `inflate(erode(area, r), r)`, then less the corner shadow of everything the cutter **could**
/// reach.
///
/// The opening is the set of points a disc of this radius can sweep with its centre inside the
/// region — what every ring the pocket planner offsets actually covers. The shadow discount is the
/// check's own rule for the same geometry: material within `r(√2 − 1)` of a place the cutter reached
/// is the fillet a round tool leaves in an internal corner, which `cam.verify` reports as a warning
/// rather than a missed region. A level's leftover after both is material a narrower cutter would
/// genuinely take.
fn level_unreachable(area: &Region, radius: f64) -> Region {
    if area.is_empty() || radius <= 1e-9 {
        return Region::empty();
    }
    let reach = area.erode(radius).inflate(radius);
    let Ok(leftover) = area.difference(&reach) else {
        return Region::empty();
    };
    let shadow = reach.inflate(LEVEL_FILLET_SHADOW * radius);
    leftover.difference(&shadow).unwrap_or_default()
}

/// **What a narrower disc still cannot take of `missed`**, given the ground it may plan over.
///
/// [`level_unreachable`] asks whether a whole disc fits *inside* the leftover — the right question
/// for the cutter that cut the level, and the wrong one for the cutter that follows it. A narrower
/// cutter does not have to fit inside the sliver the wider one left: its centre may stand on the
/// ground the wide row already cleared, and its edge reaches a full radius from there into the
/// corner. Asking the opening of the *sliver* therefore counts every finger of material that is
/// one disc wide but thinner than the follower's diameter as untouchable — on the E13g lid's face 32
/// it read 0.642 mm² left for the Ø3.175 and the same 0.642 mm² "left" for the Ø2.0 and the Ø1.0, so
/// the rack looked incapable and the level was skipped while a Ø2 mounting alone clears that corner.
///
/// So the sweep is taken from `ground` (`kept`, the level's own area with the standing ground cut
/// out — where the row's centre is allowed to be), and the leftover is what lies outside it. The
/// corner shadow of the follower's own radius is discounted exactly as for the wide row: that band
/// is the fillet `cam.verify` excuses, not material a row can take.
///
/// **But the shadow is a per-place allowance, and a strip is not a place's corner.** Discounting it
/// unconditionally eats a knife-edge strip from *both* flanks: a strip one radius wide loses
/// `2·(√2 − 1)·r` of its width to a band `cam.verify` would only excuse where the place is a corner
/// and small. The pinned lid's 2.10 mm level (face 18) is exactly that case. The Ø3.175
/// row over it keeps its claim with **122.425 mm²** standing, every bit of it filed under a
/// nameable limit; a Ø2.000 follower is then offered over the same ground as though it would take
/// that standing with it. It cannot: the strips the reply records are 0.500 and 1.001 and 1.501 mm wide, about its own
/// radius, and the shadow is a per-*place* amount while this is 33 places. The row the
/// follower posts leaves **99.893 mm²** of the same strips charged as
/// `between_passes` and fails the claim it was offered on — and a narrower radius excuses *less* per
/// place, so a second row over ground the wide row already excused can only turn a named limit into a
/// charged one. So the forgiveness is capped at the `FILLET_AREA · r²` the check grants a single place:
/// a corner is forgiven, a field of strips is not.
fn level_left_after_narrower(missed: &Region, ground: &Region, radius: f64) -> Region {
    if missed.is_empty() || ground.is_empty() || radius <= 1e-9 {
        return missed.clone();
    }
    let sweep = ground.erode(radius).inflate(radius);
    let Ok(rest) = missed.difference(&sweep) else {
        return missed.clone();
    };
    let shadow = sweep.inflate(LEVEL_FILLET_SHADOW * radius);
    let Ok(trimmed) = rest.difference(&shadow) else {
        return rest;
    };
    let forgiven = rest.area().abs() - trimmed.area().abs();
    if forgiven > LEVEL_FILLET_AREA * radius * radius {
        return rest;
    }
    trimmed
}

/// Discount any part of a level's unreachable leftover that earlier rows on the same level have
/// already swept (`t_d91daf34`), before `second_pass_earns_its_path` decides whether a narrower
/// mill's second row is worth its tool change.
fn level_remaining_after_swept(missed: &Region, swept: Option<&Region>) -> Region {
    let Some(swept) = swept.filter(|s| !s.is_empty()) else {
        return missed.clone();
    };
    missed.difference(swept).unwrap_or_else(|_| missed.clone())
}

/// **Does a proposed second row earn its tool change on its own measured path?**
///
/// The cutter was chosen from geometry ([`level_left_after_narrower`]); `m.coverage` is the audit of
/// the path the row would actually post — the same reading `cam.verify` makes after acceptance. A row
/// that fails it is a promise the program will not keep, and is not offered.
fn finisher_keeps_its_claim(m: &Measured) -> bool {
    m.coverage.as_ref().is_none_or(|a| a.keeps_its_claim())
}

/// **The widest passage in a piece of ground, mm**, as the plan measures it.
///
/// Two readings, and the wider wins: twice the largest inscribed circle's radius, and the region's
/// own hydraulic width (twice its area over its boundary length — for a band of width `t`,
/// `area ÷ perimeter ≈ t/2`, so this is `t`). The first is exact for a convex patch and drops to
/// nothing for an enumerated *ring* whose loops wind the same way (a whole disc's area, no interior
/// point); the second reads exactly that ring as the channel an operator can measure with calipers.
/// Both understate a genuinely wide region, which is the safe direction: a refusal that quotes a
/// width must not claim one that admits the mill it is refusing (`t_67ec2a83`).
fn passage_width(ground: &Region) -> f64 {
    let inscribed = 2.0 * ground.max_inscribed_point().map_or(0.0, |(_, half)| half);
    let perim = ground.total_length();
    let hydraulic = if perim > 0.0 { 2.0 * ground.area().abs() / perim } else { 0.0 };
    inscribed.max(hydraulic)
}

/// **The ground a refused level keeps, measured, when no mounted mill can enter it.**
///
/// Returns the widest disc that fits anywhere in `ground` and the sentence that says so with the
/// narrowest mill in the rack, but only when that disc is narrower than every mill mounted. The
/// check that judges the material afterwards reads a height-field grid, and a cell is wide enough
/// that a passage narrower than a mill reads as admitting it (t_67ec2a83); this number is the
/// plan's own measurement of the same ground, written beside the sentence so the refusal can be
/// held to it. `None` when a mill does fit — a refusal wider than the rack is a different claim and
/// must not silence the check.
fn narrow_ground(job: &CamJob, ground: &Region) -> Option<(f64, String)> {
    let rack = mills_widest_first(job);
    let narrowest = rack.last()?;
    // **The material this mill cannot reach**, not the widest place of the whole level: a level
    // inside a bowl is a ring whose walls leave the mill no road, and the sentence has to price the
    // passage the material stands in. The opening is the same reading the finish cascade plans its
    // follower from, and the fallback (nothing measurable outside the opening) keeps a degenerate
    // ring from being described as a passage of zero width.
    let radius = narrowest.tool.diameter / 2.0;
    if !(radius > 0.0) {
        return None;
    }
    let unreachable = level_unreachable(ground, radius);
    // **Prefer the material the mill cannot reach**, which is what the refusal is about: a level
    // inside a bowl is a ring and its *enumerated* region can also hold wide lobes the refusal never
    // mentions, so measuring the whole of it answers a question nobody asked and reports "a mill
    // fits" for ground a mill never enters. When the unreachable part is big enough to be the ground
    // in question, that is the reading; otherwise the level itself is (a refusal about a shape the
    // mill simply cannot stand on). [`passage_width`] then takes the wider of its two estimators.
    let asked = if unreachable.area().abs() > 0.05 * ground.area().abs() { &unreachable } else { ground };
    let width = passage_width(asked);
    if std::env::var_os("SC_CAM_WIDTH_DEBUG").is_some() {
        eprintln!(
            "WIDTH ground={:.3} unreachable={:.3}",
            passage_width(ground),
            passage_width(&unreachable)
        );
    }
    if !(width > 0.05) {
        return None;
    }
    if width >= narrowest.tool.diameter - 1e-9 {
        return None;
    }
    Some((
        width,
        format!(
            "the material it leaves is nowhere wider than {width:.2} mm, and the narrowest mill mounted is T{} ({}, {}) — no mill in the rack can enter it",
            narrowest.number,
            narrowest.name,
            dia_text(narrowest.tool.diameter)
        ),
    ))
}

/// **What a planned row takes out of the material the design keeps**, as the two readings say it: a
/// plunge whose own column drives through a roof ([`row_cuts_the_part`]) or a flank whose disc
/// swallows a wall beside an open floor ([`row_disc_cuts_part`]).
///
/// This is the pair in one answer, so a **rebuild** can hold the path it made to the same test the
/// planner held its path to (see `cam::job::plan_setup_over`). The document keeps ten fields per
/// operation and no motion, so a saved row is planned again on open and the two plans can disagree
/// by a cell at a wall; the row the rebuild makes is the one that posts, so the row the rebuild
/// makes is the one that has to be checked. Returns nothing when the row is clean.
pub(crate) struct RowIntrusion {
    /// The row's own column feeds through the part's surface at its first step-downs — the path is
    /// under material, not beside it.
    pub through_roof: bool,
    /// Where the offending move is, mm in the stock frame.
    pub at: [f64; 3],
    /// The part's own surface over that place, mm.
    pub surface: f64,
    /// How far under that surface the row stands there, mm.
    pub back: f64,
    /// How far inside the cutter's own circle the material stands, mm (0 for a roof).
    pub inside: f64,
    /// How many of the row's cutting moves are under the part at all (roof reading).
    pub below: usize,
}

/// **What this path would cut out of the part**, if anything: the roof reading first, then the
/// cutter's own disc. `None` is a row that keeps clear of the design.
pub(crate) fn row_into_material(
    tris: &[[[f64; 3]; 3]],
    motion: &[cam_core::model::Segment],
    radius: f64,
) -> Option<RowIntrusion> {
    if let Some((at, surface, back, below)) = row_cuts_the_part(&PartMesh::new(tris), motion) {
        return Some(RowIntrusion { through_roof: true, at, surface, back, inside: 0.0, below });
    }
    let (at, surface, back, inside) = row_disc_cuts_part(tris, motion, radius)?;
    Some(RowIntrusion { through_roof: false, at, surface, back, inside, below: 0 })
}

/// **The chords a row really plays**, at the chord length the simulator and `cam.path` use — the
/// moves an arc-authored helix descends in, which a reading of the row's `Segment`s never sees.
///
/// The row's segments say where each move *ends*; the descent into material happens between them,
/// on the chords [`super::cam::checks::push_moves`] draws (an arc records a centre, not the twelve
/// points the tool passes through). Checking segment ends is therefore how a row got through the
/// rebuild with a cutter 8.1 mm under a shelf while every endpoint it wrote stood clear.
#[allow(dead_code)]
pub(crate) fn row_chords(operation: &cam_core::model::Operation, radius: f64) -> Vec<[f64; 3]> {
    let mut moves = Vec::new();
    let mut segs = Vec::new();
    let mut cur: Option<[f64; 3]> = None;
    super::cam::push_moves(operation, 0, radius, &mut cur, super::cam::PATH_CHORD, &mut moves, &mut segs);
    moves.into_iter().map(|m| m.end).collect()
}

/// **Every triangle covering one point**, split by the way it faces: how many look up, how many look
/// down, and the range of surface heights they hold there. Diagnostics for a clash between two
/// readings of the same ground — the gate's and the check's.
#[allow(dead_code)]
pub(crate) fn covering(tris: &[[[f64; 3]; 3]], x: f64, y: f64) -> (usize, usize, Option<f64>, Option<f64>, Vec<f64>) {
    let (mut up, mut down) = (0usize, 0usize);
    let (mut lo, mut hi): (Option<f64>, Option<f64>) = (None, None);
    let mut all = Vec::new();
    for t in tris {
        let ([ax, ay, az], [bx, by, bz], [cx, cy, cz]) = (t[0], t[1], t[2]);
        let det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if det.abs() < 1e-12 {
            continue;
        }
        let wa = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / det;
        let wb = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / det;
        let wc = 1.0 - wa - wb;
        if wa < -1e-9 || wb < -1e-9 || wc < -1e-9 {
            continue;
        }
        let z = wa * az + wb * bz + wc * cz;
        let nz = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if nz > 0.0 {
            up += 1;
        } else if nz < 0.0 {
            down += 1;
        }
        lo = Some(lo.map_or(z, |v: f64| v.min(z)));
        hi = Some(hi.map_or(z, |v: f64| v.max(z)));
        if all.len() < 8 {
            all.push(z);
        }
    }
    (up, down, lo, hi, all)
}

/// **Chords the design's own material stands over**, read off the map `cam.verify` judges with:
/// how many moves of a row play under the part's surface, and the worst of them with the surface it
/// is under.
///
/// The reading the rebuild gate draws its verdict from, because it is the reading the checker takes
/// of the same moves — the same map, the same triangles under it, the same
/// [`cam_verify::GOUGE_TOL_MM`]. Two chords or more is a row that cuts the design; one is a cell the
/// map resolves differently from the plan, and is not enough to drop a row over.
#[allow(dead_code)]
pub(crate) fn chords_below_map(map: &cam_verify::Target, chords: &[[f64; 3]]) -> (usize, Option<([f64; 3], f64)>) {
    let mut count = 0usize;
    let mut worst: Option<([f64; 3], f64)> = None;
    for at in chords {
        let Some(surface) = map.surface_at(at[0], at[1]) else { continue };
        if surface - at[2] <= cam_verify::GOUGE_TOL_MM {
            continue;
        }
        count += 1;
        if worst.is_none_or(|(_p, back)| surface - at[2] > back) {
            worst = Some((*at, surface - at[2]));
        }
    }
    (count, worst)
}

/// **Chords the design's own material stands over**, and the deepest of them: how many moves of a
/// row play under the part's surface, read off its triangles rather than its map — the diagnostic
/// counterpart of [`chords_below_map`], kept for unit tests that own their own triangles.
#[allow(dead_code)]
pub(crate) fn chords_below_part(tris: &[[[f64; 3]; 3]], chords: &[[f64; 3]]) -> (usize, Option<([f64; 3], f64)>) {
    let mesh = PartMesh::new(tris);
    let mut count = 0usize;
    let mut worst: Option<([f64; 3], f64)> = None;
    for at in chords {
        let Some(surface) = mesh.top(at[0], at[1]) else { continue };
        if surface - at[2] <= cam_verify::GOUGE_TOL_MM {
            continue;
        }
        count += 1;
        if worst.is_none_or(|(_p, back)| surface - at[2] > back) {
            worst = Some((*at, surface - at[2]));
        }
    }
    (count, worst)
}

/// **The sentence a rebuild writes when the row it just planned would cut the part**: where the
/// cutter goes, what the design keeps there, and how far into it the row reaches.
///
/// The same two readings [`row_into_material`] makes, worded for a row that is being **dropped from
/// the program** rather than for a mill that is being handed the level (`row_cuts_kept_material`
/// speaks to a plan still being chosen). `None` is a row that keeps clear.
#[allow(dead_code)] // the rebuild gate reads chords now; this stays the plan's own sentence (tests)
pub(crate) fn row_rebuild_refusal(
    tris: &[[[f64; 3]; 3]],
    motion: &[cam_core::model::Segment],
    radius: f64,
) -> Option<([f64; 3], String)> {
    let hit = row_into_material(tris, motion, radius)?;
    let [x, y, z] = hit.at;
    let said = if hit.through_roof {
        format!(
            "its own column feeds to z = {z:.2} mm at ({x:.2}, {y:.2}) mm, where the part's own surface stands at \
             {surface:.2} mm — {back:.2} mm of the part above the cutter, and {} of the row's cutting moves are \
             under the part like that",
            hit.below,
            surface = hit.surface,
            back = hit.back
        )
    } else {
        format!(
            "it passes ({x:.2}, {y:.2}) mm at z = {z:.2} mm, and {inside:.2} mm from its axis the part stands at \
             {surface:.2} mm — {back:.2} mm of the part inside the cutter's circle. The path is open under the axis \
             and walled in beside it: this mill does not fit the floor it would clear",
            inside = hit.inside,
            surface = hit.surface,
            back = hit.back
        )
    };
    Some((hit.at, said))
}

/// **Whether a measured level row would cut material the design keeps**, and the sentence that says
/// so: a plunge whose own column drives through a roof ([`row_cuts_the_part`]), or a flank whose disc
/// swallows a wall beside an open floor ([`row_disc_cuts_part`]).
///
/// Either reading means *this mill* does not fit the floor it would clear — not that the level can
/// never be cut. The widest mill is tried first on a level by its widest place, and on a ring the
/// widest mill is also the one most likely to bury its shank in the land's wall while a narrower one
/// clears the same ground clean; refusing the level on the first mill's collision left the whole of
/// the cover lid's faces 167 and 218 in the blank, 187 and 223 mm² of it, though the rows that cut
/// them were in this plan's own reach (t_67ec2a83). So the caller retries the next mill down, and the
/// refusal that finally stands is written only when the narrowest mounted mill collides too.
fn row_cuts_kept_material(mesh: &PartMesh<'_>, index: usize, depth: f64, tool: &JobTool, m: &Measured) -> Option<String> {
    if let Some((at, surface, back, below)) = row_cuts_the_part(mesh, &m.motion) {
        return Some(format!(
            "face {index} is a level of the part {depth:.2} mm below the top of the blank, and the row planned over it would cut straight \
             through material the design keeps: {tool_name} (T{tool_no}) feeds to z = {z:.2} mm at ({x:.2}, {y:.2}) mm, where the part's \
             own surface stands at {surface:.2} mm — {back:.2} mm of part above the cutter — and {below} of the row's cutting moves are \
             under the part like that. The ground of this level is reached through no opening from this face: a passage no mounted \
             cutter comes down through, so the level keeps it and no depth is offered for it. Open the passage in the design, or mount \
             a cutter that reaches it, and plan again",
            tool_name = tool.name,
            tool_no = tool.number,
            z = at[2],
            x = at[0],
            y = at[1],
        ));
    }
    let (at, surface, back, inside) = row_disc_cuts_part(mesh.tris, &m.motion, tool.tool.diameter / 2.0)?;
    Some(format!(
        "face {index} is a level of the part {depth:.2} mm below the top of the blank, and the row planned over it would \
         put the cutter's own body into material the design keeps: {tool_name} (T{tool_no}) passes ({x:.2}, {y:.2}) mm at \
         z = {z:.2} mm, and {inside:.2} mm from its axis the part stands at {surface:.2} mm — {back:.2} mm of part inside \
         the cutter's circle. The path is open under the axis and walled in beside it: this mill does not fit the floor it \
         would clear, so the level keeps the material and no depth is offered for it. Open the wall in the design, or mount \
         a cutter that fits, and plan again",
        tool_name = tool.name,
        tool_no = tool.number,
        z = at[2],
        x = at[0],
        y = at[1],
    ))
}

/// **A level's second row, cut with the next cutter down.** If there is no such cutter the level's
/// standing material is **written into the job's `skipped` list**, not merely warned about.
///
/// A level is proposed with the widest mill that has room in its **widest place** — the largest
/// inscribed circle of the face's region. On a level carrying a passage narrower than that cutter the
/// widest place still decides the row, and the passage is left standing: a Ø12.7 on the E13g lid's
/// −14.55 level cannot enter a lobe a few millimetres wide beside the terrace at −12.95, and
/// `cam.verify` reports the material it left as `missed_material`. That is one instance of a class —
/// every level whose own area has a passage under its row's cutter leaves a sliver — so the cure
/// belongs here, in the planner, rather than in a hand-added row on one job.
///
/// The leftover is read off the region the first row's own plan will cut (`kept`, which is the
/// face's level area with the ground standing above its floor taken out), and only the part no
/// opening of the rough cutter reaches is considered — less the corner fillet the check excuses
/// ([`level_unreachable`]). What each narrower mounted mill would still leave is then read the same
/// way, but from the *level's* own ground rather than from the sliver ([`level_left_after_narrower`],
/// because a narrower cutter may stand on floor the wide row already cleared and reach the corner
/// from there). The **widest** mill whose pass earns its place ([`second_pass_clears_its_corner`]) is
/// the finisher: the level is given one more pocket over the same face at the same depth,
/// **measured** through [`measure_on`] like any row so `cam.plan.accept` builds exactly what was
/// priced. When no narrower cutter helps, the level is left as it was and `warnings` says what
/// stands there — the plan never spends a pass it cannot promise.
///
/// **That standing material is a fact about the program, so it is recorded where the job keeps such
/// facts.** `warnings` lives in the reply and nowhere else: `cam.plan` says it again on the next
/// run, but `cam.job`, the Toolpaths and Simulate panels and the setup sheet all read
/// `CamSetup::skipped`, so a level named only in a warning is invisible to every one of them. So the
/// level is also pushed onto `skipped`: one entry per level, at the level's own depth, carrying this
/// function's own sentence as its `why`.
///
/// The entry is deliberately **not** a statement that the level went uncut — a row for it is in the
/// plan beside the entry. It says the level keeps material no cutter in the rack can enter, which
/// is what the planner's other skips say as well, and what an operator needs to know before he
/// posts. Recording it at the level's floor is the only depth the planner has, and that is not the
/// depth the standing material's own top sits at — 0.44 mm above it on the E13g lid. So the entry
/// must not be read as vouching for the material: `cam.verify`'s `declined_here` join matches a
/// place's own ground depth within 0.30 mm of a skip's, and it does not need this entry to reach the
/// passage (it reads the passage's own width instead). See [`PlanSkip::depth_mm`].
#[allow(clippy::too_many_arguments)]
fn level_finish_row(
    s: &Session,
    job: &CamJob,
    body: &solidcraft_doc::ModelBody,
    face: &FaceArea,
    part: Option<&cam_verify::Target>,
    resolved: &Region,
    depth: f64,
    area_mm2: f64,
    outer_loops: &[u64],
    members: &[u64],
    stock: &mut StockModel,
    ops: &mut Vec<PlanOp>,
    warnings: &mut Vec<String>,
    skipped: &mut Vec<PlanSkip>,
    site: u8,
    rough: &JobTool,
    kept: &Region,
    cmd: &'static str,
) {
    let face_index = face.index;
    let dbg = std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some();
    let t_finish = std::time::Instant::now();
    let t_missed = std::time::Instant::now();
    let swept = stock_open_below(job.stock_envelope(), kept, stock, depth);
    let missed = if members.is_empty() { level_unreachable(kept, rough.tool.diameter / 2.0) } else { kept.clone() };
    let mut remaining = level_remaining_after_swept(&missed, swept.as_ref());
    let missed_ms = t_missed.elapsed().as_secs_f64() * 1000.0;
    // **More than one narrower mill may be owed.** A level over a relief is frequently a ladder of
    // widths — the E13g lid's bowl rim is 1.07 mm across in most places and wider at its bulges —
    // and the widest finisher that earns its place there (Ø2) still cannot enter the narrow half of
    // it. Taking one finisher and stopping left that narrower half standing with nothing in the
    // plan to say so (`b-plan-9-pocket` cleared 67 mm² of its level's 86 mm² leftover and the other
    // 19 mm² was charged by `cam.verify` as nobody's omission). So the leftover is asked again with
    // the next mill narrower than the last taken, and the level carries one row per width the rack
    // can actually enter — until a cutter leaves no more than the corner fillet the check excuses,
    // no mounted mill is narrow enough to do better, or the chain reaches the narrowest mill there
    // is. Whatever still stands then is written into `skipped`, with the width it stands in.
    let mut ceiling = rough.tool.diameter;
    // The mill whose row left `remaining`: the first asks the rough's own leftover, later ones the
    // last accepted finisher's.
    let mut last: &JobTool = rough;
    // How many finishing rows this level has taken, for the debug trail and the sentences below.
    let mut rows = 0usize;
    loop {
        if dbg {
            eprintln!(
                "level-finish face {face_index} z {:.3} (after {rows} row(s)): kept {:.2} mm2, T{} ({}) leaves {:.3} mm2 in {} ring(s) (leftover read in {missed_ms:.0} ms)",
                -depth,
                kept.area().abs(),
                last.number,
                dia_text(last.tool.diameter),
                remaining.area().abs(),
                remaining.loops().len()
            );
        }
        let left = remaining.area().abs();
        if left <= LEVEL_SLIVER_MM2 {
            return;
        }
    // The **widest** narrower mill that finishes this leftover, and the row it plans. Widest first,
    // because the widest mill that squares a corner is the fastest one that does: a whittler that
    // leaves a few hundredths less is not worth a second tool change. The row is cut over the
    // level's own face at its own floor, exactly as the first one is — the leftover lies somewhere
    // in that face, and a row restricted to the corner would be a region the cutter cannot stand in
    // on its own (a sliver a Ø2 disc does not fit), which the planner refuses rather than stab.
    let mut chosen: Option<(&JobTool, Measured, Region)> = None;
    // **A cutter whose estimate earned the row and whose own path then refused it.** Kept apart from
    // `chosen` so the sentence written when nothing helps can say which cutter was tried and why it
    // was not taken, instead of claiming no mill in the rack was capable.
    let refused: Option<(&JobTool, String)> = None;
    let mut nothing_left_in_stock = false;
    for tool in flat_mills_widest_first(job) {
        if tool.tool.diameter >= ceiling - 1e-9 {
            continue;
        }
        let radius = tool.tool.diameter / 2.0;
        let t_cand = std::time::Instant::now();
        let after_region = level_left_after_narrower(&remaining, kept, radius);
        let after = after_region.area().abs();
        let after_ms = t_cand.elapsed().as_secs_f64() * 1000.0;
        if dbg {
            // The sliver's own opening is only a diagnostic comparison, so it is read only in the
            // debug run: it is a second erase+swell of the same region and doubling the measured
            // cost of the sweep would hide the thing being measured.
            let sliver_alone = level_unreachable(&remaining, radius).area().abs();
            eprintln!(
                "  candidate face {face_index} T{} ({:.3} mm) after {after:.3} mm2 (opening of the sliver alone: {sliver_alone:.3}), left {left:.3}, floor {:.3} (geometry {after_ms:.0} ms)",
                tool.number,
                tool.tool.diameter,
                LEVEL_FILLET_AREA * radius * radius
            );
        }
        // **A pass that halves the standing material, or brings it under its own corner shadow,
        // earns its place** (see [`second_pass_clears_its_corner`]) — with one exception: the
        // narrowest mill in the rack, offered at material no cutter can do better on. Halving exists
        // to stop a tool change that buys little; where the alternative is standing material that no
        // other mounted mill can reach, the smallest mill buys the only improvement left, and the
        // post's uncut check will charge whatever is left standing (t_44c24d0d: the face-167 lip was
        // refused at 19.46 → 10.34 mm² and verified as a failure the Ø1 mm row could have taken).
        let narrowest_mounted = flat_mills_widest_first(job).last().map_or(0.0, |t| t.tool.diameter);
        let last_resort = (tool.tool.diameter - narrowest_mounted).abs() <= 1e-9
            && left - after > LEVEL_SLIVER_MM2;
        if !second_pass_clears_its_corner(left, after, radius) && !last_resort {
            continue;
        }
        let spec = CamOperation {
            id: format!("plan-{}-rest", ops.len() + 1),
            face: Some(face_index as u64),
            member_faces: members.to_vec(),
            tool: Some(tool.number),
            reference_tool: Some(last.number),
            depth: Some(depth),
            setup: site,
            ..planned_op("rest")
        };
        let t_measure = std::time::Instant::now();
        let measured = if members.is_empty() {
            measure_on(s, job, &spec, Some(stock), site, cmd)
        } else if ops.iter().any(|row| crate::cmd::cam_rest::is_level_reference(&spec, &row.spec)) {
            measure_level(job, &spec, stock, face, resolved, part, cmd)
        } else {
            Err(bad(cmd, "missing prior stepped pocket or rest pass"))
        };
        let measure_ms = t_measure.elapsed().as_secs_f64() * 1000.0;
        if dbg {
            eprintln!("  candidate face {face_index} T{} rest measured in {measure_ms:.0} ms", tool.number);
        }
        match measured {
            Ok(m) => {
                // Skip pure-air rest rows where no actual feed motion was generated.
                let has_cut = m.motion.iter().any(|seg| matches!(seg, cam_core::model::Segment::Feed { .. } | cam_core::model::Segment::Arc { .. }));
                if !has_cut {
                    nothing_left_in_stock = true;
                    break;
                }

                chosen = Some((tool, m, after_region));
                break;
            }
            Err(e) => {
                let msg = e.to_string();
                if msg.contains("nothing left to cut") || msg.contains("nothing left worth cutting") {
                    // The swept in-process stock shows the previous cutter already cleared everything
                    // on this level: no rest pass is needed and no air-cutting row should be emitted.
                    nothing_left_in_stock = true;
                    break;
                }
                warnings.push(format!(
                    "the rest pass over face {face_index}'s level at z = {:.2} mm was not offered on T{} ({}): {e}",
                    -depth, tool.number, dia_text(tool.tool.diameter)
                ));
            }
        }
    }
    if dbg {
        eprintln!(
            "level-finish face {face_index}: a finisher was {}, {:.0} ms of finish work for the whole level",
            if chosen.is_some() { "taken" } else { "not taken" },
            t_finish.elapsed().as_secs_f64() * 1000.0
        );
    }
    let Some((tool, m, after_region)) = chosen else {
        if nothing_left_in_stock {
            return;
        }
        let tail = match refused {
            Some((tool, _)) => format!(
                "no narrower mill in the rack takes it down to its own corner allowance — T{} ({} mm) was planned over it and its own path left the material standing",
                tool.number,
                dia_text(tool.tool.diameter)
            ),
            None => "no narrower mill in the rack takes it down to its own corner allowance".to_string(),
        };
        // **The width the passage stands in, measured rather than asserted.** The card that asked
        // for this sentence (t_44c24d0d) asked for a refusal an operator can buy a cutter against:
        // the material's own width and the narrowest mill mounted, side by side. The width is the
        // widest passage that runs through the leftover ([`passage_width`]) — so a mill wider than it
        // cannot enter the passage anywhere, and one narrower than it is what the operator is told to
        // buy.
        let width = passage_width(&remaining);
        let rack = flat_mills_widest_first(job);
        let narrowest = rack.last();
        let (narrow_number, narrow_dia) = narrowest.map_or((0, 0.0), |t| (t.number, t.tool.diameter));
        let narrow_name = narrowest.map_or_else(String::new, |t| t.name.clone());
        let said = format!(
            "face {face_index}'s level at z = {:.2} mm keeps {left:.2} mm² that the rack cannot enter — the material is nowhere wider than {width:.2} mm \
             across, and the narrowest mill mounted is T{narrow_number} ({narrow_name}, {}) — {tail}: it stays standing, and a cutter narrower than {} is the only cure",
            -depth,
            dia_text(narrow_dia),
            dia_text(narrow_dia)
        );
        warnings.push(said.clone());
        // **And in the list the job keeps, one entry for the level.** A warning is a note in one
        // reply; `CamSetup::skipped` is what `cam.job`, both panels and the printed sheet read, so a
        // level whose passage no rack cutter can enter has to be named there beside the rows, or the
        // program reads as the whole part. `depth_mm` is the level's own floor — the only depth the
        // plan knows it by — and the `why` is this function's sentence, word for word, so the reply
        // and the saved list cannot drift apart.
        skipped.push(PlanSkip {
            depth_mm: Some(depth),
            footprint: refused_box(&remaining),
            feature: format!(
                "face {face_index}, a level of the part {depth:.2} mm below the top of the blank ({area_mm2:.0} mm²), which keeps {left:.2} mm² standing in a passage nowhere wider than {width:.2} mm"
            ),
            why: said,
            // **The number behind the sentence, for the check that joins it.** `cam.verify` reads
            // its own grid to ask whether the narrowest mill fits here, and a cell cannot tell a
            // 0.67 mm passage from a 1.05 mm one; this is the plan's own measurement, so the
            // refusal can be held to its number instead of re-derived at the grid's resolution
            // (t_67ec2a83). Only when it really is narrower than the narrowest mill: a width that
            // admits one is not this skip's to declare.
            width_mm: (narrow_dia > 0.0 && width > 0.05 && width < narrow_dia - 1e-9).then_some(width),
            ..PlanSkip::level(face_index, area_mm2)
        });
        return;
    };
    let note = format!(
        "the {} ({} mm) leaves {left:.2} mm² of this level that no disc of its radius can enter — the row is sized by the level's widest place, not its \
         narrowest passage — so the level is finished with T{} ({} mm), over the same face and to the same floor",
        last.name,
        dia_text(last.tool.diameter),
        tool.number,
        dia_text(tool.tool.diameter)
    );
    let spec = CamOperation {
        id: format!("plan-{}-rest", ops.len() + 1),
        face: Some(face_index as u64),
        member_faces: members.to_vec(),
        tool: Some(tool.number),
        reference_tool: Some(last.number),
        depth: Some(depth),
        setup: site,
        ..planned_op("rest")
    };
    push_op(
        ops,
        stock,
        job,
        Some(body),
        PlanOp {
            alternatives: Vec::new(),
            state: state_of(job, &spec),
            spec,
            surface: stock.highest_surface_in(&m.region),
            tool_source: "plan",
            tool_name: tool.name.clone(),
            tool_diameter: tool.tool.diameter,
            rpm: tool.settings.rpm.unwrap_or(0.0),
            feed: tool.settings.feed,
            plunge: tool.settings.plunge,
            stepdown: tool.settings.stepdown,
            stepover: m.settings.stepover,
            est_seconds: m.seconds,
            passes: m.levels,
            holes: m.holes,
            area: m.area,
            advisory: Some(note),
            estimated: false,
            stage: "single",
            leave: 0.0,
            finishes: None,
            coverage: m.coverage.clone(),
            winner: m.winner.clone(),
            motion: m.motion.clone(),
            target: Target::Level { face: face_index as u64, area: area_mm2, depth, loops: outer_loops.to_vec(), planned: m.region, estimate: None },
        },
    );
        // **The row is in the plan; ask the world narrower again.** What this cutter could not enter
        // is the next iteration's `remaining`, and the next mill must be narrower than this one.
        rows += 1;
        last = tool;
        ceiling = tool.tool.diameter;
        let target = if members.is_empty() { &after_region } else { kept };
        let swept = stock_open_below(job.stock_envelope(), target, stock, depth);
        remaining = level_remaining_after_swept(target, swept.as_ref());
    }
}

/// The rim's own loop must not create a second blind pocket across the
/// steps (including any post the cumulative floor deliberately left out).
fn stepped_mouth(ops: &[PlanOp], ring: &[P2]) -> bool {
    let mouth = Region::new(vec![ring.to_vec()]);
    ops.iter().any(|op| {
        if op.spec.member_faces.is_empty() || !matches!(op.spec.op.as_str(), "pocket" | "adaptive") {
            return false;
        }
        let Target::Level { planned, .. } = &op.target else { return false };
        planned.loops().iter().enumerate().any(|(i, boundary)| {
            if planned.is_hole(i) {
                return false;
            }
            let outline = Region::new(vec![boundary.clone()]);
            (outline.area() - mouth.area()).abs() <= 1e-6 && mouth.difference_unsimplified(&outline).is_ok_and(|d| d.is_empty())
        })
    })
}

/// One row per connected component that has a floor at the current depth.
/// A deeper patch can join multiple coplanar shelves. It remains eligible for
/// its own pass, but that pass cannot use the shallower shelves as a bridge.
struct FloorGroup {
    anchor: usize,
    members: Vec<u64>,
    peers: Vec<usize>,
}

fn floor_groups(
    faces: &[FaceArea],
    body: &ModelBody,
    frame: &StockFrame,
    surface: Option<&PartSurface>,
    links: &crate::cmd::cam::plan::StepLinks,
) -> Vec<FloorGroup> {
    use crate::cmd::cam::plan::{FLOOR_EPS, accessible_floor};
    let mut edges = vec![Vec::new(); faces.len()];
    if let Some(surface) = surface {
        let mut usable = vec![None; faces.len()];
        for (i, a) in faces.iter().enumerate() {
            for (j, b) in faces[..i].iter().enumerate() {
                if links.adjacent(a, b)
                    && *usable[i].get_or_insert_with(|| accessible_floor(body, frame, a, surface))
                    && *usable[j].get_or_insert_with(|| accessible_floor(body, frame, b, surface))
                {
                    edges[i].push(j);
                    edges[j].push(i);
                }
            }
        }
    }
    let mut groups = Vec::new();
    let mut emitted = vec![false; faces.len()];
    for (i, anchor) in faces.iter().enumerate() {
        if emitted[i] {
            continue;
        }
        let mut stack = vec![i];
        let mut seen = std::collections::BTreeSet::new();
        let mut members = Vec::new();
        let mut peers = Vec::new();
        while let Some(j) = stack.pop() {
            if !seen.insert(j) || faces[j].z > anchor.z + FLOOR_EPS {
                continue;
            }
            if !edges[i].is_empty() {
                members.push(faces[j].index as u64);
            }
            if (faces[j].z - anchor.z).abs() <= FLOOR_EPS {
                emitted[j] = true;
                if i != j {
                    peers.push(j);
                }
            }
            stack.extend(edges[j].iter().copied());
        }
        members.sort_unstable();
        groups.push(FloorGroup { anchor: i, members, peers });
    }
    groups
}

// Match the facing coverage tolerance only where the live stock confirms
// the faced plane. Preserve fine steps elsewhere and all manual requests.
fn remaining_level_travel(surface: f64, floor: f64, faced: Option<f64>) -> f64 {
    let tol = if faced.is_some_and(|z| (surface - z).abs() <= crate::cmd::cam::plan::FLOOR_EPS) {
        FACE_RESIDUAL_TOL_MM
    } else {
        crate::cmd::cam::plan::FLOOR_EPS
    };
    if surface <= floor + tol { 0.0 } else { surface - floor }
}

/// The blank the machined face does not reach, cleared level by level.
///
/// A plan is written against **one face**, and on a stepped part that face is one level of many.
/// The E13g lid is a boss on a shelf on a rim on a plate: facing the boss and cutting its opening
/// leaves 45 % of the blank standing, and `cam.verify` reports it as material the program never
/// planned to remove — which is exactly what refuses `cam.gcode.export` without `force`.
///
/// A level here is a flat, upward-facing face of the part that stands below the top of the stock
/// and **on ground the machined face's own rows do not clear** — outside the machined face's
/// boundary, or inside it but standing in one of its holes. A level *inside the face's own area* is
/// not proposed: the face's pockets already reach its floor, read from the part itself, and a second
/// operation over ground the program has taken is a cost with no cut in it. The distinction matters
/// on a part whose machined face surrounds a recess — a lid's rim round its bowl — where the floor of
/// the recess lies inside the rim's outline and in a void of the rim's area: no row of the rim cuts
/// it, so it is a level of its own (t_537aa27c, where treating it as the rim's own ground posted
/// 6.30 mm of standing stock over the bowl).
///
/// Each row keeps a face as its absolute floor anchor. Connected floors at or
/// below it supply the cutting area. Holes remain attached to their original
/// face and are handled after all levels have advanced the stock.
fn blank_levels(
    s: &Session,
    job: &CamJob,
    setup_body: Option<&solidcraft_doc::ModelBody>,
    surface: Option<&PartSurface>,
    ops: &mut Vec<PlanOp>,
    skipped: &mut Vec<PlanSkip>,
    ledger: &mut Vec<PlanLevel>,
    warnings: &mut Vec<String>,
    stock: &mut StockModel,
    carried_at_start: Option<&StockModel>,
    throughs: &mut Vec<ThroughOpen>,
    engraved: &[Engraved],
    refused_grooves: &[Refused],
    before: char,
    site: u8,
    include_job_face: bool,
    q: &CamPlanParams,
    cmd: &'static str,
) {
    let state = s.world_state().ok();
    // **The part as this setup leaves it.** A level is an up-facing shelf of the part the machined
    // face does not reach; on side B that is the turned-over body, whose face indices are its own.
    // Reading the world body here named the *side-A* shelf at its side-A index, and accepting the
    // row then resolved that index on the flipped body — a downward face, refused by name
    // ("face 26 … does not face up"), so the second setup's levels could be proposed but never
    // taken.
    let Some(body) = setup_body.or_else(|| state.as_ref().and_then(|st| st.bodies.iter().find(|b| b.name == job.body))) else { return };
    let mut levels: Vec<(usize, f64)> = machinable_faces(body, &job.frame)
        .into_iter()
        // The machined face is where the program already is, and the stock's top is the facing
        // pass's own ground: neither is a level left standing.
        .filter(|(index, z)| (include_job_face || *index != job.face) && -*z > TOP_EPS)
        .collect();
    // Shallowest first: each level is cleared with the material above it still standing, which is
    // the order an operator cuts a stepped part in.
    levels.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut cleared: Vec<(usize, f64)> = Vec::new();
    // **The part's own surface, read once for the whole level list.** `part_under` tessellates the
    // body and rasterises it; a level's room is read against that same map for every level, so
    // reading it inside the loop would pay for one tessellation per level.
    let part = part_under(s, job, site, None, cmd);
    // **The part's own surfaces, in the setup's own frame, read once.** Both level gates below ask
    // the triangles rather than a map: a plan's map is pitched and clipped for the plan, and on the
    // operator's E13g lid, side B, the map the planner read placed a level's ground in the open
    // where the part's own surfaces stand over it. A tessellation of the body is what every map is
    // built from, so reading it directly cannot leave a surface out.
    let part_tris = crate::cmd::cam::part_triangles(
        body,
        job,
        crate::cmd::cam_field::DEFAULT_CELL_MM,
        crate::cmd::cam::part_offset_of(job, site),
    )
    .ok();
    let part_mesh = part_tris.as_deref().map(PartMesh::new);
    if std::env::var_os("SC_CAM_DISC_DEBUG").is_some() {
        match part_tris.as_ref() {
            Some(t) => {
                let zmin = t.iter().flat_map(|t| t.iter().map(|p| p[2])).fold(f64::INFINITY, f64::min);
                let zmax = t.iter().flat_map(|t| t.iter().map(|p| p[2])).fold(f64::NEG_INFINITY, f64::max);
                eprintln!("DISC part_tris {} triangles z {zmin:.3}..{zmax:.3}", t.len());
            }
            None => eprintln!("DISC part_tris NONE"),
        }
    }
    let dbg_levels = std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some();
    if dbg_levels {
        let tol = (body.body.size() * 2e-3).max(1e-9);
        match body.body.faces(tol) {
            Ok(all) => {
                let mut flat: Vec<_> = all
                    .iter()
                    .filter(|f| f.area > 1.0)
                    .filter(|f| f.plane_normal.is_none_or(|n| n.z.abs() >= 0.9))
                    .collect();
                flat.sort_by(|a, b| b.area.total_cmp(&a.area));
                eprintln!("FACES {} total, {} near-horizontal over 1 mm2:", all.len(), flat.len());
                for f in flat.iter().take(80) {
                    eprintln!(
                        "FACE {} n={:?} area {:.2} centroid z {:.3} (frame z {:.3})",
                        f.index,
                        f.plane_normal,
                        f.area,
                        f.centroid.z,
                        job.frame.z_of(f.centroid.z)
                    );
                }
            }
            Err(e) => eprintln!("FACES unreadable: {e}"),
        }
    }
    // **What each detected face *is*, before the reader is asked to interpret it.** A face whose
    // boundary cannot be chained still stands on the body's own face list with an area, and that
    // number is what its refusal owes the operator: how much of the part no row will cover. Read
    // once for the whole level list, exactly as the part map above is — the sentence that needs it
    // is written for a level nothing unusual happened to, so it must not cost a tessellation each.
    let face_areas: Vec<f64> = match body.body.faces((body.body.size() * 2e-3).max(1e-9)) {
        Ok(faces) => {
            let span = faces.iter().map(|f| f.index).max().map_or(0, |m| m + 1);
            let mut out = vec![0.0_f64; span];
            for f in &faces {
                if let Some(slot) = out.get_mut(f.index) {
                    *slot = f.area;
                }
            }
            out
        }
        Err(_) => Vec::new(),
    };
    let t_blanks = std::time::Instant::now();
    // **One tessellation for the whole level list.** `operation_face` reads a face off a mesh of the
    // body, and it built a fresh one for every level and every level's holes — seconds per level on a
    // relief like the operator's lid, which is the per-level cost that has nothing to do with what the
    // level cuts. The mesh is the same for the whole body under this setup, so it is read once here.
    let level_mesh = body.body.mesh(&solidcraft_kernel::MeshTolerance::chord((body.body.size() * 2e-3).max(1e-9))).ok();
    // What was detected, kept aside: every branch below must leave an entry for each of these
    // levels, and the pass after the loop proves it did.
    let detected = levels.clone();
    let mut floors = Vec::new();
    let mut floor_points = std::collections::BTreeMap::new();
    let mut mouth_floors = std::collections::BTreeSet::new();
    for (index, z) in levels {
        let t_level = std::time::Instant::now();
        if dbg_levels {
            eprintln!("LEVEL-AT {} ms start face {index}", t_blanks.elapsed().as_millis());
        }
        let got = operation_face_with(body, index, &job.frame, level_mesh.as_ref());
        let level_ground = got.as_ref().ok().and_then(|face| face.region.max_inscribed_point());
        if dbg_levels {
            match &got {
                Ok(face) => {
                    let (_, ins) = level_ground.unwrap_or((P2::ORIGIN, 0.0));
                    eprintln!(
                        "LEVEL face {index} z = {:.3} area {:.2} mm2 inner {:.3} loops {} enclosed {} (face read {} ms)",
                        -z,
                        face.region.area().abs(),
                        ins,
                        face.region.loops().len(),
                        enclosed(&face.outer, &job.outer),
                        t_level.elapsed().as_millis()
                    );
                }
                Err(e) => eprintln!("LEVEL face {index} z = {:.3}: operation_face failed: {e}", -z),
            }
        }
        // **A face the reader cannot interpret is a refusal, not a gap.** This `continue` used to be
        // the whole of what the planner said about it: the level was enumerated from the body's own
        // face list (it is up-facing and flat), the reader then failed to chain its boundary into
        // loops — the E13g lid's "edge … is not an exact curve in that face's plane" is this
        // reader's sentence — and the level vanished from the plan without a row, a warning or a
        // word on the setup sheet. An operator found the material standing afterwards with a
        // caliper, long after the plan said nothing. The refusal now carries the face's own number,
        // the reader's reason word for word, the area it stands over and its height, in the job's
        // `skipped` list and on the page.
        let face = match got {
            Ok(face) => face,
            Err(_) => {
                let area = face_areas.get(index).copied().unwrap_or(0.0);
                let reason = face_refusal_reason(body, index, &job.frame);
                let (skip, entry, warning) = unreadable_face_refusal(index, z, area, &reason);
                warnings.push(warning);
                ledger.push(entry);
                skipped.push(skip);
                continue;
            }
        };
        // **The mouths this face carries, for the pass that follows.** Every hole in a level's
        // plate is one of its own inner loops, and a mouth with no part material anywhere in it is
        // a hole right through the part — the one feature both setups owe, because the column of
        // blank standing in it shows up in *either* side's `cam.verify` (t_b4be9a31). Collected
        // here because this loop already holds the face: walking the body's faces a second time to
        // ask the same question costs the whole planner's most expensive step again.
        if let Some(surface) = surface {
            for (i, ring) in face.region.loops().iter().enumerate() {
                if ring.len() < 3 || !face.region.is_hole(i) {
                    continue;
                }
                if let Some(open) = ThroughOpen::of(ring, -z, surface)
                    && !seen_open(throughs, &open)
                {
                    throughs.push(open);
                }
            }
        }
        let depth = -z;
        let area_mm2 = face.region.area().abs();
        // **A groove's own floor is not a level.** The engraving phase has already cut the modelled
        // grooves of this face, and each groove's floor is an up-facing face of the part at the
        // groove's depth: enumerating it here used to decline the same geometry a second time, in
        // the level reader's words ("nothing in the rack can clear it"), about a groove the program
        // in front of the operator does cut. The ground is read on the level's own region, and a
        // floor that lies inside an engraved groove is reported as that row's, with the row named.
        let level_at = level_ground.map(|(a, _)| a);
        if std::env::var_os("SC_CAM_ENGRAVE_DEBUG").is_some() {
            let hits: Vec<String> = engraved.iter().map(|e| format!("{}:{}", e.ordinal, level_at.is_some_and(|at| e.region.contains(at)))).collect();
            eprintln!(
                "ENGRAVE face {index} at {level_at:?} area {area_mm2:.3} engraved loops [{}] regions {:?}",
                hits.join(" "),
                engraved.iter().map(|e| (e.ordinal, e.region.bounds())).collect::<Vec<_>>()
            );
        }
        if let Some(at) = level_at
            && let Some(groove) = engraved.iter().find(|e| {
                e.region.contains(at)
                    && face.region.difference(&e.region).is_ok_and(|r| r.area().abs() < 1e-6)
                    && stock.highest_surface_in(&face.region) <= z + 1e-5
            })
        {
            ledger.push(PlanLevel {
                face: index,
                z,
                area_mm2,
                state: "covered",
                operation: Some(groove.row.clone()),
                why: Some(format!(
                    "its ground is the floor of the modelled groove loop {} follows, and `{}` engraves it: a cone at the \
                     groove's own width cuts it to the depth its point reaches, so this floor is that row's work rather \
                     than a level of its own",
                    groove.ordinal, groove.row
                )),
            });
            continue;
        }
        // **A groove's floor that the engraving refused is still the groove's floor.** Reporting it
        // as a level "nothing in the rack can clear it" would repeat the declination in a second
        // vocabulary and hide the cutter that would do it, which the engraving phase already named.
        if let Some(at) = level_at
            && let Some(groove) = refused_grooves.iter().find(|g| g.region.contains(at))
        {
            let why = format!(
                "its ground is the floor of the modelled groove loop {} states, and that groove is not being cut: {}",
                groove.ordinal, groove.why
            );
            skipped.push(PlanSkip {
                depth_mm: Some(-z),
                feature: format!("face {index}, a level of the part {:.2} mm below the top of the blank ({area_mm2:.0} mm²)", -z),
                why: why.clone(),
                ..PlanSkip::plain()
            });
            ledger.push(PlanLevel {
                face: index,
                z,
                area_mm2,
                state: "declined",
                operation: None,
                why: Some(why),
            });
            continue;
        }
        // **A level the part itself covers is not this setup's to cut.**
        //
        // Seen from this face, a level clear is one `pocket` at one depth over one loop of a level
        // of the part. The clearance behind that whole pass is that the ground under the loop is
        // material the rows *above* it may take down: the machined face's own level, or a shelf the
        // design has already opened towards it. Where the part's own surface over the loop stands
        // above its floor — an internal channel, a shelf under a roof — a row cut to that floor is
        // driven straight through material the design keeps. `cam.verify` judges exactly that and
        // refuses the program: on the operator's E13g lid, side B's `b-plan-15-pocket` is a face
        // 21.05 mm below the top of the blank whose ground is covered by 8.10 mm of the part, and
        // the pocket the planner proposed was refused with 22 gouges — "the part is at
        // z = -12.95 mm and the tool is at -21.05 mm".
        //
        // The reading is the check's own map ([`cam_verify::Target`]) at the check's own tolerance,
        // and [`standing_above`] is the same measurement the planner already trusts to keep a level
        // off the ground standing over it. A level whose ground is mostly covered is reported as a
        // refusal that states what stands over it, how high, and where — declined, never deepened
        // to fit a cutter, and never quietly filed as the machined face's own ground.
        //
        // **Half the level, not any part of it.** A step beside a level is a shelf the row cuts up
        // to (that is what `level_room` is for); ground over *most* of the loop is the level not
        // being visible from this face at all.
        if let Some(mesh) = part_mesh.as_ref()
            && let Some((covered, over_z, over_at)) = mesh_standing_over(mesh, &face.region, z)
            && covered > 0.0
            && covered >= 0.5 * area_mm2
        {
            {
                let into = over_z - z;
                let why = format!(
                    "face {index} is a level of the part {depth:.2} mm below the top of the blank, but the part's own material stands over it: \
                     {covered:.0} mm² of its ground (of {area_mm2:.0} mm²) lies under surface at z = {over_z:.2} mm — the highest of it at \
                     ({x:.2}, {y:.2}) mm — so {into:.2} mm of the part itself stands between this face and the machined one, and no cutter \
                     coming down from this face reaches that ground, whatever its diameter: this is a face of an opening the design keeps inside \
                     the part (an undercut), and a row planned down to it would drive the cutter {into:.2} mm into material the part keeps. \
                     Machine it from the side it opens towards, or open it in the design until a mounted cutter can come down to it",
                    depth = -z,
                    covered = covered,
                    area_mm2 = area_mm2,
                    over_z = over_z,
                    x = over_at[0],
                    y = over_at[1],
                    into = into,
                );
                warnings.push(format!("level of face {index} is not cut: {why}"));
                skipped.push(PlanSkip {
                    depth_mm: Some(depth),
                    feature: format!("face {index}, a level of the part {depth:.2} mm below the top of the blank ({area_mm2:.0} mm²)"),
                    why: why.clone(),
                    ..PlanSkip::level(index, area_mm2)
                });
                ledger.push(PlanLevel {
                    face: index,
                    z,
                    area_mm2,
                    state: "declined",
                    operation: None,
                    why: Some(why),
                });
                continue;
            }
            // **Ground over less than half the loop is a step, not a roof.** Such a level is still
            // this level's and is planned exactly as it was planned before this gate existed.
        }
        // **A level inside the machined face's own ground is planned — by that face's rows** — but
        // only when it *stands on* that ground. `enclosed` alone asks whether the level's boundary
        // lies inside the job face's outer loop, and a face whose boundary surrounds a recess (the
        // cover lid's rim around its bowl, any part whose top is a frame) answers yes for the
        // recess floor at the bottom of it: the floor's loops are inside the rim's outline while
        // standing in one of the rim's own holes, which no row of the job face cuts. Marking such a
        // floor `covered` left the whole recess in the blank — the side-B rotated-body program of
        // t_537aa27c was posted over 6.30 mm of standing stock in exactly this way.
        //
        // So the ground is read on the face's **region**, holes and all: a level whose own interior
        // is a void of the machined face's area is a level of its own, and falls through to a row.
        let in_face_hole = enclosed(&face.outer, &job.outer)
            && level_ground.is_some_and(|(at, reach)| reach > 0.0 && !job.region.contains(at));
        // **A level that *is* one of the machined face's holes is that hole's own floor**, not a
        // level of its own: the face's loop set carries every opening in it as a hole and the
        // face's own rows plan a pocket over that loop at the hole's floor. Same ground, two names
        // — planning both lays a second pocket over the first (on the dished mouth's part the flat
        // 25 mm² floor was emitted as `plan-2-pocket` (this level row) *and* as `plan-3-pocket` (the
        // loop's own row), at the same depth and area). The reading is coincidence, not containment:
        // the level must lie inside the hole and cover most of it, so a floor standing on a shelf
        // inside a deeper opening keeps its own row, and a bowl whose floor is far smaller than its
        // mouth is still a level of its own.
        let level_is_face_hole = in_face_hole
            && level_ground.is_some_and(|(at, _)| {
                let area = area_mm2;
                (0..job.loops.len()).any(|i| {
                    job.loops.is_hole(i)
                        && region_of_loops(&job.loops, &[i as u64 + 1]).is_some_and(|hole| {
                            let hole_area = hole.area().abs();
                            let covers_hole = hole_area > 0.0
                                && hole.contains(at)
                                && area <= hole_area * 1.02
                                && area >= hole_area * 0.95;
                            if !covers_hole {
                                return false;
                            }
                            // Only defer to the face's hole-loop pocket when no taller island
                            // stands inside the mouth above this floor (otherwise Step 3 stops at
                            // the island top and leaves the bowl floor completely uncut).
                            match (surface, job.loops.loop_at(i)) {
                                (Some(s), Some(pts)) => s
                                    .mouth_bottom(pts, job.face_z)
                                    .is_none_or(|b| b.highest <= z + 0.10),
                                _ => true,
                            }
                        })
                })
            });
        // A tiny well can occupy less than five percent of a mouth. Defer
        // this heuristic until we know whether the floor joins another step.
        if level_is_face_hole {
            mouth_floors.insert(index);
        }
        if enclosed(&face.outer, &job.outer) && !in_face_hole {
            // What changes for the level that *is* the face's own ground is that it is no longer
            // *invisible*. A recess the face's pockets do reach is `covered`; if the height field
            // later shows material standing there, `cam.verify` says so about a level the plan
            // enumerated, instead of finding ground the planner never mentioned.
            ledger.push(PlanLevel {
                face: index,
                z,
                area_mm2,
                state: "covered",
                operation: None,
                why: Some(format!(
                    "its ground lies inside the boundary of face {} — the face this setup machines — so the planner treats it as that \
                     face's own ground rather than a level of its own: the row planned over the loop that bounds it clears it when the \
                     face's loop set carries one, and `cam.verify` is what says whether it did",
                    job.face
                )),
            });
            continue;
        }
        if area_mm2 <= 1e-9 {
            ledger.push(PlanLevel {
                face: index,
                z,
                area_mm2,
                state: "empty",
                operation: None,
                why: Some("the face encloses no measurable area, so there is nothing on it to cut".to_string()),
            });
            continue;
        }
        floor_points.insert(face.index, level_ground);
        floors.push(face);
    }

    // Resolve every group before emitting its row. FaceArea.z is the stock-frame
    // plane height, so descending Z gives increasing absolute depth.
    floors.sort_by(|a, b| b.z.total_cmp(&a.z).then(a.index.cmp(&b.index)));
    let links = crate::cmd::cam::plan::StepLinks::new(body, &job.frame);
    let mut groups = floor_groups(&floors, body, &job.frame, surface, &links);
    let faced = ops.iter().rev().find(|o| o.spec.op == "face" && o.spec.setup == site)
        .and_then(|o| o.spec.skim.map(|skim| o.surface - skim));
    for group in &mut groups {
        let face = &floors[group.anchor];
        let (index, z) = (face.index, face.z);
        // A stepped union subtracts every inner loop, even a bore which
        // opens below the anchor. On a perforated floor that excludes the
        // disc from the webs between holes. Use the native face resolver
        // (which checks each mouth for standing islands) and leave deeper
        // floors to their own rows. Never separate coplanar peers.
        let perforated = job.is_rotary() && group.members.len() > 1 && group.peers.is_empty()
            && face.region.loops().len() > 1
            && level_region(face, surface, Some((body, job))).area().abs() > face.region.area().abs() + 1e-3;
        if perforated {
            group.members.clear();
        }
        if group.members.is_empty() && mouth_floors.contains(&index) {
            ledger.push(PlanLevel {
                face: index,
                z,
                area_mm2: face.region.area().abs(),
                state: "covered",
                operation: None,
                why: Some(format!("the pocket on face {} owns this opening and its floor", job.face)),
            });
            continue;
        }
        let depth = -z;
        let t_level = std::time::Instant::now();
        let (mut room_ms, mut room_calls) = (0.0_f64, 0_usize);
        let (mut measure_ms, mut measures) = (0.0_f64, 0_usize);
        let outer_loops: Vec<u64> = (0..face.loops.len())
            .filter(|i| !face.loops.is_hole(*i) && face.loops.depth(*i) == 0)
            .map(|i| i as u64 + 1)
            .collect();
        let mut probe = CamOperation {
            id: format!("plan-{}-pocket", ops.len() + 1),
            face: Some(index as u64),
            member_faces: group.members.clone(),
            depth: Some(depth),
            // **The setup this row belongs to.** `measure_on` re-plans the row from this spec, and
            // a spec that does not say which setup it is resolves its face on the *world* body:
            // side B's level 45 faces down there, so every row of a carried setup was refused
            // ("face 45 … does not face up") and the level's openings were never planned.
            setup: site,
            ..planned_op("pocket")
        };
        let resolved = if group.members.is_empty() {
            cleared_elsewhere(s, job, &probe, Some(face), Some(stock), cmd)
        } else {
            let regions =
                floors.iter().filter(|f| group.members.binary_search(&(f.index as u64)).is_ok()).map(|f| (f.index, f.region.clone())).collect();
            crate::cmd::cam::plan::union_floors(regions, &links)
                .map(|region| Some(crate::cmd::cam::plan::Cleared { region, from_leftover: false }))
                .map_err(|why| bad(cmd, why))
        };
        let level_cleared = match resolved {
            Ok(Some(c)) => c.region,
            Ok(None) => face.region.clone(),
            Err(e) => {
                let (skip, entry, warning) = unreadable_face_refusal(index, z, face.region.area().abs(), &e.to_string());
                warnings.push(warning);
                ledger.push(entry);
                skipped.push(skip);
                continue;
            }
        };
        let stepped = !probe.member_faces.is_empty();
        if stepped && dbg_levels {
            eprintln!("STEP-UNION face {index} z {z:.6} members {:?} area {:.6} mm2", group.members, level_cleared.area().abs());
        }
        let ground = if stepped { &level_cleared } else { &face.region };
        let open = plastic_steps(&job.material).is_some() && open_ground(ground, part.as_ref(), -depth);
        let level_step = |tool: &JobTool| open.then(|| plastic_roughing_defaults(job, tool, false).stepover).flatten();
        let area_mm2 = ground.area().abs();
        let face_point = floor_points[&index];
        let inner = if stepped { ground.max_inscribed_point() } else { face_point }.map_or(0.0, |(_, r)| r);
        let read_ms = t_level.elapsed().as_secs_f64() * 1000.0;
        if dbg_levels {
            eprintln!(
                "level-clock face {index}: face, mouths and already-open ground read in {read_ms:.0} ms; cleared area {:.2} mm2 in {} loop(s)",
                level_cleared.area().abs(),
                level_cleared.loops().len()
            );
        }
        // **A level the stock no longer stands over is not cut at all.** `cleared_elsewhere` now
        // takes out of the region the ground the rows ahead (or the setup before this one) have
        // already taken to this level's own floor. If that leaves nothing of a face that really has
        // ground, every pass a row would make is travel through air: the level is reported, naming
        // the row that opened it, rather than planned at full depth.
        let surface_z = stock.highest_surface_in(ground);
        let travel = remaining_level_travel(surface_z, z, faced);
        if (level_cleared.area().abs() < 1.0 && area_mm2 >= 1.0 || travel == 0.0)
            && state_of(job, &probe) != "present"
        {
            let at = face_point.map(|(a, _)| a).unwrap_or(P2::ORIGIN);
            let opener = ops.iter().rev().find(|o| target_reaches(job, setup_body, &o.target, at)).map(|o| format!("`{}`", o.spec.id));
            let stood = stock.depth_at(at.x, at.y);
            let why = match opener {
                _ if travel == 0.0 && surface_z > z => format!(
                    "the remaining {:.4} mm over this level is within the automatic coverage tolerance", surface_z - z
                ),
                Some(id) => format!(
                    "the ground it stands over is already open: the rows ahead of this one have taken it to {stood:.2} mm below the top of the blank, \
                     which is at or below the {depth:.2} mm this level cuts to — {id} reaches this ground on its way past, so a pass of its own would \
                     remove nothing"
                ),
                None => format!(
                    "the ground it stands over is already open: the block this setup received stands at {stood:.2} mm below the top of the blank here, \
                     at or below the {depth:.2} mm this level cuts to — the setup before this one took it off, so a pass of its own would remove nothing"
                ),
            };
            warnings.push(format!("level of face {index} is not cut: {why}"));
            skipped.push(PlanSkip {
                depth_mm: Some(depth),
                feature: format!("face {index}, a level of the part {depth:.2} mm below the top of the blank ({area_mm2:.0} mm²)"),
                why: why.clone(),
                ..PlanSkip::level(index, area_mm2)
            });
            ledger.push(PlanLevel {
                face: index,
                z,
                area_mm2,
                state: "covered",
                operation: None,
                why: Some(why),
            });
            continue;
        }
        // **The ground above this level, read once for every cutter it is asked about.** A level is
        // asked about once per mounted mill and again for its finish pass; `standing_above` reads
        // the whole level's bounding box out of the part and does not depend on the cutter, so it
        // is held here across the radii and the finish row reuses the room the same radius already
        // read. `rooms` keeps the whole `LevelRoom`, not only the two numbers, so nothing the plan
        // needs is thrown away and read a second time.
        let mut chosen: Option<(&JobTool, Measured)> = None;
        let mut priced: Option<(&JobTool, Work)> = None;
        let mut refusals = Vec::new();
        let mut stand_cache: Option<StandingAbove> = None;
        let mut rooms: Vec<(f64, Option<LevelRoom>)> = Vec::new();
        let mut room_of = |radius: f64, rooms: &mut Vec<(f64, Option<LevelRoom>)>| -> Option<(f64, f64)> {
            if let Some((_, room)) = rooms.iter().find(|(r, _)| (*r - radius).abs() <= 1e-9) {
                return room.as_ref().and_then(|lr| lr.cutter_room(radius));
            }
            let t_room = std::time::Instant::now();
            let got = {
                let p = part.as_ref()?;
                let stand = match stand_cache.clone() {
                    Some(stand) => stand,
                    None => {
                        let read = standing_above(job.stock.size, &level_cleared, p, -depth)
                            .unwrap_or_else(StandingAbove::empty);
                        stand_cache = Some(read.clone());
                        read
                    }
                };
                let lr = level_room_on(job.stock.size, &level_cleared, p, -depth, radius, stand);
                let got = lr.as_ref().and_then(|lr| {
                    let room_info = lr.cutter_room(radius)?;
                    // A cutter accepted via `room_of` must actually sweep part of this face's own
                    // ground (`face.region`), not only a disconnected void inside an island.
                    let swept = lr.room.inflate(-radius).inflate(radius);
                    let covers_face = face
                        .region
                        .intersection(&swept)
                        .ok()
                        .is_some_and(|ov| ov.area().abs() > 1e-2);
                    covers_face.then_some(room_info)
                });
                rooms.push((radius, lr));
                got
            };
            let ms = t_room.elapsed().as_secs_f64() * 1000.0;
            room_ms += ms;
            room_calls += 1;
            if dbg_levels {
                eprintln!("level-room face {index} radius {radius:.3}: {got:?} in {ms:.0} ms");
            }
            got
        };
        let mut mills = flat_mills_widest_first(job);
        if perforated {
            // Prefer a disc that fits on the floor itself before borrowing
            // room from a neighbouring step. Still measure every candidate.
            mills.sort_by_key(|tool| tool.tool.radius() > inner + super::cam_field::DEFAULT_CELL_MM);
        }
        for tool in mills {
            let radius = tool.tool.diameter / 2.0;
            let (inner, area_here) = if tool.tool.diameter > 2.0 * inner + 1e-9 {
                match if stepped { None } else { room_of(radius, &mut rooms) } {
                    Some((half, area)) => (half, area),
                    None => {
                        // **A level whose own ground is a sliver has no coded room in it.** Quoting
                        // "wider than the level's 0.00 mm half-width" describes a measurement
                        // nobody can picture; the state is that the ground between its middle and
                        // its wall is thinner than any disc, so the row says that instead.
                        refusals.push(if inner < 0.005 {
                            format!(
                                "T{} ({} mm) cannot stand on the level's own ground: from its middle to its own wall there is no room in it at all, and the ground beside it that stands at or below this floor leaves none for the disc either",
                                tool.number,
                                dia_text(tool.tool.diameter)
                            )
                        } else {
                            format!(
                                "T{} ({} mm) is wider than the level's {:.2} mm half-width, and the ground beside it that stands at or below this floor leaves no room for the disc either",
                                tool.number,
                                dia_text(tool.tool.diameter),
                                inner
                            )
                        });
                        continue;
                    }
                }
            } else {
                (inner, area_mm2)
            };
            let step = level_step(tool);
            let settings = Settings { stepover: step.unwrap_or(tool.settings.stepover), ..tool.settings };
            let work = pocket_work(area_here, inner, tool.tool.diameter, &settings, travel);
            // Over the planning budget: priced, not dropped — the same bargain the face's own
            // pockets get, and the path is made when the operator accepts the row.
            //
            // **A row priced from geometry is never measured**, so the one refusal geometry
            // cannot settle has to be made here, exactly as it is on the machined face: a level
            // 23.50 mm below the top of the blank was proposed on a Ø6 mill with a 22 mm flute,
            // and `cam.plan.accept` — which measures every row it takes — refused the plan the
            // panel had just offered.
            //
            // **The ruler is the blank's top, not the surface the rows ahead leave.** Measuring
            // from the local surface made the two readers disagree: a level 21.15 mm down whose
            // region the facing pass had already opened to −6.55 read as a 14.60 mm cut, passed
            // here, and `cam.plan.accept` refused it against its own ruler ("`plan-33-pocket` cuts
            // to 21.15 mm below the top of the blank and T1's flutes are 19.05 mm long"). The
            // measured path has always spoken in that ruler — `plan_operation` hands
            // `flute_depth_refusal` the row's depth below the blank's top — so a priced row must
            // use it too, or the panel offers a plan its own acceptance throws back.
            let halo_pad = tool.shank.max(tool.tool.diameter) / 2.0 + cam_core::ops::SHANK_CLEARANCE_MM;
            let halo = level_cleared.inflate(halo_pad);
            let wall_top = if halo.is_empty() { 0.0 } else { stock.highest_surface_in(&halo) };
            let cut = (depth + wall_top.min(0.0)).max(0.0);
            let flute = tool.tool.flute_length;
            if cut > flute + 1e-9 && crate::cmd::cam::plan::wall_relief(tool) + 1e-9 < cam_core::ops::SHANK_CLEARANCE_MM {
                refusals.push(format!(
                    "T{}: this level is {cut:.2} mm below the top of the blank, deeper than its {flute:.2} mm flute: give this level a cutter with at least {cut:.2} mm of flute, or take it in a second setup",
                    tool.number
                ));
                continue;
            }
            // **Both arms of the chooser stand behind it.** The check above used to run only on the
            // priced arm, so a level inside the planning budget was measured and offered at any depth
            // `measure` accepted, and `cam.plan.accept` threw the plan back where the flutes could not
            // reach (t_ab3b255a: the E13g lid's carried side, whose level rows would otherwise leave
            // that setup with no plan at all).
            // A partial roof can be outside the actual swept path. Preserve
            // that path when it clears, and measure a clipped replacement
            // only when the candidate crosses retained material.
            probe.clip_shelves = false;
            if !work.fits(inner) && !(stepped
                && crate::cmd::cam::plan::floor_components(&level_cleared).is_ok_and(|parts| parts.len() > 1))
            {
                if !stepped && surface.is_some_and(|mesh| mesh.over_floor(face)) {
                    let Some(target) = part.as_ref() else {
                        refusals.push(format!("T{} needs a surface map to check the shelf", tool.number));
                        continue;
                    };
                    let mut trial = CamOperation { tool: Some(tool.number), ..probe.clone() };
                    trial.cut.stepover = if open { step } else { work.within_budget_stepover(inner, tool.tool.diameter) };
                    match plan_proposed_on_face(s, job, &trial, Some(stock), cmd) {
                        Ok((path, _)) => {
                            probe.clip_shelves = crate::cmd::cam::plan::contour_crosses_a_step(&path, tool, target, radius).is_some();
                        }
                        Err(e) => {
                            refusals.push(format!("T{}: {e}", tool.number));
                            continue;
                        }
                    }
                }
                if !probe.clip_shelves {
                    priced = Some((tool, work));
                    break;
                }
            }
            let mut spec = CamOperation { tool: Some(tool.number), ..probe.clone() };
            spec.cut.stepover = step;
            let t_measure = std::time::Instant::now();
            let trial = rough_probe(q, tool, &spec);
            let measured = if stepped {
                measure_level(job, &trial, stock, face, &level_cleared, part.as_ref(), cmd)
            } else {
                measure_on(s, job, &trial, Some(stock), site, cmd)
            };
            measure_ms += t_measure.elapsed().as_secs_f64() * 1000.0;
            measures += 1;
            match measured {
                Ok(m) => {
                    // **A row that would cut the part is offered to the next mill down, not the
                    // whole level to nobody.** The widest mill is chosen by the level's widest
                    // place; where its own path buries the cutter in a wall beside that floor, a
                    // narrower mill over the same ground may cut it clean — the cover lid's ring
                    // levels are exactly this, and refusing them on T1's collision left 187 and
                    // 223 mm² of a finished lid in the blank (t_67ec2a83). Only when the narrowest
                    // mounted mill collides as well is the level declined, and then the refusal
                    // names the place and the mill.
                    if let Some(mesh) = part_mesh.as_ref()
                        && let Some(said) = row_cuts_kept_material(mesh, index, depth, tool, &m)
                    {
                        refusals.push(format!("T{} ({}): {said}", tool.number, dia_text(tool.tool.diameter)));
                        continue;
                    }
                    // **A row that cannot be held to its own coverage claim is not offered either.**
                    // The card that opened this (t_67ec2a83) put it plainly: a row whose claim the
                    // finer reading refuses has not swept the place it says it swept, and proposing
                    // it anyway ships a short row the check then charges as missed material with the
                    // plan's own number against it. The next mill down may hold the same claim over
                    // the same ground; if none does, the level is declined with its measured
                    // passage, which is a statement an operator can act on and a silent row is not.
                    if !finisher_keeps_its_claim(&m) {
                        let said = m.coverage.as_ref().map(|a| a.words(&spec.id, tool.tool.diameter)).unwrap_or_default();
                        refusals.push(format!(
                            "T{} ({}): the row it would post over face {index} leaves material standing inside its own claim — {said}",
                            tool.number,
                            dia_text(tool.tool.diameter)
                        ));
                        continue;
                    }
                    chosen = Some((tool, m));
                    break;
                }
                Err(e) => refusals.push(format!("T{}: {e}", tool.number)),
            }
        }
        let mut planned = chosen.as_ref().map_or_else(|| level_cleared.clone(), |(_, m)| m.region.clone());
        let mut estimate = None;
        if chosen.is_none()
            && let Some((tool, _)) = &priced
        {
            let radius = tool.tool.radius();
            let env = crate::cmd::cam::plan::envelope_of(tool, &job.machine);
            match crate::cmd::cam_keepout::clip(&planned, &job.keepouts, &env, depth, radius) {
                Ok((usable, _)) if !usable.is_empty() => {
                    planned = usable;
                    let opening = planned.erode(radius).inflate(radius);
                    estimate = opening.intersection_unsimplified(&planned).ok();
                }
                _ => {
                    refusals.push(format!("T{}: the keep-outs leave no usable pocket on this level", tool.number));
                    priced = None;
                }
            }
        }
        let level_surface = stock.highest_surface_in(&planned);
        let level = Target::Level { face: index as u64, area: area_mm2, depth, loops: outer_loops.clone(), planned: planned.clone(), estimate };
        let level_note = match stock.origin() {
            crate::cmd::cam_stock::StockOrigin::Carried { setup, .. } if stock.carried() => {
                let before_level = char::from(b'a' + *setup);
                let left = (depth + level_surface).max(0.0);
                format!(
                    "; it stands {depth:.2} mm below the surface at z = {level_surface:.2} mm the flip leaves on top, and the {left:.2} mm of material over it is what setup {before_level} left on the other side"
                )
            }
            _ => String::new(),
        };
        let shown_ground = ground.clone();
        match (chosen, priced) {
            (Some((tool, m)), _) => {
                let mut spec = CamOperation { tool: Some(tool.number), ..probe };
                spec.cut.stepover = level_step(tool);
                let op_id = covered_by(job, &spec).unwrap_or_else(|| spec.id.clone());
                let op_state = state_of(job, &spec);
                push_op(ops, stock, job, Some(body), PlanOp {
                    alternatives: Vec::new(),
                    state: state_of(job, &spec),
                    spec,
                    surface: level_surface,
                    tool_source: "plan",
                    tool_name: tool.name.clone(),
                    tool_diameter: tool.tool.diameter,
                    rpm: tool.settings.rpm.unwrap_or(0.0),
                    feed: tool.settings.feed,
                    plunge: tool.settings.plunge,
                    stepdown: tool.settings.stepdown,
                    stepover: m.settings.stepover,
                    est_seconds: m.seconds,
                    passes: m.levels,
                    holes: m.holes,
                    area: m.area,
                    advisory: (!level_note.is_empty()).then(|| level_note.trim_start_matches("; ").to_string()),
                    estimated: false,
                    stage: "single",
                    leave: 0.0,
                    finishes: None,
                    coverage: m.coverage.clone(),
                            winner: m.winner.clone(),
                            motion: m.motion.clone(),
                    target: level,
                });
                // **The level's second row, when its own cutter cannot enter part of it.** The
                // region the row really cuts (`m.region`, the face with the standing ground taken
                // out) is what the leftover is read from, so this cannot disagree with the row
                // ahead about what it left.
                level_finish_row(
                    s,
                    job,
                    body,
                    face,
                    part.as_ref(),
                    &level_cleared,
                    depth,
                    area_mm2,
                    &outer_loops,
                    &group.members,
                    stock,
                    ops,
                    warnings,
                    skipped,
                    site,
                    tool,
                    &m.region,
                    cmd,
                );
                ledger.push(level_row(index, z, area_mm2, op_state, op_id));
            }
            (None, Some((tool, work))) => {
                let coarser = if open { level_step(tool) } else { work.within_budget_stepover(inner, tool.tool.diameter) };
                let stepover = coarser.unwrap_or(work.stepover);
                let settings = Settings { stepover, ..tool.settings };
                let settled = pocket_work(area_mm2, inner, tool.tool.diameter, &settings, travel);
                let take = match coarser {
                    Some(s) => format!(
                        "the plan proposes a {s:.2} mm step ({:.0} % of the cutter) — {} — and generates the path when you accept the row",
                        s / tool.tool.diameter * 100.0,
                        cost_words(&settled, tool)
                    ),
                    None => "the plan keeps the cutter's own stepover and generates the path when you accept the row".to_string(),
                };
                let spec = CamOperation {
                    tool: Some(tool.number),
                    cut: solidcraft_doc::cam::CamOverrides { stepover: coarser, ..Default::default() },
                    ..probe
                };
                let op_id = covered_by(job, &spec).unwrap_or_else(|| spec.id.clone());
                let op_state = state_of(job, &spec);
                push_op(ops, stock, job, Some(body), PlanOp {
                    alternatives: Vec::new(),
                    state: state_of(job, &spec),
                    spec: spec.clone(),
                    surface: level_surface,
                    tool_source: "plan",
                    tool_name: tool.name.clone(),
                    tool_diameter: tool.tool.diameter,
                    rpm: settings.rpm.unwrap_or(0.0),
                    feed: settings.feed,
                    plunge: settings.plunge,
                    stepdown: settings.stepdown,
                    stepover: settled.stepover,
                    est_seconds: settled.seconds,
                    passes: settled.levels,
                    holes: Vec::new(),
                    // **The ground the row will really be built over**, not the face's own area. A
                    // priced row has no path yet — `cam.plan.accept` builds it — so the area beside
                    // its clock has to be the region acceptance will plan, which is the level's
                    // cleared region (its hole mouths filled, the ground already open taken out),
                    // not the face's subtracted polygon. Reporting the polygon stopped agreeing the
                    // moment a mouth was filled: a twin-sided fixture's level showed 1884.95 mm² in
                    // the plan and was built over 1963.48 mm², one Ø10 mouth's 78.54 mm² apart
                    // (t_67e2f95c).
                    area: level_cleared.area().abs(),
                    advisory: Some(format!(
                        "{}; at T{}'s own {:.2} mm stepover this level is {}; {take}{level_note}",
                        budget_words(&work, inner),
                        tool.number,
                        work.stepover,
                        cost_words(&work, tool)
                    )),
                    estimated: true,
                    stage: "single",
                    leave: 0.0,
                    finishes: None,
                    coverage: None,
                winner: None,
                motion: Vec::new(),
                    target: level,
                });
                level_finish_row(s, job, body, face, part.as_ref(), &level_cleared, depth, area_mm2, &outer_loops, &group.members, stock, ops, warnings, skipped, site, tool, &planned, cmd);
                ledger.push(level_row(index, z, area_mm2, op_state, op_id));
            }
            (None, None) => {
                let why = if refusals.is_empty() {
                    "no flat cutter is mounted, so the level cannot be cleared".to_string()
                } else {
                    format!("nothing in the rack can clear it: {}", refusals.join("; "))
                };
                // **What the ground itself admits, when the racks' collisions are all the reason.**
                // A level whose every mill was refused because that mill's own row would cut the
                // part is a passage no mounted mill fits; the check reads the same ground off its
                // grid and cannot resolve a passage narrower than a mill by less than a cell, so the
                // measurement is written beside the refusal (t_67ec2a83).
                let (why, narrow) = match narrow_ground(job, &shown_ground) {
                    Some((w, said)) => (format!("{why}; {said}"), Some(w)),
                    None => (why, None),
                };
                skipped.push(PlanSkip {
                    depth_mm: Some(depth),
                    footprint: refused_box(&shown_ground).or_else(|| region_box(&face.region)),
                    feature: format!("face {index}, a level of the part {depth:.2} mm below the top of the blank ({area_mm2:.0} mm²)"),
                    why: why.clone(),
                    width_mm: narrow,
                    ..PlanSkip::level(index, area_mm2)
                });
                ledger.push(PlanLevel {
                    face: index,
                    z,
                    area_mm2,
                    state: "declined",
                    operation: None,
                    why: Some(why),
                });
            }
        }
        // The level's own holes: a pocket leaves them standing, and a hole in a level is a hole in
        // the part. **Planned after every level's pocket, not inside this loop**: a hole on the
        // 8.60 shelf is also under the 8.80 shelf's pocket, and planning it before that pocket
        // measured it from the blank's top — the Ø26.6 bore of E13g's face 26 was refused at
        // 25.50 mm when the plan itself takes that ground to −8.80 two rows later. Collect the
        // level here and put its holes through it in the second pass below.
        if dbg_levels {
            // One line per level, naming where its seconds went: the face read, the ground already
            // open under it, each `level_room` call, each measured row, the room read for the finish
            // pass, and the whole level. `room` and `measure` are the two sweeps that scale with the
            // rack; `read` scales with the part's face and the stock model beside it.
            eprintln!(
                "level-clock face {index} z {:.3}: read {read_ms:.0} ms (face+lines+cleared), room {room_ms:.0} ms in {room_calls} call(s), \
                 measure {measure_ms:.0} ms in {measures} row(s), total {:.0} ms, area {area_mm2:.2} mm2, rings {}",
                -depth,
                t_level.elapsed().as_secs_f64() * 1000.0,
                face.region.loops().len()
            );
        }
        cleared.push((index, z));
    }
    // Every coplanar floor keeps its own ledger entry and hole ordinals.
    for group in &groups {
        let anchor = &floors[group.anchor];
        for &i in &group.peers {
            let peer = &floors[i];
            if let Some(entry) = ledger.iter().find(|l| l.face == anchor.index).cloned() {
                ledger.push(PlanLevel { face: peer.index, z: peer.z, area_mm2: peer.region.area().abs(), ..entry });
            }
            if cleared.iter().any(|(id, _)| *id == anchor.index) {
                cleared.push((peer.index, peer.z));
            }
        }
    }
    // **Nothing detected leaves the planner unaccounted for.** Every branch above ends in a row
    // (`planned`/`present`), a ledger entry of its own (`covered`, `empty`) or a refusal — so this
    // pass is expected to find nothing. It is here so that a branch added later cannot reintroduce
    // the silence this card removed: a level the ledger does not name is written as a refusal, in
    // the same words, with its area and its height, and warned about, because a level nobody planned
    // and nobody named is exactly the hole the operator had to find with a caliper.
    for (index, z) in detected {
        if ledger.iter().any(|l| l.face == index) {
            continue;
        }
        let depth = -z;
        let area = face_areas.get(index).copied().unwrap_or(0.0);
        let why = format!(
            "the plan enumerated this level and produced neither a row nor a refusal for it — that is a hole in the plan rather \
             than a property of the part, so treat the {area:.2} mm² standing at z = {z:.2} mm ({depth:.2} mm below the top of the blank) \
             as material this program does not cut"
        );
        warnings.push(why.clone());
        ledger.push(PlanLevel {
            face: index,
            z,
            area_mm2: area,
            state: "declined",
            operation: None,
            why: Some(why.clone()),
        });
        skipped.push(PlanSkip {
            depth_mm: Some(depth),
            feature: format!("face {index}, a level of the part {depth:.2} mm below the top of the blank ({area:.2} mm²)"),
            why,
            ..PlanSkip::level(index, area)
        });
    }
    // **A level a deeper level clears outright is not cut twice.**
    //
    // On a stepped face the planner enumerates every up-facing shelf, shallowest first, and each
    // gets its own pocket. That is right for terraces that survive the cut; it is a waste for a
    // shelf whose whole ground stands inside a deeper shelf's clear — the deeper row takes that
    // material to below the shallow row's floor by construction, so the shallow row's entire
    // pass is air. The operator's main-lid job paid 79 minutes for forty-two of them at 15.50 mm
    // and then one clear at 17.00 mm over the same footprint.
    //
    // The check is geometric and runs **after** the deeper row was actually planned (a level that
    // no cutter can clear is not a reason to drop anything): the shallow level's cleared region,
    // less the ground the deeper row may cut, is empty to a map's tolerance, and the deeper floor is
    // at least a micron lower. It is reported as a skip with the engulfer named, never deleted
    // silently.
    //
    // **The ground the deeper row may cut, not the deeper face's outline.** `level_region`
    // deliberately refills the open voids inside a face (an island standing on it whose interior is
    // air from the sky down), so the deeper level's *polygon* routinely covers ground that stands
    // **above** the deeper floor — and no row at that floor cuts such ground: its ring is planned
    // inside `standing_above`, which takes it out first (`level_room`). Charging the swallow to the
    // outline therefore drops the shelf's own row in favour of a row that cannot reach it, and the
    // material stays standing where only a pass at the shelf's own height could take it: on the
    // E13g lid six shelves between the faced surface and the deepest level read as "its ground is
    // cleared by face 205's level at 12.95 mm", no row cut them, and `cam.verify` charged four
    // failing places of standing stock on the machined face (t_b19ea877). Measured on the faces'
    // outlines the swallow was complete — `own 12.14 mm², outside 0.000 mm²` — while the deeper row
    // it named was measured, on acceptance, on 3770.44 mm² of floor at that same height and never
    // touched the shelf. The engulfing level is therefore read on
    // the ground its own row can cut, which is the same reading `level_room` plans it from; a shelf
    // that stands above the deeper floor is then never swallowed, and gets the row it needs.
    {
        let mut regions: Vec<(u64, f64, Region)> = Vec::new();
        // An A/B switch for the reading above: with it set the comparison uses the deeper face's
        // outline alone, as it did before this card, so a program that changed can be attributed to
        // the sound comparison or ruled out of it without editing the tree.
        let outline_only = std::env::var_os("SC_CAM_ENGULF_OUTLINE").is_some();
        // **Only a deeper level that actually has a row can engulf anything.** A level the rack
        // declines (no cutter fits, or its whole ground stands above the floor) clears nothing,
        // and treating it as an engulfer dropped forty-two rows in favour of a row that was never
        // proposed.
        let mut seen_faces: Vec<u64> = Vec::new();
        for op in ops.iter() {
            let (index, depth) = match &op.target {
                Target::Level { face, depth, .. } => (*face, *depth),
                _ => continue,
            };
            if seen_faces.contains(&index) {
                continue;
            }
            seen_faces.push(index);
            if let Ok(face) = operation_face_with(body, usize::try_from(index).unwrap_or(usize::MAX), &job.frame, level_mesh.as_ref()) {
                let region = level_region(&face, surface, Some((body, job)));
                let cut = match part.as_ref().filter(|_| !outline_only) {
                    Some(p) => deeper_cut_region(job.stock.size, &region, p, -depth),
                    None => region.clone(),
                };
                if dbg_levels {
                    eprintln!(
                        "ENGULF-RECORD face {index} at {depth:.2}: outline {:.3} mm², cuttable {:.3} mm²",
                        region.area().abs(),
                        cut.area().abs()
                    );
                }
                regions.push((index, depth, cut));
            }
        }
        let mut engulfed: Vec<(usize, u64, f64, f64)> = Vec::new();
        for (at, op) in ops.iter().enumerate() {
            if !op.spec.member_faces.is_empty() {
                continue;
            }
            let (index, depth) = match &op.target {
                Target::Level { face, depth, .. } => (*face, *depth),
                _ => continue,
            };
            let Some((_, _, own)) = regions.iter().find(|(f, _, _)| *f == index) else { continue };
            let area = own.area().abs();
            if area <= 1e-6 {
                continue;
            }
            for (other, deeper, theirs) in &regions {
                if *other == index || *deeper < depth + 1e-6 {
                    continue;
                }
                let left = own.difference(theirs).map_or(area, |d| d.area().abs());
                if std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some() {
                    eprintln!("ENGULF face {index} at {depth:.2} vs {other} at {deeper:.2}: own {area:.2} mm2, outside {left:.3} mm2");
                }
                if left <= area * 0.002 + 0.01 {
                    engulfed.push((at, *other, *deeper, left));
                    break;
                }
            }
        }
        for (at, other, deeper, left) in engulfed.into_iter().rev() {
            let Some(op) = ops.get(at) else { continue };
            let (index, depth, area) = match &op.target {
                Target::Level { face, depth, area, .. } => (*face, *depth, *area),
                _ => continue,
            };
            let why = format!(
                "its ground at {depth:.2} mm below the top of the blank stands wholly inside the clear of face {other} at \
                 {deeper:.2} mm — less than {left:.2} mm² of it is outside that deeper row, which the planner already \
                 planned — so this level is cut by that row and a pass of its own would remove nothing"
            );
            warnings.push(format!("level `{}` is not cut separately: {why}", op.spec.id));
            skipped.push(PlanSkip {
                depth_mm: Some(depth),
                feature: format!("face {index}, a level of the part {depth:.2} mm below the top of the blank ({area:.0} mm²)"),
                why,
                ..PlanSkip::level(usize::try_from(index).unwrap_or(usize::MAX), area)
            });
            if let Some(entry) = ledger.iter_mut().find(|l| l.face == usize::try_from(index).unwrap_or(usize::MAX)) {
                entry.state = "covered";
                entry.operation = None;
                entry.why = Some(format!("its ground is cleared by face {other}'s level at {deeper:.2} mm"));
            }
            ops.remove(at);
        }
    }
    // Clear every level first, then put the holes through them: the order the part is cut in, and
    // the order the stock model has to be advanced in for a hole's depth to be its own.
    for (index, z) in cleared {
        let Ok(face) = operation_face_with(body, index, &job.frame, level_mesh.as_ref()) else {
            // The level was read once above (its row is in the plan), but the second read is a second
            // chance to fail, and a hole pass that never ran is material at that level's floor. Said
            // out loud rather than `continue`d past: the level is named, and its holes are the part
            // of it that is now unplanned.
            warnings.push(format!(
                "face {index}: its level was planned, but the face could not be read again to plan its holes, so the holes in it are not in this program"
            ));
            continue;
        };
        level_holes(s, job, surface, &face, z, ops, skipped, stock, carried_at_start, before, setup_body, site, cmd);
    }
}

/// Drill or bore the round holes in one level of the part, to their own floors.
///
/// One row per cutter, floor and size — not per hole: a pattern of same-size holes is one
/// operation in the program, exactly as the same pattern on the machined face is, and the row's
/// `holes` list is what the planner was asked to cut. A hole no bit matches is bored by the
/// widest mounted mill that fits inside it (`bore_candidates`), and the row says how that mill
/// gets in. A hole nothing can make is named, with the cutter that would.
fn level_holes(
    s: &Session,
    job: &CamJob,
    surface: Option<&PartSurface>,
    face: &FaceArea,
    face_z: f64,
    ops: &mut Vec<PlanOp>,
    skipped: &mut Vec<PlanSkip>,
    stock: &mut StockModel,
    carried_at_start: Option<&StockModel>,
    before: char,
    setup_body: Option<&solidcraft_doc::ModelBody>,
    site: u8,
    cmd: &'static str,
) {
    /// One hole of the level, and the operation that would cut it.
    struct Wanted {
        loop_ordinal: u64,
        hole: Hole,
        op: &'static str,
        slot: i64,
        depth: f64,
        through: bool,
        /// `true` when the cutter has room to helix down this hole; see [`Target::Bore`].
        helix: bool,
        /// What the row owes the operator about how the hole is made, when it is not a plain drill.
        advice: Option<String>,
        /// What the carried stock says about this hole — the material setup a left over it, and
        /// the cleanup allowance this row takes past it. Separate from `advice` because the two
        /// answer different questions (how the cutter gets in, and what is left to cut).
        note: Option<String>,
    }
    let mut wanted: Vec<Wanted> = Vec::new();
    for i in 0..face.loops.len() {
        if !face.loops.is_hole(i) || face.loops.depth(i) != 1 {
            continue;
        }
        let Some(points) = face.loops.loop_at(i) else { continue };
        let Some(hole) = circle_of(points) else { continue };
        if stepped_mouth(ops, points) {
            continue;
        }
        let centre = P2::new(hole.centre.x, hole.centre.y);
        // **A loop bigger than the level it opens in is not a mouth in that level.**
        //
        // A level's loop set is the face's, and on a level that is a sliver of a face the face's
        // own boundary comes back among its holes. On the operator's cover lid side B the level
        // clearing the crown's foot (846 mm² of ground at 0.684 mm) carried the Ø106.131 mm
        // boundary of the crown itself, 8853 mm² of ground standing 0.195 mm **above** that
        // floor. Bored, that row walked a helix round the part's own outer edge 1.078 mm below
        // the machined face, and `cam.verify` charged every turn of it: 105227 gouge cells, no
        // post (t_6c9d71a7, `plan-19-bore`).
        //
        // What makes a mouth is that the level's own metal surrounds it, so a loop that encloses
        // more ground than the level has cannot be one: the ground inside it is the level's
        // ceiling, and `standing_above` already took that out of the row's region. Compared on
        // the same reading the pocket is planned from — `face.region`, the level after its
        // holes are filled and its islands cut out — so the two cannot disagree about this level.
        let hole_area = Region::new(vec![points.to_vec()]).area().abs();
        if std::env::var_os("SC_CAM_PROBE").is_some() {
            let (cen, rad) = loop_circle(points);
            eprintln!(
                "LEVELHOLE face {} loop {} dia {:.3} at ({:.2},{:.2}) hole {:.2} mm2 level {:.2} mm2 material_above {}",
                face.index,
                i + 1,
                2.0 * rad,
                cen.x,
                cen.y,
                hole_area,
                face.region.area().abs(),
                surface.and_then(|sf| sf.material_in(points)).is_some(),
            );
        }
        if hole_area > face.region.area().abs() {
            continue;
        }
        let probes = ring_probes(points, centre);
        // A loop the level's own pocket clears is not a hole it leaves standing. A recess in a
        // level is bounded by a loop exactly like a hole is, with material under it; the pocket
        // that clears the level runs over the recess too, so there is nothing left for a bore to
        // take. `face.region` is the very region that pocket is planned from, so it is what
        // answers "does this survive the level's pocket?".
        if probes.iter().any(|p| face.region.contains(*p)) {
            continue;
        }
        // The same physical hole can appear on the machined face and again on a level under it. One
        // operation cuts it once: a hole this plan already drills or bores is not a feature this
        // level has to name, and naming it would say a hole is both cut and uncut.
        if ops.iter().any(|o| match &o.target {
            Target::Drill { holes, .. } | Target::Bore { holes, .. } => holes.iter().any(|h| h.centre.dist(centre) <= 1e-6),
            _ => false,
        }) {
            continue;
        }
        let Some(floor) = surface.and_then(|sf| level_floor(sf, job.stock_envelope()[2], face_z, &hole, points)) else {
            continue;
        };
        // **A hole setup A already opened is not cut again**, and a level is the easiest place to
        // miss it: the hole shows up as a circle in a shelf, which reads like a feature to make
        // rather than the mouth of a bore the other side took through. The carried stock knows how
        // much material stands over this mouth — nothing means A took it through, and a drill down
        // an open hole is air followed by a re-entry that rubs the wall A finished. It is reported,
        // naming the setup that took it, not silently dropped and not planned "just in case".
        //
        // This is the same rule the machined face's holes are held to (see the round-hole loop in
        // `attempt`); without it the E13g lid's eight Ø3.4 openings — which open on a shelf of the
        // turned-over body — were planned again on B, and the row then failed for an unrelated
        // reason (the shelf's face points down in B's frame), which read to the operator as a
        // fixture problem instead of "side A already drilled these".
        if stock.carried() {
            let left = stock.most_material_under(std::iter::once((centre, hole.diameter / 2.0)));
            if left <= crate::cmd::cam_stock::GONE_MM {
                let at_start = carried_at_start.map_or(0.0, |s| s.most_material_under(std::iter::once((centre, hole.diameter / 2.0))));
                let feature = format!(
                    "the {} opening at ({:.2}, {:.2}) in face {}",
                    dia_text(hole.diameter),
                    hole.centre.x + job.frame.centre.x,
                    hole.centre.y + job.frame.centre.y,
                    face.index
                );
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: feature.clone(),
                    why: emptied_words(job, setup_body, ops, before, at_start, left, centre, &feature, ""), ..PlanSkip::plain() });
                continue;
            }
        } else if !floor.through {
            let hole_reg = Region::new(vec![points.to_vec()]);
            let cleared_to = -stock.highest_surface_in(&hole_reg);
            if cleared_to >= floor.depth - crate::cmd::cam_stock::GONE_MM {
                // Earlier level pockets in this setup already cleared this blind opening down to
                // its floor — boring it again would be 100% air cutting.
                continue;
            }
        }
        let mut carried_note: Option<String> = None;
        let depth = through_depth(job.stock_envelope()[2], floor.depth, floor.through);
        // **A hole A only started is cut to the material that stands, plus the cleanup overlap.**
        // A bore that stopped inside the block leaves a skin from the other side; the row for this
        // setup must cut that skin, not the open air above it. Its depth is the material the flip
        // leaves plus [`CLEANUP_MM`], and it says both numbers.
        //
        // This is also the depth that opens an opening the other side took *through*: the material the
        // flip leaves over its mouth is a pillar standing on the level the opening opens on, and
        // `left + CLEANUP_MM` takes that pillar and meets the opening A cut. **But never shallower
        // than the opening's own floor**: the check reads a hole against the level its mouth opens on,
        // which for the E13g Ø3.4 openings is 25.50 mm down while only 16.30 mm of blank stands over
        // them — a row cut to the pillar alone reads as 9.00 mm short and leaves the opening closed
        // under standing stock in the simulation, which is the defect this card was filed over. The
        // plunge below the mouth runs in the hole A already cut; that is the price of a height field
        // being unable to say that a column is void under the tool's tip.
        let depth = if stock.carried() {
            let left = stock.most_material_under(std::iter::once((centre, hole.diameter / 2.0)));
            // **`left` is a thickness under the mouth's own surface, not a depth below the blank.**
            // The mouth of this hole opens on the level, which the rows ahead have already taken
            // the blank down to: adding the thickness to the blank's top instead commands a depth
            // in the air above the level and cuts nothing. Reading the surface first is what makes
            // the two numbers commensurate (t_b4be9a31).
            let surface = stock.surface_at(centre.x, centre.y);
            let bottom = carried_bottom(surface, left)
                .max(stock.deepest_surviving_depth_under(std::iter::once((centre, hole.diameter / 2.0))));
            let reach = (bottom + CLEANUP_MM).max(floor.depth).min(depth);
            if depth > reach + 1e-6 {
                carried_note = Some(format!(
                    "the material over this opening is {left:.2} mm — what setup {before} left when it cut it from the other side, standing from the surface at z = {:.2} mm — and the opening runs {:.2} mm down, so this row reaches {reach:.2} mm: through that material and out at the level the opening's mouth opens on, {:.2} mm past what the flip left",
                    surface,
                    floor.depth,
                    reach - bottom
                ));
                reach
            } else {
                carried_note = Some(format!(
                    "the material over this opening is {left:.2} mm, what setup {before} left standing on the other side from the surface at z = {:.2} mm, and this cut reaches {depth:.2} mm into it",
                    surface
                ));
                depth
            }
        } else {
            depth
        };
        // A bit that matches the hole is the cheap answer; a mill that fits inside it is the
        // other, tried through the planner itself — a snug mill bores only where the material
        // allows the entry it can make, and its refusal is what keeps the hole off the list.
        let (op, slot, helix, advice) = match job.tools.iter().find(|t| t.tool.kind == cam_core::ToolType::Drill && bit_matches(t.tool.diameter, hole.diameter)) {
            Some(bit) => ("drill", bit.number, false, None),
            None => {
                let mut bored: Option<(&JobTool, Measured)> = None;
                let mut tried: Vec<String> = Vec::new();
                for mill in bore_candidates(job, hole.diameter) {
                    let probe = CamOperation {
                        id: format!("plan-{}-bore", ops.len() + wanted.len() + 1),
                        face: Some(face.index as u64),
                        tool: Some(mill.number),
                        depth: Some(depth),
                        hole_diameter: Some((hole.diameter * 1000.0).round() / 1000.0),
                        // The setup, so the face resolves on the body this setup machines.
                        setup: site,
                        ..planned_op("bore")
                    };
                    match measure_on(s, job, &probe, Some(stock), site, cmd) {
                        Ok(m) => {
                            bored = Some((mill, m));
                            break;
                        }
                        Err(e) => tried.push(format!("T{} ({}): {e}", mill.number, dia_text(mill.tool.diameter))),
                    }
                }
                match bored {
                    Some((mill, _)) => (
                        "bore",
                        mill.number,
                        can_bore(hole.diameter, mill.tool.diameter),
                        Some(bore_advice(hole.diameter, mill)),
                    ),
                    None => {
                        skipped.push(PlanSkip {
                depth_mm: None,
                            feature: format!("the {} hole in face {} at {:.2} mm deep", dia_text(hole.diameter), face.index, depth),
                            why: match level_order_note(stock, centre, face_z, depth) {
                                Some(note) => format!("{} — {note}", bore_refusal(job, &hole, floor.depth, stock.surface_at(hole.centre.x, hole.centre.y), &tried)),
                                None => bore_refusal(job, &hole, floor.depth, stock.surface_at(hole.centre.x, hole.centre.y), &tried),
                            }, ..PlanSkip::plain() });
                        continue;
                    }
                }
            }
        };
        wanted.push(Wanted { loop_ordinal: i as u64 + 1, hole, op, slot, depth, through: floor.through, helix, advice, note: carried_note });
    }

    // One operation per cutter, floor and size. Holes that share all three are the same operation:
    // a pattern, not a queue.
    let mut groups: Vec<((i64, i64, i64, &'static str), Vec<Wanted>)> = Vec::new();
    for w in wanted {
        let key = (w.slot, (w.depth * 1000.0).round() as i64, (w.hole.diameter * 1000.0).round() as i64, w.op);
        match groups.iter_mut().find(|(k, _)| *k == key) {
            Some((_, group)) => group.push(w),
            None => groups.push((key, vec![w])),
        }
    }
    for (key, group) in groups {
        let first = &group[0];
        let spec = CamOperation {
            id: format!("plan-{}-{}", ops.len() + 1, first.op),
            op: first.op.to_string(),
            face: Some(face.index as u64),
            tool: Some(key.0),
            depth: Some(first.depth),
            // The opposite index can leave different depths within a single
            // diameter group. Name only the bores assigned to this row.
            hole_diameter: (!job.is_rotary()).then(|| (first.hole.diameter * 1000.0).round() / 1000.0),
            holes: if job.is_rotary() {
                group.iter().map(|w| solidcraft_doc::cam::CamHolePoint {
                    at: [w.hole.centre.x, w.hole.centre.y],
                    diameter: w.hole.diameter,
                }).collect()
            } else { Vec::new() },
            // The row joins *this* setup's program: a level of a carried setup is a face of the
            // turned-over body, and a row written as side A's would be posted on the wrong side.
            setup: site,
            ..CamOperation::default()
        };
        // A hole the job already cuts is spoken for: accepting a plan must not make the next plan
        // ask for a second operation on the same hole.
        if state_of(job, &spec) != "proposed" {
            continue;
        }
        let m = match measure_on(s, job, &spec, Some(stock), site, cmd) {
            Ok(m) if m.holes.len() == group.len() => m,
            // The same bit, the same size, a different floor: one operation cuts one depth, so
            // these would be cut twice or not at all. Named rather than silently doubled.
            Ok(m) => {
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: format!("the {} holes in face {}", dia_text(first.hole.diameter), face.index),
                    why: format!(
                        "T{} would take {} holes rather than the {} these are: same-size holes on this level end at different floors, and a `{}` cuts one floor — they need two operations, which this plan cannot express",
                        key.0,
                        m.holes.len(),
                        group.len(),
                        first.op
                    ), ..PlanSkip::plain() });
                continue;
            }
            Err(e) => {
                skipped.push(PlanSkip {
                depth_mm: None,
                    feature: format!("the {} holes in face {}", dia_text(first.hole.diameter), face.index),
                    why: format!("the {} operation could not be planned: {e}", first.op), ..PlanSkip::plain() });
                continue;
            }
        };
        let loops: Vec<u64> = group.iter().map(|w| w.loop_ordinal).collect();
        let holes: Vec<Hole> = group.iter().map(|w| w.hole.clone()).collect();
        let through = group.iter().any(|w| w.through);
        // The surface these holes open on: the level's own floor, because the pocket ahead of
        // this row cleared it. Quoted on the row, so its depth is checkable against the program.
        let surface = stock.highest_surface_under(holes.iter().map(|h| h.centre));
        let target = if first.op == "drill" {
            Target::Drill { loops, holes, depth: first.depth, through }
        } else {
            Target::Bore { loops, holes, depth: first.depth, through, helix: first.helix }
        };
        let tool = job.tool_for(spec.tool);
        push_op(ops, stock, job, setup_body, PlanOp {
            alternatives: Vec::new(),
            state: state_of(job, &spec),
            spec,
            surface,
            tool_source: "plan",
            tool_name: tool.map_or_else(String::new, |t| t.name.clone()),
            tool_diameter: tool.map_or(first.hole.diameter, |t| t.tool.diameter),
            rpm: tool.map_or(0.0, |t| t.settings.rpm.unwrap_or(0.0)),
            feed: tool.map_or(0.0, |t| t.settings.feed),
            plunge: tool.map_or(0.0, |t| t.settings.plunge),
            stepdown: tool.map_or(0.0, |t| t.settings.stepdown),
            stepover: m.settings.stepover,
            est_seconds: m.seconds,
            passes: m.levels,
            holes: m.holes,
            area: m.area,
            advisory: match (first.advice.clone(), first.note.clone()) {
                (Some(how), Some(note)) => Some(format!("{note}; {how}")),
                (Some(how), None) => Some(how),
                (None, note) => note,
            },
            estimated: false,
            stage: "single",
            leave: 0.0,
            finishes: None,
            coverage: m.coverage.clone(),
                            winner: m.winner.clone(),
                            motion: m.motion.clone(),
            target,
        });
    }
}

/// **The ground a row at `floor_z` planned over `region` can actually take off.**
///
/// The swallow in `blank_levels` drops a level whose ground lies inside a deeper level's region,
/// because "the deeper row takes that material by construction". That sentence is only true over
/// ground the deeper row may cut: its rings are planned inside `standing_above` (`level_room`), so a
/// cell whose part surface **stands above** that floor is a step of the part and is taken out of the
/// row's region before a single move is made. Reading the swallow off the faces' outlines instead —
/// and `level_region` deliberately refills the open voids inside a face, so a deeper level's polygon
/// routinely covers the island standing on it — drops the island's own row in favour of a row that
/// cannot reach it. On the E13g lid that was six shelves between the faced surface and the deepest
/// level — read on the outlines every one of them lay wholly inside that level's region, `outside`
/// rounding to zero — whose material then stood millimetres proud on the machined face of side A
/// (t_b19ea877), while the deeper row they were charged to was measured on a couple of thousand mm²
/// of floor at its own height and reported no gouge at all: proof it never touched a shelf.
///
/// So the engulfer is measured here on the same reading its row is planned from. When the map cannot
/// be read at all the face's own outline is kept, which is the conservative direction — it can only
/// swallow *more*, and a swallowed level is the case this guards.
///
/// The A/B switch `SC_CAM_ENGULF_OUTLINE` keeps the old outline reading available, so a program that
/// moved can be attributed to this comparison or ruled out of it without editing the tree.
pub(crate) fn deeper_cut_region(job_stock: [f64; 3], region: &Region, part: &cam_verify::Target, floor_z: f64) -> Region {
    match standing_above(job_stock, region, part, floor_z) {
        Some(stand) => region.difference(&stand.bare).unwrap_or_else(|_| region.clone()),
        None => region.clone(),
    }
}

/// **The ground inside `region` the stock has already taken down to `floor_mm` or below.**
///
/// A row is planned on the blade the rows ahead leave, but its *region* is still the face's own
/// outline — and where an earlier row of the same setup (the facing pass, a hand-added operation,
/// a neighbour's clear) has already taken that ground to the row's floor, every pass over it is
/// travel through air. The reading is the planner's own stock model, the same one `push_op`
/// advances and the waste audit walks, so "already open" here is exactly "an earlier operation
/// took it off"; the cell mask is the resolution that model keeps its depths at, which is the
/// finest answer this build has for it.
///
/// `None` is "nothing to report": the region stands above the floor somewhere, or cannot be read.
pub(crate) fn stock_open_below(_job_stock: [f64; 3], region: &Region, stock: &StockModel, floor_mm: f64) -> Option<Region> {
    stock_open_at(region, stock, floor_mm, crate::cmd::cam_waste::AIR_TOL_MM)
}

/// A wall-only finish omits the floor entirely. The waste audit's air
/// tolerance would discard a real finishing allowance on that floor.
pub(crate) fn stock_open_for_finish(region: &Region, stock: &StockModel, floor_mm: f64) -> Option<Region> {
    stock_open_at(region, stock, floor_mm, crate::cmd::cam_stock::GONE_MM)
}

fn stock_open_at(region: &Region, stock: &StockModel, floor_mm: f64, tolerance: f64) -> Option<Region> {
    if !floor_mm.is_finite() || floor_mm <= 0.0 {
        return None;
    }
    let b = region.bounds()?;
    // R17-P0-03: Query `stock.field()` directly so cell indices `(i, j)` and physical coordinates
    // ALWAYS match `stock` identically, even on non-integral stock dimensions (e.g. 10.24 x 200)!
    let field = stock.field();
    let [cw, ch] = field.cell_size();
    let (nx, ny) = (field.nx, field.ny);
    let (w, h) = (field.width, field.height);
    if nx == 0 || ny == 0 || cw <= 0.0 || ch <= 0.0 {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i0 = (((b.min.x + w / 2.0) / cw).floor() as isize).max(0) as usize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let mut i1 = (((b.max.x + w / 2.0) / cw).ceil() as isize + 1).clamp(0, nx as isize) as usize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j0 = (((b.min.y + h / 2.0) / ch).floor() as isize).max(0) as usize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let mut j1 = (((b.max.y + h / 2.0) / ch).ceil() as isize + 1).clamp(0, ny as isize) as usize;
    if i1 <= i0 {
        i1 = (i0 + 1).min(nx);
    }
    if j1 <= j0 {
        j1 = (j0 + 1).min(ny);
    }
    let floor = floor_mm - tolerance;
    let inside = crate::cmd::cam::region_cell_mask(region, field, i0, i1, j0, j1);
    let mut mask = vec![false; nx * ny];
    let mut any = false;
    let mut any_inside = false;
    let mut all_open = true;
    for j in j0..j1 {
        let y0 = -h / 2.0 + (j as f64) * ch;
        let y1 = y0 + ch;
        for i in i0..i1 {
            let x0 = -w / 2.0 + (i as f64) * cw;
            let x1 = x0 + cw;
            let cell = j * nx + i;
            if !inside[cell] {
                // R18-P0-05: Boundary-only cells whose box intersects `region` (e.g. a 0.20 mm
                // uncut perimeter ring outside cleared `[-2, 2]^2`) MUST veto `all_open`!
                if crate::cmd::cam_stock::region_overlaps_box_interior(region, x0, y0, x1, y1)
                    && stock.conservative_depth_at_cell(cell) < floor
                {
                    all_open = false;
                }
                continue;
            }
            any_inside = true;
            if stock.conservative_depth_at_cell(cell) >= floor {
                mask[cell] = true;
                any = true;
            } else {
                all_open = false;
            }
        }
    }
    if !any {
        return None;
    }
    // Every cell inside `region` already stands at or below `floor`: return `region` itself
    // instead of a cell-centre-shrunk outline that leaves a bogus half-cell border sliver.
    if any_inside && all_open {
        return Some(region.clone());
    }
    let loops = crate::cmd::cam_rest::outline(&mask, field);
    if loops.is_empty() {
        return None;
    }
    Some(Region::new(loops))
}

/// Is every point of `inner` inside `outer`? A level the machined face already covers is not a
/// level the blank leaves standing.
fn enclosed(inner: &Region, outer: &Region) -> bool {
    inner.loops().iter().all(|l| !l.is_empty() && l.iter().all(|p| outer.contains(*p)))
}

/// The floor under a round hole in a level of the part, as a depth from the top of the stock.
///
/// A level's floor is read in the stock's own frame, where the top of the stock is zero — so the
/// ray starts at the blank's top and not just above the level. Starting just above the level
/// begins the ray **inside** the part wherever a boss stands on it, and `material_below` then sees
/// only the down-facing triangles under it and reports an empty column: that reading bored the
/// E13g lid's Ø35 boss off, 1 831 gouge moves at -17 mm under a surface at -0.50.
///
/// `hole` and `points` are the loop: its mouth is the circle they describe, and *everything* the
/// part has standing in that mouth is read. A loop whose centre happens to sit over the part's own
/// through-opening would otherwise be read as a hole straight through — that is a boss's wall, or
/// a recess's floor ring, not a hole. Material at or above the level anywhere in the mouth means
/// the loop bounds a wall, and `None` says so. Where it is a void, the shallowest surface under it
/// is the floor, and `stock` (a through hole) only when there is no material under any of it.
///
/// The wall test is [`PartSurface::stands_above`], not a ring of sample points: the E13g lid's
/// Ø42.26 loop at −6.50 is a recess round the Ø35 boss, and a ring at 0.85 of its radius lands in
/// the 0.46 mm gap *outside* the boss while its centre lands in the Ø26.6 opening — both read a
/// void, and the loop was bored, 550 gouge moves through the boss's own top. An up-facing surface
/// above the level is what a wall is, however thin it is and wherever inside the loop it stands.
fn level_floor(surface: &PartSurface, stock: f64, face_z: f64, hole: &Hole, points: &[P2]) -> Option<Floor> {
    let centre = P2::new(hole.centre.x, hole.centre.y);
    let radius = points.iter().map(|p| p.dist(centre)).fold(0.0_f64, f64::max);
    if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
        for f in [0.0, 0.5, 0.9, 1.02, 1.1, 1.5] {
            let at = P2::new(centre.x + f * radius, centre.y);
            eprintln!("level_floor {:.2} r={f:.2} at ({:.2},{:.2}) span={:?}", hole.diameter, at.x, at.y, surface.material_below(at, 1e-6));
        }
    }
    if surface.stands_above(face_z, centre, radius) {
        return None;
    }
    let above = 1e-6;
    // The floor under the mouth: the highest surface any of the probes meets below the level is
    // the floor the cut stops at, wherever in the loop it stands.
    let mut tops: Vec<f64> = Vec::new();
    for at in ring_probes(points, centre) {
        match surface.material_below(at, above) {
            Some((top, _bottom)) if top > face_z - 1e-3 => return None,
            // A surface below the level is a floor candidate; the shallowest one is the loop's own
            // floor, wherever in the loop it stands.
            Some((top, _bottom)) => tops.push(top),
            None => {}
        }
    }
    match tops.iter().copied().max_by(f64::total_cmp) {
        Some(top) => Some(Floor { depth: -top, through: false }),
        // Nothing under the mouth: the hole opens into a void — an internal cavity under the
        // shelf, or clean through the blank. The material it passes is the wall's own thickness,
        // read just outside the rim ([`wall_underside`]); the blank's underside is the answer only
        // when the mouth has no wall at all.
        //
        // This is not a detail on E13g: the Ø26.6 bore's column is empty all the way down, and
        // reading that as "26 mm through the blank" made it a 25.50 mm cut from the faced top
        // instead of the 16.30 mm of wall it really goes through under the −8.80 shelf.
        None => Some(match wall_underside(surface, face_z, centre, radius) {
            Some(bottom) => Floor { depth: -bottom, through: true },
            None => Floor { depth: stock, through: true },
        }),
    }
}

/// The points a loop's mouth is read at: its centre and a polar grid inside it.
///
/// One ring at 0.85 of the radius reads only the rim. A mouth can hold a recess round a lip, an
/// island, a counterbore step — features that sit *between* the centre and the rim, where neither
/// the centre nor an outer ring lands. These points feed both readings a level's loop gets: the
/// floor under the mouth (`level_floor`'s `material_below`) and "does the level's own pocket cover
/// part of this mouth" (`face.region.contains` in `level_holes`), and both are only as good as the
/// points they are asked about.
fn ring_probes(points: &[P2], centre: P2) -> Vec<P2> {
    let radius = points.iter().map(|p| p.dist(centre)).fold(0.0_f64, f64::max);
    let mut out = vec![centre];
    if radius > 0.0 {
        // A third, a half, two thirds and just inside the wall: the last stays inside the loop's
        // own polygon, whose points are the circle's inscribed corners.
        for frac in [0.33, 0.5, 0.67, 0.85] {
            for i in 0..8 {
                #[allow(clippy::cast_precision_loss)]
                let a = std::f64::consts::TAU * (i as f64) / 8.0;
                out.push(centre + P2::polar(radius * frac, a));
            }
        }
    }
    out
}



// ---------------------------------------------------------------------------
// The rack the plan proposes, not just the rack it finds
// ---------------------------------------------------------------------------

/// Whether the operator declared this library cutter as one the machine may be loaded with.
///
/// The rack ([`CamSetup::tools`](solidcraft_doc::cam::CamSetup::tools)) is what the ATC really
/// carries; `setup.loadable` is his drawer. Anything else the library holds is a cutter that is
/// **physically absent from the machine**, and a plan that proposed mounting it would ask the
/// operator to accept an `M6` to an empty pocket — which is what a phantom Makera Ø1.6 drill in
/// slot 4 did on the board bracket (t_5bcc74fd). Matched by library id, the same key
/// `cam.plan.accept` mounts by.
fn may_load(job: &CamJob, library_id: &str) -> bool {
    job.setup.loadable.iter().any(|id| id.eq_ignore_ascii_case(library_id))
}

/// The cutters a plan should load, and what the operator is owed when the library cannot supply
/// one.
///
/// Every want is priced against the mounted rack first: a drill bit for a hole no mounted bit
/// matches, the widest mill the opening will take when nothing mounted clears it, or a mill at
/// least a sixth wider when the mounted one cuts the pocket slowly. A candidate is only accepted
/// when the *planner itself* can plan the operation on it — `measure` is the authority on whether
/// a cutter fits — and when it is materially better: at least 30 s and a fifth of the mounted
/// cutter's time (a tool change has to be worth making, and on the Ø26.6 opening a Ø6 saves about
/// a fifth of the Ø3.175's 3m41 — five times that on a 26 mm-deep lid). The tools are then keyed by library id, so one cutter that answers three
/// features is one pocket, sorted by how much they cover, and cut off at the machine's free
/// slots with a sentence naming what did not fit rather than a silent truncation.
///
/// A candidate the library holds but the operator's `loadable` list does not name is not a
/// candidate at all: it cannot be mounted, so proposing it would post an `M6` to an empty pocket.
fn choose_loads(job: &CamJob, wants: &[Want], cmd: &'static str) -> (Vec<Loading>, Vec<String>) {
    let mut notes: Vec<String> = Vec::new();
    let Ok(lib) = library() else {
        notes.push(
            "the tool library could not be read, so nothing is proposed for the features the mounted rack cannot cut".to_string(),
        );
        return (Vec::new(), notes);
    };
    let free: Vec<i64> = (1..=i64::from(job.machine.atc.slots)).filter(|n| !job.tools.iter().any(|t| t.number == *n)).collect();
    if free.is_empty() {
        notes.push(format!(
            "the rack's {} pockets are all full and {} feature(s) want a cutter none of them holds: nothing can be added \
             without taking a mounted tool out, and a pin is never evicted — swap a pocket with `cam.tools.set` if one of \
             them is spare",
            job.machine.atc.slots,
            wants.len()
        ));
        return (Vec::new(), notes);
    }
    // The pocket a candidate is *priced* in. Which free pocket it lands in is decided after the
    // ranking; the number does not change what the planner measures, and the final cutter is
    // resolved again on its real slot below.
    let probe = free.first().copied().unwrap_or(1);
    let mut loads: Vec<Loading> = Vec::new();
    for want in wants {
        let candidates: Vec<&LibraryTool> = match want.kind {
            "drill" => {
                let mut v: Vec<&LibraryTool> = lib
                    .tools
                    .iter()
                    .filter(|t| t.kind == ToolKind::Drill && t.usable())
                    .filter(|t| t.diameter.is_some_and(|d| (d - want.hole).abs() <= DRILL_MATCH_MM))
                    .collect();
                v.sort_by(|a, b| {
                    let (da, db) = (a.diameter.unwrap_or(0.0), b.diameter.unwrap_or(0.0));
                    (da - want.hole).abs().total_cmp(&(db - want.hole).abs()).then(da.total_cmp(&db)).then(a.id.cmp(&b.id))
                });
                v
            }
            _ => {
                let mut v: Vec<&LibraryTool> = lib
                    .tools
                    .iter()
                    .filter(|t| t.kind == ToolKind::Flat && t.usable())
                    .filter(|t| {
                        let d = t.diameter.unwrap_or(0.0);
                        // A mill wider than the opening cannot enter it at all; a mill no wider
                        // than what is mounted buys nothing. A **speed** want — a feature the
                        // mounted rack already cuts — also has a ceiling: a cutter far wider than
                        // the feature is a different operation, not a faster one. Offering twice
                        // the mounted diameter is the "wider mill" the operator is being asked to
                        // look for; the widest in the catalogue leaves a Ø26.6 opening no room to
                        // orbit and its failed measurement is what made a panel poll for 30 s.
                        let ceiling = match want.baseline_diameter {
                            Some(b) => (b * 2.0).min(want.radius * 1.9),
                            None => want.radius * 1.9,
                        };
                        d > 0.0
                            && d <= ceiling
                            && want.baseline_diameter.map_or(true, |b| d >= b * 1.15)
                    })
                    .collect();
                v.sort_by(|a, b| {
                    b.diameter
                        .unwrap_or(0.0)
                        .total_cmp(&a.diameter.unwrap_or(0.0))
                        .then(b.flute_length.unwrap_or(0.0).total_cmp(&a.flute_length.unwrap_or(0.0)))
                        .then(a.id.cmp(&b.id))
                });
                v
            }
        };
        // One candidate per diameter. The catalogue carries six Ø6 variants that differ in
        // coating and flute length, not in what a Ø6 does to this feature: measuring all six is
        // six times the panel's wait for the same answer, and it is how a plan that proposes
        // nothing spent 25 s doing it. The longest flute is first within a size, so a deep
        // feature does not fail on the shallow variant before reaching the long one.
        //
        // **A cutter the operator did not declare cannot be mounted** (t_5bcc74fd).
        //
        // The library is a catalogue of cutters that *exist*, not of cutters this machine *has* —
        // Makera sells every one of them, and the operator's ATC holds four specific bits. A
        // proposal outside that rack asked him to accept an `M6` to a pocket holding nothing: on
        // the board bracket a Ø1.6 Makera drill "saved 8s" in slot 4 of a rack that has never held
        // it. The permit is the job's `loadable` list; everything else is out of the comparison
        // here, and the note below names what would have served had he declared it.
        let undeclared: Vec<String> = candidates.iter().filter(|t| !may_load(job, &t.id)).map(|t| t.id.clone()).collect();
        let candidates: Vec<&LibraryTool> = candidates.into_iter().filter(|t| may_load(job, &t.id)).collect();
        let mut seen: Vec<i64> = Vec::new();
        let candidates: Vec<&LibraryTool> = candidates
            .into_iter()
            .filter(|t| {
                let size = (t.diameter.unwrap_or(0.0) * 1000.0).round() as i64;
                if seen.contains(&size) {
                    false
                } else {
                    seen.push(size);
                    true
                }
            })
            .collect();
        if candidates.is_empty() {
            // The library holds a cutter that would serve, but the operator never declared it —
            // so the machine cannot be loaded with it, and the plan says which one it was rather
            // than proposing an `M6` to a pocket with nothing in it.
            if !undeclared.is_empty() {
                // Named, not dumped: a pocket want can exclude a dozen catalogue variants, and the
                // operator needs the fact that it was his list, not a catalogue census.
                let shown = undeclared.len().min(6);
                let more = undeclared.len().saturating_sub(shown);
                notes.push(format!(
                    "{}: the library holds a cutter that would serve it — {}{} — but this job's `loadable` list does not \
                     name it, and a plan only mounts a cutter the operator declared, because the rack is what the machine \
                     really carries. Add it there (`cam.job.create {{loadable: [...]}}`) or put it in the rack with \
                     `cam.tools.set`, and plan again; the mounted rack's plan stands either way",
                    want.feature,
                    undeclared[..shown].join(", "),
                    if more > 0 { format!(" (and {more} more)") } else { String::new() }
                ));
                continue;
            }
            notes.push(match want.kind {
                "drill" => format!(
                    "{}: no drill bit in the library is within {DRILL_MATCH_MM} mm of it — this is a library gap, not a rack \
                     the operator can fill. Bore it (`cam.toolpath.add {{op: \"bore\"}}`), or add a bit of that size to the \
                     library",
                    want.feature
                ),
                _ => format!(
                    "{}: no end mill in the library fits it and leaves the rack's cut behind — this is a library gap, not a \
                     rack the operator can fill. Cut it with a smaller mill by hand (`cam.toolpath.add {{op: \"pocket\"}}`) \
                     or add a cutter of that size to the library",
                    want.feature
                ),
            });
            continue;
        }
        let mut picked: Option<(solidcraft_doc::cam::CamTool, JobTool, f64)> = None;
        // Why the cutters that were tried did not become a proposal, in the planner's own words:
        // "it cannot plan the operation on it" without the reason is a sentence an operator cannot
        // act on, and it hid a bug once already.
        let mut refused: Vec<String> = Vec::new();
        for cand in candidates.iter().take(6) {
            let id = cand.id.clone();
            let Ok(mut tool) = library_cutter(probe, &id, &job.material, &job.setup.cut, cmd) else {
                refused.push(format!("{id}: the cutter could not be resolved for this material"));
                continue;
            };
            let mut spec = want.spec.clone();
            spec.tool = Some(probe);
            // A wider mill is bought for a wider step. At the mounted cutter's 2 mm step a Ø6 takes
            // almost exactly as long as the Ø3.175 it would replace — so the proposal is priced at
            // the step the row's own advice already quotes (60 % of the diameter, never finer than
            // the library preset), and that step is what accepting mounts. Without this the plan
            // would promise a saving it could not deliver.
            widen_step(&mut tool);
            let Ok(job_tool) = resolve_cutter(job.tools.len(), &job.machine, &job.setup, &tool, cmd) else {
                refused.push(format!("{id}: the machine's own resolver refused the cutter"));
                continue;
            };
            let mut trial = job.clone();
            trial.tools.push(job_tool.clone());
            let m = match measure(&trial, &spec, None, None, cmd) {
                Ok(m) => m,
                Err(e) => {
                    refused.push(format!("{id}: {e}"));
                    continue;
                }
            };
            let enough = match (want.kind, want.baseline) {
                // An exact bit for a round hole is the operation the part asks for: it is proposed
                // even when the mounted rack can bore the same hole, because a bore's wall is cut
                // by the cutter that made it (0.003–0.5 mm under size) and a drill leaves the hole
                // round at the drawing's size. The time it costs is still measured and stated.
                ("drill", _) => true,
                // A wider mill, on the other hand, has to win on the clock: it is a second way to
                // cut a feature the rack already cuts.
                (_, None) => true,
                (_, Some(b)) => m.seconds + 30.0 <= b && m.seconds <= b * 0.8,
            };
            if enough {
                picked = Some((tool, job_tool, m.seconds));
                break;
            }
            refused.push(format!(
                "{id}: {:.0}s against {:.0}s is not enough of a saving",
                m.seconds,
                want.baseline.unwrap_or(0.0)
            ));
        }
        let Some((tool, job_tool, seconds)) = picked else {
            notes.push(format!(
                "{}: a cutter of the right size is in the library, but the planner will not propose it — {}. It is named \
                 rather than proposed, because a cutter that cannot cut is not a saving",
                want.feature,
                if refused.is_empty() { "none of them could be resolved".to_string() } else { refused.join("; ") }
            ));
            continue;
        };
        let part = Part {
            feature: want.feature.clone(),
            loop_ordinal: want.loop_ordinal,
            baseline: want.baseline,
            baseline_diameter: want.baseline_diameter,
            seconds,
            through_centre: want.through_centre,
        };
        match loads.iter_mut().find(|l| l.library_id == tool.library) {
            Some(l) => l.parts.push(part),
            None => loads.push(Loading {
                slot: probe,
                library_id: tool.library.clone(),
                name: tool.name.clone(),
                diameter: tool.diameter,
                kind: tool.kind.clone(),
                cuts: Vec::new(),
                why: String::new(),
                saves_seconds: 0.0,
                words: String::new(),
                parts: vec![part],
                tool,
                job_tool,
            }),
        }
    }
    // The pockets are the scarce thing: rank by what a cutter covers — the features it takes out
    // of `skipped` first, then how much time it saves — and keep the ones that cover most.
    loads.sort_by(|a, b| priority(b).total_cmp(&priority(a)).then(a.library_id.cmp(&b.library_id)));
    if loads.len() > free.len() {
        let dropped: Vec<String> = loads[free.len()..].iter().map(|l| format!("{} ({})", l.name, l.library_id)).collect();
        notes.push(format!(
            "this part wants {} cutters and the rack has {} free pocket(s): the plan proposes the {} that cover the most, and \
             these are left out — {} — swap a mounted tool with `cam.tools.set`, or plan a second job for them",
            loads.len(),
            free.len(),
            free.len(),
            dropped.join(", ")
        ));
        loads.truncate(free.len());
    }
    // Slot order, and each cutter resolved again on the pocket it actually lands in, so the tool
    // `cam.plan.accept` mounts is the tool this row names.
    let mut kept: Vec<Loading> = Vec::new();
    for (at, mut l) in loads.into_iter().enumerate() {
        let Some(slot) = free.get(at).copied() else { continue };
        match library_cutter(slot, &l.library_id, &job.material, &job.setup.cut, cmd)
            .and_then(|mut tool| {
                widen_step(&mut tool);
                resolve_cutter(job.tools.len(), &job.machine, &job.setup, &tool, cmd).map(|jt| (tool, jt))
            })
        {
            Ok((tool, job_tool)) => {
                l.slot = slot;
                l.tool = tool;
                l.job_tool = job_tool;
                kept.push(l);
            }
            Err(e) => notes.push(format!("{} could not be resolved on T{slot}, so it is not proposed: {e}", l.library_id)),
        }
    }
    (kept, notes)
}

/// The mounted rack's rows, kept wherever a cutter already on the bench does the job.
///
/// The second pass is planned on the *widened* rack, so left alone it re-tools everything that a
/// wider mill touches — the facing pass would move onto the cutter that was proposed for a pocket,
/// and the operator would be told to load a tool to do work T1 was already going to do. Only the
/// features the plan actually wants a cutter for may change tool; every other row is the first
/// pass's, unchanged, so `needs_loading` names the smallest rack that cuts the part and the rest of
/// the program is the one the bench already holds.
fn keep_mounted(first: &Attempt, mut second: Attempt, wants: &[Want]) -> Attempt {
    // R13-P0-01: Perform strict 1-to-1 stage-, depth-, allowance-, and finish-role-aware
    // correspondence, preserving `second`'s unique IDs and parent/after links so a finishing pass
    // can NEVER be overwritten by its own roughing pass (nor create duplicate IDs)!
    let want_ids: std::collections::HashSet<String> = second
        .ops
        .iter()
        .filter(|op| wants.iter().any(|w| matches_want(&op.target, w.loop_ordinal, w.through_centre)))
        .map(|op| op.spec.id.clone())
        .collect();
    let mut used = vec![false; first.ops.len()];
    for op in second.ops.iter_mut() {
        if want_ids.contains(&op.spec.id) {
            continue;
        }
        // If this row is the finishing pass of a rougher that WAS improved by `wants`, keep the
        // second pass's finishing row (so it stays coordinated with the new rougher cutter!).
        if let Some(ref parent) = op.finishes
            && want_ids.contains(parent)
        {
            continue;
        }
        let op_k = op_key(&op.spec);
        let op_leave = op.spec.cut.stock_to_leave.unwrap_or(0.0);
        let match_idx = first.ops.iter().enumerate().position(|(idx, cand)| {
            !used[idx]
                && op_key(&cand.spec) == op_k
                && specs_geometry_equal(&cand.spec, &op.spec)
                && cand.stage == op.stage
                && cand.finishes.is_some() == op.finishes.is_some()
                && (cand.spec.cut.stock_to_leave.unwrap_or(0.0) - op_leave).abs() <= 1e-4
                && cand.spec.depth.zip(op.spec.depth).is_none_or(|(a, b)| (a - b).abs() <= 0.05)
        });
        if let Some(idx) = match_idx {
            used[idx] = true;
            let orig_id = op.spec.id.clone();
            let orig_finishes = op.finishes.clone();
            let orig_after = op.spec.after.clone();
            let orig_setup = op.spec.setup;
            *op = first.ops[idx].clone();
            op.spec.id = orig_id;
            op.finishes = orig_finishes;
            op.spec.after = orig_after;
            op.spec.setup = orig_setup;
        }
    }
    second
}

/// How much a loading proposal is worth when the pockets are scarce: features it takes out of
/// `skipped` first, then the time it saves. A cutter that turns an uncuttable feature into a cut
/// one is worth more than any number of minutes.
fn priority(l: &Loading) -> f64 {
    let uncut = l.parts.iter().filter(|p| p.baseline.is_none()).count();
    let saved: f64 = l.parts.iter().filter_map(|p| p.baseline.map(|b| (b - p.seconds).max(0.0))).sum();
    uncut as f64 * 1.0e9 + saved + l.parts.len() as f64
}

/// Fill what the second pass actually did with the cutters proposed: which operations run on
/// each, and the time it saves. A cutter no operation ends up running is dropped — the plan
/// proposes tools that cut, not tools that seemed a good idea.
fn settle(loads: Vec<Loading>, second: &Attempt, _warnings: &mut Vec<String>) -> Vec<Loading> {
    let mut out: Vec<Loading> = Vec::new();
    for mut l in loads {
        let mut used: Vec<Part> = Vec::new();
        let mut cuts: Vec<String> = Vec::new();
        for part in &l.parts {
            let Some(op) = second
                .ops
                .iter()
                .find(|o| o.spec.tool == Some(l.slot) && matches_want(&o.target, part.loop_ordinal, part.through_centre))
            else {
                continue;
            };
            let mut used_part = part.clone();
            used_part.seconds = op.est_seconds;
            if !cuts.contains(&op.spec.id) {
                cuts.push(op.spec.id.clone());
            }
            used.push(used_part);
        }
        if cuts.is_empty() || used.is_empty() {
            continue;
        }
        cuts.sort();
        let saved: f64 = used.iter().filter_map(|p| p.baseline.map(|b| (b - p.seconds).max(0.0))).sum();
        let uncut = used.iter().any(|p| p.baseline.is_none());
        let took: f64 = used.iter().map(|p| p.seconds).sum();
        let before: f64 = used.iter().filter_map(|p| p.baseline).sum();
        let names: Vec<String> = used.iter().map(|p| p.feature.clone()).collect();
        let mounted = used.iter().find_map(|p| p.baseline_diameter);
        l.cuts = cuts;
        l.saves_seconds = if saved > 0.0 { saved } else { 0.0 };
        l.words = format!(
            "T{}  Ø{:.1} {}  {}  — {} — {}",
            l.slot,
            l.diameter,
            l.kind,
            l.library_id,
            names.join(", "),
            if saved > 0.5 {
                format!("saves ~{} vs {}", cam_core::estimate::format_clock(saved), mounted.map_or_else(|| "the mounted rack".to_string(), dia_word))
            } else if uncut {
                rack_cannot(mounted)
            } else {
                "clears it sooner".to_string()
            }
        );
        l.why = if saved > 0.5 {
            format!(
                "{} runs in {} on it, against {} on the mounted {}: loading it saves {}",
                names.join(", "),
                cam_core::estimate::format_clock(took),
                cam_core::estimate::format_clock(before),
                mounted.map_or_else(|| "rack".to_string(), dia_word),
                cam_core::estimate::format_clock(saved)
            )
        } else if uncut {
            format!(
                "{} cannot be cut by the mounted rack at all; Ø{:.1} clears it in {}",
                names.join(", "),
                l.diameter,
                cam_core::estimate::format_clock(took)
            )
        } else {
            format!("{} runs in {} on it", names.join(", "), cam_core::estimate::format_clock(took))
        };
        l.parts = used;
        out.push(l);
    }
    out
}

fn rack_cannot(mounted: Option<f64>) -> String {
    match mounted {
        Some(d) => format!("the rack's widest ({}) cannot take it", dia_word(d)),
        None => "the rack cannot cut it at all".to_string(),
    }
}

/// Whether a proposed operation cuts a feature on this face loop.
fn has_loop(target: &Target, ordinal: u64) -> bool {
    match target {
        Target::Pocket { loops, .. } | Target::Drill { loops, .. } | Target::Bore { loops, .. } | Target::Finish { loops, .. } => loops.contains(&ordinal),
        Target::Engrave { loops, .. } => loops.contains(&ordinal),
        Target::Outline { loop_ordinal, .. } => *loop_ordinal == ordinal,
        Target::Face { .. } | Target::Level { .. } | Target::Through { .. } | Target::Deburr { .. } | Target::Surface => false,
    }
}

/// Whether a proposed operation matches a `Want` / `Part`, by face loop ordinal or (for
/// `Target::Through`) by opening centre.
fn matches_want(target: &Target, loop_ordinal: u64, through_centre: Option<P2>) -> bool {
    if loop_ordinal != 0 && has_loop(target, loop_ordinal) {
        return true;
    }
    if let (Target::Through { centre, .. }, Some(want_c)) = (target, through_centre) {
        return centre.dist(want_c) <= 0.5;
    }
    false
}

/// The step a wider mill is proposed at: 60 % of its diameter, never finer than the library's own
/// preset.
///
/// A cutter is loaded to take a **wider step** — that is what a wider cutter buys. At the replaced
/// cutter's 2 mm step a Ø6 clears the same Ø26.6 opening in very nearly the same time it takes the
/// Ø3.175, so a proposal priced that way would promise minutes it could not deliver. Every row
/// that says "saves … vs Ø3.175" is priced at this step, and accepting mounts the tool with it.
fn widen_step(tool: &mut solidcraft_doc::cam::CamTool) {
    if tool.kind != "flat" {
        return;
    }
    let mut cut = tool.cut.clone().unwrap_or_default();
    cut.stepover = cut.stepover.max(0.6 * tool.diameter);
    tool.cut = Some(cut);
}

/// Whether the built-in library holds a bit the drill card's own rule would drill this hole with.
///
/// The library is the **only** thing consulted here: `choose_loads` proposes the bit, and a hole
/// no bit anywhere matches must be reported as a gap in the library rather than sent back to the
/// operator as a rack he could guess his way out of.
fn library_has_bit(hole: f64) -> bool {
    crate::tool_library::library().ok().is_some_and(|lib| {
        lib.tools
            .iter()
            .any(|t| t.kind == ToolKind::Drill && t.usable() && t.diameter.is_some_and(|d| bit_matches(d, hole)))
    })
}

/// A diameter as an operator writes it: `Ø6`, `Ø3.175`, `Ø0.8`.
fn dia_word(d: f64) -> String {
    let text = format!("{d:.3}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    format!("Ø{text}")
}

/// What a loop is, in the operator's words: a round opening is named by its diameter, anything
/// else by its area.
fn feature_words(area: f64, radius: f64, ordinal: u64) -> String {
    let circle = std::f64::consts::PI * radius * radius;
    if radius > 0.0 && (area - circle).abs() <= circle * 0.06 {
        format!("the {} opening", dia_word(radius * 2.0))
    } else if area > 0.0 {
        format!("the {area:.0} mm² pocket on loop {ordinal}")
    } else {
        format!("loop {ordinal}")
    }
}

/// The proposal as a caller sees it.
impl Plan {
    /// One line an operator can act on: what the plan covered, and what it did not.
    ///
    /// Two paragraphs under `skipped` is not an answer to "did the planner do everything?" — the
    /// count and the missing feature's name are. Every operation is one feature here: a facing
    /// pass, a drill that takes a pattern of holes, a pocket on one loop, an outline.
    pub fn summary(&self) -> String {
        // A finishing pass is the second half of the pocket it finishes, not a feature of its own, so
        // it does not inflate the count: "1 pocket, roughed with an allowance and finished" is one
        // feature cut in two passes, which is exactly what the sequence is.
        let planned = self.ops.iter().filter(|o| o.stage != "finish").count();
        let total = planned + self.skipped.len();
        if total == 0 {
            return "nothing on this face needs cutting".to_string();
        }
        let (mut face, mut drill, mut bore, mut pocket, mut finish, mut outline, mut level, mut through, mut engrave, mut deburr) =
            (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
        let mut surfaces = 0;
        for op in &self.ops {
            match op.target {
                Target::Surface => surfaces += 1,
                Target::Face { .. } => face += 1,
                Target::Drill { .. } => drill += 1,
                Target::Bore { .. } => bore += 1,
                Target::Pocket { .. } => pocket += 1,
                // A finishing pass is the second half of a pocket's feature, not another one.
                Target::Finish { .. } => finish += 1,
                Target::Outline { .. } => outline += 1,
                Target::Level { .. } => level += 1,
                Target::Through { .. } => through += 1,
                Target::Engrave { .. } => engrave += 1,
                Target::Deburr { .. } => deburr += 1,
            }
        }
        let mut parts: Vec<String> = Vec::new();
        if surfaces > 0 {
            parts.push(format!("{surfaces} surface rest pass(es)"));
        }
        if face > 0 {
            parts.push("the facing pass".to_string());
        }
        if drill > 0 {
            parts.push(format!("{drill} drill{}", if drill == 1 { "" } else { "s" }));
        }
        if bore > 0 {
            parts.push(format!("{bore} bore{}", if bore == 1 { "" } else { "s" }));
        }
        if pocket > 0 {
            let s = if pocket == 1 { "" } else { "s" };
            if finish > 0 {
                let passes = if finish == 1 { "one finishing pass".to_string() } else { format!("{finish} finishing passes") };
                parts.push(format!("{pocket} pocket{s}, each roughed with a real allowance and finished by a second cutter ({passes})"));
            } else {
                parts.push(format!("{pocket} pocket{s}"));
            }
        }
        if outline > 0 {
            parts.push("the outline, with its skin and tabs".to_string());
        }
        if engrave > 0 {
            parts.push(format!(
                "{engrave} engraved groove{} the face's own modelled loops state",
                if engrave == 1 { "" } else { "s" }
            ));
        }
        if level > 0 {
            parts.push(format!(
                "{level} level{} of the part the machined face does not reach, cleared down to {}",
                if level == 1 { "" } else { "s" },
                if level == 1 { "its own height" } else { "their own heights" }
            ));
        }
        if through > 0 {
            parts.push(format!(
                "{through} hole{} right through the part, cut from this side to the part's own underside{}",
                if through == 1 { "" } else { "s" },
                if through == 1 { "" } else { "s" }
            ));
        }
        if deburr > 0 {
            parts.push(format!(
                "{deburr} automatic edge-break / deburr pass{}",
                if deburr == 1 { "" } else { "es" }
            ));
        }
        let priced = self.ops.iter().filter(|o| o.estimated).count();
        let priced = if priced > 0 { format!(" ({priced} priced from geometry, path made on accept)") } else { String::new() };
        let mut line = if self.skipped.is_empty() {
            format!("{planned} of {total} features planned — {}{priced}.", parts.join(", "))
        } else {
            let missing: Vec<&str> = self.skipped.iter().take(3).map(|s| s.feature.as_str()).collect();
            let more = if self.skipped.len() > 3 { " and more" } else { "" };
            format!(
                "{planned} of {total} features planned — {}{priced}; not planned: {}{more}. Every feature the rack cannot reach is named under `skipped` with the cutter that would reach it.",
                parts.join(", "),
                missing.join("; ")
            )
        };
        // **The rows that leave material inside their own claim, named in the one line.** Every row
        // was measured against the region it was given (`ops[].coverage`); a row whose own path
        // cannot keep the tolerance it promised has to be visible from the sentence an operator reads
        // first, or the reading is a number nobody opens.
        let leaking: Vec<&str> = self
            .ops
            .iter()
            .filter(|o| o.coverage.as_ref().is_some_and(|a| !a.keeps_its_claim()))
            .map(|o| o.spec.id.as_str())
            .collect();
        if !leaking.is_empty() {
            let ids: Vec<&str> = leaking.iter().take(4).copied().collect();
            let more = if leaking.len() > 4 { format!(" and {} more", leaking.len() - 4) } else { String::new() };
            line.push_str(&format!(
                " {n} row{s} leave material standing inside the region they claim, above the {tol:.2} mm every row promises: {ids}{more} — each one's own reading, with the height and the place, is `ops[].coverage`.",
                n = leaking.len(),
                s = if leaking.len() == 1 { "" } else { "s" },
                tol = crate::cmd::cam_coverage::RESIDUAL_TOL_MM,
                ids = ids.join(", ")
            ));
        }
        if self.waste.waste_mm > 1e-6 {
            line.push_str(&format!(
                " The program cuts {waste:.2} m and {clock} over material an earlier operation had already removed ({pct:.1} % of its cutting): {void:.2} m of it is through nothing at all ({void_pct:.1} % of the cutting, which is the figure a waste target is measured on), the rest is flank shaving an allowance standing on a wall.",
                waste = self.waste.waste_mm / 1000.0,
                clock = self.waste.waste_clock,
                pct = self.waste.waste_pct,
                void = self.waste.void_mm / 1000.0,
                void_pct = self.waste.void_pct
            ));
        }
        line
    }

    /// The proposal as a caller sees it.
    pub fn view(&self) -> CamPlanResult {
        let mut used: std::collections::BTreeMap<i64, Vec<String>> = std::collections::BTreeMap::new();
        let ops: Vec<CamPlanOpView> = self
            .ops
            .iter()
            .map(|op| {
                let slot = op.spec.tool.unwrap_or_default();
                used.entry(slot).or_default().push(op.spec.id.clone());
                CamPlanOpView {
                    setup: op.spec.setup,
                    id: op.spec.id.clone(),
                    kind: op.spec.op.clone(),
                    reason: op.reason(self),
                    tool: slot,
                    tool_name: op.tool_name.clone(),
                    tool_library: self
                        .rack
                        .iter()
                        .find(|t| t.slot == slot)
                        .and_then(|t| t.library.clone())
                        .or_else(|| self.loading.iter().find(|l| l.slot == slot).map(|l| l.library_id.clone())),
                    // Whether this row runs on a pocket the job holds, or on a cutter the plan
                    // proposes loading: the second is not in the machine until it is accepted.
                    tool_from: if self.loading.iter().any(|l| l.slot == slot) { "load" } else { "rack" }.to_string(),
                    tool_source: op.tool_source.to_string(),
                    stage: op.stage.to_string(),
                    stock_to_leave: op.leave,
                    finishes: op.finishes.clone(),
                    // A face pass has no `depth` in its spec — it takes `skim` off the top of the
                    // blank — so the row reports that skim. Printing the spec's missing depth as
                    // 0.0 told an operator the facing pass cut nothing while its own sentence said
                    // half a millimetre.
                    depth: op.spec.depth.unwrap_or(match op.target {
                        Target::Face { skim, .. } => skim,
                        // An engrave or deburr states its width, not a depth: the row reports the
                        // depth its own cutter reaches.
                        Target::Engrave { depth, .. } | Target::Deburr { depth, .. } => depth,
                        _ => 0.0,
                    }),
                    stepdown: op.stepdown,
                    stepover: op.stepover,
                    rpm: op.rpm,
                    feed: op.feed,
                    plunge: op.plunge,
                    passes: op.passes,
                    est_seconds: op.est_seconds,
                    clock: cam_core::estimate::format_clock(op.est_seconds),
                    estimated: op.estimated,
                    advisory: {
                        // **What the row's own path leaves, in the row's own sentence.** The coverage
                        // reading is measured from the path this operation posts, so its words belong
                        // beside the row they are about — a height in millimetres and the cutter that
                        // cannot get into the corner, not a bare area.
                        let said = op.coverage.as_ref().map(|a| a.words(&op.spec.id, op.tool_diameter)).filter(|w| !w.is_empty());
                        let mut advisory = op.advisory.clone();
                        if let Some([rpm, feed, plunge]) = op.spec.thermal_cut {
                            let note = format!("Confined pocket: one spindle setting of {rpm:.0} rpm, feed F{feed:.1}, plunge F{plunge:.1}. Check evacuation and low-speed torque before cutting.");
                            advisory = Some(match advisory {
                                Some(text) => format!("{text} {note}"),
                                None => note,
                            });
                        }
                        match (advisory, said) {
                            (Some(a), Some(w)) => Some(format!("{a}; {w}")),
                            (Some(a), None) => Some(a),
                            (None, Some(w)) => Some(w),
                            (None, None) => None,
                        }
                    },
                    loops: op.spec.region.as_ref().map(|r| r.loops.clone()).unwrap_or_default(),
                    // The face the row is about, when it is not the job's own: a level below the
                    // machined face is a pocket on *that* face, and the number is what
                    // `cam.toolpath.add` needs to plan the same one.
                    face: op.spec.face,
                    // **The boundary itself, in the words `cam.toolpath.add` takes back.** A row
                    // whose region is not one of the face's loops — a through opening's mouth is
                    // the one that bites — cannot be built from `loops` alone: the copy would have
                    // no region to clip to. Absent for a whole-face row, which names none.
                    region: op.spec.region.as_ref().and_then(|r| {
                        let kind = if r.silhouette {
                            "silhouette"
                        } else if r.sketch.is_some() {
                            "sketch"
                        } else if !r.polygon.is_empty() {
                            "polygon"
                        } else if !r.loops.is_empty() {
                            "loops"
                        } else {
                            // A region that names no geometry at all (which the planner only writes
                            // for a sketch's own loops) has nothing a caller could hand back.
                            return r.column.then(|| CamPlanRegionView { kind: "polygon".to_string(), loops: Vec::new(), points: Vec::new(), column: true });
                        };
                        Some(CamPlanRegionView {
                            kind: kind.to_string(),
                            // A sketch's loops are the drawing's, not the face's: naming them as
                            // ordinals would be a region that changed when the text was edited.
                            loops: if r.sketch.is_some() { Vec::new() } else { r.loops.clone() },
                            points: r.polygon.clone(),
                            column: r.column,
                        })
                    }),
                    area: op.area,
                    holes: op.holes.clone(),
                    hole_diameter: op.spec.hole_diameter,
                    state: op.state.to_string(),
                    coverage: op.coverage.as_ref().map(|a| crate::schema::cam_plan::CamPlanCoverageView {
                        claimed_mm2: a.claimed_mm2,
                        covered_mm2: a.covered_mm2,
                        worst_mm: a.worst_mm(),
                        limitation_mm: a.limitation_mm,
                        tolerance_mm: a.tolerance_mm,
                        cell_mm: a.cell_mm,
                        fine_cell_mm: a.fine_cell_mm,
                        fine_places_found: a.fine_places_found as u64,
                        fine_keeps_claim: a.fine_keeps_claim,
                        subcell_places: a.subcell_places as u64,
                        subcell_mm2: a.subcell_mm2,
                        subcell_past_edge_mm: a.subcell_past_edge_mm,
                        keeps_claim: a.keeps_its_claim(),
                        places_found: a.places_found as u64,
                        places: a
                            .places
                            .iter()
                            .map(|p| crate::schema::cam_plan::CamPlanCoveragePlaceView {
                                cause: p.cause.as_str().to_string(),
                                at: p.at,
                                mm2: p.mm2,
                                stand_mm: p.stand_mm,
                                nearest_mm: p.nearest_mm,
                                width_mm: p.width_mm,
                                fix: p.fix.clone(),
                            })
                            .collect(),
                        tangency_mm2: a.tangency_mm2,
                        words: a.words(&op.spec.id, op.tool_diameter),
                    }),
                    alternatives: op
                        .alternatives
                        .iter()
                        .map(|a| CamPlanAltView {
                            tool: a.tool,
                            tool_name: a.name.clone(),
                            fits: a.fits,
                            why: a.why.clone(),
                            est_seconds: a.est_seconds,
                            clock: a.est_seconds.map(cam_core::estimate::format_clock),
                            passes: a.passes,
                        })
                        .collect(),
                }
            })
            .collect();
        let est_seconds: f64 = self.ops.iter().filter(|o| o.state == "proposed").map(|o| o.est_seconds).sum();
        CamPlanResult {
            access: self.access.clone(),
            body: self.body.clone(),
            setup: self.setup as u64,
            face: self.face as u64,
            face_z: self.face_z,
            face_area: self.face_area,
            material: self.material.clone(),
            machine: self.machine.clone(),
            stock_size: self.stock_size,
            stock_from: self.stock_from.clone(),
            created_job: self.created_job,
            summary: self.summary(),
            residual_tolerance_mm: crate::cmd::cam_coverage::RESIDUAL_TOL_MM,
            ops,
            skipped: self
                .skipped
                .iter()
                .map(|s| CamPlanSkipView {
                    feature: s.feature.clone(),
                    why: s.why.clone(),
                    setup: self.setup as u64,
                    depth_mm: s.depth_mm,
                    kind: s.kind.to_string(),
                    face: s.face,
                    area_mm2: s.area_mm2,
                    opens_to_mm: s.opens_to_mm,
                    footprint: s.footprint.map(Into::into),
                    width_mm: s.width_mm,
                })
                .collect(),
            levels: self
                .levels
                .iter()
                .map(|l| crate::schema::cam_plan::CamPlanLevelView {
                    face: l.face as u64,
                    z: l.z,
                    depth_mm: -l.z,
                    area_mm2: l.area_mm2,
                    state: l.state.to_string(),
                    operation: l.operation.clone(),
                    why: l.why.clone(),
                })
                .collect(),
            warnings: self.warnings.clone(),
            est_seconds,
            clock: cam_core::estimate::format_clock(est_seconds),
            rack: self
                .rack
                .iter()
                .map(|t| CamPlanToolView {
                    slot: t.slot,
                    name: t.name.clone(),
                    shape: t.shape.clone(),
                    diameter: t.diameter,
                    cuts: t.cuts,
                    used_by: used.get(&t.slot).cloned().unwrap_or_default(),
                })
                .collect(),
            needs_loading: self.loading.iter().map(Loading::view).collect(),
            auto_load: self.auto_load,
            order: self.order.clone(),
            hold: self.hold.clone(),
            waste: self.waste.clone(),
        }
    }
}

impl PlanOp {
    /// The clause a row owes about the surface it starts from, when that surface is below the
    /// blank's top: the operator has to be able to check the depth against the program in front of
    /// him. `depth` is the commanded depth below the stock top, mm; the clause says how much of it
    /// is material. Empty for a row that starts at the top, so the sentence reads exactly as it
    /// always has.
    fn surface_clause(&self, depth: f64) -> String {
        if self.surface < -TOP_EPS {
            format!(
                " (which is {:.2} mm below the surface at z = {:.2} mm the rows ahead leave)",
                (depth + self.surface).max(0.0),
                self.surface
            )
        } else {
            String::new()
        }
    }

    /// **The loops a row's holes are drawn by, in words** — and *none* when the row states its
    /// holes itself. A countersink's neck is a cylinder face in the design, never a loop of the
    /// machined face, so its row carries its holes and no ordinals: the sentence says the bore the
    /// face draws no loop of rather than reading out an empty list.
    fn loop_words(loops: &[u64]) -> String {
        if loops.is_empty() {
            "a bore the face draws no loop of".to_string()
        } else if loops.len() == 1 {
            format!("loop {}", loops.first().copied().unwrap_or(0))
        } else {
            format!("loops {}", loops.iter().map(u64::to_string).collect::<Vec<_>>().join(", "))
        }
    }

    /// Why this operation is here, in a sentence an operator can argue with.
    ///
    /// A sentence, so it ends in a full stop and starts in lower case after the `why:` the sheet
    /// prints in front of it: `why: the blank's top stands above …`.
    fn reason(&self, plan: &Plan) -> String {
        // Shared across both through-cut reason sites (`Target::Pocket { through: true }` and
        // `Target::Through`) so prose and the `region.column` flag cannot drift apart (t_0d2e4206).
        const NO_FLOOR_PHRASE: &str = "no floor of its own";
        let tool = format!("T{} ({} {})", self.spec.tool.unwrap_or_default(), dia_text(self.tool_diameter), self.tool_name);
        let sentence = match &self.target {
            Target::Face { skim, area, .. } => format!(
                "the blank's top stands above `{}`'s face {}, so a facing pass takes {:.2} mm off it with {tool} — {:.0} mm² of material over the part, before anything is cut into it",
                plan.body, plan.face, skim, area
            ),
            Target::Drill { loops, holes, depth, through } => {
                let (fx, fy) = (plan.frame_centre[0], plan.frame_centre[1]);
                let where_ = holes
                    .iter()
                    .take(4)
                    .map(|h| format!("({:.2}, {:.2})", h.centre.x + fx, h.centre.y + fy))
                    .collect::<Vec<_>>()
                    .join(", ");
                let more = if holes.len() > 4 { format!(" and {} more", holes.len() - 4) } else { String::new() };
                let which = Self::loop_words(loops);
                let word = if holes.len() == 1 { "hole" } else { "holes" };
                format!(
                    "{} round {word} at {where_}{more} — {which} — {} within {} mm of {tool}'s {}, with the part's own {} {:.2} mm below the top of the blank{}{}",
                    holes.len(),
                    if holes.len() == 1 { "is" } else { "are" },
                    DRILL_MATCH_MM,
                    dia_text(self.tool_diameter),
                    if *through { "opening cut" } else { "floor" },
                    depth,
                    self.surface_clause(*depth),
                    if *through { ", so it is cut through and broken out" } else { "" }
                )
            }
            Target::Pocket { loops, area, depth, through } => format!(
                "loop {} is a closed {} of {:.0} mm², {} {:.2} mm below the top of the blank{}, so it is {} with {tool}",
                loops.first().copied().unwrap_or(0),
                if *through { "opening" } else { "pocket" },
                area,
                if *through { format!("with {NO_FLOOR_PHRASE}, cut through to") } else { "and the part puts its floor".to_string() },
                depth,
                self.surface_clause(*depth),
                if self.leave > 1e-9 {
                    format!("roughed — leaving {:.2} mm standing on the wall for the finishing pass after it —", self.leave)
                } else {
                    "cleared to the wall in one pass".to_string()
                }
            ),
            Target::Surface => format!("{tool} cuts remaining stock with a {} pass", self.spec.op),
            Target::Engrave { loops, .. } if loops.is_empty() => self.advisory.clone().unwrap_or_default(),
            Target::Engrave { loops, area, width, depth } => format!(
                "loop {} is a modelled groove — {:.3} mm across at the surface, {:.1} mm² of it — so no mill in the rack \
                 can stand in it, and a cone follows the loop's own line instead: {tool} cuts a {:.3} mm groove {:.3} mm \
                 deep, the depth following the width at the bit's own point — the part number the face carries, \
                 cut where the model draws it{}",
                loops.first().copied().unwrap_or(0),
                width,
                area,
                width,
                depth,
                self.surface_clause(*depth)
            ),
            Target::Deburr { edges, width, depth, levels, dihedral_min, dihedral_max, .. } => format!(
                "auto-deburr breaks {} sharp cut edge{} ({}) across {} elevation level{} (dihedral {:.0}°..{:.0}°) with a {:.3} mm bevel ({:.3} mm deep) using {tool}",
                edges.len(),
                if edges.len() == 1 { "" } else { "s" },
                edges.join(", "),
                levels,
                if *levels == 1 { "" } else { "s" },
                dihedral_min,
                dihedral_max,
                width,
                depth,
            ),
            Target::Bore { loops, holes, depth, through, helix } => {
                let (fx, fy) = (plan.frame_centre[0], plan.frame_centre[1]);
                let where_ = holes
                    .iter()
                    .take(4)
                    .map(|h| format!("({:.2}, {:.2})", h.centre.x + fx, h.centre.y + fy))
                    .collect::<Vec<_>>()
                    .join(", ");
                let more = if holes.len() > 4 { format!(" and {} more", holes.len() - 4) } else { String::new() };
                let which = Self::loop_words(loops);
                // How the cutter gets in is part of what the row claims — but only when the row's
                // own operation has not stated its own preference, and never as a guess: the
                // entry the planner really took travels with the operation (`EntryRecord`) and is
                // printed on the row's note. Here the sentence only says what the *geometry*
                // offers, so a plan can never claim a mode its path does not take.
                let asked = self.spec.entry.trim().to_ascii_lowercase();
                let entry = if !matches!(asked.as_str(), "" | "auto") {
                    format!("so it is bored with {tool}, entering as this operation asks (`entry: {asked}`)")
                } else if *helix {
                    format!("so it is bored out with {tool}, entering on a helix")
                } else {
                    format!(
                        "and {tool} leaves {:.2} mm of wall each side, too little for a helix, so it is bored by ramping or plunging and one {:.3} mm step-out ring takes the wall to size",
                        (holes.first().map_or(0.0, |h| h.diameter) - self.tool_diameter).max(0.0) / 2.0,
                        (holes.first().map_or(0.0, |h| h.diameter) - self.tool_diameter).max(0.0) / 2.0
                    )
                };
                format!(
                    "{} round {} at {where_}{more} — {which} — has no bit its own size, {entry} at {:.2} mm deep{}{}",
                    holes.len(),
                    if holes.len() == 1 { "opening" } else { "openings" },
                    depth,
                    self.surface_clause(*depth),
                    if *through { ", cut through and broken out" } else { "" }
                )
            }
            Target::Finish { .. } if self.spec.op == "contour" => self.advisory.clone().unwrap_or_default(),
            Target::Finish { loops, area, depth, leave, .. } => format!(
                "loop {} is what the roughing pass before this one left standing, so this is the finishing pass: a light one at {:.2} mm deep over {:.0} mm² that takes its {:.2} mm allowance off the wall and lands the floor the rough stepped over on the model, with {tool} — the last pass is light and the one before it is not",
                loops.first().copied().unwrap_or(0),
                depth,
                area,
                leave
            ),
            Target::Through { centre, diameter, area, floor, mouth, .. } => {
                let (fx, fy) = (plan.frame_centre[0], plan.frame_centre[1]);
                let depth = self.spec.depth.unwrap_or(*floor);
                format!(
                    "the {} opening at ({:.2}, {:.2}) is a hole right through the part — {}, no material anywhere in it, from the mouth read on the part's own face at z = {mouth:.2} mm down to its underside at z = -{floor:.2} mm — so its {area:.0} mm² column of stock is cleared from this side too, {depth:.2} mm deep (which is {:.2} mm past that underside, so the whole column goes and the seat under the part is left alone){}, with {tool}",
                    dia_text(*diameter),
                    centre.x + fx,
                    centre.y + fy,
                    NO_FLOOR_PHRASE,
                    depth - floor,
                    self.surface_clause(depth)
                )
            }
            Target::Outline { loop_ordinal, area, depth, skin, tabs, step, truth, .. } => {
                // The hold in the operator's own numbers: `4 × 6 mm tabs 1.5 mm high`, or the plain
                // fact that this release cut declares none and the part is freed by construction.
                let tabs = match tabs {
                    Some(t) => format!("{} × {:.0} mm tabs {:.1} mm high", t.count, t.width, t.height),
                    None => "no holding tabs".to_string(),
                };
                let tabs = tabs.as_str();
                // What this row is cutting. A face loop is the model's own curve and is named by
                // its ordinal; the part's silhouette is the material's own shadow, and the row has
                // to say so, because a number would send the operator to a loop the plan is
                // deliberately not following.
                let what = if *loop_ordinal == 0 {
                    format!(
                        "the release cut follows the part's own silhouette ({area:.0} mm² of material, traced round every cell the part stands in) — the machined face's own loop lies inside it, and a cut round that loop would pass through the part"
                    )
                } else {
                    format!("loop {loop_ordinal} is the part's own outline ({area:.0} mm² of part)")
                };
                match step {
                    Some(st) => format!(
                        "{what}: a single-depth release cut with {tool} at {depth:.2} mm — the depth the part's own floor allows, because at ({x:.2}, {y:.2}) mm its loop crosses a step whose surface stands at z = {surface:.2} mm ({below:.2} mm below the face) and one depth cannot be right on both sides of it — with {tabs}; where the part's underside steps deeper the cut stops short of releasing it",
                        x = st.at[0],
                        y = st.at[1],
                        surface = st.surface,
                        below = st.below_face,
                    ),
                    None if *loop_ordinal == 0 => format!(
                        "{what}: a single-depth parting cut with {tool} at {depth:.2} mm — the blank's own floor less {skin:.2} mm of skin, because nothing under this ring is the part at any depth — with {tabs}, and the waste outside the ring comes away with the offcut{}",
                        truth.as_ref().map_or_else(String::new, |t| format!(". The ring itself {}", t.words()))
                    ),
                    None => format!(
                        "{what}: a single-depth release cut with {tool} at {depth:.2} mm — the shallowest the part's underside goes where this plan measures it along the loop's own width —{} and where the underside steps deeper the pass leaves a step and the part stays held",
                        if *skin > 1e-9 {
                            format!(" with a {skin:.2} mm skin and {tabs},")
                        } else {
                            format!(" with {tabs},")
                        }
                    ),
                }
            },
            Target::Level { face, area, depth, loops, .. } => format!(
                "face {face} is a level of the part {depth:.2} mm below the top of the blank that the machined face's own rows do not \
                 clear — its ground stands where the facing pass and this face's features never go, either outside that face's boundary \
                 or in a recess the boundary merely surrounds — so the blank is cleared down to it across {area:.0} mm² ({}) with {tool}{}",
                if loops.len() == 1 { format!("loop {}", loops.first().copied().unwrap_or(0)) } else { format!("{} outer loops", loops.len()) },
                self.surface_clause(*depth)
            ),
        };
        format!("{sentence}.")
    }
}

/// One operation planned against the job, as the numbers a proposal reports.
fn measure(job: &CamJob, spec: &CamOperation, stock: Option<&StockModel>, part: Option<&cam_verify::Target>, cmd: &'static str) -> Result<Measured> {
    let mut context = PlanContext { capture: true, ..Default::default() };
    let (operation, placement) = if spec.op == "pocket" {
        super::cam::plan::operation_with(job, spec, None, None, part, stock, None, cmd, &mut context)?
    } else {
        plan_proposed(job, spec, stock, part, cmd)?
    };
    let tool = spec.tool.and_then(|n| job.tools.iter().find(|t| t.number == n));
    let mut measured = numbers_of(job, &operation, &placement, tool, map_cell_of(stock));
    measured.winner = context.measured(&placement);
    Ok(measured)
}

/// Fit the requested entry and strategy during tool discovery too. A
/// conventional pocket can fail to ramp onto a tiny offset even when an
/// adaptive front reaches it directly. Keep the initial trial within the
/// tool's ordinary depth limit until the final power and coverage pass.
fn rough_probe(q: &CamPlanParams, tool: &JobTool, base: &CamOperation) -> CamOperation {
    let mut trial = base.clone();
    if let Some(entry) = &q.entry {
        trial.entry = entry.trim().to_ascii_lowercase();
    }
    trial.ramp_angle = q.ramp_angle.or(trial.ramp_angle);
    trial.raster = q.strategy.as_deref() == Some("raster");
    if q.strategy.as_deref() == Some("adaptive") {
        trial.op = "adaptive".into();
        let width = cam_core::ops::adaptive::default_engagement(&tool.tool);
        trial.cut.stepover = Some(width.min(base.cut.stepover.unwrap_or(tool.settings.stepover)));
        trial.cut.stepdown = Some(base.cut.stepdown.unwrap_or(tool.settings.stepdown).min(base.depth.unwrap_or(f64::INFINITY)));
    }
    trial
}

fn install_measurement(op: &mut PlanOp, spec: CamOperation, m: Measured) {
    op.spec = spec;
    op.winner = m.winner.clone();
    op.motion = m.motion;
    op.coverage = m.coverage;
    op.passes = m.levels;
    op.estimated = false;
    op.est_seconds = m.seconds;
    op.stepover = m.settings.stepover;
    op.stepdown = m.settings.stepdown;
    op.feed = m.settings.feed;
    op.plunge = m.settings.plunge;
    op.rpm = m.settings.rpm.unwrap_or(op.rpm);
}

/// **The cell the plan's own map is drawn at, mm.** The claim a row is judged against is a region
/// the `StockModel` emitted at this pitch, so it is the unit in which "material left inside the
/// claim" is a fact rather than the audit's own rounding. A plan with no field (a row priced from
/// geometry) is drawn at the planner's nominal cell.
fn map_cell_of(stock: Option<&StockModel>) -> f64 {
    stock.map_or(crate::cmd::cam_stock::PLAN_CELL_MM, StockModel::cell_mm)
}

/// The same numbers, for an operation that names its own face: measured as the setup it is being
/// proposed for leaves the part.
///
/// **The setup is the caller's, not the row's.** A plan pass builds every row it proposes with no
/// `setup` at all — the field is stamped onto the row only once the pass is complete
/// (`cam_plan::stamped`) — so asking `spec.setup` here read `0`, side A, for every row of side B.
/// The row was then measured against the part as it stands *before* the flip: the release contour
/// of the turned blank was checked against the raster of the face that is now underneath, and the
/// E13g lid's side B was refused a correct silhouette ring because two openings of side A's face
/// happened to stand where the ring passes (t_35a0f7de). A row is measured as the setup it is
/// offered for, which is the surface `cam.plan.accept` will plan it against.
fn measure_on(s: &Session, job: &CamJob, spec: &CamOperation, stock: Option<&StockModel>, setup: u8, cmd: &'static str) -> Result<Measured> {
    measure_on_with(s, job, spec, stock, setup, cmd, None)
}

fn measure_on_with(
    s: &Session, job: &CamJob, spec: &CamOperation, stock: Option<&StockModel>, setup: u8, cmd: &'static str, winner: Option<&PocketPlan>,
) -> Result<Measured> {
    let aimed = CamOperation { setup, ..spec.clone() };
    let mut context = PlanContext { capture: true, winner, ..Default::default() };
    let (operation, placement) = super::cam::plan::proposed_with(s, job, &aimed, stock, cmd, &mut context)?;
    let tool = spec.tool.and_then(|n| job.tools.iter().find(|t| t.number == n));
    let mut measured = numbers_of(job, &operation, &placement, tool, map_cell_of(stock));
    measured.winner = context.measured(&placement);
    Ok(measured)
}

/// Discovery already read and checked all members on this setup. Only
/// cutter-dependent fitting and live stock change between measurements.
fn measure_level(
    job: &CamJob,
    spec: &CamOperation,
    stock: &StockModel,
    face: &FaceArea,
    region: &Region,
    part: Option<&cam_verify::Target>,
    cmd: &'static str,
) -> Result<Measured> {
    let clear = crate::cmd::cam::plan::Cleared { region: region.clone(), from_leftover: false };
    let mut context = PlanContext { capture: true, ..Default::default() };
    let (op, place) = super::cam::plan::operation_with(job, spec, Some(face), Some(&clear), part, Some(stock), None, cmd, &mut context)?;
    let mut measured = numbers_of(job, &op, &place, job.tool_for(spec.tool), map_cell_of(Some(stock)));
    measured.winner = context.measured(&place);
    Ok(measured)
}

fn numbers_of(job: &CamJob, operation: &Operation, placement: &OpPlacement, tool: Option<&JobTool>, map_cell: f64) -> Measured {
    // **The row's own coverage of the region it claims**, measured from the path this operation
    // will actually post: the cutter's radius swept over its own moves, judged at the cell the
    // claim itself was drawn at and read a second time at the finer cell the audit uses, so the two
    // pitches are both in the record. A flat cutter sweeps the whole band between two rings, so this cannot invent a ridge
    // its tool does not leave; a ball-nose's cusp is the cusp its stepover really leaves; and a
    // corner tighter than the cutter's radius comes out as a named place with the cutter in words.
    //
    // The floor is the row's own depth below the top of the blank, so a cell the path never reaches
    // stands that whole depth — the height the operator sees as a spire.
    let low = operation.min_z();
    let floor = if low.is_finite() { (-low).max(0.0) } else { 0.0 };
    let coverage = tool
        .filter(|_| matches!(operation.kind, cam_core::model::OpType::Pocket | cam_core::model::OpType::Adaptive))
        .and_then(|tool| {
            crate::cmd::cam_coverage::audit_against_map(
                operation,
                if placement.planned.is_empty() { &placement.area } else { &placement.planned },
                crate::cmd::cam_field::Tip::of(&tool.tool),
                tool.tool.radius(),
                operation.settings.effective_stepover(&tool.tool),
                floor,
                crate::cmd::cam_coverage::RESIDUAL_TOL_MM,
                map_cell,
            )
        });
    Measured {
        winner: None,
        partial_deburr: placement.notes.iter().filter(|n| n.contains(" — partial deburr,")).cloned().collect(),
        settings: operation.settings.clone(),
        seconds: seconds_of(job, operation),
        levels: z_levels(operation),
        holes: placement
            .holes
            .iter()
            // The part's own coordinates: the job frame is centred on the blank, and an operator
            // checks a hole against the drawing, not against the program's numbers.
            .map(|h| {
                format!(
                    "{} @ ({:.2}, {:.2})",
                    dia_text(h.diameter),
                    h.centre.x + job.frame.centre.x,
                    h.centre.y + job.frame.centre.y
                )
            })
            .collect(),
        area: placement.region.area,
        region: if placement.planned.is_empty() { placement.area.clone() } else { placement.planned.clone() },
        coverage,
        motion: operation.segments.clone(),
    }
}

/// How long one operation of the job is estimated to take, seconds: the estimate `cam.job` reports,
/// for a job of this one operation.
///
/// The machine's own planner numbers go in, not the firmware fallback, and the operation is
/// estimated without copying it into a `Toolpath`: the time a panel quotes beside the job's clock
/// has to be the same model of the same planner, or two numbers on one screen disagree about the
/// same corner.
fn seconds_of(job: &CamJob, op: &Operation) -> f64 {
    cam_core::estimate::estimate_ops(
        std::iter::once(op),
        cam_core::estimate::DEFAULT_RAPID_MM_MIN,
        cam_core::estimate::DEFAULT_TOOL_CHANGE_SECONDS,
        job.machine.planner_limits(),
    )
    .total_seconds
}

/// How many Z levels the planned path cuts at: the passes the operation really makes.
///
/// **A level is a Z the path cuts flat at.** A helix or ramp between levels changes Z on every
/// segment (the Ø26.6 opening takes ten 0.3 mm steps per 3 mm level), so counting distinct Z values
/// reported 61 "passes" for a six-level pocket, and advice that scaled a path by that count priced
/// the same feature ten times too long — the number an operator read last (t_6b1c8c5a).
///
/// A path that never cuts flat at one height is a continuous helix (a bore, or a pocket entered and
/// swept without dwelling), and there the level count is the band it descends over, over the
/// cutter's stepdown — the same arithmetic `pocket_work` prices a level cut with.
fn z_levels(op: &Operation) -> u64 {
    let mut levels: Vec<f64> = Vec::new();
    let mut prev: Option<[f64; 3]> = None;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for seg in &op.segments {
        let to = seg.to();
        if seg.is_cut() {
            lo = lo.min(to[2]);
            hi = hi.max(to[2]);
            if let Some(p) = prev
                && (to[2] - p[2]).abs() <= 1e-6
                && !levels.iter().any(|l| (l - to[2]).abs() <= 1e-6)
            {
                levels.push(to[2]);
            }
        }
        prev = Some(to);
    }
    if !levels.is_empty() {
        return u64::try_from(levels.len()).unwrap_or(u64::MAX);
    }
    let stepdown = op.settings.stepdown;
    if !lo.is_finite() || !hi.is_finite() || !(stepdown > 1e-9) {
        return 1;
    }
    let levels = ((hi - lo) / stepdown).ceil();
    if levels.is_finite() { levels.max(1.0) as u64 } else { 1 }
}

/// The rack's cutters that can mill, widest first, then by pocket: a determinstic order, so the
/// same rack gives the same cutter twice.
///
/// **A drill plunges and a cone narrows to a point: neither is a milling cutter.** A drill was
/// always excluded here; a cone was not, so an engraving bit in the rack was tried as a pocket
/// cutter and refused by name ("T5 is wider than the loop's 0.07 mm half-width") on every narrow
/// loop — the sentence that hid the fact that a cone was the one cutter in the rack that *could*
/// cut them. Engineering the grooves those loops state is the engraving phase's job; this list is
/// the cutters a clearing pass may run.
fn mills_widest_first(job: &CamJob) -> Vec<&JobTool> {
    let mut out: Vec<&JobTool> = job
        .tools
        .iter()
        .filter(|t| matches!(t.tool.kind, cam_core::ToolType::Flat | cam_core::ToolType::Ball | cam_core::ToolType::Bull))
        .collect();
    out.sort_by(|a, b| b.tool.diameter.total_cmp(&a.tool.diameter).then(a.number.cmp(&b.number)));
    out
}

/// Flat-bottomed milling cutters (Flat and Bull), widest first — used for flat 2.5D level pockets
/// and through-holes so a ball-nose cutter is never chosen to pocket a flat floor when flat mills
/// are mounted. Falls back to `mills_widest_first` only if the rack holds no flat or bull mill.
fn flat_mills_widest_first(job: &CamJob) -> Vec<&JobTool> {
    let mut out: Vec<&JobTool> = job
        .tools
        .iter()
        .filter(|t| matches!(t.tool.kind, cam_core::ToolType::Flat | cam_core::ToolType::Bull))
        .collect();
    if out.is_empty() {
        return mills_widest_first(job);
    }
    out.sort_by(|a, b| b.tool.diameter.total_cmp(&a.tool.diameter).then(a.number.cmp(&b.number)));
    out
}

/// The narrowest cutter in the rack that **cuts sideways**, mm: mills with a waist, which is what a
/// pocket, a bore or a facing pass runs. A drill only plunges and a cone narrows to its point, so
/// neither can stand in a groove — this number is the one a groove's own half-width is compared
/// against, in the pocket pass's refusal and in the engraving phase alike.
fn narrowest_mill(job: &CamJob) -> f64 {
    job.tools
        .iter()
        .filter(|t| matches!(t.tool.kind, cam_core::ToolType::Flat | cam_core::ToolType::Ball | cam_core::ToolType::Bull))
        .map(|t| t.tool.diameter)
        .fold(f64::INFINITY, f64::min)
}

/// Widest milling cutter suitable for flat facing: strictly prefers `Flat` (zero floor scallops)
/// over `Bull` over `Ball`, widest first within each tier.
fn widest_mill(job: &CamJob) -> Option<&JobTool> {
    let mut out = mills_widest_first(job);
    out.sort_by(|a, b| {
        let rank = |k: cam_core::ToolType| match k {
            cam_core::ToolType::Flat => 0u8,
            cam_core::ToolType::Bull => 1u8,
            _ => 2u8,
        };
        rank(a.tool.kind)
            .cmp(&rank(b.tool.kind))
            .then_with(|| b.tool.diameter.total_cmp(&a.tool.diameter))
            .then_with(|| a.number.cmp(&b.number))
    });
    out.into_iter().next()
}

/// The cutter on the shelf that would clear this pocket in materially less path than the mounted
/// one — **advice**, never a demand. The plan still runs the mounted cutter; this sentence tells
/// the operator what a wider one would buy, in his own units, so "load a bigger mill" is a number
/// rather than homework.
fn wider_mill_advice(inner: f64, area: f64, levels: u64, current: &JobTool) -> Option<String> {
    let lib = library().ok()?;
    let (diameter, tool) = lib
        .tools
        .iter()
        .filter(|t| t.kind == ToolKind::Flat)
        .filter_map(|t| t.diameter.map(|d| (d, t)))
        .filter(|(d, _)| *d <= 2.0 * inner - 1e-9 && *d > current.tool.diameter * 1.25)
        .max_by(|a, b| a.0.total_cmp(&b.0))?;
    let step = 0.6 * diameter;
    let mounted_step = if current.settings.stepover > 1e-9 { current.settings.stepover } else { 0.4 * current.tool.diameter };
    let path = area.max(0.0) / step * levels as f64;
    let mounted = area.max(0.0) / mounted_step * levels as f64;
    if mounted <= 0.0 || path > mounted * 0.7 {
        return None;
    }
    Some(format!(
        "a {} mill (`{}`, {}) would clear it in about {:.1} m of path at a 60 % stepover instead of {:.1} m with T{} — worth loading with `cam.tools.set` if it is in the drawer; a plan proposes loading it only when the job's `loadable` list names that id (`cam.job.create {{loadable: [...]}}`), and the plan runs the mounted cutter either way",
        dia_word(diameter),
        tool.id,
        tool.name,
        path / 1000.0,
        mounted / 1000.0,
        current.number
    ))
}

/// The widest mounted mill that can go **inside** an opening of this size, mm.
///
/// A cutter the width of the hole cannot orbit it — it fills it — so this is strictly smaller.
/// `None` is the one case where an opening is genuinely uncuttable by this rack: nothing mounted
/// fits in it.
fn widest_mill_fitting(job: &CamJob, opening: f64) -> Option<&JobTool> {
    mills_widest_first(job).into_iter().find(|t| t.tool.diameter < opening - 1e-9)
}

/// Whether a mill can **bore** a hole of this size: helix down the middle, then step out.
///
/// The entry planner will not wind a helix smaller than 0.4 × the cutter's radius (a tighter
/// circle is a corkscrew plunge, which rubs rather than cuts), and it keeps a 0.05 mm margin off
/// the wall. So the wall left by the cutter has to be at least `0.4·r + 0.05`, which is the same
/// arithmetic the engine applies — this only decides *which* casters to try, `measure` is still
/// the authority.
fn can_bore(hole: f64, cutter: f64) -> bool {
    // The entry planner's own arithmetic, not a copy of it: a plan that classifies this hole as
    // one the cutter can helix has to be describing the path the same cutter really plans.
    cam_core::entry::helix_fits(hole, cutter)
}

/// The largest cutter that could bore a hole of this size, mm — the entry planner's own
/// `widest_boring`, so the refusal a plan prints names a cutter that really does fit.
fn widest_boring(hole: f64) -> f64 {
    cam_core::entry::widest_boring(hole)
}

/// The mounted mills that can bore a hole of this size, in the order to try them.
///
/// First the ones a helix fits — `can_bore`'s arithmetic, widest first, which is the bore this
/// plan has always proposed. Then the snug ones: a cutter with too little room to helix still
/// bores, entering by ramp or by plunge and stepping its one ring out to the wall. A cutter the
/// hole has no room for is not in the list, and neither is a drill (a drill only plunges, and it
/// cannot move sideways to the wall).
///
/// Which of them actually fits is not decided here: the caller plans each bore with `measure`,
/// which is the authority, and keeps the first the planner accepts.
fn bore_candidates(job: &CamJob, hole: f64) -> Vec<&JobTool> {
    let fitting: Vec<&JobTool> = mills_widest_first(job)
        .into_iter()
        .filter(|t| t.tool.diameter < hole - 1e-9)
        .collect();
    let (helix, snug): (Vec<&JobTool>, Vec<&JobTool>) = fitting.into_iter().partition(|t| can_bore(hole, t.tool.diameter));
    helix.into_iter().chain(snug).collect()
}

/// How a bore makes this hole, in the operator's words — the wall finish is never silent.
///
/// Two entries, and they are different cuts. A cutter that can helix descends on a spiral, which
/// the wall is cut clean by; one that nearly fills the hole cannot (the entry wants 0.4·r of
/// clearance, so a Ø3.175 mill in a Ø3.4 hole has none to give), so cam-core enters by ramp or by
/// plunge and the bore's single step-out ring takes the annulus between the cutter and the wall.
/// In a material that forbids a plunge the planner refuses that bore outright, and this row is
/// never written — the refusal says why instead.
fn bore_advice(hole: f64, mill: &JobTool) -> String {
    let annulus = (hole - mill.tool.diameter) / 2.0;
    if can_bore(hole, mill.tool.diameter) {
        format!(
            "no {} bit, so it is helixed out with T{} ({}): the spiral leaves {:.3} mm of clearance all round, and the step-out ring takes the wall to {:.3} mm",
            dia_text(hole),
            mill.number,
            dia_text(mill.tool.diameter),
            annulus,
            hole
        )
    } else {
        format!(
            "no {} bit, and T{} ({}) is only {:.3} mm smaller than the hole — too little room for a helix, which needs {:.2} mm of clearance — so it is bored by ramping or plunging and one {:.3} mm step-out ring takes the wall to {:.3} mm: the hole comes out at the drawing's size, with that entry's wall rather than a helix's",
            dia_text(hole),
            mill.number,
            dia_text(mill.tool.diameter),
            hole - mill.tool.diameter,
            mill.tool.diameter / 2.0 * 0.4,
            annulus,
            hole
        )
    }
}

/// Why no mounted mill can bore this hole, in the operator's units: the cutter that would.
///
/// A hole 0.225 mm over the widest mill is the case worth naming exactly: "load a smaller mill"
/// is homework, while "a flat cutter of Ø2.35 or less" is a size he can look for in the drawer.
/// `tried` is what the planner said about each mill that fits inside the hole — empty when none
/// is even smaller than it, which is a different answer (nothing to load but a cutter).
fn bore_refusal(job: &CamJob, hole: &Hole, depth: f64, surface: f64, tried: &[String]) -> String {
    let nearest = nearest_drills(job, hole.diameter, 0, 2);
    let widest = mills_widest_first(job).first().map(|t| {
        format!(
            "T{} ({}) leaves {:.2} mm of wall, and a helix needs {:.2} mm",
            t.number,
            dia_text(t.tool.diameter),
            ((hole.diameter - t.tool.diameter) / 2.0).max(0.0),
            cam_core::entry::MIN_HELIX_ROOM_MM
        )
    });
    let bore = if tried.is_empty() {
        match widest {
            Some(w) => format!("no mounted mill is smaller than the hole — {w}"),
            None => "no mill is mounted at all".to_string(),
        }
    } else {
        format!("the mills that fit inside it were tried and the planner refuses each: {}", tried.join("; "))
    };
    format!(
        "no bit within {DRILL_MATCH_MM} mm of it is mounted (nearest {nearest}), and it cannot be bored: {bore}. A flat cutter of {} or smaller would bore it {:.2} mm deep from the surface at z = {surface:.2} mm — load one with `cam.tools.set`, or add a {} bit to the library",
        dia_word(widest_boring(hole.diameter)),
        // **The depth below the surface the hole opens on**, which is the number the refusal is
        // about: `depth` is below the top of the blank and `surface` is that surface's own z
        // (negative, since the stock's top is 0). Subtracting them the other way round gave a
        // negative that the floor clamped to "would bore it 0.00 mm deep" — a sentence that reads
        // as if the bit would not cut at all, on exactly the refusals an operator must act on.
        (depth + surface).max(0.0),
        dia_text(hole.diameter)
    )
}

/// What one pocket-shaped feature costs to cut, worked out from its geometry and the cutter's own
/// numbers — before any path is generated.
///
/// This is the quantity the planning budget is applied to. It is deliberately arithmetic and not a
/// measurement: the whole point is to know the cost *before* paying it.
#[derive(Clone, Copy, Debug)]
struct Work {
    /// Clearing rings at one depth level, including the entry helix and the finishing ring.
    rings: u64,
    /// Depth levels, from the feature's floor and the cutter's stepdown.
    levels: u64,
    /// Cutting path, mm, all levels: swept area over stepover, which is the length a pocket's
    /// rings actually run.
    path_mm: f64,
    /// Estimated cutting time, seconds: path at the cutter's feed, plus a plunge per level.
    seconds: f64,
    /// The stepover this was worked out at, mm.
    stepover: f64,
}

impl Work {
    /// Whether this feature can be planned — path and all — inside a panel's patience.
    fn fits(&self, radius: f64) -> bool {
        self.rings <= MEASURE_RINGS
            && self.rings.saturating_mul(self.levels) <= MEASURE_TOTAL_RINGS
            && self.path_mm <= MEASURE_PATH_MM
            && radius <= MEASURE_RADIUS_MM
    }

    /// The stepover that would bring the rings inside the budget, capped at the coarsest cut the
    /// plan will take — or `None` when the cutter's own stepover already fits.
    fn within_budget_stepover(&self, radius: f64, cutter: f64) -> Option<f64> {
        if self.fits(radius) {
            return None;
        }
        let room = (radius - cutter / 2.0).max(0.1);
        let needed = room / (MEASURE_RINGS.saturating_sub(2).max(1)) as f64;
        let capped = needed.min(cutter * COARSEST_STEPOVER);
        (capped > self.stepover + 1e-9).then_some(capped)
    }
}

/// The rings, the levels, the path and the time a pocket of this shape costs with this cutter.
///
/// `area` and `radius` are the loop's own; `inner` is the room the loop gives a cutter at its
/// tightest (the centroid's distance to the nearest wall), which is what the first ring can be.
fn pocket_work(area: f64, inner: f64, cutter: f64, settings: &Settings, depth: f64) -> Work {
    let stepover = if settings.stepover > 1e-9 { settings.stepover } else { cutter * 0.4 };
    let room = (inner - cutter / 2.0).max(0.0);
    let rings = if stepover > 1e-9 { (room / stepover).ceil() as u64 + 2 } else { 2 };
    let levels = if settings.stepdown > 1e-9 { (depth / settings.stepdown).ceil().max(1.0) as u64 } else { 1 };
    let path_mm = if stepover > 1e-9 { area.max(0.0) / stepover * levels as f64 } else { 0.0 };
    let feed = if settings.feed > 1e-9 { settings.feed } else { 800.0 };
    let plunge = if settings.plunge > 1e-9 { settings.plunge } else { 200.0 };
    let seconds = path_mm / feed * 60.0 + levels as f64 * (depth / plunge * 60.0).max(1.0);
    Work { rings, levels, path_mm, seconds, stepover }
}

/// The room a closed loop gives a cutter at its tightest, mm: the centroid's distance to the
/// nearest wall. For a circle that is its radius; for a slot it is the half-width, which is what a
/// cutter has to fit through.
fn inner_radius(points: &[P2], centre: P2) -> f64 {
    let mut best = f64::MAX;
    for (i, a) in points.iter().enumerate() {
        let b = &points[(i + 1) % points.len()];
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 1e-12 { (((centre.x - a.x) * dx + (centre.y - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
        let (px, py) = (a.x + dx * t, a.y + dy * t);
        best = best.min((centre.x - px).hypot(centre.y - py));
    }
    if best.is_finite() { best } else { 0.0 }
}

/// The cost of a feature, in the operator's units: rings, path and time.
fn cost_words(work: &Work, tool: &JobTool) -> String {
    let feed = if tool.settings.feed > 1e-9 { tool.settings.feed } else { 800.0 };
    format!(
        "{} rings at each of {} levels ({} in all), {:.1} m of path, about {} at T{}'s {:.0} mm/min",
        work.rings,
        work.levels,
        work.rings.saturating_mul(work.levels),
        work.path_mm / 1000.0,
        cam_core::estimate::format_clock(work.seconds),
        tool.number,
        feed
    )
}

/// Which budget a feature broke, so a refusal or a price names the number it is over.
fn budget_words(work: &Work, radius: f64) -> String {
    let mut broken: Vec<String> = Vec::new();
    if work.rings > MEASURE_RINGS {
        broken.push(format!("{} rings per level over the {MEASURE_RINGS}-ring budget", work.rings));
    }
    if work.rings.saturating_mul(work.levels) > MEASURE_TOTAL_RINGS {
        broken.push(format!(
            "{} rings in all over the {MEASURE_TOTAL_RINGS}-ring budget",
            work.rings.saturating_mul(work.levels)
        ));
    }
    if work.path_mm > MEASURE_PATH_MM {
        broken.push(format!("{:.1} m of path over the {:.0} m budget", work.path_mm / 1000.0, MEASURE_PATH_MM / 1000.0));
    }
    if radius > MEASURE_RADIUS_MM {
        broken.push(format!("a Ø{:.1} opening over the Ø{:.0} the plan measures at once", radius * 2.0, MEASURE_RADIUS_MM * 2.0));
    }
    if broken.is_empty() { "inside the budget".to_string() } else { broken.join(", ") }
}

/// What a roughing pass should leave standing on the wall for a finishing pass, and where that
/// number came from — because "0.25 mm" with no provenance is a number somebody made up.
struct Allowance {
    mm: f64,
    /// Where the number came from, in the operator's units: the preset's own sentence when the
    /// library states one, else the class rule it fell back to.
    why: String,
}

/// The wall a roughing pass leaves for a finishing pass, mm, taken from the tool library's own
/// preset for this job's material.
///
/// The order is deliberate and each step is a fact about the data, not a preference:
///
/// 1. **The roughing cutter's own preset for this material.** That is the number the tool's maker
///    or this build's curated rule states for *this* cutter in *this* material — 0.25 mm on every
///    PVC, CPVC and ABS preset the library carries.
/// 2. **Any preset of the same material**, when the cutter itself names none: the allowance is the
///    material's, so a job whose cutter came from a hand-typed rack still gets its resin's number.
/// 3. **The material class rule** ([`ALLOWANCE_METAL_MM`] and friends) for a material no preset
///    states an allowance for at all, and the sentence says it is the rule rather than a preset.
///
/// `None` (mm `0`) only when the job names no material at all — and then the planner leaves no
/// allowance rather than inventing one, because a rough that leaves stock with nothing after it
/// posts a part that is over size.
fn finish_allowance(job: &CamJob, cutter: &JobTool) -> Allowance {
    let material = if job.material.trim().is_empty() { cutter.material.clone().unwrap_or_default() } else { job.material.clone() };
    let material = material.trim().to_string();
    if material.is_empty() {
        return Allowance { mm: 0.0, why: "the job names no material, so no allowance can be read".to_string() };
    }
    if let Ok(lib) = library() {
        // 1. The cutter's own preset.
        if let Some(id) = cutter.library.as_deref().map(str::trim).filter(|s| !s.is_empty())
            && let Some(tool) = lib.tool(id)
            && let Some(preset) = tool.presets.iter().find(|p| p.material.eq_ignore_ascii_case(&material))
            && let Some(mm) = preset.stock_to_leave.filter(|v| v.is_finite() && *v > 0.0)
        {
            return Allowance { mm, why: format!("the library's {} preset for it states {mm:.2} mm", preset.material) };
        }
        // 2. The same material on any other preset: the number is the material's.
        if let Some((mm, from)) = lib
            .tools
            .iter()
            .flat_map(|t| t.presets.iter())
            .filter(|p| p.material.eq_ignore_ascii_case(&material))
            .find_map(|p| p.stock_to_leave.filter(|v| v.is_finite() && *v > 0.0).map(|v| (v, p.material.clone())))
        {
            return Allowance { mm, why: format!("the library states {mm:.2} mm for {from}, and its presets agree on it") };
        }
    }
    // 3. The class rule, said as a rule.
    let (class, mm) = material_class(&material);
    Allowance { mm, why: format!("the library states no wall allowance for `{material}`, so the {class} rule of {mm:.2} mm applies") }
}

/// The finishing allowance rule for a material no published preset states one for: which class it
/// belongs to, and the wall that class leaves for a finish, mm.
fn material_class(material: &str) -> (&'static str, f64) {
    let m = material.trim().to_ascii_lowercase();
    let metal = ["alumin", "6061", "7075", "brass", "copper", "steel", "titan", "1018", "1045", "iron"];
    let wood = ["wood", "pine", "oak", "maple", "birch", "mdf", "plywood", "beech", "walnut", "ash"];
    if metal.iter().any(|k| m.contains(k)) {
        ("metal", ALLOWANCE_METAL_MM)
    } else if wood.iter().any(|k| m.contains(k)) {
        ("wood", ALLOWANCE_WOOD_MM)
    } else {
        ("plastic", ALLOWANCE_PLASTIC_MM)
    }
}

/// What a finishing pass wanted here that the rack does not hold, in the operator's own units: the
/// cutters in the library that would finish this wall, by size and id.
///
/// This is the sentence a one-cutter rack owes the operator: not "load a smaller mill" but the two
/// cutters that would do the job, one flat for the wall and one ball-nose for the floor, each with
/// the library id that puts it in a rack with `cam.tools.set`.
fn wanted_finisher(rough: &JobTool, inner: f64) -> String {
    let room = (2.0 * inner).max(0.0);
    let Ok(lib) = library() else {
        return "any flat or ball-nose cutter smaller than the rougher".to_string();
    };
    let smaller = |t: &&LibraryTool| t.diameter.is_some_and(|d| d < rough.tool.diameter - 1e-9 && d <= room + 1e-9);
    let flat = lib
        .tools
        .iter()
        .filter(|t| t.kind == ToolKind::Flat && t.usable() && smaller(&t))
        .max_by(|a, b| a.diameter.unwrap_or(0.0).total_cmp(&b.diameter.unwrap_or(0.0)));
    let ball = lib
        .tools
        .iter()
        .filter(|t| t.kind == ToolKind::Ball && t.usable() && smaller(&t))
        .max_by(|a, b| a.diameter.unwrap_or(0.0).total_cmp(&b.diameter.unwrap_or(0.0)));
    let mut parts: Vec<String> = Vec::new();
    if let Some(t) = flat {
        parts.push(format!("a {} flat (`{}`)", dia_word(t.diameter.unwrap_or(0.0)), t.id));
    }
    if let Some(t) = ball {
        parts.push(format!("a {} ball-nose (`{}`, for the floor)", dia_word(t.diameter.unwrap_or(0.0)), t.id));
    }
    if parts.is_empty() {
        format!("any flat or ball-nose cutter smaller than T{} ({})", rough.number, dia_word(rough.tool.diameter))
    } else {
        parts.join(" or ")
    }
}

/// One finishing pass on one pocket, planned **from what the roughing pass left**: the cutter it
/// names is a different cutter from the rougher, and it takes the allowance standing on the wall
/// and lands the floor on the model behind it.
///
/// The pass is a `pocket` over the same region — the whole floor swept at a light finishing
/// stepover, its outermost ring on the wall — and not a bare wall `contour`. A contour takes the
/// allowance off the wall and leaves the rough's own floor behind it: the rough steps over at its
/// own wide engagement, so the floor it leaves is a field of ridges, and the only operation that
/// lands that floor on the model is one that goes where the rough went, at a lighter bite. That is
/// what a second operation is for; the wall alone is half a finish.
///
/// It is still the light pass: the rough leaves an allowance on the wall and steps over as wide as
/// the rougher can, and this one takes that allowance and steps over at
/// [`FINISH_STEPOVER`] of the finishing cutter's own diameter.
///
/// `Err` is why nothing in the rack can finish this wall, in the operator's units; the caller turns
/// that into the row's advisory and the plan's warning.
#[allow(clippy::too_many_arguments)]
fn plan_finish(
    job: &CamJob,
    rough_spec: &CamOperation,
    ordinal: u64,
    depth: f64,
    through: bool,
    inner: f64,
    rough: &JobTool,
    leave: f64,
    with_alternatives: bool,
    stock: Option<&StockModel>,
    cmd: &'static str,
    rough_id: &str,
) -> std::result::Result<PlanOp, String> {
    let rough_region = rough_spec.region.as_ref().map_or_else(
        || CamRegion { loops: vec![ordinal], polygon: Vec::new(), sketch: None, column: false, silhouette: false },
        |r| {
            let mut reg = r.clone();
            if reg.loops.is_empty() {
                reg.loops = vec![ordinal];
            }
            reg
        },
    );
    let probe = CamOperation {
        // A row of its own, named after the pass it finishes: `plan-2-pocket-finish` reads in the
        // job, the sheet and the program as the second half of `plan-2-pocket`.
        id: format!("{rough_id}-finish"),
        setup: rough_spec.setup,
        face: rough_spec.face,
        after: Some(rough_id.to_string()),
        region: Some(rough_region),
        depth: Some(depth),
        cut: solidcraft_doc::cam::CamOverrides { stock_to_leave: Some(0.0), ..Default::default() },
        ..planned_op("pocket")
    };
    // Which cutters may finish this wall, best first. A finishing pass is never run with the
    // rougher — that is the whole point of the sequence — so the roughing slot is excluded before
    // anything is measured, not filtered out afterwards.
    let mut candidates: Vec<&JobTool> = job.tools.iter().filter(|t| t.tool.kind != cam_core::ToolType::Drill && t.number != rough.number).collect();
    let rank = |t: &JobTool| -> i64 {
        // 0: a genuinely smaller flat (better in the corners, the right wall cutter).
        // 1: a ball-nose (the floor's cutter, and it leaves no step at the base of the wall).
        // 2: another flat of the rougher's own size or wider — a different cutter, but not a
        //    better one for the wall; it is still never the rougher.
        if t.tool.kind == cam_core::ToolType::Ball {
            1
        } else if t.tool.diameter < rough.tool.diameter - 1e-9 {
            0
        } else {
            2
        }
    };
    let fin_pin = pinned_for_stage(job, &probe, PinStage::Finish).filter(|&slot| slot != rough.number);
    candidates.sort_by(|a, b| {
        let pa = if fin_pin == Some(a.number) { 0 } else { 1 };
        let pb = if fin_pin == Some(b.number) { 0 } else { 1 };
        pa.cmp(&pb)
            .then_with(|| rank(a).cmp(&rank(b)))
            .then_with(|| b.tool.diameter.total_cmp(&a.tool.diameter))
            .then_with(|| a.number.cmp(&b.number))
    });
    let mut refused: Vec<String> = Vec::new();
    for tool in candidates {
        // The finishing cutter's own light engagement, not the rougher's: this pass exists to land
        // the floor the rough stepped over, and at the roughing stepover it would only re-cut the
        // same ridges. Never heavier than the material preset states for this cutter either — the
        // preset knows the material, and a plastic that wants 0.45 mm does not get 1.27.
        let light = tool.tool.diameter * FINISH_STEPOVER;
        let preset = tool.settings.stepover;
        let fin_tool_source = if fin_pin == Some(tool.number) { "operator" } else { "plan" };
        let spec = CamOperation {
            id: probe.id.clone(),
            tool: Some(tool.number),
            tool_source: fin_tool_source.to_string(),
            cut: solidcraft_doc::cam::CamOverrides {
                stock_to_leave: Some(0.0),
                stepover: Some(if preset > 1e-9 { light.min(preset) } else { light }),
                ..Default::default()
            },
            ..probe.clone()
        };
        match measure(job, &spec, stock, None, cmd) {
            Ok(m) => {
                let numbers = &m.settings;
                let smaller = tool.tool.diameter < rough.tool.diameter - 1e-9;
                let advisory = if smaller || tool.tool.kind == cam_core::ToolType::Ball {
                    None
                } else {
                    Some(format!(
                        "T{} is a different cutter from the rougher but not a smaller one ({} against {}): a finishing pass never runs on the rougher, and a smaller or ball-nose cutter would still finish the corners better — `{}` is in the library",
                        tool.number,
                        dia_word(tool.tool.diameter),
                        dia_word(rough.tool.diameter),
                        wanted_finisher(rough, inner)
                    ))
                };
                let state = state_of(job, &spec);
                // **The rougher is not an alternative.** It is never the cutter for this pass, so
                // offering it as "what this row would cost on T1" would put back the one choice the
                // sequence exists to take away.
                let mut choices = if with_alternatives { alternatives(job, &spec, stock) } else { Vec::new() };
                choices.retain(|a| a.tool != rough.number);
                return Ok(PlanOp {
                    alternatives: choices,
                    spec,
                    target: Target::Finish { loops: vec![ordinal], area: m.area, depth, through, leave },
                    surface: 0.0,
                    tool_source: fin_tool_source,
                    tool_name: tool.name.clone(),
                    tool_diameter: tool.tool.diameter,
                    rpm: numbers.rpm.unwrap_or(0.0),
                    feed: numbers.feed,
                    plunge: numbers.plunge,
                    stepdown: numbers.stepdown,
                    stepover: numbers.stepover,
                    est_seconds: m.seconds,
                    passes: m.levels,
                    holes: Vec::new(),
                    area: m.area,
                    state,
                    advisory,
                    estimated: false,
                    stage: "finish",
                    leave: 0.0,
                    finishes: Some(rough_id.to_string()),
                    coverage: m.coverage.clone(),
                            winner: m.winner.clone(),
                            motion: m.motion.clone(),
                });
            }
            Err(e) => refused.push(format!(
                "T{} ({} {}): {e}",
                tool.number,
                dia_word(tool.tool.diameter),
                if tool.tool.kind == cam_core::ToolType::Ball { "ball-nose" } else { "flat" }
            )),
        }
    }
    Err(if refused.is_empty() {
        format!(
            "nothing else is mounted — a finishing pass wants a different cutter from the rougher, and {}. Load one with `cam.tools.set` and this pocket is roughed on T{} and finished with it",
            wanted_finisher(rough, inner),
            rough.number
        )
    } else {
        format!(
            "no other cutter in the rack can take this wall — {}. A finishing pass wants {}",
            refused.join("; "),
            wanted_finisher(rough, inner)
        )
    })
}

/// **The rule this card is about**: a pocket is roughed leaving a real allowance and finished by a
/// different cutter, and the last pass is the light one.
///
/// It answers three things for one pocket: what the roughing pass leaves, the finishing pass that
/// takes it off (when the rack holds a cutter that can), and the sentence the rough's own row
/// carries so the row says which half of the sequence it is.
///
/// Three outcomes, and each of them is honest:
///
/// * `rough` + a `finish` row — the rack holds a second cutter that can take the wall;
/// * `single` and no row — the job names no material, so no preset states an allowance and there is
///   nothing to read; the pass cuts to size rather than inventing a number;
/// * `single` and no row, **with the reason** — the allowance is known and nothing in the rack can
///   take it off, so the pass cuts to size and says so, naming the cutter that would finish it.
///   Leaving the allowance standing with nothing behind it posts a part that is over size, which is
///   the one outcome worse than cutting the wall in one pass.
#[allow(clippy::too_many_arguments)]
fn sequence(
    job: &CamJob,
    rough_spec: &CamOperation,
    ordinal: u64,
    depth: f64,
    through: bool,
    inner: f64,
    rough: &JobTool,
    with_alternatives: bool,
    stock: Option<&StockModel>,
    cmd: &'static str,
    rough_id: &str,
) -> (&'static str, f64, Option<PlanOp>, Option<String>) {
    let allowance = finish_allowance(job, rough);
    if allowance.mm <= 1e-9 {
        return ("single", 0.0, None, Some(format!("this pass takes the wall to size — {}", allowance.why)));
    }
    match plan_finish(job, rough_spec, ordinal, depth, through, inner, rough, allowance.mm, with_alternatives, stock, cmd, rough_id) {
        Ok(finish) => (
            "rough",
            allowance.mm,
            Some(finish),
            Some(format!(
                "this is the roughing pass: it leaves {:.2} mm standing on the wall for the finishing pass after it, and {}",
                allowance.mm, allowance.why
            )),
        ),
        Err(why) => (
            "single",
            0.0,
            None,
            Some(format!(
                "the rack can rough this pocket but nothing in it can finish it, so this pass takes the wall to size rather than leaving stock nothing would remove: {why}"
            )),
        ),
    }
}

/// What every other cutter in the rack would cost on this same operation, so "I don't like that
/// tool" is a choice with a price beside it rather than a preference.
fn alternatives(job: &CamJob, spec: &CamOperation, stock: Option<&StockModel>) -> Vec<Alt> {
    let mut out = Vec::new();
    for tool in &job.tools {
        if spec.tool == Some(tool.number) {
            continue;
        }
        let mut probe = spec.clone();
        probe.tool = Some(tool.number);
        out.push(match measure(job, &probe, stock, None, "cam.plan") {
            Ok(m) => Alt {
                tool: tool.number,
                name: tool.name.clone(),
                fits: true,
                why: None,
                est_seconds: Some(m.seconds),
                passes: Some(m.levels),
            },
            Err(e) => Alt {
                tool: tool.number,
                name: tool.name.clone(),
                fits: false,
                why: Some(short(&e.to_string())),
                est_seconds: None,
                passes: None,
            },
        });
    }
    out
}

/// A refusal trimmed to what an operator reads in a row: the first sentence's worth of it.
fn short(text: &str) -> String {
    let text = text.trim();
    let sentence = text.split_once(": ").map_or(text, |(_, rest)| rest.trim());
    if sentence.chars().count() <= 220 { sentence.to_string() } else { sentence.chars().take(217).collect::<String>() + "…" }
}

/// The slot an operator pinned on this feature's operation, if they did.
///
/// An operator's choice is kept across a replan: once they have said "I want T2 on that pocket",
/// the planner re-derives around it and never quietly puts its own cutter back.
/// R12-P0-07: Directional material-coverage predicate.
///
/// An existing committed operation `existing` satisfies proposed `candidate` iff:
/// 1. They target the same geometric feature (`op_key` matches),
/// 2. `existing` leaves no more radial stock than `candidate` demands (`exist_leave <= cand_leave + 1e-4`),
///    so a completed finish pass (`0.0 mm`) covers an earlier roughing pass (`0.25 mm`), whereas a
///    roughing pass leaving wall allowance NEVER falsely marks the finishing pass as `"present"`, and
/// 3. For depth-specified cuts (e.g. pockets), when both specify an explicit floor depth, `existing`
///    reaches at least `candidate`'s depth (`exist_depth + 0.05 >= cand_depth`), so a shallower
///    committed pocket never masks a deeper pocket request on the same loop.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PinStage {
    Any,
    Rough,
    Finish,
}

fn is_finish_spec(o: &CamOperation) -> bool {
    (o.after.is_some() || o.id.ends_with("-finish")) && o.cut.stock_to_leave.unwrap_or(0.0) <= 1e-4
}

/// R13-P0-06: Complete directional material-coverage predicate across ALL operation kinds.
///
/// An existing committed operation `existing` satisfies proposed `candidate` iff:
/// 1. They target the same geometric feature (`op_key` matches — including canonical stated hole
///    groups, polygon geometry, sketch IDs, loops, edge targets, and bevel widths),
/// 2. `existing` leaves no more radial stock than `candidate` demands (`exist_leave <= cand_leave + 1e-4`),
/// 3. For EVERY depth-bearing operation (`pocket`, `drill`, `bore`, `contour`, `adaptive`, `trace`,
///    `face`, `rest`), whenever `candidate.depth` is specified, `existing` demonstrates depth
///    `>= cand_depth - 0.05` (via explicit `existing.depth` or actual executed `-op.min_z()` in
///    `job.operations`), so a shallower drill/bore/pocket/contour NEVER masks a deeper request!
/// Compute wrapped sorted merged arc-length retained-material intervals in `[0, total]` for a
/// holding-tab configuration on a loop of perimeter `total` mm (matching `contour::tab_spans`).
fn wrapped_tab_intervals(t: &solidcraft_doc::cam::CamTabs, total: f64) -> Vec<(f64, f64)> {
    if total <= 1e-6 || t.count == 0 || t.width <= 1e-6 {
        return Vec::new();
    }
    let half = t.width * 0.5;
    if t.width >= total {
        return vec![(0.0, total)];
    }
    let first = (t.start_deg / 360.0) * total;
    let count = usize::try_from(t.count).unwrap_or(0).min(1024);
    let mut raw: Vec<(f64, f64)> = Vec::with_capacity(count * 2);
    for i in 0..count {
        #[allow(clippy::cast_precision_loss)]
        let centre = (first + (i as f64) * total / (count as f64)).rem_euclid(total);
        let a = centre - half;
        let b = centre + half;
        if a < 0.0 {
            raw.push((0.0, b.min(total)));
            raw.push(((a + total).max(0.0), total));
        } else if b > total {
            raw.push((a.max(0.0), total));
            raw.push((0.0, (b - total).min(total)));
        } else {
            raw.push((a, b));
        }
    }
    raw.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut merged: Vec<(f64, f64)> = Vec::with_capacity(raw.len());
    for (a, b) in raw {
        if b - a <= 1e-9 {
            continue;
        }
        if let Some(last) = merged.last_mut()
            && a <= last.1 + 1e-6
        {
            last.1 = last.1.max(b);
        } else {
            merged.push((a, b));
        }
    }
    merged
}

/// Resolve the physical contour loop perimeter(s) for `spec` from `job` so tab retained-material
/// masks can be compared in exact arc-length millimetres (R15-P1-01).
fn contour_perimeters_for(job: &CamJob, spec: &CamOperation) -> Vec<f64> {
    let ring_len = |pts: &[P2]| -> f64 {
        let n = pts.len();
        if n < 2 {
            return 0.0;
        }
        (0..n).map(|i| pts[i].dist(pts[(i + 1) % n])).sum()
    };
    let mut out = Vec::new();
    if let Some(reg) = spec.region.as_ref() {
        if reg.silhouette {
            for lp in job.outer.loops() {
                let len = ring_len(lp);
                if len > 1e-6 {
                    out.push(len);
                }
            }
            return out;
        }
        if !reg.polygon.is_empty() {
            let pts: Vec<P2> = reg.polygon.iter().map(|&[x, y]| P2::new(x, y)).collect();
            let len = ring_len(&pts);
            if len > 1e-6 {
                out.push(len);
            }
            return out;
        }
        if !reg.loops.is_empty() {
            for &ord in &reg.loops {
                if let Some(idx) = usize::try_from(ord).ok().and_then(|i| i.checked_sub(1))
                    && let Some(pts) = job.loops.loop_at(idx)
                {
                    let len = ring_len(pts);
                    if len > 1e-6 {
                        out.push(len);
                    }
                }
            }
            return out;
        }
    }
    if spec.face.is_none() || spec.face == Some(job.face as u64) {
        for lp in job.outer.loops() {
            let len = ring_len(lp);
            if len > 1e-6 {
                out.push(len);
            }
        }
    }
    out
}

fn tabs_mask_contained(
    job: &CamJob,
    candidate: &CamOperation,
    et: &solidcraft_doc::cam::CamTabs,
    ct: &solidcraft_doc::cam::CamTabs,
) -> bool {
    // R15-P1-01: Strict height containment (zero 0.05 mm excess slack).
    if et.height > ct.height + 1e-4 {
        return false;
    }
    let perims = contour_perimeters_for(job, candidate);
    if perims.is_empty() {
        // Fallback when loop perimeter cannot be resolved: require exact match within 1e-4.
        let d_deg = (et.start_deg - ct.start_deg).rem_euclid(360.0);
        let ang_diff = d_deg.min(360.0 - d_deg);
        return et.count == ct.count && et.width <= ct.width + 1e-4 && ang_diff <= 1e-4;
    }
    // Every retained arc-length bridge `[ea, eb]` left by `existing` MUST lie completely inside
    // some permitted bridge `[ca, cb]` of `candidate` (within `1e-4 mm` numerical epsilon) on
    // EVERY loop perimeter!
    for total in perims {
        let e_spans = wrapped_tab_intervals(et, total);
        let c_spans = wrapped_tab_intervals(ct, total);
        for (ea, eb) in e_spans {
            let covered = c_spans.iter().any(|&(ca, cb)| ca - 1e-4 <= ea && eb <= cb + 1e-4);
            if !covered {
                return false;
            }
        }
    }
    true
}

/// Exact cyclic + orientation-invariant polygon comparison within `tol_mm` (R16-P1-04).
fn exact_polygons_match(a: &[[f64; 2]], b: &[[f64; 2]], tol_mm: f64) -> bool {
    let clean = |pts: &[[f64; 2]]| -> Vec<[f64; 2]> {
        let mut out: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
        for &p in pts {
            if out.last().is_none_or(|q| (p[0] - q[0]).hypot(p[1] - q[1]) > 1e-6) {
                out.push(p);
            }
        }
        if out.len() > 1
            && (out[0][0] - out[out.len() - 1][0]).hypot(out[0][1] - out[out.len() - 1][1]) <= 1e-6
        {
            out.pop();
        }
        out
    };
    let pa = clean(a);
    let pb = clean(b);
    let n = pa.len();
    if n != pb.len() {
        return false;
    }
    if n == 0 {
        return true;
    }
    for shift in 0..n {
        if (0..n).all(|i| {
            let qa = pa[i];
            let qb = pb[(i + shift) % n];
            (qa[0] - qb[0]).hypot(qa[1] - qb[1]) <= tol_mm
        }) {
            return true;
        }
        if (0..n).all(|i| {
            let qa = pa[i];
            let qb = pb[(shift + n - i) % n];
            (qa[0] - qb[0]).hypot(qa[1] - qb[1]) <= tol_mm
        }) {
            return true;
        }
    }
    false
}

/// Exact order-independent hole-set comparison within `tol_mm` (R16-P1-04).
fn exact_holes_match(
    a: &[solidcraft_doc::cam::CamHolePoint],
    b: &[solidcraft_doc::cam::CamHolePoint],
    tol_mm: f64,
) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut used = vec![false; b.len()];
    for ha in a {
        let Some(pos) = b.iter().enumerate().position(|(j, hb)| {
            !used[j]
                && (ha.at[0] - hb.at[0]).hypot(ha.at[1] - hb.at[1]) <= tol_mm
                && (ha.diameter - hb.diameter).abs() <= tol_mm
        }) else {
            return false;
        };
        used[pos] = true;
    }
    true
}

/// Exact authored trace-path comparison within `tol_mm` (R16-P1-04).
fn exact_paths_match(
    a: &[solidcraft_doc::cam::CamPathPiece],
    b: &[solidcraft_doc::cam::CamPathPiece],
    tol_mm: f64,
) -> bool {
    if a.len() != b.len() {
        return false;
    }
    a.iter().zip(b.iter()).all(|(sa, sb)| match (sa, sb) {
        (
            solidcraft_doc::cam::CamPathPiece::Line { from: fa, to: ta },
            solidcraft_doc::cam::CamPathPiece::Line { from: fb, to: tb },
        ) => (fa[0] - fb[0]).hypot(fa[1] - fb[1]) <= tol_mm && (ta[0] - tb[0]).hypot(ta[1] - tb[1]) <= tol_mm,
        (
            solidcraft_doc::cam::CamPathPiece::Arc { centre: ca, radius: ra, start_deg: sa0, sweep_deg: swa },
            solidcraft_doc::cam::CamPathPiece::Arc { centre: cb, radius: rb, start_deg: sb0, sweep_deg: swb },
        ) => {
            (ca[0] - cb[0]).hypot(ca[1] - cb[1]) <= tol_mm
                && (ra - rb).abs() <= tol_mm
                && (sa0 - sb0).abs() <= 0.01
                && (swa - swb).abs() <= 0.01
        }
        _ => false,
    })
}

fn op_key_for(job: &CamJob, spec: &CamOperation) -> (u8, String, Option<u64>, Vec<u64>, String) {
    let mut k = op_key(spec);
    if k.1 == "contour" {
        let side_word = match crate::cmd::cam::plan::effective_contour_side(job, spec) {
            Some(cam_core::ops::contour::Side::Outside) => "outside",
            Some(cam_core::ops::contour::Side::Inside) => "inside",
            None => "unresolved",
        };
        k.4 = k.4.replace(":side=implicit", &format!(":side={side_word}"));
    }
    k
}

/// Required facing footprint for `setup` derived strictly from the job's part/blank geometry
/// (NEVER from a prior operation's own clipped segments!).
///
/// R26-P0-04 coordinate contract:
/// - When `is_setup_view` is `true`, `job` is ALREADY the setup-local view returned by
///   `plan_view_of` (whose `job.region` is ALREADY transformed into setup `setup`'s frame!), so
///   flat setups use `job.region` directly without double-mirroring and rotary setups clip
///   `job.region` directly against `blank_bounds_at(a)`.
/// - When `is_setup_view` is `false`, `job` is the canonical setup-0 `CamJob`, so flat `setup > 0`
///   mirrors `job.region` ONCE into setup `setup`'s frame.
/// R27-P1-04: Unified facing residual tolerance shared across eligibility, coverage, and diagnostics.
const FACE_RESIDUAL_TOL_MM: f64 = 0.015;

fn required_face_region(job: &CamJob, setup: u8, is_setup_view: bool) -> Region {
    if job.is_rotary() {
        let a = job.setup.index_of(usize::from(setup));
        let bb = job.blank_bounds_at(a);
        let blank_reg = Region::rect(bb);
        if is_setup_view {
            if let Ok(clipped) = job.region.intersection(&blank_reg)
                && clipped.area().abs() > 1e-4
            {
                return clipped;
            }
        }
        let (x0, x1) = job.region.bounds().map_or((bb.min.x, bb.max.x), |rb| {
            let lx = rb.min.x.max(bb.min.x);
            let rx = rb.max.x.min(bb.max.x);
            if rx > lx + 1e-3 { (lx, rx) } else { (bb.min.x, bb.max.x) }
        });
        let a_mod = a.rem_euclid(180.0);
        if a_mod <= 1e-3 || (180.0 - a_mod) <= 1e-3 {
            if let Ok(clipped) = job.region.intersection(&blank_reg)
                && clipped.area().abs() > 1e-4
            {
                return clipped;
            }
        }
        let rad = a.to_radians();
        let half_py = 0.5 * (job.part_size[1] * rad.cos().abs() + job.part_size[2] * rad.sin().abs());
        let cy = 0.5 * (bb.min.y + bb.max.y);
        let y0 = (cy - half_py).max(bb.min.y);
        let y1 = (cy + half_py).min(bb.max.y);
        if y1 > y0 + 1e-3 {
            return Region::new(vec![vec![
                P2::new(x0, y0),
                P2::new(x1, y0),
                P2::new(x1, y1),
                P2::new(x0, y1),
            ]]);
        }
        return blank_reg;
    }
    if setup > 0 && !is_setup_view {
        let placement = job.setup.placement(usize::from(setup));
        let (mx, my) = crate::cmd::cam_flip::stock_axes(&job.frame, job.stock.size[2], placement.mirrors_y());
        if mx || my {
            let flip_w = mx ^ my;
            return Region::new(
                job.region
                    .loops()
                    .iter()
                    .map(|lp| {
                        let mut pts: Vec<P2> = lp
                            .iter()
                            .map(|pt| P2::new(if mx { -pt.x } else { pt.x }, if my { -pt.y } else { pt.y }))
                            .collect();
                        if flip_w {
                            pts.reverse();
                        }
                        pts
                    })
                    .collect(),
            );
        }
    }
    job.region.clone()
}

fn spec_covered_by(job: &CamJob, candidate: &CamOperation, existing: &CamOperation) -> bool {
    spec_covered_by_with_stock(job, candidate, existing, None, false)
}

fn spec_covered_by_with_stock(
    job: &CamJob,
    candidate: &CamOperation,
    existing: &CamOperation,
    live_stock: Option<&StockModel>,
    is_setup_view: bool,
) -> bool {
    let kind = candidate.op.trim().to_ascii_lowercase();
    if kind == "contour" {
        let Some(c_side) = crate::cmd::cam::plan::effective_contour_side(job, candidate) else {
            return false;
        };
        let Some(e_side) = crate::cmd::cam::plan::effective_contour_side(job, existing) else {
            return false;
        };
        if c_side != e_side {
            return false;
        }
    }
    if op_key_for(job, existing) != op_key_for(job, candidate) {
        return false;
    }
    // R16-P1-04 & R17-P1-02: Verify exact geometry & region semantics via shared predicate.
    if !specs_geometry_equal(candidate, existing) {
        return false;
    }
    let cand_leave = candidate.cut.stock_to_leave.unwrap_or(0.0).max(0.0);
    let exist_leave = existing.cut.stock_to_leave.unwrap_or(0.0).max(0.0);
    if exist_leave > cand_leave + 1e-4 {
        return false;
    }
    // R23-P0-06 & R24-P0-04: Facing operations encode removal depth in `skim` (leaving `depth: None`).
    // Compare absolute removal floor depths AND, for non-flat (Bull/Ball/Cone), keep-out-clipped,
    // or rotary facing passes, verify actual swept floor coverage across `job.region` so a Bull
    // facing pass that leaves corner-radius scallops NEVER suppresses an unfinished flat skim!
    if kind == "face" {
        let a = job.setup.index_of(usize::from(candidate.setup));
        // R30-P2-01: Resolve required and existing facing depths from actual overstock / authoritative
        // motion (NEVER `job.allowance` fallback!).
        let resolve_face_depth = |op_spec: &CamOperation| -> Option<f64> {
            let a = job.setup.index_of(usize::from(op_spec.setup));
            let from = if job.is_rotary() { job.blank_top_at(a) } else { 0.0 };
            if let Some(s) = op_spec.skim.or(op_spec.depth).filter(|v| v.is_finite() && *v > 0.0) {
                return Some((-from + s).abs());
            }
            if !job.is_rotary() {
                let seat = crate::cmd::cam::part_offset_of(job, op_spec.setup).get(2).copied().unwrap_or(0.0);
                let avail = job.stock.size[2] - job.part_size[2] - seat;
                return (avail.is_finite() && avail > 0.0).then_some(avail);
            }
            None
        };
        let Some(required_depth) = resolve_face_depth(candidate) else {
            return false;
        };
        let existing_op = job.operations.iter().find(|op| op.id == existing.id);
        let existing_depth = existing_op
            .map(|op| -op.min_z())
            .filter(|d| d.is_finite() && *d > 0.0)
            .or_else(|| resolve_face_depth(existing));
        match existing_depth {
            Some(ed) if ed + 1e-4 >= required_depth => {}
            _ => return false,
        }
        let existing_tool = job
            .placement
            .get(existing.id.as_str())
            .and_then(|pl| job.tool_for(Some(pl.tool)))
            .or_else(|| job.tool_for(existing.tool));
        let non_flat = existing_tool.is_some_and(|t| {
            !matches!(
                crate::cmd::cam_field::Tip::of(&t.tool),
                crate::cmd::cam_field::Tip::Flat
            )
        });
        // R25-P0-04: Require swept physical floor verification on ALL non-flat, rotary, AND keep-out
        // setups against the REQUIRED setup footprint derived from `job` (never `op_ran.segments`!).
        if non_flat || job.is_rotary() || !job.setup.keepouts.is_empty() {
            let Some(op_ran) = existing_op else {
                return false;
            };
            let Some(tool_ran) = existing_tool else {
                return false;
            };
            let r = tool_ran.tool.radius();
            if !r.is_finite() || r <= 0.0 || op_ran.segments.is_empty() {
                return false;
            }
            let check_region = required_face_region(job, candidate.setup, is_setup_view);
            let highest = if let Some(ls) = live_stock {
                ls.highest_surface_in(&check_region)
            } else {
                let tip = crate::cmd::cam_field::Tip::of(&tool_ran.tool);
                let mut probe = StockModel::blank_of(job, a);
                probe.cut_operation(&op_ran.segments, r, tip);
                probe.highest_surface_in(&check_region)
            };
            // `highest_surface_in` returns Z (negative down from 0), so cut depth = `-highest`.
            if !highest.is_finite() || (-highest) + FACE_RESIDUAL_TOL_MM < required_depth {
                return false;
            }
        }
    }
    let depth_bearing = matches!(
        kind.as_str(),
        "pocket" | "drill" | "bore" | "contour" | "adaptive" | "trace" | "face" | "rest"
    );
    if depth_bearing && let Some(cd) = candidate.depth {
        let effective_ed = existing.depth.or_else(|| {
            job.operations
                .iter()
                .find(|op| op.id == existing.id)
                .map(|op| -op.min_z())
                .filter(|d| d.is_finite())
        });
        // R16-P0-05: For through-cuts (`cd >= stock_z - 1e-3`), require physical breakthrough within
        // numerical epsilon `1e-4 mm` so a 9.96 mm drill NEVER marks a 10.00 mm through-drill present!
        let stock_z = job.stock_envelope()[2];
        let is_through = stock_z > 1e-4 && cd >= stock_z - 1e-3;
        let depth_tol = if is_through { 1e-4 } else { 0.05 };
        match effective_ed {
            Some(ed) if ed + depth_tol >= cd => {}
            _ => return false,
        }
    }
    // R14-P0-06 & R15-P1-01: Physical tab retained-material mask containment — every bridge left
    // standing by `existing` must lie physically inside the bridges permitted by `candidate`!
    if kind == "contour" {
        let exist_tabs = existing
            .tabs
            .as_ref()
            .filter(|t| t.count > 0 && t.width > 1e-4 && t.height > 1e-4);
        let cand_tabs = candidate
            .tabs
            .as_ref()
            .filter(|t| t.count > 0 && t.width > 1e-4 && t.height > 1e-4);
        match (exist_tabs, cand_tabs) {
            (Some(_), None) => return false,
            (Some(et), Some(ct)) => {
                if !tabs_mask_contained(job, candidate, et, ct) {
                    return false;
                }
            }
            (None, _) => {}
        }
    }
    true
}

/// R17-P1-02: Single authoritative exact geometry identity predicate shared by `spec_covered_by`,
/// `pinned_for_stage`, `keep_mounted`, and `propose_auto_deburr` so 0.10 mm quantized `op_key`
/// buckets are NEVER treated as geometric equality on sub-0.10 mm displaced polygons/holes/paths!
pub(crate) fn specs_geometry_equal(a: &CamOperation, b: &CamOperation) -> bool {
    if a.member_faces != b.member_faces
        || ((a.op.eq_ignore_ascii_case("rest") || b.op.eq_ignore_ascii_case("rest")) && (a.tool, a.reference_tool) != (b.tool, b.reference_tool))
    {
        return false;
    }
    let a_col = a.region.as_ref().is_some_and(|r| r.column);
    let b_col = b.region.as_ref().is_some_and(|r| r.column);
    if a_col != b_col {
        return false;
    }
    let a_poly = a.region.as_ref().map_or(&[][..], |r| r.polygon.as_slice());
    let b_poly = b.region.as_ref().map_or(&[][..], |r| r.polygon.as_slice());
    if (!a_poly.is_empty() || !b_poly.is_empty()) && !exact_polygons_match(a_poly, b_poly, 1e-3) {
        return false;
    }
    if (!a.holes.is_empty() || !b.holes.is_empty()) && !exact_holes_match(&a.holes, &b.holes, 1e-3) {
        return false;
    }
    if (!a.path.is_empty() || !b.path.is_empty()) && !exact_paths_match(&a.path, &b.path, 1e-3) {
        return false;
    }
    true
}

fn pinned_for_stage(job: &CamJob, spec: &CamOperation, stage: PinStage) -> Option<i64> {
    let key = op_key_for(job, spec);
    job.setup
        .operations
        .iter()
        .find(|o| {
            !job.declined_ids.contains(&o.id)
                && op_key_for(job, o) == key
                && specs_geometry_equal(spec, o)
                && o.tool_source == "operator"
                && match stage {
                    PinStage::Any => true,
                    PinStage::Rough => !is_finish_spec(o),
                    PinStage::Finish => is_finish_spec(o),
                }
        })
        .and_then(|o| o.tool)
        .filter(|slot| job.tools.iter().any(|t| t.number == *slot))
}

fn pinned(job: &CamJob, spec: &CamOperation) -> Option<i64> {
    pinned_for_stage(job, spec, PinStage::Any)
}

/// `proposed` unless the job already holds an active (non-declined) operation that satisfies this
/// feature (including wall allowance, hole group coordinates, and effective depth coverage).
fn state_of(job: &CamJob, spec: &CamOperation) -> &'static str {
    state_of_with_stock(job, spec, None, false)
}

fn state_of_with_stock(
    job: &CamJob,
    spec: &CamOperation,
    live_stock: Option<&StockModel>,
    is_setup_view: bool,
) -> &'static str {
    if job
        .setup
        .operations
        .iter()
        .any(|o| !job.declined_ids.contains(&o.id) && spec_covered_by_with_stock(job, spec, o, live_stock, is_setup_view))
    {
        "present"
    } else {
        "proposed"
    }
}

#[cfg(test)]
pub(crate) fn cached_outline_is_tabless(plan: &Plan, op_id: &str) -> Option<bool> {
    plan.ops.iter().find(|o| o.spec.id == op_id).and_then(|o| match &o.target {
        Target::Outline { tabs: None, .. } => Some(true),
        Target::Outline { tabs: Some(t), .. } => Some(t.count == 0 || t.width <= 0.0),
        _ => None,
    })
}

/// R27-P2-02: Verify `cached_outline_is_tabless` distinguishes a tabbed outline ID and a tabless
/// outline ID inside the SAME `Plan` (never blindly inspecting only the first `Target::Outline`!).
#[cfg(test)]
pub(crate) fn assert_two_outline_tabless_lookup(template: &Plan) {
    let base_op = template.ops.iter().find(|o| matches!(o.target, Target::Outline { .. })).expect("template outline op");
    let mut tabbed = base_op.clone();
    tabbed.spec.id = "outline-tabbed".to_string();
    if let Target::Outline { ref mut tabs, .. } = tabbed.target {
        *tabs = Some(solidcraft_doc::cam::CamTabs { count: 4, width: 4.0, height: 1.5, start_deg: 0.0 });
    }
    let mut tabless = base_op.clone();
    tabless.spec.id = "outline-tabless".to_string();
    if let Target::Outline { ref mut tabs, .. } = tabless.target {
        *tabs = None;
    }
    let mut two = template.clone();
    two.ops = vec![tabbed, tabless];
    assert_eq!(cached_outline_is_tabless(&two, "outline-tabbed"), Some(false));
    assert_eq!(cached_outline_is_tabless(&two, "outline-tabless"), Some(true));
    assert_eq!(cached_outline_is_tabless(&two, "missing-outline"), None);
}

#[cfg(test)]
pub(crate) fn state_of_for_test(job: &CamJob, spec: &CamOperation) -> &'static str {
    state_of(job, spec)
}

/// **The operation that already covers this feature**, when the job holds one: the job's own id
/// for it, which for an operation the operator added by hand is his name and not the plan's.
fn covered_by(job: &CamJob, spec: &CamOperation) -> Option<String> {
    job.setup
        .operations
        .iter()
        .find(|o| !job.declined_ids.contains(&o.id) && spec_covered_by(job, spec, o))
        .map(|o| o.id.clone())
}

/// What makes two operations "the same feature": the **setup** it runs in, the kind, the **face** it
/// cuts, the loops it names and the hole size it filters by. The depth is deliberately not part of
/// it: an operation on this feature — at whatever depth an operator typed — means the feature is
/// already spoken for, and proposing it twice would cut it twice.
///
/// The setup is part of the key because a two-sided job cuts the same part twice: the outline on
/// side A and the outline on the flipped blank are the same loop numbers at different depths on
/// different surfaces, and without the setup the second would read as "already in the job" — the
/// operator could never plan the release cut the first setup's advisory tells him to make. The face
/// is part of it because a level pocket names no loop: two of them on two different shelves are the
/// same `pocket` with no loops, and without the face the second would read as "already in the job".
/// Canonical quantized closed-loop signature normalized across cyclic vertex shifts and
/// forward/reverse winding, distinguishing reflected/rotated shapes with identical area/bbox.
fn canonical_rim_signature(rim: &[[f64; 2]]) -> String {
    if rim.is_empty() {
        return String::new();
    }
    let mut pts: Vec<(i64, i64)> = rim
        .iter()
        .map(|p| ((p[0] * 10.0).round() as i64, (p[1] * 10.0).round() as i64))
        .collect();
    // Deduplicate adjacent identical quantized vertices and closing duplicate.
    pts.dedup();
    if pts.len() > 1 && pts.first() == pts.last() {
        pts.pop();
    }
    if pts.is_empty() {
        return String::new();
    }
    // Linear-time Booth minimal cyclic rotation (O(N), zero quadratic copying).
    let best_cyclic = |seq: &[(i64, i64)]| -> Vec<(i64, i64)> {
        let n = seq.len();
        if n <= 1 {
            return seq.to_vec();
        }
        let mut f = vec![usize::MAX; 2 * n];
        let mut k = 0usize;
        for j in 1..(2 * n) {
            let sj = seq[j % n];
            let mut i = f[j - k - 1];
            while i != usize::MAX && sj != seq[(k + i + 1) % n] {
                if sj < seq[(k + i + 1) % n] {
                    k = j - i - 1;
                }
                i = f[i];
            }
            if sj != seq[(k + i.wrapping_add(1)) % n] {
                if sj < seq[k % n] {
                    k = j;
                }
                f[j - k] = usize::MAX;
            } else {
                f[j - k] = i.wrapping_add(1);
            }
        }
        let start = k % n;
        let mut rot = Vec::with_capacity(n);
        rot.extend_from_slice(&seq[start..]);
        rot.extend_from_slice(&seq[..start]);
        rot
    };
    let fwd = best_cyclic(&pts);
    let mut rev_pts = pts;
    rev_pts.reverse();
    let rev = best_cyclic(&rev_pts);
    let chosen = if fwd <= rev { fwd } else { rev };
    let mut out = String::new();
    for (k, (x, y)) in chosen.iter().enumerate() {
        if k > 0 {
            out.push('|');
        }
        out.push_str(&format!("{x},{y}"));
    }
    out
}

pub(crate) fn op_key(spec: &CamOperation) -> (u8, String, Option<u64>, Vec<u64>, String) {
    // **The form of the region is part of the feature.** A `contour` round the part's own ring and a
    // `contour` round the whole face both name no loops, and they are not the same cut: without a
    // word for the silhouette here, accepting a release row would tell the planner the face was
    // already covered.
    let form = spec.region.as_ref().map_or_else(String::new, |r| {
        if r.silhouette {
            "silhouette".to_string()
        } else if let Some(sk) = r.sketch {
            format!("sketch={sk}")
        } else if !r.polygon.is_empty() {
            format!("polygon={}", canonical_rim_signature(&r.polygon))
        } else {
            "loops".to_string()
        }
    });
    let holes_sig = if !spec.holes.is_empty() {
        let mut pts: Vec<(i64, i64, i64)> = spec
            .holes
            .iter()
            .map(|h| {
                (
                    (h.at[0] * 100.0).round() as i64,
                    (h.at[1] * 100.0).round() as i64,
                    (h.diameter * 1000.0).round() as i64,
                )
            })
            .collect();
        pts.sort_unstable();
        let mut s = String::from(":holes=");
        for (k, (x, y, d)) in pts.iter().enumerate() {
            if k > 0 {
                s.push(';');
            }
            s.push_str(&format!("{x},{y},{d}"));
        }
        s
    } else {
        String::new()
    };
    let op_lc = spec.op.trim().to_ascii_lowercase();
    let side_sig = match op_lc.as_str() {
        "contour" => format!(
            ":side={}",
            spec.side
                .as_deref()
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "implicit".to_string())
        ),
        "trace" => format!(
            ":side={}",
            spec.side
                .as_deref()
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "on".to_string())
        ),
        _ => String::new(),
    };
    let members = if spec.member_faces.is_empty() { String::new() } else { format!(":members={:?}", spec.member_faces) };
    let rest_tools = if op_lc == "rest" { format!(":rest={:?}/{:?}", spec.tool, spec.reference_tool) } else { String::new() };
    let col_sig = if spec.region.as_ref().is_some_and(|r| r.column) { ":col=1" } else { "" };
    let path_sig = if !spec.path.is_empty() {
        let mut s = String::from(":path=");
        for (k, seg) in spec.path.iter().enumerate() {
            if k > 0 {
                s.push(';');
            }
            match seg {
                solidcraft_doc::cam::CamPathPiece::Line { from, to } => {
                    s.push_str(&format!("L:{:.3},{:.3}->{:.3},{:.3}", from[0], from[1], to[0], to[1]));
                }
                solidcraft_doc::cam::CamPathPiece::Arc { centre, radius, start_deg, sweep_deg } => {
                    s.push_str(&format!(
                        "A:{:.3},{:.3},r{:.3},s{:.2},w{:.2}",
                        centre[0], centre[1], radius, start_deg, sweep_deg
                    ));
                }
            }
        }
        s
    } else {
        String::new()
    };
    (
        spec.setup,
        op_lc,
        spec.face,
        spec.region.as_ref().map(|r| r.loops.clone()).unwrap_or_default(),
        format!(
            "{}{form}{members}{rest_tools}{col_sig}{side_sig}{holes_sig}{path_sig}{}{}",
            spec.hole_diameter.map_or_else(String::new, |d| format!("{d:.4}")),
            if !spec.edge_targets.is_empty() {
                let mut sigs: Vec<String> = spec
                    .edge_targets
                    .iter()
                    .map(|t| {
                        let rim_sig = canonical_rim_signature(&t.rim);
                        format!(
                            "{}:{:.1},{:.1},{:.1},{:.0},{:.1}:{rim_sig}",
                            u8::from(t.is_hole),
                            t.above,
                            t.centroid[0],
                            t.centroid[1],
                            t.area_mm2,
                            t.perimeter_mm,
                        )
                    })
                    .collect();
                sigs.sort();
                format!(":targets={}", sigs.join(";"))
            } else if spec.edges.is_empty() {
                String::new()
            } else {
                format!(":edges={}", spec.edges.join(","))
            },
            spec.width.map_or_else(String::new, |w| format!(":w={w:.4}")),
        ),
    )
}

/// Why a hole has no bit, in the drill card's own words: the nearest sizes, and the cutters that
/// would bore it instead.
///
/// Two cases, and they are different advice:
///
/// * the library holds a bit of the hole's size that is simply **not mounted** — the cheapest fix
///   there is, so it is named by its library id with what mounting it costs (a pocket has to go);
/// * the library has **no** bit of that size at all, and no cutter in the rack is smaller than
///   the hole either — so nothing mounted can bore it, and the sentence says what to buy.
///
/// A hole a mounted **mill** can bore never reaches this function: `bore_candidates` offers that
/// mill and the planner decides, so the row is written instead of a refusal.
fn no_bit_why(job: &CamJob, hole: &Hole) -> String {
    let nearest = nearest_drills(job, hole.diameter, 0, 2);
    let unmounted = crate::tool_library::library().ok().and_then(|lib| {
        lib.tools
            .iter()
            .filter(|t| t.kind == crate::tool_library::ToolKind::Drill)
            .filter(|t| !job.tools.iter().any(|m| m.library.as_deref() == Some(t.id.as_str())))
            .filter_map(|t| t.diameter.map(|d| (d, t)))
            .find(|(d, _)| bit_matches(*d, hole.diameter))
            .map(|(_, t)| (t.id.clone(), t.name.clone()))
    });
    let bore = job
        .tools
        .iter()
        .filter(|t| t.tool.kind != cam_core::ToolType::Drill && t.tool.diameter < hole.diameter - 1e-9)
        .max_by(|a, b| a.tool.diameter.total_cmp(&b.tool.diameter));
    if let Some((id, name)) = unmounted {
        if !may_load(job, &id) {
            // The library's bit is not a cutter this machine may carry: the plan does not propose
            // it, and saying it does would be the same lie in words that the phantom `M6` was in
            // tool numbers (t_5bcc74fd).
            let cost = match bore {
                Some(t) => format!(
                    "boring it with T{} ({}) instead, which is the alternative the plan would take if the bit stayed \
                     unloaded",
                    t.number,
                    dia_text(t.tool.diameter)
                ),
                None => "mounting a cutter small enough to bore it, with `cam.tools.set`".to_string(),
            };
            return format!(
                "no bit in the rack is within {DRILL_MATCH_MM} mm of it: the library's own `{id}` ({name}) is, but this \
                 job's `loadable` list does not name it — and a plan never mounts a cutter the operator did not declare, \
                 because the rack is what the machine really carries. Name it there (`cam.job.create {{loadable: \
                 [\"{id}\"]}}`) or set it in the rack with `cam.tools.set`, or {cost}"
            );
        }
        let cost = match bore {
            Some(t) => format!(
                "it costs the pocket that holds T{} ({}), which is the one the plan uses least; boring it with that cutter instead would be the alternative",
                t.number,
                dia_text(t.tool.diameter)
            ),
            None => "it costs one of the pockets the plan names above".to_string(),
        };
        return format!(
            "no bit in the rack is within {DRILL_MATCH_MM} mm of it, but the library holds one that is — `{id}` ({name}) — so it can be drilled rather than bored: the plan proposes loading it (`needs_loading`) and `cam.plan.accept` mounts it; by hand it is `cam.tools.set`, {cost}"
        );
    }
    format!(
        "no bit in the library is within {DRILL_MATCH_MM} mm of it (nearest {nearest}), and no cutter in the rack is smaller than the hole, so it cannot be bored either: **this is a library gap, not a rack the operator can fill** — add a {} bit to the library, or a flat cutter of {} or smaller, then plan again",
        dia_text(hole.diameter),
        dia_word((hole.diameter - 0.1).max(0.0))
    )
}

/// Whether the part has to be released from the blank: material around it, or material under it.
fn faces_out_of_the_part(job: &CamJob) -> bool {
    let around = job.stock.size[0] - job.part_size[0] > 0.5 || job.stock.size[1] - job.part_size[1] > 0.5;
    let under = job.setup.stock.part_offset[2] > 0.5;
    around || under
}

/// One depth read under a feature: the void the feature is, and how far down it goes.
fn feature_floor(surface: &PartSurface, job: &CamJob, centre: P2, radius: f64) -> Option<Floor> {
    let face_z = job.face_z;
    if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
        for f in [0.0, 0.5, 0.9, 1.02, 1.05, 1.2, 1.5, 2.0] {
            let at = P2::new(centre.x + f * radius.max(0.05), centre.y);
            eprintln!("  feature_floor r={f:.2} at ({:.2},{:.2}) span={:?}", at.x, at.y, surface.material_below(at, face_z + 1e-6));
        }
    }
    // Just above the face, so the face's own triangles count as the ray's entry into the material.
    // Starting below it loses the top surface, and a ray that only ever meets a down-facing
    // triangle reads as "no material" — which is how every hole on a plate came out as "no floor".
    let above = face_z + 1e-6;
    if let Some((top, bottom)) = surface.material_below(centre, above) {
        // **The depth a row commands is measured from the blank's top, not from the face.** The
        // surfaces here are in the stock frame and every other branch of this function returns
        // the stock-frame depth (`-bottom`, the blank's own size), so a floor at z = −6.50 mm is
        // 6.50 mm deep, not 6.00. Measuring from `face_z` instead cost the E13g face 26 rehearsal
        // exactly the facing allowance: its four Ø2.5 mm holes have their floor 6.00 mm below the
        // faced surface, the plan drilled them 6.00 mm from the blank's top — 0.50 mm shallow —
        // and `cam.verify` reported 0.50 mm of the part's own material standing in each of them
        // (t_27674feb). A face at z = 0 is unchanged by this: only a job that faces first has an
        // allowance to lose.
        let depth = -top;
        if depth > 1e-3 {
            // The feature is a void with material under it: that material's top is the floor.
            return Some(Floor { depth, through: false });
        }
        // The loop encloses material with no void under the mouth: cut it down to that material's
        // own floor.
        let depth = -bottom;
        return (depth > 1e-3).then_some(Floor { depth, through: true });
    }
    // No material at all at the centre: the feature opens out of the part. **The material the cut
    // passes is then the wall's own thickness**, read just outside the rim: a ray down the middle
    // of a hole that opens into a cavity sees none of the 9 mm of wall it goes through, and the
    // E13g ring openings and centre bore were both measured as the whole blank because of it. A
    // rim with no material under it either is a hole clean through the blank, and then the blank's
    // floor is the answer (`through_depth` lands exactly on the table).
    if let Some(bottom) = wall_underside(surface, face_z, centre, radius) {
        let depth = -bottom;
        if depth > 1e-3 {
            return Some(Floor { depth, through: true });
        }
    }
    let depth = job.stock.size[2];
    (depth > 1e-3).then_some(Floor { depth, through: true })
}

/// **What the part keeps under a loop's mouth**: the reading a through classification needs and a
/// ray down the loop's centre cannot supply.
#[derive(Clone, Copy, Debug)]
enum Mouth {
    /// Nothing of the part stands anywhere in the mouth: a hole right through it, and a row over it
    /// cuts a *column* rather than a wall.
    Clear,
    /// The part stands inside the mouth; the highest ground it keeps, z in the stock frame.
    Floor(f64),
    /// No reading this can stand behind — the caller keeps the centre ray's own answer.
    Unread,
}

/// **Adjudicate a through reading of the face loop `ring` against the part's own triangles**
/// (t_468871db).
///
/// `feature_floor` decides "no floor of its own" from a ray down the loop's centre and a few just
/// outside its rim. A mouth that spans a step, or that has a bore through the middle of its floor,
/// is empty under the centre and holds material everywhere round it: the centre ray calls the loop
/// a hole right through the part, the row is priced at the part's underside, and `cam.verify` —
/// which reads the whole map rather than one column — charges every move of that pass as a gouge
/// into the ground the loop keeps. Making that row acceptable by marking its region a *column*
/// (`cam.plan.accept`'s flute rule forgives a proven column) then ships the gouge: that is exactly
/// what the E13g lid's carried side B did, with every failure on the finishing pass of the one row.
///
/// So the reading that matters is the tree's own answer to "is anything of the part inside this
/// loop": [`PartSurface::material_in`] certifies every through opening the plan proposes
/// ([`ThroughOpen`]), so the same reading decides here. Nothing inside means a column, with the
/// flag written the way [`Target::Through`] writes it; anything inside means a pocket, whose single
/// depth has to stop on the highest ground the mouth keeps — the seat, not the underside.
///
/// **What this reading does not do:** it prices the row at the highest ground the mouth keeps,
/// which is the safe half of the answer — the seat is never cut — but where that seat is smaller
/// than the mouth, the ring of material between the seat and the wall is left standing, and the
/// check reports it as missed material rather than as a failure. Clearing that ring without cutting
/// the seat needs a mouth clipped to exclude it (or the seat given a level row of its own); until
/// then the row is conservative on purpose.
fn mouth_truth(surface: &PartSurface, ring: &[P2], face_z: f64) -> Mouth {
    // Escape hatch, in the tree's own idiom (`SC_CAM_LEVEL_KEEP`, `SC_CAM_POCKET_DEBUG`), so a
    // pinned program can be measured with and without this reading from one build.
    if std::env::var_os("SC_CAM_NO_MOUTH_FLOOR").is_some() {
        return Mouth::Unread;
    }
    if surface.material_in(ring).is_none() {
        return Mouth::Clear;
    }
    match surface.floor_in(ring, face_z) {
        Some(z) => Mouth::Floor(z),
        None => Mouth::Unread,
    }
}

/// **The ground the design keeps under a countersink's cone**, mm below the machined face —
/// `None` when the mouth opens straight into the bore it was cut for (t_1476cc81).
///
/// A countersink's orbit is priced from the face's mouth ring: a lap's flank stands on the design's
/// wall and its tip stops where that wall ends, on the radius of the bore under it. That is the
/// whole story for a mouth on the open face, whose neck *is* a bore. It is not the story for a mouth
/// that opens **inside a recess** — the board bracket's countersink sits on its Ø9.4 counterbore's
/// mouth, and the reproducer's plate repeats that shape — because there are then two floors: the
/// face's mouth ring and the recess floor standing under the cone. Priced from the ring alone the
/// laps dive to the cone's own foot, through the recess floor and into ground the design keeps,
/// and `cam.verify` charges the whole annulus as a gouge.
///
/// The reading is the one the neck's own floor already trusts ([`mouth_truth`]): a ring just inside
/// the neck's radius, so nothing of the recess's wall is read as material standing in the mouth. An
/// open mouth reads `Mouth::Clear` — the bore's column is air — and no floor is claimed.
fn ground_under_neck(surface: &PartSurface, job: &CamJob, centre: P2, neck_r: f64) -> Option<f64> {
    // Escape hatch in the tree's own idiom, so a pinned program can be measured with and without
    // this reading from one build (t_1476cc81: with it off, this fixture plans the chamfer row and
    // `cam.verify` charges the recess floor as gouged).
    if std::env::var_os("SC_CAM_NO_RECESS_FLOOR").is_some() {
        return None;
    }
    const RING: usize = 656;
    let radius = neck_r * 0.98;
    if !(radius > 1e-6) {
        return None;
    }
    let ring: Vec<P2> = (0..RING)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / RING as f64;
            P2::new(centre.x + radius * a.cos(), centre.y + radius * a.sin())
        })
        .collect();
    match mouth_truth(surface, &ring, job.face_z) {
        // `floor_in` answers z in the stock frame, whose zero is the blank's top; a depth is
        // measured from that same top, as every other floor in this file is.
        Mouth::Floor(z) => {
            let depth = -z;
            (depth > 1e-3).then_some(depth)
        }
        _ => None,
    }
}

/// **The underside of the material a mouth passes when it opens into a void**, mm in the stock
/// frame: the wall's own thickness, read just outside the rim.
///
/// A ray down the middle of a hole that opens into a cavity meets no material at all: the E13g
/// ring openings are 9.0 mm of wall over a void, and the centre bore 16.3 mm of wall under a
/// shelf, so "nothing in the column" is not "nothing to cut". Eight probes `1.05 ×` the radius
/// out — the ring the cutter's own wall runs in — answer the span the cut goes through. A probe
/// whose material does not start at the mouth's own surface (a step, a neighbouring hole, the
/// part's edge) is skipped; the **deepest** underside among those that do is the worst case for
/// the flutes and never leaves material standing. `None` when no probe finds a wall at the mouth,
/// which is a hole clean through the blank.
fn wall_underside(surface: &PartSurface, face_z: f64, centre: P2, radius: f64) -> Option<f64> {
    const AROUND: [(f64, f64); 8] = [
        (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0),
        (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7),
    ];
    let r = (radius * 1.05).max(0.05);
    let above = face_z + 1e-6;
    let mut deepest: Option<f64> = None;
    for (dx, dy) in AROUND {
        let at = P2::new(centre.x + dx * r, centre.y + dy * r);
        let Some((top, bottom)) = surface.material_below(at, above) else { continue };
        if !bottom.is_finite() || (top - face_z).abs() > 1.0 {
            continue;
        }
        deepest = Some(deepest.map_or(bottom, |d: f64| d.min(bottom)));
    }
    deepest
}

/// How deep the part's own material reaches along an outline loop, mm below the face, **as 96
/// samples of the loop can see it**.
///
/// The loop is the part's edge *at the face*. Sampling the surface at its own points (nudged a
/// fraction of the way toward its middle, so the ray lands on the wall rather than on the
/// mathematical edge) gives the underside a release cut has to meet. The **shallowest** sample
/// wins: a single-depth contour has to stay above the part's underside everywhere along the loop,
/// or it cuts below the part at the first place the floor steps up. Where the underside steps
/// deeper the pass leaves a step, and finishing that is a second operation — the plan says so.
///
/// **This is a sampling, not the rule.** 96 points of a 500 mm loop are one point every 5 mm, and
/// the five outward offsets only see the swath at those points, so a step narrower than the stride
/// between them is invisible here: on the pinned E13g face 26 this answers 24.90 mm while the part's
/// floor under the loop stands at z = -4.15 mm, and 24.90 is the *deepest* the underside goes, not
/// the shallowest. The depth a row may actually ask for is the acceptance path's own reading of the
/// whole loop ([`contour_step_ceiling`], which is `contour_depth_refusal`'s reader); this number is
/// only what the row starts from, and what it proposes when no step caps it.
/// `None` when the loop encloses nothing the surface can see.
fn outline_floor(surface: &PartSurface, job: &CamJob, points: &[P2]) -> Option<f64> {
    if points.len() < 3 {
        return None;
    }
    let n = points.len() as f64;
    let centre = P2::new(points.iter().map(|p| p.x).sum::<f64>() / n, points.iter().map(|p| p.y).sum::<f64>() / n);
    let above = job.face_z + 1e-6;
    let step = (points.len() / 96).max(1);
    let mut shallowest: Option<f64> = None;
    // A release cut runs the cutter's *edge* outside the loop, so the floor that matters is not
    // only the loop's own wall: a flange standing 1 mm outside it, shallower than the wall, is
    // what the side of the cutter hits first. Sample outward as far as the widest mounted mill
    // could reach (Ø6 → 3 mm, plus a margin) and take the shallowest floor anywhere in the swath.
    let reach = [0.0, 0.5, 1.6, 3.0, 5.0];
    for p in points.iter().step_by(step) {
        let inward = *p + (centre - *p) * 0.002;
        let out = *p - centre;
        let len = (out.x * out.x + out.y * out.y).sqrt();
        for at in reach
            .iter()
            .map(|d| (if len > 1e-9 { *p + out * (*d / len) } else { *p }, *d))
            .chain(std::iter::once((inward, 0.0)))
        {
            let (at, d) = at;
            if let Some((top, bottom)) = surface.material_below(at, above) {
                // On the loop itself the cut meets the wall, and its floor is the wall's own
                // underside. Outside it the cut meets whatever ledge the face steps down to: the
                // depth that matters there is the **top** of that ledge, because cutting past it
                // is cutting into the part beside the outline — the gouge `cam.verify` found at
                // 13.7 mm. A ledge level with the face means the loop is not an outer edge at all.
                let depth = if d > 0.0 {
                    if top < above - 1e-6 {
                        job.face_z - top
                    } else {
                        continue;
                    }
                } else if bottom.is_finite() && bottom < above {
                    job.face_z - bottom
                } else {
                    continue;
                };
                if depth > 0.0 {
                    shallowest = Some(shallowest.map_or(depth, |d: f64| d.min(depth)));
                }
            }
        }
    }
    shallowest
}

/// The part's own surface, in the job's stock frame: what a vertical ray meets on its way down.
pub(crate) struct PartSurface {
    triangles: Vec<[[f64; 3]; 3]>,
    /// The chord tolerance the triangles were tessellated at, mm: the most a triangle's own edge can
    /// stand inside the surface it replaces. It is what [`PartSurface::material_in`] has to forgive
    /// before it may call anything material, because the loop it tests was meshed by a *different*
    /// face and the two do not agree to the last micron.
    tol: f64,
}

impl PartSurface {
    /// Veto any roof above an otherwise eligible planar patch. Use the same
    /// open-interior test as attachment, so a vertical wall on the rim is fine.
    pub(crate) fn over_floor(&self, face: &FaceArea) -> bool {
        self.triangles.iter().any(|t| {
            if t.iter().all(|p| p[2] <= face.z + crate::cmd::cam::plan::FLOOR_EPS) {
                return false;
            }
            let [a, b, c] = t.map(|p| [p[0], p[1]]);
            // Above an exposed up-facing floor, any obstructing solid
            // must first present an underside. Top caps and upright walls
            // can overlap the neighbouring rim just from chord error.
            let nz = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            nz < -1e-10 && crate::cmd::cam::job::tri_overlaps_region_interior_f64(a, b, c, &face.region)
        })
    }

    /// The part as a setup sees it: the body the setup's operations are planned against — the
    /// world's copy for side A, the turned-over part for side B — read into the job's own frame.
    /// Reading the *job's* body for a side-B plan would give the floors of the face that is now
    /// underneath, which is every depth wrong in the same direction.
    fn of(s: &Session, job: &CamJob, setup_body: Option<&solidcraft_doc::ModelBody>) -> std::result::Result<Self, String> {
        let state = s.world_state().map_err(|e| e.to_string())?;
        let world = state.bodies.iter().find(|b| b.name == job.body);
        let body = match setup_body {
            Some(body) => body,
            None => world.ok_or_else(|| format!("there is no body named `{}`", job.body))?,
        };
        Self::of_body(body, job)
    }

    /// The same surface read off one body, for callers that already hold the body the setup
    /// machines and have no session in hand: [`take_target`] advancing the stock model row by row,
    /// and [`level_region`] deciding which of a level's inner loops are holes and which are
    /// islands. Tessellating costs, so this is asked only where a level is planned.
    pub(crate) fn of_body(body: &solidcraft_doc::ModelBody, job: &CamJob) -> std::result::Result<Self, String> {
        let size = body.body.size();
        let tol = (size * 2e-3).clamp(0.01, 0.25);
        let mesh = body
            .body
            .mesh(&solidcraft_kernel::MeshTolerance::chord(tol))
            .map_err(|e| format!("the body could not be triangulated: {e:?}"))?;
        Self::from_mesh(&mesh, job, tol)
    }

    pub(crate) fn from_mesh(mesh: &solidcraft_geom::Mesh, job: &CamJob, tol: f64) -> std::result::Result<Self, String> {
        let centre = job.frame.centre;
        let top = job.frame.top;
        let mut triangles: Vec<[[f64; 3]; 3]> = Vec::with_capacity(mesh.triangles.len());
        for t in &mesh.triangles {
            let (Some(a), Some(b), Some(c)) =
                (mesh.positions.get(t[0] as usize), mesh.positions.get(t[1] as usize), mesh.positions.get(t[2] as usize))
            else {
                continue;
            };
            let put = |p: &Vec3| [p.x - centre.x, p.y - centre.y, p.z - top];
            triangles.push([put(a), put(b), put(c)]);
        }
        if triangles.is_empty() {
            return Err("the body has no triangles to read a floor from".to_string());
        }
        Ok(PartSurface { triangles, tol })
    }

    /// The part's own highest point, z in the stock frame: where a ray that has to see *everything*
    /// in a column starts from.
    fn top(&self) -> f64 {
        self.triangles.iter().flat_map(|t| t.iter().map(|p| p[2])).fold(f64::NEG_INFINITY, f64::max)
    }

    /// Whether any up-facing surface of the part stands in the mouth of a loop — above `face_z`,
    /// or **flush with it** and wholly inside the mouth — i.e. whether the mouth is a void or has
    /// a wall in it.
    ///
    /// An up-facing triangle is where a downward ray enters the material (the same reading
    /// [`PartSurface::material_below`] makes). One standing above the level is material the level
    /// does not reach — a boss round a recess's floor, a step inside a counterbore. Sampling points
    /// cannot answer that: a wall can be thinner than any probe ring, and the E13g lid's Ø35 boss
    /// sits in a 0.46 mm gap between the ring of probes and the loop's own wall.
    ///
    /// A surface **flush with the level** is a wall too when it is wholly inside the mouth: the
    /// E13g face 26's Ø66 loop at −8.60 is a 0.2 mm recess round a 249 mm² ring of the part's own
    /// face standing at −8.60, and reading only material *above* the level skipped that ring, bored
    /// the Ø66 circle 0.2 mm into it, and `cam.verify` called the result 129 gouge moves. It has to
    /// be *wholly* inside — all three corners in — or a level's own face would count itself, since
    /// a mesh coarse enough to straddle a hole puts the centres of the rim's triangles inside the
    /// hole's circle. Judged that way, the flush test cannot fire on a genuine hole: no triangle of
    /// the level's face lies wholly within a mouth that is a void.
    ///
    /// The circle is compared against each triangle's own XY centre (for a wall above the level) or
    /// against all three of its corners (for one flush with it). The flush test uses a circle a
    /// tenth smaller: a loop's own vertices sit *on* its radius, so a rim triangle of the level's
    /// face has all three corners exactly on the circle and would otherwise count as material
    /// standing in the mouth — which read the E13g setup-A face's Ø26.6 opening as a wall and took
    /// its pocket off the plan.
    pub(crate) fn stands_above(&self, face_z: f64, centre: P2, radius: f64) -> bool {
        let above = face_z + 1e-3;
        let flush = face_z - 1e-3;
        let r2 = radius * radius;
        let well_inside = radius * 0.9;
        let inside = |p: &[f64; 3]| {
            let x = p[0] - centre.x;
            let y = p[1] - centre.y;
            x * x + y * y <= well_inside * well_inside
        };
        self.triangles.iter().any(|t| {
            let nz = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
            if nz <= 0.0 {
                return false;
            }
            let top = t.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
            if top > above {
                let x = (t[0][0] + t[1][0] + t[2][0]) / 3.0 - centre.x;
                let y = (t[0][1] + t[1][1] + t[2][1]) / 3.0 - centre.y;
                return x * x + y * y <= r2;
            }
            // Flush with the level: material at it, not above it. Wholly inside the mouth, or it
            // is the level's own face round the hole rather than anything standing in the hole.
            top >= flush && t.iter().all(inside)
        })
    }

    /// Exact polygon version of [`stands_above`]: tests whether any up-facing part triangle above
    /// `face_z` actually lies inside `mouth` (rather than merely inside its bounding circle, which
    /// falsely catches surrounding walls around non-circular deeper pockets inside a shallower pocket).
    pub(crate) fn stands_above_in(&self, face_z: f64, mouth: &Region, centre: P2, radius: f64) -> bool {
        let above = face_z + 1e-3;
        let flush = face_z - 1e-3;
        let r2 = radius * radius;
        let eroded_mouth = mouth.inflate(-0.05);
        self.triangles.iter().any(|t| {
            let nz = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
            if nz <= 0.0 {
                return false;
            }
            let top = t.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
            if top > above {
                let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
                let cy = (t[0][1] + t[1][1] + t[2][1]) / 3.0;
                if (cx - centre.x).powi(2) + (cy - centre.y).powi(2) > r2 {
                    return false;
                }
                return if !eroded_mouth.is_empty() {
                    eroded_mouth.contains(P2::new(cx, cy))
                } else {
                    mouth.contains(P2::new(cx, cy))
                };
            }
            if top >= flush && !eroded_mouth.is_empty() {
                return t.iter().all(|p| eroded_mouth.contains(P2::new(p[0], p[1])));
            }
            false
        })
    }

    /// The first material a downward ray meets below `above`, as `(top, bottom)` in the stock frame:
    /// the interval between the surface that enters it and the one that leaves it.
    ///
    /// An up-facing triangle is where a downward ray **enters** the material and a down-facing one
    /// is where it leaves, which is the same reading [`crate::cmd::cam_verify`]'s height map makes
    /// of the same triangles.
    fn material_below(&self, at: P2, above: f64) -> Option<(f64, f64)> {
        let mut hits: Vec<(f64, f64)> = Vec::new();
        for t in &self.triangles {
            let (a, b, c) = (t[0], t[1], t[2]);
            let d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]);
            if d.abs() < 1e-15 {
                continue;
            }
            let l1 = ((b[1] - c[1]) * (at.x - c[0]) + (c[0] - b[0]) * (at.y - c[1])) / d;
            let l2 = ((c[1] - a[1]) * (at.x - c[0]) + (a[0] - c[0]) * (at.y - c[1])) / d;
            let l3 = 1.0 - l1 - l2;
            if l1 < -1e-9 || l2 < -1e-9 || l3 < -1e-9 {
                continue;
            }
            let z = l1 * a[2] + l2 * b[2] + l3 * c[2];
            if z > above + 1e-9 {
                continue;
            }
            let nz = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if nz.abs() < 1e-12 {
                continue;
            }
            hits.push((z, nz));
        }
        if hits.is_empty() {
            return None;
        }
        // Highest first: the ray comes down from the top of the stock.
        hits.sort_by(|x, y| y.0.total_cmp(&x.0));
        let mut entered: Option<f64> = None;
        for (z, nz) in hits {
            if nz > 0.0 {
                if entered.is_none() {
                    entered = Some(z);
                }
            } else if let Some(e) = entered {
                return Some((e, z));
            }
        }
        entered.map(|e| (e, f64::NEG_INFINITY))
    }

    /// Whether material stands over the mouth bounded by `ring`: an up-facing triangle whose three
    /// corners all lie inside the loop, above the level. A roof, not a rim — the rim of an island
    /// sits *outside* the opening it carries, so it does not count, but a plate spanning the opening
    /// does.
    ///
    /// [`Self::stands_above`] cannot answer this for a loop the size of a bore: its search disc is
    /// the loop's own radius, and a Ø26.6 mouth then takes in the shelf around it — including the
    /// part's top — so every bore reads as roofed. Contains each triangle instead.
    fn roofed(&self, ring: &[P2], face_z: f64) -> bool {
        let above = face_z + 1e-3;
        let zone = Region::new(vec![ring.to_vec()]);
        self.triangles.iter().any(|t| {
            let nz = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
            if nz <= 1e-9 {
                return false;
            }
            if t.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max) <= above {
                return false;
            }
            let c = P2::new((t[0][0] + t[1][0] + t[2][0]) / 3.0, (t[0][1] + t[1][1] + t[2][1]) / 3.0);
            zone.contains(c)
        })
    }

    /// **The part itself, standing anywhere in the column a mouth would clear** — as one point of
    /// the part that its own plan view puts inside `ring`.
    ///
    /// A mouth is a hole only if the column under it is *empty at every depth*; anything of the
    /// part projecting into the loop is a wall, a floor, or a roof, and a row that swept the loop
    /// would cut it. Probes cannot answer that: they sample a handful of points, and a body of
    /// substance can stand between them. On the pinned E13g job the shelf's Ø32 loop round the
    /// Ø26.6 spigot has 2.7 mm of spigot wall between the bore's edge and its own, and every probe
    /// (centre, and 0.35 r / 0.70 r on eight rays = 11.2 mm of a 16.00 mm mouth) lands in the bore.
    /// A through row was planned on that loop from **both** setups: it cut the spigot's ring away —
    /// `cam.verify` charging 25 414 gouges to the second setup's program, 366 572 lines deep — and
    /// the same row was posted on the first (t_2d55ef2f). The rule this replaces was "the probes
    /// see air"; the rule here is "nothing of the part stands inside".
    ///
    /// Each triangle is tested against the loop's interior as a **plan-view footprint**: a triangle
    /// standing edge-on (a vertical wall) projects to a line and clears no material out of the
    /// column, so it is skipped; every other one is tested by containment of its own centre and
    /// corners, of the loop's corners in it, and by its edges crossing the loop's.
    ///
    /// The loop is read **eroded by the mesh's own tolerance**, doubled: the wall that bounds a mouth
    /// *is* the loop, corner for corner, but the triangles were meshed by a different face at up to
    /// `tol` of chord error, so a coarse chord can stand twice that far inside a finer loop — 0.228 mm
    /// on the E13g lid's Ø26.6 bore, which read the bore's own bottom rim as material and took the
    /// opening off the plan. A skirt, a web or a plate reaches millimetres; nothing real lives inside
    /// `2 · tol`.
    fn material_in(&self, ring: &[P2]) -> Option<[f64; 3]> {
        let mouth = MouthCore::of(ring, self.tol)?;
        self.triangles.iter().find_map(|t| {
            mouth
                .reach(t)
                .map(|c| [c.x, c.y, (t[0][2] + t[1][2] + t[2][2]) / 3.0])
        })
    }

    /// **The highest ground the part keeps inside a loop's mouth**, z in the stock frame — or `None`
    /// when nothing of the part stands in it.
    ///
    /// This is the reading a *single depth* over a loop needs and a ray down the loop's centre
    /// cannot give. `feature_floor` casts at the centre (and just outside the rim); a mouth that
    /// spans a step, or that has a bore through the middle of its floor, is empty under its centre
    /// and holds material everywhere round it. The centre ray then calls the loop an opening with no
    /// floor of its own, the row is priced at the part's underside, and `cam.verify` — which reads
    /// the whole map rather than one column — charges every move of that pass as a gouge into the
    /// ground the loop holds (t_468871db: every failing finding on one row of the E13g lid's carried
    /// side B, all of them on a seat the design keeps inside the mouth and above the part's
    /// underside).
    ///
    /// The ground is read through [`Self::material_in`]'s own interior — the loop eroded by the
    /// mesh's chord tolerance, so the mouth's own wall is not mistaken for material standing in it —
    /// and only an **up-facing** triangle is a floor: a wall carries no level to stop a cutter on.
    ///
    /// **What a triangle contributes is the highest ground it reaches, not its centroid** (t_e860e321).
    /// A facet that spans a slope — the fan a cone or a dish is meshed into — has its centroid
    /// partway down that slope, and reading one answered a mouth over a 45° countersink with the
    /// wall's midpoint: on the E13g cover lid's six Ø6.6 mouths the plan read "the part puts its
    /// floor 1.03 mm below the top of the blank" where the same triangles, rasterised by
    /// `cam.verify`'s height map, put the surface at 0.51 mm — one surface read twice, 0.53 mm
    /// apart, and the flat pass priced at the lower number gouged the wall on every lap. The
    /// triangle's highest vertex is an upper bound of the floor (a vertex can stand outside the
    /// mouth), and that is the direction to err in: a row priced above the ground the mouth keeps
    /// leaves material standing, where one priced below cuts it.
    fn floor_in(&self, ring: &[P2], face_z: f64) -> Option<f64> {
        let mouth = MouthCore::of(ring, self.tol)?;
        let ceiling = face_z + 1e-3;
        let mut highest = f64::NEG_INFINITY;
        for t in &self.triangles {
            if mouth.reach(t).is_none() {
                continue;
            }
            let nz = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
            if nz <= 0.0 {
                continue;
            }
            let z = t[0][2].max(t[1][2]).max(t[2][2]);
            if z <= ceiling && z > highest {
                highest = z;
            }
        }
        highest.is_finite().then_some(highest)
    }

    /// **The part's own ground inside a loop's mouth, sampled across the whole mouth** — z in the
    /// stock frame: the highest and lowest ground the part keeps in it, and how much of that ground
    /// stands at one height, at the top and at the bottom.
    ///
    /// This is the reading a *single depth* over a loop needs before it may be called a floor.
    /// [`Self::floor_in`] answers "how high does the mouth's ground reach", which is the whole story
    /// for a flat floor and none of it for a cone, a countersink or a moulded dish: those reach the
    /// machined face at their rim and fall away inward, so a depth priced at their highest ground is
    /// no cut at all and a depth priced anywhere lower cuts the wall. On the E13g cover lid's six
    /// Ø6.6 countersinks the plan took the second road — a flat floor 0.53 mm below the machined
    /// face in a 45° funnel — and every move of the finishing ring crossed the wall: 1258 gouges,
    /// nothing posted (t_e860e321). Rays down a grid of the mouth's own interior read the surface
    /// the way a cutter meets it, which is also how `cam.verify`'s height map reads it.
    ///
    /// `None` when the mouth holds too little ground to say anything about (a proven column, a
    /// mouth narrower than the grid).
    fn mouth_bottom(&self, ring: &[P2], face_z: f64) -> Option<MouthBottom> {
        // Fourteen rays across the mouth: a tenth of a millimetre on a Ø6.6 mm mouth, and finer than
        // any level a 2.5D pass can be held to.
        const GRID: usize = 14;
        let mouth = MouthCore::of(ring, self.tol)?;
        let (w, h) = (mouth.x1 - mouth.x0, mouth.y1 - mouth.y0);
        if !(w.is_finite() && h.is_finite()) || w <= 0.0 || h <= 0.0 {
            return None;
        }
        let above = face_z + 1e-6;
        let mut heights: Vec<f64> = Vec::with_capacity(GRID * GRID);
        for j in 0..GRID {
            for i in 0..GRID {
                let at = P2::new(
                    mouth.x0 + (i as f64 + 0.5) * w / GRID as f64,
                    mouth.y0 + (j as f64 + 0.5) * h / GRID as f64,
                );
                if !mouth.core.contains(at) {
                    continue;
                }
                // A ray that answers no material is a void — the bore a countersink opens into.
                let Some((top, _)) = self.material_below(at, above) else { continue };
                if top.is_finite() && top <= face_z + MOUTH_ROOF_MM {
                    heights.push(top);
                }
            }
        }
        if heights.len() < 6 {
            return None;
        }
        let highest = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let lowest = heights.iter().copied().fold(f64::INFINITY, f64::min);
        let at_top = heights.iter().filter(|z| highest - **z <= MOUTH_FLAT_MM).count();
        let at_bottom = heights.iter().filter(|z| **z - lowest <= MOUTH_FLAT_MM).count();
        let n = heights.len() as f64;
        Some(MouthBottom { highest, lowest, top_share: at_top as f64 / n, floor_share: at_bottom as f64 / n })
    }

    /// **Is the ground inside this loop a tapered wall, or a floor?**
    ///
    /// Walk the loop, and at each of a sample of its points step inwards along the loop's own
    /// normal by [`RIM_BAND_MM`] one, two and three times, reading the ground under each step. A
    /// **taper** answers all three and **descends** the deeper the walk goes — the wall of a
    /// countersink, falling away from the rim towards the mouth's foot. A **floor** answers at one
    /// height (or not at all, past the wall's own thickness), and so does a loop whose inward normal
    /// leans over the face beside it.
    ///
    /// The returned number is the wall's rise per millimetre walked inwards, in the same units as
    /// `z` — `1.0` being the forty-five degree countersink of the E13g cover lid (t_6846cc37).
    ///
    /// Two guards keep this from reading a wall that is not there, both measured off the failed
    /// first attempt: a sample that lands on the **face itself** (within [`TAPER_CLEAR_MM`] of it) is
    /// not a wall at all — that is what a plain opening's rim gives, since the loop is a hair inside
    /// the part's own edge — and a ground that holds one height across the walk is a **ledge**, not
    /// a slope (a level's own rim reads so, 20 mm down). Only a walk that clears both is a taper.
    fn tapered_wall_inside(&self, ring: &[P2], face_z: f64) -> Option<f64> {
        if ring.len() < 3 {
            return None;
        }
        let n = ring.len() as f64;
        let centre = P2::new(ring.iter().map(|p| p.x).sum::<f64>() / n, ring.iter().map(|p| p.y).sum::<f64>() / n);
        let above = face_z + 1e-6;
        let step = (ring.len() / 64).max(1);
        let span = RIM_BAND_MM * 2.0;
        let mut slopes: Vec<f64> = Vec::new();
        'sample: for p in ring.iter().step_by(step) {
            let out = *p - centre;
            let len = (out.x * out.x + out.y * out.y).sqrt();
            if len <= 1e-9 {
                continue;
            }
            let inward = P2::new(-out.x / len, -out.y / len);
            let mut tops: [f64; 3] = [f64::NAN; 3];
            for (i, mul) in [1.0, 2.0, 3.0].into_iter().enumerate() {
                let Some((top, _)) = self.material_below(*p + inward * (RIM_BAND_MM * mul), above) else {
                    continue 'sample;
                };
                if !top.is_finite() {
                    continue 'sample;
                }
                if top > face_z - TAPER_CLEAR_MM {
                    // This ray caught the face beside the rim, not the ground inside the mouth.
                    continue 'sample;
                }
                if i > 0 && top >= tops[i - 1] {
                    // No descent: a floor, a ledge, or the wall turning back up.
                    continue 'sample;
                }
                tops[i] = top;
            }
            slopes.push((tops[0] - tops[2]) / span);
        }
        // Half the loop's samples is enough to call it — the rest run into the mouth's own
        // tessellation, where a ray can slip past the wall's silhouette.
        if slopes.len() < 4 || slopes.len() * 2 < ring.len() / step {
            return None;
        }
        slopes.sort_by(|a, b| a.total_cmp(b));
        let slope = slopes[slopes.len() / 2];
        (slope >= TAPER_MIN_SLOPE).then_some(slope)
    }
}

/// **A mouth's interior, prepared for the triangle tests** [`PartSurface::material_in`] and
/// [`PartSurface::floor_in`] both make: the loop eroded by [`MOUTH_INSET_MM`] or by twice the
/// surface's own chord tolerance where that is larger, so the loop's own wall — which *is* the
/// mouth's boundary and shares vertices with it — is not read as material standing inside it.
struct MouthCore {
    core: Region,
    corners: Vec<P2>,
    edges: Vec<(P2, P2)>,
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
}

impl MouthCore {
    fn of(ring: &[P2], tol: f64) -> Option<Self> {
        if ring.len() < 3 {
            return None;
        }
        let core = Region::new(vec![ring.to_vec()]).erode(MOUTH_INSET_MM.max(2.0 * tol));
        if core.is_empty() {
            return None;
        }
        let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for p in ring {
            x0 = x0.min(p.x);
            x1 = x1.max(p.x);
            y0 = y0.min(p.y);
            y1 = y1.max(p.y);
        }
        let corners: Vec<P2> = core.loops().iter().flatten().copied().collect();
        let edges: Vec<(P2, P2)> = core
            .loops()
            .iter()
            .flat_map(|l| (0..l.len()).map(move |i| (l[i], l.get((i + 1) % l.len()).copied().unwrap_or(l[i]))))
            .collect();
        Some(Self { core, corners, edges, x0, x1, y0, y1 })
    }

    /// The triangle's plan-view centre when it reaches into the mouth, `None` when it is edge-on in
    /// plan, outside the loop's own box, or touches nothing but the loop's boundary — the reading
    /// `material_in` documents at length.
    fn reach(&self, t: &[[f64; 3]; 3]) -> Option<P2> {
        // Edge-on in plan: a vertical face clears nothing out of the column it bounds.
        let area2 = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
        if area2.abs() <= 1e-9 {
            return None;
        }
        let tri = [P2::new(t[0][0], t[0][1]), P2::new(t[1][0], t[1][1]), P2::new(t[2][0], t[2][1])];
        let (tx0, tx1) = tri.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.x), b.max(p.x)));
        let (ty0, ty1) = tri.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.y), b.max(p.y)));
        if tx1 <= self.x0 || tx0 >= self.x1 || ty1 <= self.y0 || ty0 >= self.y1 {
            return None;
        }
        let centroid = P2::new((tri[0].x + tri[1].x + tri[2].x) / 3.0, (tri[0].y + tri[1].y + tri[2].y) / 3.0);
        let over = self.core.contains(centroid)
            || tri.iter().any(|p| self.core.contains(*p))
            || self.corners.iter().any(|p| point_in_triangle(*p, &tri))
            || tri
                .iter()
                .enumerate()
                .any(|(i, a)| self.edges.iter().any(|(c, d)| segments_cross(*a, tri[(i + 1) % 3], *c, *d)));
        over.then_some(centroid)
    }
}

/// Whether `p` lies strictly inside the triangle `t`'s plan view: all three edge orientations the
/// same way, with a point on an edge counting as outside — the same reading [`Region::contains`]
/// makes of a point on a loop.
fn point_in_triangle(p: P2, t: &[P2; 3]) -> bool {
    let side = |a: P2, b: P2| (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    let (d0, d1, d2) = (side(t[0], t[1]), side(t[1], t[2]), side(t[2], t[0]));
    (d0 > 1e-12 && d1 > 1e-12 && d2 > 1e-12) || (d0 < -1e-12 && d1 < -1e-12 && d2 < -1e-12)
}

/// Whether the segments `a`–`b` and `c`–`d` cross **properly**: each has its endpoints strictly on
/// opposite sides of the other's line, so the crossing runs *through* both.
///
/// Touching does not count, and neither does overlapping along a shared line. A mouth's loop is the
/// tessellated edge of the wall it bounds, so the rim triangles of the face round it share an edge
/// with the loop — word for word, vertex for vertex — and reading that contact as material in the
/// mouth called every bore in the tessellation roofed. What is material in the column is a triangle
/// that *reaches into* the loop's interior, and that shows as a proper crossing, a vertex inside, or
/// the loop's own vertex inside the triangle.
fn segments_cross(a: P2, b: P2, c: P2, d: P2) -> bool {
    let orient = |p: P2, q: P2, r: P2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2, d3, d4) = (orient(c, d, a), orient(c, d, b), orient(a, b, c), orient(a, b, d));
    ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0)) && d1 != 0.0 && d2 != 0.0 && d3 != 0.0 && d4 != 0.0
}

/// A loop's own centre and the radius that reaches its farthest point: the circle a mouth is
/// spoken about, from the polygon the region holds.
fn loop_circle(points: &[P2]) -> (P2, f64) {
    let n = points.len().max(1) as f64;
    let centre = P2::new(points.iter().map(|p| p.x).sum::<f64>() / n, points.iter().map(|p| p.y).sum::<f64>() / n);
    let radius = points.iter().map(|p| p.dist(centre)).fold(0.0_f64, f64::max);
    (centre, radius)
}

/// **The least a mouth's loop is eroded before anything inside it counts as material**, mm.
///
/// A mouth's loop is the tessellated edge of the wall that bounds it, so the wall's own triangles
/// graze into the loop by the tessellation's chord sagitta. The inset the rule actually uses is
/// twice the surface's own chord tolerance ([`PartSurface::material_in`]), which never comes out
/// below this; the floor is here for a surface built without one (a test).
const MOUTH_INSET_MM: f64 = 0.05;

/// **How far inside a loop's rim the ground is read to tell a floor from a tapered wall**, mm.
///
/// A pocket's rings are laid out a cutter radius inside the loop, so the ground a ring passes over
/// is the ground here: one step in, two steps in, three steps in — the first step clear of the
/// tessellation's own sagitta, the third still on the wall a wider cutter would cut. See
/// [`PartSurface::tapered_wall_inside`].
const RIM_BAND_MM: f64 = 0.334;

/// **How far below the face the ground inside a loop must already be** before a sample counts as
/// standing on a wall rather than on the face beside the rim, mm.
///
/// An opening's loop is a hair inside the part's own edge, so a step inwards can land on the top
/// face itself; nine of ten legitimate openings in the engine's own fixtures read exactly the face
/// level there, and on the failed first attempt at this test they were refused as countersinks.
const TAPER_CLEAR_MM: f64 = 0.187;

/// **The shallowest wall that is a taper and not a floor**, as the tangent of its angle from the
/// bed — twenty degrees. A draft wall under it is one a flat cutter may cross.
const TAPER_MIN_SLOPE: f64 = 0.424;

/// **How far the part's own ground may wander inside one loop's mouth and still be one floor**,
/// mm: the height a level can be held to against the part's own surface, and a third of the
/// coarsest cell `cam.verify` reads.
///
/// A flat floor answers it exactly — every ray over the mouth meets the same plane — and so does a
/// floor with a step under it, whose own plateau is a whole level wide. A cone or a dish answers a
/// different height at every ray, and no single depth serves them.
const MOUTH_FLAT_MM: f64 = 0.05;

/// **How much of a mouth's ground must stand at one height before that height is a floor**, as a
/// share of the ground the mouth keeps.
///
/// Half: a floor is where the cutter will spend most of its rings, and the walls round it are what
/// the rest of the mouth is. A taper or a dish at its steepest has a hair of its ground at the
/// rim; the countersink a Ø6.6 mm mouth opens into keeps 2 % of its ground in the top 0.05 mm.
const MOUTH_FLOOR_SHARE: f64 = 0.5;

/// **How far above the machined face a mouth's ground is still that mouth's**, mm: a ray that meets
/// the face itself is reading the surface the loop is drawn on, not the feature inside it.
const MOUTH_ROOF_MM: f64 = 0.05;

/// What the part's own ground does inside one loop's mouth, as [`PartSurface::mouth_bottom`] reads
/// it: the heights it stands at, and how much of it stands at the top and at the bottom of them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MouthBottom {
    /// The highest ground the mouth keeps, z in the stock frame.
    pub highest: f64,
    /// The lowest ground it keeps (a seat, or the foot of a wall), z in the stock frame.
    pub lowest: f64,
    /// The share of the mouth's ground within [`MOUTH_FLAT_MM`] of [`Self::highest`].
    pub top_share: f64,
    /// The share within [`MOUTH_FLAT_MM`] of [`Self::lowest`].
    pub floor_share: f64,
}

impl MouthBottom {
    /// **Whether a single depth can serve this mouth** — a floor with a plateau at one height, at its
    /// top (a flat floor, or a floor with a step or a bore under it) or at its bottom (a floor inside
    /// a drafted wall, whose ground climbs away from the seat).
    ///
    /// Everything else — a cone, a countersink, a moulded dish, a spherical hollow — is a surface,
    /// not a level: its ground falls away from the loop's rim, so the depth a flat pass would be
    /// priced at is below the wall at every radius the pass's own disc reaches.
    fn is_one_floor(&self) -> bool {
        self.highest - self.lowest <= MOUTH_FLAT_MM
            || self.top_share >= MOUTH_FLOOR_SHARE
            || self.floor_share >= MOUTH_FLOOR_SHARE
    }
}

/// **The depth a mouth refused as a tapered wall quotes, and the words that carry it**
/// (t_d206004d).
///
/// `feature_floor` casts down the loop's centre and just outside its rim. On a countersink the
/// centre descends the bore the mouth opens into, so the `through` depth it hands back is that
/// hole's own end — the bottom of the part — and quoting it says the mouth is cleared to the bore's
/// bottom, which no pass of this plan does (the loop is refused outright). The ground the wall
/// *itself* walks down to is the mouth's own foot, the lowest ground [`PartSurface::mouth_bottom`]
/// measures inside the loop, and that is the honest depth of the mouth.
///
/// The words name both numbers, so the skip's text and its `depth_mm` cannot drift apart: the foot
/// is the depth quoted, and the hole's end is said for what it is — what the opening carries on to
/// under the centre, not where this mouth's own ground stands. `through` is the fallback depth when
/// the mouth holds too little ground to read (a proven column, a mouth narrower than the grid).
fn tapered_mouth_refusal(surface: &PartSurface, ring: &[P2], face_z: f64, slope: f64, through: f64) -> (f64, String) {
    let foot = surface.mouth_bottom(ring, face_z).map_or(through, |b| -b.lowest);
    let why = format!(
        "the loop is drawn on the crest of a tapered wall, not on a floor: stepped one, two and three times inwards from its rim the part's own surface only ever comes down, at {:.0}° from the bed, and never levels off before the walk is done — it bottoms out at its foot, {foot:.2} mm below the top of the blank, and that is the depth this refusal quotes (the void under the mouth's centre carries on to {through:.2} mm, the hole's own end, which no pass here reaches). A pocket over it would have to be priced at one single depth, and at every depth a flat pass would cut below that wall where it stands higher than the pass — so it is not planned: a countersink takes a cutter shaped like it (a V-bit or countersink bit of the wall's own angle), or a pass that follows the wall (`waterline` or `parallel`, on a ball nose)",
        slope.atan().to_degrees()
    );
    (foot, why)
}

/// **A refused loop's footprint in plan view**, for the skip that refuses it (t_c271aceb): the
/// centre of its bounding box and half the box's extent, mm in the stock frame.
///
/// This is the plan's positional record of a refusal. A skip's `feature` sentence names a loop and
/// its `depth_mm` is where the refusal stands, but a part that repeats one feature — the cover lid's
/// six countersink mouths — writes six refusals whose words and depth are identical, and the words
/// cannot say which mouth a `cam.verify` place is at. The footprint can, and it is read off the same
/// points `cam.plan` already holds when it refuses the loop.
///
/// `None` for an empty or non-finite loop: a skip with no footprint is joined by depth alone, as
/// every skip written before this field existed was.
fn loop_footprint(points: &[P2]) -> Option<CamSkipFootprint> {
    let (mut x0, mut y0) = (f64::INFINITY, f64::INFINITY);
    let (mut x1, mut y1) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in points {
        if !p.x.is_finite() || !p.y.is_finite() {
            return None;
        }
        x0 = x0.min(p.x);
        y0 = y0.min(p.y);
        x1 = x1.max(p.x);
        y1 = y1.max(p.y);
    }
    if !(x0 <= x1) || !(y0 <= y1) {
        return None;
    }
    Some(CamSkipFootprint { centre: [(x0 + x1) / 2.0, (y0 + y1) / 2.0], half: [(x1 - x0) / 2.0, (y1 - y0) / 2.0] })
}

/// **The body's own face that closes a loop's mouth, when that face is not a plane**: its index and
/// its area, off the same face list `model.faces` prints.
///
/// A loop on the machined face is bounded by whatever surface stands inside it, and on a part whose
/// feature is a cone, a countersink or a moulded hollow that surface is a face with no plane
/// normal — the very thing a 2.5D pass cannot leave. Naming it is what lets the operator check a
/// refusal against the design's own face numbering instead of against the planner's sampling, and
/// it is the reading the card that filed this asked for (t_e860e321).
///
/// The match is geometric because the kernel hands the engine no "these are this loop's faces"
/// relation: no plane normal, a plan-view centroid inside the loop, and an area between two fifths and
/// two and a half times the loop's own — the qualifying face closest to the loop's own area wins.
/// That window holds a cone's lateral area at every angle a mouth can bound (0.97× at 45° on the E13g
/// lid, 0.50× for each cap of a moulded peanut) and excludes the bore a countersink opens into
/// (5.4× there) — the one face nearby that would otherwise answer.
fn non_planar_face_closing(body: &ModelBody, frame: &StockFrame, ring: &Region, area: f64) -> Option<(usize, f64)> {
    if !(area > 0.0) {
        return None;
    }
    let tol = (body.body.size() * 2e-3).clamp(0.01, 0.25);
    let faces = body.body.faces(tol).ok()?;
    if std::env::var_os("SC_CAM_FACE_DEBUG").is_some() {
        eprintln!(
            "FACE-DEBUG closing: loop {area:.2} mm2, frame centre {:?}, {} faces",
            frame.centre,
            faces.len()
        );
        for f in &faces {
            if f.plane_normal.is_some() {
                continue;
            }
            let local = P2::new(f.centroid.x - frame.centre.x, f.centroid.y - frame.centre.y);
            eprintln!(
                "FACE-DEBUG   face {} area {:.2} centroid ({:.2},{:.2}) inside={} window={}",
                f.index,
                f.area,
                local.x,
                local.y,
                ring.contains(local),
                (area * 0.4..=area * 2.5).contains(&f.area)
            );
        }
    }
    let mut best: Option<(usize, f64, f64)> = None;
    for f in &faces {
        if f.plane_normal.is_some() || f.area <= 0.0 || !(area * 0.4..=area * 2.5).contains(&f.area) {
            continue;
        }
        if !ring.contains(P2::new(f.centroid.x - frame.centre.x, f.centroid.y - frame.centre.y)) {
            continue;
        }
        let miss = (f.area - area).abs();
        if best.is_none_or(|(_, _, m)| miss < m) {
            best = Some((f.index, f.area, miss));
        }
    }
    best.map(|(index, face_area, _)| (index, face_area))
}


/// **An opening that goes right through the part**, as one setup's stock sees it.
///
/// Read off the mouths a level's face carries: every hole in a plate is an inner loop of that
/// plate's face, and one with **no part material anywhere in it** — not the wall of the mouth, not a
/// plate over it, nothing from the part's top to its underside — is a hole through the part rather
/// than a pocket with a floor. That reading is what makes the difference to this plan: a pocket
/// stops at the shelf it opens on, and a column of blank then stands in the hole to the blank's own
/// top, which `cam.verify` charges to every setup it checks (t_b4be9a31).
#[derive(Clone, Debug)]
pub(crate) struct ThroughOpen {
    /// The mouth's own loop, mm in the job's stock frame: what a row has to clear.
    pub(crate) ring: Vec<P2>,
    /// Its centre and the radius that reaches its farthest vertex.
    pub(crate) centre: P2,
    pub(crate) radius: f64,
    /// The area the loop encloses, mm².
    pub(crate) area: f64,
    /// The face the mouth was read on, z in the stock frame.
    pub(crate) mouth: f64,
}

impl ThroughOpen {
    /// **The mouth of `ring` as a through-opening, when nothing at all stands in it.**
    ///
    /// Probed at the centre and on two rings inside the loop, because a mouth only *looks* empty
    /// from its middle: the Ø42.20 opening on the E13g lid has material bridging part of it, and a
    /// single ray down its centre would have called the whole mouth a hole and cut the bridge away.
    /// A mouth with any part material in it is not this row's business — that material is a floor,
    /// an island, or the roof of a cavity, and each of those is somebody else's feature.
    ///
    /// `pub(crate)` because it is also the **check** a hand-written `column: true` is held to
    /// (`cam::ops::certify_column`): one word, one proof, whether the planner wrote it or a caller
    /// copied it out of a view.
    pub(crate) fn of(ring: &[P2], mouth: f64, surface: &PartSurface) -> Option<Self> {
        if ring.len() < 3 {
            return None;
        }
        let (centre, radius) = loop_circle(ring);
        if !(radius >= 0.5) || !centre.x.is_finite() || !centre.y.is_finite() {
            return None;
        }
        // **Nothing of the part anywhere in the loop's plan view.** The probes below are the cheap
        // first refusal — a pocket's floor is a few millimetres under the centre — but they cannot
        // certify a mouth: on the E13g shelf's Ø32 loop every probe lands inside the Ø26.6 bore it
        // encircles, and the 2.7 mm of spigot wall between them was cut away as a "column"
        // (t_2d55ef2f). Once the probes see air, the whole plan view is read for material.
        let top = surface.top();
        let mut solid = false;
        for scale in [0.0, 0.35, 0.7] {
            let probes = if scale == 0.0 { 1 } else { 8 };
            for i in 0..probes {
                let angle = std::f64::consts::TAU * i as f64 / probes as f64;
                let at = P2::new(centre.x + scale * radius * angle.cos(), centre.y + scale * radius * angle.sin());
                if surface.material_below(at, top + 1e-6).is_some() {
                    solid = true;
                    break;
                }
            }
            if solid {
                break;
            }
        }
        if solid || surface.material_in(ring).is_some() {
            return None;
        }
        let area = Region::new(vec![ring.to_vec()]).area().abs();
        (area > 1.0).then_some(Self { ring: ring.to_vec(), centre, radius, area, mouth })
    }
}

/// Push `open` unless this mouth has already been read off another face: the same hole is an inner
/// loop of every plate it passes through, and one row per hole is what the operator owes the job.
fn seen_open(list: &[ThroughOpen], open: &ThroughOpen) -> bool {
    list.iter().any(|o| same_mouth(o, open.centre, open.radius))
}

/// Is this loop a mouth a through-opening has already been read for?
///
/// The feature rows and the through pass are two readers of one hole: a loop the through pass has
/// certified must not also be planned as a pocket over its own rim, and the loop it plans from may
/// be a different vertex ring of the same mouth (a level's loop and the machined face's loop are
/// the same hole described twice), so the match is on the mouth's centre and reach, not on point
/// equality.
fn is_open_loop(list: &[ThroughOpen], points: &[P2]) -> bool {
    let (centre, radius) = loop_circle(points);
    list.iter().any(|o| same_mouth(o, centre, radius))
}

/// Two readings of one mouth: the same centre and the same reach, within a small tolerance.
fn same_mouth(o: &ThroughOpen, centre: P2, radius: f64) -> bool {
    o.centre.dist(centre) <= 0.05 && (o.radius - radius).abs() <= 0.05
}

/// **An opening inside a level's island**, as the loop that bounds it.
///
/// The E13g shelf's Ø32 spigot is a ring of material standing 0.18 mm worth of shadow above the
/// shelf, and the Ø26.6 bore through the middle of that spigot is air from the part's top to its
/// bottom. The shelf's own face has one loop round the whole Ø32, so filling only its through-holes
/// leaves the bore's pillar of blank standing; the boundary between the spigot's material and the
/// bore's air is a loop of the face above — the spigot's own top — and that loop is what the pocket
/// needs to take the air out of the middle of the island.
struct VoidLoop {
    /// The plane the loop belongs to: above the level whose island it carves.
    z: f64,
    /// The loop itself, filled into the level's region.
    ring: Vec<P2>,
}

/// **The openings a level's islands hide**: one loop for every hole of every face above the level.
///
/// Counted lazily — only where a level's face actually has an island — because a level with only
/// through-holes needs none of it, and the loop walk over the body is the expensive part.
fn level_voids(body: &solidcraft_doc::ModelBody, job: &CamJob) -> Vec<VoidLoop> {
    let mut out = Vec::new();
    for (index, _) in machinable_faces(body, &job.frame) {
        let Ok(face) = operation_face(body, index, &job.frame) else { continue };
        for (i, ring) in face.region.loops().iter().enumerate() {
            if ring.len() < 3 || !face.region.is_hole(i) {
                continue;
            }
            out.push(VoidLoop { z: face.z, ring: ring.clone() });
        }
    }
    out
}

/// **The region a level's own pocket has to clear**: the face with the mouths of the holes that go
/// through it filled in, and only the features that really stand on it left out.
///
/// A level's face arrives with its inner loops already subtracted ([`FaceArea::region`]), and those
/// loops are of two kinds that the subtraction treats alike:
///
/// * **a hole through the level's plate.** Above the level's plane the column is air in the design,
///   but the blank is solid stock there. Planned from the subtracted region, the pocket routes
///   *around* the mouth and never takes it, so a full-height pillar is left standing on the shelf —
///   right on the hole. `stock.highest_surface_under` then answers the blank's top for that hole,
///   every level hole in it is measured from the face the machining started on, and holes that are
///   5.70 mm in their own level are refused as 14 mm deep against a 6.9 mm flute. That was the
///   E13g face-26 job: the Ø26.6 bore read as 24.80 mm under a surface at −0.50, and the three
///   Ø2.5 ring holes were dropped from the program entirely. Filling the mouth is also what lets
///   the row that follows drill from the surface this pocket really leaves.
/// * **an island** — a boss, or the part's own face standing proud inside the loop. That is
///   material the pocket must not cut, and it stays subtracted.
///
/// [`PartSurface::stands_above`] is the distinction: material standing above the level inside the
/// mouth is an island; no material there is a hole. Asked against a part this build cannot read,
/// every loop stays subtracted — the reading the plan had before this existed, and the direction
/// that never cuts into the part.
pub(crate) fn level_region(face: &FaceArea, surface: Option<&PartSurface>, nests: Option<(&solidcraft_doc::ModelBody, &CamJob)>) -> Region {
    let dbg = std::env::var_os("SC_RIM_DEBUG").is_some();
    if dbg {
        eprintln!("level_region: face z={:.3} loops={} surface={}", face.z, face.region.loops().len(), surface.is_some());
    }
    let Some(surface) = surface else { return face.region.clone() };
    let mut voids: Option<Vec<VoidLoop>> = None;
    let mut rings: Vec<Vec<P2>> = Vec::with_capacity(face.region.loops().len());
    for (i, ring) in face.region.loops().iter().enumerate() {
        if ring.len() >= 3 && face.region.is_hole(i) {
            let (centre, radius) = loop_circle(ring);
            if dbg {
                eprintln!("  loop {} hole n={} centre=({:.2},{:.2}) r={:.3} stands_above={}", i + 1, ring.len(), centre.x, centre.y, radius, surface.stands_above(face.z, centre, radius));
            }
            let mouth = Region::new(vec![ring.clone()]);
            if !surface.stands_above_in(face.z, &mouth, centre, radius) {
                // A deeper pocket or through-hole inside this level: the pocket takes its mouth
                // with the rest of the shelf (no raised island inside the polygon).
                if dbg {
                    eprintln!("    -> deeper/through-hole: mouth taken with the shelf");
                }
                continue;
            }
            // An island — but not necessarily a solid one. The E13g shelf's Ø32 spigot is a ring of
            // material standing 0.18 mm proud, so this loop is rightly an island and the pocket
            // rightly keeps clear of the Ø32; the Ø26.6 bore through the middle of that spigot is
            // air from the part's top to its bottom, and keeping the whole Ø32 subtracted leaves
            // its pillar of blank standing. The boundary between the island's material and that
            // air is a loop of a face above this one, so the openings inside an island are filled
            // from those loops: material keeps its own boundary, and the air inside it is taken
            // with the rest of the level ([`VoidLoop`]).
            if let Some((body, job)) = nests {
                let found = voids.get_or_insert_with(|| level_voids(body, job));
                let mut added_voids: Vec<(P2, f64)> = Vec::new();
                for void in found.iter() {
                    // Wholly inside, not merely centred there: the E13g lid also has a Ø66 loop on a
                    // face above this one, concentric with the spigot, and filling that would bore
                    // 0.2 mm into the shelf it was meant to protect.
                    if !(void.z > face.z + 1e-3 && void.ring.iter().all(|p| mouth.contains(*p))) {
                        continue;
                    }
                    // Open to the sky (not roofed above `face.z`) and belonging to a hollow boss/
                    // spigot rather than an unrelated recess deep inside a much larger multi-feature
                    // island (such as a centre bore 33 mm inside an outer O-ring groove's island).
                    let mouth_area = mouth.area().abs();
                    let void_area = Region::new(vec![void.ring.clone()]).area().abs();
                    if mouth_area > 1e-6 && void_area < mouth_area * 0.25 {
                        continue;
                    }
                    if surface.roofed(&void.ring, face.z) {
                        continue;
                    }
                    let (vc, vr) = loop_circle(&void.ring);
                    if added_voids.iter().any(|(ac, ar)| ac.dist(vc) <= 0.1 && (*ar - vr).abs() <= 0.1) {
                        continue;
                    }
                    added_voids.push((vc, vr));
                    rings.push(void.ring.clone());
                }
            }
        }
        rings.push(ring.clone());
    }
    // Depth is re-derived from the rings kept, so an island inside a filled mouth stays a void.
    Region::new(rings)
}

#[cfg(test)]
mod power_hold_tests {
    use super::*;

    /// The cut that motivates the hold: a Ø12.7 cutter slotting its own diameter 12.7 mm deep in
    /// softwood at the machine's feed clamp. 362.9 W against the 160 W of a 200 W spindle.
    #[test]
    fn a_full_depth_slot_is_held_to_the_pass_the_spindle_can_drive() {
        let cut = cam_verify::power_of("softwood", "contour", 12.7, 12.7, 12.7, 3000.0, Some(200.0)).expect("a priced cut");
        assert!(cut.fails(), "over the rating: {} W", cut.watts);
        let held = power_hold(&cut, cut.feed);
        assert!((held.pass - 5.59).abs() < 0.02, "the pass that fits is about 5.6 mm: {}", held.pass);
        assert_eq!(held.feed, cut.feed, "depth alone was enough, so the feed is untouched");
        // The number the plan proposes really is inside the rating it obeyed.
        let after = cam_verify::cut_power(held.pass, cut.ae, held.feed, cut.constant.kc);
        assert!(after <= cut.ceiling + 1e-9, "{after} W against a {ceiling} W ceiling", ceiling = cut.ceiling);
    }

    /// A cut so far over that no pass a planner may propose fits at its feed: the depth goes to the
    /// floor and the feed is scaled to what the spindle can drive there.
    #[test]
    fn a_cut_beyond_depth_alone_has_its_feed_held_too() {
        // A 1 W spindle stands in for "every pass a person may dial is still too much": the branch
        // is what is under test, and a real machine profile cannot be made to reach it.
        let cut = cam_verify::power_of("softwood", "contour", 12.7, 12.7, 12.7, 3000.0, Some(1.0)).expect("a priced cut");
        assert!(cut.fails(), "{}", cut.watts);
        let held = power_hold(&cut, cut.feed);
        assert!((held.pass - PASS_FLOOR_MM).abs() < 1e-12, "the pass is at the floor: {}", held.pass);
        assert!(held.feed < cut.feed, "and the feed came down with it: {}", held.feed);
        let after = cam_verify::cut_power(held.pass, cut.ae, held.feed, cut.constant.kc);
        assert!(after <= cut.ceiling + 1e-9, "{after} W against a {ceiling} W ceiling", ceiling = cut.ceiling);
    }

    /// A cut inside the rating is left exactly as it was planned: the hold only holds.
    #[test]
    fn a_comfortable_cut_is_not_touched() {
        let cut = cam_verify::power_of("softwood", "contour", 12.7, 3.0, 12.7, 3000.0, Some(200.0)).expect("a priced cut");
        // Comfortable means under both lines: not a failure, and not even a warning.
        assert!(!cut.warns(), "{} W of a {} W ceiling", cut.watts, cut.ceiling);
        // And the ceiling allows more depth than the row already takes, so a hold that did look at
        // this row would have nothing to take away: the deepest pass it permits is above `ap`.
        // (`hold_power` skips a row that does not fail; this is the arithmetic that makes that skip
        // safe, stated where it can be checked.)
        assert!(
            cut.deepest_pass() > cut.ap,
            "the ceiling permits {} mm and the row takes {}",
            cut.deepest_pass(),
            cut.ap
        );
    }
}

#[cfg(test)]
mod mouth_tests {
    use super::*;

    #[test]
    fn wave17_bore_retains_ten_micron_depth_increment() {
        let mut stock = StockModel::blank([16., 16., 8.]);
        let hole = Hole { centre: P2::ORIGIN, diameter: 4.0 };
        stock.cut_disc(hole.centre, 3.0, 4.0);
        assert!(bore_disc_cleared(&stock, &hole, 4.0));
        assert!(!bore_disc_cleared(&stock, &hole, 4.01));
        stock.cut_disc(hole.centre, 3.0, 4.01);
        assert!(bore_disc_cleared(&stock, &hole, 4.01));
    }

    fn circle(centre: P2, r: f64, n: usize) -> Vec<P2> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                P2::new(centre.x + r * a.cos(), centre.y + r * a.sin())
            })
            .collect()
    }

    /// The ring of material round a bore, as the triangles a tessellation gives it: an annular
    /// strip between `inner` and `outer` at one height, and — because it is a *solid* wall rather
    /// than a plate — the vertical wall under it.
    fn skirt(inner: f64, outer: f64, z: f64, n: usize) -> Vec<[[f64; 3]; 3]> {
        let mut out = Vec::new();
        for i in 0..n {
            let (a0, a1) = (
                std::f64::consts::TAU * i as f64 / n as f64,
                std::f64::consts::TAU * (i + 1) as f64 / n as f64,
            );
            let p = |r: f64, a: f64| [r * a.cos(), r * a.sin(), z];
            // The up-facing annulus, two triangles a facet.
            out.push([p(inner, a0), p(outer, a0), p(outer, a1)]);
            out.push([p(inner, a0), p(outer, a1), p(inner, a1)]);
            // The wall under it, standing edge-on in plan.
            out.push([p(inner, a0), p(inner, a1), [inner * a1.cos(), inner * a1.sin(), z - 4.0]]);
            out.push([[inner * a0.cos(), inner * a0.sin(), z - 4.0], p(inner, a1), [inner * a1.cos(), inner * a1.sin(), z - 4.0]]);
        }
        out
    }

    /// `erode` is the hinge the rule turns on: if it grew the loop instead of shrinking it, every
    /// mouth would pass and nothing would be refused at all.
    #[test]
    fn an_eroded_mouth_shrinks_by_the_inset() {
        let ring = circle(P2::ORIGIN, 5.0, 96);
        let core = Region::new(vec![ring]).erode(0.2);
        let area = core.area().abs();
        let want = std::f64::consts::PI * 4.8_f64.powi(2);
        assert!((area - want).abs() < 1.0, "the loop shrinks to {area:.2} mm² from {want:.2} mm²");
        assert!(core.contains(P2::new(4.7, 0.0)), "4.7 mm of a Ø10 mouth is inside it");
        assert!(!core.contains(P2::new(4.9, 0.0)), "and the last 0.2 mm before the wall is not");
    }

    /// **A loop with the part standing in it is not a mouth**, and a loop with nothing in it is.
    /// Both readings are the same triangles: the second loop is the bore the skirt encircles.
    #[test]
    fn material_stands_in_the_loop_that_encircles_it_and_not_in_the_bore_inside() {
        // A Ø32 skirt (radius 16) round a Ø26.6 bore (radius 13.3), on a face the plan would call a
        // mouth: what `ThroughOpen::of` described on E13g and what the probes all missed.
        let surface = PartSurface { triangles: skirt(13.3, 16.0, -2.0, 192), tol: 0.009 };
        let bore = circle(P2::ORIGIN, 13.3, 768);
        let skirt_loop = circle(P2::ORIGIN, 16.0, 896);
        assert_eq!(surface.material_in(&bore), None, "the bore is open all the way down");
        let wall = surface.material_in(&skirt_loop).expect("the skirt stands inside the Ø32 loop");
        let r = (wall[0] * wall[0] + wall[1] * wall[1]).sqrt();
        assert!((13.3..16.1).contains(&r), "the witness is a point of the skirt, {r:.2} mm out: {wall:?}");
    }

    /// **The wall speaking is not material.** The bore's own wall is meshed by the face it belongs
    /// to, at up to the surface's chord tolerance of error, so its chords stand a fraction of a
    /// millimetre inside the loop that names the mouth — 0.114 mm on this coarse one. The rule
    /// forgives twice the tolerance and nothing more, and a skirt is still found through it.
    #[test]
    fn a_coarse_chord_of_the_wall_is_forgiven_and_a_skirt_is_not() {
        let tol = 0.080;
        let surface = PartSurface { triangles: skirt(13.3, 16.0, -2.0, 24), tol };
        // The mouth's own loop, meshed finely: 13.3·(1 − cos(π/768)) = 0.0001 mm of sagitta.
        assert_eq!(surface.material_in(&circle(P2::ORIGIN, 13.3, 768)), None, "the bore is still a bore");
        assert!(
            surface.material_in(&circle(P2::ORIGIN, 16.0, 840)).is_some(),
            "and the 2.70 mm of skirt inside the Ø32 loop is still found through it"
        );
    }
    /// The countersink of the E13g cover lid, as a tessellation: a wall that climbs from a narrow
    /// foot up to a wide mouth, every facet of it **up-facing** — which is the whole reason
    /// `floor_in` reads a wall as a floor there. The foot's bore is left open (no triangle inside
    /// it), exactly as the part's countersunk M3 holes are.
    ///
    /// `n` wedges: the real part's cone is coarsely tessellated (a handful of facets), and that is
    /// what makes `floor_in` price the row at a facet centroid *partway up the wall* rather than at
    /// the rim — `funnel(3.3, 1.7, -0.5, -2.1, 8)` prices it at 1.03 mm, the number the operator's
    /// job carried.
    fn funnel(mouth_r: f64, foot_r: f64, mouth_z: f64, foot_z: f64, n: usize) -> Vec<[[f64; 3]; 3]> {
        let mut out = Vec::new();
        for i in 0..n {
            let (a0, a1) = (
                std::f64::consts::TAU * i as f64 / n as f64,
                std::f64::consts::TAU * (i + 1) as f64 / n as f64,
            );
            // z on the wall at radius r, linearly between the foot and the mouth.
            let p = |r: f64, a: f64| {
                let t = (r - foot_r) / (mouth_r - foot_r);
                [r * a.cos(), r * a.sin(), foot_z + (mouth_z - foot_z) * t]
            };
            // Wound counter-clockwise in plan, so every facet faces up.
            out.push([p(mouth_r, a0), p(foot_r, a1), p(foot_r, a0)]);
            out.push([p(mouth_r, a0), p(mouth_r, a1), p(foot_r, a1)]);
        }
        out
    }

    /// A mouth whose interior really is a floor: a disc at `z`, wound up-facing.
    fn disc(r: f64, z: f64, n: usize) -> Vec<[[f64; 3]; 3]> {
        let mut out = Vec::new();
        for i in 0..n {
            let (a0, a1) = (
                std::f64::consts::TAU * i as f64 / n as f64,
                std::f64::consts::TAU * (i + 1) as f64 / n as f64,
            );
            out.push([[0.0, 0.0, z], [r * a0.cos(), r * a0.sin(), z], [r * a1.cos(), r * a1.sin(), z]]);
        }
        out
    }

    /// **A loop drawn at the crest of a tapered wall is not a pocket** (t_6846cc37). The cover
    /// lid's six countersunk M3 holes are read by `floor_in` at a point partway up the 45° wall, the
    /// row is priced there as a `pocket`, and the finishing pass — laid out a cutter radius inside
    /// the loop so it can take the wall the rough left — then drives the cutter's disc across the
    /// mouth's rim at a depth the rim does not have: 858 gouge moves on the operator's own part,
    /// every one of them the same shape — *the part is at one z and the tool is another, a fixed
    /// distance below it*, at unrelated XY positions on the blank's top face. The reading that tells
    /// such a mouth from a real pocket is whether the ground inside the rim **descends** all the way
    /// in, which is the wall, or holds one height, which is a floor.
    #[test]
    fn a_tapered_mouth_reads_its_crest_and_a_pocket_reads_its_floor() {
        // Ordinary numbers, at the scale a real part is: a mouth wide at the face, narrow at the
        // foot, and the wall between them.
        let face_z = -0.5;
        let mouth_r = 6.6;
        let foot_r = 3.4;
        let foot_z = -4.1;
        let wall_slope = (face_z - foot_z) / (mouth_r - foot_r);
        // Coarse facets: the wall is meshed as the part's own countersink is.
        let taper = PartSurface { triangles: funnel(mouth_r, foot_r, face_z, foot_z, 481), tol: 0.01 };
        let rim = circle(P2::ORIGIN, mouth_r, 824);
        // What the planner does today: price the row at a point on the wall — above the foot, which
        // is where no floor stands.
        let priced = taper.floor_in(&rim, face_z).expect("a floor reading, which is the defect");
        assert!(priced > foot_z, "the row is priced on the wall at z = {priced:.5}, above the foot at {foot_z:.5}");
        // What the guard reads: a wall that keeps coming down, at the countersink's own angle.
        let slope = taper
            .tapered_wall_inside(&rim, face_z)
            .expect("a countersink is a taper, not a floor");
        assert!(
            (slope - wall_slope).abs() < wall_slope.abs(),
            "the wall is read at {slope:.5} mm of rise per mm walked in, the model's own is {wall_slope:.5}"
        );
        // A pocket whose interior is its own floor holds one height: it is not a taper, and the
        // guard must leave every plain pocket exactly as it was.
        let pocket = PartSurface { triangles: disc(mouth_r, priced, 824), tol: 0.01 };
        assert_eq!(
            pocket.tapered_wall_inside(&rim, face_z),
            None,
            "a floor at the row's own depth is not a taper"
        );
    }

    /// A bowl, as a tessellation: a spherical cap of `mouth_r` whose rim is the circle of that radius
    /// at `mouth_z`, falling `depth` to its crown, meshed as concentric rings of facets so every one
    /// of them faces up.
    ///
    /// This is the shape a `funnel` cannot stand in for. A funnel's wall keeps coming down all the
    /// way in, which a walk from the rim can follow (`tapered_wall_inside`) — and so does a *deep*
    /// bowl's, whose rim stands almost vertical. A **shallow** one is the case neither reading had:
    /// its wall is gentler than the countersink's 20° at every radius, so the walk finds no taper,
    /// and `floor_in` answered wherever its facets reached (t_e860e321).
    fn dish(mouth_r: f64, depth: f64, mouth_z: f64, n: usize, rings: usize) -> Vec<[[f64; 3]; 3]> {
        let radius = (mouth_r * mouth_r + depth * depth) / (2.0 * depth);
        let z_of = |rho: f64| mouth_z - depth + (radius - (radius * radius - rho * rho).max(0.0).sqrt());
        let p = |r: f64, a: f64| [r * a.cos(), r * a.sin(), z_of(r)];
        let mut out = Vec::new();
        for k in 0..rings {
            let (r0, r1) = (
                mouth_r * k as f64 / rings as f64,
                mouth_r * (k + 1) as f64 / rings as f64,
            );
            for i in 0..n {
                let a0 = std::f64::consts::TAU * i as f64 / n as f64;
                let a1 = std::f64::consts::TAU * (i + 1) as f64 / n as f64;
                if k == 0 {
                    out.push([[0.0, 0.0, z_of(0.0)], p(r1, a0), p(r1, a1)]);
                } else {
                    out.push([p(r0, a0), p(r1, a0), p(r1, a1)]);
                    out.push([p(r0, a0), p(r1, a1), p(r0, a1)]);
                }
            }
        }
        out
    }

    /// **One surface, read once more: a mouth over a wall is priced at the wall's crest** (t_e860e321).
    ///
    /// `floor_in` used to contribute each reaching triangle's *centroid*, and a facet that spans a
    /// 45° wall has its centroid partway down it: the planner answered the E13g cover lid's countersink
    /// mouths with 1.03 mm below the blank's top where `cam.verify`'s height map — the same
    /// triangles — read the wall at 0.51 mm. Two readings of one surface, 0.53 mm apart. The
    /// triangle's highest point is what the mouth's ground reaches, and that is what it must answer.
    #[test]
    fn a_funnel_mouth_reads_its_crest_and_not_the_middle_of_its_wall() {
        let face_z = -0.5;
        let (mouth_r, foot_r) = (3.3, 1.7);
        let foot_z = -2.11;
        let taper = PartSurface { triangles: funnel(mouth_r, foot_r, face_z, foot_z, 8), tol: 0.01 };
        let rim = circle(P2::ORIGIN, mouth_r, 512);
        let priced = taper.floor_in(&rim, face_z).expect("the ground the mouth keeps");
        assert!(
            (priced - face_z).abs() < 0.02,
            "the wall reaches the machined face at its crest; the floor reading is {priced:.3} against {face_z:.3}"
        );
        // And the shape that reading belongs to is named as one surface, not a floor.
        let bottom = taper.mouth_bottom(&rim, face_z).expect("a reading");
        assert!(!bottom.is_one_floor(), "1.6 mm of 45° wall is not a floor: {bottom:?}");
        assert!(bottom.top_share < MOUTH_FLOOR_SHARE, "{bottom:?}");
        // **The refusal quotes the foot it measured, not `feature_floor`'s through depth**
        // (t_d206004d): the words and the number are one reading, and the hole under the centre is
        // said for what it is rather than priced as the mouth's own depth.
        let rise = face_z - foot_z;
        let through = foot_z - rise;
        let wall_slope = rise / (mouth_r - foot_r);
        let (quoted, why) = tapered_mouth_refusal(&taper, &rim, face_z, wall_slope, through);
        assert!(quoted > -face_z, "below the crest at {:.2} mm: {quoted}", -face_z);
        assert!(
            (quoted + foot_z).abs() < (quoted + face_z).abs(),
            "the wall bottoms out at its foot, z = {foot_z:.2} mm; the refusal quotes {quoted:.2}, nearer the crest at {:.2}",
            -face_z
        );
        assert!(
            (quoted + foot_z).abs() < rise * MOUTH_FLOOR_SHARE,
            "and it quotes the foot itself, not a point partway up the wall: {quoted:.2} against {foot_z:.2}, over a rise of {rise:.2}"
        );
        assert!(
            (quoted - through).abs() > (quoted + foot_z).abs(),
            "and not the {through:.2} mm through depth `feature_floor` handed it"
        );
        assert!(
            why.contains(&format!("{quoted:.2} mm")),
            "the skip's words carry the depth it quotes: {why}"
        );
    }

    /// **A shallow dished mouth is not a floor either, and a floor is still a floor** (t_e860e321).
    ///
    /// The countersink's 45° wall is caught by `tapered_wall_inside`; a **shallow** curved bottom — a
    /// drilled point, a moulded dimple, a pressed dish — is caught by neither that walk (its slope is
    /// under the 20° the walk calls a wall) nor `floor_in` (which prices it wherever its facets
    /// reach). What tells them apart is whether the mouth's own ground stands at one height over half
    /// its area.
    #[test]
    fn a_shallow_dished_mouth_is_not_one_floor_and_a_flat_pocket_is() {
        let face_z = -0.5;
        let mouth_r = 3.0;
        let depth = 0.5;
        let rim = circle(P2::ORIGIN, mouth_r, 512);
        let bowl = PartSurface { triangles: dish(mouth_r, depth, face_z, 768, 20), tol: 0.01 };
        assert_eq!(
            bowl.tapered_wall_inside(&rim, face_z),
            None,
            "a wall gentler than the countersink's is not one the taper walk finds"
        );
        let bottom = bowl.mouth_bottom(&rim, face_z).expect("a reading");
        assert!(!bottom.is_one_floor(), "a 0.5 mm dish is a surface, not a level: {bottom:?}");
        assert!(
            bottom.highest > face_z - 0.10 && bottom.highest <= face_z + 1e-6,
            "its rim is the face, within the grid's own inset: {}",
            bottom.highest
        );
        assert!(
            (bottom.lowest - (face_z - depth)).abs() < 0.06,
            "its crown is `depth` down: {}",
            bottom.lowest
        );
        assert!(bottom.top_share < MOUTH_FLOOR_SHARE, "and only a sliver of it stands at the top: {bottom:?}");

        // A pocket with a flat floor at 3.3 mm keeps one height: it is a floor whatever its walls
        // are, and the guard must leave every plain pocket exactly as it was.
        let flat = PartSurface { triangles: disc(mouth_r, face_z - 3.3, 736), tol: 0.01 };
        let floor = flat.mouth_bottom(&rim, face_z).expect("a reading");
        assert!(floor.is_one_floor(), "a flat floor is a floor: {floor:?}");
        assert!(floor.floor_share > 0.99, "every ray of it stands at the floor: {floor:?}");
        assert_eq!(flat.tapered_wall_inside(&rim, face_z), None, "and it is not a taper either");
    }
}

#[cfg(test)]
mod level_leftover_tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<P2> {
        vec![P2::new(x0, y0), P2::new(x1, y0), P2::new(x1, y1), P2::new(x0, y1)]
    }

    /// **A level made of thin strokes over a wide bar**, as the pinned lid's engraved floor is: ten
    /// strokes 1.00 mm wide and 6.00 mm long standing off a 40.00 x 10.00 bar.
    fn comb(strokes: usize, stroke_len: f64) -> (Region, Region) {
        let mut ground = vec![rect(0.0, 0.0, 40.0, 10.0)];
        let mut missed = Vec::new();
        for k in 0..strokes {
            let x = 2.0 + k as f64 * 3.0;
            // The stroke overlaps the bar by a micron so the union keeps them connected.
            ground.push(rect(x, 9.999, x + 1.0, 10.0 + stroke_len));
            missed.push(rect(x, 10.0, x + 1.0, 10.0 + stroke_len));
        }
        (
            Region::resolved(ground).expect("the comb resolvable"),
            Region::new(missed),
        )
    }

    /// **A field of one-radius strips is not a corner, and the shadow may not eat it.**
    ///
    /// The follower's corner-shadow discount is a *per-place* allowance. Applied to the whole
    /// leftover it ate the feet of every stroke in the field — 4.14 mm² of 60 mm² here, and 13.07 mm²
    /// of the pinned lid's 108.07 mm² — which is what proposed `plan-5-pocket` (Ø2.0) over ground its
    /// own disc cannot enter, and what the row's coverage then refused. The discount is capped at the
    /// `FILLET_AREA · r²` one place is granted, so only a corner is forgiven.
    #[test]
    fn a_field_of_one_radius_strips_is_not_forgiven_as_a_corner() {
        let (ground, missed) = comb(10, 6.0);
        let r = 1.0;
        assert!(
            (missed.area().abs() - 60.0).abs() < 1e-6,
            "the fixture is ten 1 x 6 strokes: {}",
            missed.area().abs()
        );
        // The strokes are narrower than the disc, so its own opening takes none of them.
        let opening = level_unreachable(&missed, r).area().abs();
        assert!((opening - 60.0).abs() < 1e-6, "no disc of Ø2.0 enters a 1.00 mm stroke: {opening}");
        // And the follower's estimate must not claim otherwise: what the opening says is
        // unreachable cannot be discounted away as corner fillets.
        let after = level_left_after_narrower(&missed, &ground, r).area().abs();
        assert!(
            after >= 59.0,
            "ten strokes are a field, not a corner: the follower is credited with taking \
             {:.2} mm² of the 60.00 mm² its disc cannot enter",
            60.0 - after
        );
    }

    /// **One stroke's foot is still a corner**, so the cap does not fire and the discount stands: a
    /// single fillet is exactly what `cam.verify` reports as the radius rather than a miss, and a plan
    /// that chased it would add a row for nothing.
    #[test]
    fn one_strokes_foot_is_still_forgiven() {
        let (ground, missed) = comb(1, 1.2);
        let r = 1.0;
        let rest = missed.area().abs();
        let after = level_left_after_narrower(&missed, &ground, r).area().abs();
        assert!(
            after < rest - 0.2,
            "the single corner is forgiven: {after:.3} of {rest:.3} mm²"
        );
        assert!(
            after > 0.5 * rest,
            "and only its foot, not the stroke: {after:.3} of {rest:.3} mm²"
        );
    }
}

#[cfg(test)]
mod cutter_disc_tests {
    use super::*;

    #[test]
    fn wave5_faced_level_needs_no_new_pocket() {
        assert_eq!(super::remaining_level_travel(-3.2, -3.2, None), 0.0);
        assert_eq!(super::remaining_level_travel(-3.2, -3.21, Some(-3.2)), 0.0);
        assert!(super::remaining_level_travel(-3.2, -3.21, None) > 0.0);
        assert!(super::remaining_level_travel(-3.2, -3.27, Some(-3.2)) > 0.0);
        assert_eq!(super::remaining_level_travel(-3.2, -3.2009, None), 0.0);
        assert!((super::remaining_level_travel(-3.2, -4.0, None) - 0.8).abs() < 1e-9);
    }

    #[test]
    fn indexed_tops_match_source_order_at_bin_edges_and_barycentric_seams() {
        // The lower x bound sits on the 2 mm bin boundary. A point just to
        // its left belongs to the preceding bin but is accepted by the weights.
        let tris = [
            [[2.0, -2.0, 1.0], [12.0, -2.0, 2.0], [2.0, 8.0, 3.0]],
            [[-12.0, 2.0, 5.0], [-2.0, 2.0, 6.0], [-2.0, -8.0, 7.0]],
            [[2.0, -2.0, 4.0], [2.0, 8.0, 3.0], [12.0, -2.0, 2.0]],
            [[0.0, 0.0, 8.0], [0.0, 1.0, 8.0], [0.0, 2.0, 8.0]],
        ];
        let mesh = PartMesh::new(&tris);
        let bins = mesh.bins.as_ref().expect("ordinary mesh must be indexed");
        let x = 2.0 - 5.0 * MESH_SEAM_EPS;
        let candidates = bins.at(x, 0.0);
        assert_eq!(candidates.len(), 2);
        assert!(std::ptr::eq(candidates[0], &tris[0]));
        assert!(std::ptr::eq(candidates[1], &tris[2]));
        assert!(mesh.top(x, 0.0).is_some());
        assert!(mesh.top(2.0 - 20.0 * MESH_SEAM_EPS, 0.0).is_none());
        for i in -26..=26 {
            for j in -18..=18 {
                for delta in [-5.0 * MESH_SEAM_EPS, 0.0, 5.0 * MESH_SEAM_EPS] {
                    let (x, y) = (f64::from(i) * 0.5 + delta, f64::from(j) * 0.5 - delta);
                    assert_eq!(mesh.top(x, y).map(f64::to_bits), mesh_top(&tris, x, y).map(f64::to_bits));
                }
            }
        }

        let huge = [tris[0], [[0.0, 0.0, 9.0], [1e6, 0.0, 8.0], [0.0, 1e6, 7.0]]];
        let fallback = PartMesh::new(&huge);
        assert!(fallback.bins.is_none());
        assert_eq!(fallback.top(3.0, 1.0), mesh_top(&huge, 3.0, 1.0));
    }

    /// A closed box as twelve triangles, wound either way: the sweep reads crossings, not normals.
    fn box_tris(min: [f64; 3], max: [f64; 3]) -> Vec<[[f64; 3]; 3]> {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        let v = [
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ];
        let faces = [
            [0, 1, 2],
            [0, 2, 3],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        faces.iter().map(|f| [v[f[0]], v[f[1]], v[f[2]]]).collect()
    }

    fn path(points: &[[f64; 3]]) -> Vec<cam_core::model::Segment> {
        points
            .iter()
            .map(|p| cam_core::model::Segment::Feed { to: *p, feed: 720.0, air_reentry: false })
            .collect()
    }

    /// The operator's shape in miniature: a level floor at −21.035 mm with a shelf of the part
    /// standing 8.091 mm over it, `gap` millimetres to one side of a row's straight pass.
    fn level_with_a_shoulder(gap: f64, radius: f64, floor: f64, shelf_top: f64) -> Vec<[[f64; 3]; 3]> {
        let mut tris = box_tris([-10.0, -10.0, -31.537], [10.0, 10.0, floor]);
        tris.extend(box_tris([-10.0, gap, -31.531], [10.0, 10.015, shelf_top]));
        let _ = radius;
        tris
    }

    /// **A shelf inside the cutter's circle is a row the mill does not fit**, however open the axis.
    ///
    /// `b-plan-15-pocket` on the E13g lid feeds at z = −21.05 mm along a floor whose column is open
    /// to the blank's underside, with a shelf of the part standing to −12.95 mm only 0.59 mm away —
    /// inside a Ø3.175 mm cutter's 1.775 mm radius. The axis reads clear and the flank cuts 8.10 mm
    /// of part; this is the reading that catches it.
    #[test]
    fn a_shoulder_inside_the_cutter_circle_is_a_row_it_cannot_cut() {
        let radius = 1.7782;
        let floor = -21.0366;
        let shelf = -12.9377;
        let gap = radius * 0.3341;
        let tris = level_with_a_shoulder(gap, radius, floor, shelf);
        let m = path(&[[-5.0, 0.010, floor], [5.0, 0.014, floor]]);
        let hit = row_disc_cuts_part(&tris, &m, radius);
        let (at, surface, back, inside) = hit.expect("a shelf 0.0084 mm short of the disc's own radius is cut by the flank");
        assert!((surface - shelf).abs() < 1e-6, "the surface reported is the shelf's: {surface}");
        assert!((back - (shelf - floor)).abs() < 1e-6, "8.10 mm of part stands over the pass: {back}");
        assert!(inside < radius, "the material is inside the cutter's circle: {inside}");
        assert!((at[2] - floor).abs() < 1e-9, "at the pass's own depth: {}", at[2]);
    }

    /// **A shoulder outside the circle is the wall a pocket is planned against**, and not a gouge.
    #[test]
    fn a_shoulder_beyond_the_cutter_circle_is_left_to_the_pocket_wall() {
        let radius = 1.7663;
        let floor = -21.0401;
        let shelf = -12.9365;
        let gap = radius * 1.0311 + 0.0277;
        let tris = level_with_a_shoulder(gap, radius, floor, shelf);
        let m = path(&[[-5.0, 0.039, floor], [5.0, 0.071, floor]]);
        assert!(
            row_disc_cuts_part(&tris, &m, radius).is_none(),
            "a wall beyond the rim is the pass's own boundary, not material under the cutter"
        );
    }

    /// **A shelf with air under it is cut from the side** and is not an intrusion, even overhead.
    #[test]
    fn a_roof_with_open_air_beneath_it_is_not_an_intrusion() {
        let radius = 1.7557;
        let pass = -21.0295;
        let mut tris = box_tris([-10.0, -10.0, -31.533], [10.0, 10.018, -25.024]);
        tris.extend(box_tris([-10.0, -10.017, -12.933], [10.0, 10.012, -12.431]));
        let m = path(&[[-5.0, 0.058, pass], [5.0, 0.073, pass]]);
        assert!(
            row_disc_cuts_part(&tris, &m, radius).is_none(),
            "material above the pass with open air between is not where the cutter is"
        );
    }

    /// **The rebuild's sentence names the wall and what stands above the pass**, not the plan's:
    /// a row is being dropped from a program the operator will post, so it says where the cutter
    /// goes, what the design keeps there, and how much of it is inside the cutter's circle.
    #[test]
    fn a_rebuild_words_the_flank_it_refuses_as_the_material_in_the_cutters_circle() {
        let radius = 1.7749;
        let floor = -21.0339;
        let shelf = -12.9326;
        let gap = radius * 0.3317;
        let tris = level_with_a_shoulder(gap, radius, floor, shelf);
        let m = path(&[[-5.0, 0.019, floor], [5.0, 0.023, floor]]);
        let (at, said) = row_rebuild_refusal(&tris, &m, radius)
            .expect("the shoulder is inside the cutter's circle, so the row is refused");
        assert!((at[2] - floor).abs() < 1e-9, "the refusal is at the pass's own depth: {at:?}");
        for words in [
            "inside the cutter's circle",
            "walled in beside it",
            "does not fit the floor it would clear",
        ] {
            assert!(said.contains(words), "the refusal says it in the operator's terms: `{said}`");
        }
        assert!(
            said.contains(&format!("{:.2} mm", shelf - floor)),
            "it states the depth of part in the cutter's circle, 8.093 mm of it: `{said}`"
        );
    }

    /// **Both readings the planner makes are lensed into that one sentence**, and neither fires on
    /// ground the row does not touch — a rebuild must not decline a level for a nearby wall it
    /// reaches nowhere near.
    #[test]
    fn a_rebuild_says_nothing_about_a_row_whose_circle_holds_no_part() {
        let radius = 1.7653;
        let floor = -21.0371;
        let shelf = -12.9344;
        let gap = radius * 1.0281 + 0.0309;
        let tris = level_with_a_shoulder(gap, radius, floor, shelf);
        let m = path(&[[-5.0, 0.047, floor], [5.0, 0.061, floor]]);
        assert!(
            row_rebuild_refusal(&tris, &m, radius).is_none(),
            "a wall the cutter's circle does not reach is the row's own boundary"
        );
    }

    /// **A column driven through a roof is refused by the rebuild too**, in the column's own words:
    /// the planner calls that a plunge through a roof, and the operator's post is told the row's
    /// moves are under the part.
    #[test]
    fn a_rebuild_words_a_column_through_a_roof_as_moves_under_the_part() {
        let radius = 1.7589;
        let roof_top = -12.9268;
        let plunges_at = -21.0451;
        let tris = box_tris([-10.0, -10.0, -31.5459], [10.0, 10.0073, roof_top]);
        // **Two step-downs in one column**, which is what makes a row a plunge rather than a pass
        // along a wall (`PLUNGE_STEPS`): the rapid in and the feed behind it share the column.
        let m = path(&[
            [0.0061, 0.0033, -17.4702],
            [0.0058, 0.0029, -19.1824],
            [0.0064, 0.0031, plunges_at],
        ]);
        let (at, said) = row_rebuild_refusal(&tris, &m, radius)
            .expect("a solid block over the whole pass is material the row cuts");
        assert!((at[2] - plunges_at).abs() < 1e-9, "at the plunge's own depth: {at:?}");
        assert!(
            said.contains("under the part"),
            "the refusal says the row's moves are under the design's material: `{said}`"
        );
    }

    /// **A second-row estimate discounts leftovers already swept on that level (`t_d91daf34`).**
    #[test]
    fn a_second_row_estimate_discounts_leftovers_already_swept_on_that_level() {
        // A 12 x 6 mm bar with a 1.5 mm wide stub sticking out — a Ø4 mm rough mill (r=2) cannot
        // enter the stub, leaving it in `missed`. When an earlier row at the same level already
        // swept that stub, `level_remaining_after_swept` discounts it to ~0 so no second finisher
        // row is proposed.
        let main = Region::new(vec![vec![
            P2::new(0.0, 0.0),
            P2::new(12.0, 0.0),
            P2::new(12.0, 6.0),
            P2::new(0.0, 6.0),
        ]]);
        let stub = Region::new(vec![vec![
            P2::new(12.0, 2.0),
            P2::new(15.0, 2.0),
            P2::new(15.0, 3.5),
            P2::new(12.0, 3.5),
        ]]);
        let comb = main.union(&stub).expect("comb union");
        let missed = level_unreachable(&comb, 2.0);
        assert!(missed.area().abs() > 3.0, "wide mill leaves the 1.5 mm stub standing: {}", missed.area().abs());
        let discounted = level_remaining_after_swept(&missed, Some(&stub));
        assert!(
            discounted.area().abs() < missed.area().abs() - 3.0,
            "discounting the already-swept stub removes it from the leftover ({} -> {})",
            missed.area().abs(),
            discounted.area().abs()
        );
        // When the entire missed region was already swept by an earlier row, nothing remains and
        // `second_pass_earns_its_path` is never asked to propose a redundant tool change.
        let fully_swept = level_remaining_after_swept(&missed, Some(&comb));
        assert!(
            fully_swept.area().abs() <= LEVEL_SLIVER_MM2,
            "fully swept leftover must drop below LEVEL_SLIVER_MM2: {}",
            fully_swept.area().abs()
        );
    }
    #[test]
    fn row_disc_cuts_part_walks_arcs_without_false_chord_hits() {
        // Vertical circular boss of radius 4.5 mm centered at (0, 0), top at z = -4.7, floor at -7.9.
        let r_boss = 4.5_f64;
        let z_top = -4.7_f64;
        let z_bot = -7.9_f64;
        let segs = 64usize;
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        for k in 0..segs {
            let a0 = std::f64::consts::TAU * (k as f64) / (segs as f64);
            let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (segs as f64);
            let p0 = [r_boss * a0.cos(), r_boss * a0.sin()];
            let p1 = [r_boss * a1.cos(), r_boss * a1.sin()];
            // Top and bottom cap triangles (closed solid for vertical ray solidity test)
            tris.push([[0.0, 0.0, z_top], [p0[0], p0[1], z_top], [p1[0], p1[1], z_top]]);
            tris.push([[0.0, 0.0, z_bot], [p1[0], p1[1], z_bot], [p0[0], p0[1], z_bot]]);
            // Side wall quads
            tris.push([[p0[0], p0[1], z_bot], [p1[0], p1[1], z_bot], [p1[0], p1[1], z_top]]);
            tris.push([[p0[0], p0[1], z_bot], [p1[0], p1[1], z_top], [p0[0], p0[1], z_top]]);
        }
        let tool_r = 1.5875_f64;
        // Clear 90-degree arc at exact tangency radius R = r_boss + tool_r = 6.0875 mm:
        // A straight chord between 0° and 90° dips to 6.0875 / sqrt(2) = 4.30 mm (inside the boss!),
        // whereas walking the true circular arc never touches the boss.
        let r_clear = r_boss + tool_r + 0.01;
        let clear_motion = vec![
            cam_core::model::Segment::Feed { to: [r_clear, 0.0, -6.0], feed: 800.0, air_reentry: false },
            cam_core::model::Segment::Arc {
                to: [0.0, r_clear, -6.0],
                arc: cam_core::model::ArcSpec::new([0.0, 0.0], false),
                feed: None,
            },
        ];
        assert!(
            row_disc_cuts_part(&tris, &clear_motion, tool_r).is_none(),
            "a circular arc clearing a cylindrical boss must not falsely hit via straight-chord sagitta"
        );

        // An arc that genuinely overlaps the boss by 0.5 mm must still be caught.
        let r_hit = r_boss + tool_r - 0.5;
        let hit_motion = vec![
            cam_core::model::Segment::Feed { to: [r_hit, 0.0, -6.0], feed: 800.0, air_reentry: false },
            cam_core::model::Segment::Arc {
                to: [0.0, r_hit, -6.0],
                arc: cam_core::model::ArcSpec::new([0.0, 0.0], false),
                feed: None,
            },
        ];
        assert!(
            row_disc_cuts_part(&tris, &hit_motion, tool_r).is_some(),
            "an arc genuinely cutting into the boss must still be refused"
        );
    }

}


#[cfg(test)]
mod cam_wave3 {
    use super::*;
    use crate::cmd::cam_hold::Sections;
    use serde_json::json;

    fn block() -> Session {
        let mut s = Session::default();
        s.execute("solid.box", &json!({"length":40, "width":20, "height":8, "body_name":"Block"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Block".into() }];
        s
    }

    #[test]
    fn wave18_no_bulk_rougher_withholds_automatic_ball_finishing() {
        // Present a broad sloping residual to the selector. Measuring the
        // proposed rougher on the solid block must decline (no legal lane).
        let mut s = block();
        let size = [40., 20., 8.];
        let triangles = [[[-20., -10., -3.], [20., -10., -7.], [20., 10., -7.]], [[-20., -10., -3.], [20., 10., -7.], [-20., 10., -3.]]];
        let (target, _) = cam_verify::Target::build(&triangles, size, 0.2).unwrap();
        let ball = json!({"number":5,"kind":"ball","diameter":2.,"shank":3.175,"flute_length":12.,
            "overall_length":40.,"rpm":12000.,"feed":500.,"plunge":160.,"stepdown":0.3,"stepover":0.25});
        let flat = json!({"number":1,"kind":"flat","diameter":3.175,"flute_length":12.,
            "overall_length":40.,"rpm":12000.,"feed":620.,"plunge":160.,"stepdown":1.,"stepover":0.5});
        s.execute(
            "cam.job.create",
            &json!({"material":"aluminum_6061","stock":size,"face_allowance":0.,
            "part_offset":[0.,0.,0.],"tools":[flat,ball]}),
        )
        .unwrap();
        for with_flat in [true, false] {
            if !with_flat {
                s.execute("cam.tools.set", &json!({"tools":[ball]})).unwrap();
            }
            let mut ops = Vec::new();
            let mut warnings = Vec::new();
            surface_rest(&s, s.cam.as_ref().unwrap(), &target, &mut StockModel::blank(size), &mut ops, &mut warnings, None, "cam.plan");
            assert!(ops.is_empty());
            assert!(warnings.iter().any(|w| w.contains("3D finishing withheld")), "{warnings:?}");
            if with_flat {
                assert!(warnings.iter().any(|w| w.contains("rough3d refused")), "{warnings:?}");
            }
        }
    }

    // The two 0.18 mm inward detours are invisible on the 0.5 mm grid.
    // The swept tool history is the only evidence of both gaps.
    fn notched_slot() -> Session {
        let mut s = block();
        let points = [
            [-9.5, -0.5],
            [9.5, -0.5],
            [9.5, 0.5],
            [4.5, 0.5],
            [4.0, 0.32],
            [3.5, 0.5],
            [-3.5, 0.5],
            [-4.0, 0.32],
            [-4.5, 0.5],
            [-9.5, 0.5],
            [-9.5, -0.5],
        ];
        cut_slot(&mut s, &points, 0.0);
        s
    }

    fn cut_slot(s: &mut Session, points: &[[f64; 2]], tip: f64) {
        s.execute("cam.job.create", &json!({"material":"cpvc","face_allowance":0.0,"stock":[40,20,8]})).unwrap();
        s.execute(
            "cam.tools.set",
            &json!({"tools":[
                {"number":1,"diameter":1.0,"shank":3.175,"flute_length":6.0,"overall_length":40.0,
                 "rpm":14000,"feed":250,"plunge":80,"stepdown":1,"stepover":0.4},
                {"number":2,"kind":"chamfer","diameter":3.0,"shank":3.175,"tip_angle":90,"tip_diameter":tip,
                 "flute_length":10,"overall_length":40,"rpm":14000,"feed":250,"plunge":80,"stepdown":0.08,"stepover":0.3}
            ]}),
        )
        .unwrap();
        let path: Vec<_> = points.windows(2).map(|w| json!({"kind":"line","from":w[0],"to":w[1]})).collect();
        s.execute("cam.toolpath.add", &json!({"op":"trace","id":"slot","tool":1,"depth":3,"side":"on","path":path})).unwrap();
    }

    fn cad_channel() -> Session {
        channel_with_trace(0.65)
    }

    fn channel_with_trace(y: f64) -> Session {
        let mut s = Session::default();
        s.execute("sketch.create", &json!({"plane":"XY"})).unwrap();
        s.execute(
            "sketch.line",
            &json!({"points":[
                [-15,-8],[15,-8],[15,8],[-15,8],[-15,1.15],[-2,1.15],[-2,1.6],[-1,1.6],[-1,1.15],
                [10,1.15],[10,-1.15],[-1,-1.15],[-1,-1.6],[-2,-1.6],[-2,-1.15],[-15,-1.15],[-15,-8]
            ]}),
        )
        .unwrap();
        s.execute("sketch.finish", &json!({})).unwrap();
        s.execute("solid.extrude", &json!({"distance":8,"body_name":"Channel"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Channel".into() }];
        let points = [[-14., -0.65], [9.5, -0.65], [9.5, 0.], [-14., 0.], [-14., y], [9.5, y]];
        cut_slot(&mut s, &points, 0.2);
        s
    }

    #[test]
    fn cad_span_channel_leaves_both_uncut_notches() {
        let mut s = cad_channel();
        let (id, _) = plan_slot(&mut s);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let place = &s.cam.as_ref().unwrap().placement[&id];
        let coverage = &place.deburr_coverage[&place.edges[0].id];
        assert!(coverage.cad_parent.as_ref().unwrap().1);
        assert_eq!(coverage.spans.len(), 4);
        for span in &coverage.spans {
            assert!(span.iter().all(|p| (p.y.abs() - 1.15).abs() < 1e-6));
            assert!(span.iter().all(|p| p.x < -2.) || span.iter().all(|p| p.x > -1.));
        }
    }

    #[test]
    fn cad_span_accept_cache_and_reopen_match_preview() {
        for cached in [true, false] {
            let mut s = cad_channel();
            let (id, motion) = plan_slot(&mut s);
            let plan = s.cam_plan.as_mut().unwrap();
            assert!(plan.prefix.is_some());
            if !cached {
                plan.prefix = None;
            }
            s.execute("cam.plan.accept", &json!({})).unwrap();
            let job = s.cam.as_ref().unwrap();
            let reopened = crate::cmd::cam::job::plan_setup(&s, &job.setup, None, "doc.open").unwrap();
            for built in [job, &reopened] {
                assert_eq!(motion, built.operations.iter().find(|o| o.id == id).unwrap().segments);
                assert!(built.placement[&id].deburr_coverage.values().any(|c| c.cad_parent.is_some()));
            }
        }
    }

    #[test]
    fn cad_span_rejects_crest_inside_cleared_void() {
        // The Ø1 cutter reached Y=1.35, 0.20 beyond the upper CAD wall.
        // Only the two spans along the intact lower wall may survive.
        let mut s = channel_with_trace(0.85);
        let (id, _) = plan_slot(&mut s);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let place = &s.cam.as_ref().unwrap().placement[&id];
        let coverage = &place.deburr_coverage[&place.edges[0].id];
        assert!(coverage.cad_parent.is_some());
        assert_eq!(coverage.spans.len(), 2);
        assert!(coverage.spans.iter().flatten().all(|p| (p.y + 1.15).abs() < 1e-6));
    }

    #[test]
    fn cad_span_skipped_notch_silhouette_flank_gouge() {
        use cam_core::model::Segment;
        let mut s = cad_channel();
        let (id, _) = plan_slot(&mut s);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let verify = |s: &mut Session| s.execute("cam.verify", &json!({"cell_mm":0.1})).unwrap();
        assert_eq!(verify(&mut s)["checked"]["gouge_cells"], 0);

        // At the Y=1.60 notch wall, the first solid centre is Y=1.65.
        // A 90° cone with a 0.10 tip radius cuts 0.25-(0.25-0.10)=0.10
        // there, zero at Y=1.75. Its axis stays in the opening.
        let op = s.cam.as_mut().unwrap().operations.iter_mut().find(|op| op.id == id).unwrap();
        op.segments.extend([
            Segment::Rapid { to: [-1.6, 1.4, 5.0] },
            Segment::Feed { to: [-1.6, 1.4, -0.25], feed: 80.0, air_reentry: false },
            Segment::Feed { to: [-1.4, 1.4, -0.25], feed: 250.0, air_reentry: false },
            Segment::Rapid { to: [-1.4, 1.4, 5.0] },
        ]);
        let bad = verify(&mut s);
        assert!(bad["checked"]["gouge_cells"].as_u64().unwrap() > 0, "{bad}");
    }

    #[test]
    fn cad_span_feed_crossing_skipped_notch_is_a_gouge() {
        use cam_core::model::Segment;
        let mut s = cad_channel();
        let (id, _) = plan_slot(&mut s);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let verify = |s: &mut Session| s.execute("cam.verify", &json!({"cell_mm":0.1})).unwrap();
        let clean = verify(&mut s);
        assert_eq!(clean["checked"]["gouge_cells"], 0);
        let place = &s.cam.as_ref().unwrap().placement[&id];
        let edge = &place.edges[0];
        let top = [[[-20., -10., 0.], [20., -10., 0.], [20., 10., 0.]], [[-20., -10., 0.], [20., 10., 0.], [-20., 10., 0.]]];
        let (mut target, _) = cam_verify::Target::build(&top, [40., 20., 8.], 0.1).unwrap();
        target.intend_bevel(0, Some(&place.deburr_coverage[&edge.id]), &edge.rim, false, 0., 0.15, 0.15,
            cam_verify::Profile::Cone { tip_r: 0.1, cot: 1., radius: 1.5 });
        assert!(target.intended_at(0, 4., 1.24).is_finite());
        assert_eq!(target.intended_at(0, -1.5, 1.64), f64::NEG_INFINITY);
        // The axis is in air over the notch, but the flank bites both shoulders.
        let op = s.cam.as_mut().unwrap().operations.iter_mut().find(|o| o.id == id).unwrap();
        op.segments.extend([
            Segment::Rapid { to: [-2.3, 1.15, 5.] },
            Segment::Feed { to: [-2.3, 1.15, -0.7], feed: 80., air_reentry: false },
            Segment::Feed { to: [-0.7, 1.15, -0.7], feed: 250., air_reentry: false },
            Segment::Rapid { to: [-0.7, 1.15, 5.] },
        ]);
        let bad = verify(&mut s);
        assert!(bad["checked"]["gouge_cells"].as_u64().unwrap() > clean["checked"]["gouge_cells"].as_u64().unwrap());
    }

    fn plan_slot(s: &mut Session) -> (String, Vec<cam_core::model::Segment>) {
        let view = s.execute("cam.plan", &json!({"auto_load":false,"deburr":{"width":0.3}})).unwrap();
        let plan = s.cam_plan.as_ref().unwrap();
        let op = plan.ops.iter().find(|op| op.spec.op == "deburr").unwrap_or_else(|| panic!("{}", view["skipped"]));
        assert!(op.advisory.as_deref().unwrap_or("").contains("partial deburr"), "{:?}", op.advisory);
        (op.spec.id.clone(), op.motion.clone())
    }

    #[test]
    fn two_notches_split_the_cut_without_a_feed_across_either_gap() {
        use cam_core::model::Segment;
        let mut s = notched_slot();
        let (_, motion) = plan_slot(&mut s);
        let mut seen = [[false; 3]; 2];
        for pair in motion.windows(2) {
            let a = pair[0].to();
            assert!(!matches!(pair[1], Segment::Arc { .. }));
            if let Segment::Feed { to, .. } = pair[1]
                && to[2] < 0.0
                && to[1] > 0.9
            {
                for gap in [-4.0, 4.0] {
                    assert!(a[0].max(to[0]) < gap - 0.29 || a[0].min(to[0]) > gap + 0.29);
                }
                let span = if to[0] < -4.0 { 0 } else if to[0] > 4.0 { 2 } else { 1 };
                seen[usize::from(to[2] < -0.10)][span] = true;
            }
        }
        assert_eq!(seen, [[true; 3]; 2]);
    }

    #[test]
    fn trimmed_motion_matches_cached_fresh_and_reopened_plan() {
        for cached in [true, false] {
            let mut s = notched_slot();
            let (id, motion) = plan_slot(&mut s);
            let plan = s.cam_plan.as_mut().unwrap();
            assert!(plan.prefix.is_some());
            if !cached {
                plan.prefix = None;
            }
            s.execute("cam.plan.accept", &json!({})).unwrap();
            let job = s.cam.as_ref().unwrap();
            let reopened = crate::cmd::cam::job::plan_setup(&s, &job.setup, None, "doc.open").unwrap();
            for built in [job, &reopened] {
                let op = built.operations.iter().find(|op| op.id == id).unwrap();
                assert_eq!(motion, op.segments);
                assert!(!built.placement[&id].deburr_coverage.is_empty());
            }
        }
    }

    #[test]
    fn skipped_intervals_are_unmeasured_and_crossing_cuts_are_gouges() {
        use cam_core::model::Segment;
        let mut s = notched_slot();
        let (id, _) = plan_slot(&mut s);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let verify = |s: &mut Session| s.execute("cam.verify", &json!({"cell_mm":0.1})).unwrap();
        let clean = verify(&mut s);
        assert!(!clean["findings"].as_array().unwrap().iter().any(|f| matches!(f["kind"].as_str(), Some("edge_left" | "deburr_no_edge"))), "{clean}");
        // Isolate the bevel declaration from the trace on the synthetic blank.
        let place = &s.cam.as_ref().unwrap().placement[&id];
        let edge = &place.edges[0];
        let top = [[[-20., -10., 0.], [20., -10., 0.], [20., 10., 0.]], [[-20., -10., 0.], [20., 10., 0.], [-20., 10., 0.]]];
        let (mut target, _) = cam_verify::Target::build(&top, [40., 20., 8.], 0.1).unwrap();
        target.intend_bevel(
            0,
            Some(&place.deburr_coverage[&edge.id]),
            &edge.rim,
            false,
            0.0,
            0.15,
            0.15,
            cam_verify::Profile::Cone { tip_r: 0.0, cot: 1.0, radius: 1.5 },
        );
        assert!(target.intended_at(0, 0.0, 1.05).is_finite());
        assert_eq!(target.intended_at(0, 4.0, 1.05), f64::NEG_INFINITY);
        // A 90 degree cone offset 0.65 mm into the slot reaches a round
        // endpoint cap. Its radius at the top is 0.80 mm. At y = 1.05,
        // x = 0.15 is under the flank while x = 0.55 remains untouched.
        let cap = crate::cmd::cam_edges::DeburrCoverage {
            cad_parent: None,
            spans: vec![vec![P2::new(-2.0, 1.0), P2::new(0.0, 1.0)]],
            depth: 0.7,
        };
        target.intend_bevel(1, Some(&cap), &edge.rim, false, 0.0, 0.15, 0.15,
            cam_verify::Profile::Cone { tip_r: 0.1, cot: 1.0, radius: 1.5 });
        let expected = 0.15_f64.hypot(0.70) - 0.80;
        assert!((target.intended_at(1, 0.15, 1.05) - expected).abs() < 1e-8);
        assert_eq!(target.intended_at(1, 0.55, 1.05), f64::NEG_INFINITY);
        let op = s.cam.as_mut().unwrap().operations.iter_mut().find(|op| op.id == id).unwrap();
        op.segments.extend([
            Segment::Rapid { to: [3.6, 1.0, 5.0] },
            Segment::Feed { to: [3.6, 1.0, -0.5], feed: 80.0, air_reentry: false },
            Segment::Feed { to: [4.4, 1.0, -0.5], feed: 250.0, air_reentry: false },
            Segment::Rapid { to: [4.4, 1.0, 5.0] },
        ]);
        let bad = verify(&mut s);
        assert!(bad["checked"]["gouge_cells"].as_u64().unwrap() > clean["checked"]["gouge_cells"].as_u64().unwrap());
    }

    fn deburr_job(chamfer: bool) -> Session {
        let mut s = Session::default();
        s.execute("solid.box", &json!({"length":40, "width":40, "height":10, "body_name":"Plate"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
        s.execute(
            "cam.job.create",
            &json!({"material":"aluminum_6061", "face_allowance":0.5, "stock":[50.0,50.0,10.5]}),
        )
        .unwrap();
        if chamfer {
            s.execute(
                "cam.tools.set",
                &json!({"tools":[
                    {"number":1, "diameter":3.175, "shank":3.175, "flute_length":20.0, "overall_length":45.0,
                     "rpm":12000.0, "feed":400.0, "plunge":150.0, "stepdown":2.0, "stepover":1.6},
                    {"number":2, "kind":"chamfer", "diameter":6.0, "shank":6.0, "tip_angle":90.0,
                     "tip_diameter":0.0, "flute_length":20.0, "overall_length":50.0,
                     "rpm":12000.0, "feed":400.0, "plunge":150.0, "stepdown":1.0, "stepover":0.4}
                ]}),
            )
            .unwrap();
        }
        s
    }

    #[test]
    fn wave16_access_is_scoped_to_the_evaluated_body_frame_stock_and_flip() {
        use crate::cmd::cam_access::{DISCOVERIES, report};
        let mut s = Session::default();
        s.execute("solid.box", &json!({"length":40,"width":40,"height":4,"body_name":"Plate"})).unwrap();
        s.execute("solid.box", &json!({"length":30,"width":30,"height":2,"corner":[5,5,3.9],"body_name":"Pocket"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Plate","tools":["Pocket"],"operation":"cut"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
        s.execute("cam.job.create", &json!({"stock":[50,50,4],"face_allowance":0,"tool_diameter":3.175,"material":"pvc"})).unwrap();
        let initial = report(&s, s.cam.as_ref().unwrap(), &[], false);
        let floor = initial.required_features.iter().find(|f| f.kind == "shallow_recess").unwrap().face;
        s.execute("cam.toolpath.add", &json!({"op":"pocket","depth":0.1,"face":{"body":"Plate","index":floor}})).unwrap();
        let mut job = s.cam.as_ref().unwrap().clone();
        *s.cam_access.lock().unwrap() = Default::default();
        DISCOVERIES.with(|n| n.set(0));
        let fresh = report(&s, &job, &[], false);
        assert_eq!(fresh, report(&s, &job, &[], false));
        let changed = report(&s, &job, &job.setup.operations, true);
        assert_eq!(changed.required_features, fresh.required_features);
        assert!(changed.unmachined_features.is_empty());
        assert_eq!(changed.planned_setups, 1);
        let mut uncut = job.clone();
        uncut.operations[0].segments.clear();
        let missing = report(&s, &uncut, &uncut.setup.operations, true);
        assert!(!missing.unmachined_features.is_empty());
        assert_eq!(DISCOVERIES.with(|n| n.get()), 2);
        *s.cam_access.lock().unwrap() = Default::default();
        assert_eq!(changed, report(&s, &job, &job.setup.operations, true));
        job.stock.size[2] += 0.25;
        let _ = report(&s, &job, &[], false);
        job.frame.top += 0.25;
        let _ = report(&s, &job, &[], false);
        job.setup.placements.resize(2, Default::default());
        job.setup.placements[1].flip_axis = "y".into();
        let turned = report(&s, &job, &[], false);
        assert_eq!(DISCOVERIES.with(|n| n.get()), 10);
        *s.cam_access.lock().unwrap() = Default::default();
        assert_eq!(turned, report(&s, &job, &[], false));
        let mut other = deburr_job(false);
        other.cam_access = s.cam_access.clone();
        DISCOVERIES.with(|n| n.set(0));
        let different_body = report(&other, &job, &[], false);
        assert_ne!(different_body.required_features, turned.required_features);
        job.body = "absent".into();
        assert_eq!(report(&other, &job, &[], false).required_setups, 0);
        assert_eq!(DISCOVERIES.with(|n| n.get()), 3);
    }

    #[test]
    fn wave16_canonical_staging_matches_rebuild_and_rejects_divergence() {
        use crate::cmd::cam::job::{STAGED_HITS, plan_setup, plan_setup_staged};
        let mut s = deburr_job(true);
        s.execute("cam.plan", &json!({"auto_load":false, "deburr":true})).unwrap();
        let plan = s.cam_plan.as_ref().unwrap();
        let job = s.cam.as_ref().unwrap();
        let cmd = "cam.plan.accept";
        let start = start_staging(&s, job, 0, &[], None, cmd).unwrap();
        let staged = stage_rows(&s, start, 0, &plan.ops, 0, cmd, |row| {
            (row.state == "proposed").then(|| row.reason(plan))
        })
        .unwrap();
        let source = &staged.job;
        let proof = staged.inputs.as_ref().unwrap();
        assert!(proof.rows.len() >= 2);
        let fresh = plan_setup(&s, &source.setup, Some(source.machine.clone()), cmd).unwrap();
        let check = |candidate: &CamJob, inputs: &StagedInputs, expected: usize| {
            STAGED_HITS.with(|n| n.set(0));
            let built = plan_setup_staged(
                &s,
                &source.setup,
                Some(job),
                0,
                Some(source.machine.clone()),
                cmd,
                Some((candidate, inputs)),
            )
            .unwrap();
            assert_eq!(STAGED_HITS.with(|n| n.get()), expected);
            assert_eq!(built.operations, fresh.operations);
            assert_eq!(built.placement, fresh.placement);
            assert_eq!(built.setup, fresh.setup);
        };
        check(source, proof, proof.rows.len());
        // An actual exclusion on the incoming job must invalidate the
        // source before even the first staged operation is consumed.
        let mut previous = job.clone();
        let excluded = proof.rows.last().unwrap().spec.id.clone();
        previous.declined_ids.insert(excluded.clone());
        let with_exclusion = |source_rows| {
            plan_setup_staged(&s, &source.setup, Some(&previous), 0, Some(source.machine.clone()), cmd, source_rows).unwrap()
        };
        let reference = with_exclusion(None);
        STAGED_HITS.with(|n| n.set(0));
        let filtered = with_exclusion(Some((source, proof)));
        assert_eq!(STAGED_HITS.with(|n| n.get()), 0);
        assert!(!filtered.placement.contains_key(&excluded));
        assert_eq!(filtered.operations, reference.operations);
        assert_eq!(filtered.placement, reference.placement);
        let mut changed = source.clone();
        changed.operations.swap(0, 1);
        check(&changed, proof, 0);
        changed = source.clone();
        changed.tools[0].tool.diameter += 0.01;
        check(&changed, proof, 0);
        changed = source.clone();
        changed.stock.size[2] += 0.01;
        check(&changed, proof, 0);
        changed = source.clone();
        changed.declined_ids.insert(proof.rows[0].spec.id.clone());
        check(&changed, proof, 0);
        let mut inputs = proof.clone();
        inputs.rows[0].fallback = true;
        check(source, &inputs, 0);
        inputs = proof.clone();
        inputs.world = Weak::new();
        check(source, &inputs, 0);
        inputs = proof.clone();
        Arc::make_mut(&mut inputs.initial).cut_region(&job.region, 0.5);
        check(source, &inputs, 0);
    }

    #[test]
    fn wave16_measured_pocket_reuses_only_the_exact_core_request() {
        use crate::cmd::cam::plan::{POCKET_HITS, operation_with};
        let s = deburr_job(true);
        let job = s.cam.as_ref().unwrap();
        let stock = plan_start_stock(&s, job, 0, "cam.plan").unwrap();
        let spec = CamOperation {
            id: "trial".into(),
            tool: Some(1),
            depth: Some(3.0),
            ..planned_op("pocket")
        };
        let measured = measure(job, &spec, Some(&stock), None, "cam.plan").unwrap();
        let winner = measured.winner.as_deref().unwrap();
        let check = |row: &CamOperation, blank: &StockModel, expected: usize| {
            let fresh = plan_proposed(job, row, Some(blank), None, "cam.plan").unwrap();
            let mut context = PlanContext {
                winner: Some(winner),
                ..Default::default()
            };
            POCKET_HITS.with(|n| n.set(0));
            let reused = operation_with(job, row, None, None, None, Some(blank), None, "cam.plan", &mut context).unwrap();
            assert_eq!(POCKET_HITS.with(|n| n.get()), expected);
            assert_eq!(reused, fresh);
        };
        check(&spec, &stock, 1);
        let mut edited = spec.clone();
        edited.raster = true;
        check(&edited, &stock, 0);
        let mut skimmed = stock.clone();
        skimmed.cut_region(&Region::rect(job.stock.xy_bounds()), 0.5);
        check(&spec, &skimmed, 0);
    }

    #[test]
    fn wave16_shared_rims_match_repeated_discovery() {
        use crate::cmd::cam::plan::{DeburrContext, face_area_of, proposed_with};
        let mut s = deburr_job(true);
        s.execute("cam.plan", &json!({"auto_load":false, "deburr":true})).unwrap();
        let plan = s.cam_plan.as_ref().unwrap();
        let prefix = plan.prefix.as_ref().unwrap();
        let (job, stock) = (&prefix.staged.job, &prefix.staged.stock);
        let spec = &plan.ops[prefix.end].spec;
        let cmd = "cam.plan";
        let face = face_area_of(&s, job, spec, cmd).unwrap();
        let tool = &job.tool_for(spec.tool).unwrap().tool;
        let rims = DeburrContext::new(job, stock, 0, face.as_ref(), tool);
        assert!(!spec.edge_targets.is_empty());
        let check = |trial: &CamOperation| {
            let expected = plan_proposed_on_face(&s, job, trial, Some(stock), cmd).unwrap();
            let mut context = PlanContext {
                rims: Some(&rims),
                ..Default::default()
            };
            let got = proposed_with(&s, job, trial, Some(stock), cmd, &mut context).unwrap();
            assert_eq!(got, expected);
        };
        for target in &spec.edge_targets {
            let mut trial = spec.clone();
            trial.edges = vec![target.id.clone()];
            trial.edge_targets = vec![target.clone()];
            check(&trial);
        }
        check(spec);
        assert_eq!(rims.uses.get(), spec.edge_targets.len() + 1);
    }

    #[test]
    fn missing_deburr_tool_only_adds_the_original_refusal_and_never_stages() {
        let mut s = deburr_job(false);
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        let mut expected = s.cam_plan.clone().unwrap();
        assert!(expected.ops.iter().any(|op| op.state == "proposed"));
        expected.skipped.push(PlanSkip {
            feature: "auto-deburr (0.30 mm break)".into(),
            why: "no chamfer or V-bit is mounted in the rack for auto-deburr (mount a 90° chamfer/V-bit or pass `deburr: { allow_ball: true }`)".into(),
            ..PlanSkip::plain()
        });
        STAGE_WORK.with(|work| work.set((0, 0)));
        let actual = s.execute("cam.plan", &json!({"auto_load":false,"deburr":true})).unwrap();
        assert_eq!(STAGE_WORK.with(|work| work.get()), (0, 0));
        assert_eq!(actual, to_value(expected.view()).unwrap());
        assert!(s.cam_plan.as_ref().unwrap().prefix.is_none());
    }

    fn assert_same_stock(left: &StockModel, right: &StockModel) {
        let (a, b) = (left.field(), right.field());
        assert_eq!(a.depth, b.depth);
        assert_eq!(a.end, b.end);
        assert_eq!(a.cover, b.cover);
        assert_eq!(a.split_bands, b.split_bands);
        for i in 0..a.depth.len() {
            assert_eq!(a.non_disc_intervals.get(&i), b.non_disc_intervals.get(&i));
        }
        assert_eq!(a.checksum(), b.checksum());
    }

    #[test]
    fn cached_prefix_and_fresh_accept_match_including_motion_stock_and_findings() {
        let mut cached = deburr_job(true);
        let mut fresh = deburr_job(true);
        let params = json!({"auto_load":false,"deburr":true});
        cached.execute("cam.plan", &params).unwrap();
        fresh.execute("cam.plan", &params).unwrap();
        let plan = cached.cam_plan.as_ref().unwrap();
        let prefix = plan.prefix.as_ref().unwrap();
        assert!(!prefix.staged.built.is_empty());
        assert_eq!(plan.ops[prefix.end].spec.op, "deburr");
        let count = plan.ops.iter().filter(|op| op.state == "proposed").count();
        let suffix = plan.ops[prefix.end..].iter().filter(|op| op.state == "proposed").count();
        assert_eq!(suffix, 1);

        // Check the actual cached material before the mandatory rebuild can
        // mask a difference in the stock used for remapping deburr edges.
        let cmd = "cam.plan.accept";
        let start = start_staging(&cached, cached.cam.as_ref().unwrap(), 0, &[], None, cmd).unwrap();
        let direct = stage_rows(&cached, start, 0, &plan.ops[..prefix.end], 0, cmd, |op| {
            (op.state == "proposed").then(|| op.reason(plan))
        }).unwrap();
        assert_eq!(direct.built, prefix.staged.built);
        assert_eq!(direct.notes, prefix.staged.notes);
        assert_eq!(direct.released, prefix.staged.released);
        assert_same_stock(&direct.stock, &prefix.staged.stock);
        drop(direct);

        fresh.cam_plan.as_mut().unwrap().prefix = None;
        STAGE_WORK.with(|work| work.set((0, 0)));
        let reused = cached.execute("cam.plan.accept", &json!({})).unwrap();
        assert_eq!(STAGE_WORK.with(|work| work.replace((0, 0))), (0, suffix));
        let reference = fresh.execute("cam.plan.accept", &json!({})).unwrap();
        assert_eq!(STAGE_WORK.with(|work| work.get()), (1, count));
        assert_eq!(reused, reference);
        assert!(cached.cam_plan.as_ref().unwrap().prefix.is_none());
        let a = cached.cam.as_ref().unwrap();
        let b = fresh.cam.as_ref().unwrap();
        assert_eq!(a.setup, b.setup);
        assert_eq!(format!("{:?}", a.operations), format!("{:?}", b.operations));
        assert_eq!(format!("{:?}", a.placement), format!("{:?}", b.placement));
        let stock = |s: &Session, job: &CamJob| {
            let mut stock = plan_start_stock(s, job, 0, "cam.plan.accept").unwrap();
            replay_held_rows(s, job, 0, &mut stock, &mut Vec::new(), "cam.plan.accept");
            stock
        };
        let (a_stock, b_stock) = (stock(&cached, a), stock(&fresh, b));
        assert_same_stock(&a_stock, &b_stock);
        let verify = json!({"cell_mm":0.2});
        let a_report = cached.execute("cam.verify", &verify).unwrap();
        let b_report = fresh.execute("cam.verify", &verify).unwrap();
        assert!(a_report["findings"].is_array());
        assert_eq!(a_report["findings"], b_report["findings"]);
    }

    #[test]
    fn prefix_requires_all_rows_in_order_unchanged_specs_and_the_original_job() {
        let mut s = deburr_job(true);
        s.execute("cam.plan", &json!({"auto_load":false,"deburr":true})).unwrap();
        let plan = s.cam_plan.clone().unwrap();
        let prefix = plan.prefix.as_ref().unwrap();
        let job = s.cam.as_ref().unwrap();
        let ids: Vec<_> = plan.ops.iter().filter(|op| op.state == "proposed").map(|op| op.spec.id.clone()).collect();
        assert!(ids.len() >= 2);
        assert!(prefix.matches(&s, job, &plan, &ids, &[]));
        assert!(!prefix.matches(&s, job, &plan, &ids[..1], &[]));
        let mut reversed = ids.clone();
        reversed.reverse();
        assert!(!prefix.matches(&s, job, &plan, &reversed, &[]));
        let mut edited = plan.clone();
        edited.ops.swap(0, 1);
        assert!(!prefix.matches(&s, job, &edited, &ids, &[]));
        let mut edited = plan.clone();
        edited.ops[prefix.staged.built[0]].spec.cut.feed = Some(123.456);
        assert!(!prefix.matches(&s, job, &edited, &ids, &[]));
        let mut changed = job.clone();
        changed.setup.safe_z += 0.5;
        assert!(!prefix.matches(&s, &changed, &plan, &ids, &[]));
        let mut changed = job.clone();
        changed.stock.size[0] += 0.5;
        assert!(!prefix.matches(&s, &changed, &plan, &ids, &[]));
        s.revision += 1;
        assert!(!prefix.matches(&s, s.cam.as_ref().unwrap(), &plan, &ids, &[]));
        s.revision -= 1;
        let mut changed = s.cam.as_ref().unwrap().clone();
        changed.machine.name.push_str(" (edited)");
        assert!(!prefix.matches(&s, &changed, &plan, &ids, &[]));

        // A program change invalidates the prefix even if the setup is
        // identical. Restore this fixture so the partial accept tests only IDs.
        let old_job = s.cam.clone();
        job_changed(&mut s);
        assert!(!prefix.matches(&s, s.cam.as_ref().unwrap(), &plan, &ids, &[]));
        s.cam = old_job;
        assert!(prefix.matches(&s, s.cam.as_ref().unwrap(), &plan, &ids, &[]));

        // Even the first row alone must take the ordinary transactional path.
        STAGE_WORK.with(|work| work.set((0, 0)));
        s.execute("cam.plan.accept", &json!({"ids":[ids[0]]})).unwrap();
        assert_eq!(STAGE_WORK.with(|work| work.get()), (1, 1));
        assert!(s.cam_plan.as_ref().unwrap().prefix.is_none());
    }

    #[test]
    fn complete_prefix_is_reused_even_when_no_rim_passes_clearance() {
        let mut s = deburr_job(true);
        s.execute("cam.plan", &json!({"auto_load":false, "deburr":{"min_wall_clearance_mm":100.0}})).unwrap();
        let plan = s.cam_plan.as_ref().unwrap();
        assert_eq!(plan.prefix.as_ref().unwrap().end, plan.ops.len());
        assert!(plan.ops.iter().all(|op| op.spec.op != "deburr"));
        STAGE_WORK.with(|work| work.set((0, 0)));
        s.execute("cam.plan.accept", &json!({})).unwrap();
        assert_eq!(STAGE_WORK.with(|work| work.get()), (0, 0));
    }

    #[test]
    fn plastic_retool_rechecks_power_and_replaces_the_warning() {
        let mut s = block();
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC","face_allowance":2.0,"stock":[54.,34.,10.],"tools":[
                {"number":1,"diameter":3.175,"feed":1000.,"rpm":12000.},
                {"number":2,"diameter":6.,"shank":6.,"feed":1000.,"rpm":12000.}
            ]}),
        )
        .unwrap();
        // A 10 W test spindle can drive the smaller cutter at its preset but not the larger one.
        s.cam.as_mut().unwrap().machine.spindle.power_w = 10.;
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        let id = s.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.op == "face").unwrap().spec.id.clone();
        for slot in [1, 2, 1] {
            s.execute("cam.plan.set", &json!({"id":id,"tool":slot})).unwrap();
            let plan = s.cam_plan.as_ref().unwrap();
            let row = plan.ops.iter().find(|o| o.spec.id == id).unwrap();
            let power = cam_verify::power_of("CPVC", "face", row.tool_diameter, row.stepdown, row.stepover, row.feed, Some(10.)).unwrap();
            assert!(!power.fails(), "{power:?}");
            assert_eq!(row.spec.cut.stepdown, Some(row.stepdown));
            let note = format!("`{id}` was cut back");
            assert_eq!(plan.warnings.iter().filter(|w| w.starts_with(&note)).count(), usize::from(slot == 2));
            assert_eq!(row.advisory.as_deref().is_some_and(|a| a.contains(&note)), slot == 2);
            if slot == 2 {
                assert!(row.stepdown < 1.8);
                assert!(row.motion.iter().any(|seg| (seg.to()[2] + row.stepdown).abs() < 1e-6));
            }
        }
    }

    fn calibrated_face(projection: Option<f64>) -> Session {
        let mut s = block();
        s.execute("cam.job.create", &json!({
            "material":"CPVC","tools":[{"number":1,"diameter":3.175,"flute_length":10.,"overall_length":38.,
                "stickout_mm":projection,"substrate":"hss","core_ratio":0.75,"holder_compliance_um_per_n":0.5}]
        })).unwrap();
        s.execute("cam.toolpath.add", &json!({"op":"face"})).unwrap();
        s
    }

    #[test]
    fn wave15_calibration_validation() {
        for (k, v) in [("stickout_mm", json!(5.)), ("stickout_mm", json!(39.)), ("substrate", json!("other")),
            ("core_ratio", json!(0.39)), ("core_ratio", json!(1.01)), ("holder_compliance_um_per_n", json!(-1.))] {
            let mut s = block();
            let err = s.execute("cam.job.create", &json!({"tool_diameter":3.175,"overall_length":38.,(k):v})).unwrap_err();
            assert!(err.to_string().contains(k), "{err}");
        }
        let mut s = calibrated_face(None);
        assert!(s.execute("cam.job.set", &json!({"flex_fail_um":0.})).is_err());
        assert!(s.execute("cam.verify", &json!({"flex_fail_um":-1.})).is_err());
    }

    #[test]
    fn wave15_planner_verifier_calibration() {
        let mut s = calibrated_face(Some(22.));
        s.execute("cam.job.set", &json!({"material":"delrin"})).unwrap();
        let tool = &s.cam.as_ref().unwrap().tools[0];
        assert_eq!(tool.holder_start(), Some(22.));
        let beam = tool_beam(tool).unwrap();
        let v = s.execute("cam.verify", &json!({})).unwrap();
        let p = &v["flex"]["operations"][0];
        assert_eq!(p["substrate"], "hss");
        assert_eq!(p["core_ratio"], 0.75);
        let force = p["force_n"].as_f64().unwrap();
        let total = p["tool_um"].as_f64().unwrap();
        assert!((total - force * 1000. * beam.compliance).abs() < 1e-9);
        assert!((total - p["beam_um"].as_f64().unwrap() - force * 0.5).abs() < 1e-9);
    }

    #[test]
    fn wave15_calibration_cache_identity() {
        let mut s = calibrated_face(None);
        let verify = |s: &mut Session| s.execute("cam.verify", &json!({})).unwrap()["flex"]["operations"][0].clone();
        let old = verify(&mut s);
        assert_eq!(old["basis"], "estimated");
        let key = job_fingerprint(&s);
        s.execute("cam.tools.set", &json!({"tools":[{"number":1,"diameter":3.175,"flute_length":10.,"overall_length":38.,
            "stickout_mm":13.,"substrate":"hss","core_ratio":0.75,"holder_compliance_um_per_n":0.5}]})).unwrap();
        assert_ne!(key, job_fingerprint(&s));
        let new = verify(&mut s);
        assert_eq!(new["basis"], "measured");
        assert_eq!(new["total_um"], old["total_um"]);
        let once = s.execute("cam.verify", &json!({"flex_tools":[{"tool":1,"stickout_mm":22.}]})).unwrap();
        assert_eq!(once["flex"]["operations"][0]["stickout_mm"], 22.);
        assert_eq!(verify(&mut s), new);
    }

    #[test]
    fn wave15_calibrated_export_policy() {
        let mut s = calibrated_face(Some(13.));
        let dir = tempfile::tempdir().unwrap();
        let preview = json!({"path":dir.path().join("part.nc"),"preview":true});
        let once = s.execute("cam.verify", &json!({"flex_fail_um":0.001})).unwrap();
        assert_eq!(once["verdict"], "FLEX");
        s.execute("cam.gcode.export", &preview).unwrap();
        s.execute("cam.job.set", &json!({"flex_fail_um":0.001})).unwrap();
        let check = s.execute("cam.verify", &json!({"limit":1})).unwrap();
        assert!(check["failures"].as_u64().unwrap() > 0);
        assert!(s.execute("cam.gcode.export", &preview).is_err());
        s.execute("cam.job.set", &json!({"flex_fail_um":null})).unwrap();
        s.execute("cam.gcode.export", &preview).unwrap();
    }

    #[test]
    fn wave15_setup_sheet_calibration() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("setup.html");
        for (length, basis) in [(Some(22.), "measured"), (None, "estimated")] {
            let mut s = calibrated_face(length);
            let v = s.execute("cam.setup.sheet", &json!({"verify":false,"path":path})).unwrap();
            assert_eq!(v["sheet"]["tools"][0]["flex"]["basis"], basis);
            let phrase = if length.is_some() { "22.0 mm (measured)" } else { "estimated — confirm before cutting" };
            assert!(v["text"].to_string().contains(phrase));
            assert!(std::fs::read_to_string(&path).unwrap().contains(phrase));
        }
    }

    #[test]
    fn wave10_default_flute_limits_stickout() {
        let mut s = block();
        s.execute("cam.job.create", &json!({"material":"CPVC","stock":[54.,34.,8.],"tools":[{"number":1,"diameter":3.175}]})).unwrap();
        let tool = &s.cam.as_ref().unwrap().tools[0];
        assert!(tool.flute_length.is_none());
        assert_eq!(tool.tool.flute_length, 12.);
        let err = s.execute("cam.verify", &json!({"flex_tools":[{"tool":1,"stickout_mm":5.}]})).unwrap_err();
        assert!(err.to_string().contains("stickout"), "{err}");
    }

    #[test]
    fn wave15_single_cutter_rejects_nonpositive_lengths() {
        for field in ["flute_length", "overall_length"] {
            for length in [0., -1.] {
                let mut s = block();
                let err = s.execute("cam.job.create", &json!({"tool_diameter":3.175,"stickout_mm":22.,(field):length})).unwrap_err();
                assert!(err.to_string().contains(field), "{err}");
                assert!(s.cam.is_none());
            }
        }
    }

    #[test]
    fn wave15_auto_load_keeps_single_calibrated_cutter() {
        let mut s = rougher_plate();
        s.execute("cam.job.create", &json!({
            "material":"aluminum_6061","stock":[60.,60.,10.],"loadable":["o-flute-bits/spiral-o-6-32mm-bright"],
            "tool_number":1,"tool_diameter":3.175,"flute_length":14.,"rpm":12000.,"feed":400.,"plunge":150.,
            "stepdown":1.5,"stepover":1.2,"stickout_mm":18.,"substrate":"hss","core_ratio":0.7,"holder_compliance_um_per_n":0.5
        })).unwrap();
        let setup = &s.cam.as_ref().unwrap().setup;
        assert!(setup.tools.is_empty());
        let original = setup.tool.clone();
        let plan = s.execute("cam.plan", &json!({"auto_load":true})).unwrap();
        assert_eq!(plan["needs_loading"][0]["slot"], 2);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let job = s.cam.as_ref().unwrap();
        assert_eq!(job.setup.tools.len(), 2);
        assert_eq!(job.setup.tools[0], original);
        assert_eq!(job.tools[0].flex.length, 18.);
        assert_eq!(job.tools[1].number, 2);
        assert!(!job.tools[1].flex.measured);
    }

    fn rougher_plate() -> Session {
        let mut s = Session::default();
        s.execute("solid.box", &json!({"length":60,"width":60,"height":10,"body_name":"Plate"})).unwrap();
        s.execute("solid.box", &json!({"length":24,"width":24,"height":6,"corner":[18,18,5],"body_name":"Pocket"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Plate","tools":["Pocket"],"operation":"cut"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Plate".into() }];
        s
    }

    #[test]
    fn wave10_auto_loaded_rougher_reports_flex() {
        let mut s = rougher_plate();
        s.execute("cam.job.create", &json!({
            "material":"aluminum_6061","stock":[60.,60.,10.],"loadable":["o-flute-bits/spiral-o-6-32mm-bright"],
            "tools":[{"number":1,"diameter":3.175,"flute_length":14.,"rpm":12000.,"feed":400.,"plunge":150.,"stepdown":1.5,"stepover":1.2}]
        })).unwrap();
        let plan = s.execute("cam.plan", &json!({"auto_load":true})).unwrap();
        let load = &plan["needs_loading"][0];
        assert_eq!(load["slot"], 2);
        let row = plan["hold"]["rows"].as_array().unwrap().iter().find(|r| r["operation"] == load["cuts"][0]).unwrap();
        assert!(row["flex_um"].as_f64().is_some_and(|um| um > 0.));
    }

    fn flex_profile(flip: bool) -> Session {
        let mut s = block();
        let mut params = json!({"material":"aluminum_6061","stock":[54.,34.,8.],
            "tools":[{"number":1,"diameter":2.,"shank":3.175,"flute_length":14.}]});
        if flip {
            params["placements"] = json!([{}, {"flip":true}]);
            // This block's ordinal outline is entirely reserved for side B.
            // Give side A a facing operation of its own.
            params["stock"] = json!([54.,34.,8.5]);
            params["face_allowance"] = json!(0.5);
        }
        s.execute("cam.job.create", &params).unwrap();
        s.execute("cam.plan", &json!({"auto_load":false,"setup":0})).unwrap();
        s
    }

    #[test]
    fn wave13_partial_accept_requires_the_spring_predecessor() {
        let mut s = flex_profile(false);
        let ids: Vec<_> = s.cam_plan.as_ref().unwrap().ops.iter()
            .filter(|o| o.spec.op == "contour").map(|o| o.spec.id.clone()).collect();
        let [rough, finish, spring] = ids.as_slice() else { panic!("expected three outline rows") };
        let err = s.execute("cam.plan.accept", &json!({"ids":[spring]})).unwrap_err();
        assert!(err.to_string().contains(finish), "{err}");
        assert!(s.cam.as_ref().unwrap().operations.is_empty());
        s.execute("cam.plan.accept", &json!({"ids":[rough, finish]})).unwrap();
        s.execute("cam.plan.accept", &json!({"ids":[spring]})).unwrap();
        let job = s.cam.as_ref().unwrap();
        assert_eq!(&job.operations.last().unwrap().id, spring);
        assert!(job.operations[2].segments.len() < job.operations[1].segments.len());
    }

    #[test]
    fn wave13_spring_respects_rack_and_rubbing_floor_without_corner_feed() {
        let mut s = flex_profile(false);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let mut job = s.cam.as_ref().unwrap().clone();
        let mut spring = job.setup.operations.pop().unwrap();
        job.operations.pop();
        job.placement.remove(&spring.id);
        spring.corner_feed = false;
        job.setup.operations.last_mut().unwrap().corner_feed = false;
        job.material = "CPVC".into();
        let t = &mut job.tools[0];
        t.settings.rpm = Some(10_000.);
        t.tool.flutes = 1;
        t.settings.feed = 170.;
        t.settings.pin_feed = false;
        t.auto_rates = false;
        let rate = |job: &CamJob| plan_proposed_on_face(&s, job, &spring, None, "cam.plan").unwrap().0.settings.feed;
        assert_eq!(rate(&job), 170.);
        job.tools[0].auto_rates = true;
        // CPVC at D2, one tooth, 10k RPM. The 90% rate (153) is too low.
        let chip = cam_verify::material_chipload("CPVC", 2.).unwrap().0;
        let floor = (chip * cam_verify::CHIP_RUB_SHARE * 10_000.).ceil();
        assert!(floor > 153. && floor < 170.);
        assert_eq!(rate(&job), floor);
        job.tools[0].settings.pin_feed = true;
        assert_eq!(rate(&job), 170.);
    }

    #[test]
    fn wave13_refresh_cut_keeps_the_paired_rough_allowance() {
        let mut s = flex_profile(false);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let rough = s.cam.as_ref().unwrap().operations[0].id.clone();
        for params in [json!({"id":rough,"refresh_cut":true}), json!({"refresh_cut":true})] {
            s.execute("cam.toolpath.set", &params).unwrap();
            let job = s.cam.as_ref().unwrap();
            assert_eq!(job.setup.operations[0].cut.stock_to_leave, Some(0.15));
            assert_eq!(job.placement[&rough].stock_to_leave, 0.15);
            assert_eq!(job.operations.len(), 3);
            assert!(job.operations[2].segments.len() < job.operations[1].segments.len());
        }
    }

    #[test]
    fn wave13_cantilevered_outer_profile_auto_adds_finish_and_tab_safe_spring_pass() {
        let mut s = flex_profile(false);
        let plan = s.cam_plan.as_ref().unwrap();
        let profiles: Vec<_> = plan.ops.iter().filter(|o| matches!(o.target, Target::Outline { .. })).collect();
        assert_eq!(profiles.len(), 3, "{:?}", plan.warnings);
        assert_eq!(profiles.iter().map(|p| p.leave).collect::<Vec<_>>(), [0.15, 0., 0.]);
        assert!(profiles[0].spec.tabs.is_some());
        for p in &profiles {
            assert_eq!(p.spec.tabs, profiles[0].spec.tabs);
            assert!(p.spec.corner_relief && p.spec.smart_seam && p.spec.corner_feed);
            assert_eq!(p.spec.cut.stock_to_leave, Some(p.leave));
            assert_eq!(p.spec.depth, profiles[0].spec.depth);
        }
        assert!(profiles[2].feed < profiles[1].feed && profiles[2].motion.len() < profiles[1].motion.len(),
            "{:?}", profiles.iter().map(|p| (p.feed, p.motion.len())).collect::<Vec<_>>());
        assert_eq!(profiles[2].passes, 1);
        let spring = profiles[2].spec.id.clone();
        let motion = profiles[2].motion.clone();
        assert!(plan.hold.first_unheld.is_none());
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let job = s.cam.as_ref().unwrap();
        assert_eq!(job.operations.iter().find(|p| p.id == spring).unwrap().segments, motion);
        let v = s.execute("cam.verify", &json!({})).unwrap();
        assert_eq!(v["verdict"], "OK", "{}", v["findings"]);
        for count in ["gouge_moves", "clearance_moves", "fixture_moves", "obstacle_moves", "below_table_moves"] {
            assert_eq!(v["checked"][count], 0);
        }
        assert!(!v["flex"]["operations"].as_array().unwrap().iter().any(|p| p["op"] == spring), "{}", v["flex"]);
        let path = std::env::temp_dir().join("wave13-spring.nc");
        let posted = s.execute("cam.gcode.export", &json!({"path":path,"preview":true})).unwrap();
        assert_eq!(posted["readback"]["round_trip"], true);
        assert_eq!(posted["readback"]["same_findings"], true);
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        assert!(!s.cam_plan.as_ref().unwrap().ops.iter().any(|op| op.state == "proposed" && op.spec.id.contains("-spring")));
    }

    #[test]
    fn wave13_round_plug_requires_certified_attachment_before_spring() {
        let mut s = Session::default();
        s.execute("solid.box", &json!({"length":38,"width":10,"height":8,"body_name":"Neck"})).unwrap();
        s.execute("solid.cylinder", &json!({"base":[38,5,0],"radius":12,"height":8,"body_name":"Nose"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Neck","tools":["Nose"],"operation":"join"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Neck".into() }];
        s.execute("cam.job.create", &json!({"material":"CPVC","machine":"carvera_c1","stock":[64,38,8],
            "tools":[{"number":1,"kind":"flat","diameter":2.,"shank":3.175,"flutes":1,"flute_length":20.}]})).unwrap();
        // The default thin skin leaves an indeterminate sub-micron CAD overlap.
        // No follow-up may be proposed on that evidence.
        s.execute("cam.plan", &json!({"auto_load":false,"setup":0})).unwrap();
        assert_eq!(s.cam_plan.as_ref().unwrap().ops.iter().filter(|p| p.spec.op == "contour").count(), 1);
        s.execute("cam.plan", &json!({"auto_load":false,"setup":0,
            "outline":{"skin_mm":0.5,"tabs":{"count":3,"width":4,"height":1.5,"start_deg":15.}}})).unwrap();
        assert_eq!(s.cam_plan.as_ref().unwrap().ops.iter().filter(|p| p.spec.op == "contour").count(), 3);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let v = s.execute("cam.verify", &json!({})).unwrap();
        assert_eq!(v["verdict"], "OK");
        assert!(v["flex"]["max_um"].as_f64().unwrap() <= 30.);
        let path = std::env::temp_dir().join("wave13-round-plug.nc");
        let posted = s.execute("cam.gcode.export", &json!({"path":path,"preview":true})).unwrap();
        assert!(posted["readback"]["planned_arcs"].as_u64().unwrap() > 0);
        assert_eq!(posted["readback"]["same_findings"], true);
        assert_eq!(posted["readback"]["round_trip"], true);
    }

    #[test]
    fn wave13_nonfinal_flip_setup_never_gets_auto_spring_release() {
        let s = flex_profile(true);
        let job = s.cam.as_ref().unwrap();
        assert!(release_policy(job, 0) == ReleasePolicy::RetainForNextSetup);
        let plan = s.cam_plan.as_ref().unwrap();
        assert!(plan.hold.first_unheld.is_none());
        assert!(plan.ops.iter().all(|o| !matches!(o.target, Target::Outline { .. }) || o.spec.depth.unwrap() <= 6.5));
        assert!(!plan.ops.iter().any(|o| o.spec.id.contains("-spring")));
        // Exercise the policy directly even when the entire release is deferred.
        let single = flex_profile(false);
        let mut outline = single.cam_plan.as_ref().unwrap().ops.iter().find(|o| matches!(o.target, Target::Outline { .. })).unwrap().clone();
        outline.spec.cut.stock_to_leave = None;
        assert!(can_spring(single.cam.as_ref().unwrap(), &outline));
        assert!(!can_spring(job, &outline));
    }

    #[test]
    fn wave14_remaining_neck_sensitivity_and_automatic_contour_policy() {
        use cam_core::model::Segment;
        let mut stock = StockModel::blank([50., 10., 5.]);
        let wall = |to| [Segment::Rapid { to: [10., 0., -1.] }, Segment::Feed { to, feed: 320., air_reentry: false }];
        let check = |s: &StockModel, to| s.wall_sensitivity(&wall(to), 5., 3500.).unwrap();
        assert_eq!(check(&stock, [10., 4., -1.]), 0.);
        let to = [20., 0., -1.];
        let before = check(&stock, to);
        stock.cut_disc(cam_core::geom::P2::new(-10., 0.), 8., 4.8);
        assert!(check(&stock, to) > before);
        let s = flex_profile(false);
        let rows: Vec<_> = s.cam_plan.as_ref().unwrap().ops.iter().filter(|p| p.spec.op == "contour").collect();
        assert_eq!(rows.len(), 3);
        assert!(rows.iter().all(|p| p.spec.transition_feed));
        let old: CamOperation = serde_json::from_value(json!({"id":"old","op":"contour"})).unwrap();
        let saved = serde_json::to_value(old).unwrap();
        assert!(saved.get("transition_feed").is_none() && saved.get("parallel_mode").is_none());
    }

    #[test]
    fn wave13_legacy_contour_defaults_preserve_pinned_output() {
        let mut s = block();
        s.execute("cam.job.create", &json!({"material":"CPVC","stock":[54.,34.,8.]})).unwrap();
        let job = s.cam.as_ref().unwrap();
        let mut spec: CamOperation = serde_json::from_value(json!({"id":"legacy","op":"contour","side":"outside","depth":2.})).unwrap();
        assert!(!spec.corner_relief);
        assert!(serde_json::to_value(&spec).unwrap().get("corner_relief").is_none());
        let motion = |spec: &CamOperation| plan_proposed_on_face(&s, job, spec, None, "cam.plan").unwrap().0.segments;
        let legacy = motion(&spec);
        assert!(!legacy.iter().any(|s| matches!(s, cam_core::model::Segment::Arc { .. })));
        spec.corner_relief = true;
        assert_ne!(motion(&spec), legacy);
        spec.corner_relief = false;
        assert_eq!(motion(&spec), legacy);
    }

    #[test]
    fn wave10_finish_remeasured_unless_pinned() {
        let mut s = block();
        s.execute(
            "cam.job.create",
            &json!({"material":"aluminum_6061","stock":[54.,34.,8.],
            "tools":[{"number":1,"diameter":2.,"shank":3.175,"flute_length":14.}]}),
        )
        .unwrap();
        let plan = |s: &mut Session| {
            s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
            s.cam_plan.as_ref().unwrap().ops.iter().find(|op| matches!(op.target, Target::Outline { .. })).unwrap().clone()
        };
        s.cam.as_mut().unwrap().tools[0].settings.pin_feed = true;
        let pinned = plan(&mut s);
        s.cam.as_mut().unwrap().tools[0].settings.pin_feed = false;
        // Direct test-only changes to the mount bypass the command's cache invalidation.
        s.cam_plan = None;
        let light = plan(&mut s);
        assert!(light.stepdown < pinned.stepdown, "stepdown {}, pinned {}", light.stepdown, pinned.stepdown);
        // Unpinning restores the contour planner's own feed adjustment. Compare
        // the lightened path with that same unpinned contour at its original depth.
        let job = s.cam.as_ref().unwrap();
        let mount = &job.tools[0].settings;
        assert_eq!((pinned.feed, pinned.stepdown), (mount.feed, mount.stepdown));
        let stock = plan_start_stock(&s, job, 0, "cam.plan").unwrap();
        let original = measure_on(&s, job, &pinned.spec, Some(&stock), 0, "cam.plan").unwrap();
        assert_eq!(light.feed, original.settings.feed);
        assert_eq!(light.spec.cut.stepdown, Some(light.stepdown));
        assert!(light.passes > pinned.passes && light.motion.len() > pinned.motion.len());
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let verify = |s: &mut Session, params: Value| s.execute("cam.verify", &params).unwrap()["flex"]["max_um"].as_f64().unwrap();
        let default = verify(&mut s, json!({}));
        assert!(default > 0. && default <= 30.);
        let hss = verify(&mut s, json!({"flex_tools":[{"tool":1,"substrate":"hss"}]}));
        assert!((hss / default - 600. / 210.).abs() < 1e-8);
        assert_eq!(default, verify(&mut s, json!({})));
    }

    #[test]
    fn switching_material_releases_old_step_pins() {
        let mut s = block();
        s.execute("cam.job.create", &json!({"material":"PVC","tools":[
            {"number":1,"diameter":3.175,"stepover":0.8,"stepdown":0.6}
        ]})).unwrap();
        assert!(s.cam.as_ref().unwrap().setup.tools[0].step_pins.is_some());
        s.execute("cam.job.set", &json!({"material":"CPVC"})).unwrap();
        let job = s.cam.as_ref().unwrap();
        let rack = &job.setup.tools[0];
        assert!(rack.cut.is_none() && rack.step_pins.is_none());
        let face = plastic_roughing_defaults(job, &job.tools[0], true);
        assert_eq!((face.stepover, face.stepdown), (Some(3.175 * 0.60), Some(3.175 * 0.30)));
    }

    #[test]
    fn plastic_steps_and_pins() {
        let mut s = block();
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC", "tools":[
                {"number":1, "library":"o-flute-bits/spiral-o-3-175-17mm"},
                {"number":2, "diameter":3.175, "stepover":0.8, "stepdown":0.6}
            ]}),
        )
        .unwrap();
        let job = s.cam.as_mut().unwrap();
        for (mat, w, h, r) in [
            ("CPVC", 0.60, 0.30, 0.45),
            ("PVC", 0.60, 0.35, 0.50),
            ("Acetal", 0.65, 0.40, 0.50),
            ("Delrin", 0.65, 0.40, 0.50),
            ("HDPE", 0.65, 0.40, 0.50),
            ("Acrylic", 0.55, 0.25, 0.40),
        ] {
            job.material = mat.into();
            let tool = &job.tools[0];
            let face = plastic_roughing_defaults(job, tool, true);
            assert_eq!(face.stepover, Some(3.175 * w));
            assert_eq!(face.stepdown, Some(3.175 * h));
            let pocket = plastic_roughing_defaults(job, tool, false);
            assert_eq!(pocket.stepover, Some(3.175 * r));
            assert_eq!(pocket.stepdown, None);
            assert!(plastic_roughing_defaults(job, &job.tools[1], true).is_empty());
        }
        job.setup.tools[0].step_pins = None;
        assert!(plastic_roughing_defaults(job, &job.tools[0], true).is_empty());
    }

    #[test]
    fn open_level_uses_roughing_width_and_respects_pinned_steps() {
        let mut s = block();
        s.execute("solid.box", &json!({"length":10,"width":10,"height":2,"corner":[10,5,8],"body_name":"Boss"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Block","tools":["Boss"],"operation":"join"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Block".into() }];
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC","face_allowance":0.5,"stock":[48.,28.,10.5],"tools":[
                {"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"},
                {"number":2,"diameter":3.175,"stepover":0.8,"stepdown":0.6}
            ]}),
        )
        .unwrap();
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        let ops = &s.cam_plan.as_ref().unwrap().ops;
        let level = ops.iter().find(|o| matches!(o.target, Target::Level { .. }) && o.spec.op == "pocket").unwrap();
        assert_eq!(level.spec.cut.stepover, Some(3.175 * 0.45));
        let id = level.spec.id.clone();
        s.execute("cam.plan.set", &json!({"id":id,"tool":2})).unwrap();
        let changed = s.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.id == id).unwrap();
        assert_eq!((changed.stepover, changed.stepdown), (0.8, 0.6));
    }

    #[test]
    fn wave9_confined_pocket_solves_feed_rpm_power_and_pins() {
        let slot = Region::new(vec![vec![P2::new(0.,0.), P2::new(30.,0.), P2::new(30.,4.), P2::new(0.,4.)]]);
        let solve = |job: &CamJob, tool: &JobTool, spec: &CamOperation, h| {
            thermal_rates(job, tool, spec, confined_pocket(tool, spec, &slot, h)?)
        };
        for material in ["CPVC", "PVC"] {
            let mut s = block();
            s.execute("cam.job.create", &json!({"material":material,"stock":[50.,30.,8.5],"face_allowance":0.5,
                "tools":[{"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"}]})).unwrap();
            let job = s.cam.as_mut().unwrap();
            let mut tool = job.tools[0].clone();
            let mut spec = planned_op("pocket");
            let [rpm, feed, plunge] = solve(job, &tool, &spec, 7.).unwrap();
            assert_eq!(rpm % 500., 0.);
            assert!(rpm >= 1000. && rpm < tool.tool.rpm && feed < tool.settings.feed && plunge < tool.settings.plunge);
            let floor = cam_verify::material_chipload(material, 3.175).unwrap().0 * cam_verify::CHIP_RUB_SHARE;
            assert!(feed * 0.35 / rpm > floor && plunge / rpm > floor);
            let p = cam_verify::power_of(material, "pocket", 3.175, tool.settings.stepdown, 3.175, feed, Some(200.)).unwrap();
            assert!(p.watts <= 160.);
            assert!(solve(job, &tool, &spec, 1.).is_none());
            tool.settings.pin_feed = true;
            assert!(solve(job, &tool, &spec, 7.).is_none());
            tool.settings.pin_feed = false;
            spec.cut.rpm = Some(12000.);
            assert!(solve(job, &tool, &spec, 7.).is_none());
            spec.cut.rpm = None;
            job.machine.spindle.power_w = 0.01;
            assert!(solve(job, &tool, &spec, 7.).is_none());
            job.machine.spindle.power_w = 200.;
            tool.auto_rates = false;
            assert!(solve(job, &tool, &spec, 7.).is_none());
        }
    }

    #[test]
    fn wave21_cpvc_v10_rates() {
        let s = confined_proposal();
        let job = s.cam.as_ref().unwrap();
        let mut tool = job.tools[0].clone();
        tool.library = None;
        for (d, slow, n, expected) in
            [(1.5, 240., 8000., 6000.), (1.5, 280., 8000., 7000.), (3.175, 300., 10000., 7500.), (3.175, 360., 10000., 9000.)]
        {
            tool.tool.diameter = d;
            let target = cam_core::ops::thermal::Resin::Cpvc.target(cam_verify::material_chipload("cpvc", d).unwrap().0);
            let rates = coupled_rates(job, &tool, &planned_op("contour"), target, slow, 600., [n, 600., 240.]).unwrap();
            assert_eq!(rates, [expected, 600., 240.]);
        }
    }

    #[test]
    fn wave21_thermal_pins_and_limits() {
        let mut s = confined_proposal();
        let job = s.cam.as_mut().unwrap();
        let mut tool = job.tools[0].clone();
        let solve = |j: &CamJob, t: &JobTool| coupled_rates(j, t, &planned_op("bore"), 0.040, 240., 600., [8000., 600., 240.]);
        assert!(solve(job, &tool).is_some());
        tool.settings.pin_feed = true;
        assert!(solve(job, &tool).is_none());
        tool.settings.pin_feed = false;
        job.machine.spindle.min_rpm = 6500.;
        assert!(solve(job, &tool).is_none());
    }

    #[test]
    fn wave21_infeasible_adaptive_rpm_rejected() {
        let s = adaptive_plate("o-flute-bits/spiral-o-3-175-17mm");
        let job = s.cam.as_ref().unwrap();
        let plan = s.cam_plan.as_ref().unwrap();
        let row = plan.ops.iter().find(|o| o.spec.op == "adaptive").unwrap();
        let tool = &job.tools[0];
        assert!(row.spec.thermal_cut.is_none());
        assert!(plan.warnings.iter().any(|w| w.contains(&row.spec.id) && w.contains("retained original rates")), "{:?}", plan.warnings);
        let rates = coupled_rates(job, tool, &planned_op("adaptive"), 0.040, 144., 800., [8000., 800., 240.]).unwrap();
        assert_eq!(rates[0], 3500.);
        assert!(meets_thermal_target(144., rates[0], 1., 0.040));
        // The capped nominal feed re-prices this engagement-limited lane to F105.
        assert!(!meets_thermal_target(105., rates[0], 1., 0.040));
    }

    #[test]
    fn wave21_power_preview_survives_rejected_thermal_trial() {
        let mut s = confined_proposal();
        let mut plan = s.cam_plan.take().unwrap();
        let row = plan.ops.iter_mut().find(|o| o.spec.thermal_cut.is_some()).unwrap();
        let id = row.spec.id.clone();
        let old = row.motion.clone();
        let job = s.cam.as_ref().unwrap();
        let mut limited = job.clone();
        let tool = &job.tools[0];
        row.spec.thermal_cut = None;
        row.feed = tool.settings.feed;
        row.plunge = tool.settings.plunge;
        row.rpm = tool.tool.rpm;
        let d = row.tool_diameter;
        limited.machine.spindle.min_rpm = row.rpm;
        limited.machine.spindle.power_w = cam_verify::power_of("CPVC", "pocket", d, row.stepdown, d, row.feed, Some(200.)).unwrap().watts * 0.5;
        let mut warnings = Vec::new();
        let prior = row.stepdown;
        hold_power(&limited, std::slice::from_mut(row), &mut warnings);
        assert!(row.stepdown < prior && row.spec.thermal_cut.is_none());
        let held = plan_start_stock(&s, job, 0, "cam.plan").unwrap();
        price_thermoplastics(&s, &limited, None, &mut plan.ops, &held, &mut warnings, "cam.plan");
        let row = plan.ops.iter().find(|o| o.spec.id == id).unwrap();
        assert!(row.spec.thermal_cut.is_none());
        let motion = row.motion.clone();
        assert_ne!(motion, old);
        plan.prefix = None;
        s.cam_plan = Some(plan);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let op = s.cam.as_ref().unwrap().operations.iter().find(|op| op.id == id).unwrap();
        assert_eq!(motion, op.segments);
    }

    #[test]
    fn wave21_spring_rpm_restore() {
        let words = cam_post::spindle::spindle_plan([("T1", Some(9000.)), ("T1", Some(7500.)), ("T1", None)], [("T1", 10000.)], 3.);
        assert_eq!(words.iter().filter(|w| w.on).map(|w| w.rpm).collect::<Vec<_>>(), [9000., 7500., 10000.]);
        assert!(words.iter().all(|w| w.dwell_s == 3.));
    }

    fn thermal_slot() -> Session {
        let mut s = block();
        s.execute("solid.box", &json!({"length":24,"width":2.3,"height":8,"corner":[7,7,2.1],"body_name":"Tail"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Block","tools":["Tail"],"operation":"cut"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Block".into() }];
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC","stock":[50.,30.,8.],
            "tools":[{"number":3,"library":"o-flute-bits/spiral-o-1-5-8mm"}]}),
        )
        .unwrap();
        s.execute("cam.plan", &json!({"auto_load":false,"strategy":"offset"})).unwrap();
        s
    }

    #[test]
    fn wave21_face_sets_bore_order() {
        let mut s = block();
        for (name, y) in [("Low", 5.), ("High", 15.)] {
            s.execute("solid.cylinder", &json!({"base":[20,y,3],"radius":2.5,"height":6,"body_name":name})).unwrap();
        }
        s.execute("solid.combine", &json!({"target":"Block","tools":["Low","High"],"operation":"cut"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Block".into() }];
        s.execute("cam.job.create", &json!({"material":"CPVC","stock":[50.,30.,8.5],"face_allowance":0.5,
            "tools":[{"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"}]})).unwrap();
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        let ops = &s.cam_plan.as_ref().unwrap().ops;
        let pair = ops.windows(2).find(|w| w[0].spec.op == "face" && w[1].spec.op == "bore").unwrap();
        assert_eq!(pair[0].spec.tool, pair[1].spec.tool);
        assert!(matches!(&pair[1].target, Target::Bore { holes, .. } if holes.len() == 2));
        let (id, motion) = (pair[1].spec.id.clone(), pair[1].motion.clone());
        assert!(pair[0].motion.last().unwrap().to()[1] * motion[0].to()[1] > 0.);
        s.execute("cam.plan.accept", &json!({})).unwrap();
        assert_eq!(motion, s.cam.as_ref().unwrap().operations.iter().find(|op| op.id == id).unwrap().segments);
    }

    #[test]
    fn wave21_accept_reopen() {
        let mut s = thermal_slot();
        let row = s.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.op == "pocket").unwrap();
        let id = row.spec.id.clone();
        let motion = row.motion.clone();
        assert!(row.spec.thermal_cut.is_some());
        assert!(motion.windows(3).any(|w| w[0].to()[2] < -1. && w[1].to()[2] > 0. && w[2].to() == w[0].to()));
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let job = s.cam.as_ref().unwrap();
        let reopened = crate::cmd::cam::job::plan_setup(&s, &job.setup, None, "doc.open").unwrap();
        for built in [job, &reopened] {
            assert_eq!(motion, built.operations.iter().find(|op| op.id == id).unwrap().segments);
        }
        let v = s.execute("cam.verify", &json!({})).unwrap();
        assert!(!v.to_string().contains("chip_packing"), "{v}");
        let path = std::env::temp_dir().join("wave21-slot.nc");
        s.execute("cam.gcode.export", &json!({"path":path,"preview":true})).unwrap();
    }

    fn adaptive_plate(library: &str) -> Session {
        let mut s = rougher_plate();
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC","stock":[68.,68.,10.], "tools":[{"number":1,"library":library}]}),
        )
        .unwrap();
        s.execute("cam.plan", &json!({"auto_load":false,"strategy":"adaptive"})).unwrap();
        s
    }

    #[test]
    fn wave21_adaptive_thermal() {
        let s = adaptive_plate("o-flute-bits/spiral-o-1-5-8mm");
        let row = s.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.op == "adaptive").unwrap();
        assert!(row.spec.thermal_cut.is_some());
    }

    fn confined_proposal() -> Session {
        let mut s = block();
        s.execute("solid.box", &json!({"length":26,"width":4.5,"height":9,"corner":[7,7,1],"body_name":"Pocket"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Block","tools":["Pocket"],"operation":"cut"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Block".into() }];
        s.execute("cam.job.create", &json!({"material":"CPVC","stock":[50.,30.,8.5],"face_allowance":0.5,
            "tools":[{"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"}]})).unwrap();
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        s
    }

    #[test]
    fn wave9_infeasible_speed_still_holds_full_slot_power() {
        let mut s = confined_proposal();
        let mut row = s.cam_plan.as_ref().unwrap().ops.iter().find(|o| o.spec.thermal_cut.is_some()).unwrap().clone();
        let job = s.cam.as_mut().unwrap();
        let tool = &job.tools[0];
        row.spec.thermal_cut = None;
        row.feed = tool.settings.feed;
        row.plunge = tool.settings.plunge;
        row.rpm = tool.tool.rpm;
        let d = row.tool_diameter;
        let before = row.stepdown;
        let price = |width, ap, feed| cam_verify::power_of("CPVC", "pocket", d, ap, width, feed, Some(200.)).unwrap().watts;
        let watts = price(d, before, row.feed);
        job.machine.spindle.min_rpm = row.rpm; // No reduced grid point is feasible.
        job.machine.spindle.power_w = watts * 0.5;
        let limit = job.machine.spindle.power_w * 0.8;
        assert!(price(row.stepover, before, row.feed) < limit);
        let mut warnings = Vec::new();
        hold_power(job, std::slice::from_mut(&mut row), &mut warnings);
        assert!(row.spec.thermal_cut.is_none());
        assert!(row.stepdown < before && price(d, row.stepdown, row.feed) < limit);
        assert_eq!(row.spec.cut.stepdown, Some(row.stepdown));
        assert!(!warnings.is_empty());
    }

    #[test]
    fn wave9_pocket_preview_and_accepted_rates_match() {
        let mut s = confined_proposal();
        let ops = &s.cam_plan.as_ref().unwrap().ops;
        let row = ops.iter().find(|o| o.spec.thermal_cut.is_some()).expect("adaptive pocket");
        let id = row.spec.id.clone();
        let rates = [row.rpm, row.feed, row.plunge];
        s.execute("cam.plan.accept", &json!({})).unwrap();
        let job = s.cam.as_ref().unwrap();
        let op = job.operations.iter().find(|o| o.id == id).unwrap();
        assert_eq!([op.settings.rpm.unwrap(), op.settings.feed, op.settings.plunge], rates);
        let floor = cam_verify::material_chipload("CPVC", 3.175).unwrap().0 * cam_verify::CHIP_RUB_SHARE;
        assert!(op.segments.iter().all(|seg| match seg {
            cam_core::model::Segment::Feed { feed, .. } => *feed / rates[0] > floor,
            cam_core::model::Segment::Arc { feed, .. } => feed.unwrap_or(rates[1]) / rates[0] > floor,
            _ => true,
        }));
        // Check the posted spindle restoration and chip findings through readback, without force.
        let path = std::env::temp_dir().join("wave9-pocket.nc");
        s.execute("cam.gcode.export", &json!({"path":path,"preview":true})).unwrap();
    }

    #[test]
    fn proposals_keep_wall_flags_on_accept() {
        let mut s = block();
        s.execute("solid.box", &json!({"length":12,"width":10,"height":5,"corner":[10,5,5],"body_name":"Pocket"})).unwrap();
        s.execute("solid.combine", &json!({"target":"Block","tools":["Pocket"],"operation":"cut"})).unwrap();
        s.selection = vec![crate::Sel::Body { name: "Block".into() }];
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC","stock":[50.,30.,8.5],"face_allowance":0.5,
            "tools":[{"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"}]}),
        )
        .unwrap();
        s.execute("cam.plan", &json!({"auto_load":false})).unwrap();
        let ops = &s.cam_plan.as_ref().unwrap().ops;
        let face = ops.iter().find(|o| o.spec.op == "face").unwrap();
        assert_eq!(face.spec.cut.stepover, Some(3.175 * 0.6));
        assert!(milling_force(s.cam.as_ref().unwrap(), face).unwrap() > 0.);
        let proposed: Vec<_> = ops.iter().filter(|o| o.state == "proposed").map(|o| o.spec.clone()).collect();
        for kind in ["contour", "pocket"] {
            let op = proposed.iter().find(|o| o.op == kind).unwrap();
            assert!(op.corner_feed);
            assert_eq!(op.smart_seam, kind == "contour");
        }
        s.execute("cam.plan.accept", &json!({})).unwrap();
        for expected in proposed {
            let op = s.cam.as_ref().unwrap().setup.operations.iter().find(|o| o.id == expected.id).unwrap();
            assert_eq!((op.corner_feed, op.smart_seam), (expected.corner_feed, expected.smart_seam));
            assert_eq!(op.cut.stepover, expected.cut.stepover);
        }
    }

    #[test]
    fn carried_neck_flex_and_tailstock() {
        let mut s = block();
        s.execute(
            "cam.job.create",
            &json!({"material":"CPVC","rotary":{"shape":"square","side":22.,"length":60.},
            "placements":[{"a_deg":0.},{"a_deg":90.}],"tool_diameter":3.175}),
        )
        .unwrap();
        let job = s.cam.as_mut().unwrap();
        assert!(cantilever_job(job));
        let raw = StockModel::blank_of(job, 90.);
        let mut cuts = StockModel::blank(job.stock_envelope());
        cuts.cut_disc(P2::new(-10., 0.), 13., 17.);
        let carried = StockModel::carried_from_rotary(job, &[(0., cuts.field().clone())], 90., 1);
        let before = Sections::read(&raw);
        let after = Sections::read(&carried);
        let neck = before.neck_after(&after).expect("A0 neck survives rotation");
        let last = carried.grid().0 - 1;
        let (l, delta) = after.flex(last, 20., 3500.).unwrap();
        let mut warnings = Vec::new();
        rotary_advice(&mut warnings, neck < last, Some(("outer", l, delta)));
        assert_eq!(warnings.len(), 2);
        assert!(warnings[0].contains("earlier index") && warnings[1].contains("spring pass"));
        rotary_advice(&mut warnings, false, Some(("outer", l, 0.03)));
        assert!(warnings.is_empty());
        job.setup.rotary.as_mut().unwrap().tailstock = true;
        assert!(!cantilever_job(job));
    }
}

/// A part preview executes the same staging, rebuilding and settlement as two
/// sequential accepts. Only the completed job is exchanged with the live job.
struct PlanningContext {
    session: Session,
}

impl PlanningContext {
    fn stage(&mut self, q: &CamPlanParams, cmd: &'static str) -> Result<Plan> {
        let mut plan = build(&mut self.session, q, cmd)?;
        if plan.ops.iter().any(|o| o.state == "proposed") {
            self.session.cam_plan = Some(plan.clone());
            plan_accept(&mut self.session, &json!({}))?;
            let staged = self.session.cam.as_ref().ok_or_else(|| bad(cmd, "missing staged job"))?;
            // Settlement can discard a derived floor whose sweep gouges a
            // neighbouring wall. Carry only executable rows into the next
            // index. The final coverage pass must prove the floor is done.
            if staged.is_rotary() && let Some(settled) = &self.session.cam_plan {
                for row in settled.ops.iter().filter(|o| o.state == "declined") {
                    let id = &row.spec.id;
                    plan.warnings.push(format!("{id} declined by gouge settlement"));
                    plan.ops.retain(|o| &o.spec.id != id);
                    plan.order.before.retain(|v| v != id);
                    plan.order.after.retain(|v| v != id);
                    plan.hold.rows.retain(|r| &r.operation != id);
                    for level in &mut plan.levels {
                        if level.operation.as_ref() == Some(id) { level.state = "declined"; }
                    }
                }
            }
            for op in plan.ops.iter().filter(|o| o.state == "proposed") {
                if !staged.operations.iter().any(|o| o.id == op.spec.id) {
                    return Err(bad(cmd, format!("{} was declined during staging; correct the cut before planning the next side", op.spec.id)));
                }
            }
        }
        Ok(plan)
    }
}

fn coordinated_rotary(s: &Session, q: &CamPlanParams, job: CamJob, cmd: &'static str) -> Result<Plan> {
    if q.flip.is_some() || q.face.is_some() {
        return Err(bad(cmd, "rotary part planning selects the presented face at each configured angle"));
    }
    if !job.setup.operations.is_empty() {
        return Err(bad(cmd, "plan individual indices to extend an existing rotary job, or start with an empty job"));
    }
    let count = job.setup.setup_count();
    let last = u8::try_from(count - 1).map_err(|_| bad(cmd, "too many rotary indices"))?;
    let mut ctx = PlanningContext { session: s.scratch() };
    ctx.session.cam = Some(job);
    write_setup(&mut ctx.session);
    let mut result: Option<Plan> = None;
    for site in 0..=last {
        let mut request = q.clone();
        request.setup = Some(site);
        let next = ctx.stage(&request, cmd)?;
        if next.hold.status == "not modelled" {
            return Err(bad(cmd, format!("cannot certify workholding for rotary setup {}", site + 1)));
        }
        let current = ctx.session.cam.as_ref().ok_or_else(|| bad(cmd, "missing rotary job"))?;
        let angle = current.setup.index_of(usize::from(site));
        if release_policy(current, site) == ReleasePolicy::RotaryTabbedRelease
            && !next.ops.iter().any(|row| row.spec.op == "contour" && row.spec.tabs.is_some())
        {
            return Err(bad(cmd, format!("A{angle} needs a safe tabbed profile: {:?}", next.skipped.iter().map(|r| &r.why).collect::<Vec<_>>())));
        }
        if let Some(plan) = result.as_mut() {
            plan.stock_from.push_str(&format!(" A{angle}: {}", next.stock_from));
            plan.order.before.extend(next.order.before);
            plan.order.after.extend(next.order.after);
            plan.order.moved |= next.order.moved;
            plan.order.words.push_str(&format!(" A{angle}: {}", next.order.words));
            plan.hold.rows.extend(next.hold.rows);
            plan.loading.extend(next.loading);
            plan.ops.extend(next.ops);
            plan.levels.extend(next.levels);
            plan.skipped.extend(next.skipped);
            plan.warnings.extend(next.warnings);
        } else {
            result = Some(next);
        }
    }
    let mut plan = result.ok_or_else(|| bad(cmd, "no rotary indices"))?;
    if let Some(weak) = plan.hold.rows.iter().find(|row| !row.held) {
        return Err(bad(cmd, format!("{} leaves insufficient rotary support: {}", weak.operation, weak.words)));
    }
    if let Some(weak) = plan.hold.rows.iter().min_by(|a,b| a.bridge_mm.total_cmp(&b.bridge_mm)) {
        plan.hold.words = format!("All indexed passes retain the work. The narrowest bridge is {:.2} mm after {}.",
            weak.bridge_mm, weak.operation);
    }
    let staged = ctx.session.cam.as_ref().ok_or_else(|| bad(cmd, "missing rotary job"))?;
    let default = super::cam_field::DEFAULT_CELL_MM;
    let wanted = staged.finest_surface_cell().unwrap_or(default).min(default);
    let (cell, _) = super::cam::fit_field_cell(wanted, staged.stock_envelope());
    let check = super::cam::run_verify(&ctx.session, cell, None, 200, None, 0.)?;
    if check.failures > 0 || !check.access.part_complete {
        return Err(bad(cmd, format!("Rotary part: {}. {}. {}", check.verdict, check.unknown.join(", "),
            check.findings.iter().filter(|f| f.severity == "failure" || f.kind == "missed_material")
                .take(6).map(|f| format!("{:?} {}", f.at, f.why)).collect::<Vec<_>>().join(" "))));
    }
    let staged = ctx.session.cam.take().ok_or_else(|| bad(cmd, "missing staged rotary job"))?;
    let changes = |ids: &[String]| sequence::tool_changes(ids.iter().filter_map(|id| staged.placement.get(id).map(|p| p.tool)));
    plan.order.changes_before = changes(&plan.order.before);
    plan.order.changes_after = changes(&plan.order.after);
    plan.key = plan_key(q);
    plan.job = job_fingerprint(s);
    plan.access = check.access;
    plan.prefix = None;
    plan.coordinated = Some(Box::new(staged));
    Ok(plan)
}

fn coordinated(s: &mut Session, q: &CamPlanParams, cmd: &'static str) -> Result<Plan> {
    if q.setup.is_some() {
        return Err(bad(cmd, "scope part selects the setups; omit setup"));
    }
    let axis = q.flip.as_ref().and_then(|f| f.axis.as_deref()).unwrap_or("auto").to_ascii_lowercase();
    let mode = q.flip.as_ref().and_then(|f| f.mode.as_deref()).unwrap_or("auto");
    if !matches!(mode, "auto" | "required" | "always" | "never") || !matches!(axis.as_str(), "auto" | "x" | "y") {
        return Err(bad(cmd, "flip mode must be auto, required, always or never and axis must be auto, x or y"));
    }
    let mut a = q.clone();
    a.scope = None;
    a.flip = None;
    if s.cam.is_none() {
        build(s, &a, cmd)?;
    }
    let mut job = s.cam.clone().ok_or_else(|| bad(cmd, "create a CAM job first"))?;
    if job.is_rotary() {
        return coordinated_rotary(s, q, job, cmd);
    }
    let report = super::cam_access::report(s, &job, &job.setup.operations, false);
    if mode == "never" && report.flip_required {
        return Err(bad(cmd, "this part requires a flip; use scope setup to plan one side"));
    }
    if mode == "never" || (!report.flip_required && mode == "auto" && job.setup.setup_count() == 1) {
        return build(s, q, cmd);
    }
    if job.setup.operations.iter().any(|op| op.setup == 1) {
        return Err(bad(cmd, "remove Side B operations before replanning both sides"));
    }
    job.setup.placements.resize_with(2, Default::default);
    let b = &mut job.setup.placements[1];
    b.flip = true;
    if axis != "auto" {
        b.flip_axis = axis;
    }
    let mut ctx = PlanningContext { session: s.scratch() };
    ctx.session.cam = Some(job);
    write_setup(&mut ctx.session);
    a.setup = Some(0);
    let mut result = ctx.stage(&a, cmd)?;
    a.setup = Some(1);
    a.face = None;
    let second = ctx.stage(&a, cmd)?;
    let staged = ctx.session.cam.take().ok_or_else(|| bad(cmd, "missing staged job"))?;
    result.key = plan_key(q);
    result.job = job_fingerprint(s);
    result.access = super::cam_access::report(s, &staged, &staged.setup.operations, false);
    result.stock_from = format!("Side A: {}. Side B: {}", result.stock_from, second.stock_from);
    result.order.before.extend(second.order.before);
    result.order.after.extend(second.order.after);
    result.order.changes_before += second.order.changes_before;
    result.order.changes_after += second.order.changes_after;
    result.order.moved |= second.order.moved;
    result.order.words = format!("Side A: {} Side B: {}", result.order.words, second.order.words);
    result.loading.extend(second.loading);
    result.ops.extend(second.ops);
    result.levels.extend(second.levels);
    result.skipped.extend(second.skipped);
    result.warnings.extend(second.warnings);
    result.prefix = None;
    result.coordinated = Some(Box::new(staged));
    Ok(result)
}

#[derive(PartialEq, Eq)]
enum ReleasePolicy {
    RetainForNextSetup,
    RotaryRetain,
    RotaryTabbedRelease,
    Final,
}

fn release_policy(job: &CamJob, site: u8) -> ReleasePolicy {
    if job.is_rotary() {
        let i = usize::from(site);
        return if i > 0 && i + 1 == job.setup.setup_count()
            && (job.setup.index_of(i) - job.setup.index_of(0)).rem_euclid(360.) == 0.
        { ReleasePolicy::RotaryTabbedRelease } else { ReleasePolicy::RotaryRetain };
    }
    if usize::from(site) + 1 < job.setup.setup_count() { ReleasePolicy::RetainForNextSetup } else { ReleasePolicy::Final }
}
