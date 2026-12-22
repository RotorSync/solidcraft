//! The parameters and views of `cam.plan`: the operations proposed for a part, with a reason for
//! each, and the operator's edits to them before anything is cut.
//!
//! A plan is a **proposal**: it names the operations, the tool each one runs with, the depth it
//! cuts to and why it is there — and nothing joins the job until `cam.plan.accept` is given the
//! ids to take. The views here are what a panel draws and what a test asserts, so every number
//! that decides a cut is on them: the tool, the numbers that follow it, the time it costs, the
//! passes it makes, and the features the planner could **not** plan, with why.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::schema::cam::{CamFaceParam, CamJobView, CamToolParam};

/// The parameters of `cam.plan`.
///
/// With no job in the session, the fields a job needs are taken from here and one is created
/// (`cam.job.create`'s own path), so an imported part can be planned in one call. With a job,
/// they are ignored and the job is what is planned — replanning is `cam.plan` again.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamPlanParams {
    /// `setup` plans one placement. `part` stages the flat flip or all configured rotary indices atomically.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scope: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flip: Option<FlipParams>,
    /// Rough pocket strategy. Auto compares measured candidates.
    pub strategy: Option<String>,
    /// Entry mode for rough pockets.
    pub entry: Option<String>,
    /// Ramp angle in degrees.
    pub ramp_angle: Option<f64>,
    /// The face to plan, `{body, index}` (default: the selected face, or the top face of the body
    /// named by `body`). A job is planned on one face: features on another side are another setup.
    pub face: Option<CamFaceParam>,
    /// The body to plan when no face is named (default: the selected one).
    pub body: Option<String>,
    /// The blank, `[x, y, z]` mm, when a job has to be created (default: the body's box plus twice
    /// the margin).
    pub stock: Option<[f64; 3]>,
    /// Where the part sits in the blank, mm, when a job has to be created.
    pub part_offset: Option<[f64; 3]>,
    /// The material: the presets that give every tool its rpm, feed and stepdown come from it.
    /// **Required when a job has to be created**, and never defaulted to aluminium because the
    /// demo job used it — feeds, stepdowns and chiploads all follow from this one word.
    pub material: Option<String>,
    /// The machine profile to plan for (default: the session's active profile).
    pub machine: Option<String>,
    /// The rack to plan against, one tool per ATC pocket (default: the job's own rack). A plan
    /// names no tool the rack does not hold: a feature nothing mounted can cut is listed under
    /// `skipped` with the tool that would cut it and the pocket to swap.
    pub tools: Option<Vec<CamToolParam>>,
    /// The cutter diameter the stock is grown for when a job has to be created, mm.
    pub tool_diameter: Option<f64>,
    /// Extra material around the part when a job has to be created, mm.
    pub margin: Option<f64>,
    /// Material above the part the facing pass takes off, mm, when a job has to be created.
    pub face_allowance: Option<f64>,
    /// The floor every pocketing operation cuts to, mm below the top of the stock. Omitted, each
    /// feature's floor is read from the part's own geometry by casting a ray down the feature.
    pub depth: Option<f64>,
    /// Whether to work out the cost of every other cutter in the rack for each operation (default
    /// true). The alternatives are what makes "change the tool if I don't like it" an informed
    /// click: the time and the pass count each choice costs, or the engine's own words for why the
    /// cutter will not fit.
    pub alternatives: Option<bool>,
    /// Whether the plan may **add cutters to the rack** from the built-in library when the mounted
    /// ones cannot cut a feature, or cut it much more slowly (default true). The tools it would add
    /// are named under `needs_loading`, with the ATC pocket to put each in and what it buys, and
    /// `cam.plan.accept` mounts them — the operator loads the physical tools and the program is
    /// already correct.
    ///
    /// **What it may add is the job's `loadable` list, and nothing else.** The library is a
    /// catalogue of cutters that exist, not of cutters this machine has: a proposal outside the
    /// rack and the drawer is an `M6` to a pocket holding nothing, which is what the planner did
    /// on the board bracket with a phantom Ø1.6 Makera drill. A job that declares no `loadable`
    /// cutters therefore proposes none, and this flag makes no difference to it.
    ///
    /// `false` is today's planner exactly: it plans with the pockets the job already holds and adds
    /// nothing. So is a plan whose every operation the operator pinned with `cam.plan.set`.
    pub auto_load: Option<bool>,
    /// Which setup to plan: `0` (the default, side A) or the index of a later one — `1` is the blank
    /// turned over on a two-sided job, and a rotary job's `1`, `2`, … are its indexes.
    ///
    /// The plan is made against the part **as that setup leaves it**: on side B the face that
    /// pointed down is the one on top, so the features proposed are the ones the flip exposes and
    /// their coordinates are the second program's own. Every row the plan proposes carries that
    /// setup, so `cam.plan.accept` puts it in the second program and never in the first. Omitted is
    /// side A, and a job with one setup plans exactly as it always did.
    pub setup: Option<u8>,
    /// Which order the rows run in: `group` (the default) or `feature`.
    ///
    /// `group` puts every row that runs on one cutter together — the whole point of the pass this
    /// one field asks for. **A tool change is a reliability cost, not a cycle-time one**: every ATC
    /// call is a chance to seat the wrong tool, run a stale length offset, drop a pull-stud or trip
    /// the carousel, so three changes that buy ten seconds are three chances taken for nothing. On
    /// the pinned E13g rehearsal the feature order cost five changes and the grouped order costs
    /// two, on the same six operations, cutting the same material.
    ///
    /// Grouping never changes what an operation cuts. Each row is held to the material it was
    /// planned to meet, cell by cell and against the same stock model the planner measured it on;
    /// a grouping that would bury a row under material another row has not removed yet — or open
    /// material a row was planned to cut solid — is **refused**, the order is left exactly as it
    /// was, and the reply says which row, where and at what height. `feature` is the order the
    /// features were found in, which is what this planner did before the pass existed.
    pub order: Option<String>,
    /// **What the part must still be held by, after every row** (see [`CamHoldParams`]): the
    /// narrowest bridge its residual connecting material may come down to, and the least of that
    /// material a row may leave it standing on.
    pub hold: Option<CamHoldParams>,
    /// The release cut the plan proposes: the skin it leaves under the part and the tabs it leaves
    /// across the profile. Omitted, the plan uses the defaults it always had (a 0.2 mm skin, four
    /// 6 mm tabs 1.5 mm high, starting at 0°), and says so.
    pub outline: Option<CamOutlineParams>,
    /// **Plan on this body even though its own triangulation is degenerate** (default false): see
    /// `cam.job.create`'s `allow_degenerate`. The planner refuses such a body quoting
    /// `cam.machinability`'s own measurement, because every level it reads comes off that surface;
    /// this is the deliberate way past it for an operator who has decided to go ahead anyway.
    pub allow_degenerate: Option<bool>,
    /// **Opt-in automatic edge deburring**: `true` (default settings) or an object configuring
    /// break width, dihedral angle window (`min_angle_deg`..`max_angle_deg`), elevation scope
    /// (`"all"` or `"top"`), explicit tool slot, `allow_ball`, and floor clearance. Omitted or
    /// `false` leaves the plan unchanged.
    pub deburr: Option<CamAutoDeburrInput>,
}

/// Opt-in configuration for automatic edge deburring in `cam.plan`: either a plain boolean
/// (`deburr: true`) or a structured [`CamAutoDeburrParams`] object.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum CamAutoDeburrInput {
    Enabled(bool),
    Config(CamAutoDeburrParams),
}

/// Detailed settings for opt-in automatic edge deburring in `cam.plan`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamAutoDeburrParams {
    /// Edge break / chamfer width across the bevel face, mm (default: `0.3`).
    pub width: Option<f64>,
    /// Minimum dihedral angle (measured through material) to deburr, degrees (default: `60.0`).
    pub min_angle_deg: Option<f64>,
    /// Maximum dihedral angle (measured through material) to deburr, degrees (default: `115.0`).
    /// Sharp ~90° edges are broken while already-chamfered ~135° bevels are skipped.
    pub max_angle_deg: Option<f64>,
    /// Which machined elevation levels to deburr: `"all"` (default) or `"top"`.
    pub levels: Option<String>,
    /// Optional explicit ATC tool slot number to use for deburring.
    pub tool: Option<i64>,
    /// Allow falling back to a ball-nose endmill if no chamfer/V-bit is mounted (default: `false`).
    pub allow_ball: Option<bool>,
    /// Minimum vertical clearance between the chamfer tip and the floor below the wall, mm
    /// (default: `0.15`), preventing floor gouging on shallow steps.
    pub min_wall_clearance_mm: Option<f64>,
}

/// Validated, resolved auto-deburr parameters used internally by `cam_plan`.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedAutoDeburr {
    pub width: f64,
    pub min_angle_deg: f64,
    pub max_angle_deg: f64,
    pub all_levels: bool,
    pub tool: Option<i64>,
    pub allow_ball: bool,
    pub min_wall_clearance_mm: f64,
}

impl CamAutoDeburrInput {
    pub fn resolve(&self) -> Result<Option<ResolvedAutoDeburr>, String> {
        match self {
            CamAutoDeburrInput::Enabled(false) => Ok(None),
            CamAutoDeburrInput::Enabled(true) => Ok(Some(ResolvedAutoDeburr {
                width: 0.3,
                min_angle_deg: 60.0,
                max_angle_deg: 115.0,
                all_levels: true,
                tool: None,
                allow_ball: false,
                min_wall_clearance_mm: 0.15,
            })),
            CamAutoDeburrInput::Config(p) => {
                let width = p.width.unwrap_or(0.3);
                if !width.is_finite() || width <= 0.0 {
                    return Err(format!("`deburr.width` must be a positive finite millimetre value, got {width}"));
                }
                let min_angle_deg = p.min_angle_deg.unwrap_or(60.0);
                let max_angle_deg = p.max_angle_deg.unwrap_or(115.0);
                if !min_angle_deg.is_finite() || !max_angle_deg.is_finite() || min_angle_deg <= 0.0 || max_angle_deg >= 180.0 || min_angle_deg > max_angle_deg {
                    return Err(format!(
                        "`deburr` angle window [{min_angle_deg}, {max_angle_deg}]° must satisfy 0 < min_angle_deg <= max_angle_deg < 180"
                    ));
                }
                let all_levels = match p.levels.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
                    None | Some("all") => true,
                    Some("top") => false,
                    Some(other) => {
                        return Err(format!("`deburr.levels` must be `all` or `top`, not `{other}`"));
                    }
                };
                let min_wall_clearance_mm = p.min_wall_clearance_mm.unwrap_or(0.15);
                if !min_wall_clearance_mm.is_finite() || min_wall_clearance_mm < 0.0 {
                    return Err(format!(
                        "`deburr.min_wall_clearance_mm` must be non-negative and finite, got {min_wall_clearance_mm}"
                    ));
                }
                Ok(Some(ResolvedAutoDeburr {
                    width,
                    min_angle_deg,
                    max_angle_deg,
                    all_levels,
                    tool: p.tool,
                    allow_ball: p.allow_ball.unwrap_or(false),
                    min_wall_clearance_mm,
                }))
            }
        }
    }
}

/// **The holding section a part must keep, row by row.**
///
/// A job cut a lid loose mid-programme because nothing ever asked this question: the platter was
/// held by under a millimetre of wood for fifty minutes and then let go with a pocket still to run.
/// These are the numbers the plan judges by, stated here rather than buried in the planner, because
/// they are the operator's tolerances and no engine can know his machine's torque.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamHoldParams {
    /// The narrowest surviving bridge the part may be held by, mm (default 1.2).
    ///
    /// This is the width of the widest disc that will pass from the part to the blank's own edge
    /// through the material the rows have left, so a part held by a 0.4 mm finger still reads 0.4
    /// however long that finger is. The default is below the 1.5 mm tabs this build proposes —
    /// which is deliberate: it clears the tabs' own thickness without clearing the 0.2 mm skin a
    /// release cut leaves, so a plan held only by its skin is refused and one held on its tabs is
    /// not (see `cam_hold::Limits`).
    pub min_bridge_mm: Option<f64>,
    /// The least residual material — ligament — that may hold the part, mm² (default 0, off).
    ///
    /// The material in the same joined body as the part that is not the part's own footprint. It is
    /// reported beside the bridge rather than relied on: a part still buried in the blank reads the
    /// whole offcut here, and a part that *is* the blank's footprint reads near zero while being
    /// held on every side.
    pub min_area_mm2: Option<f64>,
}

/// The release cut a plan proposes: the skin under the part and the holding tabs across it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamOutlineParams {
    /// Skin left under the released part, mm (default 0.2). Enough to hold it while the tabs are
    /// cut, thin enough to trim with a knife or a second pass.
    pub skin_mm: Option<f64>,
    /// The tabs left across the profile — the plain contour's own object, `{count, width, height,
    /// start_deg}`. Omitted, four 6 mm tabs 1.5 mm high from 0°: the shape the Carvera program
    /// that cut `end_cap_r7` already left, which is the shape an operator here knows.
    ///
    /// `count: 0` is refused rather than read: a release cut that declares no hold would be a plan
    /// that cuts the part free by construction, and the honest way to say that is `hold` with a
    /// minimum of nothing, or no release cut at all.
    pub tabs: Option<crate::schema::cam::CamTabsParam>,
}

/// The parameters of `cam.plan.set`: one operation of the proposal, re-tooled.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CamPlanSetParams {
    /// The operation's id in the proposal (`cam.plan` → `ops[].id`).
    pub id: String,
    /// The ATC slot of the job tool it should run with instead (`cam.job` → `tools[].slot`). The
    /// operation is replanned on that cutter — rpm, feed, plunge, stepdown and stepover follow from
    /// the tool's material preset — and every other operation of the proposal is left alone. An
    /// impossible swap is refused by name, with the widest cutter that does fit.
    ///
    /// Omitted when only the allowance is being set.
    pub tool: Option<i64>,
    /// Material this operation leaves standing on the wall, mm. On a **roughing** pass this is the
    /// allowance a finishing pass takes off: changing it replans the rough and the finishing pass
    /// after it, whose whole job is that number. `0` takes the wall to size, which drops a
    /// finishing pass that would then have nothing left to cut. Setting it above `0` on a pass
    /// that has no finishing pass behind it plans one, on another cutter in the rack — a pass that
    /// leaves stock with nothing after it posts a part that is over size.
    pub allowance: Option<f64>,
}

/// The parameters of `cam.plan.accept`: which of the proposal's operations join the job.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamPlanAcceptParams {
    /// The proposal ids to take (`cam.plan` → `ops[].id`), in any order: they join the job in the
    /// proposal's own run order. Omitted takes every operation the plan proposes.
    pub ids: Option<Vec<String>>,
}

/// One operation of the proposal.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanOpView {
    pub setup: u8,
    /// The id the operation takes when it is accepted (`pocket-3`), and what `cam.plan.accept`
    /// names it by.
    pub id: String,
    /// `face`, `pocket`, `adaptive`, `contour`, `drill` or `bore`.
    pub kind: String,
    /// Why the planner put this operation here, in a sentence an operator can argue with: what the
    /// feature is, how big, how deep, and what the pass takes off.
    pub reason: String,
    /// The ATC slot it runs in.
    pub tool: i64,
    /// That tool's name, as the setup sheet prints it.
    pub tool_name: String,
    /// The library id of the mounted cutter this row names (`o-flute-bits/spiral-o-6-22mm-bright`),
    /// when the job's tool came from the library at all.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tool_library: Option<String>,
    /// `rack` — the planner's cutters come from the job's own ATC pockets; `load` — this operation
    /// runs on a cutter the plan proposes **loading** (see [`CamPlanLoadingView`]), which is not in
    /// the job's rack until `cam.plan.accept` mounts it. Reading the row without loading it is a
    /// program that assumes a tool the machine does not hold, which is why posting checks it
    /// (`cam.gcode.export` refuses a rack that does not match the operations).
    pub tool_from: String,
    /// `plan` when the planner chose the cutter, `operator` when the operator changed it (which a
    /// replan of the job keeps, and does not quietly put back).
    pub tool_source: String,
    /// What this pass is in the sequence: `rough` (it leaves an allowance standing), `finish` (it
    /// takes a roughing pass's allowance off the wall) or `single` (a feature with no second pass:
    /// the facing pass, a drill, a bore, the outline that releases the part).
    ///
    /// The last pass of a machined feature is light and the one before it is not; this is the
    /// field that says which is which, and a plan never labels the rougher's one pass as a finish.
    pub stage: String,
    /// Material this operation leaves standing on the wall, mm: the roughing pass's allowance, and
    /// `0` for a finishing pass, which takes the wall to size.
    pub stock_to_leave: f64,
    /// The id of the roughing operation whose allowance this finishing pass removes, when it
    /// follows one (`cam.plan` → `ops[].id`). A finishing pass is planned from what the rough left,
    /// so this is the operation it is planned against.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub finishes: Option<String>,
    /// The floor of the cut, mm below the top of the stock.
    pub depth: f64,
    /// Spindle speed, rpm: the tool's material preset.
    pub rpm: f64,
    /// Cutting feed, mm/min: the tool's material preset.
    pub feed: f64,
    /// Plunge feed, mm/min: the tool's material preset.
    pub plunge: f64,
    /// Axial depth of cut per pass, mm: the tool's material preset.
    pub stepdown: f64,
    /// Radial engagement between passes, mm.
    pub stepover: f64,
    /// How many Z levels the planned path cuts at.
    pub passes: u64,
    /// How long the operation is planned to take, seconds.
    pub est_seconds: f64,
    /// The same as `1m 04s`.
    pub clock: String,
    /// `false` for an operation the plan measured — its `passes`, `est_seconds` and `stepover`
    /// are the numbers its own toolpath resolves to. `true` for one **priced from geometry**: the
    /// feature is over the plan's work budget (rings, path, boundary size), so the row carries its
    /// ring count, path length and time worked out arithmetically, and `cam.plan.accept` generates
    /// the path. Accepting an estimated row costs the planning time the plan itself refused to
    /// spend while a panel was waiting.
    pub estimated: bool,
    /// What the row costs or suggests, when the plan owes the operator a sentence beyond its
    /// reason: the rings, path and time of a feature it priced instead of measured; the wider
    /// cutter that would clear it sooner; the skin and tabs an outline leaves. **Advice, not a
    /// refusal** — the operation is in the plan either way, and `skipped` is where a feature that
    /// is genuinely not cut is named.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub advisory: Option<String>,
    /// The face's loops this operation cuts, counting from 1: empty for the whole face and for a
    /// drill that takes every hole of its size.
    pub loops: Vec<u64>,
    /// **The face this row is about**, in the body's own face order, when it is not the job's own —
    /// the number `cam.toolpath.add` takes as `face`. A level below the machined face is a pocket on
    /// *that* face and names it; a hand-built copy of the row that dropped this number would clear
    /// the whole of the job's face at the level's depth, through the part. Absent for a row on the
    /// job's own face, which is where the request defaults to.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub face: Option<u64>,
    /// **The region this row cuts, in the spelling `cam.toolpath.add` takes back** — absent only for
    /// a whole-face operation, which names none. `cam.job` prints an operation's region for the same
    /// reason: a row can be handed to the engine whole, so what the plan says it will cut is what a
    /// hand-built copy of it cuts. That is not decoration on a **column** row
    /// ([`CamPlanRegionView::column`]): its mouth is a ring the machined face's loops cannot name, and
    /// without the ring the same row built by hand would clear the whole face at its depth.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub region: Option<CamPlanRegionView>,
    /// The area it clears, mm².
    pub area: f64,
    /// The holes a `drill` or a `bore` cuts, `Ø2.500 @ (44.81, 19.35)`.
    pub holes: Vec<String>,
    /// The hole diameter a drill or bore filters by, mm, when it names one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hole_diameter: Option<f64>,
    /// `proposed` — accepting it adds it to the job; `present` — the job already holds an operation
    /// for this feature, so accepting it would cut it twice.
    pub state: String,
    /// What the other cutters in the rack would cost on this same operation, so "I don't like that
    /// tool" is a choice with a price beside it.
    pub alternatives: Vec<CamPlanAltView>,
    /// **What this row leaves standing inside the region it claims, measured rather than assumed** —
    /// its own path swept at the cutter's radius, at a cell no coarser than 0.25 mm, over the very
    /// region the planner gave it. Absent only for a row priced from geometry, whose path does not
    /// exist yet; `cam.plan.accept` measures it then.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coverage: Option<CamPlanCoverageView>,
}

/// **Where one proposed row cuts**, in the words `cam.toolpath.add` accepts.
///
/// A plan row used to state the face's `loops` and a hole's `hole_diameter` and nothing else, so a
/// row whose boundary is not one of the face's loops — a column of stock standing in a through
/// opening, whose mouth is a ring the face does not carry — could not be built by hand at all: the
/// copy had no region to clip to and cut the whole face at the row's depth. This is that boundary,
/// and it is deliberately the same shape `cam.job` prints: `points` for a polygon or a traced ring,
/// `loops` for the face's own ordinals, and `column` when the boundary is a void of the part rather
/// than a patch of the machined face.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanRegionView {
    /// `loops`, `polygon`, `sketch` or `silhouette` — the same words `cam.job` prints.
    pub kind: String,
    /// The face's loop ordinals, counting from 1, when the region is named that way. Empty when the
    /// boundary is a polygon or a sketch (a sketch's loops are the drawing's, not the face's).
    pub loops: Vec<u64>,
    /// The boundary itself, `[[x, y], …]` mm in the stock frame: a drawn polygon, a traced release
    /// ring, or a through opening's own mouth. Empty for a region named by loops or a sketch.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub points: Vec<[f64; 2]>,
    /// **The stock standing in a hole of the part**, not a patch of the machined face: the row
    /// clears a column of blank from an opening right through the part, and `cam.toolpath.add`
    /// re-proves the claim against the part before it plans it.
    #[serde(default, skip_serializing_if = "is_false")]
    pub column: bool,
}

/// Whether this flag is `false`, so serde leaves it out of a reply it does not have to print.
fn is_false(v: &bool) -> bool {
    !*v
}

/// One operation's own coverage of the region it claims: area, height and the places it leaves.
///
/// The number an operator needs before posting is **height in millimetres**, not only area: a 0.1 mm
/// ridge is a witness mark and a 3.89 mm spire is a scrapped face, and both can be a hundredth of a
/// square millimetre of stock. `worst_mm` is the tallest material this row's own path leaves above
/// the floor it cuts to, `tolerance_mm` the height it promised, and `places` says where and why — a
/// cusp between passes, a corner the cutter's radius cannot enter, a passage narrower than the
/// cutter, or the map's own edge.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanCoverageView {
    /// The area the row claims, mm²: the region its path was planned over.
    pub claimed_mm2: f64,
    /// Of that, the area the row's own path sweeps with the cutter's radius, mm².
    pub covered_mm2: f64,
    /// The tallest material the row leaves above its floor and could have taken, mm.
    pub worst_mm: f64,
    /// The tallest material no path with this cutter takes — a corner tighter than its radius or a
    /// passage narrower than its diameter, mm. The row names it in `places` with its width and the
    /// cutter that would take it; it is not charged against `keeps_claim`, because no step, order or
    /// second row with this cutter takes it.
    pub limitation_mm: f64,
    /// The residual height the row promises, mm.
    pub tolerance_mm: f64,
    /// The cell the coverage was measured at, mm: **the plan map's own pitch**, the resolution its
    /// claim region is drawn at. A place thinner than this is not material the map can say is there.
    pub cell_mm: f64,
    /// The finer cell the same path was also read at, mm — the audit's own pitch, both in the record
    /// so the two can be compared rather than one replacing the other.
    pub fine_cell_mm: f64,
    /// How many places the finer read found, listed or not.
    pub fine_places_found: u64,
    /// Whether the row keeps its claim **when read at the finer cell** — the stricter verdict, kept
    /// so a row that only passes at the map's resolution cannot pass silently.
    pub fine_keeps_claim: bool,
    /// Of the finer read's places, how many the map's cell resolves away.
    pub subcell_places: u64,
    /// How much ground those places cover, mm².
    pub subcell_mm2: f64,
    /// The furthest any of them stands past the cutter's own edge, mm: the thickness of the worst
    /// whisker the map is too coarse to call a column.
    pub subcell_past_edge_mm: f64,
    /// Whether the row keeps its promise: nothing it could have cut is still standing above
    /// `tolerance_mm`, and the titled places below are the cutter's own limits, named.
    pub keeps_claim: bool,
    /// How many places were found, listed or not.
    pub places_found: u64,
    /// The places, worst first: a cusp between two passes, a corner or passage the cutter cannot
    /// enter, or a sliver under the map's own resolution.
    pub places: Vec<CamPlanCoveragePlaceView>,
    /// Material too thin for the audit's cell to resolve, mm²: the swept edge and the region's edge
    /// agreeing to less than the map, which is not a column and is reported apart from the rest.
    pub tangency_mm2: f64,
    /// The whole finding in one sentence, with every number in it.
    pub words: String,
}

/// One place a row leaves material standing, in the verifier's terms.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanCoveragePlaceView {
    /// `between_passes`, `fillet`, `passage`, `tangency` or `beyond_reach`.
    pub cause: String,
    /// Where the place is worst, mm in the stock frame.
    pub at: [f64; 2],
    /// How much of the claimed region stands here, mm².
    pub mm2: f64,
    /// The tallest material here above the row's floor, mm.
    pub stand_mm: f64,
    /// The nearest a pass of this row comes to it, mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub nearest_mm: Option<f64>,
    /// Across its narrow way, mm: the passage's width, or the corner's own extent.
    pub width_mm: f64,
    /// What to change, in the operator's units, with the cutter and the width in it.
    pub fix: String,
}

/// What one other cutter would cost on one proposed operation.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanAltView {
    /// The ATC slot.
    pub tool: i64,
    pub tool_name: String,
    /// Whether the operation can be planned on it at all.
    pub fits: bool,
    /// Why it cannot, in the engine's own words (the region it does not fit, the flute too short,
    /// the machine's limit), when it cannot.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub why: Option<String>,
    /// How long it would take, seconds. Absent when it does not fit.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub est_seconds: Option<f64>,
    /// The same as `1m 04s`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clock: Option<String>,
    /// How many passes it would make.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub passes: Option<u64>,
}

/// One cutter the plan proposes **loading** into the rack, and what it buys.
///
/// The planner already prefers what is mounted. This list is the other half of that rule: when the
/// mounted cutters cannot cut a feature, or cut it several times slower than a cutter the library
/// holds, the plan names the tool, the pocket to put it in, the operations that would run on it, and
/// the time it saves. The operator loads the physical cutter; `cam.plan.accept` mounts it in the
/// job's rack, so accepting the plan does by itself what he would otherwise do by hand.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanLoadingView {
    /// The ATC pocket to put it in: a free one, never one a mounted cutter already holds.
    pub slot: i64,
    /// The library tool's id, as `tool.library` names it
    /// (`o-flute-bits/spiral-o-6-22mm-bright`).
    pub library_id: String,
    /// The library tool's name, as the setup sheet prints it.
    pub name: String,
    /// Cutting diameter, mm.
    pub diameter: f64,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill`.
    pub kind: String,
    /// The ids of the proposed operations that would run on it (`cam.plan` → `ops[].id`).
    pub cuts: Vec<String>,
    /// What loading it buys, in one sentence: the feature, and the time against the mounted cutter.
    pub why: String,
    /// The time it saves against what is mounted, seconds. `0` when the mounted rack cannot cut the
    /// feature at all — then this tool is not a saving, it is the difference between the feature
    /// being in the program and being named as one the plan could not cut.
    pub saves_seconds: f64,
    /// The same as `saves 6m 12s`, or `turns a hole the rack cannot cut into one it can`.
    pub clock: String,
    /// The row in the operator's own words, in slot order on the setup sheet:
    /// `T3  Ø6.0 flat  spiral-3f-6.0  — the Ø26.6 pocket — saves ~6 min vs Ø3.175`.
    pub words: String,
}

/// **Where a refused loop lies in plan view**, mm in the job's stock frame — the centre and
/// half-extents `cam.verify` compares a failing place against when several refusals share one depth
/// (t_c271aceb). The doc-side twin is `solidcraft_doc::cam::CamSkipFootprint`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamPlanSkipFootprint {
    /// Centre of the loop, mm.
    pub centre: [f64; 2],
    /// Half the loop's bounding box, mm.
    pub half: [f64; 2],
}

impl From<solidcraft_doc::cam::CamSkipFootprint> for CamPlanSkipFootprint {
    fn from(f: solidcraft_doc::cam::CamSkipFootprint) -> Self {
        CamPlanSkipFootprint { centre: f.centre, half: f.half }
    }
}

/// A feature the plan could not cut, and why. Silence about a feature is the
/// failure this list exists to prevent: a hole nobody notices is not in the program.
///
/// Most entries are features no mounted cutter can make at all. A **level** can also appear while
/// the plan carries a row for it: a level whose row's cutter cannot enter one of its own passages,
/// with no narrower mill in the rack to take that passage down, keeps that material standing even
/// though most of the level is cut — and that is a fact about the program an operator has to be told
/// (its `feature` says which part of the level stands, and its `why` is the planner's sentence for
/// it). So a reader must not infer that a skip means no operation covers the feature.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanSkipView {
    /// The feature, as an operator would point at it: `the Ø3.400 hole at (43.09, 55.85)`.
    pub feature: String,
    /// Why it is not in the plan, and what would put it there — the nearest cutters, the pocket to
    /// swap, the operation to add by hand.
    pub why: String,
    /// How far below the top of the blank the level sits, when the skip is about a level: the
    /// number `cam.verify` joins its own reading of the same depth against, so material standing on
    /// a level the plan declined is reported as that decision rather than as a fresh refusal. Absent
    /// for a skip that is not about a level (a hole, the facing pass).
    ///
    /// A level the plan **partly** cleared is recorded at its floor too, and the material standing
    /// in its passage can sit well above that — more than the join's tolerance. The entry is then
    /// the planner's words, not a receipt for every place above the level: `cam.verify` measures the
    /// passage against the narrowest cutter mounted and needs no skip to agree with it.
    ///
    /// For a **mouth refused as a tapered wall** it is the foot the mouth's own ground bottoms out
    /// at (t_d206004d), and `opens_to_mm` is the end of the opening under its centre.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_mm: Option<f64>,
    /// **What kind of refusal it is**, so the list can be sorted and filtered without reading
    /// English: `face` (a face the reader could not interpret, so no operation can be planned over
    /// it), `level` (a level the plan could not clear), `feature` (a hole, pocket or outline the
    /// plan has no operation for) or `void` (a place the design leaves open right through the part
    /// that no row claimed and nothing mounted fits — the reconciliation pass names it rather than
    /// cutting into the wall round it). Empty only for an entry saved before the vocabulary existed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub kind: String,
    /// **The face it is about**, in the body's own face order — the number `cam.toolpath.add`'s
    /// `face` and `model.faces` hand out. Absent for a refusal that is not about one face.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face: Option<u64>,
    /// **The area it leaves standing**, mm², when the plan could measure it. Together with
    /// `depth_mm` this is the number an operator prices a refusal with: how much material, how
    /// high.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area_mm2: Option<f64>,
    /// **Where the opening under a refused mouth carries on to**, mm below the top of the blank:
    /// on a mouth the plan refused as a tapered wall, `depth_mm` is where the wall's own ground
    /// bottoms out at its foot, and this is the end of the void its centre opens into — the bore's
    /// bottom under a countersink. Both numbers are honest and they are different places; the
    /// refusal stands for both, and `cam.verify` joins a place to this skip by either.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub opens_to_mm: Option<f64>,
    /// **Where the refused loop lies in plan view** — its centre and half-extents, mm in the stock
    /// frame — when the refusal is about one loop.
    ///
    /// A part that repeats one feature writes the same depth (and often the same words) several
    /// times, so depth alone cannot say which of the six countersink mouths a failing place stands
    /// at; `cam.verify` quotes the refusal whose footprint holds the place. Absent for a refusal
    /// that is not about a loop (a hole set, an outline, a face).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub footprint: Option<CamPlanSkipFootprint>,
    /// **The widest disc that fits the ground this refusal leaves standing**, mm: the plan's own
    /// measurement of the same quantity `cam.verify` estimates off its grid. Present only when the
    /// plan measured it and it is narrower than the narrowest mill mounted — the case the check
    /// cannot decide from a cell — so the check can hold the refusal to a number rather than
    /// re-deriving fit from its own resolution (t_67ec2a83).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    /// Which setup's program it is a statement about: `0` is side A, `1` the blank turned over.
    /// A skip is about one program, so a panel showing side B does not list side A's features as
    /// its own.
    pub setup: u64,
}

/// **One level of the part the plan enumerated, and what it did with it.**
///
/// `cam.plan` walks the part's up-facing levels below the top of the stock on every run. What became
/// of each used to be readable only by inference — a row here, a refusal there, nothing at all for a
/// level that fell through a branch — and a level that fell through was the operator's to discover
/// with a caliper. This list is that enumeration answered: one entry per detected level, whatever the
/// outcome, so `levels[].state` is the whole story and nothing is missing from it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanLevelView {
    /// The face's index in the body's own face order.
    pub face: u64,
    /// Its height in the stock frame, mm (negative below the blank's top).
    pub z: f64,
    /// How far below the top of the blank it sits, mm — the number the sheet and a caliper both use.
    pub depth_mm: f64,
    /// Its area, mm², as the body's own face list gives it.
    pub area_mm2: f64,
    /// `planned`, `present`, `covered`, `declined` or `empty` (see `cam.plan`'s `PlanLevel`).
    pub state: String,
    /// The operation that cuts it, for `planned` and `present`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub operation: Option<String>,
    /// The planner's own sentence for a level it did not clear — the same words the matching
    /// `skipped` entry carries.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub why: Option<String>,
}

/// What `cam.plan` returns: the proposal, and nothing cut.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanResult {
    #[serde(flatten)]
    pub access: AccessReport,
    /// The body whose face was planned.
    pub body: String,
    /// Which setup the proposal is for: `0` is side A, `1` the blank turned over. Every row carries
    /// it into the job when it is accepted, so a plan of side B can never post in side A's program.
    pub setup: u64,
    /// The face's index in that body's face order.
    pub face: u64,
    /// The face's height in the stock frame, mm (negative: below the stock's top).
    pub face_z: f64,
    /// The area of the face, mm².
    pub face_area: f64,
    /// The material the numbers were taken for.
    pub material: String,
    /// The machine.
    pub machine: String,
    /// **The stock this proposal was measured against**, `[x, y, z]` mm. Setup A is measured from
    /// the job's blank; a later setup is measured from the block the setup before it leaves, turned
    /// over by the flip — the same block, cut on its other side. A plan whose depths are read
    /// against the wrong block cuts air where the material is gone and rams it where it is deeper
    /// than the plan believes, so the stock is reported rather than implied.
    pub stock_size: [f64; 3],
    /// Which block [`CamPlanResult::stock_size`] is, in the operator's words: "the job's blank,
    /// 160.00 × 160.00 × 26.00 mm, uncut …", or "setup a's cut stock, 160.00 × 160.00 × 26.00 mm,
    /// turned over front-to-back (about an axis along X): the face this setup cuts is the one that
    /// lay on the plate, and the material under it is what setup a left standing".
    ///
    /// The setup sheet prints the same sentence, so the page and the proposal cannot describe two
    /// different blocks.
    pub stock_from: String,
    /// Whether this call had to create the job to have something to plan (a plan creates the
    /// frame — blank, rack, material — and never an operation).
    pub created_job: bool,
    /// The plan in one line: `3 of 3 features planned — the facing pass, 1 pocket, the outline,
    /// with its skin and tabs`. What an operator asks for first ("did it do everything?"), and
    /// what two paragraphs under `skipped` cannot answer.
    pub summary: String,
    /// **The height every row of this plan promises**, mm: the tallest material a row's own path may
    /// leave standing above the floor it cuts to before the plan has to say so. Stated on the plan
    /// and printed on the setup sheet, because a tolerance nobody can read is not a promise. Each
    /// row's own reading is `ops[].coverage`.
    pub residual_tolerance_mm: f64,
    /// The operations proposed, in the order they would run: facing first, then the holes, then
    /// the pockets, then the outline that releases the part.
    pub ops: Vec<CamPlanOpView>,
    /// The features it could not plan, with why.
    pub skipped: Vec<CamPlanSkipView>,
    /// **Every level of the part the plan enumerated, and what it did with it** — `planned`,
    /// `present`, `covered`, `declined` or `empty`, one entry each, in the order the planner walked
    /// them (shallowest first). The refusals among them are also in `skipped`, which is what the
    /// sheet prints; this list is what answers "were all the levels accounted for?", including the
    /// ones no operation names.
    pub levels: Vec<CamPlanLevelView>,
    /// What an operator should know before accepting: a face with no material over it, a hole set
    /// that is one depth short of the others, a rack with one usable cutter.
    pub warnings: Vec<String>,
    /// The total time the proposed operations are estimated to take, seconds.
    pub est_seconds: f64,
    /// The same as `14m 54s`.
    pub clock: String,
    /// The rack the plan was worked out against: slot, name, diameter, shape. A proposal that
    /// names a tool outside this list is a plan the operator's pockets cannot run.
    pub rack: Vec<CamPlanToolView>,
    /// The cutters this plan proposes **loading** into free pockets, in slot order, each with what
    /// it buys. Empty when everything fits the mounted rack, when `auto_load: false`, when every
    /// operation is pinned, or when the job's `loadable` list does not name the cutter that would
    /// serve — a plan never proposes mounting a cutter the operator did not declare. Accepting the
    /// plan mounts them (`cam.plan.accept`), so the program and the rack never disagree about what
    /// the machine holds.
    ///
    /// Always present as a list, empty when there is nothing to load: a panel draws "nothing to
    /// load" from an empty list, and a missing key is a case every reader has to special-case.
    pub needs_loading: Vec<CamPlanLoadingView>,
    /// Whether the plan was allowed to add cutters to the rack at all (the request's `auto_load`,
    /// default true).
    pub auto_load: bool,
    /// **The run order, and what it costs.** The rows in the order the features were found, the
    /// order the program should run them in, and the tool changes each way — because a re-sort
    /// nobody can see is a re-sort nobody can argue with.
    pub order: CamPlanOrderView,
    /// **What held the part after every row**, and whether that was enough
    /// ([`CamPlanHoldView`]). Always present: a plan whose program can cut the part loose is the
    /// one thing an operator must never have to infer from a clean verdict.
    pub hold: CamPlanHoldView,
    /// **How much of this setup's program cuts material an earlier operation already removed**,
    /// measured row by row over the motion the program will post. Split into the part that is a
    /// legitimate radial shave (a roughing pass's allowance) and the part that is through nothing
    /// at all, because those are different faults and only the second one is money burnt.
    pub waste: CamPlanWasteView,
}

/// One setup's waste reading, printed by `cam.plan` and on the setup sheet.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanWasteView {
    /// The setup this program is: `0` side A, `1` the blank turned over.
    pub setup: u64,
    /// Which block the numbers were taken from, in the operator's words.
    pub stock_from: String,
    /// The grid the audit sampled at, mm.
    pub cell_mm: f64,
    /// Cutting travel (feed moves below the stock's top), mm.
    pub cutting_mm: f64,
    pub cutting_seconds: f64,
    pub cutting_clock: String,
    /// Travel over material an earlier operation had already removed, mm.
    pub waste_mm: f64,
    pub waste_seconds: f64,
    pub waste_clock: String,
    pub waste_pct: f64,
    /// **Of the waste: travel through nothing at all, as a percentage of the cutting.** This is the
    /// figure a ten-per-cent waste target is measured on; [`Self::waste_pct`] also counts the
    /// samples where the flank still shaves standing material, which every pass that follows the
    /// part's own wall does by geometry (see `cam_waste::Audit::void_pct`).
    pub void_pct: f64,
    /// Of the waste: the cutter's flank still met standing material (an allowance on a wall).
    pub allowance_mm: f64,
    pub allowance_seconds: f64,
    /// Of the waste: the whole cutter was in a pocket the program had already opened.
    pub void_mm: f64,
    pub void_seconds: f64,
    /// Of the waste: material the setup started without, because the previous setup took it.
    pub inherited_mm: f64,
    pub inherited_seconds: f64,
    /// The rows in run order. A row priced from geometry and not yet accepted is listed with
    /// `measured: false` — the plan cannot vouch for a path that does not exist yet.
    pub rows: Vec<CamPlanWasteRowView>,
    /// The rows with no path to measure, by id.
    pub unmeasured: Vec<String>,
    /// The reading in one sentence.
    pub words: String,
}

/// One operation's share of [`CamPlanWasteView`].
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanWasteRowView {
    /// The operation's id.
    pub id: String,
    /// `false` when the row has no path yet (priced from geometry), so its numbers are empty.
    pub measured: bool,
    pub cutting_mm: f64,
    pub cutting_seconds: f64,
    pub cutting_clock: String,
    pub waste_mm: f64,
    pub waste_seconds: f64,
    pub waste_clock: String,
    pub waste_pct: f64,
    pub allowance_mm: f64,
    pub allowance_seconds: f64,
    pub void_mm: f64,
    pub void_seconds: f64,
    pub inherited_mm: f64,
    pub inherited_seconds: f64,
    /// The row in one sentence, in the same numbers.
    pub words: String,
}

/// **The holding check, row by row.**
///
/// Taken off the same stock model the planner measures its rows against, after every row, so the
/// material it reads is the material that row leaves — whether the row was a release cut, a pocket
/// that crossed a tab, or a finish pass over a wall. It exists because on a real Carvera job the
/// lid was held by under a millimetre of wood for fifty minutes, cut free with a pocket still to
/// run, and nothing in the plan or the check said a word.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanHoldView {
    /// The narrowest bridge this plan allowed, mm.
    pub min_bridge_mm: f64,
    /// The least ligament this plan allowed, mm².
    pub min_area_mm2: f64,
    /// `held` — every row left the part joined to the blank by at least the minimum;
    /// `released at the end` — every row but the last did, and the last is the plan's own release
    /// cut, which is supposed to let the part go and is followed by nothing; `cannot hold` — some
    /// row before the end released it, and [`CamPlanHoldView::first_unheld`] names that row.
    pub status: String,
    /// The rows, in run order, with what each left and whether it was enough.
    pub rows: Vec<CamPlanHoldRowView>,
    /// The first row after which the part was no longer held, when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_unheld: Option<String>,
    /// The check in one sentence, which is what the operator reads first.
    pub words: String,
}

/// One row of [`CamPlanHoldView`]: what the part hung by once that row had run.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanHoldRowView {
    /// Nominal combined tool and workpiece flex in micrometres.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flex_um: Option<f64>,
    /// The operation (`plan-4-contour`).
    pub operation: String,
    /// Whether any material still joined the part to the blank.
    pub connected: bool,
    /// The widest bridge through it, mm; `0` when nothing joined.
    pub bridge_mm: f64,
    /// The connecting material that is not the part itself, mm².
    pub ligament_mm2: f64,
    /// Whether that met the plan's own minimum — the field the operator scans down.
    pub held: bool,
    /// The row's own sentence, in the same numbers.
    pub words: String,
}

/// One run order, before and after the pass that groups rows by cutter, with the cost of each.
///
/// Present on every proposal, so an operator can always see whether the program he is about to
/// accept is grouped and what it saved him. The count is the thing this card is about: a tool
/// change is a chance for the machine to get it wrong, so the cheaper order is the safer one.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanOrderView {
    /// The rows in the order the features were found, by id.
    pub before: Vec<String>,
    /// The rows in the order the program should run them, by id. Equal to `before` when nothing
    /// moved — including when the pass refused to move anything.
    pub after: Vec<String>,
    /// Tool changes the feature order costs: one for every row whose cutter is not the row
    /// before it's.
    pub changes_before: u32,
    /// Tool changes the proposed order costs.
    pub changes_after: u32,
    /// Whether the proposed order differs from the one the job has.
    ///
    /// This is a statement about the **proposal**, not about the program: a pinned job — or any
    /// call that did not apply the order — reports the order grouping would give with `moved: true`
    /// and leaves the program exactly as it was. `pinned` says the order is the operator's, and the
    /// sentence in `words` says whether anything was applied.
    pub moved: bool,
    /// Why the pass left the order alone, when grouping would have changed what a row cuts. Names
    /// the operation, the place and the surface, in the engine's own words — and in its own numbers,
    /// so a test asserts the height rather than a sentence. Absent when the order is safe, and
    /// absent when there was simply nothing to save.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub refused: Option<CamPlanRefusalView>,
    /// `true` when the run order in the job was set by hand (`cam.toolpath.move`) and no pass may
    /// rearrange it. The planner says what it would have done only when asked (`cam.order`).
    pub pinned: bool,
    /// The order in one sentence: `6 operations, 5 tool changes in feature order; grouped by
    /// cutter they need 2, so the program runs T3, T3, T3, T2, T1, T1`.
    pub words: String,
}

/// A grouping the sequencing pass would not take, named in numbers and in words.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanRefusalView {
    /// The row that would meet different material.
    pub operation: String,
    /// Where on the blank, mm in the stock frame (X and Y centred on the stock).
    pub at: [f64; 2],
    /// The Z the stock would stand at there under the grouped order, mm (0 at the blank's top).
    pub met: f64,
    /// The Z the row was planned against, mm.
    pub planned: f64,
    /// The row whose move is the reason — the one that would open that cell too early, or the one
    /// that no longer opens it in time. Empty when the pass cannot name a single row.
    pub opener: String,
    /// The same refusal in one sentence, which is what the operator reads.
    pub words: String,
}

/// One pocket of the rack the plan was planned against.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CamPlanToolView {
    pub slot: i64,
    pub name: String,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill`.
    pub shape: String,
    pub diameter: f64,
    /// Whether the planner can cut with it at all: a drill plunges and nothing else, and a V-bit is
    /// planned as the flat cutter it is.
    pub cuts: bool,
    /// The operations of this plan it is used by, by id.
    pub used_by: Vec<String>,
}

/// What `cam.plan.accept` returns.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamPlanAcceptResult {
    /// The job with the accepted operations on it, as `cam.job` reports it.
    pub job: Option<CamJobView>,
    /// The machine profile the job was planned for.
    pub machine: crate::machine::MachineProfile,
    /// Why the design's own setup could not be planned, when it could not.
    pub restore_error: Option<String>,
    /// The proposal ids that joined the job, in run order.
    pub accepted: Vec<String>,
    /// The proposal ids still on the table.
    pub remaining: Vec<String>,
    /// The program's own words for what is now planned, one line per accepted operation.
    pub notes: Vec<String>,
}

/// The parameters of `cam.order`: the run order of a job's operations, one block per cutter.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamOrderParams {
    /// Which setup's program to order: `0` (the default, side A) or a later setup's index. Only the
    /// rows that setup already holds move, and they move within the places those rows occupy — the
    /// other program's order is not this call's to change.
    pub setup: Option<u8>,
    /// `false` (the default) reports what the pass would do and touches nothing; `true` writes the
    /// order into the job.
    pub apply: Option<bool>,
    /// `true` also reports what grouping would cost on a job whose order was set by hand. A pinned
    /// job otherwise says only that its order is the operator's: a suggestion nobody asked for is
    /// how a panel starts nagging.
    pub advice: Option<bool>,
    /// `true` overrides a hand-set order — the operator asking for the grouped order in so many
    /// words. Without it, a pinned job is never rearranged.
    pub force: Option<bool>,
}

/// What `cam.order` returns: the job as it now stands, and the order the pass read, decided and
/// (when asked) wrote.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CamOrderResult {
    /// The job, as `cam.job` reports it. Untouched when `apply` was not asked for.
    pub job: Option<CamJobView>,
    /// The machine profile the job belongs to.
    pub machine: crate::machine::MachineProfile,
    /// Why the design's saved setup could not be planned, when it could not.
    pub restore_error: Option<String>,
    /// The run order before and after, the tool changes each way, and why nothing moved when
    /// nothing did.
    pub order: CamPlanOrderView,
}
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct FlipParams {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct AccessFeature {
    pub side: String,
    pub kind: String,
    pub face: usize,
    pub depth_mm: f64,
    pub centre: Option<[f64; 2]>,
    pub diameter_mm: Option<f64>,
    pub islands: usize,
    /// Slope measured from the machining plane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slope_deg: Option<f64>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct AccessReport {
    pub flip_required: bool,
    pub required_setups: usize,
    pub planned_setups: usize,
    pub required_features: Vec<AccessFeature>,
    pub unmachined_features: Vec<AccessFeature>,
    pub part_complete: bool,
    pub flip_instructions: Option<String>,
}
