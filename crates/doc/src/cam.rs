//! The CAM setup a design carries: what was set up to be machined, with what, and at which
//! numbers.
//!
//! This is the *input* side of a Manufacture job — the part, the blank and where the part sits
//! in it, the cutter, the cutting numbers, the clearance height and the operations in the order
//! they run — and nothing that is computed from it. The toolpaths are planned again from these
//! numbers against the design's own geometry, so a design reopened (or undone back to) a setup
//! gets the same job it had, and no stale segment of a changed part survives in the file.
//!
//! It is saved with the design rather than kept in a panel: a setup is what an operator would
//! otherwise retype, and it belongs to the part the way a feature does. Every field is optional
//! as far as serde is concerned (`#[serde(default)]`), so a document written before a field
//! existed loads with that field at its default rather than failing.

use serde::{Deserialize, Serialize};

/// A CAM setup: the body and face to machine, the blank, the cutter and the operations.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamSetup {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flex_fail_um: Option<f64>,
    /// The machine profile the job was planned for, as `machine.list` names it. Empty means
    /// "the session's active profile", which is what a setup that never chose one means.
    pub machine: String,
    /// The job's name, as the setup sheet prints it. Empty means the sheet names the job by the
    /// body and face it machines, which is what a setup set up before a name existed has.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub name: String,
    /// The body whose face is machined.
    pub body: String,
    /// That face's index in the body's own face order.
    pub face: u64,
    pub stock: CamStock,
    /// The job's first cutter. Kept as its own field because every single-tool job is this one
    /// tool, and because a document written before a job could hold several must keep opening.
    pub tool: CamTool,
    /// Every cutter of a multi-tool job, one per ATC slot.
    ///
    /// Empty — which is every setup written before jobs could hold more than one tool — means
    /// "the job has [`CamSetup::tool`] and that is all"; see [`CamSetup::tools`]. A multi-tool
    /// job writes its first tool into `tool` as well, so a reader that only knows the single-tool
    /// form still sees the cutter the program starts with.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tools: Vec<CamTool>,
    /// **The cutters this machine may actually be loaded with**, beyond the cutters already in
    /// [`tools`](Self::tools): library ids (`tool.library` prints them), as
    /// `["drill-bits/1-6-12mm-drill", "ball-endmills/makera-ball-endmill-6-12mm"]`.
    ///
    /// A plan's `auto_load` may only propose mounting a cutter this list holds. The rack is what
    /// the ATC really carries, so a library cutter that is not in it is a cutter that has to be
    /// chucked by hand — and a plan that proposes one is asking the operator to accept an `M6`
    /// to a pocket holding nothing. Empty — every setup written before this field existed, and
    /// every setup whose operator has not declared spares — means the plan proposes nothing:
    /// `needs_loading` is empty and the mounted rack is the plan.
    ///
    /// It is the *operator's* list, not the platform's: it names what is in his drawer and in a
    /// collet he owns, which no library and no machine profile can know.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub loadable: Vec<String>,
    /// The job's cutting numbers. An operation may override any of them.
    pub cut: CamCut,
    /// **Which of [`cut`](Self::cut)'s numbers the caller stated** when the job was created, by
    /// field name (`feed`, `plunge`, `stepdown`, `stepover`).
    ///
    /// The rest were filled from the blank's material preset — or from the engine's defaults, for a
    /// material the library publishes nothing for — and they are a *derivation*, not a decision.
    /// They are also the numbers a cutter of the rack that states none of its own runs at, so a job
    /// that later learns its material must be able to re-derive them instead of keeping the number
    /// it was born with. Empty on every setup written before this list existed, which reads as
    /// "nobody stated any of these": true of every job created before a material could name a
    /// preset.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cut_typed: Vec<String>,
    /// **How every operation of this setup gets down into the material, unless the operation says
    /// otherwise**: `auto` (the planner's choice, and what an empty field means), `helix`, `ramp`
    /// or `plunge`.
    ///
    /// This is a *preference*, not a command: an operation may carry its own (`CamOperation.entry`)
    /// and that one wins. When the planner cannot honour a preference — a ramp with no run to
    /// descend along, a helix in a hole with no room for one, a cutter whose row does not state the
    /// numbers an entry rests on — it says so on the operation's row, and where a plunge is the
    /// answer it prints the reason and the limit that forced it.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub entry: String,
    /// Height above the top of the stock the cutter flies to between cuts, mm. This is the
    /// clamp clearance: an operation's moves never go below it while travelling over the work.
    pub safe_z: f64,
    /// Height above the top of the stock the cutter retreats to at the end of an operation,
    /// mm. Never below [`CamSetup::safe_z`].
    pub retract_z: f64,
    /// The operations, in the order the program runs them.
    pub operations: Vec<CamOperation>,
    /// Where the blank sits for each setup of the job, in the plate's own frame.
    ///
    /// Empty — which is every setup written before a job could hold two — means one setup, the
    /// blank at [`CamStock::blank_xy`]. A two-sided job writes an entry per setup here: entry 0 is
    /// side A as the part is modelled, entry 1 is side B with the blank turned over. The
    /// operations name the setup they belong to ([`CamOperation::setup`]), so the same job carries
    /// both programs and each one is posted on its own.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub placements: Vec<SetupPlacement>,
    /// The 4th axis this blank is held in, when it is.
    ///
    /// Absent — which is every setup written before a rotary existed — is a blank clamped flat to
    /// the table, and the job plans and posts exactly as it always did. Present, the blank is a
    /// cylinder (or a square bar) held at the rotary centre, every setup is an index of that
    /// rotary (`placements[].a_deg`), and the post writes the A words between them.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotary: Option<CamRotary>,
    /// What the machine calls zero for this job.
    ///
    /// Absent — which is every setup written before an origin could be chosen — is the zero every
    /// program had: the blank's front-left corner in X and Y, its top face in Z. A setup that
    /// picks something else stores the pick, and the post subtracts it into every coordinate
    /// (`vendor/solidcraft-cam/post`, `emit::Frame`): the Carvera's dialect has no work offset, so
    /// the subtraction *is* the origin.
    #[serde(skip_serializing_if = "CamOrigin::is_default")]
    pub origin: CamOrigin,
    /// The probing routine the job runs before its first cut: what the wireless probe finds, and
    /// the numbers that bound it.
    ///
    /// Absent — which is every setup written before a probe routine existed — is a job that is
    /// zeroed by hand, and it posts exactly the program it posted before. A setup that asks for
    /// one stores *what to find* and the bound, and the post writes the `G38.2` sequence and the
    /// `G10 L2` that sets the zero from it at the head of the program.
    #[serde(skip_serializing_if = "CamProbe::is_default")]
    pub probe: CamProbe,
    /// The volumes the program must not enter: a clamp, a fixture plate, the rotary chuck, a part
    /// already bolted to the table, a feature that was finished in an earlier setup.
    ///
    /// Empty — which is every setup written before a keep-out could be declared — is a job that
    /// only has the part and the bench it stands on, and it posts exactly the program it posted
    /// before. A setup that declares one stores the volume in the **job's own frame** (X and Y
    /// centred on the blank, Z = 0 at its top, cutting negative), the safety margin it wants
    /// around it, and the name the finding, the setup sheet and the viewport all use.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub keepouts: Vec<CamKeepOut>,
    /// The **fixtures**: the vise jaws, the parallels and the clamps that really stand on the
    /// table, declared as the solids they are.
    ///
    /// A keep-out is a volume the operator asks the *planner* to route around — a guess at where
    /// something is, with a margin for the guess. A fixture is the thing itself: it is measured,
    /// it is drawn on the setup sheet, and the whole tool stack is swept against it. The two are
    /// separate lists because they answer different questions — "keep the tool out of this box"
    /// and "this is a vise jaw, do not hit it" — and a box drawn around a bench vise is mostly
    /// air.
    ///
    /// Empty — which is every setup written before a fixture could be declared — is a job whose
    /// only solid in the envelope is the blank, and it posts exactly the program it posted before.
    /// The entries are the same type as [`CamSetup::keepouts`]: the same box, cylinder, design
    /// body, plate-hole clamp and extruded prism.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub fixtures: Vec<CamKeepOut>,
    /// Which way the spindle turns, `"m3"` (clockwise seen from the spindle) or `"m4"`.
    ///
    /// Absent — which is every setup written before a rotation could be chosen, including every
    /// pinned job — is `M3`, the direction a right-hand cutter in a vertical mill runs at, and the
    /// direction every pass these jobs already posted was walked for. `M4` is real: a left-hand
    /// cutter, or a spindle wired the other way, turns the other way and every climb pass is the
    /// mirror image. Choosing it flips what the planner emits *and* what the post writes, because
    /// either one alone is a program that cuts conventional.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spindle: Option<String>,
    /// The features `cam.plan` could not cut, each with the reason and what would put it in the
    /// program — written here when a proposal is accepted, so the list outlives the session.
    ///
    /// A skip an operator cannot see after reopening the file is a check nobody runs: the plan's
    /// own list lived only in the reply and in the Toolpaths panel, and closing the design lost
    /// every feature the planner had named. The Simulate panel reads this to say what the
    /// program is not. Empty — which is every setup written before a plan could be accepted — is
    /// a job whose plan named nothing it could not cut, or one whose list was cleared by an edit
    /// that changed the program under it.
    #[serde(default, deserialize_with = "null_as_empty", skip_serializing_if = "Vec::is_empty")]
    pub skipped: Vec<CamSkip>,
    /// **What each row's own path was measured to leave**, one entry per pocket or adaptive row of
    /// this setup's program — written here when a proposal is accepted, beside the skips.
    ///
    /// A residual is a statement about the program that was proposed: the row claimed a region, and
    /// the planner's audit of its own moves says how tall the material it left inside that claim
    /// stands. It is saved because the setup sheet prints the promise ("no ridge taller than
    /// 0.05 mm") and must print the breach next to it; a list that lived only in `cam.plan`'s reply
    /// left the page asserting a promise the program broke. Empty — every setup written before the
    /// audit existed — is a program nobody has measured, and the sheet then says only what it can.
    #[serde(default, deserialize_with = "null_as_empty", skip_serializing_if = "Vec::is_empty")]
    pub residual: Vec<CamResidual>,
    /// **The leftover material the operator has looked at and accepted**, one record per place,
    /// each carrying the reason it is accepted.
    ///
    /// Leftover material — `missed_material` and `unfinished_allowance` — is the one class of
    /// `cam.verify` failure that is a judgement rather than a fault: a passage too narrow for the
    /// rack, a depth handed to a second setup, a level deliberately left as a shoulder. An
    /// operator who has made that decision should post without defeating the exporter, because a
    /// check that has to be forced on every post teaches people to force it without reading — and
    /// that is how the one dangerous refusal gets clicked through.
    ///
    /// So the list is **per place, with a reason**, not a category switch: an acceptance names the
    /// kind of finding, the operation and the place, and it excuses that one finding and nothing
    /// else. The kinds a record may name are exactly the two leftover classes; a gouge, a collision,
    /// a cut through the part or a machine limit is not something an acknowledgement can carry,
    /// because accepting it is accepting a broken part or a crash.
    ///
    /// Empty — every setup written before an acknowledgement could be recorded — posts exactly the
    /// program it posted before: nothing acknowledged, every failure still stops the post.
    #[serde(default, deserialize_with = "null_as_empty", skip_serializing_if = "Vec::is_empty")]
    pub accepted: Vec<CamAccepted>,
    /// Whether the run order was set **by hand** — `cam.toolpath.move` — and is therefore the
    /// operator's and no planner's to rearrange.
    ///
    /// A move is a decision: the row was put where the operator wants it, and a plan or an
    /// ordering pass that quietly re-sorted it would be overruling the one person who can see the
    /// machine. While this is set `cam.order` reports the order and moves nothing (unless the
    /// caller passes `force: true`, which is the operator asking for the grouped order in so many
    /// words), and it says nothing about a cheaper order unless `advice: true` asks.
    ///
    /// Absent — which is every setup written before the ordering pass existed, and every setup
    /// whose order was only ever the planner's — is `false`: the order is nobody's in particular
    /// and may be grouped. The flag survives a save, because the decision does.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub order_pinned: bool,
    /// R10-P1-01: Operation IDs settled as declined (e.g. derived level rows dropped for a gouge),
    /// persisted so cold document reopens deterministically exclude the same IDs instead of
    /// resurrecting them.
    #[serde(default, deserialize_with = "null_as_empty", skip_serializing_if = "Vec::is_empty")]
    pub declined: Vec<String>,
    /// R11-P1-03: Structured rebuild-decline diagnostics (depth, footprint, reason, feature)
    /// persisted alongside `declined` so cold document reopens preserve verification context.
    #[serde(default, deserialize_with = "null_as_empty", skip_serializing_if = "Vec::is_empty")]
    pub rebuild_declines: Vec<CamSkip>,
}

/// A list that reads `null` as the empty list it means.
///
/// A setup's `skipped` is written only when it holds something (`skip_serializing_if`), but a
/// writer that cleared it — or an editor that wrote the key and no list — says the same thing as
/// omitting it: nothing was skipped. `Vec`'s own reader refuses the `null` outright, which would
/// turn that design into a file that will not open, so the field reads both spellings.
fn null_as_empty<'de, D, T>(d: D) -> std::result::Result<Vec<T>, D::Error>
where
    D: serde::Deserializer<'de>,
    T: serde::Deserialize<'de>,
{
    Option::<Vec<T>>::deserialize(d).map(Option::unwrap_or_default)
}

/// **Where a refusal's own loop lies in plan view**, mm in the job's stock frame: the loop's centre
/// and half its bounding box, one number per axis.
///
/// A skip's `feature` sentence names a loop, and on a part that repeats one feature — the cover
/// lid's six Ø6.6 countersinks — six refusals carry six identical `feature` strings and one depth.
/// The depth alone cannot say *which* mouth a `cam.verify` place sits at, so the planner records the
/// loop's own footprint here and the check quotes the refusal whose footprint holds the place
/// (t_c271aceb). Absent for a refusal that is not about a loop (a hole set, an outline, a face).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamSkipFootprint {
    /// Centre of the loop, mm in the stock frame's plan view (the frame `cam.verify` places are
    /// printed in: X and Y centred on the stock).
    pub centre: [f64; 2],
    /// Half the loop's bounding box, mm: the distance from the centre to the rim on each axis.
    pub half: [f64; 2],
}

impl CamSkipFootprint {
    /// Whether a plan-view point lies inside this footprint, allowing `slack` mm outside the rim.
    ///
    /// The slack is the check's own reading error — a place is a grid cell, not a point — and the
    /// test is the bounding box, which holds every point of a loop but does not claim the corners a
    /// non-rectangular loop cuts away. A place is attributed to the box it stands in, and two loops
    /// whose boxes both hold one place are separated by the caller's nearest-centre rule.
    pub fn holds(&self, x: f64, y: f64, slack: f64) -> bool {
        (x - self.centre[0]).abs() <= self.half[0] + slack && (y - self.centre[1]).abs() <= self.half[1] + slack
    }
}

/// One feature a plan could not cut, in the operator's words.
///
/// The same pair `cam.plan` reports under `skipped`: what the feature is (`the Ø3.400 hole at
/// (43.09, 55.85)`) and why it is not in the program (`no mounted cutter both fits … and reaches
/// …`). Saved with the setup so the reason is still readable when the design is reopened and the
/// proposal that produced it is long gone.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamSkip {
    /// Which setup's program named it: `0` is side A, `1` the blank turned over. A skip is a
    /// statement about one program, so a list that mixed the two sides would claim a feature was
    /// uncut in a program that never had it — and planning side B would erase side A's list.
    pub setup: u8,
    /// The feature, as an operator would point at it.
    pub feature: String,
    /// Why it is not in the plan, and what would put it there. Printed on the setup sheet, under the
    /// feature, in these words and never paraphrased — the page an operator carries to the machine
    /// says what the program is not, in the same list `cam.job` reports.
    pub why: String,
    /// How far below the top of the blank the level sits, when the skip is about a level: the join
    /// `cam.verify` makes against its own reading of the same depth, so material the plan left
    /// standing is reported as the plan's decision and not as a fresh refusal at post time.
    ///
    /// A level that keeps material standing although a row was planned for it — a passage narrower
    /// than that row's cutter, with no narrower mill in the rack — is recorded at the level's
    /// **floor**, and the material in its passage can stand well above that depth. The join is a
    /// tolerance around a place's own ground depth (0.30 mm), so this entry need not excuse such a
    /// place, and the check does not rely on it to: the passage's width against the narrowest cutter
    /// mounted decides that, and this field supplies the plan's words when the depths line up.
    ///
    /// For a **mouth refused as a tapered wall** it is the foot the mouth's own ground bottoms out
    /// at (t_d206004d), and `opens_to_mm` is the end of the opening under its centre.
    pub depth_mm: Option<f64>,
    /// **What kind of thing the plan could not do**, so a reader can sort the list without parsing
    /// English: `face` — a face of the body the reader could not interpret at all, so no operation
    /// could be planned over it; `level` — a level the plan enumerated and could not clear (no
    /// cutter in the rack enters it, or the plan has no row that covers it); `feature` — a hole,
    /// pocket or outline the plan could not cut, which is what every entry written before this
    /// field existed is; `void` — a place the design leaves open right through the part that no row
    /// claimed and that nothing mounted fits, which the reconciler names rather than cutting into
    /// the wall round it (t_8c6a7260).
    ///
    /// The kind is what makes a refusal enumerable. A plan that drops a face in silence leaves the
    /// operator to find the material with a caliper; a named entry with its kind, its face, its
    /// area and its height can be listed, sorted and checked off.
    #[serde(default)]
    pub kind: String,
    /// **The face this refusal is about**, in the body's own face order — the number every CAM
    /// command and `model.faces` hand out, so `cam.toolpath.add {face}` and this entry name one
    /// thing. `None` for a refusal that is not about one face (a hole set, an outline).
    #[serde(default)]
    pub face: Option<u64>,
    /// **The area the refusal leaves standing**, mm², when the plan could measure it: how much of
    /// the part is not covered by any row of the program. `None` when the count is not the plan's
    /// to make (a hole a bit is missing for names no area).
    #[serde(default)]
    pub area_mm2: Option<f64>,
    /// **Where the opening under a refused mouth carries on to**, mm below the top of the blank:
    /// on a mouth the plan refused as a tapered wall, `depth_mm` is where the wall's own ground
    /// bottoms out at its foot, and this is the end of the void its centre opens into — the bore's
    /// bottom under a countersink. Both numbers are honest and they are different places; the
    /// refusal stands for both, and `cam.verify` joins a place to this skip by either.
    #[serde(default)]
    pub opens_to_mm: Option<f64>,
    /// **Where the refused feature's own loop lies in plan view**, when the refusal is about one
    /// loop: its centre and bounding box, mm in the stock frame.
    ///
    /// `cam.verify` joins a place to a skip by depth, and a part that repeats one feature writes
    /// the same depth and often the same `feature` sentence several times — the cover lid's six
    /// countersink mouths are six refusals one cannot tell apart by their words. The footprint is
    /// what tells them apart: a place is quoted the refusal whose loop holds it, not the first row
    /// that happens to share its depth (t_c271aceb). Absent for a refusal that is not about a loop.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub footprint: Option<CamSkipFootprint>,
    /// **The widest material this refusal leaves standing accepts, mm** — the diameter of the
    /// widest disc that fits anywhere in the ground the plan could not cut, when the plan measured
    /// it.
    ///
    /// `cam.verify` joins a place to a skip and then asks one question: could a disc of the
    /// narrowest mounted mill have stood in that material? Its own answer comes off a height-field
    /// grid, and a cell is half a millimetre or more across on a real job, so a place one cell wide
    /// reads as admitting the mill when the ground it stands in is narrower by most of that cell
    /// (t_67ec2a83: a 0.670 mm land against a Ø1 mm mill, charged as a failure on six places that
    /// no cutter could enter). This is the plan's own measurement of the same quantity, made by
    /// morphology on the region itself and not on a grid, so the check can hold the plan to a
    /// number instead of re-deriving fit from its own resolution. Written only where the plan
    /// measured it; absent means the check's own reading stands.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
}

/// **What one row's own path was measured to leave standing**, in millimetres.
///
/// The same reading `cam.plan` publishes as `ops[].coverage`: the region the row claims, the region
/// its own moves sweep with the cutter's radius, the tallest material the row could have taken and
/// did not (`worst_mm`, above the row's own floor) and the tallest it could not take with this
/// cutter (`limitation_mm`). Saved with the setup so the sheet can print, beside the promise, which
/// rows break it and by how much — and so a program reopened tomorrow still says what it leaves.
///
/// `keeps_claim` is the audit's own verdict, not a second judgement: a row keeps its claim when the
/// only material it leaves is a corner or a passage its cutter cannot enter. A row with
/// `keeps_claim: false` left ground its own step could have taken, and the sheet names it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamResidual {
    /// Which setup's program the row belongs to, `0` side A, `1` the blank turned over.
    pub setup: u8,
    /// The operation's id, as the plan and the sheet word it.
    pub id: String,
    /// The tallest standing material the row could have taken, mm above its own floor.
    pub worst_mm: f64,
    /// The tallest standing material no pass of this row's cutter could take, mm — the corner or
    /// the passage the row names with its width and the tool that would enter it.
    pub limitation_mm: f64,
    /// The height the row promised, mm.
    pub tolerance_mm: f64,
    /// Whether the row's own path kept that promise everywhere it claims.
    pub keeps_claim: bool,
    /// The cell the row's claim was judged at, mm: the plan map's own pitch, the resolution its
    /// claim region is drawn at.
    pub map_cell_mm: f64,
    /// The finer cell the row's path was also read at, mm.
    pub fine_cell_mm: f64,
    /// Whether the row keeps its claim **at the finer read** — the stricter of the two verdicts,
    /// kept so a row that only passes at the map's resolution cannot pass silently.
    pub fine_keeps_claim: bool,
    /// How many places the finer read found and the map's cell resolves away.
    pub subcell_places: u64,
    /// The ground those places cover, mm².
    pub subcell_mm2: f64,
    /// The furthest any of them stands past the cutter's own edge, mm: the thickness of the worst
    /// whisker the map is too coarse to call a column. A mark on the part, printed as such.
    pub subcell_past_edge_mm: f64,
}

/// **One leftover an operator has accepted, with the reason they accepted it.**
///
/// The record is the export gate's own test: a finding is excused only by a record that names the
/// same kind, the same operation, the same place and the same depth. That is deliberately stricter
/// than a category, and stricter than a single "the operator accepted leftovers" flag, because
/// accepting one spire beside a pocket must not accept a 6.30 mm column standing in a recess
/// nobody has thought about — see [`CamAccepted::accepts`].
///
/// `reason` is the operator's own sentence and it is not decoration: it is what the setup sheet and
/// the posted program's header print beside the place, so the person running the file a day later
/// reads why the material was left and can disagree. An acceptance with nothing to say is refused
/// at the command that records it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamAccepted {
    /// Which setup's program it is about: `0` is side A, `1` the blank turned over. A leftover is a
    /// statement about one program and one setup's block, so an acceptance of side A's passage is
    /// never applied to side B's.
    pub setup: u8,
    /// The kind of finding accepted, as `cam.verify` spells it. Only the two **leftover** kinds may
    /// be recorded here — `missed_material` and `unfinished_allowance` — because they are the ones
    /// that describe unfinished material rather than damage; the engine refuses the rest.
    pub kind: String,
    /// The operation that leaves it, by id (`plan-17-pocket`), because "which pass was meant to
    /// take this" is the question the reason answers.
    pub op: String,
    /// Where the finding was, `[x, y, z]` mm in the stock frame — the place `cam.verify` reported
    /// and the setup sheet prints. Compared with [`AT_TOL_MM`], so an acceptance survives the
    /// rounding of a reopened-and-replanned job and still does not swallow a neighbour.
    pub at: [f64; 3],
    /// How deep the material stood there when it was accepted, mm above the part's own surface —
    /// the finding's `into_mm`. Compared with [`INTO_TOL_MM`], so an acceptance of 3.89 mm of
    /// handed-off depth is not an acceptance of 24.60 mm standing over a closed opening.
    pub into_mm: f64,
    /// Why it is accepted, in the operator's own words. Printed beside the finding on the setup
    /// sheet and in the posted program's header.
    pub reason: String,
}

/// How close two places have to be, mm, for an acknowledgement to be about the same finding.
///
/// A reopened design is planned again and the check re-sampled on its own raster, so the same place
/// can come back a fraction of a millimetre away; a tenth of a millimetre absorbs that without
/// reaching a neighbouring finding — the places `cam.verify` reports are separated by their own
/// material, which is millimetres wide.
pub const AT_TOL_MM: f64 = 0.10;

/// How close two depths have to be, mm, for an acknowledgement to be about the same leftover. The
/// material a place stands above the part is a measured height, and a program edited under the
/// record changes it — at which point the operator should look again, not inherit the decision.
pub const INTO_TOL_MM: f64 = 0.05;

impl CamAccepted {
    /// Whether this record is about **that** finding, as the check reported it.
    ///
    /// All six numbers have to agree: kind, operation, the three coordinates of the place and the
    /// depth standing there. Kind-and-operation alone would blanket-accept every place a pass
    /// leaves; place alone would carry a decision from one kind of finding to another. This is the
    /// one rule both the exporter and the setup sheet read, so "accepted" means the same thing in
    /// the refusal, the file and the page.
    #[must_use]
    pub fn accepts(&self, kind: &str, op: &str, at: [f64; 3], into_mm: f64) -> bool {
        self.kind == kind
            && self.op == op
            && (self.at[0] - at[0]).abs() <= AT_TOL_MM
            && (self.at[1] - at[1]).abs() <= AT_TOL_MM
            && (self.at[2] - at[2]).abs() <= AT_TOL_MM
            && (self.into_mm - into_mm).abs() <= INTO_TOL_MM
    }

    /// The place in the operator's words, as a refusal or a page names it:
    /// `missed_material in plan-17-pocket at (−3.83, −33.68)`.
    #[must_use]
    pub fn words(&self) -> String {
        format!("{} in `{}` at ({:.2}, {:.2})", self.kind, self.op, self.at[0], self.at[1])
    }
}

/// Whether a finding kind is **leftover material** — unfinished work rather than damage — and so
/// the only kind an acknowledgement may carry.
///
/// A gouge cuts into the part, a collision and a fixture finding hit something that is there, a
/// `through` removes a floor, `below_table` leaves the machine's envelope and the spindle, feed and
/// power findings are limits rather than leftovers. Accepting any of those is accepting a crashed
/// machine or a scrap part, so the command that records an acceptance refuses them by name.
#[must_use]
pub fn is_leftover_kind(kind: &str) -> bool {
    matches!(kind, "missed_material" | "unfinished_allowance")
}

/// The 4th axis a blank is held in, resolved from the machine profile when the job was planned.
///
/// The numbers are the machine's, not a job's guess: the rotary centre is 46.0 mm on a Carvera C1
/// with the standard 4th axis and 11.0 mm with the harmonic drive, and the tailstock bounds how
/// long a part the rotary can carry. A part whose own mounting is found with the wireless probe
/// can override the centre with a measured one — the profile's number is nominal, and `cam.probe`
/// is how a real, slightly-off part gets its actual centre.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamRotary {
    /// The axis letter the post writes (`A`).
    pub axis: String,
    /// The machine's nominal rotary centre along X, mm.
    pub centre_x: f64,
    /// Where the blank's cross-section sits, when it does not sit **on** the axis: the section's
    /// centre from the rotary axis, mm along Y and Z in the stock frame.
    ///
    /// `[0, 0]` is a blank hung on the axis, which is what every blank written before a measured
    /// off-centre one could be described is, and it is written as nothing at all. A bar clamped in
    /// a 4-jaw chuck is rarely on the axis, and the probe already reports how far the part reaches
    /// from the axis to the face: this is where that measurement goes.
    #[serde(default, skip_serializing_if = "is_centred")]
    pub centre: [f64; 2],
    /// The safe Y the reference post parks at before an index, mm, in **machine** coordinates
    /// (`G53`), which is what makes the move clear of the chuck rather than of the part.
    pub safe_y: f64,
    /// The longest part the tailstock takes, measured from the rotary centre, mm.
    pub max_length: f64,
    /// The largest diameter the 4th axis swings, mm.
    pub max_diameter: f64,
    /// Whether the free (`+X`) end of the blank is independently supported by a live tailstock.
    /// Defaults to `false` (chuck-only workholding), so severing the chuck (`-X`) side blocks
    /// follow-up machining unless a tailstock is explicitly declared.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub tailstock: bool,
}

/// One no-go volume of a job, in the job's own stock frame.
///
/// `kind` picks the shape:
/// * `box` — `min` and `max` are its lower and upper corners, mm;
/// * `cylinder` — `centre` is its axis in X and Y, `diameter` is its width, and `z` is its bottom
///   and top;
/// * `body` — `body` names a body of the design that *is* the fixture, and the volume is that
///   body's own box, so an operator who has modelled the clamp does not have to model it twice.
///
/// `margin` is the clearance the program is held to around the volume, mm: the tool's whole
/// envelope must stay that far outside it. It is stated rather than assumed because a fixture is
/// measured with a rule, not modelled to the last tenth.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamKeepOut {
    /// What it is, in the operator's words: `rear clamp`, `fixture plate`, `chuck`.
    pub name: String,
    /// `box`, `cylinder`, `body` or `prism`.
    pub kind: String,
    /// `box`: the lower corner, mm, in the job's stock frame.
    pub min: [f64; 3],
    /// `box`: the upper corner, mm.
    pub max: [f64; 3],
    /// `cylinder`: the axis in X and Y, mm.
    pub centre: [f64; 2],
    /// `cylinder`: the outside diameter, mm.
    pub diameter: f64,
    /// `cylinder`: the bottom and the top, mm.
    pub z: [f64; 2],
    /// `body`: the design body that is the fixture.
    pub body: String,
    /// The plate hole this volume is bolted into (`Q6`), if the operator named one.
    ///
    /// A clamp stands in a tapped hole of the plate, and the plate's holes are a fact the machine
    /// profile already publishes: naming the hole puts the clamp's axis where the hole really is
    /// instead of at a number retyped from a picture. It also answers the one question
    /// `cam.verify`'s `clamp` warning cannot: whether a clamp is bolted into that hole. A hole a
    /// keep-out names is occupied, and the warning about it is replaced by the exact check of this
    /// volume — no other hole's warning changes.
    pub plate_hole: String,
    /// The clearance held around the volume, mm.
    #[serde(default = "default_keepout_margin")]
    pub margin: f64,
    /// `prism`: the closed profile, in the plane square to [`CamKeepOut::axis`], mm.
    ///
    /// The pair is the two axes that are *not* the extrusion axis, in X, Y, Z order: `[[x, z], …]`
    /// for a `y` prism, `[[x, y], …]` for a `z` one and `[[y, z], …]` for an `x` one. This is what
    /// makes a fixture its real shape rather than a box around it: a vise jaw is an L seen from
    /// the side (`y` prism), a stepped clamp strap is a `Z` seen from the side, a parallel is a
    /// thin rectangle, and the chuck's jaws are a `z` prism.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub profile: Vec<[f64; 2]>,
    /// `prism`: which way the profile is extruded — `y` (the default), `x` or `z`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub axis: String,
    /// `prism`: the prism's extent along [`CamKeepOut::axis`], mm. A jaw extruded along Y from
    /// −60 to +60 spans the whole vise.
    #[serde(default, skip_serializing_if = "span_unset")]
    pub span: [f64; 2],
}

/// Whether a prism's span is unset, so a keep-out that is not one writes no `span` and a setup
/// written before a prism existed keeps its own bytes.
fn span_unset(s: &[f64; 2]) -> bool {
    s[0] == 0.0 && s[1] == 0.0
}

/// The margin a keep-out has when its setup does not state one, mm: a millimetre either side,
/// which is the thickness of a clamp strap and the room a hand-measured fixture needs.
pub const KEEPOUT_MARGIN_MM: f64 = 1.0;

fn default_keepout_margin() -> f64 {
    KEEPOUT_MARGIN_MM
}

impl CamKeepOut {
    /// The shape this keep-out is, lower-cased: `box` when it states none, else exactly what it
    /// states — an unknown word is the engine's to refuse by name, not this type's to round to a
    /// box that would be drawn where nobody asked for one.
    pub fn kind_of(&self) -> String {
        let k = self.kind.trim().to_ascii_lowercase();
        if k.is_empty() { "box".to_string() } else { k }
    }
}

/// What the wireless probe is sent to find, and how far it may look for it.
///
/// The pick is stored, not the measured point: the routine is *re-emitted* against the model every
/// time the job is posted, so changing an operation does not silently move what the probe measures.
/// The numbers here are the routine's policy, and the post refuses any of them that cannot be
/// honest — a feed past the probe's own fast rate, a travel that is not a bound, a stand-off the
/// bound cannot cover.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamProbe {
    /// What to find: `corner`, `face`, `bore`, `boss` or `rotary`. Empty is no routine.
    pub kind: String,
    /// `corner`: `front_left` (default), `front_right`, `back_left`, `back_right` — the same four
    /// words the setup sheet prints, the job file stores and the program's header states. The older
    /// `bottom_*` / `top_*` spellings are read as aliases of them.
    pub corner: String,
    /// Where the feature is, in the **model**, mm, when the operator named a point rather than a
    /// pick (`face`'s XY, a bore's nominal centre, a rotary's nominal centreline).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub at: Option<[f64; 3]>,
    /// `bore` / `boss`: the feature's nominal diameter, mm.
    pub diameter: f64,
    /// `rotary`: how far the part reaches from the axis to the face, in Y and Z, mm.
    pub radius: [f64; 2],
    /// `bore` / `boss` / `corner`: how deep below the zero the side faces are probed, mm.
    pub work_z: f64,
    /// How far clear of the expected face the probe stands, mm.
    pub gap: f64,
    /// The most one hit may travel, mm — the bound that errors rather than runs on.
    pub travel: f64,
    /// Probing feed, mm/min.
    pub feed: f64,
    /// Retract after each hit, mm.
    pub retract: f64,
    /// Z to lift to between moves, mm above the zero.
    pub clearance: f64,
    /// The probe tip's diameter, mm.
    pub tip: f64,
    /// `hand` (default, `M493.2 T0`) or `atc` (`M6 T0`).
    pub declare: String,
    /// The rack position the probe lives at (T0).
    pub slot: i64,
    /// `rotary`: the index between the two faces, degrees.
    pub index_deg: f64,
    /// `rotary`: the axis letter.
    pub axis: String,
    /// The work coordinate system the zero is written to: `0` is the current one.
    pub wcs: u32,
}

impl CamProbe {
    /// Whether this setup asks for no probing at all.
    pub fn is_default(&self) -> bool {
        self.kind.trim().is_empty()
    }
}

/// **A corner of the blank, in the one vocabulary the sheet, the job file and the command surface
/// all use.**
///
/// The names are taken from where the operator stands: the plate's front edge is the one nearest
/// him, its back edge the far one, and left and right are his. `front`/`back` is the machine's Y
/// (−Y at the front, +Y at the back) and `left`/`right` its X.
///
/// Before this type the same corner had three names: the command surface said `bottom_left`, the
/// setup sheet said `front-left`, and a header could say either — three spellings of one point,
/// maintained by three pieces of prose. A sheet that named the corner the program did not use
/// destroyed a part, so there is now one name for it, [`CamCorner::token`] in a file and in a
/// parameter, [`CamCorner::words`] on a page, and [`CamCorner::parse`] accepting the old spelling
/// as an alias rather than as a second truth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CamCorner {
    FrontLeft,
    FrontRight,
    BackLeft,
    BackRight,
}

impl CamCorner {
    /// Every corner, front row first then back, left to right: the order the sheet lists them.
    pub const ALL: [CamCorner; 4] = [CamCorner::FrontLeft, CamCorner::FrontRight, CamCorner::BackLeft, CamCorner::BackRight];

    /// The corner as a job file and a command parameter spell it: `front_left`, `back_right`.
    pub const fn token(self) -> &'static str {
        match self {
            CamCorner::FrontLeft => "front_left",
            CamCorner::FrontRight => "front_right",
            CamCorner::BackLeft => "back_left",
            CamCorner::BackRight => "back_right",
        }
    }

    /// The corner as a page spells it: `front-left`, `back-right` — the same two words with the
    /// separator a person reads.
    pub const fn words(self) -> &'static str {
        match self {
            CamCorner::FrontLeft => "front-left",
            CamCorner::FrontRight => "front-right",
            CamCorner::BackLeft => "back-left",
            CamCorner::BackRight => "back-right",
        }
    }

    /// The corner a stock-frame point sits on, mm: the sign of X (`left` is negative) and of Y
    /// (`front` is negative). `None` unless the point is within `tol` of the block's own corner,
    /// because a point in the middle of the blank is not a corner and saying it is would be the
    /// lie this type exists to prevent.
    pub fn of_point(p: [f64; 2], size: [f64; 3], tol: f64) -> Option<Self> {
        let x = (p[0].abs() - size[0] / 2.0).abs() <= tol;
        let y = (p[1].abs() - size[1] / 2.0).abs() <= tol;
        if !x || !y {
            return None;
        }
        Some(Self::of_signs(p[0] < 0.0, p[1] < 0.0))
    }

    /// The corner the signs name: `x_negative` is the left edge, `y_negative` the front one.
    pub fn of_signs(x_negative: bool, y_negative: bool) -> Self {
        match (x_negative, y_negative) {
            (true, true) => CamCorner::FrontLeft,
            (false, true) => CamCorner::FrontRight,
            (true, false) => CamCorner::BackLeft,
            (false, false) => CamCorner::BackRight,
        }
    }

    /// The corner's X and Y in the stock frame as a sign: `[-1, -1]` is front-left, `[1, 1]` is
    /// back-right. Multiply by half the blank to get the point.
    pub const fn signs(self) -> [f64; 2] {
        match self {
            CamCorner::FrontLeft => [-1.0, -1.0],
            CamCorner::FrontRight => [1.0, -1.0],
            CamCorner::BackLeft => [-1.0, 1.0],
            CamCorner::BackRight => [1.0, 1.0],
        }
    }

    /// Whether the corner is on the back row (`y` positive).
    pub fn is_back(self) -> bool {
        self.signs()[1] > 0.0
    }

    /// Whether the corner is on the right (`x` positive).
    pub fn is_right(self) -> bool {
        self.signs()[0] > 0.0
    }

    /// Parse a corner from any spelling an operator, a file or an older document might use.
    ///
    /// The canonical spelling is [`CamCorner::token`], and `front-left` is accepted because that
    /// is what the page prints. `bottom_left`/`top_left` are the surface the command had before
    /// this type existed and are read as aliases — Y is "bottom" when it is the front edge — so a
    /// design saved by an older build still opens, but nothing *writes* the old words any more.
    pub fn parse(s: &str) -> Option<Self> {
        let key: String = s.trim().to_ascii_lowercase().chars().filter(|c| c.is_ascii_alphanumeric()).collect();
        match key.as_str() {
            "frontleft" | "bottomleft" => Some(CamCorner::FrontLeft),
            "frontright" | "bottomright" => Some(CamCorner::FrontRight),
            "backleft" | "topleft" => Some(CamCorner::BackLeft),
            "backright" | "topright" => Some(CamCorner::BackRight),
            _ => None,
        }
    }
}

/// Every accepted spelling, for a refusal to quote: four names for four corners, and the older
/// `bottom_*`/`top_*` words are read as aliases rather than offered as a second vocabulary.
pub const CORNER_TOKENS: &str = "front_left, front_right, back_left or back_right";

/// What the machine calls zero for a job: a point on the part, on the blank, or on the machine's
/// own bed, and the words that say which.
///
/// The *pick* is stored — a body and a face, a hole's loop on a face, an edge, a feature, or a
/// hole of the machine's plate — and never the resolved point: the plan re-resolves it against the
/// model every time the setup is planned. That is what makes a second operation work. Turn a part
/// over, pick the same hole again, and the origin is the same physical feature at its new place in
/// the model, so the second program's zero is the first program's zero without a probe.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamOrigin {
    /// Which kind of thing zero is on:
    ///
    /// * empty or `stock_corner` — a corner of the blank (the default: its front-left corner, at
    ///   its top face) — [`CamCorner`] names the four and reads their older spellings;
    /// * `face` — the centre of a picked planar face, with Z taken at that face;
    /// * `hole` — an existing hole's axis, either a round hole of the part or a hole of the
    ///   machine's own bed;
    /// * `edge` — the midpoint of a picked edge;
    /// * `feature` — a point on something a feature already cut, named by that feature: the
    ///   origin an operator re-picks after a flip.
    pub kind: String,
    /// `stock_corner`: which corner of the blank the program's X0 Y0 sits on, in the vocabulary
    /// the sheet and the command surface share ([`CamCorner`]): `front_left` (the default),
    /// `front_right`, `back_left` or `back_right`, seen from above with X to the right and Y away
    /// from the operator. The older `bottom_*`/`top_*` spellings are read as aliases and are never
    /// written.
    pub corner: String,
    /// `stock_corner`: `top` (default) or `bottom` — which face of the blank Z0 is on. `bottom`
    /// is zeroing on the table the blank stands on.
    pub side: String,
    /// `face`, `edge` and `feature`: the body. Empty means the job's own body.
    pub body: String,
    /// `face`: the face's index in the body's face order. `hole`: the face the hole opens on
    /// (its loop says which hole). `feature`: the face of that feature, when the pick is a face.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub face: Option<u64>,
    /// `hole` on a part: the ordinal of the hole's loop on that face, counting from 1 as
    /// `cam.job`'s `loops[].ordinal` and `cam.toolpath.add`'s `region.loops` do.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hole: Option<u64>,
    /// `hole` on the machine's bed: the plate hole's id (`P3`), from the profile's `bed.holes`.
    /// The zero is then a point of the **machine**, not of the blank, so moving the blank moves
    /// the program with it — which is what pinning a part to a dowel hole means.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub bed_hole: String,
    /// `edge` and `feature`: the edge's index in the body's edge order.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub edge: Option<u64>,
    /// `feature`: the feature's id in the design's timeline.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub feature: Option<u64>,
}

impl CamOrigin {
    /// Whether the setup names no origin: the blank's front-left corner at its top face, which is
    /// what every job had before an origin could be picked.
    pub fn is_default(&self) -> bool {
        let corner = self.corner.is_empty() || CamCorner::parse(&self.corner) == Some(CamCorner::FrontLeft);
        let side = matches!(self.side.as_str(), "" | "top");
        match self.kind.as_str() {
            "" => corner && side,
            "stock_corner" => corner && side && self.body.is_empty() && self.bed_hole.is_empty() && self.face.is_none() && self.hole.is_none() && self.edge.is_none() && self.feature.is_none(),
            _ => false,
        }
    }

    /// The kind as the job reports it: `stock_corner` for the empty default.
    pub fn kind_name(&self) -> &str {
        if self.kind.is_empty() {
            "stock_corner"
        } else {
            self.kind.as_str()
        }
    }
}

/// The blank, and where the part sits in it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamStock {
    /// `[x, y, z]`, mm.
    pub size: [f64; 3],
    /// The blank's shape: `box` (the flat blank every job had), `cylinder` (a rotary blank turned
    /// about its own X axis), `square` (a square bar in the 4th axis, which is the same rotary
    /// geometry with a square cross-section) or `rect` (a rectangular bar: a section that is
    /// wider than it is tall, or taller than it is wide). A cylinder's `size` is `[length,
    /// diameter, diameter]`, a square bar's `[length, side, side]` and a rectangular bar's
    /// `[length, width, height]` — so every existing check that reads `size` keeps working;
    /// `shape` is what the drawing, the planner and the verify field read to know whether the
    /// section is a circle, a square or a bar that turns on its rectangle.
    ///
    /// Absent in a document written before a rotary existed, and omitted again when it is `box`:
    /// a flat job's saved JSON is byte-identical to what it always was.
    #[serde(default = "box_shape", skip_serializing_if = "is_box_shape")]
    pub shape: String,
    /// Anything `cam-core` recognises: `aluminum_6061`, `brass`, `hardwood`, `pvc_foam`.
    pub material: String,
    /// Where the part sits in the blank, mm, measured from the blank:
    ///
    /// * X and Y — the part's box centre from the blank's centre. `[0, 0]` is the centred
    ///   blank every job had before a placement existed; `[20, -5]` puts the part 20 mm toward
    ///   +X and 5 mm toward −Y, which is what leaves a clamp allowance on one side.
    /// * Z — the part's bottom above the blank's bottom. `0` is a part sitting on the blank's
    ///   floor (the historical default); `2` is a part standing on a 2 mm sacrificial layer,
    ///   which is how a through profile can cut past the part without cutting the table.
    pub part_offset: [f64; 3],
    /// How the part is aligned in the blank: `centre` (the historical meaning of a zero
    /// `part_offset`) or `front_left` (the part's front-left corner stands at the blank's
    /// front-left corner, `margin` millimetres in from each of those two edges).
    ///
    /// Empty is "the job never chose", which is what every document written before this field
    /// existed means, and it is seeded from a stated `margin` too: a job that names a margin has
    /// asked for a corner. This field does **not** reinterpret a stored `part_offset` — the
    /// offset is the placement, and a job carrying one keeps exactly it. The alignment is the
    /// *derivation* recorded beside it: [`part_offset_from_alignment`] is what wrote the number
    /// when a caller asked for a corner, and what the panel reads back to show the picker.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub align: String,
    /// The margin between the part and the blank's edge it is aligned against, mm — the number
    /// `align` was derived with. `None` is a job that never named one; a corner-aligned blank
    /// that names no margin was fitted with [`DEFAULT_EDGE_MARGIN`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub margin: Option<f64>,
    /// Where the blank sits on the machine's bed, mm: its centre measured from the plate's
    /// **front-left corner** — X to the right, Y away from the operator — which is the frame the
    /// profile's tapped holes are published in.
    ///
    /// `None` is the blank centred on the plate, which is what every setup written before a
    /// placement existed means and where a job that never names one still puts it. The plate's
    /// size is the machine profile's own (`bed.x` × `bed.y`), so the centred placement spelled
    /// out is `[bed.x / 2, bed.y / 2]`; anything else is a blank clamped off-centre, and
    /// `MachineProfile::place_stock` says how far past the plate's edges that leaves it.
    ///
    /// This is a *machine* placement, not the part's place in the blank ([`Self::part_offset`]):
    /// it moves no toolpath, because the program's X0 Y0 is the blank's front-left corner
    /// (`vendor/solidcraft-cam/post`, `Frame::for_stock`), not the plate's. It is what makes the
    /// picture of the bed show the blank where it will actually be clamped, and what lets the
    /// viewport say that a blank hangs past the plate.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blank_xy: Option<[f64; 2]>,
    /// Material above the part's top face, so a facing pass has something to take off, mm.
    pub allowance: f64,
}

/// The margin between a corner-aligned part and the blank's two near edges, mm.
///
/// 5 mm clears a 3.175 mm cutter's own radius (1.59 mm) with room for the post's entry arc and for
/// an operator to see the part's edge against the blank's when he sets the blank down. It is the
/// number the operator approved on 2026-11-24 and the one a corner-aligned blank is fitted with
/// when nobody states a margin.
pub const DEFAULT_EDGE_MARGIN: f64 = 5.0;

/// How the part is aligned in its blank.
///
/// A stored `part_offset` already says where the part is; this says **how that placement was
/// chosen**, so the panel can offer a picker instead of three numbers whose zero is not obvious,
/// and so a caller can ask for "front-left, 6.35 mm" instead of computing three numbers by hand.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StockAlign {
    /// The part's box centre on the blank's centre: the meaning of a zero `part_offset`.
    #[default]
    Centre,
    /// The part's front-left corner `margin` mm in from the blank's front-left corner. "Front" is
    /// −Y — the edge nearest the operator — and "left" is −X, so the part is pulled toward
    /// (−X, −Y) and the air in the blank is behind and to its right, which is where the clamps and
    /// the cutter's run-out allowance are wanted.
    FrontLeft,
}

impl StockAlign {
    /// Reads `centre` (or `center`, or the empty word, which is the same default), `front_left`
    /// (or `front-left`, or `corner`). `None` for anything else: a placement this build does not
    /// model must be refused rather than silently read as centred.
    pub fn parse(word: &str) -> Option<Self> {
        match word.trim().to_ascii_lowercase().replace('-', "_").as_str() {
            "" | "centre" | "center" => Some(Self::Centre),
            "front_left" | "corner" | "front_left_corner" => Some(Self::FrontLeft),
            _ => None,
        }
    }

    /// The word this alignment is stored and reported as.
    pub fn name(self) -> &'static str {
        match self {
            Self::Centre => "centre",
            Self::FrontLeft => "front_left",
        }
    }
}

/// **The one function that turns an alignment into a `part_offset`.**
///
/// `stock` is the blank's three sides, `part` the part's own box (the footprint the offset is
/// measured for), `margin` the gap between the part and the blank's front and left edges, mm.
/// The answer is in `part_offset`'s frame — the part's box centre from the blank's centre — with
/// Z at zero, the part standing on the blank's floor.
///
/// * Centred, or a blank that is exactly the part plus twice the margin, comes out `[0, 0, 0]`:
///   those are the same placement, and the arithmetic proves it rather than special-casing it.
/// * Front-left pulls the part toward (−X, −Y): `-(stock/2) + margin + part/2`. A blank that is
///   wider than the fit leaves the slack on +X and +Y (behind and to the right of the part),
///   which is what makes this "corner" rather than "centred with a bias".
///
/// Nothing else in the engine may recompute this: a second spelling of the same arithmetic is how
/// a picker and a posted program start disagreeing about where the part is.
pub fn part_offset_from_alignment(stock: [f64; 3], part: [f64; 3], align: StockAlign, margin: f64) -> [f64; 3] {
    let m = margin.max(0.0);
    match align {
        StockAlign::Centre => [0.0, 0.0, 0.0],
        StockAlign::FrontLeft => [
            -stock[0] / 2.0 + m + part[0] / 2.0,
            -stock[1] / 2.0 + m + part[1] / 2.0,
            0.0,
        ],
    }
}

/// The blank fitted to a part: its footprint plus `margin` on each of the four sides, and
/// `allowance` of material above the part's top face. Z is the part's thickness plus that
/// allowance, so a faced part comes out at its own thickness.
pub fn fitted_stock(part: [f64; 3], margin: f64, allowance: f64) -> [f64; 3] {
    let m = margin.max(0.0);
    [part[0] + 2.0 * m, part[1] + 2.0 * m, part[2] + allowance.max(0.0)]
}

/// A point on the machine's plate, mm from its front-left corner, that a flip is registered on.
///
/// Read from `{"x": 098, "y": 76}` or from `[98, 76]`, and written as the object: a position the
/// operator measured is a pair of numbers, and making him invent an id for a hole he drills
/// himself is the thing this type exists to stop.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FlipPinPoint {
    /// Millimetres to the right of the plate's front-left corner.
    pub x: f64,
    /// Millimetres away from the operator, from the plate's front edge.
    pub y: f64,
}

impl FlipPinPoint {
    /// The position as the `[x, y]` pair the rest of the flip arithmetic works in.
    pub fn xy(self) -> [f64; 2] {
        [self.x, self.y]
    }
}

impl<'de> Deserialize<'de> for FlipPinPoint {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        use serde::de::Error;
        let v = serde_json::Value::deserialize(d)?;
        match &v {
            serde_json::Value::Object(o) => {
                let num = |k: &str| o.get(k).and_then(serde_json::Value::as_f64);
                match (num("x"), num("y"), o.len()) {
                    (Some(x), Some(y), 2) => Ok(FlipPinPoint { x, y }),
                    _ => Err(D::Error::custom(
                        "a pin position is `{\"x\": <mm>, \"y\": <mm>}` — two numbers and nothing else",
                    )),
                }
            }
            serde_json::Value::Array(items) => match items.as_slice() {
                [serde_json::Value::Number(x), serde_json::Value::Number(y)] => match (x.as_f64(), y.as_f64()) {
                    (Some(x), Some(y)) => Ok(FlipPinPoint { x, y }),
                    _ => Err(D::Error::custom("a pin position is two numbers of millimetres")),
                },
                _ => Err(D::Error::custom("a pin position is `[x, y]`: two numbers of millimetres")),
            },
            _ => Err(D::Error::custom(
                "a pin position is `{\"x\": <mm>, \"y\": <mm>}` (or `[x, y]`), in the plate's own frame",
            )),
        }
    }
}

/// The two pins a setup's blank is registered on when it is turned over.
///
/// Two spellings, because there are two kinds of pin and only one of them has a name: the holes of
/// the machine's plate, by their ids (`["Q3", "C9"]`, what every job written before a fixture
/// existed has), and positions the operator defines himself (`[{"x": 98, "y": 76}, …]`) — the hole
/// he drills into a carrier, a sub-plate or a spoilboard screwed to the bed. Once the two points are
/// known the flip is the same arithmetic either way: a reflection about the line through them.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum SetupPins {
    /// Two holes of the machine's plate, by id.
    Plate([String; 2]),
    /// Two positions in the plate's frame, in millimetres — the operator's own fixture.
    Defined([FlipPinPoint; 2]),
}

impl SetupPins {
    /// The two plate holes by id, when that is what the placement names.
    pub fn plate(&self) -> Option<&[String; 2]> {
        match self {
            SetupPins::Plate(ids) => Some(ids),
            SetupPins::Defined(_) => None,
        }
    }

    /// The two positions in the plate's frame, when the operator defined them.
    pub fn defined(&self) -> Option<[[f64; 2]; 2]> {
        match self {
            SetupPins::Plate(_) => None,
            SetupPins::Defined(points) => Some([points[0].xy(), points[1].xy()]),
        }
    }

    /// The kind, in one word a refusal can print: `plate` or `defined`.
    pub fn kind(&self) -> &'static str {
        match self {
            SetupPins::Plate(_) => "plate",
            SetupPins::Defined(_) => "defined",
        }
    }
}

/// Where one setup's blank sits on the machine's plate, and what holds it there.
///
/// The coordinates are the plate's own — the frame the machine profile's `bed.holes` are
/// published in: the origin at the plate's front-left corner, X to the right, Y away from the
/// operator — so a placement here and a hole the blank is pinned to are the same two numbers.
///
/// Setup 0 (`flip: false`) is the part as it is modelled. Setup 1 (`flip: true`) is the same
/// blank turned over about its own mid-line: the operator lifts it, turns it, sets it back, and
/// re-zeros on the blank. Nothing about the second setup depends on the blank landing in the same
/// place, because the program's X0 Y0 is the blank's corner and not the plate's.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SetupPlacement {
    /// The blank's centre, mm from the plate's front-left corner. `None` is the plate's centre,
    /// which is what a job that never named a placement has.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blank_xy: Option<[f64; 2]>,
    /// The two pins a side-B blank is registered on: two holes of the machine's plate by id
    /// (`["P3", "C9"]`), or two positions the operator defines himself in the plate's frame
    /// (`[{"x": 98, "y": 76}, {"x": 262, "y": 164}]`) — the holes he drilled into a carrier, a
    /// sub-plate or a spoilboard. `None` is a blank held by clamps alone and re-zeroed by hand
    /// after the flip — the route that always works, and the one a 160 mm blank on this plate has
    /// to take when no pair of its holes fits.
    ///
    /// Once the two points are known the flip is the same reflection either way: the blank folds
    /// about the line through them, and both programs stay in the machine's own frame.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pins: Option<SetupPins>,
    /// Whether this setup is the blank turned over: `false` is side A, `true` is side B.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub flip: bool,
    /// Which of the blank's own mid-lines it is turned about: `x` (the axis runs along X, so the
    /// blank turns over front-to-back and Y mirrors) or `y`. Only read when `flip`.
    ///
    /// **This is the clamp route's default, not a statement about a pinned flip.** A blank that
    /// is dropped back onto two named pins is folded about the line through them, whatever this
    /// field says — see [`SetupPlacement::fold_mirrors_y`]. The field is still written, because a
    /// document saved before pins could turn a blank has one, and because a blank held by clamps
    /// alone really does turn about this axis.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub flip_axis: String,
    /// **The corner of the blank, as it lies for this setup, that the program zeroes X0 Y0 on.**
    ///
    /// Empty — which is every setup written before a side could pick its own — means "whatever
    /// corner the job's [`CamSetup::origin`] names, carried through this setup's flip": the default
    /// front-left corner of side A becomes the back-left corner of a blank turned front-to-back,
    /// because that is the same physical corner of the block and the operator zeroes the block, not
    /// the machine.
    ///
    /// A side that says a corner sets the one the operator can actually reach on the block as it
    /// now lies — which is why a second side whose blank could not be registered on the same
    /// physical corner still posts a file with a zero on a corner he chose, instead of a hand-shift
    /// of every Y word afterwards. The words are the ones the sheet and the command surface use
    /// ([`CamCorner`]), and the corner is read **as the blank lies for this setup**, not as it lay
    /// for the first one: `back_left` on a flipped side means the corner nearest the operator's
    /// left, furthest from him — a corner he can put a finger on.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub zero_corner: String,
    /// Where the 4th axis is turned for this setup, degrees — `0`, `90`, `180`, `270`, or any
    /// angle the operator types. Read only on a rotary job ([`CamSetup::rotary`]); the face the
    /// setup's operations name is read off the part turned to this index, and the post writes the
    /// `A` word between consecutive setups.
    #[serde(skip_serializing_if = "is_zero_deg")]
    pub a_deg: f64,
}

/// Whether an index is the part's own orientation, so a setup that never names one writes no
/// field and every setup written before a rotary existed stays byte-identical in the design file.
fn is_zero_mm(v: &f64) -> bool {
    v.abs() < 1e-9
}

fn is_zero_deg(v: &f64) -> bool {
    v.abs() <= 1e-9
}

/// A blank that was never given a shape is the flat box every job had.
fn box_shape() -> String {
    "box".to_string()
}

/// Whether the blank is the historic flat box, so it writes no shape field at all.
fn is_box_shape(v: &str) -> bool {
    v == "box"
}

/// Whether the blank's section is centred on the rotary axis, so an on-axis blank writes no
/// `centre` at all and every design saved before one could be off-centre is byte-identical.
fn is_centred(v: &[f64; 2]) -> bool {
    v[0] == 0.0 && v[1] == 0.0
}

impl SetupPlacement {
    /// Whether the flip mirrors Y (the blank is turned over front-to-back, about an axis that
    /// runs along X) — which is the default and how a blank is turned over on a machine whose Y
    /// travel runs away from the operator. `flip_axis: "y"` turns it left-to-right instead and
    /// mirrors X.
    ///
    /// **The clamp route only.** A pinned flip turns about the line through its two pins, and that
    /// line decides the mirror, not this field; [`Self::fold_mirrors_y`] is the reading that knows
    /// it, and it is what a page must print before it tells an operator which way to fold.
    pub fn mirrors_y(&self) -> bool {
        !matches!(self.flip_axis.trim().to_ascii_lowercase().as_str(), "y" | "y_axis")
    }

    /// The corner this setup's program zeroes on, when the side names one itself.
    ///
    /// `None` is a side that inherits the job's origin corner through its own flip — which is what
    /// every setup written before a side could pick one does, and posts exactly the program it
    /// posted before.
    pub fn chosen_corner(&self) -> Option<CamCorner> {
        CamCorner::parse(&self.zero_corner)
    }

    /// Whether the blank is folded over **Y** — i.e. about a line that runs along X — given the
    /// plate positions of the pins it is held on.
    ///
    /// This is the one classification of a flip's direction. A fold keeps every point of its line
    /// where it was and swaps the two sides, so a line along X exchanges the blank's front and back
    /// (Y mirrors) and a line along Y exchanges its left and right (X mirrors). `pins` is `None`
    /// for a blank held by clamps, where [`Self::mirrors_y`] is the whole answer; `Some` when the
    /// placement names two pins, *whichever* `flip_axis` says — a pair of holes at x equal and y
    /// different is a vertical line, and a page that printed the default `flip_axis` over it would
    /// send the operator to fold the blank the other way and land the part a pin spacing out.
    ///
    /// A line that is square to neither axis (`|dx| == |dy|`, a 45° pair) mirrors neither: the
    /// answer falls back to `clamp_mirrors_y` because a fold about it also *rotates* the blank on
    /// the plate, which the words then say instead of naming an axis.
    pub fn fold_mirrors_y_of(pins: Option<[[f64; 2]; 2]>, clamp_mirrors_y: bool) -> bool {
        match pins {
            Some([a, b]) => {
                let (dx, dy) = ((b[0] - a[0]).abs(), (b[1] - a[1]).abs());
                if (dx - dy).abs() <= 1e-9 {
                    // Square to neither axis, or two pins on the same spot: no axis word is true.
                    clamp_mirrors_y
                } else {
                    dx > dy
                }
            }
            None => clamp_mirrors_y,
        }
    }

    /// [`Self::fold_mirrors_y_of`] for this placement's own `flip_axis` as the clamp default.
    pub fn fold_mirrors_y(&self, pins: Option<[[f64; 2]; 2]>) -> bool {
        Self::fold_mirrors_y_of(pins, self.mirrors_y())
    }

    /// The two positions this placement's pins stand at, when the **operator** defined them.
    ///
    /// `None` on the clamp route *and* on a placement that names holes of the plate: an id is not
    /// a position until it is looked up on a particular machine's table, which the document does
    /// not carry. Resolving either spelling to two plate points is the engine's job
    /// (`cam_flip::declared_sites`), so one reader answers for both.
    pub fn defined_pins(&self) -> Option<[[f64; 2]; 2]> {
        self.pins.as_ref().and_then(SetupPins::defined)
    }

    /// The two plate holes this placement names, when it names holes rather than positions.
    pub fn plate_pins(&self) -> Option<&[String; 2]> {
        self.pins.as_ref().and_then(SetupPins::plate)
    }
}

/// The cutter a job cuts with.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamTool {
    /// The tool's number in the machine's ATC: the `T` word the post writes.
    pub number: i64,
    /// Cutting diameter, mm.
    pub diameter: f64,
    /// The shank the collet holds, mm (not always the cutting diameter).
    pub shank: f64,
    pub flutes: u32,
    /// Usable flute length, mm: how deep this cutter can go before its shank rubs the wall.
    ///
    /// `None` means the setup said nothing, and the planner falls back to its own conservative
    /// default — which is why a 25 mm-deep pocket on a 32 mm-flute bit is refused when the number
    /// never reaches it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flute_length: Option<f64>,
    /// The cutter's overall length, mm: tip to the end of the shank, the `L` a tool is sold by.
    ///
    /// This is what the simulation draws the tool to. `None` means the library does not describe
    /// it, and the drawing says so rather than inventing a length.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub overall_length: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stickout_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub substrate: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub core_ratio: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_compliance_um_per_n: Option<f64>,
    /// Full included angle of a pointed tip (`drill`, `engraving`, `chamfer`), degrees.
    ///
    /// `None` draws a drill at the ISO 118° point and says a V-bit has no angle to draw.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip_angle: Option<f64>,
    /// Corner radius of a flat cutter, mm: how far its bottom edge is broken.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub corner_radius: Option<f64>,
    /// The flat left at the point of a V-bit, mm — the tip is truncated to this, not to a point.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip_diameter: Option<f64>,
    /// Feed per revolution, mm/rev: the chipload this cutter takes per turn of the spindle.
    ///
    /// When it is set, the cutting feed is **derived** rather than typed in:
    /// `feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]`. That is the form a drill's numbers
    /// come in — a driller sets a chipload, not a feed rate — and it is why the formula lives in
    /// the code instead of a pre-converted millimetre-per-minute number in a data file.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub feed_per_rev: Option<f64>,
    /// Spindle speed, rpm.
    pub rpm: f64,
    /// The tool's name, as the setup sheet prints it. Empty on a setup that named no library tool.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub name: String,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill`, or empty for an entry that
    /// never said. Empty is *planned* as `flat` — that is the shape the passes are walked for — but
    /// it is not printed as `flat`: a program's banner quotes this field, and a cutter nobody
    /// described gets no shape word rather than one it never claimed.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub kind: String,
    /// The library tool this cutter is, when it came from the library.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub library: String,
    /// The library material preset the numbers below came from, when they came from one.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub material: String,
    /// The numbers this tool runs at when they are not the job's. `None` — every setup written
    /// before a job could hold several tools — means the job's own [`CamCut`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cut: Option<CamCut>,
    /// Step fields explicitly set on this rack row. Absent on legacy racks with unknown provenance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_pins: Option<Vec<String>>,
    /// Positive provenance: no rack RPM, feed, chip or plunge was specified.
    /// Absent on older tools, whose numbers must be treated as fixed.
    #[serde(default, skip_serializing_if = "is_false")]
    pub auto_rates: bool,
    /// This cutter is **fitted by hand**, not fetched from the ATC: the operator chucks it and
    /// zeroes Z before the run, and the program must not stop for it.
    ///
    /// False — every setup written before the field existed — is a cutter in a pocket, and the
    /// program posts the `M6 T<n>` it always did. True, the post writes the change block with the
    /// fetch taken out: `M5`, the dwell, a comment saying no length is measured, then `M3`
    /// (see `solidcraft-cam`'s `program.rs`). That last part is the consequence an operator has to
    /// be told: there is no `G43` in this dialect, the `M6` is what drives the fixed setter, and
    /// without it the only length the machine knows is the zero somebody touched off.
    #[serde(default, skip_serializing_if = "is_false")]
    pub hand_loaded: bool,
}

/// A `bool` that is skipped when it is the default, so a document that never says `hand_loaded`
/// writes exactly the bytes it wrote before the field existed.
fn is_false(v: &bool) -> bool {
    !*v
}

impl CamTool {
    /// The single cutter a setup that named only a diameter has: the form every job had before a
    /// library existed.
    pub fn alone(number: i64, diameter: f64, shank: f64, flutes: u32, rpm: f64) -> Self {
        CamTool { number, diameter, shank, flutes, rpm, ..CamTool::default() }
    }
}

impl Default for CamTool {
    fn default() -> Self {
        // Numbered T1 and otherwise empty: a setup that names no cutter is refused when it is
        // planned, and this keeps a file that names none from asking for the probe dock (T0).
        CamTool {
            number: 1,
            diameter: 0.0,
            shank: 0.0,
            flutes: 0,
            flute_length: None,
            overall_length: None,
            stickout_mm: None,
            substrate: None,
            core_ratio: None,
            holder_compliance_um_per_n: None,
            tip_angle: None,
            corner_radius: None,
            tip_diameter: None,
            feed_per_rev: None,
            rpm: 0.0,
            name: String::new(),
            kind: String::new(),
            library: String::new(),
            material: String::new(),
            cut: None,
            step_pins: None,
            auto_rates: false,
            hand_loaded: false,
        }
    }
}

/// The job's cutting numbers. An operation may override any of them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamCut {
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// Plunge feed, mm/min.
    pub plunge: f64,
    /// Axial depth of cut per pass, mm.
    pub stepdown: f64,
    /// Radial engagement between passes, mm.
    pub stepover: f64,
}

/// The part of its face an operation machines.
///
/// A face's area is the loops its boundary chained into: its outline, and the openings inside it.
/// An operation that names no region cuts all of it, which is what every job did before a region
/// existed. A region narrows it, so two pockets on one face can be cut as two operations and a
/// small feature on a large plate no longer means milling the whole plate down.
///
/// Exactly one of the two forms is used, and `cam.toolpath.add` refuses both or neither:
///
/// * `loops` — the ordinals of the face's own loops, counting from 1, as `cam.job` lists them
///   (`job.loops[].ordinal`). Loop 1 is the face's outline; every other loop bounds a void of it,
///   which for a machined face is the mouth of a pocket or the wall of a hole. Selecting the mouth
///   of a pocket cuts that pocket and leaves the rest of the face alone; whatever stands inside a
///   chosen loop comes with it as an island the cutter keeps clear of.
/// * `polygon` — a boundary of the caller's own, in the job's stock frame, mm (X and Y measured
///   from the blank's centre, as every coordinate of a job is). It must be a simple polygon that
///   encloses an area and lies on the face's material; anything else is refused by name rather
///   than cut.
/// * `sketch` — the id of a sketch whose closed profiles this operation follows, which is how
///   text becomes a toolpath: `sketch.text` builds letterforms as sketch geometry, and the
///   engraver walks the loops of it instead of an area. The sketch must lie in a plane parallel
///   to the face; a loop per profile, in the job's stock frame, read again whenever the job is
///   planned, so editing the text moves the cut.
///
/// Exactly one of the three, never two: a region is one answer to "what does this operation
/// cut".
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamRegion {
    /// Ordinals of the face's boundary loops, counting from 1.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub loops: Vec<u64>,
    /// An explicit boundary, `[[x, y], …]`, mm in the job's stock frame.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub polygon: Vec<[f64; 2]>,
    /// The feature id of a sketch whose closed profiles the operation follows.
    ///
    /// Read when the job is planned, never saved as geometry: a text's letterforms are the
    /// sketch's, so a design whose text is edited engraves the letters it now holds.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sketch: Option<u64>,
    /// **The stock standing in a hole of the part**, rather than a patch of the face's own
    /// material.
    ///
    /// A hole right through the part leaves the blank solid where the design has void, and that
    /// column has to be cut from every side that still holds it — `cam.verify` checks each setup
    /// from the blank, so a column one side leaves standing is charged to both. The only boundary
    /// the design gives that column is the mouth's own loop, and a mouth that is not one of the
    /// machined face's loops has *no* face material under it at all by construction: it would fail
    /// the test that stops a polygon being drawn over air. So the planner marks the region for what
    /// it is, and it is cleared as its own area, with nothing on the face subtracted from it
    /// (t_b4be9a31). The word is the planner's certificate, and it is **re-proved** wherever a
    /// caller states it: `cam.toolpath.add` and `cam.toolpath.set` read the part again and refuse a
    /// ring with part material standing in it, so a boundary an operator draws is still held to the
    /// face's own material unless it is genuinely a void.
    #[serde(default, skip_serializing_if = "is_false")]
    pub column: bool,
    /// **The part's own release ring**, rather than a patch of the machined face's material.
    ///
    /// A release cut has to follow the part's *silhouette* — every cell the part stands in,
    /// traced off the same raster `cam.verify` judges a program against — whenever the machined
    /// face's own outer loop lies inside the part: on a part whose face is a boss or a pad, loop
    /// 1 is that boss's edge, and a cut round it passes through the part. The ring is traced from
    /// cells, so it is not one of the model's loops and no ordinal can name it; it is also several
    /// hundred points long, so it is **not** saved as a polygon. It is saved as this word, and it
    /// is traced again every time the job is planned, exactly as a sketch region is resolved again
    /// — edit the drawing and the ring follows it.
    ///
    /// Only a `contour` cuts a profile, and it is cut from the outside (the cutter rides beside
    /// the ring); both are refused by name on the planner's side. Written only for a ring the
    /// operator asked for by name (`region: {"kind": "silhouette"}`); every other region is a
    /// loop, a polygon or a sketch.
    #[serde(default, skip_serializing_if = "is_false")]
    pub silhouette: bool,
}

impl CamRegion {
    /// Whether the region names nothing (which is how a whole-face operation is stored).
    pub fn is_empty(&self) -> bool {
        self.loops.is_empty() && self.polygon.is_empty() && self.sketch.is_none() && !self.silhouette
    }

    /// How many of the ways of naming a region this one uses: 1 is a region, 0 is the whole
    /// face, and anything more is a caller who has not decided what to cut.
    pub fn given(&self) -> usize {
        usize::from(!self.loops.is_empty())
            + usize::from(!self.polygon.is_empty())
            + usize::from(self.sketch.is_some())
            + usize::from(self.silhouette)
    }
}

/// One hole of the machine's plate that a `drill` cuts, by the id on the table.
///
/// The position is deliberately **not** saved: it is the machine's, read from the profile when the
/// operation is planned, so a plate that is measured again moves the drill and a saved job cannot
/// carry yesterday's coordinates into today's program.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CamBedHole {
    /// The hole's label on the plate (`P3`), matched without case against the profile.
    pub id: String,
    /// This hole's own floor, mm below the stock top, when it is not the operation's `depth`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth: Option<f64>,
}

/// **A hole an operation cuts where the machined face draws no loop of it.**
///
/// A countersink is the case that makes this necessary: the design's Ø4.0 mouth is a loop of the
/// face and its Ø2.2 bore is a *cylinder face* below the wall. Nothing in the loop set names that
/// bore, so a `hole_diameter` — which picks among the face's loops — has nothing to pick: the
/// column stands in the blank and `cam.verify` charges it to the plan as `missed_material`.
///
/// A stated hole is a position and a diameter, mm in the job's stock frame, in the order the
/// holes are cut. It is the same reading `bed_holes` gives a hole of the machine's plate, taken
/// from the part instead: the row cuts exactly these holes and nothing else.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamHolePoint {
    /// The centre, mm in the job's stock frame (X and Y centred on the blank).
    pub at: [f64; 2],
    /// The hole's diameter, mm.
    pub diameter: f64,
}

/// Whether an operation runs in the part's own setup (side A), for `skip_serializing_if`: a
/// document written before a job could hold two setups carries no `setup` at all.
#[allow(clippy::trivially_copy_pass_by_ref)]
fn is_zero_setup(v: &u8) -> bool {
    *v == 0
}

/// Stable geometric identity for a cut edge targeted by a `deburr` operation.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CamEdgeTarget {
    /// Original ordinal edge id (`e1`, `e2`, ...) for diagnostics.
    pub id: String,
    /// Upper surface Z of the rim, mm.
    pub above: f64,
    /// Dihedral angle of the rim, degrees.
    pub dihedral_deg: f64,
    /// Centroid `[x, y]` of the rim, mm.
    pub centroid: [f64; 2],
    /// Minimum local wall drop recorded when planned, mm.
    pub min_wall_mm: f64,
    /// True when material is outside the loop (hole/pocket rim), false for an outer/boss rim.
    pub is_hole: bool,
    /// Enclosed area of the rim, mm².
    pub area_mm2: f64,
    /// Perimeter length of the rim, mm.
    pub perimeter_mm: f64,
    /// Canonical boundary loop points `[x, y]` (mm) for bounded symmetric boundary-distance checks.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rim: Vec<[f64; 2]>,
    /// Allowed dihedral window `[min, max]` and clearance policy when created by auto-deburr.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_angle_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_angle_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall_clearance_mm: Option<f64>,
    /// True when the operator requested `levels: "top"` only so acceptance and rebuild enforce
    /// the exact same top-elevation filter as proposal.
    #[serde(default)]
    pub top_level_only: bool,
}

/// One operation of the setup: what to cut, how deep, and the numbers it runs at when they are
/// not the job's.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamOperation {
    /// The operation's id, as `cam.toolpath.add` returned it (`pocket-1` by default).
    pub id: String,
    /// `face`, `pocket`, `adaptive`, `contour`, `trace`, `drill`, `engrave`, `vcarve`, `deburr`,
    /// `rest`, `bore`, `rough3d`, or one of the three surface passes `waterline`, `parallel` and
    /// `pencil` (which read the part's own surface through [`Self::cell`] rather than cutting in a
    /// plane). `rough3d` reads the same map: it steps Z levels down through the part's own surface
    /// and clears each one, and its `depth` is where the roughing stops — a finishing pass takes the
    /// allowance it leaves.
    pub op: String,
    /// The face it is planned on, when it is not the job's own.
    pub face: Option<u64>,
    /// Sorted face indices for a stepped level, including its floor anchor (`face`).
    /// An empty list keeps the single-face interpretation used by manual and older jobs.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_faces: Vec<u64>,
    /// The ATC slot of the job tool this operation runs with, when it is not the job's first.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tool: Option<i64>,
    /// The part of the face this operation cuts. Absent cuts the whole face.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub region: Option<CamRegion>,
    /// Which setup of the job an operation runs in: 0 is side A, the part as it is modelled;
    /// 1 is side B, the blank turned over.
    ///
    /// An operation on side B is planned against the geometry as it stands *after* the flip — the
    /// face that pointed down from the blank now points up — so its toolpath, its depth and its
    /// coordinates are the second program's, and it is posted on its own
    /// (`cam.gcode.export {setup: "b"}`). Absent — every operation written before a job could hold
    /// two setups — is side A.
    #[serde(skip_serializing_if = "is_zero_setup")]
    pub setup: u8,
    /// The diameter of the holes a `drill` or a `bore` takes, mm, matched within 0.05 mm as the
    /// bit is. Absent takes every round hole of the face or of the region. This is how a face with
    /// two hole sizes is drilled by two operations instead of not at all.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hole_diameter: Option<f64>,
    /// **The holes this operation cuts that the machined face draws no loop of**, in the order it
    /// cuts them. Absent on every operation whose holes are the face's own loops, which is what
    /// `hole_diameter` narrows.
    ///
    /// This is how a row can cut a bore that exists in the design as a cylinder face rather than
    /// as a loop — the Ø2.2 neck under a countersink's wall is the case that asked for it
    /// (t_be097478). A `drill` takes each hole's diameter as the bit it needs; a `bore` takes any
    /// cutter smaller than the hole.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<CamHolePoint>,
    /// The holes of the machine's own plate a `drill` cuts, by the id printed beside them on the
    /// table (`P3`, `C9`), in the order they were picked.
    ///
    /// A hole here is a *position*, not a feature of the part: the coordinates are the bed's, read
    /// from the machine profile when the operation is planned, so a profile whose plate is
    /// re-measured moves the drill with it and nothing is retyped. A per-hole `depth` overrides the
    /// operation's own floor for that hole, because a fixture does not always land on a flat.
    ///
    /// Empty — every operation written before a plate could be picked — drills the face's own
    /// holes instead, which is what `hole_diameter` narrows.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bed_holes: Vec<CamBedHole>,
    /// Peck depth of a `drill`, mm (none = one plunge to the floor).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peck: Option<f64>,
    /// The floor of the cut, mm below the top of the stock. Absent means the machined face.
    pub depth: Option<f64>,
    /// **The cell the part's surface is read at**, mm, for the three passes that follow it
    /// (`waterline`, `parallel`, `pencil`).
    ///
    /// A surface pass is planned on a height map of the part, and the cell is the accuracy that
    /// map is bought at: the tightest a pass can follow the surface, the number the report's cusp
    /// is meaningful beside, and the cost — a 0.05 mm cell over a 160 mm blank is ten million
    /// samples where 0.15 mm is a million. Absent is the check's own default (`DEFAULT_CELL_MM`,
    /// 0.15 mm), which is what every surface pass was planned at before an operator could buy a
    /// finer one. Refused on any operation that does not follow the surface, because a cell there
    /// would be a tolerance nothing in the plan reads.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cell: Option<f64>,
    /// **The operation this one must run immediately after**, by id — a finishing pass carries the
    /// id of the rough it was planned from.
    ///
    /// A finishing pass is written against the wall its rough left standing (0.15 mm on aluminium),
    /// and that allowance is finer than the stock model the planner and the run-order pass measure
    /// on. A pass that cannot see a 0.15 mm wall cannot prove that a row slipped between the rough
    /// and its finish left the wall alone, so the two are kept together by record rather than by
    /// proof: the pair travels as one unit, and no reorder may separate them.
    ///
    /// Absent for every operation that is not a finish. Absent also on an operation whose rough is
    /// no longer in the program — the sentence is about a row that is here, and a dangling id would
    /// mean nothing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub after: Option<String>,
    /// How much a `face` operation takes off the top, mm.
    pub skim: Option<f64>,
    /// `outside` or `inside`, for a contour.
    pub side: Option<String>,
    pub tabs: Option<CamTabs>,
    /// The numbers this operation sets for itself. Absent ones are the job's.
    pub cut: CamOverrides,
    /// **Which of [`cut`](Self::cut)'s numbers a caller stated**, by field name (`feed`, `plunge`,
    /// `rpm`, `stepdown`, `stepover`, `stock_to_leave`).
    ///
    /// A number somebody typed is a decision; a number the operation carries because nobody typed
    /// one is a snapshot of whatever the job happened to hold at the time, and a job that later
    /// learns its material — or whose cutter's library preset is corrected — must be able to let
    /// those go. `cam.toolpath.set {refresh_cut: true}` re-derives only the unstated ones, and this
    /// list is what tells the two apart.
    ///
    /// Empty on every operation written before this list existed: those numbers were the job's
    /// numbers at the moment the operation was added, which is exactly the snapshot a refresh is
    /// for.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cut_typed: Vec<String>,
    /// Why the operation is here, in the sentence `cam.plan` proposed it with. Empty for an
    /// operation a caller built by hand — the planner's reasons are the planner's to give, and a
    /// retyped one would be a reason nobody gave.
    ///
    /// It is saved with the setup so the setup sheet can print why each operation is in the
    /// program, beside the order it runs in: an operator standing at the machine should not have
    /// to remember why the third operation is there.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub reason: String,
    /// Who chose this operation's tool: `operator` when the operator changed the cutter a plan
    /// proposed, empty when the planner did (or when the operation was built by hand).
    ///
    /// This is what makes the choice stick: a replan re-derives around a tool an operator pinned,
    /// and never quietly puts its own choice back (`cam.plan` → `tool_source`).
    #[serde(skip_serializing_if = "String::is_empty")]
    pub tool_source: String,
    /// What the operator asked this operation's passes to do: `"climb"` (the default) or
    /// `"conventional"`.
    ///
    /// Absent means climb, which is what a finishing pass wants and what every operation written
    /// before the choice existed asks for — so the field costs nothing in a document that does not
    /// set it. It is honoured against the cutter's real rotation: the planner reverses a pass when
    /// the requested mode needs it, and a pass the geometry forces the other way is reported as
    /// such on the setup sheet, by name, rather than silently mixed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub direction: Option<String>,
    /// What keeps this operation cool and its chips moving: `air` (`M7`, off with `M9`),
    /// `vacuum` (`M801 S100` / `M802`), `auto_vacuum` (`M331` / `M332`), `external` (`M851 S100`
    /// / `M852`), or empty for nothing at all.
    ///
    /// Empty is what every operation written before this field existed means, and it writes no
    /// code: the operation posts the bytes it always posted. A non-empty word is turned on after
    /// the operation's spindle is running and off again at the end of the operation, never left
    /// running into the next one.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub coolant: String,
    /// The path a `trace` cuts: the pieces of the line, in the order the cutter runs them, mm in
    /// the job's stock frame.
    ///
    /// Empty — which is every operation that is not a trace, and every operation written before a
    /// trace existed — is an operation that cuts an area instead. This is the field that makes an
    /// operation follow a line the operator drew rather than a face's boundary: a slot centreline,
    /// an arc in a sketch, the edge of a body, a scribed line round a template.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub path: Vec<CamPathPiece>,
    /// How the cutter gets down into the material at the start of the operation: empty is the
    /// planner's own choice (`auto`), and `helix`, `ramp` and `plunge` are the three it can be
    /// told to make instead. A pocket or an adaptive pass can take any of them (a helix needs an
    /// area to spiral down in, so it is refused where there is none); a contour takes `ramp` and
    /// `plunge`; a trace takes `ramp` and `plunge`. The material's own policy is what `auto`
    /// runs: aluminium is never plunged into, foam and MDF are.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub entry: String,
    /// The arc or line the cutter enters the cut along, instead of plunging on the geometry.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lead_in: Option<CamLead>,
    /// The arc or line it leaves along.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lead_out: Option<CamLead>,
    /// How far past the seam of a **closed** trace or contour to keep cutting, mm: the blend that takes the
    /// witness mark of the entry out of the wall. Zero is a trace that stops where its path ends.
    #[serde(skip_serializing_if = "is_zero_mm")]
    pub overlap: f64,
    /// Reduce feed at concave wall turns unless the feed is pinned.
    #[serde(default, skip_serializing_if = "is_false")]
    pub corner_feed: bool,
    /// Peel tight concave profile turns and roll tangentially around sharp convex vertices.
    #[serde(default, skip_serializing_if = "is_false")]
    pub corner_relief: bool,
    /// Limit feed near changes of contour immersion in remaining stock.
    #[serde(default, skip_serializing_if = "is_false")]
    pub transition_feed: bool,
    /// Optional travel policy for parallel surface finishing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallel_mode: Option<String>,
    /// Clear pocket interiors with clipped parallel strokes.
    #[serde(default, skip_serializing_if = "is_false")]
    pub raster: bool,
    /// Allow verified safe-plane links and fast bore pilot returns.
    /// Peck drills always use the cleared column, including in older jobs.
    #[serde(default, skip_serializing_if = "is_false")]
    pub efficient_links: bool,
    /// Prefer a straight outer wall away from tab transitions.
    #[serde(default, skip_serializing_if = "is_false")]
    pub smart_seam: bool,
    /// Try clearance-checked tangential leads on a pre-roughed outer finish.
    #[serde(default, skip_serializing_if = "is_false")]
    pub finish_leads: bool,
    /// Power-limited feed assigned by the planner. Never overrides an operator pin.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_feed: Option<f64>,
    /// Derived operation RPM, lateral feed and plunge. Kept out of operator overrides.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_cut: Option<[f64; 3]>,
    /// The angle a ramp entry descends at, degrees. Absent is the engine's own (2°).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ramp_angle: Option<f64>,
    /// Literal blocks spliced into the program at this operation, in the operator's own words.
    ///
    /// This is the escape hatch: a `M491`, a dwell, a comment, a sequence this build has no field
    /// for. It is *not* a hole in the verification — a block may carry no motion, no tool change
    /// and no canned cycle, so nothing in it can move the machine to a place the check has not
    /// judged. A line that would is refused with its line number when the operation is added.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub blocks: Vec<CamBlock>,
    /// The groove width an `engrave` cuts at the surface, mm.
    ///
    /// A V-bit's width and its depth are one number at a given tip angle, and a drawing of
    /// lettering says the width. Absent means the operation was given a `depth` instead and the
    /// width follows from it — exactly one of the two is set on an engraving, and neither is set
    /// on any other operation.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    /// The deepest a `vcarve` may cut below the surface, mm — the flat left at the bottom of a
    /// region too wide for the bit to reach the point of.
    ///
    /// Absent is "as deep as the region's own width asks for", which is the operation's whole
    /// point: a V-carve's depth is derived from the channel it is in, never commanded.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flat_depth: Option<f64>,
    /// **The cut edges a `deburr` breaks**, by the ids `cam.edges` reports.
    ///
    /// Empty is every reachable rim whose upper face is the machined face — the top of every
    /// pocket, hole and the outline — which is the default a deburr is added with. The ids are
    /// kept rather than the rims themselves: the rims are read from the stock the operations ahead
    /// of this one leave, so a reorder or a re-depth that moves an edge moves the pass with it, and
    /// an edge that a cut no longer creates is no longer broken (the plan says so by name).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub edges: Vec<String>,
    /// Stable geometric fingerprints for `deburr` edges (centroid, elevation, dihedral, material
    /// side, area, perimeter, canonical rim points, and auto-deburr filter bounds). Persisted so
    /// edits, insertions, and rebuilds never silently jump onto a different edge when ordinal
    /// `e1`/`e2` IDs renumber.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edge_targets: Vec<CamEdgeTarget>,
    /// **The operation whose work this one finishes**, by ATC slot: for a `rest` pass, the cutter
    /// whose reach defines the leftover.
    ///
    /// A rest pass is the one operation planned from what a *tool* could not do, so the tool is part
    /// of the operation and not a hint: "Ø3.175 finishing what the Ø6 left" is a different program
    /// from the same cut finishing what a Ø4 left. Absent reads the operation immediately before
    /// this one in the run order, which is the common case and the one `rest_source: "previous"`
    /// names.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reference_tool: Option<i64>,
    /// Where a `rest` pass reads its leftover from: `previous` (the operation before it in the run
    /// order — the default) or `stock` (the whole in-process stock over the face).
    ///
    /// Empty is every operation that is not a rest pass, and every rest pass written before this
    /// field existed. Kept as a word rather than a flag so the row can print which reading the
    /// numbers came from: the two answer different questions and produce different programs.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub rest_source: String,
    /// **`Ignore stock less than`**, mm: the thinnest leftover a `rest` pass will chase.
    ///
    /// Without it a rest pass thrashes — thousands of tiny moves over feathers thinner than the
    /// cutter can cut cleanly, on every corner of the part. The number is measured two ways and both
    /// are reported: material standing less than this above the floor is left, and leftover narrower
    /// than this (the region opened by a disc of half this radius) is left.
    ///
    /// On a **`pencil`** pass the same number is the operation's threshold: a corner whose reach —
    /// the material the cutter's flanks cannot get to — is shallower than this is left alone, and
    /// the note says the number the decision was made at. Absent is the planner's ten-micron floor,
    /// which no machine holds. Refused on every other operation kind.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ignore_below: Option<f64>,
    /// Maximum vertical spacing of intermediate rough3d rest shelves, mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_up_mm: Option<f64>,
    /// Restrict rough3d to the material left by earlier operations.
    #[serde(default, skip_serializing_if = "is_false")]
    pub rest_3d: bool,
    /// Ignore 3D stock excess at or below this height in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub residual_tolerance_mm: Option<f64>,
    /// Recompute the protected shelf mask for this automatic floor clear.
    #[serde(default, skip_serializing_if = "is_false")]
    pub clip_shelves: bool,
}

/// One piece of a hand-authored path: a straight or a circular arc, in the job's stock frame.
///
/// Stored as the geometry itself rather than a reference into the model, so a trace keeps cutting
/// where it was drawn when the sketch that inspired it is edited: an operation is a decision about
/// the part, and a decision that silently follows a later edit is not the one that was made.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum CamPathPiece {
    /// A straight cut from `from` to `to`.
    Line { from: [f64; 2], to: [f64; 2] },
    /// A circular cut: centre, radius, start angle and sweep, all in the stock frame, degrees
    /// counter-clockwise positive. A negative sweep is a clockwise cut.
    Arc { centre: [f64; 2], radius: f64, start_deg: f64, sweep_deg: f64 },
}

impl CamPathPiece {
    /// The point the piece begins at.
    pub fn start(&self) -> [f64; 2] {
        match self {
            CamPathPiece::Line { from, .. } => *from,
            CamPathPiece::Arc { centre, radius, start_deg, .. } => {
                let a = start_deg.to_radians();
                [centre[0] + radius * a.cos(), centre[1] + radius * a.sin()]
            }
        }
    }

    /// The point the piece ends at.
    pub fn end(&self) -> [f64; 2] {
        match self {
            CamPathPiece::Line { to, .. } => *to,
            CamPathPiece::Arc { centre, radius, start_deg, sweep_deg } => {
                let a = (start_deg + sweep_deg).to_radians();
                [centre[0] + radius * a.cos(), centre[1] + radius * a.sin()]
            }
        }
    }

    /// How long the piece is, mm.
    pub fn length(&self) -> f64 {
        match self {
            CamPathPiece::Line { from, to } => {
                let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
                (dx * dx + dy * dy).sqrt()
            }
            CamPathPiece::Arc { radius, sweep_deg, .. } => radius.abs() * sweep_deg.to_radians().abs(),
        }
    }
}

/// A lead-in or lead-out: how the cutter gets on and off the line it is cutting, so the wall is
/// entered along a curve instead of being plunged into.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamLead {
    /// `arc` (a quarter circle tangent to the path) or `line` (a straight run along it).
    pub kind: String,
    /// Radius of an arc lead, or length of a line lead, mm.
    pub size: f64,
    /// `left` or `right` of the direction of travel; empty is the engine's default (left).
    pub side: String,
}

impl Default for CamLead {
    fn default() -> Self {
        CamLead { kind: "arc".to_string(), size: 0.0, side: String::new() }
    }
}

/// Literal G-code spliced at one point of an operation: the operator's own words.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamBlock {
    /// `start` (after the spindle is running, before the first move) or `end` (after the last
    /// move, before the coolant goes off). Empty is `start`.
    pub when: String,
    /// The lines, exactly as they are to appear in the file, without their line numbers.
    pub lines: Vec<String>,
}

/// The numbers an operation may set for itself. Absent means the job's own.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamOverrides {
    pub feed: Option<f64>,
    pub plunge: Option<f64>,
    /// Spindle speed this operation runs at, rpm. The post writes an `M3` of its own before the
    /// operation when it differs from the tool's.
    pub rpm: Option<f64>,
    pub stepdown: Option<f64>,
    pub stepover: Option<f64>,
    /// Material left standing on the wall for a finishing pass, mm (pocket, adaptive, contour).
    pub stock_to_leave: Option<f64>,
}

impl CamOverrides {
    /// Whether every number is absent: an operation that runs entirely at the job's numbers.
    pub fn is_empty(&self) -> bool {
        self.feed.is_none()
            && self.plunge.is_none()
            && self.rpm.is_none()
            && self.stepdown.is_none()
            && self.stepover.is_none()
            && self.stock_to_leave.is_none()
    }

    /// The numbers this object states, by the name a reply and a refresh know them by, in a fixed
    /// order: `feed`, `plunge`, `rpm`, `stepdown`, `stepover`, `stock_to_leave`.
    #[must_use]
    pub fn field_names(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for (name, v) in [
            ("feed", self.feed),
            ("plunge", self.plunge),
            ("rpm", self.rpm),
            ("stepdown", self.stepdown),
            ("stepover", self.stepover),
            ("stock_to_leave", self.stock_to_leave),
        ] {
            if v.is_some() {
                out.push(name.to_string());
            }
        }
        out
    }

    /// The number this object states under `field`, if it states one.
    #[must_use]
    pub fn number(&self, field: &str) -> Option<f64> {
        match field {
            "feed" => self.feed,
            "plunge" => self.plunge,
            "rpm" => self.rpm,
            "stepdown" => self.stepdown,
            "stepover" => self.stepover,
            "stock_to_leave" => self.stock_to_leave,
            _ => None,
        }
    }

    /// Let go of the number this object states under `field`: the operation goes back to following
    /// its cutter's own numbers. `true` when it held one, which is what a refresh reports.
    pub fn release(&mut self, field: &str) -> bool {
        let slot = match field {
            "feed" => &mut self.feed,
            "plunge" => &mut self.plunge,
            "rpm" => &mut self.rpm,
            "stepdown" => &mut self.stepdown,
            "stepover" => &mut self.stepover,
            "stock_to_leave" => &mut self.stock_to_leave,
            _ => return false,
        };
        slot.take().is_some()
    }
}

/// The holding tabs a contour leaves standing, exactly as it was told them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CamTabs {
    pub count: u64,
    /// Width along the cut path, mm.
    pub width: f64,
    /// Height above the floor of the cut, mm.
    pub height: f64,
    /// Path distance of the first tab, in degrees round the loop.
    pub start_deg: f64,
}

impl CamSetup {
    /// Whether there is anything to plan: a setup with no body or no cutter is no setup.
    pub fn is_empty(&self) -> bool {
        self.body.is_empty() || self.tool.diameter <= 0.0
    }

    /// How many setups this job holds: two when it names a flipped placement, one otherwise.
    ///
    /// A job with no `placements` at all — every setup written before a part could be turned over
    /// — is one setup, at `stock.blank_xy`, and plans exactly what it always did.
    pub fn setup_count(&self) -> usize {
        if self.rotary.is_some() {
            // A rotary job's setups are its indices: one program that turns A between them.
            self.placements.len().max(1)
        } else if self.placements.iter().skip(1).any(|p| p.flip) {
            2
        } else {
            1
        }
    }

    /// Where setup `index`'s blank sits on the plate, as the job wrote it, with every field
    /// filled in: the blank at `stock.blank_xy` (side A) when the job named no placement of its
    /// own, and the same blank turned over for side B.
    pub fn placement(&self, index: usize) -> SetupPlacement {
        let named = self.placements.get(index).cloned().unwrap_or_default();
        SetupPlacement {
            blank_xy: named.blank_xy.or(self.stock.blank_xy),
            pins: named.pins,
            flip: named.flip || (self.rotary.is_none() && index > 0),
            flip_axis: if named.flip_axis.is_empty() { "x".to_string() } else { named.flip_axis },
            zero_corner: named.zero_corner,
            a_deg: named.a_deg,
        }
    }

    /// The rotary index of setup `index`, degrees: the part's own orientation on a job with no
    /// rotary, and the `A` word the program turns to between setups on one.
    pub fn index_of(&self, index: usize) -> f64 {
        if self.rotary.is_none() {
            return 0.0;
        }
        self.placement(index).a_deg
    }

    /// The job's cutters, in the order they first cut.
    ///
    /// A setup that holds one tool — every setup written before a job could hold several — has
    /// its list empty, and its one tool is [`CamSetup::tool`]. A multi-tool setup has both: the
    /// list, and the first tool copied into `tool` for a reader that knows only the old form.
    pub fn tools(&self) -> Vec<CamTool> {
        if self.tools.is_empty() {
            vec![self.tool.clone()]
        } else {
            self.tools.clone()
        }
    }

    /// The tool an operation runs with, by ATC slot, or the job's first when it names none.
    pub fn tool_at(&self, number: Option<i64>) -> Option<CamTool> {
        let tools = self.tools();
        match number {
            None => tools.first().cloned(),
            Some(n) => tools.iter().find(|t| t.number == n).cloned(),
        }
    }

    /// The operations' ids in run order, for a message that has to name them.
    pub fn operation_ids(&self) -> Vec<&str> {
        self.operations.iter().map(|o| o.id.as_str()).collect()
    }

    /// The first id two operations share, if any do.
    ///
    /// An id names one operation: `cam.job`, `cam.toolpath.set`, `cam.toolpath.remove`, the
    /// view's per-operation switches and the program's comments all find an operation by it, so a
    /// setup that holds the same id twice describes a job no command can address honestly (and
    /// `plan_setup` inserts both into one placement map). A design carrying one is refused when it
    /// is read (`crate::format::read`) rather than repaired here: the file on disk is the
    /// operator's work, and dropping or renaming one of two operations is not this type's to do.
    pub fn duplicate_operation_id(&self) -> Option<&str> {
        let mut seen = std::collections::BTreeSet::new();
        self.operations.iter().map(|o| o.id.as_str()).find(|id| !seen.insert(*id))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wave15_legacy_tool_omits_calibration() {
        let old = serde_json::to_value(setup()).unwrap();
        assert!(old.get("flex_fail_um").is_none());
        for k in ["stickout_mm", "substrate", "core_ratio", "holder_compliance_um_per_n"] {
            assert!(old["tool"].get(k).is_none());
        }
        assert_eq!(serde_json::from_value::<CamSetup>(old).unwrap(), setup());
    }

    #[test]
    fn wave15_calibration_roundtrip() {
        let mut job = setup();
        job.flex_fail_um = Some(20.);
        job.tool.stickout_mm = Some(22.);
        job.tool.substrate = Some("hss".into());
        job.tool.core_ratio = Some(0.75);
        job.tool.holder_compliance_um_per_n = Some(0.);
        for rack in [vec![], vec![job.tool.clone(), CamTool::default()]] {
            job.tools = rack;
            let saved = serde_json::to_string(&job).unwrap();
            assert_eq!(serde_json::from_str::<CamSetup>(&saved).unwrap(), job);
        }
    }

    fn setup() -> CamSetup {
        CamSetup {
            flex_fail_um: None,
            machine: "carvera_c1".to_string(),
            name: "end cap".to_string(),
            body: "Body1".to_string(),
            face: 3,
            stock: CamStock {
                size: [120.0, 80.0, 12.0],
                shape: "box".to_string(),
                material: "aluminum_6061".to_string(),
                part_offset: [20.0, -10.0, 1.0],
                align: "centre".to_string(),
                margin: None,
                blank_xy: None,
                allowance: 0.5,
            },
            tool: CamTool { number: 2, diameter: 3.175, shank: 3.175, flutes: 1, rpm: 9000.0, ..CamTool::default() },
            tools: Vec::new(),
            // Written before the permit existed: no list is every cutter the operator can load, so
            // a fixture that names none keeps the numbers it has.
            loadable: Vec::new(),
            cut: CamCut { feed: 889.0, plunge: 381.0, stepdown: 1.016, stepover: 1.27 },
            // Every one of those numbers was typed into the fixture, so a refresh may not touch
            // them: the same rule a job created by `cam.job.create` follows.
            cut_typed: vec!["feed".to_string(), "plunge".to_string(), "stepdown".to_string(), "stepover".to_string()],
            safe_z: 30.0,
            retract_z: 40.0,
            // Written before the field existed: an empty word is `auto`, the planner's policy.
            entry: String::new(),
            operations: vec![CamOperation {
                id: "pocket-1".to_string(),
                op: "pocket".to_string(),
                depth: Some(6.35),
                cut: CamOverrides { feed: Some(300.0), rpm: Some(6000.0), stock_to_leave: Some(0.2), ..CamOverrides::default() },
                ..CamOperation::default()
            }],
            placements: Vec::new(),
            rotary: None,
            origin: CamOrigin::default(),
            probe: CamProbe::default(),
            keepouts: Vec::new(),
            // A setup that declares no fixture: the shelf of jobs written before a fixture could
            // be declared, and the state every keep-out test below starts from.
            fixtures: Vec::new(),
            // The pinned fixtures are all M3: a field nobody set is the rotation every program
            // posted before one could be chosen ran at.
            spindle: None,
            skipped: Vec::new(),
            // No plan has measured this setup's rows yet: the readings arrive when one is accepted.
            residual: Vec::new(),
            // Nothing has been accepted yet: every failure still stops a post.
            accepted: Vec::new(),
            // The order is the planner's until an operator pins it: the state of every setup
            // written before an order could be pinned.
            order_pinned: false,
            declined: Vec::new(),
            rebuild_declines: Vec::new(),
        }
    }

    #[test]
    fn stepped_level_faces_are_optional_and_round_trip() {
        let mut op = CamOperation { face: Some(8), op: "pocket".into(), ..CamOperation::default() };
        let old = serde_json::to_value(&op).unwrap();
        assert!(old.get("member_faces").is_none());
        assert!(serde_json::from_value::<CamOperation>(old).unwrap().member_faces.is_empty());
        op.member_faces = vec![2, 8, 17];
        let restored: CamOperation = serde_json::from_str(&serde_json::to_string(&op).unwrap()).unwrap();
        assert_eq!(restored.face, Some(8));
        assert_eq!(restored.member_faces, op.member_faces);
    }

    /// The features a plan named as ones it could not cut outlive the session: they are written
    /// into the design with the setup, reason and all, so reopening the file still says what the
    /// program is not. A setup that named none writes no field at all.
    #[test]
    fn the_features_a_plan_could_not_cut_survive_the_file() {
        let mut before = setup();
        before.skipped = vec![CamSkip {
            setup: 0,
            feature: "the Ø3.400 hole at (43.09, 55.85)".to_string(),
            why: "no mounted cutter both fits the hole and reaches its floor".to_string(),
            depth_mm: None,
            ..CamSkip::default()
        }];
        let text = serde_json::to_string(&before).expect("a setup serializes");
        // The skip reaches the file with the side it is about: `CamSkip` writes `setup` first, so
        // the assertion names both keys rather than a prefix the field order no longer produces.
        assert!(
            text.contains("\"skipped\":[{\"setup\":0,\"feature\":\"the Ø3.400 hole at (43.09, 55.85)\""),
            "{text}"
        );
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, before);
        assert_eq!(after.skipped.len(), 1);

        // **A face the reader could not read survives with its identity, its area and its height.**
        // Those three are why the entry is enumerable: the face number is the one every CAM command
        // hands out, the area is what an operator prices the omission with, and the depth is where
        // he puts the caliper. A refusal that lost them on save would be back to a sentence.
        let mut typed = setup();
        typed.skipped = vec![CamSkip {
            setup: 1,
            feature: "face 740, a level of the part 4.50 mm below the top of the blank (703.77 mm²), which the face reader cannot interpret".to_string(),
            why: "edge 5731 of face 739 of `Main lid` is not an exact curve in that face's plane, so its boundary cannot be read".to_string(),
            depth_mm: Some(4.5),
            kind: "face".to_string(),
            face: Some(739),
            area_mm2: Some(701.0913),
            opens_to_mm: None,
            footprint: None,
            width_mm: None,
        }];
        let text = serde_json::to_string(&typed).expect("a typed skip serializes");
        let back: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(back, typed, "kind, face and area are the entry, not decoration: {text}");
        assert_eq!(back.skipped[0].kind, "face");
        assert_eq!(back.skipped[0].face, Some(739));
        assert_eq!(back.skipped[0].area_mm2, Some(701.0913));
        assert_eq!(back.skipped[0].depth_mm, Some(4.5));

        // **An entry written before the vocabulary existed still opens, with nothing invented.**
        // `kind` reads empty (the arrangement `feature` always meant), and no face or area is
        // guessed: the sheet prints the entry exactly as the build that wrote it did.
        let old = serde_json::json!({
            "setup": 0,
            "feature": "the Ø3.400 hole at (43.09, 55.85)",
            "why": "no mounted cutter both fits the hole and reaches its floor"
        });
        let read: CamSkip = serde_json::from_value(old).expect("an older entry opens");
        assert_eq!(read.kind, "", "an entry from before the kinds reads as nothing, not as `feature`");
        assert_eq!(read.face, None);
        assert_eq!(read.area_mm2, None);

        // **A mouth refused as a tapered wall keeps both depths** (t_d206004d): the foot its own
        // words quote, and the end of the opening beneath it — one refusal, two places, so
        // `cam.verify` still joins a place at either instead of charging it to a passing row.
        let foot = 2.8_f64;
        let opens = 4.5_f64;
        let mut mouth = setup();
        mouth.skipped = vec![CamSkip {
            setup: 0,
            feature: "loop 712 (34 mm²)".to_string(),
            why: "the loop is drawn on the crest of a tapered wall, not on a floor".to_string(),
            depth_mm: Some(foot),
            kind: "feature".to_string(),
            opens_to_mm: Some(opens),
            footprint: Some(CamSkipFootprint { centre: [10.0, -4.0], half: [1.625, 1.875] }),
            ..CamSkip::default()
        }];
        let text = serde_json::to_string(&mouth).expect("a mouth skip serializes");
        let back: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(back.skipped[0].depth_mm, Some(foot), "the depth it quotes survives: {text}");
        assert_eq!(back.skipped[0].opens_to_mm, Some(opens), "and the opening under it: {text}");
        // **And with it the loop's footprint** (t_c271aceb): the six Ø6.6 mouths are six refusals
        // at one depth, so the loop's own centre and half-box are what lets `cam.verify` quote the
        // right one. A save that dropped them would put the first-at-the-depth bug back.
        let fp = back.skipped[0].footprint.expect("the footprint survives: {text}");
        assert_eq!(fp.centre, [10.0, -4.0]);
        assert_eq!(fp.half, [1.625, 1.875]);
        assert!(fp.holds(11.5, -2.5, 149.0), "a place inside the loop is held");
        assert!(!fp.holds(13.0, -4.0, 0.0625), "and one past the box's rim plus slack is not");
        let bare = CamSkip { footprint: None, ..mouth.skipped[0].clone() };
        let text = serde_json::to_string(&bare).expect("a skip with no loop serializes");
        assert!(!text.contains("footprint"), "a refusal that is not about a loop writes no footprint: {text}");

        // A setup with nothing skipped writes no key: a design saved before this field existed,
        // and one whose plan named nothing, are both byte-for-byte the file they were.
        let mut none = serde_json::to_value(setup()).expect("a setup serializes");
        assert!(none.get("skipped").is_none(), "{none}");
        none["skipped"] = serde_json::json!(null);
        let read: CamSetup = serde_json::from_value(none).expect("a null list opens");
        assert!(read.skipped.is_empty(), "null is an empty list, not a skip of nothing");
    }

    /// **A flip's pins are two holes of the plate or two positions the operator drills, and both
    /// spellings survive the file.** The id form is what every design written before a fixture
    /// could be declared already holds, so it is written exactly as it was — a placement whose
    /// `pins` are `["Q3", "C9"]` is the same two strings after a save and a reopen. The point form
    /// is additive: written as the coordinates it is, read back from `{"x": …, "y": …}` and from
    /// the `[x, y]` pair an operator naturally types, and absent altogether on the clamp route so
    /// a design that pins nothing gains no key.
    #[test]
    fn a_flips_pins_are_two_holes_or_two_positions_and_both_survive_the_file() {
        let by_id = SetupPlacement {
            flip: true,
            pins: Some(SetupPins::Plate(["Q3".to_string(), "C9".to_string()])),
            ..SetupPlacement::default()
        };
        let text = serde_json::to_string(&by_id).expect("a placement serializes");
        assert!(text.contains(r#"["Q3","C9"]"#), "a plate pair keeps the spelling every design already has: {text}");
        let back: SetupPlacement = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(back, by_id);
        assert_eq!(back.plate_pins(), Some(&["Q3".to_string(), "C9".to_string()]));
        assert_eq!(back.defined_pins(), None, "a hole named by id is not a measured position");

        let points = [[106.8125, 276.0625], [313.4375, 309.875]];
        let declared = SetupPlacement {
            flip: true,
            pins: Some(SetupPins::Defined([FlipPinPoint { x: points[0][0], y: points[0][1] }, FlipPinPoint { x: points[1][0], y: points[1][1] }])),
            ..SetupPlacement::default()
        };
        let text = serde_json::to_string(&declared).expect("a placement serializes");
        assert!(text.contains(r#""pins":[{"x":106.8125,"y":276.0625},{"x":313.4375,"y":309.875}]"#), "the positions, as positions: {text}");
        let back: SetupPlacement = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(back.defined_pins(), Some(points));
        assert_eq!(back.plate_pins(), None);

        // The pair typed as numbers is the same placement: what `pins: [[x, y], [x, y]]` means.
        let typed: SetupPlacement = serde_json::from_str(r#"{"flip":true,"pins":[[106.8125,276.0625],[313.4375,309.875]]}"#)
            .expect("a pair of pairs reads as two positions");
        assert_eq!(typed.defined_pins(), Some(points));

        // The clamp route names nothing, so it writes nothing: a design pinned to clamps is
        // byte-for-byte the file it was before a fixture could be declared.
        let clamps = SetupPlacement::default();
        assert!(!serde_json::to_string(&clamps).expect("a placement serializes").contains("pins"));
    }

    /// A setup is saved with the design, so it has to survive the trip through JSON with every
    /// number intact — including the ones an operation sets for itself.
    #[test]
    fn a_setup_round_trips_through_json() {
        let before = setup();
        let text = serde_json::to_string(&before).expect("a setup serializes");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, before);
        // The numbers that decide the cut are in the text, not implied by a default.
        assert!(text.contains("\"part_offset\":[20.0,-10.0,1.0]"), "{text}");
        assert!(text.contains("\"safe_z\":30.0"), "{text}");
        assert!(text.contains("\"stock_to_leave\":0.2"), "{text}");
    }

    /// **The placement is a derivation with one home.** The panel's picker and the posted program
    /// must agree about where the part is, so this pins [`part_offset_from_alignment`] and the
    /// identity that makes a corner-aligned, fitted blank the same placement as a centred one.
    /// Every expectation is written as an expression, never as a memorised number: a fit that
    /// drifts must fail here rather than agree with a copied literal.
    #[test]
    fn an_alignment_derives_one_part_offset() {
        let m = DEFAULT_EDGE_MARGIN;
        let part = [m, m + m, m + m + m];
        let fitted = fitted_stock(part, m, m);
        // The blank is the footprint plus the margin on each of the four sides, and no thicker
        // than the part plus its allowance.
        assert_eq!(fitted, [part[0] + m + m, part[1] + m + m, part[2] + m]);
        // A blank fitted that way and aligned to its front-left corner is the centred blank: the
        // two placements are the same arithmetic, not two rules that happen to agree.
        let corner = part_offset_from_alignment(fitted, part, StockAlign::FrontLeft, m);
        assert!(corner.iter().all(|v| v.abs() < 1e-9), "{corner:?}");
        assert!(part_offset_from_alignment(fitted, part, StockAlign::Centre, m).iter().all(|v| v.abs() < 1e-9));
        // A blank with slack in it takes that slack behind and to the right of the part: the part
        // moves by half the slack toward -X and -Y, and stays the margin from the two near edges.
        let wide = [fitted[0] + m, fitted[1] + m, fitted[2]];
        let moved = part_offset_from_alignment(wide, part, StockAlign::FrontLeft, m);
        assert!((moved[0] + m / 2.0).abs() < 1e-9 && (moved[1] + m / 2.0).abs() < 1e-9, "{moved:?}");
    }

    /// **A stored `part_offset` is not re-derived, and a stored placement survives a file.** A job
    /// that carries an offset keeps exactly it when it names no alignment, and the alignment it
    /// was derived from round-trips so the panel can show the picker that made it.
    #[test]
    fn a_stored_offset_is_kept_and_an_alignment_round_trips() {
        let mut before = setup();
        before.stock.align = "front_left".to_string();
        before.stock.margin = Some(DEFAULT_EDGE_MARGIN);
        let text = serde_json::to_string(&before).expect("a setup serializes");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after.stock.part_offset, before.stock.part_offset, "the offset is the placement");
        assert_eq!(StockAlign::parse(&after.stock.align), Some(StockAlign::FrontLeft));
        assert_eq!(after.stock.margin, Some(DEFAULT_EDGE_MARGIN));
        assert!(StockAlign::parse("diagonal").is_none(), "a placement this build cannot derive is refused");
    }

    /// **The holes a row states survive the file.** An operation proposed for a countersink's neck
    /// names the bore outright — the design draws it as a cylinder face and no loop of the machined
    /// face carries it — so a reopened design that lost `holes` would hold a drill with nothing to
    /// drill, and the neck would stand in the blank exactly as it did before the row existed.
    #[test]
    fn the_holes_a_row_states_survive_the_file() {
        let mut before = setup();
        before.operations[0].op = "drill".to_string();
        before.operations[0].holes = vec![CamHolePoint { at: [2.514, -1.096], diameter: 2.2 }];
        let text = serde_json::to_string(&before).expect("a setup serializes");
        assert!(text.contains(r#""holes":[{"at":[2.514,-1.096],"diameter":2.2}]"#), "the holes, as holes: {text}");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, before);

        // A row that states none writes no key, so every design written before this existed is
        // byte-for-byte the file it was.
        before.operations[0].holes.clear();
        let text = serde_json::to_string(&before).expect("a setup serializes");
        assert!(!text.contains("\"holes\""), "an empty list writes nothing: {text}");
    }

    /// **A surface pass's cell survives the file, and a job that names none writes no key.** The
    /// cell is the tolerance the pass was bought at; a reopened design that planned it again at the
    /// build's default would be a different, coarser pass wearing the same name.
    #[test]
    fn the_cell_a_surface_pass_was_read_at_survives_the_file() {
        // **All four kinds.** Each is one name in the file, and each keeps the cell it was
        // bought at; a design reopened with any of them plans the same surface it planned before.
        // `rough3d` travels here too: it is the pass that reads the same map in terraces, and a
        // reopened job has to open with the cell its rough was planned at, not the build's default.
        for kind in ["waterline", "parallel", "pencil", "rough3d"] {
            let mut before = setup();
            before.operations[0].op = kind.to_string();
            before.operations[0].cell = Some(0.075);
            if kind == "pencil" {
                before.operations[0].ignore_below = Some(0.05);
            }
            let text = serde_json::to_string(&before).expect("a setup serializes");
            assert!(text.contains("\"cell\":0.075"), "{kind}: {text}");
            assert!(text.contains(&format!("\"op\":\"{kind}\"")), "{kind} did not reach the file: {text}");
            let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
            assert_eq!(after, before);
            assert_eq!(after.operations[0].op, kind);
            assert_eq!(after.operations[0].cell, Some(0.075));
        }

        // The pencil's threshold travels in the same field an operator's form posts it to.
        let mut thresh = setup();
        thresh.operations[0].op = "pencil".to_string();
        thresh.operations[0].cell = Some(0.04);
        thresh.operations[0].ignore_below = Some(0.05);
        let text = serde_json::to_string(&thresh).expect("a setup serializes");
        assert!(text.contains("\"ignore_below\":0.05"), "{text}");
        assert!(text.contains("\"cell\":0.04"), "{text}");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, thresh);
        assert_eq!(after.operations[0].ignore_below, Some(0.05));


        // A pocket, or a surface pass that never chose a cell, writes neither key: every design
        // saved before the control existed is byte-for-byte the file it was.
        let plain = serde_json::to_value(setup()).expect("a setup serializes");
        let op = &plain["operations"][0];
        assert!(op.get("cell").is_none(), "{plain}");
        let read: CamSetup = serde_json::from_value(plain).expect("an older setup opens");
        assert_eq!(read.operations[0].cell, None, "absent is the check's own default cell");
    }

    /// The blank's place on the bed is a placement like the part's place in the blank: saved
    /// with the design, read back as the same two numbers, and absent (the centred blank) on a
    /// setup that never named one.
    #[test]
    fn where_the_blank_sits_on_the_bed_survives_the_file_too() {
        let mut before = setup();
        before.stock.blank_xy = Some([96.0, 120.0]);
        let text = serde_json::to_string(&before).expect("a setup serializes");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, before);
        assert_eq!(after.stock.blank_xy, Some([96.0, 120.0]));
        assert!(text.contains("\"blank_xy\":[96.0,120.0]"), "{text}");

        // A setup that names no placement writes no field at all, so a design written before a
        // blank could be moved is byte-for-byte what it was.
        let mut centred = serde_json::to_value(setup()).expect("a setup serializes");
        assert!(centred["stock"].get("blank_xy").is_none(), "{centred}");
        centred["stock"]["blank_xy"] = serde_json::json!(null);
        let read: CamSetup = serde_json::from_value(centred).expect("a null placement opens");
        assert_eq!(read.stock.blank_xy, None, "null is the centred blank, not a placement at 0, 0");
    }

    /// **A bar's section, and where it hangs.** `rect` is saved as the two sides it is — `size`
    /// keeps `[length, width, height]`, so a 50 × 20 bar reads back as a bar and not as one number
    /// standing for both — and an off-centre blank saves the centre it was clamped at. A blank hung
    /// on the axis writes no centre, and a flat job writes neither a shape nor a rotary block: every
    /// design saved before either could be stated is byte-for-byte the file it was.
    #[test]
    fn a_rectangular_bar_and_an_off_centre_blank_survive_the_file() {
        let mut before = setup();
        before.stock.shape = "rect".to_string();
        before.stock.size = [60.0, 50.0, 20.0];
        before.rotary = Some(CamRotary {
            axis: "A".to_string(),
            centre_x: 46.0,
            centre: [0.0, 5.0],
            safe_y: -100.0,
            max_length: 240.0,
            max_diameter: 92.0,
            tailstock: false,
        });
        let text = serde_json::to_string(&before).expect("a setup serializes");
        assert!(text.contains("\"shape\":\"rect\""), "{text}");
        assert!(text.contains("\"size\":[60.0,50.0,20.0]"), "the bar's own two sides: {text}");
        assert!(text.contains("\"centre\":[0.0,5.0]"), "the measured centre: {text}");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, before);

        // An on-axis blank writes no `centre`: a design from before one could be off-centre, and
        // one clamped on the axis, describe the same blank.
        let mut centred = before.clone();
        centred.rotary.as_mut().expect("a rotary").centre = [0.0, 0.0];
        let centred = serde_json::to_value(&centred).expect("a setup serializes");
        assert!(centred["rotary"].get("centre").is_none(), "an on-axis blank writes no centre: {centred}");

        // A flat job: no shape on the stock, no rotary block, and reading it back gives the box
        // and the flat blank it always meant.
        let flat = serde_json::to_value(setup()).expect("a setup serializes");
        assert!(flat["stock"].get("shape").is_none(), "{flat}");
        assert!(flat.get("rotary").is_none(), "{flat}");
        let read: CamSetup = serde_json::from_value(flat).expect("a design without a shape opens");
        assert_eq!(read.stock.shape, "box");
        assert!(read.rotary.is_none());
    }

    /// A rack is saved with the design too: each tool's pocket, library id, preset and its own
    /// cutting numbers survive the trip, and the single-tool field is the rack's first tool.
    #[test]
    fn a_rack_round_trips_and_keeps_its_pockets() {
        let mut before = setup();
        before.tools = vec![
            CamTool {
                number: 1,
                diameter: 6.0,
                shank: 6.0,
                flutes: 2,
                flute_length: Some(25.0),
                overall_length: Some(50.0),
                stickout_mm: None,
                substrate: None,
                core_ratio: None,
                holder_compliance_um_per_n: None,
                tip_angle: None,
                corner_radius: None,
                tip_diameter: None,
                feed_per_rev: None,
                rpm: 12000.0,
                name: "Spiral O - 6*25mm DLC".to_string(),
                kind: "flat".to_string(),
                library: "o-flute-bits/spiral-o-metal-6-25mm-dlc".to_string(),
                material: "Aluminum".to_string(),
                cut: Some(CamCut { feed: 500.0, plunge: 200.0, stepdown: 0.2, stepover: 1.5 }),
                step_pins: None,
                auto_rates: false,
                hand_loaded: false,
            },
            CamTool {
                number: 2,
                diameter: 3.0,
                shank: 3.175,
                flutes: 2,
                rpm: 10000.0,
                name: "3mm drill".to_string(),
                kind: "drill".to_string(),
                cut: Some(CamCut { feed: 100.0, plunge: 100.0, stepdown: 1.0, stepover: 0.0 }),
                ..CamTool::default()
            },
        ];
        before.tool = before.tools[0].clone();
        before.operations[0].tool = Some(2);
        before.operations[0].peck = Some(1.0);

        let text = serde_json::to_string(&before).expect("a setup with a rack serializes");
        let after: CamSetup = serde_json::from_str(&text).expect("and reads back");
        assert_eq!(after, before);
        assert_eq!(after.tools.len(), 2);
        assert_eq!(after.tools[1].number, 2);
        assert_eq!(after.tools[0].library, "o-flute-bits/spiral-o-metal-6-25mm-dlc");
        // The geometry a simulation draws with survives: the flute length, the overall length
        // and the tip of the cutter are as much a part of the setup as its diameter.
        assert_eq!(after.tools[0].flute_length, Some(25.0));
        assert_eq!(after.tools[0].overall_length, Some(50.0));
        assert_eq!(after.tools[0].tip_angle, None);
        assert_eq!(after.operations[0].tool, Some(2));
        assert!(text.contains("\"tools\":["), "the rack is in the file, not only in memory: {text}");
        // And a design written before a rack existed still opens with no tools at all.
        let mut old = serde_json::to_value(setup()).expect("a setup serializes");
        old.as_object_mut().expect("an object").remove("tools");
        let read: CamSetup = serde_json::from_value(old).expect("an older setup opens");
        assert!(read.tools.is_empty(), "no rack means the single-tool job the setup describes");
    }

    /// One id names one operation: a setup that holds the same id twice is found by name, and a
    /// setup whose ids differ is not.
    #[test]
    fn two_operations_under_one_id_are_found_by_name() {
        let mut before = setup();
        assert_eq!(before.duplicate_operation_id(), None);
        before.operations.push(CamOperation { id: "pocket-1".to_string(), op: "contour".to_string(), depth: Some(3.0), ..CamOperation::default() });
        assert_eq!(before.duplicate_operation_id(), Some("pocket-1"));
        before.operations[1].id = "contour-2".to_string();
        assert_eq!(before.duplicate_operation_id(), None);
    }

    /// A design written before a field existed loads with that field at its default instead of
    /// refusing to open: the setup is the newest thing in the file, and old files have none of
    /// its newer numbers.
    #[test]
    fn a_setup_written_before_a_field_existed_loads_with_the_default() {
        let full = serde_json::to_value(setup()).expect("a setup serializes");
        let mut old = full.clone();
        let o = old.as_object_mut().expect("an object");
        o.remove("safe_z");
        o.remove("retract_z");
        let stock = o["stock"].as_object_mut().expect("stock");
        stock.remove("part_offset");
        stock.remove("allowance");
        let tool = o["tool"].as_object_mut().expect("tool");
        tool.remove("shank");
        let cut = o["cut"].as_object_mut().expect("cut");
        cut.remove("stepover");
        let ops = o["operations"].as_array_mut().expect("operations");
        let first = ops[0].as_object_mut().expect("an operation");
        first.remove("cut");
        first.remove("tabs");

        let read: CamSetup = serde_json::from_value(old).expect("an older setup opens");
        // The part is centred on the blank's floor, which is what every job did before an
        // offset existed — and what the panel shows as `0 · 0 · 0`.
        assert_eq!(read.stock.part_offset, [0.0, 0.0, 0.0]);
        assert_eq!(read.safe_z, 0.0);
        assert_eq!(read.retract_z, 0.0);
        assert!(read.operations[0].cut.is_empty(), "an operation that set nothing runs at the job's numbers");
        // What was in the file is still what it was.
        assert_eq!(read.stock.size, [120.0, 80.0, 12.0]);
        assert_eq!(read.tool.rpm, 9000.0);
        assert_eq!(read.operations[0].depth, Some(6.35));
    }

    /// A setup with a field this build does not know is refused rather than silently read with
    /// that field dropped: a newer file's numbers are not something to guess about.
    #[test]
    fn a_setup_with_a_field_this_build_does_not_know_is_refused() {
        let mut v = serde_json::to_value(setup()).expect("a setup serializes");
        v["safe_z_from_a_newer_build"] = serde_json::json!(12.0);
        assert!(serde_json::from_value::<CamSetup>(v).is_err());
    }

    /// Nothing to plan is nothing to save: a setup with no body or no cutter is empty, so a job
    /// that was never set up does not put an empty section in every document.
    #[test]
    fn a_setup_with_no_body_or_cutter_is_empty() {
        assert!(CamSetup::default().is_empty());
        let mut s = setup();
        assert!(!s.is_empty());
        s.tool.diameter = 0.0;
        assert!(s.is_empty());
        s = setup();
        s.body.clear();
        assert!(s.is_empty());
    }
}
