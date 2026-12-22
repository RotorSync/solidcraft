//! The setup sheet: the page an operator stands at the machine with.
//!
//! A CAM job is a plan; a setup sheet is what makes it runnable in a room with a machine in it.
//! It names the job, the machine and the blank, says where the work origin is, lists every tool
//! with the pocket it sits in, the collet it needs and the numbers it runs at, and lists the
//! operations in the order the program runs them. Nothing on it is computed here: every number
//! comes from the job the engine already planned, so a sheet cannot disagree with the program
//! beside it.
//!
//! Two renderings of one content model ([`CamSetupSheetView`]):
//!
//! * **text** — a fixed-width page for a terminal, a `README` or an agent to read;
//! * **html** — an A4 page with print CSS, for the shop wall.
//!
//! They are generated from the same struct, so the page and the text cannot drift.

use serde_json::Value;

use crate::cmd::cam::{ensure_cam, setup_choice, CamJob};
use crate::cmd::cam_keepout::{self, KeepOut};
use crate::cmd::CommandSpec;
use crate::machine::BlankPlacement;
use crate::params::bad;
use crate::cmd::cam_field::DEFAULT_CELL_MM;
use crate::cmd::cam_verify::DEFAULT_LIMIT;
use crate::schema::cam::{CamAirCutView, CamJobView, CamPostCheckView, CamProbeSheetView, CamSetupSheetParams, CamSetupSheetResult, CamSetupSheetView, CamSheetAnchorView, CamSheetCheckView, CamSheetDrawing, CamSheetKeepOutView, CamSheetOpView, CamSheetReleaseView, CamSheetResidualRowView, CamSheetResidualView, CamSheetResumeView, CamSheetSideView, CamSheetToolProgramView, CamSheetToolView};
use crate::schema::{output_schema_for, TypedContract};
use crate::{EngineError, Result, Session};

const SHEET_CONTRACT: TypedContract<CamSetupSheetParams> = TypedContract::new();

/// The commands of the printable setup.
pub const COMMANDS: &[CommandSpec] = &[CommandSpec::new("cam.setup.sheet", "Setup Sheet", crate::checked!("cam.setup.sheet", setup_sheet))
    .at("MANUFACTURE", "SETUP")
    .icon("bom")
    .noundo()
    .contract(&SHEET_CONTRACT)
    .output(output_schema_for::<CamSetupSheetResult>)
    .params(
        "path?: where to write it (a `.html` path writes the printable page, any other extension plain text); format?: \
         html | text (default: the path's extension, else text); verify?: also print what `cam.verify` finds — the \
         failures, which stop a post, and the warnings, which do not, each with its operation, move and what to do — \
         off by default, so a sheet printed without asking reads as it always did; what the program is not?: always \
         printed, never behind a flag: when the job's plan named features it could not cut (the `skipped` list \
         `cam.job` reports, including a level it cleared only partly), each one is named in its own block on its \
         side's page with the planner's reason — a sheet is what goes to the machine, and a page that stayed quiet \
         about standing material would read as a program that cuts the whole part; a job whose list is empty prints \
         exactly as it did before that block existed; setup?: `a` or `b` (also `0`/`1`), \
         the same selector `cam.gcode.export` and `cam.verify` take — name a side to print that side's page alone, \
         leave it out for one sheet covering both pages → the setup sheet for the job as it \
         stands: job and machine, blank size and the part's place in it, the work origin, the tool table (slot, type, \
         diameter, collet, rpm, feed, stepdown, stepover) and the operations in run order, with the reply carrying both \
         the tables and the text; fails when there is no job, naming `cam.job.create`",
    )];

fn parse<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value) -> Result<T> {
    serde_json::from_value(p.clone()).map_err(|e| EngineError::BadParams { cmd: cmd.to_string(), msg: e.to_string() })
}

fn to_value<T: serde::Serialize>(v: T) -> Result<Value> {
    serde_json::to_value(v).map_err(|e| EngineError::Other(format!("could not describe the setup sheet: {e}")))
}

fn setup_sheet(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.setup.sheet";
    let q: CamSetupSheetParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other("there is no CAM job to print a setup sheet for: run `cam.job.create` first".to_string()));
    };
    // **Which page.** `None` is the whole job, which for a two-sided job is one sheet with both
    // pages; naming a side prints that side's page alone. The selector is every CAM command's —
    // resolved by `setup_choice`, so an operator who names a side in one command means the same
    // page in the next.
    let setup = setup_choice(q.setup.as_deref(), job.setup.setup_count(), CMD)?;
    if setup.is_some() && job.is_rotary() {
        return Err(bad(
            CMD,
            "this is a rotary job: its setups are the indices the one program turns to, and the sheet prints them on \
             one page — leave `setup` out",
        ));
    }
    // The cutters the pending plan proposes loading, in slot order: the list the operator takes
    // to the rack. Empty with no plan on the table, and empty again once the plan is accepted —
    // then those tools are in the job's own tool table on the page.
    let loading: Vec<crate::schema::cam::CamSheetLoadingView> = s
        .cam_plan
        .as_ref()
        .map(|p| p.loading.iter().map(crate::cmd::cam_plan::Loading::sheet_view).collect())
        .unwrap_or_default();
    let sheet = {
        // The sheet's resume table names lines in the file `cam.post` writes, so its render carries
        // the same identity block that file carries: an extra header line is a line number that
        // must be counted, not one the page may leave out because it was not posting.
        let role = s.cam_air.as_ref().map_or(cam_post::Role::Cut, |a| cam_post::Role::DryRun { lift_mm: a.lift_mm });
        let identity = crate::cmd::cam::post::provenance_of(s, job, role);
        sheet_of(job, s.cam_air.clone(), s.cam_post_override.clone(), loading, Some(&identity), setup)
    };
    // Asked for, the sheet carries the program's own check: the failures an operator must fix
    // before the file goes to the machine, and the warnings they may decide about. Not asked for,
    // the page is exactly what it always was — except for a program that was posted over a
    // failure, whose override is a fact about the file and is on the page either way.
    let mut sheet = sheet;
    // A posted page uses its own file's markers even after the other side
    // has been exported. Until a file exists, use the preview above.
    let page = setup.unwrap_or(0);
    if let Some(Some(points)) = s.cam_post_resume.get(usize::from(page)) {
        (sheet.resume, sheet.resume_note) = resume_rows(points, page);
    }
    if let (Some(side), Some(points)) = (&mut sheet.second, &s.cam_post_resume[1]) {
        side.resume = resume_rows(points, 1).0;
    }
    // **What each program's cutting spends in air.** Measured here, where the session can build
    // the block each setup starts from, and put on the page rather than left to a caller: the
    // operator who prints this sheet is the one who pays for the waste.
    if !job.operations.is_empty() {
        for setup in 0..job.setup.setup_count() {
            let site = u8::try_from(setup).unwrap_or(u8::MAX);
            let base = if site == 0 {
                Ok(crate::cmd::cam::StockModel::blank_of(job, job.setup.index_of(0)))
            } else {
                crate::cmd::cam::start_stock(s, job, site, CMD)
            };
            if let Ok(base) = base {
                sheet.waste.push(crate::cmd::cam_plan::waste_view(job, site, &[], &base));
            }
        }
    }
    if q.verify.unwrap_or(false) {
        // **The check is of the file the page describes.** When the last program posted from this
        // job was an air cut, the page carries that file; asking it for a check of the *cutting*
        // program would put a verdict beside a banner that says nothing is cut, and a reader would
        // have no way to tell which program the verdict is about. So the lift on the page is the
        // lift the check is made at, and `check.lift_mm` says it in the reply.
        let lift = sheet.air_cut.as_ref().map_or(0.0, |a| a.lift_mm);
        let check = crate::cmd::cam::run_verify(s, DEFAULT_CELL_MM, None, DEFAULT_LIMIT, setup, lift)?;
        let (failures, warnings): (Vec<_>, Vec<_>) =
            check.findings.iter().partition(|f| f.severity == "failure");
        sheet.check = Some(CamSheetCheckView {
            verdict: check.verdict.clone(),
            lift_mm: lift,
            failures: failures.iter().map(|f| f.line()).collect(),
            warnings: warnings.iter().map(|f| f.line()).collect(),
        });
    }
    let path = q.path.as_deref().map(str::trim).filter(|s| !s.is_empty()).map(str::to_string);
    let format = match q.format.as_deref().map(|f| f.trim().to_ascii_lowercase()) {
        Some(f) if f == "html" || f == "text" => f,
        Some(other) => return Err(bad(CMD, format!("`{other}` is not a sheet format: html or text"))),
        None => match path.as_deref() {
            Some(p) if p.to_ascii_lowercase().ends_with(".html") || p.to_ascii_lowercase().ends_with(".htm") => "html".to_string(),
            _ => "text".to_string(),
        },
    };
    let text = text_of(&sheet);
    let body = if format == "html" { html_of(&sheet) } else { text.join("\n") + "\n" };
    let bytes = if let Some(path) = &path {
        solidcraft_io::vfs::write(path, body.as_bytes())
            .map_err(|e| EngineError::Other(format!("the setup sheet could not be written to `{path}`: {e}")))?;
        body.len() as u64
    } else {
        0
    };
    to_value(CamSetupSheetResult { name: sheet.job.clone(), format, path, bytes, sheet, text })
}

/// The sheet's content, read off the job it describes.
///
/// `air` is what the last program posted from this job was, when it was an air cut: the sheet
/// then carries that program's own `(AIR CUT …)` line at its top. Nothing else about the page
/// changes — the job is the job, and only the statement about the file is new.
///
/// `only` is the side `cam.setup.sheet` was asked for: `None` prints what the sheet has always
/// printed (side A's page, and side B's after it on a two-sided job), `Some(0)` side A's page
/// alone, and `Some(1)` **side B's page alone** — B's operations, its anchors, its resume lines
/// and its setup label, with page A's left out entirely, because a page carried to the fixture it
/// belongs to must not carry numbers belonging to the other one.
///
/// **What the program is not travels with the page.** The job's `skipped` list becomes
/// [`CamSetupSheetView::skipped`], and each rendering prints it as a block of its own on the page
/// whose program it is about — always, not behind a flag: a printed sheet is what goes to the
/// machine, and a page that listed only operations would read as a program that cuts the whole
/// part. A job whose list is empty prints exactly as it did before the block existed.
pub fn sheet_of(
    job: &CamJob,
    air: Option<CamAirCutView>,
    post_override: Option<CamPostCheckView>,
    loading: Vec<crate::schema::cam::CamSheetLoadingView>,
    provenance: Option<&cam_post::Provenance>,
    only: Option<u8>,
) -> CamSetupSheetView {
    let view = CamJobView::of(job);
    let name = if job.name.trim().is_empty() { format!("{} · face {}", job.body, job.face) } else { job.name.clone() };
    let operations: Vec<CamSheetOpView> = view
        .operations
        .iter()
        .filter(|o| job.is_rotary() || o.setup != "b")
        .enumerate()
        .map(|(i, o)| sheet_op(i as u64 + 1, o))
        .collect();
    // Which operations run which tool, over the whole job (both setups): the tool table is the
    // rack, and a cutter a side-B program drives at another speed must not print a preset the
    // second program will override either. Keyed by slot, which is what `cam.toolpath.add` names.
    let mut by_slot: std::collections::BTreeMap<i64, Vec<&crate::schema::cam::CamOpView>> = std::collections::BTreeMap::new();
    for o in &view.operations {
        by_slot.entry(o.slot).or_default().push(o);
    }
    let tools = view
        .tools
        .iter()
        .map(|t| CamSheetToolView {
            flex: t.flex.clone(),
            slot: t.slot,
            name: t.name.clone(),
            kind: t.type_name.clone(),
            diameter: t.diameter,
            flutes: t.flutes,
            shank: t.shank,
            collet: t.collet,
            collet_dia: t.collet_dia,
            rpm: t.rpm,
            feed: t.feed,
            plunge: t.plunge,
            stepdown: t.stepdown,
            stepover: t.stepover,
            library: t.library.clone(),
            material: t.material.clone(),
            // What the program commands, where it is not the row above: the sheet must not print
            // a number for a tool that the program overrides at its first `M3 S`. The material the
            // judgement is made in is the row's own preset when it names one, else the blank's.
            program: tool_program(
                t,
                t.material.as_deref().unwrap_or(view.stock.material.as_str()),
                by_slot.get(&t.slot).map(Vec::as_slice).unwrap_or(&[]),
            ),
            notes: t.notes.clone(),
            hand_loaded: t.hand_loaded,
            manual_change: t.manual_change,
        })
        .collect();
    // The anchor offsets and the resume points are facts about the **file**: the first is the
    // number the controller's zero entry takes, the second is the line an operator `goto`s to get
    // back into the cut. Both are computed from the same program `cam.post` writes — the resume
    // table by rendering it and reading the markers back — so the page and the card cannot
    // disagree about either.
    let anchors = anchor_views(job, 0);
    let notes = post_override.as_ref().map(crate::cmd::cam::header_notes).unwrap_or_default();
    let (resume, resume_note) = resume_views(job, 0, air.as_ref().map(|a| a.lift_mm), &notes, provenance);
    // Side B is its own page and its own program: the operations that name it, in their order, and
    // the sentences that are the registration for the flip.
    let second = (!job.is_rotary() && job.setup.setup_count() > 1).then(|| {
        let setups = crate::cmd::cam_flip::setup_views(job);
        let side = setups.get(1);
        let ops: Vec<CamSheetOpView> = view
            .operations
            .iter()
            .filter(|o| o.setup == "b")
            .enumerate()
            .map(|(i, o)| sheet_op(i as u64 + 1, o))
            .collect();
        // **The fold, derived from the line it really turns about** — the pins' when the job names
        // them, the blank's mid-line only when it does not. This is the same `Fold` the plan's
        // advice and `cam.job`'s setups print, so the page and the card cannot describe the flip
        // two ways, and it is not `flip_axis`: a pinned blank turns about its pins whatever the
        // placement's default axis says.
        let fold = crate::cmd::cam_flip::fold_words_of(job, 1);
        let centre = side.map_or(view.stock.blank_xy, |s| s.blank_xy);
        // The corner the program's X0 Y0 sits on, in plate coordinates — the job's own answer,
        // the same one the anchors and the program's first rapid are computed from, so the page
        // cannot name one corner and ask for a zero entry at another.
        let zero_corner = job.zero_on_plate(1);
        // Which corner of the blank that point is, and which corner it was before the flip: read
        // off the fold's own reflection rather than asserted in prose (`front-left` is not always
        // the corner the fold brings round, and a page that guessed it sends the zero 76 mm out).
        let a_corners = setups.first().map_or([[0.0; 2]; 4], |s| s.corners);
        let b_corners = side.map_or([[0.0; 2]; 4], |s| s.corners);
        // **One sentence for this side's zero**: the physical corner, the sign convention every
        // coordinate follows, the span of numbers, and where the corner was before the fold. It is
        // `CamJob::setup_zero_sentence` — the same resolution the posted file is written through —
        // so the page cannot name a corner the program did not use, and the paragraph an operator
        // used to type onto this page by hand ("subtract 174.625 from Y") is generated instead.
        let probe = probe_sheet(job, 1);
        let action = if probe.is_some() {
            "Check registration before probing. Locate X0 Y0"
        } else {
            "BY HAND — nothing here writes or checks this origin on the machine: touch X0 Y0"
        };
        let zero_corner_words = format!(
            "{action} {} — {}. Every X and Y in this program is measured from that corner",
            crate::cmd::cam_flip::zero_corner_phrase(fold.as_ref(), &a_corners, &b_corners, zero_corner),
            job.setup_zero_sentence(1)
        );
        let deepest = ops.iter().map(|o| o.depth).fold(0.0_f64, f64::max);
        let seconds: f64 = view
            .operations
            .iter()
            .filter(|o| o.setup == "b")
            .map(|o| o.seconds)
            .sum();
        let over = fold
            .as_ref()
            .map_or_else(|| "over, in the flip this page prints above".to_string(), |f| f.over_words());
        CamSheetSideView {
            probe,
            setup: "b".to_string(),
            blank_xy: centre,
            corners: side.map_or([[0.0; 2]; 4], |s| s.corners),
            zero_corner,
            pins: side.map_or_else(Vec::new, |s| s.pins.clone()),
            // **What B is cut out of**, in the same words the proposal uses. Setup B is not a
            // second blank: it is the block setup A finished with, turned over, and every depth on
            // this page is measured from the face the flip leaves on top.
            stock: crate::cmd::cam_stock::carried_words_over(
                1,
                [view.stock.size[0], view.stock.size[1], view.stock.size[2]],
                view.stock.size[2],
                &over,
            ),
            flip: fold
                .as_ref()
                .map_or_else(|| "the blank is turned over".to_string(), |f| f.sheet_words()),
            zero: format!("{} {}", zero_corner_words, super::cam_access::instructions(job)),
            z_note: format!(
                "BY HAND, on the machine: touch Z0 on the new top face — the face that was on the plate. It stands at the \
                 same machine Z as the first side's top face (the same blank on the same plate), so the numbers should \
                 agree; touch it anyway. Every Z in this program is measured from it, the deepest {:.3} mm below",
                deepest
            ),
            operations: ops,
            deepest_z: deepest,
            clock: Some(cam_core::estimate::format_clock(seconds)),
            warnings: side.map_or_else(Vec::new, |s| s.warnings.clone()),
            instructions: side.map_or_else(Vec::new, |s| s.instructions.clone()),
            anchors: anchor_views(job, 1),
            resume: resume_views(job, 1, air.as_ref().map(|a| a.lift_mm), &notes, provenance).0,
        }
    });
    let mut sheet = CamSetupSheetView {
        job: name,
        machine: job.machine.id.clone(),
        machine_name: job.machine.name.clone(),
        firmware: job.machine.firmware.as_str().to_string(),
        material: view.stock.material.clone(),
        stock: view.stock.size,
        part_offset: view.stock.part_offset,
        part_size: view.stock.part_size,
        bed: job.machine.plate(),
        blank_xy: view.stock.blank_xy,
        past_edges: view.stock.past_edges,
        allowance: job.allowance,
        // **The zero the program really uses**, from the one resolution the post shifts every
        // coordinate with — and in one sentence: the corner, the sign convention of each axis, the
        // span of numbers, and which face Z0 is on. A page that describes a zero other than the
        // file's is the failure this command exists to make impossible.
        origin: job.setup_zero_sentence(0),
        origin_kind: job.origin.kind.clone(),
        origin_zero: origin_frame_zero(job.setup_zero(0).zero, job.stock.size),
        probe: probe_sheet(job, 0),
        // The no-go volumes, in the blank's own frame: what the operator measures the real clamp
        // against before the program runs. The fixtures are printed the same way and in the same
        // frame, because at the machine they are the same job: one hand holds the rule.
        keepouts: job.keepouts.iter().map(|k| sheet_volume(k, view.stock.size)).collect(),
        fixtures: job.fixtures.iter().map(|k| sheet_volume(k, view.stock.size)).collect(),
        // The cutters the pending plan proposes loading: the operator's shopping list. Empty when
        // there is no plan, or when every operation fits what is already mounted.
        loading,
        // What the operator does before the program runs, on the first page. A rotary job has no
        // second side to carry these, and switching the 4th axis on is a step a sheet owes the
        // operator precisely because the program refuses to do it. A flat job's page is left
        // exactly as it was: its steps are still only the ones its own sections print.
        steps: if job.is_rotary() {
            crate::cmd::cam_flip::setup_views(job)
                .first()
                .map(|s| s.instructions.clone())
                .unwrap_or_default()
        } else {
            Vec::new()
        },
        drawing: CamSheetDrawing {
            size: [view.stock.size[0], view.stock.size[1]],
            loops: view.loops.iter().map(|l| l.points.iter().map(|p| [p[0] + view.stock.size[0] / 2.0, p[1] + view.stock.size[1] / 2.0]).collect()).collect(),
            zero: [job.origin.zero[0] + view.stock.size[0] / 2.0, job.origin.zero[1] + view.stock.size[1] / 2.0],
            label: job.origin.label.clone(),
            on_the_part: job.origin.kind != "stock_corner",
        },
        safe_z: view.clearance.safe_z,
        retract_z: view.clearance.retract_z,
        park_z: view.clearance.park_z,
        tools,
        operations,
        anchors,
        resume,
        resume_note,
        min_z: view.totals.min_z,
        clock: Some(view.totals.clock.clone()),
        // The sheet prints what the clock is a model of, as the Toolpaths panel does: the same
        // sentence `cam.totals` answers with (the estimate's own `estimate_basis`).
        estimate_basis: Some(view.totals.estimate_basis.clone()),
        warnings: view.warnings.clone(),
        // **What the program is not.** The job's own list, unfiltered here: the renderers print it
        // per page (side A's entries on A's page, side B's inside B's), and `only` below trims it to
        // the page this sheet was asked for. It is not behind a flag — see `CamSetupSheetView::skipped`.
        skipped: view.skipped.clone(),
        // **And what those rows were measured to leave.** Beside the promise the page prints, the
        // count and ids of the rows that break it — copied from the job, where `cam.plan.accept`
        // saved the audit's readings. Empty for a job no plan has measured.
        residual: residual_view(job, 0),
        // **Every tab the program leaves standing**, one row each, with what removes it. Built
        // from the job's own operations — `CamOperation::tabs` is carried from `cam.plan` through
        // acceptance — so the page lists the bridges the program really posts.
        tabs: tab_rows(job),
        // **Which program lets the part go**, and which one carries the tabs until then: computed
        // from the same operations the tab block reads, so the two cannot disagree.
        release: release_view(job),
        // What `cam.setup.sheet` passed in: the air cut the last program posted from this job
        // was, in the program's own words, or nothing for a program that cuts.
        air_cut: air,
        // The program on the card was posted over a failed check: the sheet says so, with the
        // findings, until the next post clears it.
        post_override,
        // Asked for by `cam.setup.sheet`, which runs the check and fills this in: the sheet
        // describes the job, and the check describes the program.
        check: None,
        setup: job.setup_label(0),
        setup_count: job.setup.setup_count() as u64,
        waste: Vec::new(),
        second,
    };
    // **The page the operator asked for.** Omitting `setup` is the sheet as it has always been:
    // side A's page, then side B's on a two-sided job. `a` drops B's page; `b` drops A's and puts
    // B's facts where the page's own are read from, so the reply's `operations`, `anchors`,
    // `resume` and `setup` describe the page that is printed rather than the page that is not.
    match only {
        Some(0) => {
            sheet.second = None;
            // Only the page that is printed keeps its entries: a B entry on a sheet asked for side A
            // would be a statement about a program nobody is holding.
            sheet.skipped.retain(|s| s.setup != 1);
        }
        Some(1) => {
            sheet.skipped.retain(|s| s.setup == 1);
            if let Some(side) = sheet.second.clone() {
                sheet.setup = job.setup_label(1);
                sheet.probe = side.probe;
                sheet.operations = side.operations;
                sheet.anchors = side.anchors;
                sheet.resume = side.resume;
                sheet.resume_note = String::new();
                sheet.min_z = side.deepest_z;
                sheet.clock = side.clock;
                // The registration for side B is the sentence the B page carries. Page A's
                // `Origin`/`Zero` lines are not printed on a B page (they are the other fixture's
                // zero), so the description travels here without a blank-frame number beside it.
                sheet.origin = side.zero.clone();
                // **This side's zero, not page A's.** The `On the bed` line derives the plate point
                // of X0 Y0 from these numbers; leaving side B's page reading side A's zero is one
                // more way for one page to name a point the other file does not use. `side.zero_corner`
                // is that point on the plate, so the blank-frame numbers follow from it and the
                // sheet's own blank.
                sheet.origin_zero = [
                    side.zero_corner[0] - side.blank_xy[0] + sheet.stock[0] / 2.0,
                    side.zero_corner[1] - side.blank_xy[1] + sheet.stock[1] / 2.0,
                    0.0,
                ];
                // The B page's own readings: what B's rows were measured to leave, not A's.
                sheet.residual = residual_view(job, 1);
            }
        }
        None | Some(_) => {}
    }
    sheet
}

/// **What one program's rows were measured to leave**, gathered from the job's own saved readings.
///
/// `cam.plan.accept` writes one [`solidcraft_doc::cam::CamResidual`] per measured row into the setup;
/// this gathers the ones belonging to `setup` into the page's shape, worst first. `None` when the
/// setup holds no readings at all — a job no plan has measured — so the page says nothing rather
/// than printing a promise with a zero it did not earn. A setup whose rows all kept their claim
/// still gets a view: "0 of 12 rows break it" is a true sentence and the one the promise deserves.
fn residual_view(job: &CamJob, setup: u8) -> Option<CamSheetResidualView> {
    let rows: Vec<&solidcraft_doc::cam::CamResidual> = job.residuals_of(setup).collect();
    if rows.is_empty() {
        return None;
    }
    let tolerance = rows.first().map_or(crate::cmd::cam_coverage::RESIDUAL_TOL_MM, |r| r.tolerance_mm);
    let worst = rows.iter().map(|r| r.worst_mm).fold(0.0_f64, f64::max);
    let mut leaking: Vec<CamSheetResidualRowView> = rows
        .iter()
        .filter(|r| !r.keeps_claim)
        .map(|r| CamSheetResidualRowView { id: r.id.clone(), worst_mm: r.worst_mm, limitation_mm: r.limitation_mm })
        .collect();
    leaking.sort_by(|a, b| b.worst_mm.total_cmp(&a.worst_mm).then_with(|| a.id.cmp(&b.id)));
    // **The finer read, printed beside the judged one.** A row that only keeps its claim because the
    // claim's cell is 0.5 mm across is a fact about the ruler; the count of such rows, and the ground
    // their whiskers cover, are on the page so the row's own confirmation cannot read as a clean cut.
    let map_cell = rows.iter().map(|r| r.map_cell_mm).fold(0.0_f64, f64::max);
    let fine_cell = rows.iter().map(|r| r.fine_cell_mm).filter(|c| *c > 0.0 && *c < map_cell * 0.99).fold(f64::INFINITY, f64::min);
    let fine_cell = if fine_cell.is_finite() { fine_cell } else { 0.0 };
    let rows_failing_the_finer_read =
        u64::try_from(rows.iter().filter(|r| !r.fine_keeps_claim && r.keeps_claim).count()).unwrap_or(u64::MAX);
    let subcell_places = rows.iter().map(|r| r.subcell_places).sum();
    let subcell_mm2 = rows.iter().map(|r| r.subcell_mm2).sum();
    let subcell_past_edge = rows.iter().map(|r| r.subcell_past_edge_mm).fold(0.0_f64, f64::max);
    Some(CamSheetResidualView {
        tolerance_mm: tolerance,
        rows_measured: u64::try_from(rows.len()).unwrap_or(u64::MAX),
        rows_leaking: u64::try_from(leaking.len()).unwrap_or(u64::MAX),
        worst_mm: worst,
        leaking,
        map_cell_mm: map_cell,
        fine_cell_mm: fine_cell,
        rows_failing_the_finer_read,
        subcell_places,
        subcell_mm2,
        subcell_past_edge_mm: subcell_past_edge,
    })
}

/// **The SUB-CELL line**: what the finer read saw and the map's own cell cannot call.
///
/// Thin ground is not deleted from the report when it stops being a failed claim — it is relabelled
/// with its own number, on its own line, so an operator can see that his part carries witness marks
/// up to a stated thickness and knows they are thinner than the map the plan was drawn on. Printed
/// only when the two pitches differ and there is something to say.
fn residual_subcell(residual: Option<&CamSheetResidualView>) -> String {
    let Some(r) = residual else { return String::new() };
    if r.subcell_places == 0 || r.fine_cell_mm <= 0.0 {
        return String::new();
    }
    let mut s = format!(
        "SUB-CELL  the same paths read again at {fine:.2} mm find {n} more place{s} totalling {mm2:.2} mm², none standing more \
         than {past:.3} mm past the cutter's own edge — thinner than the {cell:.2} mm cell this plan's claim is drawn at. That is a \
         witness mark on the part, not a missed column, and it is counted here rather than dropped: it is what the map cannot resolve.",
        fine = r.fine_cell_mm,
        n = r.subcell_places,
        s = if r.subcell_places == 1 { "" } else { "s" },
        mm2 = r.subcell_mm2,
        past = r.subcell_past_edge_mm,
        cell = r.map_cell_mm
    );
    if r.rows_failing_the_finer_read > 0 {
        s.push_str(&format!(
            " {k} of the {m} rows measured keep their claim only at that cell.",
            k = r.rows_failing_the_finer_read,
            m = r.rows_measured
        ));
    }
    s
}

/// The RESIDUAL sentence, with the breach in it when there is one.
///
/// The promise is printed on every page; the count and the ids of the rows that break it are printed
/// beside it, in millimetres, whenever the job carries a reading. A page that stated the promise and
/// stayed quiet about four rows in the same program taught the operator to believe neither the
/// number nor the list.
fn residual_promise(residual: Option<&CamSheetResidualView>) -> String {
    let tol = residual.map_or(crate::cmd::cam_coverage::RESIDUAL_TOL_MM, |r| r.tolerance_mm);
    let mut s = format!(
        "RESIDUAL  every row of this program promises no ridge taller than {tol:.2} mm between its own passes, and no \
         standing column above that height inside the region it claims. A corner or a passage its cutter cannot enter \
         is named under WHAT THIS PROGRAM LEAVES STANDING with its width, its depth and the cutter that would take it."
    );
    match residual {
        Some(r) if r.rows_leaking > 0 => {
            let mut ids: Vec<String> = r
                .leaking
                .iter()
                .map(|row| if row.worst_mm > 0.005 { format!("{} ({:.2} mm)", row.id, row.worst_mm) } else { row.id.clone() })
                .collect();
            const SHOWN: usize = 6;
            let more = if ids.len() > SHOWN {
                let rest = ids.len() - SHOWN;
                ids.truncate(SHOWN);
                format!(" and {rest} more")
            } else {
                String::new()
            };
            s.push_str(&format!(
                " {n} of the {m} rows measured do not keep that promise — {ids}{more}; the tallest material left is {worst:.2} mm \
                 above its row's floor, and each row's own reading is `cam.plan`'s `ops[].coverage`.",
                n = r.rows_leaking,
                m = r.rows_measured,
                ids = ids.join(", "),
                worst = r.worst_mm
            ));
        }
        Some(r) => {
            s.push_str(&format!(
                " All {m} measured rows keep it: the tallest material any of them leaves inside its claim is {worst:.2} mm.",
                m = r.rows_measured,
                worst = r.worst_mm
            ));
        }
        None => {}
    }
    s
}

/// One declared volume as the sheet prints it, in the blank's own frame: X and Y from its
/// bottom-left corner, Z from its top face. One function for the keep-outs and the fixtures, so a
/// clamp and a vise jaw are measured off the same page the same way.
fn sheet_volume(k: &KeepOut, size: [f64; 3]) -> CamSheetKeepOutView {
    let b = k.bounds();
    let half = [size[0] / 2.0, size[1] / 2.0];
    let from = [b[0] + half[0], b[1] + half[1], b[2]];
    let to = [b[3] + half[0], b[4] + half[1], b[5]];
    let shape = match &k.shape {
        cam_keepout::Shape::Box { .. } => "box".to_string(),
        cam_keepout::Shape::Cylinder { radius, .. } => format!("Ø{:.2} mm cylinder", radius * 2.0),
        cam_keepout::Shape::Prism { profile, axis, .. } => format!("{}-sided {} prism", profile.len(), axis.letter()),
    };
    CamSheetKeepOutView {
        name: k.name.clone(),
        shape: shape.clone(),
        from,
        to,
        margin: k.margin,
        words: format!(
            "`{}` — {shape}, from ({:.2}, {:.2}, {:.2}) to ({:.2}, {:.2}, {:.2}) mm in the blank's frame (X and Y from its front-left corner, Z from its top face), held {:.2} mm clear: the tool must not enter it",
            k.name, from[0], from[1], from[2], to[0], to[1], to[2], k.margin
        ),
    }
}

/// One block of declared volumes on the HTML page: the keep-outs and the fixtures are the same
/// table because the operator measures both with the same rule — only the sentence above them
/// says what the check does with them.
fn volumes_html(h: &mut String, title: &str, note: &str, list: &[CamSheetKeepOutView]) {
    h.push_str(&format!(
        "<h2>{}</h2>\n<p class=\"muted\">{}</p>\n<table>\n<thead><tr><th>Name</th><th>Shape</th><th>From (X, Y, Z) mm</th><th>To (X, Y, Z) mm</th><th>Margin mm</th></tr></thead>\n<tbody>\n",
        esc(title),
        esc(note)
    ));
    for k in list {
        h.push_str(&format!(
            "<tr><td>{}</td><td>{}</td><td>{}, {}, {}</td><td>{}, {}, {}</td><td>{}</td></tr>\n",
            esc(&k.name),
            esc(&k.shape),
            f2(k.from[0]),
            f2(k.from[1]),
            f2(k.from[2]),
            f2(k.to[0]),
            f2(k.to[1]),
            f2(k.to[2]),
            f2(k.margin)
        ));
    }
    h.push_str("</tbody>\n</table>\n");
}

/// The direction cell's word and spindle — `climb`, `mixed`, `conventional`, `-` — and nothing
/// else. The reasons behind a mixed or forced result are a sentence long ("pass 2: facing is a
/// zig-zag raster: …"), so they go in the operation's note row where they can wrap; a `nowrap`
/// cell carrying them sets the whole table's width (it was 1 543 px on a 794 px page).
fn direction_html(o: &CamSheetOpView) -> String {
    let Some(_line) = &o.direction else {
        return "<td class=\"nw\" title=\"this operation cuts no wall\">-</td>".to_string();
    };
    let spindle = o.spindle.as_deref().unwrap_or("M3");
    // The word cannot break (it is one word by nature); the spindle may, so `conventional` plus
    // `M3` never forces the column wider than the page.
    format!(
        "<td><span class=\"dirword\"><b>{}</b></span> <span class=\"muted\">{}</span></td>",
        esc(&direction_cell(o)),
        esc(spindle)
    )
}

/// The direction's own words, for the note row: why a pass is mixed or was forced the way it is.
/// The operator reading this page is the only one who can decide whether a mixed pass is
/// acceptable on the wall in front of them, so the sentence stays on the sheet.
fn direction_notes_html(o: &CamSheetOpView) -> String {
    let Some(line) = &o.direction else {
        return String::new();
    };
    let mut out = String::new();
    for note in &o.direction_forced {
        out.push_str(&format!("<span class=\"tool-note\">direction: {}</span>", esc(note)));
    }
    if o.direction_forced.is_empty() && line.contains('(') {
        out.push_str(&format!("<span class=\"muted\">{}</span>", esc(line)));
    }
    out
}

/// The line under an operation's numbers: its id, the holes it drills and why it is in the
/// program. A row of its own because those are sentences: the numbers row above is fixed-layout
/// and every one of its columns holds a number or a word, so the reason gets the page's width
/// instead of a 22 mm sliver that made every row 300 px tall. `cols` is the width of the row above,
/// so the two can never disagree.
fn ops_note_row(o: &CamSheetOpView, cols: usize) -> String {
    let mut row = format!("<tr class=\"notes\"><td colspan=\"{cols}\">");
    row.push_str(&format!("<b>{}</b>", esc(&o.id)));
    if let Some(holes) = &o.holes {
        row.push_str(&format!("<span class=\"muted\">{}</span>", esc(holes)));
    }
    if !o.bed_holes.is_empty() {
        row.push_str(&format!("<span class=\"muted\">{}</span>", esc(&bed_holes_text(&o.bed_holes))));
    }
    if let Some(reason) = &o.reason {
        row.push_str(&format!("<span class=\"tool-note\">{}</span>", esc(reason)));
    }
    row.push_str(&coolant_notes_html(o));
    row.push_str(&direction_notes_html(o));
    // **What the row had to change to be posted at all** — a loop cut in segments at several depths,
    // with its joins by coordinate. The sheet is what goes to the machine, so a cut that was split
    // to make it safe has to say where it was split on the page and not only in an API reply.
    for note in &o.notes {
        row.push_str(&format!("<span class=\"tool-note\">{}</span>", esc(note)));
    }
    row.push_str("</td></tr>\n");
    row
}

/// The operations table, one block per operation: the numbers, then the sentence that explains
/// them. Two rows and a fixed layout, because fifteen columns of numbers on A4 leave no width for
/// prose — with the reason and the direction note inside the numeric row this table rendered
/// 1 543 px wide on a 794 px page and lost its right third on paper.
fn ops_table(h: &mut String, ops: &[CamSheetOpView]) {
    const HEADS: [&str; 14] = [
        "#", "Operation", "Tool", "Face", "Depth mm", "RPM", "Feed", "Plunge", "Stepdown", "Stepover", "Leave", "Time", "Coolant", "Direction",
    ];
    // Percentages, summing to 100: `table-layout: fixed` makes these the real widths, so the table
    // is exactly the page's width no matter how long a cell's text is. Each column carries the width
    // its own widest cell needs at 6.5 pt headers plus a share of what is left over, measured at
    // 794 px: an even split left `OPERATION` and `TOOL` touching, and a 2 % `#` could not hold two
    // digits. Every column has room for a twelve-operation job and a `conventional` direction.
    const WIDTHS: [&str; 14] = ["3.5%", "9.3%", "4.8%", "4.7%", "8.5%", "7.1%", "5.9%", "6.8%", "9.1%", "8.7%", "6.5%", "7.8%", "7.9%", "9.4%"];
    h.push_str("<table class=\"ops\">\n<colgroup>");
    for w in WIDTHS {
        h.push_str(&format!("<col style=\"width:{w}\">"));
    }
    h.push_str("</colgroup>\n<thead><tr>");
    for head in HEADS {
        h.push_str(&format!("<th>{head}</th>"));
    }
    h.push_str("</tr></thead>\n<tbody>\n");
    for o in ops {
        h.push_str("<tr class=\"nums\">");
        h.push_str(&format!("<td>{}</td>", o.order));
        h.push_str(&format!("<td>{}</td>", esc(&o.op)));
        h.push_str(&format!("<td>T{}</td>", o.slot));
        h.push_str(&format!("<td>{}</td>", o.face));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(o.depth)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f0(o.rpm)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f0(o.feed)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f0(o.plunge)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(o.stepdown)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(o.stepover)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(o.stock_to_leave)));
        h.push_str(&format!("<td class=\"nw\">{}</td>", esc(&o.clock)));
        h.push_str(&coolant_html(o));
        h.push_str(&direction_html(o));
        h.push_str("</tr>\n");
        h.push_str(&ops_note_row(o, HEADS.len()));
    }
    h.push_str("</tbody>\n</table>\n");
}

/// The one word that goes in the operations table's direction column: `climb`, `conventional`,
/// `mixed`, or `-` for an operation that cuts no wall (`drill`). The span that forced a mixed
/// result is printed under the row, not squeezed into the column.
fn direction_cell(o: &CamSheetOpView) -> String {
    match &o.direction {
        None => "-".to_string(),
        Some(line) => line
            .split([' ', '('])
            .next()
            .filter(|w| !w.is_empty())
            .unwrap_or("-")
            .to_string(),
    }
}

/// **The holding tabs block**, as the text page prints it: one line per tab, then what removes it.
///
/// Empty for a page whose program leaves none, so a sheet for a job with no release cut prints
/// exactly as it did before this block existed.
fn tabs_text(sheet: &CamSetupSheetView, setup: &str, width: usize) -> Vec<String> {
    let mine: Vec<&crate::schema::cam::CamSheetTabView> = sheet.tabs.iter().filter(|t| t.setup == setup).collect();
    if mine.is_empty() {
        return Vec::new();
    }
    let mut out = vec![
        String::new(),
        format!("HOLDING TABS  (left standing by this program — {setup})"),
        "-".repeat(width),
    ];
    for t in mine {
        out.push(format!(
            "  {}/{}  {:>6.1}° round the profile   {:>5.1} mm wide along the wall   {:>4.2} mm thick   top at Z {:+.3} mm   `{}`",
            t.number, t.count, t.degree, t.width, t.height, t.top_z, t.operation
        ));
        labelled(&mut out, "        ", &t.removes, width);
    }
    out.push(String::new());
    out
}

/// The same block on the printable page.
fn tabs_html(sheet: &CamSetupSheetView, setup: &str) -> String {
    let mine: Vec<&crate::schema::cam::CamSheetTabView> = sheet.tabs.iter().filter(|t| t.setup == setup).collect();
    if mine.is_empty() {
        return String::new();
    }
    let mut h = format!("<h2>Holding tabs · side {setup}</h2>\n");
    h.push_str(
        "<p class=\"muted\">These bridges of material are left standing on purpose: they hold the part while the \
         program finishes, and nothing in this program removes them.</p>\n\
         <table>\n<thead><tr><th>#</th><th>Round the profile</th><th>Width along the wall</th><th>Thickness</th><th>Top at Z</th><th>Left by</th><th>Removed by</th></tr></thead>\n<tbody>\n",
    );
    for t in mine {
        h.push_str(&format!(
            "<tr><td>{}/{}</td><td>{:.1}°</td><td>{:.1} mm</td><td>{:.2} mm</td><td>{:+.3} mm</td><td>{}</td><td>{}</td></tr>\n",
            t.number,
            t.count,
            t.degree,
            t.width,
            t.height,
            t.top_z,
            esc(&t.operation),
            esc(&t.removes)
        ));
    }
    h.push_str("</tbody>\n</table>\n");
    h
}

/// **Which program lets the part go**, and which one carries the tabs that hold it until then.
///
/// Read off the job's own operations, in the order the job runs them: every `contour` cutting the
/// part's silhouette (`region: {kind: "silhouette"}`, or a polygon cut `side: "outside"`) is a
/// parting cut, and the **last** of them is the one that frees the part. The tabs that hold it in
/// the meantime belong to whichever of them leaves tabs (`CamOperation::tabs`), and the page says
/// so in one sentence — the sequence is what an operator standing at the machine has to get right,
/// and neither side's page says it alone.
///
/// `None` for a job whose programs cut no profile at all: a facing-and-pocketing sheet has nothing
/// to say about releasing, and saying it anyway would be an invention.
fn release_view(job: &CamJob) -> Option<CamSheetReleaseView> {
    // A parting cut, as this build spells it: a contour that names the part's own ring, or one that
    // rides the cutter outside a boundary it draws.
    let parting = |op: &solidcraft_doc::cam::CamOperation| {
        op.op.trim().eq_ignore_ascii_case("contour")
            && (op.region.as_ref().is_some_and(|r| r.silhouette)
                || op.side.as_deref().is_some_and(|s| s.trim().eq_ignore_ascii_case("outside")))
    };
    let cuts: Vec<(String, &solidcraft_doc::cam::CamOperation)> = job
        .setup
        .operations
        .iter()
        .filter(|op| parting(op))
        .map(|op| (char::from(b'a' + op.setup.min(25)).to_string(), op))
        .collect();
    let (last_setup, last) = cuts.last()?;
    let tabs = |op: &solidcraft_doc::cam::CamOperation| op.tabs.clone().filter(|t| t.count > 0 && t.width > 0.0);
    let sides: Vec<String> = cuts
        .iter()
        .map(|(setup, op)| match tabs(op) {
            Some(t) => format!(
                "side {setup} · `{}` · leaves {} × {:.1} mm tabs {:.2} mm high in the cut",
                op.id, t.count, t.width, t.height
            ),
            None => format!("side {setup} · `{}` · frees the part, leaving no tabs", op.id),
        })
        .collect();
    let carrier = cuts
        .iter()
        .take(cuts.len() - 1)
        .rev()
        .find_map(|(setup, op)| tabs(op).map(|t| (setup.clone(), op.id.clone(), t)));
    let holds = tabs(last);
    let (setup, operation) = (last_setup.clone(), last.id.clone());
    // **Which cut frees the part** — and, when the last one only partly does, that it is the
    // operator's job after the program.
    let mut words = match &holds {
        Some(t) => format!(
            "The last cut round the part is program {LAST_SETUP}'s `{id}`, and it leaves {} × {:.1} mm \
             tabs {:.2} mm high standing in it: nothing in this job releases the part outright, so it \
             comes off by hand once the spindle stops.",
            t.count,
            t.width,
            t.height,
            LAST_SETUP = setup.to_uppercase(),
            id = operation,
        ),
        None => format!(
            "The part is released by program {LAST_SETUP}'s `{id}`: its cut is the one that frees it.",
            LAST_SETUP = setup.to_uppercase(),
            id = operation,
        ),
    };
    // **And what holds it until then, and in which order the two programs run.** The tabs an
    // earlier side leaves are the reason that side may not be skipped, and the reason the blank is
    // turned over only after its program has finished — the one thing neither page said alone.
    match &carrier {
        Some((carrier_setup, carrier_id, t)) => words.push_str(&format!(
            " Until that cut runs, what holds the part is program {CARRIER_SETUP}'s `{carrier_id}` — \
             {} × {:.1} mm tabs {:.2} mm high: {CARRIER_SETUP} is cut first, and the blank is turned \
             over only when it is finished.",
            t.count,
            t.width,
            t.height,
            CARRIER_SETUP = carrier_setup.to_uppercase(),
            carrier_id = carrier_id,
        )),
        None if cuts.len() == 1 => words.push_str(
            " This job has one program, so there is no other side to turn the blank over for.",
        ),
        None => words.push_str(
            " Neither program leaves a tab, so what holds the part until that cut is the skin under \
             the release cut — the operator checks it on the plate before the second program runs.",
        ),
    }
    Some(CamSheetReleaseView {
        setup,
        operation,
        tabs: holds.map_or(0, |t| t.count),
        sides,
        words,
    })
}

/// The release statement as the text page prints it: one line per parting cut, then the sentence.
fn release_text(sheet: &CamSetupSheetView, width: usize) -> Vec<String> {
    let Some(release) = &sheet.release else {
        return Vec::new();
    };
    let mut out = vec![
        String::new(),
        "RELEASE  (which program lets the part go, and which carries the tabs)".to_string(),
        "-".repeat(width),
    ];
    for line in &release.sides {
        labelled(&mut out, "  ", line, width);
    }
    labelled(&mut out, "  ", &release.words, width);
    out.push(String::new());
    out
}

/// The same block on the printable page.
fn release_html(sheet: &CamSetupSheetView) -> String {
    let Some(release) = &sheet.release else {
        return String::new();
    };
    let mut h = String::from("<h2>Release · which program lets the part go</h2>\n");
    h.push_str("<ul class=\"muted release-sides\">\n");
    for line in &release.sides {
        h.push_str(&format!("<li>{}</li>\n", mark(line)));
    }
    h.push_str("</ul>\n");
    h.push_str(&format!("<p class=\"release\">{}</p>\n", mark(&release.words)));
    h
}

/// **A sentence with its `…`-quoted spans set as `<code>`** — the written page's own convention for
/// an operation id, a command or a parameter, which the plain-text page spells with backticks and the
/// HTML page cannot.
fn mark(text: &str) -> String {
    let mut out = String::new();
    for (k, part) in text.split('`').enumerate() {
        if k % 2 == 1 {
            out.push_str("<code>");
            out.push_str(&esc(part));
            out.push_str("</code>");
        } else {
            out.push_str(&esc(part));
        }
    }
    out
}

/// **Every holding tab the job's programs leave standing**, one row each.
///
/// The numbers come off the operations themselves (`CamOperation::tabs`, which `cam.plan` writes and
/// `cam.plan.accept` carries into the job), so the page lists the bridges the posted program really
/// leaves — no second opinion about where a tab is. **What removes each one** is a fact about the
/// program, not a hope: no operation in this build removes a tab it left, so the tab stands until a
/// hand cuts it, and the sentence says so in the terms of *this* side — a tab left on side A must come
/// off before the blank is turned over, because the flip clamps the block by its other face.
fn tab_rows(job: &CamJob) -> Vec<crate::schema::cam::CamSheetTabView> {
    let mut out: Vec<crate::schema::cam::CamSheetTabView> = Vec::new();
    for op in &job.setup.operations {
        let Some(ref t) = op.tabs else { continue };
        if t.count == 0 || !(t.width > 0.0) {
            continue;
        }
        let setup = op.setup;
        let letter = char::from(b'A' + setup.min(25));
        let floor = op.depth.unwrap_or(0.0);
        for k in 0..t.count {
            #[allow(clippy::cast_precision_loss)]
            let degree = (t.start_deg + 360.0 * (k as f64) / (t.count as f64)).rem_euclid(360.0);
            out.push(crate::schema::cam::CamSheetTabView {
                setup: letter.to_string(),
                operation: op.id.clone(),
                number: k + 1,
                count: t.count,
                degree,
                width: t.width,
                height: t.height,
                top_z: -floor + t.height,
                removes: format!(
                    "`{}` leaves it standing: no row of setup {letter} cuts it, so cut it free by hand at the end of this program{}",
                    op.id,
                    if job.setup.setup_count() > 1 && usize::from(setup) + 1 < job.setup.setup_count() {
                        format!(" — before the blank is turned over for setup {}", char::from(b'A' + setup + 1))
                    } else {
                        String::new()
                    }
                ),
            });
        }
    }
    out
}

fn sheet_op(order: u64, o: &crate::schema::cam::CamOpView) -> CamSheetOpView {
    CamSheetOpView {
        order,
        id: o.id.clone(),
        op: o.op.clone(),
        slot: o.slot,
        face: o.face,
        // How far below the blank's top the operation cuts: its deepest planned point.
        depth: (-o.min_z).max(0.0),
        rpm: o.cut.rpm,
        feed: o.cut.feed,
        plunge: o.cut.plunge,
        stepdown: o.cut.stepdown,
        stepover: o.cut.stepover,
        stock_to_leave: o.cut.stock_to_leave,
        holes: o.holes.clone(),
        bed_holes: o.bed_holes.clone(),
        reason: o.reason.clone(),
        clock: o.clock.clone(),
        direction: o.direction.clone(),
        spindle: o.spindle.clone(),
        direction_forced: o.direction_forced.clone(),
        // What the operation has to say about the cut it planned — a split loop names its joins
        // here, and the page prints them under the row that cuts it.
        notes: o.notes.clone(),
        // The operation's own coolant, when it asked for any: the word is the one the document
        // keeps and the post turns into code.
        coolant: (o.coolant != "off" && !o.coolant.is_empty()).then(|| o.coolant.clone()),
    }
}

/// **What the program commands for one tool**, from the operations that run it — and only where
/// that is not the rack's preset row.
///
/// The tool block has always printed the rack's numbers: the library's figures for the material,
/// which is what the cutter is rated for. That is not what the file on the SD card runs. An
/// operation may state its own spindle speed, feed and plunge, or the job may have resolved a
/// material preset the pallet row does not show, and the post writes *those*: the operator who
/// dials the top table is overridden at the first `M3 S`. So the sheet prints the program's own
/// figures as the row's headline and names the preset underneath, and a tool whose operations do
/// run the preset is left exactly as it printed before.
fn tool_program(
    t: &crate::schema::cam::CamToolView,
    material: &str,
    ops: &[&crate::schema::cam::CamOpView],
) -> Option<CamSheetToolProgramView> {
    let preset = (t.rpm, t.feed, t.plunge);
    let slot = t.slot;
    // Compared at the precision the sheet prints: 5892.4 rpm on the pallet row and 5892 rpm in
    // the operation are one number to whoever reads the page, and a note about the difference
    // would be noise.
    let moved = |a: f64, b: f64| a.round() != b.round();
    let differs = ops
        .iter()
        .any(|o| moved(o.cut.rpm, preset.0) || moved(o.cut.feed, preset.1) || moved(o.cut.plunge, preset.2));
    // **The row cannot be read as sane when it is under the hazard point.** A sheet that prints a
    // figure and no comment reads as an endorsement of it, and for a thermoplastic the figure the
    // rack or the program carries can be a rub: 0.020 mm per tooth on an engraving bit is the edge
    // sliding on the wall, not cutting it. The same judgement `cam.verify` makes
    // ([`thin_row_note`] reads [`crate::cmd::cam_verify::thin_feed`]) is printed here, so the page
    // and the check cannot disagree about whether a number is one to run.
    let note = thin_row_note(material, t, ops);
    if !differs && note.is_none() {
        return None;
    }
    let rpm = figure_span(ops.iter().map(|o| o.cut.rpm).collect());
    let feed = figure_span(ops.iter().map(|o| o.cut.feed).collect());
    let plunge = figure_span(ops.iter().map(|o| o.cut.plunge).collect());
    let n = ops.len();
    let mut words = format!(
        "T{slot} — the rack's preset is rpm {}, feed {}, plunge {} · this program commands rpm {rpm}, feed {feed}, \
         plunge {plunge} over {n} operation{}",
        f0(preset.0),
        f0(preset.1),
        f0(preset.2),
        if n == 1 { "" } else { "s" }
    );
    if let Some(note) = note {
        words.push_str(" · ");
        words.push_str(&note);
    }
    Some(CamSheetToolProgramView { words, rpm, feed, plunge, operations: u64::try_from(n).unwrap_or(u64::MAX) })
}

/// **The comment a tool row needs when its numbers will not cut the material.** The rack's preset
/// row is the library's recommendation, and the program's figures are what the file commands; for a
/// thermoplastic either can be under the chip the material's own presets take, and under a third of
/// that the edge stops shearing and starts heating. This returns the sentence that says so, naming
/// the figure, the arithmetic and the consequence — the same judgement, from the same function
/// ([`crate::cmd::cam_verify::thin_feed`]), that `cam.verify` raises as a `chipload_under` finding.
///
/// `None` when neither the preset nor any operation's feed is thin, or when the material is not one
/// this build judges on the low side (see [`crate::cmd::cam_verify::rubs_when_thin`]).
fn thin_row_note(material: &str, t: &crate::schema::cam::CamToolView, ops: &[&crate::schema::cam::CamOpView]) -> Option<String> {
    use crate::cmd::cam_verify::{ThinChip, thin_feed};
    let flutes = u32::try_from(t.flutes).ok().filter(|f| *f > 0)?;
    let row = thin_feed(material, t.diameter, t.rpm, t.feed, flutes);
    let mut program: Option<(f64, f64, ThinChip)> = None;
    for o in ops {
        if let Some(thin) = thin_feed(material, t.diameter, o.cut.rpm, o.cut.feed, flutes)
            && program.as_ref().is_none_or(|(_, _, worst)| thin.per_tooth < worst.per_tooth)
        {
            program = Some((o.cut.rpm, o.cut.feed, thin));
        }
    }
    let (which, rpm, feed, thin, why) = match (row, program) {
        (None, None) => return None,
        (Some(row), None) => (format!("the rack's preset of T{}", t.slot), t.rpm, t.feed, row, "the row above is itself under-fed, so dialling the machine to it will not fix the cut"),
        (None, Some((rpm, feed, thin))) => ("the program's own figure".to_string(), rpm, feed, thin, "this is what the file commands, not what the row says"),
        (Some(row), Some((rpm, feed, thin))) if thin.per_tooth <= row.per_tooth => {
            ("the program's own figure".to_string(), rpm, feed, thin, "this is what the file commands, not what the row says")
        }
        (Some(row), _) => (format!("the rack's preset of T{}", t.slot), t.rpm, t.feed, row, "the row above is itself under-fed, so dialling the machine to it will not fix the cut"),
    };
    Some(format!(
        "! {which} — {:.0} rpm at F{:.0} is {:.4} mm per tooth on the Ø{:.3} mm cutter, where {}'s own presets cut \
         {:.4} and under about {:.4} a thermoplastic rubs, heats and strings instead of shearing; {why}",
        rpm, feed, thin.per_tooth, t.diameter, material.trim(), thin.expected, thin.hazard
    ))
}

/// One figure as the tool block prints it: the single number every operation commands (`688`), or
/// the span from the lowest to the highest where they disagree (`688–714`).
///
/// Deduped on the integer the sheet prints and sorted, so the span is the range an operator will
/// actually see on the machine rather than the order the operations happen to run in.
fn figure_span(values: Vec<f64>) -> String {
    let mut seen: Vec<i64> = Vec::with_capacity(values.len());
    for v in values {
        let n = v.round() as i64;
        if !seen.contains(&n) {
            seen.push(n);
        }
    }
    seen.sort_unstable();
    match seen.as_slice() {
        [] => "-".to_string(),
        [only] => only.to_string(),
        [lo, .., hi] => format!("{lo}–{hi}"),
    }
}

/// The coolant cell's words for one operation: what it is called and the codes it writes,
/// e.g. `compressed air` and `M7 … M9`. `None` for an operation that runs dry.
fn coolant_words(o: &CamSheetOpView) -> Option<(&'static str, String)> {
    let word = o.coolant.as_deref()?;
    let c = cam_post::model::Coolant::of_word(word)?;
    let codes = format!("{} … {}", c.on()?, c.off()?);
    Some((c.label(), codes))
}

/// The one word the text sheet's coolant column prints: short enough for a fixed-width row.
fn coolant_cell(o: &CamSheetOpView) -> &'static str {
    match o.coolant.as_deref().and_then(cam_post::model::Coolant::of_word) {
        Some(cam_post::model::Coolant::Air) => "air",
        Some(cam_post::model::Coolant::Vacuum) => "vacuum",
        Some(cam_post::model::Coolant::AutoVacuum) => "auto-vac",
        Some(cam_post::model::Coolant::External) => "external",
        _ => "-",
    }
}

/// The coolant cell of the HTML operations table: the operator's word, or a muted `-` for an
/// operation that runs dry. The `M` codes it writes go in the note row: `compressed air · M7 …
/// M9` is a sentence, and a sentence in the numbers row is what made this table twice the page.
fn coolant_html(o: &CamSheetOpView) -> String {
    match coolant_words(o) {
        Some((label, _codes)) => format!("<td class=\"nw\"><b>{}</b></td>", esc(label)),
        None => "<td class=\"nw muted\">-</td>".to_string(),
    }
}

/// The coolant codes, for the note row, beside the reason: what the program actually writes.
fn coolant_notes_html(o: &CamSheetOpView) -> String {
    match coolant_words(o) {
        Some((label, codes)) => format!("<span class=\"muted\">coolant: {} · {}</span>", esc(label), esc(&codes)),
        None => String::new(),
    }
}

/// The top-of-sheet sentence that answers "do I need the compressor for this job?": every
/// operation that asks for something, with the codes, and every one that runs dry. `off` is a
/// decision an operator made and the page says it, rather than leaving it to be inferred from a
/// missing `M7` in a file nobody reads at the machine.
fn compressor_text(sheet: &CamSetupSheetView) -> String {
    let mut wet: Vec<String> = Vec::new();
    let mut dry: Vec<String> = Vec::new();
    for o in &sheet.operations {
        match coolant_words(o) {
            Some((label, codes)) => wet.push(format!("#{} {} — {} {}", o.order, o.id, label, codes)),
            None => dry.push(format!("#{} {}", o.order, o.id)),
        }
    }
    if wet.is_empty() {
        return "none — every operation runs dry, so the program writes no M7/M801/M331/M851".to_string();
    }
    let mut s = format!("{} — have the compressor on before starting", wet.join("; "));
    if !dry.is_empty() {
        s.push_str(&format!("; runs dry: {}", dry.join(", ")));
    }
    s
}

/// The probing page, when the job asks for one: what the probe finds, where it lives, and how to
/// run the routine by hand if the automated one is skipped.
fn probe_sheet(job: &CamJob, setup: u8) -> Option<CamProbeSheetView> {
    let p = &job.setup.probe;
    if p.is_default() {
        return None;
    }
    let v = crate::cmd::cam_probe::view_for_setup(job, setup);
    if v.zero_line.is_empty() {
        return None;
    }
    Some(CamProbeSheetView {
        label: v.label,
        probe: format!(
            "T{} · {} · Ø{} mm tip — the rack position beside {}",
            v.slot,
            match v.declare.as_str() {
                "atc" => format!("fetched with M6 T{}", v.slot),
                _ => format!("hand-loaded, M493.2 T{}", v.slot),
            },
            f2(v.tip),
            (1..=job.machine.atc.slots).map(|n| format!("T{n}")).collect::<Vec<_>>().join("/")
        ),
        feed: v.feed,
        travel: v.travel,
        gap: v.gap,
        tolerance: (v.travel - v.gap).max(0.0),
        zero_line: v.zero_line,
        steps: v.steps,
        if_it_fails: v.if_it_fails,
    })
}

/// The anchor rows for one setup: each L-bracket's corner on the plate, and the X/Y the
/// controller's zero entry takes for the work zero this program runs in.
///
/// The machine's profile owns the anchor positions (a machine whose plate has no published anchors
/// has none here either), the job owns the zero, and the difference between them is the number the
/// operator types. Nothing is derived twice: `CamJob::anchor_offsets` is the one subtraction.
///
/// `cam.post` reads the same rows into its reply (a preflight prints them before the file exists),
/// so the panel, the card and the sheet cannot give three answers for one zero.
pub(crate) fn anchor_views(job: &CamJob, setup: u8) -> Vec<CamSheetAnchorView> {
    let Some(anchors) = job.machine.bed.anchors.as_ref() else {
        return Vec::new();
    };
    let zero = job.zero_on_plate(setup);
    let offsets = job.anchor_offsets(setup);
    offsets
        .iter()
        .map(|o| {
            let point = anchors.points.iter().find(|p| p.id == o.id);
            let on_plate = point.map_or([0.0, 0.0], |p| [p.x, p.y]);
            let corner = point.map(|p| p.corner.clone()).unwrap_or_default();
            let which = if corner.is_empty() { format!("anchor {}", o.id) } else { format!("anchor {} · {}", o.id, corner) };
            CamSheetAnchorView {
                id: o.id,
                corner: corner.clone(),
                on_plate,
                offset: [o.x, o.y],
                words: format!(
                    "{which} — its L-bracket corner at X {} Y {} mm on the plate; type X Offset {}  Y Offset {} mm in the controller's zero entry (work zero at X {} Y {} mm on the plate)",
                    f2(on_plate[0]),
                    f2(on_plate[1]),
                    cam_post::emit::signed(o.x),
                    cam_post::emit::signed(o.y),
                    f2(zero[0]),
                    f2(zero[1])
                ),
            }
        })
        .collect()
}

/// The resume table for one setup, and why it is empty when it is: every operation's `goto` line,
/// read off the posted text itself rather than recomputed.
fn resume_views(
    job: &CamJob,
    setup: u8,
    air: Option<f64>,
    notes: &[String],
    provenance: Option<&cam_post::Provenance>,
) -> (Vec<CamSheetResumeView>, String) {
    let points = crate::cmd::cam::resume_points(job, setup, air, notes, provenance);
    resume_rows(&points, setup)
}

fn resume_rows(points: &[crate::cmd::cam::ResumePoint], setup: u8) -> (Vec<CamSheetResumeView>, String) {
    if points.is_empty() {
        return (
            Vec::new(),
            format!(
                "no resume table: setup {} has no operation to resume into, or its program could not be rendered",
                setup
            ),
        );
    }
    let rows = points
        .iter()
        .map(|p| {
            let tool = if p.slot > 0 { format!("T{}", p.slot) } else { "-".to_string() };
            let words = if p.line == 0 {
                format!("`{}` ({tool}) has no resume line in the posted program", p.op)
            } else {
                format!("goto {} → {} ({tool})", p.line, p.op)
            };
            CamSheetResumeView { line: p.line, op: p.op.clone(), tool, words }
        })
        .collect();
    (rows, String::new())
}

/// The zero in the blank's own frame: X and Y from its front-left corner, Z from its top face.
fn origin_frame_zero(zero: [f64; 3], size: [f64; 3]) -> [f64; 3] {
    [zero[0] + size[0] / 2.0, zero[1] + size[1] / 2.0, zero[2]]
}

/// Where the blank's centre sits on the bed, in words, with the corner the operator probes.
///
/// The placement is in the plate's frame (the machine profile's `bed.holes` frame: the origin at
/// the plate's front-left corner) while the program's X0 Y0 is the blank's own bottom-left
/// corner. Printing both means the operator can lay the blank out by the plate's numbers and
/// touch off where the file cuts.
pub fn placement_text(sheet: &CamSetupSheetView) -> String {
    // **The program's X0 Y0 is the origin corner, not the blank's bottom-left one.** The default
    // origin is the blank's *top-left* corner (Y 76.20 mm from the bottom-left on a 76.20 mm
    // blank), so a page that called the bottom-left corner "the program's X0 Y0" sent the
    // operator to the wrong edge — the anchor offsets beside it already disagreed.
    let zero = sheet.origin_zero;
    let corner = [
        sheet.blank_xy[0] + zero[0] - sheet.stock[0] / 2.0,
        sheet.blank_xy[1] + zero[1] - sheet.stock[1] / 2.0,
    ];
    let mut out = format!(
        "centre X {}  Y {} mm on the {} × {} mm plate; the program's X0 Y0 at X {}  Y {} mm on the plate",
        f2(sheet.blank_xy[0]),
        f2(sheet.blank_xy[1]),
        f2(sheet.bed[0]),
        f2(sheet.bed[1]),
        f2(corner[0]),
        f2(corner[1])
    );
    if let Some(words) = past_words(sheet.past_edges) {
        out.push_str(&format!("  !! {words}"));
    }
    out
}

/// The overhang in words, from the job's own numbers.
fn past_words(past: [f64; 4]) -> Option<String> {
    let placed = BlankPlacement { centre: [0.0, 0.0], past };
    (!placed.fits()).then(|| format!("THE BLANK HANGS PAST THE PLATE: {}", placed.overhang_words()))
}

/// The sentence under an air cut's banner that says **which program the check judged**.
///
/// The page travels with the SD card. "AIR CUT" alone says the file cuts nothing; it does not say
/// that the verdict beside it is the verdict on *this* file rather than on the cutting program it
/// was planned from, and an operator reading a clean check on an air cut could believe the cutting
/// program passed too.
fn lifted_check_line(lift: f64) -> String {
    format!(
        "checked as the air cut, not as the program that cuts: `cam.verify` judged these moves with every Z word {lift} mm \
         higher. A gouge, a collision, a rapid into material or a cut through the stock is a statement about Z, and the lift \
         answers it; something still standing on the bench at these heights is not answered, and would have refused the file."
    )
}

/// The sheet as a fixed-width text page.
pub fn text_of(sheet: &CamSetupSheetView) -> Vec<String> {
    let width = 108usize;
    let rule = "=".repeat(width);
    let thin = "-".repeat(width);
    let mut out = Vec::with_capacity(64);
    // **Whether this page is side A's.** A sheet asked for side B alone prints one page, and page
    // A's own facts — its zero, its anchors, its operations table, its resume lines, its depth and
    // its clock — belong to the fixture that is *not* on the table after the flip: they are left
    // out rather than filed underneath the registration the operator is reading. The job-level
    // sections (machine, blank, tools, keep-outs, fixtures, notes) stay, because they are the same
    // rack and the same block for both programs.
    let first = sheet.setup != "B";
    // At the very top, before the sheet's own rule: the page travels with the SD card, and the
    // line is the program's own, so an operator holding both reads one sentence twice rather than
    // a sheet that says nothing about a file that cuts nothing.
    if let Some(air) = &sheet.air_cut {
        out.push(cam_post::air_cut_banner(air.lift_mm));
        // **Which program the check judged**, said right under the file it judged. An air cut is
        // not the program it was planned from, and a page that only says "air cut" leaves a reader
        // free to believe the cutting program passed.
        out.push(lifted_check_line(air.lift_mm));
    }
    // The program was posted over a failed check. The sheet travels with it, so the page says what
    // the file's own header says: the verdict, how many failures were posted over, and each one
    // with its operation, depth and what to do — so whoever runs the job knows what to watch.
    if let Some(o) = &sheet.post_override {
        // **The leftovers this job has accepted**, when there are any: the same two lines per
        // place the file's header carries — the finding, then the operator's reason — because the
        // page is what the person at the machine reads.
        if !o.accepted.is_empty() {
            out.push(format!(
                "ACCEPTED LEFTOVER MATERIAL — `cam.verify` still says {}, and this job has accepted {} finding{} as deliberate, \
                 each with the operator's reason:",
                o.verdict,
                o.accepted.len(),
                if o.accepted.len() == 1 { "" } else { "s" }
            ));
            for a in &o.accepted {
                out.push(format!("  {}", a.line));
                out.push(format!("      accepted: {}", a.reason));
            }
        }
        if o.forced {
            out.push(format!(
                "POSTED OVER A FAILED CHECK — `cam.verify` says {}, {} failure{} posted over with `force: true`{}",
                o.verdict,
                o.failure_count(),
                if o.failure_count() == 1 { "" } else { "s" },
                // A forced air cut was forced over the findings the lift did not answer; the page says
                // which program they are about, in the same words the file's header uses.
                if o.lift_mm > 0.0 {
                    format!(", on the air cut (every Z word {} mm higher)", o.lift_mm)
                } else {
                    String::new()
                }
            ));
            for line in &o.failures {
                out.push(format!("  {line}"));
            }
        }
        if !o.warnings.is_empty() {
            out.push(format!(
                "  advisory (never a reason to hold the file, posted or not): {} warning{}",
                o.warnings.len(),
                if o.warnings.len() == 1 { "" } else { "s" }
            ));
            for line in &o.warnings {
                out.push(format!("  {line}"));
            }
        }
        // The closing sentence names the decision that was made: a page that said only "carried in
        // the header" would leave a reader unable to tell an approval from an override.
        out.push(match (o.forced, o.accepted.is_empty()) {
            (true, true) => "The program on the card carries these lines in its header. Cut it only if you agree with the override.".to_string(),
            (true, false) => "The program on the card carries these lines in its header: the accepted places with their reasons, and the \
                              failures it was posted over. Cut it only if you agree with both."
                .to_string(),
            (false, false) => "The program on the card carries these lines in its header. The accepted places stand as the design \
                               intends, and no check was overridden to post it."
                .to_string(),
            (false, true) => String::new(),
        });
    }
    out.push(rule.clone());
    // A two-sided job is two programs and two sheets. The first page says which one it is, so a
    // printed A page cannot be picked up as B's. A one-setup job prints exactly what it printed
    // before.
    if sheet.setup_count > 1 {
        out.push(format!("SETUP SHEET  ·  SIDE {} OF {}  ·  {}", sheet.setup, sheet.setup_count, sheet.job));
    } else {
        out.push(format!("SETUP SHEET  ·  {}", sheet.job));
    }
    out.push(rule);
    // **What this program leaves standing**, first on the page it belongs to. A sheet is what goes
    // to the machine and the panel is what is left behind, so a page that only listed operations
    // would be the one place in the shop that overstated the program. Printed only when the job
    // names something (no heading over an empty list), and per page, from `page_skips`.
    if first {
        let leaving = page_skips(sheet, 0);
        if !leaving.is_empty() {
            out.extend(skip_text(&leaving, width));
        }
    }
    out.push(format!("Machine    {} ({})", sheet.machine_name, sheet.machine));
    out.push(format!("Firmware   {}", sheet.firmware));
    out.push(format!("Material   {}", sheet.material));
    labelled(&mut out, "Coolant", &compressor_text(sheet), width);
    out.push(format!("Blank      {} × {} × {} mm", f2(sheet.stock[0]), f2(sheet.stock[1]), f2(sheet.stock[2])));
    out.push(format!(
        "Part       {} × {} × {} mm at X {:+.2}  Y {:+.2}  Z {:+.2} in the blank",
        f2(sheet.part_size[0]),
        f2(sheet.part_size[1]),
        f2(sheet.part_size[2]),
        sheet.part_offset[0],
        sheet.part_offset[1],
        sheet.part_offset[2]
    ));
    out.push(format!("Allowance  {} mm above the part's top", f2(sheet.allowance)));
    labelled(&mut out, "On the bed", &placement_text(sheet), width);
    if first {
        labelled(&mut out, "Origin", &sheet.origin, width);
        out.push(format!(
            "Zero       X {}  Y {}  Z {} mm in the blank's frame (X and Y from its front-left corner, Z from its top face)",
            f2(sheet.origin_zero[0]),
            f2(sheet.origin_zero[1]),
            f2(sheet.origin_zero[2])
        ));
        // **What a hand-loaded cutter makes of that zero.** With no `M6` the machine never runs its
        // fixed setter and never learns the tool's length, so the operator's touch-off *is* the
        // length — the one number on this page that has to be set with the right cutter chucked.
        for t in sheet.tools.iter().filter(|t| t.hand_loaded) {
            labelled(
                &mut out,
                "           ",
                &format!(
                    "T{} is hand-loaded and is never measured: this Z zero, set with T{} in the spindle, is the only length the \
                     program has for it",
                    t.slot, t.slot
                ),
                width,
            );
        }
    }
    // The zero as the number the controller's own entry takes. Printed here, beside the blank's
    // frame, because it is the same point said in the machine's words — and on the page, because a
    // file that cannot be re-zeroed at another anchor is a file that has to be posted again after
    // every re-clamp.
    if first && !sheet.anchors.is_empty() {
        out.push(String::new());
        out.push("ZERO FROM THE ANCHORS  (type these in the controller's zero entry)".to_string());
        out.push(thin.clone());
        out.push(format!(
            "{:<24}{:<14}{:<14}{}",
            "ANCHOR", "X OFFSET mm", "Y OFFSET mm", "BRACKET CORNER ON THE PLATE"
        ));
        for a in &sheet.anchors {
            let which = if a.corner.is_empty() {
                format!("anchor {}", a.id)
            } else {
                format!("anchor {} · {}", a.id, a.corner)
            };
            out.push(format!(
                "{:<24}{:<14}{:<14}X {}  Y {} mm",
                which,
                cam_post::emit::signed(a.offset[0]),
                cam_post::emit::signed(a.offset[1]),
                f2(a.on_plate[0]),
                f2(a.on_plate[1])
            ));
        }
        out.push(
            "Anchor 1 is the plate's front-left L-bracket: push the blank's front-left corner against it, \
             or measure from it, and the two numbers above are what the controller adds."
                .to_string(),
        );
    }
    out.push(format!(
        "Clearance  safe Z {} mm · retract Z {} mm · park {} mm   (all above the blank's top)",
        f2(sheet.safe_z),
        f2(sheet.retract_z),
        f2(sheet.park_z)
    ));
    out.push(String::new());
    // What to do at the machine before the program runs, in the order it is done. On a rotary job
    // this is where the 4th axis is switched on and every index is listed: the program turns the
    // axis but does not enable the module, and the page travels with the SD card.
    if !sheet.steps.is_empty() {
        out.push("DO THIS, IN ORDER".to_string());
        out.push(thin.clone());
        for (i, step) in sheet.steps.iter().enumerate() {
            let lead = format!("  {}. ", i + 1);
            labelled(&mut out, &lead, step, width);
        }
        out.push(String::new());
    }
    // The probing routine, before the tools table: it runs before the first tool, so the operator
    // reads it in the order the program runs it. Absent for a job zeroed by hand, whose page then
    // reads exactly as it always did.
    let probe_text = |out: &mut Vec<String>, p: &CamProbeSheetView| {
        out.push("PROBING".to_string());
        out.push(thin.clone());
        labelled(out, "Probe", &p.probe, width);
        labelled(out, "Finds", &p.label, width);
        out.push(format!(
            "Bound      feed {} mm/min · at most {} mm a hit · {} mm clear of the face · tolerates the zero being {} mm out",
            f2(p.feed),
            f2(p.travel),
            f2(p.gap),
            f2(p.tolerance)
        ));
        labelled(out, "Sets zero", &p.zero_line, width);
        for (i, step) in p.steps.iter().enumerate() {
            labelled(out, &format!("  {}.", i + 1), step, width);
        }
        out.push("IF THE ROUTINE STOPS".to_string());
        for line in &p.if_it_fails {
            labelled(out, "  ·", line, width);
        }
        out.push(String::new());
    };
    if let Some(p) = sheet.probe.as_ref().filter(|_| first) {
        probe_text(&mut out, p);
    }
    // The no-go volumes, before the tools: the operator places the real clamp before the first
    // tool is loaded, and each row is the extents to place it by.
    if !sheet.keepouts.is_empty() {
        out.push("KEEP-OUTS  (the tool must not enter these)".to_string());
        out.push(thin.clone());
        for k in &sheet.keepouts {
            out.push(format!("  {:<18}{:<28}margin {} mm", k.name, k.shape, f2(k.margin)));
            labelled(&mut out, "    ", &k.words, width);
        }
        out.push(String::new());
    }
    // The fixtures: the solids that are really on the table. Measured the same way as a keep-out,
    // and printed right after them, because the operator places both before loading a tool.
    if !sheet.fixtures.is_empty() {
        out.push("FIXTURES  (the whole tool is swept against these)".to_string());
        out.push(thin.clone());
        for k in &sheet.fixtures {
            out.push(format!("  {:<18}{:<28}margin {} mm", k.name, k.shape, f2(k.margin)));
            labelled(&mut out, "    ", &k.words, width);
        }
        out.push(String::new());
    }
    // What to load before anything else: the plan names the cutters and the pockets, and the
    // program assumes exactly these. Printed above the tool table because it is the first thing
    // done at the machine.
    if !sheet.loading.is_empty() {
        out.push("LOAD THESE FIRST  (the program runs on them)".to_string());
        out.push(thin.clone());
        for l in &sheet.loading {
            labelled(&mut out, "  ", &l.why, width);
        }
        out.push("Put each cutter in the pocket named, then accept nothing that is not loaded: the program's T words are these.".to_string());
        out.push(String::new());
    }
    // **The cutter that is not in the rack at all.** It is the one thing on this page that changes
    // what the operator has to do *before* pressing start, and the one thing the file cannot do for
    // them: without an `M6` there is no fixed setter pass and no `G43`, so nothing measures it. Said
    // as its own block rather than a footnote under the rack, because a zero set with the wrong tool
    // in the spindle is a cut in the air or a cut through the part.
    let by_hand: Vec<&crate::schema::cam::CamSheetToolView> = sheet.tools.iter().filter(|t| t.hand_loaded).collect();
    if !by_hand.is_empty() {
        out.push("HAND-LOADED  (no ATC, no tool-length measurement)".to_string());
        out.push(thin.clone());
        for t in by_hand {
            out.push(format!(
                "  T{:<4}{:<9}{:<9}{}",
                t.slot,
                t.kind,
                format!("Ø{:.3}", t.diameter),
                t.name
            ));
            labelled(
                &mut out,
                "    ",
                &format!(
                    "Fit it in the spindle yourself before the run and leave it there: the program posts no `M6` for T{}, \
                     so it never fetches, parks or measures this cutter. Set Z with this tool in the spindle, on the face \
                     the Zero line above names — that zero is the only length the machine has for it. No `G43` exists in this \
                     firmware; the `M6` is what drives the fixed setter.",
                    t.slot
                ),
                width,
            );
        }
        out.push("An air cut is still the first article: run the program in the air before it touches the blank.".to_string());
        out.push(String::new());
    }
    // **Which cutters the changer fetches, and which the operator fits.** A number outside the ATC
    // rack is a manual change: the program stops at its `M6` and waits. The page stages the job
    // before the operator picks up a spanner — every pocketed cutter in one list, every hand change
    // in another — because "load T7" and "leave T7 in the carousel" are two different mornings.
    let hand_changes: Vec<&crate::schema::cam::CamSheetToolView> =
        sheet.tools.iter().filter(|t| t.manual_change && !t.hand_loaded).collect();
    if !hand_changes.is_empty() {
        out.push("STAGING · WHAT IS IN THE RACK, WHAT YOU FIT BY HAND".to_string());
        out.push(thin.clone());
        let rack: Vec<String> = sheet
            .tools
            .iter()
            .filter(|t| !t.hand_loaded && !t.manual_change)
            .map(|t| format!("T{}", t.slot))
            .collect();
        if rack.is_empty() {
            out.push("  rack-loaded  (none — every cutter in this job is a hand change)".to_string());
        } else {
            out.push(format!("  rack-loaded  {}", rack.join(", ")));
        }
        for t in &hand_changes {
            out.push(format!(
                "  hand change  T{} {} · Ø{:.3} · {} fl  —  {}",
                t.slot,
                t.name,
                t.diameter,
                t.flutes,
                t.kind
            ));
        }
        labelled(
            &mut out,
            "",
            "Stage the hand-change cutters beside the machine, not in a pocket: the program stops at each one's `M6` \
             with the spindle parked at the change height, and carries on when you start it again. The rack keeps its \
             own cutters throughout — nothing is taken out for a hand change.",
            width,
        );
        out.push(String::new());
    }
    // **The rack's presets, and the page says so.** This block prints the library's figures for
    // the material — what the cutter is rated for — which is not necessarily what the file on the
    // card runs. Read cold, `RPM` over a preset row is an invitation to dial it and be overridden
    // at the first `M3 S`. So the heading names the table, and a row whose program departs from
    // its preset prints the program's figure and names the preset under it (see `tool_program`).
    out.push("TOOLS · PRESETS".to_string());
    out.extend(wrap(
        "Each row is the rack's preset for the material — what the cutter is rated for, not necessarily what this \
         program runs. The program commands the per-operation figures in OPERATIONS; where they differ, the row \
         below shows the program's figure and the note under it names the preset.",
        width,
    ));
    out.push(thin.clone());
    out.push(format!(
        "{:<5}{:<9}{:<9}{:<8}{:<8}{:<8}{:<8}{:<9}{:<9}{:<9}{}",
        "SLOT", "TYPE", "DIA mm", "SHANK", "COLLET", "RPM", "FEED", "PLUNGE", "STEPDOWN", "STEPOVER", "TOOL"
    ));
    for t in &sheet.tools {
        // The figure an operator dials is the one the program commands. It is the preset only when
        // every operation on this tool runs the preset, which is what `program` being absent means.
        let rpm = t.program.as_ref().map_or_else(|| f0(t.rpm), |p| p.rpm.clone());
        let feed = t.program.as_ref().map_or_else(|| f0(t.feed), |p| p.feed.clone());
        let plunge = t.program.as_ref().map_or_else(|| f0(t.plunge), |p| p.plunge.clone());
        out.push(format!(
            "{:<5}{:<9}{:<9}{:<8}{:<8}{:<8}{:<8}{:<9}{:<9}{:<9}{}",
            format!("T{}", t.slot),
            t.kind,
            f3(t.diameter),
            f3(t.shank),
            collet_text(t),
            rpm,
            feed,
            plunge,
            f3(t.stepdown),
            f3(t.stepover),
            t.name
        ));
        labelled(&mut out, "     ", &mount_text(t), width);
        if let Some(lib) = &t.library {
            let preset = t.material.as_deref().map(|m| format!(" · {m} preset")).unwrap_or_default();
            labelled(&mut out, "     ", &format!("{lib}{preset}"), width);
        }
        // The preset this row no longer prints, and what the program runs instead: both in one
        // sentence, so neither number can be read as the other.
        if let Some(p) = &t.program {
            labelled(&mut out, "      !", &p.words, width);
        }
        for note in &t.notes {
            labelled(&mut out, "      !", note, width);
        }
    }
    out.push(String::new());
    if first {
        out.push("OPERATIONS  (run order)".to_string());
        out.push(thin.clone());
        out.push(format!(
            "{:<3}{:<10}{:<6}{:<6}{:<10}{:<7}{:<7}{:<8}{:<10}{:<10}{:<8}{:<9}{:<10}{:<14}{}",
            "#", "OP", "TOOL", "FACE", "DEPTH mm", "RPM", "FEED", "PLUNGE", "STEPDOWN", "STEPOVER", "LEAVE", "TIME", "COOLANT", "DIRECTION", "ID"
        ));
        for o in &sheet.operations {
            out.push(format!(
                "{:<3}{:<10}{:<6}{:<6}{:<10}{:<7}{:<7}{:<8}{:<10}{:<10}{:<8}{:<9}{:<10}{:<14}{}",
                o.order,
                o.op,
                format!("T{}", o.slot),
                o.face,
                f3(o.depth),
                f0(o.rpm),
                f0(o.feed),
                f0(o.plunge),
                f3(o.stepdown),
                f3(o.stepover),
                f3(o.stock_to_leave),
                o.clock,
                coolant_cell(o),
                direction_cell(o),
                o.id
            ));
            // The direction is the one thing in this table an operator cannot check by looking at
            // the part: a climb pocket and a conventional one come out the same shape and only the
            // wall finish tells them apart afterwards. So where it is not simply `climb`, say what
            // it is and why, under the row that does it.
            if let Some(dir) = &o.direction {
                let spindle = o.spindle.as_deref().unwrap_or("M3");
                let plain = dir.split([' ', '(']).next().unwrap_or(dir.as_str());
                if dir != plain || spindle != "M3" || !o.direction_forced.is_empty() {
                    labelled(&mut out, "   `-", &format!("direction: {dir} · {spindle}"), width);
                }
            }
            for note in &o.direction_forced {
                labelled(&mut out, "        ", note, width);
            }
            if let Some(holes) = &o.holes {
                out.push(format!("   `- {holes}"));
            }
            if !o.bed_holes.is_empty() {
                out.push(format!("   `- {}", bed_holes_text(&o.bed_holes)));
            }
            if let Some(reason) = &o.reason {
                labelled(&mut out, "   `-", &format!("why: {reason}"), width);
            }
            for note in &o.notes {
                labelled(&mut out, "   `-", note, width);
            }
        }
        out.push(String::new());
    }
    // **The tabs side A's program leaves standing**, under the table that names the row which
    // leaves them: what each one is, where round the wall it sits, and what removes it. A page that
    // only listed operations would send the operator home with the part still glued to the blank.
    if first {
        out.extend(tabs_text(sheet, &sheet.setup, width));
        // **Which program lets the part go** — the job-wide statement, on every page: a page that
        // listed this side's tabs and not the other side's release reads as one program.
        out.extend(release_text(sheet, width));
        // **The height this program promises, on the page.** Areas are what a table of operations
        // shows; height is what an operator judges a part by, and a sheet that printed neither the
        // promise nor where to read the reading left the one number that decides scrap to be inferred.
        out.push(String::new());
        out.extend(wrap(&residual_promise(sheet.residual.as_ref()), width));
        // And what the finer read found that the claim's own cell cannot call: on its own line, with
        // its count, its ground and its thickness, because one-cell spires are still marks on a part.
        let subcell = residual_subcell(sheet.residual.as_ref());
        if !subcell.is_empty() {
            out.extend(wrap(&subcell, width));
        }
    }
    // The index that turns a mid-cut recovery into a lookup: pause, jog Z up, MDI `goto N`,
    // resume. The numbers are read off the posted file itself (see `cam_post::model::resume_prefix`),
    // so the line the sheet names is the line the editor shows.
    if first && (!sheet.resume.is_empty() || !sheet.resume_note.is_empty()) {
        if !sheet.resume.is_empty() {
            out.push("RESUME POINTS  (pause · jog Z up · MDI `goto N` · resume)".to_string());
            out.push("-".repeat(width));
            out.push(format!("{:<8}{:<26}{:<8}{}", "LINE", "OPERATION", "TOOL", "WHAT RUNS FROM THERE"));
            for r in &sheet.resume {
                out.push(format!(
                    "{:<8}{:<26}{:<8}{}",
                    if r.line == 0 { "-".to_string() } else { r.line.to_string() },
                    r.op,
                    r.tool,
                    r.words
                ));
            }
            out.push(
                "Line numbers count from 1 at the file's first line, as a text editor shows them. After `goto`, \
                 check the tool in the spindle against the TOOL column before resuming."
                    .to_string(),
            );
        } else {
            out.push(sheet.resume_note.clone());
        }
    }
    // The depth and the clock in that footer are side A's program: on a B page they are the other
    // fixture's numbers, so the page's own footer (inside the side-B block below) carries B's.
    if first {
        out.push(String::new());
        out.push(thin.clone());
        out.push(format!(
            "DEEPEST Z {} mm below the top of the blank   ·   ESTIMATE {}",
            f3(sheet.min_z),
            sheet.clock.clone().unwrap_or_else(|| "-".to_string())
        ));
        // The clock above is a model of how the planner runs the program, not a measurement of the
        // machine, and the page says so under the number: which planner it assumed, where those two
        // numbers came from, and what plain length ÷ feed would have said. A footer that printed
        // only `ESTIMATE 30m 01s` would be claiming more than this app knows.
        if let Some(basis) = sheet.estimate_basis.as_deref().filter(|b| !b.is_empty()) {
            out.extend(wrap(basis, width));
        }
    }
    if !sheet.warnings.is_empty() {
        // A tool's own note is printed under its row; repeating it in the notes list would say
        // the same thing twice on a page an operator reads with a machine-running deadline.
        let tooled: Vec<&str> = sheet.tools.iter().flat_map(|t| t.notes.iter().map(String::as_str)).collect();
        let notes: Vec<&String> = sheet.warnings.iter().filter(|w| !tooled.iter().any(|n| n == *w)).collect();
        if !notes.is_empty() {
            out.push(String::new());
            out.push("NOTES".to_string());
            out.push("-".repeat(width));
            for w in notes {
                out.extend(wrap(&format!("- {w}"), width));
            }
        }
    }
    if let Some(check) = &sheet.check {
        out.extend(check_text(check, width));
    }
    // The second side, on its own page: it is a different fixture, and a page that mixed the two
    // programs would be read at the machine as one run.
    if let Some(side) = &sheet.second {
        out.push(String::new());
        // On a two-page sheet B gets its own banner, because it starts after page A. When B *is*
        // the sheet the header at the top already says `SIDE B OF 2`, and a second banner over it
        // would read as a page break that is not there.
        if first {
            out.push("~".repeat(width));
            out.push(format!("SIDE B  ·  TURN THE BLANK OVER  ·  {}", sheet.job));
            out.push("~".repeat(width));
        }
        for (i, step) in side.instructions.iter().enumerate() {
            out.extend(wrap(&format!("{}. {step}", i + 1), width));
        }
        out.push(String::new());
        out.push(format!(
            "Blank      {} × {} × {} mm, centre at ({}, {}) mm from the plate's front-left corner",
            f2(sheet.stock[0]),
            f2(sheet.stock[1]),
            f2(sheet.stock[2]),
            f2(side.blank_xy[0]),
            f2(side.blank_xy[1])
        ));
        out.push(format!(
            "Set down   corners ({}, {}) ({}, {}) ({}, {}) ({}, {}) mm on the plate",
            f2(side.corners[0][0]),
            f2(side.corners[0][1]),
            f2(side.corners[1][0]),
            f2(side.corners[1][1]),
            f2(side.corners[2][0]),
            f2(side.corners[2][1]),
            f2(side.corners[3][0]),
            f2(side.corners[3][1])
        ));
        // The flip sentence names the line in the plate's own frame, so it runs long enough to
        // wrap: a `Flip` row printed as one 200-column line is not read on paper.
        labelled(&mut out, "Flip", &side.flip, width);
        // **The block these numbers were measured from.** A side-B page that only says "blank
        // 160 × 160 × 26" leaves the operator free to believe the program is cut out of a fresh
        // plate: it is not, it is cut out of the plate side A finished, turned over.
        labelled(&mut out, "Starts from", &side.stock, width);
        if side.pins.is_empty() {
            out.push("Holding    clamps; nothing is pinned, so the zero below is the registration".to_string());
        } else {
            out.push(format!("Holding    pinned on `{}` and `{}`", side.pins[0], side.pins[1]));
        }
        out.push(String::new());
        if let Some(p) = &side.probe {
            probe_text(&mut out, p);
        } else {
            out.push("MANUAL — THE RE-ZERO IS YOURS: the software cannot touch this off, and nothing checks it".to_string());
        }
        labelled(&mut out, "Zero", &side.zero, width);
        labelled(&mut out, "Z", &side.z_note, width);
        // **The numbers to type, on the page the operator reads after the flip.** Side B is a new
        // fixture: the blank was turned over and re-clamped, so the zero is touched off again and
        // the offsets are this side's own. The page carried them in its JSON and in the printable
        // rendering, but not in the text page — the one that is printed and carried to the
        // machine — so it named the anchors and never gave the numbers for them.
        if !side.anchors.is_empty() {
            out.push(String::new());
            out.push("ZERO FROM THE ANCHORS ON THIS SIDE  (type these in the controller's zero entry)".to_string());
            out.push("-".repeat(width));
            for a in &side.anchors {
                labelled(&mut out, "    ", &a.words, width);
            }
        }
        if !side.warnings.is_empty() {
            for w in &side.warnings {
                labelled(&mut out, "!", w, width);
            }
        }
        out.push(String::new());
        // What side B's own program leaves standing: B's entries, on B's page, under its own
        // registration — the fixture the operator is standing at after the flip.
        let leaving_b = page_skips(sheet, 1);
        if !leaving_b.is_empty() {
            out.extend(skip_text(&leaving_b, width));
        }
        out.push("SIDE B OPERATIONS  (run order)".to_string());
        out.push("-".repeat(width));
        out.push(format!(
            "{:<3}{:<10}{:<6}{:<6}{:<10}{:<7}{:<7}{:<8}{:<10}{:<10}{:<8}{:<9}{}",
            "#", "OP", "TOOL", "FACE", "DEPTH mm", "RPM", "FEED", "PLUNGE", "STEPDOWN", "STEPOVER", "LEAVE", "TIME", "ID"
        ));
        for o in &side.operations {
            out.push(format!(
                "{:<3}{:<10}{:<6}{:<6}{:<10}{:<7}{:<7}{:<8}{:<10}{:<10}{:<8}{:<9}{}",
                o.order,
                o.op,
                format!("T{}", o.slot),
                o.face,
                f3(o.depth),
                f0(o.rpm),
                f0(o.feed),
                f0(o.plunge),
                f3(o.stepdown),
                f3(o.stepover),
                f3(o.stock_to_leave),
                o.clock,
                o.id
            ));
            if let Some(reason) = &o.reason {
                labelled(&mut out, "   `-", &format!("why: {reason}"), width);
            }
            for note in &o.notes {
                labelled(&mut out, "   `-", note, width);
            }
        }
        if !side.resume.is_empty() {
            out.push(String::new());
            out.push("SIDE B RESUME POINTS  (pause · jog Z up · MDI `goto N` · resume)".to_string());
            out.push("-".repeat(width));
            out.push(format!("{:<8}{:<26}{:<8}{}", "LINE", "OPERATION", "TOOL", "WHAT RUNS FROM THERE"));
            for r in &side.resume {
                out.push(format!(
                    "{:<8}{:<26}{:<8}{}",
                    if r.line == 0 { "-".to_string() } else { r.line.to_string() },
                    r.op,
                    r.tool,
                    r.words
                ));
            }
        }
        out.push(format!(
            "DEEPEST Z on side B {} mm below the top of the blank   ·   ESTIMATE {}",
            f3(side.deepest_z),
            side.clock.clone().unwrap_or_else(|| "-".to_string())
        ));
        // Side B's tabs, on side B's page: the second program's own hold, with what removes it.
        let before = out.len();
        out.extend(tabs_text(sheet, "B", width));
        if out.len() > before {
            out.pop();
        }
        out.extend(release_text(sheet, width));
    }
    // **What the cutting spends in air**, on the page the operator carries to the machine: a
    // number that lives only in a reply is a number nobody reads before he cuts.
    {
        let wanted: Vec<&crate::schema::cam_plan::CamPlanWasteView> = sheet
            .waste
            .iter()
            .filter(|w| w.setup == u64::from(!first))
            .filter(|w| !w.rows.is_empty())
            .collect();
        for w in wanted {
            out.push(String::new());
            out.push(format!(
                "WASTE  ·  {}  ·  program {}  ·  cut measured on {}",
                sheet.job,
                w.setup + 1,
                w.stock_from
            ));
            out.push("-".repeat(width));
            for line in wrap(&w.words, width) {
                out.push(line);
            }
            let mut rows: Vec<&crate::schema::cam_plan::CamPlanWasteRowView> = w.rows.iter().filter(|r| r.waste_mm > 1e-6).collect();
            rows.sort_by(|a, b| b.waste_seconds.total_cmp(&a.waste_seconds).then_with(|| a.id.cmp(&b.id)));
            if !rows.is_empty() {
                out.push(format!(
                    "{:<28}{:>10}{:>10}{:>8}{:>12}{:>12}{:>10}",
                    "OPERATION", "CUTTING m", "WASTE m", "WASTE %", "ALLOWANCE m", "VOID m", "WASTE MIN"
                ));
                for r in rows.iter().take(12) {
                    out.push(format!(
                        "{:<28}{:>10.2}{:>10.2}{:>8.1}{:>12.2}{:>12.2}{:>10.1}",
                        r.id,
                        r.cutting_mm / 1000.0,
                        r.waste_mm / 1000.0,
                        r.waste_pct,
                        r.allowance_mm / 1000.0,
                        r.void_mm / 1000.0,
                        r.waste_seconds / 60.0
                    ));
                }
                if rows.len() > 12 {
                    out.push(format!("… and {} more row(s), each in `cam.plan`'s `waste.rows`", rows.len() - 12));
                }
            }
        }
    }
    out
}

fn mount_text(t: &CamSheetToolView) -> String {
    let m = &t.flex;
    let basis = if m.basis == "measured" { "measured" } else { "estimated — confirm before cutting" };
    format!("Stickout {:?} mm ({basis}) · {} · core ratio {} · holder {} µm/N",
        m.stickout_mm, m.substrate, m.core_ratio, m.holder_compliance_um_per_n)
}

/// `S2`, or `—` when this machine has no collet change it honours for the shank.
///
/// The bore is not repeated: the table already prints the shank the collet grips, and the two are
/// equal by definition of the collet table. A shank whose collet the firmware drops (`S6` on
/// Community 2.2.0c) prints `—` and says why in the tool's own note.
fn collet_text(t: &CamSheetToolView) -> String {
    match t.collet {
        Some(i) => format!("S{i}"),
        None => "—".to_string(),
    }
}

/// The plate holes an operation drills, in the words an operator reads: `bed holes P3, C2, C9 ·
/// Ø5.500 · 8.000 mm deep` when they share a floor, and `bed holes P3 8.000 mm, C2 6.000 mm` when
/// they do not.
///
/// The ids are the profile's own, so the sheet names a hole the way the plate does — that is the
/// whole point of printing them.
fn bed_holes_text(holes: &[crate::schema::cam::CamBedHoleView]) -> String {
    let same = holes.windows(2).all(|w| (w[0].depth - w[1].depth).abs() < 1e-9);
    if same {
        let Some(first) = holes.first() else { return String::new() };
        format!(
            "bed holes {} · Ø{} · {} mm deep",
            holes.iter().map(|h| h.id.as_str()).collect::<Vec<_>>().join(", "),
            f3(first.bore),
            f3(first.depth)
        )
    } else {
        format!(
            "bed holes {}",
            holes.iter().map(|h| format!("{} {} mm", h.id, f3(h.depth))).collect::<Vec<_>>().join(", ")
        )
    }
}

/// The sheet as one self-contained A4 page, with print CSS.
///
/// The page carries the whole content model, not a summary of it: an operator printing this at the
/// machine gets the tool table and the operation list exactly as `cam.setup.sheet` reported them.
pub fn html_of(sheet: &CamSetupSheetView) -> String {
    let mut h = String::with_capacity(16 * 1024);
    // Whether this page is side A's: see `text_of`. A B-only page leaves out page A's zero, its
    // drawing, its probing routine, its operations table, its resume lines and its depth/clock,
    // and the side-B section below carries B's own.
    let first = sheet.setup != "B";
    h.push_str("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n");
    h.push_str("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n");
    h.push_str(&format!("<title>Setup sheet - {}</title>\n", esc(&sheet.job)));
    h.push_str(
        "<style>\n\
         @page { size: A4 portrait; margin: 14mm 12mm; }\n\
         * { box-sizing: border-box; }\n\
         body { margin: 0; padding: 10mm 8mm; font-family: -apple-system, 'Helvetica Neue', Arial, sans-serif; color: #141414; \
         font-size: 10.5pt; line-height: 1.35; background: #fff; }\n\
         header { display: flex; align-items: flex-end; justify-content: space-between; border-bottom: 2.5pt solid #141414; \
         padding-bottom: 3mm; margin-bottom: 4mm; }\n\
         h1 { font-size: 21pt; margin: 0; letter-spacing: -0.01em; }\n\
         .sub { font-size: 9pt; color: #555; text-align: right; }\n\
         h2 { font-size: 10pt; text-transform: uppercase; letter-spacing: .12em; color: #333; margin: 6mm 0 1.5mm; }\n\
         table { width: 100%; border-collapse: collapse; }\n\
         th, td { padding: 1.3mm 1.6mm; border-bottom: .4pt solid #d5d5d5; vertical-align: top; }\n\
         th { background: #efefef; font-size: 8pt; text-transform: uppercase; letter-spacing: .06em; text-align: left; white-space: nowrap; }\n\
         td { font-size: 9pt; }\n\
         td.nw { white-space: nowrap; }\n\
         /* The operations table: fixed layout with explicit column widths, the numbers on one
            row and the sentences under them. Without both, a 15-column table on A4 is 1 543 px
            wide and every row 300 px tall — the right third never reaches the paper. */
         table.ops { table-layout: fixed; }\n\
         table.ops th { font-size: 6.5pt; letter-spacing: .02em; white-space: normal; padding: .8mm .8mm; overflow-wrap: anywhere; }\n\
         table.ops td { font-size: 8.5pt; padding: .8mm .8mm; overflow-wrap: anywhere; }\n\
         table.ops tr.nums td { border-bottom: 0; }\n\
         table.ops tr.nums .dirword { white-space: nowrap; }\n\
         table.ops tr.notes td { padding-top: 0; padding-bottom: 1.5mm; }\n\
         table.ops tr.notes b { margin-right: 2mm; }\n\
         table.ops tr.notes .muted { margin-right: 2mm; }\n\
         table.ops tr.notes .tool-note { display: block; }\n\
         .kv td:first-child { width: 26mm; color: #555; font-size: 8.5pt; text-transform: uppercase; letter-spacing: .06em; }\n\
         .num { text-align: right; font-variant-numeric: tabular-nums; }\n\
         .tool-note { display: block; color: #7a4400; font-size: 8pt; margin-top: .6mm; }\n\
         .muted { color: #666; font-size: 8.5pt; }\n\
                  footer { margin-top: 6mm; padding-top: 2mm; border-top: .5pt solid #bbb; font-size: 8pt; color: #666; }\n\
         @media print { body { padding: 0; } thead { display: table-header-group; } tr { break-inside: avoid; } }\n\
         </style>\n</head>\n<body>\n",
    );
    // The air cut, before anything else on the page: a sheet that travels with the SD card has
    // to say the program on it cuts nothing, and in the program's own words.
    if let Some(air) = &sheet.air_cut {
        h.push_str(&format!(
            "<div style=\"border:1.2pt solid #141414; background:#ffe9a8; padding:2.5mm 3mm; margin-bottom:4mm; font-weight:700; font-size:12pt; letter-spacing:.02em\">{}</div>\n",
            esc(&cam_post::air_cut_banner(air.lift_mm))
        ));
        h.push_str(&format!("<p class=\"muted\" style=\"margin:-2mm 0 4mm\">{}</p>\n", esc(&lifted_check_line(air.lift_mm))));
    }
    // The program on the card was posted over a failed check: the page says so before anything
    // else, with the failures, because that is the most dangerous fact about the file. The
    // leftovers the job has accepted are printed beside it in a calmer box — they are a decision,
    // not a danger — with the operator's reason under each place.
    if let Some(o) = &sheet.post_override {
        if !o.accepted.is_empty() {
            h.push_str(&format!(
                "<div style=\"border:1.2pt solid #1c5a8a; background:#eef6fd; padding:2.5mm 3mm; margin-bottom:4mm\">\n\
                 <div style=\"font-weight:700; font-size:12pt; color:#1c5a8a; letter-spacing:.02em\">ACCEPTED LEFTOVER MATERIAL — `cam.verify` says {}, {} finding{} accepted as deliberate</div>\n\
                 <ul style=\"margin:1.5mm 0 0; padding-left:5mm; font-size:8.5pt\">\n",
                esc(&o.verdict),
                o.accepted.len(),
                if o.accepted.len() == 1 { "" } else { "s" }
            ));
            for a in &o.accepted {
                h.push_str(&format!(
                    "<li>{}<div class=\"muted\" style=\"margin-top:1mm\">accepted: {}</div></li>\n",
                    esc(&a.line),
                    esc(&a.reason)
                ));
            }
            h.push_str("</ul>\n</div>\n");
        }
        if o.forced {
            h.push_str(&format!(
                "<div style=\"border:1.2pt solid #8a1c1c; background:#fdeaea; padding:2.5mm 3mm; margin-bottom:4mm\">\n<div style=\"font-weight:700; font-size:12pt; color:#8a1c1c; letter-spacing:.02em\">POSTED OVER A FAILED CHECK — `cam.verify` says {}, {} failure{} posted over with `force: true`{}</div>\n<ul style=\"margin:1.5mm 0 0; padding-left:5mm; font-size:8.5pt\">\n",
                esc(&o.verdict),
                o.failure_count(),
                if o.failure_count() == 1 { "" } else { "s" },
                if o.lift_mm > 0.0 {
                    esc(&format!(", on the air cut (every Z word {} mm higher)", o.lift_mm))
                } else {
                    String::new()
                }
            ));
            for line in &o.failures {
                h.push_str(&format!("<li>{}</li>\n", esc(line)));
            }
            for line in &o.warnings {
                h.push_str(&format!("<li class=\"muted\">advisory: {}</li>\n", esc(line)));
            }
            h.push_str("</ul>\n</div>\n");
        }
    }
    h.push_str("<header>\n");
    let sub = if sheet.setup_count > 1 {
        format!("SETUP SHEET · SIDE {} OF {}", esc(&sheet.setup), sheet.setup_count)
    } else {
        "SETUP SHEET".to_string()
    };
    h.push_str(&format!("<div><div class=\"sub\">{sub}</div><h1>{}</h1></div>\n", esc(&sheet.job)));
    h.push_str(&format!(
        "<div class=\"sub\">{} · {} firmware<br>{} · blank {} × {} × {} mm</div>\n",
        esc(&sheet.machine_name),
        esc(&sheet.firmware),
        esc(&sheet.machine),
        f2(sheet.stock[0]),
        f2(sheet.stock[1]),
        f2(sheet.stock[2])
    ));
    h.push_str("</header>\n");

    // **What this program leaves standing**, first block of the page — see the text rendering.
    if first {
        let leaving = page_skips(sheet, 0);
        if !leaving.is_empty() {
            h.push_str(&skip_html(&leaving));
        }
    }

    h.push_str("<h2>Blank and work origin</h2>\n<table class=\"kv\">\n");
    kv(&mut h, "Material", &esc(&sheet.material));
    kv(&mut h, "Coolant", &esc(&compressor_text(sheet)));
    kv(&mut h, "Blank", &format!("{} × {} × {} mm", f2(sheet.stock[0]), f2(sheet.stock[1]), f2(sheet.stock[2])));
    kv(
        &mut h,
        "Part",
        &format!(
            "{} × {} × {} mm, at X {:+} · Y {:+} · Z {:+} in the blank",
            f2(sheet.part_size[0]),
            f2(sheet.part_size[1]),
            f2(sheet.part_size[2]),
            f2(sheet.part_offset[0]),
            f2(sheet.part_offset[1]),
            f2(sheet.part_offset[2])
        ),
    );
    kv(&mut h, "Allowance", &format!("{} mm above the part's top", f2(sheet.allowance)));
    kv(&mut h, "On the bed", &esc(&placement_text(sheet)));
    for a in &sheet.anchors {
        let which = if a.corner.is_empty() {
            format!("Anchor {}", a.id)
        } else {
            format!("Anchor {} · {}", a.id, a.corner)
        };
        kv(
            &mut h,
            &which,
            &format!(
                "<b>X Offset {}</b> · <b>Y Offset {}</b> mm — the bracket corner is at X {} Y {} mm on the plate; type these in the controller's zero entry",
                cam_post::emit::signed(a.offset[0]),
                cam_post::emit::signed(a.offset[1]),
                f2(a.on_plate[0]),
                f2(a.on_plate[1])
            ),
        );
    }
    kv(&mut h, "Work origin", &esc(&sheet.origin));
    for t in sheet.tools.iter().filter(|t| t.hand_loaded) {
        h.push_str(&format!(
            "<p><b>T{}</b> is hand-loaded and never measured: the Z zero above, set with T{} in the spindle, is the only \
             length the program has for it.</p>\n",
            t.slot, t.slot
        ));
    }
    kv(
        &mut h,
        "Clearance",
        &format!("safe Z {} mm · retract Z {} mm · park {} mm above the blank's top", f2(sheet.safe_z), f2(sheet.retract_z), f2(sheet.park_z)),
    );
    h.push_str("</table>\n");
    if !sheet.steps.is_empty() {
        h.push_str("<h2>Do this, in order</h2>\n<ol class=\"steps\">\n");
        for step in &sheet.steps {
            h.push_str(&format!("<li>{}</li>\n", esc(step)));
        }
        h.push_str("</ol>\n");
    }
    if first {
        h.push_str("<h2>Where zero is</h2>\n");
        h.push_str(&svg_of(&sheet.drawing));
        h.push_str(&format!("<p class=\"muted\">{} — drawn on the blank, X to the right and Y away from the operator</p>\n", esc(&sheet.origin)));
    }
    let probe_html = |h: &mut String, p: &CamProbeSheetView| {
        h.push_str("<h2>Probing</h2>\n<table class=\"kv\">\n");
        kv(h, "Probe", &esc(&p.probe));
        kv(h, "Finds", &esc(&p.label));
        kv(
            h,
            "Bound",
            &format!(
                "feed {} mm/min · at most {} mm a hit · {} mm clear of the face · tolerates the zero being {} mm out",
                f2(p.feed),
                f2(p.travel),
                f2(p.gap),
                f2(p.tolerance)
            ),
        );
        kv(h, "Sets zero", &format!("<code>{}</code>", esc(&p.zero_line)));
        h.push_str("</table>\n<ol class=\"steps\">\n");
        for step in &p.steps {
            h.push_str(&format!("<li>{}</li>\n", esc(step)));
        }
        h.push_str("</ol>\n<h3>If the routine stops</h3>\n<ul>\n");
        for line in &p.if_it_fails {
            h.push_str(&format!("<li>{}</li>\n", esc(line)));
        }
        h.push_str("</ul>\n");
    };
    if let Some(p) = sheet.probe.as_ref().filter(|_| first) {
        probe_html(&mut h, p);
    }
    if !sheet.keepouts.is_empty() {
        volumes_html(&mut h, "Keep-outs", "The tool must not enter these. Place the clamp inside the box, margin included.", &sheet.keepouts);
    }
    if !sheet.fixtures.is_empty() {
        volumes_html(&mut h, "Fixtures", "The solids that are really on the table. The check sweeps the whole tool — tip, flutes, shank, collet and holder — against these, and a move that enters one is refused at its line.", &sheet.fixtures);
    }
    if !sheet.loading.is_empty() {
        h.push_str("<h2>Load these first</h2>\n<p class=\"muted\">The program runs on these: put each cutter in the pocket named.</p>\n<table>\n<thead><tr><th>Slot</th><th>Tool</th><th>Ø mm</th><th>Type</th><th>What it is for</th></tr></thead>\n<tbody>\n");
                for l in &sheet.loading {
                    h.push_str(&format!(
                        "<tr><td><b>T{}</b></td><td>{}</td><td class=\"num\">{}</td><td>{}</td><td>{}</td></tr>\n",
                        l.slot,
                        esc(&l.name),
                        f3(l.diameter),
                        esc(&l.kind),
                        esc(&l.why)
                    ));
                }
        h.push_str("</tbody>\n</table>\n");
    }
    // **The cutter that is not in the rack**: see the text rendering for why this is its own
    // section. The HTML page is what most operators actually read off a tablet at the machine.
    let by_hand: Vec<&crate::schema::cam::CamSheetToolView> = sheet.tools.iter().filter(|t| t.hand_loaded).collect();
    if !by_hand.is_empty() {
        h.push_str("<h2>Hand-loaded · no ATC, no tool-length measurement</h2>\n");
        for t in by_hand {
            h.push_str(&format!(
                "<p><b>T{}</b> · {} · Ø{} · <b>{}</b><br>Fit it in the spindle yourself before the run and leave it there: \
                 the program posts no <code>M6</code> for it, so it never fetches, parks or measures this cutter. Set Z with \
                 this tool in the spindle, on the face the work origin names — <b>that zero is the only length the machine \
                 has for it</b>. There is no <code>G43</code> in this firmware: the <code>M6</code> is what drives the fixed setter.</p>\n",
                t.slot,
                esc(&t.kind),
                f3(t.diameter),
                esc(&t.name)
            ));
        }
        h.push_str("<p class=\"muted\">An air cut is still the first article: run the program in the air before it touches the blank.</p>\n");
    }
    // **Which cutters the changer fetches, and which the operator fits**, in the same words as the
    // text page: a number outside the rack is an `M6` stop, not a pocket.
    let hand_changes: Vec<&crate::schema::cam::CamSheetToolView> =
        sheet.tools.iter().filter(|t| t.manual_change && !t.hand_loaded).collect();
    if !hand_changes.is_empty() {
        h.push_str("<h2>Staging · what is in the rack, what you fit by hand</h2>\n");
        let rack: Vec<String> = sheet
            .tools
            .iter()
            .filter(|t| !t.hand_loaded && !t.manual_change)
            .map(|t| format!("T{}", t.slot))
            .collect();
        h.push_str("<table>\n<thead><tr><th>Where</th><th>Cutter</th><th>Ø mm</th><th>Flutes</th><th>Type</th></tr></thead>\n<tbody>\n");
        let rack_cell = if rack.is_empty() {
            "none — every cutter is a hand change".to_string()
        } else {
            rack.join(", ")
        };
        h.push_str(&format!(
            "<tr><td><b>rack-loaded</b></td><td>fetched by the changer, nothing to do</td><td></td><td></td><td>{}</td></tr>\n",
            esc(&rack_cell)
        ));
        for t in &hand_changes {
            h.push_str(&format!(
                "<tr><td><b>hand change T{}</b></td><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td><td>{}</td></tr>\n",
                t.slot,
                esc(&t.name),
                f3(t.diameter),
                t.flutes,
                esc(&t.kind)
            ));
        }
        h.push_str("</tbody>\n</table>\n");
        h.push_str("<p class=\"muted\">Stage the hand-change cutters beside the machine, not in a pocket: the program stops at each one's <code>M6</code> with the spindle parked at the change height, and carries on when you start it again. The rack keeps its own cutters throughout — nothing is taken out for a hand change.</p>\n");
    }
    // **The rack's presets, named as such.** The table's `RPM` column is a preset, not the
    // program — see the text rendering's note for why the distinction is worth a paragraph; and
    // a row whose program commands other figures shows the program's, bold, with the preset
    // named under the tool rather than hidden in the same cell.
    h.push_str("<h2>Tool table · presets</h2>\n");
    h.push_str("<p class=\"muted\">Each row is the rack's preset for the material — what the cutter is rated for, not necessarily what this program runs. The program commands the per-operation figures under <i>Operations</i>; where they differ, the row shows the program's figure in bold and the preset is named under the tool.</p>\n");
    h.push_str("<table>\n<thead><tr>");
    for head in ["Slot", "Tool", "Type", "Ø mm", "Shank", "Collet", "RPM", "Feed", "Plunge", "Stepdown", "Stepover"] {
        h.push_str(&format!("<th>{head}</th>"));
    }
    h.push_str("</tr></thead>\n<tbody>\n");
    for t in &sheet.tools {
        h.push_str("<tr>");
        h.push_str(&format!("<td><b>T{}</b></td>", t.slot));
        h.push_str(&format!("<td>{}", esc(&t.name)));
        h.push_str(&format!("<span class=\"tool-note\">{}</span>", esc(&mount_text(t))));
        if let Some(lib) = &t.library {
            let preset = t.material.as_deref().map(|m| format!(" · {m}")).unwrap_or_default();
            h.push_str(&format!("<span class=\"tool-note\">{}{}</span>", esc(lib), esc(&preset)));
        }
        // What the program runs, under the tool: the row above is the preset, and one glance at
        // the numbers must land on the figure the file commands.
        if let Some(p) = &t.program {
            h.push_str(&format!("<span class=\"tool-note\">! {}</span>", esc(&p.words)));
        }
        for note in &t.notes {
            h.push_str(&format!("<span class=\"tool-note\">! {}</span>", esc(note)));
        }
        h.push_str("</td>");
        h.push_str(&format!("<td>{}</td>", esc(&t.kind)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(t.diameter)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(t.shank)));
        h.push_str(&format!("<td class=\"nw\">{}</td>", collet_text(t)));
        // Three cells that are the program's when it overrides the preset, and the preset's when
        // it does not: either way this is the number an operator dials.
        h.push_str(&format!(
            "<td class=\"num\">{}</td>",
            match &t.program {
                Some(p) => format!("<b>{}</b>", esc(&p.rpm)),
                None => f0(t.rpm),
            }
        ));
        h.push_str(&format!(
            "<td class=\"num\">{}</td>",
            match &t.program {
                Some(p) => format!("<b>{}</b>", esc(&p.feed)),
                None => f0(t.feed),
            }
        ));
        h.push_str(&format!(
            "<td class=\"num\">{}</td>",
            match &t.program {
                Some(p) => format!("<b>{}</b>", esc(&p.plunge)),
                None => f0(t.plunge),
            }
        ));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(t.stepdown)));
        h.push_str(&format!("<td class=\"num\">{}</td>", f3(t.stepover)));
        h.push_str("</tr>\n");
    }
    h.push_str("</tbody>\n</table>\n");

    if first {
        h.push_str("<h2>Operations, in run order</h2>\n");
        ops_table(&mut h, &sheet.operations);
        h.push_str(&tabs_html(sheet, &sheet.setup));
        h.push_str(&release_html(sheet));
        h.push_str(&format!(
            "<p class=\"muted\"><b>Residual:</b> {}</p>\n",
            esc(&residual_promise(sheet.residual.as_ref()).replacen("RESIDUAL  ", "", 1))
        ));
        let subcell = residual_subcell(sheet.residual.as_ref());
        if !subcell.is_empty() {
            h.push_str(&format!(
                "<p class=\"muted\"><b>Sub-cell:</b> {}</p>\n",
                esc(&subcell.replacen("SUB-CELL  ", "", 1))
            ));
        }
    }

    // The recovery index, right after the operations it indexes: the line to `goto` and what runs
    // from it. Present whenever the program was rendered, so a one-operation file gets one row.
    if first && !sheet.resume.is_empty() {
        h.push_str("<h2>Resume points</h2>\n<p class=\"muted\">Pause · jog Z up · MDI <code>goto N</code> · resume. Line numbers count from 1 at the file's first line, as a text editor shows them; check the tool in the spindle against the TOOL column before resuming.</p>\n<table>\n<thead><tr><th>Line</th><th>Operation</th><th>Tool</th></tr></thead>\n<tbody>\n");
        for r in &sheet.resume {
            h.push_str(&format!(
                "<tr><td class=\"num\"><b>{}</b></td><td>{}</td><td class=\"nw\">{}</td></tr>\n",
                if r.line == 0 { "-".to_string() } else { r.line.to_string() },
                esc(&r.op),
                esc(&r.tool)
            ));
        }
        h.push_str("</tbody>\n</table>\n");
    } else if first && !sheet.resume_note.is_empty() {
        h.push_str(&format!("<p class=\"muted\">{}</p>\n", esc(&sheet.resume_note)));
    }

    if !sheet.warnings.is_empty() {
        let tooled: Vec<&str> = sheet.tools.iter().flat_map(|t| t.notes.iter().map(String::as_str)).collect();
        let notes: Vec<&String> = sheet.warnings.iter().filter(|w| !tooled.iter().any(|n| n == *w)).collect();
        if !notes.is_empty() {
            h.push_str("<h2>Notes</h2>\n<ul>\n");
            for w in notes {
                h.push_str(&format!("<li>{}</li>\n", esc(w)));
            }
            h.push_str("</ul>\n");
        }
    }
    if let Some(check) = &sheet.check {
        // Two lists, two words: FAIL stops the file going to the machine, WARN does not.
        h.push_str(&check_html(check));
    }
    if first {
        h.push_str(&format!(
            "<footer>Deepest Z {} mm below the top of the blank · estimate {} · planned by SolidCraft for {} ({})</footer>\n",
            f3(sheet.min_z),
            sheet.clock.clone().unwrap_or_else(|| "-".to_string()),
            esc(&sheet.machine),
            esc(&sheet.firmware)
        ));
        // The clock in that footer is a model of how the planner runs the program, and the page says
        // so under it: which planner it assumed, where those two numbers came from, and what plain
        // length ÷ feed would have said. A printed sheet that gave only `estimate 30m 01s` would be
        // claiming a measurement this app never made.
        if let Some(basis) = sheet.estimate_basis.as_deref().filter(|b| !b.is_empty()) {
            h.push_str(&format!("<p class=\"sub\">{}</p>\n", esc(basis)));
        }
    }
    // Side B's page. It starts a page of its own because it is a different fixture: the blank has
    // been turned over between the two programs.
    if let Some(side) = &sheet.second {
        // On a two-page sheet B starts a page of its own. When B *is* the sheet there is nothing
        // before it to break away from.
        if first {
            h.push_str("<section style=\"break-before: page; page-break-before: always; margin-top: 8mm\">\n");
        } else {
            h.push_str("<section style=\"margin-top: 8mm\">\n");
        }
        if first {
            h.push_str(&format!("<header><div><div class=\"sub\">SETUP SHEET · SIDE B</div><h1>Turn the blank over</h1></div>\n<div class=\"sub\">{} · {}</div></header>\n", esc(&sheet.job), esc(&side.flip)));
        }
        h.push_str("<h2>Do this, in order</h2>\n<ol>\n");
        for step in &side.instructions {
            h.push_str(&format!("<li>{}</li>\n", esc(step)));
        }
        h.push_str("</ol>\n");
        if let Some(p) = &side.probe {
            probe_html(&mut h, p);
        } else {
            h.push_str(&format!(
                "<div style=\"border:1.2pt solid #141414; background:#ffe9a8; padding:2.5mm 3mm; margin:2mm 0 4mm; font-weight:700; font-size:11pt\">MANUAL RE-ZERO — the software cannot do this, and nothing here checks it: {}</div>\n",
                esc(&side.zero)
            ));
        }
        h.push_str("<h2>Where the blank goes</h2>\n<table class=\"kv\">\n");
        kv(&mut h, "Starts from", &esc(&side.stock));
        kv(
            &mut h,
            "Blank centre",
            &format!("({}, {}) mm from the plate's front-left corner", f2(side.blank_xy[0]), f2(side.blank_xy[1])),
        );
        kv(
            &mut h,
            "Corners",
            &format!(
                "({}, {}) · ({}, {}) · ({}, {}) · ({}, {}) mm on the plate",
                f2(side.corners[0][0]),
                f2(side.corners[0][1]),
                f2(side.corners[1][0]),
                f2(side.corners[1][1]),
                f2(side.corners[2][0]),
                f2(side.corners[2][1]),
                f2(side.corners[3][0]),
                f2(side.corners[3][1])
            ),
        );
        kv(&mut h, "X0 Y0", &esc(&side.zero));
        for a in &side.anchors {
            let which = if a.corner.is_empty() {
                format!("Anchor {} · this setup", a.id)
            } else {
                format!("Anchor {} · {}", a.id, a.corner)
            };
            kv(
                &mut h,
                &which,
                &format!(
                    "<b>X Offset {}</b> · <b>Y Offset {}</b> mm — the bracket corner is at X {} Y {} mm on the plate",
                    cam_post::emit::signed(a.offset[0]),
                    cam_post::emit::signed(a.offset[1]),
                    f2(a.on_plate[0]),
                    f2(a.on_plate[1])
                ),
            );
        }
        kv(&mut h, "Holding", &if side.pins.is_empty() { "clamps".to_string() } else { format!("pinned on `{}` and `{}`", side.pins[0], side.pins[1]) });
        kv(&mut h, "Z0", &esc(&side.z_note));
        h.push_str("</table>\n");
        if !side.warnings.is_empty() {
            h.push_str("<h2>Notes</h2>\n<ul>\n");
            for w in &side.warnings {
                h.push_str(&format!("<li>{}</li>\n", esc(w)));
            }
            h.push_str("</ul>\n");
        }
        // What side B's own program leaves standing, on B's own page — see the text rendering.
        let leaving_b = page_skips(sheet, 1);
        if !leaving_b.is_empty() {
            h.push_str(&skip_html(&leaving_b));
        }
        h.push_str("<h2>Side B operations, in run order</h2>\n");
        ops_table(&mut h, &side.operations);
        if !side.resume.is_empty() {
            h.push_str("<h2>Side B resume points</h2>\n<table>\n<thead><tr><th>Line</th><th>Operation</th><th>Tool</th></tr></thead>\n<tbody>\n");
            for r in &side.resume {
                h.push_str(&format!(
                    "<tr><td class=\"num\"><b>{}</b></td><td>{}</td><td class=\"nw\">{}</td></tr>\n",
                    if r.line == 0 { "-".to_string() } else { r.line.to_string() },
                    esc(&r.op),
                    esc(&r.tool)
                ));
            }
            h.push_str("</tbody>\n</table>\n");
        }
        h.push_str(&format!(
            "<footer>Side B deepest Z {} mm below the top of the blank · estimate {}</footer>\n",
            f3(side.deepest_z),
            esc(&side.clock.clone().unwrap_or_else(|| "-".to_string()))
        ));
        h.push_str(&tabs_html(sheet, "B"));
        h.push_str(&release_html(sheet));
        h.push_str("</section>\n");
    }
    h.push_str("</body>\n</html>\n");
    h
}

fn kv(h: &mut String, key: &str, value: &str) {
    h.push_str(&format!("<tr><td>{}</td><td>{value}</td></tr>\n", esc(key)));
}

/// The part and its zero, as an SVG the page can print: the blank's outline, the machined face's
/// boundary with its holes cut out of it, and the zero point with its X and Y axes.
///
/// Every number is millimetres in the blank's own frame, and Y is drawn away from the operator (up
/// the page), so the picture is the blank as they will clamp it. It is a diagram, not a projection:
/// the face's own plane is drawn flat, which is what a 2.5D job's operator reads.
fn svg_of(d: &CamSheetDrawing) -> String {
    let (w, h) = (d.size[0].max(1.0), d.size[1].max(1.0));
    let m = (w.max(h) * 0.10).clamp(4.0, 14.0);
    let (vw, vh) = (w + 2.0 * m, h + 2.0 * m);
    // Blank frame -> page: X to the right, and Y away from the operator (up the page).
    let px = |x: f64| x + m;
    let py = |y: f64| vh - (y + m);
    let mut s = String::with_capacity(2048);
    s.push_str(&format!(
        "<svg viewBox=\"0 0 {vw:.2} {vh:.2}\" width=\"100%\" height=\"auto\" style=\"max-height:70mm;max-width:100%;display:block;margin:0 auto\" xmlns=\"http://www.w3.org/2000/svg\" role=\"img\" aria-label=\"the blank with its work zero\">\n"
    ));
    // The blank itself: a thin outline, because the page is already white.
    s.push_str(&format!(
        "<rect x=\"{:.3}\" y=\"{:.3}\" width=\"{w:.3}\" height=\"{h:.3}\" fill=\"#f6f6f4\" stroke=\"#9a9a94\" stroke-width=\"{:.3}\"/>\n",
        px(0.0),
        py(h),
        (w.max(h) * 0.004).max(0.15)
    ));
    // The machined face, its holes cut out of it (even-odd), so a hole is a hole.
    if !d.loops.is_empty() {
        let mut path = String::from("M");
        for (i, l) in d.loops.iter().enumerate() {
            for (j, p) in l.iter().enumerate() {
                if j == 0 {
                    if i > 0 {
                        path.push_str(" M");
                    }
                    let _ = std::fmt::Write::write_fmt(&mut path, format_args!("{:.3} {:.3}", px(p[0]), py(p[1])));
                } else {
                    let _ = std::fmt::Write::write_fmt(&mut path, format_args!(" L{:.3} {:.3}", px(p[0]), py(p[1])));
                }
            }
            path.push_str(" Z");
        }
        s.push_str(&format!("<path d=\"{path}\" fill=\"#dfe4ea\" fill-rule=\"evenodd\" stroke=\"#5a6472\" stroke-width=\"{:.3}\"/>\n", (w.max(h) * 0.003).max(0.12)));
    }
    // The zero: a ring where it is, and the two axes an operator lines the part up with.
    let (zx, zy) = (px(d.zero[0]), py(d.zero[1]));
    let arm = (w.min(h) * 0.18).clamp(3.0, 14.0);
    let ring = (w.max(h) * 0.012).clamp(0.5, 2.0);
    let stroke = (w.max(h) * 0.006).clamp(0.25, 0.9);
    for (dx, dy, letter) in [(1.0, 0.0, "X"), (0.0, -1.0, "Y")] {
        let (tx, ty) = (zx + dx * arm, zy + dy * arm);
        s.push_str(&format!(
            "<line x1=\"{zx:.3}\" y1=\"{zy:.3}\" x2=\"{tx:.3}\" y2=\"{ty:.3}\" stroke=\"#c62f2f\" stroke-width=\"{stroke:.3}\"/>\n"
        ));
        // A solid arrowhead, 12 % of the arm long and 6 % wide either side.
        let (nx, ny) = (-dy, dx);
        let head = arm * 0.12;
        let half = arm * 0.055;
        s.push_str(&format!(
            "<polygon points=\"{tx:.3},{ty:.3} {:.3},{:.3} {:.3},{:.3}\" fill=\"#c62f2f\"/>\n",
            tx - dx * head + nx * half,
            ty - dy * head + ny * half,
            tx - dx * head - nx * half,
            ty - dy * head - ny * half
        ));
        s.push_str(&format!(
            "<text x=\"{:.3}\" y=\"{:.3}\" font-family=\"Helvetica,Arial,sans-serif\" font-size=\"{:.3}\" font-weight=\"700\" fill=\"#c62f2f\" text-anchor=\"middle\" dominant-baseline=\"middle\">{letter}</text>\n",
            tx + dx * head * 1.6,
            ty + dy * head * 1.6,
            (arm * 0.28).max(2.0)
        ));
    }
    s.push_str(&format!(
        "<circle cx=\"{zx:.3}\" cy=\"{zy:.3}\" r=\"{ring:.3}\" fill=\"none\" stroke=\"#c62f2f\" stroke-width=\"{:.3}\"/>\n",
        stroke * 1.4
    ));
    s.push_str(&format!(
        "<circle cx=\"{zx:.3}\" cy=\"{zy:.3}\" r=\"{:.3}\" fill=\"#c62f2f\"/>\n",
        (stroke * 1.1).max(0.3)
    ));
    // The words, on the picture: the same sentence the header carries.
    s.push_str(&format!(
        "<text x=\"{zx:.3}\" y=\"{:.3}\" font-family=\"Helvetica,Arial,sans-serif\" font-size=\"{:.3}\" fill=\"#141414\" text-anchor=\"middle\">zero {}</text>\n",
        (zy + arm * 0.55).min(vh - m * 0.3),
        (w.max(h) * 0.045).clamp(1.6, 4.5),
        esc(&d.label)
    ));
    s.push_str("</svg>\n");
    s
}

/// Text safe for an HTML body or attribute.
fn esc(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            _ => out.push(c),
        }
    }
    out
}

/// A label and its text, the label in the sheet's 11-column gutter and every continuation line
/// indented under it, so a wrapped sentence still reads as one value.
fn labelled(out: &mut Vec<String>, label: &str, text: &str, width: usize) {
    // At least one space between the label and its text: a label exactly as wide as the gutter
    // (`Starts from`, eleven characters) ran into the sentence it names — "Starts fromsetup a's
    // cut stock" — on the one page where the operator reads which block the depths are measured
    // from.
    let gutter_width = 11.max(label.chars().count() + 1);
    let gutter = format!("{label:<gutter_width$}");
    let body_width = width.saturating_sub(gutter.chars().count()).max(20);
    for (i, line) in wrap(text, body_width).into_iter().enumerate() {
        if i == 0 {
            out.push(format!("{gutter}{line}"));
        } else {
            out.push(format!("{}{line}", " ".repeat(gutter.chars().count())));
        }
    }
}

/// Wrap a line at `width` columns, breaking on spaces.
fn wrap(text: &str, width: usize) -> Vec<String> {
    let mut out = Vec::new();
    let mut line = String::new();
    for word in text.split_whitespace() {
        if !line.is_empty() && line.chars().count() + 1 + word.chars().count() > width {
            out.push(std::mem::take(&mut line));
        }
        if !line.is_empty() {
            line.push(' ');
        }
        line.push_str(word);
    }
    if !line.is_empty() {
        out.push(line);
    }
    out
}

fn f0(v: f64) -> String {
    format!("{v:.0}")
}

fn f2(v: f64) -> String {
    format!("{v:.2}")
}

fn f3(v: f64) -> String {
    format!("{v:.3}")
}

/// The skips one page of the sheet prints.
///
/// A skip is a statement about **one program** (`CamPlanSkipView::setup`), so each page prints the
/// entries of the operations it lists — the same split `sheet_of` takes for the operations table.
/// `side` 0 is the page headed with the job's first setup: everything when the job has no second
/// page at all (one setup), and everything that is not side B's when it has. `side` 1 is the page
/// after the flip, which carries side B's entries under its own registration rather than above it.
fn page_skips(sheet: &CamSetupSheetView, side: u64) -> Vec<&crate::schema::cam_plan::CamPlanSkipView> {
    let two_pages = sheet.second.is_some();
    sheet
        .skipped
        .iter()
        .filter(|s| if side == 0 { !two_pages || s.setup != 1 } else { s.setup == 1 })
        .collect()
}

/// **The numbers behind one refusal**, as one line: which face, how much area it leaves standing
/// and how far below the top of the blank it sits.
///
/// The plan reports these as fields (`CamPlanSkipView::face`, `area_mm2`, `depth_mm`), so a page
/// that printed only the prose would be a second, drifting spelling of them. Each is printed only
/// when the plan measured it — a hole with no bit names no area — and a skip written before the
/// fields existed prints no line at all, exactly as it printed before.
fn station_line(s: &crate::schema::cam_plan::CamPlanSkipView) -> String {
    let mut bits: Vec<String> = Vec::new();
    if let Some(face) = s.face {
        bits.push(format!("face {face}"));
    }
    if let Some(area) = s.area_mm2 {
        bits.push(format!("{area:.2} mm² standing"));
    }
    if let Some(depth) = s.depth_mm {
        bits.push(format!("{depth:.2} mm below the top of the blank"));
    }
    bits.join(", ")
}

/// The sentence over the block, in both renderings: what a reader must do with the list.
///
/// It says the material is still on the part when the program ends — not that the program failed —
/// because the list is the operator's accepted trade as often as it is a refusal, and a page that
/// editorialised would be arguing with the plan on the shop wall.
fn skipped_lead(count: usize) -> String {
    format!(
        "This program does not cut the whole part. The plan that built it named {count} feature{} it cannot cut, \
         and that material is still standing where the part is when the program ends — in the words `cam.job` \
         reports them, entry for entry. Each entry says how high the material stands, in millimetres: the \
         height, not only the area, is what decides whether a mark can be dressed off or a face is scrap. \
         Every row of the plan also promises no ridge taller than {:.2} mm between its own passes, and its \
         measured reading is `cam.plan`'s `ops[].coverage`.",
        if count == 1 { "" } else { "s" },
        crate::cmd::cam_coverage::RESIDUAL_TOL_MM
    )
}

/// **What the program leaves standing**, as its own block on the printed page.
///
/// One entry per skip: the feature as the planner points at it (*the Ø3.400 hole at (43.09, 55.85)*,
/// *a level of the part 14.554 mm below the top of the blank … which keeps 166.686 mm² standing*) and
/// the sentence under it that says why nothing cuts it. Both are `cam.job`'s own words, copied and
/// never paraphrased, so the page beside the Toolpaths panel cannot describe the same program two
/// ways. The list is printed whole, never counted or cut: the entry an operator needs is the one a
/// limit would drop.
///
/// The level's depth (`CamPlanSkipView::depth_mm`) is not printed a second time — a level's feature
/// already says how far down it sits, and a page that repeated the number in its own words would be
/// a second spelling of it that could drift. The number stays in the reply for a reader that joins
/// on it.
fn skip_text(list: &[&crate::schema::cam_plan::CamPlanSkipView], width: usize) -> Vec<String> {
    let mut out = vec![
        String::new(),
        "WHAT THIS PROGRAM LEAVES STANDING".to_string(),
        "-".repeat(width),
    ];
    out.extend(wrap(&skipped_lead(list.len()), width));
    for s in list {
        // The feature on its own bullet, the planner's reason indented under it and hanging so a
        // wrapped sentence still reads as one reason. Both are `cam.job`'s strings: the page picks
        // the indentation, never the words.
        for (i, line) in wrap(&s.feature, width.saturating_sub(4).max(20)).into_iter().enumerate() {
            out.push(format!("{}{line}", if i == 0 { "  · " } else { "    " }));
        }
        let lead = "    why: ";
        for (i, line) in wrap(&s.why, width.saturating_sub(lead.len()).max(20)).into_iter().enumerate() {
            out.push(format!("{}{line}", if i == 0 { lead } else { "         " }));
        }
        // **The refusal's own numbers.** The feature sentence carries the same facts in the
        // planner's prose; this line states them as fields, so the page can be checked against the
        // part in the vice (face number, area standing, height) without reading a sentence.
        let station = station_line(s);
        if !station.is_empty() {
            for (i, line) in wrap(&station, width.saturating_sub(lead.len()).max(20)).into_iter().enumerate() {
                out.push(format!("{}{line}", if i == 0 { "    at: " } else { "        " }));
            }
        }
    }
    // A blank line under the block: the page's next section starts where it always does.
    out.push(String::new());
    out
}

/// The same block for the printable page: the same heading, the same sentence, the same words.
fn skip_html(list: &[&crate::schema::cam_plan::CamPlanSkipView]) -> String {
    let mut h = String::from("<h2>What this program leaves standing</h2>\n");
    h.push_str(&format!("<p class=\"muted\">{}</p>\n", esc(&skipped_lead(list.len()))));
    h.push_str("<table>\n<thead><tr><th>Feature</th><th>Why it is not in the program</th></tr></thead>\n<tbody>\n");
    for s in list {
        let station = station_line(s);
        let measured = if station.is_empty() { String::new() } else { format!("<br><i>{}</i>", esc(&station)) };
        h.push_str(&format!(
            "<tr><td><b>{}</b></td><td>{}{}</td></tr>\n",
            esc(&s.feature),
            esc(&s.why),
            measured
        ));
    }
    h.push_str("</tbody>\n</table>\n");
    h
}

/// The check's section of the printed page: two lists, two words, because a failure stops the
/// file going to the machine and a warning does not.
///
/// A page is read standing at the machine, so each list shows the first [`SHOWN`] findings and
/// counts the rest: twenty-four identical gouge lines on one move's neighbours would push the
/// tool table off the page and say nothing more than the first one did.
fn check_text(check: &CamSheetCheckView, width: usize) -> Vec<String> {
    let mut out = vec![
        String::new(),
        format!("PROGRAM CHECK  ·  verdict {}", check.verdict),
        "-".repeat(width),
    ];
    // **Which program.** A verdict is about one file; when the file is an air cut the page says so
    // here too, in the numbers, so nobody reads a clean `OK` as a pass on the program that cuts.
    if check.lift_mm > 0.0 {
        out.extend(wrap(
            &format!(
                "judged as the air cut: the moves at the Z the file commands, every one {} mm above the cutting \
                 program's. A finding about Z is answered by the lift; a clamp standing at those heights is not.",
                check.lift_mm
            ),
            width,
        ));
    }
    if check.failures.is_empty() && check.warnings.is_empty() {
        out.push("no failure and no warning: every check this build has ran and found nothing".to_string());
    }
    for (label, rows) in [("FAIL", &check.failures), ("WARN", &check.warnings)] {
        for f in rows.iter().take(SHOWN) {
            out.extend(wrap(&format!("{label} {f}"), width));
        }
        if rows.len() > SHOWN {
            out.extend(wrap(
                &format!("… and {} more {label} finding(s), each one listed by `cam.verify`", rows.len() - SHOWN),
                width,
            ));
        }
    }
    out.push(format!(
        "{} failure(s) — each one stops a post — and {} warning(s), which do not",
        check.failures.len(),
        check.warnings.len()
    ));
    out
}

/// The most findings of one list a page prints; the count under the list is the whole number.
const SHOWN: usize = 8;

/// The same section for the printable page: the same two words, and the same order.
fn check_html(check: &CamSheetCheckView) -> String {
    let mut h = String::from("<h2>Program check</h2>\n");
    h.push_str(&format!(
        "<p class=\"muted\">cam.verify · verdict <b>{}</b> · {} failure(s), each one stops a post · {} warning(s), which do not</p>\n",
        esc(&check.verdict),
        check.failures.len(),
        check.warnings.len()
    ));
    // Which program, in the numbers: the same sentence the text page prints.
    if check.lift_mm > 0.0 {
        h.push_str(&format!(
            "<p class=\"muted\">judged as the <b>air cut</b>: the moves at the Z the file commands, every one {} mm above the cutting program's. A finding about Z is answered by the lift; a clamp standing at those heights is not.</p>\n",
            check.lift_mm
        ));
    }
    for (label, rows) in [("FAIL", &check.failures), ("WARN", &check.warnings)] {
        if rows.is_empty() {
            continue;
        }
        h.push_str("<table>\n<thead><tr><th>Check</th><th>Finding</th></tr></thead>\n<tbody>\n");
        for row in rows.iter().take(SHOWN) {
            h.push_str(&format!("<tr><td class=\"nw\"><b>{label}</b></td><td>{}</td></tr>\n", esc(row)));
        }
        if rows.len() > SHOWN {
            h.push_str(&format!(
                "<tr><td class=\"nw\">…</td><td>and {} more {label} finding(s), each one listed by <code>cam.verify</code></td></tr>\n",
                rows.len() - SHOWN
            ));
        }
        h.push_str("</tbody>\n</table>\n");
    }
    h
}

#[cfg(test)]
mod check_tests {
    use super::*;

    fn view(verdict: &str, failures: &[&str], warnings: &[&str]) -> CamSheetCheckView {
        CamSheetCheckView {
            verdict: verdict.to_string(),
            lift_mm: 0.0,
            failures: failures.iter().map(|s| s.to_string()).collect(),
            warnings: warnings.iter().map(|s| s.to_string()).collect(),
        }
    }

    /// Two lists under two words: the page an operator reads at the machine cannot leave them to
    /// be told apart by the wording of a sentence.
    #[test]
    fn the_pages_check_section_separates_what_stops_a_post_from_what_does_not() {
        let check = view("COLLISION", &["collision · pocket-1 · move 118 · at (1.00, 2.00, -6.20)"], &["chipload · pocket-1 · move 0 · at (0.00, 0.00, 10.00)"]);
        let text = check_text(&check, 80).join("\n");
        assert!(text.contains("verdict COLLISION"), "{text}");
        assert!(text.contains("FAIL collision · pocket-1 · move 118"), "{text}");
        assert!(text.contains("WARN chipload · pocket-1 · move 0"), "{text}");
        assert!(text.contains("1 failure(s) — each one stops a post — and 1 warning(s)"), "{text}");
        let html = check_html(&check);
        assert!(html.contains("<b>FAIL</b>") && html.contains("<b>WARN</b>"), "{html}");
        assert!(html.contains("verdict <b>COLLISION</b>"), "{html}");

        // A long list is cut at the page's own limit and counted, not printed whole: the reply
        // carries every finding, the page carries the first few and the number.
        let many: Vec<String> = (0..14).map(|i| format!("gouge · pocket-1 · move {i} · at (0.00, 0.00, -6.00)")).collect();
        let long = view("GOUGE", &many.iter().map(String::as_str).collect::<Vec<_>>(), &[]);
        let text = check_text(&long, 80).join("\n");
        assert!(text.contains("FAIL gouge · pocket-1 · move 7"), "eight shown: {text}");
        assert!(!text.contains("move 8 "), "the ninth is not: {text}");
        assert!(text.contains("and 6 more FAIL finding(s)"), "{text}");
        assert!(text.contains("14 failure(s)"), "the count is the whole number: {text}");
        assert!(check_html(&long).contains("and 6 more FAIL finding(s)"));

        // A check that found nothing says so, rather than printing an empty table.
        let clean = view("OK", &[], &[]);
        let text = check_text(&clean, 80).join("\n");
        assert!(text.contains("no failure and no warning"), "{text}");
        assert!(text.contains("0 failure(s)"), "{text}");
        let html = check_html(&clean);
        assert!(!html.contains("<table>"), "an empty table is not a table: {html}");
    }

    /// **The RESIDUAL line prints the breach beside the promise.** A page that stated the promise
    /// and stayed quiet about the four rows of its own program that break it taught the operator to
    /// believe neither the number nor the list; the leaking ids and their heights are printed in the
    /// same sentence, and a program whose rows all kept it says so instead of nothing.
    #[test]
    fn the_residual_line_names_the_rows_that_break_the_promise() {
        let leaky = CamSheetResidualView {
            tolerance_mm: 0.05,
            rows_measured: 37,
            rows_leaking: 2,
            worst_mm: 4.39,
            leaking: vec![
                CamSheetResidualRowView { id: "plan-21-pocket".to_string(), worst_mm: 4.39, limitation_mm: 0.0 },
                CamSheetResidualRowView { id: "plan-4-pocket".to_string(), worst_mm: 1.10, limitation_mm: 0.0 },
            ],
            ..Default::default()
        };
        let line = residual_promise(Some(&leaky));
        assert!(line.starts_with("RESIDUAL"), "{line}");
        assert!(line.contains("2 of the 37 rows measured do not keep that promise"), "{line}");
        assert!(line.contains("plan-21-pocket (4.39 mm)") && line.contains("plan-4-pocket (1.10 mm)"), "{line}");
        assert!(line.contains("tallest material left is 4.39 mm"), "{line}");

        let clean = CamSheetResidualView {
            tolerance_mm: 0.05,
            rows_measured: 37,
            rows_leaking: 0,
            worst_mm: 0.041,
            leaking: Vec::new(),
            ..Default::default()
        };
        let line = residual_promise(Some(&clean));
        assert!(line.contains("All 37 measured rows keep it"), "{line}");
        assert!(line.contains("0.04 mm"), "{line}");

        // A job no plan has measured prints the promise alone: no zero it did not earn.
        let unmeasured = residual_promise(None);
        assert!(unmeasured.contains("no ridge taller than 0.05 mm"), "{unmeasured}");
        assert!(!unmeasured.contains("rows measured"), "{unmeasured}");
    }

    /// **The sub-cell metric is printed, not deleted.** When a row's claim is judged at the plan
    /// map's cell, the places a finer read sees are still reported — count, ground and thickness, on
    /// their own line — so coarsening the ruler never reads as a clean cut. A program whose rows were
    /// measured at one pitch prints nothing here: there is nothing thinner than the cell in play.
    #[test]
    fn the_subcell_line_counts_the_marks_the_map_cannot_resolve() {
        let view = CamSheetResidualView {
            tolerance_mm: crate::cmd::cam_coverage::RESIDUAL_TOL_MM,
            rows_measured: 41,
            rows_leaking: 0,
            worst_mm: 0.0,
            leaking: Vec::new(),
            map_cell_mm: 2.0 / 4.0,
            fine_cell_mm: 2.0 / 16.0,
            rows_failing_the_finer_read: 6,
            subcell_places: 23,
            subcell_mm2: 1.0 / 4.0,
            subcell_past_edge_mm: 2.0 / 8.0,
        };
        let line = residual_subcell(Some(&view));
        assert!(line.starts_with("SUB-CELL"), "{line}");
        assert!(line.contains("mark") && line.contains("not a missed column"), "{line}");
        assert!(line.contains("past the cutter's own edge"), "{line}");
        assert!(line.contains("keep their claim only at that cell"), "{line}");
        // One pitch only — nothing was resolved away — so the line has nothing to say.
        let single = CamSheetResidualView { subcell_places: 0, fine_cell_mm: 0.0, ..view.clone() };
        assert!(residual_subcell(Some(&single)).is_empty());
        let unmeasured = residual_subcell(None);
        assert!(unmeasured.is_empty(), "{unmeasured}");
    }
}
