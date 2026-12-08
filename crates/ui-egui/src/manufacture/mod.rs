//! The Manufacture workspace: a CAM job made from the design's own face, the toolpaths planned
//! for it, a simulated stock removal, and the program the post writes.
//!
//! Nothing here plans a cutter position. Every number and every move comes from the engine's
//! `cam.*` commands, which drive the vendored `cam-core` planner; the G-code comes from the
//! `cam-post` post. This module picks up the job, draws it, plays it back, and nothing else.
//!
//! ## The simulator
//!
//! The stock is a height field (a coarse voxel column per cell) over the top of the stock. Each
//! move that reaches below the stock's top sweeps the cutter's disc along itself and lowers
//! every cell the disc covers to the height the tool is at — a real swept-disc subtraction, not
//! a picture of one.
//!
//! Two things make the material come off smoothly rather than in lumps, and both are Kiri:Moto's,
//! whose CAM animation is the working implementation of them (`src/kiri/mode/cam/work/anim-3d.js`):
//!
//! * A move is cut in pieces a quarter of the cutter's diameter long ([`cam_field::rezstep`]),
//!   never a whole segment at a time. A plunge takes its material off as it goes down instead of
//!   nothing until it lands, and a long move leaves the floor behind the cutter rather than
//!   arriving at the end.
//! * A step carries the field forward from the last one — what the cutter swept since — instead
//!   of rebuilding the whole job, which for a nineteen-thousand-move program is a hundred times
//!   the work for a frame of playback. What changed is reported as a box of cells, and only the
//!   bands of the stock's geometry that box touches are re-encoded and re-uploaded.
//!
//! The field, the mesh and the renderer's blocks are all built on a worker thread: the view
//! publishes the time it wants and draws whatever is ready, so a slow step costs lag and never a
//! stutter.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use egui::{Color32, Pos2, Rect, Vec2, pos2, vec2};
use serde_json::{Value, json};
use solidcraft_engine::cmd::cam::{CamViewFlags, StockRender};
use solidcraft_engine::cmd::cam_field::{FIELD_CELL_MM, FIELD_SIDE, Field, Move, Tip, advance};
use solidcraft_engine::cmd::cam_mesh::{CamMesh, CellRect, MeshOpts, MeshSlice, mesh_for};
use solidcraft_engine::machine::BlankPlacement;
use solidcraft_viewport::Mat4;

use crate::SolveApp;
use solidcraft_viewport_egui::ViewportCallback;
use solidcraft_viewport_gpu::view::{
    AO_SAMPLES, BlockBuilder, BlockBytes, Frame as GpuFrame, GpuScene, Palette, PaletteIndex, SceneBlock, SceneSlot, TRI_SIZE, TriClass,
};

mod actions;
mod gpu_stock;
mod library_load;
mod machinability;
mod machine;
mod mesh;
mod ops;
mod palette;
mod picks;
mod planning;
mod post;
mod rack;
mod rotary;
mod scene_palette;
mod setup;
mod sim;
mod stock;
mod stock_surface;
mod stock_walls;
mod tooling;
mod viewport;

// Every moved item is still named `manufacture::X` from inside this module and its children:
// a glob import puts the child's `pub(super)` items in this module's namespace, which its
// descendants (including `tests`) can see. A module that declares a `pub` item (a type or
// function the rest of the crate names, such as `transport` in `sim`) is re-exported so
// `crate::manufacture::X` keeps working; one whose items are all `pub(super)` is a plain
// import, because `pub(crate) use` there would claim a reach it does not have.
use actions::*;
pub(crate) use gpu_stock::*;
pub(crate) use library_load::*;
use machine::*;
use mesh::*;
pub(crate) use ops::*;
pub(crate) use planning::*;
use palette::*;
use picks::*;
pub(crate) use post::*;
pub(crate) use rack::*;
use rotary::*;
pub(crate) use setup::*;
pub(crate) use sim::*;
use stock::*;
use stock_surface::*;
use tooling::*;
use viewport::*;

/// The Manufacture workspace's ribbon tab: the CAM job, its toolpaths and the program the post
/// writes for them. It is its own tab rather than a design tab, so the design ribbon never grows
/// a cutting section, and the workspace is left the way Design and Render are.
pub const TAB: &str = "MANUFACTURE";

/// Its ribbon panels: setting the job up, the toolpaths in it, the simulator, the post, and the
/// Machine & Tooling page beside them.
pub const PANELS: &[&str] = &["MACHINE & TOOLING", "SETUP", "TOOLPATHS", "SIMULATE", "POST"];

/// Whether a ribbon tab's name is this workspace's tab.
pub fn is_manufacture_tab(tab: &str) -> bool {
    tab == TAB
}

/// Whether the Manufacture workspace is the one being shown.
pub fn active(app: &SolveApp) -> bool {
    crate::workspace::manufacture_tab(&app.ui.tab)
}

/// Switch to the Manufacture workspace, or back to the design.
pub fn enter(app: &mut SolveApp, on: bool) -> Result<(), String> {
    if on {
        if app.session.active_sketch.is_some() || app.tool.is_some() || app.dialog.is_some() || app.file_load.busy() {
            return Err(solidcraft_ui_text::tr("ui.manufacture_error_busy").to_string());
        }
        if crate::render_workspace::active(app) {
            crate::render_workspace::enter(app, false)?;
        }
        app.ui.tab = crate::workspace::MANUFACTURE_TAB.to_string();
        // The job the session already planned is picked up as it stands; a job outlives
        // leaving and re-entering the workspace, because it is the session's.
        refresh(app);
    } else {
        app.manufacture.sim.stop();
        app.ui.tab = "MODEL".to_string();
    }
    Ok(())
}

/// The selection a job would be built from, in the words the panel shows it in.
fn selection_note(app: &SolveApp) -> String {
    for sel in app.session.selection.iter().rev() {
        match sel {
            solidcraft_engine::Sel::Face { body, index, .. } => {
                return format!("{} ({} {})", body, solidcraft_ui_text::tr("ui.manufacture_face"), index);
            }
            solidcraft_engine::Sel::Body { name } => return name.clone(),
            _ => {}
        }
    }
    solidcraft_ui_text::tr("ui.manufacture_nothing_selected").to_string()
}

/// Read the session's CAM job back, and its motion when it has a toolpath.
pub fn refresh(app: &mut SolveApp) {
    app.manufacture.selection_note = selection_note(app);
    // **A restore is minutes of planning, so it is not done in a frame.** Entering the workspace on a
    // design that carries a saved setup would plan every one of its operations here, on the window
    // thread — the operator's "first call after opening took about four minutes". Started beside the
    // window instead; this frame draws the job the session already has.
    if app.session.cam_restore_pending() {
        let _ = start_plan(app, "cam.job", json!({}));
        return;
    }
    // `session.execute` is the raw call: reading the job back is a look, not an action, so a job
    // that is not there yet is reported by the panel and never by the status line.
    let reply = app.session.execute("cam.job", &json!({})).ok();
    // **Why there is no job**, when the design still carries a setup. `cam.job` answers with the
    // setup it could not plan rather than raising an error — a body renamed, a face gone — and
    // that sentence is the only thing that can tell the Setup page its face binding is what is
    // missing, instead of inviting the operator to pick a face for a job that already has one.
    app.manufacture.job_error =
        reply.as_ref().and_then(|v| v.get("restore_error")).and_then(Value::as_str).filter(|e| !e.is_empty()).map(str::to_string);
    app.manufacture.job = reply.and_then(|v| v.get("job").cloned()).filter(|j| !j.is_null());
    refresh_path(app);
}

/// Re-read the planned motion, dropping the simulator's picture when it no longer matches.
fn refresh_path(app: &mut SolveApp) {
    let mut state = std::mem::take(&mut app.manufacture);
    state.reload_path(app);
    app.manufacture = state;
}

/// Adopt a planned path a command has already answered with, the way `adopt_job` adopts a job.
///
/// `cam.path` is a look, not an edit, and a look can come from anywhere: the ribbon's CAM Path
/// button, a script over the control port, an agent. The reply *is* the picture — the moves, the
/// clock, the cutter — so a window that ignored it went on saying "not computed here" after the
/// operator had just computed it, and asking again would plan the same operations a second time on
/// a job where that costs the better part of a minute.
///
/// A reply without moves is not a path (`cam.sim.run` counts moves, `cam.job` never carries them),
/// and a two-sided job's reply is about whichever setup its caller named: the ribbon names none, so
/// only a one-setup job adopts a path that came from outside this page.
pub fn adopt_path(app: &mut SolveApp, reply: &Value) {
    if reply.get("moves").and_then(Value::as_array).is_none() {
        return;
    }
    if app.manufacture.setup_count() > 1 {
        return;
    }
    let Some(path) = Path::parse_with(reply, app.manufacture.job.as_ref()) else { return };
    let changed = path.moves.len() != app.manufacture.path.as_ref().map_or(0, |p| p.moves.len());
    app.manufacture.path = Some(path);
    // The field is only as big as the stock, so the stock reaches the simulator before it is asked
    // for anything — the same order `reload_path` uses.
    if let Some(size) = app.manufacture.stock_size() {
        app.manufacture.sim.set_stock(size);
    }
    if changed {
        app.manufacture.sim.reset(app.manufacture.path.as_ref(), None);
    }
}

/// Compute the toolpath the POST card is missing, for the setup the page shows (`cam.path`).
///
/// The press the card offers when this window has not computed the path yet: it runs the command
/// the ribbon's CAM Path button runs, and [`adopt_path`] takes the reply as the picture. The post
/// itself does not need it — the engine plans the program from the job's operations when it
/// writes one — so this is how an operator sees the path in the viewport and the simulator before
/// the file exists, not a gate in front of the button.
pub(super) fn compute_path(app: &mut SolveApp) {
    let params = app.manufacture.path_params();
    match app.run("cam.path", params) {
        Ok(v) => {
            let moves = v.get("moves").and_then(Value::as_array).map_or(0, Vec::len);
            app.manufacture.error = None;
            app.manufacture.status = Some(solidcraft_ui_text::format("ui.manufacture_path_computed", &[("moves", &moves.to_string())]));
        }
        // A job with no operation on this setup is the one refusal worth reading here: it is the
        // same sentence the card is already showing, and the engine says it in its own words.
        Err(e) => app.manufacture.error = Some(e),
    }
}

/// Apply `cam.view.set`: the orbit the engine validated, in the units the viewport turns by.
///
/// The engine keeps no view state (it is the window's), so it checks what was asked for and
/// hands it back; this is where the Manufacture viewport takes it, as it does for `view.fit`.
pub fn apply_view(app: &mut SolveApp, v: &Value) {
    let mut orbit = app.manufacture.view;
    if let Some(yaw) = v.get("yaw").and_then(Value::as_f64) {
        orbit.yaw = (yaw as f32).to_radians();
    }
    if let Some(pitch) = v.get("pitch").and_then(Value::as_f64) {
        // The engine keeps the viewport's own limits, so this cannot be a value the view would
        // never reach: the same 5.16 to 90 degrees a drag is clamped to.
        orbit.pitch = (pitch as f32).to_radians().clamp(PITCH_MIN, PITCH_MAX);
    }
    if let Some(zoom) = v.get("zoom").and_then(Value::as_f64) {
        orbit.zoom = (zoom as f32).clamp(ZOOM_MIN, ZOOM_MAX);
    }
    if let Some(pan) = v.get("pan").and_then(Value::as_array) {
        let x = pan.first().and_then(Value::as_f64).unwrap_or(0.0) as f32;
        let y = pan.get(1).and_then(Value::as_f64).unwrap_or(0.0) as f32;
        orbit.pan = vec2(x, y);
    }
    app.manufacture.view = orbit;
}

/// Follow a simulation the engine ran: the viewport shows the same job at the same clock, so a
/// capture of it and the reply describe the same moment.
///
/// The window's own field is finer than the one `cam.sim.reset` reports (a tenth of a millimetre
/// against the cell size asked for), so the two agree about the shape and the clock, not about
/// the checksum.
pub fn follow_sim(app: &mut SolveApp, v: &Value) {
    if !active(app) {
        return;
    }
    let Some(time) = v.get("time").and_then(Value::as_f64) else {
        return;
    };
    app.manufacture.sim.time = time;
    app.manufacture.sim.playing = false;
}

/// What makes one job different from the next, as a string cheap enough to compare each frame:
/// the operations it holds and what each one plans, plus the stock it is cut from.
fn fingerprint(job: Option<&Value>) -> String {
    let Some(job) = job else {
        return String::new();
    };
    let ops = job["operations"]
        .as_array()
        .map(|ops| {
            ops.iter()
                .map(|op| {
                    format!(
                        "{}/{}/{}/{}",
                        op["id"].as_str().unwrap_or_default(),
                        op["op"].as_str().unwrap_or_default(),
                        op["segments"].as_u64().unwrap_or_default(),
                        op["min_z"].as_f64().unwrap_or_default(),
                    )
                })
                .collect::<Vec<_>>()
                .join(";")
        })
        .unwrap_or_default();
    // The rack is part of the identity of a job, and not only because the panel shows it: a job
    // whose tools changed has changed, even when its stock and its operations have not.
    // The blank is part of the identity of a job: where it is clamped decides what the machine
    // layer draws and whether the overhang warning fires, and a blank moved on the bed changes
    // neither the size nor one operation — so the placement (and the part's offset inside it)
    // has to be in here or the picture keeps the job it was given first.
    let stock = job["stock"].to_string();
    let tools = job["tools"].to_string();
    format!("{stock}|{ops}|{tools}")
}

/// Read the job back and follow it when somebody else changed it.
fn poll_job(app: &mut SolveApp) {
    // Where the Program file box points while nobody has said otherwise: the document's own folder
    // and name. Cheap (two string compares), and it runs before the page is drawn so a card that
    // was just opened is ready on the frame it appears.
    prefill_program_file(app);
    // `session.execute` is the raw look: a design with no job reports none, and that is not an
    // error to put in front of the user.
    //
    // **Except when the look would plan the whole setup.** A design opened onto the Manufacture page
    // carries its job in the document and not in the session: `cam.job` then plans every operation
    // again before it can answer, which is minutes — the operator's "first call after opening took
    // about four minutes", spent inside one frame, with the window frozen. So that reading is started
    // beside the window instead (`manufacture::planning`), and this frame draws what it has.
    if app.session.cam_restore_pending() {
        let _ = start_plan(app, "cam.job", json!({}));
        return;
    }
    let Ok(value) = app.session.execute("cam.job", &json!({})) else {
        return;
    };
    let fresh = value.get("job").cloned().filter(|job| !job.is_null());
    // The job the form was last filled from, before this poll replaces it: what `SetupForm::adopt`
    // measures "did this field move" against.
    let mut before = app.manufacture.job.clone();
    // A different design is a different job, even when the job it holds happens to look the same:
    // the rack, the blank and the picker on screen belong to the document they were read from.
    let doc = app.session.document_id.clone();
    if app.manufacture.doc != doc {
        app.manufacture.doc = doc;
        app.manufacture.job = None;
        app.manufacture.setup_form = SetupForm::default();
        app.manufacture.setup_form_of.clear();
        // Another design's numbers are not this form's "before": everything is filled from the
        // job this document holds.
        before = None;
        app.manufacture.picker = None;
        app.manufacture.gate = None;
        app.manufacture.post_warnings.clear();
        // The verdict is about this document's program: another design is another question.
        app.manufacture.verdict = None;
        app.manufacture.verdict_of.clear();
        app.manufacture.verdict_error = None;
    }
    // The machine the job was planned for, read every poll: `machine.set` can change it without
    // the job changing, and the table under the stock is drawn from it.
    app.manufacture.machine = value.get("machine").cloned().filter(|m| !m.is_null());
    // **The drawings a trace can follow.** `cam.job` reports the part, not the sketches it was
    // drawn from, so this list is read off the design — the same document the job was made in —
    // and only when that document changed: a sketch's name or one of its curves moves the list,
    // and a frame that changed neither must not rebuild it.
    let doc = Arc::as_ptr(&app.session.doc) as usize;
    if app.manufacture.sketches_of != doc {
        app.manufacture.sketches_of = doc;
        app.manufacture.sketches = sketches_of(&app.session.doc);
    }
    // **The page can change while the job does not.** Switching to setup B is an action on the
    // page, not an edit to the job: the flip card and the stale-setup guard still have to run, or
    // the page shows side A's numbers under side B's heading and never reads the flip.
    if fingerprint(fresh.as_ref()) == fingerprint(app.manufacture.job.as_ref()) {
        page_after_job(app);
        return;
    }
    app.manufacture.job = fresh;
    // A verdict belongs to the program it judged. A job whose operations, stock or rack changed is
    // a different program, so neither the refusal on screen nor the "posted over a failed check"
    // marker can still be true of what would post now — the same rule the engine applies to the
    // session's own override when the job changes.
    app.manufacture.gate = None;
    app.manufacture.post_warnings.clear();
    // The edge check is a verdict about the program that was checked: a job whose operations,
    // stock or rack changed is a different program, and the bevel it left says nothing about it.
    app.manufacture.edges_check = None;
    // A verdict belongs to the program it judged, exactly as the post gate does: a changed job is
    // a different question, and an answer about the old one left on screen is the same lie the
    // percentage told.
    app.manufacture.verdict = None;
    app.manufacture.verdict_of.clear();
    app.manufacture.verdict_error = None;
    // A job that arrived or changed is what the setup form follows — a field at a time, so a reply
    // that moved the blank cannot take the part offset the operator had typed with it
    // (`SetupForm::adopt`). A reopened design shows the numbers it was set up with instead of a
    // fresh set of defaults.
    if let Some(job) = app.manufacture.job.as_ref() {
        let sig = form_fingerprint(job);
        if app.manufacture.setup_form_of != sig {
            app.manufacture.setup_form.adopt(job, before.as_ref());
            app.manufacture.setup_form_of = sig;
        }
    }
    // A job that lost its second setup puts the page back on side A, and the flip the page shows
    // is read: both follow the *page*, so they run on every poll (`page_after_job`).
    refresh_path(app);
    page_after_job(app);
}

/// The design's sketches, for the trace form: the feature id the engine resolves the drawing by,
/// the name the operator knows it by, and the ids of the curves a trace can name.
///
/// Construction geometry is left out: a trace cuts what was drawn, and a construction line is a
/// reference the drawing is built on, not part of the path.
fn sketches_of(doc: &solidcraft_engine::doc::Document) -> Vec<SketchRow> {
    doc.features
        .iter()
        .filter_map(|feature| match &feature.kind {
            solidcraft_engine::doc::FeatureKind::Sketch { sketch, .. } => Some(SketchRow {
                id: feature.id,
                name: feature.name.clone(),
                curves: sketch.curves.iter().filter(|c| !c.construction).map(|c| c.id.clone()).collect(),
            }),
            _ => None,
        })
        .collect()
}

/// What follows from a *page* change rather than a job change: a setup the job no longer has, and
/// the flip the setup on screen is held by.
///
/// Cheap when nothing changed — the flip is keyed on the job and the setup, so a frame that changed
/// neither costs a string compare and never re-sweeps the plate.
fn page_after_job(app: &mut SolveApp) {
    if app.manufacture.job.as_ref().is_some_and(|j| j["setups"].as_array().map_or(0, Vec::len) <= usize::from(app.manufacture.setup)) {
        app.manufacture.setup = 0;
        app.manufacture.plan = None;
    }
    read_flip(app);
    read_edges(app);
}

/// **The rims a deburr can break**, read once per job while the deburr form is the one on screen.
///
/// `cam.edges` replays the setup's operations to build the stock they leave, which is the whole
/// reason a cut edge is not a feature of the drawing: it is not free, so it runs for the one form
/// that shows rims and only when that stock has changed (the setup, or the job's operations).
/// A failure is kept for the form rather than the error line: a job with no cut yet has no edge,
/// and "no toolpath to read the edges of" is what the form should say before the operator presses
/// anything.
fn read_edges(app: &mut SolveApp) {
    if app.manufacture.op != Op::Deburr {
        return;
    }
    let Some(job) = app.manufacture.job.as_ref() else {
        return;
    };
    let key = format!("{}|{}", app.manufacture.setup, job["operations"]);
    if app.manufacture.deburr_rims_of == key {
        return;
    }
    app.manufacture.deburr_rims_of = key;
    let mut params = json!({});
    if app.manufacture.setup != 0 {
        params["setup"] = json!(app.manufacture.setup);
    }
    match app.session.execute("cam.edges", &params) {
        Ok(v) => {
            app.manufacture.deburr_rims = v["edges"].as_array().cloned().unwrap_or_default();
            app.manufacture.deburr_rims_error = None;
        }
        Err(e) => {
            app.manufacture.deburr_rims.clear();
            app.manufacture.deburr_rims_error = Some(e.to_string());
        }
    }
    // A tick is an id of the stock that was read: a rim the new stock does not have is not a rim
    // this job can break, and leaving it ticked would post an id the planner refuses by name.
    let ids: Vec<String> = app.manufacture.deburr_rims.iter().filter_map(|rim| rim["id"].as_str().map(str::to_string)).collect();
    app.manufacture.deburr_edges.retain(|id| ids.iter().any(|known| known == id));
}

/// Read the flip for the setup on screen, once per job and setup.
///
/// `cam.flip.plan` sweeps the plate's holes and prices every pair, which is not a thing to run
/// every frame: the reply is kept until the job or the setup changes. Only side B has a flip, so
/// side A never pays for it. The panel draws the engine's own numbers and its own refusal — the
/// axis, the transform, the corner the blank lands at, the pair it will use, or the sentence that
/// says no pair can hold this blank and the flip is a hand re-zero.
fn read_flip(app: &mut SolveApp) {
    if app.manufacture.setup == 0 {
        app.manufacture.flip = None;
        app.manufacture.flip_of.clear();
        app.manufacture.flip_error = None;
        return;
    }
    let Some(job) = app.manufacture.job.as_ref() else {
        return;
    };
    let key = format!("{}|{}|{}", app.manufacture.setup, job["stock"].to_string(), job["setups"].to_string());
    if app.manufacture.flip_of == key {
        return;
    }
    // The pair the job's own side B already pins on, when it names one: the reply is then about
    // **this** job's flip, not about the first pair a fresh sweep happens to like. A blank held by
    // clamps names none, and the sweep answers for the plate as a whole.
    let pins: Option<[String; 2]> = job["setups"]
        .as_array()
        .and_then(|s| s.get(1))
        .and_then(|s| s["pins"].as_array())
        .filter(|p| p.len() == 2)
        .and_then(|p| Some([p[0].as_str()?.to_string(), p[1].as_str()?.to_string()]));
    app.manufacture.flip_of = key;
    // The blank is the job's own, and the plate the job's machine's: the reply is about the part on
    // the table, not a part in the abstract.
    let mut params = json!({ "limit": 6 });
    if let Some(pins) = pins {
        params["pins"] = json!(pins);
    }
    match app.session.execute("cam.flip.plan", &params) {
        Ok(v) => {
            app.manufacture.flip = Some(v);
            app.manufacture.flip_error = None;
        }
        Err(e) => {
            app.manufacture.flip = None;
            app.manufacture.flip_error = Some(e.to_string());
        }
    }
}

/// What the setup form is filled from: the numbers a job carries, as one string, so the form is
/// refilled when (and only when) the job's numbers change.
///
/// The whole rack is in it, not the first tool's numbers: a job that gained, lost or re-tooled a
/// pocket has changed, and a form that kept the old rows would post them straight back.
fn form_fingerprint(job: &Value) -> String {
    json!({
        "tools": job["tools"],
        "tool": job["tool"],
        "stock": job["stock"]["size"],
        "offset": job["stock"]["part_offset"],
        "blank_xy": job["stock"]["blank_xy"],
        "safe_z": job["clearance"]["safe_z"],
        "retract_z": job["clearance"]["retract_z"],
    })
    .to_string()
}

impl State {
    /// How many setups the job on screen has: 1 for a one-sided job, 2 once the blank is cut on
    /// both sides, and one per index on a rotary job.
    fn setup_count(&self) -> usize {
        self.job.as_ref().and_then(|j| j["setups"].as_array().map(Vec::len)).unwrap_or(1).max(1)
    }

    /// The stock the job was planned on, in millimetres.
    fn stock_size(&self) -> Option<[f64; 3]> {
        let size = self.job.as_ref()?["stock"]["size"].as_array()?;
        Some([size.first()?.as_f64()?, size.get(1)?.as_f64()?, size.get(2)?.as_f64()?])
    }

    /// Whether the job on screen posts two programs — side A and side B, in two frames.
    fn two_sided_program(&self) -> bool {
        !self.job.as_ref().is_some_and(|j| !j["rotary"].is_null()) && self.setup_count() > 1
    }

    /// The parameters `cam.path` takes for the setup this page shows.
    ///
    /// **Which setup's motion this page shows.** A two-setup job is two programs in two frames:
    /// side A's moves would cut side B's field in side A's coordinates, which is not a cut on this
    /// block at all. So the page asks for its own setup's moves, and a one-setup job asks for the
    /// whole program exactly as it always did. One function for the page's own read and for the
    /// card's **Compute the toolpath** button, so the two cannot ask for different programs.
    fn path_params(&self) -> Value {
        if self.two_sided_program() { json!({ "setup": self.setup }) } else { json!({ "all": true }) }
    }

    fn reload_path(&mut self, app: &mut SolveApp) {
        let before = self.path.as_ref().map(|p| p.revision);
        let two_sided = self.two_sided_program();
        let params = self.path_params();
        let path = app.session.execute("cam.path", &params).ok().and_then(|v| Path::parse_with(&v, self.job.as_ref()));
        let changed = path.as_ref().map(|p| p.moves.len()) != self.path.as_ref().map(|p| p.moves.len());
        self.path = path;
        // The field is only as big as the stock, so the stock has to reach the simulator before
        // it is asked for anything: an empty grid cuts nothing and reports nothing.
        if let Some(size) = self.stock_size() {
            self.sim.set_stock(size);
        }
        // **The material a later setup starts on.** Setup A starts on the blank; side B starts on
        // the block side A finished with, turned over — the engine's own carried stock, at this
        // window's cell. Asked for here, once per reload, so a page switch or a job edit re-seeds
        // the picture rather than leaving side A's blank under side B's program.
        let seed = if two_sided && self.setup > 0 {
            let [cw, ch] = self.sim.grid.cell_size();
            app.session.cam_setup_stock(self.setup, cw.max(ch)).ok()
        } else {
            None
        };
        // What the seed was built for: a different setup, or a job whose sequence changed, is a
        // different block. Anything else leaves the picture (and the operator's scrub) alone.
        let seed_of = if seed.is_some() {
            format!("{}|{}", self.setup, self.job.as_ref().map(|j| j["operations"].to_string()).unwrap_or_default())
        } else {
            String::new()
        };
        let reseed = seed_of != self.sim_seed_of;
        self.sim_seed_of = seed_of;
        if changed || before.is_none() || reseed {
            self.sim.reset(self.path.as_ref(), seed);
        }
    }
}

/// The Manufacture viewport's layers, bottom of the frame first.
///
/// The picture is a stack of drawings that overlap: the stock, the region highlight, the
/// toolpaths, the cutter and its chip, the legend, the operation callouts. Which one covers which
/// used to be whatever order the code happened to run in, and that order is what put the callouts
/// *under* the paths (a label struck through by the moves it names) and the region's veil *over*
/// them (a highlight dimming the work it was a highlight for). The order is a value now: every
/// pass writes itself into [`State::paint_order`] as it draws, the variant order below *is* the
/// paint order, and `manufacture::view_tests` reads the last frame's list — so a block moved by
/// accident fails a test instead of quietly changing what a person can see.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Paint {
    /// The machine's plate, under the blank.
    Table,
    /// The 4th axis's chuck and its jaws, on a job held in one: drawn **before** the stock,
    /// because the jaws' grip faces end where the blank's faces begin and everything they add is
    /// outside the blank's own silhouette. Painted after it, a far jaw would show through the
    /// stock it is behind.
    Rotary,
    /// The material: the stock's own body and the floor the simulation has cut into it.
    Stock,
    /// The no-go volumes: a clamp, a fixture plate, the chuck — the volumes the program must not
    /// enter. Translucent and labelled, standing *on* the stock and *under* the paths, so a path
    /// bending round one reads as bending round it. They are obviously not part of the part: the
    /// warning tone, a wireframe, and the operator's own name on each.
    KeepOut,
    /// The places the played-out program never reached: material the design wants void, standing
    /// on the stock at the end of the simulation. Drawn in the keep-outs' warning colour and
    /// labelled, *on* the stock: this is the picture that answers "is this the part", and the
    /// answer is a place, not a percentage.
    Uncut,
    /// The work origin and the machine's verdict on the blank — context over the stock.
    Machine,
    /// The face's region: a highlight saying *where* the operation under the panel is aimed. It is
    /// context, and it is painted **under** the toolpaths: a highlight that dims the moves inside
    /// it hides the thing it is a highlight for.
    Region,
    /// The toolpaths: the subject of the picture.
    Paths,
    /// The cutter standing in the work, and the chip that names it.
    Tool,
    /// Readouts: the legend, the stock's outline, the size and navigation captions, the view
    /// buttons. Furniture *over* the work, so a path never runs through a readout.
    Furniture,
    /// The operation callouts, last. Placed clear of everything above — "last" means legible, not
    /// "on top of"; see [`place_callout`].
    Callouts,
}

/// Everything the workspace keeps between frames. It is view state: the job itself lives in the
/// session, and nothing here is saved with the design.
#[derive(Default)]
pub struct State {
    /// The job as `cam.job` returned it, or `None` when there is none.
    pub job: Option<Value>,
    /// Why the design's setup could not be planned into a job (`cam.job`'s `restore_error`):
    /// a body renamed, a face gone, a blank that no longer holds the part. Kept beside the job
    /// because the Setup page's "Job from" row has to say what is missing, not ask for a face
    /// the job already names.
    pub job_error: Option<String>,
    /// The machine profile `cam.job` reports for that job: the work area, the firmware's travel
    /// limits and the ATC. The viewport draws the table, the work origin and the envelope from it,
    /// so the picture under the stock is the machine the job was checked against and not a
    /// second set of numbers that could drift away from the profile.
    pub machine: Option<Value>,
    /// The planned motion, when the job has a toolpath.
    pub path: Option<Path>,
    /// The last thing that went wrong, kept until the next action.
    pub error: Option<String>,
    /// The last thing that worked, shown under the controls.
    pub status: Option<String>,
    /// Which of the workspace's four panels is showing.
    pub panel: Panel,
    /// The column the Machine & Tooling page was opened from, which is where its close — the
    /// header's × and the Escape key — goes back to. Setup when nothing else was behind it.
    pub return_to: Panel,
    /// What the next job will be built from: the selection, in words.
    pub selection_note: String,
    /// The setup form (the rack, the blank and the part's place in it, the clearance heights), in
    /// the strings a person typed.
    pub setup_form: SetupForm,
    /// The job the setup form was filled from: a job that arrives or changes refills the form
    /// once, typing into it is never overwritten while the job stays the same, and an edit of the
    /// rack is posted from the form rather than from the job. (`SetupForm::adopt` is what keeps
    /// that promise now — a field at a time, not a wholesale refill.)
    pub setup_form_of: String,
    /// How many toolpaths **Create job** is about to discard, when it was pressed on a job that
    /// has some. `Some(n)` puts the question on the page: `cam.job.create` plans a new job and the
    /// old one's operations, origin and rack lengths go with it, so an operator who has cut a
    /// contour is told before it happens instead of after.
    pub confirm_create: Option<usize>,
    /// The document whose job this state was read from: switching tabs must not leave one design's
    /// rack, blank or picker on screen over another design's job.
    pub doc: String,
    /// The library the rack's picker draws: the families, the material presets and the tools of
    /// the one family chosen. Read once (`tool.library`), because it is committed data — and read
    /// beside the window, so the frame that opens the page never waits for it (#t_47b067ab).
    pub library: Option<Library>,
    /// The library read under way on a worker, while there is no library yet.
    reading: Option<Reading>,
    /// Whether the library was read and could not be. The picker keeps saying it is reading, and
    /// nothing asks the engine again on every frame.
    library_missing: bool,
    /// The pocket whose library picker is open, if any.
    pub picker: Option<i64>,
    /// The proposal `cam.plan` answered with, while one is on screen: the operations the planner
    /// would cut for this job, each with its tool and the reason it is there, and the features it
    /// cannot plan. Nothing in it is cut — `cam.plan.accept` is what puts an operation in the job,
    /// one id at a time — and it is dropped when the job changes under it, because a proposal for
    /// another job is worse than no proposal at all.
    pub plan: Option<Value>,
    /// Why the last `cam.plan` was refused outright, kept until the next plan.
    ///
    /// A plan that cannot be made (no job, a face that is not the top of the part, a blank the
    /// machine cannot hold) answers with a sentence, not a proposal. That sentence is the whole
    /// answer to "why is there nothing on the table", so it lives here and is drawn in the plan
    /// card itself — the status line above the panel is replaced by the next thing that happens,
    /// and a refusal read once and lost is a refusal the operator has to reproduce to read again.
    pub plan_error: Option<String>,
    /// **A plan computing beside the window**, when one is: which command, since when, how far it has
    /// got, and whether Stop has been pressed. Its presence is the panel's progress line — a plan is
    /// drawn there instead of the button until it lands. See [`planning`].
    pub planning: Option<Planning>,
    /// What the sequencing pass said the last time this panel asked it (`cam.order`): the tool
    /// changes either way and, when grouping was refused, which row and which surface. Kept on the
    /// panel because the answer to "why did my rows not move?" is the reason the card exists — a
    /// silent re-sort, or a silent refusal, is the bug.
    pub order_note: Option<String>,
    /// Whether the job's run order was set by hand (`cam.toolpath.move`), as the last `cam.order`
    /// or `cam.plan` reply said. The rows are the operator's, and the panel offers the grouped
    /// order as a deliberate second press rather than as the obvious one.
    pub order_pinned: bool,
    /// Whether that picker is on the first frame of its being open: it is then drawn from its
    /// own top, so the list a pick is made from is the list that is on screen.
    pub picker_fresh: bool,
    /// How tall the picker's popup was the last frame it was drawn. It is placed with this height
    /// before it has been measured once, so it opens where it fits instead of jumping on the
    /// second frame (#t_b6b2a775).
    pub picker_h: f32,
    /// Where the setup sheet goes, as typed. Empty means `~/<job name>.html`.
    pub sheet_path: String,
    /// The toolpath form.
    pub op: Op,
    pub depth: String,
    /// The sketches of the design, as the trace form offers them: a trace names a drawing, not a
    /// region, so the panel needs the drawings by the id the engine resolves and the name History
    /// shows. Read with the job — a sketch is the design's, and `cam.job` does not carry them.
    pub sketches: Vec<SketchRow>,
    /// The document the list above was read from, as its `Arc` address: a frame that changed
    /// nothing must not rebuild it, and a design that changed must.
    sketches_of: usize,
    /// Where the next trace's line comes from: `sketch`, `line` or `arc`. Empty reads as `line`.
    pub trace_kind: String,
    /// The sketch feature id a `sketch` trace follows.
    pub trace_sketch: Option<u64>,
    /// The curves of that sketch it cuts, by id. Empty is the whole drawing.
    pub trace_curves: Vec<String>,
    /// Which side of the line the cutter's centre runs: `on`, `left` or `right` of travel.
    pub trace_side: String,
    /// How far past the seam of a closed trace to keep cutting, mm. Empty is zero.
    pub trace_overlap: String,
    /// The typed path, in the job's stock frame: a line's two ends, or an arc's centre and sweep.
    pub trace_x: String,
    pub trace_y: String,
    pub trace_x2: String,
    pub trace_y2: String,
    pub trace_r: String,
    pub trace_start: String,
    pub trace_sweep: String,
    /// The sketch the next `engrave` or `vcarve` follows, by feature id: lettering is a drawing,
    /// and the engine cuts its closed profiles. `None` until one is picked, which is the one thing
    /// an operator has to choose before either operation can be made.
    pub region_sketch: Option<u64>,
    /// The groove an `engrave` cuts at the surface, mm, as typed. The depth it cuts to follows from
    /// this and the bit's point — there is no depth field beside it, because at a given tip angle
    /// the two are one number with two spellings.
    pub engrave_width: String,
    /// The deepest a `vcarve` may cut, mm, as typed. Blank is the operation's own word: as deep as
    /// the widest part of the region asks for.
    pub vcarve_flat_depth: String,
    /// The ATC slot of the bit the next cone operation runs with — a V-bit, a chamfer mill or an
    /// engraving bit. `None` is the job's first cutter; the engine refuses a flat one by name, so
    /// the form shows the shapes it could mount instead of leaving the operator to find out.
    pub cone_tool: Option<i64>,
    /// **The rims the cuts leave**, as `cam.edges` reports them, for the deburr form: the id, what
    /// the rim bounds, the dihedral at the arris and its length. Read once per job while that form
    /// is on screen — the command rebuilds the stock through every operation, so it is not a thing
    /// to ask for on every frame or for an operation that does not use it.
    pub deburr_rims: Vec<Value>,
    /// What the rims above were read for: the setup and the job's own operations. A job that
    /// gained, lost or replanned an operation is a different stock, and therefore different rims.
    pub deburr_rims_of: String,
    /// Why the last `cam.edges` could not answer — a job with no cut in it has no edge to report,
    /// and that is a sentence for the form rather than an error line for the panel.
    pub deburr_rims_error: Option<String>,
    /// The rims ticked for the next deburr, by the ids `cam.edges` reports. Empty is the engine's
    /// own default: every top rim a cutter can reach.
    pub deburr_edges: Vec<String>,
    /// The edge break the next deburr is asked for, mm, as typed: how much material comes off
    /// across the corner. The depth follows from the bit, so there is no depth field beside it.
    pub deburr_width: String,
    /// The ATC slot of the bit the next deburr runs with: a chamfer mill, an engraving bit or a
    /// ball nose. `None` is the first cutter that can make a bevel.
    pub deburr_tool: Option<i64>,
    /// **Where the next `rest` pass reads its leftover from**: `previous` — the material the row
    /// above it could not reach — or `stock`, everything the setup's rows left standing. Empty is
    /// the engine's own default, `previous`.
    pub rest_source: String,
    /// The ATC slot of the **reference cutter** for the next `rest` pass: the one whose reach
    /// defines the material left behind, not the one that cuts it. `None` starts on the cutter of
    /// the row above, which is what a rest pass normally finishes.
    pub rest_reference: Option<i64>,
    /// The thinnest leftover the next `rest` pass will chase, mm, as typed. Blank is the engine's
    /// own zero: every leftover the reference cutter could not reach becomes the region.
    pub rest_ignore_below: String,
    /// **The ATC slot the next surface pass runs with** — waterline, raster or pencil. `None` is
    /// the rack's first ball, which is the shape a raster and a pencil are drawn for; the form
    /// lists the balls first and prints every chip's shape.
    pub finish_tool: Option<i64>,
    /// **The cell the next surface pass reads the part at**, mm, as typed: the accuracy the pass is
    /// bought at. Blank is the build's own 0.150 mm, which is what every surface pass was planned
    /// at before this control existed.
    pub finish_cell: String,
    /// **The depth of corner a `pencil` pass considers worth a line**, mm, as typed. Blank is the
    /// engine's own default: every concave cell the map can resolve.
    pub pencil_threshold: String,
    /// **What a deburr's bevel measures**, from the card's *Check the edges* press: `cam.verify`'s
    /// own sentences — the bevel it left on the simulated stock, and every rim still square. The
    /// check simulates the whole program, so it is a press rather than a poll; the answer is dropped
    /// when the job changes, because a verdict about another program is worse than none.
    pub edges_check: Option<EdgeCheck>,
    /// The operation whose entry/leads/blocks editor is open, by id.
    pub edit_op: Option<String>,
    /// What that editor holds, in the strings a person typed.
    pub edit: OpEdit,
    /// The operation whose editor was just opened: its form is scrolled into view on the frame it
    /// is first drawn. Opening an editor that lands below the fold looks exactly like a button that
    /// did nothing, and the operator has no way to tell the difference.
    pub edit_reveal: Option<String>,
    /// The numbers the next operation gets; blank is the job's.
    pub op_form: OpForm,
    /// What keeps the next operation cool, as the operator chose it on the form: one of the five
    /// words, or `None` for "follow the blank's material", which the form shows as a selection
    /// rather than hiding. A job in aluminium or plastic starts on `air` and every other material
    /// on `off`; the operator's click is what is posted, and it is always the chip that is lit.
    pub op_coolant: Option<String>,
    /// Holding tabs on the next contour, as typed. An empty count means the operation cuts the
    /// profile clean through, which is what a job without tabs has always done.
    pub tabs_count: String,
    pub tabs_width: String,
    pub tabs_height: String,
    /// Which face of the body the next operation is planned on. Empty plans it on the job's own
    /// face, and the number is the engine's face index, not a position in a list.
    pub face_index: String,
    /// Which setup the workspace is showing: 0 is side A, 1 the blank turned over on a two-sided
    /// job. The plan, the next operation and the post all follow it, so a page cannot show one
    /// setup's numbers and write another setup's program.
    pub setup: u8,
    /// The flip `cam.flip.plan` names for the job on screen — the axis, the transform, the corner
    /// the blank lands at and the plate-hole pair it will use, or the engine's own refusal when no
    /// pair can hold this blank. Read once per job and setup (the sweep is not free), never
    /// invented here: the panel draws what the flip engine said.
    pub flip: Option<Value>,
    /// What the flip above was read for: the job's fingerprint and the setup. A job that changed,
    /// or another setup, is a different flip.
    pub flip_of: String,
    /// What the simulator's starting field was built for, as the setup and the job's own stock
    /// sentence: a page switch or an edit to the sequence is what re-seeds it. Without this the
    /// field would be reset on every refresh — and a scrub the operator asked for would jump back
    /// to zero under him.
    pub sim_seed_of: String,
    /// Why the last `cam.flip.plan` was refused outright (no plate holes, a blank bigger than the
    /// plate), kept beside the page so the reason is readable rather than lost to the status line.
    pub flip_error: Option<String>,
    /// The post form.
    pub out_path: String,
    /// The document whose path the Program file box was last filled from: an Open or a Save As
    /// moves an untouched box, and never one the operator typed into.
    pub out_path_of: String,
    /// The default the box was offered, so a page that has not been touched can follow a save-as
    /// and one that has cannot be overwritten.
    pub out_path_default: Option<String>,
    pub post: Post,
    /// Whether the next program is posted as an **air cut** — the same G-code with every Z word
    /// lifted clear of the stock, so a first run on the machine cuts nothing. The panel shows
    /// this and the lift it will use before the button is pressed, and the file it writes says
    /// the same thing in its first line.
    pub air_cut: bool,
    /// The air cut's lift, mm, as typed. Blank (or unreadable) means the job's own clearance
    /// height, which is what `cam.post {air_cut: true}` lifts by.
    pub air_cut_mm: String,
    /// Whether the next press writes the **dry-run twin** rather than the program: the same moves
    /// with every Z word lifted, written beside the program as `…_dryrun.nc`, with the cutting file
    /// left exactly as it is. Mutually exclusive with `air_cut` — both lift, but a dry run is the
    /// rehearsal beside the program and an air cut is the program itself.
    pub dry_run: bool,
    /// What `cam.verify` said about the last post from this job, when it said anything the POST
    /// card has to keep on screen: a refusal (so the operator can read the findings and post over
    /// them), or a post that was written over a failure (so the card says so until the job changes
    /// or a clean post replaces it). `None` after a clean post: no dialog, no prompt, no state.
    pub gate: Option<PostGate>,
    /// **Why the leftovers on the card stand as they do**, as typed. One field, used by the
    /// *Accept* control beside a `missed_material` or `unfinished_allowance` row: the engine refuses
    /// an acceptance with no reason (`cam.verify.accept`), so the field is what turns a click into a
    /// decision. It is not remembered across jobs — the decision is written into the job's own
    /// record, and this box is only how the sentence gets there.
    pub accept_reason: String,
    /// The advice the last post carried — `load`, `chipload`, `clamp` — in the check's own words.
    /// Drawn above the post button as advice and never as a block: a heavy cut is the operator's
    /// judgement, and the same sentences are what the setup sheet prints for the file.
    pub post_warnings: Vec<String>,
    /// **The program the button would write**, as `cam.post {preview: true}` reports it: the check's
    /// verdict, the line and byte count, the Z range, the tool changes in run order, the tabs, the
    /// clock and the machine's two anchor offsets. Read once per program — the key below is the
    /// job, the setup, the dialect, the file and the air cut — and kept until one of them changes,
    /// so the card is refreshed from the plan rather than from the last file written.
    pub preflight: Option<Preflight>,
    /// Why the program on the card cannot be posted at all, in the engine's own first sentence
    /// (a destination that cannot be written, a check that refuses it). `None` when there is a
    /// program to number, and `preflight` is `None` when there is one of these.
    pub preflight_reason: Option<String>,
    /// What the two above are about: a hash of the job, the setup, the dialect, the destination and
    /// the air cut. A frame whose key matches pays nothing; one whose key does not asks again.
    pub preflight_of: Option<u64>,
    /// The key seen on the previous frame. A preview is the whole post — the check included — so it
    /// is not run for a key that has only existed for one frame: typing a path would otherwise post
    /// the program once per keystroke.
    pub preflight_pending: Option<u64>,
    /// **The machinability verdict** for the job on the page: what this part needs that the rack
    /// cannot give it, as `cam.machinability` answered. Read when the job changes (the key below),
    /// drawn on Setup before an operation exists and repeated on the Post preflight, so the
    /// operator who has to buy the cutter reads it in both places.
    pub mach: Option<Value>,
    /// Why the verdict could not be read at all — a design changed under the job, a body with no
    /// triangles. The command's own sentence, shown rather than swallowed.
    pub mach_error: Option<String>,
    /// What the verdict above is about: the job's fingerprint, its body and its face. A different
    /// key is a different part, and the old verdict is not shown against it.
    pub mach_of: Option<String>,
    /// The key seen on the previous frame, so the measurement is not spent on a job that existed
    /// for one frame (a setup field being typed into, a control-channel edit landing).
    pub mach_pending: Option<String>,
    /// The simulator.
    pub sim: Sim,
    /// **Is the played-out stock the part?** `cam.sim.check`'s answer for the program the panel
    /// has played to its end: the verdict, every place the program never reached with its
    /// footprint and depth, and the job's own list of features its plan could not cut. Kept here
    /// so the panel and the viewport read one answer, and so a scrub back does not lose it — the
    /// verdict is about the program, not about where the playhead is.
    pub verdict: Option<Value>,
    /// What the verdict above judged: the job, the setup and the cell. A verdict for another
    /// program is not shown at all rather than shown against the wrong picture.
    pub verdict_of: String,
    /// Why the check could not answer at all — a design that changed under the job, a part too
    /// heavy to rasterise. The verdict is `unknown` in the reply for the answerable cases; this is
    /// the command's own refusal, and it is shown rather than swallowed.
    pub verdict_error: Option<String>,
    /// The GPU path's scene key: the mesh version and the stock it is over. While it comes back
    /// unchanged the renderer keeps the buffers it uploaded, so a camera move or a still frame
    /// costs no upload at all.
    pub gpu_key: u64,
    /// Where the GPU path's scene is handed to the renderer, and the mesh it was built from.
    pub gpu_slot: SceneSlot,
    /// The scene the stock is drawn from, kept so every frame can offer it to the renderer again:
    /// the device holds one scene per role, and a Design-viewport frame between two Manufacture
    /// frames replaces this one's model slot with the part itself.
    gpu_scene: Option<GpuScene>,
    /// The uncut stock's mesh, for the frames before the simulator has produced one, and the
    /// stock size it was built for.
    flat_mesh: Option<(u64, Arc<CamMesh>)>,
    /// What the GPU path last cost, read back from the log by whoever is measuring it.
    pub gpu_stats: GpuStats,
    /// How the stock is turned in the view.
    pub view: Orbit,
    /// Which parts of the viewport are drawn over the stock, as `cam.view` holds them: the
    /// toolpath overlay, the stock, the cutter, the labels, and each operation's visibility.
    /// Read from the session at the start of every frame and written back through `cam.view`
    /// when a checkbox is ticked, so the panel and the command can never disagree.
    pub layers: CamViewFlags,
    /// The operation the viewport binds a picked region to, by id. The last one added until the
    /// operator picks another in the toolpath list; `None` before the job has any operation.
    pub current_op: Option<String>,
    /// An origin pick the panel has armed: `face` or `hole`. The next click on the stock sets the
    /// job's zero to what it hit (`cam.job.origin`), and the pick ends — a mode that stays on is a
    /// mode that changes the plan on the next click nobody meant as a pick.
    pub origin_pick: Option<String>,
    /// Whether clicks on the table's plate holes are being picked: the mounting-hole selection.
    /// Off is the ordinary viewport, where a click binds a face's loop; on, a click on a hole adds
    /// it to [`State::bed_holes`] instead.
    pub bed_pick: bool,
    /// The plate holes selected for the next drill, in the order they were picked: the id printed
    /// on the table (`P3`) and, when the operator typed one, that hole's own depth in mm. Only the
    /// id travels to the engine; the depth is the per-hole override.
    pub bed_holes: Vec<(String, String)>,
    /// The ATC slot of the drill the picked holes are cut with, when the operator chose one from
    /// the rack: the bit's diameter is the hole's diameter, so this is the one number the job
    /// cannot guess. `None` means the job's first tool.
    pub bed_tool: Option<i64>,
    /// The passes the last frame painted, in the order it painted them — see [`Paint`], which is
    /// both this list's alphabet and its expected order.
    pub paint_order: Vec<Paint>,
    /// The 4th axis's angle the last frame **drew**, degrees: the index in force at the sim
    /// clock, or the blank's clamped index outside a simulation. Published through `ui.inspect`,
    /// so a capture can assert the picture is at the angle the program is at rather than infer it
    /// from the pixels. `0.0` on a job with no axis.
    pub rotary_deg: f64,
    /// The Machine & Tooling page: what is being searched for, which tool is selected, the form
    /// that is open and what the last write said. View state, like everything else here.
    pub tooling: Tooling,
}

/// How the view of the stock is turned: yaw round the vertical, pitch up off the table, and a
/// zoom on top of the fit that puts the whole stock on screen.
#[derive(Clone, Copy)]
pub struct Orbit {
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
    /// How far the view has been slid, in points, by a pan drag.
    pub pan: Vec2,
}

impl Default for Orbit {
    fn default() -> Self {
        // The three-quarter view a part is usually drawn in.
        Orbit { yaw: std::f32::consts::FRAC_PI_4, pitch: std::f32::consts::FRAC_PI_6, zoom: 1.0, pan: Vec2::ZERO }
    }
}

/// How far the view can be zoomed on top of its fit.
///
/// Reached in about twenty-eight notches of the wheel at the modelling viewport's rate
/// (`navigation.rs`: `exp(-scroll·0.0015·wheel_zoom_speed·zoom_sign)`), against the four that this
/// canvas's own flat 1 % a point took to cross the whole range.
const ZOOM_MIN: f32 = 0.2;
const ZOOM_MAX: f32 = 12.0;

/// How low and how high the view may be tipped. Below [`PITCH_MIN`] the camera is under the bed,
/// where a job that is machined from above has nothing to show and the machine's own plate hides
/// the stock; above it the view runs from nearly level to straight down.
const PITCH_MIN: f32 = 0.09;
const PITCH_MAX: f32 = std::f32::consts::FRAC_PI_2;

/// `orbit` zoomed by `k` about `at`, the way the modelling viewport's wheel does it.
///
/// The projection is `screen = centre + pan + (raw − centrefit)·scale` with `scale ∝ zoom`, so
/// holding the point under `at` still across a zoom by the *effective* factor `k` means the whole
/// view slides by `pan' = k·pan + (1 − k)(at − centre)`. Only when the user asks for it:
/// `zoom_to_cursor` off is the modelling viewport's own centre-anchored zoom.
fn zoom_about(mut orbit: Orbit, k: f32, at: Pos2, centre: Pos2, at_cursor: bool) -> Orbit {
    let before = orbit.zoom;
    orbit.zoom = (before * k).clamp(ZOOM_MIN, ZOOM_MAX);
    // The clamp may have taken part of the step: the pan has to follow what the zoom actually
    // did, or the picture creeps sideways at the end stops.
    let k = if before > 0.0 { orbit.zoom / before } else { 1.0 };
    if at_cursor && k.is_finite() && k != 1.0 {
        orbit.pan = orbit.pan * k + (at - centre) * (1.0 - k);
    }
    orbit
}

impl State {
    pub fn new() -> Self {
        State {
            setup_form: SetupForm::default(),
            depth: String::new(),
            out_path: String::new(),
            op: Op::Pocket,
            panel: Panel::Setup,
            return_to: Panel::Setup,
            post: Post::Carvera,
            ..State::default()
        }
    }

    /// Show `panel`, remembering the column the page took over when it is the Machine & Tooling
    /// page: its close goes back to the panel the operator was on, not to one they never chose.
    /// Every route to a panel — a click on the column's tab, the ribbon's Tool Library button, the
    /// control port's `ui.manufacture {panel}` — comes through here, so the keyboard and the port
    /// cannot disagree about where "back" is.
    pub(super) fn show(&mut self, panel: Panel) {
        if panel == Panel::Machine && self.panel != Panel::Machine {
            self.return_to = self.panel;
        }
        self.panel = panel;
    }

    /// Leave the Machine & Tooling page for the column it was opened from, the way its header's
    /// close and the Escape key both do. `true` when a page was open, so the caller can swallow
    /// the key that closed it instead of letting it clear a selection behind the page.
    pub(super) fn leave_page(&mut self) -> bool {
        if self.panel != Panel::Machine {
            return false;
        }
        let back = self.return_to;
        self.show(if back == Panel::Machine { Panel::Setup } else { back });
        true
    }
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum Panel {
    #[default]
    Setup,
    Toolpaths,
    Simulate,
    Post,
    /// The Machine & Tooling page: the machine, the rack, the library and the tool in detail.
    Machine,
}

impl Panel {
    pub(super) const ALL: [Panel; 5] = [Panel::Setup, Panel::Toolpaths, Panel::Simulate, Panel::Post, Panel::Machine];

    /// The panel's own name, used for the button label and the panel's id salt.
    pub fn id(self) -> &'static str {
        match self {
            Panel::Setup => "setup",
            Panel::Toolpaths => "toolpaths",
            Panel::Simulate => "simulate",
            Panel::Post => "post",
            Panel::Machine => "machine",
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Panel::Setup => "ui.manufacture_panel_setup",
            Panel::Toolpaths => "ui.manufacture_panel_toolpaths",
            Panel::Simulate => "ui.manufacture_panel_simulate",
            Panel::Post => "ui.manufacture_panel_post",
            Panel::Machine => "ui.manufacture_panel_machine",
        }
    }
}

/// The controls panel a control request names, `simulate` or `post`.
pub fn panel_from_id(id: &str) -> Option<Panel> {
    Panel::ALL.into_iter().find(|p| p.id() == id)
}

/// Show a panel of the controls column, the way a click on its tab would. One function for every
/// route to a panel, so the ribbon, the column's tabs, the control port and the page's own close
/// agree about where "back" is.
pub fn show_panel(app: &mut SolveApp, panel: Panel) {
    app.manufacture.show(panel);
}

/// Leave a full-page view of the workspace, back to the column it was opened from.
///
/// The Machine & Tooling page is the one view here that is a page rather than a column. Its
/// header's close and the Escape key both call this; the control port's
/// `ui.manufacture {panel: "setup"}` calls [`show_panel`], which is the same switch underneath —
/// so "leave the page" has one definition and the keyboard can do what only the port could
/// (#t_9996923a: the operator left the page by closing the window).
pub fn close_page(app: &mut SolveApp) -> bool {
    app.manufacture.leave_page()
}

/// The Escape key on a full-page view: close the page and swallow the press.
///
/// `false` when no page is open, so the key goes on to the design's own handling. When one is, the
/// event is dropped as well as consumed — egui hands a frame's events to a second layout pass, and
/// a selection left in the viewport behind the page must not be cleared by the same keystroke
/// that left the page.
pub fn escape(app: &mut SolveApp, ctx: &egui::Context) -> bool {
    if !active(app) || app.manufacture.panel != Panel::Machine {
        return false;
    }
    // The same two steps the File menu takes to keep its Escape to itself.
    ctx.input_mut(|i| {
        i.consume_key(egui::Modifiers::NONE, egui::Key::Escape);
        i.raw.events.retain(|event| {
            !matches!(
                event,
                egui::Event::Key { key: egui::Key::Escape, modifiers, .. } if modifiers.matches_logically(egui::Modifiers::NONE)
            )
        });
    });
    close_page(app)
}

/// Open the Machine & Tooling page, the way its ribbon button does — with the add form already
/// open when the button was Add Tool rather than Tool Library.
pub fn open_tooling(app: &mut SolveApp, add: bool) {
    show_panel(app, Panel::Machine);
    if add && app.manufacture.tooling.form.is_none() {
        app.manufacture.tooling.form = Some(ToolForm::new_tool(app.manufacture.library.as_ref()));
        app.manufacture.tooling.error = None;
    }
}

/// Which panel the controls column is showing.
pub fn panel(app: &SolveApp) -> Panel {
    app.manufacture.panel
}

/// Draw the workspace: the cut drawn over the model on the left, the controls in the app's own right
/// panel. The panel is a real `SidePanel` so it lays out under the ribbon however the window is
/// sized, and the cut is painted in the foreground layer so the GPU's viewport pass (which paints
/// after the UI) cannot cover it.
pub fn show(app: &mut SolveApp, ui: &mut egui::Ui) {
    let ctx = ui.ctx().clone();
    // The job can change without this panel: the control channel, an undo, another window. Read
    // it back every frame — the job is a page of JSON, the motion is not — and rebuild the
    // picture only when the operations stop matching. Without this the workspace keeps playing
    // the job it used to have: the panel says one minute fifty-four while the timeline runs one
    // minute twenty-eight, and the part on screen is the previous operation.
    poll_job(app);
    // The overlay's flags are the session's (`cam.view`), and the panel draws a copy of them:
    // one source of truth, so a checkbox and a command cannot disagree about what a capture
    // contains.
    app.manufacture.layers = app.session.cam_view.clone();
    app.manufacture.sim.step(&ctx, app.manufacture.path.as_ref().map_or(0.0, |p| p.seconds));
    // The picture is at the end of the program: judge it against the part, once per program.
    check_played_out(app);
    // The POST page's preflight: what the Export button would write, read from the plan once per
    // program. Here rather than in the panel's draw because it runs an engine command, which needs
    // the whole app — and because a key that has not changed must cost nothing while the page is
    // open and nothing at all while it is not.
    seat_preflight(app);
    // **Can the rack cut this part at all?** Asked before there is a toolpath to judge, on the page
    // where the rack and the blank are set: the operator decides what to buy from this answer, and
    // the Post preflight repeats it because the operator is the one at the machine.
    machinability::seat(app);

    // The ribbon is painted over this same area, so the controls start below it.
    let area = ui.max_rect();
    let top = area.top() + crate::toolbar::ribbon_height(app.preferences.ribbon_labels);
    // The page ends above the strips the shell draws along the window's bottom edge — History and
    // the status bar — even though `ui.max_rect()` runs to that edge. A rack row laid out against
    // the window's edge is drawn *under* the strip and cannot be clicked there: the strip's own
    // widgets take the pointer, so a handle published for the row named a point that hit the
    // strip (#t_47b067ab). The page now stops where the strip begins, the rack scrolls instead.
    let mut bottom = area.bottom();
    if let Some(history) = app.shell.history.filter(|_| app.ui.show_timeline) {
        bottom = bottom.min(history.top());
    }
    if let Some(bar) = app.shell.status_bar.filter(|_| crate::status_bar::shown(app)) {
        bottom = bottom.min(bar.top());
    }
    // **And whatever the shell is about to draw along the bottom edge.** `shell.history` is the
    // rect the History strip *painted* last frame; a strip the shell has planned but not drawn yet
    // leaves it `None`, and a rack row laid out against the window edge then sits under a strip
    // that takes the pointer: the Library button paints, publishes a handle, and ignores the click
    // (#t_47b067ab, and the two picker tests that found it). The bottom sections are planned before
    // this frame is drawn, so they are asked there — the same clamp `shell::bottom_readout_rect`
    // holds the stock readouts to.
    let mut full = Rect::from_min_max(pos2(area.left(), top), pos2(area.max.x, bottom.max(top)));
    full.max.y = crate::shell::bottom_readout_rect(app, full).max.y.max(full.min.y);
    let side = Rect::from_min_max(pos2(full.right() - SIDE_WIDTH, full.top()), full.max);

    let mut state = std::mem::take(&mut app.manufacture);
    // The Machine & Tooling page is a page, not a column: it takes the whole area under the
    // ribbon, which is what "a machine and tooling menu at the top of the page" asked for. The
    // stock stays out of it — this page describes and edits tooling, it does not plan.
    if state.panel == Panel::Machine {
        app.manufacture = state;
        tooling::page(app, ui, full);
        return;
    }
    ui.painter().rect_filled(side, 0, solidcraft_theme::Tokens::get().panel);
    let mut side_ui = ui.new_child(egui::UiBuilder::new().max_rect(side).id_salt("manufacture_side"));
    side_ui.set_width(SIDE_WIDTH);
    let actions = controls(&mut state, &mut side_ui);
    app.manufacture = state;
    draw_stock(app, ui);
    apply(app, actions);
}

#[cfg(test)]
#[path = "../manufacture_view_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod view_tests;

/// The cone operations' own tests. A separate file from the frame's because they drive the
/// toolpaths form, not the picture.
#[cfg(test)]
#[path = "../manufacture_lettering_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod lettering_tests;

/// The deburr form's own tests: the chip, the rims `cam.edges` reports, the break, the bit, and
/// what the card says about the bevel the pass left.
#[cfg(test)]
#[path = "../manufacture_deburr_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod deburr_tests;

/// The rest form's own tests: the chip, the threshold, the source, the reference cutter, the four
/// areas the plan measured, and the program the panel builds against the one MCP builds.
#[cfg(test)]
#[path = "../manufacture_rest_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod rest_tests;
