//! **The plan, computed beside the window** (#t_fa6c5724).
//!
//! `cam.plan` on the operator's two-sided job ran on the window thread for ten to fifteen minutes:
//! the window said "not responding" for the whole of it, the Manufacturing panel could draw nothing,
//! and there was no way to stop it — the one command an operator waits on longest was the one with
//! no progress and no way out. `cam.plan.set` (one operation re-tooled) and `cam.plan.accept` (the
//! rows taken into the job) are the same shape: minutes of engine work behind one click.
//!
//! They run on a worker now, against a **copy of the session** ([`Session::scratch`]):
//!
//! * the panel draws the stage the planner is in, the rows it has written and how long it has been
//!   going, and the window goes on being a window — orbit, scroll, another tab, Cancel;
//! * **Cancel** sets the plan's own stop flag ([`solidcraft_engine::cmd::cam::PlanProgress`]), which
//!   the planner reads between rows; it answers with an error and **nothing of it is applied**;
//! * a worker that **panics** is caught here and answered as a sentence in the panel. The engine may
//!   not panic, and this is what makes that promise survivable rather than fatal: the window, the
//!   design and the unsaved work are untouched, and the operator reads what happened;
//! * the answer is adopted **only if the design and the job are still the ones it was computed
//!   for** (the revision and the job's fingerprint are checked on arrival). A strictly newer design
//!   discards the proposal, saying so — a proposal accepted into a job it does not describe is a
//!   program nobody checked, and that is the one outcome this must never produce;
//! * what is adopted is **the state the command produced**, not a second run of it: the job, the
//!   proposal and the document's own setup are the worker's own objects. The command that was
//!   measured is the command that is applied, so the program accepted is the program the check saw.
//!
//! Meanwhile this window's part-reading cache is **shared** with the copy
//! ( [`solidcraft_engine::cmd::cam::PartTargets`] travels in [`Session::scratch`]), so a plan computed
//! here warms the readings the next one — a re-tool, an accept, a check — measures against.
//!
//! Everything falls back to running the command here: the browser has no worker, and neither has a
//! host where no thread would start. A panel test drives frames rather than threads
//! ([`planning_wait`]), as it does for the tool library.

use super::*;

/// An answer a worker computed against its copy of the session.
struct Answer {
    reply: Result<Value, String>,
    /// The session the command ran on: it holds the job and the proposal the reply describes. These
    /// are moved into the window's session when the answer is adopted.
    session: Box<solidcraft_engine::Session>,
}

/// A plan computing beside the window.
pub struct Planning {
    /// The command that is computing, as the toolbar names the panel's own words for it.
    pub command: &'static str,
    /// When it was asked for, ms ([`crate::now_ms`]).
    pub started: f64,
    /// The design's revision when it was asked for: an answer computed for a design that has since
    /// changed is discarded rather than applied.
    revision: u64,
    /// The job's fingerprint when it was asked for, for the same reason.
    job: String,
    /// How far the planner says it has got — the stage, the rows, and the stop flag this panel's
    /// Cancel sets.
    pub progress: std::sync::Arc<solidcraft_engine::cmd::cam::PlanProgress>,
    done: std::sync::mpsc::Receiver<Answer>,
}

/// What makes a job the one a plan was asked for: what `cam.plan` caches against, read here as the
/// session's own setup document.
fn fingerprint(app: &SolveApp) -> String {
    app.session.cam.as_ref().map(|j| serde_json::to_string(&j.setup).unwrap_or_default()).unwrap_or_default()
}

/// Ask the engine for `command` (`cam.plan`, `cam.plan.set`, `cam.plan.accept`) **beside** the
/// window. `false` when it has to run here — a plan is already computing, the browser, or a host
/// where no worker thread would start.
pub fn start_plan(app: &mut SolveApp, command: &'static str, params: Value) -> bool {
    if app.manufacture.planning.is_some() {
        return false;
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (app, command, params);
        false
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let revision = app.session.revision;
        let job = fingerprint(app);
        let progress = std::sync::Arc::new(solidcraft_engine::cmd::cam::PlanProgress::default());
        // **A copy of the session, not the session.** The window keeps the design; the worker gets
        // the same bodies and the same part-reading cache (which it shares) and its own job and
        // proposal to write into, and hands them back.
        let mut copy = app.session.scratch();
        copy.cam_progress = Some(progress.clone());
        let (tx, done) = std::sync::mpsc::channel();
        let id = command.to_string();
        let spawned = std::thread::Builder::new().name("cam-plan".into()).spawn(move || {
            let reply = caught(|| copy.execute(&id, &params).map_err(|e| e.to_string()));
            let _ = tx.send(Answer { reply, session: Box::new(copy) });
        });
        if spawned.is_err() {
            return false;
        }
        app.manufacture.planning =
            Some(Planning { command, started: crate::now_ms(), revision, job, progress, done });
        true
    }
}

/// What the panel says when the planner itself broke: the sentence, not a dump.
const PANICKED: &str =
    "the planner stopped on an internal fault while it computed; the window, the design and your unsaved work are untouched, and \
     nothing was applied — make the plan again, and report this with the job";

/// **Run the planner's command, and turn a panic into a sentence.**
///
/// The engine's rule is that it does not panic (`skills/solidcraft-crash-safety`), and a fault that
/// breaks that rule must not take the operator's unsaved work with it: run on a worker, a panic is
/// caught here and answered as the message below — the window keeps drawing, the design is untouched,
/// nothing is applied, and the operator reads what happened instead of losing the session. It is the
/// one path the "worker crashes surface as a message" rule has, so it is tested on its own
/// (`the_planner_s_panic_is_a_sentence_and_not_a_dead_window`).
pub(crate) fn caught(run: impl FnOnce() -> Result<Value, String>) -> Result<Value, String> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(run)) {
        Ok(reply) => reply,
        Err(_) => Err(PANICKED.to_string()),
    }
}

/// Take up the answer when it lands, or keep waiting. Called every frame.
pub fn planning_tick(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(planning) = app.manufacture.planning.take() else { return };
    match planning.done.try_recv() {
        Ok(answer) => finished(app, planning, answer),
        Err(std::sync::mpsc::TryRecvError::Empty) => {
            app.manufacture.planning = Some(planning);
            // A frame is about to be owed: the panel's elapsed seconds and stage have to advance
            // while nothing else is being clicked.
            ctx.request_repaint_after(std::time::Duration::from_millis(120));
        }
        // The worker went away without answering (the process is tearing down): say so rather than
        // waiting on a channel nothing will ever write to.
        Err(std::sync::mpsc::TryRecvError::Disconnected) => {
            app.manufacture.error = Some(solidcraft_ui_text::tr("ui.manufacture_plan_worker_gone").to_string());
        }
    }
}

/// Wait for the plan to land, and nothing else — for a script that drives the app frame by frame
/// (`scenario::Harness`), which cannot sit through a worker's own time.
#[cfg(test)]
pub fn plan_running(app: &SolveApp) -> bool {
    app.manufacture.planning.is_some()
}

pub fn planning_wait(app: &mut SolveApp) {
    let Some(planning) = app.manufacture.planning.take() else { return };
    match planning.done.recv() {
        Ok(answer) => finished(app, planning, answer),
        Err(_) => {
            app.manufacture.error = Some(solidcraft_ui_text::tr("ui.manufacture_plan_worker_gone").to_string());
        }
    }
}

/// Stop the plan computing: the planner's own stop flag is set and its answer is abandoned. Nothing
/// of it is applied, and the window answers this frame rather than after the planner does.
pub fn stop_plan(app: &mut SolveApp) {
    let Some(planning) = app.manufacture.planning.take() else { return };
    planning.progress.stop();
    app.manufacture.plan_error = None;
    app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_plan_stopped").to_string());
}

/// What the panel says is happening, for the line under the button: the stage the planner is in,
/// the rows it has written and the seconds it has been going.
pub fn progress_words(planning: &Planning) -> String {
    let stage = planning.progress.stage();
    let rows = planning.progress.rows();
    let secs = ((crate::now_ms() - planning.started) / 1000.0).max(0.0);
    let stage_word: &str = if stage.is_empty() { solidcraft_ui_text::tr("ui.manufacture_plan_starting") } else { stage.as_str() };
    solidcraft_ui_text::format(
        "ui.manufacture_plan_working",
        &[("stage", stage_word), ("rows", &rows.to_string()), ("secs", &format!("{secs:.0}"))],
    )
}

/// The answer is in: adopt it if it still describes this design and this job, and say what it did.
fn finished(app: &mut SolveApp, planning: Planning, answer: Answer) {
    let stale = app.session.revision != planning.revision || fingerprint(app) != planning.job;
    if stale {
        // **A program nobody checked is the one thing this may not post.** The design or the job moved
        // while the planner was working, so the proposal describes a job that is no longer the one on
        // screen; it is dropped, saying so, and the operator asks again on the job they have.
        app.manufacture.plan = None;
        app.manufacture.plan_error = Some(solidcraft_ui_text::tr("ui.manufacture_plan_changed").to_string());
        app.manufacture.status = None;
        return;
    }
    let Answer { reply, session } = answer;
    let reply = match reply {
        Ok(reply) => reply,
        Err(why) => {
            // A refusal is the planner's answer — it is drawn in the card that asked, which is where
            // the operator is looking, and it is kept until the next plan.
            if planning.command == "cam.plan" {
                app.manufacture.plan = None;
                app.manufacture.plan_error = Some(why);
                app.manufacture.error = None;
                app.manufacture.status = None;
            } else {
                app.manufacture.error = Some(why);
            }
            return;
        }
    };
    // **The state the command produced, moved in whole.** Adopting the reply without the job it was
    // computed for would leave the panel showing a proposal for a job the session does not hold.
    app.session.cam = session.cam;
    app.session.cam_plan = session.cam_plan;
    let written = session.doc.cam.clone();
    app.session.doc_mut().cam = written;
    // The job's own view is what the panel draws and what every other card reads: read it here, from
    // the job that was just adopted, and take it as the panel's job — never re-plan it.
    app.manufacture.plan_error = None;
    // **Read the job's own view first, then set the panel state on top of it.** Adopting the job
    // clears the proposal — a proposal belongs to the job it was made for — so doing it after the
    // command's panel state would throw the fresh proposal away and leave the card empty on a plan
    // that had just worked.
    if planning.command != "cam.job" {
        if let Ok(job) = app.run("cam.job", json!({})) {
            super::adopt_job(app, &job);
        }
    }
    match planning.command {
        // **A saved job planned back beside the window** (`cam.job` on a design that carries a setup
        // and no session job). Its reply *is* the job view: the panel takes it, and the proposal on the
        // card — which was made for a job this session did not have — is dropped with it.
        "cam.job" => {
            app.manufacture.error = None;
            app.manufacture.job_error = reply
                .get("restore_error")
                .and_then(Value::as_str)
                .filter(|e| !e.is_empty())
                .map(str::to_string);
            app.manufacture.plan = None;
            super::adopt_job(app, &reply);
            return;
        }
        "cam.plan.set" => {
            app.manufacture.plan = Some(reply);
            app.manufacture.error = None;
            app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_plan_retooled_here").to_string());
        }
        "cam.plan.accept" => {
            app.manufacture.plan = None;
            app.manufacture.error = None;
            let taken = reply["accepted"].as_array().map(Vec::len).unwrap_or(0);
            app.manufacture.status =
                Some(format!("{} {taken}", solidcraft_ui_text::tr("ui.manufacture_plan_taken")));
            // What is still on the table is a proposal again — computed beside the window this time,
            // so taking one row of sixty does not freeze it for the price of a second full plan.
            let left = reply["remaining"].as_array().map(Vec::len).unwrap_or(0);
            let again = if app.manufacture.setup == 0 { json!({}) } else { json!({ "setup": app.manufacture.setup }) };
            if left > 0 {
                let _ = start_plan(app, "cam.plan", again);
            }
        }
        _ => {
            let report = super::plan_report(&reply);
            app.manufacture.plan = Some(reply);
            app.manufacture.error = None;
            // The line that answers "did it do everything?": the count of features, not the count of
            // operations the planner happened to split them into.
            app.manufacture.status = Some(report.coverage);
        }
    }
}
