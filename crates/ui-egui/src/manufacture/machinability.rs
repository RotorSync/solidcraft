//! The **machinability verdict**: what this part needs that the rack cannot give it, shown before
//! an operation exists.
//!
//! The measurement is the engine's (`cam.machinability`): one tessellation, one rasterisation, and
//! a finding per requirement it cannot meet. This module decides *when* to ask — the job changed,
//! or a page that shows the verdict was opened — and *how* the answer reads on the page. It never
//! interprets a number: the finding's own words are printed, so the panel cannot say something the
//! command did not.
//!
//! Two places read it and they read the *same* cached reply: the Setup page, where the operator
//! decides what to buy or how to change the drawing before planning anything, and the Post
//! preflight, where the same verdict is repeated because the operator standing at the machine is
//! the person the missing cutter belongs to.

use serde_json::Value;

use super::*;

/// The key a verdict is about: the job, whose rack and blank the rules read, and its face — all in
/// the fingerprint the panel already keeps for the job itself.
fn key(state: &State) -> Option<String> {
    let job = state.job.as_ref()?;
    Some(format!(
        "{}|{}/{}",
        fingerprint(Some(job)),
        job["body"].as_str().unwrap_or_default(),
        job["face"].as_u64().unwrap_or_default()
    ))
}

/// Ask the engine for the verdict when the job has changed since the last one — and only then.
///
/// The call costs a tessellation, so it is not made on every frame: the key is remembered for one
/// frame first (like the post preflight), which also keeps typing in a setup field from spending a
/// measurement per keystroke.
pub(super) fn seat(app: &mut SolveApp) {
    let shown = matches!(app.manufacture.panel, Panel::Setup | Panel::Post);
    let key = if shown { key(&app.manufacture) } else { None };
    let Some(key) = key else {
        app.manufacture.mach = None;
        app.manufacture.mach_error = None;
        app.manufacture.mach_of = None;
        app.manufacture.mach_pending = None;
        return;
    };
    if app.manufacture.mach_of.as_deref() == Some(key.as_str()) {
        return;
    }
    if app.manufacture.mach_pending.as_deref() != Some(key.as_str()) {
        app.manufacture.mach_pending = Some(key);
        return;
    }
    match app.session.execute("cam.machinability", &json!({})) {
        Ok(reply) => {
            app.manufacture.mach = Some(reply);
            app.manufacture.mach_error = None;
        }
        Err(e) => {
            app.manufacture.mach = None;
            app.manufacture.mach_error = Some(first_sentence(&e.to_string()));
        }
    }
    app.manufacture.mach_of = Some(key);
    app.manufacture.mach_pending = None;
}

/// The engine's own sentence, without the command prefix a refusal carries.
fn first_sentence(error: &str) -> String {
    let body = error.split_once("`: ").map_or(error, |(_, rest)| rest);
    body.lines().next().unwrap_or_default().trim().to_string()
}

/// The colour the verdict is drawn in: red for a part the rack cannot cut, amber for one it can
/// only cut with care, and the ordinary text ink for a clean answer — a green badge on every part
/// would stop meaning anything.
fn verdict_colour(status: &str) -> egui::Color32 {
    let t = solidcraft_theme::Tokens::get();
    match status {
        "cannot_cut" => t.error,
        "attention" => t.warning,
        _ => t.text,
    }
}

/// The verdict block: a heading, the one-sentence verdict, every finding in the engine's own
/// words, and any check that could not run. `compact` leaves out the per-finding detail for the
/// Post page, where the block is a reminder rather than the place the decision is made.
pub(super) fn block(state: &State, ui: &mut egui::Ui, compact: bool) {
    let t = solidcraft_theme::Tokens::get();
    ui.add_space(t.space_8);
    heading(ui, "ui.manufacture_machinability");
    if state.job.is_none() {
        said(ui, solidcraft_ui_text::tr("ui.manufacture_machinability_none"), t.font_small, t.text_dim, false);
        return;
    }
    if let Some(why) = state.mach_error.as_deref() {
        said(ui, why, t.font_small, t.warning, false);
        return;
    }
    let Some(reply) = state.mach.as_ref() else {
        said(ui, solidcraft_ui_text::tr("ui.manufacture_machinability_running"), t.font_small, t.text_dim, false);
        return;
    };
    let status = reply["status"].as_str().unwrap_or("ready");
    let verdict = reply["verdict"].as_str().unwrap_or_default();
    let colour = verdict_colour(status);
    let response = said(ui, verdict, t.font_small, colour, true);
    crate::scenario::publish_handle("manufacture:machinability", response.rect.center());

    let findings = reply["findings"].as_array().cloned().unwrap_or_default();
    if compact && findings.len() > 3 {
        // The Post page repeats the verdict, not the whole report: the operator has already seen
        // the list on Setup, and the file being posted is the thing on this page.
        said(
            ui,
            solidcraft_ui_text::format(
                "ui.manufacture_machinability_findings_more",
                &[("n", &findings.len().to_string())],
            ),
            t.font_small,
            colour,
            false,
        );
    } else {
        for (i, f) in findings.iter().enumerate() {
            let kind = f["kind"].as_str().unwrap_or_default();
            let severity = f["severity"].as_str().unwrap_or("warning");
            let tint = if severity == "failure" { t.error } else { t.warning };
            let at = f["where"].as_array().cloned().unwrap_or_default();
            let place = solidcraft_ui_text::format(
                "ui.manufacture_machinability_place",
                &[
                    ("kind", kind),
                    ("x", &format!("{:.2}", at.first().and_then(Value::as_f64).unwrap_or(0.0))),
                    ("y", &format!("{:.2}", at.get(1).and_then(Value::as_f64).unwrap_or(0.0))),
                    ("z", &format!("{:.2}", at.get(2).and_then(Value::as_f64).unwrap_or(0.0))),
                ],
            );
            let row = said(ui, place, t.font_small, tint, true);
            crate::scenario::publish_handle(&format!("manufacture:mach_finding:{i}"), row.rect.center());
            // The engine's own sentence, wrapped: a finding clipped at the panel's edge is a
            // finding the operator did not read.
            said(ui, f["measured"].as_str().unwrap_or_default(), t.font_small, t.text, false);
            said(ui, f["rule"].as_str().unwrap_or_default(), t.font_small, t.text_dim, false);
            if let Some(cutter) = f["cutter_that_would_do_it"].as_str().filter(|c| !c.is_empty()) {
                said(ui, cutter, t.font_small, t.accent, false);
            }
            said(ui, f["suggestion"].as_str().unwrap_or_default(), t.font_small, t.text_dim, false);
        }
    }
    // A check that could not look says so, in the same block: silence must not read as approval.
    for c in reply["checks"].as_array().into_iter().flatten() {
        if let Some(why) = c["skipped"].as_str().filter(|w| !w.is_empty()) {
            said(
                ui,
                solidcraft_ui_text::format(
                    "ui.manufacture_machinability_not_checked",
                    &[("check", c["check"].as_str().unwrap_or_default()), ("why", why)],
                ),
                t.font_small,
                t.text_dim,
                false,
            );
        }
    }
    if findings.is_empty() {
        let ran = reply["checks"].as_array().map(|c| c.iter().filter(|c| c["skipped"].is_null()).count()).unwrap_or(0);
        said(
            ui,
            solidcraft_ui_text::format("ui.manufacture_machinability_nothing", &[("checks", &ran.to_string())]),
            t.font_small,
            t.text_dim,
            false,
        );
    }
}

/// One wrapped line of the verdict. `Label::wrap` is what keeps it inside the panel: an unwrapped
/// label lays out on one row and the panel clips it, which loses the measurement the finding is.
fn said(ui: &mut egui::Ui, text: impl Into<String>, size: f32, colour: egui::Color32, strong: bool) -> egui::Response {
    let mut rich = egui::RichText::new(text.into()).size(size).color(colour);
    if strong {
        rich = rich.strong();
    }
    // `wrap()` alone wraps at the panel's *layout* width, which on this side panel is a few pixels
    // wider than its painted rect: the last word of a line then loses its final glyph under the
    // border. A scope narrowed by that margin keeps every character, and keeps the text left
    // aligned (a sized widget would be centred in the row).
    let width = (ui.available_width() - 10.0).max(60.0);
    ui.scope(|ui| {
        ui.set_max_width(width);
        ui.add(egui::Label::new(rich).wrap())
    })
    .inner
}
