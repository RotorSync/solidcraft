//! `manufacture` — post.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum Post {
    #[default]
    Carvera,
    Grbl,
}

impl Post {
    pub(super) fn id(self) -> &'static str {
        match self {
            Post::Carvera => "carvera",
            Post::Grbl => "grbl",
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Post::Carvera => "ui.manufacture_post_carvera",
            Post::Grbl => "ui.manufacture_post_grbl",
        }
    }
}

pub(super) fn post(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    if state.job.is_none() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_no_job")).size(t.font_small).color(t.text_dim));
        return;
    }
    // **The machinability verdict, at the top of Post.** Setup is where the decision to buy a
    // cutter is usually made, but the program is written here and the operator standing at the
    // machine is the one who finds out the rack does not hold what the drawing needs. It is drawn
    // before the path, the dialect and the air cut — those controls assume a part that can be cut
    // at all — and whether or not a program is postable yet.
    super::machinability::block(state, ui, true);
    ui.horizontal(|ui| {
        for post in [Post::Carvera, Post::Grbl] {
            if crate::ui_kit::choice_chip(ui, post.label(), &solidcraft_ui_text::tr(post.label()), state.post == post).clicked() {
                state.post = post;
            }
        }
    });
    ui.add_space(t.space_8);
    labelled(ui, "ui.manufacture_out_path", &mut state.out_path);
    // **The one cutter the program will not stop for — and therefore never measures.** Repeated here
    // because this is the card the operator reads with his hand on Export: the file that comes out
    // has no `M6` for it, so no fixed-setter pass, no `G43`, no length. Whatever Z was touched off
    // is what the machine believes.
    let by_hand: Vec<String> = state
        .job
        .as_ref()
        .and_then(|j| j["tools"].as_array())
        .into_iter()
        .flatten()
        .filter(|t| t["hand_loaded"].as_bool().unwrap_or(false))
        .map(|t| format!("T{}", t["slot"].as_i64().unwrap_or(0)))
        .collect();
    if !by_hand.is_empty() {
        ui.label(
            egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_post_hand_loaded", &[("slots", &by_hand.join(", "))]))
                .size(t.font_small)
                .color(t.warning),
        );
    }
    // **A two-sided job posts two files, and this card says which one the button writes.** The
    // name on the card carries the setup, and the setup is the page's: an operator who switched to
    // B and pressed Export gets B's program, in B's file, and neither file overwrites the other.
    if state.setup_count() > 1 && !state.out_path.trim().is_empty() {
        let letter = setup_letter(state.setup);
        let path = program_path(&state.out_path, letter);
        detail(
            ui,
            "ui.manufacture_post_setup",
            &format!("{} {} · {path}", solidcraft_ui_text::tr("ui.manufacture_setup_group"), letter.to_ascii_uppercase()),
        );
    }
    ui.add_space(t.space_8);
    // The air cut is chosen *here*, before the file is written, and the panel says what it is
    // about to post: a checkbox, the lift, and the exact line the program will carry. An operator
    // who is about to prove a machine reads it before the button, not in the file afterwards.
    air_cut_form(state, ui);
    ui.add_space(t.space_8);
    // What the last post's check wanted the operator to know — a heavy cut, a chipload outside the
    // band, a hole beside a clamp. Advice, above the button: never a second click, never a block.
    advice(state, ui);
    // **What the button is about to write.** Once there is a program and a place to put it, the
    // card says what that file is — the check's verdict, its size, the Z range it cuts, the tools
    // it changes between, the tabs it leaves, how long it takes and the machine's own zero offsets
    // — computed from the plan on every change, not carried over from the last file written.
    let operations = operations_on_page(state);
    let destination = !state.out_path.trim().is_empty();
    let computed = state.path.as_ref().is_some_and(|path| !path.moves.is_empty());
    let ready = operations > 0 && destination;
    if ready {
        preflight_block(state, ui);
        ui.add_space(t.space_8);
    }
    // **Which of the two things this card needs is missing, said in its own words.** The button used
    // to be gated on the window's own computed path *and* the Program file box at once, and one
    // sentence covered both: a job holding a toolpath made over the control port and a card with
    // nowhere to write both read "add a toolpath before posting", which was false for either. The
    // two are separate now, and so are their lines — and the path is not a gate at all, because the
    // engine plans the program from the job's own operations when it posts: pressing Export on a job
    // whose toolpath was made elsewhere is the first press, not a click that has to be earned first.
    ui.add_enabled_ui(ready, |ui| {
        let export = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_export"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:export", export.rect.center());
        if export.clicked() {
            // The plain press: the check stands in front of the post, and what it refuses is shown
            // below with the one control that can overrule it. A program it passes writes on this
            // one press — no confirmation, no dialog, no second click.
            actions.push(Action::Export(false));
        }
    });
    if operations == 0 {
        // Nothing to post, and the engine says so too: a job with no operation on the setup on
        // screen has no program. Name that, and put the panel that adds one beside it.
        waiting(ui, "ui.manufacture_export_needs_operation");
        let add = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_panel_toolpaths"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:post_toolpaths", add.rect.center());
        if add.clicked() {
            actions.push(Action::Show(Panel::Toolpaths));
        }
    } else if !destination {
        // There *is* a program; there is nowhere to write it. The default is offered where the
        // operator reads the sentence, so the card is one press away from ready.
        waiting(ui, "ui.manufacture_export_needs_destination");
        if let Some(default) = state.out_path_default.clone() {
            let use_it = crate::ui_kit::button(ui, solidcraft_ui_text::format("ui.manufacture_out_path_use", &[("path", &default)]), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("manufacture:out_path_use", use_it.rect.center());
            if use_it.clicked() {
                state.out_path = default;
            }
        }
    } else if !computed {
        // The program is there and its destination is there; what this *window* has not done is
        // compute the path it draws. Export does not need it (the engine plans from the job), and
        // the button here is how an operator sees it in the viewport and the simulator first.
        waiting(ui, "ui.manufacture_export_not_computed");
        let compute = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_post_compute"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:post_compute", compute.rect.center());
        if compute.clicked() {
            actions.push(Action::ComputePath);
        }
    }
    // What the check said: a refusal as one row per failure and the way past it, or the marker that
    // says the program on the card was written over a failed check.
    gate_panel(state, ui, actions);
}

/// The line under the post button that says what the button is waiting for.
fn waiting(ui: &mut egui::Ui, key: &str) {
    let t = solidcraft_theme::Tokens::get();
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim)).wrap());
}

/// How many operations the *program this page's button writes* has. A two-sided job is two
/// programs — and a rotary job one per index — so side B's card says "no operation yet" until side
/// B has one, however busy side A is. The count is by the same rule `Action::Export` names the
/// setup by, so a card that reads one operation is a card whose button writes that one operation.
pub(super) fn operations_on_page(state: &State) -> usize {
    let Some(job) = state.job.as_ref() else { return 0 };
    let Some(operations) = job["operations"].as_array() else { return 0 };
    if state.setup_count() > 1 {
        let letter = setup_letter(state.setup).to_string();
        operations.iter().filter(|op| op["setup"].as_str() == Some(letter.as_str())).count()
    } else {
        operations.len()
    }
}

/// Where the program goes when the operator has not said: the document's own folder and name with
/// `.nc` beside it, which is where an operator looks for the file they just posted.
///
/// A design that has never been saved has no folder of its own, so the default is the home folder
/// and the job's own name — the shape the setup sheet's default already takes (`~/<job name>.html`).
/// The path is put in the box before it is used, so nothing is ever written somewhere the operator
/// has not seen.
pub(super) fn program_default(document: &str, job: Option<&Value>) -> Option<String> {
    let document = document.trim();
    if !document.is_empty() {
        let path = std::path::Path::new(document);
        let stem = path.file_stem().map(|s| s.to_string_lossy().to_string()).filter(|s| !s.is_empty()).unwrap_or_else(|| "program".to_string());
        let dir = path.parent().map(|d| d.to_string_lossy().trim_end_matches('/').to_string()).unwrap_or_default();
        return Some(if dir.is_empty() { format!("{stem}.nc") } else { format!("{dir}/{stem}.nc") });
    }
    // No document yet: the job names the program, in the home folder.
    let job = job.filter(|job| !job.is_null())?;
    let home = std::env::var("HOME").ok().filter(|home| !home.trim().is_empty())?;
    let name = job_file_name(job);
    Some(format!("{}/{}.nc", home.trim_end_matches('/'), file_stem(&name)))
}

/// Fill the Program file box from the document, so an untouched card is ready to post.
///
/// Called every frame and cheap: the box is filled when this document's default has not been
/// offered yet, or when the document changed under it (an Open, a Save As) — and only while the box
/// still holds what was put there. A path the operator typed is theirs, and one they cleared is
/// left cleared while the document stays the one they cleared it on: the card then says where the
/// program would go and offers the default back as a button.
pub(super) fn prefill_program_file(app: &mut SolveApp) {
    // Another design's job is not this design's name: `poll_job` adopts the new document's job
    // later in the same frame, and the default is offered from the next one.
    if app.manufacture.doc != app.session.document_id {
        return;
    }
    let document = app.session.path.clone().unwrap_or_default();
    let default = program_default(&document, app.manufacture.job.as_ref());
    let state = &mut app.manufacture;
    let typed = state.out_path.trim().to_string();
    // Is the box still ours? Empty, or holding the default that was put in it.
    let untouched = typed.is_empty() || state.out_path_default.as_deref() == Some(typed.as_str());
    let offer = state.out_path_of != document || (typed.is_empty() && state.out_path_default.is_none());
    if let Some(default) = default {
        if offer && untouched {
            state.out_path = default.clone();
        }
        state.out_path_default = Some(default);
    }
    state.out_path_of = document;
}

/// What the check said about a post, in the rows the POST card prints.
///
/// `cam.gcode.export` runs `cam.verify` in front of every post: a program with a failing finding
/// writes no file, and the only way past it is `force: true`. The refusal is a paragraph — the
/// verdict, the count, one line per failure, and the sentence that names the override — and the
/// panel used to drop the whole thing into the error line, where it read as a wall and the way
/// past it was spelled as a command-line flag the panel did not have.
///
/// This is that paragraph as data: one row per failure in the engine's own words, and whether the
/// program on the card was written over them. The rows are split from the same sentences the
/// program's header comment and the setup sheet carry, so the card, the file and the sheet cannot
/// say different things.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PostGate {
    /// The verdict that leads: `GOUGE`, `COLLISION`, `MISSED_MATERIAL`, …
    pub verdict: String,
    /// Which file was judged: `the program`, or `the air cut (every Z word 2.00 mm higher)`.
    pub judged: String,
    /// How many failing findings the check reported, listed or not.
    pub failures: u64,
    /// Findings the check's own limit capped, so a count is never quietly short.
    pub more: u64,
    /// True once the program was written over the check.
    pub forced: bool,
    /// **How many leftover places this job had accepted** when the program was written. Such a
    /// post is not forced: nothing was overridden, and the findings were decisions already recorded
    /// in the job. The card says so, because the file's header and the sheet carry the list.
    pub accepted: u64,
    /// One row per failure.
    pub rows: Vec<FindingRow>,
}

/// One failing finding, in the parts a row shows.
///
/// Every part is the engine's own text — this type splits `CamFinding::line` at the separators
/// it is written with and never rephrases it — so a row here, the line in the program's header and
/// the line on the setup sheet are one sentence.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FindingRow {
    /// What was hit and where in the file: `line 2147, collet & holder vs. vise jaw at Z −3.20`.
    pub what: String,
    /// The operation that made the move: `pocket-1`.
    pub op: String,
    /// The move in the program: `move 4121`.
    pub step: String,
    /// How deep and which way: `2.10 mm into a fixture`, `0.40 mm into the part`.
    pub how: String,
    /// Where it is: `at (12.00, 0.00, −3.20)`.
    pub point: String,
    /// The same place as two numbers, when the row carries one: what `cam.verify.accept` takes. A
    /// finding with no place (`load`, `exceeds_flute`) has none, and no row of that kind offers an
    /// acceptance.
    pub at: Option<[f64; 2]>,
    /// What to change, in the engine's sentence.
    pub advice: String,
}

/// A refusing post read back into rows, or `None` when the failure was something else — a path
/// that cannot be written, a post that does not exist, a job with no operation.
///
/// The test of "this is the gate's own refusal" is the one the card names: the error says
/// `cam.verify` and a verdict, and counts the failing findings. A readback fault names the post
/// instead, and a bad path names the file; neither is a check the operator can look at and overrule.
pub(super) fn gate_refusal(text: &str) -> Option<PostGate> {
    let head = text.lines().find(|line| line.contains("`cam.verify` says ") && line.contains("failing finding"))?;
    let (before, rest) = head.split_once("`cam.verify` says ")?;
    let (verdict, tail) = rest.split_once(" — ")?;
    let verdict = verdict.trim().to_string();
    let failures = tail.split_whitespace().next().and_then(|n| n.parse::<u64>().ok())?;
    if verdict.is_empty() || failures == 0 {
        return None;
    }
    // The engine wraps a refusal as `invalid parameters for \`cam.gcode.export\`: …`; the sentence
    // that matters starts after that, at "the program was not posted" (or "the air cut …").
    let before = before.trim();
    let sentences = before.rsplit_once(": ").map_or(before, |(_, tail)| tail);
    let mut gate = PostGate {
        judged: sentences.trim().trim_end_matches(':').trim_end_matches(" was not posted").trim().to_string(),
        verdict,
        failures,
        ..PostGate::default()
    };
    // The rows are the paragraph's two-space-indented lines. The last of them may be the check's
    // own note that it stopped listing rather than the end of the findings.
    for line in text.lines() {
        let Some(row) = line.strip_prefix("  ") else { continue };
        let row = row.trim();
        if row.is_empty() {
            continue;
        }
        if let Some(more) = row.strip_prefix("… and ") {
            gate.more = more.split_whitespace().next().and_then(|n| n.parse::<u64>().ok()).unwrap_or(0);
            continue;
        }
        gate.rows.push(finding_row(row));
    }
    // A refusal with nothing listed is not a refusal this panel can show (the count is a fact, the
    // finding is the answer), so it stays in the error line.
    if gate.rows.is_empty() {
        return None;
    }
    Some(gate)
}

/// The last post's reply as the card's marker, when the program was written over a failed check.
///
/// The reply carries the same lines the file's header and the sheet carry, so the marker names the
/// verdict and the count without asking the check again.
pub(super) fn gate_of_reply(check: &Value) -> Option<PostGate> {
    let accepted = check["accepted"].as_array().map_or(0, |a| u64::try_from(a.len()).unwrap_or(u64::MAX));
    if !check["forced"].as_bool().unwrap_or(false) {
        // **An accepted post is not a forced one**, but it is not silent either: the file's header
        // and the sheet carry the places and their reasons, and the card says the same. Nothing is
        // shown for a plain clean post.
        if accepted == 0 {
            return None;
        }
        return Some(PostGate {
            verdict: check["verdict"].as_str().unwrap_or_default().to_string(),
            judged: "the program".to_string(),
            failures: 0,
            more: 0,
            forced: false,
            accepted,
            rows: Vec::new(),
        });
    }
    let rows: Vec<FindingRow> = check["failures"].as_array().into_iter().flatten().filter_map(Value::as_str).map(finding_row).collect();
    let more = check["more"].as_u64().unwrap_or(0);
    // **A count of failures is not a count of the list's overflow.** `more` says how many findings of
    // every severity the check left out; the reply also says how many of those were failures, and
    // that is the number to add to the rows. A reply written before that field existed is read the
    // old way, since a forced post is never silent about being one.
    let unlisted = check["unlisted_failures"].as_u64().unwrap_or(more);
    let lift = check["lift_mm"].as_f64().unwrap_or(0.0);
    Some(PostGate {
        verdict: check["verdict"].as_str().unwrap_or_default().to_string(),
        judged: if lift > 0.0 { format!("the air cut (every Z word {} mm higher)", trim(lift)) } else { "the program".to_string() },
        failures: u64::try_from(rows.len()).unwrap_or(u64::MAX).saturating_add(unlisted),
        more,
        forced: true,
        accepted,
        rows,
    })
}

/// One finding line split into the parts a row shows: `head · op · move N · how · at (…) · why — fix`.
///
/// The last part is the finding's own sentence — what is wrong, an em dash, and what to change —
/// and it is kept whole: its own em dash is not the separator this splits on, and a sentence cut
/// in half is the sentence the operator needed.
pub(super) fn finding_row(line: &str) -> FindingRow {
    let parts: Vec<&str> = line.split(" · ").collect();
    let part = |i: usize| parts.get(i).map_or_else(String::new, |s| s.trim().to_string());
    // `at (x, y, z)` in the stock frame — the two numbers `cam.verify.accept` takes. The check
    // writes an ASCII minus; a page already rounded to two decimals is all an operator needs.
    let at = part(4)
        .strip_prefix("at (")
        .and_then(|p| p.strip_suffix(')'))
        .and_then(|p| {
            let nums: Vec<f64> = p.split(", ").filter_map(|n| n.trim().replace('\u{2212}', "-").parse::<f64>().ok()).collect();
            (nums.len() == 3).then(|| [nums[0], nums[1]])
        });
    FindingRow {
        what: part(0),
        op: part(1),
        step: part(2),
        how: part(3),
        point: part(4),
        at,
        advice: parts.get(5..).map(|rest| rest.join(" · ")).unwrap_or_default(),
    }
}

/// Whether a row is **leftover material** — unfinished work rather than a broken part — and so the
/// one kind of finding an operator can accept in the job's own record.
///
/// The kind is the word in the row's head, exactly as [`CamFinding::line`](crate::schema::cam::CamFinding)
/// spells it, so this reads the engine's own text rather than a category kept beside it. A gouge, a
/// collision, a cut through the part or a machine limit is a fault: no row of those kinds offers a
/// control.
pub(super) fn row_is_leftover(row: &FindingRow) -> bool {
    row.what.contains("missed_material") || row.what.contains("unfinished_allowance")
}

/// Whether a finding row is a deburr's **edge still standing**: unfinished work rather than a
/// broken part.
///
/// The gate is read back out of the engine's own sentence (`gate_refusal`), so the kind is the word
/// in the row's head — `edge_left`, or `line 2147, edge_left`. The check ranks it with
/// `missed_material` (the part is whole, one more pass finishes it), and the card draws it in the
/// warning colour for that reason while the refusal around it stays the error colour.
pub(super) fn row_is_edge_left(row: &FindingRow) -> bool {
    row.what.contains("edge_left")
}

/// Draw what the check said: a refusal as one row per failure with a **Post anyway** control, or
/// the marker that says the program was posted over it.
pub(super) fn gate_panel(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    let Some(gate) = state.gate.clone() else { return };
    ui.add_space(t.space_8);
    let count = gate.failures.to_string();
    let (verdict, judged) = (gate.verdict.as_str(), gate.judged.as_str());
    if gate.forced {
        // The marker: the file exists, and it carries the override — the same facts its header and
        // the sheet carry. It stays until the job changes or a clean post replaces it.
        let key = if gate.failures == 1 { "ui.manufacture_post_forced_one" } else { "ui.manufacture_post_forced_many" };
        let line = ui.label(egui::RichText::new(solidcraft_ui_text::format(key, &[("verdict", verdict), ("count", &count)])).strong().color(t.warning));
        crate::scenario::publish_handle("manufacture:post_forced", line.rect.center());
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_forced_where")).size(t.font_small).color(t.text_dim)).wrap(),
        );
    } else if gate.accepted > 0 && gate.rows.is_empty() {
        // **Written with accepted leftovers, not over a check.** Nothing was overridden: the places
        // the check still names are decisions recorded in the job, and the file's header and the
        // sheet carry them with their reasons. The card says so in the same words, and offers no
        // "Post anyway" — there is nothing to override.
        let accepted = gate.accepted.to_string();
        let key = if gate.accepted == 1 {
            "ui.manufacture_post_accepted_one"
        } else {
            "ui.manufacture_post_accepted_many"
        };
        let line = ui.label(
            egui::RichText::new(solidcraft_ui_text::format(key, &[("verdict", verdict), ("count", &accepted)]))
                .strong()
                .color(t.text),
        );
        crate::scenario::publish_handle("manufacture:post_accepted", line.rect.center());
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_accepted_where")).size(t.font_small).color(t.text_dim)).wrap(),
        );
    } else {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_refused")).strong().color(t.error));
        let key = if gate.failures == 1 { "ui.manufacture_post_refused_one" } else { "ui.manufacture_post_refused_many" };
        ui.add(
            egui::Label::new(
                egui::RichText::new(solidcraft_ui_text::format(key, &[("judged", judged), ("verdict", verdict), ("count", &count)]))
                    .size(t.font_small)
                    .color(t.error),
            )
            .wrap(),
        );
    }
    ui.add_space(t.space_4);
    // **Leftover material is a decision, so it is made with a sentence.** A row the check calls
    // `missed_material` or `unfinished_allowance` is unfinished work — the part is whole — and the
    // operator may decide the material stands. That decision is recorded in the job, against that
    // one place, so the post stops refusing it and carries the reason in its header and on the
    // setup sheet. The box below is why: an acceptance with no reason is the checkbox this
    // mechanism replaces, and the engine refuses one.
    let accepts_anything = !gate.forced && gate.rows.iter().any(|r| row_is_leftover(r) && r.at.is_some());
    if accepts_anything {
        ui.label(
            egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_accept_why"))
                .size(t.font_small)
                .color(t.text_dim),
        );
        let field = ui.add(
            egui::TextEdit::singleline(&mut state.accept_reason)
                .hint_text(solidcraft_ui_text::tr("ui.manufacture_accept_reason_hint"))
                .desired_width(f32::INFINITY),
        );
        crate::scenario::publish_handle("manufacture:accept_reason", field.rect.center());
        field.on_hover_text(solidcraft_ui_text::tr("ui.manufacture_accept_why_hint"));
    }
    let mut said = String::new();
    for (index, row) in gate.rows.iter().enumerate() {
        // **An edge still square after a deburr is unfinished work, not a broken part.** The check
        // ranks `edge_left` with `missed_material` — the part is whole, the pass is not done — and
        // its sentence names the rim and the length still standing. It is drawn in the warning
        // colour for that reason: the refusal is still the refusal, but this finding is one more
        // pass, not a scrapped blank.
        let unfinished = row_is_edge_left(row);
        // One row across: what was hit and where in the file, the operation, the move, how deep and
        // which way. The sentence that says what to change is under it, because it is a sentence.
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(&row.what).size(t.font_small).color(if gate.forced {
                t.text_dim
            } else if unfinished {
                t.warning
            } else {
                t.error
            }));
            if !row.op.is_empty() {
                ui.label(egui::RichText::new(&row.op).size(t.font_small).strong());
            }
            if !row.step.is_empty() {
                ui.label(egui::RichText::new(&row.step).size(t.font_small).color(t.text_dim));
            }
            if !row.how.is_empty() {
                ui.label(egui::RichText::new(&row.how).size(t.font_small).strong().color(t.warning));
            }
            if !row.point.is_empty() {
                ui.label(egui::RichText::new(&row.point).size(t.font_small).color(t.text_dim));
            }
        });
        if !row.advice.is_empty() && row.advice != said {
            let color = if gate.forced || !unfinished { t.text_dim } else { t.warning };
            ui.add(egui::Label::new(egui::RichText::new(&row.advice).size(t.font_small).color(color)).wrap());
            said.clone_from(&row.advice);
        }
        // **Accept this place, with the reason above** — the leftover kinds only. A gouge, a
        // collision, a cut through the part or a machine limit is a fault, and no acceptance
        // carries one; the engine refuses it even if a caller asks. The command checks that the
        // place really is in this program, writes the record into the job, and answers with what
        // still blocks the post.
        if !gate.forced
            && row_is_leftover(row)
            && let Some(at) = row.at
        {
            let reason = state.accept_reason.trim();
            let ready = reason.chars().count() >= 12 && reason.split_whitespace().count() >= 2;
            ui.add_enabled_ui(ready, |ui| {
                let accept = crate::ui_kit::button(
                    ui,
                    egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_accept_leftover")).size(t.font_small).strong(),
                    crate::ui_kit::Button::Normal,
                );
                crate::scenario::publish_handle(&format!("manufacture:accept_leftover_{index}"), accept.rect.center());
                if accept.clicked() {
                    // **The check's own coordinate, in the check's own box.** The sheet's half
                    // millimetre is for numbers typed off a printed page; this click carries the
                    // finding's full-precision place, so the tightest box the command accepts (its
                    // record's own match radius) is what says *this* place and not the cell beside
                    // it — the cover lid's side-B pair is two presses, never one (t_879a7b3f).
                    actions.push(Action::Accept {
                        at,
                        reason: reason.to_string(),
                        at_tol: Some(solidcraft_engine::schema::cam::ACCEPT_AT_MIN_MM),
                    });
                }
            });
        }
    }
    if gate.more > 0 {
        ui.label(
            egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_post_more", &[("count", &gate.more.to_string())]))
                .size(t.font_small)
                .color(t.text_dim),
        );
    }
    if !gate.forced {
        ui.add_space(t.space_8);
        // The one control that can overrule the check, where the findings are: it appears only when
        // there is something to override, and it re-issues the export the button above just asked
        // for, with `force: true`.
        let anyway = crate::ui_kit::button(
            ui,
            egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_anyway")).strong().color(t.warning),
            crate::ui_kit::Button::Normal,
        );
        crate::scenario::publish_handle("manufacture:post_anyway", anyway.rect.center());
        if anyway.clicked() {
            actions.push(Action::Export(true));
        }
        ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_anyway_what")).size(t.font_small).color(t.text_dim)).wrap());
    }
}

/// The advice the last post carried, in the check's own sentences: a heavy cut, a chipload outside
/// the material's band, a hole beside a clamp. It is drawn above the post button and blocks
/// nothing — the engine never refuses a post for one of these.
pub(super) fn advice(state: &State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    if state.post_warnings.is_empty() {
        return;
    }
    heading(ui, "ui.manufacture_post_advice");
    for warning in &state.post_warnings {
        ui.add(egui::Label::new(egui::RichText::new(warning).size(t.font_small).color(t.warning)).wrap());
    }
    ui.add_space(t.space_8);
}

/// The air cut's form and the dry run's: whether the next program cuts nothing, whether it is the
/// twin written beside the program or the program itself, how far every Z word is lifted, and the
/// line the file will carry — drawn before the file exists.
///
/// **The switch and its explanation are one block.** The switch used to wear the sentence as its
/// own label: a wrapped paragraph with its box at the far end of the first line, sitting under the
/// post card where an operator read it as a warning about the program in hand rather than as help
/// for a control. The label now names the control and the help is the row beneath it — one grey
/// line while the switch is off, the full sentence once it is on, with the lift beside it.
///
/// **Air cut is the program; dry run is its twin.** They share the lift, and choosing one clears
/// the other: posting an air cut writes the lifted program itself, while a dry run writes the same
/// moves beside it as `…_dryrun.nc` and leaves the cutting file exactly as it was. The line under
/// the field is the program's own, built here as the post builds it, so the operator reads the same
/// sentence on the panel, in the file's first line and at the top of the setup sheet.
pub(super) fn air_cut_form(state: &mut State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    ui.scope(|ui| {
        // Tight, so the help reads as this control's and not as the next block's.
        ui.spacing_mut().item_spacing.y = t.space_2;
        ui.horizontal(|ui| {
            let box_row = crate::ui_kit::checkbox(ui, &solidcraft_ui_text::tr("ui.manufacture_air_cut"), &mut state.air_cut);
            crate::scenario::publish_handle("manufacture:air_cut", box_row.rect.center());
            if box_row.clicked() && state.air_cut {
                // The program itself, not the rehearsal beside it: one mode at a time.
                state.dry_run = false;
            }
            let dry = crate::ui_kit::checkbox(ui, &solidcraft_ui_text::tr("ui.manufacture_dry_run"), &mut state.dry_run);
            crate::scenario::publish_handle("manufacture:dry_run", dry.rect.center());
            if dry.clicked() && state.dry_run {
                state.air_cut = false;
            }
        });
        let key = if state.air_cut { "ui.manufacture_air_cut_help" } else { "ui.manufacture_air_cut_off" };
        let help = ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim)).wrap());
        // The help is the toggle's own: a harness can check it is drawn, and that it sits with the
        // box it explains rather than floating under the button.
        crate::scenario::publish_handle("manufacture:air_cut_help", help.rect.center());
        let key = if state.dry_run { "ui.manufacture_dry_run_help" } else { "ui.manufacture_dry_run_off" };
        let help = ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim)).wrap());
        crate::scenario::publish_handle("manufacture:dry_run_help", help.rect.center());
        if !state.air_cut && !state.dry_run {
            return;
        }
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_air_cut_lift")).size(t.font_small).color(t.text_dim));
            let id = ui.make_persistent_id("manufacture:air_cut_mm");
            let field = ui
                .scope(|ui| {
                    ui.set_max_width(72.0);
                    crate::ui_kit::cell_editor(ui, id, &mut state.air_cut_mm, "", false)
                })
                .inner;
            crate::scenario::publish_handle("manufacture:field:air_cut_mm", field.rect.center());
            let blank = if state.dry_run { "ui.manufacture_dry_run_blank" } else { "ui.manufacture_air_cut_blank" };
            ui.label(egui::RichText::new(solidcraft_ui_text::tr(blank)).size(t.font_small).color(t.text_dim));
        });
        if state.dry_run {
            // The dry run's own line: the lift when the operator named one, or the promise that
            // leaving the field blank lifts by the least that clears — the engine decides that
            // number from the file, so the panel does not pretend to know it before the post.
            let line = if state.air_cut_mm.trim().is_empty() {
                solidcraft_ui_text::tr("ui.manufacture_dry_run_line_blank").to_string()
            } else {
                match air_cut_lift(state) {
                    Some(lift) => solidcraft_ui_text::format("ui.manufacture_dry_run_line", &[("lift", &trim(lift))]),
                    None => solidcraft_ui_text::tr("ui.manufacture_air_cut_bad_mm").to_string(),
                }
            };
            let line = ui.label(egui::RichText::new(line).size(t.font_small).strong().color(t.warning));
            crate::scenario::publish_handle("manufacture:dry_run_line", line.rect.center());
            return;
        }
        match air_cut_lift(state) {
            Some(lift) => {
                let line = ui.label(
                    egui::RichText::new(format!("(AIR CUT — nothing is cut, Z shifted +{} mm)", trim(lift)))
                        .size(t.font_small)
                        .strong()
                        .color(t.warning),
                );
                // A script finds the line by name, so a harness can assert the panel *showed* the air
                // cut before the file was written rather than only that the file says so.
                crate::scenario::publish_handle("manufacture:air_cut_line", line.rect.center());
            }
            None => {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_air_cut_bad_mm")).size(t.font_small).color(t.warning));
            }
        }
    });
}
/// The lift the panel is about to ask for, mm: the number in the field, or the job's own clearance
/// height when the field is blank. `None` when the field holds something that is not a lift — the
/// panel then says so instead of posting a program at a number nobody can read.
pub(super) fn air_cut_lift(state: &State) -> Option<f64> {
    let typed = state.air_cut_mm.trim();
    if typed.is_empty() {
        let park = state.job.as_ref()?["clearance"]["park_z"].as_f64()?;
        return park.is_finite().then_some(park);
    }
    let lift: f64 = typed.parse().ok()?;
    (lift.is_finite() && lift > 0.0).then_some(lift)
}

/// **The program the Export button would write**, in the numbers an operator checks before carrying
/// a file to the machine: the check's verdict and its finding count, the line and byte count, the Z
/// range and how far below the stock top it reaches, the tool changes in run order, the holding
/// tabs, the estimated clock and the machine's own anchor offsets.
///
/// It is `cam.post {preview: true}`'s reply, read into the parts the card draws — the **same** post
/// Export runs, with `written: false`, so the card cannot describe a program the button would not
/// write. Nothing here plans or writes anything: a preview that disagreed with the file it
/// previews would be worse than no preflight at all.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Preflight {
    /// Where the program would go.
    pub path: String,
    /// `cam.verify`'s verdict: `OK`, `UNKNOWN`, or the worst failure upper-cased.
    pub verdict: String,
    /// Failing findings, listed or not — the count the file's header carries.
    pub failures: u64,
    /// Warnings: listed, printed on the sheet, never a reason to hold the post.
    pub warnings: u64,
    /// Lines the program has.
    pub lines: u64,
    /// Bytes it is.
    pub bytes: u64,
    /// The lowest Z it reaches, mm in the stock frame (negative: below the stock top).
    pub min_z: f64,
    /// The highest Z it reaches, mm. The approach and the clearance plane are up here.
    pub max_z: f64,
    /// Cutting distance over the program, mm.
    pub cut_mm: f64,
    /// The ATC slots the file loads, in the order it loads them.
    pub slots: Vec<i64>,
    /// How many times the machine has to change tool to run it.
    pub tool_changes: u32,
    /// Holding tabs it leaves standing.
    pub tabs: u64,
    /// The estimate, as `3m 12s`.
    pub clock: String,
    /// One row per anchor the machine publishes, in the setup sheet's own words.
    pub anchors: Vec<String>,
    /// Whether this file is an air cut, and the lift it carries.
    pub air_cut: bool,
    pub lift_mm: f64,
    /// Whether the reply is the **dry-run twin** rather than the program itself: written beside the
    /// cutting file, which was left untouched. Its path is in `path`, its source in `source`.
    pub dry_run: bool,
    pub source: String,
    /// The least lift that would clear the stock, mm, as the engine computed it from the file.
    pub minimum_lift_mm: f64,
    /// The file's identity in one line: app version, build, job revision, role and export time.
    /// Read from the engine's `identity.summary`, which is composed from the same values the
    /// program's header carries, so the card and the file agree.
    pub identity: String,
    /// When the file on disk was written — set only when the program above *is* a file this card
    /// wrote. A preview has no stamp: there is no file behind it yet.
    pub written: Option<u64>,
}

impl Preflight {
    /// Read a `cam.post` reply into the card's rows, or `None` when the reply is not one (a preview
    /// refused for a reason worth saying is drawn from that reason instead).
    pub(super) fn of(reply: &Value) -> Option<Self> {
        let bytes = reply.get("bytes").and_then(Value::as_u64)?;
        let lines = reply.get("lines").and_then(Value::as_u64)?;
        let check = reply.get("check")?;
        let program = reply.get("program")?;
        // The failures this file was written over: the rows the reply names, plus the ones past the
        // check's list — never the list's whole overflow, which counts warnings too.
        let unlisted = check["unlisted_failures"].as_u64().unwrap_or_else(|| check["more"].as_u64().unwrap_or(0));
        let failures = check["failures"].as_array().map_or(0, Vec::len) as u64 + unlisted;
        // **An air cut's range is the file's, not the plan's.** The program view states where the
        // *planned* program goes; a lifted file sits `lift` above it, and the reply's `air_cut`
        // carries the lowest and highest `Z` words read out of the text. Drawing the plan's
        // numbers under a dry-run heading would put a depth on screen that the file never reaches.
        let air = &reply["air_cut"];
        let air_cut = air["enabled"].as_bool().unwrap_or(false);
        let min_z = if air_cut {
            air["min_z_after"].as_f64().unwrap_or_else(|| program["min_z"].as_f64().unwrap_or(0.0))
        } else {
            program["min_z"].as_f64().unwrap_or(0.0)
        };
        let max_z = if air_cut {
            air["max_z_after"].as_f64().unwrap_or(program["max_z"].as_f64().unwrap_or(0.0))
        } else {
            program["max_z"].as_f64().unwrap_or(0.0)
        };
        Some(Preflight {
            path: reply["path"].as_str().unwrap_or_default().to_string(),
            verdict: check["verdict"].as_str().unwrap_or_default().to_string(),
            failures,
            warnings: check["warnings"].as_array().map_or(0, Vec::len) as u64,
            lines,
            bytes,
            min_z,
            max_z,
            cut_mm: program["cut_mm"].as_f64().unwrap_or(0.0),
            slots: reply["readback"]["slots"]
                .as_array()
                .filter(|slots| !slots.is_empty())
                .or_else(|| program["slots"].as_array())
                .map(|slots| slots.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default(),
            tool_changes: program["tool_changes"].as_u64().unwrap_or(0).min(u64::from(u32::MAX)) as u32,
            tabs: program["tabs"].as_u64().unwrap_or(0),
            clock: program["clock"].as_str().unwrap_or_default().to_string(),
            anchors: reply["anchors"]
                .as_array()
                .map(|rows| rows.iter().filter_map(|row| row["words"].as_str().map(str::to_string)).collect())
                .unwrap_or_default(),
            air_cut,
            lift_mm: air["lift_mm"].as_f64().unwrap_or(0.0),
            dry_run: reply["dry_run"].as_bool().unwrap_or(false),
            source: reply["source"].as_str().unwrap_or_default().to_string(),
            minimum_lift_mm: air["minimum_lift_mm"].as_f64().unwrap_or(0.0),
            identity: reply["identity"]["summary"].as_str().unwrap_or_default().to_string(),
            written: None,
        })
    }

    /// How far below the stock top the program reaches, mm: `0` for a program that never cuts.
    pub(super) fn depth(&self) -> f64 {
        (-self.min_z).max(0.0)
    }

    /// `T1 → T3 → T1`, the cutters the program loads in the order it loads them. Empty when the
    /// file loads none (`M6` outside the document, a program that cuts with the spindle's own tool).
    pub(super) fn slot_order(&self) -> String {
        self.slots.iter().map(|slot| format!("T{slot}")).collect::<Vec<_>>().join(" → ")
    }
}

/// What makes a preview stale: the job (its operations, stock, rack, origin), the setup the page is
/// on, the dialect, the file, and whether the program is an air cut. Everything the reply says is a
/// function of these, so a key that matches is a card that needs no work.
pub(super) fn preflight_key(state: &State) -> Option<u64> {
    use std::hash::{Hash, Hasher};
    let job = state.job.as_ref()?;
    if operations_on_page(state) == 0 {
        return None;
    }
    let params = export_params(state, false, true).ok()?;
    let mut h = std::collections::hash_map::DefaultHasher::new();
    job.to_string().hash(&mut h);
    state.setup.hash(&mut h);
    state.post.id().hash(&mut h);
    params.to_string().hash(&mut h);
    Some(h.finish())
}

/// The parameters Export sends, built once so the preview and the write cannot differ.
///
/// `force` is **Post anyway** (the override, asked for only from the findings panel); `preview`
/// asks the engine to build and check the program without writing it. A path the box cannot mean,
/// and a lift that is not a lift, are refused here with the sentence the card shows.
pub(super) fn export_params(state: &State, force: bool, preview: bool) -> Result<Value, String> {
    let path = expand_home(state.out_path.trim());
    if path.is_empty() {
        return Err(solidcraft_ui_text::tr("ui.manufacture_export_needs_destination").to_string());
    }
    let mut params = json!({ "path": path, "post": state.post.id() });
    // **A two-sided job is two programs.** The post writes the setup on screen, into a file whose
    // name says which one, and the engine's header line says it too: two `cam.post` calls, two
    // files, neither mistaken for the whole job.
    if state.setup_count() > 1 {
        let letter = char::from(b'a' + state.setup.min(25));
        params["setup"] = json!(letter.to_string());
        params["path"] = json!(program_path(&path, letter));
    }
    if force {
        params["force"] = json!(true);
    }
    if state.dry_run {
        // The twin: same program, every Z word lifted, written beside `path`. A typed lift is the
        // operator's own number; blank lets the engine use the least that clears the stock, which
        // it decides from the file itself. `air_cut: true` is never sent here — a dry run already
        // is one, and two numbers for the same lift is exactly what the engine refuses.
        params["dry_run"] = json!(true);
        let typed = state.air_cut_mm.trim();
        if !typed.is_empty() {
            match typed.parse::<f64>() {
                Ok(mm) => params["air_cut_mm"] = json!(mm),
                Err(_) => {
                    return Err(format!("{}: {typed}", solidcraft_ui_text::tr("ui.manufacture_air_cut_bad_mm")));
                }
            }
        }
    } else if state.air_cut {
        let typed = state.air_cut_mm.trim();
        if typed.is_empty() {
            params["air_cut"] = json!(true);
        } else {
            match typed.parse::<f64>() {
                Ok(mm) => params["air_cut_mm"] = json!(mm),
                Err(_) => {
                    return Err(format!("{}: {typed}", solidcraft_ui_text::tr("ui.manufacture_air_cut_bad_mm")));
                }
            }
        }
    }
    if preview {
        params["preview"] = json!(true);
    }
    Ok(params)
}

/// **Read the program the button would write, once per plan.**
///
/// The card draws a preflight; this is where its numbers come from. A key that has not changed
/// costs a hash and a compare; a key that has asks `cam.gcode.export {preview: true}` — the whole
/// post, the check included, writing nothing — and keeps either the numbers or the first reason it
/// refused. Two frames of stability are required first: the check is the expensive half of a post,
/// and a path being typed is a key that changes per keystroke.
pub(super) fn seat_preflight(app: &mut SolveApp) {
    if app.manufacture.panel != Panel::Post {
        return;
    }
    let Some(key) = preflight_key(&app.manufacture) else {
        // Nothing to preflight: no job, no operation on this page, or no destination. Whatever was
        // kept for the last program is not about this card.
        app.manufacture.preflight = None;
        app.manufacture.preflight_reason = None;
        app.manufacture.preflight_of = None;
        app.manufacture.preflight_pending = None;
        return;
    };
    if app.manufacture.preflight_of == Some(key) {
        return;
    }
    if app.manufacture.preflight_pending != Some(key) {
        app.manufacture.preflight_pending = Some(key);
        return;
    }
    // The key was built from these same parameters, so this cannot fail; a lift that is not a
    // number makes no key at all, and the card says so beside the field instead.
    let Ok(params) = export_params(&app.manufacture, false, true) else {
        return;
    };
    let (preflight, reason) = match app.session.execute("cam.gcode.export", &params) {
        Ok(reply) => (Preflight::of(&reply), None),
        Err(e) => (None, Some(first_reason(&e.to_string()))),
    };
    app.manufacture.preflight = preflight;
    app.manufacture.preflight_reason = reason;
    app.manufacture.preflight_of = Some(key);
    app.manufacture.preflight_pending = None;
}

/// The first reason a program cannot be posted, from the engine's refusal.
///
/// A preview that fails is not a wall of text on the card: the refusal is the engine's own, and
/// what the operator needs before the button is the **first** thing wrong with it — the finding
/// that would stop the post, or the one sentence about the destination. The rest is already a
/// press away (`Export`, and the findings panel it raises).
pub(super) fn first_reason(error: &str) -> String {
    let body = error.strip_prefix("invalid parameters for `cam.gcode.export`: ").unwrap_or(error);
    // The check's own refusal: the verdict, the count, and the first finding in full — what it hit,
    // how deep, and what to change.
    if let Some(gate) = gate_refusal(body) {
        let count = gate.failures;
        let mut said = format!("`cam.verify` says {} — {} failing finding{}", gate.verdict, count, if count == 1 { "" } else { "s" });
        if let Some(row) = gate.rows.first() {
            let mut parts: Vec<&str> = Vec::with_capacity(2);
            if !row.what.is_empty() {
                parts.push(&row.what);
            }
            if !row.how.is_empty() {
                parts.push(&row.how);
            }
            if !parts.is_empty() {
                said.push_str(": ");
                said.push_str(&parts.join(" · "));
            }
            if !row.advice.is_empty() {
                said.push_str(" — ");
                said.push_str(&row.advice);
            }
        }
        return said;
    }
    body.lines().next().unwrap_or_default().trim().to_string()
}

/// One row of the preflight: what it is, and the number, in the card's small print.
fn preflight_row(ui: &mut egui::Ui, key: &str, value: &str, color: egui::Color32) {
    let t = solidcraft_theme::Tokens::get();
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
        ui.label(egui::RichText::new(value).size(t.font_small).color(color));
    });
}

/// The preflight block: the program's numbers, or the first reason there is none, or — while the
/// preview is still being made — the fact that it is being made.
pub(super) fn preflight_block(state: &State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    heading(ui, "ui.manufacture_post_preflight");
    // The verdict itself is drawn at the top of the page (it must be readable before the file is
    // named); what follows here are the program's own numbers.
    // **The numbers are for the program in front of the operator.** A job, a setup, a dialect or an
    // air cut that changed since the reply was read is a different program, and the answer to the
    // old question is the stale-number bug this block exists to end: it reads as "being made", not
    // as the last one's figures.
    if preflight_key(state) != state.preflight_of {
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_preflight_reading")).size(t.font_small).color(t.text_dim))
                .wrap(),
        );
        return;
    }
    if let Some(reason) = &state.preflight_reason {
        let words = solidcraft_ui_text::format("ui.manufacture_post_preflight_unpostable", &[("reason", reason)]);
        let line = ui.add(egui::Label::new(egui::RichText::new(words).size(t.font_small).color(t.error)).wrap());
        crate::scenario::publish_handle("manufacture:preflight_refused", line.rect.center());
        return;
    }
    let Some(pf) = &state.preflight else {
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_post_preflight_reading")).size(t.font_small).color(t.text_dim))
                .wrap(),
        );
        return;
    };
    // The verdict leads: it is the one line that decides whether the file is carried to the machine
    // at all, and a failure is the error colour the findings panel below uses.
    let count = pf.failures.to_string();
    let color = if pf.failures == 0 { t.text } else { t.error };
    let mut check = if pf.failures == 0 {
        solidcraft_ui_text::format("ui.manufacture_post_preflight_clean", &[("verdict", &pf.verdict)])
    } else {
        let key = if pf.failures == 1 { "ui.manufacture_post_preflight_failing_one" } else { "ui.manufacture_post_preflight_failing_many" };
        solidcraft_ui_text::format(key, &[("verdict", &pf.verdict), ("count", &count)])
    };
    // Warnings never hold a post — the engine's own ranking — but the check carries them, and a card
    // that hid them here and printed them only after the file was written would be concealing the
    // one thing it knew before the press.
    if pf.warnings > 0 {
        let key = if pf.warnings == 1 { "ui.manufacture_post_preflight_warning_one" } else { "ui.manufacture_post_preflight_warning_many" };
        check.push_str(" · ");
        check.push_str(&solidcraft_ui_text::format(key, &[("count", &pf.warnings.to_string())]));
    }
    preflight_row(ui, "ui.manufacture_post_preflight_check", &check, color);
    // **Who wrote the file, and what it is.** The same values the program's header states, field
    // for field (app version, build, job revision, save time, role, export time), so a file
    // carried to the machine is named by the screen that wrote it — and the other way round.
    if !pf.identity.is_empty() {
        preflight_row(ui, "ui.manufacture_post_preflight_identity", &pf.identity, t.text_dim);
    }
    // The file: lines and bytes, which is what a transfer verifies against.
    let size = solidcraft_ui_text::format("ui.manufacture_post_preflight_program", &[("lines", &pf.lines.to_string()), ("bytes", &pf.bytes.to_string())]);
    preflight_row(ui, "ui.manufacture_post_preflight_lines", &size, t.text);
    // **The dry run's own judgement**, for the file that was actually posted: the lift it carries
    // and the deepest point of the *shifted* program, plus where the twin went and which cutting
    // program it left alone. The verdict and the line/byte count are the rows above, because they
    // are the same verdict and the same count as any other post.
    if pf.dry_run {
        let values = solidcraft_ui_text::format(
            "ui.manufacture_post_preflight_dry_run_values",
            &[("lift", &trim(pf.lift_mm)), ("min", &format!("{:+.2}", pf.min_z))],
        );
        preflight_row(ui, "ui.manufacture_post_preflight_dry_run_row", &values, t.warning);
        let words = solidcraft_ui_text::format("ui.manufacture_post_preflight_dry_run", &[("path", &pf.path), ("source", &pf.source)]);
        let line = ui.add(egui::Label::new(egui::RichText::new(words).size(t.font_small).color(t.warning)).wrap());
        crate::scenario::publish_handle("manufacture:preflight_dry_run", line.rect.center());
    }
    // **The two ends of Z, named.** The row used to print `+10.00 to -10.03 mm — 10.03 mm below the
    // stock top`, and the `+10.00` is the clearance plane the program *retreats to*, not a depth it
    // cuts: read as a range, it is 20 mm of travel for 10 mm of cutting. The retract is its own row
    // in the dim colour (it is travel), and the cut runs from the stock top — `0.00` in the stock
    // frame the depths are measured in — down to the deepest Z word in the file. That depth is the
    // plan's `min_z` against the stock top, never against the clearance plane.
    let retract = solidcraft_ui_text::format("ui.manufacture_post_preflight_retract", &[("max", &format!("{:+.2}", pf.max_z))]);
    preflight_row(ui, "ui.manufacture_post_preflight_retract_to", &retract, t.text_dim);
    let z = if pf.depth() > 0.0 {
        solidcraft_ui_text::format("ui.manufacture_post_preflight_z", &[("min", &format!("{:+.2}", pf.min_z)), ("depth", &format!("{:.2}", pf.depth()))])
    } else {
        // A program with no word below the top cuts nothing: the cut row says so rather than
        // claiming a range of `0.00 to +0.00`.
        solidcraft_ui_text::format("ui.manufacture_post_preflight_z_above", &[("min", &format!("{:+.2}", pf.min_z))])
    };
    let range_label = if pf.air_cut { "ui.manufacture_post_preflight_lowest" } else { "ui.manufacture_post_preflight_range" };
    preflight_row(ui, range_label, &z, t.text);
    // The tools, in the order the file loads them, and how many changes that is. A program that
    // loads none is a program that cuts with the tool in the spindle: the row says so rather than
    // vanishing, because "one cutter, no change" is the answer the operator is looking for.
    let key = match pf.tool_changes {
        0 => "ui.manufacture_post_preflight_tools_none",
        1 => "ui.manufacture_post_preflight_tools_one",
        _ => "ui.manufacture_post_preflight_tools_many",
    };
    let order = if pf.slots.is_empty() { solidcraft_ui_text::tr("ui.manufacture_post_preflight_no_tool").to_string() } else { pf.slot_order() };
    let tools = solidcraft_ui_text::format(key, &[("slots", &order), ("count", &pf.tool_changes.to_string())]);
    preflight_row(ui, "ui.manufacture_post_preflight_tools", &tools, t.text);
    // The tabs, which decide whether the parts stay put on the last pass.
    let key = match pf.tabs {
        0 => "ui.manufacture_post_preflight_tabs_none",
        1 => "ui.manufacture_post_preflight_tabs_one",
        _ => "ui.manufacture_post_preflight_tabs_many",
    };
    let tabs = solidcraft_ui_text::format(key, &[("count", &pf.tabs.to_string())]);
    preflight_row(ui, "ui.manufacture_post_preflight_tabs", &tabs, if pf.tabs == 0 { t.text_dim } else { t.text });
    // The clock, and the distance it spends cutting.
    let clock = solidcraft_ui_text::format("ui.manufacture_post_preflight_time", &[("clock", &pf.clock), ("cut", &format!("{:.1}", pf.cut_mm))]);
    preflight_row(ui, "ui.manufacture_post_preflight_clock", &clock, t.text);
    // The anchors: the two numbers the controller's zero entry asks for, in the sheet's own words.
    for words in &pf.anchors {
        ui.add(egui::Label::new(egui::RichText::new(words).size(t.font_small).color(t.text)).wrap());
    }
    if pf.air_cut {
        let line = if pf.dry_run {
            solidcraft_ui_text::format("ui.manufacture_dry_run_line", &[("lift", &trim(pf.lift_mm))])
        } else {
            format!("(AIR CUT — nothing is cut, Z shifted +{} mm)", trim(pf.lift_mm))
        };
        ui.add(egui::Label::new(egui::RichText::new(line).size(t.font_small).strong().color(t.warning)).wrap());
    }
    // The stamp: this program is a file, and here is when the filesystem says it was written. A
    // preflight has none, because a preview makes no file.
    if let Some(when) = pf.written {
        let stamp = written_at(when);
        let words = solidcraft_ui_text::format("ui.manufacture_post_preflight_written", &[("when", &stamp), ("path", &pf.path)]);
        let line = ui.add(egui::Label::new(egui::RichText::new(words).size(t.font_small).color(t.text_dim)).wrap());
        crate::scenario::publish_handle("manufacture:preflight_written", line.rect.center());
    }
}

/// `2026-11-08 02:41 UTC`, from the file's own mtime (seconds since the epoch).
pub(super) fn written_at(secs: u64) -> String {
    // `2026-11-08T02:41:07Z` is the engine's UTC stamp; the card says the same moment in the words
    // a person reads, and says which zone it is in rather than leaving it implied.
    let iso = solidcraft_engine::crash::utc(secs);
    let date = iso.get(..10).unwrap_or_default();
    let time = iso.get(11..16).unwrap_or_default();
    format!("{date} {time} UTC")
}

/// When the file at `path` was written, seconds since the epoch. `None` in a browser, where the
/// program is written to storage that has no mtime, and `None` for a file the filesystem would not
/// tell us about — in both cases the card simply carries no stamp.
pub(super) fn file_written(path: &str) -> Option<u64> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::fs::metadata(path).ok()?.modified().ok()?.duration_since(std::time::UNIX_EPOCH).ok().map(|d| d.as_secs())
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = path;
        None
    }
}

pub(super) fn labelled(ui: &mut egui::Ui, key: &str, value: &mut String) -> bool {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    let field = crate::ui_kit::cell_editor(ui, ui.make_persistent_id(key), value, "", false);
    // A field a script can find by the name of the number in it, so "type 9000 into the spindle
    // field and press Create job" is something a harness can actually do.
    crate::scenario::publish_handle(&format!("manufacture:field:{}", key.trim_start_matches("ui.manufacture_")), field.rect.center());
    // Whether the operator finished with it: Enter, or a click on the next thing. A number that is
    // a field of the job (`cam.job.set`) is committed here rather than only by a later button.
    field.lost_focus()
}

/// One layer's checkbox in the simulate panel: the label from the catalog, the handle a script
/// clicks by name (`sim:toolpaths`), and the `cam.view` change a click asks for.
pub(super) fn layer_check(ui: &mut egui::Ui, layer: Layer, on: &mut bool, actions: &mut Vec<Action>) {
    let row = crate::ui_kit::checkbox(ui, &solidcraft_ui_text::tr(layer.label()), on);
    crate::scenario::publish_handle(&format!("sim:{}", layer.key()), row.rect.center());
    if row.clicked() {
        actions.push(Action::Layer(layer, *on));
    }
}

pub(super) fn detail(ui: &mut egui::Ui, key: &str, value: &str) {
    let t = solidcraft_theme::Tokens::get();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
        ui.label(egui::RichText::new(value).size(t.font_small));
    });
}

/// `1m 04s`, for the transport under the scrubber.
pub(super) fn cam_clock(seconds: f64) -> String {
    let s = if seconds.is_finite() && seconds.is_finite() && seconds > 0.0 { seconds } else { 0.0 };
    let total = s.round() as u64;
    let (m, sec) = (total / 60, total % 60);
    if m > 0 { format!("{m}m {sec:02}s") } else { format!("{sec}s") }
}
