//! `manufacture` — rack.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// A pocket row's editor at the width the row gives it: the kit's shared cell editor, clipped to
/// that slot, so narrow numeric cells keep their column instead of taking the row.
pub(super) fn rack_field(ui: &mut egui::Ui, id: egui::Id, value: &mut String, width: f32, hint: &str) -> egui::Response {
    ui.scope(|ui| {
        ui.set_max_width(width);
        crate::ui_kit::cell_editor(ui, id, value, hint, false)
    })
    .inner
}

/// One pocket of the rack, in the strings a person typed.
///
/// Every number is a string so a half-typed value is not rounded away under the cursor; the row is
/// only read when it is committed (the field loses focus or Enter is pressed), and what it posts is
/// `cam.tools.set` with the whole rack — never `cam.job.create`, which would drop the operations.
#[derive(Clone, Default)]
pub struct ToolRow {
    /// Original mount, cleared when a library pick replaces the cutter.
    pub(super) mounted_slot: Option<i64>,
    /// The ATC pocket, as typed: the `T` word the program changes to.
    pub slot: String,
    /// The tool's name, as the setup sheet prints it. Empty lets the library (or the engine) name
    /// the tool, which is what happens the moment a library tool is picked.
    pub name: String,
    /// `flat`, `ball`, `drill`, … — the shape, kept so re-posting a row does not turn a drill flat.
    pub kind: String,
    pub diameter: String,
    pub shank: String,
    pub flutes: String,
    pub rpm: String,
    pub feed: String,
    pub plunge: String,
    pub stepdown: String,
    pub stepover: String,
    /// The library tool this row came from (`tool.library`'s id), or empty when the cutter was
    /// typed in by hand.
    pub library: String,
    /// The library material preset the numbers came from, or empty.
    pub material: String,
    /// This cutter is fitted by hand, not fetched from the ATC: the program posts no `M6` for it
    /// and measures no tool length for it.
    pub hand_loaded: bool,
    /// Whether the operator changed this pocket since the job last answered. A pocket nobody typed
    /// into is posted from the job's own numbers rather than from the six-character field, so an
    /// edit to one tool cannot re-round another one.
    pub edited: bool,
}

impl ToolRow {
    /// One pocket of the job as the form shows it.
    pub(super) fn of(t: &Value) -> ToolRow {
        let num = |v: &Value| v.as_f64().map(|n| trim(n)).unwrap_or_default();
        ToolRow {
            mounted_slot: t["slot"].as_i64(),
            slot: t["slot"].as_i64().map(|n| n.to_string()).unwrap_or_default(),
            name: t["name"].as_str().unwrap_or_default().to_string(),
            kind: t["type_name"].as_str().unwrap_or_default().to_string(),
            diameter: num(&t["diameter"]),
            shank: num(&t["shank"]),
            flutes: t["flutes"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            rpm: num(&t["rpm"]),
            feed: num(&t["feed"]),
            plunge: num(&t["plunge"]),
            stepdown: num(&t["stepdown"]),
            stepover: num(&t["stepover"]),
            library: t["library"].as_str().unwrap_or_default().to_string(),
            material: t["material"].as_str().unwrap_or_default().to_string(),
            hand_loaded: t["hand_loaded"].as_bool().unwrap_or(false),
            edited: false,
        }
    }

    /// The pocket as a number, or `None` while the field is empty, mid-edit or not a pocket.
    ///
    /// `T3` and `t3` are the slot 3: the row reads a pocket in the same two spellings
    /// `cam.job.create` and `cam.tools.set` do, so a slot typed as the program writes it is a
    /// slot and not a typo.
    pub(super) fn number(&self) -> Option<i64> {
        slot_number(&self.slot)
    }

    /// Why this row's pocket is not a pocket, in the engine's own sentence — or `None` when the
    /// field names one (an empty field is the row's place, not a refusal).
    ///
    /// A row whose slot reads `ten` used to be posted as the next slot in the list (`i + 1`): the
    /// typo quietly became a different pocket. The panel says the same words the engine would.
    pub(super) fn slot_refusal(&self) -> Option<String> {
        let typed = self.slot.trim();
        (!typed.is_empty() && slot_number(typed).is_none())
            .then(|| format!("a tool is a slot number (`10`) or its program word (`T10`), not `{typed}`"))
    }
}

/// A pocket as a person typed it: `3`, `T3` or `t3` — the reader `cam.job.create` and
/// `cam.tools.set` use, so the row and the command cannot disagree about what a pocket is.
pub(super) fn slot_number(text: &str) -> Option<i64> {
    text.trim().trim_start_matches(['T', 't']).parse::<i64>().ok()
}

/// Take a job reply as the panel's own: the job, the form filled from it, and the planned motion.
///
/// Every command that changes the job answers with it, and the form follows that answer — but
/// **a field at a time**, never over the operator's typing. What the job actually moved is the
/// engine's to state (a library preset resolving a diameter, a blank the machine measured); a field
/// the reply did not change keeps what was typed into it, which is what makes pressing **Corner**
/// after typing a stock size leave the size alone. See [`SetupForm::adopt`].
pub(super) fn adopt_job(app: &mut SolveApp, reply: &Value) {
    let job = reply["job"].clone();
    if job.is_null() {
        return;
    }
    // The job the form was last filled from: what "did this field move" is measured against.
    let before = app.manufacture.job.clone();
    app.manufacture.setup_form.adopt(&job, before.as_ref());
    app.manufacture.setup_form_of = form_fingerprint(&job);
    // The operation the viewport binds to: the last one in the run, unless the one it was binding
    // to is still there. An operation that was removed takes the binding with it.
    let ids: Vec<String> = job["operations"].as_array().into_iter().flatten().filter_map(|op| op["id"].as_str().map(str::to_string)).collect();
    let keep = app.manufacture.current_op.as_ref().is_some_and(|id| ids.contains(id));
    if !keep {
        app.manufacture.current_op = ids.last().cloned();
    }
    app.manufacture.job = Some(job);
    // A proposal is for the job it was made from: an edit that changes the job drops it, so the
    // list on screen can never be accepted into a job it does not describe (the engine would refuse
    // it anyway — this is the same rule, applied where the operator can see it).
    app.manufacture.plan = None;
    app.manufacture.plan_error = None;
    // The "Create job will drop N toolpaths" question is about the job on screen: a reply that
    // carries a job answers it (the job is no longer the one it was asked about).
    app.manufacture.confirm_create = None;
    // The gate's verdict is about the program the old job would have posted: an edit that changes
    // the job ends it, exactly as it ends the proposal.
    app.manufacture.gate = None;
    app.manufacture.post_warnings.clear();
    refresh_path(app);
}

/// Post the rack as the form holds it (`cam.tools.set`).
///
/// With no job yet there is nothing to set: the rows are then the form the next `Create job` posts,
/// so an edit before that is simply kept.
pub(super) fn post_rack(app: &mut SolveApp) {
    if app.manufacture.job.is_none() {
        return;
    }
    // **A slot that is not a pocket is said, not replaced.** A row whose slot read `ten` used to
    // be posted as its place in the list (`i + 1`) — the typo became a different pocket in one
    // frame and nothing on screen said so. The rows keep exactly what was typed and the refusal
    // is the engine's own sentence, so the panel and `cam.tools.set` refuse a slot in one voice.
    if let Some((i, why)) = app.manufacture.setup_form.tools.iter().enumerate().find_map(|(i, row)| row.slot_refusal().map(|w| (i, w))) {
        app.manufacture.error = Some(format!("rack row {}: {why}", i + 1));
        return;
    }
    let tools = rack_params(&app.manufacture.setup_form.tools, app.manufacture.job.as_ref());
    match app.run("cam.tools.set", json!({ "tools": tools })) {
        Ok(v) => {
            adopt_job(app, &v);
            app.manufacture.error = None;
            app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_rack_set").to_string());
        }
        // A refused rack is the panel's to show: the job is unchanged, and the rows stay as they
        // were typed so the number that was refused is still in front of the operator.
        Err(e) => app.manufacture.error = Some(e),
    }
}

/// Add a pocket in the first slot the rack does not hold, with the last row's numbers.
pub(super) fn add_pocket(app: &mut SolveApp) {
    let slots = machine_slots(&app.manufacture);
    let rows = &mut app.manufacture.setup_form.tools;
    let used: Vec<i64> = rows.iter().filter_map(ToolRow::number).collect();
    let Some(slot) = (1..=slots).find(|n| !used.contains(n)) else { return };
    let mut row = rows.last().cloned().unwrap_or_default();
    row.slot = slot.to_string();
    row.mounted_slot = None;
    row.name = format!("T{slot}");
    // The cutter is the previous row's, by hand: a library pick replaces it, and until then the
    // row is a real pocket the job can hold rather than a placeholder that cannot be planned.
    row.library.clear();
    row.material.clear();
    rows.push(row);
}

/// Drop a row's numbers, so the library tool or material preset picked next fills them in.
pub(super) fn clear_numbers(row: &mut ToolRow) {
    for field in
        [&mut row.diameter, &mut row.shank, &mut row.flutes, &mut row.rpm, &mut row.feed, &mut row.plunge, &mut row.stepdown, &mut row.stepover]
    {
        field.clear();
    }
}

/// The rack as `cam.tools.set` takes it: every row, with the numbers that were typed.
///
/// A field left blank is not sent: that is how a library tool lends its own preset. A name left
/// blank is not sent either, so the library names the tool rather than the panel calling it `T2`.
pub(super) fn rack_params(rows: &[ToolRow], job: Option<&Value>) -> Value {
    let tools = rows
        .iter()
        .enumerate()
        .map(|(i, row)| {
            // A row whose slot is not a pocket never gets here: `post_rack` refuses it, saying
            // which row and in what words, and leaves the text where it was typed. The fallback is
            // a row whose slot field is still empty — its place in the list.
            let slot = row.number().unwrap_or((i + 1) as i64);
            let live = job.and_then(|j| j["tools"].as_array()).and_then(|list| list.iter().find(|t| t["slot"].as_i64() == Some(slot)));
            // A pocket nobody typed into posts the numbers the job already holds. Posting the field
            // instead is what makes an edit to one pocket re-round another: 12 000.0175 rpm is
            // `12000.02` in a six-character cell, and the job would take the rounded figure.
            let mut posted = match live {
                Some(live) if !row.edited && row.mounted_slot == Some(slot) => {
                    let mut tool = serde_json::Map::new();
                    tool.insert("number".to_string(), json!(slot));
                    for key in [
                        "library",
                        "material",
                        "kind",
                        "name",
                        "diameter",
                        "shank",
                        "flutes",
                        "rpm",
                        "feed",
                        "plunge",
                        "stepdown",
                        "stepover",
                        "hand_loaded",
                    ] {
                        if let Some(v) = live.get(key).filter(|v| !v.is_null()) {
                            tool.insert(key.to_string(), v.clone());
                        }
                    }
                    Value::Object(tool)
                }
                _ => typed_tool(row, slot),
            };
            if let Some(live) = live.filter(|_| row.mounted_slot == Some(slot)) {
                let old = ToolRow::of(live);
                // A material preset clears the numbers but keeps the physical cutter.
                let preset = !row.library.is_empty() && row.diameter.is_empty() && row.shank.is_empty() && row.flutes.is_empty();
                // Compare the values the numeric editors post, including leading/trailing zeros.
                let same_size = |a: &str, b: &str| {
                    a == b || a.trim().parse::<f64>().is_ok_and(|v| v.is_finite() && b.trim().parse::<f64>() == Ok(v))
                };
                let same_flutes = row.flutes == old.flutes
                    || row.flutes.trim().parse::<u64>().is_ok_and(|v| old.flutes.trim().parse::<u64>() == Ok(v));
                if row.library == old.library && row.kind == old.kind
                    && (preset || (same_size(&row.diameter, &old.diameter) && same_size(&row.shank, &old.shank) && same_flutes))
                {
                    for k in ["flute_length", "overall_length", "stickout_mm", "substrate", "core_ratio", "holder_compliance_um_per_n"] {
                        if let Some(value) = live.get(k).filter(|v| !v.is_null()) {
                            posted[k] = value.clone();
                        }
                    }
                }
            }
            posted
        })
        .collect();
    Value::Array(tools)
}

/// The pocket as the operator typed it: the numbers in the fields, and the library id they came
/// from. A field that is empty or mid-edit is left out, so the job keeps its own number.
pub(super) fn typed_tool(row: &ToolRow, slot: i64) -> Value {
    let mut tool = serde_json::Map::new();
    tool.insert("number".to_string(), json!(slot));
    if !row.library.trim().is_empty() {
        tool.insert("library".to_string(), json!(row.library.trim()));
    }
    if !row.material.trim().is_empty() {
        tool.insert("material".to_string(), json!(row.material.trim()));
    }
    for (key, text) in [
        ("diameter", &row.diameter),
        ("shank", &row.shank),
        ("rpm", &row.rpm),
        ("feed", &row.feed),
        ("plunge", &row.plunge),
        ("stepdown", &row.stepdown),
        ("stepover", &row.stepover),
    ] {
        if let Ok(v) = text.trim().parse::<f64>() {
            tool.insert(key.to_string(), json!(v));
        }
    }
    if let Ok(v) = row.flutes.trim().parse::<u64>() {
        tool.insert("flutes".to_string(), json!(v));
    }
    if !row.kind.trim().is_empty() {
        tool.insert("kind".to_string(), json!(row.kind.trim()));
    }
    if !row.name.trim().is_empty() {
        tool.insert("name".to_string(), json!(row.name.trim()));
    }
    // Stated only when it is true: an absent key means the engine's default, which is a cutter in
    // a pocket — so a row that was never toggled posts the rack it always did.
    if row.hand_loaded {
        tool.insert("hand_loaded".to_string(), json!(true));
    }
    Value::Object(tool)
}

/// The name a job's own files take: its `name`, or — when it has none — the body and the face it
/// was planned on. The setup sheet and the program file default are both named from this, so the
/// two files an operator carries to the machine sit side by side under one name.
pub(super) fn job_file_name(job: &Value) -> String {
    job["name"]
        .as_str()
        .filter(|n| !n.trim().is_empty())
        .map(str::to_string)
        .unwrap_or_else(|| format!("{}-face-{}", job["body"].as_str().unwrap_or("job"), job["face"].as_u64().unwrap_or(0)))
}

/// Write the operator's setup sheet (`cam.setup.sheet`) and say where it went.
pub(super) fn write_sheet(app: &mut SolveApp) {
    let job = app.manufacture.job.clone();
    let Some(job) = job else {
        app.manufacture.error = Some(solidcraft_ui_text::tr("ui.manufacture_no_job").to_string());
        return;
    };
    let name = job_file_name(&job);
    let typed = app.manufacture.sheet_path.trim().to_string();
    let path = if typed.is_empty() { format!("~/{}.html", file_stem(&name)) } else { typed };
    let path = expand_home(&path);
    match app.run("cam.setup.sheet", json!({ "path": path, "format": "html" })) {
        Ok(v) => {
            let written = v["path"].as_str().unwrap_or(&path).to_string();
            let note = format!("{}: {written}", solidcraft_ui_text::tr("ui.manufacture_sheet_written"));
            app.manufacture.error = None;
            app.manufacture.status = Some(note.clone());
            app.set_status(note, false);
        }
        Err(e) => app.manufacture.error = Some(e),
    }
}

/// A job's name as a file name: letters, digits, `-` and `_`, everything else a `-`.
pub(super) fn file_stem(name: &str) -> String {
    let stem: String = name.trim().chars().map(|c| if c.is_alphanumeric() || c == '-' || c == '_' { c } else { '-' }).collect();
    let stem = stem.trim_matches('-').to_string();
    if stem.is_empty() { "setup".to_string() } else { stem }
}

/// `~/x.html` as the path the engine writes: the shell's own expansion, which a file dialog would
/// have done for the operator.
pub(super) fn expand_home(path: &str) -> String {
    let path = path.trim();
    let Some(rest) = path.strip_prefix("~/") else { return path.to_string() };
    match std::env::var("HOME") {
        Ok(home) if !home.is_empty() => format!("{}/{rest}", home.trim_end_matches('/')),
        _ => path.to_string(),
    }
}

pub(super) fn rack(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>, panel: Rect) {
    let t = solidcraft_theme::Tokens::get();
    let slots = machine_slots(state);
    let live: Vec<Value> = state.job.as_ref().and_then(|j| j["tools"].as_array().cloned()).unwrap_or_default();
    heading(ui, "ui.manufacture_rack_group");
    let machine = state.machine.as_ref().and_then(|m| m["id"].as_str()).unwrap_or_default().to_string();
    ui.label(
        egui::RichText::new(format!(
            "{} · {} {} · {}",
            if machine.is_empty() { solidcraft_ui_text::tr("ui.manufacture_rack_this_job").to_string() } else { machine },
            slots,
            solidcraft_ui_text::tr("ui.manufacture_rack_pockets"),
            solidcraft_ui_text::tr("ui.manufacture_rack_units")
        ))
        .size(t.font_small)
        .color(t.text_dim),
    );

    let mut remove: Option<usize> = None;
    let mut picker: Option<Option<i64>> = None;
    let mut any_commit = false;
    let count = state.setup_form.tools.len();
    for i in 0..count {
        // Per row, not per frame: a commit in T2 must not mark T3 as typed into, or T3's numbers
        // would be posted from its field instead of from the job.
        let mut commit = false;
        // The row is taken out of the form while it is drawn so the closures can borrow it mutably
        // and the panel can still read the job beside it; it goes back at the end of the frame.
        let mut row = state.setup_form.tools[i].clone();
        // The pocket the row claims, when it claims one at all. A row whose slot reads `ten`
        // claims none: it keeps its place in the list for what has to point somewhere (its own
        // fields, the remove mark), but nothing on screen or in the handle map calls it
        // `T{i + 1}` — that is a pocket the operator never typed.
        let claimed = row.number();
        let slot = claimed.unwrap_or((i + 1) as i64);
        // The row's handles, named by the pocket it shows and by its place in the list.
        let names = |field: &str| -> Vec<String> {
            match claimed {
                Some(number) => vec![format!("manufacture:t{number}:{field}"), format!("manufacture:row{i}:{field}")],
                None => vec![format!("manufacture:row{i}:{field}")],
            }
        };
        let pocket = live.iter().find(|t| t["slot"].as_i64() == Some(slot)).cloned();
        let mut open = None;
        let mut drop_row = false;
        // Where this pocket's Library button is, while its picker is open: the popup is anchored to
        // it, and it is read from the frame rather than guessed from the row's place in the list.
        let mut anchor: Option<Rect> = None;
        let width = 68.0;
        egui::Frame::new().inner_margin(t.space_8).fill(t.panel_header).corner_radius(t.radius_sm).show(ui, |ui| {
            // **The row ends inside the panel, not past it.** A `right_to_left` run starts at the
            // right edge of the width the ui was given; a column whose allotted width is wider than
            // the area it is clipped to therefore lays its trailing controls (the `x`) off the
            // visible edge, where they cannot be seen or clicked. Bound the row by the clip it will
            // be painted in, so the button is where it is drawn.
            let room = ui.clip_rect().right() - ui.cursor().left() - t.space_8;
            if room.is_finite() && room > 0.0 {
                ui.set_max_width(room);
            }
            ui.horizontal(|ui| {
                // The row prints the `T` the program writes. A slot typed as the program's own
                // word already carries it (`T3`), so the prefix is drawn only over a naked number:
                // the row reads `T3` either way, and never `TT3`.
                if !row.slot.trim_start().starts_with(['T', 't']) {
                    ui.label(egui::RichText::new("T").size(t.font_small).color(t.text_dim));
                }
                let slot_field = rack_field(ui, ui.make_persistent_id(("manufacture:slot", i)), &mut row.slot, 26.0, "");
                for name in names("slot") {
                    publish_shown(ui, name, slot_field.rect);
                }
                commit |= slot_field.lost_focus();
                let width = if count > 1 { 74.0 } else { 128.0 };
                let name = rack_field(ui, ui.make_persistent_id(("manufacture:name", i)), &mut row.name, width, &format!("T{slot}"));
                for shown in names("name") {
                    publish_shown(ui, shown, name.rect);
                }
                commit |= name.lost_focus();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if count > 1 {
                        // The remove mark is an ASCII "x", not the multiplication-style glyph: the
                        // themed font has no ✕ and an empty box where the remove button is reads as
                        // a checkbox. It goes through the catalog rather than in as a literal
                        // because it is a letter, and a letter is a thing a locale may want to
                        // spell its own way (`every_ui_label_literal_reaches_an_english_catalog_entry`).
                        let x = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_rack_remove"), crate::ui_kit::Button::Small);
                        for shown in names("remove") {
                            publish_shown(ui, shown, x.rect);
                        }
                        if x.clicked() {
                            drop_row = true;
                        }
                    }
                    // A library tool needs a pocket to be loaded into, so the picker opens on rows
                    // that claim one.
                    let shown = claimed.is_some() && state.picker == Some(slot);
                    let lib = crate::ui_kit::choice_chip(ui, "rack_library", &solidcraft_ui_text::tr("ui.manufacture_rack_library"), shown);
                    for name in names("library") {
                        publish_shown(ui, name, lib.rect);
                    }
                    if shown {
                        anchor = Some(lib.rect);
                    }
                    if lib.clicked() {
                        open = Some(!shown);
                    }
                });
            });
            // What the machine says about this pocket: the collet it changes to, or why not.
            let collet = pocket.as_ref().and_then(|p| p["collet"].as_u64());
            let collet_dia = pocket.as_ref().and_then(|p| p["collet_dia"].as_f64());
            let kind = pocket.as_ref().and_then(|p| p["type_name"].as_str()).unwrap_or(row.kind.as_str()).to_string();
            let collet_line = match (pocket.is_some(), collet, collet_dia) {
                // No job yet: there is no pocket to read a collet from, so the row names the kind
                // and claims nothing about the machine.
                (false, _, _) => kind.clone(),
                (true, Some(n), Some(d)) => format!("S{n} · {d:.2} mm {} · {kind}", solidcraft_ui_text::tr("ui.manufacture_rack_collet")),
                (true, Some(n), None) => format!("S{n} · {kind}"),
                (true, None, _) => format!("— {} · {kind}", solidcraft_ui_text::tr("ui.manufacture_rack_no_collet")),
            };
            // **Whether this cutter is in a pocket at all.** On the row's own line, beside what the
            // machine says about the collet, because it changes what the program does at this
            // slot: a hand-loaded row posts no `M6`, so the changer never touches it and nothing
            // measures it. A toggle that posts at once — an operator who has chucked the cutter is
            // telling the job a fact about the bench, not filling in a form.
            ui.horizontal(|ui| {
                let by_hand = crate::ui_kit::checkbox(ui, &solidcraft_ui_text::tr("ui.manufacture_rack_by_hand"), &mut row.hand_loaded);
                for name in names("hand_loaded") {
                    publish_shown(ui, name, by_hand.rect);
                }
                if by_hand.clicked() {
                    commit = true;
                }
                ui.label(egui::RichText::new(collet_line).size(t.font_small).color(t.text_dim));
            });
            if row.hand_loaded {
                // The consequence, on the row rather than in a manual: with no `M6` there is no
                // length measurement, so the zero the operator set is the cutter's length.
                ui.label(
                    egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rack_hand_loaded_note"))
                        .size(t.font_small)
                        .color(t.warning),
                );
            }
            for note in pocket.as_ref().and_then(|p| p["notes"].as_array()).into_iter().flatten().filter_map(|n| n.as_str()) {
                ui.label(egui::RichText::new(note).size(t.font_small).color(t.warning));
            }
            if !row.library.is_empty() {
                let material = if row.material.is_empty() { String::new() } else { format!(" · {}", row.material) };
                // Truncated, not wrapped: the library id is a provenance line and a wrapped one
                // pushes the numbers down a line and makes two rows of the same rack differ in
                // height for no reason the operator can see.
                ui.add(egui::Label::new(egui::RichText::new(format!("{}{material}", row.library)).size(t.font_small).color(t.text_dim)).truncate());
            }
            // The numbers, in a three-column grid. A grid and not a wrapped row: inside the
            // panel's scroll area a wrapped row is laid out against a width it does not have,
            // so it runs off the right edge of the window instead of folding.
            let first = i == 0;
            let cells: [(&str, &mut String, &str, Option<&str>); 8] = [
                ("ui.manufacture_rack_diameter", &mut row.diameter, "diameter", first.then_some("manufacture:field:tool_diameter")),
                ("ui.manufacture_rack_shank", &mut row.shank, "shank", None),
                ("ui.manufacture_rack_flutes", &mut row.flutes, "flutes", first.then_some("manufacture:field:flutes")),
                ("ui.manufacture_rack_rpm", &mut row.rpm, "rpm", first.then_some("manufacture:field:rpm_field")),
                ("ui.manufacture_rack_feed", &mut row.feed, "feed", first.then_some("manufacture:field:feed")),
                ("ui.manufacture_rack_plunge", &mut row.plunge, "plunge", first.then_some("manufacture:field:plunge")),
                ("ui.manufacture_rack_stepdown", &mut row.stepdown, "stepdown", first.then_some("manufacture:field:stepdown")),
                ("ui.manufacture_rack_stepover", &mut row.stepover, "stepover", first.then_some("manufacture:field:stepover")),
            ];
            egui::Grid::new(format!("manufacture_rack_{i}")).num_columns(4).spacing([t.space_8, t.space_4]).show(ui, |ui| {
                for (n, (key, value, field, legacy)) in cells.into_iter().enumerate() {
                    rack_cell(ui, i, key, value, &names(field), legacy, &mut commit, width);
                    if (n + 1) % 4 == 0 {
                        ui.end_row();
                    }
                }
            });
            // The library picker for this pocket is drawn after this row, as a popup anchored to
            // the button above: inside the frame it would be clipped by the panel's own edge.
        });
        if let Some(anchor) = anchor {
            library_picker(state, ui, panel, anchor, &row, slot, actions);
        }
        row.edited |= commit;
        any_commit |= commit;
        state.setup_form.tools[i] = row;
        match open {
            Some(true) => picker = Some(Some(slot)),
            Some(false) => picker = Some(None),
            None => {}
        }
        if drop_row {
            remove = Some(i);
        }
        ui.add_space(t.space_4);
    }
    if let Some(p) = picker {
        // A picker that has just been opened is drawn from its top and scrolled into the panel:
        // see `library_picker`.
        state.picker_fresh = p.is_some();
        state.picker = p;
    }

    ui.horizontal(|ui| {
        // The rack's pockets, not its rows: a hand-loaded cutter does not occupy one, so a rack of
        // six pocketed tools plus the one in the operator's hand is not full.
        let pocketed = state.setup_form.tools.iter().filter(|r| !r.hand_loaded).count() as i64;
        let full = pocketed >= slots;
        let add = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_tool_add"), crate::ui_kit::Button::Enabled(!full));
        publish_shown(ui, "manufacture:add_tool".to_string(), add.rect);
        if add.clicked() {
            actions.push(Action::AddTool);
        }
        if full {
            ui.label(
                egui::RichText::new(format!("{} {slots} (atc.slots)", solidcraft_ui_text::tr("ui.manufacture_rack_full")))
                    .size(t.font_small)
                    .color(t.warning),
            );
        }
    });
    for note in rack_notes(state, slots) {
        ui.label(egui::RichText::new(note).size(t.font_small).color(t.warning));
    }
    // The probe dock, as a line rather than a row: T0 is where the wireless probe lives, beside the
    // six pockets, and it is not a cutter — a probe typed into a pocket field is a collision no
    // other check in the rack would catch.
    if let Some(m) = state.machine.as_ref()
        && let Some(slot) = m["atc"]["probe_slot"].as_i64().or_else(|| m["probe"]["tool_number"].as_i64())
    {
        let tip = m["probe"]["tip_mm"].as_f64().unwrap_or(3.175);
        ui.label(
            egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_probe_dock", &[("slot", &format!("T{slot}")), ("tip", &format!("{tip:.3}"))]))
                .size(t.font_small)
                .color(t.text_dim),
        );
    }
    if let Some(at) = remove {
        actions.push(Action::RemoveTool(at));
    }
    if any_commit {
        actions.push(Action::Rack);
    }
}

/// One number of a pocket: the label from the catalog over a field a script can find by name.
///
/// Each field is published twice: by the pocket it is in (`manufacture:t2:rpm`) and by the row it
/// is in (`manufacture:row1:rpm`). Both are needed — a pocket is what the operator sees, and a row
/// is still there to be clicked while a typed slot says the pocket is one the job does not hold.
/// The first pocket also publishes the names the panel used when a job could only hold one tool
/// (`manufacture:field:tool_diameter` and its neighbours), so a harness or a habit built on those
/// still finds them.
///
/// The field's id carries **both** the row and the number: a `TextEdit` keeps its focus and its
/// editing state under the id it is given, so one id shared by every row's `RPM` box is one box as
/// far as egui is concerned — a click on the second row's field focuses a state four fields also
/// claim, and the characters go to the first of them. That is a spindle speed typed in T2 arriving
/// in T1's ledger row: the numbers move, just not the ones the operator is looking at.
pub(super) fn rack_cell(ui: &mut egui::Ui, row: usize, key: &str, value: &mut String, names: &[String], legacy: Option<&str>, commit: &mut bool, width: f32) {
    let t = solidcraft_theme::Tokens::get();
    ui.vertical(|ui| {
        // The cell owns its width: a Grid measures the label against whatever is left of the row,
        // which truncates "Stepdown" to "Stepd…" even though the field beside it is 68 pt wide.
        ui.set_max_width(width);
        // The label states the unit once and never wraps: a two-line "Stepdo / wn" label makes
        // the grid ragged and steals the height the rack needs.
        ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim)).truncate());
        let field = rack_field(ui, ui.make_persistent_id(("manufacture:cell", row, key)), value, width, "");
        for name in names {
            publish_shown(ui, name.clone(), field.rect);
        }
        if let Some(name) = legacy {
            publish_shown(ui, name.to_string(), field.rect);
        }
        *commit |= field.lost_focus();
    });
}

/// The library picker of one pocket: the families, that family's tools, and the material presets.
///
/// It is a popup and not a row of the panel (#t_b6b2a775). Drawn inside the panel's scroll area the
/// picker was clipped by the panel's own bottom edge while `ui.clip_rect()` still claimed it was
/// whole, so the material chips of a low pocket's picker were named at points where nothing was
/// painted and a click on one landed on the model behind it. A popup lives in its own layer: the
/// panel never clips it, the panel never has to scroll under the operator's cursor to show it, and
/// every handle it publishes is inside the frame it paints.
///
/// Its room is the work area above the status bar. It stands to the left of the panel, so it never
/// covers the button that opened it or any other control, and it is placed below that button where
/// there is room and above it — or as low as the room allows — where there is not.
pub(super) fn library_picker(state: &mut State, ui: &egui::Ui, panel: Rect, anchor: Rect, row: &ToolRow, slot: i64, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    let ctx = ui.ctx().clone();
    let screen = ctx.content_rect();
    let bounds = Rect::from_min_max(pos2(screen.left(), panel.top()), panel.max);
    let gap = t.space_8;
    let width = (panel.width() - 2.0 * gap).max(200.0);
    let left = (panel.left() - gap - width).max(bounds.left() + gap);
    // Its height, from the frame before: an unmeasured popup is placed as if it were as tall as a
    // picker of this kind gets, which is over the real height rather than under it, so the first
    // frame it is drawn in is already inside the window; `constrain_to` and `publish_in` keep the
    // one frame an estimate can miss from naming anything that is not on the window.
    let height = if state.picker_h > 1.0 { state.picker_h } else { 480.0_f32.min(bounds.height()) };
    let top = anchor.top().min(bounds.bottom() - height).max(bounds.top() + gap);
    // The list gets what is left of the room once the family chips, the material chips and the
    // frame around them have had their share, so a short window shows fewer tools rather than a
    // picker that runs off its own bottom.
    let list_h = (bounds.height() - 240.0).clamp(96.0, 150.0);
    let area = crate::ui_kit::Container::new(&ctx, crate::ui_kit::Surface::Popup)
        .area(egui::Id::unique(("manufacture_library", slot)))
        .order(egui::Order::Foreground)
        .pivot(egui::Align2::LEFT_TOP)
        .fixed_pos(pos2(left, top))
        .constrain_to(bounds);
    // The picker opens at its list's own top: the list is 124 rows long in a 150 pt window and
    // remembers where it was last left, and one that opens in the middle of the library with the
    // tools above it invisible has to be scrolled before it can be read.
    let fresh = std::mem::take(&mut state.picker_fresh);
    let content_w = width - 2.0 * t.space_4;
    // The library is taken out of the state while the popup is drawn: the closure below borrows it
    // (its families, its listed tools) and the picker's own height is written back into the state
    // after it, so one borrow would be two.
    let Some(mut library) = state.library.take() else {
        let said = area.show(&ctx, |ui| {
            crate::ui_kit::Container::popup_frame(ui.style()).show(ui, |ui| {
                ui.set_width(content_w);
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_library_reading")).size(t.font_small).color(t.text_dim));
            });
        });
        crate::scenario::publish_rect("manufacture:lib_popup", said.response.rect);
        state.picker_h = said.response.rect.height();
        return;
    };
    // The rows of the family on show, with the line each one prints: built when the family changes
    // and not again, so an open picker costs no `format!` per frame (#t_47b067ab).
    library.listed();
    let family = library.family.clone();
    let materials = library.materials_for(&row.library);
    // One row's height, so the list can be laid out for the rows its window shows and not for all
    // 126 of them: the label's own line, or the widget's floor where the theme sets one higher.
    let row_h = (ui.text_style_height(&egui::TextStyle::Body) + 2.0 * ui.spacing().button_padding.y).max(ui.spacing().interact_size.y);
    let card = area.show(&ctx, |ui| {
        crate::ui_kit::Container::popup_frame(ui.style()).show(ui, |ui| {
            ui.set_width(content_w);
            ui.horizontal_wrapped(|ui| {
                let all = crate::ui_kit::choice_chip(ui, "manufacture:lib:all", &solidcraft_ui_text::tr("ui.manufacture_library_all"), family.is_empty());
                publish_in(ui, bounds, "manufacture:lib:all".to_string(), all.rect);
                if all.clicked() {
                    actions.push(Action::LibFamily(String::new()));
                }
                for name in &library.families {
                    let on = family == *name;
                    let chip = crate::ui_kit::choice_chip(ui, name, name, on);
                    publish_in(ui, bounds, format!("manufacture:lib:{name}"), chip.rect);
                    if chip.clicked() {
                        actions.push(Action::LibFamily(name.clone()));
                    }
                }
            });
            ui.separator();
            let mut list = egui::ScrollArea::vertical().id_salt(format!("manufacture_lib_{slot}")).max_height(list_h);
            if fresh {
                list = list.vertical_scroll_offset(0.0);
            }
            // Only the rows the list's window shows are laid out, and only they publish a handle:
            // a row scrolled out of the window is not a click target, and the window is what an
            // operator can see. `manufacture:libtool:{i}` is still the row at index `i` of the
            // list, so a script scrolls to the row it wants rather than being told about rows that
            // are not on screen.
            list.show_rows(ui, row_h, library.rows().len(), |ui, rows| {
                for i in rows {
                    let Some(tool) = library.tool_of(i) else { continue };
                    let on = row.library == tool.id;
                    // The row is a fixed height in the list's own arithmetic, so the label is laid
                    // out in a slot of exactly that height however tall the button itself is.
                    let item = ui
                        .allocate_ui_with_layout(vec2(ui.available_width(), row_h), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                            crate::ui_kit::choice_chip(ui, &format!("manufacture:libtool:{i}"), &library.rows()[i].label, on)
                        })
                        .inner;
                    publish_in(ui, bounds, format!("manufacture:libtool:{i}"), item.rect);
                    if item.clicked() {
                        actions.push(Action::PickTool { slot, id: Some(tool.id.clone()), material: None });
                    }
                }
            });
            ui.add_space(t.space_4);
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rack_material")).size(t.font_small).color(t.text_dim));
            ui.horizontal_wrapped(|ui| {
                for material in &materials {
                    let on = row.material == *material;
                    let chip = crate::ui_kit::choice_chip(ui, material, material, on);
                    publish_in(ui, bounds, format!("manufacture:libmat:{material}"), chip.rect);
                    if chip.clicked() {
                        actions.push(Action::PickTool { slot, id: None, material: Some(material.clone()) });
                    }
                }
            });
        });
    });
    state.library = Some(library);
    // The frame it painted, so a script (and the test that pins this card) can check that every
    // handle the picker named is inside the thing it drew.
    crate::scenario::publish_rect("manufacture:lib_popup", card.response.rect);
    state.picker_h = card.response.rect.height();
}

/// The rack's own refusals, in the panel and before they are posted: the pocket count the machine
/// has, a pocket used twice, and an operation left in a pocket the form no longer holds.
pub(super) fn rack_notes(state: &State, slots: i64) -> Vec<String> {
    let mut notes = Vec::new();
    let rows = &state.setup_form.tools;
    if rows.is_empty() {
        notes.push(solidcraft_ui_text::tr("ui.manufacture_rack_empty").to_string());
    }
    if rows.len() as i64 > slots {
        // A hand-loaded row holds no pocket, so only the pocketed rows can overflow the rack.
        let pocketed = rows.iter().filter(|r| !r.hand_loaded).count() as i64;
        if pocketed > slots {
            notes.push(format!("{} {pocketed} > {slots} (atc.slots)", solidcraft_ui_text::tr("ui.manufacture_rack_too_many")));
        }
    }
    let mut seen: Vec<i64> = Vec::new();
    for row in rows {
        if let Some(n) = row.number() {
            if seen.contains(&n) {
                notes.push(format!("{} T{n}", solidcraft_ui_text::tr("ui.manufacture_rack_dup")));
            } else {
                seen.push(n);
            }
        }
    }
    // One is the whole point; two is a program that would stop mid-run for a change nobody planned.
    let by_hand: Vec<i64> = rows.iter().filter(|r| r.hand_loaded).filter_map(ToolRow::number).collect();
    if by_hand.len() > 1 {
        notes.push(format!(
            "{} {}",
            solidcraft_ui_text::tr("ui.manufacture_rack_one_by_hand"),
            by_hand.iter().map(|n| format!("T{n}")).collect::<Vec<_>>().join(", ")
        ));
    }
    if let Some(ops) = state.job.as_ref().and_then(|j| j["operations"].as_array()) {
        for op in ops {
            if let Some(slot) = op["slot"].as_i64()
                && !seen.contains(&slot)
            {
                notes.push(format!("{} `{}` T{slot}", solidcraft_ui_text::tr("ui.manufacture_rack_orphan"), op["id"].as_str().unwrap_or_default()));
            }
        }
    }
    notes
}

/// How many ATC pockets the job's machine has (`atc.slots`), or the Carvera's six when no machine
/// has been read yet.
pub(super) fn machine_slots(state: &State) -> i64 {
    state.machine.as_ref().and_then(|m| m["atc"]["slots"].as_i64()).unwrap_or(6)
}

/// A small heading inside the panel: the group a run of fields belongs to.
pub(super) fn heading(ui: &mut egui::Ui, key: &str) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).strong().color(t.text_dim));
}

/// Three numbers side by side: a blank keeps the derived/default value the label names.
///
/// Returns which of the three lost the keyboard: a field's number is the operator's to type and to
/// commit, and the caller is what knows whether committing it means anything (`cam.job.set` for a
/// blank, nothing at all for a value the job derives).
pub(super) fn triple(ui: &mut egui::Ui, key: &str, values: &mut [String; 3], hint: &str) -> Option<usize> {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    let name = key.trim_start_matches("ui.manufacture_");
    let mut committed = None;
    ui.horizontal(|ui| {
        for (i, value) in values.iter_mut().enumerate() {
            if i > 0 {
                ui.label(egui::RichText::new("·").size(t.font_small).color(t.text_dim));
            }
            let field = rack_field(ui, ui.make_persistent_id(("manufacture:triple", name, i)), value, 64.0, hint);
            crate::scenario::publish_handle(&format!("manufacture:field:{name}_{i}"), field.rect.center());
            if field.lost_focus() {
                committed = Some(i);
            }
        }
    });
    committed
}

/// Two numbers side by side; which of them lost the keyboard, as [`triple`] reports it.
pub(super) fn pair(ui: &mut egui::Ui, key: &str, values: &mut [String; 2], hint: &str) -> Option<usize> {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    let name = key.trim_start_matches("ui.manufacture_");
    let mut committed = None;
    ui.horizontal(|ui| {
        for (i, value) in values.iter_mut().enumerate() {
            if i > 0 {
                ui.label(egui::RichText::new("·").size(t.font_small).color(t.text_dim));
            }
            let field = rack_field(ui, ui.make_persistent_id(("manufacture:pair", name, i)), value, 64.0, hint);
            crate::scenario::publish_handle(&format!("manufacture:field:{name}_{i}"), field.rect.center());
            if field.lost_focus() {
                committed = Some(i);
            }
        }
    });
    committed
}

#[test]
fn wave15_rack_calibration_preserved() {
    let job = json!({"tools":[{"slot":1,"library":"a","diameter":3.175,"flute_length":10.,"overall_length":38.,
        "stickout_mm":22.125,"substrate":"hss","core_ratio":0.7,"holder_compliance_um_per_n":0.},{"slot":2}]});
    let mut rows = [ToolRow::of(&job["tools"][0]), ToolRow::of(&job["tools"][1])];
    rows[1].edited = true;
    let post = |rows: &[ToolRow]| rack_params(rows, Some(&job))[0].clone();
    assert_eq!(post(&rows)["stickout_mm"], 22.125);
    rows[0].edited = true;
    rows[0].feed = "300".into();
    assert_eq!(post(&rows)["holder_compliance_um_per_n"], 0.);
    clear_numbers(&mut rows[0]);
    assert_eq!(post(&rows)["core_ratio"], 0.7);
    rows[0].mounted_slot = None;
    assert!(post(&rows).get("stickout_mm").is_none());
}

#[test]
fn wave15_formatted_dimensions_keep_mount() {
    let job = json!({"tools":[{"slot":1,"diameter":3.175,"shank":4.,"flutes":1,"flute_length":12.,
        "overall_length":38.,"stickout_mm":22.,"substrate":"hss","core_ratio":0.7,"holder_compliance_um_per_n":0.5}]});
    let live = &job["tools"][0];
    let mut row = ToolRow::of(live);
    row.edited = true;
    row.diameter = "3.1750".into();
    row.shank = " 4.00 ".into();
    row.flutes = "01".into();
    let posted = rack_params(std::slice::from_ref(&row), Some(&job));
    for key in ["flute_length", "overall_length", "stickout_mm", "substrate", "core_ratio", "holder_compliance_um_per_n"] {
        assert_eq!(posted[0][key], live[key]);
    }
    row.diameter = "3.176".into();
    assert!(rack_params(&[row], Some(&job))[0].get("stickout_mm").is_none());
}
