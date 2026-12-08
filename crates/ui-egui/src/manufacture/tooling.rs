//! `manufacture` — tooling.rs: the Machine & Tooling page.
//!
//! Austin asked for "a 'machine and tooling' menu at the top of the page with the cam path, export
//! gcode etc." — a place to look at tooling rather than a picker that closes. This is that page:
//! the machine the job runs on, the six pockets of its rack and what each is holding, the whole
//! library searchable and sortable, the selected tool drawn to scale with its numbers beside it,
//! and a form that adds a tool and keeps it.
//!
//! ## About "photorealistic"
//!
//! The library holds **no images at all** — not a thumbnail, not a texture — so a photorealistic
//! cutter could only be invented, and an invented render is worse than none: a machinist reads a
//! cutter by its shape and its size. What this page draws instead is the tool as an **engineering
//! elevation**, to scale from the library's own numbers (shank Ø and length, flute length, flute
//! count, shoulder, overall length, ball/corner radius, tip angle and flat, thread pitch). The tip
//! classification and the lengths are the ones [`ToolShape::of`] reads for the cutter the viewport
//! draws in the spindle, so the drawing and the machine cannot disagree about what is going to
//! swing. Because the same 1:1 scale that fits a 50 mm tool into the card makes a 0.2 mm drill's
//! point a fraction of a pixel, the cutting end is drawn a second time in a detail box at its own
//! magnification — a drawing, not a smear. Where the catalogue has a
//! product page (124 of its 126 tools) an **Open product page** button puts the manufacturer's
//! photograph one click away, labelled as theirs; where it has none the button is not there.
//!
//! ## One library
//!
//! The page never keeps a tool list of its own. It reads the same `tool.library` reply the rack's
//! picker reads — the catalogue merged with the operator's `tools.user.json` — and adding a tool
//! goes through `tool.add`, which writes that file, forgets the cached merge and lets every reader
//! (the picker, the rack, `cam.plan`) see it on its next frame.

use super::*;

/// How tall one row of the library list is, pt: a thumbnail and two lines of numbers.
pub(super) const ROW_H: f32 = 42.0;

/// How many strips a list thumbnail's cutter is cut into. The detail panel uses the viewport's
/// own 40; a 26 pt thumbnail does not need them, and eight is one twentieth of the shapes.
const THUMB_FACES: usize = 8;
const DETAIL_FACES: usize = 40;
/// The yaw the big drawing is turned to, shared by the cutter and its ruler so the ticks land on
/// the drawing's own tip and flute end.
const DETAIL_TURN: f32 = 46.0;

/// How the library list is ordered.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Sort {
    /// Smallest cutting diameter first.
    #[default]
    Diameter,
    /// Shortest flute first.
    Flute,
    /// By name.
    Name,
}

impl Sort {
    const ALL: [Sort; 3] = [Sort::Diameter, Sort::Flute, Sort::Name];

    fn id(self) -> &'static str {
        match self {
            Sort::Diameter => "diameter",
            Sort::Flute => "flute",
            Sort::Name => "name",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Sort::Diameter => "ui.tooling_sort_diameter",
            Sort::Flute => "ui.tooling_sort_flute",
            Sort::Name => "ui.tooling_sort_name",
        }
    }

    /// The ordering, as one function so the list and its test agree about it.
    fn order(self) -> impl Fn(&LibraryTool, &LibraryTool) -> std::cmp::Ordering {
        move |a: &LibraryTool, b: &LibraryTool| match self {
            Sort::Diameter => a.diameter.total_cmp(&b.diameter).then_with(|| a.name.cmp(&b.name)),
            Sort::Flute => {
                a.flute_length.unwrap_or(f64::MAX).total_cmp(&b.flute_length.unwrap_or(f64::MAX)).then_with(|| a.diameter.total_cmp(&b.diameter))
            }
            Sort::Name => a.name.to_lowercase().cmp(&b.name.to_lowercase()),
        }
    }
}

/// One material's numbers, as the add form types them.
#[derive(Clone, Default)]
pub struct PresetRow {
    pub material: String,
    pub rpm: String,
    pub feed: String,
    pub plunge: String,
}

/// The add/edit form, every field a string so a half-typed number is not rounded away under the
/// cursor. `editing` is the id being replaced, or `None` for a new tool.
#[derive(Clone, Default)]
pub struct ToolForm {
    pub editing: Option<String>,
    pub name: String,
    pub manufacturer: String,
    pub part_number: String,
    pub kind: String,
    pub diameter: String,
    pub shaft: String,
    pub flute: String,
    pub oal: String,
    pub flutes: String,
    pub corner: String,
    pub tip_angle: String,
    pub tip_dia: String,
    pub link: String,
    pub presets: Vec<PresetRow>,
}

impl ToolForm {
    /// A blank form for a new tool: a flat cutter, and one aluminum preset with no numbers in it.
    pub(super) fn new_tool(library: Option<&Library>) -> ToolForm {
        ToolForm {
            kind: "flat".to_string(),
            presets: vec![PresetRow {
                material: library.and_then(|l| l.materials.first().cloned()).unwrap_or_else(|| "Aluminum".to_string()),
                ..PresetRow::default()
            }],
            ..ToolForm::default()
        }
    }

    /// The form as the tool it edits, with every number it knows filled in — so an edit changes
    /// what was typed and keeps the rest of the library's row.
    fn of(t: &LibraryTool) -> ToolForm {
        let num = |v: Option<f64>| v.map(|v| trim(v)).unwrap_or_default();
        ToolForm {
            editing: Some(t.id.clone()),
            name: t.name.clone(),
            manufacturer: t.manufacturer.clone().unwrap_or_default(),
            part_number: t.part_number.clone().unwrap_or_default(),
            kind: t.kind.clone(),
            diameter: if t.diameter > 0.0 { trim(t.diameter) } else { String::new() },
            shaft: if t.shank > 0.0 { trim(t.shank) } else { String::new() },
            flute: num(t.flute_length),
            oal: num(t.overall_length),
            flutes: if t.flutes > 0 { t.flutes.to_string() } else { String::new() },
            corner: num(t.corner_radius),
            tip_angle: num(t.tip_angle),
            tip_dia: num(t.tip_diameter),
            link: t.product_link.clone().unwrap_or_default(),
            presets: t
                .presets
                .iter()
                .map(|(m, rpm, feed, plunge)| PresetRow { material: m.clone(), rpm: num(*rpm), feed: num(*feed), plunge: num(*plunge) })
                .collect(),
        }
    }

    /// The `tool` object `tool.add` and `tool.edit` take, or why a field could not be read.
    fn params(&self, id: Option<&str>) -> std::result::Result<Value, String> {
        let num = |label: &str, s: &str| -> std::result::Result<Option<f64>, String> {
            let s = s.trim();
            if s.is_empty() {
                return Ok(None);
            }
            s.parse::<f64>().map(Some).map_err(|_| format!("`{s}` is not a number ({label})"))
        };
        let text = |s: &str| {
            let s = s.trim();
            if s.is_empty() { Value::Null } else { json!(s) }
        };
        let mut presets = Vec::new();
        for p in &self.presets {
            if p.material.trim().is_empty() || (p.rpm.trim().is_empty() && p.feed.trim().is_empty() && p.plunge.trim().is_empty()) {
                continue;
            }
            presets.push(json!({
                "material": p.material.trim(),
                "rpm": num("rpm", &p.rpm)?,
                "feed": num("feed", &p.feed)?,
                "plunge": num("plunge", &p.plunge)?,
            }));
        }
        // A flute count is a whole number of them, and a field that is not one says so rather
        // than being dropped on the floor: "5.5 flutes" typed into the box is a slip, and a tool
        // saved with no flute count at all is a slip the library then keeps.
        let flutes = match self.flutes.trim() {
            "" => None,
            typed => Some(typed.parse::<u64>().map_err(|_| format!("`{typed}` is not a whole number of flutes"))?),
        };
        let tool = json!({
            "name": text(&self.name),
            "manufacturer": text(&self.manufacturer),
            "part_number": text(&self.part_number),
            "kind": self.kind.trim(),
            "diameter": num("diameter", &self.diameter)?,
            "shaft": num("shank", &self.shaft)?,
            "flute_length": num("flute length", &self.flute)?,
            "overall_length": num("overall length", &self.oal)?,
            "flutes": flutes,
            "corner_radius": num("corner radius", &self.corner)?,
            "tip_angle": num("tip angle", &self.tip_angle)?,
            "tip_diameter": num("tip flat", &self.tip_dia)?,
            "product_link": text(&self.link),
            "presets": presets,
        });
        let mut params = json!({ "tool": tool });
        if let Some(id) = id {
            params["id"] = json!(id);
        }
        Ok(params)
    }
}

/// The page's own state: what is being looked at, what is being typed, and what it said last.
#[derive(Default)]
pub struct Tooling {
    /// Free-text search: id, name, part number, manufacturer or family.
    pub search: String,
    /// The family chip that is on, or empty for every family.
    pub family: String,
    pub sort: Sort,
    /// The tool the detail panel shows.
    pub selected: Option<String>,
    /// The form, while one is open.
    pub form: Option<ToolForm>,
    /// What the last write refused, in the engine's own words.
    pub error: Option<String>,
    /// What the last write did.
    pub note: Option<String>,
    /// The machine profile read for a session with no job (`machine.get`).
    pub machine: Option<Value>,
    pub machine_tried: bool,
    /// The rows the list shows, as indices into the library's tools, and what they were built for.
    rows: Vec<usize>,
    rows_of: String,
    /// How many rows the last frame laid out — the list is virtualised, so this is the window's
    /// height divided by a row, not the library's size.
    pub drawn: usize,
    /// How many tools the filter matched.
    pub matched: usize,
}

impl Tooling {
    /// The rows of the list for the filter on show, rebuilt when the filter, the order or the
    /// library itself changes — never per frame, and never per row.
    pub(super) fn rows(&mut self, library: &Library) -> &[usize] {
        let key = format!("{}|{}|{}|{}|{}", self.search, self.family, self.sort.id(), library.generation, library.tools.len());
        if self.rows_of != key {
            let needle = self.search.trim().to_lowercase();
            let mut rows: Vec<usize> = library
                .tools
                .iter()
                .enumerate()
                .filter(|(_, t)| self.family.is_empty() || t.family == self.family)
                .filter(|(_, t)| {
                    needle.is_empty()
                        || t.name.to_lowercase().contains(&needle)
                        || t.id.to_lowercase().contains(&needle)
                        || t.family.to_lowercase().contains(&needle)
                        || t.part_number.as_deref().is_some_and(|p| p.to_lowercase().contains(&needle))
                        || t.manufacturer.as_deref().is_some_and(|m| m.to_lowercase().contains(&needle))
                })
                .map(|(i, _)| i)
                .collect();
            rows.sort_by(|a, b| self.sort.order()(&library.tools[*a], &library.tools[*b]));
            self.rows = rows;
            self.rows_of = key;
        }
        self.matched = self.rows.len();
        &self.rows
    }

    /// The tool the detail panel draws: the selected one, or the first row of the list that has a
    /// cutter to draw — a page that opens on nothing is a page that has to be poked, and a laser
    /// has no geometry to show, so it is only the fallback when nothing else is left.
    fn detail<'a>(&self, library: &'a Library) -> Option<&'a LibraryTool> {
        if let Some(id) = self.selected.as_deref()
            && let Some(t) = library.tools.iter().find(|t| t.id == id)
        {
            return Some(t);
        }
        self.rows
            .iter()
            .filter_map(|i| library.tools.get(*i))
            .find(|t| t.diameter.is_finite() && t.diameter > 0.0)
            .or_else(|| self.rows.first().and_then(|i| library.tools.get(*i)))
    }
}

/// What a click on the page asked the engine for, applied after the frame is drawn.
enum PageAction {
    /// `tool.add` (no id) or `tool.edit` (with one).
    Write {
        id: Option<String>,
        params: Value,
    },
    Retire(String),
    /// Leave the page for the column it was opened from, which is also what Escape does.
    Close,
}

/// The page's entry point: take the state out of the app, draw, and put it back with whatever the
/// frame asked for.
pub fn page(app: &mut SolveApp, ui: &mut egui::Ui, full: Rect) {
    ensure_machine(app);
    // The page owns this part of the window, so it paints it: the GPU's last frame is still in
    // the surface behind the UI, and a page that filled only its cards left the model's edges
    // showing through the gaps — a wireframe line drawn across the library and the detail card.
    // One opaque rect under everything the page draws is what makes it a page rather than a
    // transparent overlay on the view it replaced.
    ui.painter().rect_filled(full, 0.0, solidcraft_theme::Tokens::get().panel);
    // The page is full width, so it has to start where the Browser ends: `ui.max_rect()` runs
    // under the shell's left card, and a machine card drawn there is half behind the tree. The
    // shell's content rect is this frame's answer to "what is left of the window".
    let full = app.shell.content.map_or(full, |content| full.intersect(content));
    let mut tooling = std::mem::take(&mut app.manufacture.tooling);
    let library = app.manufacture.library.take();
    let mut actions = Vec::new();
    // The page's shared card header: its title and the 26 pt close target in the corner, which
    // publishes `dialog:close` for the control port. A page with no close is a page an operator
    // leaves by closing the window (#t_9996923a): the ribbon's section names above the controls
    // column are headings, and the column's own tabs are not drawn while this page is.
    let head_h = solidcraft_theme::Tokens::get().form_header_height;
    let head = Rect::from_min_size(full.min, vec2(full.width(), head_h));
    let mut close = false;
    {
        let mut head_ui = ui.new_child(egui::UiBuilder::new().max_rect(head).id_salt("tooling_header"));
        head_ui.set_width(head.width());
        crate::ui_kit::panel::header(&mut head_ui, "library", solidcraft_ui_text::tr("ui.manufacture_panel_machine"), || close = true);
    }
    let body = Rect::from_min_max(pos2(full.left(), head.bottom()), full.max);
    {
        let job = app.manufacture.job.as_ref();
        let machine = app.manufacture.machine.as_ref();
        draw(&mut tooling, library.as_ref(), job, machine, ui, body, &mut actions);
    }
    app.manufacture.tooling = tooling;
    app.manufacture.library = library;
    if close {
        actions.push(PageAction::Close);
    }
    apply_actions(app, actions);
}

/// Read the machine profile once when the session has no job — the job's reply carries it
/// otherwise, and `poll_job` keeps that one up to date.
fn ensure_machine(app: &mut SolveApp) {
    if app.manufacture.machine.is_some() || app.manufacture.tooling.machine_tried {
        return;
    }
    app.manufacture.tooling.machine_tried = true;
    if let Ok(v) = app.session.execute("machine.get", &json!({})) {
        app.manufacture.tooling.machine = v.get("machine").cloned().filter(|m| !m.is_null());
    }
}

fn apply_actions(app: &mut SolveApp, actions: Vec<PageAction>) {
    for action in actions {
        match action {
            PageAction::Write { id, params } => {
                let (cmd, said) = match &id {
                    Some(_) => ("tool.edit", "ui.tooling_saved"),
                    None => ("tool.add", "ui.tooling_added"),
                };
                match app.run(cmd, params) {
                    Ok(reply) => {
                        let name = reply["tool"]["name"].as_str().unwrap_or_default().to_string();
                        app.manufacture.tooling.form = None;
                        app.manufacture.tooling.error = None;
                        // The row was filed, and the engine's own notes about it are shown with the
                        // confirmation: a head ten times its shaft is legal and worth seeing, and a
                        // note that only travelled in the reply's JSON would never reach the
                        // operator who typed the number.
                        let mut note = solidcraft_ui_text::format(said, &[("name", &name)]);
                        let advisories: Vec<&str> = reply["advisories"].as_array().map(|a| a.iter().filter_map(Value::as_str).collect()).unwrap_or_default();
                        if !advisories.is_empty() {
                            note = format!("{note} · {}", advisories.join("; "));
                        }
                        app.manufacture.tooling.note = Some(note);
                        // The library the page shows is the merged one: read it again, on the
                        // worker, the same way its first read was taken.
                        app.manufacture.library = None;
                        app.manufacture.library_missing = false;
                        app.manufacture.reading = None;
                        // A tool that was just added is behind whatever filter was on: the list
                        // goes back to the whole library so the row is there to see, and the
                        // detail card shows the tool itself, not a search result left over.
                        if id.is_none() {
                            app.manufacture.tooling.search.clear();
                            app.manufacture.tooling.family.clear();
                        }
                        if reply["tool"]["id"].as_str().is_some_and(|id| !id.is_empty()) {
                            app.manufacture.tooling.selected = reply["tool"]["id"].as_str().map(str::to_string);
                        }
                    }
                    Err(why) => app.manufacture.tooling.error = Some(why),
                }
            }
            PageAction::Retire(id) => match app.run("tool.retire", json!({ "id": id })) {
                Ok(_) => {
                    app.manufacture.tooling.error = None;
                    app.manufacture.tooling.note = Some(solidcraft_ui_text::tr("ui.tooling_retired").to_string());
                    app.manufacture.tooling.selected = None;
                    app.manufacture.tooling.form = None;
                    app.manufacture.library = None;
                    app.manufacture.library_missing = false;
                    app.manufacture.reading = None;
                }
                Err(why) => app.manufacture.tooling.error = Some(why),
            },
            // The header's close: the page goes back to the column it was opened from, through the
            // same switch Escape and `ui.manufacture {panel}` use.
            PageAction::Close => {
                close_page(app);
            }
        }
    }
}

/// Draw the page: the panel tabs, then the machine and rack on the left, the library in the
/// middle, and the detail (or the form) on the right.
fn draw(
    tooling: &mut Tooling,
    library: Option<&Library>,
    job: Option<&Value>,
    machine: Option<&Value>,
    ui: &mut egui::Ui,
    full: Rect,
    actions: &mut Vec<PageAction>,
) {
    let t = solidcraft_theme::Tokens::get();
    let inner = full.shrink2(vec2(t.space_12, t.space_8));
    if inner.width() < 240.0 || inner.height() < 160.0 {
        return;
    }
    // The ribbon above this page already carries the Manufacture panels as tabs, so the page
    // draws no second tab strip: the body starts at the top of the space it was given.
    let body = inner;

    let left_w = 296.0_f32.min(body.width() * 0.34);
    let right_w = 380.0_f32.min(body.width() * 0.40);
    let gap = t.space_8;
    let left = Rect::from_min_size(body.min, vec2(left_w, body.height()));
    let right = Rect::from_min_size(pos2(body.right() - right_w, body.top()), vec2(right_w, body.height()));
    let middle = Rect::from_min_max(pos2(left.right() + gap, body.top()), pos2(right.left() - gap, body.bottom()));

    // ---- the machine and the rack ----------------------------------------------------------
    let mut left_ui = ui.new_child(egui::UiBuilder::new().max_rect(left).id_salt("tooling_machine"));
    left_ui.set_width(left_w);
    egui::ScrollArea::vertical().id_salt("tooling_machine_scroll").show(&mut left_ui, |ui| {
        machine_card(machine, ui);
        ui.add_space(t.space_8);
        rack_card(job, machine, ui);
        machine_sources(machine, ui);
    });

    // ---- the library ------------------------------------------------------------------------
    let mut mid_ui = ui.new_child(egui::UiBuilder::new().max_rect(middle).id_salt("tooling_library"));
    mid_ui.set_width(middle.width());
    library_browser(tooling, library, &mut mid_ui);

    // ---- the detail, or the form ------------------------------------------------------------
    let mut right_ui = ui.new_child(egui::UiBuilder::new().max_rect(right).id_salt("tooling_detail"));
    right_ui.set_width(right_w);
    if tooling.form.is_some() {
        form_card(tooling, &mut right_ui, actions);
    } else {
        // The detail is taller than a short window: the drawing, every number, the presets and
        // the manufacturer's page scroll rather than running under the History strip, where a
        // button cannot be clicked.
        let col_h = right.height();
        egui::ScrollArea::vertical().id_salt("tooling_detail_scroll").show(&mut right_ui, |ui| {
            detail_card(tooling, library, ui, col_h, actions);
        });
    }
}

/// One heading with a rule under it.
fn section(ui: &mut egui::Ui, key: &str) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
}

/// A label and its value on one row, the value in the reading face.
fn row(ui: &mut egui::Ui, label: &str, value: &str) {
    let t = solidcraft_theme::Tokens::get();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(label).size(t.font_small).color(t.text_dim));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            // The value gets the rest of the line and is cut rather than wrapped: a machine's
            // name that wraps pushes the row under the one above it, and the whole value is on
            // the hover for the two that are longer than the column.
            ui.add(egui::Label::new(egui::RichText::new(value).size(t.font_small).color(t.text)).truncate().halign(egui::Align::RIGHT))
                .on_hover_text(value);
        });
    });
}

/// A length in millimetres, or an em dash when the library has no number for it — a laser has no
/// flute length, and `?` beside "Flute length" reads as a question about the tool rather than
/// about the catalogue's coverage.
fn mm_or(v: Option<f64>) -> String {
    v.filter(|v| v.is_finite() && *v > 0.0).map(|v| format!("{} mm", mm(Some(v)))).unwrap_or_else(|| "—".to_string())
}

/// A diameter the way a row prints it: `Ø3.175`, or `Ø—` for a tool that does not cut (a laser).
fn dia(d: f64) -> String {
    if d.is_finite() && d > 0.0 { format!("Ø{}", trim(d)) } else { "Ø—".to_string() }
}

/// `360 × 240 × 140`, trailing zeros away.
fn dims(v: &Value, x: &str, y: &str, z: &str) -> String {
    let n = |k: &str| v.get(k).and_then(Value::as_f64).map(trim).unwrap_or_else(|| "?".to_string());
    format!("{} × {} × {}", n(x), n(y), n(z))
}

/// The machine the job runs on, every number read from the profile and labelled with where it
/// came from.
fn machine_card(machine: Option<&Value>, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_machine")).size(t.font_heading).strong());
    let Some(m) = machine else {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_no_machine")).size(t.font_small).color(t.text_dim));
        return;
    };
    crate::scenario::publish_handle("tooling:machine", ui.max_rect().center());
    row(ui, solidcraft_ui_text::tr("ui.tooling_machine_name"), m["name"].as_str().unwrap_or("?"));
    row(
        ui,
        solidcraft_ui_text::tr("ui.tooling_machine_firmware"),
        &format!("{} · {}", m["firmware"].as_str().unwrap_or("?"), m["post"].as_str().unwrap_or("?")),
    );

    ui.add_space(t.space_6);
    section(ui, "ui.tooling_envelope");
    let env = &m["envelope"];
    row(ui, solidcraft_ui_text::tr("ui.tooling_work_area"), &format!("{} mm", dims(env, "x", "y", "z")));
    if let Some(z) = env["z_check"].as_f64() {
        row(ui, solidcraft_ui_text::tr("ui.tooling_z_check"), &format!("{} mm", trim(z)));
    }

    ui.add_space(t.space_6);
    section(ui, "ui.tooling_spindle");
    let sp = &m["spindle"];
    let rpm = |k: &str| sp.get(k).and_then(Value::as_f64).map(trim).unwrap_or_else(|| "?".to_string());
    row(ui, solidcraft_ui_text::tr("ui.tooling_spindle_range"), &format!("{} – {} rpm", rpm("min_rpm"), rpm("max_rpm")));
    row(ui, solidcraft_ui_text::tr("ui.tooling_max_shank"), &format!("{} mm", sp["max_shank_dia"].as_f64().map(trim).unwrap_or_else(|| "?".to_string())));
    let collets: Vec<String> = sp["collets"]
        .as_array()
        .map(|c| c.iter().map(|c| format!("S{}={}", c["index"].as_u64().unwrap_or(0), c["dia"].as_f64().map(trim).unwrap_or_default())).collect())
        .unwrap_or_default();
    if !collets.is_empty() {
        ui.label(egui::RichText::new(collets.join("  ")).size(t.font_micro).color(t.text_dim));
    }

    ui.add_space(t.space_6);
    section(ui, "ui.tooling_feeds");
    let f = &m["feeds"];
    let num = |k: &str| f.get(k).and_then(Value::as_f64).map(trim);
    row(ui, solidcraft_ui_text::tr("ui.tooling_max_feed"), &format!("{} mm/min", num("max_feed_xy").unwrap_or_else(|| "?".into())));
    row(ui, solidcraft_ui_text::tr("ui.tooling_max_rapid"), &format!("{} mm/min", num("max_rapid").unwrap_or_else(|| "?".into())));
    // The two the planner's cycle time is modelled with. Absent is `None` and the row says so
    // rather than inventing a machine's number.
    row(ui, solidcraft_ui_text::tr("ui.tooling_acceleration"), &num("acceleration_xyz").map(|v| format!("{v} mm/s²")).unwrap_or_else(|| "—".to_string()));
    row(ui, solidcraft_ui_text::tr("ui.tooling_junction"), &num("junction_deviation_mm").map(|v| format!("{v} mm")).unwrap_or_else(|| "—".to_string()));

    ui.add_space(t.space_6);
    section(ui, "ui.tooling_atc");
    let atc = &m["atc"];
    row(
        ui,
        solidcraft_ui_text::tr("ui.tooling_atc_pockets"),
        &format!("{} · {}", atc["slots"].as_u64().unwrap_or(0), atc["slot_planning"].as_str().unwrap_or("")),
    );

    // Where every number above came from, in the profile's own words. A table of numbers without
    // its source is a table somebody made up. Drawn after the rack — see `machine_sources`.
}

/// The provenance block of the machine card, drawn under the rack so that the numbers and the
/// pockets are both on screen without a scroll: the sources are long and are the last thing an
/// operator needs to see, not the first.
fn machine_sources(machine: Option<&Value>, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    let Some(m) = machine else { return };
    let f = &m["feeds"];
    ui.add_space(t.space_8);
    section(ui, "ui.tooling_source");
    if let Some(src) = m["source"].as_str() {
        ui.label(egui::RichText::new(src).size(t.font_micro).color(t.text_dim).italics());
    }
    if let Some(planner) = f["planner_source"].as_str().filter(|s| !s.is_empty()) {
        ui.label(egui::RichText::new(planner).size(t.font_micro).color(t.text_dim).italics());
    }
    if let Some(unknown) = m["unknowns"].as_object().filter(|u| !u.is_empty()) {
        ui.add_space(t.space_6);
        section(ui, "ui.tooling_unknowns");
        for (key, why) in unknown {
            ui.label(egui::RichText::new(format!("{key}: {}", why.as_str().unwrap_or(""))).size(t.font_micro).color(t.text_dim));
        }
    }
}

/// The six pockets, what is mounted in each, and which of them the job actually cuts with.
fn rack_card(job: Option<&Value>, machine: Option<&Value>, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_rack")).size(t.font_heading).strong());
    let slots = machine.and_then(|m| m["atc"]["slots"].as_u64()).unwrap_or(6).max(1);
    let tools: Vec<&Value> = job.and_then(|j| j["tools"].as_array()).map(|a| a.iter().collect()).unwrap_or_default();
    // How many operations each pocket cuts: the job's own word on what the rack is for.
    let mut used: Vec<(i64, usize)> = Vec::new();
    for op in job.and_then(|j| j["operations"].as_array()).into_iter().flatten() {
        if let Some(slot) = op["slot"].as_i64() {
            match used.iter_mut().find(|(s, _)| *s == slot) {
                Some((_, n)) => *n += 1,
                None => used.push((slot, 1)),
            }
        }
    }
    for slot in 1..=slots {
        let mounted = tools.iter().find(|t| t["slot"].as_i64() == i64::try_from(slot).ok());
        let count = used.iter().find(|(s, _)| *s == i64::try_from(slot).unwrap_or(-1)).map(|(_, n)| *n).unwrap_or(0);
        let rect = ui.max_rect();
        let _ = rect;
        let (name, detail) = match mounted {
            Some(tool) => {
                let dia = tool["diameter"].as_f64().unwrap_or(0.0);
                let flutes = tool["flutes"].as_u64().unwrap_or(0);
                let collet = tool["collet"].as_u64().map(|c| format!("S{c}")).unwrap_or_else(|| "—".to_string());
                (format!("T{slot} · {}", tool["name"].as_str().unwrap_or("?")), format!("Ø{} · {flutes} fl · {collet}", trim(dia)))
            }
            None => (format!("T{slot} · —"), solidcraft_ui_text::tr("ui.tooling_rack_empty").to_string()),
        };
        let resp = ui.push_id(("rack", slot), |ui| {
            ui.vertical(|ui| {
                ui.label(egui::RichText::new(name).size(t.font_small).color(if mounted.is_some() { t.text } else { t.text_dim }));
                let line = if count > 0 {
                    format!("{detail} · {}", solidcraft_ui_text::format("ui.tooling_rack_used", &[("n", &count.to_string())]))
                } else {
                    format!("{detail} · {}", solidcraft_ui_text::tr("ui.tooling_rack_unused"))
                };
                ui.label(egui::RichText::new(line).size(t.font_micro).color(t.text_dim));
            });
        });
        crate::scenario::publish_handle(&format!("tooling:rack:{slot}"), resp.response.rect.center());
        ui.add_space(t.space_4);
    }
    if job.is_none() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_no_job")).size(t.font_micro).color(t.text_dim));
    }
}

/// A field at the width its row gives it: the kit's shared cell editor inside a bounded slot.
fn narrow_field(ui: &mut egui::Ui, id: egui::Id, value: &mut String, width: f32, hint: &str) -> egui::Response {
    ui.scope(|ui| {
        ui.set_max_width(width);
        crate::ui_kit::cell_editor(ui, id, value, hint, false)
    })
    .inner
}

/// The library: search, family chips, order, and the rows the window shows.
fn library_browser(tooling: &mut Tooling, library: Option<&Library>, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_library")).size(t.font_heading).strong());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let add = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_add"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("tooling:add", add.rect.center());
            if add.clicked() {
                tooling.form = Some(ToolForm::new_tool(library));
                tooling.error = None;
                tooling.note = None;
            }
        });
    });
    let Some(library) = library else {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_reading")).size(t.font_small).color(t.text_dim));
        tooling.drawn = 0;
        return;
    };
    // The search box: one command, `tool.library {search}`, in the page's own hand — it filters the
    // reply already read rather than asking for it again.
    let search = crate::ui_kit::cell_editor(
        ui,
        ui.make_persistent_id("tooling:search"),
        &mut tooling.search,
        solidcraft_ui_text::tr("ui.tooling_search_hint"),
        false,
    );
    crate::scenario::publish_handle("tooling:search", search.rect.center());
    ui.add_space(t.space_4);
    egui::ScrollArea::horizontal().id_salt("tooling_families").max_height(24.0).show(ui, |ui| {
        ui.horizontal(|ui| {
            for family in std::iter::once(String::new()).chain(library.families.iter().cloned()) {
                let label = if family.is_empty() { solidcraft_ui_text::tr("ui.tooling_all").to_string() } else { family.clone() };
                let on = tooling.family == family;
                let chip = ui.push_id(("family", &family), |ui| crate::ui_kit::choice_chip(ui, &family, &label, on));
                crate::scenario::publish_handle(&format!("tooling:family:{}", display_name(&family)), chip.inner.rect.center());
                if chip.inner.clicked() {
                    tooling.family = family;
                }
            }
        });
    });
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_sort")).size(t.font_micro).color(t.text_dim));
        for sort in Sort::ALL {
            let on = tooling.sort == sort;
            let chip = ui.push_id(("sort", sort.id()), |ui| crate::ui_kit::choice_chip(ui, sort.id(), &solidcraft_ui_text::tr(sort.label()), on));
            crate::scenario::publish_handle(&format!("tooling:sort:{}", sort.id()), chip.inner.rect.center());
            if chip.inner.clicked() {
                tooling.sort = sort;
            }
        }
    });
    ui.add_space(t.space_4);

    let rows: Vec<usize> = tooling.rows(library).to_vec();
    let total = rows.len();
    // The space left under the search box, chips and order — `max_rect()` is the whole column,
    // and a list laid out from there is drawn through the controls above it.
    let rect = ui.available_rect_before_wrap();
    let footer = 18.0;
    let list_h = (rect.height() - footer).max(ROW_H);
    let list = Rect::from_min_size(rect.min, vec2(rect.width(), list_h));
    let mut drawn = 0;
    let mut clicked = None;
    let mut list_ui = ui.new_child(egui::UiBuilder::new().max_rect(list).id_salt("tooling_rows"));
    egui::ScrollArea::vertical().id_salt("tooling_rows_scroll").show_rows(&mut list_ui, ROW_H, total, |ui, range| {
        for i in range {
            let Some(&index) = rows.get(i) else { continue };
            let tool = &library.tools[index];
            let on = tooling.selected.as_deref() == Some(tool.id.as_str());
            let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), ROW_H - 2.0), egui::Sense::click());
            let painter = ui.painter();
            if on {
                painter.rect_filled(rect, t.radius_sm as f32, t.accent_soft);
            } else if resp.hovered() {
                painter.rect_filled(rect, t.radius_sm as f32, t.hover);
            }
            // The tool, at its own proportions, through the viewport's renderer: fitted to its
            // width and cut off at the row, because eight-to-one is what a cutter's proportions
            // are and a box fit turns that into a four-pixel sliver nobody can read.
            let thumb = Rect::from_min_size(pos2(rect.left() + 3.0, rect.top() + 3.0), vec2(28.0, rect.height() - 6.0));
            draw_thumb(painter, thumb, tool, THUMB_FACES, 30.0);
            let x = thumb.right() + 6.0;
            painter.text(pos2(x, rect.top() + 4.0), egui::Align2::LEFT_TOP, &tool.name, egui::FontId::proportional(t.font_small), t.text);
            let mut detail = format!(
                "{} · fl {} · {} fl",
                dia(tool.diameter),
                mm_or(tool.flute_length),
                if tool.flutes > 0 { tool.flutes.to_string() } else { "—".to_string() }
            );
            if let Some(link) = tool.product_link.as_deref() {
                detail.push_str(" · ↗");
                let _ = link;
            }
            painter.text(
                pos2(x, rect.top() + 20.0),
                egui::Align2::LEFT_TOP,
                format!("{detail} · {}", tool.family),
                egui::FontId::proportional(t.font_micro),
                t.text_dim,
            );
            crate::scenario::publish_handle(&format!("tooling:row:{i}"), rect.center());
            drawn += 1;
            if resp.clicked() {
                clicked = Some(tool.id.clone());
            }
        }
    });
    if let Some(id) = clicked {
        tooling.selected = Some(id);
        tooling.form = None;
    }
    tooling.drawn = drawn;
    crate::scenario::publish_count("tooling_rows", total as f64);
    crate::scenario::publish_count("tooling_rows_drawn", drawn as f64);
    // What the filter left, in the page's own words, under the list.
    ui.allocate_space(vec2(list.width(), list_h));
    let said = solidcraft_ui_text::format(
        "ui.tooling_showing",
        &[("shown", &drawn.to_string()), ("matched", &total.to_string()), ("all", &library.tools.len().to_string())],
    );
    ui.label(egui::RichText::new(said).size(t.font_micro).color(t.text_dim));
}

/// A family chip's handle name: the family's own words, or `all` for the empty one.
fn display_name(family: &str) -> &str {
    if family.is_empty() { "all" } else { family }
}

/// The selected tool, large, with its numbers beside it.
fn detail_card(tooling: &mut Tooling, library: Option<&Library>, ui: &mut egui::Ui, column_h: f32, actions: &mut Vec<PageAction>) {
    let t = solidcraft_theme::Tokens::get();
    let Some(library) = library else { return };
    let Some(tool) = tooling.detail(library) else {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_none")).size(t.font_small).color(t.text_dim));
        return;
    };
    let id = tool.id.clone();
    let name = tool.name.clone();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(&name).size(t.font_heading).strong());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let retire = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_retire"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("tooling:retire", retire.rect.center());
            if retire.clicked() {
                actions.push(PageAction::Retire(id.clone()));
            }
            let edit = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_edit"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("tooling:edit", edit.rect.center());
            if edit.clicked() {
                tooling.form = Some(ToolForm::of(tool));
                tooling.error = None;
            }
        });
    });
    ui.label(egui::RichText::new(format!("{} · {}", tool.family, tool.kind)).size(t.font_micro).color(t.text_dim));
    if let Some(note) = &tooling.note {
        ui.label(egui::RichText::new(note).size(t.font_micro).color(t.accent));
    }
    if let Some(err) = &tooling.error {
        ui.label(egui::RichText::new(err).size(t.font_micro).color(t.error));
    }
    // Legal numbers that read like a typo — a head several times its shaft. The engine puts them
    // on the row's reply; a row that is merely filed should still say so on the page that shows it.
    if let Some(notes) = library.advisories.get(&tool.id) {
        for note in notes {
            ui.label(egui::RichText::new(note.as_str()).size(t.font_micro).color(t.warning));
        }
    }

    // The drawing: the cutter as an elevation, in one scale, with its two lengths bracketed in a
    // gutter beside it and its cutting end detailed where the card's scale would lose it.
    let h = (column_h * 0.42).clamp(150.0, 280.0);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), h), egui::Sense::hover());
    ui.painter().rect_filled(rect, t.radius_sm as f32, t.panel_header);
    // The drawing is clipped to its card. A cutter's geometry is drawn from the library's numbers
    // and one bad number (a shank wider than the card, a tip angle that projects a point off the
    // frame) would otherwise paint a hairline across the numbers and the page — the drawing is a
    // card, and a card clips.
    let frame = rect.shrink(t.space_8);
    let sketch = ui.painter().with_clip_rect(frame);
    draw_cutter(&sketch, frame, tool, DETAIL_FACES, DETAIL_TURN);
    crate::scenario::publish_handle("tooling:drawing", rect.center());

    ui.add_space(t.space_6);
    // The numbers the drawing is to scale with, in the library's own words.
    row(ui, solidcraft_ui_text::tr("ui.tooling_diameter"), &format!("{} mm", dia(tool.diameter)));
    row(ui, solidcraft_ui_text::tr("ui.tooling_shank"), &format!("{} mm", dia(tool.shank)));
    row(ui, solidcraft_ui_text::tr("ui.tooling_collet"), &tool.collet.map(|c| format!("S{c}")).unwrap_or_else(|| "—".to_string()));
    row(ui, solidcraft_ui_text::tr("ui.tooling_flutes_label"), &if tool.flutes > 0 { tool.flutes.to_string() } else { "—".to_string() });
    row(ui, solidcraft_ui_text::tr("ui.tooling_flute_length"), &mm_or(tool.flute_length));
    row(ui, solidcraft_ui_text::tr("ui.tooling_overall"), &mm_or(tool.overall_length));
    // `shoulder_length` is deliberately **not** shown: nothing plans, sweeps or verifies with it
    // (see `tool_library::LibraryTool::shoulder_length`), so presenting it beside the flute and
    // overall lengths read as a fourth measurement of the head that the drawing honours. The file
    // keeps it — an operator's row still round-trips, and the catalogue stays as its maker wrote
    // it — but the card only presents the numbers geometry is built from.
    if let Some(c) = tool.corner_radius {
        row(ui, solidcraft_ui_text::tr("ui.tooling_corner"), &format!("{} mm", trim(c)));
    }
    if let Some(a) = tool.tip_angle {
        row(ui, solidcraft_ui_text::tr("ui.tooling_tip_angle"), &format!("{}°", trim(a)));
    }
    if let Some(d) = tool.tip_diameter {
        row(ui, solidcraft_ui_text::tr("ui.tooling_tip_flat"), &format!("{} mm", trim(d)));
    }
    if let Some(p) = tool.thread_pitch.as_deref() {
        row(ui, solidcraft_ui_text::tr("ui.tooling_pitch"), p);
    }
    if let Some(m) = tool.manufacturer.as_deref() {
        row(ui, solidcraft_ui_text::tr("ui.tooling_maker"), m);
    }
    if let Some(p) = tool.part_number.as_deref() {
        row(ui, solidcraft_ui_text::tr("ui.tooling_part"), p);
    }

    // What it runs at, per material: the numbers a job copies when it is created.
    if !tool.presets.is_empty() {
        ui.add_space(t.space_6);
        section(ui, "ui.tooling_presets");
        for (material, rpm, feed, plunge) in &tool.presets {
            let line = format!(
                "{material}  {} rpm · {} mm/min · plunge {}",
                rpm.map(trim).unwrap_or_else(|| "—".into()),
                feed.map(trim).unwrap_or_else(|| "—".into()),
                plunge.map(trim).unwrap_or_else(|| "—".into())
            );
            ui.label(egui::RichText::new(line).size(t.font_micro).color(t.text_dim));
        }
    }

    // The manufacturer's own page, where the library has one. This is the honest answer to
    // "photorealistic": the picture exists, it is Makera's, and one click puts it on screen.
    ui.add_space(t.space_8);
    match tool.product_link.as_deref() {
        Some(url) => {
            let button = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_product_page"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("tooling:product", button.rect.center());
            if button.clicked() {
                ui.ctx().open_url(egui::OpenUrl::new_tab(url));
            }
            ui.label(egui::RichText::new(url).size(t.font_micro).color(t.text_dim));
        }
        None => {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_no_product")).size(t.font_micro).color(t.text_dim));
        }
    }
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_scale_note")).size(t.font_micro).color(t.text_dim).italics());
}

/// The add/edit form: every number the library records, and the engine's refusal in its own words
/// when a number cannot be ground.
fn form_card(tooling: &mut Tooling, ui: &mut egui::Ui, actions: &mut Vec<PageAction>) {
    let t = solidcraft_theme::Tokens::get();
    // The form is taken out while it is drawn: the fields are edited in place, and the footer
    // writes to the page's own error line — one borrow of `tooling`, not two.
    let Some(mut form) = tooling.form.take() else { return };
    let mut keep = true;
    let editing = form.editing.clone();
    ui.label(
        egui::RichText::new(solidcraft_ui_text::tr(if editing.is_some() { "ui.tooling_edit_title" } else { "ui.tooling_add_title" }))
            .size(t.font_heading)
            .strong(),
    );
    ui.add_space(t.space_4);
    egui::ScrollArea::vertical().id_salt("tooling_form").show(ui, |ui| {
        field(ui, "tooling:f_name", solidcraft_ui_text::tr("ui.tooling_name"), &mut form.name);
        field(ui, "tooling:f_part", solidcraft_ui_text::tr("ui.tooling_part"), &mut form.part_number);
        field(ui, "tooling:f_maker", solidcraft_ui_text::tr("ui.tooling_maker"), &mut form.manufacturer);
        // The kind, as the engine parses it.
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.tooling_kind")).size(t.font_micro).color(t.text_dim));
            for kind in ["flat", "ball", "drill", "engraving", "chamfer", "thread_mill"] {
                let on = form.kind == kind;
                let chip = ui.push_id(("kind", kind), |ui| crate::ui_kit::choice_chip(ui, kind, kind, on));
                crate::scenario::publish_handle(&format!("tooling:kind:{kind}"), chip.inner.rect.center());
                if chip.inner.clicked() {
                    form.kind = kind.to_string();
                }
            }
        });
        ui.add_space(t.space_4);
        pair(
            ui,
            "tooling:f_dia",
            "tooling:f_shaft",
            solidcraft_ui_text::tr("ui.tooling_diameter"),
            &mut form.diameter,
            solidcraft_ui_text::tr("ui.tooling_shank"),
            &mut form.shaft,
        );
        pair(
            ui,
            "tooling:f_flute",
            "tooling:f_oal",
            solidcraft_ui_text::tr("ui.tooling_flute_length"),
            &mut form.flute,
            solidcraft_ui_text::tr("ui.tooling_overall"),
            &mut form.oal,
        );
        pair(
            ui,
            "tooling:f_flutes",
            "tooling:f_corner",
            solidcraft_ui_text::tr("ui.tooling_flutes_label"),
            &mut form.flutes,
            solidcraft_ui_text::tr("ui.tooling_corner"),
            &mut form.corner,
        );
        pair(
            ui,
            "tooling:f_tipangle",
            "tooling:f_tipdia",
            solidcraft_ui_text::tr("ui.tooling_tip_angle"),
            &mut form.tip_angle,
            solidcraft_ui_text::tr("ui.tooling_tip_flat"),
            &mut form.tip_dia,
        );
        field(ui, "tooling:f_link", solidcraft_ui_text::tr("ui.tooling_link"), &mut form.link);

        ui.add_space(t.space_6);
        section(ui, "ui.tooling_presets");
        let mut drop: Option<usize> = None;
        for (i, preset) in form.presets.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                let mat = narrow_field(ui, ui.make_persistent_id(("tooling:mat", i)), &mut preset.material, 84.0, "");
                crate::scenario::publish_handle(&format!("tooling:f_mat:{i}"), mat.rect.center());
                let rpm = narrow_field(ui, ui.make_persistent_id(("tooling:rpm", i)), &mut preset.rpm, 54.0, "rpm");
                crate::scenario::publish_handle(&format!("tooling:f_rpm:{i}"), rpm.rect.center());
                let feed = narrow_field(ui, ui.make_persistent_id(("tooling:feed", i)), &mut preset.feed, 54.0, "feed");
                crate::scenario::publish_handle(&format!("tooling:f_feed:{i}"), feed.rect.center());
                let plunge = narrow_field(ui, ui.make_persistent_id(("tooling:plunge", i)), &mut preset.plunge, 54.0, "plunge");
                crate::scenario::publish_handle(&format!("tooling:f_plunge:{i}"), plunge.rect.center());
                if crate::ui_kit::button(ui, "−", crate::ui_kit::Button::Small).clicked() {
                    drop = Some(i);
                }
            });
        }
        if let Some(i) = drop {
            form.presets.remove(i);
        }
        if crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_preset_add"), crate::ui_kit::Button::Small).clicked() {
            form.presets.push(PresetRow { material: "Aluminum".to_string(), ..PresetRow::default() });
        }
    });

    // The apples, at the foot of the form where a long form cannot push them out.
    ui.add_space(t.space_6);
    if let Some(err) = &tooling.error {
        ui.label(egui::RichText::new(err).size(t.font_small).color(t.error));
    }
    ui.horizontal(|ui| {
        let save = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_save"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("tooling:save", save.rect.center());
        if save.clicked() {
            match form.params(editing.as_deref()) {
                Ok(params) => {
                    tooling.error = None;
                    actions.push(PageAction::Write { id: editing.clone(), params });
                    keep = false;
                }
                Err(why) => tooling.error = Some(why),
            }
        }
        let cancel = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.tooling_cancel"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("tooling:cancel", cancel.rect.center());
        if cancel.clicked() {
            keep = false;
            tooling.error = None;
        }
    });
    if keep {
        tooling.form = Some(form);
    }
}

/// A labelled single-line field, its handle published for a script to click and type into.
fn field(ui: &mut egui::Ui, handle: &str, label: &str, value: &mut String) {
    let t = solidcraft_theme::Tokens::get();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(label).size(t.font_micro).color(t.text_dim));
        let resp = crate::ui_kit::cell_editor(ui, ui.make_persistent_id(handle), value, "", false);
        crate::scenario::publish_handle(handle, resp.rect.center());
    });
}

/// Two labelled fields on one line, half the width each.
fn pair(ui: &mut egui::Ui, ha: &str, hb: &str, la: &str, a: &mut String, lb: &str, b: &mut String) {
    let t = solidcraft_theme::Tokens::get();
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(la).size(t.font_micro).color(t.text_dim));
        let w = (ui.available_width() * 0.5 - 40.0).max(40.0);
        let ra = narrow_field(ui, ui.make_persistent_id(ha), a, w, "");
        crate::scenario::publish_handle(ha, ra.rect.center());
        ui.label(egui::RichText::new(lb).size(t.font_micro).color(t.text_dim));
        let rb = narrow_field(ui, ui.make_persistent_id(hb), b, w, "");
        crate::scenario::publish_handle(hb, rb.rect.center());
    });
}

/// Draw one library tool, to scale, into `rect`, and dimension it.
///
/// One orthographic scale carries every length in the picture — the overall length, the flute
/// length, each diameter — so two tools drawn in the same box have their numbers in exactly the
/// ratio the catalogue states. The tip is the shape the tool is ground with (`TipShape` from the
/// viewport's own conversion), the cutting length carries the grooves of `flutes` flutes, and the
/// brackets for the two lengths sit in a gutter left of the silhouette, never over it.
///
/// `faces` and `turn_deg` are the knobs of the orbited render the list thumbnails use; an
/// elevation looks straight at the tool, so neither changes it, and they stay in the signature so
/// the card and its tests reach the one drawing through it.
pub(super) fn draw_cutter(painter: &egui::Painter, rect: Rect, tool: &LibraryTool, faces: usize, turn_deg: f32) {
    let _ = (faces, turn_deg);
    let t = solidcraft_theme::Tokens::get();
    let Some(el) = Elevation::of(&shape_of(tool)) else { return };
    let lay = preview_layout(rect, &el);
    let draw = Drawer { out: painter, el: &el, axis: lay.axis_x, tip_y: lay.tip_y, scale: lay.scale, t: &t, bounds: lay.frame };
    draw.body(el.oal);
    draw.outline(el.oal);

    // The brackets run tip-up: `OAL` outermost, the flute length nearer the body, the numbers to
    // the left of their own lines and therefore clear of both the tool and the detail box.
    if lay.dimensions {
        if let Some(flute) = el.flute {
            draw.dimension(lay.flute_x, 0.0, flute, &format!("fl {}", mm(Some(flute))));
        }
        draw.dimension(lay.oal_x, 0.0, el.oal, &format!("OAL {}", mm(Some(el.oal))));
    }

    if let Some(boxed) = lay.detail {
        draw_detail(painter, boxed, lay.scale, lay.detail_scale, lay.detail_span, &el, &t);
    }
}

/// The cutting end again, enlarged, in its own clipped box: where a 0.2 mm drill's 118° point, or
/// its first flute, would be less than a pixel at the card's own scale.
fn draw_detail(painter: &egui::Painter, boxed: Rect, card_scale: f32, scale: f32, span: f64, el: &Elevation, t: &solidcraft_theme::Tokens) {
    painter.rect_filled(boxed, 4.0, t.panel);
    painter.rect_stroke(boxed, 4.0, egui::Stroke::new(1.0, t.border), egui::StrokeKind::Inside);
    let mag = if card_scale > 0.0 { (scale / card_scale).max(1.0) } else { 1.0 };
    painter.text(
        pos2(boxed.left() + 5.0, boxed.top() + 4.0),
        egui::Align2::LEFT_TOP,
        format!("TIP ×{}", mag.round()),
        egui::FontId::proportional(t.font_micro),
        t.text,
    );
    if boxed.width() > 104.0 && el.flutes > 0 {
        painter.text(
            pos2(boxed.right() - 5.0, boxed.top() + 4.0),
            egui::Align2::RIGHT_TOP,
            format!("{} fl", el.flutes),
            egui::FontId::proportional(t.font_micro),
            t.text_dim,
        );
    }
    let inner = Rect::from_min_max(pos2(boxed.left() + 5.0, boxed.top() + 20.0), pos2(boxed.right() - 5.0, boxed.bottom() - 4.0));
    let clipped = painter.with_clip_rect(inner);
    // An axis line, drafting fashion: it shows the tool is round and gives the eye the centre the
    // radii are measured from.
    clipped.line_segment([pos2(inner.center().x, inner.top()), pos2(inner.center().x, inner.bottom())], egui::Stroke::new(1.0, t.border));
    let draw = Drawer { out: &clipped, el, axis: inner.center().x, tip_y: inner.bottom() - 3.0, scale, t, bounds: inner };
    let top = span.min(el.oal);
    draw.body(top);
    draw.outline(top);
}

/// A row's thumbnail: the same renderer and the same proportions as the detail card, into a box
/// the size of a list row, clipped to it so nothing can be painted over the neighbouring rows.
pub(super) fn draw_thumb(painter: &egui::Painter, rect: Rect, tool: &LibraryTool, faces: usize, turn_deg: f32) {
    let shape = shape_of(tool);
    let view = fitted(rect, &shape, turn_deg);
    // Clipped to the row. A cutter is one part in eight long, so at this size the drawing is a
    // hairline whatever the framing: the clip is what keeps a shape that misses its box from
    // being painted across the rows beside it, which is what a stray point did (a wireframe line
    // through the list). The detail card is where the tool is drawn big enough to read.
    let clipped = painter.with_clip_rect(rect);
    let _ = draw_tool(&clipped, &CamView::Painter(view), [0.0, 0.0, 0.0], &shape, false, &solidcraft_theme::Tokens::get(), faces, None, false);
}

/// The tool as the viewport's [`ToolShape`] — the same conversion `cam.job`'s own rows go through,
/// fed from the library's numbers instead.
pub(super) fn shape_of(tool: &LibraryTool) -> ToolShape {
    ToolShape::of(&json!({
        "number": 1,
        "name": tool.name,
        "shape": tool.kind,
        "type_name": tool.kind,
        "diameter": tool.diameter,
        "shank": tool.shank,
        "flutes": tool.flutes,
        "flute_length": tool.flute_length,
        "overall_length": tool.overall_length,
        "tip_angle": tool.tip_angle,
        "tip_diameter": tool.tip_diameter,
        "corner_radius": tool.corner_radius,
    }))
}

/// How tall the drawing of a tool is, in its own millimetres: the tip, the flutes, the shank and
/// the collet nut above it — the same progression `draw_tool` draws.
fn drawn_height(shape: &ToolShape) -> f64 {
    let r = shape.radius.unwrap_or(1.0);
    let shank = shape.shank.unwrap_or(r);
    let oal = shape.oal.unwrap_or(38.0);
    oal + shank * 1.1 + shank.max(r) * 2.6
}

/// An orthographic camera onto one tool, centred in `rect` and scaled to fit it.
///
/// `turn_deg` is the yaw: 30° shows the flutes' helix and the shank behind it rather than a flat
/// silhouette, which is what makes the shape readable as a round object.
pub(super) fn fitted(rect: Rect, shape: &ToolShape, turn_deg: f32) -> View3 {
    let yaw = turn_deg.to_radians();
    let pitch = 16.0_f32.to_radians();
    let mut view = View3 { origin: Pos2::ZERO, scale: 1.0, yaw: yaw.sin_cos(), pitch: pitch.sin_cos(), spin: Spin::NONE };
    let r = shape.radius.unwrap_or(1.0);
    let shank = shape.shank.unwrap_or(r);
    let holder = shank.max(r) * 1.85;
    let top = drawn_height(shape);
    // The box the tool sweeps: the holder's own radius at the widest, the whole length tall.
    let mut lo = pos2(f32::MAX, f32::MAX);
    let mut hi = pos2(f32::MIN, f32::MIN);
    for z in [0.0, top] {
        for (x, y) in [(holder, 0.0), (-holder, 0.0), (0.0, holder), (0.0, -holder)] {
            let p = view.raw(x, y, z);
            lo = lo.min(p);
            hi = hi.max(p);
        }
    }
    let extent = (hi - lo).max(vec2(1e-3, 1e-3));
    // A margin, so the drawing sits inside its card rather than touching its edges: the box is
    // fitted to four corners of the holder at each end, and the rings between them project a
    // pixel or two outside it (the drawing was clipped at the top of the card without this).
    view.scale = ((rect.width() / (extent.x * 1.06)).min(rect.height() / (extent.y * 1.06))).max(1e-4);
    let centre = pos2((lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5);
    view.origin = rect.center() - centre.to_vec2() * view.scale;
    view
}

/// One cutter as an **elevation**: the radius of the ground body at every height above the tip.
///
/// This is the whole geometry of the preview, and it is one function — the tip grind, the flutes,
/// the step to the shank and the shank itself cannot drift apart on the page because every point
/// the painter sends to egui is `radius_at(z)` multiplied by one scale. It is built from the
/// viewport's own [`ToolShape`] classification (`TipShape` and the tip angle, flat and corner
/// radius), so the point the cutter is drawn with is the point the spindle swings.
pub(super) struct Elevation {
    pub(super) tip: TipShape,
    /// Cutting radius, mm.
    pub(super) radius: f64,
    /// Shank radius, mm — never narrower than the cut, whatever the catalogue states.
    pub(super) shank: f64,
    /// Usable flute length, mm, when the library states one.
    pub(super) flute: Option<f64>,
    /// Overall length, tip to the end of the shank, mm.
    pub(super) oal: f64,
    /// Height of the tip's grind above its deepest point, mm.
    pub(super) tip_h: f64,
    /// The flat at a V-bit's or drill's point, as a radius, mm.
    pub(super) tip_flat: f64,
    /// How far a flat cut's edge is broken, mm.
    pub(super) corner: f64,
    pub(super) flutes: usize,
}

impl Elevation {
    pub(super) fn of(shape: &ToolShape) -> Option<Self> {
        let radius = shape.radius.filter(|r| r.is_finite() && *r > 0.0)?;
        let oal = shape.oal.filter(|v| v.is_finite() && *v > radius)?;
        let shank = shape.shank.map_or(radius, |s| s.max(radius));
        let flute = shape.flute.filter(|f| f.is_finite() && *f > 0.0).map(|f| f.min(oal));
        let tip_flat = shape.tip_dia.map(|d| (d * 0.5).clamp(0.0, radius * 0.98)).unwrap_or(0.0);
        let tan_half = shape.drawn_angle().map(|a| (a.to_radians() * 0.5).tan()).filter(|v| v.is_finite() && *v > 1e-6);
        // A cone with no angle is no cone: the catalogue lost the number its shape is, so the tool
        // is drawn as the plain body the rest of its row states rather than at an invented angle.
        let tip = if shape.tip == TipShape::Cone && tan_half.is_none() { TipShape::Flat } else { shape.tip };
        let corner = shape.corner_r.unwrap_or(0.0).clamp(0.0, radius * 0.98);
        let tip_h = match tip {
            TipShape::Ball => radius,
            TipShape::Drill | TipShape::Cone => tan_half.map_or(0.0, |t| (radius - tip_flat) / t),
            TipShape::Flat => corner,
            TipShape::Cylinder => 0.0,
        };
        Some(Self { tip, radius, shank, flute, oal, tip_h: tip_h.max(0.0), tip_flat, corner, flutes: shape.flutes.max(1) })
    }

    /// Where the flutes stop: the cutting length the library states, or the whole body when it
    /// states none (there is then no step to draw, and no flute bracket either).
    pub(super) fn cut_top(&self) -> f64 {
        self.flute.unwrap_or(self.oal).min(self.oal)
    }

    pub(super) fn max_r(&self) -> f64 {
        self.shank.max(self.radius)
    }

    /// The body's radius at `z` millimetres above the deepest point: the one profile the whole
    /// drawing is made of.
    pub(super) fn radius_at(&self, z: f64) -> Option<f64> {
        if z.is_nan() || z < 0.0 || z > self.oal + 1e-9 {
            return None;
        }
        let r = if z < self.tip_h && self.tip_h > 1e-9 {
            match self.tip {
                // A hemisphere of r = Ø/2, deepest point at z = 0.
                TipShape::Ball => (self.radius * self.radius - (self.radius - z).powi(2)).max(0.0).sqrt(),
                // The included point angle, from an apex (or from the flat the catalogue gives it).
                TipShape::Drill | TipShape::Cone => self.tip_flat + (self.radius - self.tip_flat) * (z / self.tip_h),
                // A square end, with its corner break as a quarter round when the row states one.
                TipShape::Flat => {
                    let c = self.corner;
                    let d = c - z;
                    (self.radius - c) + (c * c - d * d).max(0.0).sqrt()
                }
                TipShape::Cylinder => self.radius,
            }
        } else if z <= self.cut_top() + 1e-9 {
            self.radius
        } else if self.shank > self.radius + 1e-9 {
            // The grind steps out from the cut to the shank over a short neck; that step is the
            // line that makes the flute length readable on a dark card. Short, because a real
            // cutter necks out within a millimetre — drawn as a long taper it read as a pencil.
            let neck = ((self.shank - self.radius) * 0.55).clamp(0.2, 0.7).min(self.oal - self.cut_top());
            let f = ((z - self.cut_top()) / neck.max(1e-9)).clamp(0.0, 1.0);
            self.radius + (self.shank - self.radius) * f
        } else {
            self.shank
        };
        Some(r.clamp(0.0, self.max_r()))
    }
}

/// The relief band of a cutter's flutes at (`across`, `z`): one groove per flute, 0 on a land and
/// 1 on a groove's floor. Separated from the painter so the count can be measured, not eyeballed.
pub(super) fn flute_relief(flutes: usize, tip_h: f64, cut_top: f64, across: f32, z: f64) -> f32 {
    if flutes == 0 || cut_top <= 1e-9 || z < tip_h || z > cut_top {
        return 0.0;
    }
    let n = flutes as f32;
    // A helix seen from the front leans as it climbs. The lean is a fraction of the grooves' own
    // spacing — enough to read as twist rather than as slots, small enough that the count never
    // gains or loses a band on the way up (the pitch of a real Ø3 flute is metres at this scale,
    // which is why a literal projection is drawn as a band and not as its exact path).
    let t = ((z - tip_h) as f32 / (cut_top - tip_h).max(1e-9) as f32).clamp(0.0, 1.0);
    let shift = 0.14 * ((t * 1.15 * std::f32::consts::TAU) - std::f32::consts::FRAC_PI_2).sin();
    let mut depth: f32 = 0.0;
    for k in 0..flutes {
        let centre = -0.78 + 1.56 * ((k as f32 + 0.5) / n);
        let d = (across - centre - shift).abs();
        depth = depth.max((1.0 - (d / 0.19).clamp(0.0, 1.0)).powi(2));
    }
    depth
}

/// The preview's ink: steel lit evenly from the upper left, shading across the diameter only —
/// never top to bottom. The darkest strip keeps a little over half the brightest and the outline
/// is drawn bright, so the cutting end at the bottom reads as clearly as the shank above it.
fn steel_ink(across: f32, warmth: f32) -> Color32 {
    let u = ((across + 1.0) * 0.5).clamp(0.0, 1.0);
    let bell = (-((u - 0.26) / 0.26).powi(2)).exp();
    let lit = 0.88 - 0.34 * u + 0.16 * bell;
    let warm = warmth.clamp(0.0, 1.0);
    let r = (196.0 * lit + 16.0 * warm).clamp(0.0, 252.0) as u8;
    let g = (203.0 * lit + 7.0 * warm).clamp(0.0, 252.0) as u8;
    let b = (217.0 * lit - 7.0 * warm).clamp(0.0, 252.0) as u8;
    crate::manufacture::scene_palette::rgb(r, g, b)
}

fn scale_ink(c: Color32, f: f32) -> Color32 {
    let f = f.clamp(0.0, 1.0);
    crate::manufacture::scene_palette::tinted(c, |v| (f32::from(v) * f) as u8)
}

/// The drawing's outline: brighter than any strip of the body, so a 0.2 mm cutter is still a
/// readable double line rather than a smear on a dark card.
fn edge_ink() -> Color32 {
    crate::manufacture::scene_palette::SCENE.blueprint_paper
}

/// Where the pieces of the preview land. Kept apart from the painting so a test can measure the
/// bracket gutter against the silhouette instead of reading pixels.
pub(super) struct Preview {
    pub(super) frame: Rect,
    pub(super) axis_x: f32,
    pub(super) tip_y: f32,
    pub(super) scale: f32,
    pub(super) oal_x: f32,
    pub(super) flute_x: f32,
    /// Whether there is room for the brackets and their numbers beside the tool at all.
    pub(super) dimensions: bool,
    pub(super) detail: Option<Rect>,
    pub(super) detail_scale: f32,
    pub(super) detail_span: f64,
}

/// Fit the body between the dimension gutter and the detail box, at one scale for every length.
fn fit_body(frame: Rect, el: &Elevation, detail: Option<Rect>) -> (f32, f32) {
    let pad = 6.0;
    // The gutter takes a quarter of the card, but never more than it can spare: a 28 pt list box
    // handed to the drawing (a test, an odd call) still has to keep the tool inside itself.
    let gutter = (frame.width() * 0.26).clamp(54.0, 96.0).min(frame.width() * 0.42);
    let left = frame.left() + gutter;
    let right = detail.map_or(frame.right() - pad, |d| d.left() - 10.0);
    let right = right.max(left + 8.0).min((frame.right() - 1.0).max(left + 4.0));
    let tall = (frame.height() - 2.0 * pad).max(8.0);
    let widest = (el.max_r() * 2.0).max(1e-4);
    let by_h = f64::from(tall) / el.oal;
    let by_w = f64::from((right - left).max(2.0)) / widest;
    (by_h.min(by_w) as f32, (left + right) * 0.5)
}

pub(super) fn preview_layout(frame: Rect, el: &Elevation) -> Preview {
    let pad = 6.0;
    let size = vec2((frame.width() * 0.33).clamp(84.0, 146.0), (frame.height() * 0.52).clamp(64.0, 148.0));
    let mut detail = (frame.width() >= 190.0 && frame.height() >= 110.0)
        .then(|| Rect::from_min_size(pos2(frame.right() - size.x - pad, frame.bottom() - size.y - pad), size));
    let (mut scale, mut axis_x) = fit_body(frame, el, detail);
    // The cutting end the detail shows: the grind itself with a little of the flute above it, so
    // a point or a hemisphere is the subject of the box rather than a column that runs off its
    // top. A flat or thread-mill cut has no point, so its box opens on the face and the first
    // couple of diameters of flutes.
    let base = if el.tip_h > 1e-9 { el.tip_h * 1.8 } else { el.radius * 4.0 };
    let span = base.max(el.radius * 1.2).max(0.05).min(el.cut_top().max(el.radius).max(1e-6));
    let mut detail_scale = 0.0;
    if let Some(d) = detail {
        // The widest the body gets inside the detail: a Ø0.2 cutter's shank is not in the box,
        // so the box's width belongs to the cutting diameter, not to the tool's largest radius.
        let shown_r = el.radius_at(span.min(el.oal)).unwrap_or(el.radius).max(1e-4);
        let by_h = f64::from((d.height() - 24.0).max(10.0)) / span;
        let by_w = f64::from((d.width() - 12.0).max(10.0)) / (shown_r * 2.0);
        detail_scale = by_h.min(by_w) as f32;
        // No detail box when it would only repeat the card at the size the card already draws:
        // the enlargement earns its space or it is not there.
        if detail_scale <= scale * 2.5 {
            detail = None;
            detail_scale = 0.0;
            (scale, axis_x) = fit_body(frame, el, None);
        }
    }
    // The gutter: the flute line nearest the body, OAL outside it, and a turned number in a column
    // about twelve points wide beside each line — so the two labels cannot collide with each other,
    // with either line, or with the tool. A box too small to hold a drawing and its furniture gets
    // the drawing alone: a dimension line squeezed against its neighbour is worse than none.
    let body_left = axis_x - (el.max_r() as f32) * scale;
    let usable = body_left - frame.left();
    let dimensions = frame.width() >= 150.0 && frame.height() >= 90.0 && usable >= 56.0;
    let gap = if dimensions { 18.0 } else { (usable * 0.5).max(4.0) };
    let flute_x = body_left - gap;
    let oal_x = (flute_x - gap).max(frame.left() + 2.0);
    Preview { frame, axis_x, tip_y: frame.bottom() - pad, scale, oal_x, flute_x, dimensions, detail, detail_scale, detail_span: span }
}

/// Paints one [`Elevation`] into the painter's clip at one scale, and dimensions it.
struct Drawer<'a> {
    out: &'a egui::Painter,
    el: &'a Elevation,
    axis: f32,
    tip_y: f32,
    scale: f32,
    t: &'a solidcraft_theme::Tokens,
    bounds: Rect,
}

impl Drawer<'_> {
    fn y(&self, z: f64) -> f32 {
        self.tip_y - (z as f32) * self.scale
    }

    fn half(&self, z: f64) -> f32 {
        self.el.radius_at(z).unwrap_or(0.0) as f32 * self.scale
    }

    /// How deep the relief of the flutes is painted across the diameter: 0 on a land, 1 at the
    /// bottom of a groove. A round cutter seen from the front carries one groove per flute across
    /// its face — two for the two-flute bits, four for the four-flute — and the grooves wind
    /// gently with height, which is what makes the count readable at a glance. It is a relief
    /// band, the way a catalogue photographs the flutes, not a projection of the helix's exact
    /// pitch: on a Ø0.2 drill the exact helix would be invisible at any card size.
    fn groove(&self, across: f32, z: f64) -> f32 {
        flute_relief(self.el.flutes, self.el.tip_h, self.el.cut_top(), across, z)
    }

    /// The body, tip to `z_top`, as one mesh of vertex-coloured quads: the steel is shaded across
    /// its diameter — never top to bottom — and the flute relief is a soft band, because the colour
    /// is carried by the vertices rather than baked into one flat strip per cell. A parallelogram
    /// per row would band visibly wherever the drawing is enlarged (the detail box runs at up to
    /// ×80), which reads as a striped tube rather than as a ground cutter.
    fn body(&self, z_top: f64) {
        const COLS: usize = 20;
        if !(z_top > 0.0) {
            return;
        }
        let rows = ((z_top * f64::from(self.scale)).ceil() as usize).clamp(6, 520);
        let mut mesh = egui::epaint::Mesh::default();
        mesh.vertices.reserve((rows + 1) * (COLS + 1));
        mesh.indices.reserve(rows * COLS * 6);
        for row in 0..=rows {
            let z = z_top * row as f64 / rows as f64;
            let w = self.half(z);
            let y = self.y(z);
            let cut = z < self.el.cut_top() + 1e-9;
            for col in 0..=COLS {
                let across = -1.0 + 2.0 * col as f32 / COLS as f32;
                let ink = steel_ink(across, if cut { 0.9 } else { 0.0 });
                let shade = 1.0 - 0.5 * self.groove(across, z);
                mesh.vertices.push(egui::epaint::Vertex {
                    pos: pos2(self.axis + across * w, y),
                    uv: egui::epaint::WHITE_UV,
                    color: scale_ink(ink, shade),
                });
            }
        }
        let stride = (COLS + 1) as u32;
        for row in 0..rows as u32 {
            for col in 0..COLS as u32 {
                let a = row * stride + col;
                mesh.indices.extend_from_slice(&[a, a + 1, a + stride, a + 1, a + stride + 1, a + stride]);
            }
        }
        self.out.add(egui::Shape::mesh(mesh));
    }

    /// The silhouette and the tip's own face, drawn on top of the shading: the readable edge the
    /// card is missing today.
    fn outline(&self, z_top: f64) {
        if !(z_top > 0.0) {
            return;
        }
        let rows = ((z_top * f64::from(self.scale)) as usize).clamp(16, 480);
        let mut left = Vec::with_capacity(rows + 1);
        let mut right = Vec::with_capacity(rows + 1);
        for k in 0..=rows {
            let z = z_top * k as f64 / rows as f64;
            let Some(r) = self.el.radius_at(z) else { continue };
            let (y, w) = (self.y(z), r as f32 * self.scale);
            left.push(pos2(self.axis - w, y));
            right.push(pos2(self.axis + w, y));
        }
        if left.len() < 2 {
            return;
        }
        for side in [&left, &right] {
            self.out.add(egui::Shape::line(side.clone(), egui::Stroke::new(1.2, edge_ink())));
        }
        // The grinding at the deepest point: a point, a hemisphere or a face, whichever the shape
        // put there — the bottom of the profile is the truth, the line only states it.
        if let (Some(a), Some(b)) = (left.first(), right.first()) {
            self.out.line_segment([*a, *b], egui::Stroke::new(1.5, edge_ink()));
        }
        // Where the grind ends and the full-diameter flutes begin: the line that makes a 118°
        // point read as a point rather than as a taper.
        if self.el.tip_h > 1e-9 && self.el.tip_h < z_top {
            let y = self.y(self.el.tip_h);
            let w = self.half(self.el.tip_h);
            self.out.line_segment(
                [pos2(self.axis - w, y), pos2(self.axis + w, y)],
                egui::Stroke::new(1.0, crate::manufacture::scene_palette::SCENE.blueprint_line),
            );
        }
        if (z_top - self.el.oal).abs() < 1e-6 {
            if let (Some(a), Some(b)) = (left.last(), right.last()) {
                self.out.line_segment([*a, *b], egui::Stroke::new(1.2, crate::manufacture::scene_palette::SCENE.blueprint_rule));
            }
        } else {
            // The detail cuts the tool off part way up: a broken (dashed) edge says the shank
            // continues, instead of the flat cut a screenshot would otherwise read as a face.
            let (y, w) = (self.y(z_top), self.half(z_top));
            let ink = crate::manufacture::scene_palette::SCENE.blueprint_ink;
            let mut x = self.axis - w;
            while x < self.axis + w - 1.5 {
                let end = (x + 3.0).min(self.axis + w);
                self.out.line_segment([pos2(x, y), pos2(end, y)], egui::Stroke::new(1.0, ink));
                x += 6.0;
            }
        }
    }

    /// One length dimension: a line parallel to the axis, a slash at each end, extension lines that
    /// stop clear of the body, and the number **set along the line** — turned, as a drafter sets a
    /// vertical dimension — in the column left of it. The number is turned because a horizontal
    /// "fl 3.5" beside a 34 pt bracket crossed both the bracket and the OAL line to its left.
    fn dimension(&self, x: f32, z0: f64, z1: f64, label: &str) {
        if !(z1 > z0) {
            return;
        }
        let ink = self.t.text_dim;
        let (y0, y1) = (self.y(z0), self.y(z1));
        // The extension lines measure from the widest the silhouette gets *between* the two ends.
        // From the diameter at one end alone, the flute bracket's top line run straight through the
        // cone that flares out where the grind steps up to the shank.
        let mut widest = 0.0_f32;
        for k in 0..=32 {
            widest = widest.max(self.half(z0 + (z1 - z0) * k as f64 / 32.0));
        }
        let edge = self.axis - widest - 2.0;
        // The line stops short of the number's column, so the two never touch.
        let stop = x - 4.0;
        if stop > edge + 1.0 {
            for y in [y0, y1] {
                self.out.line_segment([pos2(edge, y), pos2(stop, y)], egui::Stroke::new(1.0, ink));
            }
        }
        self.out.line_segment([pos2(x, y0), pos2(x, y1)], egui::Stroke::new(1.0, ink));
        for y in [y0, y1] {
            self.out.line_segment([pos2(x - 3.0, y + 3.0), pos2(x + 3.0, y - 3.0)], egui::Stroke::new(1.0, ink));
        }
        let galley = self.out.layout(label.to_owned(), egui::FontId::proportional(self.t.font_micro), self.t.text, f32::INFINITY);
        // A quarter turn anticlockwise: the digits read bottom to top and take the text's own
        // height across, so the label sits in a column about a dozen points wide beside its line.
        let half = galley.size().x * 0.5;
        let (lo, hi) = (self.bounds.top() + half, self.bounds.bottom() - half);
        let mid0 = (y0 + y1) * 0.5;
        let mid = if lo <= hi { mid0.clamp(lo, hi) } else { self.bounds.center().y };
        let text = egui::epaint::TextShape::new(pos2(x - 10.0, mid), galley, self.t.text)
            .with_angle_and_anchor(-std::f32::consts::FRAC_PI_2, egui::Align2::CENTER_CENTER);
        self.out.add(text);
    }
}
