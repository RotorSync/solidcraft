//! `manufacture` — setup.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// The setup form, in the strings a person typed. Units are on every label, and the numbers the
/// job came back with are written back into it, so the panel always shows what the job actually
/// has — the failure this form exists to fix is a panel of defaults that reach nothing.
///
/// The cutter is a **rack**: one row per ATC pocket, filled from the job's own `tools[]` on every
/// poll. There is deliberately no separate "the tool" here: a job that holds two cutters and a
/// panel that holds one is how a panel edit came to replace a rack with a single tool.
#[derive(Clone)]
pub struct SetupForm {
    /// Every pocket the job holds, in the order the job lists them.
    pub tools: Vec<ToolRow>,
    /// `[x, y, z]` mm; blank entries mean "derive from the part and the margin".
    pub stock: [String; 3],
    /// Where the part sits in the stock, mm; `[0, 0, 0]` is centred on the stock's floor, and the
    /// panel says so rather than leaving the reader to guess.
    pub offset: [String; 3],
    /// Where the part is aligned in the blank: `centre` or `front_left`, as the job states it. The
    /// picker writes this, and the engine derives `part_offset` from it and `margin` — the offset
    /// triple beside it stays as the advanced field for a placement no alignment can express.
    pub align: String,
    /// Where the blank sits on the machine's bed, `[x, y]` mm from the plate's front-left corner.
    /// Empty is the plate's centre — the placement a job that never names one gets — and the note
    /// under the field says what the numbers are measured from.
    pub blank: [String; 2],
    pub safe_z: String,
    pub retract_z: String,
    pub margin: String,
    pub allowance: String,
    /// The blank's **material** — what the cut is priced for, not a caption. Empty is "the engine's
    /// own default" (`aluminum_6061`), which is the job every flow before this control created; the
    /// values offered are the tool library's own `materials`, never a copy of them (see
    /// [`material_picker`]).
    pub material: String,
}

impl Default for SetupForm {
    fn default() -> Self {
        // A fresh job is one 3.175 mm flat end mill, the engine's own default: the row is that
        // cutter written out, so an operator who changes nothing gets the job they always got.
        SetupForm {
            tools: vec![ToolRow {
                mounted_slot: None,
                slot: "1".to_string(),
                name: String::new(),
                kind: "flat".to_string(),
                diameter: "3.175".to_string(),
                shank: "3.175".to_string(),
                flutes: "1".to_string(),
                rpm: "12000".to_string(),
                feed: "800".to_string(),
                plunge: "200".to_string(),
                stepdown: "1".to_string(),
                stepover: "2".to_string(),
                library: String::new(),
                material: String::new(),
                hand_loaded: false,
                edited: false,
            }],
            stock: Default::default(),
            offset: ["0".to_string(), "0".to_string(), "0".to_string()],
            // A fresh job is corner-placed at the operator's own margin (approved 2026-11-24): the
            // blank is fitted to the part, so centring it would put equal air on all four sides and
            // nothing where the clamps go. The picker still says `Centred` for a job that wants it.
            align: "front_left".to_string(),
            // Empty is the plate's centre: a fresh job is a blank clamped where every job before a
            // placement put it, and the job's own numbers fill these in after the first poll.
            blank: Default::default(),
            safe_z: "5".to_string(),
            retract_z: "10".to_string(),
            margin: String::new(),
            allowance: String::new(),
            material: String::new(),
        }
    }
}

/// The numbers the next operation gets. Blank is "the job's", which is what an operation that
/// sets nothing has always run at.
#[derive(Clone, Default)]
pub struct OpForm {
    pub feed: String,
    pub plunge: String,
    pub rpm: String,
    pub stepdown: String,
    pub stepover: String,
    pub stock_to_leave: String,
}

/// The coolant settings the panel offers, in the order it lists them: the word the engine stores
/// and the label the operator reads. `off` first, because it is the default and the one that
/// writes no code.
pub(super) const COOLANTS: [(&str, &str); 5] = [
    ("off", "ui.manufacture_coolant_off"),
    ("air", "ui.manufacture_coolant_air"),
    ("vacuum", "ui.manufacture_coolant_vacuum"),
    ("auto_vacuum", "ui.manufacture_coolant_auto_vacuum"),
    ("external", "ui.manufacture_coolant_external"),
];

/// What a fresh operation starts on for this blank's material: `air` for aluminium and plastics,
/// which is the material choice the machine's own profiles pair with an air blast, and `off` for
/// everything else.
///
/// This is a **form default, not a post rule**: it lights a chip the operator can see and change,
/// and what is added is the chip that was lit. The engine and the post still default to `off`, so
/// a job written before this choice existed, or planned by an agent, posts exactly what it did.
pub(super) fn coolant_default(material: &str) -> &'static str {
    let m = material.trim().to_ascii_lowercase();
    let aluminium = m.contains("alumin");
    // The stock names the library and the planner use, plus the shop words an operator types.
    let plastic =
        ["plastic", "pvc", "cpvc", "abs", "acrylic", "delrin", "pom", "petg", "hdpe", "polycarbonate", "poly"].iter().any(|word| m.contains(word));
    if aluminium || plastic { "air" } else { "off" }
}

/// One row of coolant chips: the five settings, the current one lit. Returns the word clicked,
/// or `None` when the operator left the selection alone.
pub(super) fn coolant_chips(ui: &mut egui::Ui, current: &str, handle: &str) -> Option<&'static str> {
    let t = solidcraft_theme::Tokens::get();
    let mut clicked = None;
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_coolant")).size(t.font_small).color(t.text_dim));
        for (word, key) in COOLANTS {
            let chip = crate::ui_kit::choice_chip(ui, &format!("{handle}:{word}"), &solidcraft_ui_text::tr(key), current == word);
            crate::scenario::publish_handle(&format!("{handle}:{word}"), chip.rect.center());
            if chip.clicked() && current != word {
                clicked = Some(word);
            }
        }
    });
    clicked
}

impl SetupForm {
    /// The form as the job says it is: every number the job reports, written back, so a re-render
    /// (or a reopened design) shows the setup that is in the file rather than stale typing.
    ///
    /// The rack is read from `tools[]` — the job's own list — and never from the single-cutter
    /// `tool` field, which is only that list's first entry. A job planned elsewhere (a command, an
    /// opened design) shows up here as the pockets it really holds.
    pub(super) fn of(job: &Value) -> SetupForm {
        let num = |v: &Value| v.as_f64().map(|n| format!("{}", trim(n))).unwrap_or_default();
        let tools: Vec<Value> = match job["tools"].as_array().filter(|t| !t.is_empty()) {
            Some(list) => list.clone(),
            None => vec![job["tool"].clone()],
        };
        let mut form = SetupForm { tools: tools.iter().map(ToolRow::of).collect(), ..SetupForm::default() };
        for i in 0..3 {
            form.stock[i] = num(&job["stock"]["size"][i]);
            form.offset[i] = num(&job["stock"]["part_offset"][i]);
        }
        for i in 0..2 {
            form.blank[i] = num(&job["stock"]["blank_xy"][i]);
        }
        form.safe_z = num(&job["clearance"]["safe_z"]);
        form.retract_z = num(&job["clearance"]["retract_z"]);
        // The placement's two words: the alignment the offset was derived from (empty for a job
        // that never named one) and the margin it was derived at.
        form.align = job["stock"]["align"].as_str().unwrap_or_default().to_string();
        if let Some(m) = job["stock"]["margin"].as_f64() {
            form.margin = format!("{}", trim(m));
        }
        // The blank's material, as the job states it: the panel shows what the cut was priced for
        // rather than the word it would have picked by default.
        form.material = job["material"].as_str().unwrap_or_default().to_string();
        form
    }

    /// Take a job reply as the form's own numbers, **field by field**.
    ///
    /// This is the fix for the panel's second defect: `adopt_job` runs on every reply that carries
    /// a job, and it used to refill the whole form from it. The comment claimed the form "is filled
    /// once per job, so typing in it is never overwritten" — but pressing **Corner** sends
    /// `cam.job.origin`, the reply carries the job, and the blank size the operator had just typed
    /// went back to the job's. `cam.job.origin` does not change the blank at all, which is exactly
    /// why the discard was so surprising: nothing the operator asked for had moved.
    ///
    /// The rule, per field: **a job value that did not move keeps the operator's text; a job value
    /// that moved is the engine's to state.** The second half is the case the unconditional refill
    /// was written for — a library preset resolving a diameter, a `cam.job.set` that rounded a
    /// stock to what the machine can take — and it is why the form cannot simply stop following the
    /// job. The rack follows the same rule a row at a time, matched by pocket: a reply that did not
    /// touch T2 leaves T2's half-typed numbers in the form.
    pub(super) fn adopt(&mut self, job: &Value, before: Option<&Value>) {
        let fresh = SetupForm::of(job);
        // One number of a job, by the path the view states it at, as JSON: comparing the reply's
        // own values is what makes "did this field move" a question about the job and not about
        // the text that happens to be in the form.
        let at = |j: Option<&Value>, group: &str, field: &str, i: usize| -> Value {
            j.and_then(|j| j.get(group)).and_then(|g| g.get(field)).and_then(|a| a.get(i)).cloned().unwrap_or(Value::Null)
        };
        let keep = |mine: &mut String, group: &str, field: &str, i: usize, fresh_text: &str| {
            if at(Some(job), group, field, i) != at(before, group, field, i) {
                *mine = fresh_text.to_string();
            }
        };
        for i in 0..3 {
            keep(&mut self.stock[i], "stock", "size", i, &fresh.stock[i]);
            keep(&mut self.offset[i], "stock", "part_offset", i, &fresh.offset[i]);
        }
        for i in 0..2 {
            keep(&mut self.blank[i], "stock", "blank_xy", i, &fresh.blank[i]);
        }
        keep(&mut self.safe_z, "clearance", "safe_z", 0, &fresh.safe_z);
        keep(&mut self.retract_z, "clearance", "retract_z", 0, &fresh.retract_z);
        // The placement's own two words, on the same rule: a reply that moved the alignment or the
        // margin is the engine's to state (it is what re-derived the offset), and one that did not
        // leaves what the operator has in the form.
        let spelled = |j: Option<&Value>, field: &str| j.and_then(|j| j.get("stock")).and_then(|s| s.get(field)).cloned().unwrap_or(Value::Null);
        if spelled(Some(job), "align") != spelled(before, "align") {
            self.align = fresh.align.clone();
        }
        if spelled(Some(job), "margin") != spelled(before, "margin") {
            self.margin = fresh.margin.clone();
        }
        // The blank's material, by the same rule as the numbers above: a reply whose material moved
        // is the engine's to state (`cam.job.set {material}` re-derives the rack and re-plans every
        // operation), and one that did not keeps the word the operator picked in the combo.
        let spoken = |j: Option<&Value>| j.and_then(|j| j.get("material")).cloned().unwrap_or(Value::Null);
        if spoken(Some(job)) != spoken(before) {
            self.material = fresh.material.clone();
        }
        // The rack, a pocket at a time. A row the reply did not change is the row that was in the
        // form — including the text the operator is half-way through typing into it.
        let old_tools: Vec<Value> = before.and_then(|b| b["tools"].as_array().cloned()).unwrap_or_default();
        let new_tools: Vec<Value> = job["tools"].as_array().cloned().unwrap_or_default();
        let mut rows = Vec::with_capacity(fresh.tools.len());
        for row in fresh.tools {
            let kept = row.number().and_then(|slot| {
                let pick = |list: &[Value]| list.iter().find(|t| t["slot"].as_i64() == Some(slot)).cloned();
                match (pick(&old_tools), pick(&new_tools)) {
                    // The job's pocket is the pocket it was: the form's own row survives, `edited`
                    // flag and all, so a number typed into it is still the operator's to commit.
                    (Some(old), Some(new)) if old == new => self.tools.iter().find(|r| r.number() == Some(slot)).cloned(),
                    _ => None,
                }
            });
            rows.push(kept.unwrap_or(row));
        }
        self.tools = rows;
    }
}

/// The library, as the rack's picker and the Machine & Tooling page show it: the families the
/// catalogue has, the materials a tool can be published for, and every tool with the geometry the
/// page draws.
#[derive(Default)]
pub struct Library {
    pub families: Vec<String>,
    /// The family whose tools are listed.
    pub family: String,
    pub materials: Vec<String>,
    pub tools: Vec<LibraryTool>,
    /// The notes the engine attached to individual rows, by row id: legal numbers that read like a
    /// typo (a head several times its shaft). Empty for a library with nothing to say.
    pub advisories: std::collections::HashMap<String, Vec<String>>,
    /// Counts up with each library read, so a page that caches a filtered view of the rows can
    /// tell one read from the next — an added tool has the same `tools.len()` as a retired one.
    pub generation: u64,
    /// The rows the picker lists for [`family`](Self::family), each with the line it prints.
    ///
    /// Built when the family changes and never otherwise (#t_47b067ab): the popup is drawn on
    /// every frame it is open, and formatting a label per tool per frame was 126 `format!` calls
    /// for a list of which the window shows a dozen.
    listed: Vec<ListedTool>,
    /// The family `listed` was built for. `None` until the first build, so a library built for the
    /// empty family — every tool — is still built once: an empty string is a family too.
    listed_of: Option<String>,
    /// How many times `listed` was built. A frame of an open picker must not add to it, which is
    /// what the regression test watches.
    pub builds: u32,
}

/// One row of the picker: the tool, by its place in [`Library::tools`], and the line it prints.
pub struct ListedTool {
    /// The index into [`Library::tools`] this row shows.
    pub tool: usize,
    /// What the row says: the tool's name, its diameter and the kind it cuts with.
    pub label: String,
}

impl Library {
    /// Build the rows of the family on show, when the family has changed since they were built.
    ///
    /// Every tool of the pack is listed under the empty family except the ones no milling job can
    /// cut with (the two lasers, which have no diameter at all).
    pub fn listed(&mut self) -> &[ListedTool] {
        if self.listed_of.as_deref() != Some(self.family.as_str()) {
            self.listed.clear();
            for (tool, t) in self.tools.iter().enumerate() {
                if !self.family.is_empty() && t.family != self.family {
                    continue;
                }
                if t.diameter <= 0.0 || t.kind == "laser" {
                    continue;
                }
                self.listed.push(ListedTool { tool, label: format!("{} · Ø{:.2} {}", t.name, t.diameter, t.kind) });
            }
            self.listed_of = Some(self.family.clone());
            self.builds += 1;
        }
        &self.listed
    }

    /// The rows [`listed`](Self::listed) built, for the frame that draws them.
    pub fn rows(&self) -> &[ListedTool] {
        &self.listed
    }

    /// The tool row `i` of [`listed`](Self::listed) draws.
    pub fn tool_of(&self, i: usize) -> Option<&LibraryTool> {
        self.listed.get(i).map(|row| &self.tools[row.tool])
    }

    /// The presets the material chips offer: the picked tool's own when it is listed, and the
    /// library's whole set otherwise (a tool from another family still has numbers to offer).
    pub fn materials_for(&self, id: &str) -> Vec<String> {
        match self.listed.iter().map(|row| &self.tools[row.tool]).find(|t| t.id == id) {
            Some(tool) if !tool.materials.is_empty() => tool.materials.clone(),
            _ => self.materials.clone(),
        }
    }
}

/// One tool of the library, with everything the picker, the row and the detail panel need: its
/// geometry, the kind it cuts with, its own material presets, and where its maker's page is.
///
/// The numbers are the catalogue's own, copied out of `tool.library`'s reply — the same ones the
/// job copies when it is created, so a drawing made from these is a drawing of the tool the
/// machine will swing.
#[derive(Clone, Default)]
pub struct LibraryTool {
    pub id: String,
    pub name: String,
    pub family: String,
    pub kind: String,
    pub diameter: f64,
    pub shank: f64,
    pub flutes: u64,
    /// Cutting length, mm.
    pub flute_length: Option<f64>,
    /// Overall length, tip to the end of the shank, mm.
    pub overall_length: Option<f64>,
    pub shoulder_length: Option<f64>,
    pub corner_radius: Option<f64>,
    /// Full included tip angle, degrees.
    pub tip_angle: Option<f64>,
    /// The flat at a V-bit's point, mm.
    pub tip_diameter: Option<f64>,
    pub thread_pitch: Option<String>,
    pub product_link: Option<String>,
    pub manufacturer: Option<String>,
    pub part_number: Option<String>,
    pub collet: Option<u64>,
    /// The library's family label — not an ATC slot.
    pub library_number: Option<i64>,
    /// One entry per material: the material, and its rpm, feed and plunge where the tool
    /// publishes them.
    pub presets: Vec<(String, Option<f64>, Option<f64>, Option<f64>)>,
    /// The materials this tool is published for: what the material chips offer once it is picked.
    pub materials: Vec<String>,
}

/// Read the tool library once: its families, the materials a tool can be published for, and every
/// tool it knows.
///
/// `tool.library` is committed data, so this is not polled — it is read once, on a worker, on the
/// frame the Manufacture workspace first draws
/// ([`library_tick`](super::library_load::library_tick)), and a family click only filters what is
/// already here. A scratch session is all it needs: the reply is about the build, not about the
/// design.
pub(super) fn library_of(session: &mut solidcraft_engine::Session) -> Option<Library> {
    let reply = session.execute("tool.library", &json!({ "limit": 200 })).ok()?;
    Some(Library::of(&reply))
}

impl Library {
    /// The reply to `tool.library` as the picker holds it.
    pub(super) fn of(reply: &Value) -> Library {
        // One counter for the process: a page that cached a filtered view of the rows can tell
        // this read from the last one even when the row count happens to match.
        static GENERATION: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let generation = GENERATION.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
        let families =
            reply["families"].as_array().map(|f| f.iter().filter_map(|f| f["name"].as_str().map(str::to_string)).collect()).unwrap_or_default();
        let materials = reply["materials"].as_array().map(|m| m.iter().filter_map(|m| m.as_str().map(str::to_string)).collect()).unwrap_or_default();
        let tools = reply["tools"]
            .as_array()
            .map(|list| {
                list.iter()
                    .map(|t| {
                        let num = |key: &str| t.get(key).and_then(Value::as_f64);
                        let text = |key: &str| t.get(key).and_then(Value::as_str).map(str::to_string);
                        LibraryTool {
                            id: text("id").unwrap_or_default(),
                            name: text("name").unwrap_or_default(),
                            family: text("family").unwrap_or_default(),
                            kind: text("kind").unwrap_or_default(),
                            diameter: num("diameter").unwrap_or(0.0),
                            shank: num("shaft").unwrap_or(0.0),
                            flutes: t.get("flutes").and_then(Value::as_u64).unwrap_or(0),
                            flute_length: num("flute_length"),
                            overall_length: num("overall_length"),
                            shoulder_length: num("shoulder_length"),
                            corner_radius: num("corner_radius"),
                            tip_angle: num("tip_angle"),
                            tip_diameter: num("tip_diameter"),
                            thread_pitch: text("thread_pitch"),
                            product_link: text("product_link"),
                            manufacturer: text("manufacturer"),
                            part_number: text("part_number"),
                            collet: t.get("collet").and_then(Value::as_u64),
                            library_number: t.get("library_number").and_then(Value::as_i64),
                            presets: t["presets"]
                                .as_array()
                                .map(|p| {
                                    p.iter()
                                        .map(|p| {
                                            (
                                                p["material"].as_str().unwrap_or_default().to_string(),
                                                p["rpm"].as_f64(),
                                                p["feed"].as_f64(),
                                                p["plunge"].as_f64(),
                                            )
                                        })
                                        .collect()
                                })
                                .unwrap_or_default(),
                            materials: t["presets"]
                                .as_array()
                                .map(|p| p.iter().filter_map(|p| p["material"].as_str().map(str::to_string)).collect())
                                .unwrap_or_default(),
                        }
                    })
                    .collect::<Vec<LibraryTool>>()
            })
            .unwrap_or_default();
        // The engine's per-row notes: legal numbers that read like a typo. Keyed by row id, which
        // is the page's own identity for the tool, so the detail card can say them without
        // recomputing a ratio the engine already judged.
        let advisories = reply["advisories"]
            .as_array()
            .map(|list| {
                list.iter()
                    .filter_map(|n| {
                        let id = n["id"].as_str()?.to_string();
                        let notes: Vec<String> = n["advisories"]
                            .as_array()
                            .map(|a| a.iter().filter_map(Value::as_str).map(str::to_string).collect())
                            .unwrap_or_default();
                        (!notes.is_empty()).then_some((id, notes))
                    })
                    .collect()
            })
            .unwrap_or_default();
        Library { families, family: String::new(), materials, tools, advisories, generation, ..Default::default() }
    }
}

/// A number as the form writes it: no trailing zeros, so `3.175` stays `3.175` and `1` stays `1`.
pub(super) fn trim(v: f64) -> String {
    // Precision by magnitude, then trailing zeros away: a preset's 500.0011 mm/min is 500 on a
    // 26 px field, and a 3.175 mm cutter is not 3.18. Four decimals of float noise in a six
    // character cell shows as a number that looks truncated and reads as a different speed.
    let places = if v.abs() >= 100.0 {
        2
    } else if v.abs() >= 1.0 {
        3
    } else {
        4
    };
    let mut s = format!("{v:.places$}");
    while s.contains('.') && s.ends_with('0') {
        s.pop();
    }
    if s.ends_with('.') {
        s.pop();
    }
    s
}

/// The setup selector: which setup the page is showing, and — on a two-sided job — the switch
/// between them.
///
/// The letter is the one the programs' headers and the setup sheet print, so the page and the file
/// on the card can be matched by eye. A one-sided job says so instead of offering a `B` that would
/// do nothing: a dead selector is worse than a sentence.
pub(super) fn setup_selector(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    let count = state.setup_count();
    heading(ui, "ui.manufacture_setup_group");
    if count <= 1 {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_setup_one")).size(t.font_small).color(t.text_dim));
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_setup_one_hint")).size(t.font_small).color(t.text_dim));
        return;
    }
    ui.horizontal_wrapped(|ui| {
        for index in 0..count.min(2) {
            let index = u8::try_from(index).unwrap_or(0);
            let on = state.setup == index;
            let label = if index == 0 { "ui.manufacture_setup_a" } else { "ui.manufacture_setup_b" };
            let tab = crate::ui_kit::choice_chip(ui, label, &solidcraft_ui_text::tr(label), on);
            crate::scenario::publish_handle(&format!("manufacture:setup:{}", setup_letter(index)), tab.rect.center());
            if tab.clicked() && !on {
                // A proposal belongs to the setup it was made for: switching pages drops it rather
                // than offering side A's rows under side B's heading.
                actions.push(Action::Setup(index));
            }
        }
    });
    if let Some(job) = state.job.as_ref() {
        let flip = job["setups"][usize::from(state.setup)]["flip"].as_bool().unwrap_or(false);
        let words = if flip { "ui.manufacture_setup_b" } else { "ui.manufacture_setup_a" };
        detail(ui, "ui.manufacture_setup_current", solidcraft_ui_text::tr(words));
    }
}

/// The letter a setup is named by, in the programs' headers and on the sheet.
pub(super) fn setup_letter(index: u8) -> char {
    char::from(b'a' + index.min(25))
}

/// One row of the flip card: the label, and the value wrapped under it.
///
/// [`detail`] draws both on one line, which is right for a number and wrong for a flip: the turn,
/// the transform and the pins are sentences, and a sentence on one line is cut off at the panel's
/// edge — the operator reads half an instruction and does it.
fn flip_row(ui: &mut egui::Ui, key: &str, value: &str) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    ui.add(egui::Label::new(egui::RichText::new(value).size(t.font_small)).wrap());
}

/// The flip setup B is: the turn, the axis, the corner the blank lands at, the plate-hole pair
/// holding it — and, when no pair can hold this blank, the flip engine's own refusal as a row.
///
/// Everything here is the engine's: `cam.flip.plan` chose the axis and the pair, or refused every
/// one of them in its own words. The panel does not work any of it out, and it does not hide the
/// refusal behind a disabled button — the operator reads why the flip cannot be pinned, and what
/// is done instead (clamps and a hand re-zero).
pub(super) fn flip_card(state: &State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    let Some(job) = state.job.as_ref() else { return };
    let Some(side) = job["setups"].as_array().and_then(|s| s.get(usize::from(state.setup))) else {
        return;
    };
    let flip = state.flip.as_ref();
    let flipped = side["flip"].as_bool().unwrap_or(false);
    if !flipped {
        return;
    }
    ui.add_space(t.space_8);
    heading(ui, "ui.manufacture_flip_group");
    // The turn, in the engine's own words: the same sentence the sheet's side-B page opens with.
    let turn = flip.and_then(|f| f["setups"][1]["instructions"][0].as_str()).or_else(|| side["instructions"][0].as_str()).unwrap_or_default();
    if !turn.is_empty() {
        flip_row(ui, "ui.manufacture_flip_turn", turn);
    }
    // The axis and the transform: where the line is, and which way the turn goes round it.
    if let Some(tr) = flip.and_then(|f| f["setups"][1]["transform"].as_object().cloned()) {
        let from = tr.get("axis_from").and_then(|v| v.as_array()).cloned().unwrap_or_default();
        let to = tr.get("axis_to").and_then(|v| v.as_array()).cloned().unwrap_or_default();
        let angle = tr.get("angle_deg").and_then(Value::as_f64).unwrap_or(0.0);
        let kind = tr.get("kind").and_then(Value::as_str).unwrap_or_default();
        let at = |v: &Vec<Value>| {
            format!("({:.1}, {:.1})", v.first().and_then(Value::as_f64).unwrap_or(0.0), v.get(1).and_then(Value::as_f64).unwrap_or(0.0))
        };
        // A clamp flip's axis is the blank's own mid-line: two points a millimetre either side of
        // its centre. Printed as two points it reads as a 2 mm turn in mid-air, so it is named as
        // what it is — the line the blank is turned about, through its centre, along its own edge.
        if kind == "rotation" {
            let mid = if from.len() >= 2 {
                format!(
                    "({:.1}, {:.1})",
                    (from[0].as_f64().unwrap_or(0.0) + to.first().and_then(Value::as_f64).unwrap_or(0.0)) / 2.0,
                    (from[1].as_f64().unwrap_or(0.0) + to.get(1).and_then(Value::as_f64).unwrap_or(0.0)) / 2.0
                )
            } else {
                at(&from)
            };
            let along = if angle.abs() < 45.0 { "X" } else { "Y" };
            flip_row(ui, "ui.manufacture_flip_axis", &format!("the blank's own mid-line through {mid} mm on the plate, along {along}"));
        } else {
            flip_row(ui, "ui.manufacture_flip_axis", &format!("{} → {} mm on the plate, {:+.1}°", at(&from), at(&to), angle));
        }
        // What the transform *is* and what it does to Z, in the flip engine's own words: a
        // reflection about the line through the two pins, or a rotation about the blank's own
        // mid-line when it is held by clamps and re-zeroed by hand.
        let z = tr.get("z").and_then(Value::as_str).unwrap_or_default();
        if !kind.is_empty() || !z.is_empty() {
            flip_row(ui, "ui.manufacture_flip_transform", &format!("{kind} · {z}"));
        }
    }
    // The corner the blank lands at, and the one the program's X0 Y0 is touched off: on the clamp
    // route they are the same point, and on a pinned flip the corner a person can see is the one
    // that has to be checked.
    if let Some(cs) = side["corners"].as_array() {
        if let Some(bl) = cs.first().and_then(|c| c.as_array()) {
            let at = format!(
                "({:.2}, {:.2}) mm on the plate",
                bl.first().and_then(Value::as_f64).unwrap_or(0.0),
                bl.get(1).and_then(Value::as_f64).unwrap_or(0.0)
            );
            detail(ui, "ui.manufacture_flip_corner", &at);
        }
    }
    // The plate-hole pair, with where each pin falls in the blank's own frame: that is the
    // registration hole side A drills, and the number an operator checks with a rule.
    let pins: Vec<String> = side["pins"].as_array().map(|p| p.iter().filter_map(|p| p.as_str().map(str::to_string)).collect()).unwrap_or_default();
    if pins.is_empty() {
        flip_row(ui, "ui.manufacture_flip_pins", solidcraft_ui_text::tr("ui.manufacture_flip_unpinned"));
    } else {
        let where_ = flip
            .and_then(|f| f["setups"][1]["pins"].as_array())
            .map(|ps| {
                ps.iter()
                    .map(|p| {
                        let id = p["id"].as_str().unwrap_or_default();
                        let at = p["at"].as_array().cloned().unwrap_or_default();
                        let inb = p["in_blank"].as_array().cloned().unwrap_or_default();
                        format!(
                            "`{id}` at ({:.1}, {:.1}) on the plate, ({:.1}, {:.1}) in the blank",
                            at.first().and_then(Value::as_f64).unwrap_or(0.0),
                            at.get(1).and_then(Value::as_f64).unwrap_or(0.0),
                            inb.first().and_then(Value::as_f64).unwrap_or(0.0),
                            inb.get(1).and_then(Value::as_f64).unwrap_or(0.0)
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(" and ")
            })
            .unwrap_or_else(|| pins.iter().map(|p| format!("`{p}`")).collect::<Vec<_>>().join(" and "));
        flip_row(ui, "ui.manufacture_flip_pins", &where_);
    }
    // **What the plate could hold, when this job's setup B holds nothing.** A blank on clamps names
    // no pins, and that is a different statement from "the plate cannot pin it": the flip engine's
    // sweep may have found a pair that would. The operator is the one who decides to re-place the
    // blank, so the page says the pair and where the corner would land rather than hiding it.
    if pins.is_empty()
        && let Some(pair) = flip.and_then(|f| f["pairs"].as_array().and_then(|ps| ps.iter().find(|p| p["accepted"] == true)))
    {
        let ids = pair["pins"].as_array().map(|p| p.iter().filter_map(Value::as_str).collect::<Vec<_>>().join(" and ")).unwrap_or_default();
        let centre = pair["blank_xy"].as_array().cloned().unwrap_or_default();
        flip_row(
            ui,
            "ui.manufacture_flip_can_pin",
            &format!(
                "`{ids}`, with the blank's centre at ({:.1}, {:.1}) mm from the plate's front-left corner — place it there in setup A and this flip registers on the pins instead",
                centre.first().and_then(Value::as_f64).unwrap_or(0.0),
                centre.get(1).and_then(Value::as_f64).unwrap_or(0.0)
            ),
        );
    }
    // **The refusal, as a row.** When no pair of the plate's holes can hold this blank, the flip
    // engine has already said so, with the numbers: that sentence is the page's, not a dead
    // button's. A refusal at the plate and a problem in the setup are two different sentences and
    // both are printed.
    if flip.and_then(|f| f["pairs_accepted"].as_u64()) == Some(0) {
        let why = flip.and_then(|f| f["advice"].get(0).and_then(Value::as_str).or_else(|| f["refusals"].get(0).and_then(|r| r["why"].as_str())));
        if let Some(why) = why {
            ui.add(
                egui::Label::new(
                    egui::RichText::new(format!("{} {why}", solidcraft_ui_text::tr("ui.manufacture_flip_no_pair"))).size(t.font_small).color(t.warning),
                )
                .wrap(),
            );
        }
    }
    if let Some(why) = &state.flip_error {
        ui.add(
            egui::Label::new(
                egui::RichText::new(format!("{} {why}", solidcraft_ui_text::tr("ui.manufacture_flip_no_pair"))).size(t.font_small).color(t.warning),
            )
            .wrap(),
        );
    }
    for problem in side["problems"].as_array().into_iter().flatten().filter_map(|p| p.as_str()) {
        ui.add(egui::Label::new(egui::RichText::new(problem).size(t.font_small).color(t.warning)).wrap());
    }
    for warning in side["warnings"].as_array().into_iter().flatten().filter_map(|p| p.as_str()) {
        ui.add(egui::Label::new(egui::RichText::new(warning).size(t.font_small).color(t.warning)).wrap());
    }
    // The one step nothing in this software does, named as a step and as the operator's.
    ui.add_space(t.space_4);
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_flip_manual")).size(t.font_small).strong().color(t.warning));
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_flip_manual_text")).size(t.font_small).color(t.text_dim)).wrap());
}

/// What the Setup page's "Job from" row says, and whether it is a warning.
///
/// The row used to print the **live design selection**, so a finished job with nothing picked
/// read as a failure ("Nothing selected: pick a face or a body, then come back"), and a job
/// built from a blank was told to pick a face it never had. It now reads the binding the job
/// itself carries:
///
/// * a job with no body binding was built from a blank, and says so without a warning — there is
///   no reference face in that case and nothing to go and pick;
/// * a job bound to a body names that body and its face, which is what the job actually machines;
/// * a job whose binding is gone — no job at all while the design still carries the setup, or a
///   body with its face cleared — keeps a warning, names what is missing and where to fix it.
#[derive(Clone, Debug)]
pub(super) struct JobFrom {
    /// The sentence under the "Job from" heading.
    pub text: String,
    /// Whether the sentence is a problem. A blank-derived job is never one.
    pub warn: bool,
}

/// The one place the "Job from" row's words are decided, so a test can read them without a
/// window and the panel cannot grow a second version of the same sentence.
pub(super) fn job_from(job: Option<&Value>, job_error: Option<&str>, selection_note: &str) -> JobFrom {
    if let Some(job) = job {
        let body = job.get("body").and_then(Value::as_str).unwrap_or_default().trim();
        if body.is_empty() {
            return JobFrom { text: solidcraft_ui_text::tr("ui.manufacture_job_from_blank").to_string(), warn: false };
        }
        return match job.get("face").and_then(Value::as_u64) {
            Some(face) => {
                JobFrom { text: solidcraft_ui_text::format("ui.manufacture_job_from_face", &[("body", body), ("face", &face.to_string())]), warn: false }
            }
            // The body is still named but the face it was built on is not: that is a job which
            // really does need the binding, and the fix is the operator's to make in the design.
            None => JobFrom { text: solidcraft_ui_text::tr("ui.manufacture_job_face_missing").to_string(), warn: true },
        };
    }
    if let Some(why) = job_error.filter(|e| !e.is_empty()) {
        // The engine prefixes a refusal with the command it came from; the row already says the
        // command and the job, so the prefix is noise in a one-line explanation.
        let why = why.strip_prefix("invalid parameters for `cam.job`: ").unwrap_or(why);
        return JobFrom { text: solidcraft_ui_text::format("ui.manufacture_job_unrestorable", &[("reason", why)]), warn: true };
    }
    // No job yet: the selection really is the only thing that decides the next one, so the row
    // says what would be used without calling it a problem.
    JobFrom { text: selection_note.to_string(), warn: false }
}

/// The job as the engine described it, or why there is none yet: the rack, the blank, the
/// clearance, and the button that prints the operator's page.
pub(super) fn setup(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>, panel: Rect) {
    let t = solidcraft_theme::Tokens::get();
    let job = state.job.clone();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_setup_face")).strong());
    let from = job_from(job.as_ref(), state.job_error.as_deref(), &state.selection_note);
    let colour = if from.warn { t.warning } else { t.text_dim };
    ui.label(egui::RichText::new(from.text).size(t.font_small).color(colour));
    ui.add_space(t.space_8);

    // **What this part needs that the rack cannot give it**, measured before the first operation
    // exists. It sits above the setup form on purpose: a part the rack cannot cut is a purchase or
    // a drawing change, and neither is decided after planning.
    super::machinability::block(state, ui, false);

    // **Which setup this page is.** Above the rack and the blank, because it decides what the rest
    // of the page means: side B's blank sits elsewhere, is turned over, and its program is a second
    // file. On a two-sided job its flip — the axis, the corner, the pins, or the engine's refusal
    // to pin it at all — is the next thing on the page.
    setup_selector(state, ui, actions);
    flip_card(state, ui);

    ui.add_space(t.space_8);
    rack(state, ui, actions, panel);

    ui.add_space(t.space_8);
    heading(ui, "ui.manufacture_stock_group");
    // **The blank's material sits with the blank.** It is the one choice in this group rather than
    // a number, and it is the input the engine re-derives a rack row's feed and plunge from and
    // re-plans every operation for — so it belongs here, above the numbers it moves. It commits
    // `cam.job.set {material}` on pick, exactly like them.
    let material_pick = material_picker(state, ui);
    // **A number of the job is committed where it is typed.** These fields are the job's own: the
    // blank, the part's place in it, where it is clamped, the two clearance heights. Until this
    // card they only reached the engine through `Create job`, which plans a *new* job and drops
    // every toolpath — so correcting a blank size cost the program. Each field now posts
    // `cam.job.set` on Enter (or on leaving it for the next thing), which edits the job in place;
    // the margin and the allowance stay with Create, because they are how a blank the operator has
    // not stated is derived rather than numbers the job holds.
    let mut job_params = serde_json::Map::new();
    // A material picked this frame is the job's to set, and the form already shows it: the reply
    // that comes back adopts the engine's own word for it (a refused one keeps the box as it was).
    if let Some(material) = material_pick {
        job_params.insert("material".to_string(), json!(material));
    }
    if triple(ui, "ui.manufacture_stock_size", &mut state.setup_form.stock, "auto").is_some()
        && let Some(size) = typed3(&state.setup_form.stock, None)
        && (0..3).any(|i| moved(job.as_ref(), "stock", "size", i, size[i]))
    {
        job_params.insert("stock".to_string(), json!(size));
    }
    // **Where the part is aligned**, as a choice instead of three numbers whose zero is "centred".
    // The offset below is derived from this and the margin, by the engine's one derivation
    // function; the triple stays as the advanced field for a placement no alignment describes.
    let mut picked = None;
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_align")).size(t.font_small).color(t.text_dim));
        for (word, key) in [("centre", "ui.manufacture_align_centre"), ("front_left", "ui.manufacture_align_front_left")] {
            let on = state.setup_form.align.trim().eq_ignore_ascii_case(word);
            let chip = crate::ui_kit::choice_chip(ui, &format!("ui.manufacture_align:{word}"), &solidcraft_ui_text::tr(key), on);
            crate::scenario::publish_handle(&format!("ui.manufacture_align:{word}"), chip.rect.center());
            if chip.clicked() && !on {
                picked = Some(word);
            }
        }
    });
    if let Some(word) = picked {
        state.setup_form.align = word.to_string();
        job_params.insert("align".to_string(), json!(word));
        // Switching to the corner sends the margin with it: an alignment on its own falls back to
        // the engine's 5 mm, and the operator's own number is what the box already shows.
        if word == "front_left"
            && let Some(v) = typed(&state.setup_form.margin)
        {
            job_params.insert("margin".to_string(), json!(v));
        }
    }
    if labelled(ui, "ui.manufacture_edge_margin", &mut state.setup_form.margin)
        && let Some(v) = typed(&state.setup_form.margin)
        && state.setup_form.align.trim() == "front_left"
    {
        let named = job.as_ref().and_then(|j| j["stock"]["margin"].as_f64());
        if named.map(|n| (n - v).abs() > 1e-9).unwrap_or(true) {
            job_params.insert("align".to_string(), json!("front_left"));
            job_params.insert("margin".to_string(), json!(v));
        }
    }
    if triple(ui, "ui.manufacture_part_offset", &mut state.setup_form.offset, "0").is_some()
        && let Some(offset) = typed3(&state.setup_form.offset, Some(0.0))
        && (0..3).any(|i| moved(job.as_ref(), "stock", "part_offset", i, offset[i]))
    {
        job_params.insert("part_offset".to_string(), json!(offset));
    }
    // The default is spelled out: a blank offset is the centred part on the blank's floor, and an
    // operator who wants a clamp allowance on one side has to know that is what 0 means.
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_align_note")).size(t.font_small).color(t.text_dim));
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_part_offset_note")).size(t.font_small).color(t.text_dim));
    // Where the blank sits on the plate, in the plate's own frame — the one the profile's tapped
    // holes are published in, so a placement and a hole can be read off the same numbers. Empty is
    // the plate's centre: a job made before a blank had a place is unchanged, and the job's own
    // numbers are written back here, so the panel shows where the blank really is after a poll.
    if pair(ui, "ui.manufacture_blank_xy", &mut state.setup_form.blank, "centre").is_some()
        && let [Some(x), Some(y)] = [typed(&state.setup_form.blank[0]), typed(&state.setup_form.blank[1])]
    {
        // Both numbers or neither: one typed box is a placement half made, and the engine would
        // read the other as zero — the plate's front-left corner, not where the blank is.
        if moved(job.as_ref(), "stock", "blank_xy", 0, x) || moved(job.as_ref(), "stock", "blank_xy", 1, y) {
            job_params.insert("blank_xy".to_string(), json!([x, y]));
        }
    }
    ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_blank_xy_note")).size(t.font_small).color(t.text_dim));
    labelled(ui, "ui.manufacture_margin", &mut state.setup_form.margin);
    labelled(ui, "ui.manufacture_allowance", &mut state.setup_form.allowance);

    ui.add_space(t.space_8);
    heading(ui, "ui.manufacture_clearance_group");
    if labelled(ui, "ui.manufacture_safe_z", &mut state.setup_form.safe_z)
        && let Some(v) = typed(&state.setup_form.safe_z)
        && moved(job.as_ref(), "clearance", "safe_z", 0, v)
    {
        job_params.insert("safe_z".to_string(), json!(v));
    }
    if labelled(ui, "ui.manufacture_retract_z", &mut state.setup_form.retract_z)
        && let Some(v) = typed(&state.setup_form.retract_z)
        && moved(job.as_ref(), "clearance", "retract_z", 0, v)
    {
        job_params.insert("retract_z".to_string(), json!(v));
    }
    // Only a job that exists is edited: before the first one these fields are the form the next
    // `Create job` posts, and there is nothing for `cam.job.set` to set.
    if state.job.is_some() && !job_params.is_empty() {
        actions.push(Action::SetJob(Value::Object(job_params)));
    }

    ui.add_space(t.space_8);
    let Some(job) = job else {
        // A setup the engine could not plan already says why and what to fix in the row above;
        // repeating "No CAM job yet" underneath would offer a second, vaguer account of it.
        if state.job_error.is_none() {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_no_job")).size(t.font_small).color(t.text_dim));
        }
        return;
    };
    ui.separator();
    // A job built from a blank binds no body and no face, so those two rows would print an empty
    // body and a `face 0` the operator never picked — the exact "where is my face?" confusion the
    // row above now avoids. The blank and its placement below are what that job is made of.
    if let Some(body) = job["body"].as_str().filter(|b| !b.is_empty()) {
        detail(ui, "ui.manufacture_body", body);
        if let Some(face) = job["face"].as_u64() {
            detail(ui, "ui.manufacture_face", &format!("{face}"));
        }
    }
    let size = job["stock"]["size"].as_array().cloned().unwrap_or_default();
    let size: Vec<String> = size.iter().map(|v| format!("{:.2}", v.as_f64().unwrap_or(0.0))).collect();
    // A rotary blank is a cylinder or a square bar on the axis, so its three numbers are length and
    // diameter, not a box: saying "60 × 40 × 40" would read as a block that is not there.
    let rotary = job.get("rotary").filter(|r| !r.is_null());
    let blank = if job["stock"]["shape"].as_str() == Some("cylinder") {
        format!("Ø{} × {} mm cylinder", size.get(1).cloned().unwrap_or_default(), size.first().cloned().unwrap_or_default())
    } else if job["stock"]["shape"].as_str() == Some("square") {
        format!("{} × {} mm square bar", size.get(1).cloned().unwrap_or_default(), size.first().cloned().unwrap_or_default())
    } else {
        format!(
            "{} × {} × {} mm",
            size.first().cloned().unwrap_or_default(),
            size.get(1).cloned().unwrap_or_default(),
            size.get(2).cloned().unwrap_or_default()
        )
    };
    detail(ui, "ui.manufacture_stock", &blank);
    // **What the blank is made of.** The row the panel was missing: the cut is priced for a
    // material, and until this existed an operator could not see which one their feeds belonged to.
    detail(ui, "ui.manufacture_material_row", &material_text(&job));
    if let Some(r) = rotary {
        let angles: Vec<String> =
            job["setups"].as_array().map(|s| s.iter().map(|s| format!("A{:.0}", s["a_deg"].as_f64().unwrap_or(0.0))).collect()).unwrap_or_default();
        detail(
            ui,
            "ui.manufacture_rotary",
            &format!(
                "4th axis {} about {}, centre X {:.2} mm, parked Y {:.2} mm — {}",
                r["axis"].as_str().unwrap_or("A"),
                "X",
                r["centre_x"].as_f64().unwrap_or(0.0),
                r["safe_y"].as_f64().unwrap_or(0.0),
                angles.join(" · ")
            ),
        );
    }
    let offset = job["stock"]["part_offset"].as_array().cloned().unwrap_or_default();
    let offset: Vec<String> = offset.iter().map(|v| format!("{:+.2}", v.as_f64().unwrap_or(0.0))).collect();
    detail(
        ui,
        "ui.manufacture_part_placed",
        &format!(
            "{} / {} / {} mm{}",
            offset.first().cloned().unwrap_or_default(),
            offset.get(1).cloned().unwrap_or_default(),
            offset.get(2).cloned().unwrap_or_default(),
            if offset.iter().all(|v| v.starts_with("+0.00") || v.starts_with("-0.00")) {
                format!(" ({})", solidcraft_ui_text::tr("ui.manufacture_centred"))
            } else {
                String::new()
            }
        ),
    );
    // **The margin the part really has on each edge**, read off the job the engine reported rather
    // than recomputed here: the picker promises a gap, and this is the line that shows a blank
    // somebody sized by hand is not the gap the form states.
    if let Some(margins) = job["stock"]["edge_margins"].as_array() {
        let at = |i: usize| margins.get(i).and_then(|v| v.as_f64()).unwrap_or(0.0);
        detail(
            ui,
            "ui.manufacture_edge_margins",
            &format!("−X {:.2} · −Y {:.2} · +X {:.2} · +Y {:.2} mm", at(0), at(1), at(2), at(3)),
        );
    }
    // Where the blank sits on the bed, from the job's own resolved placement — the same numbers the
    // drawing uses. A blank clamped past an edge says so here as well as on the picture, so a
    // panel with the table layer off still tells the truth.
    if let (Some(x), Some(y)) = (job["stock"]["blank_xy"][0].as_f64(), job["stock"]["blank_xy"][1].as_f64()) {
        let over = job["stock"]["past_edges"].as_array().map(|p| p.iter().any(|v| v.as_f64().unwrap_or(0.0) != 0.0)).unwrap_or(false);
        detail(
            ui,
            "ui.manufacture_blank_placed",
            &format!(
                "X {x:.1} · Y {y:.1} mm{}",
                if over { format!(" ({})", solidcraft_ui_text::tr("ui.manufacture_blank_overhang")) } else { String::new() }
            ),
        );
    }
    detail(ui, "ui.manufacture_face_area", &format!("{:.1} mm²", job["face_area"].as_f64().unwrap_or(0.0)));
    detail(ui, "ui.manufacture_depth_available", &format!("{:.2} mm", job["depth_available"].as_f64().unwrap_or(0.0)));
    origin_row(state, ui, &job, actions);
    let tool = &job["tool"];
    detail(
        ui,
        "ui.manufacture_tool",
        &format!(
            "{} · {:.2} mm · {} mm {}",
            tool["type_name"].as_str().unwrap_or_default(),
            tool["diameter"].as_f64().unwrap_or(0.0),
            tool["flutes"].as_u64().unwrap_or(0),
            solidcraft_ui_text::tr("ui.manufacture_flutes_short")
        ),
    );
    detail(
        ui,
        "ui.manufacture_spindle_line",
        &format!(
            "{:.0} rpm · {:.0} / {:.0} mm/min",
            tool["rpm"].as_f64().unwrap_or(0.0),
            tool["feed"].as_f64().unwrap_or(0.0),
            tool["plunge"].as_f64().unwrap_or(0.0)
        ),
    );
    detail(
        ui,
        "ui.manufacture_cut_numbers",
        &format!(
            "{} {:.2} mm · {} {:.2} mm",
            solidcraft_ui_text::tr("ui.manufacture_stepdown_short"),
            tool["stepdown"].as_f64().unwrap_or(0.0),
            solidcraft_ui_text::tr("ui.manufacture_stepover_short"),
            tool["stepover"].as_f64().unwrap_or(0.0)
        ),
    );
    let clearance = &job["clearance"];
    detail(
        ui,
        "ui.manufacture_clearance",
        &format!(
            "{} {:.2} · {} {:.2} · {} {:.2} mm",
            solidcraft_ui_text::tr("ui.manufacture_safe_z_short"),
            clearance["safe_z"].as_f64().unwrap_or(0.0),
            solidcraft_ui_text::tr("ui.manufacture_retract_z_short"),
            clearance["retract_z"].as_f64().unwrap_or(0.0),
            solidcraft_ui_text::tr("ui.manufacture_park_z_short"),
            clearance["park_z"].as_f64().unwrap_or(0.0)
        ),
    );
    if job["needs_depth"].as_bool() == Some(true) {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_needs_depth")).size(t.font_small).color(t.text_dim));
    }
    // What the planning and the machine said, in the panel and not only in a command's reply: the
    // S6 collet the Community firmware drops, a drill fed at its plunge rate, a face that chained
    // open. They are the job's own words, printed where the operator is looking.
    for warning in job["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()) {
        ui.label(egui::RichText::new(warning).size(t.font_small).color(t.warning));
    }

    // The page an operator stands at the machine with, reachable from here rather than only from a
    // command: the button is in the panel's header, and this is where its path is typed. Empty is
    // `~/<job name>.html`.
    ui.add_space(t.space_8);
    heading(ui, "ui.manufacture_sheet_group");
    let hint = format!("~/<{}>.html", solidcraft_ui_text::tr("ui.manufacture_sheet_job_name"));
    let response = crate::ui_kit::cell_editor(ui, ui.make_persistent_id("manufacture:sheet_path"), &mut state.sheet_path, &hint, false);
    crate::scenario::publish_handle("manufacture:sheet_path", response.rect.center());
}

/// Name a widget a script can click, if the widget is really on screen: a handle for one that has
/// been scrolled out of its area is a click target that lands on nothing at all, which is how a
/// click on the rack's library looked like a click the app never saw (#t_14232f02). A script that
/// finds no handle knows to scroll; one that finds a handle it cannot hit is told a lie.
///
/// The point named is the middle of the part of the widget that is inside its area's window, not
/// the middle of the whole widget: a row half under the edge of a scrolled panel has no middle on
/// screen (its centre is below the edge), but its visible half is still a fair click target.
pub(super) fn publish_shown(ui: &egui::Ui, name: String, rect: Rect) {
    publish_in(ui, Rect::EVERYTHING, name, rect);
}

/// [`publish_shown`] for a control that also has to be inside `bounds`: the room the app's own
/// chrome leaves for it. A popup can be laid out before it has been measured once, and a chip
/// drawn under the window's bottom edge is exactly the lie this card is about — it names nothing
/// until the popup has moved to where it fits, and then it is named where it is painted.
pub(super) fn publish_in(ui: &egui::Ui, bounds: Rect, name: String, rect: Rect) {
    let shown = rect.intersect(ui.clip_rect()).intersect(bounds);
    if shown.width() > 0.0 && shown.height() > 0.0 {
        crate::scenario::publish_handle(&name, shown.center());
    }
}

/// The job's own word for what its blank is made of, or the truth that it states none — the engine's
/// default blank is what such a job is priced for, and the row says so in words.
pub(super) fn material_text(job: &Value) -> String {
    match job["material"].as_str().map(str::trim).filter(|m| !m.is_empty()) {
        Some(material) => material.to_string(),
        None => solidcraft_ui_text::tr("ui.manufacture_material_unset").to_string(),
    }
}

/// The blank's material as a **picker in the Stock group**: the one choice among the blank's
/// numbers, and the input every number derived from it follows.
///
/// The list is `tool.library`'s own `materials`, read once by
/// [`library_load`](super::library_load) and offered here exactly as it is published: the engine
/// prices a rack row from that very reply, so a list typed into this file would offer spellings the
/// engine derives nothing for and hide materials it does. The value is the job's own
/// (`cam.job.set {material}` re-derives the rack and re-plans every operation); the form starts
/// empty, and empty means "send nothing", i.e. the engine's `aluminum_6061` — the job every flow
/// before this control existed created.
///
/// Handles: `manufacture:material` on the combo and `manufacture:material:<name>` on each row, both
/// published only while on screen ([`publish_shown`]): a script that finds none is told to scroll,
/// rather than handed a point where nothing is drawn.
///
/// Returns the material picked this frame, `None` when the operator left it alone.
pub(super) fn material_picker(state: &mut State, ui: &mut egui::Ui) -> Option<String> {
    let t = solidcraft_theme::Tokens::get();
    let materials: Vec<String> = state.library.as_ref().map(|l| l.materials.clone()).unwrap_or_default();
    if materials.is_empty() {
        // The library is read on a worker beside the window: until the answer lands there is no
        // list to offer, and an empty combo would read as a build that knows no materials at all.
        crate::ui_kit::row(ui, "ui.manufacture_material", |ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_material_reading")).size(t.font_small).color(t.text_dim));
        });
        return None;
    }
    let current = state.setup_form.material.trim().to_string();
    let mut picked = None;
    crate::ui_kit::row(ui, "ui.manufacture_material", |ui| {
        // An unstated material is not a blank box: the job that gets created then is priced for the
        // engine's default, and the box says so rather than leaving the operator to guess.
        let shown =
            if current.is_empty() { solidcraft_ui_text::tr("ui.manufacture_material_unset").to_string() } else { current.clone() };
        let response = crate::ui_kit::dropdown_menu(ui, "manufacture_material", &shown, |ui| {
            for material in &materials {
                let option = crate::ui_kit::list_picker(ui, &format!("manufacture_material_{material}"), material, current == *material);
                publish_shown(ui, format!("manufacture:material:{material}"), option.rect);
                if option.clicked() {
                    picked = Some(material.clone());
                    ui.close();
                }
            }
        });
        publish_shown(ui, "manufacture:material".to_string(), response.rect);
    });
    // The box shows the pick at once: the raise of the job's own field is `cam.job.set`'s to answer,
    // and the frame that answers it writes the engine's word back over this one.
    if let Some(material) = &picked {
        state.setup_form.material = material.clone();
    }
    picked
}

/// The rack: one row per ATC pocket, the library picker, and the notes that say when a row cannot
/// be cut. This is the panel's half of `cam.tools.set`: the job is the truth, the rows are the
/// form, and every commit posts the whole rack.
/// Where zero is, and the ways to move it.
///
/// The row says where the program's X0 Y0 Z0 stands in the words the header comment and the setup
/// sheet use, then offers the picks: a click on the part's face, a click on one of its holes, the
/// model selection (an edge or an already-cut feature), the blank's eight corners, and back to the
/// default. Every control publishes a handle so a script drives the same path an operator does.
pub(super) fn origin_row(state: &mut State, ui: &mut egui::Ui, job: &Value, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    ui.add_space(t.space_8);
    heading(ui, "ui.manufacture_origin_group");
    let o = &job["origin"];
    let kind = o["kind"].as_str().unwrap_or("stock_corner");
    let label = o["label"].as_str().unwrap_or_default();
    ui.label(egui::RichText::new(label).color(t.text_dim).size(t.font_small));
    if state.origin_pick.is_some() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_origin_armed")).color(t.warning).size(t.font_small));
    }
    ui.horizontal_wrapped(|ui| {
        // The corners cycle in the order an operator reads the blank: bottom-left, bottom-right,
        // top-right, top-left on the top face, then the same four on the bottom.
        let corner = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_origin_corner"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:origin:corner", corner.rect.center());
        if corner.clicked() {
            let c = o["corner"].as_str().unwrap_or("bottom_left");
            let side = o["side"].as_str().unwrap_or("top");
            let next = match (c, side) {
                ("bottom_left", _) => ("bottom_right", side),
                ("bottom_right", _) => ("top_right", side),
                ("top_right", _) => ("top_left", side),
                _ if side == "top" => ("bottom_left", "bottom"),
                _ => ("bottom_left", "top"),
            };
            actions.push(Action::Origin(json!({ "kind": "stock_corner", "corner": next.0, "side": next.1 })));
        }
        // The two picks the viewport resolves. The armed mode is a click away and ends on the pick.
        for (key, mode, handle) in
            [("ui.manufacture_origin_face", "face", "manufacture:origin:face"), ("ui.manufacture_origin_hole", "hole", "manufacture:origin:hole")]
        {
            let armed = state.origin_pick.as_deref() == Some(mode);
            let b = crate::ui_kit::choice_chip(ui, mode, &solidcraft_ui_text::tr(key), armed);
            crate::scenario::publish_handle(handle, b.rect.center());
            if b.clicked() {
                state.origin_pick = if armed { None } else { Some(mode.to_string()) };
            }
        }
        // The selection: an edge's midpoint, or a feature already cut — the origin that makes a
        // second setup land on the same physical point as the first.
        let sel = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_origin_selection"), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:origin:selection", sel.rect.center());
        if sel.clicked() {
            actions.push(Action::Origin(json!({ "from_selection": true })));
        }
        if kind != "stock_corner" || o["corner"].as_str().unwrap_or("bottom_left") != "bottom_left" {
            let back = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_origin_reset"), crate::ui_kit::Button::Normal);
            crate::scenario::publish_handle("manufacture:origin:reset", back.rect.center());
            if back.clicked() {
                actions.push(Action::Origin(json!({ "kind": "default" })));
            }
        }
    });
}

/// What a click on the stock picked for the origin: the job's face, or one of its holes.
pub(super) struct OriginHit {
    /// The hole's ordinal among the face's loops, when the click fell inside one.
    pub(super) hole: Option<u64>,
    /// Where the pick sits, in the stock frame.
    pub(super) spot: [f64; 2],
    /// The Z the pick was made on: the machined face.
    pub(super) z: f64,
}

/// The job's face and its hole loops, as the sheet's drawing also has them: `(face_z, face_pt,
/// holes)` with each hole as `(ordinal, centre, polygon)` in the stock frame. The machined face is
/// the stock's top — the CAM frame's Z0 — so the pick is taken on that plane.
pub(super) fn face_and_holes(job: &Value) -> Option<(f64, [f64; 2], Vec<(u64, [f64; 2], Vec<[f64; 2]>)>)> {
    let z = 0.0;
    let mut holes = Vec::new();
    let mut face_pt = None;
    if let Some(loops) = job["loops"].as_array() {
        for l in loops {
            let pts: Vec<[f64; 2]> = l["points"]
                .as_array()
                .map(|ps| ps.iter().filter_map(|p| Some([p.get(0)?.as_f64()?, p.get(1)?.as_f64()?])).collect())
                .unwrap_or_default();
            if pts.len() < 3 {
                continue;
            }
            let c = centroid(&pts);
            if l["hole"].as_bool().unwrap_or(false) {
                holes.push((l["ordinal"].as_u64().unwrap_or(0), c, pts));
            } else if face_pt.is_none() {
                face_pt = Some(c);
            }
        }
    }
    Some((z, face_pt.unwrap_or([0.0, 0.0]), holes))
}

pub(super) fn centroid(pts: &[[f64; 2]]) -> [f64; 2] {
    let n = pts.len() as f64;
    let (x, y) = pts.iter().fold((0.0, 0.0), |(x, y), p| (x + p[0], y + p[1]));
    [x / n, y / n]
}

/// While an origin pick is armed: ring the pickable holes so the operator can see what a click
/// will take, and turn a click into one.
pub(super) fn draw_origin_pick(
    app: &SolveApp,
    painter: &egui::Painter,
    view: &CamView,
    r: Rect,
    click: Option<Pos2>,
    armed: &str,
    t: &solidcraft_theme::Tokens,
) -> Option<OriginHit> {
    let job = app.manufacture.job.as_ref()?;
    let (z, _, holes) = face_and_holes(job)?;
    let ring = t.warning;
    for (_, _, pts) in &holes {
        let page: Vec<Pos2> = pts.iter().map(|p| view.at(p[0], p[1], z)).collect();
        painter.add(egui::Shape::closed_line(
            page,
            egui::Stroke::new(if armed == "hole" { 2.0 } else { 1.0 }, ring.gamma_multiply(if armed == "hole" { 0.9 } else { 0.35 })),
        ));
    }
    let at = click.filter(|p| r.contains(*p))?;
    let (x, y) = view.unproject(at, z)?;
    if armed == "hole" {
        for (ord, c, pts) in &holes {
            if inside_polygon(pts, x, y) {
                return Some(OriginHit { hole: Some(*ord), spot: *c, z });
            }
        }
        return None;
    }
    let (_, fp, _) = face_and_holes(job)?;
    Some(OriginHit { hole: None, spot: fp, z })
}

/// Apply an origin pick: the same `cam.job.origin` call the panel's buttons make.
pub(super) fn apply_origin_pick(app: &mut SolveApp, view: &CamView, hit: OriginHit) {
    crate::scenario::publish_handle("manufacture:origin_hit", view.at(hit.spot[0], hit.spot[1], hit.z));
    app.manufacture.origin_pick = None;
    let face = app.manufacture.job.as_ref().and_then(|j| j["face"].as_u64()).unwrap_or(0);
    let params = match hit.hole {
        Some(h) => json!({ "kind": "hole", "face": face, "hole": h }),
        None => json!({ "kind": "face", "face": face }),
    };
    match app.run("cam.job.origin", params) {
        Ok(v) => {
            adopt_job(app, &v);
            app.manufacture.error = None;
            let label = v["job"]["origin"]["label"].as_str().unwrap_or_default().to_string();
            app.manufacture.status = Some(format!("{} {label}", solidcraft_ui_text::tr("ui.manufacture_origin_set")));
        }
        Err(e) => app.manufacture.error = Some(e),
    }
}

/// A number the operator typed: `None` while the box is empty, mid-edit or not a number.
///
/// Every field of the setup form is a string for exactly this reason — a half-typed `10.` has to
/// stay on screen — so what reaches `cam.job.set` is only ever a number all of whose boxes parse.
fn typed(text: &str) -> Option<f64> {
    text.trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Three numbers the operator typed, or `None` while any one of them is not a number.
///
/// `empty` says what a blank box means, where the caller has a meaning for it: the part's place in
/// the blank reads `0` for an empty box, which is the centred part standing on the blank's floor —
/// the same default `cam.job.create` fills in. A blank whose *side* is empty has no such meaning
/// and is `None`: a stock with a guessed side is not the blank on the table.
fn typed3(values: &[String; 3], empty: Option<f64>) -> Option<[f64; 3]> {
    let one = |s: &str| if s.trim().is_empty() { empty } else { typed(s) };
    Some([one(&values[0])?, one(&values[1])?, one(&values[2])?])
}

/// Whether a number the operator typed says something the job does not.
///
/// A field clicked into and out of again posts nothing: an unchanged `cam.job.set` would re-plan
/// the whole job, write the same setup into the document and mark a design dirty for a keystroke
/// that never happened.
fn moved(job: Option<&Value>, group: &str, field: &str, i: usize, value: f64) -> bool {
    let now = job.and_then(|j| j.get(group)).and_then(|g| g.get(field)).and_then(|a| a.get(i)).and_then(Value::as_f64);
    now.is_none_or(|now| (now - value).abs() > 1e-9)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// The job in the card: built from a blank, so no body is bound and there is no face for the
    /// operator to go and pick. The row states what the job is; it must not warn.
    #[test]
    fn a_job_built_from_a_blank_says_so_without_a_warning() {
        let job = json!({"body": "", "face": 0});
        let from = job_from(Some(&job), None, "No job yet — pick a face or a body in the design, then press Create job.");
        assert!(!from.warn, "a blank-derived job is not a problem: {from:?}");
        assert_eq!(from.text, "created from a blank (no reference face here)");
    }

    /// A job bound to a body names that binding rather than the live selection — the failure this
    /// card exists for: a finished job with nothing picked read as "Nothing selected".
    #[test]
    fn a_face_bound_job_names_its_body_and_face_and_does_not_warn() {
        let job = json!({"body": "Body1", "face": 5});
        let from = job_from(Some(&job), None, "No job yet — pick a face or a body in the design, then press Create job.");
        assert!(!from.warn, "a job with its binding intact is not a problem: {from:?}");
        assert_eq!(from.text, "created from Body1, face 5");
    }

    /// A job whose face really is missing keeps a warning, and the warning says what is missing
    /// and where to fix it.
    #[test]
    fn a_job_whose_face_is_cleared_warns_and_names_the_fix() {
        let job = json!({"body": "Body1", "face": null});
        let cleared = job_from(Some(&job), None, "");
        assert!(cleared.warn, "a body with no face is a job that needs one");
        assert!(cleared.text.contains("missing"), "the warning does not say what is missing: {}", cleared.text);
        assert!(cleared.text.contains("pick it in the design, then press Create job"), "the warning does not say where to fix it: {}", cleared.text);

        // The engine's own sentence, for a setup it cannot plan at all (the body was renamed or
        // deleted): the row repeats why — without the command prefix — and still names the fix.
        let gone = job_from(None, Some("invalid parameters for `cam.job`: there is no body named `Body1`"), "");
        assert!(gone.warn);
        assert!(gone.text.contains("there is no body named `Body1`"), "{}", gone.text);
        assert!(!gone.text.contains("invalid parameters"), "the command prefix leaked into the row: {}", gone.text);
        assert!(gone.text.contains("pick the face in the design, then press Create job"), "{}", gone.text);
    }

    /// No job and no broken setup: the selection is what the next Create job will use, and it is
    /// an instruction, not an error.
    #[test]
    fn before_there_is_a_job_the_row_describes_the_next_one_without_warning() {
        let from = job_from(None, None, "Body1 (face 3)");
        assert!(!from.warn);
        assert_eq!(from.text, "Body1 (face 3)");
    }
}
